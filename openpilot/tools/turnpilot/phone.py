#!/usr/bin/env python3
"""The phone, until the companion app routes (NAV_PLAN 1, 3, 4, D5; WP12).

phone.py does what the app will do: route on OSM data with Valhalla, send the route document to the car, read the car's
status, and answer the car's reroute and route requests. It speaks the contract in openpilot/turnpilot/nav/CONTRACT.md over
one of three links:

- `local`: Params in this process, under OPENPILOT_PREFIX (desk, replay, simulator);
- `ssh`: a one-line Params().put on the device, the document passed on stdin (bench and first drives);
- `ble-inproc`: the car's real BLE session (session.Engine, link framing, the 65,536-byte session cap and Rpc) run in this
  process against this process's Params, so a document that passes here passes the car's BLE stack.

Commands:
  send DOC            write the hello, NavigationEnabled and the document in one params.set, then wait for status to show it
  cancel [--id ID]    send the cancel document for the current route
  status [--json]     print the car's status
  watch               print status changes; answer every reroute or route request with a Valhalla route
  route --from fixture PATH | --from valhalla --origin LAT,LON[,HEADING] --to LAT,LON[,NAME]
                      build a document (a Valhalla one pruned of the intersections the car never reads, gz-wrapped when over
                      60,000 bytes), then print it, write it (--out) or send it (--send)
  setup               write the hello and NavigationEnabled, wait for navd's status, and check the routing environment

It never calls Google. It routes with Valhalla, one router per run and never a fallback: valhalla_route.py on local tiles
(--region R), or, for bench use, a hosted Valhalla server (--valhalla-url URL), which is the only network request phone.py
makes. Every failure is loud: a cause on stderr and a non-zero exit.
"""
import argparse
import base64
import contextlib
import dataclasses
import gzip
import http.client
import json
import shlex
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from collections.abc import Callable
from pathlib import Path
from typing import Protocol

import numpy as np

from openpilot.selfdrive.navigation.route import cumulative_distance, local_meters
from openpilot.turnpilot.nav import adapters
from openpilot.turnpilot.nav.adapters import OPENING_WINDOW, checked_points, line_points, osrm_steps
from openpilot.turnpilot.nav.link import DESTINATION_KEY, PHONE_KEY, ROUTE_KEY, STATUS_KEY
from openpilot.turnpilot.nav.route_doc import (DEFAULT_PRECISION, HEADING_SPEED_MIN, MAX_DOC_BYTES, PRECISIONS, Control, Reject, RouteDoc,
                                               doc_size, parse)
from openpilot.tools.turnpilot import valhalla_route

APP = 'phone.py'
VERSION = '1.0.0'
TAKE_WAIT_S = 5.  # the car shows a sent route in status within this, or it did not take it (CONTRACT.md)
POLL_S = 0.25
WATCH_PERIOD_S = 1.  # status is polled at 1 Hz while a trip is active (plan 3.1)
VH_PYTHON = valhalla_route.TP_DATA / 'vh-venv' / 'bin' / 'python'
VH_SCRIPT = Path(valhalla_route.__file__).resolve()
ROUTER_TIMEOUT_S = 120.
USER_AGENT = f'TurnPilot-phone.py/{VERSION}'  # a hosted server asks for one naming the app (FOSSGIS usage policy)
HOSTED_TIMEOUT_S = 15.  # the car hands back with "No new route" after 15 s without an answer
HOSTED_SPACING_S = 1.  # at most one request a second to a hosted server, one at a time (FOSSGIS usage policy)
ERROR_MAX = 200  # characters of a server's error text quoted in a PhoneError
# Pruning (CONTRACT.md, Shape 3): the car reads a step's first intersection and, for side roads, those within OPENING_WINDOW
# (60 m) of the step's end. The margin keeps a phone whose distance arithmetic differs slightly from the car's lossless.
PRUNE_MARGIN_M = 20.
PRUNE_KEEP_M = OPENING_WINDOW + PRUNE_MARGIN_M  # 80 m, the number CONTRACT.md states
REMOTE_ROOT = '/data/openpilot'
REMOTE_PYTHON = '/usr/local/venv/bin/python'  # AGNOS's venv (unverified on Kellen's device: --remote-python overrides it)
GZ_MODES = ('auto', 'always', 'never')
ENDED_STATES = ('idle', 'ended', 'arrived', 'rejected')
HOLDING_STATES = ('pending', 'held', 'active', 'rerouting', 'replace_pending', 'suspended', 'arrived')  # the car holds route.id

# Runs on the car under its own Params: {"put": {key: value}, "get": [key]} on stdin, {"values": {key: value}} on stdout.
REMOTE_SCRIPT = """\
import json, sys
from openpilot.common.params import Params
req = json.load(sys.stdin)
p = Params()
for k, v in req.get('put', {}).items():
  p.put(k, v, block=True)
out = {}
for k in req.get('get', []):
  v = p.get(k)
  out[k] = None if isinstance(v, bytes) else v
json.dump({'values': out}, sys.stdout, default=str)
"""


class PhoneError(Exception):
  """A loud failure: the message names the cause."""


class LinkError(PhoneError):
  pass


class NotTaken(PhoneError):
  pass


class Link(Protocol):
  kind: str  # the TurnPilotPhone `link` value: local, ssh or ble

  def put(self, values: dict) -> None: ...

  def get(self, keys: list[str]) -> dict: ...


def _jsonable(value: object) -> object:
  return None if isinstance(value, bytes) else value


class LocalLink:
  """Params in this process. Every write blocks until it is on disk, as BLE params.set does (rpc.py:238)."""
  kind = 'local'

  def __init__(self, params=None) -> None:
    from openpilot.common.params import Params
    self.params = params if params is not None else Params()

  def put(self, values: dict) -> None:
    for key, value in values.items():
      self.params.put(key, value, block=True)

  def get(self, keys: list[str]) -> dict:
    return {key: _jsonable(self.params.get(key)) for key in keys}


class SshLink:
  """Params on the device over ssh: REMOTE_SCRIPT runs in the device's python with the request on stdin, so a 60 KB document
  never sits in a command line."""
  kind = 'ssh'

  def __init__(self, host: str, root: str = REMOTE_ROOT, python: str = REMOTE_PYTHON, run: Callable = subprocess.run,
               timeout: float = 30.) -> None:
    self.host, self.root, self.python, self.run, self.timeout = host, root, python, run, timeout

  def remote_command(self) -> str:
    root = shlex.quote(self.root)
    return f'cd {root} && PYTHONPATH={root} exec {shlex.quote(self.python)} -c {shlex.quote(REMOTE_SCRIPT)}'

  def argv(self) -> list[str]:
    return ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10', self.host, self.remote_command()]

  def call(self, request: dict) -> dict:
    try:
      result = self.run(self.argv(), input=json.dumps(request).encode(), capture_output=True, timeout=self.timeout, check=False)
    except (OSError, subprocess.SubprocessError) as e:
      raise LinkError(f'ssh {self.host}: {e}') from e
    if result.returncode != 0:
      tail = result.stderr.decode(errors='replace').strip().splitlines()[-3:]
      raise LinkError(f'ssh {self.host}: exit {result.returncode}: {" | ".join(tail)}')
    try:
      return json.loads(result.stdout)['values']
    except (ValueError, KeyError, TypeError) as e:
      raise LinkError(f'ssh {self.host}: unreadable reply: {result.stdout[:200]!r}') from e

  def put(self, values: dict) -> None:
    self.call({'put': values})

  def get(self, keys: list[str]) -> dict:
    return self.call({'get': keys})


class _CarParams:
  """What the in-process BLE session sees: real Params for every key the phone reads and writes, with the BLE pairing (the
  grant list and the device's static key) kept in memory, so a session leaves no grant behind and never meets the 8-phone
  limit."""

  def __init__(self, params) -> None:
    from openpilot.sunnypilot.system.ble import grants
    self.params = params
    self.local = {grants.GRANTS_KEY, grants.KEY_KEY}
    self.memory: dict = {}

  def get(self, key, block=False, return_default=False):
    if key in self.local:
      return self.memory.get(key)
    return self.params.get(key, block=block, return_default=return_default)

  def put(self, key, value, block=False):
    if key in self.local:
      self.memory[key] = value
    else:
      self.params.put(key, value, block=block)

  def __getattr__(self, name: str):
    return getattr(self.params, name)


class BleInprocLink:
  """The phone half of the BLE contract tests (plan 3.1, WP12): a paired session with the car's real BLE engine, in this
  process. Requests are compact JSON, as the app sends them, sealed into one record each, so the session cap applies."""
  kind = 'ble'
  RECORD_OVERHEAD = 18  # record type byte, inner type byte and the 16-byte tag: 65,518 bytes of JSON per message

  def __init__(self, params=None, mtu: int = 247) -> None:
    from openpilot.common.params import Params
    from openpilot.common.test import Mocker
    from openpilot.sunnypilot.system.ble import session
    from openpilot.sunnypilot.system.ble.tests.test_ble_session import Harness, full_ceremony
    self.session = session
    self.stack = contextlib.ExitStack()
    harness = self.harness = Harness(Mocker(self.stack.callback))
    harness.params = _CarParams(params if params is not None else Params())
    harness.engine = session.Engine(harness.params, harness.window, wifi=lambda: harness.wifi, wall=lambda: harness.clock['wall'])
    harness.open_window()
    self.phone = harness.new_phone()
    if full_ceremony(harness, self.phone) != session.GRANT_ADDED:
      self.close()
      raise LinkError('BLE pairing with the in-process engine failed')
    self.phone.mtu = mtu
    self.rid = 0

  def close(self) -> None:
    self.stack.close()

  def body(self, method: str, params: dict) -> bytes:
    """The next request as it goes over the link: compact JSON-RPC, as the app sends it."""
    request = {'jsonrpc': '2.0', 'id': self.rid + 1, 'method': method, 'params': params}
    return json.dumps(request, separators=(',', ':'), ensure_ascii=False).encode()

  def rpc(self, method: str, params: dict) -> dict:
    if not self.phone.connected:
      raise LinkError('BLE link is down')
    body = self.body(method, params)
    self.rid += 1
    self.harness.send_record(self.phone, self.session.RPC, body, 0.)
    if not self.phone.connected:
      most = self.session.link.SESSION_CAP - self.RECORD_OVERHEAD
      raise LinkError(f'BLE link dropped a {len(body)}-byte {method} message: a message carries at most {most} bytes of JSON')
    reply = json.loads(self.phone.pop_record(self.session.RPC))
    if 'error' in reply:
      raise LinkError(f'BLE {method}: {reply["error"]["message"]} ({reply["error"]["code"]})')
    return reply['result']

  def put(self, values: dict) -> None:
    self.rpc('params.set', {'values': values})

  def get(self, keys: list[str]) -> dict:
    values = self.rpc('params.get', {'keys': keys})['values']
    return {key: None if value == {} else value for key, value in values.items()}  # an unset JSON param reads as {} over BLE


# Documents

def wall_ms() -> int:
  return int(time.time() * 1000)  # noqa: TID251 the phone's wall clock: orders documents, never feeds expiry


def gz_wrap(doc: dict) -> dict:
  """Shape 4: base64 of the gzip of the compact JSON (CONTRACT.md), with the inner document's id at the top level, so status
  names a wrapper the car refuses (route_doc.top_id)."""
  data = json.dumps(doc, separators=(',', ':'), ensure_ascii=False).encode('utf-8')
  wrapper: dict = {'v': 1}
  if isinstance(doc.get('id'), str):
    wrapper['id'] = doc['id']
  wrapper['gz'] = base64.b64encode(gzip.compress(data, mtime=0)).decode('ascii')
  return wrapper


def wrap(doc: dict, mode: str = 'auto') -> dict:
  """The document as sent: gz-wrapped when it is over the 60,000-byte cap (auto), always, or never."""
  if mode not in GZ_MODES:
    raise ValueError(f'gz mode {mode!r}')
  if 'gz' in doc or mode == 'never' or (mode == 'auto' and doc_size(doc) <= MAX_DOC_BYTES):
    return doc
  return gz_wrap(doc)


def doc_id(doc: dict, result: RouteDoc | Control | Reject) -> str | None:
  """The id the car will report for a document: parse() decides it the same way on both sides (v0 and id-less v1 included)."""
  if isinstance(result, (RouteDoc, Control)):
    return result.id
  return doc.get('id') if isinstance(doc.get('id'), str) else None


def prune(doc: dict) -> dict:
  """An osrm document (shape 3) without the intersections the car reads nothing from (CONTRACT.md, Shape 3). Any other
  document comes back as it is.

  The car reads a step's first intersection (its lanes and branch count) and, for the side roads before the next maneuver
  (adapters.openings_before), the step's intersections within OPENING_WINDOW of the step's end, measured along the step's
  line from the line vertex nearest the intersection's location. Every other intersection only counts toward the car's
  5,000-intersection cap. prune() keeps each step's first intersection and every intersection within PRUNE_KEEP_M of the
  step's end, measured the same way (of equally near vertices, the one nearest the end), and drops the rest. A step it
  cannot measure (a line or a location the car would refuse) stays whole, so the car refuses the document as the router
  made it."""
  osrm = doc.get('osrm')
  precision = doc.get('precision', DEFAULT_PRECISION['osrm'])
  if not isinstance(osrm, dict) or not isinstance(osrm.get('steps'), list) or isinstance(precision, bool) or precision not in PRECISIONS:
    return doc
  return {**doc, 'osrm': {**osrm, 'steps': [_pruned_step(step, precision) for step in osrm['steps']]}}


def _pruned_step(step: object, precision: int) -> object:
  intersections = step.get('intersections') if isinstance(step, dict) else None
  if not isinstance(intersections, list) or len(intersections) < 2:
    return step
  try:
    points = line_points(step.get('geometry'), precision)
    local = local_meters(points, points[0])
    along = cumulative_distance(points)
    kept = [intersections[0]]
    for item in intersections[1:]:
      if not isinstance(item, dict) or not isinstance(item.get('location'), list):
        return step
      location = checked_points([item['location']] * 2)[0]
      off = np.linalg.norm(local - local_meters(location, points[0]), axis=1)
      nearest = len(off) - 1 - int(np.argmin(off[::-1]))  # of equally near vertices the one nearest the end, as CONTRACT.md says
      if along[-1] - along[nearest] <= PRUNE_KEEP_M:
        kept.append(item)
  except (ValueError, TypeError, KeyError, IndexError, ArithmeticError):  # FormatError, PolylineError and TooLarge too
    return step
  return {**step, 'intersections': kept}


def _steps_model(doc: dict) -> list:
  """Every field of every step the car builds from an osrm document (adapters.osrm_steps, the only reader of intersections),
  so two documents can be compared for what the car takes from them."""
  steps = osrm_steps(doc['osrm']['steps'], doc.get('precision', DEFAULT_PRECISION['osrm']))
  return [[(value.shape, value.tobytes()) if isinstance(value, np.ndarray) else value
           for value in (getattr(step, f.name) for f in dataclasses.fields(step))] for step in steps]


@contextlib.contextmanager
def _intersection_count_lifted():
  """The car's reader without its 5,000-intersection count, for the lossless comparison only. The count binds the document
  as sent, which osrm_doc parses with the real cap first; the router's steps may list more, since pruned intersections do
  not count (CONTRACT.md, Shape 3). Every other check, the points budget included, still runs. adapters._Budget reads
  INTERSECTIONS_MAX when made, and phone.py runs on one thread."""
  cap = adapters.INTERSECTIONS_MAX
  adapters.INTERSECTIONS_MAX = sys.maxsize
  try:
    yield
  finally:
    adapters.INTERSECTIONS_MAX = cap


def osrm_doc(response: dict, origin: dict, destination: dict, *, route_id: str | None = None, answers: int | None = None,
             parent: str | None = None, seq: int | None = None) -> dict:
  """Shape 3 from Valhalla's format=osrm response: routes[0].legs[0].steps without voiceInstructions, pruned (prune()).

  The document is checked as it will be sent, gz-wrapped when over 60,000 bytes (wrap), and refused loudly when the car
  would refuse it, or when the car would read the pruned steps differently from the router's (never expected: a bug). The
  router's steps may list more than the car's 5,000 intersections when the pruned document does not: that comparison runs
  with the count lifted (_intersection_count_lifted)."""
  routes = response.get('routes') or []
  if response.get('code', 'Ok') != 'Ok' or not routes or len(routes[0].get('legs') or []) != 1:
    raise PhoneError(f'Valhalla gave no single-leg route (code {response.get("code")!r})')
  steps = [{k: v for k, v in step.items() if k != 'voiceInstructions'} for step in routes[0]['legs'][0]['steps']]
  full = {'v': 1, 'id': route_id or str(uuid.uuid4()), 'provider': 'valhalla_osrm', 'created_ms': wall_ms(), 'origin': origin,
          'destination': destination, 'osrm': {'steps': steps}}
  full.update({k: v for k, v in (('seq', seq), ('answers', answers), ('parent', parent)) if v is not None})
  doc = prune(full)
  sent = wrap(doc)
  result = parse(sent)
  if not isinstance(result, RouteDoc):
    shape = f'{doc_size(sent):,} bytes' + (f' gz-wrapped, {doc_size(doc):,} unwrapped' if 'gz' in sent else '')
    cause = f'{result.cause}: {result.detail}' if isinstance(result, Reject) else f'not a route ({result})'
    raise PhoneError(f'the car would refuse this Valhalla route as sent ({shape}): {cause}')
  try:
    with _intersection_count_lifted():
      same = _steps_model(doc) == _steps_model(full)
  except (ValueError, TypeError, KeyError, IndexError, ArithmeticError) as e:
    raise PhoneError(f'the Valhalla route does not parse before pruning: {e}') from e
  if not same:
    raise PhoneError('pruning changed what the car reads from the Valhalla route: a phone.py bug, send the route unpruned')
  return doc


def load_fixture(path: Path, now_ms: int | None = None) -> dict:
  """A route document from a file: a bare document, or a google_fixture file ({raw, doc, expires_ms}), refused once expired
  (Google's terms allow 30 days)."""
  data = json.loads(path.read_text())
  if isinstance(data, dict) and 'raw' in data and 'doc' in data:
    now_ms = wall_ms() if now_ms is None else now_ms
    if not isinstance(data.get('expires_ms'), int) or data['expires_ms'] <= now_ms:
      raise PhoneError(f'{path}: the fixture expired at {data.get("expires")}: delete it')
    if not isinstance(data['doc'], dict):
      raise PhoneError(f'{path}: the fixture holds no converted document ({data.get("error")})')
    return data['doc']
  if not isinstance(data, dict):
    raise PhoneError(f'{path}: a route document is a JSON object')
  return data


# Routing

Router = Callable[[tuple[float, float], float | None, tuple[float, float], tuple[tuple[float, float], ...]], dict]


class ValhallaRouter:
  """valhalla_route.py in vh-venv, on the region's local tiles. Never the network."""

  def __init__(self, region: str, python: Path = VH_PYTHON, script: Path = VH_SCRIPT) -> None:
    self.region, self.python, self.script = region, python, script

  def check(self) -> None:
    if not Path(self.python).exists():
      raise PhoneError(f'no routing venv: {self.python} does not exist')
    config = valhalla_route.region_config(self.region)
    if not config.is_file():
      raise PhoneError(f'no Valhalla tiles for region {self.region!r}: {config} does not exist')

  def __call__(self, origin, heading, destination, exclude=()) -> dict:
    self.check()
    argv = [str(self.python), '-I', str(self.script), '--region', self.region, '--origin', f'{origin[0]},{origin[1]}',
            '--destination', f'{destination[0]},{destination[1]}']
    if heading is not None:
      argv += ['--heading', str(heading)]
    for lat, lon in exclude:
      argv += ['--exclude', f'{lat},{lon}']
    with tempfile.TemporaryDirectory() as tmp:
      out = Path(tmp) / 'response.json'
      result = subprocess.run([*argv, '--out', str(out)], capture_output=True, timeout=ROUTER_TIMEOUT_S, check=False)
      if result.returncode != 0:
        tail = result.stderr.decode(errors='replace').strip().splitlines()[-2:]
        raise PhoneError(f'Valhalla ({self.region}): exit {result.returncode}: {" | ".join(tail)}')
      return json.loads(out.read_text())


Opener = Callable[..., object]  # urllib.request.urlopen's signature: (request, timeout=) -> a response with read()


class HostedValhallaRouter:
  """A hosted Valhalla server, named by URL, for bench use (CONTRACT.md, Hosted Valhalla). It POSTs the body
  valhalla_route.request() builds, the one the car's documents are made from, with an identifying User-Agent, one request at
  a time and at most one a second. Stadia Maps takes `units` at the top level. Every failure is a PhoneError naming the host
  only, never the URL, whose query can hold an API key, and nothing falls back to another router."""

  def __init__(self, url: str, user_agent: str = USER_AGENT, opener: Opener = urllib.request.urlopen,
               clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep,
               timeout: float = HOSTED_TIMEOUT_S) -> None:
    parts = urllib.parse.urlsplit(url)
    if parts.scheme not in ('http', 'https') or not parts.hostname:
      raise PhoneError(f'--valhalla-url must be an http or https URL, got one with scheme {parts.scheme!r}')
    if not user_agent.strip():
      raise PhoneError('a hosted Valhalla server needs a User-Agent naming the app')
    self.url, self.host, self.user_agent, self.opener = url, parts.hostname, user_agent, opener
    self.clock, self.sleep, self.timeout = clock, sleep, timeout
    self.stadia = self.host == 'stadiamaps.com' or self.host.endswith('.stadiamaps.com')
    self.last: float | None = None  # when the last request went out

  def check(self) -> None:
    """Nothing to check without a request, and setup sends none: the URL was checked when this router was made."""

  def body(self, origin, heading, destination, exclude=()) -> dict:
    body = valhalla_route.request(origin, destination, heading, tuple(exclude))
    if self.stadia:  # Stadia's API takes the directions options at the top level (unverified live)
      body = {k: v for k, v in body.items() if k != 'directions_options'} | body['directions_options']
    return body

  def __call__(self, origin, heading, destination, exclude=()) -> dict:
    data = json.dumps(self.body(origin, heading, destination, exclude), separators=(',', ':')).encode()
    request = urllib.request.Request(self.url, data=data, method='POST',
                                     headers={'Content-Type': 'application/json', 'User-Agent': self.user_agent})
    if self.last is not None and (wait := self.last + HOSTED_SPACING_S - self.clock()) > 0:
      self.sleep(wait)
    self.last = self.clock()
    try:
      with self.opener(request, timeout=self.timeout) as reply:
        text = reply.read()
    except urllib.error.HTTPError as e:
      raise PhoneError(f'Valhalla at {self.host}: HTTP {e.code}{_server_error(e)}') from None
    except (urllib.error.URLError, OSError, http.client.HTTPException) as e:  # none of these carries the URL
      raise PhoneError(f'Valhalla at {self.host} unreachable: {getattr(e, "reason", e)}') from None
    except ValueError:  # urllib's own complaints about a URL quote it, and its query can hold a key
      raise PhoneError(f'Valhalla at {self.host}: urllib cannot use the URL') from None
    try:
      answer = json.loads(text)
    except ValueError:
      raise PhoneError(f'Valhalla at {self.host} answered with something that is not JSON ({len(text)} bytes)') from None
    if not isinstance(answer, dict):
      raise PhoneError(f'Valhalla at {self.host} answered with JSON that is not an object')
    if answer.get('code', 'Ok') != 'Ok' or 'error' in answer:
      raise PhoneError(f'Valhalla at {self.host}: {_quote(answer.get("error") or answer.get("message") or answer.get("code"))}')
    return answer


def _quote(value: object) -> str:
  text = str(value)
  return text if len(text) <= ERROR_MAX else text[:ERROR_MAX - 1] + '…'


def _server_error(e: urllib.error.HTTPError) -> str:
  """': <Valhalla's error text>' from an HTTP error's body, when it holds Valhalla's error JSON."""
  try:
    answer = json.loads(e.read())
  except (ValueError, OSError, AttributeError):
    return ''
  return f': {_quote(answer.get("error") or answer.get("message"))}' if isinstance(answer, dict) and \
    (answer.get('error') or answer.get('message')) else ''


def valhalla_doc(router: Router, origin: tuple[float, float], heading: float | None, destination: tuple[float, float],
                 name: str | None = None, exclude: tuple[tuple[float, float], ...] = (), **envelope) -> dict:
  response = router(origin, heading, destination, exclude)
  start = {'lat': origin[0], 'lon': origin[1]}
  if heading is not None:
    start['heading'] = heading
  end = {'lat': destination[0], 'lon': destination[1]}
  if name:
    end['name'] = name
  return osrm_doc(response, start, end, **envelope)


# The phone

def describe(status: dict | None) -> str:
  """One line of status, for a person watching."""
  if not status:
    return 'no status: navd has not written TurnPilotNavStatus'
  route = status.get('route') or {}
  words = [f"route {route.get('id')} {route.get('state')}" + (f" ({route['reason']})" if route.get('reason') else '')]
  if status.get('onroad'):
    words.append('onroad')
  if nxt := status.get('next'):
    to_next = (status.get('progress') or {}).get('m_to_next')
    onto = f" onto {nxt['road']}" if nxt.get('road') else ''
    words.append(f"next {nxt.get('kind')} {nxt.get('side')}{onto} in {to_next} m ({nxt.get('phase')})")
  if (lane := status.get('lane')) and lane.get('need') not in (None, 'none'):
    words.append(f"lane {lane['need']} {lane.get('stage')}")
  if request := status.get('request'):
    words.append(f"request {request.get('seq')} {request.get('kind')} {request.get('reason')}")
  if phone := status.get('phone'):
    words.append(f"phone {phone.get('state')}/{phone.get('link')}")
  if alert := status.get('alert'):
    words.append(f"alert {alert.get('event')}: {alert.get('text')}")
  return ' | '.join(words)


class Phone:
  def __init__(self, link: Link, router: Router | None = None, clock: Callable[[], float] = time.monotonic,
               sleep: Callable[[float], None] = time.sleep, out=None) -> None:
    self.link, self.router, self.clock, self.sleep = link, router, clock, sleep
    self.out = out if out is not None else sys.stdout
    self.seq = 0
    # (request seq, since_ms) this phone has answered or given up on. Not the boot: a restarted navd reopens its open request
    # with the same seq and since_ms under a new boot, and one answer is enough (CONTRACT.md, restarts)
    self.answered: set[tuple[int, int]] = set()
    self.trip: tuple[float, float] | None = None  # the destination of the last trip this phone sent

  def say(self, text: str) -> None:
    print(text, file=self.out, flush=True)

  def hello(self) -> dict:
    self.seq += 1
    return {'v': 1, 'app': APP, 'ver': VERSION, 'link': self.link.kind, 'seq': self.seq, 'ts_ms': wall_ms()}

  def status(self) -> dict | None:
    status = self.link.get([STATUS_KEY])[STATUS_KEY]
    return status if isinstance(status, dict) else None

  def setup(self, wait: float = TAKE_WAIT_S) -> dict:
    """Turn navigation on and say hello, then wait for navd's status. navd writes status when it starts, so none means it is
    not running."""
    self.link.put({PHONE_KEY: self.hello(), 'NavigationEnabled': True})
    status = self._wait(lambda s: s is not None, wait)
    if status is None:
      raise NotTaken(f'no TurnPilotNavStatus within {wait:.0f} s: navd is not running')
    proto = status.get('proto') or {}
    if not proto.get('min', 0) <= 1 <= proto.get('max', -1):
      raise PhoneError(f'the car reads route versions {proto}, not 1: update TurnPilot')
    return status

  def send(self, doc: dict, wait: float = TAKE_WAIT_S, gz: str = 'auto') -> dict | None:
    """Send one document and wait for status to show it. Returns the confirming status (None with wait 0). A new trip names
    the route the car holds as its parent (handshake rule 5)."""
    before = self.status()
    sent = wrap(self._with_parent(doc, before), gz)
    local = parse(sent)
    if isinstance(local, Reject):
      self.say(f'warning: the car will reject this document: {local.cause} ({local.detail})')
    expected = doc_id(sent, local)
    if isinstance(local, RouteDoc) or (isinstance(local, Control) and local.destination is not None):
      self.trip = local.destination.lat, local.destination.lon
    self.link.put({PHONE_KEY: self.hello(), 'NavigationEnabled': True, ROUTE_KEY: sent})
    if wait <= 0:
      return None
    status = self._wait(lambda s: _newer(s, before) and _about(s, expected), wait)
    if status is None:
      hint = ''
      if ((before or {}).get('route') or {}).get('id') == expected:
        hint = ': it already holds this id, and navd reads only a changed document, so send a new id or seq'
      raise NotTaken(f'Car did not take the route {expected}: no status for it within {wait:.0f} s{hint}')
    route = status['route']
    if route['state'] == 'rejected':
      raise NotTaken(f'Car rejected the route {expected}: {route.get("reason")}')
    if route['state'] == 'held':
      drives = status.get('exec_providers')
      self.say(f'held: the car parsed {expected} but will not drive it (provider {route.get("provider")}); it drives {drives}')
    return status

  def _holding(self, status: dict | None) -> str | None:
    """The id of the route the car holds: status's, else, while status shows a refused document for 10 s, the id
    NavDestination mirrors."""
    route = (status or {}).get('route') or {}
    if route.get('state') in HOLDING_STATES and isinstance(route.get('id'), str):
      return route['id']
    if route.get('state') == 'rejected':
      mirrored = self.link.get([DESTINATION_KEY])[DESTINATION_KEY]
      if isinstance(mirrored, dict) and isinstance(mirrored.get('tpRouteId'), str):
        return mirrored['tpRouteId']
    return None

  def _with_parent(self, doc: dict, status: dict | None) -> dict:
    """Handshake rule 5 (NAV-10): onroad, the car replaces the route it holds only with a document naming that route as
    parent, and it reads the param at 2 Hz, so a cancel followed at once by a new trip may never be read. A new trip (a route
    or bare destination without answers or parent) therefore names the route the car holds. A reroute answer names its parent
    in answer(). A gz document cannot take one: its content is opaque here, so the phone says so."""
    if not isinstance(doc, dict) or doc.get('v') != 1 or doc.get('cancel') is not None or 'answers' in doc or 'parent' in doc:
      return doc
    holding = self._holding(status)
    if holding is None:
      return doc
    if 'gz' in doc:
      if (status or {}).get('onroad'):
        self.say(f'warning: a gz document carries no parent: the car keeps {holding} while it drives; send it unwrapped')
      return doc
    return doc if doc.get('id') == holding else {**doc, 'parent': holding}

  def cancel(self, route_id: str | None = None, wait: float = TAKE_WAIT_S) -> dict | None:
    status = self.status()
    current = (status or {}).get('route') or {}
    route_id = route_id or (current.get('id') if current.get('state') not in ENDED_STATES else None)
    if route_id is None:
      raise PhoneError(f'nothing to cancel: {describe(status)}')
    before = status
    self.link.put({ROUTE_KEY: {'v': 1, 'cancel': True, 'id': route_id}})
    if wait <= 0:
      return None
    done = self._wait(lambda s: _newer(s, before) and (s.get('route') or {}).get('id') == route_id and
                      s['route'].get('state') in ENDED_STATES, wait)
    if done is None:
      raise NotTaken(f'the car did not end {route_id} within {wait:.0f} s (a committed maneuver defers a cancel)')
    return done

  def _wait(self, ok: Callable[[dict | None], bool], wait: float) -> dict | None:
    deadline = self.clock() + wait
    while True:
      status = self.status()
      if ok(status):
        return status
      if self.clock() >= deadline:
        return None
      self.sleep(POLL_S)

  # Requests

  def destination(self, to: tuple[float, float] | None, reroute: bool = False) -> tuple[float, float] | None:
    """Where the trip goes: --to, else the document in the route param, else an athena NavDestination, else, for a reroute,
    the last trip this phone sent (the car removes a refused document while it keeps no route, NAV-5)."""
    if to is not None:
      return to
    values = self.link.get([ROUTE_KEY, DESTINATION_KEY])
    held = values[ROUTE_KEY]
    if isinstance(held, dict):
      result = parse(held)
      if isinstance(result, RouteDoc) or (isinstance(result, Control) and result.destination is not None):
        return result.destination.lat, result.destination.lon
    athena = values[DESTINATION_KEY]
    if isinstance(athena, dict) and isinstance(athena.get('latitude'), (int, float)) and isinstance(athena.get('longitude'), (int, float)):
      return athena['latitude'], athena['longitude']
    return self.trip if reroute else None

  def answer(self, status: dict, to: tuple[float, float] | None = None, wait: float = TAKE_WAIT_S) -> dict | None:
    """Answer the open request in status with a Valhalla route from the car's pose (plan 3.6), once per request."""
    request = status.get('request') or {}
    key = (request.get('seq'), request.get('since_ms'))
    if not request or key in self.answered:
      return None
    self.answered.add(key)
    pose, kind = request.get('pose'), request.get('kind')
    if self.router is None:
      raise PhoneError(f'the car asked for a {kind} (request {key[0]}) and this phone has no router: pass --region or --valhalla-url')
    if not isinstance(pose, dict):
      raise PhoneError(f'the car asked for a {kind} (request {key[0]}) without a pose (no GPS fix): cannot route')
    destination = self.destination(to, kind == 'reroute')
    if destination is None:
      raise PhoneError(f'the car asked for a {kind} (request {key[0]}) and no destination is known: pass --to')
    moving = pose.get('bearing') is not None and (pose.get('speed') or 0.) >= HEADING_SPEED_MIN
    avoid = request.get('avoid')
    exclude = ((avoid['lat'], avoid['lon']),) if isinstance(avoid, dict) else ()
    parent = (status.get('route') or {}).get('id') if kind == 'reroute' else None
    doc = valhalla_doc(self.router, (pose['lat'], pose['lon']), pose['bearing'] if moving else None, destination, exclude=exclude,
                       answers=request['seq'], parent=parent)
    self.say(f'answering request {key[0]} ({kind}, {request.get("reason")}) with {doc["id"]}')
    return self.send(doc, wait)

  def watch(self, to: tuple[float, float] | None = None, polls: int | None = None) -> None:
    """Print each status change and answer every request, until interrupted (or after `polls` polls)."""
    last = None
    count = 0
    while polls is None or count < polls:
      count += 1
      status = self.status()
      mark = None if status is None else (status.get('boot'), status.get('seq'))
      if mark != last:
        last = mark
        self.say(describe(status))
        if status is not None and status.get('request'):
          try:
            self.answer(status, to)
          except PhoneError as e:
            self.say(f'error: {e}')
      if polls is None or count < polls:
        self.sleep(WATCH_PERIOD_S)


def _newer(status: dict | None, before: dict | None) -> bool:
  if status is None:
    return False
  return before is None or (status.get('boot'), status.get('seq')) != (before.get('boot'), before.get('seq'))


def _about(status: dict, route_id: str | None) -> bool:
  route = status.get('route') or {}
  return route.get('id') == route_id or (route.get('state') == 'rejected' and route.get('id') is None)


# Command line

def _point(text: str, named: bool = False) -> tuple:
  parts = text.split(',', 2 if named else 1)
  try:
    lat, lon = float(parts[0]), float(parts[1])
  except (ValueError, IndexError) as e:
    raise argparse.ArgumentTypeError(f'expected LAT,LON, got {text!r}') from e
  return (lat, lon, parts[2]) if named and len(parts) > 2 else (lat, lon, None) if named else (lat, lon)


def _origin(text: str) -> tuple[float, float, float | None]:
  lat, lon, heading = _point(text, named=True)
  try:
    return lat, lon, None if heading is None else float(heading)
  except ValueError as e:
    raise argparse.ArgumentTypeError(f'expected LAT,LON[,HEADING], got {text!r}') from e


def make_link(args) -> Link:
  if args.link == 'local':
    return LocalLink()
  if args.link == 'ssh':
    if not args.host:
      raise PhoneError('--link ssh needs --host')
    return SshLink(args.host, args.remote_root, args.remote_python)
  return BleInprocLink()


def make_router(args) -> ValhallaRouter | HostedValhallaRouter | None:
  """The one router this run uses: local tiles (--region) or a hosted server (--valhalla-url), never both, never a fallback."""
  if args.valhalla_url:
    return HostedValhallaRouter(args.valhalla_url, args.user_agent)
  return ValhallaRouter(args.region) if args.region else None


def parser() -> argparse.ArgumentParser:
  p = argparse.ArgumentParser(prog='phone.py', description=__doc__.split('\n\n')[0])
  p.add_argument('--link', choices=('local', 'ssh', 'ble-inproc'), default='local')
  p.add_argument('--host', help='ssh host of the comma (ssh link)')
  p.add_argument('--remote-root', default=REMOTE_ROOT)
  p.add_argument('--remote-python', default=REMOTE_PYTHON)
  p.add_argument('--wait', type=float, default=TAKE_WAIT_S, help='s to wait for status to confirm (0: do not wait)')
  routers = p.add_mutually_exclusive_group()
  routers.add_argument('--region', help='route on the Valhalla tiles under $TP_DATA/valhalla/<region>/')
  routers.add_argument('--valhalla-url', metavar='URL', help='route on a hosted Valhalla server (bench use; never printed)')
  p.add_argument('--user-agent', default=USER_AGENT, help=f'User-Agent for --valhalla-url (default {USER_AGENT})')
  sub = p.add_subparsers(dest='command', required=True)
  send = sub.add_parser('send', help='send a route document file ("-" for stdin)')
  send.add_argument('doc')
  send.add_argument('--gz', choices=GZ_MODES, default='auto')
  cancel = sub.add_parser('cancel')
  cancel.add_argument('--id')
  status = sub.add_parser('status')
  status.add_argument('--json', action='store_true')
  watch = sub.add_parser('watch')
  watch.add_argument('--to', type=_point, metavar='LAT,LON', help='destination for requests (default: the document the car holds)')
  route = sub.add_parser('route')
  route.add_argument('--from', dest='source', choices=('fixture', 'valhalla'), required=True)
  route.add_argument('path', nargs='?', help='fixture file (--from fixture)')
  route.add_argument('--origin', type=_origin, metavar='LAT,LON[,HEADING]')
  route.add_argument('--to', type=lambda t: _point(t, named=True), metavar='LAT,LON[,NAME]')
  route.add_argument('--id', help='route id (default: a new uuid for Valhalla, the fixture id for a fixture)')
  route.add_argument('--parent')
  route.add_argument('--answers', type=int)
  route.add_argument('--gz', choices=GZ_MODES, default='auto')
  route.add_argument('--out', help='write the document here')
  route.add_argument('--send', action='store_true', help='send it over the link')
  sub.add_parser('setup')
  return p


def build_route(args, router: Router | None = None, wrapped: bool = True) -> dict:
  if args.source == 'fixture':
    if not args.path:
      raise PhoneError('route --from fixture needs a file')
    doc = dict(load_fixture(Path(args.path)))
    doc.update({k: v for k, v in (('id', args.id), ('parent', args.parent), ('answers', args.answers)) if v is not None})
  else:
    if not (router and args.origin and args.to):
      raise PhoneError('route --from valhalla needs --region or --valhalla-url, --origin and --to')
    lat, lon, heading = args.origin
    doc = valhalla_doc(router, (lat, lon), heading, args.to[:2], args.to[2], route_id=args.id, parent=args.parent,
                       answers=args.answers)
  return wrap(doc, args.gz) if wrapped else doc


def report(phone: Phone, status: dict | None) -> None:
  phone.say(describe(status) if status is not None else 'sent (not confirmed: --wait 0)')


def run(args) -> int:
  router = make_router(args)
  if args.command == 'route' and not args.send:
    doc = build_route(args, router)
    text = json.dumps(doc, separators=(',', ':'), ensure_ascii=False)
    if args.out:
      Path(args.out).write_text(text)
    else:
      print(text)
    return 0
  link = make_link(args)
  try:
    phone = Phone(link, router)
    if args.command == 'send':
      doc = json.loads(sys.stdin.read() if args.doc == '-' else Path(args.doc).read_text())
      report(phone, phone.send(doc, args.wait, args.gz))
    elif args.command == 'route':
      report(phone, phone.send(build_route(args, router, wrapped=False), args.wait, args.gz))  # send() names the parent, then wraps
    elif args.command == 'cancel':
      report(phone, phone.cancel(args.id, args.wait))
    elif args.command == 'status':
      status = phone.status()
      phone.say(json.dumps(status, indent=1) if args.json else describe(status))
    elif args.command == 'watch':
      phone.watch(args.to)
    elif args.command == 'setup':
      status = phone.setup(args.wait)
      if router is not None:
        router.check()
      phone.say(f"car reads versions {status['proto']}, parses {status.get('caps')}, drives {status.get('exec_providers')}")
      phone.say(describe(status))
  finally:
    if isinstance(link, BleInprocLink):
      link.close()
  return 0


def main(argv: list[str] | None = None) -> int:
  args = parser().parse_args(argv)
  try:
    return run(args)
  except (PhoneError, OSError, ValueError) as e:
    print(f'phone.py: {e}', file=sys.stderr)
    return 1
  except KeyboardInterrupt:
    return 0


if __name__ == '__main__':
  sys.exit(main())
