#!/usr/bin/env python3
"""One Google Routes request, saved as a test fixture (NAV_PLAN 4, R2; WP12).

  python -m openpilot.tools.turnpilot.google_fixture fetch demo_main --confirm demo_main
  python -m openpilot.tools.turnpilot.google_fixture convert demo_main

The car never drives a Google route (D1). This tool exists so the parser and the maneuver classifier can be checked against
one real Google response. Its guards keep any mistake to a few cents:

- `fetch` runs only with --confirm equal to the fixture name. It refuses an unexpired fixture of that name, and refuses once
  the ledger ($TP_DATA/fixtures/google/ledger.json) holds 3 requests in total. Every refusal exits 2 before the Keychain is
  read or anything touches the network.
- One fetch at a time: from the fixture check until its ledger entries and fixture are written, a fetch holds an exclusive
  flock on ledger.lock, so a second fetch checks the fixture and the ledger only after the first is done. Every file is
  written to a temporary file of its own and renamed into place.
- The route is always the public comma demo route, start to end (San Diego I-5), never anyone's own places.
- It sends exactly one computeRoutes request at the Essentials SKU (TRAFFIC_UNAWARE, no origin heading) and never retries.
  The ledger entry is written before the request goes out.
- The key goes from the Keychain item comma-maps-api-key straight into the X-Goog-Api-Key header. It is never printed,
  logged or written, and every error text is scrubbed of it.

The raw response is written to disk first, so a converter bug never loses the one paid response; `convert` re-runs the
conversion on a saved file. A fixture lives outside git under $TP_DATA/fixtures/google/<name>.json and expires after 30 days
(Google's caching limit). No test, loop, timer or retry calls `fetch`, and nothing under openpilot/turnpilot imports this module.
"""
import argparse
import contextlib
import datetime
import fcntl
import json
import os
import re
import subprocess
import sys
import tempfile
import urllib.error
import urllib.request
from pathlib import Path

from openpilot.turnpilot.nav.route_doc import RouteDoc, parse

TP_DATA = Path(os.environ.get('TP_DATA', Path.home() / 'turnpilot_data'))
DIRECTORY = TP_DATA / 'fixtures' / 'google'
LEDGER = 'ledger.json'
LOCK = 'ledger.lock'
MAX_REQUESTS = 3
TTL = datetime.timedelta(days=30)
NAME_RE = re.compile(r'[a-z0-9][a-z0-9_-]{0,63}')
PROVIDER = 'fixture_google'

ENDPOINT = 'https://routes.googleapis.com/directions/v2:computeRoutes'
FIELDS = ('routes.distanceMeters', 'routes.duration', 'routes.legs.endLocation', 'routes.legs.steps.distanceMeters',
          'routes.legs.steps.staticDuration', 'routes.legs.steps.polyline', 'routes.legs.steps.navigationInstruction',
          'routes.legs.steps.startLocation', 'routes.legs.steps.endLocation')
FIELD_MASK = ','.join(FIELDS)
SKU = 'Routes: Compute Routes Essentials (TRAFFIC_UNAWARE, no origin heading)'
TIMEOUT_S = 20.

KEYCHAIN_ITEM = 'comma-maps-api-key'
KEY_RE = re.compile(r'[A-Za-z0-9_-]{20,128}')
REDACTED = '<key>'

# The public demo route (5beb9b58bd12b691/0000010a--a51155e496): the start and end of demo_osm.doc.json
DEMO_ROUTE = '5beb9b58bd12b691/0000010a--a51155e496'
DEMO_ORIGIN = (32.749794, -117.194686)
DEMO_DESTINATION = (32.875135, -117.209777)

# The companion names a step's road after the first of these in its instruction (GoogleApi.kt:21)
JOINTS = (' onto ', ' toward ', ' on ')


class Refused(Exception):
  """Refused before the Keychain read and before any network call."""


class FetchError(Exception):
  """The request went out, or may have, and failed. Its text never holds the key."""


class ConvertError(ValueError):
  pass


def now() -> datetime.datetime:
  return datetime.datetime.now(datetime.UTC)


def ms(t: datetime.datetime) -> int:
  return int(t.timestamp() * 1000)


def write_json(path: Path, data: dict) -> None:
  """Write to a temporary file of this call's own in the same directory, then rename it over path."""
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=f'.{path.name}.', suffix='.tmp')
  try:
    with os.fdopen(fd, 'w') as f:
      f.write(json.dumps(data, indent=1, ensure_ascii=False))
    os.replace(tmp, path)
  except BaseException:
    with contextlib.suppress(OSError):
      os.unlink(tmp)
    raise


@contextlib.contextmanager
def ledger_lock(directory: Path):
  """An exclusive flock on ledger.lock: one fetch at a time checks and writes the fixture and the ledger."""
  directory.mkdir(parents=True, exist_ok=True)
  with open(directory / LOCK, 'a') as f:
    fcntl.flock(f, fcntl.LOCK_EX)  # waits for a fetch that holds it; closing the file releases it
    yield


# Guards

def read_ledger(directory: Path) -> list[dict]:
  path = directory / LEDGER
  if not path.exists():
    return []
  try:
    requests = json.loads(path.read_text())['requests']
    if not isinstance(requests, list):
      raise TypeError('requests is not a list')
  except (OSError, ValueError, KeyError, TypeError) as e:
    raise Refused(f'the ledger {path} is unreadable ({type(e).__name__}): repair it by hand') from e
  return requests


def check_request(name: str, confirm: str | None) -> None:
  """The guards on the command line alone: the name, then --confirm."""
  if not NAME_RE.fullmatch(name) or f'{name}.json' == LEDGER:
    raise Refused(f'fixture name {name!r}: use lowercase letters, digits, - and _, and not the ledger\'s name')
  if confirm is None:
    raise Refused(f'refusing without --confirm {name}: this sends one paid Google request')
  if confirm != name:
    raise Refused(f'--confirm {confirm!r} does not match the fixture name {name!r}')


def check(name: str, confirm: str | None, directory: Path, at: datetime.datetime) -> list[dict]:
  """Every guard that runs before the Keychain and the network, in order: name, --confirm, unexpired fixture, ledger cap.
  Returns the ledger. The fixture and the ledger are read as they stand, so call it holding ledger_lock."""
  check_request(name, confirm)
  path = directory / f'{name}.json'
  if path.exists():
    try:
      expires_ms = json.loads(path.read_text())['expires_ms']
    except (OSError, ValueError, KeyError, TypeError) as e:
      raise Refused(f'{path} exists and is unreadable ({type(e).__name__}): remove it by hand') from e
    if not isinstance(expires_ms, int) or expires_ms > ms(at):
      raise Refused(f'{path} has not expired: use it, or wait until it expires')
  ledger = read_ledger(directory)
  if len(ledger) >= MAX_REQUESTS:
    raise Refused(f'the ledger {directory / LEDGER} already holds {len(ledger)} of {MAX_REQUESTS} requests')
  return ledger


# The request

def request_body() -> dict:
  def place(lat: float, lon: float) -> dict:
    return {'location': {'latLng': {'latitude': lat, 'longitude': lon}}}  # no heading: a heading moves the request off Essentials
  return {'origin': place(*DEMO_ORIGIN), 'destination': place(*DEMO_DESTINATION), 'travelMode': 'DRIVE',
          'routingPreference': 'TRAFFIC_UNAWARE', 'polylineQuality': 'HIGH_QUALITY', 'polylineEncoding': 'ENCODED_POLYLINE',
          'computeAlternativeRoutes': False, 'languageCode': 'en-US', 'units': 'METRIC'}


def read_key() -> str:
  """The Maps key, from the Keychain item only. Neither the key nor the tool's output appears in any error."""
  failure = None
  try:
    result = subprocess.run(['security', 'find-generic-password', '-s', KEYCHAIN_ITEM, '-w'], capture_output=True, timeout=30, check=False)
  except (OSError, subprocess.SubprocessError) as e:
    failure = f'could not run security ({type(e).__name__})'
  if failure is not None:
    raise Refused(failure)
  if result.returncode != 0:
    raise Refused(f'the Keychain item {KEYCHAIN_ITEM} is not readable (security exit {result.returncode})')
  key = result.stdout.decode('utf-8', errors='replace').strip()
  if not KEY_RE.fullmatch(key):
    raise Refused(f'the Keychain item {KEYCHAIN_ITEM} does not hold an API key')
  return key


def post(url: str, data: bytes, headers: dict, timeout: float) -> tuple[int, bytes]:
  """The only network call in TurnPilot's tools."""
  request = urllib.request.Request(url, data=data, headers=headers, method='POST')
  try:
    with urllib.request.urlopen(request, timeout=timeout) as response:
      return response.status, response.read()
  except urllib.error.HTTPError as e:
    return e.code, e.read()


def scrub(text: str, key: str) -> str:
  return text.replace(key, REDACTED)


def send(key: str) -> dict:
  """Exactly one computeRoutes POST. Errors are raised outside the except block, so no exception that might name the key
  stays attached as a cause or context."""
  headers = {'Content-Type': 'application/json', 'X-Goog-Api-Key': key, 'X-Goog-FieldMask': FIELD_MASK}
  failure = None
  try:
    status, data = post(ENDPOINT, json.dumps(request_body()).encode(), headers, TIMEOUT_S)
  except Exception as e:
    failure = scrub(f'{type(e).__name__}: {e}', key)
  if failure is not None:
    raise FetchError(f'the request failed: {failure}')
  text = scrub(data.decode('utf-8', errors='replace'), key)
  if status != 200:
    raise FetchError(f'HTTP {status}: {text[:500]}')
  response = None
  try:
    response = json.loads(text)
  except ValueError:
    pass
  if not isinstance(response, dict):
    raise FetchError(f'the response is not a JSON object: {text[:200]}')
  return response


# Conversion to the v1 envelope

def tidy(text: str) -> str:
  return ' '.join(text.split())


def road_of(spoken: str) -> str:
  """The road a Google instruction names, as the companion reads it: after ' onto ', ' toward ' or ' on ', less 'the '."""
  for joint in JOINTS:
    if joint in spoken:
      return tidy(spoken.split(joint, 1)[1].removeprefix('the '))
  return tidy(spoken)


def seconds(duration: object) -> float | None:
  """A Google Duration string such as '12s'."""
  if not isinstance(duration, str) or not duration.endswith('s'):
    return None
  try:
    return float(duration[:-1])
  except ValueError:
    return None


def convert_step(i: int, step: dict) -> dict:
  line = (step.get('polyline') or {}).get('encodedPolyline')
  if not isinstance(line, str) or not line:
    raise ConvertError(f'step {i} has no encoded polyline')
  cue = step.get('navigationInstruction') or {}
  maneuver = cue.get('maneuver') or None
  spoken = tidy((cue.get('instructions') or '').split('\n')[0])
  turn = 'Left' if maneuver and 'LEFT' in maneuver else 'Right' if maneuver and 'RIGHT' in maneuver else 'Ahead'
  out = {'line': line, 'turn': turn, 'road': road_of(spoken)}
  if spoken:
    out['spoken'] = spoken
  if t := seconds(step.get('staticDuration')):
    out['seconds'] = t
  if isinstance(step.get('distanceMeters'), int):
    out['meters'] = step['distanceMeters']
  if maneuver:
    out['maneuver'] = maneuver
  return out


def convert(raw: dict, name: str, origin: tuple[float, float], destination: tuple[float, float]) -> dict:
  """The v1 route document (shape 2, provider fixture_google) for routes[0] of a computeRoutes response."""
  if 'fallbackInfo' in raw:
    raise ConvertError(f'Google downgraded the route: fallbackInfo {raw["fallbackInfo"]}')
  routes = raw.get('routes')
  if not isinstance(routes, list) or not routes:
    raise ConvertError('the response has no route')
  route = routes[0]
  legs = route.get('legs') or []
  steps = [convert_step(i, step) for i, step in enumerate(s for leg in legs for s in leg.get('steps') or [])]
  if not steps:
    raise ConvertError('the route has no steps')
  total = seconds(route.get('duration'))
  if total is None:
    raise ConvertError(f'the route has no duration ({route.get("duration")!r})')
  end = ((legs[-1].get('endLocation') or {}).get('latLng') or {})
  lat, lon = end.get('latitude', destination[0]), end.get('longitude', destination[1])
  body = {'seconds': total, 'steps': steps}
  if isinstance(route.get('distanceMeters'), int):
    body['meters'] = route['distanceMeters']
  return {'v': 1, 'id': f'fixture-google-{name}', 'provider': PROVIDER, 'precision': 5,
          'origin': {'lat': origin[0], 'lon': origin[1]}, 'destination': {'lat': lat, 'lon': lon}, 'route': body}


def _lat_lon(place: dict) -> tuple[float, float]:
  point = place['location']['latLng']
  return point['latitude'], point['longitude']


def convert_saved(path: Path) -> dict:
  """Convert the raw response saved in a fixture file and store the document beside it. Touches no network."""
  record = json.loads(path.read_text())
  body = record['request']['body']
  doc = convert(record['raw'], record['name'], _lat_lon(body['origin']), _lat_lon(body['destination']))
  result = parse(doc)
  if not isinstance(result, RouteDoc):
    raise ConvertError(f'the converted document does not parse: {result.cause} ({result.detail})')
  record['doc'] = doc
  record.pop('error', None)
  write_json(path, record)
  return record


# Commands

def fetch(name: str, confirm: str | None, directory: Path = DIRECTORY, out=None) -> dict:
  """The one paid request, behind every guard. Returns the fixture record."""
  out = out if out is not None else sys.stdout
  at = now()
  check_request(name, confirm)  # a bad name or --confirm is refused before the lock: nothing is written
  path = directory / f'{name}.json'
  # Held until this fetch's ledger entries and fixture are written: a concurrent fetch waits, then reads both afresh, so
  # it cannot pass the cap or the fixture check on a stale ledger, and no write here can drop its entry.
  with ledger_lock(directory):
    ledger = check(name, confirm, directory, at)
    print(f'Google Routes computeRoutes, one request, {SKU}', file=out)
    print(f'  origin {DEMO_ORIGIN} -> destination {DEMO_DESTINATION} (public demo route {DEMO_ROUTE})', file=out)
    print(f'  field mask {FIELD_MASK}', file=out)
    print(f'  ledger: {len(ledger)} of {MAX_REQUESTS} requests used', file=out)
    key = read_key()
    entry = {'name': name, 'ts_ms': ms(at), 'endpoint': ENDPOINT, 'sku': SKU, 'field_mask': FIELD_MASK, 'body': request_body(),
             'status': 'sending'}
    write_json(directory / LEDGER, {'requests': [*ledger, entry]})  # counted before it goes out
    try:
      response = send(key)
    except FetchError as e:
      entry['status'] = f'failed: {e}'
      write_json(directory / LEDGER, {'requests': [*ledger, entry]})
      raise
    finally:
      del key
    entry['status'] = 'ok'
    write_json(directory / LEDGER, {'requests': [*ledger, entry]})

    expires = at + TTL
    record = {'name': name, 'created': at.isoformat(), 'expires': expires.isoformat(), 'created_ms': ms(at), 'expires_ms': ms(expires),
              'request': {'endpoint': ENDPOINT, 'field_mask': FIELD_MASK, 'sku': SKU, 'body': request_body()}, 'raw': response, 'doc': None}
    if 'fallbackInfo' in response:
      record['error'] = 'fallbackInfo'
    write_json(path, record)  # the paid response is on disk before anything else can fail
  if 'fallbackInfo' in response:
    raise FetchError(f'Google downgraded the route (fallbackInfo {response["fallbackInfo"]}): not a usable fixture; raw kept in {path}')
  return convert_saved(path)


def main(argv: list[str] | None = None, directory: Path = DIRECTORY) -> int:
  parser = argparse.ArgumentParser(prog='google_fixture', description=__doc__.split('\n\n')[0])
  sub = parser.add_subparsers(dest='command', required=True)
  fetch_cmd = sub.add_parser('fetch', help='send the one request (needs --confirm NAME)')
  fetch_cmd.add_argument('name')
  fetch_cmd.add_argument('--confirm', help='the fixture name again')
  convert_cmd = sub.add_parser('convert', help='convert a saved raw response again (no network)')
  convert_cmd.add_argument('name')
  args = parser.parse_args(argv)
  try:
    if args.command == 'fetch':
      record = fetch(args.name, args.confirm, directory)
    else:
      record = convert_saved(directory / f'{args.name}.json')
  except Refused as e:
    print(f'google_fixture: refused: {e}', file=sys.stderr)
    return 2
  except (FetchError, ConvertError, OSError, KeyError, TypeError) as e:
    print(f'google_fixture: {type(e).__name__}: {e}', file=sys.stderr)
    return 1
  steps = record['doc']['route']['steps']
  print(f'wrote {directory / (args.name + ".json")}: {len(steps)} steps, expires {record["expires"]}')
  return 0


if __name__ == '__main__':
  sys.exit(main())
