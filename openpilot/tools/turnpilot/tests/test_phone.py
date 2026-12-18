"""WP12: phone.py against the car's own code.

The contract tests (plan 3.1, WP12) send through the car's real BLE session stack: the Harness and Phone of
ble/tests/test_ble_session.py, paired with session.Engine over real Params, so the link framing and the 65,536-byte session
cap are exercised, not only Rpc.handle. navd runs in-process on a simulated clock (test_navd.Harness) and reads what BLE
wrote; the phone's sleep advances it. Everything runs under OpenpilotPrefix, with no network.
"""
import base64
import contextlib
import copy
import dataclasses
import io
import json
import random
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.error
from pathlib import Path
from unittest import mock

import numpy as np

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.system.ble import link as ble_link
from openpilot.tools.turnpilot import phone as ph
from openpilot.tools.turnpilot import valhalla_route
from openpilot.tools.turnpilot.phone import BleInprocLink, LinkError, LocalLink, NotTaken, Phone, PhoneError, SshLink, wrap
from openpilot.turnpilot.nav import adapters
from openpilot.turnpilot.nav.link import DESTINATION_KEY, PHONE_KEY, ROUTE_KEY, STATUS_KEY
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.route_doc import MAX_DOC_BYTES, RouteDoc, doc_size, parse, top_id
from openpilot.turnpilot.nav.tests import mini_schema
from openpilot.turnpilot.nav.tests.test_navd import Harness as NavdHarness
from openpilot.turnpilot.nav.tests.test_route_doc import APP_V0, DEMO_OSM, PLANO, load

REPO = Path(__file__).resolve().parents[4]
TOOL_FIXTURES = Path(__file__).resolve().parent / 'fixtures'
FOSSGIS_REQUEST = TOOL_FIXTURES / 'fossgis_demo.request.json'  # what valhalla_route.request() sends for the demo route
FOSSGIS_RESPONSE = TOOL_FIXTURES / 'fossgis_demo.response.json'  # the FOSSGIS Valhalla server's answer to it, unchanged
FOSSGIS_URL = 'https://valhalla1.openstreetmap.de/route'
STADIA_URL = 'https://api.stadiamaps.com/route/v1?api_key=SECRET-KEY'
BLE_JSON_MAX = ble_link.SESSION_CAP - BleInprocLink.RECORD_OVERHEAD  # 65,518 bytes of JSON in one message
DEMO_START = (32.749794, -117.194686)
DEMO_END = (32.875135, -117.209777)
DEMO_HEADING = 219.
PLANO_ORIGIN = {'lat': 33.019764, 'lon': -96.706563, 'heading': 270}
PLANO_DESTINATION = {'lat': 33.077948, 'lon': -96.750111, 'name': 'Independence Parkway'}


def osrm_of_size(size: int) -> dict:
  """An unwrapped valhalla_osrm passthrough (shape 3) of exactly `size` bytes: the Plano route's first steps, padded."""
  doc = load(PLANO)
  doc.update(id=f'plano-{size}', provider='valhalla_osrm', pad='')
  while doc_size(doc) > size:
    doc['osrm']['steps'].pop()
  doc['pad'] = 'x' * (size - doc_size(doc))
  assert doc_size(doc) == size
  return doc


def response_of(steps: list) -> dict:
  """What Valhalla's format=osrm answer looks like around these steps."""
  return {'code': 'Ok', 'routes': [{'legs': [{'steps': steps}]}]}


def demo_response() -> dict:
  """What Valhalla's format=osrm answer looks like, built from the demo route's steps."""
  return response_of(load(DEMO_OSM)['osrm']['steps'])


def plano_response(pad: str = '') -> dict:
  """The Plano route's steps as a Valhalla answer (71 KB as a document), with `pad` in a key the car ignores."""
  steps = load(PLANO)['osrm']['steps']
  if pad:
    steps[0]['pad'] = pad
  return response_of(steps)


def fossgis_doc() -> dict:
  """The FOSSGIS answer as a shape 3 document, its steps as the server sent them (osrm_doc would prune them)."""
  steps = load(FOSSGIS_RESPONSE)['routes'][0]['legs'][0]['steps']
  return {'v': 1, 'id': 'fixture-fossgis-demo', 'provider': 'valhalla_osrm', 'origin': {'lat': DEMO_START[0], 'lon': DEMO_START[1], 'heading': 219},
          'destination': {'lat': DEMO_END[0], 'lon': DEMO_END[1], 'name': 'Executive Way'}, 'osrm': {'steps': steps}}


def incompressible(size: int) -> str:
  """`size` characters that gzip cannot shrink below about three quarters of that, the same on every run."""
  return base64.b64encode(random.Random(0).randbytes(size * 3 // 4)).decode()[:size]


class FakeRouter:
  def __init__(self, response: dict | None = None) -> None:
    self.calls: list[tuple] = []
    self.response = response or demo_response()

  def __call__(self, origin, heading, destination, exclude=()) -> dict:
    self.calls.append((origin, heading, destination, exclude))
    return json.loads(json.dumps(self.response))


class FakeOpener:
  """urllib.request.urlopen as HostedValhallaRouter calls it, without a network: it records each request, then answers with
  `reply` (bytes) or raises it (an exception)."""

  def __init__(self, reply: bytes | Exception = b'') -> None:
    self.reply = reply
    self.requests: list[tuple] = []

  def __call__(self, request, timeout):
    self.requests.append((request, timeout))
    if isinstance(self.reply, Exception):
      raise self.reply
    return contextlib.nullcontext(io.BytesIO(self.reply))


def plain(value: object) -> object:
  """A value with every array, dataclass and tuple inside it turned into lists and dicts, so == compares all of it."""
  if isinstance(value, np.ndarray):
    return [list(value.shape), value.tolist()]
  if dataclasses.is_dataclass(value) and not isinstance(value, type):
    return {f.name: plain(getattr(value, f.name)) for f in dataclasses.fields(value)}
  if isinstance(value, (list, tuple)):
    return [plain(item) for item in value]
  if isinstance(value, dict):
    return {key: plain(item) for key, item in value.items()}
  return value


def car_view(route: RouteDoc, *skip: str) -> dict:
  """Everything the car takes from a parsed route but its size: every RouteDoc field, every Step field (geometry, distances,
  times, lanes, lane counts, branches, openings, curb side, banners), the maneuvers it derives (kinds, sides, angles,
  speeds, lanes, openings) and the compact document navd keeps."""
  view = {f.name: plain(getattr(route, f.name)) for f in dataclasses.fields(route) if f.name not in ('size', *skip)}
  view['maneuvers'] = plain(derive(route))
  view['compact'] = route.compact()
  return view


def intersections(doc: dict) -> int:
  return sum(len(step.get('intersections', [])) for step in doc['osrm']['steps'])


class Car:
  """navd in-process on a simulated clock. The phone's sleep advances it, lets its parse worker finish, and waits for its
  non-blocking status write to land, so the phone reads what navd wrote."""

  def __init__(self, test: unittest.TestCase) -> None:
    self.h = NavdHarness(test)
    self.advance(0.)

  def advance(self, dt: float) -> None:
    for _ in range(max(1, round(dt / self.h.navd.period))):
      self.h.tick()
      if self.h.navd.job is not None:
        self.h.navd.job.result()
    self.flush()

  def flush(self) -> None:
    want = None if self.h.status is None else (self.h.status['boot'], self.h.status['seq'])
    deadline = time.monotonic() + 2.
    while time.monotonic() < deadline:
      written = Params().get(STATUS_KEY)
      if want is None or (isinstance(written, dict) and (written.get('boot'), written.get('seq')) == want):
        return
      time.sleep(0.005)
    raise AssertionError(f'navd status {want} never reached Params')

  def phone(self, link, router=None) -> Phone:
    return Phone(link, router, clock=lambda: self.h.t, sleep=self.advance, out=io.StringIO())

  def onroad(self, speed: float = 5.) -> None:
    """Driving at the demo route's start, heading along it."""
    self.h.speed = speed
    self.h.fix = (*DEMO_START, speed, DEMO_HEADING, 1.)
    self.h.drive(0.5)
    self.flush()

  @property
  def route(self) -> dict:
    return self.h.status['route']


class PhoneCase(unittest.TestCase):
  def setUp(self):
    self.enterContext(OpenpilotPrefix())
    self.car = Car(self)

  def ble(self) -> BleInprocLink:
    link = BleInprocLink(Params())
    self.addCleanup(link.close)
    return link


class TestBleContract(PhoneCase):
  """The plan's WP12 contract tests, through the BLE session."""

  def test_60kb_osrm_document_passes_ble_and_is_accepted(self):
    doc = osrm_of_size(MAX_DOC_BYTES)
    link = self.ble()
    phone = self.car.phone(link)
    self.assertLess(len(link.body('params.set', {'values': {ROUTE_KEY: doc}})), BLE_JSON_MAX)
    status = phone.send(doc, gz='never')
    route = status['route']
    self.assertEqual((route['id'], route['state'], route['provider'], route['executable']), ('plano-60000', 'active', 'valhalla_osrm', True))
    self.assertEqual(Params().get(ROUTE_KEY), doc)  # stored as sent, unwrapped

  def test_60001_bytes_pass_ble_and_navd_rejects_size(self):
    doc = osrm_of_size(MAX_DOC_BYTES + 1)
    phone = self.car.phone(self.ble())
    with self.assertRaisesRegex(NotTaken, 'rejected the route plano-60001: size'):
      phone.send(doc, gz='never')
    self.assertEqual(Params().get(ROUTE_KEY), doc)  # BLE carried it; navd refused it
    self.assertEqual((self.car.route['state'], self.car.route['reason']), ('rejected', 'size'))
    self.assertEqual(self.car.h.navd.link.last_alert.event, 'tpNavSkip')  # the driver hears it too

  def test_over_session_cap_fails_at_the_link(self):
    link = self.ble()
    base = len(link.body('params.set', {'values': {ROUTE_KEY: {'v': 1, 'id': 'big', 'pad': ''}}}))
    at_cap = {'v': 1, 'id': 'big', 'pad': 'x' * (BLE_JSON_MAX - base)}
    self.assertEqual(len(link.body('params.set', {'values': {ROUTE_KEY: at_cap}})), BLE_JSON_MAX)
    link.put({ROUTE_KEY: at_cap})  # the largest message the session carries
    self.assertEqual(Params().get(ROUTE_KEY), at_cap)

    over = {'v': 1, 'id': 'big', 'pad': 'x' * (BLE_JSON_MAX - base + 1)}
    with self.assertRaisesRegex(LinkError, 'dropped'):
      link.put({ROUTE_KEY: over})
    self.assertFalse(link.phone.connected)
    self.assertEqual(Params().get(ROUTE_KEY), at_cap)  # nothing written
    with self.assertRaisesRegex(LinkError, 'down'):
      link.get([STATUS_KEY])

  def test_gz_osrm_document_is_accepted(self):
    doc = load(PLANO)
    sent = wrap(doc)
    self.assertIn('gz', sent)
    self.assertGreater(doc_size(doc), MAX_DOC_BYTES)
    status = self.car.phone(self.ble()).send(doc)
    self.assertEqual((status['route']['id'], status['route']['state'], status['route']['executable']), ('fixture-valhalla-plano', 'active', True))
    self.assertTrue(self.car.h.navd.link.route.doc.gz)

  def test_valhalla_route_over_60kb_travels_gz_and_is_accepted(self):
    """P1: a Valhalla route still over 60,000 bytes after pruning is built, gz-wrapped and driven."""
    doc = ph.osrm_doc(plano_response(pad='x' * 60_000), PLANO_ORIGIN, PLANO_DESTINATION, route_id='plano-big')
    self.assertGreater(doc_size(doc), MAX_DOC_BYTES)
    status = self.car.phone(self.ble()).send(doc)
    self.assertEqual((status['route']['id'], status['route']['state'], status['route']['executable']), ('plano-big', 'active', True))
    self.assertTrue(self.car.h.navd.link.route.doc.gz)
    self.assertEqual(Params().get(ROUTE_KEY)['id'], 'plano-big')  # the wrapper names its route

  def test_app_v0_held_offroad_rejected_onroad(self):
    phone = self.car.phone(self.ble())
    status = phone.send(load(APP_V0))
    route = status['route']
    self.assertEqual((route['state'], route['reason'], route['provider'], route['executable']), ('held', 'provider', 'unknown', False))
    self.assertIn('held', phone.out.getvalue())
    self.car.h.drive(1.)
    self.assertEqual((self.car.route['state'], self.car.route['reason']), ('rejected', 'provider'))

    onroad = load(APP_V0)
    onroad['steps'][0]['road'] = 'First Avenue'  # a changed document, so navd reads it again
    with self.assertRaisesRegex(NotTaken, 'provider'):
      phone.send(onroad)

  def test_cancel_and_status_read_back(self):
    phone = self.car.phone(self.ble())
    phone.send(load(DEMO_OSM))
    self.assertEqual(phone.status(), Params().get(STATUS_KEY))
    self.assertEqual(phone.status()['route']['id'], 'fixture-demo-osm')
    mini_schema.validate(Params().get(PHONE_KEY), mini_schema.load('phone.v1.json'))
    self.assertEqual(Params().get(PHONE_KEY)['link'], 'ble')
    self.assertTrue(Params().get_bool('NavigationEnabled'))

    status = phone.cancel()
    self.assertEqual((status['route']['id'], status['route']['state'], status['route']['reason']), ('fixture-demo-osm', 'ended', 'cancelled'))
    self.assertIsNone(Params().get(ROUTE_KEY))
    with self.assertRaisesRegex(PhoneError, 'nothing to cancel'):
      phone.cancel()


class TestPhone(PhoneCase):
  def test_not_taken_is_loud(self):
    clock = [0.]
    phone = Phone(LocalLink(), clock=lambda: clock[0], sleep=lambda dt: clock.__setitem__(0, clock[0] + dt), out=io.StringIO())
    with self.assertRaisesRegex(NotTaken, 'Car did not take the route fixture-demo-osm'):
      phone.send(load(DEMO_OSM))  # navd never ticks
    self.assertEqual(clock[0], ph.TAKE_WAIT_S)

  def test_identical_resend_names_the_cause(self):
    phone = self.car.phone(LocalLink())
    phone.send(load(DEMO_OSM))
    with self.assertRaisesRegex(NotTaken, 'already holds this id'):
      phone.send(load(DEMO_OSM))

  def test_setup(self):
    status = self.car.phone(LocalLink()).setup()
    self.assertEqual(status['proto'], {'min': 0, 'max': 1})
    self.assertTrue(Params().get_bool('NavigationEnabled'))
    mini_schema.validate(Params().get(PHONE_KEY), mini_schema.load('phone.v1.json'))

    Params().remove(STATUS_KEY)
    clock = [0.]
    phone = Phone(LocalLink(), clock=lambda: clock[0], sleep=lambda dt: clock.__setitem__(0, clock[0] + dt), out=io.StringIO())
    with self.assertRaisesRegex(NotTaken, 'navd is not running'):
      phone.setup()

  def test_watch_answers_a_reroute(self):
    self.car.onroad()
    router = FakeRouter()
    phone = self.car.phone(LocalLink(), router)
    phone.send(load(DEMO_OSM))
    h = self.car.h
    h.navd.link.request_reroute('missedTurn', h.navd._context(h.t, True), avoid=1)
    self.car.advance(0.)
    avoid = h.navd.link.route.maneuvers[1]

    phone.watch(polls=1)
    (origin, heading, destination, exclude), = router.calls
    self.assertAlmostEqual(origin[0], DEMO_START[0], places=5)
    self.assertAlmostEqual(origin[1], DEMO_START[1], places=5)
    self.assertEqual(heading, DEMO_HEADING)  # moving at 5 m/s: the heading goes to Valhalla
    self.assertEqual(destination, DEMO_END)  # read back from the document the car holds
    self.assertEqual(exclude, ((avoid.lat, avoid.lon),))
    route = self.car.route
    self.assertEqual((route['state'], route['answers'], route['provider']), ('active', 1, 'valhalla_osrm'))
    self.assertNotEqual(route['id'], 'fixture-demo-osm')
    self.assertEqual(Params().get(ROUTE_KEY)['parent'], 'fixture-demo-osm')
    self.assertIn('answering request 1 (reroute, missedTurn)', phone.out.getvalue())

    phone.watch(polls=2)
    self.assertEqual(len(router.calls), 1)  # one answer per request

  def test_reroute_answered_after_the_param_was_removed(self):
    """While rerouting the car keeps no route to put back, so it removes a refused document (NAV-5): the phone routes to the
    trip it sent."""
    self.car.onroad()
    router = FakeRouter()
    phone = self.car.phone(LocalLink(), router)
    phone.send(load(DEMO_OSM))
    h = self.car.h
    h.navd.link.request_reroute('missedTurn', h.navd._context(h.t, True), avoid=1)
    self.car.advance(0.)
    with self.assertRaisesRegex(NotTaken, 'stale'):
      phone.send({**load(DEMO_OSM), 'id': 'late', 'answers': 7})
    self.assertIsNone(Params().get(ROUTE_KEY))
    phone.watch(polls=1)
    (_, _, destination, _), = router.calls
    self.assertEqual(destination, DEMO_END)
    self.assertEqual(self.car.route['state'], 'active')

  def test_athena_destination_is_not_routed_to_an_old_trip(self):
    """The trip memory serves a reroute only: a comma connect destination after a trip ended is routed to its own point."""
    h = self.car.h
    h.fix = (*DEMO_START, 0., 0., 1.)
    router = FakeRouter()
    phone = self.car.phone(LocalLink(), router)
    phone.send(load(DEMO_OSM))
    phone.cancel()
    self.assertIsNone(Params().get(ROUTE_KEY))
    athena = (DEMO_END[0] + 0.001, DEMO_END[1])
    Params().put(DESTINATION_KEY, {'latitude': athena[0], 'longitude': athena[1]}, block=True)
    self.car.advance(1.)
    self.assertEqual(phone.status()['request']['kind'], 'route')
    phone.watch(polls=1)
    (_, _, destination, _), = router.calls
    self.assertEqual(destination, athena)

  def test_watch_answers_a_bare_destination(self):
    h = self.car.h
    h.fix = (*DEMO_START, 0., 0., 1.)
    router = FakeRouter()
    phone = self.car.phone(LocalLink(), router)
    status = phone.send({'v': 1, 'id': 'd-1', 'destination': {'lat': DEMO_END[0], 'lon': DEMO_END[1], 'name': 'Office'}})
    self.assertEqual((status['route']['state'], status['request']['kind']), ('pending', 'route'))
    phone.watch(polls=1)
    (_, heading, destination, exclude), = router.calls
    self.assertEqual((heading, destination, exclude), (None, DEMO_END, ()))  # parked: no heading
    self.assertEqual((self.car.route['state'], self.car.route['answers']), ('active', 1))
    self.assertNotIn('parent', Params().get(ROUTE_KEY))

  def test_new_trip_names_the_running_route_as_parent(self):
    """NAV-10: onroad, a new trip replaces the route the car follows only with that route as parent (handshake rule 5)."""
    self.car.onroad()
    phone = self.car.phone(LocalLink())
    phone.send(load(DEMO_OSM))
    status = phone.send({**load(DEMO_OSM), 'id': 'trip-2'})
    self.assertEqual((status['route']['id'], status['route']['state']), ('trip-2', 'active'))
    self.assertEqual(Params().get(ROUTE_KEY)['parent'], 'fixture-demo-osm')

  def test_cancel_then_new_trip_within_one_poll(self):
    """NAV-10: the cancel and the new trip land in one 0.5 s poll, so navd reads only the trip. It replaces the route."""
    self.car.onroad()
    phone = self.car.phone(LocalLink())
    phone.send(load(DEMO_OSM))
    self.assertIsNone(phone.cancel(wait=0))
    status = phone.send({**load(DEMO_OSM), 'id': 'trip-2'})
    self.assertEqual((status['route']['id'], status['route']['state']), ('trip-2', 'active'))
    self.assertEqual(self.car.h.navd.link.current_id, 'trip-2')

  def test_bare_destination_names_the_running_route_as_parent(self):
    self.car.onroad()
    phone = self.car.phone(LocalLink())
    phone.send(load(DEMO_OSM))
    status = phone.send({'v': 1, 'id': 'd-3', 'destination': {'lat': DEMO_END[0], 'lon': DEMO_END[1]}})
    self.assertEqual((status['route']['id'], status['route']['state']), ('d-3', 'pending'))

  def test_wrapped_document_cannot_take_a_parent(self):
    self.car.onroad()
    phone = self.car.phone(LocalLink())
    phone.send(load(DEMO_OSM))
    with self.assertRaisesRegex(NotTaken, 'notParent'):
      phone.send(wrap({**load(DEMO_OSM), 'id': 'trip-2'}, 'always'))
    self.assertIn('warning: a gz document carries no parent', phone.out.getvalue())
    # status shows the refusal for 10 s; the route the car holds is still named by NavDestination
    self.assertEqual(phone.status()['route']['state'], 'rejected')
    status = phone.send({**load(DEMO_OSM), 'id': 'trip-3'})
    self.assertEqual((status['route']['id'], status['route']['state']), ('trip-3', 'active'))
    self.assertEqual(Params().get(ROUTE_KEY)['parent'], 'fixture-demo-osm')

  def test_refused_wrapper_is_named_in_status(self):
    """P2: a gz wrapper the car's parser refuses is named in status by its top-level id (route_doc.top_id), so the phone
    reads which document failed and why."""
    bad = {**load(PLANO), 'id': 'bad-gz'}
    bad['osrm']['steps'][2]['geometry']['coordinates'][1] = [200., 33.]  # a longitude out of range
    phone = self.car.phone(LocalLink())
    with self.assertRaisesRegex(NotTaken, 'Car rejected the route bad-gz: polyline'):
      phone.send(wrap(bad, 'always'))
    self.assertEqual((self.car.route['id'], self.car.route['state'], self.car.route['reason']), ('bad-gz', 'rejected', 'polyline'))

  def test_one_answer_per_request_across_a_navd_restart(self):
    """A restarted navd reopens its open request with the same seq and since_ms (NAV-5): the phone has answered it."""
    phone = self.car.phone(LocalLink(), FakeRouter())
    status = {'boot': 'b1', 'route': {'id': 'A', 'state': 'rerouting'},
              'request': {'seq': 3, 'kind': 'reroute', 'reason': 'missedTurn', 'since_ms': 5, 'pose': None}}
    with self.assertRaisesRegex(PhoneError, 'without a pose'):
      phone.answer(status)
    self.assertIsNone(phone.answer({**status, 'boot': 'b2'}))
    with self.assertRaisesRegex(PhoneError, 'without a pose'):  # a new request, whatever its seq
      phone.answer({**status, 'boot': 'b2', 'request': {**status['request'], 'since_ms': 9}})

  def test_request_without_a_pose_is_loud(self):
    phone = self.car.phone(LocalLink(), FakeRouter())
    phone.send({'v': 1, 'id': 'd-2', 'destination': {'lat': DEMO_END[0], 'lon': DEMO_END[1]}})
    with self.assertRaisesRegex(PhoneError, 'without a pose'):
      phone.answer(phone.status())

  def test_valhalla_document(self):
    response = demo_response()
    response['routes'][0]['legs'][0]['steps'][1]['voiceInstructions'] = [{'announcement': 'Turn right'}]
    doc = ph.osrm_doc(response, {'lat': DEMO_START[0], 'lon': DEMO_START[1]}, {'lat': DEMO_END[0], 'lon': DEMO_END[1]},
                      answers=3, parent='old')
    self.assertFalse(any('voiceInstructions' in step for step in doc['osrm']['steps']))
    self.assertEqual((doc['provider'], doc['answers'], doc['parent']), ('valhalla_osrm', 3, 'old'))
    route = parse(doc)
    self.assertIsInstance(route, RouteDoc)
    self.assertEqual([m.kind for m in derive(route)], ['none', 'turn', 'none', 'keep', 'turn', 'turn', 'arrive'])
    mini_schema.validate(doc, mini_schema.load('route.v1.json'))
    with self.assertRaisesRegex(PhoneError, 'no single-leg route'):
      ph.osrm_doc({'code': 'NoRoute', 'routes': []}, {}, {})

  def test_wrap(self):
    small, large = load(DEMO_OSM), load(PLANO)
    self.assertIs(wrap(small), small)
    self.assertEqual(parse(wrap(small, 'always')).id, 'fixture-demo-osm')
    self.assertEqual(parse(wrap(large)).id, 'fixture-valhalla-plano')
    self.assertIs(wrap(large, 'never'), large)


class TestDocuments(unittest.TestCase):
  def test_valhalla_route_over_60kb_is_checked_as_sent(self):
    """P1: osrm_doc checks the document as wrap() sends it. The Plano answer is 71 KB as a document, and padded it stays
    over 60,000 bytes after pruning, so it goes gz-wrapped; both reached the car's size cap unwrapped before."""
    kinds = [(m.kind, m.side) for m in derive(parse(wrap(load(PLANO))))]
    for pad in ('', 'x' * 60_000):
      with self.subTest(padded=bool(pad)):
        doc = ph.osrm_doc(plano_response(pad), PLANO_ORIGIN, PLANO_DESTINATION, route_id='plano-1')
        sent = wrap(doc)
        route = parse(sent)
        self.assertIsInstance(route, RouteDoc)
        self.assertEqual((route.id, route.gz, route.provider), ('plano-1', bool(pad), 'valhalla_osrm'))
        self.assertEqual([(m.kind, m.side) for m in derive(route)], kinds)
        self.assertLessEqual(doc_size(sent), MAX_DOC_BYTES)
        if pad:
          self.assertGreater(doc_size(doc), MAX_DOC_BYTES)
          self.assertEqual(list(sent), ['v', 'id', 'gz'])

  def test_route_over_the_gz_cap_is_refused_loudly(self):
    with self.assertRaisesRegex(PhoneError, r'refuse this Valhalla route as sent \([\d,]+ bytes gz-wrapped, [\d,]+ unwrapped\): size: '):
      ph.osrm_doc(plano_response(incompressible(90_000)), PLANO_ORIGIN, PLANO_DESTINATION)

  def test_gz_wrapper_names_its_inner_id(self):
    """P2: shape 4 carries the inner id at the top level, which the car reports for a wrapper it refuses."""
    wrapper = ph.gz_wrap(load(PLANO))
    self.assertEqual(list(wrapper), ['v', 'id', 'gz'])
    self.assertEqual((wrapper['id'], top_id(wrapper), parse(wrapper).id), ('fixture-valhalla-plano',) * 3)
    mini_schema.validate(wrapper, mini_schema.load('route.v1.json'))
    self.assertEqual(list(ph.gz_wrap(load(APP_V0))), ['v', 'gz'])  # a v0 document has no id: the car computes it


class TestPrune(unittest.TestCase):
  """P3: pruning drops only intersections the car reads nothing from.

  adapters.osrm_steps is the car's only reader of OSRM intersections. It reads a step's first intersection (lanes, branch
  count) and, through openings_before, the step's intersections within OPENING_WINDOW (60 m) of its end; every other
  intersection only counts toward the 5,000 cap. The proof below: on every osrm fixture (the OSRM demo server's demo route,
  Valhalla's Plano route and the FOSSGIS answer), the car's parse of the pruned document equals its parse of the router's
  in every field but size, gz-wrapped and unwrapped, and the fixtures hold all the data those readers take."""

  @staticmethod
  def fixtures() -> dict[str, dict]:
    return {'demo_osm': load(DEMO_OSM), 'plano': load(PLANO), 'fossgis': fossgis_doc()}

  def test_lossless_on_every_osrm_fixture(self):
    for name, doc in self.fixtures().items():
      with self.subTest(name):
        original = copy.deepcopy(doc)
        pruned = ph.prune(doc)
        self.assertEqual(doc, original)  # prune leaves its input alone
        self.assertLess(intersections(pruned), intersections(doc))
        self.assertEqual({k: v for k, v in pruned.items() if k != 'osrm'}, {k: v for k, v in doc.items() if k != 'osrm'})
        for step, kept in zip(doc['osrm']['steps'], pruned['osrm']['steps'], strict=True):
          self.assertEqual({k: v for k, v in kept.items() if k != 'intersections'}, {k: v for k, v in step.items() if k != 'intersections'})
          self.assertEqual(kept['intersections'][0], step['intersections'][0])
          rest = iter(step['intersections'])
          self.assertTrue(all(any(item is other for other in rest) for item in kept['intersections']))  # a subsequence, in order

        shapes = [ph.gz_wrap] + ([lambda d: d] if doc_size(doc) <= MAX_DOC_BYTES else [])
        for shape in shapes:
          full, small = parse(shape(doc)), parse(shape(pruned))
          self.assertIsInstance(full, RouteDoc)
          self.assertIsInstance(small, RouteDoc)
          self.assertEqual(car_view(small), car_view(full))
          self.assertLess(small.size, full.size)
        # the pruned document fits unwrapped where the router's did not (Plano), and the car reads the same route
        self.assertEqual(car_view(parse(pruned), 'gz'), car_view(parse(ph.gz_wrap(doc)), 'gz'))

  def test_fixtures_exercise_every_intersection_reader(self):
    """The comparison above means something only if the fixtures carry what the car reads from intersections."""
    for name, doc in self.fixtures().items():
      route = parse(ph.gz_wrap(doc))
      with self.subTest(name):
        self.assertTrue(any(step.lanes for step in route.steps))
        self.assertTrue(any((step.branches or 0) > 2 for step in route.steps))
        if name != 'demo_osm':  # the OSRM demo server's route has no side road within 60 m of a maneuver
          self.assertTrue(any(m.openings for m in derive(route)))

  def test_narrower_pruning_changes_what_the_car_reads(self):
    """The comparison has teeth: keeping intersections within 30 m only, or only each step's first, loses side roads the car
    reads, and osrm_doc refuses such a route loudly instead of sending it."""
    for keep in (30., -1.):
      with self.subTest(keep=keep), mock.patch.object(ph, 'PRUNE_KEEP_M', keep):
        for name in ('plano', 'fossgis'):
          doc = self.fixtures()[name]
          self.assertNotEqual(car_view(parse(ph.gz_wrap(ph.prune(doc)))), car_view(parse(ph.gz_wrap(doc))))
        with self.assertRaisesRegex(PhoneError, 'pruning changed what the car reads'):
          ph.osrm_doc(plano_response(), PLANO_ORIGIN, PLANO_DESTINATION)

  def test_equally_near_vertices_measure_from_the_one_nearest_the_end(self):
    """A line through the same point twice: the intersection there counts as 55 m from the step's end (its second pass), not
    277 m (its first, where the car measures it), so the phone keeps at least what the car reads, as CONTRACT.md says."""
    b = [-96.70, 33.02]
    line = [[-96.70119, 33.02], b, [-96.69881, 33.02], b, [-96.70, 33.0205]]  # A, B, C, B again, D: about 111, 111, 111 and 55 m
    step = {'geometry': {'type': 'LineString', 'coordinates': line}, 'intersections': [{'location': line[0]}, {'location': b}]}
    doc = {'v': 1, 'osrm': {'steps': [step]}}
    self.assertEqual(ph.prune(doc)['osrm']['steps'][0]['intersections'], [{'location': line[0]}, {'location': b}])
    step['geometry']['coordinates'][-1] = [-96.70, 33.0215]  # D 166 m past B: farther than 80 m from both passes
    self.assertEqual(ph.prune(doc)['osrm']['steps'][0]['intersections'], [{'location': line[0]}])

  def test_keep_distance_is_the_contract_number(self):
    """CONTRACT.md states 80 m: a car that reads farther (OPENING_WINDOW) needs the contract changed first."""
    self.assertEqual(ph.PRUNE_KEEP_M, 80.)
    self.assertGreaterEqual(ph.PRUNE_KEEP_M, adapters.OPENING_WINDOW)

  def test_what_prune_cannot_measure_stays(self):
    doc = load(PLANO)
    doc['osrm']['steps'][1]['intersections'][5]['location'] = 'here'
    pruned = ph.prune(doc)
    self.assertEqual(pruned['osrm']['steps'][1], doc['osrm']['steps'][1])  # kept whole
    self.assertLess(len(pruned['osrm']['steps'][2]['intersections']), len(doc['osrm']['steps'][2]['intersections']))
    self.assertEqual(parse(ph.gz_wrap(pruned)).cause, 'format')  # the car refuses it as the router made it
    for other in (load(APP_V0), {**load(PLANO), 'precision': 7}, {'v': 1, 'cancel': True, 'id': 'x'}, ph.gz_wrap(load(PLANO))):
      self.assertIs(ph.prune(other), other)

  def test_prune_never_rescues_a_route_the_car_refuses(self):
    """A broken intersection far from any maneuver: pruning would drop it, but the router's document is refused by the car,
    so osrm_doc refuses it too."""
    steps = load(PLANO)['osrm']['steps']
    steps[1]['intersections'][5]['bearings'] = ['north']
    self.assertNotIn(steps[1]['intersections'][5], ph.prune(load(PLANO) | {'osrm': {'steps': steps}})['osrm']['steps'][1]['intersections'])
    with self.assertRaisesRegex(PhoneError, 'does not parse before pruning: intersection 5 bearings'):
      ph.osrm_doc(response_of(steps), PLANO_ORIGIN, PLANO_DESTINATION)

  def test_route_over_the_intersection_cap_only_before_pruning_is_sent(self):
    """The car's 5,000-intersection cap counts the document as sent (CONTRACT.md: pruned intersections do not count), so a
    route whose router steps list more, but whose pruned document fits, is sent. phone.py still proves the pruning lossless
    by reading the router's steps with the car's own reader, with only the intersection count lifted."""
    steps = load(PLANO)['osrm']['steps']
    steps[1]['intersections'][5:5] = [steps[1]['intersections'][5]] * adapters.INTERSECTIONS_MAX
    full = load(PLANO) | {'osrm': {'steps': steps}}
    self.assertGreater(intersections(full), adapters.INTERSECTIONS_MAX)
    self.assertEqual(parse(ph.gz_wrap(full)).cause, 'size')  # the router's document is too big for the car
    doc = ph.osrm_doc(response_of(steps), PLANO_ORIGIN, PLANO_DESTINATION, route_id='dense')
    self.assertEqual(adapters.INTERSECTIONS_MAX, 5_000)  # the lift ends with the comparison
    self.assertLessEqual(intersections(doc), adapters.INTERSECTIONS_MAX)
    # the car reads the same route as without the 5,000 far copies, which pruning drops
    plain_doc = ph.osrm_doc(response_of(load(PLANO)['osrm']['steps']), PLANO_ORIGIN, PLANO_DESTINATION, route_id='dense')
    self.assertEqual(car_view(parse(wrap(doc)), 'created_ms'), car_view(parse(wrap(plain_doc)), 'created_ms'))

  def test_route_over_the_intersection_cap_after_pruning_is_refused(self):
    """5,001 copies of an intersection within 80 m of a turn: pruning keeps them all, so the document as sent is over the
    cap and osrm_doc refuses it."""
    steps = load(PLANO)['osrm']['steps']
    kept = ph.prune(load(PLANO))['osrm']['steps'][3]['intersections'][1]
    at = steps[3]['intersections'].index(kept)
    steps[3]['intersections'][at:at] = [kept] * (adapters.INTERSECTIONS_MAX + 1)
    refused = r'would refuse this Valhalla route as sent \(.*\): size: the steps list more than 5000 intersections'
    with self.assertRaisesRegex(PhoneError, refused):
      ph.osrm_doc(response_of(steps), PLANO_ORIGIN, PLANO_DESTINATION)
    self.assertEqual(adapters.INTERSECTIONS_MAX, 5_000)

  def test_the_car_cap_is_restored_when_the_comparison_raises(self):
    steps = load(PLANO)['osrm']['steps']
    steps[1]['intersections'][5]['bearings'] = ['north']  # the router's steps do not parse; the pruned ones do
    seen = []
    real = adapters.osrm_steps

    def spy(raw, precision):
      seen.append(adapters.INTERSECTIONS_MAX)
      return real(raw, precision)
    with mock.patch.object(ph, 'osrm_steps', spy), self.assertRaisesRegex(PhoneError, 'does not parse before pruning'):
      ph.osrm_doc(response_of(steps), PLANO_ORIGIN, PLANO_DESTINATION)
    self.assertGreater(seen[0], 5_000)  # the comparison ran lifted
    self.assertEqual(adapters.INTERSECTIONS_MAX, 5_000)

  def test_pruning_shrinks_the_valhalla_fixtures(self):
    for name in ('plano', 'fossgis'):
      doc = self.fixtures()[name]
      self.assertLess(doc_size(ph.gz_wrap(ph.prune(doc))), 0.6 * doc_size(ph.gz_wrap(doc)), name)


class TestHostedValhalla(unittest.TestCase):
  """P4: phone.py routes on a hosted Valhalla server by URL. The HTTP layer is a fake: no test here reaches a network."""

  def setUp(self):
    self.enterContext(mock.patch.object(socket.socket, 'connect', side_effect=AssertionError('a test tried the network')))
    self.clock = [100.]
    self.sleeps: list[float] = []

  def router(self, url: str = FOSSGIS_URL, reply: bytes | Exception | None = None, **kwargs) -> tuple:
    opener = FakeOpener(FOSSGIS_RESPONSE.read_bytes() if reply is None else reply)

    def sleep(dt: float) -> None:
      self.sleeps.append(dt)
      self.clock[0] += dt
    return ph.HostedValhallaRouter(url, opener=opener, clock=lambda: self.clock[0], sleep=sleep, **kwargs), opener

  def test_posts_the_recipe_body(self):
    router, opener = self.router()
    self.assertEqual(router(DEMO_START, DEMO_HEADING, DEMO_END), load(FOSSGIS_RESPONSE))
    (request, timeout), = opener.requests
    self.assertEqual(request.data, FOSSGIS_REQUEST.read_bytes())  # byte for byte the request FOSSGIS answered
    self.assertEqual((request.full_url, request.get_method(), timeout), (FOSSGIS_URL, 'POST', ph.HOSTED_TIMEOUT_S))
    self.assertEqual(request.get_header('Content-type'), 'application/json')
    self.assertEqual(request.get_header('User-agent'), 'TurnPilot-phone.py/1.0.0')

    doc = ph.valhalla_doc(router, DEMO_START, DEMO_HEADING, DEMO_END, 'Executive Way')
    route = parse(wrap(doc))
    self.assertEqual((route.provider, route.shape, route.destination.name), ('valhalla_osrm', 'osrm', 'Executive Way'))
    self.assertEqual([(m.kind, m.side) for m in derive(route) if m.kind != 'none'],
                     [('turn', 'right'), ('keep', 'right'), ('turn', 'right'), ('turn', 'left'), ('arrive', 'none')])
    self.assertLess(intersections(doc), intersections(fossgis_doc()))  # pruned

  def test_reroute_body(self):
    router, opener = self.router()
    router(DEMO_START, None, DEMO_END, ((32.8, -117.2),))
    body = json.loads(opener.requests[0][0].data)
    self.assertEqual(body, valhalla_route.request(DEMO_START, DEMO_END, None, ((32.8, -117.2),)))
    self.assertNotIn('heading', body['locations'][0])
    self.assertEqual(body['exclude_locations'], [{'lat': 32.8, 'lon': -117.2}])

  def test_stadia_takes_units_at_the_top_level(self):
    router, opener = self.router(STADIA_URL)
    router(DEMO_START, DEMO_HEADING, DEMO_END)
    body = json.loads(opener.requests[0][0].data)
    recipe = json.loads(FOSSGIS_REQUEST.read_bytes())
    self.assertEqual(body, {k: v for k, v in recipe.items() if k != 'directions_options'} | {'units': 'kilometers'})
    self.assertEqual(body['costing'], 'auto')  # never a *_traffic costing (Stadia ToS 30.2.1)

  def test_one_request_a_second(self):
    router, opener = self.router()
    router(DEMO_START, None, DEMO_END)
    router(DEMO_START, None, DEMO_END)  # at once: waits out the second
    self.clock[0] += 5.
    router(DEMO_START, None, DEMO_END)
    self.assertEqual((len(opener.requests), self.sleeps), (3, [ph.HOSTED_SPACING_S]))

  def test_failures_are_loud_and_never_quote_the_url(self):
    error = json.dumps({'error_code': 442, 'error': 'No path could be found for input', 'status_code': 400}).encode()
    cases = [
      (urllib.error.HTTPError(STADIA_URL, 400, 'Bad Request', {}, io.BytesIO(error)),
       r'^Valhalla at api.stadiamaps.com: HTTP 400: No path could be found for input$'),
      (urllib.error.HTTPError(STADIA_URL, 429, 'Too Many Requests', {}, io.BytesIO(b'quota')), r'^Valhalla at api.stadiamaps.com: HTTP 429$'),
      (urllib.error.URLError(TimeoutError('timed out')), r'^Valhalla at api.stadiamaps.com unreachable: timed out$'),
      (TimeoutError('The read operation timed out'), r'unreachable: The read operation timed out$'),
      (ValueError(f"URL can't contain control characters. {STADIA_URL!r}"), r'urllib cannot use the URL$'),
      (b'<html>502 Bad Gateway</html>', r'not JSON'),
      (b'[]', r'JSON that is not an object'),
      (json.dumps({'error_code': 171, 'error': 'No suitable edges near location'}).encode(), r'api.stadiamaps.com: No suitable edges'),
      (json.dumps({'code': 'NoRoute', 'message': 'Impossible route between points'}).encode(), r'Impossible route between points'),
    ]
    for reply, message in cases:
      with self.subTest(message):
        router, _ = self.router(STADIA_URL, reply)
        with self.assertRaisesRegex(PhoneError, message) as caught:
          router(DEMO_START, None, DEMO_END)
        self.assertNotIn('SECRET', str(caught.exception))
        self.assertIsNone(caught.exception.__cause__)

  def test_url_and_user_agent_are_checked(self):
    for url in ('ftp://valhalla1.openstreetmap.de/route', 'valhalla1.openstreetmap.de/route', 'https:///route'):
      with self.assertRaisesRegex(PhoneError, 'http or https URL'):
        ph.HostedValhallaRouter(url)
    with self.assertRaisesRegex(PhoneError, 'User-Agent'):
      ph.HostedValhallaRouter(FOSSGIS_URL, user_agent=' ')
    router, opener = self.router(user_agent='TurnPilot/2.0 (bench)')
    router.check()
    self.assertEqual(opener.requests, [])  # checking sends nothing
    router(DEMO_START, None, DEMO_END)
    self.assertEqual(opener.requests[0][0].get_header('User-agent'), 'TurnPilot/2.0 (bench)')


class TestSshLink(PhoneCase):
  @staticmethod
  def device(argv, **kwargs):
    """The device, played by this machine: the remote command runs in a shell here, under this test's prefix."""
    assert argv[:5] == ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10'] and argv[5] == 'comma', argv
    return subprocess.run(['/bin/sh', '-c', argv[6]], **kwargs)

  def test_route_over_ssh(self):
    link = SshLink('comma', root=str(REPO), python=sys.executable, run=self.device)
    doc = load(DEMO_OSM)
    self.assertFalse(any('fixture-demo-osm' in arg for arg in link.argv()))  # the document goes on stdin only
    status = self.car.phone(link).send(doc)
    self.assertEqual((status['route']['id'], status['route']['state']), ('fixture-demo-osm', 'active'))
    self.assertEqual(link.get([ROUTE_KEY, 'NavigationEnabled']), {ROUTE_KEY: doc, 'NavigationEnabled': True})
    self.assertEqual(Params().get(PHONE_KEY)['link'], 'ssh')

  def test_ssh_failure_is_loud(self):
    def unreachable(argv, **kwargs):
      return subprocess.CompletedProcess(argv, 255, b'', b'ssh: connect to host comma port 22: Connection refused\n')
    with self.assertRaisesRegex(LinkError, 'exit 255: ssh: connect to host comma'):
      SshLink('comma', run=unreachable).get([STATUS_KEY])


class TestCommandLine(PhoneCase):
  def main(self, *argv: str) -> tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
      code = ph.main(list(argv))
    return code, out.getvalue(), err.getvalue()

  def test_route_from_fixture(self):
    with tempfile.TemporaryDirectory() as tmp:
      out = Path(tmp) / 'doc.json'
      self.assertEqual(self.main('route', '--from', 'fixture', str(DEMO_OSM), '--id', 'again', '--out', str(out))[0], 0)
      doc = json.loads(out.read_text())
      self.assertEqual(doc, {**load(DEMO_OSM), 'id': 'again'})
      code, text, _ = self.main('route', '--from', 'fixture', str(PLANO))
      self.assertEqual(code, 0)
      self.assertEqual(parse(json.loads(text)).gz, True)

  def test_route_from_valhalla(self):
    router = FakeRouter()
    with mock.patch.object(ph, 'ValhallaRouter', lambda region: router):
      code, text, err = self.main('--region', 'test', 'route', '--from', 'valhalla', '--origin', f'{DEMO_START[0]},{DEMO_START[1]},{DEMO_HEADING}',
                                  '--to', f'{DEMO_END[0]},{DEMO_END[1]},Office', '--parent', 'p-1')
    self.assertEqual(code, 0, err)
    doc = json.loads(text)
    self.assertEqual((doc['destination']['name'], doc['origin']['heading'], doc['parent']), ('Office', DEMO_HEADING, 'p-1'))
    self.assertEqual(router.calls, [(DEMO_START, DEMO_HEADING, DEMO_END, ())])
    self.assertEqual(self.main('route', '--from', 'valhalla', '--origin', '1,2')[0], 1)  # needs --region and --to

  def test_route_over_60kb_from_valhalla(self):
    router = FakeRouter(plano_response(pad='x' * 60_000))
    with mock.patch.object(ph, 'ValhallaRouter', lambda region: router):
      code, text, err = self.main('--region', 'test', 'route', '--from', 'valhalla', '--origin', '33.019764,-96.706563,270',
                                  '--to', '33.077948,-96.750111,Home', '--id', 'plano-cli')
    self.assertEqual(code, 0, err)
    sent = json.loads(text)
    self.assertEqual((list(sent), sent['id'], parse(sent).id), (['v', 'id', 'gz'], 'plano-cli', 'plano-cli'))

  def test_hosted_valhalla_from_the_command_line(self):
    opener = FakeOpener(FOSSGIS_RESPONSE.read_bytes())
    real = ph.HostedValhallaRouter
    self.enterContext(mock.patch.object(socket.socket, 'connect', side_effect=AssertionError('a test tried the network')))
    with mock.patch.object(ph, 'HostedValhallaRouter', lambda url, user_agent: real(url, user_agent, opener=opener)):
      code, text, err = self.main('--valhalla-url', FOSSGIS_URL, 'route', '--from', 'valhalla', '--origin',
                                  f'{DEMO_START[0]},{DEMO_START[1]},{DEMO_HEADING:.0f}', '--to', f'{DEMO_END[0]},{DEMO_END[1]},Executive Way')
      self.assertEqual(code, 0, err)
      self.assertEqual(opener.requests[0][0].data, FOSSGIS_REQUEST.read_bytes())
      self.assertEqual(parse(json.loads(text)).provider, 'valhalla_osrm')
      code, text, err = self.main('--valhalla-url', FOSSGIS_URL, 'setup')
      self.assertEqual(code, 0, err)
      self.assertEqual(len(opener.requests), 1)  # setup sends no request
      code, _, err = self.main('--valhalla-url', 'valhalla1.openstreetmap.de/route', 'status')
      self.assertEqual((code, err.strip()), (1, "phone.py: --valhalla-url must be an http or https URL, got one with scheme ''"))
    with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
      ph.main(['--region', 'indiana', '--valhalla-url', FOSSGIS_URL, 'status'])  # one router, never a fallback
    self.assertEqual(self.main('route', '--from', 'valhalla', '--origin', '1,2', '--to', '3,4')[2].strip(),
                     'phone.py: route --from valhalla needs --region or --valhalla-url, --origin and --to')

  def test_status_and_failures(self):
    code, text, _ = self.main('status', '--json')
    self.assertEqual((code, json.loads(text)['route']['state']), (0, 'idle'))
    code, text, err = self.main('--link', 'ble-inproc', '--wait', '0', 'send', str(DEMO_OSM))
    self.assertEqual((code, text.strip()), (0, 'sent (not confirmed: --wait 0)'), err)
    self.assertEqual(Params().get(ROUTE_KEY)['id'], 'fixture-demo-osm')
    self.assertEqual(Params().get(PHONE_KEY)['link'], 'ble')
    code, _, err = self.main('--link', 'ssh', 'status')
    self.assertEqual((code, err.strip()), (1, 'phone.py: --link ssh needs --host'))

  def test_expired_google_fixture_is_refused(self):
    with tempfile.TemporaryDirectory() as tmp:
      path = Path(tmp) / 'old.json'
      path.write_text(json.dumps({'raw': {}, 'doc': load(DEMO_OSM), 'expires': 'then', 'expires_ms': 1}))
      with self.assertRaisesRegex(PhoneError, 'expired'):
        ph.load_fixture(path)
      self.assertEqual(ph.load_fixture(path, now_ms=0), load(DEMO_OSM))


if __name__ == '__main__':
  unittest.main()
