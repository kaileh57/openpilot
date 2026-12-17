"""WP12: phone.py against the car's own code.

The contract tests (plan 3.1, WP12) send through the car's real BLE session stack: the Harness and Phone of
ble/tests/test_ble_session.py, paired with session.Engine over real Params, so the link framing and the 65,536-byte session
cap are exercised, not only Rpc.handle. navd runs in-process on a simulated clock (test_navd.Harness) and reads what BLE
wrote; the phone's sleep advances it. Everything runs under OpenpilotPrefix, with no network.
"""
import contextlib
import io
import json
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.system.ble import link as ble_link
from openpilot.tools.turnpilot import phone as ph
from openpilot.tools.turnpilot.phone import BleInprocLink, LinkError, LocalLink, NotTaken, Phone, PhoneError, SshLink, wrap
from openpilot.turnpilot.nav.link import DESTINATION_KEY, PHONE_KEY, ROUTE_KEY, STATUS_KEY
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.route_doc import MAX_DOC_BYTES, RouteDoc, doc_size, parse
from openpilot.turnpilot.nav.tests import mini_schema
from openpilot.turnpilot.nav.tests.test_navd import Harness as NavdHarness
from openpilot.turnpilot.nav.tests.test_route_doc import APP_V0, DEMO_OSM, PLANO, load

REPO = Path(__file__).resolve().parents[4]
BLE_JSON_MAX = ble_link.SESSION_CAP - BleInprocLink.RECORD_OVERHEAD  # 65,518 bytes of JSON in one message
DEMO_START = (32.749794, -117.194686)
DEMO_END = (32.875135, -117.209777)
DEMO_HEADING = 219.


def osrm_of_size(size: int) -> dict:
  """An unwrapped valhalla_osrm passthrough (shape 3) of exactly `size` bytes: the Plano route's first steps, padded."""
  doc = load(PLANO)
  doc.update(id=f'plano-{size}', provider='valhalla_osrm', pad='')
  while doc_size(doc) > size:
    doc['osrm']['steps'].pop()
  doc['pad'] = 'x' * (size - doc_size(doc))
  assert doc_size(doc) == size
  return doc


def demo_response() -> dict:
  """What Valhalla's format=osrm answer looks like, built from the demo route's steps."""
  return {'code': 'Ok', 'routes': [{'legs': [{'steps': load(DEMO_OSM)['osrm']['steps']}]}]}


class FakeRouter:
  def __init__(self, response: dict | None = None) -> None:
    self.calls: list[tuple] = []
    self.response = response or demo_response()

  def __call__(self, origin, heading, destination, exclude=()) -> dict:
    self.calls.append((origin, heading, destination, exclude))
    return json.loads(json.dumps(self.response))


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
