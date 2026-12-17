"""WP5: the navd process (navd.py, outputs.py, providers.py, link.py's status, mirror and expiry), in-process under
OpenpilotPrefix in the pattern of test_navigation.py, unless marked.

navd runs on a simulated clock: each tick feeds a real SubMaster through update_msgs(t, msgs), as test_position does, and a
recording PubMaster keeps every serialized message. Every status document navd writes is checked against status.v1.json.
"""
import itertools
import json
import math
import os
import subprocess
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.system.manager.process_config import managed_processes
from openpilot.turnpilot.intent import TP_INTENT
from openpilot.turnpilot.nav.adapters import encode_polyline
from openpilot.turnpilot.nav.link import ROUTE_KEY, STATUS_KEY, describe
from openpilot.turnpilot.nav.navd import FAULT_TICKS, MIGRATED_KEY, PUBLISHES, SUBSCRIBES, NavD
from openpilot.turnpilot.nav.outputs import (ALERT_PENDING_MAX_S, EVENT_IDS, MAX_MSG_BYTES, NAV_ROUTE_MAX_POINTS, RAW_SERVICE, Alert,
                                             AlertList, Counters, Guidance, join_parts)
from openpilot.turnpilot.nav.position import Position
from openpilot.turnpilot.nav.route_doc import PROVIDER, Reject, parse
from openpilot.turnpilot.nav.tests import mini_schema
from openpilot.turnpilot.nav.tests.test_position import car_state, gps_message
from openpilot.turnpilot.nav.tests.test_route_doc import DEMO_OSM, FIXTURES, ORIGIN, app_doc, gz, load

STATUS_SCHEMA = mini_schema.load('status.v1.json')
APP_V0 = FIXTURES / 'app_v0.json'
CLOCK = 1000.
DEMO_NAME = 'Executive Way'
EVENT_NAMES = {v: k for k, v in EVENT_IDS.items()}
LEGS_RIGHT = [(0, 300), (90, 300), (0, 300)]
LEGS_LEFT = [(0, 300), (270, 300), (0, 300)]
LONG_ROUTE_POINTS = 50_000
REPO = Path(__file__).resolve().parents[4]


class Recorder:
  """PubMaster stand-in that keeps every serialized message."""

  def __init__(self) -> None:
    self.sent: list[tuple[str, bytes]] = []

  def send(self, service: str, data: bytes) -> None:
    assert isinstance(data, bytes)
    self.sent.append((service, data))

  def messages(self, service: str) -> list:
    return [messaging.log_from_bytes(data) for s, data in self.sent if s == service]


class StubExecutor:
  """Stands in for WP7: arms the first maneuver after the start and lists its own alert, from the route it was given."""

  def __init__(self, route, profile, counters: Counters) -> None:
    self.route, self.profile, self.counters = route, profile, counters
    self.steps = 0

  def step(self, progress, sm, now: float) -> Guidance:
    self.steps += 1
    maneuver = self.route.maneuvers[1]
    counters = Counters(self.counters.pulse_seq + 1, self.counters.clear_seq, self.counters.lane_need_id + 1)
    return Guidance(counters=counters, desire=f'turn{maneuver.side.capitalize()}', maneuver_idx=1, maneuver_kind=maneuver.kind,
                    maneuver_side=maneuver.side, maneuver_distance=maneuver.s - progress.s, phase='armed', v_target=12.,
                    lane_need=maneuver.side, lane_stage='Waiting', alerts=(Alert('tpNavInfo', describe(maneuver)),))


class Stubs:
  def __init__(self) -> None:
    self.made: list[StubExecutor] = []

  def __call__(self, route, profile, counters) -> StubExecutor:
    self.made.append(StubExecutor(route, profile, counters))
    return self.made[-1]


def device_state(t: float, started: bool):
  msg = messaging.new_message('deviceState', valid=True)
  msg.deviceState.started = started
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def selfdrive_state(t: float):
  msg = messaging.new_message('selfdriveState', valid=True)
  msg.selfdriveState.enabled = True
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def model_v2(t: float, big: bool):
  msg = messaging.new_message('modelV2', valid=True)
  msg.modelV2.big = big
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def route_doc(route_id: str, legs=None, provider: str = 'valhalla_osrm', **envelope) -> dict:
  turns = ['Ahead', 'Left', 'Right'] if legs is LEGS_LEFT else None
  return app_doc(legs or LEGS_RIGHT, turns, id=route_id, provider=provider, **envelope)


def long_route() -> dict:
  """A gz document with LONG_ROUTE_POINTS points: north 1.1 m a point, zigzagging east and back 4.6 m every 10 points, so
  10,000 points survive the 1 m simplification and navRoute needs its window."""
  points = [(ORIGIN[0] + i * 1e-5, ORIGIN[1] + min(i % 10, 10 - i % 10) * 1e-5) for i in range(LONG_ROUTE_POINTS)]
  size = LONG_ROUTE_POINTS // 5
  lines = [points[max(k * size - 1, 0):(k + 1) * size] for k in range(5)]
  steps = [{'line': encode_polyline(line, 5), 'turn': 'Ahead', 'road': f'Road {k}'} for k, line in enumerate(lines)]
  return gz({'v': 1, 'id': 'long-route', 'provider': 'valhalla_osrm', 'precision': 5, 'route': {'seconds': 3600, 'steps': steps}})


class Harness:
  """navd on a simulated clock."""

  def __init__(self, test: unittest.TestCase, pm=None, **factories) -> None:
    self.test = test
    self.params = Params()
    self.sm = messaging.SubMaster(list(SUBSCRIBES))
    self.pm = pm or Recorder()
    self.t = CLOCK
    self.started = False
    self.speed = 10.  # m/s onroad
    self.selfdrive = True
    self.fix: tuple[float, float] | None = None
    self.extra: list = []
    self.navd = NavD(self.sm, self.pm, self.params, **factories)
    test.addCleanup(self.navd.close)

  def tick(self, n: int = 1, dt: float | None = None) -> None:
    for _ in range(n):
      self.t += dt if dt is not None else self.navd.period
      msgs = [device_state(self.t, self.started), car_state(self.t, self.speed if self.started else 0.), *self.extra]
      if self.selfdrive and self.started:
        msgs.append(selfdrive_state(self.t))
      if self.fix is not None:
        msgs.append(gps_message('gpsLocationExternal', self.t, *self.fix))
      self.sm.update_msgs(self.t, msgs)
      self.navd.tick(self.t)
      if self.navd.link.status.last is not None:
        mini_schema.validate(self.navd.link.status.last, STATUS_SCHEMA)

  def send(self, doc: dict) -> None:
    """Write the route param, then tick until navd has parsed and offered it."""
    self.params.put(ROUTE_KEY, doc, block=True)
    self.navd.next_poll = -math.inf  # the next tick polls
    self.tick()
    if self.navd.job is not None:
      self.navd.job.result()
    self.tick()
    self.test.assertIsNone(self.navd.job)

  def drive(self, seconds: float, dt: float = 0.05) -> None:
    self.started = True
    self.tick(round(seconds / dt), dt)

  @property
  def status(self) -> dict:
    return self.navd.link.status.last

  def intents(self) -> list:
    return [m.customReserved19 for m in self.pm.messages(TP_INTENT)]

  def alerts(self) -> list[tuple[str, str]]:
    """Every (event, text1) navd listed, in order, once each."""
    seen = []
    for intent in self.intents():
      for alert in intent.alerts:
        entry = (EVENT_NAMES[alert.event], alert.text1)
        if entry not in seen:
          seen.append(entry)
    return seen


class NavdCase(unittest.TestCase):
  def setUp(self):
    self.enterContext(OpenpilotPrefix())

  def harness(self, **factories) -> Harness:
    return Harness(self, **factories)


class TestProcess(NavdCase):
  def test_stock_navd_never_imported(self):
    code = "import sys, openpilot.turnpilot.nav.navd; assert 'openpilot.selfdrive.navigation.navd' not in sys.modules"
    result = subprocess.run([sys.executable, '-c', code], capture_output=True, cwd=REPO)
    self.assertEqual(result.returncode, 0, result.stderr.decode())

  def test_manager_runs_turnpilot_navd(self):
    navd = managed_processes['navd']
    self.assertEqual(navd.module, 'openpilot.turnpilot.nav.navd')
    params = Params()
    params.put_bool('NavigationEnabled', False, block=True)
    self.assertTrue(navd.should_run(False, params, None))  # unmigrated: runs once, offroad too, to migrate
    params.put_bool(MIGRATED_KEY, True, block=True)
    self.assertFalse(navd.should_run(True, params, None))
    params.put_bool('NavigationEnabled', True, block=True)
    self.assertTrue(navd.should_run(False, params, None))  # offroad, to acknowledge a route sent while parked

  def test_no_network_from_start_to_exit(self):
    with patch('requests.get', side_effect=AssertionError('navd made a network request')) as get:
      h = self.harness(executor_factory=Stubs())
      h.send(load(DEMO_OSM))
      lon, lat = h.navd.link.route.doc.path[0].tolist()
      h.fix = (lat, lon)
      h.drive(5.)
      h.send({'v': 1, 'cancel': True, 'id': 'fixture-demo-osm'})
      h.tick(3)
      h.started = False
      h.tick(3)
      h.navd.close()
    get.assert_not_called()

  def test_migration(self):
    params = Params()
    params.put_bool('NavigationEnabled', False, block=True)
    params.remove(MIGRATED_KEY)
    self.harness()
    self.assertTrue(params.get_bool('NavigationEnabled'))
    self.assertTrue(params.get_bool(MIGRATED_KEY))
    params.put_bool('NavigationEnabled', False, block=True)  # the user turns it off afterwards
    self.harness()
    self.assertFalse(params.get_bool('NavigationEnabled'))

  def test_injected_exception_faults_with_cause(self):
    class Failing(Position):
      fail = True

      def update(self, sm, t):
        if Failing.fail:
          raise RuntimeError('tracker exploded')
        return super().update(sm, t)

    h = self.harness(tracker_factory=Failing)
    h.send(load(DEMO_OSM))
    h.drive(0.05 * (FAULT_TICKS - 1))
    self.assertFalse(h.intents()[-1].fault)
    h.tick()
    intent = h.intents()[-1]
    self.assertTrue(intent.fault)
    self.assertIn('RuntimeError: tracker exploded', intent.faultCause)
    Failing.fail = False
    h.tick()
    self.assertFalse(h.intents()[-1].fault)
    self.assertEqual(h.intents()[-1].faultCause, '')

  def test_intent_counters_never_go_backwards(self):
    class Backwards(StubExecutor):
      def step(self, progress, sm, now):
        return Guidance(counters=Counters(self.counters.pulse_seq - 1))

    stubs = Stubs()
    h = self.harness(executor_factory=stubs)
    h.send(load(DEMO_OSM))
    h.drive(1.)  # past the resume prompt
    self.assertEqual(h.intents()[-1].pulseSeq, 1)
    h.navd.executor_factory = Backwards
    h.send(route_doc('next', parent='fixture-demo-osm'))
    h.drive(0.05 * FAULT_TICKS)
    self.assertTrue(h.intents()[-1].fault)
    self.assertIn('counters went backwards', h.intents()[-1].faultCause)
    self.assertEqual(h.intents()[-1].pulseSeq, 1)


class TestLongRoute(NavdCase):
  def test_long_route_no_abort(self):
    """In a subprocess: msgq aborts the process on a message over about 85 KB, so a clean exit is the test."""
    code = 'import sys; from openpilot.turnpilot.nav.tests.test_navd import long_route_run; sys.exit(long_route_run())'
    result = subprocess.run([sys.executable, '-c', code], capture_output=True, cwd=REPO, env=os.environ.copy(), timeout=300)
    self.assertEqual(result.returncode, 0, result.stdout.decode()[-2000:] + result.stderr.decode()[-2000:])
    self.assertIn('long route ok', result.stdout.decode())


def long_route_run() -> int:
  """navd over real msgq sockets with a LONG_ROUTE_POINTS route. Returns the exit code."""
  with OpenpilotPrefix():
    socks = {s: messaging.sub_sock(s, conflate=False, timeout=0) for s in PUBLISHES}
    pm = messaging.PubMaster(list(PUBLISHES))
    for sock in socks.values():
      messaging.drain_sock_raw(sock)  # a reader starts at its first receive
    test = unittest.TestCase()
    h = Harness(test, pm=pm)
    doc = long_route()
    assert len(json.dumps(doc)) < 60_000, len(json.dumps(doc))
    h.send(doc)
    route = h.navd.link.route
    assert route is not None and len(route.doc.path) == LONG_ROUTE_POINTS, h.status['route']
    assert len(route.prepared.path.points) > NAV_ROUTE_MAX_POINTS, len(route.prepared.path.points)
    received: dict[str, list[bytes]] = {s: [] for s in PUBLISHES}
    h.started = True
    for _ in range(len(route.prepared.parts) + 20):
      h.tick(dt=0.05)
      for service, sock in socks.items():
        received[service] += messaging.drain_sock_raw(sock)
    sizes = {s: max((len(d) for d in data), default=0) for s, data in received.items()}
    routes = [messaging.log_from_bytes(d).navRoute for d in received['navRoute']]
    raw = [messaging.log_from_bytes(d).customReservedRawData0 for d in received[RAW_SERVICE]]
    print('sizes', sizes, 'parts', len(raw), 'navRoute points', [len(r.coordinates) for r in routes])
    assert all(size < MAX_MSG_BYTES for size in sizes.values()), sizes
    assert routes and len(routes[0].coordinates) == NAV_ROUTE_MAX_POINTS, [len(r.coordinates) for r in routes]
    assert len(raw) == len(route.prepared.parts) > 1, len(raw)
    assert join_parts(list(raw)) == route.doc.compact()
    assert not h.navd.fault and h.navd.outputs.cause is None
    h.navd.close()
    print('long route ok')
  return 0


class TestRoutes(NavdCase):
  def test_offroad_acknowledgement(self):
    h = self.harness()
    h.tick()
    self.assertEqual(h.status['route'], {'id': None, 'state': 'idle', 'reason': None})
    h.send(load(DEMO_OSM))
    route = h.status['route']
    self.assertEqual((route['id'], route['state'], route['provider'], route['executable']),
                     ('fixture-demo-osm', 'active', 'fixture_osm', True))
    self.assertFalse(h.status['onroad'])
    self.assertEqual(h.status['exec_providers'], ['valhalla_osrm', 'fixture_osm', 'sim'])
    deadline = time.monotonic() + 5
    while Params().get(STATUS_KEY) != h.status and time.monotonic() < deadline:  # the write is non-blocking
      time.sleep(0.01)
    self.assertEqual(Params().get(STATUS_KEY), h.status)

  def test_reject_keeps_old_route(self):
    h = self.harness(executor_factory=Stubs())
    h.send(load(DEMO_OSM))
    h.drive(1.)
    h.send({'v': 9, 'id': 'future'})
    self.assertEqual((h.status['route']['state'], h.status['route']['reason']), ('rejected', 'version'))
    self.assertEqual(h.navd.link.current_id, 'fixture-demo-osm')
    h.tick(5)
    self.assertIn('tpNavSkip', [event for event, _ in h.alerts()])
    self.assertEqual(h.intents()[-1].routeId, 'fixture-demo-osm')
    self.assertEqual(h.intents()[-1].maneuverIdx, 1)  # still executing
    h.drive(11.)
    self.assertEqual((h.status['route']['id'], h.status['route']['state']), ('fixture-demo-osm', 'active'))

  def test_abandoned_id_refused(self):
    h = self.harness()
    h.send(load(DEMO_OSM))
    h.drive(0.5)
    h.navd.link.request_reroute('missedTurn', h.navd._context(h.t, True))
    again = load(DEMO_OSM)
    again['answers'] = 1
    h.send(again)
    self.assertEqual((h.status['route']['state'], h.status['route']['reason']), ('rejected', 'abandoned'))
    self.assertEqual(h.navd.link.state, 'rerouting')

  def test_expiry_on_monotonic_clock(self):
    now_ms = int(time.time() * 1000)  # noqa: TID251
    for offset_h in (-2, 2):
      with self.subTest(created_offset_h=offset_h):
        h = self.harness()
        doc = load(DEMO_OSM)
        doc['created_ms'] = now_ms + offset_h * 3_600_000
        h.send(doc)
        received = h.t
        h.tick(dt=1799. - (h.t - received))
        self.assertEqual(h.status['route']['state'], 'active')
        h.tick(dt=1.5)
        self.assertEqual((h.status['route']['state'], h.status['route']['reason']), ('ended', 'expired'))
        self.assertIsNone(h.params.get(ROUTE_KEY))
        self.assertIsNone(h.params.get('NavDestination'))

  def test_activity_postpones_expiry(self):
    h = self.harness()
    h.send(load(DEMO_OSM))
    h.tick(dt=1700.)
    h.drive(60., dt=0.5)
    h.started = False
    h.tick(dt=1790.)
    self.assertEqual(h.navd.link.current_id, 'fixture-demo-osm')  # the drive (GPS lost without fixes) was activity
    h.tick(dt=11.)
    self.assertEqual(h.status['route']['reason'], 'expired')

  def test_park_and_resume(self):
    stubs = Stubs()
    h = self.harness(executor_factory=stubs)
    h.send(load(DEMO_OSM))
    h.started, h.selfdrive = True, False  # selfdrived starts a moment after navd
    h.tick(10, dt=0.05)
    self.assertFalse(any(i.alerts for i in h.intents()))
    self.assertEqual(stubs.made[0].steps, 0)
    h.selfdrive = True
    h.tick(30, dt=0.05)
    intents = h.intents()
    first_prompt = next(k for k, i in enumerate(intents) if any(a.text1 == f'Resuming route to {DEMO_NAME}' for a in i.alerts))
    first_armed = next(k for k, i in enumerate(intents) if i.phase == 'armed')
    self.assertLess(first_prompt, first_armed)
    self.assertGreaterEqual(first_armed - first_prompt, 3)  # listed at least 3 ticks before anything arms
    self.assertEqual(EVENT_NAMES[intents[first_prompt].alerts[0].event], 'tpNavPrompt')
    self.assertEqual(intents[-1].state, 'active')
    executor_alert = ('tpNavInfo', describe(stubs.made[0].route.maneuvers[1]))
    self.assertIn(executor_alert, h.alerts())  # the executor's own alerts are listed too


class TestProfile(NavdCase):
  def test_model_prompts(self):
    h = self.harness(executor_factory=Stubs())
    h.send(load(DEMO_OSM))
    h.extra = [model_v2(h.t, big=False)]
    h.drive(2.)
    self.assertEqual([text for _, text in h.alerts()].count('Turn timing not calibrated for this model'), 1)
    self.assertNotIn('Model changed: turn timing not calibrated', [text for _, text in h.alerts()])
    h.extra = [model_v2(h.t, big=True)]  # a fallback the other way, or the big model loading late
    h.drive(1.)
    self.assertIn(('tpNavPrompt', 'Model changed: turn timing not calibrated'), h.alerts())
    self.assertTrue(h.navd.profiles.big)


class TestNavDestination(NavdCase):
  def onroad(self) -> Harness:
    h = self.harness()
    h.send(load(DEMO_OSM))
    self.assertEqual(h.params.get('NavDestination'), {'tpRouteId': 'fixture-demo-osm'})
    h.drive(10., dt=0.5)
    return h

  def test_mirror_holds_only_route_id(self):
    h = self.onroad()
    raw = Path(h.params.get_param_path('NavDestination')).read_bytes()
    self.assertEqual(json.loads(raw), {'tpRouteId': 'fixture-demo-osm'})
    destination = h.navd.link.route.doc.destination
    for number in (destination.lat, destination.lon):
      self.assertNotIn(f'{number:.3f}'.encode(), raw)

  def chestnut_cycle(self, removal_first: bool, retry: bool) -> Harness:
    """modeld asks for an onroad cycle (or, without retry, the driver turns the car off and on); the manager sees started
    fall, clears the offroad keys, then writes IsOffroad."""
    h = self.onroad()
    h.params.put_bool('ChestnutRetry', retry, block=True)
    h.tick(dt=0.5)
    if removal_first:  # navd polls the removal a tick before its deviceState shows started falling
      h.params.remove('NavDestination')
      h.tick(dt=0.5)
      h.started = False
      h.params.put_bool('IsOffroad', True, block=True)
    else:  # the removal and the falling deviceState in the same tick
      h.started = False
      h.params.remove('NavDestination')
      h.params.put_bool('IsOffroad', True, block=True)
    h.tick(dt=0.5)
    h.tick(2, dt=0.5)
    h.started = True
    h.params.put_bool('IsOffroad', False, block=True)
    h.tick(10, dt=0.5)
    return h

  def test_chestnut_cycle_keeps_route(self):
    for removal_first, retry in itertools.product((True, False), (True, False)):
      with self.subTest(removal_first=removal_first, retry=retry):
        h = self.chestnut_cycle(removal_first, retry)
        self.assertEqual((h.navd.link.current_id, h.navd.link.state), ('fixture-demo-osm', 'active'))
        self.assertEqual(h.params.get('NavDestination'), {'tpRouteId': 'fixture-demo-osm'})
        self.assertNotIn(('tpNavInfo', 'Route cancelled'), h.alerts())
        self.assertIsNotNone(h.params.get(ROUTE_KEY))

  def test_removal_while_started_cancels(self):
    h = self.onroad()
    h.params.remove('NavDestination')  # athena clearNavDestination
    h.tick(5, dt=0.5)
    self.assertEqual(h.navd.link.current_id, 'fixture-demo-osm')  # 2.5 s: still waiting
    h.tick(2, dt=0.5)
    self.assertEqual((h.status['route']['state'], h.status['route']['reason']), ('ended', 'clearNavDestination'))
    self.assertIn(('tpNavInfo', 'Route cancelled'), h.alerts())
    self.assertIsNone(h.params.get(ROUTE_KEY))
    self.assertIsNone(h.params.get('NavDestination'))


class TestProviderGate(NavdCase):
  def gated_docs(self) -> list[dict]:
    v0 = load(APP_V0)
    return [route_doc('g-routes', provider='google_routes_v2'), route_doc('g-fixture', provider='fixture_google'), v0]

  def assert_nothing_executed(self, h: Harness, stubs: Stubs) -> None:
    self.assertEqual(h.pm.messages('navRoute'), [])
    self.assertEqual(h.pm.messages(RAW_SERVICE), [])
    self.assertEqual(stubs.made, [])
    for instruction in h.pm.messages('navInstruction'):
      self.assertFalse(instruction.valid)
      self.assertEqual(instruction.navInstruction.maneuverPrimaryText, '')
    self.assertTrue(all(i.maneuverIdx == -1 and i.desire == 'none' for i in h.intents()))

  def test_gate_closed(self):
    skip = ('tpNavSkip', Reject(PROVIDER).text)
    for doc in self.gated_docs():
      with self.subTest(provider=doc.get('provider', 'v0')):
        stubs = Stubs()
        h = self.harness(executor_factory=stubs)
        h.send(doc)
        route = h.status['route']
        self.assertEqual((route['state'], route['reason'], route['executable']), ('held', 'provider', False))
        h.drive(1.)  # the onroad transition
        self.assertEqual((h.status['route']['state'], h.status['route']['reason']), ('rejected', 'provider'))
        self.assertIn(skip, h.alerts())
        self.assert_nothing_executed(h, stubs)

        h.params.remove(ROUTE_KEY)
        onroad = self.harness(executor_factory=stubs)
        onroad.drive(1.)
        onroad.send(doc)
        self.assertEqual((onroad.status['route']['state'], onroad.status['route']['reason']), ('rejected', 'provider'))
        onroad.tick(3)
        self.assertIn(skip, onroad.alerts())
        self.assert_nothing_executed(onroad, stubs)

  def test_provider_gate_open_withholds(self):
    self.enterContext(patch('openpilot.turnpilot.nav.providers.ALLOW_GOOGLE_ROUTES', True))
    for doc in self.gated_docs():
      with self.subTest(provider=doc.get('provider', 'v0')):
        steps = doc['route']['steps'] if 'route' in doc else doc['steps']
        names = {step['road'] for step in steps} | {step['spoken'] for step in steps if 'spoken' in step}
        stubs = Stubs()
        h = self.harness(executor_factory=stubs)
        h.send(doc)  # offroad: parked, then resumed
        self.assertTrue(h.status['route']['executable'])
        h.drive(2.)
        self.assertEqual(len(stubs.made), 1)
        self.assertGreater(len(stubs.made[0].route.maneuvers), 1)
        self.assertGreater(stubs.made[0].steps, 0)
        self.assertIn(('tpNavPrompt', 'Resuming route to destination'), h.alerts())
        h.send(route_doc('replacement', legs=LEGS_LEFT, provider='google_routes_v2', parent=h.navd.link.current_id))
        h.drive(2.)
        self.assertEqual(h.navd.link.current_id, 'replacement')
        self.assertIn(('tpNavPrompt', 'New route: Turn left'), h.alerts())
        intent = h.intents()[-1]
        self.assertEqual((intent.maneuverIdx, intent.phase, intent.vTarget), (1, 'armed', 12.))
        self.assertEqual(h.pm.messages('navRoute'), [])
        self.assertEqual(h.pm.messages(RAW_SERVICE), [])
        instructions = h.pm.messages('navInstruction')
        self.assertTrue(instructions)
        self.assertTrue(all(m.navInstruction.maneuverPrimaryText == '' and m.navInstruction.maneuverSecondaryText == ''
                            for m in instructions))
        texts = ' '.join(f'{t1}' for _, t1 in h.alerts()) + json.dumps(h.status)
        for name in names | {'Road 1', 'Road 2'}:
          self.assertNotIn(name, texts)

        h.params.remove(ROUTE_KEY)
        onroad = self.harness(executor_factory=Stubs())
        onroad.drive(1.)
        onroad.send(doc)  # arriving onroad
        onroad.drive(1.)
        self.assertEqual(onroad.status['route']['state'], 'active')
        self.assertGreater(onroad.navd.executor_factory.made[0].steps, 0)
        self.assertEqual(onroad.intents()[-1].maneuverIdx, 1)
        self.assertEqual(onroad.pm.messages('navRoute') + onroad.pm.messages(RAW_SERVICE), [])
        self.assertTrue(all(m.navInstruction.maneuverPrimaryText == '' for m in onroad.pm.messages('navInstruction')))
        texts = ' '.join(f'{t1}' for _, t1 in onroad.alerts())
        self.assertIn('Route accepted', texts)
        for name in names:
          self.assertNotIn(name, texts)


class TestAlertList(unittest.TestCase):
  def run_list(self, alerts: AlertList, raises: dict[int, list[Alert]], ticks: int, relayed_from: int = 0) -> list[list[str]]:
    listed = []
    for k in range(ticks):
      now = k * 0.05
      for alert in raises.get(k, []):
        alerts.raise_alert(alert, now)
      listed.append([a.text1 for a in alerts.listed(now, k >= relayed_from)])
    return listed

  def test_one_tick_raise_is_listed_half_a_second(self):
    listed = self.run_list(AlertList(), {0: [Alert('tpNavInfo', 'Rerouting')]}, 20)
    self.assertEqual(sum(1 for texts in listed if texts == ['Rerouting']), 11)
    self.assertEqual(listed[-1], [])

  def test_second_alert_for_an_event_waits_its_turn(self):
    a, b = Alert('tpNavPrompt', 'Signal left'), Alert('tpNavPrompt', 'New route: Turn left')
    raises = {k: [a] for k in range(40)}  # the executor repeats its prompt every tick
    raises[2] = [a, b]
    listed = self.run_list(AlertList(), raises, 40)
    b_ticks = [k for k, texts in enumerate(listed) if texts == [b.text1]]
    self.assertGreaterEqual(len(b_ticks), 3)
    self.assertTrue(all(texts in ([a.text1], [b.text1]) for texts in listed))  # one entry per event

  def test_alerts_wait_for_selfdrived(self):
    listed = self.run_list(AlertList(), {0: [Alert('tpNavPrompt', 'Resuming route to destination')]}, 40, relayed_from=30)
    self.assertEqual(listed[:30], [[]] * 30)
    self.assertEqual(listed[30], ['Resuming route to destination'])
    dropped = self.run_list(AlertList(), {0: [Alert('tpNavInfo', 'Route accepted')]}, 2)
    self.assertEqual(dropped, [['Route accepted']] * 2)
    alerts = AlertList()
    alerts.raise_alert(Alert('tpNavInfo', 'Route accepted'), 0.)
    alerts.listed(ALERT_PENDING_MAX_S + 1., False)
    self.assertEqual(alerts.listed(ALERT_PENDING_MAX_S + 2., True), [])


class TestOutputs(NavdCase):
  def test_worker_failure_is_loud(self):
    h = self.harness()
    with patch('openpilot.turnpilot.nav.navd.prepare', side_effect=ValueError('parser bug')):
      h.started = True
      h.send(load(DEMO_OSM))
    self.assertEqual((h.status['route']['state'], h.status['route']['reason']), ('rejected', 'error'))
    h.tick(3)
    self.assertIn(('tpNavSkip', 'Route not usable: navd error'), h.alerts())

  def test_demo_route_outputs(self):
    h = self.harness()
    h.send(load(DEMO_OSM))
    lon, lat = h.navd.link.route.doc.path[0].tolist()
    h.fix, h.speed = (lat, lon), 0.  # waiting at the start
    h.drive(12.)
    routes = h.pm.messages('navRoute')
    self.assertGreaterEqual(len(routes), 2)  # on change and every 10 s
    self.assertEqual(len({tuple((c.latitude, c.longitude) for c in m.navRoute.coordinates) for m in routes}), 1)  # identical
    raw = [m.customReservedRawData0 for m in h.pm.messages(RAW_SERVICE)]
    self.assertEqual(join_parts(raw), parse(load(DEMO_OSM)).compact())
    instructions = h.pm.messages('navInstruction')
    self.assertTrue(10 <= len(instructions) <= 14)  # 1 Hz
    last = instructions[-1].navInstruction
    self.assertGreater(len(last.allManeuvers), 1)
    self.assertNotEqual(last.maneuverPrimaryText, '')
    intent = h.intents()[-1]
    self.assertEqual((intent.version, intent.routeId, intent.vTarget, intent.state), (1, 'fixture-demo-osm', 255., 'active'))
    for service, data in h.pm.sent:
      self.assertLess(len(data), MAX_MSG_BYTES, service)

  def test_oversized_message_refused_and_faults(self):
    h = self.harness()
    with patch('openpilot.turnpilot.nav.outputs.MAX_MSG_BYTES', 100):
      h.send(load(DEMO_OSM))
      h.drive(0.05 * FAULT_TICKS)
    self.assertEqual(h.pm.messages('navRoute'), [])
    self.assertTrue(h.navd.fault)
    self.assertEqual(h.navd.cause, 'msgSize')
    h.drive(0.05)
    self.assertTrue(h.navd.fault)  # the refused route is retried, and refused, every tick


if __name__ == "__main__":
  unittest.main()
