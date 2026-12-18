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
import threading
import time
import unittest
from dataclasses import replace
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import patch

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.system.manager.process_config import managed_processes
from openpilot.turnpilot.events import ALERT_DURATION
from openpilot.turnpilot.intent import NO_CAP, TP_INTENT
from openpilot.turnpilot.nav import navd as navd_module, tuning
from openpilot.turnpilot.nav.adapters import POINTS_MAX, encode_polyline
from openpilot.turnpilot.nav.link import REJECT_SHOW_S, REPEATED_REROUTES, REROUTE_CAP, ROUTE_KEY, STATUS_KEY, describe
from openpilot.turnpilot.nav.navd import (FAULT_TICKS, MIGRATED_KEY, MODEL_STATUS_KEY, NO_PROFILE, NOTICE_WAIT_MAX_S, PUBLISHES,
                                          SUBSCRIBES, NavD)
from openpilot.turnpilot.nav.executor import ARRIVING
from openpilot.turnpilot.nav.outputs import (ALERT_PENDING_MAX_S, CHIME_MARGIN_S, EVENT_IDS, MAX_MSG_BYTES, NAV_ROUTE_MAX_POINTS,
                                             RAW_SERVICE, Alert, AlertList, Counters, Guidance, Reroute, join_parts)
from openpilot.turnpilot.nav.position import Position
from openpilot.turnpilot.nav.resume import RES_TEXT
from openpilot.turnpilot.nav.route_doc import PROVIDER, Reject, parse
from openpilot.turnpilot.nav.tests import mini_schema
from openpilot.turnpilot.nav.tests.test_position import car_state, gps_message
from openpilot.turnpilot.nav.tests.test_route_doc import DEMO_OSM, FIXTURES, ORIGIN, app_doc, gz, load
from openpilot.turnpilot.tests.test_nav_speed import Bench, EventNameSP

STATUS_SCHEMA = mini_schema.load('status.v1.json')
APP_V0 = FIXTURES / 'app_v0.json'
CLOCK = 1000.
DEMO_NAME = 'Executive Way'
EVENT_NAMES = {v: k for k, v in EVENT_IDS.items()}
LEGS_RIGHT = [(0, 300), (90, 300), (0, 300)]
LEGS_LEFT = [(0, 300), (270, 300), (0, 300)]
LONG_ROUTE_POINTS = POINTS_MAX - 5  # five lines, each repeating the last point of the one before: within POINTS_MAX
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
  """A gz document with LONG_ROUTE_POINTS points: north 2.2 m a point, zigzagging east and back 47 m every 10 points, so
  about 10,000 points survive the 1 m simplification and navRoute needs its window, and RawData0 needs two parts."""
  points = [(ORIGIN[0] + i * 2e-5, ORIGIN[1] + min(i % 10, 10 - i % 10) * 1e-4) for i in range(LONG_ROUTE_POINTS)]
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
      self.navd.job.exception()  # waits; a parse that raised fails the next tick, as in navd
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
    self.assertEqual(h.status['route'], {'id': None, 'state': 'idle', 'reason': None, 'running': None, 'waiting': None, 'turns': 'driver'})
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

  def test_refused_document_does_not_replace_the_route_at_restart(self):
    """Item 6: a document the link refuses leaves the route param holding the route it keeps, so navd restarted within the
    boot (navigation switched off and on) loads that route again, and not the refused document. Restarted once status has
    stopped showing the refusal (REJECT_SHOW_S), it keeps the route's receipt time too. Within that window status names the
    refused document, so the restarted navd counts the route as received at the restart."""
    refused = ({'v': 9, 'id': 'future'}, route_doc('stranger'), route_doc('stale', answers=3),
               {'v': 1, 'cancel': True, 'id': 'other'})
    for doc, wait in itertools.product(refused, (1., REJECT_SHOW_S + 1.)):
      with self.subTest(refused=doc['id'], wait=wait):
        Params().remove(STATUS_KEY)  # the subtests share one params directory
        h = self.harness(executor_factory=Stubs())
        h.send(load(DEMO_OSM))
        received = h.status['route']['received_mono']
        h.drive(1.)
        h.send(doc)
        self.assertEqual(h.navd.link.current_id, 'fixture-demo-osm')
        self.assertEqual(h.params.get(ROUTE_KEY), load(DEMO_OSM))
        h.drive(wait)
        self.assertIsNone(h.navd.job)  # navd does not parse its own write
        h.navd.close()
        deadline = time.monotonic() + 5
        while Params().get(STATUS_KEY) != h.status and time.monotonic() < deadline:  # the status write is non-blocking
          time.sleep(0.01)
        again = self.harness(executor_factory=Stubs())
        again.t, again.started = h.t, True
        again.tick()  # reads the route param
        if again.navd.job is not None:
          again.navd.job.result()
        again.drive(1.)
        again.navd.close()
        self.assertEqual((again.status['route']['id'], again.status['route']['state']), ('fixture-demo-osm', 'active'))
        if wait > REJECT_SHOW_S:
          self.assertEqual(again.status['route']['received_mono'], received)

  def test_newer_document_is_not_overwritten(self):
    """The phone writes again while navd parses the refused document: the newer document stays, and gets its turn."""
    h = self.harness(executor_factory=Stubs())
    h.send(load(DEMO_OSM))
    h.drive(1.)
    parse = navd_module.prepare

    def phone_writes_meanwhile(raw, pose):
      h.params.put(ROUTE_KEY, route_doc('next', parent='fixture-demo-osm'), block=True)
      return parse(raw, pose)

    with patch.object(navd_module, 'prepare', phone_writes_meanwhile):
      h.send({'v': 9, 'id': 'future'})
    self.assertEqual(h.status['route']['reason'], 'version')
    self.assertEqual(h.params.get(ROUTE_KEY)['id'], 'next')
    h.navd.next_poll = -math.inf
    h.tick()
    if h.navd.job is not None:
      h.navd.job.result()
    h.tick()
    self.assertEqual(h.navd.link.current_id, 'next')

  def test_abandoned_route_is_not_put_back(self):
    """After a reroute request the abandoned route is not written back: a restart would run it again."""
    h = self.harness()
    h.send(load(DEMO_OSM))
    h.drive(0.5)
    h.navd.link.request_reroute('missedTurn', h.navd._context(h.t, True))
    h.send({'v': 9, 'id': 'future'})
    self.assertEqual(h.params.get(ROUTE_KEY), {'v': 9, 'id': 'future'})

  def test_document_navd_failed_on_does_not_replace_the_route(self):
    """A document whose parse raised (a navd bug) is put back the same way."""
    h = self.harness(executor_factory=Stubs())
    h.send(load(DEMO_OSM))
    h.drive(1.)
    with patch.object(navd_module, 'prepare', side_effect=RuntimeError('parse bug')):
      h.send(route_doc('broken'))
    h.tick()  # the tick that collected the failed parse raised before writing status
    self.assertEqual((h.status['route']['state'], h.status['route']['reason']), ('rejected', 'error'))
    self.assertEqual(h.params.get(ROUTE_KEY), load(DEMO_OSM))
    self.assertEqual(h.navd.link.current_id, 'fixture-demo-osm')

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
        doc['id'] = f'expiry{offset_h:+d}h'  # an expired route stays refused for the manager session: each case its own id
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
    # notices wait for a screen free of TurnPilot alerts, NOTICE_WAIT_MAX_S at most: the stub executor's alert is sustained
    h.drive(NOTICE_WAIT_MAX_S + 1.)
    self.assertEqual([text for _, text in h.alerts()].count('Turn timing not calibrated for this model'), 1)
    self.assertNotIn('Model changed: turn timing not calibrated', [text for _, text in h.alerts()])
    h.extra = [model_v2(h.t, big=True)]  # a fallback the other way, or the big model loading late
    h.drive(NOTICE_WAIT_MAX_S + 1.)
    self.assertIn(('tpNavInfo', 'Model changed: turn timing not calibrated'), h.alerts())  # a notice (K9)
    self.assertTrue(h.navd.profiles.big)

  def test_unreadable_profile_hands_back(self):
    """No turn timing profile loaded when navd started (provisional.json, or the running model's measured profile, broken),
    and a route sent mid-drive. navd does not fault, so every alert shows navd's own text, builds no executor (no desire,
    no cap, as with no route), and still shows the route. The driver hears a tpNavHandback that names the cause once per
    route and per drive, each on a screen free of other TurnPilot alerts such as the link's "Route accepted", and
    status.alert names the cause for the phone."""
    stubs = Stubs()
    broken = tuning.ProfileError('provisional.json: schema must be 1, got 2')
    with patch.object(navd_module.tuning, 'ProfileTracker', side_effect=broken), patch.object(navd_module.cloudlog, 'exception'):
      h = self.harness(executor_factory=stubs)
    self.assertIsNone(h.navd.profiles)
    h.drive(2.)
    start = len(h.intents())
    statuses = []
    with patch.object(navd_module.cloudlog, 'error') as error:
      h.send(route_doc('first'))  # onroad: mid-drive
      h.drive(8.)
      statuses.append(h.status)
      h.send(route_doc('second', parent='first'))  # a new route from the phone
      h.drive(8.)
      statuses.append(h.status)
      h.started = False
      h.tick(20)  # parked
      h.drive(8.)  # the next drive resumes the stored route
      statuses.append(h.status)
    intents = h.intents()[start:]
    self.assertFalse(any(i.fault for i in intents))
    self.assertEqual(stubs.made, [])
    self.assertTrue(all(i.vTarget == NO_CAP and str(i.desire) == 'none' and str(i.phase) == 'pending' for i in intents))
    self.assertGreater(len(h.pm.messages('navRoute')), 0)  # the route is still drawn
    listed = runs([[f'{EVENT_NAMES[a.event]}: {a.text1}' for a in i.alerts] for i in intents])
    handback = f'tpNavHandback: {NO_PROFILE.text1}'
    starts = [first for text, first, _ in listed if text == handback]
    self.assertEqual(len(starts), 3, listed)  # once per route and drive
    self.assertIn('tpNavInfo: Route accepted', [text for text, _, _ in listed])
    for start_s in starts:  # never listed together with another TurnPilot alert, which could hide it and its chime
      for text, first, last in listed:
        if text != handback and first <= start_s:
          self.assertGreaterEqual(start_s + 1e-9, max(first + ALERT_DURATION, last) + CHIME_MARGIN_S, f'listed under {text!r}')
    for status, route_id in zip(statuses, ('first', 'second', 'second'), strict=True):
      self.assertEqual((status['route']['id'], status['route']['state']), (route_id, 'active'))
      self.assertEqual(status['alert'], {'event': 'tpNavHandback', 'text': NO_PROFILE.text1})
    logged = [call.args[0] for call in error.call_args_list if 'no turn timing profile' in call.args[0]]
    self.assertEqual(len(logged), 3)
    self.assertTrue(all('schema must be 1, got 2' in line for line in logged))


SKIPPED = Alert('tpNavSkip', 'Turn skipped: too fast')
TAKE_IT = Alert('tpNavHandback', 'Turn ahead: you take it')


class Scripted:
  """An executor factory. The first route's executor returns, at each scripted step (counted from 1), those Guidance fields;
  every other step, and every later route's executor, returns plain guidance."""

  def __init__(self, script: dict[int, dict]) -> None:
    self.script, self.made = script, 0

  def __call__(self, route, profile, counters):
    self.made += 1
    script, state = (self.script if self.made == 1 else {}), {'steps': 0}

    def step(progress, sm, now: float) -> Guidance:
      state['steps'] += 1
      return Guidance(counters=counters, **script.get(state['steps'], {}))
    return type('ScriptedExecutor', (), {'step': staticmethod(step)})()


class TestStatusAlert(NavdCase):
  """status.alert carries the executor's skips and handbacks as well as the link's own alerts, so the phone can say why the
  car rerouted or handed a turn back. Prompts and notices stay off it, and the driver hears each alert once."""

  def drive(self, script: dict[int, dict], ticks: int, at: dict | None = None) -> tuple[Harness, list[dict]]:
    """Follow route 'A' from its start for `ticks` ticks; `at` maps a tick to a document sent after it. Returns every status
    written meanwhile."""
    h = self.harness(executor_factory=Scripted(script))
    h.send(route_doc('A'))
    lon, lat = h.navd.link.route.doc.path[0].tolist()
    h.fix = (lat, lon)
    h.started = True
    statuses: list[dict] = []

    def record() -> None:
      if h.status is not None and (not statuses or statuses[-1] is not h.status):
        statuses.append(h.status)
    for k in range(1, ticks + 1):
      h.tick()
      record()
      if at and k in at:
        h.send(at[k])  # waits for the parse, so the link has the document on the next tick
        record()
    return h, statuses

  def test_skip_text_reaches_status(self):
    """A turn skipped as too fast, with its reroute: the status that opens the request names the skip, not "Rerouting"."""
    h, statuses = self.drive({30: {'alerts': (SKIPPED,), 'reroute': Reroute('skippedTurn', 1)}}, 80)
    rerouting = [s for s in statuses if s['route']['state'] == 'rerouting']
    self.assertTrue(rerouting)
    self.assertEqual(rerouting[0]['alert'], {'event': 'tpNavSkip', 'text': SKIPPED.text1})
    self.assertEqual((rerouting[0]['request']['reason'], rerouting[0]['route']['reason']), ('skippedTurn', 'skippedTurn'))
    listed = [{(EVENT_NAMES[a.event], a.text1) for a in i.alerts} for i in h.intents()]
    skip = ('tpNavSkip', SKIPPED.text1)
    self.assertEqual(sum(skip in now and skip not in before for before, now in itertools.pairwise([set(), *listed])), 1)  # once
    self.assertIn(('tpNavInfo', 'Rerouting'), h.alerts())  # the link's own alert still reaches the driver

  def test_only_skips_and_handbacks_once_each(self):
    """A handback the executor raises on several ticks in a row is one status change; a prompt and a notice never are."""
    prompt, notice = Alert('tpNavPrompt', 'Right turn ahead'), Alert('tpNavInfo', 'Navigation resumed')
    script = {40: {'alerts': (prompt,)}, 60: {'alerts': (notice,)}, **{k: {'alerts': (TAKE_IT,)} for k in range(80, 86)}}
    h, statuses = self.drive(script, 120)
    alerts = [s['alert'] for s in statuses]
    self.assertIn({'event': 'tpNavHandback', 'text': TAKE_IT.text1}, alerts)
    self.assertFalse({prompt.text1, notice.text1} & {a['text'] for a in alerts if a is not None})
    self.assertEqual(sum(a is not None and a['text'] == TAKE_IT.text1 and (b is None or b['text'] != TAKE_IT.text1)
                         for b, a in itertools.pairwise([None, *alerts])), 1)
    self.assertEqual(h.navd.link.alert_seq, 2)  # "Route accepted", then the handback once

  def test_old_route_skip_stays_off_a_released_replacement(self):
    """The old route's executor skips on the tick the link releases a replacement it held for a committed turn: the status
    describes the replacement, so the old route's skip is not written into it. The driver still hears the skip."""
    script = {k: {'committed': True} for k in range(1, 50)}
    script[50] = {'alerts': (SKIPPED,), 'reroute': Reroute('skippedTurn', 1)}
    h, statuses = self.drive(script, 90, at={20: route_doc('B', parent='A')})
    self.assertIn('replace_pending', [s['route']['state'] for s in statuses])
    self.assertEqual(h.status['route']['id'], 'B')
    self.assertNotIn({'event': 'tpNavSkip', 'text': SKIPPED.text1}, [s['alert'] for s in statuses])
    self.assertIn(('tpNavSkip', SKIPPED.text1), h.alerts())

  def test_link_handback_of_the_tick_stands(self):
    """A skip that is the third reroute within 2 km: the link ends navigation on that tick, and its own handback, not the
    skip, is what status.alert says. The driver hears both."""
    h, _ = self.drive({}, 1)
    h.navd.link.marks = [h.navd.odometer] * (REROUTE_CAP - 1)  # two reroutes just before
    h.navd.executor.step = lambda progress, sm, now: Guidance(counters=h.navd.counters, alerts=(SKIPPED,),
                                                              reroute=Reroute('skippedTurn', 1))
    h.tick(40)
    self.assertEqual((h.status['route']['state'], h.status['route']['reason']), ('ended', 'repeatedReroutes'))
    self.assertEqual(h.status['alert'], {'event': 'tpNavHandback', 'text': REPEATED_REROUTES.text1})
    self.assertTrue({('tpNavSkip', SKIPPED.text1), ('tpNavHandback', REPEATED_REROUTES.text1)} <= set(h.alerts()))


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
        onroad.drive(3.5)  # "Route accepted" waits for the stub executor's own tpNavInfo alert to leave the screen
        self.assertEqual(onroad.status['route']['state'], 'active')
        self.assertGreater(onroad.navd.executor_factory.made[0].steps, 0)
        self.assertEqual(onroad.intents()[-1].maneuverIdx, 1)
        self.assertEqual(onroad.pm.messages('navRoute') + onroad.pm.messages(RAW_SERVICE), [])
        self.assertTrue(all(m.navInstruction.maneuverPrimaryText == '' for m in onroad.pm.messages('navInstruction')))
        texts = ' '.join(f'{t1}' for _, t1 in onroad.alerts())
        self.assertIn('Route accepted', texts)
        for name in names:
          self.assertNotIn(name, texts)


def runs(listed: list[list[str]], dt: float = 0.05) -> list[tuple[str, float, float]]:
  """(text, first, last listed time) for each run of one event's listing, in order."""
  out: list[tuple[str, float, float]] = []
  for k, texts in enumerate(listed):
    for text in texts:
      if out and out[-1][0] == text and abs(out[-1][2] - (k - 1) * dt) < 1e-9:
        out[-1] = (text, out[-1][1], k * dt)
      else:
        out.append((text, k * dt, k * dt))
  return out


class TestAlertList(unittest.TestCase):
  def run_list(self, alerts: AlertList, raises: dict[int, list[Alert]], ticks: int, relayed_from: int = 0) -> list[list[str]]:
    listed = []
    for k in range(ticks):
      now = k * 0.05
      for alert in raises.get(k, []):
        alerts.raise_alert(alert, now)
      listed.append([a.text1 for a in alerts.listed(now, k >= relayed_from)])
    return listed

  def assert_each_chimes(self, listed: list[list[str]]) -> list[tuple[str, float, float]]:
    """selfdrived keeps one alert per event, on screen ALERT_DURATION from its start or while listed if longer, and soundd
    chimes only when alertSound changes. So each listing of one event must start after the one before has left the screen,
    with CHIME_MARGIN_S to spare, and be listed at least 3 ticks (WP11)."""
    out = runs(listed)
    for (_, first, last), (text, nxt, _) in itertools.pairwise(out):
      self.assertGreaterEqual(nxt + 1e-9, max(first + ALERT_DURATION, last) + CHIME_MARGIN_S, f'{text} cuts the one before')
    for text, first, last in out:
      self.assertGreaterEqual(round((last - first) / 0.05) + 1, 3, text)
    return out

  def test_one_tick_raise_is_listed_half_a_second(self):
    listed = self.run_list(AlertList(), {0: [Alert('tpNavInfo', 'Rerouting')]}, 20)
    self.assertEqual(sum(1 for texts in listed if texts == ['Rerouting']), 11)
    self.assertEqual(listed[-1], [])

  def test_second_alert_for_an_event_waits_its_turn(self):
    a, b = Alert('tpNavPrompt', 'Signal left'), Alert('tpNavPrompt', 'New route: Turn left')
    raises = {k: [a] for k in range(140)}  # a sustained prompt, raised every tick
    raises[2] = [a, b]
    listed = self.run_list(AlertList(), raises, 140)
    self.assertTrue(all(len(texts) <= 1 for texts in listed))  # one entry per event
    out = self.assert_each_chimes(listed)
    self.assertEqual([text for text, _, _ in out], [a.text1, b.text1, a.text1])  # b gets its turn, then a resumes

  def test_every_alert_of_an_event_goes_out_in_order(self):
    """K9: a newer raise never replaces one waiting. Four prompts raised together and one later all go out, oldest first,
    each chiming."""
    texts = ['Model changed: turn timing not calibrated', 'Turn memory clear unsupported on this model', 'Map display stopped',
             'Turn speed control unavailable', 'New route: Turn left']
    raises = {0: [Alert('tpNavPrompt', text) for text in texts[:4]], 30: [Alert('tpNavPrompt', texts[4])]}
    listed = self.run_list(AlertList(), raises, 300)
    self.assertEqual([text for text, _, _ in self.assert_each_chimes(listed)], texts)

  def test_urgent_alerts_go_ahead_of_notices(self):
    """The executor's alerts (urgent) queue URGENT_LEAD_S ahead of their raise: ahead of navd's and the link's notices
    raised less than that before them, and never cutting the alert on screen. Otherwise first in, first out."""
    alerts = AlertList()
    listed = []
    notices = ['Map display stopped', 'Turn memory clear unsupported on this model', 'Phone disconnected: route continues, no reroutes']
    for k in range(400):
      now = k * 0.05
      if k == 0:
        for text in notices:
          alerts.raise_alert(Alert('tpNavPrompt', text), now)
      if k == 20:
        alerts.raise_alert(Alert('tpNavPrompt', 'Right turn ahead'), now, urgent=True)
        alerts.raise_alert(Alert('tpNavPrompt', notices[1]), now, urgent=True)  # waiting: now urgent from its first raise
      if k == 21:
        alerts.raise_alert(Alert('tpNavPrompt', ARRIVING), now, urgent=True)
      listed.append([a.text1 for a in alerts.listed(now, True)])
    out = self.assert_each_chimes(listed)
    self.assertEqual([text for text, _, _ in out], [notices[0], notices[1], 'Right turn ahead', ARRIVING, notices[2]])

  def test_prompts_cannot_hold_a_notice_back(self):
    """A stream of urgent prompts, one every CHIME_GAP_S as the executor paces them, holds a notice back at most for the
    urgent prompts raised within URGENT_LEAD_S after it."""
    alerts = AlertList()
    listed = []
    for k in range(600):
      now = k * 0.05
      if k % 61 == 0:  # CHIME_GAP_S = 3.05 s
        alerts.raise_alert(Alert('tpNavPrompt', f'Signal right {k}'), now, urgent=True)
      if k == 30:
        alerts.raise_alert(Alert('tpNavPrompt', 'Turn speed control unavailable'), now)
      listed.append([a.text1 for a in alerts.listed(now, True)])
    order = [text for text, _, _ in self.assert_each_chimes(listed)]
    self.assertLessEqual(order.index('Turn speed control unavailable'), 3, order)
    self.assertEqual(len(order), len(set(order)))  # nothing listed twice, nothing lost: every prompt is in order
    self.assertEqual([t for t in order if t.startswith('Signal')], sorted((t for t in order if t.startswith('Signal')),
                                                                         key=lambda t: int(t.split()[-1])))

  def test_sustained_res_cannot_starve_or_cut_the_arrival(self):
    """K9: the RES prompt is raised every tick while the car holds; the arrival shares its event (tpNavPrompt) and is raised
    once. The arrival goes out within a second, chimes, keeps the screen for its full ALERT_DURATION, and the RES prompt,
    still raised, comes back after it and chimes again."""
    res, arriving = Alert('tpNavPrompt', RES_TEXT), Alert('tpNavPrompt', ARRIVING)
    raises = {k: [res] for k in range(200)}
    raises[40] = [res, arriving]
    listed = self.run_list(AlertList(), raises, 200)
    out = self.assert_each_chimes(listed)
    self.assertEqual([text for text, _, _ in out], [RES_TEXT, ARRIVING, RES_TEXT])
    self.assertLessEqual(out[1][1] - 40 * 0.05, 1.)
    # and the other way round: the arrival listed first is not cut by the RES prompt that starts while it shows
    raises = {0: [arriving], **{k: [res] for k in range(2, 200)}}
    out = self.assert_each_chimes(self.run_list(AlertList(), raises, 200))
    self.assertEqual([text for text, _, _ in out], [ARRIVING, RES_TEXT])

  def test_sustained_alert_that_ended_while_waiting_is_not_listed(self):
    """The driver pressed RES while the arrival showed: the RES prompt stopped being raised before its turn came, so it is
    not news any more. A one-tick raise that waits is always listed."""
    res, arriving, info = Alert('tpNavPrompt', RES_TEXT), Alert('tpNavPrompt', ARRIVING), Alert('tpNavPrompt', 'Map display stopped')
    raises = {k: [res] for k in range(60)}
    raises[40] = [res, arriving]
    raises[41] = [res, info]
    out = self.assert_each_chimes(self.run_list(AlertList(), raises, 300))
    self.assertEqual([text for text, _, _ in out], [RES_TEXT, ARRIVING, 'Map display stopped'])

  def test_finished_follows_the_listing_it_was_given(self):
    alerts = AlertList()
    a, b = Alert('tpNavPrompt', 'Resuming route to destination'), Alert('tpNavPrompt', 'Map display stopped')
    first, second = alerts.raise_alert(a, 0.), alerts.raise_alert(b, 0.)
    alerts.listed(0., True)
    self.assertFalse(alerts.finished(first, 0.4) or alerts.finished(second, 0.4))
    alerts.listed(0.55, True)
    self.assertTrue(alerts.finished(first, 0.55))
    self.assertFalse(alerts.finished(second, 0.55))  # still waiting its turn
    alerts.listed(ALERT_DURATION + CHIME_MARGIN_S + 0.05, True)
    self.assertFalse(alerts.finished(second, ALERT_DURATION + CHIME_MARGIN_S + 0.05))  # listed now
    self.assertTrue(alerts.finished(second, ALERT_DURATION + CHIME_MARGIN_S + 0.6))

  def test_alerts_wait_for_selfdrived(self):
    listed = self.run_list(AlertList(), {0: [Alert('tpNavPrompt', 'Resuming route to destination')]}, 40, relayed_from=30)
    self.assertEqual(listed[:30], [[]] * 30)
    self.assertEqual(listed[30], ['Resuming route to destination'])
    dropped = self.run_list(AlertList(), {0: [Alert('tpNavInfo', 'Route accepted')]}, 2)
    self.assertEqual(dropped, [['Route accepted']] * 2)
    alerts = AlertList()
    alerts.raise_alert(Alert('tpNavInfo', 'Route accepted'), 0.)
    alerts.raise_alert(Alert('tpNavInfo', 'Rerouting'), 0.)  # waits behind it
    alerts.raise_alert(Alert('tpNavInfo', 'Navigation resumed'), 20.)
    alerts.listed(ALERT_PENDING_MAX_S + 1., False)
    self.assertEqual([a.text1 for a in alerts.listed(ALERT_PENDING_MAX_S + 2., True)], ['Navigation resumed'])  # 30 s each


class TestOutputs(NavdCase):
  def test_worker_failure_is_loud(self):
    h = self.harness()
    with patch('openpilot.turnpilot.nav.navd.prepare', side_effect=ValueError('parser bug')):
      h.started = True
      h.send(load(DEMO_OSM))
    h.tick()  # the tick that collected the failed parse raised before writing status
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


SURROGATE = UnicodeEncodeError('utf-8', '\ud800', 0, 1, 'surrogates not allowed')


class TestPublishGuard(NavdCase):
  """NAV-1: nothing a document produces raises out of tick(), and every failure to publish is loud."""

  def test_unencodable_alert_sends_the_fault_intent(self):
    """An alert text capnp cannot encode (a document's lone surrogate in a road name): navd sends the minimal fault intent in
    place of each intent it cannot build, with its counters unchanged, logs it once, and plannerd's NavSpeed hands back."""
    class Unencodable(StubExecutor):
      def step(self, progress, sm, now):
        return replace(super().step(progress, sm, now), alerts=(Alert('tpNavInfo', 'Turn right: Road \ud800'),))

    h = self.harness(executor_factory=Unencodable)
    h.send(load(DEMO_OSM))
    sent = len(h.intents())
    with patch.object(navd_module.cloudlog, 'exception') as logged:
      h.drive(2.)  # raised out of tick() before
    intents = h.intents()[sent:]
    self.assertEqual(len(intents), 40)  # one intent every tick
    self.assertFalse(intents[0].fault)
    last = intents[-1]
    self.assertTrue(last.fault)
    self.assertIn('UnicodeEncodeError', last.faultCause)
    self.assertEqual((last.pulseSeq, last.laneNeedId, str(last.desire), last.vTarget, len(last.alerts)), (1, 1, 'none', NO_CAP, 0))
    self.assertEqual(sum('intent not published' in str(c.args[0]) for c in logged.call_args_list), 1)
    bench = Bench()
    bench.send(h.pm.messages(TP_INTENT)[-1])
    self.assertIn(EventNameSP.tpNavHandback, bench.step(10.))

  def test_failing_instruction_faults(self):
    """navInstruction is built once a second: a build that raises stays the tick's failure until one succeeds, so the
    intent faults after FAULT_TICKS ticks, as for any other output, and clears once a build works."""
    h = self.harness()
    with patch.object(navd_module, 'nav_instruction_msg', side_effect=SURROGATE):
      h.send(load(DEMO_OSM))
      h.drive(0.05 * FAULT_TICKS)
      self.assertTrue(h.navd.fault)
      self.assertTrue(h.intents()[-1].fault)
      self.assertTrue(h.navd.cause.startswith('navInstruction: UnicodeEncodeError'), h.navd.cause)
      routes = len(h.pm.messages('navRoute'))
      h.drive(10.5)
      self.assertTrue(all(i.fault for i in h.intents()[-200:]))  # until a build works
      self.assertGreater(len(h.pm.messages('navRoute')), routes)  # the other outputs keep going
    h.drive(1.1)
    self.assertFalse(h.intents()[-1].fault)

  def test_unencodable_exception_under_the_real_logger(self):
    """A step that raises with a document's lone surrogate in its message, under the real logger: the tick neither raises
    nor stops publishing, and the fault cause the intent carries is escaped."""
    class Raising(StubExecutor):
      def step(self, progress, sm, now):
        raise ValueError('Road \ud800')

    h = self.harness(executor_factory=Raising)
    h.send(load(DEMO_OSM))
    sent = len(h.intents())
    h.drive(0.05 * (FAULT_TICKS + 20))
    intents = h.intents()[sent:]
    self.assertEqual(len(intents), FAULT_TICKS + 20)
    self.assertTrue(intents[-1].fault)
    self.assertEqual(intents[-1].faultCause, 'ValueError: Road \\ud800')

  def test_fault_cause_is_always_encodable(self):
    self.assertEqual(navd_module.fault_cause(ValueError('road \ud800')), 'ValueError: road \\ud800')


class TestModelStatusLog(NavdCase):
  def test_any_status_keys_are_logged(self):
    """NAV-15: the status is one logged value, so a key such as 'event' (the param is writable over BLE) fails no tick."""
    h = self.harness()
    h.params.put(MODEL_STATUS_KEY, {'event': 'x', 'layout': 'stock', 'q': 132}, block=True)
    h.started = True
    failures = []
    for _ in range(40):  # 2 s: four polls
      h.tick(dt=0.05)
      failures.append(h.navd.failures)
    self.assertEqual(max(failures), 0)
    self.assertEqual(h.navd.model_status, {'event': 'x', 'layout': 'stock', 'q': 132})


class TestQuickCancel(NavdCase):
  """NAV-3: a cancel never waits behind the parse worker busy with an earlier document."""

  def busy(self) -> tuple[Harness, threading.Event]:
    h = self.harness()
    h.send(load(DEMO_OSM))
    release = threading.Event()
    self.addCleanup(release.set)
    real = navd_module.prepare

    def slow(raw, pose):
      if b'cancel' not in raw:
        release.wait(10.)
      return real(raw, pose)

    self.enterContext(patch.object(navd_module, 'prepare', side_effect=slow))
    h.params.put(ROUTE_KEY, route_doc('next', parent='fixture-demo-osm'), block=True)
    h.navd.next_poll = -math.inf
    h.tick()
    self.assertFalse(h.navd.job.done())  # the worker parses the replacement
    return h, release

  def cancel(self, h: Harness, route_id: str) -> None:
    h.params.put(ROUTE_KEY, {'v': 1, 'cancel': True, 'id': route_id}, block=True)
    h.navd.next_poll = -math.inf
    h.tick()

  def test_cancel_overtakes_a_busy_worker(self):
    h, release = self.busy()
    self.cancel(h, 'fixture-demo-osm')
    self.assertIsNone(h.navd.link.route)  # at once, the worker still busy
    self.assertEqual(h.status['route']['state'], 'ended')
    release.set()
    h.navd.job.result()
    h.tick(2)
    self.assertIsNone(h.navd.job)
    self.assertIsNone(h.navd.link.route)  # the replacement written before the cancel is dropped

  def test_cancel_of_another_route_waits_its_turn(self):
    h, release = self.busy()
    self.cancel(h, 'some-other-route')
    self.assertEqual(h.navd.link.current_id, 'fixture-demo-osm')
    self.assertIsNotNone(h.navd.queued)
    release.set()
    h.navd.job.result()
    h.tick()
    self.assertEqual(h.navd.link.current_id, 'next')  # the replacement, then the cancel it does not match



class TestEndedRoutes(NavdCase):
  """APP_FINDINGS route-ended-resent-on-reconnect: a route the car ended is refused as abandoned when the phone resends it,
  as it does on a reconnect, for the rest of the manager session (a navd restart included)."""

  def test_resent_after_a_cancel(self):
    h = self.harness()
    h.send(route_doc('trip-A'))
    h.drive(2.)
    h.send({'v': 1, 'cancel': True, 'id': 'trip-A'})
    self.assertEqual((h.status['route']['state'], h.status['route']['running'], h.status['abandoned']), ('ended', None, ['trip-A']))
    h.drive(1.)
    for navd in ('running', 'restarted'):
      with self.subTest(navd=navd):
        if navd == 'restarted':
          h = self.harness()
          h.drive(1.)
        h.send(route_doc('trip-A'))  # the phone reconnects and resends its trip
        route = h.status['route']
        self.assertEqual((route['id'], route['state'], route['reason'], route['running']), ('trip-A', 'rejected', 'abandoned', None))
        self.assertIsNone(h.navd.link.route)
        self.assertIsNone(h.params.get(ROUTE_KEY))  # nothing left in the param for a restarted navd to drive
        self.assertIn(('tpNavSkip', 'Route rejected: abandoned'), h.alerts())


class TestRunningThroughARefusal(NavdCase):
  """APP_FINDINGS parent-hidden-in-reject-window: for REJECT_SHOW_S after the car refuses a document from another sender,
  route.id names that document, and route.running the route the car keeps driving, whose id the phone's next document
  names as parent."""

  def test_parent_from_running(self):
    h = self.harness()
    h.send(route_doc('trip-1'))
    h.drive(2.)
    h.send(route_doc('trip-9', parent='someone-else'))
    route = h.status['route']
    self.assertEqual((route['id'], route['state'], route['reason'], route['running']), ('trip-9', 'rejected', 'notParent', 'trip-1'))
    self.assertEqual(h.navd.link.current_id, 'trip-1')
    h.drive(1.)
    h.send(route_doc('trip-2', parent=h.status['route']['running']))  # inside the window
    route = h.status['route']
    self.assertEqual((h.navd.link.current_id, route['id'], route['state'], route['running']), ('trip-2', 'trip-2', 'active', 'trip-2'))


class FakeSubMaster:
  """The two services car_section reads, as SimpleNamespace readers."""

  def __init__(self, seen: bool = True, **car) -> None:
    self.seen = {'carState': seen, 'selfdriveState': seen}
    blinkers = {'leftBlinker': False, 'rightBlinker': False, 'leftBlindspot': False, 'rightBlindspot': False}
    self.msgs = {'carState': SimpleNamespace(**{**blinkers, **car}),
                 'selfdriveState': SimpleNamespace(state='enabled', enabled=True, engageable=True)}

  def __getitem__(self, service: str):
    return self.msgs[service]


class TestCarSection(unittest.TestCase):
  """status.car (navd.car_section): what the phone shows of the car's blinkers, blind spots, engagement and lane timer."""

  def test_fields(self):
    self.assertEqual(navd_module.car_section(FakeSubMaster(), 0),
                     {'pilot': 'Engaged', 'blinker': None, 'blindSpot': None, 'laneTimer': 0})
    self.assertEqual(navd_module.car_section(FakeSubMaster(leftBlinker=True, rightBlindspot=True), -1),
                     {'pilot': 'Engaged', 'blinker': 'Left', 'blindSpot': 'Right', 'laneTimer': -1})
    self.assertEqual(navd_module.car_section(FakeSubMaster(rightBlinker=True, leftBlindspot=True), 3),
                     {'pilot': 'Engaged', 'blinker': 'Right', 'blindSpot': 'Left', 'laneTimer': 3})

  def test_lane_timer_and_pilot(self):
    for value in (None, '1', 1.5):  # AutoLaneChangeTimer unread, or not an int
      with self.subTest(value=value):
        self.assertEqual(navd_module.car_section(FakeSubMaster(), value)['laneTimer'], 0)
    sm = FakeSubMaster()
    for sd, pilot in (({'state': 'overriding', 'enabled': True, 'engageable': True}, 'Overriding'),
                      ({'state': 'enabled', 'enabled': True, 'engageable': True}, 'Engaged'),
                      ({'state': 'disabled', 'enabled': False, 'engageable': True}, 'Ready'),
                      ({'state': 'disabled', 'enabled': False, 'engageable': False}, 'Off')):
      sm.msgs['selfdriveState'] = SimpleNamespace(**sd)
      self.assertEqual(navd_module.car_section(sm, 0)['pilot'], pilot)

  def test_nothing_before_both_services(self):
    self.assertIsNone(navd_module.car_section(FakeSubMaster(seen=False), 0))
    sm = FakeSubMaster()
    sm.seen['selfdriveState'] = False
    self.assertIsNone(navd_module.car_section(sm, 0))


NNLC = 'NeuralNetworkLateralControl'


def prius_seen(params: Params):
  """card's start for a 2016 Prius (TSS-P, SmartDSU): sunnypilot's interface setup reads NNLC, as card.py does before it
  writes CarParams. Returns the CarInterface; CarParams and CarParamsPersistent are written as card writes them."""
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.toyota.values import CAR
  from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
  car_interface = interfaces[CAR.TOYOTA_PRIUS]
  CP = car_interface.get_non_essential_params(CAR.TOYOTA_PRIUS)
  CI = car_interface(CP, car_interface.get_non_essential_params_sp(CP, CAR.TOYOTA_PRIUS))
  sunnypilot_interfaces.setup_interfaces(CI, params)
  cp_bytes = CI.CP.to_bytes()
  params.put('CarParams', cp_bytes, block=True)
  params.put('CarParamsPersistent', cp_bytes, block=True)
  return CI


UI_STATE = Path(__file__).resolve().parents[3] / 'selfdrive/ui/sunnypilot/ui_state.py'


def enforce_constraints():
  """sunnypilot's UIStateSP._enforce_constraints, compiled from ui_state.py's own source without importing the module:
  ui_state imports the UI application (gui_app), and that opens a raylib window wherever SCALE is unset (review3 M3). The
  method runs as written, with the two names it reads from its module (car, has_bsm); one it gained since fails loudly."""
  import ast
  from opendbc.car.structs import car
  from opendbc.sunnypilot.car.interfaces import has_bsm
  tree = ast.parse(UI_STATE.read_text(), str(UI_STATE))
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'UIStateSP')
  method = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == '_enforce_constraints')
  scope = {'car': car, 'has_bsm': has_bsm}
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(UI_STATE), 'exec'), scope)
  return scope['_enforce_constraints']


def mock_car_params() -> bytes:
  """CarParams as card writes them when it recognises no car: opendbc's mock interface (dashcam mode)."""
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.mock.values import CAR as MOCK
  return interfaces[MOCK.MOCK].get_non_essential_params(MOCK.MOCK).to_bytes()


def empty_car_params() -> bytes:
  from opendbc.car.structs import car
  return car.CarParams.new_message().to_bytes()


def ui_constraints(params: Params) -> None:
  """sunnypilot's UI gating (ui_state.UIStateSP._enforce_constraints) as its params thread runs it, 5 times a second on the
  device: on the CarParamsPersistent it reads, or with none (no car seen yet)."""
  from opendbc.car.structs import car
  raw = params.get('CarParamsPersistent')
  CP = None if raw is None else messaging.log_from_bytes(raw, car.CarParams)
  enforce_constraints()(SimpleNamespace(params=params, CP=CP, CP_SP=None, has_longitudinal_control=False, has_icbm=False))


NO_WINDOW_CHECK = """
import sys
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.turnpilot.nav.tests.test_navd import ui_constraints
with OpenpilotPrefix():
  ui_constraints(Params())
print(sorted(m for m in sys.modules if m == 'openpilot.system.ui.lib.application' or m.split('.')[0] in ('pyray', 'raylib')))
"""


class TestUiConstraints(unittest.TestCase):
  def test_opens_no_window(self):
    """review3 M3: running sunnypilot's UI gating imports no UI application, so a run without SCALE opens no window. The
    check runs in a child with SCALE=1, so that it opens none either."""
    out = subprocess.run([sys.executable, '-c', NO_WINDOW_CHECK], cwd=REPO, env={**os.environ, 'SCALE': '1'},
                         capture_output=True, text=True, timeout=120)
    self.assertEqual(out.returncode, 0, out.stderr[-2000:])
    self.assertEqual(out.stdout.strip().splitlines()[-1], '[]')

  def test_same_gating_as_the_ui(self):
    """The compiled method is ui_state's: the NNLC key goes with no car seen, and against an angle-steered car."""
    params = SimpleNamespace(removed=[], get_bool=lambda key: False, remove=lambda key: params.removed.append(key),
                             put_bool=lambda *a, **kw: None)
    enforce_constraints()(SimpleNamespace(params=params, CP=None, CP_SP=None, has_longitudinal_control=False, has_icbm=False))
    self.assertIn(NNLC, params.removed)


def blinkers(left: bool, right: bool):
  msg = messaging.new_message('carState', valid=True)
  msg.carState.leftBlinker, msg.carState.rightBlinker = left, right
  return msg.as_reader()


class TestParkedBlinker(NavdCase):
  def test_blinker_reaches_status_parked_without_a_route(self):
    # R4: ignition on, parked, no route: the owner checks the stalk's read (0x614) from the app. car.blinker reaches status
    # within about 1 s of each change (status.car is null offroad: carState comes with the ignition)
    h = self.harness()
    h.speed = 0.
    h.drive(2.)
    self.assertEqual((h.status['route']['id'], h.status['route']['state']), (None, 'idle'))
    for left, right, shown in ((True, False, 'Left'), (False, False, None), (False, True, 'Right'), (False, False, None)):
      with self.subTest(shown=shown):
        h.extra = [blinkers(left, right)]
        h.tick(round(1.05 / h.navd.period))
        self.assertEqual(h.status['car']['blinker'], shown)


class TestVehicle(NavdCase):
  """status.vehicle: the last car the comma saw (CarParamsPersistent), with the 2 Hz param poll, parked or not."""

  def poll(self, h: Harness) -> None:
    h.navd.next_poll = -math.inf
    h.tick()

  def test_vehicle_from_car_params_persistent(self):
    params = Params()
    params.remove('CarParamsPersistent')
    h = self.harness()
    h.tick()
    self.assertIsNone(h.status['vehicle'])  # no car seen yet
    prius_seen(params)
    self.poll(h)
    self.assertEqual(h.status['vehicle'], {'fingerprint': 'TOYOTA_PRIUS', 'brand': 'toyota', 'name': 'Toyota Prius 2016'})
    h.drive(1.)
    h.started = False
    h.tick(2)
    self.assertEqual(h.status['vehicle']['fingerprint'], 'TOYOTA_PRIUS')  # offroad too: the last car seen
    h2 = self.harness()  # a restart reads it at once
    h2.tick()
    self.assertEqual(h2.status['vehicle']['name'], 'Toyota Prius 2016')

  def test_read_once_per_change(self):
    params = Params()
    prius_seen(params)
    calls = []
    real = navd_module.vehicle_section
    with patch.object(navd_module, 'vehicle_section', lambda raw, *last: calls.append(raw) or real(raw, *last)):
      h = self.harness()
      for _ in range(10):
        self.poll(h)
      self.assertEqual(len(calls), 1)
      from opendbc.car.structs import car
      CP = messaging.log_from_bytes(params.get('CarParamsPersistent'), car.CarParams).as_builder()
      CP.carFingerprint = 'CHEVROLET_VOLT'  # opendbc lists no car_docs for it: the name is the fingerprint
      CP.brand = 'gm'
      params.put('CarParamsPersistent', CP.to_bytes(), block=True)
      self.poll(h)
      self.assertEqual(len(calls), 2)
      self.assertEqual(h.status['vehicle'], {'fingerprint': 'CHEVROLET_VOLT', 'brand': 'gm', 'name': 'CHEVROLET_VOLT'})

  def test_unreadable_is_none(self):
    self.assertIsNone(navd_module.vehicle_section(b'not a CarParams'))
    self.assertIsNone(navd_module.vehicle_section(None))

  def test_an_unrecognised_car_is_not_a_car(self):
    """review3 L7: card writes CarParamsPersistent for a car it does not recognise too (a bench, or a car openpilot does not
    support): opendbc's mock interface, fingerprint MOCK, brand mock, dashcamOnly. An empty CarParams names no car either.
    Neither is a car the comma saw: status.vehicle keeps the last real car, or null before any."""
    params = Params()
    params.put('CarParamsPersistent', mock_car_params(), block=True)
    h = self.harness()
    h.tick()
    self.assertIsNone(h.status['vehicle'])
    prius_seen(params)
    self.poll(h)
    prius = h.status['vehicle']
    self.assertEqual(prius['fingerprint'], 'TOYOTA_PRIUS')
    for name, raw in (('mock', mock_car_params()), ('empty', empty_car_params())):
      with self.subTest(name=name):
        params.put('CarParamsPersistent', raw, block=True)
        self.poll(h)
        self.assertEqual(h.status['vehicle'], prius)
    h2 = self.harness()  # a restart on the empty CarParams: no car to name
    h2.tick()
    self.assertIsNone(h2.status['vehicle'])

  def test_not_a_car_rows(self):
    from opendbc.car.structs import car
    prius = {'fingerprint': 'TOYOTA_PRIUS', 'brand': 'toyota', 'name': 'Toyota Prius 2016'}
    dashcam = car.CarParams.new_message(carFingerprint='TOYOTA_PRIUS', brand='toyota', dashcamOnly=True).to_bytes()
    for name, raw, last, expected in (('mock, none before', mock_car_params(), None, None),
                                      ('mock after the Prius', mock_car_params(), prius, prius),
                                      ('empty after the Prius', empty_car_params(), prius, prius),
                                      ('fingerprint MOCK alone', car.CarParams.new_message(carFingerprint='MOCK').to_bytes(), prius, prius),
                                      ('brand mock alone', car.CarParams.new_message(carFingerprint='X', brand='mock').to_bytes(), None,
                                       None),
                                      ('a real platform in dashcam mode is a car', dashcam, None, prius),
                                      ('unreadable', b'not a CarParams', prius, None),
                                      ('none', None, prius, None)):
      with self.subTest(name=name):
        self.assertEqual(navd_module.vehicle_section(raw, prius if last else None), expected)


NNLC_MIGRATED = 'TurnPilotNnlcMigrated'


def nnlc_of(params: Params) -> tuple:
  return params.get(NNLC), params.get(NNLC_MIGRATED)


class TestNnlc(NavdCase):
  """NNLC on for the Prius (comma four has no toggle). The default is "1", but sunnypilot's UI removes the key while no car
  has been seen, and card reads it before it writes CarParams: navd turns it on where the key is unset once a car sunnypilot
  allows NNLC on has been seen, at start and after every drive. Once per install (TurnPilotNnlcMigrated, set only once such
  a car has been seen), it turns it on over a stored "0" too: sunnypilot's old default, and every v2 build before this one
  wrote it for the Prius. A "0" after that is the owner's, and stands."""

  def test_fresh_device_ends_with_nnlc_on_after_the_prius_is_seen(self):
    params = Params()
    for key in (NNLC, 'LateralJerkTorqueController', 'NavigationEnabled'):  # manager_init: unset keys get their default
      params.put(key, params.get_default_value(key), block=True)
    self.assertTrue(params.get_bool(NNLC))
    ui_constraints(params)
    self.assertIsNone(params.get(NNLC))  # no car seen: the UI removes it
    h = self.harness()  # navd starts: no car to go on, so nothing is migrated yet
    ui_constraints(params)
    self.assertEqual(nnlc_of(params), (None, None))
    # the first drive: card sees the Prius, reads NNLC unset (off for this drive) and writes CarParams
    CI = prius_seen(params)
    self.assertEqual((CI.CP_SP.neuralNetworkLateralControl.model.name, CI.CP_SP.neuralNetworkLateralControl.fuzzyFingerprint),
                     ('TOYOTA_PRIUS', False))
    h.drive(5.)
    ui_constraints(params)
    self.assertFalse(params.get_bool(NNLC))
    h.started = False
    h.tick(2)  # the drive ends
    ui_constraints(params)
    self.assertEqual(nnlc_of(params), (True, True))
    # the next drive steers with NNLC, on the Prius's own model
    CI = prius_seen(params)
    self.assertTrue(params.get_bool(NNLC))
    self.assertEqual(CI.CP.lateralTuning.which(), 'torque')
    from openpilot.sunnypilot.selfdrive.car.interfaces import _initialize_neural_network_lateral_control
    self.assertTrue(_initialize_neural_network_lateral_control(CI.CP, CI.CP_SP, params))
    h.drive(5.)
    h.started = False
    h.tick(2)
    ui_constraints(params)
    self.assertTrue(params.get_bool(NNLC))

  def test_ignition_cycle_without_moving_turns_it_on(self):
    # INSTALL.md: switch the car on once and off before the first drive. The car never moves: card still sees the Prius at
    # its start, and navd turns NNLC on as the car goes offroad, so the first drive steers with it
    params = Params()
    params.remove(NNLC)  # the UI removed it: no car seen yet
    h = self.harness()
    h.speed = 0.
    h.started = True
    h.tick(2)
    prius_seen(params)  # card's start
    h.tick(round(3. / h.navd.period))
    self.assertEqual(nnlc_of(params), (None, None))
    h.started = False
    h.tick(2)
    self.assertEqual(nnlc_of(params), (True, True))
    self.assertEqual(h.navd.odometer, 0.)

  def test_upgraded_device_turns_a_stored_off_on_once(self):
    # R5: a device that ran an earlier v2 build has TurnPilotNavMigrated, and the manager wrote NNLC's old default "0" once
    # the Prius was seen. This build turns it on once, at navd's start; the owner's "0" after that stands
    params = Params()
    prius_seen(params)
    params.put_bool(NNLC, False, block=True)
    params.put_bool(MIGRATED_KEY, True, block=True)
    params.remove(NNLC_MIGRATED)
    self.harness()
    self.assertEqual(nnlc_of(params), (True, True))
    ui_constraints(params)
    self.assertTrue(params.get_bool(NNLC))
    params.put_bool(NNLC, False, block=True)  # the owner turns it off afterwards (sunnylink or the app)
    h = self.harness()
    h.drive(1.)
    h.started = False
    h.tick(2)
    self.assertEqual(nnlc_of(params), (False, True))
    # a fresh install's migration does it too (a sunnypilot install, where the default was "0")
    params.remove(MIGRATED_KEY)
    params.remove(NNLC_MIGRATED)
    self.harness()
    self.assertEqual(nnlc_of(params), (True, True))
    self.assertTrue(params.get_bool(MIGRATED_KEY))

  def test_stored_off_waits_for_a_car(self):
    # a "0" with no car seen yet is not migrated: TurnPilotNnlcMigrated waits for a car NNLC can run on
    params = Params()
    params.put_bool(NNLC, False, block=True)
    params.remove(NNLC_MIGRATED)
    h = self.harness()
    h.drive(1.)
    h.started = False
    h.tick(2)
    self.assertEqual(nnlc_of(params), (False, None))
    prius_seen(params)
    h.drive(1.)
    h.started = False
    h.tick(2)
    self.assertEqual(nnlc_of(params), (True, True))

  def test_never_against_another_torque_controller(self):
    # sunnypilot clears both when NNLC and EnforceTorqueControl or LateralJerkTorqueController are on together
    for other in ('EnforceTorqueControl', 'LateralJerkTorqueController'):
      with self.subTest(other=other):
        params = Params()
        prius_seen(params)
        params.put_bool(NNLC, False, block=True)
        params.put_bool(other, True, block=True)
        params.remove(NNLC_MIGRATED)
        h = self.harness()
        self.assertEqual((*nnlc_of(params), params.get_bool(other)), (False, None, True))
        params.remove(NNLC)
        h.drive(1.)
        h.started = False
        h.tick(2)
        ui_constraints(params)
        self.assertEqual((*nnlc_of(params), params.get_bool(other)), (None, None, True))
        params.remove(other)

  def test_not_for_an_unrecognised_car(self):
    """review3 L7: card's CarParams for a car it does not recognise (opendbc's mock interface) or an empty one steer by torque
    by default, but name no car NNLC runs on: NNLC stays as stored, and TurnPilotNnlcMigrated waits for a real car."""
    params = Params()
    for name, raw in (('mock', mock_car_params()), ('empty', empty_car_params())):
      params.put('CarParamsPersistent', raw, block=True)
      self.assertFalse(navd_module.nnlc_allowed(params))
      for stored in (None, False):
        with self.subTest(name=name, stored=stored):
          params.remove(NNLC) if stored is None else params.put_bool(NNLC, stored, block=True)
          params.remove(NNLC_MIGRATED)
          h = self.harness()
          h.drive(1.)
          h.started = False
          h.tick(2)
          self.assertEqual(nnlc_of(params), (stored, None))
    prius_seen(params)
    self.assertTrue(navd_module.nnlc_allowed(params))

  def test_not_for_a_car_that_steers_by_angle(self):
    params = Params()
    prius_seen(params)
    raw = params.get('CarParamsPersistent')
    from opendbc.car.structs import car
    CP = messaging.log_from_bytes(raw, car.CarParams).as_builder()
    CP.steerControlType = car.CarParams.SteerControlType.angle
    params.put('CarParamsPersistent', CP.to_bytes(), block=True)
    for stored in (None, False):
      with self.subTest(stored=stored):
        params.remove(NNLC) if stored is None else params.put_bool(NNLC, stored, block=True)
        params.remove(NNLC_MIGRATED)
        h = self.harness()
        h.drive(1.)
        h.started = False
        h.tick(2)
        self.assertEqual(nnlc_of(params), (stored, None))


if __name__ == "__main__":
  unittest.main()
