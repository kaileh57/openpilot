"""The link inside navd (stage 3b): navd restarts within a boot, the one-slot route param, and the near-car check of a route
that was not parsed with the car's pose. navd runs in-process on a simulated clock (test_navd.Harness)."""
import math
import threading
import time
import unittest
from dataclasses import replace
from unittest.mock import patch

from openpilot.common.params import Params
from openpilot.turnpilot.nav import navd as navd_module
from openpilot.turnpilot.nav.adapters import encode_polyline
from openpilot.turnpilot.nav.link import ROUTE_KEY, STATUS_KEY
from openpilot.turnpilot.nav.navd import NavD
from openpilot.turnpilot.nav.outputs import Reroute
from openpilot.turnpilot.nav.tests.test_navd import LEGS_LEFT, Harness, NavdCase, StubExecutor, route_doc
from openpilot.turnpilot.nav.tests.test_route_doc import METERS_PER_DEGREE, ORIGIN, walk

FAR_FIX = (ORIGIN[0] - 5000. / METERS_PER_DEGREE, ORIGIN[1])  # 5 km south of every test route's start


def route_from(start: tuple[float, float], legs: list[tuple[float, float]], **envelope) -> dict:
  steps = [{'line': encode_polyline(line, 5), 'turn': 'Ahead' if i == 0 else 'Right', 'road': f'Road {i}'}
           for i, line in enumerate(walk(legs, start))]
  return {'v': 1, 'provider': 'valhalla_osrm', 'precision': 5, 'route': {'seconds': 60, 'steps': steps}, **envelope}


class Scripted(StubExecutor):
  """A stub executor the test steers: a reroute once, arrival for route A, a committed maneuver."""
  reroute_once = False
  arrived = False
  committed = False

  def step(self, progress, sm, now):
    guidance = super().step(progress, sm, now)
    reroute = None
    if Scripted.reroute_once:
      Scripted.reroute_once = False
      reroute = Reroute('skippedTurn', 1)
    return replace(guidance, reroute=reroute, arrived=Scripted.arrived and self.route.doc.id == 'A', committed=Scripted.committed)


class Made:
  def __init__(self) -> None:
    self.made: list[Scripted] = []

  def __call__(self, route, profile, counters) -> Scripted:
    self.made.append(Scripted(route, profile, counters))
    return self.made[-1]

  def steps(self, route_id: str) -> int:
    return sum(e.steps for e in self.made if e.route.doc.id == route_id)


class LinkNavdCase(NavdCase):
  def setUp(self):
    super().setUp()
    Scripted.reroute_once = Scripted.arrived = Scripted.committed = False

  def driving(self) -> tuple[Harness, Made]:
    made = Made()
    h = Harness(self, executor_factory=made)
    h.fix, h.speed, h.started = ORIGIN, 0., True
    h.tick(20)
    return h, made

  def restart(self, h: Harness) -> Made:
    """navd restarts (NavigationEnabled off and on, or a crash) once its last status write has landed."""
    deadline = time.monotonic() + 5
    while Params().get(STATUS_KEY) != h.status and time.monotonic() < deadline:  # status writes are non-blocking
      time.sleep(0.01)
    self.assertEqual(Params().get(STATUS_KEY), h.status)
    h.navd.close()
    made = Made()
    h.navd = NavD(h.sm, h.pm, h.params, executor_factory=made)
    self.addCleanup(h.navd.close)
    h.tick()
    if h.navd.job is not None:
      h.navd.job.result()
    h.tick(20)
    return made

  def poll_now(self, h: Harness) -> None:
    h.navd.next_poll = -math.inf
    h.tick()
    if h.navd.job is not None:
      h.navd.job.result()
    h.tick()


class TestRestart(LinkNavdCase):
  """NAV-5: what the contract promises survives a navd restart within the boot."""

  def test_abandoned_route_is_not_driven_and_the_answer_is_taken(self):
    h, _ = self.driving()
    h.send(route_doc('A'))
    h.tick(10)
    Scripted.reroute_once = True
    h.tick(3)
    request = h.navd.link.request
    self.assertEqual((h.navd.link.state, request.kind), ('rerouting', 'reroute'))
    made = self.restart(h)
    self.assertEqual(made.steps('A'), 0)  # the abandoned route is never driven again
    self.assertEqual((h.status['route']['id'], h.status['route']['state'], h.status['request']['seq']), ('A', 'rerouting', request.seq))
    self.assertEqual(h.params.get(ROUTE_KEY)['id'], 'A')  # still there: the phone routes to its destination
    h.send(route_doc('ANSWER', legs=LEGS_LEFT, answers=request.seq, parent='A'))
    h.tick(10)
    self.assertEqual((h.navd.link.current_id, h.navd.link.state, h.status['route']['state']), ('ANSWER', 'active', 'active'))
    self.assertGreater(made.steps('ANSWER'), 0)

  def test_refused_route_is_not_driven_after_a_restart(self):
    """A stale queued route refused while the car reroutes (nothing to put back) leaves the param."""
    h, _ = self.driving()
    h.send(route_doc('A'))
    h.tick(10)
    Scripted.reroute_once = True
    h.tick(3)
    h.send(route_doc('STALE-QUEUED', legs=LEGS_LEFT, parent='some-older-route'))
    self.assertEqual(h.status['route']['reason'], 'notParent')
    self.assertIsNone(h.params.get(ROUTE_KEY))
    made = self.restart(h)
    self.assertEqual((made.steps('STALE-QUEUED'), made.steps('A')), (0, 0))
    self.assertEqual(h.navd.link.state, 'rerouting')

  def test_malformed_status_never_blocks_a_route(self):
    """NAV-7: TurnPilotNavStatus holding something navd never wrote, read at navd's start."""
    for status in ([1], {'route': {'id': 'A', 'received_mono': 'x'}, 'last_active_mono': 'x'}):
      with self.subTest(status=status):
        Params().put(STATUS_KEY, status, block=True)
        h, made = self.driving()
        h.send(route_doc('A'))
        h.tick(20)
        self.assertEqual((h.navd.link.current_id, h.navd.link.state, h.navd.failures), ('A', 'active', 0))
        self.assertFalse(any(intent.fault for intent in h.intents()))
        self.assertGreater(made.steps('A'), 0)
        h.navd.close()


class TestParamRace(LinkNavdCase):
  """NAV-9: a phone write in the last poll period before the trip ends is not removed with it."""

  def test_next_leg_written_just_before_parking(self):
    for gap in (0.05, 0.25, 0.45):
      with self.subTest(gap=gap):
        # each a fresh manager session, which clears both keys: the last one's arrived route A stays refused within its own
        Params().remove(ROUTE_KEY)
        Params().remove(STATUS_KEY)
        h, made = self.driving()
        h.send(route_doc('A'))
        h.tick(5)
        Scripted.arrived = True
        h.tick(2)
        self.assertEqual(h.navd.link.state, 'arrived')
        while h.navd.next_poll - h.t < 0.45:  # just after a poll
          h.tick(1, 0.05)
        h.params.put(ROUTE_KEY, route_doc('NEXT-LEG'), block=True)
        h.tick(round(gap / 0.05), 0.05)
        h.started = False
        h.tick(10)
        if h.navd.job is not None:  # the parse runs on navd's worker thread, and ticks take no wall time
          h.navd.job.exception()
          h.tick()
        self.assertEqual(h.params.get(ROUTE_KEY)['id'], 'NEXT-LEG')
        self.assertEqual((h.navd.link.current_id, h.navd.link.state), ('NEXT-LEG', 'active'))
        h.started = True
        h.tick(40)
        self.assertGreater(made.steps('NEXT-LEG'), 0)
        Scripted.arrived = False
        h.navd.close()


class TestNearCar(LinkNavdCase):
  """NAV-12: a route that reached the link without the car's pose is checked against it onroad."""

  def assert_far(self, h: Harness, made: Made) -> None:
    self.assertEqual(made.steps('FAR'), 0)
    self.assertEqual((h.navd.link.state, h.navd.link.reason), ('rerouting', 'farFromCar'))
    self.assertEqual((h.status['request']['kind'], h.status['request']['reason']), ('reroute', 'farFromCar'))
    self.assertAlmostEqual(h.status['request']['pose']['lat'], FAR_FIX[0], places=6)
    self.assertIn(('tpNavSkip', 'Route rejected: farFromCar'), h.alerts())
    self.assertNotIn(('tpNavPrompt', 'Resuming route to destination'), h.alerts())

  def test_route_stored_offroad(self):
    made = Made()
    h = Harness(self, executor_factory=made)
    h.fix, h.speed = FAR_FIX, 0.
    h.tick(4)
    h.send(route_doc('FAR'))
    self.assertEqual(h.navd.link.state, 'active')
    h.started = True
    h.tick(60)
    self.assert_far(h, made)

  def test_parse_in_flight_across_the_onroad_transition(self):
    made = Made()
    h = Harness(self, executor_factory=made)
    h.fix, h.speed = FAR_FIX, 0.
    h.tick(4)
    gate = threading.Event()
    real = navd_module.prepare

    def held(raw, pose):
      gate.wait(5)
      return real(raw, pose)

    with patch.object(navd_module, 'prepare', held):
      h.params.put(ROUTE_KEY, route_doc('FAR'), block=True)
      h.navd.next_poll = -math.inf
      h.tick()  # offroad: submitted without a pose
      h.started = True
      h.tick()  # onroad, the parse still running
      self.assertFalse(h.navd.job.done())
      gate.set()
      h.navd.job.result()
      h.tick(60)
    self.assert_far(h, made)

  def test_near_stored_route_runs(self):
    made = Made()
    h = Harness(self, executor_factory=made)
    h.fix, h.speed = ORIGIN, 0.
    h.tick(4)
    h.send(route_doc('NEAR'))
    h.started = True
    h.tick(60)
    self.assertEqual(h.navd.link.state, 'active')
    self.assertGreater(made.steps('NEAR'), 0)
    self.assertIn(('tpNavPrompt', 'Resuming route to destination'), h.alerts())


class TestRelease(LinkNavdCase):
  """NAV-16: the status write when a waiting replacement takes over, in navd's real tick order."""

  def test_status_after_a_deferred_replacement(self):
    h, _ = self.driving()
    h.send(route_doc('A', legs=[(0, 600), (90, 300)]))
    h.tick(5)
    h.speed = 10.
    for k in range(400):  # 200 m north along A
      h.fix = (ORIGIN[0] + (k + 1) * 0.5 / METERS_PER_DEGREE, ORIGIN[1])
      h.tick(1, 0.05)
    h.speed = 0.
    Scripted.committed = True
    h.tick(2)
    h.send(route_from((ORIGIN[0] + 200. / METERS_PER_DEGREE, ORIGIN[1]), [(0, 100), (90, 300)], id='B', parent='A'))
    self.assertEqual(h.navd.link.state, 'replace_pending')
    Scripted.committed = False
    h.tick()
    self.assertEqual(h.status['route']['id'], 'B')
    self.assertIsNone(h.status['progress'])  # A's progress is not B's
    h.tick(2)
    self.assertLess(h.status['progress']['s'], 5.)  # B's own, written as soon as navd tracks B
    self.assertAlmostEqual(h.status['progress']['m_left'], h.navd.link.route.doc.length, delta=5.)


if __name__ == '__main__':
  unittest.main()
