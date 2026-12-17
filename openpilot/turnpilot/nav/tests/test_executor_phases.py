"""Stage 3b, the executor's phases: a turn waited for in the junction (EX-5), a start too slow to verify the heading (EX-11),
the tracker's corner residual on the turn after a turn (P-1), close pairs (EX-12), the over-rotation watch (EX-8), prompt
pacing (EX-14) and the curb side (EX-17). Closed-loop through test_executor's Sim unless a test says otherwise."""
import itertools
import math
import unittest

import numpy as np

from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.turnpilot.intent import NO_CAP
from openpilot.turnpilot.nav.executor import (ALREADY_PASSED, CHIME_GAP_S, DEFAULT_Q, LEAD, MISSED_TURN, NOT_TAKEN, PROMPT, SKIP, SKIPPED_TURN,
                                              TERMINAL, Alerts, Executor)
from openpilot.turnpilot.nav.outputs import Alert
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.position import Position
from openpilot.turnpilot.nav.route_doc import RouteDoc, parse
from openpilot.turnpilot.nav.tests.test_executor import (APPROACH, DT, NO_COUNTS, PROFILE, Sim, alerts_text, curb_right, far_left,
                                                         make_model, maneuver, route, services)
from openpilot.turnpilot.nav.tests.test_executor_caps import ChainSim
from openpilot.turnpilot.nav.tests.test_position import EXTERNAL, LATENCY, car_state, gps_message, route_s, submaster
from openpilot.turnpilot.nav.tests.test_route_doc import app_doc, walk

RELEASE = APPROACH.release_past_vertex_m


def route_doc(legs: list[tuple[float, float]], turns: list[str]) -> RouteDoc:
  doc = parse(app_doc(legs, turns=turns, precision=6))
  assert isinstance(doc, RouteDoc), doc
  return doc


class PositionSim(Sim):
  """The Sim with position.py in the loop: the Sim drives the maneuvers derive() finds on a route document, and the
  tracker sees a fix every other tick at the car's point on the route LATENCY before its receipt, its bearing the car's
  yaw (north at the start) with the given bearing accuracy (0: none reported)."""

  def __init__(self, doc: RouteDoc, bearing_accuracy: float, **kw):
    super().__init__(derive(doc), **kw)
    self.doc, self.bearing_accuracy, self.frames = doc, bearing_accuracy, 0
    self.position, self.sm = Position(doc, start_s=self.s), submaster()

  def progress(self):
    msgs = [car_state(self.now, self.v)]
    if self.frames % 2 == 0:
      s = max(self.s - self.v * LATENCY, 0.)
      lon, lat = (float(np.interp(s, self.doc.path_s, self.doc.path[:, i])) for i in (0, 1))
      msgs.append(gps_message(EXTERNAL, self.now, lat, lon, speed=self.v, bearing=self.yaw % 360.,
                              bearing_accuracy=self.bearing_accuracy))
    self.frames += 1
    self.sm.update_msgs(self.now, msgs)
    return self.position.update(self.sm, self.now)


class Prefixed(unittest.TestCase):
  def setUp(self):
    prefix = OpenpilotPrefix()
    prefix.__enter__()
    self.addCleanup(prefix.__exit__, None, None, None)


def car_path(legs: list[tuple[float, float]], offset: float, radius: float) -> tuple[np.ndarray, np.ndarray]:
  """(east, north) points of the car's own path along `legs` (walk()'s origin at 0, 0) and the metres along it: the legs
  `offset` m right of the route, each corner rounded with `radius`, or less where the legs between corners are short."""
  corners = [np.zeros(2)]
  for heading, meters in legs:
    corners.append(corners[-1] + meters * np.array([math.sin(math.radians(heading)), math.cos(math.radians(heading))]))
  lines = []
  for a, b in itertools.pairwise(corners):
    u = (b - a) / np.linalg.norm(b - a)
    right = np.array([u[1], -u[0]])
    lines.append((a + offset * right, b + offset * right, u))
  points = [lines[0][0]]
  for (a1, _, u1), (a2, b2, u2) in itertools.pairwise(lines):
    k = np.linalg.solve(np.array([u1, -u2]).T, a2 - a1)[0]
    p = a1 + k * u1  # the corner of the offset legs
    theta = math.acos(float(np.clip(u1 @ u2, -1., 1.)))
    tangent = min(radius * math.tan(theta / 2.), 0.49 * np.linalg.norm(p - points[-1]), 0.49 * np.linalg.norm(b2 - p))
    r = tangent / math.tan(theta / 2.)
    start, end = p - tangent * u1, p + tangent * u2
    turn = 1. if u1[0] * u2[1] - u1[1] * u2[0] > 0 else -1.  # +1: left
    centre = start + r * turn * np.array([-u1[1], u1[0]])
    a0 = math.atan2(*(start - centre)[::-1])
    sweep = (math.atan2(*(end - centre)[::-1]) - a0 + math.pi) % (2 * math.pi) - math.pi
    points += [centre + r * np.array([math.cos(a0 + sweep * j / 24.), math.sin(a0 + sweep * j / 24.)]) for j in range(25)]
  points.append(lines[-1][1])
  points = np.array(points)
  return points, np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]


class PathSim:
  """The executor and position.py in a closed loop with a car on its own path (car_path): the car follows vTarget with the
  stock cruise law, a fix every other tick shows where it was LATENCY before (its bearing the path's), and the model's
  plan curves toward the next turn for Q frames after an edge, as in Sim. The car keeps to its path whatever the pulses
  do, so what is tested is the position and the pulses, not whether the car turns. Truth is the car's point projected
  onto the route (route_s)."""

  def __init__(self, legs, turns, *, offset=1.8, radius=6., start=200., v=8.):
    self.doc = route_doc(legs, turns)
    self.maneuvers = derive(self.doc)
    self.ex = Executor(self.maneuvers, PROFILE, NO_COUNTS)
    self.path, self.along = car_path(legs, offset, radius)
    self.u = start  # m along the car's path; the first leg runs north from its start, so u is the route s there
    self.position, self.sm = Position(self.doc, start_s=start), submaster()
    self.now, self.frames = 1000., 0
    self.v, self.a, self.a_cruise, self.a_target, self.v_set = v, 0., 0., 0., v
    self.memory_until, self.memory_sign, self.pulse_seq, self.clear_seq = -math.inf, 0., 0, 0
    self.events: list[dict] = []
    self.rows: list[tuple[float, float, object, object]] = []  # (true s, vEgo, Progress, Guidance) each tick

  def pose(self, u: float) -> tuple[float, float, float]:
    """(lat, lon, heading deg) u m along the car's path."""
    east, north = (float(np.interp(u, self.along, self.path[:, i])) for i in (0, 1))
    k = min(max(int(np.searchsorted(self.along, u)) - 1, 0), len(self.path) - 2)
    de, dn = self.path[k + 1] - self.path[k]
    lat, lon = walk([(0., north), (90., east)])[-1][-1]
    return lat, lon, math.degrees(math.atan2(de, dn)) % 360.

  def true_s(self) -> float:
    lat, lon, _ = self.pose(self.u)
    return route_s(self.doc, lat, lon)

  def tick(self):
    lat, lon, heading = self.pose(self.u)
    truth = route_s(self.doc, lat, lon)
    msgs = [car_state(self.now, self.v)]
    if self.frames % 2 == 0:
      fix = self.pose(max(self.u - self.v * LATENCY, 0.))
      msgs.append(gps_message(EXTERNAL, self.now, fix[0], fix[1], speed=self.v, bearing=fix[2]))
    self.frames += 1
    self.sm.update_msgs(self.now, msgs)
    p = self.position.update(self.sm, self.now)
    ahead = [m for m in self.maneuvers if m.kind == 'turn' and m.s - truth > -3.]
    arc = None
    if ahead and self.memory_until > self.now:
      m = ahead[0]
      arc = (max(m.s - truth - m.R, 0.), m.R, abs(m.theta), self.memory_sign)
    model = make_model(self.v, arc)
    g = self.ex.step(p, services(model, self.v, self.a, self.v <= 0., yaw_deg=heading, v_cruise=self.v_set * 3.6,
                                 a_target=self.a_target), self.now)
    if g.counters.clear_seq != self.clear_seq:
      self.clear_seq, self.memory_until = g.counters.clear_seq, -math.inf
    if g.counters.pulse_seq != self.pulse_seq:
      self.pulse_seq = g.counters.pulse_seq
      if g.desire != 'none':
        self.memory_until, self.memory_sign = self.now + DEFAULT_Q * DT, 1. if g.desire.endswith('Right') else -1.
    v_cruise = min(self.v_set, g.v_target)
    a_min = APPROACH.a_cruise_min_mps2 if g.v_target < self.v_set else lp.A_CRUISE_MIN
    self.a_cruise = self.a_target = float(lp.get_cruise_accel(v_cruise, self.v, self.a_cruise, self.a_target, DT, a_min))
    self.a += (self.a_target - self.a) * DT / APPROACH.lag_s
    self.v = max(self.v + self.a * DT, 0.)
    self.rows.append((truth, self.v, p, g))
    self.events += [{**e, 'true_d': self.maneuvers[e['idx']].s - truth} if 'idx' in e else e for e in self.ex.drain_events()]
    self.u += self.v * DT
    self.now += DT
    return g


class TestWaitInTheJunction(unittest.TestCase):
  """EX-5: a committed far-side left pulls into the junction and stops for oncoming traffic before it turns (under 5 deg),
  so the stop clears the pulse. By odometry from the latched fix (GPS p95 about 5 m) the car may wait at or past the
  vertex. It is still about to turn: when the gap opens it gets a new first pulse and turns, and only a car that then
  goes on straight is missed, where the speed cap releases, as for a turn passed without a pulse."""

  @staticmethod
  def wait_at(d_wait: float, lat_after: bool = True) -> Sim:
    sim = Sim(far_left(s=150.), v=6.)
    sim.turn_past = True  # the car turns where it waits, past the vertex or not
    sim.until(lambda g: g.phase == 'committed')
    sim.until(lambda g: sim.d <= 8.)
    sim.should_stop, sim.follow_cap = True, False  # oncoming traffic: the plan stops 8 m out
    while sim.d > d_wait + 0.05:
      sim.v = max(min(sim.v, 2.), 0.5)
      sim.turning, sim.turned = False, 0.  # creeping into the junction, not turning yet
      sim.tick()
    sim.v = sim.a = sim.a_cruise = sim.a_target = 0.
    sim.tick(int(4. / DT))
    sim.should_stop, sim.follow_cap, sim.v, sim.lat_active = False, True, 0.5, lat_after  # the gap opens
    sim.until(lambda g: sim.ex.tracks[1].phase in TERMINAL, limit_s=30.)
    return sim

  def test_turns_after_waiting_past_the_vertex(self):
    for d_wait in (2., -0.5, -2., -4.):
      with self.subTest(d_wait=d_wait):
        sim = self.wait_at(d_wait)
        self.assertEqual(sim.ex.tracks[1].phase, 'done')
        events = [(e['event'], e.get('trigger')) for e in sim.events if e['event'] in ('pulse', 'stopClear', 'missed')]
        self.assertEqual(events[:2], [('pulse', LEAD), ('stopClear', None)])
        self.assertEqual(events[2], ('pulse', LEAD))  # the new first pulse where it waited
        self.assertNotIn('missed', [e for e, _ in events])
        self.assertNotIn("Turn missed", alerts_text(sim))
        self.assertTrue(all(g.reroute is None for _, _, g in sim.log))
        # the corner speed holds through the late turn until it is done
        go = next(k for k, (_, _, g) in enumerate(sim.log) if g.counters.pulse_seq == 2)
        self.assertTrue(all(g.v_target < NO_CAP for _, _, g in sim.log[go:-1]))

  def test_straight_on_after_the_wait_is_missed(self):
    # no pulse can go out (lateral off) and the car goes on straight: "Turn missed" where the cap releases
    sim = self.wait_at(-2., lat_after=False)
    missed = [(e['cause'], e['d']) for e in sim.events if e['event'] == 'missed']
    self.assertEqual(len(missed), 1)
    self.assertEqual(missed[0][0], NOT_TAKEN)
    self.assertAlmostEqual(missed[0][1], -RELEASE, delta=0.5)
    self.assertEqual([g.reroute.reason for _, _, g in sim.log if g.reroute is not None], [MISSED_TURN])
    self.assertIn("Turn missed", alerts_text(sim))


class TestSlowStart(Prefixed):
  """EX-11: a route, or a reroute taken in a queue, that starts 10 m before its first turn, the car stopped or at 2 m/s.
  No edge goes out before the start heading is verified, and near the turn the speed cap keeps the car under the 3 m/s
  a raw bearing needs. Through position.py: the fuser's gyro-held bearing verifies it from 1 m/s; without one the turn is
  skipped, with its cause, where its first pulse falls due, never left to end as a silent no-pulse "Turn missed"."""
  CASES = (([(0., 10.), (90., 300.)], ['Ahead', 'Right']), ([(0., 10.), (270., 300.)], ['Ahead', 'Left']))

  @staticmethod
  def drive(legs, turns, bearing_accuracy: float, v0: float) -> PositionSim:
    sim = PositionSim(route_doc(legs, turns), bearing_accuracy, v=v0, v_set=13.4, anchor_before=2.)
    sim.peak = v0
    while sim.ex.tracks[1].phase not in TERMINAL:
      sim.tick()
      if sim.d > 0.:
        sim.peak = max(sim.peak, sim.v)
      assert sim.now < 1060., 'the turn never ended'
    return sim

  def test_fused_bearing_verifies_the_heading(self):
    for (legs, turns), v0 in ((case, v0) for case in self.CASES for v0 in (0., 2.)):
      with self.subTest(turn=turns[1], v0=v0):
        sim = self.drive(legs, turns, bearing_accuracy=1., v0=v0)
        self.assertLess(sim.peak, 3.)  # never fast enough for a raw bearing
        self.assertTrue(sim.ex.heading_ok)
        self.assertEqual(sim.ex.tracks[1].phase, 'done')
        self.assertEqual(len(sim.pulses()), 1)
        self.assertGreater(sim.edges[0][1], 0.)  # before the vertex
        self.assertFalse(any(text.startswith(("Turn missed", "Turn skipped")) for text in alerts_text(sim)))

  def test_without_a_heading_the_turn_is_skipped_with_its_cause(self):
    # a raw receiver's bearing (no accuracy reported) under 3 m/s: never verified
    for (legs, turns), v0 in ((case, v0) for case in self.CASES for v0 in (0., 2.)):
      with self.subTest(turn=turns[1], v0=v0):
        sim = self.drive(legs, turns, bearing_accuracy=0., v0=v0)
        self.assertFalse(sim.ex.heading_ok)
        self.assertEqual(sim.pulses(), [])
        skipped = [e for e in sim.events if e['event'] == 'skipped']
        self.assertEqual([e['cause'] for e in skipped], ['headingUnverified'])
        self.assertGreater(skipped[0]['d'], 0.)  # said before the junction
        self.assertIn("Turn skipped: heading uncertain", alerts_text(sim))
        self.assertNotIn("Turn missed", alerts_text(sim))
        self.assertEqual([g.reroute.reason for _, _, g in sim.log if g.reroute is not None][:1], [SKIPPED_TURN])


class TestTurnAfterATurn(Prefixed):
  """P-1: a second turn 10-25 m after a 90 deg right, through position.py, with the car 1.8 m right of the route and
  rounding each corner. The car's path through the first corner is about 6 m shorter than the route's, and position.py
  slews that correction into s, its published s_std carrying what is left (over the 4 m gate). The second turn is placed
  from where the tracker puts the car, s + residual, with the estimate's own std, so it is not skipped on the residual."""

  def test_second_turn_is_placed_through_the_first_ones_correction(self):
    gate, inflated = PROFILE.position.gate_std_m, []
    for second, gap in itertools.product(('Right', 'Left'), (10., 15., 20., 25.)):
      with self.subTest(second=second, gap=gap):
        sim = PathSim([(0., 300.), (90., gap), (180. if second == 'Right' else 0., 200.)], ['Ahead', 'Right', second])
        while not (sim.ex.tracks[2].phase in TERMINAL and sim.ex.active is None):
          sim.tick()
          self.assertLess(sim.now, 1080.)
        v2 = sim.maneuvers[2].s
        inflated.append(max(p.s_std for truth, _, p, _ in sim.rows if 0. < v2 - truth < gap))
        events = [e for e in sim.events if e.get('idx') == 2]
        self.assertEqual([(e['event'], e.get('cause')) for e in events if e['event'] in ('skipped', 'missed')], [])
        self.assertEqual(sim.ex.tracks[2].phase, 'done')
        pulses = [e for e in events if e['event'] == 'pulse']
        self.assertEqual(len(pulses), 1)
        self.assertGreater(pulses[0]['true_d'], 2.)  # before the vertex
        if pulses[0].get('residual'):  # placed through the correction: where the tracker put the car is where it was
          self.assertAlmostEqual(pulses[0]['d'], pulses[0]['true_d'], delta=1.5)
    self.assertGreater(max(inflated), gate)  # the published s_std did pass the gate on the way to the second turn


class PairSim(ChainSim):
  """ChainSim with a clear and an edge on the same tick applied clear first, as desire.py does (an edge started on the
  same intent frame survives the clear): the second turn's first pulse may go out on the tick the first one is done."""

  def _react(self, g, d):
    if g.counters.clear_seq != self.clear_seq:
      self.clear_seq, self.memory_until = g.counters.clear_seq, -math.inf
    if g.counters.pulse_seq != self.pulse_seq:
      self.pulse_seq = g.counters.pulse_seq
      if self.lat_active and g.desire != 'none':
        self.memory_until, self.memory_sign = self.now + DEFAULT_Q * DT, 1. if g.desire.endswith('Right') else -1.
        self.edges.append((self.now, d))


def drive_pair(second: str, gap: float) -> PairSim:
  """A curb-side right at 300 m from a route document, then `second` gap m on, driven from 8 m/s until the second ends."""
  heading = 180. if second == 'Right' else 0.
  sim = PairSim(derive(route_doc([(0., 300.), (90., gap), (heading, 200.)], ['Ahead', 'Right', second])), v=8.,
                 anchor_before=2.)
  sim.until(lambda g: sim.ex.tracks[2].phase in TERMINAL, limit_s=90.)
  return sim


class TestCloseTurns(unittest.TestCase):
  def test_turn_a_few_metres_after_a_turn(self):
    # EX-12: the second turn, 5-8 m after the first, comes up inside its 5 m turn-in once the first is done (startsBehind
    # before); that is too close only at the route's start, and underway its first pulse goes out at once (both sides),
    # and the turn is taken
    for second, gap in itertools.product(('Right', 'Left'), (5., 6., 7., 8.)):
      with self.subTest(second=second, gap=gap):
        sim = drive_pair(second, gap)
        self.assertEqual(sim.maneuvers[2].kind, 'turn')
        self.assertEqual([sim.ex.tracks[1].phase, sim.ex.tracks[2].phase], ['done', 'done'])
        self.assertEqual([e for e in sim.events if e['event'] in ('skipped', 'missed')], [])
        pulses = [e for e in sim.events if e['event'] == 'pulse' and e['idx'] == 2]
        self.assertEqual(len(pulses), 1)
        done1 = next(e['t'] for e in sim.events if e['event'] == 'done' and e['idx'] == 1)
        self.assertLessEqual(pulses[0]['t'] - done1, DT)
        self.assertGreater(pulses[0]['d'], 0.)
        self.assertNotIn("Turn skipped: too close at start", alerts_text(sim))
        # inside its turn-in there is no signal prompt: the turn is announced
        prompts = [a.text1 for t, _, g in sim.log for a in g.alerts if a.event == PROMPT and t >= done1]
        self.assertEqual(prompts[:1], [f"{second} turn ahead"])

  def test_route_start_inside_turn_in_still_skips(self):
    sim = Sim(curb_right(s=3.))
    g = sim.tick()
    self.assertEqual((g.phase, g.reroute.reason), ('skipped', SKIPPED_TURN))
    self.assertEqual([a.text1 for a in g.alerts], ["Turn skipped: too close at start"])

  def test_turn_behind_the_car_mid_route_is_already_passed(self):
    # EX6-UNREACHED-MIDROUTE-TEXT (stage3b review r6): a turn 1-3 m past the last one is behind the car when the last one
    # ends, and is skipped without a reroute. Mid-route the driver heard "Turn skipped: too close at start"
    for side, R in (('right', 8.), ('left', 12.)):
      for gap in (1., 2., 3.):
        with self.subTest(side=side, gap=gap):
          first = maneuver('turn', side, s=300., R=R)
          sim = ChainSim(route(first, maneuver('turn', side, s=300. + gap, R=R, step=2)), v=11.2, v_set=11.2)
          sim.until(lambda g, sim=sim: sim.ex.tracks[2].phase in TERMINAL, limit_s=80.)
          self.assertEqual(sim.ex.tracks[1].phase, 'done')
          skipped = [(e['idx'], e['cause'], e.get('behind')) for e in sim.events if e['event'] == 'skipped']
          self.assertEqual(skipped, [(2, ALREADY_PASSED, True)])
          said = [text for text in alerts_text(sim) if text.startswith("Turn skipped")]
          self.assertEqual(said, ["Turn skipped: already passed"])
          self.assertLessEqual(len(said[0]), len("Turn skipped: too close at start"))
          self.assertTrue(all(g.reroute is None for _, _, g in sim.log))  # the tracker tells whether it was taken


class TestSameSideAfterATurn(unittest.TestCase):
  def test_second_turn_is_not_over_rotation(self):
    # EX-8: right, then right 5-25 m on. The first turn's over-rotation watch ran for 30 m of odometer after its done and
    # counted the second turn's yaw as its own, past 90 + 30 deg: a false "TAKE CONTROL: Turning too far" for 79 ticks
    for gap in (5., 8., 12., 16., 20., 25.):
      with self.subTest(gap=gap):
        sim = drive_pair('Right', gap)
        self.assertEqual([sim.ex.tracks[1].phase, sim.ex.tracks[2].phase], ['done', 'done'])
        self.assertGreater(sim.ex._turned(sim.ex.tracks[1]), 90. + 30.)  # what the first turn's watch would have counted
        self.assertEqual([a.text2 for _, _, g in sim.log for a in g.alerts if a.event == 'tpNavTakeControl'], [])

  def test_over_rotation_after_done_still_warns(self):
    # no later turn committed: turning on past the angle + 30 deg after done is still the first turn's
    sim = Sim(curb_right(s=150., theta=45.), anchor_before=2., turn_to=90.)
    sim.until(lambda g: sim.ex.tracks[1].phase == 'done')
    sim.until(lambda g: any(a.text2 == "Turning too far" for a in g.alerts), limit_s=10.)
    self.assertIsNone(sim.ex.active)
    self.assertGreater(sim.turned, 45. + 30.)


class TestPromptPacing(unittest.TestCase):
  def test_urgent_alerts_on_one_tick_all_go_out(self):
    # EX-14: the urgent slot kept one alert per event per tick, so a second posted on that tick was lost
    alerts = Alerts()
    skipped, missed = Alert(SKIP, "Turn skipped: too fast"), Alert(SKIP, "Turn missed")
    alerts.post(skipped, urgent=True)
    alerts.post(missed, urgent=True)
    alerts.post(missed, urgent=True)
    self.assertEqual(alerts.raised(0.), (skipped, missed))
    self.assertEqual(alerts.raised(DT), ())

  def test_signal_prompt_is_not_held_behind_turn_ahead(self):
    # EX-14: a turn first seen inside its prompt distance (20-40 m after a turn) posted "Left turn ahead" and its "Signal
    # left" on the same tick, and the signal prompt went out CHIME_GAP_S (3.05 s) later, 11.9 m from the vertex at gap 20
    for gap in (20., 40.):
      with self.subTest(gap=gap):
        sim = drive_pair('Left', gap)
        done1 = next(e['t'] for e in sim.events if e['event'] == 'done' and e['idx'] == 1)
        prompts = [(t, a.text1) for t, _, g in sim.log for a in g.alerts if a.event == PROMPT and t >= done1]
        self.assertEqual(prompts[0], (done1, "Signal left: Road 2"))
        self.assertNotIn("Left turn ahead", [text for _, text in prompts])

  def test_turn_ahead_still_said_with_time_to_spare(self):
    # 60 m on, the signal prompt falls due more than a chime gap after the turn comes up: both are said, each on time
    sim = drive_pair('Left', 60.)
    done1 = next(e['t'] for e in sim.events if e['event'] == 'done' and e['idx'] == 1)
    prompts = [(t, d, a.text1) for t, d, g in sim.log for a in g.alerts if a.event == PROMPT and t >= done1]
    self.assertEqual([text for _, _, text in prompts[:2]], ["Left turn ahead", "Signal left: Road 2"])
    self.assertGreaterEqual(prompts[1][0] - prompts[0][0], CHIME_GAP_S - 1e-6)


class TestCurbSide(unittest.TestCase):
  """EX-17: two sources for the curb side. Each maneuver's curb flag (and corner, and pulse schedule) comes from the route's
  driving_side; the lanes were read from the side navd passes, modeld's convention from the driver's seat."""

  def test_lanes_read_from_the_routes_curb(self):
    # a left-driving route, a keep left (curb side there) to an exit, no lane data, the car in the lane away from the left
    # curb of a two-lane carriageway ('twoCurb' seen from the left); navd passes the right as the curb (a left-hand-drive
    # car). Read from the right, a move left is away from the curb and needs lane data: no lane change, the keep pulsed
    # from the wrong lane. Read from the route's curb, the lane change toward the ramp is asked first, as on the right.
    keep = maneuver('keep', 'left', s=1200., theta=-30., R=200., action='off ramp', road='Exit 12', curb=True)
    sim = Sim(route(keep), v=20., v_set=20., lines='twoCurb')
    g = sim.until(lambda g: g.lane_need != 'none' or g.phase in ('committed', 'skipped'))
    self.assertEqual((g.lane_need, g.phase), ('left', 'prepare'))
    self.assertAlmostEqual(sim.d, 800., delta=1.)
    texts = alerts_text(sim)
    self.assertIn("Route drives on the left: lanes read from the left", texts)
    self.assertEqual([(e['route'], e['car']) for e in sim.events if e['event'] == 'curbSide'], [('left', 'right')])

  def test_matching_sides_say_nothing(self):
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'done')
    self.assertFalse(any(text.startswith("Route drives on") for text in alerts_text(sim)))
    self.assertEqual([e for e in sim.events if e['event'] == 'curbSide'], [])


if __name__ == '__main__':
  unittest.main()
