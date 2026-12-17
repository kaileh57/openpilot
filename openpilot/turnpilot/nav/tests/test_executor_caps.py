"""Stage 3b (exec-caps): the speed cap never stands on a position the executor cannot use (EX-1), maneuvers close after a
manual one are handed to the driver with it (EX-6), the plan never raises the corner speed before turn-in (EX-7), and
the published command never accelerates the car past what it can still shed (EX-3, EX-4).

Driven through test_executor's simulated model and car.
"""
import math
import unittest

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.turnpilot.intent import NO_CAP
from openpilot.turnpilot.nav import speed_model
from openpilot.turnpilot.nav.executor import POSITION_UNTRUSTED, SKIPPED_TURN, Executor
from openpilot.turnpilot.nav.position import Progress
from openpilot.turnpilot.nav.speed_model import command, turn_speed
from openpilot.turnpilot.nav.tests.test_executor import (APPROACH, D_TI, DT, LIMITS, NO_COUNTS, PROFILE, T, Sim, curb_right, far_left,
                                                          make_model, maneuver, route, services, xyzt)

GATE = PROFILE.position.gate_std_m
RELEASE = APPROACH.release_past_vertex_m
WAITING = "Waiting for GPS"


def texts(sim: Sim) -> list[str]:
  return [a.text1 for _, _, g in sim.log for a in g.alerts]


def ended(g) -> bool:
  return g.phase in ('done', 'missed', 'skipped')


class TestNoPositionNoCap(unittest.TestCase):
  """EX-1: a cap is published only for a turn the executor could pulse, and a route it cannot place is announced."""

  def test_no_fix_no_cap_and_a_loud_wait(self):
    # an unposed route and no fix after onroad: Position moves s by odometry from 0 with s_std inf (f12_no_fix_cap.py)
    sim = Sim(route(maneuver('turn', 'right', s=150.), maneuver('turn', 'left', s=400., step=2)), v=13., v_set=13.,
              s_std=math.inf)
    sim.trusted = False
    sim.tick(int(40. / DT))
    self.assertGreater(sim.s, 420.)  # driven past both turns at cruise speed: nothing slowed the car
    self.assertTrue(all(g.v_target == NO_CAP for _, _, g in sim.log))
    self.assertEqual(texts(sim).count(WAITING), 1)
    said = sim.raised(WAITING)[0] - 1000.
    self.assertGreaterEqual(said, 2.9)  # not at every route start: a fix normally comes within a second or two
    self.assertLess(said, 3.5)
    self.assertTrue(all(a.event == 'tpNavHandback' for _, _, g in sim.log for a in g.alerts if a.text1 == WAITING))

  def test_posed_start_without_a_fix(self):
    # a posed route (s_std 50 m from parse's projection) and no fix: no cap anywhere, the turn skipped for its position
    sim = Sim(curb_right(s=150.), v=10., v_set=10., s_std=50.)
    sim.trusted = False
    g = sim.until(ended)
    self.assertEqual(g.phase, 'skipped')
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [POSITION_UNTRUSTED])
    self.assertTrue(all(g.v_target == NO_CAP for _, _, g in sim.log))
    self.assertAlmostEqual(sim.v, 10., places=6)
    self.assertEqual(texts(sim).count(WAITING), 1)

  def test_a_turn_passed_on_an_untrusted_reading_is_not_capped(self):
    # s_std 50: a correction moves d from 30 m to 2 m past the vertex in one tick (no jump test passes at 3 x 50 m), with
    # lateral off; the driver turns. The vertex the hold carries is 50 m uncertain: no 1.44 m/s crawl past it.
    ex = Executor(curb_right(s=300.), PROFILE, NO_COUNTS)
    now, s, yaw, v = 1000., 200., 0., 4.
    caps = []
    for i in range(int(20. / DT)):
      if i == 40:
        s += 32.
      sm = services(make_model(v), v, lat_active=False, yaw_deg=yaw)
      g = ex.step(Progress(s, 50., 0., 0., 'deadReckoning', False, None), sm, now)
      caps.append((300. - s, g.v_target))
      if 300. - s < 0.:
        yaw = min(yaw + 3., 90.)
      s += v * DT
      now += DT
    self.assertTrue(all(c == NO_CAP for _, c in caps), [c for c in caps if c[1] < NO_CAP][:3])

  def test_cap_does_not_flap_at_the_gate(self):
    # s_std wandering across the 4 m gate mid-approach: once placed, the cap is not dropped and re-raised tick by tick
    sim = Sim(curb_right(s=200.), v=10., v_set=10., anchor_before=2.)
    while sim.d > 60.:
      sim.tick()
    for i in range(int(4. / DT)):
      sim.s_std = GATE + 0.3 if i % 2 else GATE - 0.3
      sim.tick()
    flaps = sum(1 for (_, _, a), (_, _, b) in zip(sim.log[-80:-1], sim.log[-79:], strict=True) if (a.v_target == NO_CAP) != (b.v_target == NO_CAP))
    self.assertEqual(flaps, 0)
    self.assertTrue(all(g.v_target < NO_CAP for _, _, g in sim.log[-80:]))

  def test_no_wait_alert_on_a_good_fix(self):
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.until(ended)
    self.assertNotIn(WAITING, texts(sim))


class TestAfterManual(unittest.TestCase):
  """EX-6: a turn too close after a manual maneuver for the executor to reach is the driver's too, and says so."""

  @staticmethod
  def drive(gap: float, usable_from: float | None = None, past: float = 60., between: str | None = None):
    """A U-turn at 300 m, then a curb-side right `gap` m after it; the driver takes both, the car at 6 m/s. usable_from:
    the fix is untrusted and the position unusable (s_std 10 m) from the U-turn until this far past it. between: a step
    halfway between them that the executor does not act on ('none': a name change; 'straight': a turn label straight on)."""
    uturn = maneuver('manual', 'left', s=300., theta=-180., R=None, action='uturn', road='Back St')
    right = maneuver('turn', 'right', s=300. + gap, R=8., road='Elm St', step=3 if between else 2)
    mid = []
    if between == 'none':
      mid = [maneuver('none', 'none', s=300. + gap / 2., theta=0., action='new name', road='Elm St', step=2)]
    elif between == 'straight':
      mid = [maneuver('turn', 'straight', s=300. + gap / 2., theta=0., road='Elm St', step=2)]
    sim = Sim(route(uturn, *mid, right), target=1, v=6., v_set=6., follow_cap=False)
    while sim.s < right.s + past:
      if usable_from is not None:
        lost = 300. <= sim.s < 300. + usable_from
        sim.s_std, sim.trusted = (10., False) if lost else (1., True)
      sim.tick()
    return sim

  def test_close_turn_is_announced_with_the_manual(self):
    for gap in (10., 20., 28., 33.):
      with self.subTest(gap=gap):
        sim = self.drive(gap)
        handbacks = [a.text1 for _, _, g in sim.log for a in g.alerts if a.event == 'tpNavHandback']
        self.assertEqual(handbacks, ["U-turn ahead, then right turn: you take it"])
        self.assertEqual(sim.pulses(), [])
        self.assertEqual([e for e in sim.events if e['event'] in ('skipped', 'missed', 'behind')], [])
        self.assertTrue(all(g.reroute is None for _, _, g in sim.log))
        # "Navigation resumed" once, after both: the car is past the right turn too
        self.assertEqual(texts(sim).count("Navigation resumed"), 1)
        resumed = sim.raised("Navigation resumed")[0]
        self.assertLessEqual(next(d for t, d, _ in sim.log if t == resumed) + gap, 0.)
        # the folded turn keeps its cap, as any turn the driver takes, and the cap releases 10 m past it
        near = [(d + gap, g.v_target) for _, d, g in sim.log]  # (m to the right turn, vTarget)
        self.assertTrue(all(v < NO_CAP for d, v in near if 0. < d < 6.))
        self.assertTrue(all(v == NO_CAP for d, v in near if d < -RELEASE - 0.5))

  def test_steps_in_between_do_not_break_the_hand_over(self):
    # a name change, or a turn label straight on, between the U-turn and the right: the right is still named with the
    # U-turn, and "Navigation resumed" comes once, after both
    for between in ('none', 'straight'):
      for gap in (20., 33.):
        with self.subTest(between=between, gap=gap):
          sim = self.drive(gap, between=between)
          handbacks = [a.text1 for _, _, g in sim.log for a in g.alerts if a.event == 'tpNavHandback']
          self.assertEqual(handbacks, ["U-turn ahead, then right turn: you take it"])
          self.assertEqual([e for e in sim.events if e['event'] in ('skipped', 'missed', 'behind')], [])
          self.assertEqual(texts(sim).count("Navigation resumed"), 1)
          self.assertLessEqual(next(d for t, d, _ in sim.log if t == sim.raised("Navigation resumed")[0]) + gap, 0.)

  def test_a_turn_passed_while_the_position_was_lost_is_loud(self):
    # the manual maneuver cannot end until the position is usable again, 80 m past it; a turn 36-75 m after it was
    # passed meanwhile, and is said skipped for the position, never dropped with a bare 'behind' log. It is behind the car,
    # which may well have taken it: no reroute from the executor (on the route the tracker says so; off it navd reroutes)
    for gap in (36., 40., 50., 60., 75.):
      with self.subTest(gap=gap):
        sim = self.drive(gap, usable_from=80.)
        self.assertIn(WAITING, texts(sim))
        skipped = [e for e in sim.events if e['event'] == 'skipped']
        self.assertEqual([(e['idx'], e['cause'], e.get('behind')) for e in skipped], [(2, POSITION_UNTRUSTED, True)])
        self.assertIn("Turn skipped: position uncertain", texts(sim))
        self.assertTrue(all(g.reroute is None for _, _, g in sim.log))
        self.assertNotIn('behind', [e['event'] for e in sim.events])
    # first seen inside its turn-in, still ahead of the car: skipped and rerouted at once, as any turn met too late
    sim = self.drive(83., usable_from=80.)
    skipped = [e for e in sim.events if e['event'] == 'skipped']
    self.assertEqual([(e['idx'], e['cause'], e.get('behind')) for e in skipped], [(2, POSITION_UNTRUSTED, None)])
    self.assertEqual([g.reroute.reason for _, _, g in sim.log if g.reroute is not None][:1], [SKIPPED_TURN])
    # within the hand-over distance the turn is the driver's, announced with the manual maneuver, also when it ends late
    sim = self.drive(33., usable_from=80.)
    self.assertEqual([e for e in sim.events if e['event'] in ('skipped', 'missed', 'behind')], [])
    self.assertIn("U-turn ahead, then right turn: you take it", texts(sim))


def ramp_model(v: float, x0: float, length: float, radius: float, sign: float = -1., top_deg: float = 180.):
  """A plan at speed v whose curvature ramps (clothoid entry) from 0 to 1 / radius over `length` m from x0 ahead, and runs
  straight once its heading reaches top_deg (a plan that has not resolved the whole junction)."""
  msg = messaging.new_message('modelV2')
  m = msg.modelV2
  x = v * T
  k = np.clip((x - x0) / length, 0., 1.) / radius
  h = np.concatenate([[0.], np.cumsum(0.5 * (k[1:] + k[:-1]) * np.diff(x))])
  k = np.where(h >= math.radians(top_deg), 0., k)
  h = np.minimum(h, math.radians(top_deg))
  xyzt(m.position, x, np.zeros_like(x))
  xyzt(m.orientation, np.zeros_like(h), np.zeros_like(h), sign * h)
  xyzt(m.velocity, np.full_like(x, v), np.zeros_like(x))
  xyzt(m.orientationRate, np.zeros_like(h), np.zeros_like(h), sign * v * k)
  return msg.as_reader().modelV2


class TestPlanCorner(unittest.TestCase):
  """EX-7: the plan's corner never raises the cap before turn-in; from turn-in it may, once the plan has shown the whole
  corner, and a later, tighter reading takes the raise back. A wider first reading (a clothoid entry partly in view, a
  plan that has not resolved the junction) therefore never sends the car into the real corner fast."""

  def test_wide_first_reading_never_speeds_up_the_approach(self):
    # f13_plan_radius.py, f13c_late_tighten.py: the plan shows a wider corner (whole, so it may raise the speed from
    # turn-in), then the route's from until_d on: before turn-in, at it, at the vertex, or 2-4 m past it
    for maker, R in ((curb_right, 8.), (far_left, 8.), (far_left, 12.)):
      v_turn = turn_speed(R, LIMITS).v_turn
      for wide in (15., 25., 40.):
        for until_d in (10., 5., 4., 3., 2., 0., -2., -4.):
          with self.subTest(side=maker(s=1.)[1].side, R=R, wide=wide, until_d=until_d):
            sim = Sim(maker(s=200., R=R), v=10., anchor_before=2.)
            sim.plan_R = wide
            arrival = at_vertex = at_tightening = None
            left_at_switch = 90.
            for _ in range(int(60. / DT)):
              if sim.d <= until_d and sim.plan_R is not None:
                sim.plan_R, at_tightening, at_d = None, sim.v, sim.d
                left_at_switch = 90. - sim.ex._turned(sim.ex.tracks[1]) if sim.ex.tracks[1].latch is not None else 90.
              d = sim.d
              g = sim.tick()
              t = sim.ex.tracks[1]
              if d > D_TI:  # before turn-in the plan never raises the corner speed
                self.assertLessEqual(g.v_turn, v_turn + 1e-6)
              if g.phase in ('committed', 'executing'):
                # from turn-in a raise never climbs faster than the approach curve's mirror image
                rise = math.sqrt(v_turn ** 2 + 2. * APPROACH.decel_mps2 * max(D_TI - t.d, 0.)) - APPROACH.command_offset_mps
                self.assertLessEqual(g.v_target, max(command(t.d, v_turn, APPROACH, D_TI), rise) + 1e-6)
                # and a tighter reading takes it back at once, while the plan shows a corner (the simulated model shows
                # its arc while the pulse is in its memory) with enough of it left (plan_heading_min_deg within 3 s)
                shows = sim.memory_until > sim.now
                if d <= until_d - 0.5 and shows and left_at_switch >= PROFILE.response.plan_heading_min_deg + 10.:
                  self.assertLessEqual(g.v_target, command(t.d, v_turn, APPROACH, D_TI) + 1e-6)
              if arrival is None and sim.d <= D_TI:
                arrival = sim.v
              if at_vertex is None and sim.d <= 0.:
                at_vertex = sim.v
              if ended(g):
                break
            self.assertEqual(g.phase, 'done')
            self.assertLessEqual(arrival, v_turn + APPROACH.skip_tol_rate_mps)
            if at_tightening is not None and at_d <= D_TI:  # a tighter reading after turn-in (none once the turn is done)
              # finds the car no faster than the rise allows there
              rise = math.sqrt(v_turn ** 2 + 2. * APPROACH.decel_mps2 * (D_TI - at_d)) - APPROACH.command_offset_mps
              self.assertLessEqual(at_tightening, max(rise, v_turn) + APPROACH.skip_tol_rate_mps)
            if until_d > 0.:
              self.assertLessEqual(at_vertex, v_turn + APPROACH.skip_tol_rate_mps)

  def test_whole_wide_corner_raises_the_cap_from_turn_in(self):
    # route R 8, and the plan shows the whole corner at R 20 from the response on: the car still reaches turn-in at the
    # route corner's speed, and from turn-in takes the wide corner at its own speed, not at 1.44 m/s
    route_v = turn_speed(8., LIMITS).v_turn
    wide_v = turn_speed(20., LIMITS).v_turn
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.plan_R = 20.
    sim.until(lambda g: g.phase == 'committed')
    g = sim.until(lambda g: sim.d <= D_TI + 0.5)
    self.assertIn('responded', [e['event'] for e in sim.events])
    self.assertAlmostEqual(g.v_turn, route_v, places=6)
    sim.until(lambda g: sim.d <= D_TI)
    self.assertLessEqual(sim.v, route_v + APPROACH.skip_tol_rate_mps)
    g = sim.until(lambda g: sim.d <= D_TI - 3.)
    self.assertAlmostEqual(g.v_turn, wide_v, places=6)
    d = sim.ex.tracks[1].d
    self.assertAlmostEqual(g.v_target, speed_model.corner_command(d, route_v, wide_v, APPROACH, D_TI), places=6)
    self.assertGreater(g.v_target, command(d, route_v, APPROACH, D_TI))
    sim.until(lambda g: sim.d <= -4.)
    self.assertGreater(sim.v, route_v + 0.5)  # the wide corner is not crawled
    self.assertEqual(sim.until(ended).phase, 'done')

  def test_corner_complete_only_when_the_plan_shows_it(self):
    min_turn, margin = PROFILE.response.plan_heading_min_deg, PROFILE.pulse.done_margin_deg
    for v in (3., 4.5, 6.):
      with self.subTest(v=v):
        # the first qualifying reading of a 15 m clothoid entry into R 8: plan_radius reads it wide (f13b: 15.1 m)
        first = x_first = None
        for x0 in np.arange(40., -0.01, -0.25):
          if speed_model.plan_radius(ramp_model(v, x0, 15., 8.), -1., min_turn) is not None:
            first, x_first = speed_model.plan_radius(ramp_model(v, x0, 15., 8.), -1., min_turn), x0
            break
        self.assertGreater(first, 12.)
        # the whole plan holds the corner: complete, at the corner's own radius
        radius, complete = speed_model.plan_corner(ramp_model(v, x_first, 15., 8.), -1., min_turn, 90., margin)
        self.assertTrue(complete)
        self.assertAlmostEqual(radius, 8., delta=0.1)
        # a plan whose heading tops out at 50 deg has not shown the corner: incomplete, and still read wide
        radius, complete = speed_model.plan_corner(ramp_model(v, x_first, 15., 8., top_deg=50.), -1., min_turn, 90., margin)
        self.assertFalse(complete)
        self.assertGreater(radius, 8.5)
    # a 120 deg corner at 1.2 m/s: the 10 s plan ends 12 m on, 86 deg into it: incomplete
    radius, complete = speed_model.plan_corner(ramp_model(1.2, 0., 0.01, 8.), -1., min_turn, 120., margin)
    self.assertFalse(complete)
    self.assertTrue(speed_model.plan_corner(ramp_model(1.2, 0., 0.01, 8.), -1., min_turn, 90., margin)[1])


class ChainSim(Sim):
  """Sim whose model and car move on to the next turn once the one they act on ends, so two turns can be driven."""

  def tick(self, n: int = 1):
    for _ in range(n):
      g = super().tick()
      t = self.ex.tracks[self.target]
      if t.phase in ('done', 'skipped', 'missed') or t.passed:
        nxt = next((i for i in range(self.target + 1, len(self.maneuvers)) if self.maneuvers[i].kind in ('turn', 'keep')), None)
        if nxt is not None:
          self.target, self.turned, self.turning = nxt, 0., False
    return g


def corner(kind: str):
  """The right (curb side, R 8) and the left (far side, R 12) of the EX-3 acceptance."""
  return (lambda s: curb_right(s=s, R=8.)) if kind == 'right' else (lambda s: far_left(s=s, R=12.))


class TestApproachHold(unittest.TestCase):
  """EX-3, EX-4: below the approach curve (after a stop, from a slow start, behind the last turn's cap) the command never
  pulls the car up to a speed it cannot shed by turn-in, and the skip test integrates exactly that command."""

  def drive(self, sim: Sim, idx: int = 1, until: float = 60.):
    """Drive until maneuver idx ends; (phase, speed at its turn-in, vTarget above its own command)."""
    t = sim.ex.tracks[idx]
    arrival, over = None, []
    for _ in range(int(until / DT)):
      g = sim.tick()
      if sim.target == idx:
        if arrival is None and sim.d <= D_TI:
          arrival = sim.v
        if t.speed is not None and g.v_target > command(t.d, t.speed.v_turn, APPROACH, D_TI) + 1e-9 and t.d > D_TI:
          over.append((round(t.d, 2), g.v_target))
      if t.phase in ('done', 'skipped', 'missed'):
        break
    return t.phase, arrival, over

  def test_stop_then_go(self):
    # f3e: a stop line 8-40 m before the vertex (stopped 3 s), then green; before, rights stopped 12-30 m and lefts
    # 20-40 m were skipped too fast, and lefts stopped at 12/15 m after commit reached turn-in at 2.97/3.16 (limit 2.86)
    for kind in ('right', 'left'):
      v_turn = turn_speed(8. if kind == 'right' else 12., LIMITS).v_turn
      for d_stop in (8., 10., 12., 15., 20., 25., 30., 40.):
        with self.subTest(kind=kind, d_stop=d_stop):
          sim = Sim(corner(kind)(200.), v=8.94, v_set=8.94, anchor_before=2.)
          while sim.d > d_stop + 15.:
            sim.tick()
          sim.follow_cap, sim.should_stop = False, True  # the model stops the car at the line
          while sim.d > d_stop and sim.v > 0.:
            sim.v = max(sim.v - 1.5 * DT, 0.3) if sim.d > d_stop + 0.3 else 0.
            sim.tick()
          sim.v = sim.a = 0.
          sim.tick(int(3. / DT))
          sim.should_stop, sim.follow_cap = False, True
          sim.a_cruise = sim.a_target = 0.
          phase, arrival, over = self.drive(sim)
          self.assertEqual(phase, 'done')
          self.assertLessEqual(arrival, v_turn + APPROACH.skip_tol_rate_mps)
          self.assertEqual(over, [])

  def test_start_from_slow(self):
    # f3d: the route starts, or the car is first placed, 10-60 m before the vertex at 0-2 m/s with cruise set at 20 mph
    for kind in ('right', 'left'):
      v_turn = turn_speed(8. if kind == 'right' else 12., LIMITS).v_turn
      for d0 in (10., 15., 20., 30., 40., 50., 60.):
        for v0 in (0., 1., 2.):
          with self.subTest(kind=kind, d0=d0, v0=v0):
            sim = Sim(corner(kind)(d0), v=v0, v_set=8.94, anchor_before=2.)
            phase, arrival, over = self.drive(sim)
            self.assertEqual(phase, 'done')
            self.assertLessEqual(arrival, v_turn + APPROACH.skip_tol_rate_mps)
            self.assertEqual(over, [])

  def test_turn_close_after_a_turn(self):
    # f3b, f3c: a curb-side right, then a turn 20-60 m on. The last turn's cap holds the car at 1.44 m/s until 10 m past
    # its vertex; the skip test, integrating only the next turn's own command, used to predict 3.06-3.15 m/s at its
    # turn-in and skip it while the closed loop took it at 2.77
    for second, R in (('left', 12.), ('right', 8.)):
      v_turn = turn_speed(R, LIMITS).v_turn
      for gap in (20., 25., 30., 35., 40., 50., 60.):
        with self.subTest(second=second, gap=gap):
          first = maneuver('turn', 'right', s=300., R=8.)
          nxt = maneuver('turn', second, s=300. + gap, R=R, road='Oak St', step=2)
          sim = ChainSim(route(first, nxt), v=8., anchor_before=2.)
          phase, arrival, over = self.drive(sim, idx=2, until=90.)
          self.assertEqual(sim.ex.tracks[1].phase, 'done')
          self.assertEqual(phase, 'done')
          self.assertLessEqual(arrival, v_turn + APPROACH.skip_tol_rate_mps)
          self.assertEqual(over, [])

  def test_prediction_moves_off_from_a_stop(self):
    # the skip test's integration ended at once at v = 0, so a car stopped 30 m before a turn was predicted to reach it at
    # 0 m/s and skipped on its first moving tick (f14)
    v_turn = turn_speed(8., LIMITS).v_turn
    self.assertGreater(speed_model.turn_in_speed(0., 0., 0., 30., v_turn, 8.94, APPROACH, D_TI), v_turn)
    # what NavSpeed is sent from there under the hold reaches turn-in inside the tolerance
    caps = [speed_model.Cap(30., v_turn, v_turn)]
    aim = v_turn + APPROACH.skip_tol_rate_mps - 0.05
    hold = speed_model.approach_hold(0., 0., 0., caps, 0, aim, 8.94, APPROACH, D_TI)
    self.assertLess(hold, command(30., v_turn, APPROACH, D_TI))
    self.assertLessEqual(speed_model.predict(0., 0., 0., caps, 0, 8.94, hold, APPROACH, D_TI), aim)
    # on or above the curve there is no hold: plan 5.8's approach is unchanged
    self.assertEqual(speed_model.approach_hold(8.94, 0., 0., [speed_model.Cap(200., v_turn, v_turn)], 0, aim, 8.94, APPROACH,
                                               D_TI), math.inf)


if __name__ == '__main__':
  unittest.main()
