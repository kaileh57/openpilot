"""Stage 3b (exec-caps): the speed cap never stands on a position the executor cannot use (EX-1), maneuvers close after a
manual one are handed to the driver with it (EX-6), the plan never raises the corner speed before turn-in (EX-7), and
the published command never accelerates the car past what it can still shed (EX-3, EX-4). Stage 3c: a fix that becomes
usable inside the pulse window never commits a pulse at speed (EX1-UNPLACED-COMMIT), and a coarse estimate is capped on
its near edge, so such turns are turned rather than skipped (EX1-SKIPS-WHERE-BASE-TURNED); the approach hold moves with
the law and never restarts from the floor. Stage 3d: once a turn is judged too fast, one low reading cannot commit it
(R2-GUARD-FLICKER), and a committed turn's hold stays at its floor rather than release (R1-HOLD-GIVEUP-AFTER-COMMIT).

Driven through test_executor's simulated model and car.
"""
import contextlib
import math
import unittest
from unittest import mock

import numpy as np

import openpilot.cereal.messaging as messaging
import openpilot.turnpilot.nav.tests.test_executor as sim_module
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.turnpilot.intent import NO_CAP
from openpilot.turnpilot.nav import speed_model
from openpilot.turnpilot.nav.executor import FIRST_TRIGGERS, POSITION_UNTRUSTED, SKIPPED_TURN, TOO_FAST, Executor
from openpilot.turnpilot.nav.position import Progress
from openpilot.turnpilot.nav.speed_model import command, skip_tolerance, turn_speed
from openpilot.turnpilot.nav.tests.test_executor import (APPROACH, D_TI, DT, LIMITS, NO_COUNTS, PROFILE, T, Sim, curb_right, far_left,
                                                          make_model, maneuver, route, services, xyzt)

GATE = PROFILE.position.gate_std_m
RELEASE = APPROACH.release_past_vertex_m
WAITING = "Waiting for GPS"


def texts(sim: Sim) -> list[str]:
  return [a.text1 for _, _, g in sim.log for a in g.alerts]


def ended(g) -> bool:
  return g.phase in ('done', 'missed', 'skipped')


@contextlib.contextmanager
def one_reading_off(sim: Sim, when, d_ego: float = 0., d_target: float = 0.):
  """On the first tick when(sim) holds, the aEgo and aTarget READINGS the executor gets are off by d_ego and d_target (one
  50 ms reading); the Sim car's own dynamics stay exact. Yields a dict whose 'tick' is that tick's index in sim.log."""
  real, state = sim_module.services, {'tick': None}

  def services(model, v, a, *args, a_target=0., **kw):
    if state['tick'] is None and when(sim):
      state['tick'] = len(sim.log)
      a, a_target = a + d_ego, a_target + d_target
    return real(model, v, a, *args, a_target=a_target, **kw)
  with mock.patch.object(sim_module, 'services', services):
    yield state


def drive_turn(sim: Sim, idx: int = 1, limit_s: float = 60.) -> dict:
  """Drive until maneuver idx ends: its phase and cause, the tick index of its first pulse (or None), and the true speed
  where the executor's d reaches turn-in after commit (None without a pulse)."""
  t = sim.ex.tracks[idx]
  first, v_ti = None, None
  for _ in range(int(limit_s / DT)):
    sim.tick()
    if first is None and any(e['event'] == 'pulse' and e.get('idx') == idx for e in sim.events):
      first = len(sim.log) - 1
    if v_ti is None and t.latch is not None and t.d <= D_TI:
      v_ti = sim.v
    if t.phase in ('done', 'skipped', 'missed'):
      break
  return {'phase': t.phase, 'cause': t.cause, 'first': first, 'v_ti': v_ti}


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

  def test_committed_turn_keeps_its_hold(self):
    # R1-HOLD-GIVEUP-AFTER-COMMIT (stage3c review r1): a left (R 25, lateral-bound) from a stop 25 m out commits at 19.9 m
    # with the hold on a knife edge, pred(floor) = aim. One aEgo reading 0.05-0.2 m/s^2 high after commit found no hold
    # down to the floor, approach_hold returned inf ('the skip test decides') though no skip test runs after commit, and
    # the plain curve pulled the car into turn-in at 6.05 m/s (limit 5.98). Committed, the hold stays at its floor
    speed = turn_speed(25., LIMITS)
    limit = speed.v_turn + skip_tolerance(speed, APPROACH)
    for d_ego in (0., 0.05, 0.1, 0.2):
      with self.subTest(d_ego=d_ego):
        sim = Sim(far_left(s=25., R=25.), v=0., v_set=11.2)
        t = sim.ex.tracks[1]
        with one_reading_off(sim, lambda sim, t=t: t.latch is not None and t.d <= 19.5, d_ego=d_ego):
          run = drive_turn(sim)
        self.assertEqual(run['phase'], 'done')
        self.assertLessEqual(run['v_ti'], limit, run)
        self.assertGreaterEqual(run['v_ti'], speed.v_turn - APPROACH.command_floor_mps, run)  # held, not crawled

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

  def test_hold_moves_with_the_law(self):
    # stage3b review: a far-side left approached below the curve, the car not following vTarget (a driver on the pedal,
    # or the planner's own lag), accelerating with aEgo/aTarget exact or noisy. On the 25 m corner (0.5 m/s^2) a warm
    # start that failed restarted the search from the floor and published floor + 3.1 m/s for a tick: 38 one-tick drops
    # of the held vTarget over 0.5 m/s, up to 4 m/s under the hold the law itself gives (an unbudgeted search from
    # scratch). On the 12 m corner (1.5 m/s^2) the hold starts with the law 7 m/s under the command: found to 0.1 m/s
    from unittest import mock
    import openpilot.turnpilot.nav.executor as executor_module
    real = speed_model.approach_hold

    for R, v0, accel, noise in ((25., 3., 0.5, 0.), (25., 3., 0.5, 0.3), (12., 2., 1.5, 0.)):
      with self.subTest(R=R, accel=accel, noise=noise):
        ticks = []

        def spy(*args, ticks=ticks, **kw):
          out = real(*args, **kw)
          ticks.append((out, real(*args[:-1], math.inf, 10_000, **kw)))  # the law's own hold: from scratch, no budget
          return out
        sim = Sim(far_left(s=110., R=R), v=v0, v_set=15., follow_cap=False)
        rng = np.random.default_rng(0)
        prev = None
        drops, under = [], []
        with mock.patch.object(executor_module, 'approach_hold', spy):
          while sim.ex.tracks[1].phase not in ('done', 'skipped', 'missed') and sim.d > D_TI:
            a = accel if sim.v < 12. else 0.
            sim.a, sim.a_target = a + rng.normal(0., noise), a + rng.normal(0., noise)
            sim.v += a * DT
            ticks.clear()
            g = sim.tick()
            held, law = ticks[-1] if ticks else (math.inf, math.inf)
            if math.isfinite(held):
              under.append(min(law, NO_CAP) - held)
              if prev is not None and math.isfinite(prev[0]) and prev[1] - g.v_target > 0.5:
                drops.append((round(sim.d, 1), round(prev[1], 2), round(g.v_target, 2), round(law, 2)))
            prev = (held, g.v_target)
        self.assertGreater(len(under), 0)  # the hold was engaged on this approach
        self.assertLess(max(under), 0.5, drops)  # never more than the search's resolution under the law
        if R == 25. and noise == 0.:
          self.assertGreater(len(under), 100)
          self.assertEqual(drops, [])  # the law moves smoothly here, and so does the held command


# the demo drive's first approach (stage3b review r1b/r1c): est_std against metres driven from a cold first fix
COLD_DRIVEN = [0., 1., 2.3, 3.6, 5.4, 7.3, 9.0, 11.2, 13.3, 15.2, 16.4, 17.9, 20.]
COLD_STD = [22.98, 19.06, 14.1, 11.1, 9.15, 7.94, 7.03, 6.33, 5.77, 5.4, 5.07, 2.13, 1.8]


def reachable(d: float, v_turn: float, tol: float) -> float:
  """The highest speed at d m from the vertex from which braking at the binding cruise law's a_cruise_min (1.5 m/s^2)
  still reaches turn-in at v_turn + tol. A first pulse sent faster commits the car to a corner it cannot slow for."""
  return math.sqrt((v_turn + tol) ** 2 + 2. * abs(APPROACH.a_cruise_min_mps2) * max(d - D_TI, 0.))


def late_fix(sim: Sim, idx: int = 1, setup=lambda sim: None, limit_s: float = 120.):
  """Drive until maneuver idx ends, calling setup(sim) before each tick. Returns (phase, the first pulse as (d, v, the
  skip count on that tick) or None, speed at turn-in, whether a skip was said)."""
  t = sim.ex.tracks[idx]
  at, first, v_ti = {}, None, None
  for _ in range(int(limit_s / DT)):
    setup(sim)
    at[round(sim.now, 3)] = (sim.d, sim.v)
    sim.tick()
    if first is None:
      pulse = next((e for e in sim.pulses() if e.get('idx') == idx and e['trigger'] in FIRST_TRIGGERS), None)
      if pulse is not None:
        first = (*at[round(pulse['t'], 3)], t.fast_frames)
    if v_ti is None and sim.d <= D_TI:
      v_ti = sim.v
    if t.phase in ('done', 'skipped', 'missed'):
      break
  said = any(text.startswith("Turn skipped") for text in texts(sim))
  return t.phase, first, v_ti, said


class TestLateFix(unittest.TestCase):
  """EX1-UNPLACED-COMMIT and EX1-SKIPS-WHERE-BASE-TURNED (stage3b review r1c-r1f, r2-r2d). The Sim is kinematic: it
  turns the car at any speed once the model has the pulse, so these assert on the speed at the first pulse and at
  turn-in, not on the outcome label."""

  def assertNoPulseAtSpeed(self, run, R: float) -> None:
    phase, first, v_ti, said = run
    speed = turn_speed(R, LIMITS)
    tol = skip_tolerance(speed, APPROACH)
    if first is None:
      self.assertTrue(said or phase == 'done', run)  # no pulse: a skip is said (or the driver took it unpulsed)
      return
    d, v, counted = first
    self.assertLessEqual(v, reachable(d, speed.v_turn, tol), run)
    self.assertEqual(counted, 0, run)  # a tick that counts toward the skip never also commits
    self.assertLessEqual(v_ti, speed.v_turn + tol, run)

  def test_placed_inside_the_window_at_speed_is_never_pulsed(self):
    # the invariant at the commit point, with no cap to help: the estimate is beyond any cap (s_std 30) until the fix
    # comes good inside the far lead (20 m) or the curb window, at 11-13 m/s. The tree pulsed the left at cruise speed
    for maker, R, anchor in ((far_left, 12., None), (curb_right, 8., 2.)):
      for v0 in (11.2, 13.4):
        for d_back in (19.5, 17.5, 16.):
          with self.subTest(side=maker(s=1.)[1].side, v0=v0, d_back=d_back):
            sim = Sim(maker(s=400., R=R), v=v0, v_set=v0, s_std=30., anchor_before=anchor)

            def setup(sim, d_back=d_back):
              sim.s_std, sim.trusted = (30., False) if sim.d > d_back else (1.5, True)
            run = late_fix(sim, setup=setup)
            self.assertNoPulseAtSpeed(run, R)
            self.assertIsNone(run[1])
            self.assertIn(TOO_FAST, [e['cause'] for e in sim.events if e['event'] == 'skipped'])

  def test_cold_start_before_a_turn(self):
    # r1c, r1d: a route started from a stop d0 m before the turn, the first fix cold (est_std 23 m decaying with distance
    # driven). The tree pulsed the 35 m left at 8.2 m/s (turn-in 10.1, v_turn 2.71) and skipped the rest too fast
    for side, R in (('right', 7.), ('left', 12.)):
      for v_set in (11.2, 15.6):
        for d0 in (35., 45., 58.5, 70., 90.):
          with self.subTest(side=side, v_set=v_set, d0=d0):
            sim = Sim(route(maneuver('turn', side, s=d0, R=R)), v=0., v_set=v_set, s_std=COLD_STD[0])

            def setup(sim):
              sim.s_std = float(np.interp(sim.s, COLD_DRIVEN, COLD_STD))
            run = late_fix(sim, setup=setup)
            self.assertNoPulseAtSpeed(run, R)
            self.assertEqual(run[0], 'done', run)  # slowed on the near edge while coarse, and turned

  def test_gps_gap_ending_in_the_window(self):
    # r2, r2b: dead reckoning (s_std rising 5 % of the distance, to 6 m, untrusted) from 200 m until the fix is back
    # d_back m before a far-side left (R 12) or a curb right whose edge opens 6-8 m before the vertex
    cases = [(far_left, 12., None, d_back) for d_back in (19., 17., 16.)]
    cases += [(curb_right, 8., anchor, d_back) for anchor in (6., 8.) for d_back in (19., 14., 11.)]
    for maker, R, anchor, d_back in cases:
      for v0 in (11.2, 13.4):
        with self.subTest(side=maker(s=1.)[1].side, anchor=anchor, d_back=d_back, v0=v0):
          sim = Sim(maker(s=400., R=R), v=v0, v_set=v0, anchor_before=anchor)

          def setup(sim, d_back=d_back):
            lost = d_back < sim.d <= 200.
            sim.trusted = not lost
            sim.s_std = 1. + (min(5., 0.05 * (200. - sim.d)) if lost else 0.)
          run = late_fix(sim, setup=setup)
          self.assertNoPulseAtSpeed(run, R)
          if d_back > 12.5:  # usable again before the curb window's centre: turned (at 11 m the gate skips it, loudly)
            self.assertEqual(run[0], 'done', run)

  def test_fix_improves_inside_the_window(self):
    # r1e, r1_coarse_then_good: a trusted but coarse fix (s_std 6 m) on the approach, good (1 m) from d_good on
    for maker, R, anchor in ((far_left, 12., None), (curb_right, 8., 2.)):
      for v0 in (11.2, 13.4):
        for d_good in (60., 45., 30., 19.5, 16.5):
          with self.subTest(side=maker(s=1.)[1].side, v0=v0, d_good=d_good):
            sim = Sim(maker(s=400., R=R), v=v0, v_set=v0, s_std=6., anchor_before=anchor)

            def setup(sim, d_good=d_good):
              if sim.d <= d_good:
                sim.s_std = 1.
            run = late_fix(sim, setup=setup)
            self.assertNoPulseAtSpeed(run, R)
            self.assertEqual(run[0], 'done', run)

  def test_gps_gap_with_the_tracker(self):
    # r2c, r2d: position.py in the loop. No fix from d_lost to d_back before a left after a 500 m leg: the tracker dead
    # reckons (est_std to 15.6 m over 300 m), then the fixes resume. The tree pulsed at 9.8-13.4 m/s after gaps of 110 m
    # and more (turn-in 10.5-13.1 m/s, v_turn 2.71)
    from openpilot.turnpilot.nav.tests.test_executor_phases import PositionSim, route_doc

    class DropSim(PositionSim):
      lost = (math.inf, math.inf)

      def progress(self):
        if self.lost[1] < self.d <= self.lost[0]:
          self.frames = 1  # odd: no fix this tick
        return super().progress()

    for v0 in (11.2, 13.4):
      for d_lost, d_back in ((300., 19.), (200., 18.), (110., 18.)):
        with self.subTest(v0=v0, d_lost=d_lost, d_back=d_back), OpenpilotPrefix():
          sim = DropSim(route_doc([(0., 500.), (270., 300.)], ['Ahead', 'Left']), 1., v=v0, v_set=v0)
          sim.lost = (d_lost, d_back)
          idx = sim.target = next(i for i, m in enumerate(sim.maneuvers) if m.kind == 'turn')
          run = late_fix(sim, idx)
          self.assertNoPulseAtSpeed(run, sim.maneuvers[idx].R)
          self.assertEqual(run[0], 'done', run)

  def test_accepted_at_speed_is_skipped(self):
    # r1f, control: a route placed from its first tick at 11-13 m/s, the turn 30 or 50 m ahead: skipped too fast with no
    # pulse, as before; 80 m ahead it is slowed for and turned
    from openpilot.turnpilot.nav.tests.test_executor_phases import PositionSim, route_doc
    for side in ('Left', 'Right'):
      for v0 in (11.2, 13.4):
        for lead in (30., 50., 80.):
          with self.subTest(side=side, v0=v0, lead=lead), OpenpilotPrefix():
            sim = PositionSim(route_doc([(0., lead), (270. if side == 'Left' else 90., 300.)], ['Ahead', side]), 1., v=v0,
                              v_set=v0)
            idx = sim.target = next(i for i, m in enumerate(sim.maneuvers) if m.kind == 'turn')
            run = late_fix(sim, idx)
            self.assertNoPulseAtSpeed(run, sim.maneuvers[idx].R)
            if lead < 80.:
              self.assertIsNone(run[1], run)
              self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [TOO_FAST])
            else:
              self.assertEqual(run[0], 'done', run)

  def test_coarse_cap_reaches_only_a_window(self):
    # a coarse estimate that never comes good is capped on its near edge and skipped at the gate, loudly, the cap released
    # with the skip; an estimate beyond COARSE_STD_M (here 25 m, a cold first fix) is not capped at all (EX-1)
    for coarse, capped in ((10., True), (19.5, True), (25., False)):
      with self.subTest(coarse=coarse):
        sim = Sim(curb_right(s=300.), v=11.2, v_set=11.2, s_std=coarse)
        g = sim.until(ended)
        self.assertEqual(g.phase, 'skipped')
        self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [POSITION_UNTRUSTED])
        self.assertEqual(sim.pulses(), [])
        self.assertEqual(any(g.v_target < NO_CAP for _, _, g in sim.log), capped)
        self.assertEqual(g.v_target, NO_CAP)  # released with the skip
        # near edge: d less the std beyond the gate, never the estimate itself
        before = [(d, g.v_target) for _, d, g in sim.log if g.phase != 'skipped' and g.v_target < NO_CAP]
        v_turn = turn_speed(8., LIMITS).v_turn
        for d, cap in before:
          self.assertAlmostEqual(cap, command(d - (coarse - GATE), v_turn, APPROACH, D_TI), delta=0.25)


class TestCommitGuard(unittest.TestCase):
  """R2-GUARD-FLICKER (stage3c review r2b): the commit guard has the skip's debounce. Once a turn is judged too fast, its
  first pulse waits for skip_frames consecutive verdicts that say it is not; a turn never judged fast pulses at once."""

  def test_one_low_reading_during_the_skip_count_does_not_commit(self):
    # far-side lefts placed at once, the car accelerating toward them: with exact readings each is skipped too fast with
    # no pulse. One tick's aTarget (or aEgo and aTarget) reading low, after k fast verdicts, read 'not fast' and committed
    # the pulse: turn-in 3.1 / 3.75 / 6.09 m/s against limits 2.86 / 2.86 / 5.98
    cases = [(12., 14., 3., 1.5, 0., -0.2, k) for k in (1, 2, 3)]
    cases += [(12., 12., 3., 1.5, -0.5, -0.5, k) for k in (1, 2, 3)]
    cases += [(25., 20., 8., 0., 0., -0.2, k) for k in (1, 2, 3, 4)]
    cases += [(25., 20., 8., 0., -0.1, -0.1, 1)]
    for R, d0, v0, a0, d_ego, d_target, k in cases:
      with self.subTest(R=R, d0=d0, v0=v0, d_ego=d_ego, d_target=d_target, k=k):
        sim = Sim(far_left(s=d0, R=R), v=v0, v_set=11.2)
        sim.a = sim.a_target = sim.a_cruise = a0
        t = sim.ex.tracks[1]
        with one_reading_off(sim, lambda sim, t=t, k=k: t.latch is None and t.fast_frames == k, d_ego, d_target) as blip:
          run = drive_turn(sim)
        self.assertIsNotNone(blip['tick'])  # the count did reach k
        self.assertIsNone(run['first'], run)
        self.assertEqual((run['phase'], run['cause']), ('skipped', TOO_FAST))
        self.assertIn("Turn skipped: too fast", texts(sim))

  def test_released_after_skip_frames_calm_verdicts(self):
    # a left approached on the curve from cruise, its far lead (20 m) due on the tick one high aEgo/aTarget reading judges
    # it too fast: it pulses on the skip_frames-th calm verdict after that one, not before, and is turned. Exact readings
    # pulse on that very tick
    frames = APPROACH.skip_frames
    for R, v0 in ((12., 11.2), (25., 8.94)):
      for d_a in (0., 3.):
        with self.subTest(R=R, v0=v0, d_a=d_a):
          sim = Sim(far_left(s=200., R=R), v=v0, v_set=v0)
          t = sim.ex.tracks[1]
          with one_reading_off(sim, lambda sim, t=t: t.latch is None and sim.d <= 20., d_a, d_a) as blip:
            run = drive_turn(sim, limit_s=80.)
          self.assertEqual(run['phase'], 'done')
          self.assertEqual(run['first'] - blip['tick'], frames if d_a else 0, run)

  def test_never_fast_commits_on_its_first_verdict(self):
    # EX-12 needs it: the turn a few metres after the last pulses on the tick the last is done (TestCloseTurns). Here a
    # route placed 19 m before a left with the car on its curve: its far lead is due on the first verdict, and pulses then
    sim = Sim(far_left(s=19., R=12.), v=command(19., turn_speed(12., LIMITS).v_turn, APPROACH, D_TI), v_set=11.2)
    run = drive_turn(sim)
    self.assertEqual((run['phase'], run['first']), ('done', 0))


if __name__ == '__main__':
  unittest.main()
