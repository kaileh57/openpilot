"""WP7: the maneuver executor, its speed model and the RES prompt, driven closed-loop through a small simulated car.

The simulated model takes a turn pulse the way WP0 measured on the 1.0 small model: from the frame after an edge sent with
latActive, its plan curves toward the side through the corner for Q frames, until a clear. The car turns on the arc
once it reaches it, and follows vTarget with the stock cruise law when `follow_cap` is set.
"""
import dataclasses
import itertools
import math
import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET
from openpilot.cereal import custom
from openpilot.turnpilot.events import TP_ALERTS
from openpilot.turnpilot.intent import NO_CAP
from openpilot.turnpilot.nav import speed_model, tuning
from openpilot.turnpilot.nav.adapters import Lane, Opening
from openpilot.turnpilot.nav.executor import (ANCHOR, CHIME_GAP_S, DEFAULT_Q, DRIVER_OVERRIDE, ENTRY, GPS, LANE_NOT_REACHED, LEAD,
                                              MISSED_TURN, MODEL, NO_RESPONSE, NOT_TAKEN, POSITION_UNTRUSTED, RES_TEXT, RESUME, RETRY,
                                              KEEP_SIGNAL_S, SIGNAL_OFF_S, SKIPPED_TURN, START_HEADING, TOO_FAST, WRONG_EXIT, Alerts, Executor,
                                              plan_response, stopping_verdict)
from openpilot.turnpilot.nav.maneuvers import Maneuver
from openpilot.turnpilot.nav.outputs import Alert, Counters, Guidance, intent_msg
from openpilot.turnpilot.nav.position import Progress
from openpilot.turnpilot.nav.resume import ResumePrompt

PROFILE = tuning.load(tuning.PROVISIONAL)
DT = 0.05
T = np.array(ModelConstants.T_IDXS)
X = np.array(ModelConstants.X_IDXS)
W = 3.6  # lane width
SEEN, UNSEEN = 0.9, 0.1
MPH = 0.44704
NO_COUNTS = Counters()
LIMITS = speed_model.corner_limits(PROFILE.turn)
APPROACH, D_TI = PROFILE.approach, PROFILE.turn.d_ti_m


def maneuver(kind='turn', side='right', s=300., theta=None, R=8., curb=None, openings=(), lanes=(), lane_count=None,
             action='turn', road='Elm St', step=1) -> Maneuver:
  theta = (90. if side == 'right' else -90.) if theta is None else theta
  routed = kind in ('turn', 'keep')
  return Maneuver(step=step, s=s, lon=0., lat=0., kind=kind, side=side, theta=theta, R=R if routed else None, v_turn=None,
                  manual=kind == 'manual', lanes=lanes, lane_count=lane_count, openings=openings, action=action, maneuver=None,
                  road=road, bearing_in=0., bearing_out=theta % 360., curb=(side == 'right') if curb is None else curb, exit=None,
                  branches=None)


def route(*maneuvers: Maneuver) -> list[Maneuver]:
  """depart, the maneuvers, and an arrival 300 m past the last."""
  return [maneuver('none', 'none', s=0., theta=0., action='depart', road='', step=0), *maneuvers,
          maneuver('arrive', 'none', s=maneuvers[-1].s + 300., theta=0., action='arrive', road='Home', step=len(maneuvers) + 1)]


def xyzt(field, x, y, z=None, t=None):
  field.x, field.y = [float(v) for v in x], [float(v) for v in y]
  field.z = [0.] * len(x) if z is None else [float(v) for v in z]
  field.t = [float(v) for v in (T if t is None else t)]


def plan_path(v: float, x0: float | None, R: float, angle: float, sign: float, stop_x: float | None = None):
  """The plan on T_IDXS at speed v: straight, then from x0 an arc of radius R toward sign through angle deg, then straight."""
  s = v * T if stop_x is None else np.minimum(v * T, stop_x)
  x, y, h, rate = np.array(s), np.zeros_like(s), np.zeros_like(s), np.zeros_like(s)
  if x0 is not None:
    phi_end = math.radians(angle)
    for i, si in enumerate(s):
      if si <= x0:
        continue
      phi = min((si - x0) / R, phi_end)
      ax, ay = x0 + R * math.sin(phi), R * (1. - math.cos(phi))
      rest = si - x0 - phi * R
      x[i], y[i], h[i] = ax + rest * math.cos(phi), sign * (ay + rest * math.sin(phi)), sign * phi
      rate[i] = sign * v / R if phi < phi_end else 0.
  vx = np.full_like(s, v) if stop_x is None else np.where(v * T < stop_x, v, 0.)
  return x, y, h, rate, vx


def make_model(v=6., arc=None, stop_x=None, should_stop=False, accel=0., lines='one', opening=None, lcs='off'):
  """A modelV2 reader. arc is (x0, R, angle, sign); opening is (x0, sign) where that road edge swings away."""
  msg = messaging.new_message('modelV2')
  m = msg.modelV2
  x0, R, angle, sign = arc if arc is not None else (None, 10., 0., 0.)
  x, y, h, rate, vx = plan_path(v, x0, R, angle, sign, stop_x)
  xyzt(m.position, x, y)
  xyzt(m.orientation, np.zeros_like(h), np.zeros_like(h), h)
  xyzt(m.velocity, vx, np.zeros_like(vx))
  xyzt(m.orientationRate, np.zeros_like(rate), np.zeros_like(rate), rate)
  m.action.shouldStop, m.action.desiredAcceleration = should_stop, accel
  m.meta.laneChangeState = lcs
  if lines == 'one':  # the curb lane of a one-lane road
    probs, edges = (UNSEEN, SEEN, SEEN, UNSEEN), (-W / 2 - 0.8, W / 2 + 0.8)
  elif lines == 'two':  # a two-lane one-way road, the car in the lane away from the curb
    probs, edges = (UNSEEN, SEEN, SEEN, SEEN), (-W / 2 - 0.8, 1.5 * W + 0.8)
  elif lines == 'three':  # a three-lane one-way road, the car in the lane farthest from the curb
    probs, edges = (UNSEEN, SEEN, SEEN, SEEN), (-W / 2 - 0.8, 2.5 * W + 0.8)
  elif lines == 'twoWayCurb':  # a road with two lanes each way, the car in the curb lane; the left edge lies past oncoming
    probs, edges = (SEEN, SEEN, SEEN, UNSEEN), (-W / 2 - 3 * W - 0.8, W / 2 + 0.8)
  elif lines == 'twoWay':  # the same road, the car in the left through lane: the next line left is the centre line
    probs, edges = (SEEN, SEEN, SEEN, SEEN), (-W / 2 - 2 * W - 0.8, 1.5 * W + 0.8)
  elif lines == 'pocket':  # the same road, the car in a left-turn pocket opened beside the through lanes
    probs, edges = (SEEN, SEEN, SEEN, SEEN), (-W / 2 - 2 * W - 0.8, 2.5 * W + 0.8)
  else:  # 'twoCurb': the two-lane one-way road, the car in the curb lane
    probs, edges = (SEEN, SEEN, SEEN, UNSEEN), (-1.5 * W - 0.8, W / 2 + 0.8)
  for line, y0 in zip(m.init('laneLines', 4), (-1.5 * W, -W / 2, W / 2, 1.5 * W), strict=True):
    xyzt(line, X, np.full_like(X, y0), t=np.zeros_like(X))
  m.laneLineProbs = list(probs)
  for i, (edge, y0) in enumerate(zip(m.init('roadEdges', 2), edges, strict=True)):
    ys = np.full_like(X, y0)
    if opening is not None and opening[1] == (1. if i else -1.):
      ys = ys + opening[1] * 2. * np.clip(X - opening[0], 0., None)
    xyzt(edge, X, ys, t=np.zeros_like(X))
  m.roadEdgeStds = [0.2, 0.2]
  return msg.as_reader().modelV2


def services(model, v=6., a=0., standstill=False, blinkers=(False, False), lat_active=True, yaw_deg=0., v_cruise=255.,
             cruise_standstill=False, curvature=(0., 0.), plan_stop=False, a_target=0., lead=None):
  cs = messaging.new_message('carState').carState
  cs.vEgo, cs.aEgo, cs.standstill, cs.vCruise = v, a, standstill, v_cruise
  cs.leftBlinker, cs.rightBlinker = blinkers
  cs.cruiseState.standstill = cruise_standstill
  cc = messaging.new_message('carControl').carControl
  cc.latActive = lat_active
  ctl = messaging.new_message('controlsState').controlsState
  ctl.desiredCurvature, ctl.curvature = curvature
  lpm = messaging.new_message('longitudinalPlan').longitudinalPlan
  lpm.shouldStop, lpm.aTarget = plan_stop, a_target
  radar = messaging.new_message('radarState').radarState
  if lead is not None:
    radar.leadOne.present, radar.leadOne.dRel = True, lead
  dm = messaging.new_message('deviceMotion').deviceMotion
  dm.orientationNED.z = math.radians((yaw_deg + 180.) % 360. - 180.)
  return {'carState': cs, 'carControl': cc, 'controlsState': ctl, 'modelV2': model, 'longitudinalPlan': lpm,
          'radarState': radar, 'deviceMotion': dm}


def progress(s, s_std=1., heading_err=0., off_route=None, trusted=True, gps='ok') -> Progress:
  return Progress(s, s_std, 0., heading_err, gps, trusted, off_route)


class Sim:
  """The executor in a loop with a simulated model and car. target is the index of the maneuver the model and car act on."""

  def __init__(self, maneuvers, target=1, *, v=6., s=0., follow_cap=True, v_set=None, responds=True, turn_to=None,
               counters=NO_COUNTS, q=DEFAULT_Q, long_control=True, lane_changes=True, lines='one', anchor_before=None,
               s_std=1.):
    self.maneuvers, self.target = maneuvers, target
    self.ex = Executor(maneuvers, PROFILE, counters, q=q, long_control=long_control, lane_changes=lane_changes)
    self.now = 1000.
    self.s, self.v, self.a, self.a_cruise, self.a_target = s, v, 0., 0., 0.
    self.follow_cap, self.v_set = follow_cap, v if v_set is None else v_set
    self.responds = responds
    self.turn_to = abs(self.m.theta) if turn_to is None else turn_to
    self.lines, self.anchor_before, self.opening_ahead = lines, anchor_before, None
    self.s_std, self.s_offset, self.heading_err, self.off_route, self.trusted = s_std, 0., 0., None, True
    self.lat_active, self.blinkers = True, (False, False)
    self.should_stop, self.stop_ahead, self.lcs = False, None, 'off'
    self.curvature: tuple[float, float] | None = None
    self.cruise_standstill, self.accel, self.lead = False, 0., None
    self.late_arc = False  # the plan's arc starts past the vertex: it answers the pulse but does not curve within 3 s
    self.plan_R: float | None = None  # the plan's corner radius, when it differs from the route's
    self.driver_turn_at: float | None = None  # the driver steers into the corner from this d, pulse or not
    self.turn_past = False  # the car takes a pulse also at or past the vertex: it waits in the junction, then turns (EX-5)
    self.lateral = 0.  # Progress.lateral: m right of the route
    self.yaw, self.turned, self.turning = 0., 0., False
    self.memory_until, self.memory_sign = -math.inf, 0.
    self.pulse_seq, self.clear_seq = counters.pulse_seq, counters.clear_seq
    self.edges: list[tuple[float, float]] = []  # (time, d) of each edge the model took
    self.g: Guidance | None = None
    self.log: list[tuple[float, float, Guidance]] = []  # (time, d, guidance)
    self.events: list[dict] = []

  @property
  def m(self) -> Maneuver:
    return self.maneuvers[self.target]

  @property
  def d(self) -> float:
    return self.m.s - self.s

  @property
  def sign(self) -> float:
    return 1. if self.m.side == 'right' else -1.

  def model(self):
    arc = None
    if self.memory_until > self.now and self.responds:
      R = self.plan_R or self.m.R
      x0 = self.d + 5. if self.late_arc else max(self.d - R, 0.)
      arc = (x0, R, max(abs(self.m.theta) - self.turned, 0.), self.memory_sign)
    opening = None
    if self.anchor_before is not None and self.d - self.anchor_before > 0.:
      opening = (self.d - self.anchor_before, self.sign)
    if self.opening_ahead is not None:
      opening = (self.opening_ahead, self.sign)
    return make_model(self.v, arc, self.stop_ahead, self.should_stop, self.accel, self.lines, opening, self.lcs)

  def tick(self, n: int = 1) -> Guidance:
    for _ in range(n):
      standstill = self.v <= 0.
      curvature = self.curvature or ((self.sign / self.m.R,) * 2 if self.turning else (0., 0.))
      sm = services(self.model(), self.v, self.a, standstill, self.blinkers, self.lat_active, self.yaw,
                    self.v_set * 3.6 if self.v_set else 0., self.cruise_standstill, curvature, a_target=self.a_target, lead=self.lead)
      p = self.progress()
      d = self.d
      g = self.ex.step(p, sm, self.now)
      self._react(g, d)
      self._move(g)
      self.log.append((self.now, d, g))
      self.events += self.ex.drain_events()
      self.g = g
      self.now += DT
    return g

  def progress(self) -> Progress:
    """This tick's tracker output, from the Sim's own fields (a subclass may run position.py instead)."""
    return Progress(self.s + self.s_offset, self.s_std, self.lateral, self.heading_err, 'ok', self.trusted, self.off_route)

  def until(self, done, limit_s: float = 120.) -> Guidance:
    for _ in range(int(limit_s / DT)):
      g = self.tick()
      if done(g):
        return g
    raise AssertionError('condition not reached')

  def _react(self, g: Guidance, d: float) -> None:
    if g.counters.pulse_seq != self.pulse_seq:
      self.pulse_seq = g.counters.pulse_seq
      if self.lat_active and g.desire != 'none':
        self.memory_until = self.now + DEFAULT_Q * DT
        self.memory_sign = 1. if g.desire.endswith('Right') else -1.
        self.edges.append((self.now, d))
    if g.counters.clear_seq != self.clear_seq:
      self.clear_seq = g.counters.clear_seq
      self.memory_until = -math.inf

  def _move(self, g: Guidance) -> None:
    if self.follow_cap and not self.stop_ahead and not self.should_stop:
      v_cruise = min(self.v_set, g.v_target)
      a_min = APPROACH.a_cruise_min_mps2 if g.v_target < self.v_set else lp.A_CRUISE_MIN
      self.a_cruise = self.a_target = float(lp.get_cruise_accel(v_cruise, self.v, self.a_cruise, self.a_target, DT, a_min))
      self.a += (self.a_target - self.a) * DT / APPROACH.lag_s
      self.v = max(self.v + self.a * DT, 0.)
    if (self.memory_until > self.now and self.responds and not self.turning and self.turned == 0. and self.d <= self.m.R and
        (self.d > 0. or self.turn_past)):
      self.turning = True
    if self.driver_turn_at is not None and not self.turning and self.turned == 0. and self.d <= self.driver_turn_at:
      self.turning = True
    if self.turning and self.v > 0.:
      step = math.degrees(self.v * DT / self.m.R)
      step = min(step, self.turn_to - self.turned)
      self.turned += step
      self.yaw += self.sign * step
      self.turning = self.turned < self.turn_to
    self.s += self.v * DT

  def raised(self, text1: str) -> list[float]:
    return [t for t, _, g in self.log if any(a.text1 == text1 for a in g.alerts)]

  def pulses(self, trigger: str | None = None) -> list[dict]:
    return [e for e in self.events if e['event'] == 'pulse' and (trigger is None or e['trigger'] == trigger)]

  def phases(self) -> list[str]:
    seen = []
    for _, _, g in self.log:
      if g.maneuver_idx == self.target and (not seen or seen[-1] != g.phase):
        seen.append(g.phase)
    return seen


def curb_right(**kw) -> list[Maneuver]:
  return route(maneuver('turn', 'right', **kw))


def far_left(**kw) -> list[Maneuver]:
  return route(maneuver('turn', 'left', **kw))


class TestSpeedModel(unittest.TestCase):
  def test_cruise_law_parity(self):
    self.assertEqual(speed_model.J_CRUISE_BP, lp.J_CRUISE_BP)
    self.assertEqual(speed_model.J_CRUISE_VALS, lp.J_CRUISE_VALS)
    self.assertEqual(speed_model.A_CRUISE_MIN, lp.A_CRUISE_MIN)
    self.assertEqual(speed_model.ACCEL_MAX, ACCEL_MAX)
    for v_cruise in np.arange(0., 40.1, 2.5):
      for v_ego in np.arange(0., 45.1, 3.):
        for a_cruise in (-2., -0.6, 0., 0.7, ACCEL_MAX):
          for a_target in (-1.5, 0., 0.4, ACCEL_MAX):  # a_target_prev different from a_cruise_prev
            for a_min in (lp.A_CRUISE_MIN, APPROACH.a_cruise_min_mps2):
              ours = speed_model.get_cruise_accel(v_cruise, v_ego, a_cruise, a_target, DT, a_min)
              self.assertAlmostEqual(ours, float(lp.get_cruise_accel(v_cruise, v_ego, a_cruise, a_target, DT, a_min)), places=12)

  def test_v_turn_rate_bound(self):
    for radius, v_turn in ((8., 1.84), (12., 2.71)):
      speed = speed_model.turn_speed(radius, LIMITS)
      self.assertAlmostEqual(speed.v_turn, v_turn, places=2)
      self.assertTrue(speed.rate_bound)
      self.assertEqual(speed_model.skip_tolerance(speed, APPROACH), APPROACH.skip_tol_rate_mps)

  def test_skip_matches_cruise_law(self):
    # Closed loop with the stock cruise law following vTarget: from 20-35 mph nothing is skipped, and the car reaches
    # turn-in within the tolerance of v_turn. turn_in_speed predicts the arrival the loop then drives.
    for radius in (8., 12.):
      v_turn = speed_model.turn_speed(radius, LIMITS).v_turn
      for mph in (20., 25., 30., 35.):
        with self.subTest(radius=radius, mph=mph):
          v0 = mph * MPH
          sim = Sim(curb_right(s=400., R=radius), v=v0, s=0., anchor_before=2.)
          predicted = speed_model.turn_in_speed(v0, 0., 0., 400., v_turn, v0, APPROACH, D_TI)
          arrival = None
          for _ in range(int(80 / DT)):
            g = sim.tick()
            self.assertNotEqual(g.phase, 'skipped')
            if arrival is None and sim.d <= D_TI:
              arrival = sim.v
            if g.phase in ('done', 'missed'):
              break
          self.assertEqual(g.phase, 'done')
          self.assertLessEqual(arrival, v_turn + APPROACH.skip_tol_rate_mps)
          self.assertAlmostEqual(predicted, arrival, delta=0.1)

  def test_skip_boundary(self):
    # A turn first met too close for the cruise law to slow to v_turn is skipped after skip_frames frames, before commit.
    v_turn = speed_model.turn_speed(8., LIMITS).v_turn
    for mph, d0 in ((15., 120.), (25., 65.), (25., 50.), (35., 110.), (35., 80.)):
      with self.subTest(mph=mph, d0=d0):
        predicted = speed_model.turn_in_speed(mph * MPH, 0., 0., d0, v_turn, mph * MPH, APPROACH, D_TI)
        skipped = predicted > v_turn + APPROACH.skip_tol_rate_mps
        sim = Sim(curb_right(s=d0), v=mph * MPH, s=0., anchor_before=2.)
        g = sim.until(lambda g: g.phase in ('done', 'skipped', 'missed'))
        self.assertEqual(g.phase == 'skipped', skipped)
        if skipped:
          self.assertEqual(g.reroute.reason, SKIPPED_TURN)
          self.assertEqual(g.reroute.avoid, 1)
          self.assertEqual(sim.pulses(), [])
          self.assertIn("Turn skipped: too fast", [a.text1 for _, _, g in sim.log for a in g.alerts])
          causes = [e['cause'] for e in sim.events if e['event'] == 'skipped']
          self.assertEqual(causes, [TOO_FAST])
          fast = [g for _, _, g in sim.log if g.phase == 'skipped']
          self.assertEqual(fast[0].v_target, NO_CAP)  # a skip releases the cap at once

  def test_without_long_control(self):
    # nothing slows the car: "Slow for turn" 2 s before the braking point, then the skip assumes no automatic decel
    self.assertAlmostEqual(speed_model.braked_speed(6., 21., APPROACH, D_TI), 2., places=6)
    sim = Sim(curb_right(s=200.), v=10., follow_cap=False, long_control=False)
    g = sim.until(lambda g: g.phase in ('skipped', 'committed'))
    self.assertEqual(g.phase, 'skipped')
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [TOO_FAST])
    said = sim.raised("Slow for turn")
    self.assertEqual(len(said), 1)
    v_turn = speed_model.turn_speed(8., LIMITS).v_turn
    braking = (10. ** 2 - v_turn ** 2) / (2. * APPROACH.decel_mps2)
    self.assertAlmostEqual(next(d for t, d, _ in sim.log if t == said[0]) - D_TI, braking + 20., delta=0.6)
    # a driver who brakes in time takes the turn
    sim = Sim(curb_right(s=200.), v=10., follow_cap=False, long_control=False, anchor_before=2.)
    sim.until(lambda g: bool(sim.raised("Slow for turn")))
    while sim.g.phase not in ('done', 'missed', 'skipped'):
      sim.v = max(min(sim.v - 1.2 * DT, sim.v), 1.8) if sim.d > D_TI else sim.v
      sim.tick()
    self.assertEqual(sim.g.phase, 'done')


class TestCurbPulse(unittest.TestCase):
  def test_fires_on_agreeing_anchor(self):
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'committed')
    first = sim.pulses()[0]
    self.assertEqual(first['trigger'], ANCHOR)
    self.assertLessEqual(first['d'], PROFILE.pulse.curb_anchor_max_m + 2.)
    self.assertGreater(first['d'], PROFILE.pulse.curb_deadline_m)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')

  def test_ignores_a_driveway_15m_short(self):
    sim = Sim(curb_right(s=150.), anchor_before=15.)
    sim.until(lambda g: g.phase == 'committed')
    first = sim.pulses()[0]
    self.assertEqual(first['trigger'], GPS)
    self.assertLessEqual(first['d'], PROFILE.pulse.curb_deadline_m)
    self.assertGreater(first['d'], PROFILE.pulse.curb_deadline_m - 0.5)

  def test_deadline_needs_two_metres(self):
    for s_std, outcome in ((1.9, 'committed'), (2.5, 'skipped')):
      with self.subTest(s_std=s_std):
        sim = Sim(curb_right(s=150.), s_std=s_std)
        g = sim.until(lambda g: g.phase in ('committed', 'skipped'))
        self.assertEqual(g.phase, outcome)
        if outcome == 'skipped':
          self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [POSITION_UNTRUSTED])
          self.assertLessEqual(sim.d, PROFILE.pulse.curb_deadline_m)
        else:
          self.assertEqual(sim.pulses()[0]['trigger'], GPS)

  def test_position_untrusted_above_gate(self):
    gate = PROFILE.position.gate_std_m
    for maneuvers, s_std, skipped in ((curb_right(s=150.), gate + 0.5, True), (curb_right(s=150.), gate - 0.1, False),
                                      (far_left(s=150.), gate + 0.5, True), (far_left(s=150.), gate - 0.1, False)):
      with self.subTest(side=maneuvers[1].side, s_std=s_std):
        sim = Sim(maneuvers, s_std=s_std, anchor_before=2.)
        g = sim.until(lambda g: g.phase in ('committed', 'skipped'))
        causes = [e['cause'] for e in sim.events if e['event'] == 'skipped']
        self.assertEqual(causes, [POSITION_UNTRUSTED] if skipped else [])
        self.assertEqual(g.phase, 'skipped' if skipped else 'committed')

  def test_never_at_standstill(self):
    # stopped at a red inside the window with the curb edge open: no edge until the car moves and the plan clears
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.until(lambda g: sim.d <= 12.)
    sim.v, sim.follow_cap, sim.should_stop = 0., False, True
    sim.tick(int(10 / DT))
    self.assertEqual(sim.pulses(), [])
    sim.should_stop, sim.follow_cap, sim.v = False, True, 0.5
    sim.until(lambda g: g.phase == 'committed')
    self.assertEqual(sim.pulses()[0]['trigger'], ANCHOR)


class TestFarSide(unittest.TestCase):
  def test_lead_capped_at_20m_without_openings(self):
    sim = Sim(far_left(s=150.))
    sim.until(lambda g: g.phase == 'committed')
    first = sim.pulses()[0]
    self.assertEqual(first['trigger'], LEAD)
    self.assertLessEqual(first['d'], PROFILE.pulse.far_lead_no_openings_m)
    self.assertGreater(first['d'], PROFILE.pulse.far_lead_no_openings_m - 0.5)

  def test_lead_with_openings_data(self):
    # no opening near: the 6 s lead (clamped to 15-40 m) applies
    sim = Sim(far_left(s=150., openings=(Opening(80., 'left'),)), v=4., v_set=4.)
    sim.until(lambda g: g.phase == 'committed')
    self.assertAlmostEqual(sim.pulses()[0]['d'], 24., delta=0.5)
    # it waits until the car is past the last opening on the turn side
    sim = Sim(far_left(s=150., openings=(Opening(30., 'left'), Opening(12., 'left'))), v=4., v_set=4.)
    sim.until(lambda g: g.phase == 'committed')
    self.assertLess(sim.pulses()[0]['d'], 12.)

  def test_entry_pulse(self):
    # the plan answers the first pulse without curving inside 3 s, so the entry edge at 10 m goes out
    sim = Sim(far_left(s=150.))
    sim.late_arc = True
    sim.until(lambda g: sim.d <= PROFILE.pulse.entry_pulse_m - 1.)
    self.assertEqual([p['trigger'] for p in sim.pulses()], [LEAD, ENTRY])
    # within 1.5 s of the last edge it does not
    sim = Sim(far_left(s=150., openings=(Opening(11., 'left'),)), v=4., v_set=4.)
    sim.late_arc = True
    sim.until(lambda g: sim.d <= PROFILE.pulse.entry_pulse_m - 2.)
    self.assertEqual([p['trigger'] for p in sim.pulses()], [LEAD])
    # nor while the plan already curves toward the side
    sim = Sim(far_left(s=150.))
    sim.until(lambda g: sim.d <= PROFILE.pulse.entry_pulse_m - 1.)
    self.assertEqual([p['trigger'] for p in sim.pulses()], [LEAD])


class TestPrompt(unittest.TestCase):
  def test_prompt_leads_turn_in(self):
    for mph in (15., 20., 25., 30., 35.):
      for side in ('right', 'left'):
        with self.subTest(mph=mph, side=side):
          sim = Sim(route(maneuver('turn', side, s=500., R=12.)), v=mph * MPH, anchor_before=2.)
          sim.until(lambda g: g.phase in ('done', 'missed'))
          raised = sim.raised(f"Signal {side}: Elm St")
          self.assertGreaterEqual(len(raised), 2)
          d_first = next(d for t, d, _ in sim.log if t == raised[0])
          self.assertGreaterEqual(d_first - D_TI, 30.5 + 2. * sim_speed(sim, raised[0]))
          self.assertTrue(all(b - a >= 3. - 1e-6 for a, b in itertools.pairwise(raised)))
          self.assertTrue(all(d > D_TI for t, d, _ in sim.log if t in raised))
          self.assertIn('unsignalled', [e['event'] for e in sim.events])
          self.assertTrue(all(g.turn_zone for t, _, g in sim.log if t >= raised[0] and g.phase in ('armed', 'committed', 'executing')))

  def test_prompt_stops_at_the_blinker(self):
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.until(lambda g: any(a.text1.startswith("Signal right") for a in g.alerts))
    sim.blinkers = (False, True)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')
    self.assertEqual(len(sim.raised("Signal right: Elm St")), 1)
    self.assertNotIn('unsignalled', [e['event'] for e in sim.events])

  def test_driver_override(self):
    # an opposite blinker held 3 ticks before commit skips and reroutes; hazards do not count
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.until(lambda g: g.turn_zone)
    sim.blinkers = (True, True)
    sim.tick(10)
    self.assertEqual(sim.g.phase, 'armed')
    sim.blinkers = (True, False)
    g = sim.until(lambda g: g.phase == 'skipped', limit_s=1.)
    self.assertEqual(g.reroute.reason, SKIPPED_TURN)
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [DRIVER_OVERRIDE])
    # after commit it is ignored
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'committed')
    sim.blinkers = (True, False)
    g = sim.until(lambda g: g.phase in ('done', 'missed', 'skipped'))
    self.assertEqual(g.phase, 'done')

  def test_opposite_signal_before_the_zone_overrides(self):
    # R1: an opposite blinker the driver turns on 50-250 m out and holds is a signal away when turnZone begins (base
    # behaviour): skipped, driverOverride, no pulse. Only a stalk carried from the maneuver before is ignored
    # (TestBlinkerAfterATurn); the first maneuver of a route has none
    for v, make, opposite in ((6., curb_right, (True, False)), (13.4, far_left, (False, True))):
      for d_on in (250., 100., 60.):
        with self.subTest(v=v, turn=make.__name__, d_on=d_on):
          sim = Sim(make(s=400.), v=v, anchor_before=2.)
          sim.until(lambda g, sim=sim, d_on=d_on: sim.d <= d_on)
          sim.blinkers = opposite
          g = sim.until(lambda g: g.phase in ('done', 'missed', 'skipped'), limit_s=200.)
          self.assertEqual((g.phase, g.reroute.reason), ('skipped', SKIPPED_TURN))
          self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [DRIVER_OVERRIDE])
          self.assertEqual(sim.pulses(), [])
    # turned on in the zone, off, and on again: still a signal away
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.until(lambda g: g.turn_zone)
    sim.blinkers = (True, False)
    sim.tick(1)
    sim.blinkers = (False, False)
    sim.tick(2)
    self.assertEqual(sim.g.phase, 'armed')
    sim.blinkers = (True, False)
    g = sim.until(lambda g: g.phase == 'skipped', limit_s=1.)
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [DRIVER_OVERRIDE])


SIGNAL_RIGHT = "Signal right: Elm St"


def signal_of(g: Guidance) -> tuple | None:
  return None if g.signal is None else (g.signal.side, g.signal.road, g.signal.text, g.signal.state)


def states_of(sim: Sim) -> list[str]:
  """next.signal's state at each change, from the first tick the prompt is up."""
  states = [g.signal.state for _, _, g in sim.log if g.signal is not None]
  return [s for k, s in enumerate(states) if k == 0 or s != states[k - 1]]


class TestSignalPrompt(unittest.TestCase):
  """The turn prompt as the phone sees it (status next.signal) and its bounds (plan 5.3). It is up from the tick it falls due
  until the maneuver ends. Before turn-in it is 'on' while the driver's same-side blinker is on (hazards do not count; a
  stalk still on from a same-side maneuver before does: test_executor_phases.TestBlinkerAfterATurn) and 'wanted' while it
  is off; at turn-in it latches, 'on' if the blinker is on then and 'late' (logged unsignalled) if not. It chimes when it
  falls due unless the blinker is on, then every 3 s while the blinker is off and the car moves, at most 4 times, the
  last held for the final 3 s before turn-in."""

  def test_states_follow_the_blinker_until_turn_in(self):
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    g = sim.until(lambda g: any(a.text1.startswith("Signal right") for a in g.alerts))
    self.assertIsNone(sim.log[-2][2].signal)  # nothing before the prompt falls due
    self.assertEqual(signal_of(g), ('right', 'Elm St', SIGNAL_RIGHT, 'wanted'))
    self.assertIn(g.signal.text, [a.text1 for a in g.alerts])  # the exact line the car shows and speaks
    sim.tick(int(1. / DT))
    self.assertEqual(sim.g.signal.state, 'wanted')
    sim.blinkers = (False, True)
    self.assertEqual(sim.tick().signal.state, 'on')
    sim.tick(int(4. / DT))
    self.assertEqual(len(sim.raised(SIGNAL_RIGHT)), 1)  # no chime while the driver signals
    sim.blinkers = (False, False)  # the driver cancels it: the prompt wants it again, and chimes once it stays off
    off = sim.now
    self.assertEqual(sim.tick().signal.state, 'wanted')
    sim.until(lambda g: sim.raised(SIGNAL_RIGHT)[-1] >= off, limit_s=SIGNAL_OFF_S + 1.)
    self.assertAlmostEqual(sim.raised(SIGNAL_RIGHT)[-1] - off, SIGNAL_OFF_S, delta=DT + 1e-6)
    sim.blinkers = (False, True)  # on again, and on at turn-in: the maneuver is signalled
    sim.until(lambda g: sim.d <= D_TI)
    sim.blinkers = (False, False)  # the stalk cancels as the wheel comes back: latched at turn-in
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')
    self.assertIsNone(g.signal)  # the prompt ends with the maneuver
    self.assertEqual(states_of(sim), ['wanted', 'on', 'wanted', 'on'])
    self.assertNotIn('unsignalled', [e['event'] for e in sim.events])

  def test_late_once_turn_in_passes_unsignalled(self):
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')
    unsignalled = [e['t'] for e in sim.events if e['event'] == 'unsignalled']
    self.assertEqual(len(unsignalled), 1)
    shown = [(t, g.signal.state) for t, _, g in sim.log if g.signal is not None]
    late = [t for t, state in shown if state == 'late']
    self.assertEqual(late[0], unsignalled[0])  # the tick the car logs it
    self.assertEqual([state for _, state in shown], ['wanted'] * (len(shown) - len(late)) + ['late'] * len(late))
    self.assertIsNone(g.signal)
    # a road without a name: the bare prompt, and no road
    sim = Sim(route(maneuver('turn', 'right', s=200., road='')), anchor_before=2.)
    g = sim.until(lambda g: g.signal is not None)
    self.assertEqual(signal_of(g), ('right', None, "Signal right", 'wanted'))
    self.assertIn("Signal right", [a.text1 for a in g.alerts])

  def test_late_stays_late(self):
    # R6c: a blinker after turn-in does not make an unsignalled turn signalled; the log already says unsignalled
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.until(lambda g: g.signal is not None and g.signal.state == 'late')
    sim.blinkers = (False, True)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')
    self.assertEqual(states_of(sim), ['wanted', 'late'])
    self.assertEqual([e['event'] for e in sim.events if e['event'] == 'unsignalled'], ['unsignalled'])

  def test_held_signal_is_not_chimed(self):
    # the driver signals before the prompt falls due and holds it to turn-in (the ladder's 874 s right on track 14-15): no
    # chime, on from the tick it falls due, signalled
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.blinkers = (False, True)
    sim.until(lambda g: sim.d <= D_TI - 1.)
    sim.blinkers = (False, False)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')
    self.assertEqual(sim.raised(SIGNAL_RIGHT), [])
    self.assertNotIn('unsignalled', [e['event'] for e in sim.events])
    shown = [(d, g.signal.state) for _, d, g in sim.log if g.signal is not None]
    self.assertEqual({state for _, state in shown}, {'on'})
    self.assertGreaterEqual(shown[0][0] - D_TI, 30.5 + 2. * 6. - 1.)  # up from where the prompt falls due

  def test_brief_gap_in_a_held_signal_is_not_chimed(self):
    # the ladder's 874 s right on track 14-15 (r4): signalled before the prompt, the stalk off for 0.55 s 36 m before
    # turn-in, then on through it. The state follows the stalk; no chime
    sim = Sim(curb_right(s=200.), v=10., anchor_before=2.)
    sim.blinkers = (False, True)
    sim.until(lambda g: sim.d - D_TI <= 36.)
    sim.blinkers = (False, False)
    sim.tick(int(0.55 / DT))
    sim.blinkers = (False, True)
    sim.until(lambda g: sim.d <= D_TI - 1.)
    sim.blinkers = (False, False)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')
    self.assertEqual(sim.raised(SIGNAL_RIGHT), [])
    self.assertEqual(states_of(sim), ['on', 'wanted', 'on'])
    self.assertNotIn('unsignalled', [e['event'] for e in sim.events])

  def test_blinker_at_due_then_off_resumes_the_prompt(self):
    # R3b: a blinker on as the prompt falls due (a lane change's tail) that goes off before turn-in: the due chime is
    # skipped, and the prompt chimes once it has stayed off SIGNAL_OFF_S, then repeats; turn-in unsignalled is late
    for off_after in (0.05, 1., 2.):
      with self.subTest(off_after=off_after):
        sim = Sim(curb_right(s=300.), v=8., anchor_before=2.)
        sim.blinkers = (False, True)
        g = sim.until(lambda g: g.signal is not None)
        self.assertEqual(g.signal.state, 'on')
        sim.tick(max(int(off_after / DT), 1))
        sim.blinkers = (False, False)
        off = sim.now
        g = sim.until(lambda g: g.phase in ('done', 'missed'))
        self.assertEqual(g.phase, 'done')
        raised = sim.raised(SIGNAL_RIGHT)
        self.assertAlmostEqual(raised[0] - off, SIGNAL_OFF_S, delta=DT + 1e-6)
        self.assertTrue(2 <= len(raised) <= 4)
        self.assertEqual(states_of(sim), ['on', 'wanted', 'late'])
        self.assertIn('unsignalled', [e['event'] for e in sim.events])

  def test_keep_stays_signalled_once_on(self):
    # the ladder's keep onto La Jolla Village Drive (r4 OSM): the driver signalled 2.1 s, and the blinker went off 38 m before
    # turn-in as the car moved over. A keep is a lane change: once on since the prompt it stays 'on', no chime comes back and
    # nothing is logged unsignalled (it chimed 0.53 s before turn-in and logged unsignalled). A turn's must still be on at
    # turn-in (test_blinker_at_due_then_off_resumes_the_prompt)
    keep = maneuver('keep', 'right', s=700., theta=30., R=200., action='off ramp', road='Exit 12')
    sim = Sim(route(keep), v=20., v_set=20., lines='twoCurb')
    g = sim.until(lambda g: g.signal is not None)
    self.assertEqual(g.signal.state, 'wanted')
    sim.tick(int(1. / DT))
    sim.blinkers = (False, True)
    sim.tick(int(2.1 / DT))
    sim.blinkers = (False, False)
    off = sim.now
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    self.assertEqual([t for t in sim.raised("Signal right: Exit 12") if t > off], [])
    self.assertEqual(states_of(sim), ['wanted', 'on'])
    self.assertNotIn('unsignalled', [e['event'] for e in sim.events])
    # review5 F1: only a blinker put on after the prompt and held KEEP_SIGNAL_S latches it. A lane change's tail already on
    # as the prompt falls due, or a blink shorter than KEEP_SIGNAL_S, goes off like a turn's: the prompt comes back
    # SIGNAL_OFF_S later, and unsignalled at turn-in the keep is late
    for case in ('tail on at due', 'short blink'):
      with self.subTest(case=case):
        sim = Sim(route(keep), v=20., v_set=20., lines='twoCurb')
        if case == 'tail on at due':
          sim.blinkers = (False, True)
          sim.until(lambda g: g.signal is not None)
          sim.tick(int(0.55 / DT))
        else:
          sim.until(lambda g: g.signal is not None)
          sim.tick(int(1. / DT))
          sim.blinkers = (False, True)
          sim.tick(int((KEEP_SIGNAL_S - 0.5) / DT))
        sim.blinkers = (False, False)
        off = sim.now
        g = sim.until(ended)
        self.assertEqual(g.phase, 'done')
        raised = [t for t in sim.raised("Signal right: Exit 12") if t > off]
        self.assertTrue(raised)
        if case == 'tail on at due':  # no due chime: SIGNAL_OFF_S after the off
          self.assertAlmostEqual(raised[0] - off, SIGNAL_OFF_S, delta=DT + 1e-6)
        else:  # the due chime played: the next one waits for its 3 s gap too
          self.assertGreaterEqual(raised[0] - off, SIGNAL_OFF_S - 1e-6)
        self.assertEqual(states_of(sim)[-2:], ['wanted', 'late'])
        self.assertIn('unsignalled', [e['event'] for e in sim.events])

  def test_hazards_are_no_signal(self):
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.blinkers = (True, True)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')
    self.assertGreaterEqual(len(sim.raised(SIGNAL_RIGHT)), 2)
    self.assertEqual(states_of(sim), ['wanted', 'late'])

  def test_no_signal_off_route_or_without_a_position(self):
    # R6: the approach stops (no chimes) off the route and without a position; next.signal said 'wanted' all the while
    for case in ('off route', 'no position'):
      with self.subTest(case=case):
        sim = Sim(curb_right(s=200.), anchor_before=2.)
        sim.until(lambda g: g.signal is not None)
        sim.tick(20)
        sim.follow_cap, sim.v, sim.a = False, 0., 0.  # parked: the turn is not reached meanwhile
        if case == 'off route':
          sim.off_route = 'lateral'
        else:
          sim.s_std = math.inf
        start = sim.now
        g = sim.tick(int(20. / DT))
        self.assertIsNone(g.signal)
        self.assertEqual([t for t in sim.raised(SIGNAL_RIGHT) if t > start], [])
        sim.off_route, sim.s_std = None, 1.  # back: the prompt is up again, where it was
        g = sim.tick()
        self.assertEqual((g.signal.text, g.signal.state), (SIGNAL_RIGHT, 'wanted'))

  def test_signal_stays_through_a_committed_turn(self):
    # committed, the turn runs on yaw whatever the position says, and its prompt still plays (_committed)
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'committed')
    sim.s_std = math.inf
    g = sim.tick()
    self.assertEqual(g.phase, 'committed')
    self.assertEqual(g.signal.text, SIGNAL_RIGHT)

  def test_no_repeats_at_standstill(self):
    # stopped 60 s at a red inside the prompt zone, never signalling: 19 chimes before. None while stopped; moving off, the
    # prompt goes on, 4 chimes at most, the last close to turn-in
    sim = Sim(curb_right(s=200.), anchor_before=2.)
    sim.until(lambda g: any(a.text1 == SIGNAL_RIGHT for a in g.alerts))
    self.assertGreater(sim.d - D_TI, 30.)
    sim.follow_cap, sim.v, sim.a = False, 0., 0.
    start = sim.now
    sim.tick(int(60. / DT))
    self.assertEqual([t for t in sim.raised(SIGNAL_RIGHT) if t >= start], [])
    self.assertEqual(sim.g.phase, 'armed')
    self.assertEqual(sim.g.signal.state, 'wanted')  # still up, silently
    moved = sim.now
    sim.follow_cap = True  # green
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')
    raised = sim.raised(SIGNAL_RIGHT)
    self.assertLessEqual(len(raised), 4)
    self.assertGreaterEqual(len([t for t in raised if t >= moved]), 1)
    self.assertTrue(all(b - a >= 3. - 1e-6 for a, b in itertools.pairwise(raised)))
    t_last = raised[-1]
    d_last = next(d for t, d, _ in sim.log if t == t_last)
    self.assertGreater(d_last, D_TI)
    self.assertLessEqual((d_last - D_TI) / max(sim_speed(sim, t_last), 1.), 3. + DT)
    self.assertIn('unsignalled', [e['event'] for e in sim.events])

  def test_repeats_while_braking_for_a_red(self):
    # R7: at 20 mph the model asks to stop from 60 m and the car brakes at 1.5 m/s^2 to a stop line 4 m before the vertex,
    # inside turn-in, then waits 30 s. Repeats waited on the planned stop's verdict, so the due chime, 38 s before the turn,
    # was the only one. Gated on standstill they land while the car slows, the last within 3 s of turn-in
    sim = Sim(curb_right(s=300.), v=8.94, v_set=8.94, anchor_before=2.)
    sim.until(lambda g: sim.d <= 60.)
    sim.follow_cap, sim.should_stop = False, True
    braking = sim.now
    while sim.v > 0.:
      left = sim.d - 4.
      sim.v = min(sim.v, (2. * 1.5 * max(left, 0.)) ** 0.5) if left > 0.05 else 0.
      sim.tick()
    stopped = sim.now
    sim.tick(int(30. / DT))
    sim.should_stop, sim.follow_cap = False, True
    g = sim.until(lambda g: g.phase in ('done', 'missed'), limit_s=60.)
    self.assertEqual(g.phase, 'done')
    raised = sim.raised(SIGNAL_RIGHT)
    self.assertLessEqual(len(raised), 4)
    while_braking = [t for t in raised if braking <= t < stopped]
    self.assertGreaterEqual(len(while_braking), 1)
    t_last = raised[-1]
    d_last = next(d for t, d, _ in sim.log if t == t_last)
    self.assertGreater(d_last, D_TI)
    self.assertLessEqual((d_last - D_TI) / max(sim_speed(sim, t_last), 1.), 3. + DT)
    self.assertEqual([t for t in raised if t >= stopped], [])  # never at standstill, and past turn-in when it moves off

  def test_crawl_is_capped(self):
    # a 5 mph crawl through the prompt zone chimed 5 times (6 on a wide corner): 4 at most, the last within 3 s of turn-in
    for R in (12., 25.):
      with self.subTest(R=R):
        sim = Sim(route(maneuver('turn', 'right', s=150., R=R)), v=5. * MPH, anchor_before=2.)
        sim.until(lambda g: g.phase in ('done', 'missed'), limit_s=300.)
        raised = sim.raised(SIGNAL_RIGHT)
        self.assertEqual(len(raised), 4)
        self.assertEqual([round(t - raised[0], 2) for t in raised[:3]], [0., 3.1, 6.2])
        d_last = next(d for t, d, _ in sim.log if t == raised[-1])
        self.assertLessEqual((d_last - D_TI) / max(sim_speed(sim, raised[-1]), 1.), 3. + DT)

  def test_normal_approach_unchanged(self):
    # from 10 to 45 mph the prompt chimes as before: at the prompt distance, then every 3.1 s (CHIME_GAP_S on the tick
    # grid) until turn-in, 3 times (4 at 10 mph into a tight corner)
    for R, mph, n in ((8., 10., 4), (12., 10., 3), (12., 15., 3), (8., 20., 3), (12., 25., 3), (25., 35., 3), (8., 45., 3)):
      with self.subTest(R=R, mph=mph):
        sim = Sim(route(maneuver('turn', 'right', s=500., R=R)), v=mph * MPH, anchor_before=2.)
        sim.until(lambda g: g.phase in ('done', 'missed'), limit_s=300.)
        raised = sim.raised(SIGNAL_RIGHT)
        self.assertEqual([round(t - raised[0], 2) for t in raised], [0., 3.1, 6.2, 9.3][:n])
        d_first = next(d for t, d, _ in sim.log if t == raised[0])
        self.assertGreaterEqual(d_first - D_TI, 30.5 + 2. * sim_speed(sim, raised[0]))


def sim_speed(sim: Sim, t: float) -> float:
  """The car's speed at a logged time, from the distance travelled over the next tick."""
  ds = [d for tt, d, _ in sim.log if t <= tt <= t + DT + 1e-9]
  return (ds[0] - ds[1]) / DT


class TestStopping(unittest.TestCase):
  def test_red_veto_rolling(self):
    # The plan stops 8 m short of the junction while the car still rolls at 6 m/s and shouldStop is false: no edge.
    sim = Sim(curb_right(s=150.), anchor_before=2., follow_cap=False)
    sim.s = sim.m.s - 30.
    while sim.d > 1.:
      sim.stop_ahead = sim.d - 8.
      g = sim.tick()
      self.assertTrue(g.stopping)
      self.assertNotEqual(g.phase, 'skipped')
    self.assertEqual(sim.pulses(), [])
    self.assertEqual(sim.g.counters.pulse_seq, 0)

  def test_verdict(self):
    model = make_model(6., stop_x=12.)
    self.assertTrue(stopping_verdict(services(model), 8.))  # stops 4 m before the junction
    self.assertFalse(stopping_verdict(services(model), 2.))  # past the junction by more than 5 m: a later light
    self.assertTrue(stopping_verdict(services(make_model(6., should_stop=True)), 50.))
    self.assertTrue(stopping_verdict(services(make_model(0.), v=0., standstill=True), None))
    self.assertTrue(stopping_verdict(services(make_model(6.), plan_stop=True), None))
    self.assertFalse(stopping_verdict(services(make_model(6.)), 50.))

  def test_clear_when_stopping_begins_under_5_deg(self):
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    g = sim.until(lambda g: g.phase == 'committed')
    clear = g.counters.clear_seq
    sim.should_stop = True
    g = sim.tick()
    self.assertEqual(g.counters.clear_seq, clear + 1)
    self.assertEqual(g.desire, 'none')
    self.assertFalse(g.repulse_ok)
    g = sim.tick(20)
    self.assertEqual(g.counters.clear_seq, clear + 1)  # once per stop

  def test_no_clear_past_5_deg(self):
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'committed' and sim.turned >= 6.)
    clear = sim.g.counters.clear_seq
    sim.should_stop = True
    g = sim.tick(5)
    self.assertEqual(g.counters.clear_seq, clear)
    self.assertEqual(g.desire, 'turnRight')

  def test_reentry_waits_for_window(self):
    # A far-side pulse at 40 m, a red 30 m short: the pulse is cleared, the car stops, the plan clears there, and no edge
    # goes out until the schedule window, where a new first pulse restarts the turned angle.
    sim = Sim(far_left(s=200., openings=(Opening(90., 'left'),)), v=8., v_set=8., follow_cap=False)
    sim.until(lambda g: g.phase == 'committed')
    self.assertAlmostEqual(sim.pulses()[0]['d'], 40., delta=0.5)
    while sim.d > 30.:
      sim.tick()
    sim.should_stop, sim.v = True, 0.
    g = sim.tick(int(8 / DT))
    self.assertEqual(g.desire, 'none')
    self.assertEqual(len(sim.pulses()), 1)
    sim.should_stop, sim.follow_cap, sim.v = False, True, 0.3
    edges_before = len(sim.pulses())
    while len(sim.pulses()) == edges_before:
      g = sim.tick()
      self.assertGreater(sim.d, 0.)
    reentry = sim.pulses()[-1]
    self.assertEqual(reentry['trigger'], LEAD)
    lead = float(np.clip(PROFILE.pulse.far_lead_s * sim_speed(sim, sim.log[-1][0] - DT), PROFILE.pulse.far_lead_min_m,
                         PROFILE.pulse.far_lead_max_m))
    self.assertLessEqual(reentry['d'], lead + 0.5)
    self.assertEqual(g.desire, 'turnLeft')
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')


class TestResponse(unittest.TestCase):
  def test_plan_response(self):
    r = PROFILE.response
    # WP0, seg 0 T: a warm right pulse 15 m out moves the 30 m point 11 m right within 0.5 s
    self.assertTrue(plan_response(make_model(6.5, arc=(7., 8., 90., 1.)), 1., 15., r))
    self.assertFalse(plan_response(make_model(6.5, arc=(7., 8., 90., 1.)), -1., 15., r))
    # the cold pulse 25 m out: 0.1 m at 30 m, but the plan heading passes 15 deg by 33 m, inside d + 10 m
    self.assertTrue(plan_response(make_model(6.5, arc=(30.5, 10., 90., 1.)), 1., 25., r))
    self.assertFalse(plan_response(make_model(6.5, arc=(36., 10., 90., 1.)), 1., 25., r))
    self.assertFalse(plan_response(make_model(6.5), 1., 15., r))
    self.assertFalse(plan_response(make_model(0.), 1., 15., r))

  def test_missed_after_one_retry(self):
    sim = Sim(far_left(s=150.), responds=False)
    g = sim.until(lambda g: g.phase in ('missed', 'done'))
    self.assertEqual(g.phase, 'missed')
    self.assertEqual([p['trigger'] for p in sim.pulses()], [LEAD, RETRY])
    first, retry = sim.pulses()
    window = PROFILE.response.window_s
    self.assertAlmostEqual(retry['t'] - first['t'], window + DT, delta=DT + 1e-6)
    self.assertEqual(g.reroute.reason, MISSED_TURN)
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'missed'], [NO_RESPONSE])
    self.assertEqual(g.counters.clear_seq, 1)
    self.assertEqual(g.desire, 'none')
    self.assertIn("Turn missed", [a.text1 for _, _, g in sim.log for a in g.alerts])

  def test_retry_waits_for_lateral_and_never_while_stopping(self):
    sim = Sim(far_left(s=150.), responds=False, follow_cap=False, v=4., v_set=4.)
    sim.until(lambda g: g.phase == 'committed')
    sim.lat_active = False
    sim.tick(int(PROFILE.response.window_s / DT) + 2)
    self.assertEqual(len(sim.pulses()), 1)
    sim.should_stop = True
    sim.tick(4)
    self.assertEqual(len(sim.pulses()), 1)

  def test_responded_takes_the_plan_radius(self):
    # a plan corner wider than the route's raises v_turn, so a wide turn is not crawled (plan 5.8): from turn-in, once the
    # plan has shown the whole corner; before turn-in the plan only tightens it (EX-7, test_executor_caps)
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.plan_R = 20.
    sim.until(lambda g: g.phase == 'committed')
    g = sim.tick(3)
    self.assertIn('responded', [e['event'] for e in sim.events])
    self.assertAlmostEqual(g.v_turn, speed_model.turn_speed(8., LIMITS).v_turn, places=6)
    g = sim.until(lambda g: sim.d <= D_TI - 1.)
    self.assertAlmostEqual(g.v_turn, speed_model.turn_speed(20., LIMITS).v_turn, places=2)

  def test_plan_radius_is_bounded(self):
    v_turn = speed_model.turn_speed(8., LIMITS).v_turn
    # a gentle curve toward the side (k = 0.002) is no corner, and neither is a corner beyond the 3 s horizon
    min_turn = PROFILE.response.plan_heading_min_deg
    self.assertIsNone(speed_model.plan_radius(make_model(6., arc=(0., 500., 90., 1.)), 1., min_turn))
    self.assertIsNone(speed_model.plan_radius(make_model(2., arc=(8., 8., 90., 1.)), 1., min_turn))
    self.assertAlmostEqual(speed_model.plan_radius(make_model(2., arc=(1., 8., 90., 1.)), 1., min_turn), 8., places=6)
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.late_arc = True  # the plan answers the pulse, but its corner never comes inside the horizon
    sim.until(lambda g: g.phase == 'committed')
    g = sim.tick(10)
    self.assertIn('responded', [e['event'] for e in sim.events])
    self.assertAlmostEqual(g.v_turn, v_turn, places=6)
    # a noisy frame far tighter than any car can turn floors at the full-lock radius; the car never crawls to a stop
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'committed')
    sim.plan_R = 1.
    g = sim.tick()
    g = sim.tick()
    sim.plan_R = None
    floor = speed_model.turn_speed(speed_model.MIN_PLAN_RADIUS, LIMITS).v_turn
    self.assertAlmostEqual(g.v_turn, floor, places=6)
    self.assertGreaterEqual(g.v_target, floor - APPROACH.command_floor_mps - 1e-6)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')


class TestExecuting(unittest.TestCase):
  def test_done_increments_clear_seq(self):
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'executing')
    clear = sim.g.counters.clear_seq
    g = sim.until(lambda g: g.done)
    self.assertEqual(g.phase, 'done')
    self.assertEqual(g.counters.clear_seq, clear + 1)
    self.assertEqual(g.desire, 'none')
    self.assertFalse(g.committed)
    self.assertGreaterEqual(sim.turned, 80. - 1.)
    self.assertEqual(sim.phases(), ['prepare', 'armed', 'committed', 'executing', 'done'])

  def test_no_edge_after_15_deg(self):
    sim = Sim(far_left(s=150.), turn_to=50.)
    sim.until(lambda g: g.phase == 'executing')
    edges = len(sim.pulses())
    sim.responds = False  # the plan straightens: neither a retry nor the entry pulse may go out now
    sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(len(sim.pulses()), edges)
    self.assertFalse(any(g.repulse_ok for _, _, g in sim.log if g.phase == 'executing'))

  def test_executing_always_terminates(self):
    # an abandoned turn at 40 deg
    sim = Sim(curb_right(s=150.), anchor_before=2., turn_to=40.)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual((g.phase, g.reroute.reason), ('missed', MISSED_TURN))
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'missed'], [WRONG_EXIT])
    # a turn into a 60 deg opening on a 90 deg route; the speed cap holds to 10 m past the vertex, then releases
    sim = Sim(curb_right(s=150.), anchor_before=2., turn_to=60.)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'missed')
    self.assertLess(g.v_target, NO_CAP)
    g = sim.until(lambda g: g.v_target == NO_CAP)
    self.assertAlmostEqual(sim.ex._odometry_d(sim.ex.tracks[1]), -APPROACH.release_past_vertex_m, delta=0.2)
    # a 20 s standstill yield mid-turn does not trip the 15 s moving-time exit
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'executing' and sim.turned >= 30.)
    sim.v, sim.follow_cap = 0., False
    g = sim.tick(int(20 / DT))
    self.assertEqual(g.phase, 'executing')
    sim.follow_cap, sim.v = True, 0.5
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')

  def test_midturn_stop_longer_than_queue(self):
    for still_s, resumes in ((DEFAULT_Q * DT, True), ((DEFAULT_Q - 6) * DT - 0.5, False)):
      with self.subTest(still_s=still_s):
        sim = Sim(curb_right(s=150.), anchor_before=2.)
        sim.until(lambda g, sim=sim: g.phase == 'executing' and sim.turned >= 30.)
        edges = len(sim.pulses())
        sim.v, sim.follow_cap, sim.lat_active = 0., False, False
        sim.tick(int(still_s / DT))
        self.assertEqual(len(sim.pulses()), edges)
        sim.v, sim.follow_cap = 0.5, True
        sim.tick(5)
        self.assertEqual(len(sim.pulses()), edges)  # not before latActive returns
        sim.lat_active = True
        sim.tick(20)
        self.assertEqual([p['trigger'] for p in sim.pulses()[edges:]], [RESUME] if resumes else [])

  def test_undershoot_never_disengages(self):
    self.assertEqual(TP_ALERTS[custom.OnroadEventSP.EventName.tpNavTakeControl].event_type, ET.WARNING)
    sim = Sim(curb_right(s=150., theta=90.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'executing')
    sim.curvature = (0.1, 0.06)  # 40 % short of the desired curvature
    start = sim.now
    g = sim.until(lambda g: any(a.text2 == "Turn too tight" for a in g.alerts), limit_s=2.)
    self.assertAlmostEqual(sim.now - DT - start, 0.5, delta=DT + 1e-6)
    self.assertEqual(g.alerts[0].event, 'tpNavTakeControl')
    self.assertEqual((g.phase, g.desire, g.reroute), ('executing', 'turnRight', None))
    # the exit-miss leg: under the 30 % rule, a radius 1.1 m too wide with 75 deg to go stays inside 1.5 m; 2.5 m does not
    for curvature, tight in (((0.1, 0.09), False), ((0.1, 0.08), True)):
      with self.subTest(curvature=curvature):
        sim = Sim(curb_right(s=150., theta=90.), anchor_before=2.)
        sim.until(lambda g, sim=sim: g.phase == 'executing')
        sim.curvature = curvature
        sim.tick(14)
        self.assertEqual(any(a.text2 == "Turn too tight" for _, _, g in sim.log[-14:] for a in g.alerts), tight)
    # over-rotation past angle + 30 deg, during executing and after done
    sim = Sim(curb_right(s=150., theta=45.), anchor_before=2., turn_to=80.)
    g = sim.until(lambda g: any(a.text2 == "Turning too far" for a in g.alerts))
    self.assertGreater(sim.turned, 45. + 30.)
    self.assertIsNone(g.reroute)

  def test_turned_angle_unwraps(self):
    sim = Sim(far_left(s=150.))
    sim.yaw = -170.  # heading south-southwest; a left turn crosses -180
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')


class TestGuards(unittest.TestCase):
  def test_nothing_skipped_after_commit(self):
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    sim.until(lambda g: g.phase == 'committed')
    sim.s_std, sim.blinkers = 20., (True, False)  # position lost, an opposite blinker
    sim.v, sim.follow_cap = 6., False  # far too fast
    g = sim.until(lambda g: g.phase not in ('committed', 'executing'))
    self.assertNotEqual(g.phase, 'skipped')
    self.assertEqual([e for e in sim.events if e['event'] == 'skipped'], [])

  def test_odometry_after_commit(self):
    # a GPS jump of 25 m past the corner and a lost fix change neither the distance nor the phase
    sim = Sim(curb_right(s=150.), anchor_before=2.)
    g = sim.until(lambda g: g.phase == 'committed')
    d = g.maneuver_distance
    sim.s_offset, sim.s_std, sim.trusted = 25., math.inf, False
    g = sim.tick()
    self.assertAlmostEqual(g.maneuver_distance, d - sim.v * DT, delta=0.2)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual(g.phase, 'done')

  def test_start_heading(self):
    sim = Sim(curb_right(s=400.), v=6.)
    sim.heading_err = 90.
    g = sim.until(lambda g: g.reroute is not None)
    self.assertEqual(g.reroute.reason, START_HEADING)
    self.assertAlmostEqual(sim.s, 50., delta=1.)
    # no edge while the heading is unverified: once the first pulse is due at turn-in, a skip with its cause (EX-11)
    sim = Sim(curb_right(s=100.), anchor_before=2.)
    sim.heading_err = None
    sim.until(lambda g: g.phase in ('missed', 'skipped'))
    self.assertEqual(sim.pulses(), [])
    self.assertEqual([(e['event'], e['cause']) for e in sim.events if e['event'] in ('missed', 'skipped')],
                     [('skipped', 'headingUnverified')])
    self.assertGreater(sim.log[-1][1], 0.)

  def test_counters_carry_over_and_never_go_back(self):
    sim = Sim(curb_right(s=150.), counters=Counters(40, 7, 3), anchor_before=2.)
    g = sim.until(lambda g: g.phase in ('done', 'missed'))
    self.assertEqual((g.counters.pulse_seq, g.counters.clear_seq), (41, 8))
    seqs = [(g.counters.pulse_seq, g.counters.clear_seq, g.counters.lane_need_id) for _, _, g in sim.log]
    self.assertTrue(all(a[i] <= b[i] for a, b in itertools.pairwise(seqs) for i in range(3)))

  def test_intent_message_accepts_every_field(self):
    sims = [Sim(curb_right(s=150.), anchor_before=2.), Sim(far_left(s=150.), responds=False)]
    for sim in sims:
      sim.until(lambda g: g.phase in ('done', 'missed'))
      for _, _, g in sim.log:
        msg = intent_msg(g, route_id='r', state='active', gps='ok', position_std=1., fault=False, fault_cause='',
                         alerts=list(g.alerts), request_seq=0)
        intent = msg.customReserved19
        self.assertEqual((intent.desire, intent.phase, intent.pulseSeq), (g.desire, g.phase, g.counters.pulse_seq))


class TestManeuvers(unittest.TestCase):
  def test_model_swap(self):
    with OpenpilotPrefix():
      profiles = Path(tempfile.mkdtemp())
      try:
        shutil.copy(tuning.profile_path(tuning.PROVISIONAL), profiles)
        tuning.write(tuning.profile_path(tuning.SMALL_MODEL, profiles), 'test', {'response': {'window_s': 0.8}})
        params = Params()
        params.put_bool('ChestnutActive', True)
        tracker = tuning.ProfileTracker(params, profiles)
        self.assertFalse(tracker.update(True))
        # mid-approach: a fresh pulseSeq and the chimed prompt
        sim = Sim(curb_right(s=150.), anchor_before=2.)
        sim.until(lambda g: g.phase == 'committed')
        edges = len(sim.pulses())
        self.assertTrue(tracker.update(False))
        sim.ex.model_changed(tracker.profile, sim.now)
        self.assertEqual(sim.ex.profile.response.window_s, 0.8)
        sim.until(lambda g: len(sim.pulses()) > edges, limit_s=1.)
        self.assertEqual(sim.pulses()[-1]['trigger'], MODEL)
        sim.tick(int(CHIME_GAP_S / DT) + 1)  # the prompt waits for the last "Signal right" alert to end
        self.assertIn("Model changed: turn timing not calibrated", [a.text1 for _, _, g in sim.log for a in g.alerts])
        # mid-turn: take control and no edge
        sim = Sim(curb_right(s=150.), anchor_before=2.)
        sim.until(lambda g: g.phase == 'executing')
        edges = len(sim.pulses())
        sim.ex.model_changed(tracker.profile, sim.now)
        g = sim.until(lambda g: g.phase in ('done', 'missed'))
        self.assertEqual(g.phase, 'done')
        self.assertEqual(len(sim.pulses()), edges)
        self.assertIn("Model changed mid-turn", [a.text2 for _, _, g in sim.log for a in g.alerts])
      finally:
        shutil.rmtree(profiles)

  def test_keep_waits_for_ramp_lane(self):
    # keepRight with no lane data while the model shows a lane to the right: a nav lane change first, then the keep
    keep = maneuver('keep', 'right', s=1200., theta=30., R=200., action='off ramp', road='Exit 12')
    sim = Sim(route(keep), v=20., v_set=20., lines='two')
    g = sim.until(lambda g: g.lane_need == 'right')
    self.assertAlmostEqual(sim.d, 800., delta=1.)  # one lane to cross: max(800 m, 30 s x v) (EX-10)
    need_id = g.counters.lane_need_id
    self.assertEqual((g.lane_stage, g.lane_ok), ('Waiting', True))
    self.assertIn("Signal right to change lanes", [a.text1 for _, _, g in sim.log[-12:] for a in g.alerts])
    sim.tick(int(1 / DT))
    self.assertEqual(sim.pulses(), [])
    sim.lcs = 'laneChangeStarting'
    self.assertEqual(sim.tick(20).lane_stage, 'Changing')
    sim.lcs, sim.lines = 'off', 'twoCurb'
    g = sim.until(lambda g: g.phase == 'committed')
    self.assertEqual(g.counters.lane_need_id, need_id)
    pulse = sim.pulses()[0]
    self.assertAlmostEqual(pulse['d'], max(PROFILE.pulse.keep_lead_min_m, PROFILE.pulse.keep_lead_s * 20.), delta=1.)
    self.assertEqual(g.desire, 'keepRight')
    g = sim.until(lambda g: g.phase == 'done')
    self.assertLessEqual(sim.d, -PROFILE.pulse.keep_stop_past_gore_m)
    self.assertEqual(g.counters.clear_seq, 0)

  def test_keep_skipped_when_the_lane_is_not_reached(self):
    keep = maneuver('keep', 'right', s=700., theta=30., R=200., action='off ramp', road='Exit 12')
    sim = Sim(route(keep), v=25., v_set=25., lines='two')
    g = sim.until(lambda g: g.phase in ('skipped', 'committed'))
    self.assertEqual(g.phase, 'skipped')
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [LANE_NOT_REACHED])
    self.assertAlmostEqual(sim.d, max(300., 12. * 25.), delta=2.)
    # with AutoLaneChangeTimer OFF the keep is skipped once the need is proven within max(400 m, 15 s x v), where turns
    # start asking: the keep's earlier requests (EX-10) do not move the skip out
    sim = Sim(route(keep), v=25., v_set=25., lines='two', lane_changes=False)
    g = sim.until(lambda g: g.phase in ('skipped', 'committed'))
    self.assertEqual(g.phase, 'skipped')
    self.assertAlmostEqual(sim.d, max(400., 15. * 25.), delta=2.)
    self.assertEqual([g.lane_need for _, _, g in sim.log if g.lane_need != 'none'], [])
    self.assertIn("Lane changes are off: maneuvers that need one will be skipped", [a.text1 for _, _, g in sim.log for a in g.alerts])

  def test_turn_lane_need_from_route_data(self):
    # a left turn from a two-lane one-way road whose route data marks only the left lane valid; that lane also goes
    # straight on, so the junction carries it back along the approach (a left-only lane there is a pocket: test_executor_lanes)
    turn = maneuver('turn', 'left', s=600., lanes=(Lane(('left', 'straight'), True), Lane(('straight',), False)), lane_count=2)
    sim = Sim(route(turn), v=12., v_set=12., lines='twoCurb')
    g = sim.until(lambda g: g.lane_need != 'none')
    self.assertEqual((g.lane_need, g.lane_why), ('left', 'lanes'))
    self.assertNotIn("Left turn ahead", [a.text1 for _, _, g in sim.log for a in g.alerts])
    g = sim.until(lambda g: g.phase in ('skipped', 'committed'))
    self.assertEqual(g.phase, 'skipped')
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [LANE_NOT_REACHED])

  def test_turn_ahead_without_lane_data(self):
    sim = Sim(far_left(s=600.), v=12., v_set=12.)
    sim.until(lambda g: g.phase == 'prepare')
    sim.tick()
    self.assertEqual(sim.raised("Left turn ahead"), [sim.log[-2][0]])
    self.assertAlmostEqual(sim.log[-2][1], 400., delta=1.)
    self.assertEqual(sim.g.lane_need, 'none')

  def test_manual_announced_at_200m(self):
    uturn = maneuver('manual', 'left', s=400., theta=-180., action='uturn', road='Elm St')
    sim = Sim(route(uturn), v=10., v_set=10.)
    g = sim.until(lambda g: g.phase == 'manual')
    self.assertAlmostEqual(sim.log[-1][1], 200., delta=1.)
    self.assertEqual([(a.event, a.text1) for a in g.alerts], [('tpNavHandback', "U-turn ahead: you take it")])
    sim.until(lambda g: sim.d < -31.)
    sim.tick()
    self.assertEqual(sim.pulses(), [])
    self.assertTrue(all(g.v_target == NO_CAP and g.desire == 'none' for _, _, g in sim.log))
    self.assertIn("Navigation resumed", [a.text1 for _, _, g in sim.log for a in g.alerts])

  def test_manual_named_by_what_was_measured(self):
    # EX-13: a turn handed to the driver because a side of its vertex had too little road for a bearing (theta 0,
    # unmeasured) was announced as a "Sharp turn"; only a measured corner past MANUAL_ANGLE is one
    def handback(*manuals: Maneuver) -> str:
      sim = Sim(route(*manuals), v=10., v_set=10.)
      g = sim.until(lambda g: g.phase == 'manual')
      return next(a.text1 for a in g.alerts if a.event == 'tpNavHandback')

    def manual(s: float, theta: float, measured: bool = True, step: int = 1) -> Maneuver:
      m = maneuver('manual', 'right', s=s, theta=theta, R=None, road='Elm St', step=step)
      return m if measured else dataclasses.replace(m, bearing_out=None)
    self.assertEqual(handback(manual(400., 150.)), "Sharp turn ahead: you take it")
    self.assertEqual(handback(manual(400., 0., measured=False)), "Turn ahead: you take it")
    self.assertEqual(handback(manual(400., 150.), manual(420., 0., measured=False, step=2)),
                     "Sharp turn ahead, then turn: you take it")
    self.assertEqual(handback(manual(400., 0., measured=False), manual(420., 150., step=2)),
                     "Turn ahead, then sharp turn: you take it")

  def test_arrival_at_40m(self):
    sim = Sim(route(maneuver('turn', 'right', s=150.)), target=2, v=10., v_set=10.)
    sim.s = sim.m.s - 100.
    sim.ex.tracks[1].passed = True
    g = sim.until(lambda g: g.arrived)
    self.assertAlmostEqual(sim.log[-1][1], 40., delta=0.6)
    self.assertIn("Arriving: take over to park", [a.text1 for a in g.alerts])

  def test_starts_behind(self):
    # first seen inside its turn-in distance: skipped, with a reroute, on the first tick
    sim = Sim(curb_right(s=3.))
    g = sim.tick()
    self.assertEqual((g.phase, g.reroute.reason, g.reroute.avoid), ('skipped', SKIPPED_TURN, 1))
    self.assertEqual([a.text1 for a in g.alerts], ["Turn skipped: too close at start"])

  def test_maneuver_behind_at_start_is_passed(self):
    sim = Sim(route(maneuver('turn', 'right', s=150.), maneuver('turn', 'left', s=400., step=2)), target=2, s=200.)
    g = sim.tick()
    self.assertEqual(g.maneuver_idx, 2)


def ended(g: Guidance) -> bool:
  return g.phase in ('done', 'missed', 'skipped')


def jump_at(sim: Sim, d_before: float = 6.72, d_after: float = -7.2) -> None:
  """Drives to d_before, then moves the tracker's s so its d reads d_after on the next tick, and keeps it there: the La
  Jolla corner jump (R4 OSM run, 650.19 s: navd's d went 6.72 -> -7.2 m in one tick, the car 5.4 m short of the vertex)."""
  while sim.d > d_before:
    sim.tick()
  sim.s_offset = d_before - d_after


def alerts_text(sim: Sim) -> list[str]:
  return [a.text1 for _, _, g in sim.log for a in g.alerts]


def cap_holds_to_release(sim: Sim, ticks_after: int = int(2. / DT)) -> bool:
  """The speed cap holds from 6 m out to where it releases, 10 m past the vertex, also when the turn ends there unpulsed."""
  release = APPROACH.release_past_vertex_m
  while sim.log[-1][1] > -release - 1. and ticks_after > 0:
    sim.tick()
    ticks_after -= 1
  return all(g.v_target < NO_CAP for _, d, g in sim.log if -release + 0.5 < d < 6.)


class TestTrackerJump(unittest.TestCase):
  """K4: a one-tick jump of the tracker's d is a position event, never a driver miss."""

  def test_corner_jump_pulses_on_odometry(self):
    # under 15 deg turned and short of the vertex by odometry: the deadline pulse fires when the odometry d crosses 5 m
    sim = Sim(curb_right(s=150., theta=97.3))
    jump_at(sim)
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    jumps = [e for e in sim.events if e['event'] == 'positionJump']
    self.assertEqual(len(jumps), 1)
    self.assertAlmostEqual(jumps[0]['d_tracker'], -7.2, delta=0.2)
    self.assertTrue(jumps[0]['held'])
    self.assertNotIn('missed', [e['event'] for e in sim.events])
    self.assertTrue(all(e['d'] > 0. for e in sim.events if e['event'] == 'unsignalled'))
    self.assertEqual([p['trigger'] for p in sim.pulses()], [GPS])
    d_edge = sim.edges[0][1]  # the true d on the tick the model took it
    self.assertLessEqual(d_edge, PROFILE.pulse.curb_deadline_m)
    self.assertGreater(d_edge, PROFILE.pulse.curb_deadline_m - 0.5)
    self.assertTrue(all(g.reroute is None for _, _, g in sim.log))
    # the speed cap holds through the jump until 10 m past the vertex
    release = APPROACH.release_past_vertex_m
    self.assertTrue(all(g.v_target < NO_CAP for _, d, g in sim.log if -release + 0.5 < d < 6.))

  def test_corner_jump_while_the_driver_turns(self):
    # the driver is 37 deg into the corner when the tracker jumps: no pulse, no "Turn missed", the turn ends quietly
    sim = Sim(curb_right(s=150., theta=97.3))
    sim.driver_turn_at = 12.
    jump_at(sim)
    self.assertGreater(sim.turned, PROFILE.pulse.no_edge_turned_deg)
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    self.assertEqual(sim.pulses(), [])
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'done'], ['positionJump'])
    self.assertTrue(all(g.reroute is None for _, _, g in sim.log))
    self.assertFalse(any(text.startswith(("Turn missed", "Turn skipped")) for text in alerts_text(sim)))
    self.assertEqual(g.counters.clear_seq, 0)  # nothing was pulsed, so nothing to clear
    self.assertLess(sim.log[-1][1], 0.)  # it ended past the vertex, short of where the cap releases ...
    self.assertTrue(cap_holds_to_release(sim))  # ... and the cap still held to there
    jump = next(e for e in sim.events if e['event'] == 'positionJump')
    self.assertGreater(jump['turned'], PROFILE.pulse.no_edge_turned_deg)  # the log says why no pulse went out

  def test_corner_jump_then_straight(self):
    # no pulse can go out (lateral off) and the car goes straight: a loud skip with the position cause, and a reroute
    sim = Sim(curb_right(s=150., theta=97.3))
    jump_at(sim)
    sim.lat_active = False
    g = sim.until(ended)
    self.assertEqual((g.phase, g.reroute.reason, g.reroute.avoid), ('skipped', SKIPPED_TURN, 1))
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], ['positionJump'])
    self.assertIn("Turn skipped: position uncertain", [a.text1 for a in g.alerts])
    self.assertAlmostEqual(sim.log[-1][1], -APPROACH.release_past_vertex_m, delta=0.5)

  def test_one_tick_glitch_is_ridden_out(self):
    # the tracker reads 10 m ahead for one tick 12 m out, then agrees again: the usual deadline pulse, nothing else
    sim = Sim(curb_right(s=150.))
    while sim.d > 12.:
      sim.tick()
    sim.s_offset = 10.
    sim.tick()
    sim.s_offset = 0.
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    self.assertEqual([e['event'] for e in sim.events if e['event'].startswith('position')], ['positionJump', 'positionAgrees'])
    self.assertEqual([p['trigger'] for p in sim.pulses()], [GPS])
    self.assertAlmostEqual(sim.edges[0][1], PROFILE.pulse.curb_deadline_m, delta=0.5)

  def test_no_pulse_while_stopping_after_a_jump(self):
    # the existing guards stay on the jump path: stopped at a red 6 m short, the held d waits, then pulses on the move
    sim = Sim(curb_right(s=150.))
    jump_at(sim)
    sim.v, sim.follow_cap, sim.should_stop = 0., False, True
    sim.tick(int(5 / DT))
    self.assertEqual(sim.pulses(), [])
    self.assertEqual(sim.g.phase, 'armed')
    sim.should_stop, sim.follow_cap, sim.v = False, True, 0.5
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    self.assertEqual([p['trigger'] for p in sim.pulses()], [GPS])
    self.assertLessEqual(sim.edges[0][1], PROFILE.pulse.curb_deadline_m)

  def test_correction_far_from_the_vertex_is_followed(self):
    # the tracker read 8 m long and a fix corrects it 100 m out: logged, followed, and the pulse lands on the true deadline
    sim = Sim(curb_right(s=200.))
    sim.s_offset = -8.
    while sim.d > 100.:
      sim.tick()
    sim.s_offset = 0.
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    jumps = [e for e in sim.events if e['event'] == 'positionJump']
    self.assertEqual([j['held'] for j in jumps], [False])
    self.assertAlmostEqual(sim.edges[0][1], PROFILE.pulse.curb_deadline_m, delta=0.5)
    # a correction within three s_std is the tracker's own uncertainty, not a jump
    sim = Sim(curb_right(s=200.), s_std=3.)
    sim.s_offset = -8.
    while sim.d > 10.:
      sim.tick()
    sim.s_offset = 0.
    sim.tick()
    self.assertNotIn('positionJump', [e['event'] for e in sim.events])


class TestTurnedAngle(unittest.TestCase):
  """K5: the turned angle runs from the incoming leg (the yaw before the corner), not from the first pulse."""

  def test_driver_began_before_the_deadline_pulse(self):
    # La Jolla (R4 track run): 97.3 deg, 25 deg of it before the 5 m deadline pulse, measured 72.4 deg -> missed wrongExit
    sim = Sim(curb_right(s=150., theta=97.3))
    sim.driver_turn_at = PROFILE.pulse.curb_deadline_m + math.radians(25.) * sim.m.R
    sim.until(lambda g: bool(sim.pulses()))
    self.assertEqual(sim.pulses()[0]['trigger'], GPS)
    self.assertAlmostEqual(sim.turned, 25., delta=1.5)
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    self.assertNotIn('missed', [e['event'] for e in sim.events])
    done = [e for e in sim.events if e['event'] == 'done']
    self.assertGreaterEqual(done[0]['turned'], 97.3 - PROFILE.pulse.done_margin_deg)
    self.assertTrue(all(g.reroute is None for _, _, g in sim.log))

  def test_over_rotation_counts_the_turn_before_the_pulse(self):
    # 25 deg before the pulse, 125 deg in all on a 90 deg route: past angle + 30 deg, so "Turning too far"
    sim = Sim(curb_right(s=150., theta=90.), turn_to=125.)
    sim.driver_turn_at = PROFILE.pulse.curb_deadline_m + math.radians(25.) * sim.m.R
    sim.until(lambda g: sim.turned >= 125. and not sim.turning)
    sim.tick(10)
    self.assertIn("Turning too far", [a.text2 for _, _, g in sim.log for a in g.alerts])


class TestLateralOff(unittest.TestCase):
  """K6: openpilot lateral off through the approach. The driver is told in time, nothing pulses, and what the car did
  decides: the route's turn taken ends quietly, straight on is the normal missed path."""

  def test_driver_takes_a_curb_right(self):
    sim = Sim(curb_right(s=150.))
    sim.lat_active, sim.driver_turn_at = False, 8.
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    self.assertEqual(sim.pulses(), [])
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'done'], ['driver'])
    self.assertIn('latInactive', [e['event'] for e in sim.events])
    self.assertTrue(all(g.reroute is None for _, _, g in sim.log))
    self.assertFalse(any(text.startswith(("Turn missed", "Turn skipped")) for text in alerts_text(sim)))
    self.assertTrue(all(a.event != 'tpNavTakeControl' for _, _, g in sim.log for a in g.alerts))
    self.assertEqual(g.counters, NO_COUNTS)  # no pulse, no clear, no lane request
    # told in time: the turn prompt leads turn-in by 100 ft of signal plus 2 s
    raised = sim.raised("Signal right: Elm St")
    self.assertTrue(raised)
    d_first = next(d for t, d, _ in sim.log if t == raised[0])
    self.assertGreaterEqual(d_first - D_TI, 30.5 + 2. * sim_speed(sim, raised[0]))
    self.assertTrue(cap_holds_to_release(sim))  # done before the cap releases: the cap holds through the corner anyway

  def test_driver_takes_a_curb_right_at_their_own_speed(self):
    # not engaged, the driver on the pedals: 10 m/s to 30 m out, then 4.5 m/s round the corner, whatever the cap says.
    # The skip test would read too fast from 40 m out (R4 OSM, 41 m at 10.4 m/s), but it guards a pulse and none goes out.
    for long_control in (True, False):
      with self.subTest(long_control=long_control):
        sim = Sim(curb_right(s=150.), v=10., v_set=10., follow_cap=False, long_control=long_control)
        sim.lat_active, sim.driver_turn_at = False, 6.
        while sim.d > 30.:
          sim.tick()
        sim.v = 4.5
        g = sim.until(ended)
        self.assertEqual((g.phase, g.reroute), ('done', None))
        self.assertEqual([e['event'] for e in sim.events if e['event'] in ('skipped', 'missed')], [])
        self.assertFalse(any(text.startswith(("Turn missed", "Turn skipped")) for text in alerts_text(sim)))
        self.assertTrue(sim.raised("Signal right: Elm St"))

  def test_too_fast_skips_once_lateral_comes_on(self):
    # the same approach, openpilot lateral back on at 25 m and still far too fast: the skip, at once
    sim = Sim(curb_right(s=150.), v=10., v_set=10., follow_cap=False, long_control=False)
    sim.lat_active = False
    while sim.d > 25.:
      sim.tick()
    self.assertIn(sim.g.phase, ('prepare', 'armed'))  # no skip while lateral was off
    sim.lat_active = True
    g = sim.until(ended, limit_s=1.)
    self.assertEqual((g.phase, g.reroute.reason), ('skipped', SKIPPED_TURN))
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [TOO_FAST])

  def test_driver_takes_a_late_far_left(self):
    # the driver turns only from the vertex on: 10 m past it the car has turned 48 deg, so it is not judged straight
    sim = Sim(far_left(s=150., R=12.))
    sim.lat_active, sim.driver_turn_at = False, 0.
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    self.assertEqual(sim.pulses(), [])
    self.assertTrue(all(g.reroute is None for _, _, g in sim.log))

  def test_straight_on_is_missed(self):
    sim = Sim(curb_right(s=150.))
    sim.lat_active = False
    g = sim.until(ended)
    self.assertEqual((g.phase, g.reroute.reason, g.reroute.avoid), ('missed', MISSED_TURN, 1))
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'missed'], [NOT_TAKEN])
    self.assertIn("Turn missed", [a.text1 for a in g.alerts])
    # judged where the speed cap releases: a turning car has turned well past 15 deg by then
    self.assertAlmostEqual(sim.log[-1][1], -APPROACH.release_past_vertex_m, delta=0.5)

  def test_keep_judged_by_route_progress(self):
    keep = maneuver('keep', 'right', s=700., theta=30., R=200., action='off ramp', road='Exit 12')
    # the driver takes the ramp: the car stays on the route past the gore
    sim = Sim(route(keep), v=20., v_set=20., lines='twoCurb')
    sim.lat_active = False
    g = sim.until(ended)
    self.assertEqual(g.phase, 'done')
    self.assertEqual(sim.pulses(), [])
    self.assertTrue(all(g.reroute is None for _, _, g in sim.log))
    # the driver stays on the main road: the route diverges 30 deg to the right
    sim = Sim(route(keep), v=20., v_set=20., lines='twoCurb')
    sim.lat_active = False
    while not ended(sim.g or sim.tick()):
      sim.lateral = min(sim.d, 0.) * math.sin(math.radians(30.))
      sim.tick()
    self.assertEqual((sim.g.phase, sim.g.reroute.reason), ('missed', MISSED_TURN))
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'missed'], [NOT_TAKEN])


class TestAlerts(unittest.TestCase):
  def test_one_event_chimes_one_at_a_time(self):
    alerts = Alerts()
    a, b = Alert('tpNavPrompt', 'one'), Alert('tpNavPrompt', 'two')
    alerts.post(a)
    alerts.post(b)
    alerts.post(Alert('tpNavSkip', 'skip'))
    self.assertEqual(alerts.raised(0.), (a, Alert('tpNavSkip', 'skip')))
    self.assertEqual(alerts.raised(DT), ())
    self.assertEqual(alerts.raised(CHIME_GAP_S - DT), ())
    self.assertEqual(alerts.raised(CHIME_GAP_S), (b,))

  def test_urgent_goes_out_on_its_tick(self):
    alerts = Alerts()
    alerts.post(Alert('tpNavPrompt', 'Signal right'))
    self.assertEqual(len(alerts.raised(0.)), 1)
    alerts.post(Alert('tpNavPrompt', 'Arriving: take over to park'), urgent=True)
    self.assertEqual(alerts.raised(DT), (Alert('tpNavPrompt', 'Arriving: take over to park'),))

  def test_sustained_goes_first(self):
    alerts = Alerts()
    held, waiting = Alert('tpNavPrompt', RES_TEXT), Alert('tpNavPrompt', 'Signal right')
    alerts.post(waiting)
    for i in range(10):
      alerts.sustain(held, i * DT)
      self.assertEqual(alerts.raised(i * DT), (held,))
    self.assertEqual(alerts.raised(10 * DT), ())
    self.assertEqual(alerts.raised(9 * DT + CHIME_GAP_S), (waiting,))

  def test_texts_are_listable(self):
    sim = Sim(far_left(s=150.), responds=False)
    sim.until(lambda g: g.phase == 'missed')
    for _, _, g in sim.log:
      for alert in g.alerts:
        self.assertTrue(alert.text1)


class TestResume(unittest.TestCase):
  def test_res_prompt(self):
    def held(**kw):
      prompt, now = ResumePrompt(), 0.
      model = make_model(0., accel=kw.pop('accel', 0.6), should_stop=kw.pop('should_stop', False))
      sm = services(model, v=0., standstill=True, cruise_standstill=True, **kw)
      for _ in range(int(2. / DT)):
        if prompt.update(sm, now):
          return now
        now += DT
      return None
    self.assertLessEqual(held(), 0.6)
    self.assertIsNone(held(should_stop=True))
    self.assertIsNone(held(lead=3.5))
    self.assertIsNotNone(held(lead=6.))
    self.assertIsNone(held(accel=0.1))
    # through the executor: holdPrompt and the chimed prompt for as long as the car holds
    sim = Sim(curb_right(s=1000.), v=0., follow_cap=False)
    sim.cruise_standstill, sim.accel = True, 0.6
    sim.tick(int(0.6 / DT))
    g = sim.tick()
    self.assertTrue(g.hold_prompt)
    self.assertIn(RES_TEXT, [a.text1 for a in g.alerts])
    sim.cruise_standstill = False
    self.assertFalse(sim.tick().hold_prompt)


if __name__ == '__main__':
  unittest.main()
