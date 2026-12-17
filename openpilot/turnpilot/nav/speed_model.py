"""Turn speed on the approach (plan 5.8, D8): the corner speed from the profile, NavSpeed's published command, the plan's
corner radius, and a copy of the stock cruise law for the skip test.

The cruise law is copied from `longitudinal_planner.py` (get_cruise_accel, the jerk table and A_CRUISE_MIN) rather than
imported, because importing the planner pulls the acados MPC into navd. `test_executor.test_cruise_law_parity` checks the
copy against the stock module. The corner-speed formula itself lives in `maneuvers.py` (corner_speed, CornerLimits); this
module only builds its limits from the profile.

The skip test integrates the cruise law commanded by exactly what NavSpeed publishes, v_cmd(d), so it predicts the speed
the car will reach at turn-in under the shipped approach law, not under a harsher one.
"""
import math
from dataclasses import dataclass, replace

import numpy as np

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.turnpilot.nav.maneuvers import PRIUS, CornerLimits, corner_speed, rate_speed
from openpilot.turnpilot.nav.tuning import Approach, Turn

# copied from openpilot/selfdrive/controls/lib/longitudinal_planner.py (parity test)
J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5

DT = 0.05  # s, the planner and modeld frame (DT_MDL)
PLAN_HORIZON_S = 3.  # the plan radius reads curvature over this much plan time (plan 5.8)
PLAN_MIN_SPEED = 1.  # m/s: slower plan points give no curvature
MAX_PREDICT_S = 120.  # the skip simulation never runs longer than this
MIN_PLAN_RADIUS = 5.  # m: about the Prius's turning circle at full lock; a tighter plan radius is noise
HOLD_TOL = 0.05  # m/s: the approach hold's resolution (EX-3)
HOLD_BUDGET = 8  # predictions per tick for the approach hold at most


def _interp(x: float, xp: list[float], fp: list[float]) -> float:
  """np.interp for one point on a short increasing table, in plain Python (the skip test runs it thousands of times)."""
  if x <= xp[0]:
    return fp[0]
  for i in range(1, len(xp)):
    if x <= xp[i]:
      return fp[i - 1] + (fp[i] - fp[i - 1]) * (x - xp[i - 1]) / (xp[i] - xp[i - 1])
  return fp[-1]


def get_cruise_accel(v_cruise: float, v_ego: float, a_cruise_prev: float, a_target_prev: float, dt: float,
                     a_min: float = A_CRUISE_MIN) -> float:
  """The stock cruise law: a proportional pull toward v_cruise, clipped to [a_min, ACCEL_MAX], then jerk-limited."""
  target_accel = min(max(v_cruise - v_ego, a_min), ACCEL_MAX)
  j_cruise = _interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  return min(max(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt), a_cruise_prev + j_cruise * dt)


def corner_limits(turn: Turn, max_lateral_accel: float = PRIUS.max_lateral_accel) -> CornerLimits:
  """maneuvers.CornerLimits for the car (CP.maxLateralAccel) with the profile's turn constants."""
  return replace(PRIUS, max_lateral_accel=max_lateral_accel, lateral_fraction=turn.lat_accel_scale,
                 max_wheel_rate=turn.omega_max_dps, ramp_length=turn.l_ramp_m)


@dataclass(frozen=True)
class TurnSpeed:
  v_turn: float  # m/s
  rate_bound: bool  # the steering-rate limit binds (skip tolerance skip_tol_rate_mps), else the lateral one


def turn_speed(radius: float, limits: CornerLimits) -> TurnSpeed:
  v_turn = corner_speed(radius, limits)
  return TurnSpeed(v_turn, v_turn == rate_speed(radius, limits))


def skip_tolerance(speed: TurnSpeed, approach: Approach) -> float:
  return approach.skip_tol_rate_mps if speed.rate_bound else approach.skip_tol_lateral_mps


def approach_cap(d: float, v_turn: float, approach: Approach, d_ti: float) -> float:
  """v_cap(d) = sqrt(v_turn^2 + 2 decel max(d - d_ti, 0)): the approach curve, d in m to the vertex."""
  return math.sqrt(v_turn ** 2 + 2. * approach.decel_mps2 * max(d - d_ti, 0.))


def command(d: float, v_turn: float, approach: Approach, d_ti: float) -> float:
  """NavSpeed's published command v_cmd(d) = max(v_turn - floor, v_cap(d) - offset) (plan 5.8)."""
  return max(v_turn - approach.command_floor_mps, approach_cap(d, v_turn, approach, d_ti) - approach.command_offset_mps)


def corner_command(d: float, v_turn: float, v_after: float, approach: Approach, d_ti: float) -> float:
  """v_cmd(d) of a turn whose corner speed is v_turn up to turn-in and v_after from there (EX-7: the plan has shown the
  whole corner, wider than the route's). Past turn-in the raise climbs the approach curve's mirror image, sqrt(v_turn^2 +
  2 decel (d_ti - d)) - offset, rather than stepping to v_after - floor: at most there, the car carries no more speed over
  v_turn than it can shed at a_cruise_min (1.5 m/s^2) within two-thirds of the way it has come since turn-in, so a later,
  tighter reading of the corner still finds it near v_turn (at the vertex 5 m on: v_turn 1.84 -> 2.66 m/s at most)."""
  cmd = command(d, v_turn, approach, d_ti)
  if d >= d_ti or v_after <= v_turn:
    return cmd
  rise = math.sqrt(v_turn ** 2 + 2. * approach.decel_mps2 * (d_ti - d)) - approach.command_offset_mps
  return max(cmd, min(command(d, v_after, approach, d_ti), rise))


@dataclass(frozen=True)
class Cap:
  """One turn NavSpeed caps on (plan 5.8): d m to its vertex now, the corner speed v_cmd uses up to turn-in, and the one
  it rises toward from turn-in (corner_command: the plan's whole wide corner, EX-7; else the same)."""
  d: float
  v_turn: float
  v_after: float


def predict(v_ego: float, a_ego: float, a_target_prev: float, caps: list[Cap], k: int, v_set: float, hold: float,
            approach: Approach, d_ti: float, dt: float = DT) -> float:
  """Speed when caps[k] reaches turn-in (d_ti before its vertex), integrating the stock cruise law from now under exactly
  what NavSpeed is sent: min(hold, the lowest v_cmd(d) of the caps), each cap released release_past_vertex_m past its
  vertex. The cruise target is that command, at most v_set. While it binds (command <= v_set) the clip is the profile's
  a_cruise_min (U14), otherwise the stock -0.5. The jerk window carries a_target_prev, and the achieved accel follows the
  target with a first-order actuator lag. a_ego is the car's achieved accel; a_target_prev seeds both the cruise law's
  previous output and the planner's previous target, which the planner does not publish separately. A car at a standstill
  moves off when the law pulls it (EX-3: the prediction no longer stops at v = 0); it stays put only while nothing does."""
  ds = [c.d for c in caps]
  before = [c.v_turn for c in caps]
  after = [c.v_after for c in caps]
  n, release = len(caps), -approach.release_past_vertex_m
  floor, offset, two_decel = approach.command_floor_mps, approach.command_offset_mps, 2. * approach.decel_mps2
  a_bind, lag = approach.a_cruise_min_mps2, dt / approach.lag_s
  v, a, a_cruise, a_target = max(v_ego, 0.), a_ego, a_target_prev, a_target_prev
  for _ in range(int(MAX_PREDICT_S / dt)):
    if ds[k] <= d_ti:
      break
    v_cmd = hold
    for i in range(n):
      d = ds[i]
      if d > release:
        vt = before[i]
        c = max(vt - floor, math.sqrt(vt * vt + two_decel * max(d - d_ti, 0.)) - offset)  # corner_command(), inlined
        if d < d_ti and after[i] > vt:
          c = max(c, min(after[i] - floor, math.sqrt(vt * vt + two_decel * (d_ti - d)) - offset))
        if c < v_cmd:
          v_cmd = c
    a_min = a_bind if v_cmd <= v_set else A_CRUISE_MIN
    a_cruise = a_target = get_cruise_accel(min(v_cmd, v_set), v, a_cruise, a_target, dt, a_min)
    a += (a_target - a) * lag
    v = max(v + a * dt, 0.)
    if v <= 0. and a <= 0. and a_target <= 0.:
      break  # stopped, and nothing pulls the car on
    step = v * dt
    for i in range(n):
      ds[i] -= step
  return v


def turn_in_speed(v_ego: float, a_ego: float, a_target_prev: float, d: float, v_turn: float, v_set: float,
                  approach: Approach, d_ti: float, dt: float = DT) -> float:
  """predict() for one turn under its own v_cmd(d): the speed at turn-in under the shipped approach law."""
  return predict(v_ego, a_ego, a_target_prev, [Cap(d, v_turn, v_turn)], 0, v_set, math.inf, approach, d_ti, dt)


def approach_hold(v_ego: float, a_ego: float, a_target_prev: float, caps: list[Cap], k: int, aim: float, v_set: float,
                  approach: Approach, d_ti: float, h_prev: float = math.inf, budget: int = HOLD_BUDGET,
                  committed: bool = False) -> float:
  """EX-3: the highest constant hold H on NavSpeed's command, min(H, the caps' v_cmd), under which predict() reaches caps[k]'s
  turn-in at no more than aim. A car below caps[k]'s curve, after a stop or a slow start near the turn or behind the last
  turn's cap, would otherwise be pulled up toward v_cmd(d) at up to ACCEL_MAX and reach the turn too fast to shed it; held
  at H it is pulled no faster than it can still slow. math.inf (no hold) for a car on or above that curve, which gets plan
  5.8's approach unchanged; and when the caps' own law already meets aim. When no hold down to the turn's command floor
  meets aim: math.inf before commit (the skip test then decides), and the floor itself for a committed turn (`committed`:
  its first pulse is out, no skip test runs, and released the plain curve would pull the car over the limit; R1).

  The search starts from where the hold was (receding horizon). With a hold last tick (h_prev, from the floor up to
  caps[k]'s own command) it gallops up from there while that still meets aim, releasing the hold once caps[k]'s own
  command does, and down from there while it does not, in steps that double from 2 x HOLD_TOL, then halves the bracket:
  the hold moves by what the law needs from tick to tick. Without one (h_prev at or over that command: no hold, as no
  command of caps[k] ahead is higher) it checks the command and the floor, then halves the range between them. A warm
  start that failed on noisy aEgo/aTarget used to restart the search from the floor and publish floor + 3.1 m/s for a
  tick, up to 4 m/s under the law's own value (38 such one-tick drops on an open-loop far-side left with a 25 m corner).
  At most `budget` predictions: when they run out, the best hold proven to meet aim stands, or, with none proven yet,
  the lowest one proven not to (the law's value is below it, the search goes on from there next tick)."""
  hi = command(caps[k].d, caps[k].v_turn, approach, d_ti)  # no caps[k] command ahead is higher: H >= hi is no hold
  if v_ego >= hi:
    return math.inf

  def ok(h: float) -> bool:
    return predict(v_ego, a_ego, a_target_prev, caps, k, v_set, h, approach, d_ti) <= aim

  floor = caps[k].v_turn - approach.command_floor_mps
  gave_up = floor if committed else math.inf  # no hold down to the floor meets aim: the skip test decides, or, committed, the floor
  budget -= 1
  step = 2. * HOLD_TOL
  if not h_prev < hi:  # no hold last tick: the whole range, from the command down to the floor
    if ok(hi):
      return math.inf  # the caps' own law already meets aim
    budget -= 1
    if not ok(floor):
      return gave_up
    lo = floor
  elif ok(max(h_prev, floor)):
    lo = max(h_prev, floor)
    while budget > 0:  # gallop up from the last hold: it moves little from tick to tick
      budget -= 1
      h = min(lo + step, hi)
      if not ok(h):
        hi = h
        break
      if h >= hi:
        return math.inf  # the caps' own law meets aim again: the hold ends
      lo, step = h, 2. * step
  elif h_prev <= floor:
    return gave_up
  else:
    hi = h_prev
    while True:  # gallop down from the last hold
      if budget <= 0:
        return hi
      budget -= 1
      h = max(hi - step, floor)
      if ok(h):
        lo = h
        break
      if h <= floor:
        return gave_up
      hi, step = h, 2. * step
  while budget > 0 and hi - lo > HOLD_TOL:
    budget -= 1
    mid = 0.5 * (lo + hi)
    if ok(mid):
      lo = mid
    else:
      hi = mid
  return lo


def braked_speed(v_ego: float, d: float, approach: Approach, d_ti: float) -> float:
  """Speed at turn-in if the driver brakes at the approach decel from now: the skip test without openpilot
  longitudinal, where nothing slows the car automatically."""
  return math.sqrt(max(v_ego ** 2 - 2. * approach.decel_mps2 * max(d - d_ti, 0.), 0.))


def plan_curvature(model_v2, side: float) -> float:
  """The largest plan curvature toward `side` (+1 right, -1 left), 1/m: orientationRate.z / velocity.x (right positive
  in the device frame) over the first PLAN_HORIZON_S of plan with velocity above PLAN_MIN_SPEED; 0 when it never curves
  that way."""
  t = np.asarray(model_v2.orientationRate.t, dtype=float)
  rate = np.asarray(model_v2.orientationRate.z, dtype=float)
  vx = np.asarray(model_v2.velocity.x, dtype=float)
  if not len(t) or not (len(t) == len(rate) == len(vx)):
    return 0.
  ok = (t <= PLAN_HORIZON_S) & (vx > PLAN_MIN_SPEED)
  return max(float(np.max(side * rate[ok] / vx[ok])), 0.) if ok.any() else 0.


def plan_radius(model_v2, side: float, min_turn_deg: float) -> float | None:
  """R = 1 / kmax re-taken from the model's plan once it has taken the pulse (plan 5.8). Only a plan that turns toward the
  side by min_turn_deg within PLAN_HORIZON_S counts, so the radius is the corner's and not a gentle approach curve's
  (which would raise v_turn toward cruise speed). Never below MIN_PLAN_RADIUS. None for any other plan."""
  t = np.asarray(model_v2.orientation.t, dtype=float)
  heading = np.asarray(model_v2.orientation.z, dtype=float)
  near = t <= PLAN_HORIZON_S
  if len(t) != len(heading) or not near.any() or np.degrees(np.max(side * heading[near])) < min_turn_deg:
    return None
  kappa = plan_curvature(model_v2, side)
  return max(1. / kappa, MIN_PLAN_RADIUS) if kappa > 0. else None


def plan_corner(model_v2, side: float, min_turn_deg: float, angle_deg: float, margin_deg: float) -> tuple[float, bool] | None:
  """plan_radius, and whether the plan shows the whole corner (EX-7): its heading toward `side` reaches angle_deg less
  margin_deg anywhere in the plan, the plan's full length and not only PLAN_HORIZON_S. A first reading taken while a
  clothoid entry is only partly in view is wider than the corner, so only a complete one may raise the corner speed. When
  complete, the radius is the tightest of plan_radius and the plan's curvature over the corner up to that point, so it is
  the corner's own. None when plan_radius is None."""
  radius = plan_radius(model_v2, side, min_turn_deg)
  if radius is None:
    return None
  heading = np.degrees(side * np.asarray(model_v2.orientation.z, dtype=float))
  rate = np.asarray(model_v2.orientationRate.z, dtype=float)
  vx = np.asarray(model_v2.velocity.x, dtype=float)
  reached = np.flatnonzero(heading >= angle_deg - margin_deg)
  if not len(reached) or not (len(heading) == len(rate) == len(vx)):
    return radius, False
  ok = (np.arange(len(vx)) <= reached[0]) & (vx > PLAN_MIN_SPEED)
  kappa = float(np.max(side * rate[ok] / vx[ok])) if ok.any() else 0.
  return (min(radius, max(1. / kappa, MIN_PLAN_RADIUS)) if kappa > 0. else radius), True
