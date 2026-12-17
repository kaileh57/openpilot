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


def turn_in_speed(v_ego: float, a_ego: float, a_target_prev: float, d: float, v_turn: float, v_set: float,
                  approach: Approach, d_ti: float, dt: float = DT) -> float:
  """Speed at turn-in (d_ti before the vertex) predicted by integrating the stock cruise law from now.

  The cruise target is min(v_set, v_cmd(d)). While v_cmd binds the clip is the profile's a_cruise_min (U14), otherwise
  the stock -0.5. The jerk window carries a_target_prev, and the achieved accel follows the target with a first-order
  actuator lag. a_ego is the car's achieved accel; a_target_prev seeds both the cruise law's previous output and the
  planner's previous target, which the planner does not publish separately."""
  v, a, a_cruise, a_target = max(v_ego, 0.), a_ego, a_target_prev, a_target_prev
  for _ in range(int(MAX_PREDICT_S / dt)):
    if d <= d_ti or v <= 0.:
      break
    v_cmd = command(d, v_turn, approach, d_ti)
    a_min = approach.a_cruise_min_mps2 if v_cmd <= v_set else A_CRUISE_MIN
    a_cruise = a_target = get_cruise_accel(min(v_cmd, v_set), v, a_cruise, a_target, dt, a_min)
    a += (a_target - a) * dt / approach.lag_s
    v = max(v + a * dt, 0.)
    d -= v * dt
  return v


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
