"""Maneuvers from a parsed route: where each junction is, what kind it is, which side, and how fast to take it.

derive(doc) returns one Maneuver per step, at the step's first vertex, plus an arrival for documents whose last step is not
an arrive step (v0 and v1 never carry one). Kinds follow section 3.2: the provider's ramp, fork, merge, straight and name-change
labels win over geometry, then the heading change across the vertex decides, except that a provider ramp or fork of 60 deg
or more is a turn (the demo's 97 deg on-ramp): a keep pulse cannot make the model take a near-90 deg corner. Corner speed
follows section 5.8.

Pure Python plus numpy: no cereal, Params or msgq.
"""
import math
from dataclasses import dataclass

import numpy as np

from openpilot.selfdrive.navigation.route import local_meters
from openpilot.turnpilot.nav.adapters import SIDES, Lane, Opening, Step
from openpilot.turnpilot.nav.route_doc import RouteDoc

KINDS = ('none', 'turn', 'keep', 'manual', 'arrive')

BEARING_NEAR, BEARING_FAR = 15., 30.  # m each side of the vertex: the chord whose bearing gives a road's heading
MIN_CHORD = 2.  # m: with less road than this between neighbouring maneuvers, a side has no bearing
STRAIGHT_OFFSET = 1.5  # m: a chord reaches past a 'none' maneuver only where the road keeps this close to a straight line
KEEP_ANGLE = 15.  # deg: below this a junction is a bend (none)
TURN_ANGLE = 45.  # deg: from here a junction is a turn
RAMP_TURN_ANGLE = 60.  # deg: a provider ramp or fork this sharp is a turn: a keep pulse cannot take a near-90 deg corner
MANUAL_ANGLE = 135.  # deg: past this the turn needs near full lock, so the driver takes it
CURB_T = 8.  # m: corner tangent length on the curb side (v1 Model 3 figure, re-measured at WP14)
FAR_T = 12.  # m: on the far side
LANE_T = 3.5  # m added per extra exit lane
MIN_RADIUS_ANGLE = 1.  # deg: below this the corner is straight and has no radius

MANUAL_ACTIONS = ('uturn', 'roundabout', 'ferry')
KEEP_ACTIONS = ('ramp', 'fork')
NONE_ACTIONS = ('merge', 'straight', 'name_change')


@dataclass(frozen=True)
class CornerLimits:
  """The two physical limits on corner speed (section 5.8). The defaults are the 2016 Prius with provisional WP14 constants."""
  max_lateral_accel: float = 1.5023147650693636  # m/s^2, TOYOTA_PRIUS maxLateralAccel (torque_data/params.toml:69)
  lateral_fraction: float = 0.8
  steer_ratio: float = 15.74  # toyota/values.py:234
  wheelbase: float = 2.7  # m
  max_wheel_rate: float = 90.  # deg/s of steering wheel: 0.9 x the 100 deg/s Toyota rate guard (carcontroller.py:34-35)
  ramp_length: float = 6.  # m over which the wheel winds up at turn-in


PRIUS = CornerLimits()


def wheel_angle(radius: float, limits: CornerLimits = PRIUS) -> float:
  """Degrees of steering wheel for a circle of this radius."""
  return limits.steer_ratio * math.degrees(math.atan(limits.wheelbase / radius))


def lateral_speed(radius: float, limits: CornerLimits = PRIUS) -> float:
  return math.sqrt(limits.lateral_fraction * limits.max_lateral_accel * radius)


def rate_speed(radius: float, limits: CornerLimits = PRIUS) -> float:
  """The speed at which winding the wheel to this radius over ramp_length takes exactly max_wheel_rate."""
  return limits.max_wheel_rate * limits.ramp_length / wheel_angle(radius, limits)


def corner_speed(radius: float, limits: CornerLimits = PRIUS) -> float:
  """v_turn: the lower of the lateral and steering-rate limits, m/s."""
  return min(lateral_speed(radius, limits), rate_speed(radius, limits))


def corner_radius(theta: float, curb: bool, extra_lanes: int = 0) -> float | None:
  """R = T / tan(theta / 2), T = 8 m curb side or 12 m far side plus 3.5 m per extra exit lane. None for a straight."""
  angle = min(abs(theta), 179.)
  if angle < MIN_RADIUS_ANGLE:
    return None
  return ((CURB_T if curb else FAR_T) + LANE_T * extra_lanes) / math.tan(math.radians(angle / 2))


@dataclass(frozen=True)
class Maneuver:
  step: int  # index of the step whose first vertex this is; len(doc.steps) for a synthesized arrival
  s: float  # m along the route to the junction vertex
  lon: float
  lat: float
  kind: str  # none, turn, keep, manual, arrive
  side: str  # none, left, right
  theta: float  # deg, heading change across the vertex, right positive
  R: float | None  # m, corner radius; None for none, manual and arrive
  v_turn: float | None  # m/s; None for none, manual and arrive
  manual: bool  # the driver takes it: U-turns, roundabouts, ferries and turns sharper than 135 deg
  lanes: tuple[Lane, ...]  # approach lanes at the junction, left to right
  lane_count: int | None
  openings: tuple[Opening, ...]  # side roads on the maneuver side before the junction, farthest first
  action: str  # the provider's label in adapters.ACTIONS
  maneuver: str | None  # the provider's raw value
  road: str  # the road after the maneuver (the destination name for an arrival)
  bearing_in: float | None  # deg, heading of the road into the junction
  bearing_out: float | None  # deg, heading of the road out of it
  curb: bool  # the maneuver side is the curb side
  exit: str | None
  branches: int | None

  @property
  def turn(self) -> str:
    """The companion's Turn word for this maneuver, as the car classified it."""
    if self.kind == 'arrive':
      return 'Arrive'
    if self.kind == 'none' or self.side not in SIDES:
      return 'Ahead'
    return self.side.capitalize()


def _position(doc: RouteDoc, s: float) -> np.ndarray:
  return np.array([np.interp(s, doc.path_s, doc.path[:, 0]), np.interp(s, doc.path_s, doc.path[:, 1])])


def _bearing(a: np.ndarray, b: np.ndarray) -> float:
  east = (b[0] - a[0]) * math.cos(math.radians((a[1] + b[1]) / 2))
  return math.degrees(math.atan2(east, b[1] - a[1])) % 360


def _chord(doc: RouteDoc, vertex: float, neighbour: float) -> float | None:
  """Heading of the road on one side of a vertex, over 15-30 m from it, kept short of the neighbouring maneuver vertex."""
  room = abs(neighbour - vertex)
  far = min(BEARING_FAR, room)
  near = min(BEARING_NEAR, far / 2)
  if far - near < MIN_CHORD:
    return None
  sign = 1. if neighbour > vertex else -1.
  ends = sorted((vertex + sign * near, vertex + sign * far))
  return _bearing(_position(doc, ends[0]), _position(doc, ends[1]))


def heading_change(bearing_in: float | None, bearing_out: float | None) -> float:
  """Signed degrees from bearing_in to bearing_out in (-180, 180], right positive; 0 when either is unknown."""
  if bearing_in is None or bearing_out is None:
    return 0.
  return -((bearing_in - bearing_out + 180) % 360 - 180)


def classify(step: Step, theta: float, first: bool, measured: bool = True) -> str:
  """The kind of the maneuver at a step's first vertex (section 3.2). The first rule that matches wins.

  measured is False when a side of the vertex has too little road for a bearing. The car then cannot size or steer the corner,
  so anything but a provider-labelled straight goes to the driver."""
  angle = abs(theta)
  if step.action == 'arrive':
    return 'arrive'
  if first or step.action == 'depart':
    return 'none'
  if step.manual or step.action in MANUAL_ACTIONS or angle > MANUAL_ANGLE:
    return 'manual'
  if not measured and step.action not in NONE_ACTIONS:
    return 'manual'
  if step.action in KEEP_ACTIONS:
    return 'turn' if angle >= RAMP_TURN_ANGLE else 'keep'
  if step.action in NONE_ACTIONS:
    return 'none'
  if angle >= TURN_ANGLE:
    return 'turn'
  if angle >= KEEP_ANGLE and step.side_hint != 'none':
    return 'keep'
  return 'none'


def _side(kind: str, step: Step, theta: float) -> str:
  """Geometry decides the side of a turn or a geometric keep. The provider's side wins for its ramps, forks and manual maneuvers,
  where the angle can be small or near 180 deg."""
  geometry = ('right' if theta > 0 else 'left') if abs(theta) >= KEEP_ANGLE else 'none'
  hint = step.side_hint
  if kind == 'none':
    return 'none'
  if kind == 'arrive':
    return hint if any(side in step.modifier for side in SIDES) else 'none'  # the side the destination is on
  if kind == 'turn' or (kind == 'keep' and step.action not in KEEP_ACTIONS):
    return geometry if geometry != 'none' else hint
  return hint if hint != 'none' else geometry


def _straight(doc: RouteDoc, a: float, b: float) -> bool:
  """The road from route meters a to b keeps within STRAIGHT_OFFSET of the straight line between its ends."""
  start, end = _position(doc, a), _position(doc, b)
  inside = doc.path[(doc.path_s > a) & (doc.path_s < b)]
  if not len(inside):
    return True
  east, north = local_meters(end, start)
  length = math.hypot(east, north)
  if length < MIN_CHORD:
    return False
  offset = local_meters(inside, start)
  return float(np.abs(offset[:, 0] * north - offset[:, 1] * east).max()) / length <= STRAIGHT_OFFSET


def _maneuver(doc: RouteDoc, i: int, limits: CornerLimits, before: float | None = None, after: float | None = None) -> Maneuver:
  """The maneuver at step i's first vertex. Its chords stop at the neighbouring steps' vertices, or at `before` and `after`."""
  step = doc.steps[i]
  s = float(doc.step_s[i])
  if before is None:
    before = float(doc.step_s[i - 1]) if i > 0 else 0.
  if after is None:
    after = float(doc.step_s[i + 1]) if i + 1 < len(doc.steps) else doc.length
  bearing_in = _chord(doc, s, before) if i > 0 else None
  bearing_out = _chord(doc, s, after)
  theta = heading_change(bearing_in, bearing_out)
  kind = classify(step, theta, first=i == 0, measured=bearing_in is not None and bearing_out is not None)
  side = _side(kind, step, theta)
  curb = side == step.curb_side
  radius = corner_radius(theta, curb) if kind in ('turn', 'keep') else None
  lon, lat = step.points[0]
  return Maneuver(step=i, s=s, lon=float(lon), lat=float(lat), kind=kind, side=side, theta=theta, R=radius,
                  v_turn=None if radius is None else corner_speed(radius, limits), manual=kind == 'manual', lanes=step.lanes,
                  lane_count=step.lane_count, openings=tuple(o for o in step.openings if o.side == side), action=step.action,
                  maneuver=step.maneuver, road=step.road, bearing_in=bearing_in, bearing_out=bearing_out, curb=curb, exit=step.exit,
                  branches=step.branches)


def _arrival(doc: RouteDoc) -> Maneuver:
  last = doc.steps[-1]
  lon, lat = doc.path[-1]
  return Maneuver(step=len(doc.steps), s=doc.length, lon=float(lon), lat=float(lat), kind='arrive', side='none', theta=0., R=None,
                  v_turn=None, manual=False, lanes=(), lane_count=None, openings=(), action='arrive', maneuver=None,
                  road=doc.destination.name or last.road, bearing_in=_chord(doc, doc.length, float(doc.step_s[-1])), bearing_out=None,
                  curb=False, exit=None, branches=None)


def _reach_past_none(doc: RouteDoc, maneuvers: list[Maneuver], limits: CornerLimits) -> None:
  """EX-13: a maneuver left without a bearing because a 'none' step (a name change, a continue) sits within a few metres
  measures its chord past that step, up to the nearest maneuver that is not 'none', where the road runs straight through
  it. Without this a plain 90 deg turn just after a name change went to the driver as manual. A turn with no room for a
  chord against a real junction, a jog, or the route's start still has no bearing, and still goes to the driver."""
  n = len(maneuvers)
  junctions = [m.kind != 'none' for m in maneuvers]
  previous, last = [0.] * n, 0.
  for i in range(n):
    previous[i], last = last, maneuvers[i].s if junctions[i] else last
  following, last = [doc.length] * n, doc.length
  for i in reversed(range(n)):
    following[i], last = last, maneuvers[i].s if junctions[i] else last
  for i in range(1, n):
    m = maneuvers[i]
    if m.kind == 'arrive' or (m.bearing_in is not None and m.bearing_out is not None):
      continue
    before = previous[i] if m.bearing_in is None and _straight(doc, max(m.s - BEARING_FAR, previous[i]), m.s) else None
    after = following[i] if m.bearing_out is None and _straight(doc, m.s, min(m.s + BEARING_FAR, following[i])) else None
    if before is not None or after is not None:
      maneuvers[i] = _maneuver(doc, i, limits, before, after)


def derive(doc: RouteDoc, limits: CornerLimits = PRIUS) -> list[Maneuver]:
  """Every maneuver on the route in order, ending with the arrival."""
  maneuvers = [_maneuver(doc, i, limits) for i in range(len(doc.steps))]
  _reach_past_none(doc, maneuvers, limits)
  if maneuvers[-1].kind != 'arrive':
    maneuvers.append(_arrival(doc))
  return maneuvers
