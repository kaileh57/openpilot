"""Lane index, lane-change validity and the curb-side vision anchor (NAV_PLAN sections 5.4, 5.5 and 5.12).

Every function reads a modelV2 capnp reader or any object with the same fields: laneLines, laneLineProbs, roadEdges,
roadEdgeStds and position, each XYZTData exposing x and y sequences. The frame is modelV2's: x forward, y positive to
the right (ldw.py: the left lane line has y < 0). laneLines and laneLineProbs run far left, left, right, far right;
roadEdges and roadEdgeStds run left, right (fill_model_msg.py, relc.py). The model sees only one lane line beyond the ego
lane on each side, and a line followed by a road edge may be a lane, a shoulder or a parking lane. The lane index is
therefore a range, lane_bounds: the low end counts only lanes the model proves, the high end every strip that could be
a lane. Each rule reads the end that keeps it safe. Sides are the strings 'left' and 'right', which also compare equal
to the capnp Side enums (and hash like them).

What establishes a lane (EX-2). A lane line is a position and a probability: no colour, no dash pattern. Away from the curb
a white line with a same-direction lane beyond and a centre line with oncoming lanes beyond read the same, and on an
undivided road the far road edge lies past the oncoming lanes, so a 1+1 road and a two-lane one-way road give the same
frame. Toward the curb two lines a lane apart with the curb edge beyond do establish a lane: nothing oncoming lies there.
Away from the curb only the route establishes a lane, and the route describes the junction, not the road 300 m before it.
A lane the junction carries straight on (indications straight, through or none) is taken to run back along the approach. A
turn-only lane at either end of the junction's list (a left-turn pocket, a right-turn bay, an exit-only lane) may open only
30-75 m before the vertex, so it establishes nothing upstream; a lane count with no per-lane list cannot say which lanes
are which and establishes nothing either. The car never asks for, or allows, a change into a lane it cannot establish.
"""
from collections.abc import Mapping
from dataclasses import dataclass
from itertools import pairwise

import numpy as np

LEFT = 'left'
RIGHT = 'right'
SIDES = (LEFT, RIGHT)

TURN = 'turn'
KEEP = 'keep'

MIN_LANE_WIDTH = 2.8  # m: two lane lines this far apart prove a lane (section 5.4)

# lane_ok verdicts
VIA_ROUTE = 'route'           # away from the curb: the route's lane count leaves room
VIA_MODEL = 'model'           # toward the curb: two lane lines at least MIN_LANE_WIDTH apart, with the road edge beyond
NO_EDGE = 'noEdge'            # the curb-side road edge is not seen, so the lane index is unknown
NO_LANE = 'noLane'            # toward the curb: the model does not show two lane lines bounding a lane there
NO_LANE_DATA = 'noLaneData'   # away from the curb: the route has no lane count
UNLISTED = 'unlisted'         # away from the curb: a lane count with no per-lane list, which establishes no lane
LANE_COUNT = 'laneCount'      # away from the curb: the lanes the route establishes are below the high end of lane_bounds + 2

LANE_NOT_REACHED = 'laneNotReached'

# a lane whose indications include one of these goes straight on through the junction ('none': an unmarked lane)
THROUGH = ('straight', 'through', 'none')

# EX-10: a keep's lane requests start this far before the gore per lane to cross
KEEP_REQUEST_M = 800.
KEEP_REQUEST_S = 30.

_EDGE = {LEFT: 0, RIGHT: 1}       # roadEdges index
_NEAR_LINE = {LEFT: 1, RIGHT: 2}  # laneLines index of the ego lane's line on that side
_FAR_LINE = {LEFT: 0, RIGHT: 3}   # laneLines index of the next line out on that side
_OUTWARD = {LEFT: -1., RIGHT: 1.}  # sign that turns y into distance outward on that side


@dataclass(frozen=True)
class LaneThresholds:
  """Provisional model thresholds for the lane rules."""
  line_prob_min: float = 0.5   # a lane line counts as seen (ldw.py uses 0.5)
  edge_std_max: float = 0.65   # a road edge counts as seen (relc.py: 1 - std > 0.35)
  edge_beyond_m: float = 0.5   # how far past the second lane line the road edge must lie
  narrow_lane_m: float = 2.7   # narrowest travel lane expected (9 ft); the high end of lane_bounds counts in these
  short_read_m: float = 0.3    # how much narrower than narrow_lane_m a strip may read and still count as a lane


@dataclass(frozen=True)
class AnchorThresholds:
  """Curb-pulse anchor thresholds. These defaults are provisional; the caller passes the model profile's values,
  which WP0 measures on the demo route's junctions."""
  open_dy_m: float = 1.5   # outward step of the turn-side edge or line, relative to the plan, that marks an opening
  max_x_m: float = 30.     # how far ahead to look
  edge_std_max: float = 0.65
  line_prob_min: float = 0.5

  def __post_init__(self):
    if self.open_dy_m <= 0. or self.max_x_m <= 0.:
      raise ValueError(f"anchor thresholds must be positive: {self}")


@dataclass(frozen=True)
class RouteLanes:
  """Route lane data for one maneuver.

  valid: per lane, in route-document order, which is left to right (Valhalla and OSRM intersection `lanes`).
  lane_count: lanes in the direction of travel (Valhalla `lanes` length, OSM `lanes` on a oneway or `lanes:forward`);
  0 means unknown, and then the length of `valid` is used.
  indications: per lane, in the same order, the lane's arrows (`ind`); an empty tuple is unknown. Missing or of another
  length, every lane's is unknown.
  """
  valid: tuple[bool, ...] = ()
  lane_count: int = 0
  indications: tuple[tuple[str, ...], ...] = ()

  @classmethod
  def from_step(cls, step: Mapping) -> 'RouteLanes':
    """From a v1 route step. `oneway` and `divided` are ignored on purpose: neither proves a second lane."""
    lanes = step.get('lanes') or ()
    return cls(tuple(bool(lane['valid']) for lane in lanes), int(step.get('lane_count') or 0),
               tuple(tuple(lane.get('ind') or ()) for lane in lanes))

  @property
  def count(self) -> int:
    return self.lane_count or len(self.valid)

  def valid_from(self, curb: str) -> tuple[bool, ...]:
    """Validity indexed like lane_bounds: 0 is the lane at the curb."""
    return self.valid[::-1] if curb == RIGHT else self.valid

  def pockets(self, curb: str) -> tuple[int, int]:
    """(at the curb, at the far end): how many lanes at each end of the junction's list may open only near the junction,
    in lane_bounds order. Each is the run of turn-only lanes (or lanes whose arrows are unknown) from that end; at least one
    lane is left between them, the far run counted first."""
    known = len(self.indications) == len(self.valid)
    added = [not any(i in THROUGH for i in ind) for ind in (self.indications if known else ((),) * len(self.valid))]
    added = added[::-1] if curb == RIGHT else added
    n = len(added)
    far = 0
    while far < n - 1 and added[n - 1 - far]:
      far += 1
    near = 0
    while near < n - 1 - far and added[near]:
      near += 1
    return near, far

  def established(self, curb: str) -> int:
    """Lanes the route establishes along the approach (EX-2): the junction's lanes less the possible pockets at both ends,
    and no more than lane_count. 0 without a per-lane list."""
    if not self.valid:
      return 0
    near, far = self.pockets(curb)
    lanes = len(self.valid) - near - far
    return min(lanes, self.lane_count) if self.lane_count else lanes


@dataclass(frozen=True)
class Allowed:
  via: str

  def __bool__(self) -> bool:
    return True


@dataclass(frozen=True)
class Blocked:
  reason: str

  def __bool__(self) -> bool:
    return False


def curb_side(is_rhd: bool) -> str:
  """The curb side from the traffic convention modeld uses: right-hand drive cars drive on the left."""
  return LEFT if is_rhd else RIGHT


def other_side(side: str) -> str:
  _check_side(side)
  return RIGHT if side == LEFT else LEFT


def _check_side(side: str) -> None:
  if side not in SIDES:
    raise ValueError(f"side must be 'left' or 'right', got {side!r}")


def _complete(model_v2) -> bool:
  return (len(model_v2.laneLines) == 4 and len(model_v2.laneLineProbs) == 4 and
          len(model_v2.roadEdges) == 2 and len(model_v2.roadEdgeStds) == 2)


def _line_y(model_v2, index: int, prob_min: float) -> float | None:
  line = model_v2.laneLines[index]
  if model_v2.laneLineProbs[index] < prob_min or not len(line.y):
    return None
  return float(line.y[0])


def _edge_y(model_v2, index: int, std_max: float) -> float | None:
  edge = model_v2.roadEdges[index]
  if model_v2.roadEdgeStds[index] > std_max or not len(edge.y):
    return None
  return float(edge.y[0])


def _possible_lanes(width: float, thresholds: LaneThresholds) -> int:
  return int((width + thresholds.short_read_m) / thresholds.narrow_lane_m) if width > 0. else 0


def lane_bounds(model_v2, curb: str = RIGHT, thresholds: LaneThresholds = LaneThresholds()) -> tuple[int, int] | None:
  """The range of lane indices the car may be in, counted from the curb-side road edge (0 is the curb lane). None
  when that edge is not seen.

  Low end: 1 when the ego lane's curb-side line and the next line out are both seen, at least MIN_LANE_WIDTH apart,
  with the edge at least edge_beyond_m past the second; otherwise 0. Nothing else proves a lane: a line followed by
  an edge may be a shoulder or a parking lane.
  High end: every strip between seen lines and the edge counts as many narrow_lane_m lanes as it could hold, reading
  short_read_m generously, so parking lanes and wide shoulders count. It never undercounts: a low index could send
  an away-from-curb change into oncoming traffic.
  """
  _check_side(curb)
  if not _complete(model_v2):
    return None
  edge = _edge_y(model_v2, _EDGE[curb], thresholds.edge_std_max)
  if edge is None:
    return None
  outward = _OUTWARD[curb]
  near = _line_y(model_v2, _NEAR_LINE[curb], thresholds.line_prob_min)
  far = _line_y(model_v2, _FAR_LINE[curb], thresholds.line_prob_min)
  edge_out = outward * edge
  inner = MIN_LANE_WIDTH / 2 if near is None else outward * near
  far_out = outward * far if far is not None and inner < outward * far < edge_out else None
  splits = [inner, edge_out] if far_out is None else [inner, far_out, edge_out]
  high = sum(_possible_lanes(b - a, thresholds) for a, b in pairwise(splits))
  low = int(near is not None and far_out is not None and far_out - inner >= MIN_LANE_WIDTH and
            edge_out - far_out >= thresholds.edge_beyond_m)
  return low, max(low, high)


def lane_index(model_v2, curb: str = RIGHT, thresholds: LaneThresholds = LaneThresholds()) -> int | None:
  """The lane index counted from the curb-side road edge when lane_bounds pins it to one value, else None."""
  bounds = lane_bounds(model_v2, curb, thresholds)
  return bounds[0] if bounds is not None and bounds[0] == bounds[1] else None


def lane_ok(model_v2, side: str, route_lanes: RouteLanes, curb: str = RIGHT,
            thresholds: LaneThresholds = LaneThresholds()) -> Allowed | Blocked:
  """Whether a lane change toward `side` leads into a lane, at this instant (section 5.4).

  Toward the curb: the model shows two lane lines at least MIN_LANE_WIDTH apart with the road edge beyond the second
  (the low end of lane_bounds is 1 or more). A line followed by an edge is never enough, with or without route lane
  data: the index the route data would be read against comes from the model, and that strip may be a shoulder or a
  parking lane. Away from the curb: the lanes the route establishes (RouteLanes.established: the junction's lanes less
  the turn-only runs at its ends) are at least the high end of lane_bounds + 2. A lane count with no per-lane list
  establishes none (UNLISTED). `oneway` and `divided` never stand in for a lane count.
  """
  _check_side(side)
  bounds = lane_bounds(model_v2, curb, thresholds)
  if side == curb:
    if bounds is None:
      return Blocked(NO_EDGE)
    return Allowed(VIA_MODEL) if bounds[0] >= 1 else Blocked(NO_LANE)
  if not route_lanes.count:
    return Blocked(NO_LANE_DATA)
  if bounds is None:
    return Blocked(NO_EDGE)
  if not route_lanes.valid:
    return Blocked(UNLISTED)
  if route_lanes.established(curb) < bounds[1] + 2:
    return Blocked(LANE_COUNT)
  return Allowed(VIA_ROUTE)


def _candidates(bounds: tuple[int, int], route_lanes: RouteLanes, curb: str) -> range:
  """The route lanes (lane_bounds order) the car may be in. The model counts a turn-only lane at the curb end only once it
  has opened, so before then lane i from the curb is the route's lane i + that run: the range reaches up by it."""
  near, _ = route_lanes.pockets(curb)
  return range(bounds[0], min(bounds[1] + near, len(route_lanes.valid) - 1) + 1)


def lane_candidates(model_v2, route_lanes: RouteLanes, curb: str = RIGHT,
                    thresholds: LaneThresholds = LaneThresholds()) -> range | None:
  """The route lanes the car may be in, counted from the curb; None when the curb edge is not seen."""
  bounds = lane_bounds(model_v2, curb, thresholds)
  return None if bounds is None else _candidates(bounds, route_lanes, curb)


def _invalid_lanes(model_v2, route_lanes: RouteLanes, curb: str, thresholds: LaneThresholds) -> range | None:
  """Every lane index the car may be in, when route lane data proves each of them invalid for the maneuver; else None.

  The high end of lane_bounds is capped at the route's last lane. None when the route has no lane validity, no lane is
  valid, the curb edge is not seen, the model proves more lanes toward the curb than the route lists, or any lane the
  car may be in is valid: in those cases nothing proves the current lane wrong.
  """
  valid = route_lanes.valid_from(curb)
  candidates = lane_candidates(model_v2, route_lanes, curb, thresholds)
  if candidates is None or not any(valid):
    return None
  if not len(candidates) or any(valid[i] for i in candidates):
    return None
  return candidates


def _nearest_valid(valid: tuple[bool, ...], index: int) -> int:
  return min((i for i, ok in enumerate(valid) if ok), key=lambda i: abs(i - index))


def lane_need(model_v2, route_lanes: RouteLanes, curb: str = RIGHT,
              thresholds: LaneThresholds = LaneThresholds()) -> str | None:
  """The side of the nearest valid lane when route lane data proves the current lane invalid for the maneuver. None
  when nothing proves it (see _invalid_lanes), or when the lanes the car may be in have their nearest valid lanes on
  different sides. The side says where the car should be, not that a lane there is established: lane_ok says that."""
  candidates = _invalid_lanes(model_v2, route_lanes, curb, thresholds)
  if candidates is None:
    return None
  valid = route_lanes.valid_from(curb)
  sides = {curb if _nearest_valid(valid, index) < index else other_side(curb) for index in candidates}
  return sides.pop() if len(sides) == 1 else None


def waits_for_pocket(model_v2, route_lanes: RouteLanes, curb: str = RIGHT,
                     thresholds: LaneThresholds = LaneThresholds()) -> bool:
  """The current lane is proven invalid and, for every lane the car may be in, the nearest valid lane lies in the far-end
  run of turn-only lanes (EX-9): a pocket that only the driver can take, once it opens."""
  candidates = _invalid_lanes(model_v2, route_lanes, curb, thresholds)
  if candidates is None:
    return False
  valid = route_lanes.valid_from(curb)
  _, far = route_lanes.pockets(curb)
  return far > 0 and all(_nearest_valid(valid, index) >= len(valid) - far for index in candidates)


def lanes_to_cross(model_v2, side: str, route_lanes: RouteLanes, curb: str = RIGHT,
                   thresholds: LaneThresholds = LaneThresholds()) -> int:
  """At most how many lanes lie between the car and the `side` edge, for the keep request start (EX-10); at least 1.
  Toward the curb the high end of lane_bounds, away from it the route's lane count less the low end."""
  _check_side(side)
  bounds = lane_bounds(model_v2, curb, thresholds)
  if bounds is None:
    lanes = route_lanes.count - 1
  elif side == curb:
    lanes = bounds[1]
  else:
    lanes = route_lanes.count - 1 - bounds[0]
  return max(1, lanes)


def lane_request_start(v_ego: float, kind: str = TURN, lanes: int = 1) -> float:
  """Distance before the maneuver at which a nav lane request may start (section 5.4): max(400 m, 15 s x v) for a turn, and
  `lanes` x max(800 m, 30 s x v) for a keep, `lanes` the lanes to cross (EX-10)."""
  if kind == KEEP:
    return max(1, lanes) * max(KEEP_REQUEST_M, KEEP_REQUEST_S * v_ego)
  return max(400., 15. * v_ego)


def lane_deadline(kind: str, v_ego: float, prompt_distance: float = 0.) -> float:
  """Distance before the maneuver by which a needed lane must be reached (section 5.4).

  A turn's deadline is never later than its turn prompt, so a lane request always ends before the turn-side blinker
  starts meaning "turn". A keep's deadline is measured to the gore.
  """
  if kind == KEEP:
    return max(300., 12. * v_ego)
  if kind == TURN:
    return max(60., prompt_distance)
  raise ValueError(f"lane deadline is defined for 'turn' and 'keep', got {kind!r}")


def lane_skip(model_v2, route_lanes: RouteLanes, distance: float, deadline: float, curb: str = RIGHT,
              thresholds: LaneThresholds = LaneThresholds()) -> str | None:
  """laneNotReached once the car is within `deadline` of the maneuver and route lane data still proves every lane it
  may be in invalid. Without that proof (no lane data, the curb edge unseen, or a lane range that includes a valid
  lane) the deadline never skips: the turn is taken from the current lane."""
  if distance > deadline or _invalid_lanes(model_v2, route_lanes, curb, thresholds) is None:
    return None
  return LANE_NOT_REACHED


def _plan_y(model_v2, x: np.ndarray) -> np.ndarray:
  """The plan's lateral position at each x, so a curving road does not read as an opening. Zero when the plan has
  no forward extent, as at a standstill."""
  plan_x = np.asarray(model_v2.position.x, dtype=float)
  plan_y = np.asarray(model_v2.position.y, dtype=float)
  if len(plan_x) < 2 or len(plan_x) != len(plan_y) or np.any(np.diff(plan_x) <= 0.):
    return np.zeros_like(x)
  return np.interp(x, plan_x, plan_y)


def _opening(model_v2, xyzt, outward: float, thresholds: AnchorThresholds) -> float | None:
  x = np.asarray(xyzt.x, dtype=float)
  y = np.asarray(xyzt.y, dtype=float)
  if len(x) < 2 or len(x) != len(y):
    return None
  away = outward * (y - _plan_y(model_v2, x))
  rise = away - away[0]
  hits = np.flatnonzero((x > x[0]) & (x <= thresholds.max_x_m) & (rise >= thresholds.open_dy_m))
  if not len(hits):
    return None
  i = hits[0]
  frac = (thresholds.open_dy_m - rise[i - 1]) / (rise[i] - rise[i - 1])
  return float(x[i - 1] + frac * (x[i] - x[i - 1]))


def anchor(model_v2, side: str, thresholds: AnchorThresholds) -> float | None:
  """Distance ahead (m along x) where the turn-side road edge, or the ego lane's line on that side, opens away from
  the car: the first point within max_x_m whose outward offset from the plan exceeds its near-field value by
  open_dy_m. None for a continuous edge, or when neither the edge nor the line is seen.

  The caller applies the curb-pulse rules on top: the 8 m trigger distance and agreement with GPS (section 5.5).
  """
  _check_side(side)
  if not _complete(model_v2):
    return None
  outward = _OUTWARD[side]
  found = []
  if model_v2.roadEdgeStds[_EDGE[side]] <= thresholds.edge_std_max:
    found.append(_opening(model_v2, model_v2.roadEdges[_EDGE[side]], outward, thresholds))
  if model_v2.laneLineProbs[_NEAR_LINE[side]] >= thresholds.line_prob_min:
    found.append(_opening(model_v2, model_v2.laneLines[_NEAR_LINE[side]], outward, thresholds))
  openings = [x for x in found if x is not None]
  return min(openings) if openings else None
