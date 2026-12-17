import unittest
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.turnpilot.nav.lanes import (KEEP, LANE_COUNT, LANE_NOT_REACHED, LEFT, NO_EDGE, NO_LANE, NO_LANE_DATA, RIGHT, TURN, UNLISTED,
                                           VIA_MODEL, VIA_ROUTE, Allowed, AnchorThresholds, Blocked, RouteLanes, anchor, curb_side,
                                           lane_bounds, lane_deadline, lane_index, lane_need, lane_ok, lane_request_start, lane_skip,
                                           lanes_to_cross, waits_for_pocket)

X = np.array(ModelConstants.X_IDXS)
W = 3.6       # lane width of every synthetic road
SEEN, UNSEEN = 0.9, 0.1          # laneLineProbs
SHARP, BLURRED = 0.2, 0.9        # roadEdgeStds
NO_DATA = RouteLanes()


def xyzt(y):
  """XYZTData on modelV2's X_IDXS grid. y is an offset in metres (positive right) or a function of x."""
  ys = y(X) if callable(y) else np.full_like(X, y)
  return SimpleNamespace(x=X.tolist(), y=ys.tolist(), z=[0.] * len(X), t=[0.] * len(X))


def frame(lines, probs, edges, edge_stds=(SHARP, SHARP), plan=0.):
  """A duck-typed modelV2: lines are (far left, left, right, far right), edges are (left, right)."""
  return SimpleNamespace(laneLines=[xyzt(y) for y in lines], laneLineProbs=list(probs),
                         roadEdges=[xyzt(y) for y in edges], roadEdgeStds=list(edge_stds), position=xyzt(plan))


def one_way(lanes, ego, shoulder=0.8):
  """A one-way road with `lanes` lanes, the car centred in lane `ego` counted from the right (0 is the curb lane),
  fog lines at both edges of the pavement and `shoulder` metres to each road edge."""
  right_fog = W / 2 + ego * W
  left_fog = right_fog - lanes * W
  lines = (-1.5 * W, -W / 2, W / 2, 1.5 * W)
  probs = tuple(SEEN if left_fog - 0.1 <= y <= right_fog + 0.1 else UNSEEN for y in lines)
  return frame(lines, probs, (left_fog - shoulder, right_fog + shoulder))


def two_way(lanes_each_way, ego, shoulder=0.8):
  """A two-way road with `lanes_each_way` lanes in each direction, the car in lane `ego` counted from the right. The
  left road edge lies beyond the oncoming lanes."""
  right_fog = W / 2 + ego * W
  left_fog = right_fog - 2 * lanes_each_way * W
  return frame((-1.5 * W, -W / 2, W / 2, 1.5 * W), (SEEN, SEEN, SEEN, SEEN if ego else UNSEEN),
               (left_fog - shoulder, right_fog + shoulder))


def curb_lane(right_lines, right_probs, right_edge):
  """The car in a lane whose left line is seen; the right side is drawn by the test."""
  return frame((-1.5 * W, -W / 2, *right_lines), (UNSEEN, SEEN, *right_probs), (-W / 2 - 0.8, right_edge))


def opening_at(x0, base=W / 2 + 0.5, slope=2.):
  """A road edge `base` metres out that swings away from the car past x0, as at a cross street."""
  return lambda x: base + slope * np.clip(x - x0, 0., None)


class TestLaneBounds(unittest.TestCase):
  def test_one_way_roads(self):
    # The model proves at most the one lane its far line bounds; lanes beyond it only raise the high end.
    expected = {(1, 0): (0, 0), (2, 0): (0, 0), (2, 1): (1, 1), (3, 0): (0, 0), (3, 1): (1, 1), (3, 2): (1, 2)}
    for (lanes, ego), bounds in expected.items():
      with self.subTest(lanes=lanes, ego=ego):
        model = one_way(lanes, ego)
        self.assertEqual(lane_bounds(model), bounds)
        self.assertEqual(lane_index(model), ego if bounds[0] == bounds[1] else None)

  def test_two_way_roads_count_from_the_right(self):
    self.assertEqual(lane_bounds(two_way(1, 0)), (0, 0))
    self.assertEqual(lane_bounds(two_way(2, 0)), (0, 0))
    self.assertEqual(lane_bounds(two_way(2, 1)), (1, 1))
    self.assertEqual(lane_index(two_way(2, 1)), 1)

  def test_strips_beyond_the_far_line_raise_only_the_high_end(self):
    self.assertEqual(lane_bounds(curb_lane((W / 2, 1.5 * W), (SEEN, SEEN), 2.5 * W + 0.8)), (1, 2))
    self.assertEqual(lane_bounds(curb_lane((W / 2, 1.5 * W), (SEEN, SEEN), 3.5 * W + 0.8)), (1, 4))

  def test_unknown_without_a_sharp_edge(self):
    model = one_way(2, 1)
    model.roadEdgeStds = [SHARP, BLURRED]
    self.assertIsNone(lane_bounds(model))
    self.assertIsNone(lane_index(model))

  def test_shoulder_parking_and_bike_strips_are_never_proven_lanes(self):
    cases = {
      'narrow shoulder': (curb_lane((W / 2, 3 * W), (SEEN, UNSEEN), W / 2 + 0.8), (0, 0)),
      'freeway shoulder': (curb_lane((W / 2, 3 * W), (SEEN, UNSEEN), W / 2 + 3.0), (0, 1)),
      'parking lane': (curb_lane((W / 2, 3 * W), (SEEN, UNSEEN), W / 2 + 2.5), (0, 1)),
      'bike lane plus parking lane': (curb_lane((W / 2, W / 2 + 1.5), (SEEN, SEEN), W / 2 + 4.0), (0, 1)),
    }
    for name, (model, bounds) in cases.items():
      with self.subTest(name):
        self.assertEqual(lane_bounds(model), bounds)

  def test_left_hand_traffic_counts_from_the_left(self):
    model = one_way(3, 0)
    model.laneLines = [xyzt(-y) for y in (1.5 * W, W / 2, -W / 2, -1.5 * W)]
    model.laneLineProbs = model.laneLineProbs[::-1]
    model.roadEdges = model.roadEdges[::-1]
    for edge in model.roadEdges:
      edge.y = [-y for y in edge.y]
    self.assertEqual(lane_bounds(model, curb=LEFT), (0, 0))
    self.assertEqual(lane_bounds(model, curb=RIGHT), (1, 2))


class TestAwayFromCurb(unittest.TestCase):
  def test_no_away_from_curb_without_lane_data(self):
    # Clear lanes to the left on a wide road, but no route lane data: never.
    for name, model in (('3-lane one-way', one_way(3, 0)), ('2+2 two-way', two_way(2, 0)), ('1+1 two-way', two_way(1, 0))):
      with self.subTest(name):
        self.assertEqual(lane_ok(model, LEFT, NO_DATA), Blocked(NO_LANE_DATA))
        self.assertEqual(lane_ok(model, LEFT, RouteLanes.from_step({'oneway': True, 'divided': True})), Blocked(NO_LANE_DATA))

  def test_one_lane_one_way_blocked_even_when_oneway(self):
    step = {'oneway': True, 'divided': False, 'lane_count': 1}
    self.assertEqual(lane_ok(one_way(1, 0), LEFT, RouteLanes.from_step(step)), Blocked(UNLISTED))

  def test_divided_one_plus_one_blocked_even_when_divided(self):
    step = {'oneway': True, 'divided': True, 'lane_count': 1, 'lanes': [{'ind': ['straight', 'left'], 'valid': True}]}
    self.assertEqual(lane_ok(two_way(1, 0), LEFT, RouteLanes.from_step(step)), Blocked(LANE_COUNT))

  def test_allowed_with_through_lanes_at_least_index_plus_two(self):
    two, three = through_lanes(2), through_lanes(3)
    self.assertEqual(lane_ok(one_way(2, 0), LEFT, two), Allowed(VIA_ROUTE))
    self.assertEqual(lane_ok(one_way(3, 1), LEFT, three), Allowed(VIA_ROUTE))
    self.assertEqual(lane_ok(two_way(2, 0), LEFT, two), Allowed(VIA_ROUTE))
    self.assertEqual(lane_ok(one_way(3, 2), LEFT, three), Blocked(LANE_COUNT))
    self.assertEqual(lane_ok(two_way(2, 1), LEFT, two), Blocked(LANE_COUNT))

  def test_narrow_lanes_never_undercount(self):
    # 2+2 road with 9 ft (2.7 m) lanes, car in the left lane: a left change would cross into oncoming traffic.
    narrow = frame((-1.5 * 2.7, -1.35, 1.35, 1.5 * 2.7), (SEEN, SEEN, SEEN, SEEN), (-3.5 * 2.7 - 0.1, 1.5 * 2.7 + 0.1))
    # 10 ft (3.0 m) lanes with the lane to the right read 0.25 m narrow.
    short = frame((-4.5, -1.5, 1.5, 4.25), (SEEN, SEEN, SEEN, SEEN), (-10.5, 4.4))
    for name, model in (('9 ft lanes', narrow), ('10 ft lanes read short', short)):
      with self.subTest(name):
        self.assertEqual(lane_bounds(model), (0, 1))
        self.assertEqual(lane_ok(model, LEFT, through_lanes(2)), Blocked(LANE_COUNT))

  def test_unknown_index_blocks(self):
    model = one_way(3, 0)
    model.roadEdgeStds = [SHARP, BLURRED]
    self.assertEqual(lane_ok(model, LEFT, RouteLanes(lane_count=3)), Blocked(NO_EDGE))


def through_lanes(n: int) -> RouteLanes:
  """n lanes the junction carries straight on, the far one valid."""
  return junction(*((('straight',),) * n), valid=(True,) + (False,) * (n - 1))


def junction(*indications, valid=None, lane_count=None) -> RouteLanes:
  """Route lanes from a v1 step, left to right. valid defaults to the lanes whose indications include 'left'."""
  valid = valid if valid is not None else tuple('left' in ind for ind in indications)
  lanes = [{'ind': list(ind), 'valid': ok} for ind, ok in zip(indications, valid, strict=True)]
  return RouteLanes.from_step({'lanes': lanes, 'lane_count': lane_count or len(lanes)})


# EX-2: a 2+2 arterial whose junction adds a left-turn pocket: [left, straight, straight right]
POCKET = (('left',), ('straight',), ('straight', 'right'))


class TestEstablishedLanes(unittest.TestCase):
  """EX-2. Away from the curb the model cannot tell a same-direction lane from a centre line with oncoming lanes beyond:
  laneLines carry a position and a probability, no colour or dash pattern, and on an undivided road the left edge lies past
  the oncoming lanes. The two frames below are the same. The junction's lane list is the only evidence, and it describes the
  junction: a turn-only lane at the far end of it may be a pocket that opens 30-75 m before the vertex."""

  def test_model_cannot_tell_a_lane_from_oncoming_traffic(self):
    one_way_right_lane, one_plus_one = one_way(2, 0), two_way(1, 0)
    self.assertEqual(vars(one_way_right_lane).keys(), vars(one_plus_one).keys())
    for field in ('laneLineProbs', 'roadEdgeStds'):
      self.assertEqual(getattr(one_way_right_lane, field), getattr(one_plus_one, field))
    for field in ('laneLines', 'roadEdges'):
      for a, b in zip(getattr(one_way_right_lane, field), getattr(one_plus_one, field), strict=True):
        self.assertEqual((a.x, a.y), (b.x, b.y))

  def test_pocket_is_not_a_lane_upstream(self):
    route_lanes = junction(*POCKET)
    # in the left through lane the next lane left is the centre line until the pocket opens
    self.assertEqual(lane_ok(two_way(2, 1), LEFT, route_lanes), Blocked(LANE_COUNT))
    self.assertEqual(lane_need(two_way(2, 1), route_lanes), LEFT)  # the lane is wrong; the executor hands the pocket over
    self.assertTrue(waits_for_pocket(two_way(2, 1), route_lanes))
    # from the curb lane the left through lane is a lane the junction carries straight on: allowed, and the car asks for it
    # first; the pocket is still where the turn is taken from
    self.assertEqual(lane_ok(two_way(2, 0), LEFT, route_lanes), Allowed(VIA_ROUTE))
    self.assertTrue(waits_for_pocket(two_way(2, 0), route_lanes))
    self.assertFalse(waits_for_pocket(two_way(2, 0), junction(('left', 'straight'), ('straight',), ('straight', 'right'))))

  def test_one_lane_road_that_widens_at_the_junction(self):
    # 1+1 road, the junction lists a left pocket beside the through lane: the curb lane frame is one_way(2, 0)'s
    route_lanes = junction(('left',), ('straight', 'right'))
    for model in (two_way(1, 0), one_way(2, 0)):
      self.assertEqual(lane_ok(model, LEFT, route_lanes), Blocked(LANE_COUNT))
      self.assertTrue(waits_for_pocket(model, route_lanes))

  def test_a_count_alone_establishes_no_lane(self):
    for model in (two_way(1, 0), one_way(2, 0), two_way(2, 0)):
      for count in (2, 3):
        with self.subTest(count=count):
          self.assertEqual(lane_ok(model, LEFT, RouteLanes(lane_count=count)), Blocked(UNLISTED))
    # a list without indications cannot tell a through lane from a pocket either
    self.assertEqual(lane_ok(two_way(2, 1), LEFT, RouteLanes((True, False, False), 3)), Blocked(LANE_COUNT))
    self.assertEqual(lane_ok(two_way(2, 0), LEFT, RouteLanes((True, False, False), 3)), Blocked(LANE_COUNT))

  def test_through_lanes_are_lanes(self):
    for indications in ((('none',), ('none',), ('none',)), (('straight',), ('straight',), ('straight', 'right'))):
      route_lanes = junction(*indications, valid=(True, False, False))
      self.assertEqual(lane_ok(one_way(3, 1), LEFT, route_lanes), Allowed(VIA_ROUTE))
      self.assertEqual(lane_ok(one_way(3, 0), LEFT, route_lanes), Allowed(VIA_ROUTE))
    # a shared left-straight lane at the far end is a through lane
    self.assertEqual(lane_ok(two_way(2, 0), LEFT, junction(('left', 'straight'), ('straight', 'right'))), Allowed(VIA_ROUTE))
    # a lane count under the list caps the lanes it establishes
    self.assertEqual(lane_ok(two_way(2, 0), LEFT, junction(('straight',), ('straight',), ('straight',), lane_count=1,
                                                         valid=(True, False, False))), Blocked(LANE_COUNT))

  def test_curb_side_pocket_shifts_the_index(self):
    # [left, left straight, straight, right]: before the right pocket opens the car in the left-straight lane is lane 1
    # from the curb; once it opens, lane 2. Either way it is in a valid lane.
    route_lanes = junction(('left',), ('left', 'straight'), ('straight',), ('right',))
    model = two_way(2, 1)
    self.assertIsNone(lane_need(model, route_lanes))
    self.assertIsNone(lane_skip(model, route_lanes, 0., 60.))
    self.assertEqual(lane_ok(model, LEFT, route_lanes), Blocked(LANE_COUNT))
    # in the curb through lane it is wrong whichever lane the right pocket makes it
    self.assertEqual(lane_need(two_way(2, 0), route_lanes), LEFT)
    self.assertEqual(lane_ok(two_way(2, 0), LEFT, route_lanes), Allowed(VIA_ROUTE))

  def test_in_the_pocket(self):
    # the pocket open beside the two through lanes, the car in it: the curb edge is two lanes and more away
    in_pocket = frame((-1.5 * W, -W / 2, W / 2, 1.5 * W), (SEEN, SEEN, SEEN, SEEN), (-W / 2 - 2 * W - 0.8, 2.5 * W + 0.8))
    route_lanes = junction(*POCKET)
    self.assertEqual(lane_bounds(in_pocket), (1, 2))
    self.assertIsNone(lane_need(in_pocket, route_lanes))
    self.assertIsNone(lane_skip(in_pocket, route_lanes, 0., 60.))
    self.assertFalse(waits_for_pocket(in_pocket, route_lanes))

  def test_t_junction(self):
    # [left, right] at the end of a road: only the curb lane is surely there 300 m out
    route_lanes = junction(('left',), ('right',))
    self.assertEqual(lane_ok(two_way(1, 0), LEFT, route_lanes), Blocked(LANE_COUNT))
    self.assertEqual(lane_need(two_way(1, 0), route_lanes), LEFT)
    self.assertTrue(waits_for_pocket(two_way(1, 0), route_lanes))


class TestKeepStart(unittest.TestCase):
  """EX-10: keep requests start n x max(800 m, 30 s x v) out, n the lanes between the car and the ramp side."""

  def test_scales_with_speed_and_lanes(self):
    self.assertEqual(lane_request_start(20., KEEP), 800.)
    self.assertEqual(lane_request_start(30., KEEP), 900.)
    self.assertEqual(lane_request_start(30., KEEP, 2), 1800.)
    self.assertEqual(lane_request_start(30., KEEP, 0), 900.)
    self.assertEqual(lane_request_start(30.), 450.)  # turns are unchanged

  def test_lanes_to_cross(self):
    self.assertEqual(lanes_to_cross(one_way(2, 1), RIGHT, NO_DATA), 1)
    self.assertEqual(lanes_to_cross(one_way(3, 2), RIGHT, NO_DATA), 2)
    self.assertEqual(lanes_to_cross(one_way(2, 0), RIGHT, NO_DATA), 1)  # at least one
    self.assertEqual(lanes_to_cross(one_way(3, 0), LEFT, RouteLanes(lane_count=3)), 2)
    self.assertEqual(lanes_to_cross(one_way(3, 0), LEFT, NO_DATA), 1)
    blurred = one_way(3, 2)
    blurred.roadEdgeStds = [SHARP, BLURRED]
    self.assertEqual(lanes_to_cross(blurred, RIGHT, RouteLanes(lane_count=4)), 3)


class TestTowardCurb(unittest.TestCase):
  def test_toward_curb_needs_two_lines(self):
    blocked = {
      'freeway shoulder, far line unseen': curb_lane((W / 2, W / 2 + 3.0), (SEEN, UNSEEN), W / 2 + 3.0),
      'freeway shoulder, far line on the edge': curb_lane((W / 2, W / 2 + 3.0), (SEEN, SEEN), W / 2 + 3.1),
      'parking lane': curb_lane((W / 2, 1.5 * W), (SEEN, UNSEEN), W / 2 + 2.5),
      'bike lane plus parking lane': curb_lane((W / 2, W / 2 + 1.5), (SEEN, SEEN), W / 2 + 4.0),
      'line then edge within one lane': curb_lane((W / 2, 1.5 * W), (SEEN, UNSEEN), W / 2 + 3.4),
      'two lines too close': curb_lane((W / 2, W / 2 + 2.5), (SEEN, SEEN), W / 2 + 3.5),
    }
    # Route lane data never opens these: the index it would be read against comes from the same ambiguous strip.
    for route_lanes in (NO_DATA, RouteLanes(lane_count=3)):
      for name, model in blocked.items():
        with self.subTest(name, lane_count=route_lanes.count):
          self.assertEqual(lane_ok(model, RIGHT, route_lanes), Blocked(NO_LANE))
    self.assertEqual(lane_ok(curb_lane((W / 2, W / 2 + 2.9), (SEEN, SEEN), W / 2 + 3.6), RIGHT, NO_DATA), Allowed(VIA_MODEL))
    for lanes, ego in ((2, 1), (3, 1), (3, 2)):
      with self.subTest(lanes=lanes, ego=ego):
        self.assertEqual(lane_ok(one_way(lanes, ego), RIGHT, NO_DATA), Allowed(VIA_MODEL))
    self.assertEqual(lane_ok(two_way(2, 1), RIGHT, NO_DATA), Allowed(VIA_MODEL))

  def test_curb_lane_has_nothing_toward_curb(self):
    for name, model in (('1-lane one-way', one_way(1, 0)), ('3-lane one-way', one_way(3, 0)), ('1+1 two-way', two_way(1, 0)),
                        ('2+2 two-way', two_way(2, 0))):
      with self.subTest(name):
        self.assertEqual(lane_ok(model, RIGHT, RouteLanes(lane_count=3)), Blocked(NO_LANE))

  def test_route_data_does_not_open_a_line_then_edge_strip(self):
    # One line, then the curb a lane-width out: a curb lane with no fog line, or a wide shoulder or parking lane.
    model = curb_lane((W / 2, 1.5 * W), (SEEN, UNSEEN), 1.5 * W)
    for route_lanes in (NO_DATA, RouteLanes(lane_count=2), RouteLanes(valid=(False, True))):
      with self.subTest(route_lanes=route_lanes):
        self.assertEqual(lane_ok(model, RIGHT, route_lanes), Blocked(NO_LANE))

  def test_unseen_curb_edge_blocks(self):
    model = one_way(2, 1)
    model.roadEdgeStds = [SHARP, BLURRED]
    self.assertEqual(lane_ok(model, RIGHT, RouteLanes(lane_count=2)), Blocked(NO_EDGE))

  def test_left_hand_traffic_curb_is_left(self):
    model = two_way(2, 1)
    model.laneLines = [xyzt(-y) for y in (1.5 * W, W / 2, -W / 2, -1.5 * W)]
    model.laneLineProbs = model.laneLineProbs[::-1]
    model.roadEdges = [xyzt(-W / 2 - W - 0.8), xyzt(4 * W)]
    self.assertEqual(lane_ok(model, LEFT, NO_DATA, curb=LEFT), Allowed(VIA_MODEL))
    self.assertEqual(lane_ok(model, RIGHT, NO_DATA, curb=LEFT), Blocked(NO_LANE_DATA))
    self.assertEqual(curb_side(True), LEFT)
    self.assertEqual(curb_side(False), RIGHT)


class TestLaneDeadline(unittest.TestCase):
  # Valhalla lists lanes left to right; at this right turn only the curb lane is valid.
  RIGHT_TURN = RouteLanes.from_step({'lane_count': 3, 'lanes': [{'ind': ['left', 'straight'], 'valid': False},
                                                                {'ind': ['straight'], 'valid': False},
                                                                {'ind': ['right'], 'valid': True}]})

  def test_expired_deadline_with_lane_data_skips(self):
    model = one_way(3, 1)
    deadline = lane_deadline(TURN, 10., prompt_distance=55.)
    self.assertEqual(lane_need(model, self.RIGHT_TURN), RIGHT)
    self.assertIsNone(lane_skip(model, self.RIGHT_TURN, deadline + 1., deadline))
    self.assertEqual(lane_skip(model, self.RIGHT_TURN, deadline, deadline), LANE_NOT_REACHED)
    self.assertEqual(lane_skip(model, self.RIGHT_TURN, 0., deadline), LANE_NOT_REACHED)

  def test_no_lane_data_never_skips(self):
    model = one_way(3, 2)
    for route_lanes in (NO_DATA, RouteLanes(lane_count=3)):
      with self.subTest(route_lanes=route_lanes):
        self.assertIsNone(lane_need(model, route_lanes))
        self.assertIsNone(lane_skip(model, route_lanes, 0., 60.))

  def test_unproven_lane_never_skips(self):
    self.assertIsNone(lane_skip(one_way(3, 0), self.RIGHT_TURN, 0., 60.))
    blurred = one_way(3, 2)
    blurred.roadEdgeStds = [SHARP, BLURRED]
    self.assertIsNone(lane_skip(blurred, self.RIGHT_TURN, 0., 60.))
    # The model proves a lane toward the curb that the route does not list.
    self.assertIsNone(lane_skip(one_way(2, 1), RouteLanes(valid=(True,)), 0., 60.))
    # The car is in lane 1 or 2 and lane 2 is valid.
    self.assertIsNone(lane_skip(one_way(4, 2), RouteLanes(valid=(False, True, False, True)), 0., 60.))

  def test_curb_lane_beside_a_wide_shoulder_is_not_asked_to_move(self):
    # Curb lane of a 3-lane road with a 3 m shoulder, at a right turn the car is already placed for.
    model = one_way(3, 0, shoulder=3.0)
    self.assertEqual(lane_bounds(model), (0, 1))
    self.assertIsNone(lane_need(model, self.RIGHT_TURN))
    self.assertIsNone(lane_skip(model, self.RIGHT_TURN, 0., 60.))

  def test_need_points_at_the_nearest_valid_lane(self):
    self.assertEqual(lane_need(one_way(4, 1), RouteLanes(valid=(True, True, False, False))), LEFT)
    self.assertEqual(lane_need(one_way(4, 1), RouteLanes(valid=(False, False, False, True))), RIGHT)

  def test_proven_invalid_with_no_single_direction(self):
    # Lane 1 or 2 of 4, only the outer lanes valid: the lane is wrong, but which way to go depends on which it is.
    model, route_lanes = one_way(4, 2), RouteLanes(valid=(True, False, False, True))
    self.assertEqual(lane_bounds(model), (1, 2))
    self.assertIsNone(lane_need(model, route_lanes))
    self.assertEqual(lane_skip(model, route_lanes, 0., 60.), LANE_NOT_REACHED)

  def test_deadline_distances(self):
    self.assertEqual(lane_deadline(TURN, 10., prompt_distance=40.), 60.)
    self.assertEqual(lane_deadline(TURN, 15., prompt_distance=65.5), 65.5)
    self.assertEqual(lane_deadline(KEEP, 20.), 300.)
    self.assertEqual(lane_deadline(KEEP, 30.), 360.)
    self.assertEqual(lane_request_start(20.), 400.)
    self.assertEqual(lane_request_start(30.), 450.)
    with self.assertRaises(ValueError):
      lane_deadline('manual', 10.)


class TestAnchor(unittest.TestCase):
  T = AnchorThresholds()

  def road(self, right_edge, right_line=W / 2, plan=0., edge_std=SHARP, line_prob=SEEN):
    return frame((-1.5 * W, -W / 2, right_line, 1.5 * W), (UNSEEN, SEEN, line_prob, UNSEEN),
                 (-W / 2 - 0.8, right_edge), edge_stds=(SHARP, edge_std), plan=plan)

  def test_reports_an_edge_opening(self):
    for x0 in (4., 8., 15.):
      with self.subTest(x0=x0):
        d = anchor(self.road(opening_at(x0)), RIGHT, self.T)
        self.assertIsNotNone(d)
        self.assertGreater(d, x0)
        self.assertLess(d, x0 + 3.)

  def test_ignores_a_continuous_edge(self):
    self.assertIsNone(anchor(self.road(W / 2 + 0.5), RIGHT, self.T))
    # A right-hand curve of 60 m radius: the edge bends away, but so does the plan.
    def curve(x):
      return x ** 2 / 120.
    self.assertIsNone(anchor(self.road(lambda x: W / 2 + 0.5 + curve(x), lambda x: W / 2 + curve(x), plan=curve), RIGHT, self.T))
    # The edge stepping in toward the car (a bulb-out) is not an opening.
    self.assertIsNone(anchor(self.road(opening_at(8., slope=-0.5)), RIGHT, self.T))

  def test_looks_only_within_range_and_on_its_side(self):
    self.assertIsNone(anchor(self.road(opening_at(40.)), RIGHT, self.T))
    self.assertIsNotNone(anchor(self.road(opening_at(40.)), RIGHT, AnchorThresholds(max_x_m=60.)))
    self.assertIsNone(anchor(self.road(opening_at(8.)), LEFT, self.T))

  def test_lane_line_ending(self):
    # The edge is blurred; the ego lane's right line swings out at the corner.
    model = self.road(W / 2 + 0.5, right_line=opening_at(10., base=W / 2), edge_std=BLURRED)
    d = anchor(model, RIGHT, self.T)
    self.assertIsNotNone(d)
    self.assertGreater(d, 10.)
    self.assertIsNone(anchor(self.road(opening_at(10.), edge_std=BLURRED, line_prob=UNSEEN), RIGHT, self.T))

  def test_nearest_source_wins(self):
    model = self.road(opening_at(15.), right_line=opening_at(6., base=W / 2))
    self.assertLess(anchor(model, RIGHT, self.T), 9.)

  def test_left_side(self):
    model = frame((-1.5 * W, -W / 2, W / 2, 1.5 * W), (UNSEEN, SEEN, SEEN, UNSEEN),
                  (lambda x: -opening_at(8.)(x), W / 2 + 0.5))
    d = anchor(model, LEFT, self.T)
    self.assertIsNotNone(d)
    self.assertGreater(d, 8.)
    self.assertIsNone(anchor(model, RIGHT, self.T))

  def test_thresholds_must_be_positive(self):
    with self.assertRaises(ValueError):
      AnchorThresholds(open_dy_m=0.)


class TestCapnpReader(unittest.TestCase):
  @staticmethod
  def fill(builder, y):
    builder.x = X.tolist()
    builder.y = (y(X) if callable(y) else np.full_like(X, y)).tolist()
    builder.z = [0.] * len(X)
    builder.t = [0.] * len(X)

  def test_reads_a_model_v2_message(self):
    msg = log.ModelDataV2.new_message()
    msg.init('laneLines', 4)
    for line, y in zip(msg.laneLines, (-1.5 * W, -W / 2, W / 2, 1.5 * W), strict=True):
      self.fill(line, y)
    msg.laneLineProbs = [SEEN, SEEN, SEEN, SEEN]
    msg.init('roadEdges', 2)
    self.fill(msg.roadEdges[0], -W / 2 - 0.8)
    self.fill(msg.roadEdges[1], opening_at(8., base=1.5 * W + 0.8))
    msg.roadEdgeStds = [SHARP, SHARP]
    self.fill(msg.position, 0.)
    model = msg.as_reader()
    self.assertEqual(lane_index(model), 1)
    self.assertEqual(lane_ok(model, RIGHT, NO_DATA), Allowed(VIA_MODEL))
    self.assertEqual(lane_ok(model, LEFT, through_lanes(2)), Blocked(LANE_COUNT))
    self.assertEqual(lane_ok(model, LEFT, RouteLanes(lane_count=2)), Blocked(UNLISTED))
    self.assertGreater(anchor(model, RIGHT, AnchorThresholds()), 8.)

  def test_empty_message_is_unknown(self):
    model = log.ModelDataV2.new_message().as_reader()
    self.assertIsNone(lane_index(model))
    self.assertEqual(lane_ok(model, RIGHT, RouteLanes(lane_count=2)), Blocked(NO_EDGE))
    self.assertEqual(lane_ok(model, LEFT, RouteLanes(lane_count=2)), Blocked(NO_EDGE))
    self.assertIsNone(lane_need(model, RouteLanes(valid=(True, False))))
    self.assertIsNone(anchor(model, RIGHT, AnchorThresholds()))

  def test_rejects_unknown_side(self):
    with self.assertRaises(ValueError):
      lane_ok(log.ModelDataV2.new_message().as_reader(), 'none', NO_DATA)


if __name__ == '__main__':
  unittest.main()
