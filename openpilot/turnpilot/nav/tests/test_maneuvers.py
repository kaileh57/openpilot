"""WP2: maneuvers from parsed routes. Kinds, sides, angles, lanes, openings and corner speed (sections 3.2, 5.8, 5.12)."""
import json
import unittest

from openpilot.turnpilot.nav.adapters import GOOGLE_ACTIONS, OSRM_ACTIONS, encode_polyline, mapbox_pair
from openpilot.turnpilot.nav.maneuvers import (PRIUS, CornerLimits, corner_radius, corner_speed, derive, heading_change, lateral_speed,
                                               rate_speed, wheel_angle)
from openpilot.turnpilot.nav.route_doc import RouteDoc, parse
from openpilot.turnpilot.nav.tests.test_route_doc import APP_V0, DEMO_OSM, PLANO, app_doc, gz


def maneuvers(doc) -> list:
  route = parse(doc)
  assert isinstance(route, RouteDoc), route
  return derive(route)


def junction(heading_out: float, maneuver: str | None = None, turn: str = 'Right', manual: bool | None = None) -> list:
  """The maneuvers of a 300 m approach north, then 200 m at heading_out, with the provider's label on the second step."""
  extra = {} if maneuver is None else {'maneuver': maneuver}
  if manual is not None:
    extra['manual'] = manual
  return maneuvers(app_doc([(0, 300), (heading_out, 200)], turns=['Ahead', turn], extra=[{}, extra]))


class TestCornerSpeed(unittest.TestCase):
  def test_plan_table(self):
    # Section 5.8: 90 deg curb-side right (R 8 m) and far-side left (R 12 m) on the 2016 Prius. The table gives two decimals
    # (its 3.79 is 3.798 cut short), so speeds match within 0.01 m/s.
    for radius, wheel, v_lat, v_rate in ((8., 293.5, 3.10, 1.84), (12., 199.6, 3.79, 2.71)):
      with self.subTest(radius=radius):
        self.assertAlmostEqual(wheel_angle(radius), wheel, delta=0.05)
        self.assertAlmostEqual(lateral_speed(radius), v_lat, delta=0.01)
        self.assertAlmostEqual(rate_speed(radius), v_rate, delta=0.01)
        self.assertAlmostEqual(corner_speed(radius), v_rate, delta=0.01)
    self.assertAlmostEqual(PRIUS.lateral_fraction * PRIUS.max_lateral_accel, 1.2, delta=0.002)

  def test_lateral_limit_binds_on_wide_corners(self):
    self.assertEqual(corner_speed(200.), lateral_speed(200.))
    self.assertGreater(corner_speed(8., CornerLimits(max_wheel_rate=180.)), corner_speed(8.))

  def test_radius(self):
    self.assertAlmostEqual(corner_radius(90, curb=True), 8.)
    self.assertAlmostEqual(corner_radius(-90, curb=False), 12.)
    self.assertAlmostEqual(corner_radius(90, curb=True, extra_lanes=1), 11.5)
    self.assertAlmostEqual(corner_radius(45, curb=True), 8 / 0.41421356, places=4)
    self.assertIsNone(corner_radius(0.5, curb=True))

  def test_heading_change_sign(self):
    self.assertEqual(heading_change(0., 90.), 90.)
    self.assertEqual(heading_change(350., 10.), 20.)
    self.assertEqual(heading_change(10., 280.), -90.)
    self.assertEqual(heading_change(0., 180.), 180.)
    self.assertEqual(heading_change(None, 90.), 0.)


class TestSynthetic(unittest.TestCase):
  def test_t_junction(self):
    right = junction(90)[1]
    self.assertEqual((right.kind, right.side, right.curb, right.manual), ('turn', 'right', True, False))
    self.assertAlmostEqual(right.theta, 90, delta=1)
    self.assertAlmostEqual(right.R, 8, delta=0.3)
    self.assertAlmostEqual(right.v_turn, 1.84, delta=0.05)
    self.assertAlmostEqual(right.s, 300, delta=1)
    left = junction(270, turn='Left')[1]
    self.assertEqual((left.kind, left.side, left.curb), ('turn', 'left', False))
    self.assertAlmostEqual(left.theta, -90, delta=1)
    self.assertAlmostEqual(left.v_turn, 2.71, delta=0.05)

  def test_y_fork(self):
    for label in ('fork|slight right', 'FORK_RIGHT', None):
      with self.subTest(label=label):
        fork = junction(30, label)[1]
        self.assertEqual((fork.kind, fork.side), ('keep', 'right'))
        self.assertAlmostEqual(fork.theta, 30, delta=1)
    bend = junction(10, None)[1]
    self.assertEqual((bend.kind, bend.side), ('none', 'none'))
    word = junction(330, None, turn='Right')[1]
    self.assertEqual((word.kind, word.side), ('keep', 'left'), 'geometry decides the side of a geometric keep')
    exit_ = junction(350, 'off ramp|slight right')[1]
    self.assertEqual((exit_.kind, exit_.side), ('keep', 'right'), "the provider's side wins for its ramps")

  def test_ramp(self):
    for label in ('off ramp|slight right', 'RAMP_RIGHT', 'on ramp|right'):
      with self.subTest(label=label):
        ramp = junction(8, label)[1]
        self.assertEqual((ramp.kind, ramp.side), ('keep', 'right'))
        self.assertIsNotNone(ramp.v_turn)
    left_exit = junction(352, 'off ramp|slight left', turn='Left')[1]
    self.assertEqual((left_exit.kind, left_exit.side), ('keep', 'left'))

  def test_sharp_ramp_is_a_turn(self):
    # A keep pulse cannot make the model take a near-90 deg corner (the demo's 97 deg on-ramp), so a provider ramp or fork of
    # 60 deg or more is a turn, with the side and corner speed from geometry.
    for label in ('on ramp|right', 'off ramp|slight right', 'RAMP_RIGHT', 'fork|right', 'FORK_RIGHT'):
      for heading, kind in ((59, 'keep'), (60.5, 'turn'), (97, 'turn')):
        with self.subTest(label=label, heading=heading):
          ramp = junction(heading, label)[1]
          self.assertEqual((ramp.kind, ramp.side), (kind, 'right'))
          self.assertAlmostEqual(ramp.theta, heading, delta=1)
    left = junction(263, 'on ramp|left', turn='Left')[1]
    self.assertEqual((left.kind, left.side, left.curb), ('turn', 'left', False))
    self.assertAlmostEqual(left.v_turn, corner_speed(left.R), places=6)
    self.assertEqual(junction(302, 'fork|slight left', turn='Left')[1].kind, 'keep', 'a 58 deg left fork stays a keep')

  def test_u_turn(self):
    for label, heading in (('turn|uturn', 180), ('UTURN_LEFT', 180), (None, 180), (None, 220), ('turn|sharp right', 140)):
      with self.subTest(label=label, heading=heading):
        u = junction(heading, label, turn='Left')[1]
        self.assertEqual(u.kind, 'manual')
        self.assertTrue(u.manual)
        self.assertIsNone(u.v_turn)
    self.assertEqual(junction(180, 'turn|uturn', turn='Left')[1].side, 'left')
    sharp = junction(125, 'turn|sharp right')[1]
    self.assertEqual(sharp.kind, 'turn', 'up to 135 deg the car turns')

  def test_roundabout(self):
    for label in ('roundabout|right', 'rotary|straight', 'roundabout turn|left', 'ROUNDABOUT_RIGHT'):
      with self.subTest(label=label):
        self.assertEqual(junction(60, label)[1].kind, 'manual')
    self.assertEqual(junction(60, None, manual=True)[1].kind, 'manual', 'the v1 manual flag')
    exit_ = junction(60, 'exit roundabout|right')[1]
    self.assertEqual(exit_.kind, 'none', 'the driver is already taking the roundabout')

  def test_bearing_windows_clamp_at_neighbours(self):
    # A jog: right, 20 m, left. Each turn's chord stops short of the other junction.
    jog = maneuvers(app_doc([(0, 300), (90, 20), (0, 200)], turns=['Ahead', 'Right', 'Left']))
    self.assertEqual([(m.kind, m.side) for m in jog[1:3]], [('turn', 'right'), ('turn', 'left')])
    self.assertAlmostEqual(jog[1].theta, 90, delta=2)
    self.assertAlmostEqual(jog[2].theta, -90, delta=2)

  def test_unmeasurable_junction_goes_to_the_driver(self):
    # Under 4 m between junctions there is no chord, so the car cannot size or steer the corner. It must not read it as straight.
    tight = maneuvers(app_doc([(0, 300), (90, 3), (0, 200)], turns=['Ahead', 'Right', 'Left']))
    self.assertIsNone(tight[1].bearing_out)
    self.assertIsNone(tight[2].bearing_in)
    self.assertEqual([(m.kind, m.manual, m.v_turn) for m in tight[1:3]], [('manual', True, None)] * 2)
    for label in ('turn|right', 'off ramp|slight right', 'FORK_LEFT', 'MANEUVER_UNSPECIFIED'):
      with self.subTest(label=label):
        short = maneuvers(app_doc([(0, 300), (90, 3), (0, 200)], turns=['Ahead', 'Right', 'Ahead'], extra=[{}, {'maneuver': label}]))
        self.assertEqual(short[1].kind, 'manual')
    renamed = maneuvers(app_doc([(0, 300), (0, 3), (0, 200)], turns=['Ahead', 'Ahead', 'Ahead'], extra=[{}, {'maneuver': 'new name|straight'}]))
    self.assertEqual(renamed[1].kind, 'none', 'a provider-labelled straight needs no bearing')

  def test_chords_reach_past_a_straight_step(self):
    # EX-13: a name change or a continue a few metres from a turn is no junction of its own. The turn's chord measures the
    # road through it, so a plain 90 deg right stays a turn instead of going to the driver as 'Sharp turn ahead'.
    for label in ('new name|straight', 'continue|straight', 'NAME_CHANGE', 'STRAIGHT', None):
      for short in (0.5, 2., 3.5):
        with self.subTest(label=label, short=short, side='before'):
          ms = maneuvers(app_doc([(0, 300), (0, short), (90, 200)], turns=['Ahead', 'Ahead', 'Right'],
                                 extra=[{}, {'maneuver': label} if label else {}, {'maneuver': 'turn|right'}]))
          self.assertEqual((ms[1].kind, ms[2].kind, ms[2].side, ms[2].manual), ('none', 'turn', 'right', False))
          self.assertAlmostEqual(ms[2].theta, 90, delta=2)
          self.assertAlmostEqual(ms[2].v_turn, junction(90, 'turn|right')[1].v_turn, places=6)
        with self.subTest(label=label, short=short, side='after'):
          ms = maneuvers(app_doc([(0, 300), (270, short), (270, 200)], turns=['Ahead', 'Left', 'Ahead'],
                                 extra=[{}, {'maneuver': 'turn|left'}, {'maneuver': label} if label else {}]))
          self.assertEqual((ms[1].kind, ms[1].side, ms[2].kind), ('turn', 'left', 'none'))
          self.assertAlmostEqual(ms[1].theta, -90, delta=2)

  def test_chords_stop_at_a_bend_they_cannot_see_through(self):
    # A step labelled straight that still jogs the road sideways is no straight road: the chord stops at it, and a turn
    # with no room for a chord still goes to the driver. So does a turn too close to where the route starts.
    jog = maneuvers(app_doc([(0, 300), (90, 3), (0, 200)], turns=['Ahead', 'Right', 'Ahead'], extra=[{}, {'maneuver': 'turn|right'}]))
    self.assertEqual(jog[1].kind, 'manual')
    start = maneuvers(app_doc([(0, 3), (90, 200)], turns=['Ahead', 'Right'], extra=[{}, {'maneuver': 'turn|right'}]))
    self.assertEqual((start[1].kind, start[1].bearing_in), ('manual', None))
    for heading, kind in ((15, 'turn'), (45, 'manual')):
      with self.subTest(heading=heading):
        bent = maneuvers(app_doc([(0, 300), (heading, 3), (90, 200)], turns=['Ahead', 'Ahead', 'Right'],
                                 extra=[{}, {'maneuver': 'new name|straight'}, {'maneuver': 'turn|right'}]))
        self.assertEqual(bent[2].kind, kind, '3 m at 15 deg moves the road 0.8 m sideways, at 45 deg 2.1 m')

  def test_arrival(self):
    route = maneuvers(app_doc([(0, 300), (90, 200)], destination={'lat': 0, 'lon': 0, 'name': 'Home'}))
    self.assertEqual([m.kind for m in route], ['none', 'turn', 'arrive'])
    arrive = route[-1]
    self.assertEqual((arrive.step, arrive.road, arrive.turn), (2, 'Home', 'Arrive'))
    self.assertAlmostEqual(arrive.s, 500, delta=1)
    self.assertAlmostEqual(arrive.bearing_in, 90, delta=1)

  def test_v1_openings_filtered_to_side(self):
    route = maneuvers(app_doc([(0, 300), (270, 200)], turns=['Ahead', 'Left'],
                              extra=[{}, {'junction': {'branches': 4, 'openings': [{'m_before': 22, 'side': 'left'},
                                                                                   {'m_before': 30, 'side': 'right'}]}}]))
    self.assertEqual([(o.m_before, o.side) for o in route[1].openings], [(22, 'left')])
    self.assertEqual(route[1].branches, 4)


class TestProviderTables(unittest.TestCase):
  def test_google_enum(self):
    self.assertEqual(len(GOOGLE_ACTIONS), 22)
    expected = {
      'TURN_LEFT': 'turn', 'TURN_RIGHT': 'turn', 'TURN_SHARP_LEFT': 'turn', 'TURN_SHARP_RIGHT': 'turn', 'TURN_SLIGHT_LEFT': 'turn',
      'TURN_SLIGHT_RIGHT': 'turn', 'MANEUVER_UNSPECIFIED': 'turn', 'RAMP_LEFT': 'turn', 'RAMP_RIGHT': 'turn', 'FORK_LEFT': 'turn',
      'FORK_RIGHT': 'turn', 'MERGE': 'none', 'STRAIGHT': 'none', 'NAME_CHANGE': 'none', 'DEPART': 'none', 'UTURN_LEFT': 'manual',
      'UTURN_RIGHT': 'manual', 'ROUNDABOUT_LEFT': 'manual', 'ROUNDABOUT_RIGHT': 'manual', 'FERRY': 'manual', 'FERRY_TRAIN': 'manual',
      'DESTINATION': 'arrive',
    }
    self.assertEqual(set(expected), set(GOOGLE_ACTIONS))
    for name, kind in expected.items():
      with self.subTest(name=name):
        self.assertEqual(junction(90, name)[1].kind, kind, 'on a 90 deg right-angle junction (a 90 deg ramp or fork is a turn)')
    self.assertEqual(junction(90, 'NOT_A_MANEUVER')[1].kind, 'turn', 'an unknown value falls through to geometry')

  def test_osrm_type_modifier(self):
    expected = {
      'turn|right': 'turn', 'turn|sharp right': 'turn', 'turn|slight right': 'turn', 'continue|right': 'turn', 'end of road|right': 'turn',
      'new name|right': 'none', 'notification|right': 'none', 'merge|slight right': 'none', 'continue|straight': 'none',
      'use lane|straight': 'none', 'exit roundabout|right': 'none', 'exit rotary|right': 'none', 'depart|': 'none',
      'on ramp|right': 'turn', 'off ramp|right': 'turn', 'fork|right': 'turn', 'roundabout|right': 'manual', 'rotary|right': 'manual',
      'roundabout turn|right': 'manual', 'turn|uturn': 'manual', 'arrive|right': 'arrive', 'teleport|right': 'turn',
    }
    self.assertTrue({key.split('|')[0] for key in expected} >= set(OSRM_ACTIONS))
    for label, kind in expected.items():
      with self.subTest(label=label):
        self.assertEqual(junction(90, label)[1].kind, kind)
    self.assertEqual(junction(30, 'turn|slight right')[1].kind, 'keep', 'a slight turn of 15-45 deg is a keep')
    self.assertEqual(junction(30, 'off ramp|right')[1].kind, 'keep', 'a ramp under 60 deg is a keep')

  def test_theta_from_geometry_when_only_turn_exists(self):
    route = maneuvers(APP_V0.read_bytes())
    self.assertEqual([(m.kind, m.side) for m in route],
                     [('none', 'none'), ('turn', 'right'), ('turn', 'left'), ('keep', 'right'), ('turn', 'left'), ('arrive', 'none')])
    for m, theta in zip(route[1:5], (90, -90, 30, -90), strict=True):
      self.assertAlmostEqual(m.theta, theta, delta=2)
    wrong_word = junction(90, turn='Left')[1]
    self.assertEqual((wrong_word.kind, wrong_word.side), ('turn', 'right'), 'geometry decides the side of a turn')
    ahead = junction(90, turn='Ahead')[1]
    self.assertEqual(ahead.kind, 'none', 'v0 Ahead is the provider saying straight: bends are left to the model')


class TestFixtures(unittest.TestCase):
  def test_demo_osm_classification(self):
    route = maneuvers(DEMO_OSM.read_bytes())
    self.assertEqual([(m.action, m.kind, m.side) for m in route], [
      ('depart', 'none', 'none'),  # depart
      ('ramp', 'turn', 'right'),  # on ramp right: about 97 deg, so a turn
      ('merge', 'none', 'none'),  # merge slight left
      ('ramp', 'keep', 'right'),  # off ramp slight right
      ('turn', 'turn', 'right'),  # turn right
      ('turn', 'turn', 'left'),  # turn left
      ('arrive', 'arrive', 'left'),  # arrive, destination on the left
    ])
    self.assertEqual([m.step for m in route], list(range(7)))
    self.assertEqual([m.turn for m in route], ['Ahead', 'Right', 'Ahead', 'Right', 'Right', 'Left', 'Arrive'])
    self.assertEqual(route[3].lane_count, 4)
    self.assertEqual([lane.valid for lane in route[3].lanes], [False, False, False, True])

  def test_valhalla_lanes(self):
    route = maneuvers(gz(PLANO.read_bytes()))
    self.assertEqual([m.kind for m in route], ['none', 'turn', 'turn', 'turn', 'turn', 'turn', 'arrive'])
    self.assertEqual([m.lane_count for m in route], [None, None, 4, 6, 5, 5, None])
    self.assertEqual([lane.indications for lane in route[2].lanes], [('left',), ('left', 'straight'), ('straight',), ('right',)])
    self.assertEqual([lane.valid for lane in route[3].lanes], [False] * 5 + [True])
    self.assertEqual(route[0].lanes, (), 'lanes at intersections inside a step belong to no maneuver')
    steps = json.loads(PLANO.read_bytes())['osrm']['steps']
    self.assertTrue(any('lanes' in it for it in steps[0]['intersections'][1:]))

  def test_valhalla_openings(self):
    route = maneuvers(gz(PLANO.read_bytes()))
    for m in route:
      self.assertTrue(all(o.side == m.side and 0 < o.m_before <= 60 for o in m.openings))
    self.assertEqual([o.m_before for o in route[2].openings], sorted((o.m_before for o in route[2].openings), reverse=True))
    self.assertTrue(route[4].openings, 'the far-side left onto Legacy Drive crosses side roads first')

  def test_angles_match_hand_measurement(self):
    # Measured by hand from the fixture coordinates: the great-circle bearing from the vertex nearest 30 m before the junction
    # to the junction, and from the junction to the vertex nearest 30 m after it.
    hand = {
      DEMO_OSM: {1: 96.1, 4: 100.1, 5: -71.0},
      PLANO: {1: 75.6, 2: -107.2, 3: 89.6, 4: -89.7, 5: 86.9},
    }
    for path, angles in hand.items():
      route = maneuvers(gz(path.read_bytes()))
      for step, theta in angles.items():
        with self.subTest(fixture=path.name, step=step):
          self.assertAlmostEqual(route[step].theta, theta, delta=5)

  def test_mapbox_pairs(self):
    demo = maneuvers(DEMO_OSM.read_bytes())
    # the 97 deg on-ramp is a turn for the car, so navInstruction carries the car's own reading of it
    self.assertEqual([mapbox_pair(m) for m in demo], [('depart', 'straight'), ('turn', 'right'), ('merge', 'straight'),
                                                      ('off ramp', 'slight right'), ('turn', 'right'), ('turn', 'left'),
                                                      ('arrive', 'left')])
    self.assertEqual(mapbox_pair(junction(180, 'turn|uturn', turn='Left')[1]), ('turn', 'uturn'))
    self.assertEqual(mapbox_pair(junction(60, 'ROUNDABOUT_RIGHT')[1]), ('roundabout', 'right'))
    self.assertEqual(mapbox_pair(junction(30, 'FORK_RIGHT')[1]), ('fork', 'slight right'))
    self.assertEqual(mapbox_pair(junction(50)[1]), ('turn', 'slight right'))
    self.assertEqual(mapbox_pair(junction(125)[1]), ('turn', 'sharp right'))

  def test_compact_log_keeps_maneuvers(self):
    for raw in (DEMO_OSM.read_bytes(), gz(PLANO.read_bytes()), APP_V0.read_bytes()):
      before = maneuvers(raw)
      after = derive(parse(parse(raw).compact()))
      self.assertEqual([(m.kind, m.side, m.step, m.lane_count, m.openings) for m in before],
                       [(m.kind, m.side, m.step, m.lane_count, m.openings) for m in after])
      for a, b in zip(before, after, strict=True):
        self.assertAlmostEqual(a.theta, b.theta, delta=1)

  def test_encoded_line_matches_geojson(self):
    doc = json.loads(DEMO_OSM.read_bytes())
    for step in doc['osrm']['steps']:
      step['geometry'] = encode_polyline([(lat, lon) for lon, lat in step['geometry']['coordinates']], 6)
    for a, b in zip(maneuvers(DEMO_OSM.read_bytes()), maneuvers(doc), strict=True):
      self.assertEqual((a.kind, a.side), (b.kind, b.side))
      self.assertAlmostEqual(a.theta, b.theta, delta=0.5)


if __name__ == '__main__':
  unittest.main()
