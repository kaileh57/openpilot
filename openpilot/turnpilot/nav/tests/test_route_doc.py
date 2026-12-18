"""WP1: the phone-car route contract. Shapes, every parse reject cause, polylines, banners, sizes and the JSON Schemas."""
import base64
import gzip
import json
import math
import subprocess
import sys
import unittest
from pathlib import Path

from openpilot.turnpilot.nav import route_doc
from openpilot.turnpilot.nav.adapters import decode_polyline, encode_polyline, provider_pair
from openpilot.turnpilot.nav.route_doc import (CANCEL, CAUSES, DESTINATION, MAX_DOC_BYTES, MAX_GZ_BYTES, Control, Pose, Reject, RouteDoc,
                                               doc_size, parse, v0_id)
from openpilot.turnpilot.nav.tests import mini_schema

FIXTURES = Path(__file__).resolve().parent / 'fixtures'
APP_V0 = FIXTURES / 'app_v0.json'
DEMO_OSM = FIXTURES / 'osm' / 'demo_osm.doc.json'
PLANO = FIXTURES / 'osm' / 'valhalla_plano.osrm.json'
ORIGIN = (32.7, -117.1)
METERS_PER_DEGREE = 111195.0


def walk(legs: list[tuple[float, float]], start: tuple[float, float] = ORIGIN, every: float = 25.) -> list[list[tuple[float, float]]]:
  """(latitude, longitude) points for each (heading deg, meters) leg, each leg starting where the last one ended."""
  lines = []
  lat, lon = start
  for heading, meters in legs:
    n = max(1, round(meters / every))
    line = [(lat, lon)]
    for k in range(1, n + 1):
      d = meters * k / n
      line.append((lat + d * math.cos(math.radians(heading)) / METERS_PER_DEGREE,
                   lon + d * math.sin(math.radians(heading)) / (METERS_PER_DEGREE * math.cos(math.radians(lat)))))
    lines.append(line)
    lat, lon = line[-1]
  return lines


def app_doc(legs: list[tuple[float, float]], turns: list[str] | None = None, extra: list[dict] | None = None, precision: int = 5,
            **envelope) -> dict:
  """A v1 envelope over app steps along `legs`. turns defaults to Ahead for the first step and Right after it."""
  lines = walk(legs)
  turns = turns or ['Ahead'] + ['Right'] * (len(lines) - 1)
  steps = [{'line': encode_polyline(line, precision), 'turn': turn, 'road': f'Road {i}'} for i, (line, turn) in enumerate(zip(lines, turns, strict=True))]
  for step, more in zip(steps, extra or [], strict=False):
    step.update(more)
  doc = {'v': 1, 'id': 'route-1', 'provider': 'valhalla_osrm', 'precision': precision, 'route': {'seconds': 60, 'steps': steps}}
  doc.update(envelope)
  return doc


def gz(doc: dict | bytes) -> dict:
  data = doc if isinstance(doc, bytes) else json.dumps(doc, separators=(',', ':')).encode()
  return {'v': 1, 'gz': base64.b64encode(gzip.compress(data)).decode()}


def load(path: Path) -> dict:
  return json.loads(path.read_bytes())


def padded(size: int) -> dict:
  """A valid route document whose canonical size is exactly `size` bytes."""
  doc = app_doc([(0, 200), (90, 200)])
  doc['pad'] = ''
  doc['pad'] = 'x' * (size - doc_size(doc))
  assert doc_size(doc) == size
  return doc


class TestPolyline(unittest.TestCase):
  def test_decode_line_vectors_precision_5(self):
    # Google's documented sample, and the two lines in the companion's RouteTest.kt, decoded by hand from decodeLine.
    self.assertEqual(decode_polyline('_p~iF~ps|U_ulLnnqC_mqNvxq`@'), [(38.5, -120.2), (40.7, -120.95), (43.252, -126.453)])
    self.assertEqual(decode_polyline('_`peFnrdjVwF?wF?'), [(37.7704, -122.4172), (37.77164, -122.4172), (37.77288, -122.4172)])
    self.assertEqual(decode_polyline('oopeFnrdjV?sL'), [(37.77288, -122.4172), (37.77288, -122.41502)])

  def test_decode_line_vectors_precision_6(self):
    # The same sample in Valhalla's polyline6.
    self.assertEqual(decode_polyline('_izlhA~rlgdF_{geC~ywl@_kwzCn`{nI', 6), [(38.5, -120.2), (40.7, -120.95), (43.252, -126.453)])

  def test_round_trip(self):
    points = [(37.123456, -122.654321), (37.124001, -122.65), (-33.9, 151.2), (0.0, 0.0)]
    for precision in (5, 6):
      decoded = decode_polyline(encode_polyline(points, precision), precision)
      for (lat, lon), (dlat, dlon) in zip(points, decoded, strict=True):
        self.assertAlmostEqual(lat, dlat, delta=10 ** -precision)
        self.assertAlmostEqual(lon, dlon, delta=10 ** -precision)

  def test_malformed_lines_raise(self):
    for line in ('_p~iF ~ps|U', '_p~iF~ps|', '_p~iF', 'abc\x00'):
      with self.subTest(line=line), self.assertRaises(ValueError):
        decode_polyline(line)


class TestShapes(unittest.TestCase):
  def test_app_v0_is_routecodec_output(self):
    raw = APP_V0.read_bytes()
    doc = json.loads(raw)
    self.assertEqual(raw, json.dumps(doc, separators=(',', ':'), ensure_ascii=False).encode('utf-8'))
    self.assertEqual(list(doc), ['steps', 'seconds'])
    for step in doc['steps']:
      self.assertEqual(list(step), [k for k in ('line', 'turn', 'road', 'spoken', 'seconds') if k in step])
      self.assertNotIn(step.get('seconds'), (0,))
      self.assertIsNotNone(step.get('spoken', ''))
    bare = [i for i, step in enumerate(doc['steps']) if 'seconds' not in step and 'spoken' not in step]
    self.assertEqual(bare, [2])

  def test_v0(self):
    raw = APP_V0.read_bytes()
    doc = json.loads(raw)
    route = parse(raw)
    self.assertIsInstance(route, RouteDoc)
    self.assertEqual((route.shape, route.version, route.provider, route.precision), ('v0', 0, 'unknown', 5))
    self.assertEqual(route.id, v0_id([s['line'] for s in doc['steps']]))
    self.assertEqual(route.id, parse(doc).id, 'BLE hands the car a parsed dict; the id must not depend on the bytes')
    last = decode_polyline(doc['steps'][-1]['line'])[-1]
    self.assertEqual((route.destination.lat, route.destination.lon, route.destination.name), (*last, None))
    self.assertEqual(route.seconds, 110)
    bare = route.steps[2]
    self.assertIsNone(bare.spoken)
    self.assertAlmostEqual(bare.seconds, bare.meters / 13.4)
    self.assertEqual(route.steps[0].seconds, 30)
    self.assertEqual([s.turn for s in route.steps], [s['turn'] for s in doc['steps']])
    self.assertEqual(route.step_s[0], 0)
    for i, step in enumerate(route.steps):
      self.assertTrue((route.path[route.path_s.searchsorted(route.step_s[i])] == step.points[0]).all(), 'a step starts at its first vertex')

  def test_v1_envelope(self):
    doc = app_doc([(0, 300), (90, 200)], extra=[{}, {'spoken': 'Turn right', 'seconds': 20, 'meters': 200, 'maneuver': 'turn|right',
                                                    'lanes': [{'ind': ['left'], 'valid': False}, {'ind': ['right'], 'valid': True}],
                                                    'junction': {'branches': 3, 'openings': [{'m_before': 22, 'side': 'right'}]},
                                                    'oneway': True, 'divided': False, 'exit': '12B', 'manual': False}],
                  seq=7, answers=12, parent='route-0', created_ms=5, origin={'lat': ORIGIN[0], 'lon': ORIGIN[1], 'heading': 0},
                  destination={'lat': 1.0, 'lon': 2.0, 'name': 'Home'})
    route = parse(doc)
    self.assertIsInstance(route, RouteDoc)
    self.assertEqual((route.id, route.shape, route.provider, route.seq, route.answers, route.parent, route.created_ms),
                     ('route-1', 'v1', 'valhalla_osrm', 7, 12, 'route-0', 5))
    self.assertEqual((route.destination.name, route.origin.heading), ('Home', 0))
    step = route.steps[1]
    self.assertEqual((step.action, step.modifier, step.meters, step.lane_count, step.branches, step.exit, step.oneway),
                     ('turn', 'right', 200, 2, 3, '12B', True))
    self.assertEqual([(lane.indications, lane.valid) for lane in step.lanes], [(('left',), False), (('right',), True)])
    self.assertEqual([(o.m_before, o.side) for o in step.openings], [(22, 'right')])
    self.assertAlmostEqual(route.length, 500, delta=1)

  def test_v1_without_id_gets_a_content_id(self):
    doc = app_doc([(0, 300), (90, 200)])
    del doc['id']
    first, second = parse(doc), parse(json.dumps(doc, indent=2))
    self.assertTrue(first.id.startswith('v1-'))
    self.assertEqual(first.id, second.id)

  def test_precision_6(self):
    route = parse(app_doc([(0, 300), (90, 200)], precision=6))
    self.assertIsInstance(route, RouteDoc)
    self.assertAlmostEqual(route.length, 500, delta=0.5)

  def test_osrm_demo_unwrapped(self):
    route = parse(DEMO_OSM.read_bytes())
    self.assertIsInstance(route, RouteDoc)
    self.assertEqual((route.id, route.shape, route.provider, route.gz, len(route.steps)), ('fixture-demo-osm', 'osrm', 'fixture_osm', False, 7))
    self.assertEqual(route.destination.name, 'Executive Way')
    self.assertAlmostEqual(route.meters, 16962.1, delta=0.5)
    self.assertAlmostEqual(route.length, 16962.1, delta=0.005 * 16962.1)

  def test_osrm_valhalla_through_gz(self):
    raw = PLANO.read_bytes()
    self.assertEqual(parse(raw).cause, route_doc.SIZE, 'Valhalla osrm steps exceed the BLE cap unwrapped')
    wrapped = gz(raw)
    self.assertLess(doc_size(wrapped), MAX_DOC_BYTES)
    route = parse(wrapped)
    self.assertIsInstance(route, RouteDoc)
    self.assertEqual((route.id, route.shape, route.provider, route.gz), ('fixture-valhalla-plano', 'osrm', 'fixture_osm', True))
    self.assertEqual(route.size, doc_size(wrapped))
    self.assertEqual([s.road for s in route.steps], ['East 15th Street', 'Central Expressway', 'West Spring Creek Parkway', 'Custer Road',
                                                     'Legacy Drive', 'Independence Parkway', 'Independence Parkway'])
    self.assertEqual(route.steps[2].banners, load(PLANO)['osrm']['steps'][2]['bannerInstructions'], 'provider banners are kept')

  def test_osrm_encoded_geometry(self):
    doc = load(DEMO_OSM)
    for step in doc['osrm']['steps']:
      step['geometry'] = encode_polyline([(lat, lon) for lon, lat in step['geometry']['coordinates']], 6)
    a, b = parse(DEMO_OSM.read_bytes()), parse(doc)
    self.assertEqual(b.precision, 6)
    self.assertAlmostEqual(a.length, b.length, delta=0.5)

  def test_gz_of_v0_and_v1(self):
    v0 = parse(gz(APP_V0.read_bytes()))
    self.assertEqual((v0.shape, v0.gz, v0.id), ('v0', True, parse(APP_V0.read_bytes()).id))
    v1 = parse(gz(app_doc([(0, 300), (90, 200)])))
    self.assertEqual((v1.shape, v1.gz), ('v1', True))

  def test_cancel(self):
    control = parse({'v': 1, 'cancel': True, 'id': 'route-1'})
    self.assertEqual(control, Control(CANCEL, 'route-1', None, doc_size({'v': 1, 'cancel': True, 'id': 'route-1'})))
    self.assertEqual(parse(gz({'v': 1, 'cancel': True, 'id': 'route-1'})).kind, CANCEL)

  def test_bare_destination(self):
    control = parse(b'{"v":1,"id":"d-1","destination":{"lat":32.87,"lon":-117.21,"name":"Office"}}')
    self.assertIsInstance(control, Control)
    self.assertEqual((control.kind, control.id, control.destination.name, control.destination.lat), (DESTINATION, 'd-1', 'Office', 32.87))

  def test_compact_round_trip(self):
    for raw in (DEMO_OSM.read_bytes(), gz(PLANO.read_bytes()), APP_V0.read_bytes()):
      route = parse(raw)
      again = parse(route.compact())
      self.assertIsInstance(again, RouteDoc)
      self.assertEqual((again.id, again.provider, len(again.steps)), (route.id, route.provider, len(route.steps)))
      self.assertAlmostEqual(again.length, route.length, delta=1)
      for a, b in zip(route.steps, again.steps, strict=True):
        self.assertEqual((a.turn, a.road, a.action, a.modifier, a.lanes, a.lane_count, a.openings, a.exit),
                         (b.turn, b.road, b.action, b.modifier, b.lanes, b.lane_count, b.openings, b.exit))
      self.assertLess(doc_size(route.compact()), MAX_DOC_BYTES)


class TestRejects(unittest.TestCase):
  def assertCause(self, raw, cause, pose=None):
    result = parse(raw, pose)
    self.assertIsInstance(result, Reject, f'expected {cause}, parsed {result}')
    self.assertEqual(result.cause, cause, result.detail)
    self.assertTrue(result.detail)

  def test_version(self):
    for v in (2, -1, '1', 1.0, True):
      with self.subTest(v=v):
        self.assertCause(dict(app_doc([(0, 300), (90, 200)]), v=v), route_doc.VERSION)
    self.assertEqual(Reject(route_doc.VERSION, 'v=2').text, 'Route format too new: update TurnPilot')
    self.assertCause(gz(dict(app_doc([(0, 300), (90, 200)]), v=3)), route_doc.VERSION)

  def test_size_unwrapped_limit(self):
    self.assertIsInstance(parse(padded(MAX_DOC_BYTES)), RouteDoc)
    self.assertIsInstance(parse(json.dumps(padded(MAX_DOC_BYTES), indent=2).encode()), RouteDoc, 'size is canonical, never stored bytes')
    self.assertCause(padded(MAX_DOC_BYTES + 1), route_doc.SIZE)
    self.assertCause(json.dumps(padded(MAX_DOC_BYTES + 1)).encode(), route_doc.SIZE)

  def test_size_counts_utf8_bytes(self):
    doc = padded(MAX_DOC_BYTES)
    doc['pad'] = doc['pad'][:-1] + 'é'  # one ASCII byte out, one two-byte character in
    self.assertEqual(doc_size(doc), MAX_DOC_BYTES + 1)
    self.assertCause(doc, route_doc.SIZE)

  def test_size_gz_limit(self):
    inner = padded(MAX_DOC_BYTES)
    inner['pad'] = ''
    base = len(json.dumps(inner, separators=(',', ':')).encode())
    inner['pad'] = 'x' * (MAX_GZ_BYTES - base)
    self.assertIsInstance(parse(gz(inner)), RouteDoc, '1,000,000 bytes decompressed is allowed')
    inner['pad'] += 'x'
    self.assertCause(gz(inner), route_doc.SIZE)
    self.assertCause(gz(b'{"pad":"' + b'x' * 50_000_000 + b'"}'), route_doc.SIZE)

  def test_format(self):
    cases = {
      'not json': b'{"v":1,',
      'not utf-8': b'\xff\xfe',
      'a list': b'[1,2]',
      'nan': b'{"v":1,"id":NaN}',
      'bad base64': {'v': 1, 'gz': '***'},
      'not gzip': {'v': 1, 'gz': base64.b64encode(b'plain').decode()},
      'gz in gz': gz(gz(APP_V0.read_bytes())),
      'gz without v': {'gz': gz(APP_V0.read_bytes())['gz']},
      'v1 keys without v': {'route': {'steps': []}},
      'bad turn word': dict(app_doc([(0, 300), (90, 200)], turns=['Ahead', 'Sideways'])),
      'road missing': {'steps': [{'line': '_p~iF~ps|U_ulLnnqC', 'turn': 'Ahead'}], 'seconds': 1},
      'id not text': dict(app_doc([(0, 300), (90, 200)]), id=7),
      'precision 7': dict(app_doc([(0, 300), (90, 200)]), precision=7),
      'bad destination': dict(app_doc([(0, 300), (90, 200)]), destination={'lat': 91, 'lon': 0}),
      'bad lanes': app_doc([(0, 300), (90, 200)], extra=[{}, {'lanes': [{'ind': 'left', 'valid': True}]}]),
      'route not an object': {'v': 1, 'route': []},
      'steps not a list': {'v': 1, 'route': {'steps': {}}},
    }
    for name, raw in cases.items():
      with self.subTest(name):
        self.assertCause(raw, route_doc.FORMAT)

  def test_polyline(self):
    doc = app_doc([(0, 300), (90, 200)])
    cases = {
      'bad character': ' ' + doc['route']['steps'][0]['line'],
      'one point': encode_polyline([ORIGIN]),
      'truncated': doc['route']['steps'][0]['line'][:-1],
      'latitude out of range': encode_polyline([(95.0, 0.0), (95.001, 0.0)]),
    }
    for name, line in cases.items():
      with self.subTest(name):
        bad = json.loads(json.dumps(doc))
        bad['route']['steps'][1]['line'] = line
        self.assertCause(bad, route_doc.POLYLINE)
    osrm = load(DEMO_OSM)
    osrm['osrm']['steps'][2]['geometry']['coordinates'][5] = [float('nan'), 1.0]
    self.assertCause(osrm, route_doc.POLYLINE)

  def test_polyline_length_mismatch(self):
    self.assertIsInstance(parse(app_doc([(0, 300), (90, 200)], extra=[{'meters': 290}])), RouteDoc, 'within 5%')
    self.assertCause(app_doc([(0, 300), (90, 200)], extra=[{'meters': 330}]), route_doc.POLYLINE)
    doc = app_doc([(0, 300), (90, 200)])
    doc['route']['meters'] = 600
    self.assertCause(doc, route_doc.POLYLINE)
    osrm = load(DEMO_OSM)
    osrm['osrm']['steps'][2]['distance'] *= 1.1
    self.assertCause(osrm, route_doc.POLYLINE)

  def test_gap(self):
    lines = walk([(0, 300), (90, 200)])
    shifted = [(lat + 20 / METERS_PER_DEGREE, lon) for lat, lon in lines[1]]
    doc = app_doc([(0, 300), (90, 200)])
    doc['route']['steps'][1]['line'] = encode_polyline(shifted)
    self.assertCause(doc, route_doc.GAP)
    near = [(lat + 10 / METERS_PER_DEGREE, lon) for lat, lon in lines[1]]
    doc['route']['steps'][1]['line'] = encode_polyline(near)
    self.assertIsInstance(parse(doc), RouteDoc, 'steps join within 15 m')

  def test_empty(self):
    for raw in ({'v': 1}, {'v': 1, 'id': 'x'}, {'steps': [], 'seconds': 0}, {}, {'v': 1, 'route': {'steps': []}}, {'v': 1, 'osrm': {}},
                {'steps': [{'line': encode_polyline([ORIGIN, ORIGIN]), 'turn': 'Ahead', 'road': 'A'}], 'seconds': 0}):
      with self.subTest(raw=raw):
        self.assertCause(raw, route_doc.EMPTY)

  def test_far_from_car(self):
    doc = app_doc([(0, 300), (90, 200)])
    lat, lon = ORIGIN
    self.assertCause(doc, route_doc.FAR_FROM_CAR, Pose(lat, lon + 60 / 93_600, 0., 0.))
    route = parse(doc, Pose(lat + 100 / METERS_PER_DEGREE, lon + 80 / 93_600, 0., 10.))
    self.assertIsInstance(route, RouteDoc, '10 s at 10 m/s reaches 100 m')
    self.assertAlmostEqual(route.start_s, 100, delta=1)
    self.assertCause(doc, route_doc.FAR_FROM_CAR, Pose(lat + 100 / METERS_PER_DEGREE, lon + 110 / 93_600, 0., 10.))

  def test_starts_behind(self):
    doc = app_doc([(0, 300), (90, 200)])
    lat, lon = ORIGIN[0] + 50 / METERS_PER_DEGREE, ORIGIN[1]
    self.assertCause(doc, route_doc.STARTS_BEHIND, Pose(lat, lon, 180., 8.))
    self.assertIsInstance(parse(doc, Pose(lat, lon, 180., 1.)), RouteDoc, 'a bearing below 3 m/s is not trusted')
    self.assertIsInstance(parse(doc, Pose(lat, lon, 60., 8.)), RouteDoc)
    late = parse(doc, Pose(ORIGIN[0] + 300 / METERS_PER_DEGREE, ORIGIN[1] + 50 / 93_600, 90., 8.))
    self.assertAlmostEqual(late.start_s, 350, delta=2, msg='a late reroute loads with progress at the car')

  def test_out_and_back_joins_the_leg_along_the_heading(self):
    """review3 L2: a route back over the car's own road (north 300 m, back 299 m, then east). Where the two legs overlap, the
    car's spot lies on both, and float noise picked one: the return leg, against the car's heading, refused startsBehind
    22% of the time. The car joins the leg its heading runs along, from either side of the turnaround."""
    doc = app_doc([(0., 300.), (180., 299.), (90., 200.)], turns=['Ahead', 'Left', 'Left'], precision=6)
    wrong = []
    for s in range(1, 300):
      at = ORIGIN[0] + s / METERS_PER_DEGREE, ORIGIN[1]
      north, south = parse(doc, Pose(*at, 0., 8.)), parse(doc, Pose(*at, 180., 8.))
      if not isinstance(north, RouteDoc) or abs(north.start_s - s) > 1.:
        wrong.append(('north', s, getattr(north, 'start_s', north)))
      if not isinstance(south, RouteDoc) or abs(south.start_s - (600. - s)) > 1.:
        wrong.append(('south', s, getattr(south, 'start_s', south)))
    self.assertEqual(wrong, [])

  def test_same_road_twice_starts_on_the_first_pass(self):
    """A route that drives the car's road twice the same way (a block circled, then the same street north again): the car
    joins the first pass, not whichever float noise makes nearer."""
    doc = app_doc([(0., 300.), (90., 100.), (180., 300.), (270., 100.), (0., 300.)], precision=6)
    late = []
    for s in range(1, 290):
      route = parse(doc, Pose(ORIGIN[0] + s / METERS_PER_DEGREE, ORIGIN[1], 0., 8.))
      if not isinstance(route, RouteDoc) or abs(route.start_s - s) > 1.:
        late.append((s, getattr(route, 'start_s', route)))
    self.assertEqual(late, [])

  def test_loop_back_through_the_crossing_joins_the_pass_along_the_heading(self):
    """review4 F5: a route east through the car's spot P (s 50), around the block, and south back through P (s 350). The
    first pass within START_TIE_DEG of the heading wins, else the first along it at all: at 160 deg the east pass (70 deg
    off) took the car, not the south one (20 deg off)."""
    doc = app_doc([(90., 100.), (0., 100.), (270., 50.), (180., 200.)], precision=6)
    at = ORIGIN[0], ORIGIN[1] + 50. / 93_600
    for bearing, s in ((90., 50.), (120., 50.), (135., 50.), (160., 350.), (180., 350.), (200., 350.)):
      with self.subTest(bearing=bearing):
        route = parse(doc, Pose(*at, bearing, 8.))
        self.assertIsInstance(route, RouteDoc)
        self.assertAlmostEqual(route.start_s, s, delta=1.5)

  def test_start_is_unchanged_on_a_single_pass(self):
    """Where the route passes the car once, the car's projection is the nearest point, as before, at any heading the start
    check takes: at a corner too, on either side of it."""
    doc = app_doc([(0, 300), (90, 200)])
    for dlat, dlon, bearing, s in ((150, 0, 0., 150.), (150, 3, 10., 150.), (299, 0, 0., 299.), (300, 5, 90., 305.),
                                   (305, 120, 85., 420.)):
      with self.subTest(at=(dlat, dlon)):
        route = parse(doc, Pose(ORIGIN[0] + dlat / METERS_PER_DEGREE, ORIGIN[1] + dlon / 93_600, bearing, 8.))
        self.assertAlmostEqual(route.start_s, s, delta=1.5)

  def test_state_causes_are_shared(self):
    # navd and link.py issue these with their own state; parse() has none of it.
    self.assertEqual(Reject(route_doc.PROVIDER).text, 'Route source not allowed for driving: send an OSM route')
    for cause in (route_doc.STALE, route_doc.ABANDONED, route_doc.NOT_PARENT):
      self.assertEqual(Reject(cause).text, f'Route rejected: {cause}')
    self.assertEqual(len(set(CAUSES)), 12)
    with self.assertRaises(ValueError):
      Reject('tooFast')

  def test_never_raises(self):
    doc = load(DEMO_OSM)
    doc['osrm']['steps'][3]['intersections'][0]['in'] = 9
    doc2 = load(DEMO_OSM)
    doc2['osrm']['steps'][1]['maneuver'] = 'turn'
    for raw in (None, 5, 'x', b'', doc, doc2, {'v': 1, 'route': {'steps': [None]}}, {'v': 1, 'destination': 'home'}):
      with self.subTest(raw=str(raw)[:40]):
        self.assertIsInstance(parse(raw), Reject)


class TestBanners(unittest.TestCase):
  def test_turn_offset_by_one(self):
    # Stock navd shows step i's banner while driving step i, with maneuverDistance = step distance - progress (navd.py:150-161),
    # so step i's banner must describe step i+1's maneuver.
    docs = [parse(DEMO_OSM.read_bytes()), parse(APP_V0.read_bytes()),
            parse(app_doc([(0, 300), (90, 200), (0, 200)], turns=['Ahead', 'Right', 'Left']))]
    for route in docs:
      for i, step in enumerate(route.steps[:-1]):
        nxt = route.steps[i + 1]
        primary = step.banners[0]['primary']
        self.assertEqual((primary['type'], primary['modifier'], primary['text']), (*provider_pair(nxt), nxt.road), f'{route.id} step {i}')
        self.assertEqual(step.banners[0]['distanceAlongGeometry'], step.meters)
    app = docs[2]
    self.assertEqual([s.banners[0]['primary']['modifier'] for s in app.steps], ['right', 'left', 'straight'])
    self.assertEqual(app.steps[-1].banners[0]['primary']['type'], 'arrive', 'v0 and v1 never carry an arrive step')

  def test_banner_synthesis_on_demo(self):
    route = parse(DEMO_OSM.read_bytes())
    expected = [('on ramp', 'right', 'I 5 North'), ('merge', 'slight left', 'San Diego Freeway'),
                ('off ramp', 'slight right', 'La Jolla Village Drive'), ('turn', 'right', 'La Jolla Village Drive'),
                ('turn', 'left', 'Executive Way'), ('arrive', 'left', 'Executive Way')]
    got = [(b['primary']['type'], b['primary']['modifier'], b['primary']['text']) for s in route.steps[:-1] for b in s.banners]
    self.assertEqual(got, expected)
    self.assertEqual(route.steps[-1].banners, [], 'an OSRM arrive step keeps no banner, as stock expects')
    lanes = route.steps[2].banners[0]['sub']['components']
    self.assertEqual([(c['type'], c['directions'], c['active']) for c in lanes],
                     [('lane', ['none'], False)] * 3 + [('lane', ['straight', 'slight right'], True)])
    self.assertNotIn('sub', route.steps[0].banners[0], 'no lanes at the on-ramp junction')


class TestSchemas(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.route = mini_schema.load('route.v1.json')
    cls.status = mini_schema.load('status.v1.json')
    cls.phone = mini_schema.load('phone.v1.json')

  def test_fixtures_validate(self):
    for path in (APP_V0, DEMO_OSM, PLANO):
      with self.subTest(path.name):
        mini_schema.validate(load(path), self.route)
        mini_schema.validate(gz(path.read_bytes()), self.route)

  def test_every_shape_validates(self):
    shapes = [app_doc([(0, 300), (90, 200)], extra=[{}, {'maneuver': 'TURN_RIGHT', 'lanes': [{'ind': ['right'], 'valid': True}],
                                                        'lane_count': 2, 'junction': {'branches': 3, 'openings': [{'m_before': 5, 'side': 'left'}]}}]),
              {'v': 1, 'cancel': True, 'id': 'route-1'},
              {'v': 1, 'id': 'd-1', 'destination': {'lat': 1, 'lon': 2, 'name': None}}]
    shapes += [parse(raw).compact() for raw in (DEMO_OSM.read_bytes(), gz(PLANO.read_bytes()), APP_V0.read_bytes())]
    for doc in shapes:
      with self.subTest(doc=str(doc)[:60]):
        mini_schema.validate(doc, self.route)
        self.assertNotIsInstance(parse(doc), Reject)

  def test_invalid_documents_fail(self):
    good = app_doc([(0, 300), (90, 200)])
    bad = [
      {'v': 1},
      dict(good, v=2),
      dict(good, provider='mapbox'),
      app_doc([(0, 300), (90, 200)], extra=[{}, {'lanes': [{'ind': 'left', 'valid': True}]}]),
      dict(good, osrm={'steps': []}),
      {'v': 1, 'cancel': True},
      {'steps': [{'line': 'abc', 'turn': 'Up', 'road': 'A'}], 'seconds': 1},
      {'steps': [{'line': 'abc', 'turn': 'Left', 'road': 'A'}]},
      {'v': 1, 'gz': '***'},
      {'v': 1, 'destination': {'lat': 100, 'lon': 0}},
    ]
    for doc in bad:
      with self.subTest(doc=str(doc)[:60]):
        self.assertTrue(mini_schema.errors(doc, self.route))

  def test_status_and_phone_examples(self):
    status = {"v": 1, "proto": {"min": 0, "max": 1}, "caps": ["v0", "gz", "osrm", "cancel", "bare_destination", "lanes", "keep"],
              "exec_providers": ["valhalla_osrm", "fixture_osm", "sim"], "boot": "navd-start-id", "seq": 431, "ts_ms": 0, "last_active_mono": 0,
              "onroad": True,
              "route": {"id": "uuid", "state": "active", "reason": None, "provider": "valhalla_osrm", "answers": 12, "received_mono": 0,
                        "executable": True},
              "progress": {"step": 4, "s": 2140.5, "m_to_next": 212, "m_left": 8120, "s_left": 610, "gps": "ok"},
              "next": {"step": 5, "turn": "Left", "kind": "turn", "side": "left", "angle": -88, "road": "Elm St", "phase": "armed",
                       "v_turn": 2.7, "manual": False},
              "lane": {"need": "left", "why": "lanes", "stage": "Waiting", "by": "nav"},
              "car": {"pilot": "Engaged", "blinker": None, "blindSpot": None, "laneTimer": 0},
              "request": {"seq": 12, "kind": "reroute", "reason": "skippedTurn", "since_ms": 0,
                          "pose": {"lat": 0, "lon": 0, "bearing": 92, "speed": 11.2, "acc": 3.1},
                          "avoid": {"step": 5, "lat": 0, "lon": 0, "kind": "turn", "side": "left"}},
              "phone": {"state": "ok", "link": "ble"},
              "alert": {"event": "tpNavSkip", "text": "Turn skipped: too fast"}}
    mini_schema.validate(status, self.status)
    idle = {"v": 1, "proto": {"min": 0, "max": 1}, "caps": [], "exec_providers": [], "boot": "b", "seq": 0, "ts_ms": 0, "onroad": True,
            "route": {"id": None, "state": "idle"}}
    mini_schema.validate(idle, self.status)
    self.assertTrue(mini_schema.errors(dict(idle, route={"id": "x", "state": "driving"}), self.status))
    self.assertTrue(mini_schema.errors(dict(status, next=dict(status['next'], phase='turning')), self.status))
    mini_schema.validate({"v": 1, "app": "commacompanion", "ver": "0.4.0", "link": "ble", "seq": 7, "ts_ms": 0}, self.phone)
    self.assertTrue(mini_schema.errors({"v": 1, "app": "commacompanion", "ver": "0.4.0", "link": "wifi"}, self.phone))

  def test_validator_refuses_what_it_cannot_check(self):
    with self.assertRaises(mini_schema.SchemaError):
      mini_schema.errors({}, {'type': 'object', 'patternProperties': {}})
    with self.assertRaises(mini_schema.SchemaError):
      mini_schema.errors({'a': 1}, {'type': 'object', 'additionalProperties': False})
    self.assertTrue(mini_schema.errors(True, {'type': 'integer'}))
    self.assertTrue(mini_schema.errors(1, {'const': True}))
    self.assertFalse(mini_schema.errors(1.0, {'const': 1}))


class TestPurity(unittest.TestCase):
  def test_no_cereal_params_or_msgq(self):
    code = '\n'.join([
      'import sys',
      'import openpilot.turnpilot.nav.route_doc, openpilot.turnpilot.nav.adapters, openpilot.turnpilot.nav.maneuvers',
      "bad = [m for m in sys.modules if m.split('.')[0] in ('cereal', 'msgq') or m.startswith(('openpilot.cereal', 'openpilot.common.params'))]",
      'assert not bad, bad',
    ])
    result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, check=False)
    self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == '__main__':
  unittest.main()
