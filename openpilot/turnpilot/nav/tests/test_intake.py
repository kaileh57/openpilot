"""Stage 3b intake hardening: what parse() refuses so that nothing a document carries can kill or starve navd.

NAV-1 strings that are not valid Unicode, NAV-2 length caps, NAV-3 point cap and simplify cost, NAV-4 route length cap,
NAV-8 banner types, NAV-13 parse never raises, NAV-17 coordinates must be numbers."""
import base64
import copy
import gzip
import itertools
import json
import math
import random
import unittest
from unittest import mock

import numpy as np

from openpilot.turnpilot.nav import adapters, outputs, route_doc
from openpilot.turnpilot.nav.adapters import PolylineError, checked_points, encode_polyline
from openpilot.turnpilot.nav.link import prepare
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.outputs import MAX_MSG_BYTES, Alert, Guidance, banner_fields, intent_msg, nav_instruction_msg, simplify
from openpilot.turnpilot.nav.providers import WITHHOLD_NOTHING
from openpilot.turnpilot.nav.route_doc import CANCEL, DESTINATION, Control, Reject, RouteDoc, parse
from openpilot.turnpilot.nav.tests import mini_schema
from openpilot.turnpilot.nav.tests.test_route_doc import APP_V0, DEMO_OSM, METERS_PER_DEGREE, ORIGIN, PLANO, app_doc, gz, load
from openpilot.selfdrive.navigation.route import local_meters

ROUTE_SCHEMA = mini_schema.load('route.v1.json')

# The contract's caps (CONTRACT.md section 3.2)
ID_MAX = 128  # characters of an id or parent
NAME_MAX = 256  # characters of a destination name, a road name or a banner text
TEXT_MAX = 1024  # characters of any other string the car keeps (spoken, exit, maneuver, provider, lane words)
LANES_MAX = 32  # lanes per step, lane components per banner part
DIRECTIONS_MAX = 16  # indications per lane, directions per lane component
POINTS_MAX = 20_000  # decoded points per document
INTERSECTIONS_MAX = 5_000  # OSRM intersections per document
ROUTE_M_MAX = 2_000_000.  # m of route


def raw_gz(text: str) -> dict:
  """A gz wrapper around JSON text exactly as given (escapes included)."""
  return {'v': 1, 'gz': base64.b64encode(gzip.compress(text.encode())).decode()}


def surrogate(doc: dict, edit) -> dict:
  """The document with one string replaced by a JSON escape that decodes to a lone surrogate, gz-wrapped."""
  doc = copy.deepcopy(doc)
  edit(doc, 'SURROGATE')
  return raw_gz(json.dumps(doc).replace('SURROGATE', '\\ud800'))


def plano() -> dict:
  return load(PLANO)


def osm() -> dict:
  return load(DEMO_OSM)


def with_banner(edit) -> dict:
  """The Plano document (gz) with every provider banner edited."""
  doc = plano()
  for step in doc['osrm']['steps']:
    for banner in step.get('bannerInstructions', []):
      edit(banner)
  return doc


def reference_simplify(path: np.ndarray, tolerance: float = outputs.SIMPLIFY_M) -> np.ndarray:
  """Douglas-Peucker as navd ran it before stage 3b (outputs.py at 143408dcf): the output simplify must keep."""
  n = len(path)
  if n <= 2:
    return np.arange(n)
  xy = local_meters(path, path[0])
  keep = np.zeros(n, dtype=bool)
  keep[[0, -1]] = True
  stack = [(0, n - 1)]
  while stack:
    a, b = stack.pop()
    if b - a < 2:
      continue
    distance = outputs._segment_distance(xy[a + 1:b], xy[a], xy[b])
    i = int(distance.argmax())
    if distance[i] > tolerance:
      k = a + 1 + i
      keep[k] = True
      stack += [(a, k), (k, b)]
  return np.flatnonzero(keep)


def zigzag(n: int) -> np.ndarray:
  """(lon, lat) points 0.11 m apart north and 3 m apart east: every point lies over 1 m off any chord."""
  lat, lon = ORIGIN
  east = 3 / (METERS_PER_DEGREE * math.cos(math.radians(lat)))
  return np.array([(lon + (east if i % 2 else 0.), lat + i * 1e-6) for i in range(n)])


def wander(n: int, seed: int, step: float = 10., turn_sd: float = 4.) -> np.ndarray:
  """A road-like (lon, lat) line: n points `step` m apart, the heading drifting by turn_sd deg a point, with GPS-like noise."""
  rng = random.Random(seed)
  lat, lon = ORIGIN
  heading = rng.uniform(0, 360)
  out = []
  for _ in range(n):
    out.append((lon + rng.gauss(0, 0.3) / (METERS_PER_DEGREE * math.cos(math.radians(lat))), lat + rng.gauss(0, 0.3) / METERS_PER_DEGREE))
    heading += rng.gauss(0, turn_sd)
    lat += step * math.cos(math.radians(heading)) / METERS_PER_DEGREE
    lon += step * math.sin(math.radians(heading)) / (METERS_PER_DEGREE * math.cos(math.radians(lat)))
  return np.array(out)


class Checks(unittest.TestCase):
  def assertCause(self, raw, cause, msg=''):
    result = parse(raw)
    self.assertTrue(isinstance(result, Reject), f'{msg}: expected {cause}, parsed {type(result).__name__}')
    self.assertEqual(result.cause, cause, f'{msg}: {result.detail}')
    self.assertTrue(result.detail)
    return result

  def assertKind(self, raw, ok: bool):
    result = parse(raw)
    self.assertTrue(isinstance(result, RouteDoc if ok else Reject), str(result)[:300])

  def assertAccepted(self, raw, kind=RouteDoc, msg=''):
    result = parse(raw)
    self.assertTrue(isinstance(result, kind), f'{msg}: {str(result)[:300]}')
    return result


class TestUnicode(Checks):
  """NAV-1: a JSON escape can decode to a lone surrogate, which no UTF-8 consumer (capnp, Params, json.dumps) can encode."""

  def test_lone_surrogate_is_refused_wherever_it_hides(self):
    bare = {'v': 1, 'id': 'dest-1', 'destination': {'lat': 32.71, 'lon': -117.1, 'name': 'Home'}}
    route = app_doc([(0, 300), (90, 200)], destination={'lat': 32.71, 'lon': -117.1, 'name': 'Home'}, parent='route-0')
    cases = {
      'bare destination id': surrogate(bare, lambda d, s: d.update(id=s)),
      'bare destination name': surrogate(bare, lambda d, s: d['destination'].update(name=s)),
      'cancel id': surrogate({'v': 1, 'cancel': True, 'id': 'x'}, lambda d, s: d.update(id=s)),
      'route id': surrogate(route, lambda d, s: d.update(id=s)),
      'parent': surrogate(route, lambda d, s: d.update(parent=s)),
      'destination name': surrogate(route, lambda d, s: d['destination'].update(name=s)),
      'road': surrogate(route, lambda d, s: d['route']['steps'][1].update(road=s)),
      'spoken': surrogate(route, lambda d, s: d['route']['steps'][1].update(spoken=s)),
      'exit': surrogate(route, lambda d, s: d['route']['steps'][1].update(exit=s)),
      'maneuver': surrogate(route, lambda d, s: d['route']['steps'][1].update(maneuver=s)),
      'unknown field': surrogate(route, lambda d, s: d.update(note=s)),
      'osrm name': surrogate(osm(), lambda d, s: d['osrm']['steps'][2].update(name=s)),
      'banner text': surrogate(plano(), lambda d, s: d['osrm']['steps'][1]['bannerInstructions'][0]['primary'].update(text=s)),
      'key': surrogate(route, lambda d, s: d.update({s: 1})),
    }
    for name, raw in cases.items():
      with self.subTest(name):
        self.assertCause(raw, route_doc.FORMAT, name)
    # The same escape outside gz was already refused, through the size measure.
    self.assertCause('{"v":1,"id":"\\ud800","destination":{"lat":1,"lon":2}}', route_doc.FORMAT)

  def test_every_accepted_string_encodes(self):
    # What parse() accepts reaches capnp Text (intent routeId, alert text) and the RawData0 log: both encode UTF-8.
    for raw in (gz(app_doc([(0, 300), (90, 200)], id='é-✓-𝄞')), {'v': 1, 'id': '𝄞', 'destination': {'lat': 1, 'lon': 2, 'name': '✓'}}):
      result = self.assertAccepted(raw, (RouteDoc, Control))
      intent_msg(Guidance(), route_id=result.id, state='idle', gps='ok', position_std=0., fault=False, fault_cause='', alerts=[],
                 request_seq=0).to_bytes()
      if isinstance(result, RouteDoc):
        outputs.raw_parts(result)


class TestLengthCaps(Checks):
  """NAV-2: one long id or name made every intent (and the status document) too large to send."""

  def test_id_and_parent(self):
    for at, ok in ((ID_MAX, True), (ID_MAX + 1, False)):
      value = 'i' * at
      docs = {
        'route id': app_doc([(0, 300), (90, 200)], id=value),
        'parent': app_doc([(0, 300), (90, 200)], parent=value),
        'osrm id': dict(osm(), id=value),
        'cancel id': {'v': 1, 'cancel': True, 'id': value},
        'bare destination id': {'v': 1, 'id': value, 'destination': {'lat': 1, 'lon': 2}},
        'bare destination parent': {'v': 1, 'id': 'd', 'parent': value, 'destination': {'lat': 1, 'lon': 2}},
      }
      for name, doc in docs.items():
        for label, raw in ((name, doc), (f'{name} in gz', gz(doc))):
          with self.subTest(label, length=at):
            if ok:
              self.assertAccepted(raw, (RouteDoc, Control), label)
            else:
              self.assertCause(raw, route_doc.FORMAT, label)
            self.assertEqual(not mini_schema.errors(doc, ROUTE_SCHEMA), ok, f'the schema agrees on {label}')

  def test_bare_destination_parent_reaches_the_link_capped(self):
    """A bare destination's parent is read as a route's is: a string of at most ID_MAX characters, valid Unicode, else the
    document is refused with format, so the link never logs or compares a 50,000-character parent (handshake rule 5)."""
    def bare(parent) -> dict:
      return {'v': 1, 'id': 'd', 'parent': parent, 'destination': {'lat': 32.87, 'lon': -117.21, 'name': 'Office'}}
    for raw in (bare('p' * ID_MAX), gz(bare('p' * ID_MAX)), json.dumps(bare('p' * ID_MAX)).encode()):
      prepared = prepare(raw)
      self.assertIsInstance(prepared.result, Control)
      self.assertEqual((prepared.result.kind, prepared.parent), (DESTINATION, 'p' * ID_MAX))
    refused = {
      'over the cap': bare('p' * 50_000),
      'over the cap in gz': gz(bare('p' * 50_000)),
      'over the cap as bytes': json.dumps(bare('p' * 50_000)).encode(),
      'not a string': bare(5),
      'a list': bare(['p']),
      'a lone surrogate': surrogate(bare('x'), lambda d, s: d.update(parent=s)),  # already refused on 52ce61b6d (the size measure)
    }
    for name, raw in refused.items():
      with self.subTest(name):
        prepared = prepare(raw)
        self.assertIsInstance(prepared.result, Reject, name)
        self.assertEqual(prepared.result.cause, route_doc.FORMAT, name)
        self.assertLessEqual(len(prepared.result.detail), route_doc.DETAIL_MAX)
        self.assertIsNone(prepared.parent)
    self.assertIsNotNone(parse(bare(None)).destination)  # no parent: a bare destination as before

  def test_names_roads_and_banner_texts(self):
    for at, ok in ((NAME_MAX, True), (NAME_MAX + 1, False)):
      value = 'n' * at

      def banner_text(key, value=value):
        def edit(d):
          banner = d['osrm']['steps'][1]['bannerInstructions'][1]
          if key == 'component':
            banner['sub']['components'][0]['text'] = value
          else:
            banner.setdefault(key, {'text': ''})['text'] = value
        return edit

      docs = {
        'destination name': app_doc([(0, 300), (90, 200)], destination={'lat': 1, 'lon': 2, 'name': value}),
        'bare destination name': {'v': 1, 'id': 'd', 'destination': {'lat': 1, 'lon': 2, 'name': value}},
        'v1 road': app_doc([(0, 300), (90, 200)], extra=[{}, {'road': value}]),
        'osrm name': dict(osm(), osrm=dict(osm()['osrm'], steps=[dict(s, name=value) for s in osm()['osrm']['steps']])),
      }
      for key in ('primary', 'secondary', 'sub', 'component'):
        doc = plano()
        banner_text(key)(doc)
        docs[f'banner {key} text'] = doc
      for name, doc in docs.items():
        with self.subTest(name, length=at):
          raw = gz(doc) if 'osrm' in doc else doc
          if ok:
            self.assertAccepted(raw, (RouteDoc, Control), name)
          else:
            self.assertCause(raw, route_doc.FORMAT, name)
          self.assertEqual(not mini_schema.errors(doc, ROUTE_SCHEMA), ok, f'the schema agrees on {name}')

  def test_other_kept_strings(self):
    for at, ok in ((TEXT_MAX, True), (TEXT_MAX + 1, False)):
      value = 's' * at
      docs = {key: app_doc([(0, 300), (90, 200)], extra=[{}, {key: value}]) for key in ('spoken', 'exit', 'maneuver')}
      docs['provider'] = app_doc([(0, 300), (90, 200)], provider=value)
      o = osm()
      o['osrm']['steps'][2]['maneuver']['instruction'] = value
      docs['osrm instruction'] = o
      for key, doc in docs.items():
        with self.subTest(key, length=at):
          if ok:
            self.assertAccepted(doc, msg=key)
          else:
            self.assertCause(doc, route_doc.FORMAT, key)

  def test_lane_counts(self):
    def lanes(n, k=1):
      return [{'ind': ['straight'] * k, 'valid': True} for _ in range(n)]
    for n, ok in ((LANES_MAX, True), (LANES_MAX + 1, False)):
      with self.subTest('v1 lanes', n=n):
        doc = app_doc([(0, 300), (90, 200)], extra=[{}, {'lanes': lanes(n)}])
        self.assertKind(doc, ok)
        self.assertEqual(not mini_schema.errors(doc, ROUTE_SCHEMA), ok)
      with self.subTest('v1 lane_count', n=n):
        self.assertKind(app_doc([(0, 300), (90, 200)], extra=[{}, {'lane_count': n}]), ok)
      with self.subTest('banner lane components', n=n):
        doc = plano()
        doc['osrm']['steps'][1]['bannerInstructions'][1]['sub']['components'] = [
          {'type': 'lane', 'text': '', 'active': False, 'directions': ['straight']}] * n
        self.assertKind(gz(doc), ok)
        self.assertEqual(not mini_schema.errors(doc, ROUTE_SCHEMA), ok)
    for k, ok in ((DIRECTIONS_MAX, True), (DIRECTIONS_MAX + 1, False)):
      with self.subTest('lane indications', k=k):
        self.assertKind(app_doc([(0, 300), (90, 200)], extra=[{}, {'lanes': lanes(2, k)}]), ok)
      with self.subTest('lane directions', k=k):
        doc = plano()
        doc['osrm']['steps'][1]['bannerInstructions'][1]['sub']['components'][0]['directions'] = ['left'] * k
        self.assertKind(gz(doc), ok)

  def test_intent_fits_with_any_alert_text(self):
    # One alert per event, each text as long as anything could make it, in four-byte characters.
    huge = '𝄞' * 100_000
    alerts = [Alert(event, huge, huge) for event in outputs.EVENTS]
    msg = intent_msg(Guidance(), route_id='𝄞' * ID_MAX, state='active', gps='ok', position_std=0., fault=True, fault_cause='msgSize',
                     alerts=alerts, request_seq=0)
    self.assertLessEqual(len(msg.to_bytes()), MAX_MSG_BYTES)
    text = msg.customReserved19.alerts[0].text1
    self.assertTrue(text.startswith('𝄞' * 100) and text.endswith('…'), 'a clipped alert says so')
    # Every alert a legal document can produce goes out whole.
    longest = f'Resuming route to {"n" * NAME_MAX}'
    msg = intent_msg(Guidance(), route_id='r', state='active', gps='ok', position_std=0., fault=False, fault_cause='',
                     alerts=[Alert('tpNavPrompt', longest, longest)], request_seq=0)
    self.assertEqual(msg.customReserved19.alerts[0].text1, longest)
    self.assertEqual(msg.customReserved19.alerts[0].text2, longest)


class TestRouteLength(Checks):
  """NAV-4: a 167-byte document described tens of thousands of km, and Position samples the route every 5 m."""

  def test_route_length_cap(self):
    a, b = (0.0, -179.0), (0.0, 179.0)  # 358 deg of longitude at the equator, about 39,800 km
    for laps in (1, 2):
      steps = [{'line': encode_polyline([a, b] if k % 2 == 0 else [b, a]), 'turn': 'Ahead' if k == 0 else 'Left', 'road': ''}
               for k in range(laps)]
      with self.subTest(laps=laps):
        result = self.assertCause({'v': 1, 'id': 'long', 'provider': 'valhalla_osrm', 'route': {'steps': steps}}, route_doc.FORMAT)
        self.assertIn('km', result.detail)

  def test_cap_is_at_2000_km(self):
    for km, ok in ((1990, True), (2010, False)):
      degrees = km * 1000 / METERS_PER_DEGREE  # along the equator
      line = encode_polyline([(0., 0.), (0., degrees / 2), (0., degrees)])
      doc = {'v': 1, 'id': 'r', 'provider': 'valhalla_osrm', 'route': {'steps': [{'line': line, 'turn': 'Ahead', 'road': ''}]}}
      with self.subTest(km=km):
        self.assertKind(doc, ok)


class TestPointCap(Checks):
  """NAV-3: a few hundred gz bytes inflate to tens of thousands of points, and every point costs the parse worker time."""

  def test_points_per_document(self):
    for n, ok in ((POINTS_MAX, True), (POINTS_MAX + 1, False)):
      half = n // 2
      lat, lon = ORIGIN
      first = encode_polyline([(lat + i * 1e-5, lon) for i in range(half)], 6)
      second = encode_polyline([(lat + (half + i) * 1e-5, lon) for i in range(n - half)], 6)  # 1.1 m on from step 1's end
      doc = {'v': 1, 'id': 'many', 'provider': 'valhalla_osrm', 'precision': 6,
             'route': {'steps': [{'line': first, 'turn': 'Ahead', 'road': ''}, {'line': second, 'turn': 'Ahead', 'road': ''}]}}
      with self.subTest(n=n):
        if ok:
          self.assertAccepted(gz(doc))
        else:
          self.assertCause(gz(doc), route_doc.SIZE)

  def test_osrm_points_are_counted_before_intersections_are_searched(self):
    lat, lon = ORIGIN
    coordinates = [[lon, lat + i * 1e-6] for i in range(POINTS_MAX + 5)]
    end = coordinates[-1]
    steps = [{'geometry': {'type': 'LineString', 'coordinates': coordinates}, 'maneuver': {'type': 'depart'},
              'intersections': [{'location': end}] * 50},
             {'geometry': {'type': 'LineString', 'coordinates': [end, [end[0] + 3e-4, end[1]]]}, 'maneuver': {'type': 'turn', 'modifier': 'right'}}]
    with mock.patch.object(adapters, 'openings_before', wraps=adapters.openings_before) as search:
      self.assertCause(gz({'v': 1, 'id': 'b', 'provider': 'valhalla_osrm', 'osrm': {'steps': steps}}), route_doc.SIZE)
    search.assert_not_called()

  def test_intersections_per_document(self):
    o = osm()
    steps = o['osrm']['steps']
    location = steps[2]['intersections'][0]['location']
    for n, ok in ((INTERSECTIONS_MAX, True), (INTERSECTIONS_MAX + 1, False)):
      with self.subTest(n=n):
        listed = sum(len(s.get('intersections', [])) for s in steps if s is not steps[2])
        steps[2]['intersections'] = [{'location': location}] * (n - listed)
        if ok:
          self.assertAccepted(gz(o))
        else:
          self.assertCause(gz(o), route_doc.SIZE)

  def test_simplify_work_is_n_log_n(self):
    n = 8001
    path = zigzag(n)
    work = []
    real = outputs._segment_distance
    with mock.patch.object(outputs, '_segment_distance', side_effect=lambda p, a, b: (work.append(len(p)), real(p, a, b))[1]):
      keep = simplify(path)
    self.assertLessEqual(sum(work), 20 * n * math.log2(n), f'{sum(work):,} point-distance evaluations for {n} points')
    xy = local_meters(path, path[0])
    for a, b in itertools.pairwise(keep):
      if b - a > 1:
        self.assertLessEqual(float(outputs._segment_distance(xy[a + 1:b], xy[a], xy[b]).max()), outputs.SIMPLIFY_M)

  def test_simplify_keeps_its_output_on_road_lines(self):
    paths = [parse(raw).path for raw in (APP_V0.read_bytes(), DEMO_OSM.read_bytes(), gz(PLANO.read_bytes()))]
    paths += [wander(n, seed) for n, seed in ((50, 1), (500, 2), (2000, 3), (5000, 4))]
    paths += [wander(3000, 5, step=2., turn_sd=1.)]
    for i, path in enumerate(paths):
      with self.subTest(i=i, n=len(path)):
        np.testing.assert_array_equal(simplify(path), reference_simplify(path))

  def test_simplify_stays_within_tolerance(self):
    # Where the work budget runs out, the rest is split in the middle: still every dropped point within tolerance.
    rng = np.random.default_rng(7)
    xs = np.linspace(0, 1, 6000)
    lat, lon = ORIGIN
    convex = np.column_stack([lon + xs * 0.05, lat + np.expm1(xs * 12) / np.expm1(12) * 0.05])  # flat, then ever steeper
    noisy = zigzag(6000) + rng.normal(0, 2e-6, (6000, 2))
    for name, path in (('convex', convex), ('noisy zigzag', noisy)):
      keep = simplify(path)
      xy = local_meters(path, path[0])
      for a, b in itertools.pairwise(keep):
        if b - a > 1:
          worst = float(outputs._segment_distance(xy[a + 1:b], xy[a], xy[b]).max())
          self.assertLessEqual(worst, outputs.SIMPLIFY_M + 1e-9, f'{name}: points {a}..{b}')


class TestBanners(Checks):
  """NAV-8: banner shapes the schema allowed made every navInstruction build raise, with no fault and no alert."""

  BROKEN = {
    'primary.text int': lambda b: b['primary'].__setitem__('text', 5),
    'primary.text list': lambda b: b['primary'].__setitem__('text', ['x']),
    'primary.text 0': lambda b: b['primary'].__setitem__('text', 0),
    'primary.text false': lambda b: b['primary'].__setitem__('text', False),
    'primary.type int': lambda b: b['primary'].__setitem__('type', 1),
    'secondary list': lambda b: b.__setitem__('secondary', ['x']),
    'secondary str': lambda b: b.__setitem__('secondary', 'x'),
    'secondary.text int': lambda b: b.__setitem__('secondary', {'text': 7}),
    'sub str': lambda b: b.__setitem__('sub', 'lanes'),
    'sub.components dict': lambda b: b.__setitem__('sub', {'components': {'a': 1}}),
    'component str': lambda b: b.__setitem__('sub', {'components': ['lane']}),
    'component type int': lambda b: b.__setitem__('sub', {'components': [{'type': 3, 'directions': ['left']}]}),
    'directions int': lambda b: b.__setitem__('sub', {'components': [{'type': 'lane', 'directions': 5}]}),
    'direction int': lambda b: b.__setitem__('sub', {'components': [{'type': 'lane', 'directions': [5]}]}),
    'active_direction int': lambda b: b.__setitem__('sub', {'components': [{'type': 'lane', 'directions': ['left'], 'active_direction': 3}]}),
    'active str': lambda b: b.__setitem__('sub', {'components': [{'type': 'lane', 'directions': ['left'], 'active': 'yes'}]}),
    'distance null': lambda b: b.__setitem__('distanceAlongGeometry', None),
    'distance missing': lambda b: b.pop('distanceAlongGeometry'),
    'distance negative': lambda b: b.__setitem__('distanceAlongGeometry', -1),
    'primary missing': lambda b: b.pop('primary'),
  }
  FINE = {
    'secondary null': lambda b: b.__setitem__('secondary', None),
    'secondary text': lambda b: b.__setitem__('secondary', {'text': 'toward Dallas', 'components': [{'type': 'text', 'text': 'toward'}]}),
    'sub null': lambda b: b.__setitem__('sub', None),
    'sub without components': lambda b: b.__setitem__('sub', {'text': ''}),
    'component without type or directions': lambda b: b.__setitem__('sub', {'components': [{'text': 'x'}]}),
    'active_direction null': lambda b: b.__setitem__('sub', {'components': [{'type': 'lane', 'directions': ['left'], 'active_direction': None}]}),
    'primary without text': lambda b: b['primary'].pop('text'),
    'unknown keys': lambda b: b.update(extra={'deep': [1, {'x': None}]}),
  }

  def test_broken_banners_are_refused_by_parse_and_schema(self):
    for name, edit in self.BROKEN.items():
      with self.subTest(name):
        doc = with_banner(edit)
        self.assertCause(gz(doc), route_doc.FORMAT, name)
        self.assertTrue(mini_schema.errors(doc, ROUTE_SCHEMA), f'the schema refuses {name}')

  def test_accepted_banners_never_break_nav_instruction(self):
    docs = {'plano': plano(), **{name: with_banner(edit) for name, edit in self.FINE.items()}}
    for name, doc in docs.items():
      with self.subTest(name):
        mini_schema.validate(doc, ROUTE_SCHEMA)
        route = self.assertAccepted(gz(doc), msg=name)
        maneuvers = derive(route)
        for i in range(1, len(maneuvers)):
          for ahead in (-20., 0., 50., 400., 5000.):
            nav_instruction_msg(route, maneuvers, maneuvers[i].s - ahead, i, True, WITHHOLD_NOTHING).to_bytes()

  def test_banner_fields_reads_the_kept_banner(self):
    route = self.assertAccepted(gz(plano()))
    banners = route.steps[1].banners
    self.assertEqual([b['distanceAlongGeometry'] for b in banners], [4497.0, 400.0])
    fields = banner_fields(banners, 100.)
    self.assertEqual((fields['showFull'], fields['maneuverPrimaryText']), (True, 'West Spring Creek Parkway'))
    self.assertEqual([lane['directions'] for lane in fields['lanes']], [['left'], ['left', 'straight'], ['straight'], ['right']])
    self.assertEqual([lane.get('activeDirection') for lane in fields['lanes']], ['left', 'left', None, None])


class TestNeverRaises(Checks):
  """NAV-13: parse() returns a Reject for anything, as the contract says, so status never carries the undocumented 'error'."""

  def test_deep_nesting(self):
    self.assertCause('[' * 30_000 + ']' * 30_000, route_doc.FORMAT)
    self.assertCause(b'{"v":1,"x":' + b'[' * 100_000 + b']' * 100_000 + b'}', route_doc.FORMAT)
    self.assertCause(raw_gz('{"v":1,"id":"deep","x":' + '[' * 100_000 + ']' * 100_000 + '}'), route_doc.FORMAT)
    self.assertCause(raw_gz('{"v":1,"id":"deep","x":' + '{"a":' * 50_000 + '1' + '}' * 50_000 + '}'), route_doc.FORMAT)

  def test_integers_too_large_for_a_float(self):
    big = 10 ** 400  # under Python's 4,300-digit limit, so json.loads makes it an int
    route = app_doc([(0, 300), (90, 200)])
    cases = {
      'destination lat': dict(route, destination={'lat': big, 'lon': 0}),
      'bare destination lon': {'v': 1, 'id': 'd', 'destination': {'lat': 0, 'lon': big}},
      'step meters': app_doc([(0, 300), (90, 200)], extra=[{'meters': big}]),
      'step seconds': app_doc([(0, 300), (90, 200)], extra=[{'seconds': big}]),
      'route meters': dict(route, route=dict(route['route'], meters=big)),
      'origin heading': dict(route, origin={'lat': 1, 'lon': 1, 'heading': big}),
      'opening m_before': app_doc([(0, 300), (90, 200)], extra=[{}, {'junction': {'openings': [{'m_before': big, 'side': 'left'}]}}]),
    }
    o = osm()
    o['osrm']['steps'][2]['intersections'][0]['location'] = [big, 1]
    cases['intersection location'] = o
    o = osm()
    o['osrm']['steps'][2]['intersections'][0]['bearings'][0] = big
    cases['bearing'] = o
    o = osm()
    o['osrm']['steps'][2]['duration'] = big
    cases['duration'] = o
    p = plano()
    p['osrm']['steps'][1]['bannerInstructions'][0]['distanceAlongGeometry'] = big
    cases['banner distance'] = gz(p)
    for name, raw in cases.items():
      with self.subTest(name):
        self.assertCause(raw, route_doc.FORMAT, name)
    o = osm()
    o['osrm']['steps'][2]['geometry']['coordinates'][3] = [big, 1]
    self.assertCause(o, route_doc.POLYLINE, 'a coordinate is part of a line')

  def test_memory_error_is_a_reject(self):
    with mock.patch.object(route_doc, '_body', side_effect=MemoryError()):
      self.assertCause(app_doc([(0, 300), (90, 200)]), route_doc.FORMAT)

  def test_detail_stays_short(self):
    result = self.assertCause(dict(app_doc([(0, 300), (90, 200)]), v='v' * 20_000), route_doc.VERSION)
    self.assertLessEqual(len(result.detail), 300)
    result = self.assertCause(app_doc([(0, 300), (90, 200)], turns=['Ahead', 'x' * 500]), route_doc.FORMAT)
    self.assertLessEqual(len(result.detail), 300)


class TestNumbers(Checks):
  """NAV-17: coordinates are JSON numbers; '32.71' and true are not."""

  def test_destination_coordinates(self):
    for lat, lon in (('32.71', '-117.1'), (True, False), ('1e1', 2), (1, None)):
      with self.subTest(lat=lat, lon=lon):
        self.assertCause({'v': 1, 'id': 'd', 'destination': {'lat': lat, 'lon': lon}}, route_doc.FORMAT)
        self.assertCause(app_doc([(0, 300), (90, 200)], destination={'lat': lat, 'lon': lon}), route_doc.FORMAT)
    self.assertAccepted({'v': 1, 'id': 'd', 'destination': {'lat': 32, 'lon': -117.1}}, Control)

  def test_line_and_location_coordinates(self):
    o = osm()
    o['osrm']['steps'][2]['geometry']['coordinates'][3] = ['-117.2', '32.8']
    self.assertCause(o, route_doc.POLYLINE)
    o = osm()
    o['osrm']['steps'][2]['geometry']['coordinates'][3] = [True, 1]
    self.assertCause(o, route_doc.POLYLINE)
    o = osm()
    o['osrm']['steps'][2]['intersections'][0]['location'] = ['-117.2', '32.8']
    self.assertCause(o, route_doc.FORMAT)
    for points in ([('1', '2'), (3, 4)], [(True, 2), (3, 4)], [(1, 2), (3, False)]):
      with self.subTest(points=points), self.assertRaises(PolylineError):
        checked_points(points)
    self.assertEqual(checked_points([(1, 2), (3.5, np.float64(4))]).tolist(), [[1., 2.], [3.5, 4.]])


class TestTopId(unittest.TestCase):
  def test_only_ids_parse_would_take(self):
    # link.py names a refused document in status by its top-level id; that must not echo what parse() refused.
    self.assertEqual(route_doc.top_id(json.dumps({'v': 1, 'id': 'r-1', 'x': 1})), 'r-1')
    self.assertEqual(route_doc.top_id({'v': 1, 'id': 'r-1'}), 'r-1')
    for raw in ({'v': 1, 'id': 'i' * (ID_MAX + 1)}, '{"v":1,"id":"\\ud800"}', '[' * 30_000 + ']' * 30_000, b'\xff', b'{"v":1,', {'id': 7},
                gz({'v': 1, 'id': 'inner'}), None, 5):
      with self.subTest(raw=str(raw)[:40]):
        self.assertIsNone(route_doc.top_id(raw))


class TestControls(Checks):
  def test_controls_still_parse(self):
    self.assertEqual(self.assertAccepted({'v': 1, 'cancel': True, 'id': 'r'}, Control).kind, CANCEL)
    self.assertEqual(self.assertAccepted(gz({'v': 1, 'id': 'd', 'destination': {'lat': 1, 'lon': 2}}), Control).kind, DESTINATION)


if __name__ == '__main__':
  unittest.main()
