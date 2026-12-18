"""The phone's route document (`TurnPilotRoute`): parse(raw, pose) -> RouteDoc | Control | Reject.

parse() reads the five shapes in CONTRACT.md (v0, the v1 envelope, osrm passthrough, gz wrapper, control documents) and never
raises: every malformed input becomes a Reject with a cause. Parsing is provider-agnostic. The provider gate, expiry, abandoned
ids and the reroute handshake need navd's state, so navd and link.py issue those causes.

Pure Python plus numpy, so navd can parse in a worker thread: no cereal, Params or msgq.
"""
import base64
import binascii
import hashlib
import json
import math
import zlib
from dataclasses import dataclass

import numpy as np

from openpilot.selfdrive.navigation.route import cumulative_distance, local_meters
from openpilot.turnpilot.nav.adapters import (NAME_MAX, TEXT_MAX, FormatError, PolylineError, Step, TooLarge, app_steps, checked_points,
                                              encode_polyline, finite, osrm_steps, synthesize_banners)

VERSIONS = (0, 1)
MAX_DOC_BYTES = 60_000  # every document, gz wrapper included; one BLE message carries at most 65,518 bytes of JSON
MAX_GZ_BYTES = 1_000_000  # decompressed size of a gz document
MAX_JOIN_GAP = 15.  # m from one step's last point to the next step's first
SHARED_VERTEX = 0.5  # m: a next step starting this close to the last point shares that vertex (RoutePlan.kt MIN_GAP)
LENGTH_TOLERANCE = 0.05  # a step's geometry is within 5% of its stated meters
LENGTH_FLOOR = 5.  # m: and within this, so rounded meters on a short step do not reject a good route
MIN_ROUTE_LENGTH = 1.  # m
MAX_ROUTE_LENGTH = 2_000_000.  # m: Position samples the route every 5 m, so a route's length is memory on navd's main thread
ID_MAX = 128  # characters of an id or a parent: an id rides in every intent message and the status document
DETAIL_MAX = 200  # characters of a reject's detail, which is logged
NEAR_CAR_MIN = 50.  # m: onroad, the car lies within max(50 m, 10 s x v) of the route
NEAR_CAR_SECONDS = 10.
HEADING_SPEED_MIN = 3.  # m/s: below this the car's bearing is not trusted
STARTS_BEHIND_ANGLE = 90.  # deg between the car's heading and the route where it joins it
# m: where the route passes the car's spot more than once (a road driven out and back, or twice), every spot on it within
# this of the car's nearest, and as near the car to within this, counts as where the car may join it, and its heading picks
# among them (review3 L2)
START_TIE_M = 5.
START_TIE_DEG = 45.  # where the route passes the car's spot more than once, the first pass this close to the heading wins

PROVIDERS = ('valhalla_osrm', 'google_routes_v2', 'sim', 'fixture_osm', 'fixture_google')
UNKNOWN_PROVIDER = 'unknown'  # every v0 document, and a v1 document that names none
PRECISIONS = (5, 6)
DEFAULT_PRECISION = {'v1': 5, 'osrm': 6}  # the companion's decodeLine is 1e5; Valhalla's default shape is polyline6

# Reject causes (section 3.2). parse() issues the first eight. navd and link.py issue the last four, which need their state.
VERSION = 'version'
SIZE = 'size'
FORMAT = 'format'
POLYLINE = 'polyline'
GAP = 'gap'
EMPTY = 'empty'
FAR_FROM_CAR = 'farFromCar'
STARTS_BEHIND = 'startsBehind'
STALE = 'stale'
ABANDONED = 'abandoned'
PROVIDER = 'provider'
NOT_PARENT = 'notParent'
CAUSES = (VERSION, SIZE, FORMAT, POLYLINE, GAP, EMPTY, FAR_FROM_CAR, STARTS_BEHIND, STALE, ABANDONED, PROVIDER, NOT_PARENT)
REJECT_TEXT = {
  VERSION: 'Route format too new: update TurnPilot',
  PROVIDER: 'Route source not allowed for driving: send an OSM route',
}

CANCEL = 'cancel'
DESTINATION = 'destination'


@dataclass(frozen=True)
class Reject:
  cause: str
  detail: str = ''

  def __post_init__(self):
    if self.cause not in CAUSES:
      raise ValueError(f'unknown reject cause {self.cause!r}')

  @property
  def text(self) -> str:
    """The tpNavSkip alert text."""
    return REJECT_TEXT.get(self.cause, f'Route rejected: {self.cause}')


@dataclass(frozen=True)
class Pose:
  lat: float
  lon: float
  bearing: float | None = None  # deg, None when unknown
  speed: float = 0.  # m/s


@dataclass(frozen=True)
class Destination:
  lat: float
  lon: float
  name: str | None = None


@dataclass(frozen=True)
class Origin:
  lat: float
  lon: float
  heading: float | None = None


@dataclass(frozen=True)
class Control:
  """A cancel ({"v":1,"cancel":true,"id"}) or a bare destination ({"v":1,"id","destination"} with no route)."""
  kind: str  # CANCEL or DESTINATION
  id: str | None
  destination: Destination | None = None
  size: int = 0
  gz: bool = False


@dataclass(eq=False)
class RouteDoc:
  id: str
  shape: str  # 'v0', 'v1' or 'osrm'
  version: int
  provider: str
  steps: list[Step]
  destination: Destination
  path: np.ndarray  # (n, 2) longitude, latitude: every step joined, shared vertices once
  path_s: np.ndarray  # m along path at each point
  step_s: np.ndarray  # m along path at each step's first vertex, its maneuver point
  seconds: float
  meters: float
  size: int  # canonical bytes of the document as received (the gz wrapper's, for a gz document)
  gz: bool = False
  precision: int = 5
  origin: Origin | None = None
  seq: int | None = None
  answers: int | None = None
  parent: str | None = None
  created_ms: int | None = None
  start_s: float = 0.  # m along path where progress starts: the car's projection when parse() had a pose

  @property
  def length(self) -> float:
    return float(self.path_s[-1])

  def compact(self) -> dict:
    """The step model as a v1 route document with polyline6 lines. parse() reads it back to the same steps and maneuvers."""
    steps = []
    for step in self.steps:
      out = {'line': encode_polyline([(lat, lon) for lon, lat in step.points], 6), 'turn': step.turn, 'road': step.road,
             'seconds': round(step.seconds, 1), 'meters': round(step.meters, 1)}
      if step.spoken is not None:
        out['spoken'] = step.spoken
      if step.maneuver is not None:
        out['maneuver'] = step.maneuver
      if step.lanes:
        out['lanes'] = [{'ind': list(lane.indications), 'valid': lane.valid} for lane in step.lanes]
      if step.lane_count is not None:
        out['lane_count'] = step.lane_count
      if step.branches is not None or step.openings:
        out['junction'] = {k: v for k, v in (('branches', step.branches),
                                             ('openings', [{'m_before': o.m_before, 'side': o.side} for o in step.openings])) if v}
      out.update({k: v for k, v in (('oneway', step.oneway), ('divided', step.divided), ('exit', step.exit)) if v is not None})
      if step.manual:
        out['manual'] = True
      if step.curb_side != 'right':
        out['driving_side'] = step.curb_side
      steps.append(out)
    doc = {'v': 1, 'id': self.id, 'provider': self.provider, 'precision': 6,
           'destination': {'lat': self.destination.lat, 'lon': self.destination.lon, 'name': self.destination.name},
           'route': {'seconds': round(self.seconds, 1), 'meters': round(self.meters, 1), 'steps': steps}}
    doc.update({k: v for k, v in (('seq', self.seq), ('answers', self.answers), ('parent', self.parent)) if v is not None})
    return doc


class _Refused(Exception):
  def __init__(self, cause: str, detail: str):
    super().__init__(detail)
    self.reject = Reject(cause, detail)


def doc_size(doc: object) -> int:
  """The contract's size measure: UTF-8 bytes of the compact JSON, never the stored bytes (Params re-serializes)."""
  return len(json.dumps(doc, separators=(',', ':'), ensure_ascii=False).encode('utf-8'))


def v0_id(lines: list[str]) -> str:
  """'v0-' plus the first 16 hex digits of SHA-1 over every step's line joined with newlines. The phone computes the same."""
  return 'v0-' + hashlib.sha1('\n'.join(lines).encode('utf-8')).hexdigest()[:16]


def _content_id(doc: dict) -> str:
  """The id of a v1 document that carries none: 'v1-' plus 16 hex digits of SHA-1 over its canonical JSON."""
  return 'v1-' + hashlib.sha1(json.dumps(doc, separators=(',', ':'), ensure_ascii=False).encode('utf-8')).hexdigest()[:16]


def top_id(raw: bytes | str | dict) -> str | None:
  """The top-level id of a document parse() refused, so status can name it: only an id parse() itself would take (a string
  of 1 to ID_MAX characters, valid Unicode), else None. Never raises, whatever the document holds."""
  try:
    doc = _load(raw)
    value = doc.get('id') if isinstance(doc, dict) else None
    if isinstance(value, str) and 0 < len(value) <= ID_MAX:
      value.encode('utf-8')
      return value
  except (_Refused, ValueError, RecursionError, MemoryError):  # UnicodeEncodeError is a ValueError
    pass
  return None


def parse(raw: bytes | str | dict, pose: Pose | None = None) -> RouteDoc | Control | Reject:
  """A route, a control document, or the reason the document was refused. With a pose (onroad), the car must lie near the route."""
  try:
    doc = _load(raw)
    if not isinstance(doc, dict):
      raise _Refused(FORMAT, 'the document is not a JSON object')
    size = _encoded_size(doc, 'the document')
    if size > MAX_DOC_BYTES:
      raise _Refused(SIZE, f'{size} bytes, at most {MAX_DOC_BYTES}')
    if 'gz' in doc:
      if _version(doc) != 1:
        raise _Refused(FORMAT, 'gz without "v": 1')
      return _body(_gunzip(doc['gz']), pose, size, gz=True)
    return _body(doc, pose, size, gz=False)
  except _Refused as e:
    return _clipped(e.reject.cause, e.reject.detail)
  except FormatError as e:
    return _clipped(FORMAT, str(e))
  except PolylineError as e:
    return _clipped(POLYLINE, str(e))
  except TooLarge as e:
    return _clipped(SIZE, str(e))
  except (TypeError, ValueError, KeyError, IndexError, AttributeError, ArithmeticError, RecursionError, MemoryError) as e:
    # ArithmeticError: an integer too large for a float. RecursionError: nesting deeper than json and its encoder go.
    return _clipped(FORMAT, f'{type(e).__name__}: {e}')


def _clipped(cause: str, detail: str) -> Reject:
  """A reject whose detail, which can echo a value from the document, stays one short log line."""
  return Reject(cause, detail if len(detail) <= DETAIL_MAX else detail[:DETAIL_MAX - 1] + '…')


def _encoded_size(doc: dict, what: str) -> int:
  """doc_size, refusing a document with a string that is not valid Unicode: a JSON escape can decode to a lone surrogate,
  which no consumer (capnp Text, Params, the RawData0 log) can encode."""
  try:
    return doc_size(doc)
  except UnicodeEncodeError as e:
    raise _Refused(FORMAT, f'{what} holds a string that is not valid Unicode (a lone surrogate)') from e


def _no_constants(name: str):
  raise ValueError(f'{name} is not JSON')


def _load(raw: bytes | str | dict) -> object:
  if isinstance(raw, (bytes, bytearray, memoryview)):
    try:
      raw = bytes(raw).decode('utf-8')
    except UnicodeDecodeError as e:
      raise _Refused(FORMAT, f'not UTF-8: {e}') from e
  if isinstance(raw, str):
    try:
      return json.loads(raw, parse_constant=_no_constants)
    except ValueError as e:
      raise _Refused(FORMAT, f'not JSON: {e}') from e
  return raw


def _version(doc: dict) -> int:
  v = doc.get('v', 0)
  if isinstance(v, bool) or not isinstance(v, int) or v not in VERSIONS:
    raise _Refused(VERSION, f'v is {v!r}; this car reads {VERSIONS[0]} to {VERSIONS[-1]}')
  return v


def _gunzip(text: object) -> dict:
  if not isinstance(text, str):
    raise _Refused(FORMAT, 'gz is not a string')
  try:
    data = base64.b64decode(text, validate=True)
  except (binascii.Error, ValueError) as e:
    raise _Refused(FORMAT, f'gz is not base64: {e}') from e
  inflater = zlib.decompressobj(wbits=16 + zlib.MAX_WBITS)
  try:
    out = inflater.decompress(data, MAX_GZ_BYTES + 1)
  except zlib.error as e:
    raise _Refused(FORMAT, f'gz is not gzip: {e}') from e
  if len(out) > MAX_GZ_BYTES or inflater.unconsumed_tail:
    raise _Refused(SIZE, f'gz decompresses to more than {MAX_GZ_BYTES} bytes')
  if not inflater.eof:
    raise _Refused(FORMAT, 'gz stream is truncated')
  inner = _load(out)
  if not isinstance(inner, dict):
    raise _Refused(FORMAT, 'the gz document is not a JSON object')
  if 'gz' in inner:
    raise _Refused(FORMAT, 'a gz document inside a gz document')
  _encoded_size(inner, 'the gz document')
  return inner


def _body(doc: dict, pose: Pose | None, size: int, gz: bool) -> RouteDoc | Control:
  version = _version(doc)
  if version == 0:
    if 'steps' not in doc:
      if any(key in doc for key in ('route', 'osrm', 'cancel', 'destination')):
        raise _Refused(FORMAT, 'v1 fields without "v": 1')
      raise _Refused(EMPTY, 'no steps')
    return _route(doc, 'v0', doc['steps'], doc, pose, size, gz)
  if doc.get('cancel') is True:
    return Control(CANCEL, _id(doc), None, size, gz)
  if 'route' in doc:
    route = doc['route']
    if not isinstance(route, dict):
      raise _Refused(FORMAT, 'route is not an object')
    return _route(doc, 'v1', route.get('steps'), route, pose, size, gz)
  if 'osrm' in doc:
    osrm = doc['osrm']
    if not isinstance(osrm, dict):
      raise _Refused(FORMAT, 'osrm is not an object')
    return _route(doc, 'osrm', osrm.get('steps'), {}, pose, size, gz)
  if 'destination' in doc:
    _optional_text(doc, 'parent', ID_MAX)  # read by the link (handshake rule 5), capped as a route's is
    return Control(DESTINATION, _id(doc), _destination(doc['destination']), size, gz)
  raise _Refused(EMPTY, 'no route, osrm, cancel or destination')


def _route(doc: dict, shape: str, raw_steps: object, totals: dict, pose: Pose | None, size: int, gz: bool) -> RouteDoc:
  if raw_steps is None or raw_steps == []:
    raise _Refused(EMPTY, 'no steps')
  precision = 5 if shape == 'v0' else doc.get('precision', DEFAULT_PRECISION[shape])
  if isinstance(precision, bool) or not isinstance(precision, int) or precision not in PRECISIONS:
    raise _Refused(FORMAT, f'precision {precision!r} is not 5 or 6')
  steps = osrm_steps(raw_steps, precision) if shape == 'osrm' else app_steps(raw_steps, precision)
  _check_lengths(steps, _total(totals, 'meters'))
  path, path_s, step_s = _join(steps)
  if path_s[-1] < MIN_ROUTE_LENGTH:
    raise _Refused(EMPTY, f'the route is {path_s[-1]:.1f} m long')

  last = path[-1]
  destination = _destination(doc['destination']) if shape != 'v0' and doc.get('destination') is not None \
    else Destination(float(last[1]), float(last[0]))
  synthesize_banners(steps, destination.name)
  route = RouteDoc(
    id=v0_id([s['line'] for s in raw_steps]) if shape == 'v0' else _id(doc) or _content_id(doc),
    shape=shape, version=0 if shape == 'v0' else 1, provider=UNKNOWN_PROVIDER if shape == 'v0' else _provider(doc),
    steps=steps, destination=destination, path=path, path_s=path_s, step_s=step_s,
    seconds=_total(totals, 'seconds') or sum(s.seconds for s in steps), meters=_total(totals, 'meters') or sum(s.meters for s in steps),
    size=size, gz=gz, precision=precision, origin=None if shape == 'v0' else _origin(doc.get('origin')),
    seq=_count(doc, 'seq'), answers=_count(doc, 'answers'), parent=_optional_text(doc, 'parent', ID_MAX),
    created_ms=_count(doc, 'created_ms'))
  if pose is not None:
    route.start_s = _start(route, pose)
  return route


def _join(steps: list[Step]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """One path through every step, the meters along it, and the meters at each step's first vertex."""
  points: list[np.ndarray] = []
  starts = []
  for i, step in enumerate(steps):
    first = step.points[0]
    if points:
      gap = float(np.linalg.norm(local_meters(first, points[-1])))
      if gap > MAX_JOIN_GAP:
        raise _Refused(GAP, f'step {i} starts {gap:.1f} m from the end of step {i - 1}')
      if gap <= SHARED_VERTEX:
        starts.append(len(points) - 1)
        first = None
    if first is not None:
      starts.append(len(points))
    for point in step.points if first is not None else step.points[1:]:
      if not points or np.any(point != points[-1]):
        points.append(point)
  path = np.array(points, dtype=np.float64).reshape((-1, 2))
  path_s = cumulative_distance(path) if len(path) > 1 else np.zeros(1)
  return path, path_s, path_s[starts]


def _check_lengths(steps: list[Step], total: float | None) -> None:
  for i, step in enumerate(steps):
    if abs(step.length - step.meters) > max(LENGTH_TOLERANCE * step.meters, LENGTH_FLOOR):
      raise _Refused(POLYLINE, f'step {i} line is {step.length:.1f} m, the step says {step.meters:.1f} m')
  length = sum(step.length for step in steps)
  if length > MAX_ROUTE_LENGTH:
    raise _Refused(FORMAT, f'the lines add up to {length / 1000:,.0f} km, at most {MAX_ROUTE_LENGTH / 1000:,.0f} km')
  if total is not None and abs(length - total) > max(LENGTH_TOLERANCE * total, LENGTH_FLOOR):
    raise _Refused(POLYLINE, f'the lines add up to {length:.1f} m, the route says {total:.1f} m')


def _start(route: RouteDoc, pose: Pose, window: tuple[float, float] | None = None) -> float:
  """Route meters at the car's projection. The car must lie near the route and, when moving, point along it. Where the route
  passes the car's spot more than once, within START_TIE_M of the nearest (a road out and back, the same street twice, or a
  loop back through the car's crossing), the car's heading picks the pass: the first, in route order, within START_TIE_DEG
  of it, else the first along it at all (review4 F5: a crossing pass 70 deg off beat a later one 20 deg off). Spots on the
  route more than START_TIE_M
  apart are never a choice: a car off the route's end, near two of its segments, joins the nearest as before. A window
  (lo, hi) keeps to the segments that reach into those route meters (link.carried_start)."""
  for value, name in ((pose.lat, 'lat'), (pose.lon, 'lon'), (pose.speed, 'speed'), (pose.bearing or 0., 'bearing')):
    if not math.isfinite(value):
      raise _Refused(FORMAT, f'pose {name} is not finite')
  local = local_meters(route.path, (pose.lon, pose.lat))
  if len(local) < 2:
    raise _Refused(EMPTY, 'the route has one point')
  starts, ends, s = local[:-1], local[1:], route.path_s
  # nearest_segment's own arithmetic, for every segment
  ab, point = ends - starts, np.zeros(2)
  t = np.clip(((point - starts) * ab).sum(axis=1) / np.maximum((ab * ab).sum(axis=1), 1e-12), 0, 1)
  feet = starts + t[:, None] * ab
  d = np.linalg.norm(feet - point, axis=1)
  if window is not None:
    d = np.where((s[1:] < window[0]) | (s[:-1] > window[1]), np.inf, d)
    if not np.isfinite(d).any():
      raise _Refused(FAR_FROM_CAR, f'no part of the route between {window[0]:.0f} m and {window[1]:.0f} m')
  segment = int(d.argmin())
  lateral = float(d[segment])
  reach = max(NEAR_CAR_MIN, NEAR_CAR_SECONDS * pose.speed)
  if lateral > reach:
    raise _Refused(FAR_FROM_CAR, f'the car is {lateral:.0f} m from the route, at most {reach:.0f} m')
  if pose.bearing is not None and pose.speed >= HEADING_SPEED_MIN:
    tangent = np.degrees(np.arctan2(ab[:, 0], ab[:, 1]))
    off = np.abs((pose.bearing - tangent + 180) % 360 - 180)
    near = np.flatnonzero((d <= min(lateral + START_TIE_M, reach)) & (np.linalg.norm(feet - feet[segment], axis=1) <= START_TIE_M))
    # each pass is a run of consecutive segments, and its segments along the heading; the first pass well along it, else
    # the first along it at all, and its nearest such segment (one pass: its nearest segment along the heading, as before)
    passes = [run[off[run] <= STARTS_BEHIND_ANGLE] for run in np.split(near, np.flatnonzero(np.diff(near) > 1) + 1)]
    passes = [along for along in passes if len(along)]
    if not passes:
      raise _Refused(STARTS_BEHIND, f'the route runs {off[segment]:.0f} deg from the car\'s heading where the car joins it')
    along = next((along for along in passes if off[along].min() <= START_TIE_DEG), passes[0])
    segment = int(along[d[along].argmin()])
  return float(s[segment] + t[segment] * (s[segment + 1] - s[segment]))


def _id(doc: dict) -> str | None:
  value = doc.get('id')
  if value is not None and (not isinstance(value, str) or not value):
    raise _Refused(FORMAT, 'id is not a non-empty string')
  if value is not None and len(value) > ID_MAX:
    raise _Refused(FORMAT, f'id is {len(value)} characters, at most {ID_MAX}')
  return value


def _provider(doc: dict) -> str:
  value = doc.get('provider', UNKNOWN_PROVIDER)
  if not isinstance(value, str) or not value or len(value) > TEXT_MAX:
    raise _Refused(FORMAT, f'provider is not a non-empty string of at most {TEXT_MAX} characters')
  return value


def _count(doc: dict, key: str) -> int | None:
  value = doc.get(key)
  if value is not None and (isinstance(value, bool) or not isinstance(value, int) or value < 0):
    raise _Refused(FORMAT, f'{key} is not a non-negative integer')
  return value


def _optional_text(doc: dict, key: str, limit: int) -> str | None:
  value = doc.get(key)
  if value is not None and not isinstance(value, str):
    raise _Refused(FORMAT, f'{key} is not a string')
  if value is not None and len(value) > limit:
    raise _Refused(FORMAT, f'{key} is {len(value)} characters, at most {limit}')
  return value


def _total(totals: dict, key: str) -> float | None:
  value = totals.get(key)
  if value is None:
    return None
  number = finite(value)
  if number is None or number < 0:
    raise _Refused(FORMAT, f'{key} is not a non-negative number')
  return number


def _coordinate(obj: object, name: str) -> tuple[float, float]:
  if not isinstance(obj, dict):
    raise _Refused(FORMAT, f'{name} is not an object')
  try:
    lon, lat = checked_points([(obj.get('lon'), obj.get('lat'))] * 2)[0]
  except PolylineError as e:
    raise _Refused(FORMAT, f'{name} has no finite, in-range lat and lon') from e
  return float(lat), float(lon)


def _destination(obj: object) -> Destination:
  lat, lon = _coordinate(obj, 'destination')
  return Destination(lat, lon, _optional_text(obj, 'name', NAME_MAX))


def _origin(obj: object) -> Origin | None:
  if obj is None:
    return None
  lat, lon = _coordinate(obj, 'origin')
  heading = obj.get('heading')
  if heading is not None and finite(heading) is None:
    raise _Refused(FORMAT, 'origin heading is not a finite number')
  return Origin(lat, lon, None if heading is None else finite(heading))

