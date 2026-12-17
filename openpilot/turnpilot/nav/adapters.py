"""Provider steps to TurnPilot's internal step model, banner synthesis, and the Mapbox type/modifier pairs for navInstruction.

A step is one stretch of the route, and its maneuver happens at the step's first vertex. The companion app places each cue at
the joint before decoding the step's line (`RoutePlan.kt:183-190`), and OSRM and Valhalla `format=osrm` put a step's maneuver at
its first point, so provider steps map one to one onto internal steps.

Points are (longitude, latitude), the order `openpilot.selfdrive.navigation.route` uses. Lanes are listed left to right, as
OSRM lists them; `lanes.py` counts from the right road edge. This module is pure Python plus numpy: no cereal, Params or msgq.
"""
import math
from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np

from openpilot.selfdrive.navigation.route import cumulative_distance, local_meters

DEFAULT_SPEED = 13.4  # m/s: the time estimate for a step without seconds (section 3.2)
OPENING_WINDOW = 60.  # m before a maneuver searched for side roads; the far-side lead is at most 40 m (section 5.5)
OPENING_MIN_ANGLE = 20.  # deg off the travel heading for a branch to count as a side road

# Caps on what one document may carry (section 3.2), so that nothing a document holds can push navd's messages or the status
# document past their size limits, or hold the parse worker. Real documents sit far below each: the longest name seen is 37
# characters, the most lanes 6, the most points 919.
NAME_MAX = 256  # characters of a destination name, a road name or a banner text: these reach alerts, navInstruction and status
TEXT_MAX = 1024  # characters of any other string the car keeps (spoken, exit, maneuver, provider, lane words)
LANES_MAX = 32  # lanes per step and components per banner part
DIRECTIONS_MAX = 16  # indications per lane, directions per lane component
POINTS_MAX = 20_000  # decoded points per document: about 400 to 800 km of road at the densities seen (25 to 55 points a km)
INTERSECTIONS_MAX = 5_000  # OSRM intersections per document, since openings_before costs intersections x points. Real OSRM
# documents list 2 to 18 a km at 340 to 460 document bytes each, so the 1 MB inner cap binds first (about 3,000).

TURN_WORDS = ('Left', 'Right', 'Ahead', 'Arrive')  # the companion's Turn enum (RoutePlan.kt:34)
SIDES = ('left', 'right')

# Provider maneuvers in TurnPilot's own vocabulary. `action` says what the provider called the junction, and maneuvers.py
# decides the kind from it and from geometry.
ACTIONS = ('depart', 'arrive', 'turn', 'end_of_road', 'ramp', 'fork', 'merge', 'straight', 'name_change', 'uturn', 'roundabout',
           'ferry', 'unknown')

# Google Routes v2 Maneuver enum, all 22 values.
GOOGLE_ACTIONS = {
  'MANEUVER_UNSPECIFIED': ('unknown', ''),
  'TURN_SLIGHT_LEFT': ('turn', 'slight left'),
  'TURN_SHARP_LEFT': ('turn', 'sharp left'),
  'UTURN_LEFT': ('uturn', 'left'),
  'TURN_LEFT': ('turn', 'left'),
  'TURN_SLIGHT_RIGHT': ('turn', 'slight right'),
  'TURN_SHARP_RIGHT': ('turn', 'sharp right'),
  'UTURN_RIGHT': ('uturn', 'right'),
  'TURN_RIGHT': ('turn', 'right'),
  'STRAIGHT': ('straight', 'straight'),
  'RAMP_LEFT': ('ramp', 'left'),
  'RAMP_RIGHT': ('ramp', 'right'),
  'MERGE': ('merge', ''),
  'FORK_LEFT': ('fork', 'left'),
  'FORK_RIGHT': ('fork', 'right'),
  'FERRY': ('ferry', ''),
  'FERRY_TRAIN': ('ferry', ''),
  'ROUNDABOUT_LEFT': ('roundabout', 'left'),
  'ROUNDABOUT_RIGHT': ('roundabout', 'right'),
  'DEPART': ('depart', ''),
  'NAME_CHANGE': ('name_change', ''),
  'DESTINATION': ('arrive', ''),
}

# OSRM / Valhalla `format=osrm` maneuver types. `continue` and `turn` with a `uturn` modifier become `uturn`; `continue` straight
# becomes `straight` (see osrm_action).
OSRM_ACTIONS = {
  'depart': 'depart',
  'arrive': 'arrive',
  'turn': 'turn',
  'continue': 'turn',
  'end of road': 'end_of_road',
  'new name': 'name_change',
  'notification': 'name_change',
  'merge': 'merge',
  'on ramp': 'ramp',
  'off ramp': 'ramp',
  'fork': 'fork',
  'use lane': 'straight',
  'roundabout': 'roundabout',
  'rotary': 'roundabout',
  'roundabout turn': 'roundabout',
  'exit roundabout': 'straight',  # the driver is already taking the roundabout by hand
  'exit rotary': 'straight',
}


class FormatError(ValueError):
  """A field is missing, has the wrong type, or holds a value the contract does not allow."""


class PolylineError(ValueError):
  """A line does not decode to at least two finite, in-range points."""


class TooLarge(ValueError):
  """The document's lines hold more than POINTS_MAX points, or its steps more than INTERSECTIONS_MAX intersections."""


@dataclass(frozen=True)
class Lane:
  indications: tuple[str, ...]
  valid: bool


@dataclass(frozen=True)
class Opening:
  m_before: float  # m before the maneuver vertex
  side: str  # left or right


@dataclass(eq=False)
class Step:
  """One stretch of the route. Its maneuver is at points[0]; banners describe the maneuver at the end of the step."""
  points: np.ndarray  # (n, 2) longitude, latitude
  turn: str  # the companion's Turn word: Left, Right, Ahead or Arrive
  road: str  # the road this step drives on, which the maneuver turns onto
  spoken: str | None
  seconds: float  # the provider's time, or meters / 13.4 m/s when it gave none
  meters: float  # the provider's distance, or the geometry length when it gave none
  length: float  # geometry length, m
  action: str  # one of ACTIONS
  modifier: str  # OSRM-style modifier ('left', 'slight right', 'uturn', ...) or ''
  maneuver: str | None = None  # the provider's raw value: a Google Maneuver name or OSRM 'type|modifier'
  lanes: tuple[Lane, ...] = ()
  lane_count: int | None = None
  branches: int | None = None
  openings: tuple[Opening, ...] = ()
  oneway: bool | None = None
  divided: bool | None = None
  exit: str | None = None
  manual: bool = False
  curb_side: str = 'right'  # the curb is on the right where traffic drives on the right
  banners: list[dict] = field(default_factory=list)  # Mapbox bannerInstructions, as stock navd reads them

  @property
  def side_hint(self) -> str:
    """The side the provider named for this maneuver, or 'none'."""
    for side in SIDES:
      if side in self.modifier:
        return side
    return {'Left': 'left', 'Right': 'right'}.get(self.turn, 'none')


# Polylines

def decode_polyline(text: str, precision: int = 5, limit: int | None = None) -> list[tuple[float, float]]:
  """(latitude, longitude) pairs, as the companion's `decodeLine` (`Route.kt:26-48`) reads them at 1e5, or at 1e6 for precision 6.

  Unlike decodeLine, a character outside the format, a value cut off mid-chunk, or a latitude without its longitude raises
  PolylineError instead of decoding to a shorter line. Past `limit` points it stops and raises TooLarge."""
  if not isinstance(text, str):
    raise FormatError('line is not a string')
  factor = 10.0 ** precision
  values: list[int] = []
  most = math.inf if limit is None else 2 * limit
  value = shift = 0
  for char in text:
    chunk = ord(char) - 63
    if not 0 <= chunk < 64:
      raise PolylineError(f'character {char!r} is not in the polyline alphabet')
    value |= (chunk & 0x1f) << shift
    shift += 5
    if chunk < 0x20:
      values.append(~(value >> 1) if value & 1 else value >> 1)
      value = shift = 0
      if len(values) > most:
        raise TooLarge(f'the lines hold more than {POINTS_MAX} points')
  if shift:
    raise PolylineError('line ends inside a value')
  if len(values) % 2:
    raise PolylineError('line ends with a latitude and no longitude')
  points = []
  lat = lon = 0
  for dlat, dlon in zip(values[::2], values[1::2], strict=True):
    lat += dlat
    lon += dlon
    points.append((lat / factor, lon / factor))
  return points


def encode_polyline(points: Sequence[tuple[float, float]], precision: int = 5) -> str:
  """The encoded polyline of (latitude, longitude) pairs."""
  factor = 10 ** precision
  out = []
  last = (0, 0)
  for point in points:
    current = tuple(int(math.copysign(math.floor(abs(x) * factor + 0.5), x)) for x in point)
    for delta in (current[0] - last[0], current[1] - last[1]):
      value = ~(delta << 1) if delta < 0 else delta << 1
      while value >= 0x20:
        out.append(chr((0x20 | (value & 0x1f)) + 63))
        value >>= 5
      out.append(chr(value + 63))
    last = current
  return ''.join(out)


def _real(value: object) -> bool:
  """A number as JSON writes one: not a string that float() would read, and not true or false."""
  return isinstance(value, (int, float, np.integer, np.floating)) and not isinstance(value, bool)


def checked_points(lon_lat: Sequence[Sequence[float]]) -> np.ndarray:
  """An (n, 2) longitude, latitude array of at least two finite, in-range points."""
  try:
    if not all(_real(p[0]) and _real(p[1]) for p in lon_lat):
      raise TypeError('a coordinate is not a number')
    points = np.array([(float(p[0]), float(p[1])) for p in lon_lat], dtype=np.float64).reshape((-1, 2))
  except (TypeError, ValueError, IndexError, OverflowError) as e:
    raise PolylineError(f'points are not number pairs: {e}') from e
  ok = np.isfinite(points).all(axis=1)
  ok[ok] &= (np.abs(points[ok, 0]) <= 180) & (np.abs(points[ok, 1]) <= 90)
  if not ok.all():
    raise PolylineError(f'point {int(np.argmin(ok))} is not a finite, in-range coordinate')
  if len(points) < 2:
    raise PolylineError(f'{len(points)} point(s), at least 2 needed')
  return points


def line_points(geometry: object, precision: int, limit: int | None = None) -> np.ndarray:
  """Points of an encoded polyline or a GeoJSON LineString. Raises TooLarge past `limit` points, before converting them."""
  if isinstance(geometry, str):
    return checked_points([(lon, lat) for lat, lon in decode_polyline(geometry, precision, limit)])
  if isinstance(geometry, dict) and geometry.get('type') == 'LineString' and isinstance(geometry.get('coordinates'), list):
    if limit is not None and len(geometry['coordinates']) > limit:
      raise TooLarge(f'the lines hold more than {POINTS_MAX} points')
    return checked_points(geometry['coordinates'])
  raise FormatError('geometry is neither an encoded polyline nor a GeoJSON LineString')


class _Budget:
  """The points a document's lines may still hold (POINTS_MAX in all), and the intersections its steps may still list."""

  def __init__(self) -> None:
    self.left = POINTS_MAX
    self.intersections = INTERSECTIONS_MAX

  def line(self, geometry: object, precision: int) -> np.ndarray:
    points = line_points(geometry, precision, self.left)
    self.left -= len(points)
    return points

  def listed(self, intersections: object) -> object:
    if isinstance(intersections, list):
      self.intersections -= len(intersections)
      if self.intersections < 0:
        raise TooLarge(f'the steps list more than {INTERSECTIONS_MAX} intersections')
    return intersections


def path_length(points: np.ndarray) -> float:
  return float(cumulative_distance(points)[-1])


# Field readers: each raises FormatError on a value of the wrong type.

def finite(value: object) -> float | None:
  """The value as a float when it is a finite JSON number, else None. An integer too large for a float is not finite."""
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return None
  try:
    value = float(value)
  except OverflowError:
    return None
  return value if math.isfinite(value) else None


def _number(obj: dict, key: str, default: float | None = None, minimum: float | None = None) -> float | None:
  value = obj.get(key)
  if value is None:
    return default
  number = finite(value)
  if number is None:
    raise FormatError(f'{key} is not a finite number')
  if minimum is not None and number < minimum:
    raise FormatError(f'{key} is below {minimum}')
  return number


def _integer(obj: dict, key: str, maximum: int | None = None) -> int | None:
  value = obj.get(key)
  if value is None:
    return None
  if isinstance(value, bool) or not isinstance(value, int) or value < 0:
    raise FormatError(f'{key} is not a non-negative integer')
  if maximum is not None and value > maximum:
    raise FormatError(f'{key} is over {maximum}')
  return value


def text_value(value: object, name: str, limit: int | None = TEXT_MAX) -> str:
  """A string of at most `limit` characters."""
  if not isinstance(value, str):
    raise FormatError(f'{name} is not a string')
  if limit is not None and len(value) > limit:
    raise FormatError(f'{name} is {len(value)} characters, at most {limit}')
  return value


def _text(obj: dict, key: str, required: bool = False, limit: int | None = TEXT_MAX) -> str | None:
  value = obj.get(key)
  if value is None:
    if required:
      raise FormatError(f'{key} is missing')
    return None
  return text_value(value, key, limit)


def _flag(obj: dict, key: str) -> bool | None:
  value = obj.get(key)
  if value is not None and not isinstance(value, bool):
    raise FormatError(f'{key} is not true or false')
  return value


def _object(value: object, name: str) -> dict:
  if not isinstance(value, dict):
    raise FormatError(f'{name} is not an object')
  return value


def _list(value: object, name: str, limit: int | None = None) -> list:
  if not isinstance(value, list):
    raise FormatError(f'{name} is not a list')
  if limit is not None and len(value) > limit:
    raise FormatError(f'{name} holds {len(value)} items, at most {limit}')
  return value


def _words(value: object, name: str) -> list[str]:
  """A list of at most DIRECTIONS_MAX short strings: a lane's indications or a lane component's directions."""
  words = _list(value, name, DIRECTIONS_MAX)
  for word in words:
    text_value(word, f'{name} item')
  return words


def _lanes(raw: object, indications_key: str) -> tuple[Lane, ...]:
  lanes = []
  for i, lane in enumerate(_list(raw, 'lanes', LANES_MAX)):
    lane = _object(lane, f'lane {i}')
    indications = _words(lane.get(indications_key, []), f'lane {i} {indications_key}')
    valid = _flag(lane, 'valid')
    if valid is None:
      raise FormatError(f'lane {i} has no valid flag')
    lanes.append(Lane(tuple(indications), valid))
  return tuple(lanes)


def _side(value: object, name: str) -> str:
  if value not in SIDES:
    raise FormatError(f'{name} is not left or right')
  return str(value)


def _curb_side(obj: dict) -> str:
  driving_side = obj.get('driving_side', 'right')
  return _side(driving_side, 'driving_side')


# App steps: v0 (RouteCodec output) and the v1 envelope's route.steps

def maneuver_action(maneuver: str | None, turn: str) -> tuple[str, str]:
  """(action, modifier) from a provider's raw maneuver, or from the turn word alone (v0)."""
  if maneuver is not None:
    if '|' in maneuver:
      kind, modifier = maneuver.split('|', 1)
      return osrm_action(kind, modifier)
    return GOOGLE_ACTIONS.get(maneuver, ('unknown', ''))
  if turn == 'Arrive':
    return 'arrive', ''
  if turn == 'Ahead':
    return 'straight', 'straight'
  return 'unknown', turn.lower()  # Left or Right, collapsed by substring from any Google maneuver (GoogleApi.kt:84-89)


def osrm_action(kind: str, modifier: str) -> tuple[str, str]:
  action = OSRM_ACTIONS.get(kind, 'unknown')
  if modifier == 'uturn' and action in ('turn', 'end_of_road'):
    return 'uturn', modifier
  if kind == 'continue' and modifier in ('straight', ''):
    return 'straight', 'straight'
  return action, modifier


def app_step(raw: object, precision: int, budget: _Budget | None = None) -> Step:
  step = _object(raw, 'step')
  line = _text(step, 'line', required=True, limit=None)
  points = (budget or _Budget()).line(line, precision)
  turn = _text(step, 'turn', required=True)
  if turn not in TURN_WORDS:
    raise FormatError(f'turn {turn!r} is not one of {TURN_WORDS}')
  road = _text(step, 'road', required=True, limit=NAME_MAX)
  length = path_length(points)
  meters = _number(step, 'meters', length, minimum=0)
  seconds = _number(step, 'seconds', 0., minimum=0) or meters / DEFAULT_SPEED
  maneuver = _text(step, 'maneuver')
  action, modifier = maneuver_action(maneuver, turn)
  lanes = _lanes(step['lanes'], 'ind') if step.get('lanes') is not None else ()
  lane_count = _integer(step, 'lane_count', LANES_MAX)
  junction = _object(step.get('junction', {}), 'junction')
  openings = tuple(Opening(_number(_object(o, 'opening'), 'm_before', minimum=0), _side(o.get('side'), 'opening side'))
                   for o in _list(junction.get('openings', []), 'openings'))
  if any(o.m_before is None for o in openings):
    raise FormatError('an opening has no m_before')
  return Step(points=points, turn=turn, road=road, spoken=_text(step, 'spoken'), seconds=seconds, meters=meters, length=length,
              action=action, modifier=modifier, maneuver=maneuver, lanes=lanes,
              lane_count=lane_count if lane_count is not None else (len(lanes) or None),
              branches=_integer(junction, 'branches'), openings=openings, oneway=_flag(step, 'oneway'), divided=_flag(step, 'divided'),
              exit=_text(step, 'exit'), manual=bool(_flag(step, 'manual')), curb_side=_curb_side(step))


def app_steps(raw: object, precision: int) -> list[Step]:
  budget = _Budget()
  return [app_step(step, precision, budget) for step in _list(raw, 'steps')]


# OSRM and Valhalla format=osrm steps

def _turn_word(action: str, modifier: str, curb_side: str) -> str:
  if action == 'arrive':
    return 'Arrive'
  if action == 'uturn' and modifier == 'uturn':
    return 'Left' if curb_side == 'right' else 'Right'  # a U-turn crosses traffic
  for side in SIDES:
    if side in modifier:
      return side.capitalize()
  return 'Ahead'


def _location(value: object, name: str) -> np.ndarray:
  """One longitude, latitude pair."""
  try:
    return checked_points([_list(value, name)] * 2)[0]
  except PolylineError as e:
    raise FormatError(f'{name}: {e}') from e


def _intersections(raw: object) -> list[tuple[np.ndarray, list[float], int | None, int | None, dict]]:
  """(location, bearings, in, out, raw) per intersection."""
  out = []
  for i, item in enumerate(_list(raw, 'intersections')):
    item = _object(item, f'intersection {i}')
    location = _location(item.get('location'), f'intersection {i} location')
    bearings = [finite(b) for b in _list(item.get('bearings', []), f'intersection {i} bearings')]
    if any(b is None for b in bearings):
      raise FormatError(f'intersection {i} bearings hold a non-number')
    entry, exit_ = _integer(item, 'in'), _integer(item, 'out')
    if any(x is not None and x >= len(bearings) for x in (entry, exit_)):
      raise FormatError(f'intersection {i} in/out is past its bearings')
    out.append((location, bearings, entry, exit_, item))
  return out


def _side_of(bearing: float, heading: float) -> str | None:
  relative = (bearing - heading + 180) % 360 - 180
  if OPENING_MIN_ANGLE < abs(relative) < 180 - OPENING_MIN_ANGLE:
    return 'right' if relative > 0 else 'left'
  return None


def openings_before(intersections: list, points: np.ndarray) -> tuple[Opening, ...]:
  """Side roads at the intersections of the step before a maneuver, within OPENING_WINDOW of its end."""
  local = local_meters(points, points[0])
  along = cumulative_distance(points)
  openings = []
  for location, bearings, entry, exit_, _ in intersections:
    nearest = int(np.argmin(np.linalg.norm(local - local_meters(location, points[0]), axis=1)))
    m_before = along[-1] - along[nearest]
    if not 0 < m_before <= OPENING_WINDOW:
      continue
    if entry is not None:
      heading = (bearings[entry] + 180) % 360
    elif exit_ is not None:
      heading = bearings[exit_]
    else:
      continue
    for j, bearing in enumerate(bearings):
      side = _side_of(bearing, heading) if j not in (entry, exit_) else None
      if side is not None:
        openings.append(Opening(round(float(m_before), 1), side))
  return tuple(sorted(set(openings), key=lambda o: (-o.m_before, o.side)))


def _banner_part(value: object, name: str) -> dict:
  """A banner's primary, secondary or sub, as a new dict of the fields navInstruction reads (stock navd's
  parse_banner_instructions, outputs.banner_fields), each of its type. Anything else in it is left behind."""
  def words(obj: dict, label: str, keys: tuple[str, ...]) -> dict:
    return {key: text_value(obj[key], f'{label} {key}') for key in keys if obj.get(key) is not None}

  def text(obj: dict, label: str) -> str:
    return '' if obj.get('text') is None else text_value(obj['text'], f'{label} text', NAME_MAX)

  part = _object(value, name)
  kept: dict = {'text': text(part, name), **words(part, name, ('type', 'modifier'))}
  if part.get('components') is not None:
    kept['components'] = []
    for j, raw in enumerate(_list(part['components'], f'{name} components', LANES_MAX)):
      label = f'{name} component {j}'
      component = _object(raw, label)
      out: dict = {'text': text(component, label), **words(component, label, ('type', 'active_direction'))}
      if component.get('directions') is not None:
        out['directions'] = _words(component['directions'], f'{label} directions')
      if component.get('active') is not None:
        out['active'] = _flag(component, 'active')
      kept['components'].append(out)
  return kept


def _banners(raw: object) -> list[dict]:
  """The step's bannerInstructions, each checked and kept as a typed copy, so building navInstruction from any banner a
  document carried cannot fail."""
  banners = []
  for i, banner in enumerate(_list(raw, 'bannerInstructions')):
    banner = _object(banner, f'banner {i}')
    distance = _number(banner, 'distanceAlongGeometry', minimum=0)
    if distance is None:
      raise FormatError(f'banner {i} has no distanceAlongGeometry')
    kept = {'distanceAlongGeometry': distance, 'primary': _banner_part(banner.get('primary'), f'banner {i} primary')}
    kept.update({key: _banner_part(banner[key], f'banner {i} {key}') for key in ('secondary', 'sub') if banner.get(key) is not None})
    banners.append(kept)
  return banners


def osrm_steps(raw: object, precision: int) -> list[Step]:
  raws = [_object(step, f'step {i}') for i, step in enumerate(_list(raw, 'steps'))]
  steps = []
  previous: tuple[list, np.ndarray] | None = None
  budget = _Budget()
  for step in raws:
    points = budget.line(step.get('geometry'), precision)
    maneuver = _object(step.get('maneuver'), 'maneuver')
    kind = _text(maneuver, 'type', required=True)
    modifier = _text(maneuver, 'modifier') or ''
    action, modifier = osrm_action(kind, modifier)
    curb_side = _curb_side(step)
    intersections = _intersections(budget.listed(step.get('intersections', [])))
    first = intersections[0] if intersections else None
    lanes = _lanes(first[4]['lanes'], 'indications') if first is not None and first[4].get('lanes') is not None else ()
    length = path_length(points)
    meters = _number(step, 'distance', length, minimum=0)
    seconds = _number(step, 'duration', 0., minimum=0) or meters / DEFAULT_SPEED
    road = next((t for key in ('name', 'ref', 'destinations') if (t := _text(step, key, limit=NAME_MAX))), '')
    steps.append(Step(points=points, turn=_turn_word(action, modifier, curb_side), road=road, spoken=_text(maneuver, 'instruction'),
                      seconds=seconds, meters=meters, length=length, action=action, modifier=modifier, maneuver=f'{kind}|{modifier}',
                      lanes=lanes, lane_count=len(lanes) or None, branches=len(first[1]) if first is not None else None,
                      openings=openings_before(*previous) if previous is not None else (), exit=_text(step, 'exits'),
                      curb_side=curb_side, banners=_banners(step.get('bannerInstructions', []))))
    previous = (intersections, points)
  return steps


# Banners and Mapbox pairs

def provider_pair(step: Step) -> tuple[str, str]:
  """The Mapbox (type, modifier) of a step's own maneuver as the provider described it."""
  if step.maneuver is not None and '|' in step.maneuver:
    kind, modifier = step.maneuver.split('|', 1)
    return kind, modifier
  side = step.side_hint
  return {
    'depart': ('depart', ''),
    'arrive': ('arrive', step.modifier),
    'turn': ('turn', step.modifier),
    'end_of_road': ('end of road', step.modifier),
    'ramp': ('off ramp', step.modifier),
    'fork': ('fork', step.modifier),
    'merge': ('merge', step.modifier),
    'straight': ('continue', 'straight'),
    'name_change': ('new name', 'straight'),
    'uturn': ('turn', 'uturn'),
    'roundabout': ('roundabout', step.modifier),
    'ferry': ('notification', 'straight'),
  }.get(step.action, ('turn', side) if side != 'none' else ('continue', 'straight'))


def _banner(kind: str, modifier: str, text: str, distance: float, lanes: tuple[Lane, ...] = ()) -> dict:
  primary = {'type': kind, 'modifier': modifier, 'text': text, 'components': [{'text': text, 'type': 'text'}]}
  banner = {'primary': primary, 'distanceAlongGeometry': distance}
  if lanes:
    banner['sub'] = {'text': '', 'components': [{'type': 'lane', 'text': '', 'directions': list(lane.indications), 'active': lane.valid}
                                                 for lane in lanes]}
  return banner


def synthesize_banners(steps: list[Step], destination_name: str | None) -> None:
  """Give every step without bannerInstructions one banner describing the maneuver at its end.

  Stock navd's banner on step i describes the maneuver at the end of step i (`navd.py:150-161`), which is step i+1's maneuver.
  A final arrive step keeps no banner, as in OSRM output; a final step of any other kind gets an arrive banner."""
  for i, step in enumerate(steps):
    if step.banners:
      continue
    if i + 1 < len(steps):
      after = steps[i + 1]
      step.banners = [_banner(*provider_pair(after), after.road, step.meters, after.lanes)]
    elif step.action != 'arrive':
      step.banners = [_banner('arrive', 'straight', destination_name or step.road, step.meters)]


def mapbox_pair(maneuver) -> tuple[str, str]:
  """The Mapbox (type, modifier) navInstruction carries for a derived maneuver: the car's own reading, not the provider's text.

  `maneuver` is a maneuvers.Maneuver (kind, side, theta, action, maneuver)."""
  side = maneuver.side
  angle = abs(maneuver.theta)
  if maneuver.kind == 'arrive':
    return 'arrive', side if side in SIDES else 'straight'
  if maneuver.kind == 'none':
    if maneuver.action == 'depart':
      return 'depart', 'straight'
    if maneuver.action == 'merge':
      return 'merge', f'slight {side}' if side in SIDES else 'straight'
    if maneuver.action == 'name_change':
      return 'new name', 'straight'
    return 'continue', 'straight'
  if maneuver.kind == 'keep':
    raw = maneuver.maneuver or ''
    kind = 'on ramp' if raw.startswith('on ramp') else 'off ramp' if maneuver.action == 'ramp' else 'fork'
    return kind, f'slight {side}' if side in SIDES else 'straight'
  if maneuver.kind == 'turn':
    kind = 'end of road' if maneuver.action == 'end_of_road' else 'turn'
    return kind, f'slight {side}' if angle < 60 else side if angle < 120 else f'sharp {side}'
  if maneuver.action == 'roundabout':
    return 'roundabout', side if side in SIDES else 'straight'
  if maneuver.action == 'ferry':
    return 'notification', 'straight'
  return 'turn', 'uturn' if maneuver.action == 'uturn' or angle >= 160 or side not in SIDES else f'sharp {side}'
