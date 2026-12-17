"""What navd publishes (plan 2, 3.2, 4, 5.9): stock navInstruction and navRoute, the TurnPilot intent, and the RawData0 route log.

Every message goes through `safe_send`, which refuses anything over 80,000 serialized bytes: msgq aborts the whole process with
a C assert when one message exceeds a third of its 250 KB queue (msgq.cc:246). navRoute is therefore simplified to at most
5,000 points, the RawData0 log is split into parts of at most 60,000 bytes and sent one part per tick, and navInstruction
lists at most 100 maneuvers.

This module also defines the executor seam: the executor (WP7, wired into navd by WP17) returns a `Guidance` every tick,
and navd fills the intent message from it in one place, `intent_msg`.
"""
import json
from collections import deque
from dataclasses import dataclass, field

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.route import local_meters
from openpilot.sunnypilot.navd.helpers import string_to_direction
from openpilot.turnpilot.intent import INTENT_VERSION, NO_CAP, TP_INTENT
from openpilot.turnpilot.nav.adapters import mapbox_pair
from openpilot.turnpilot.nav.maneuvers import Maneuver
from openpilot.turnpilot.nav.providers import Withholding
from openpilot.turnpilot.nav.route_doc import RouteDoc

MAX_MSG_BYTES = 80_000  # a third of the SMALL queue is about 85 KB
MSG_SIZE = 'msgSize'  # fault cause for a refused message
RAW_SERVICE = 'customReservedRawData0'
RAW_PART_BYTES = 60_000
RAW_TAG = 'tpRoute'
RAW_ID_MAX = 200  # characters of the route id repeated in each part header; the body carries the full id
NAV_ROUTE_MAX_POINTS = 5_000
NAV_ROUTE_BEHIND = 500  # points of the navRoute window kept behind the car
SIMPLIFY_M = 1.  # Douglas-Peucker tolerance for navRoute
NAV_INSTRUCTION_PERIOD = 1.  # s; the mici panel needs navInstruction alive at 1 Hz
NAV_ROUTE_PERIOD = 10.  # s; a restarted mapsd gets the route within this
ALL_MANEUVERS_MAX = 100
PASSED_HOLD = 10.  # m past a vertex during which navInstruction still shows that maneuver (stock MANEUVER_TRANSITION_THRESHOLD)
ALERT_LIST_S = 0.5  # each alert stays listed this long after its last raise: over 3 ticks, and short enough to re-chime
ALERT_PENDING_MAX_S = 30.  # an alert raised while nothing relays it (selfdrived not up) waits this long, then is dropped
EVENTS = ('tpNavInfo', 'tpNavPrompt', 'tpNavSkip', 'tpNavHandback', 'tpNavTakeControl')
EVENT_IDS = {name: custom.OnroadEventSP.EventName.schema.enumerants[name] for name in EVENTS}


def safe_send(pm, service: str, msg) -> bool:
  """Send `msg` unless it serializes to more than MAX_MSG_BYTES. Returns False when refused; navd reports fault `msgSize`."""
  data = msg.to_bytes()
  if len(data) > MAX_MSG_BYTES:
    cloudlog.error(f'navd: refused {service}: {len(data)} bytes, at most {MAX_MSG_BYTES}')
    return False
  pm.send(service, data)
  return True


# The executor seam

@dataclass(frozen=True)
class Alert:
  """One entry of the intent alerts list: an OnroadEventSP event name and its own text (plan 6)."""
  event: str
  text1: str
  text2: str = ''

  def __post_init__(self):
    if self.event not in EVENT_IDS:
      raise ValueError(f'{self.event!r} is not a TurnPilot event')
    if not self.text1:
      raise ValueError('an alert needs a non-empty text1')  # selfdrived counts an empty text1 as unlisted


@dataclass(frozen=True)
class Reroute:
  """The executor asks the phone for a new route (plan 3.6 step 1): a skipped or missed maneuver, a failed start-heading check,
  or a manual maneuver taken another way. The route id is abandoned."""
  reason: str  # e.g. 'skippedTurn', 'missedTurn', 'startHeading', 'manualOtherWay'
  avoid: int | None = None  # index into the route's maneuvers that the new route must avoid


@dataclass(frozen=True)
class Counters:
  """The intent counters. Consumers act on every change, so they never go backwards, including across routes."""
  pulse_seq: int = 0
  clear_seq: int = 0
  lane_need_id: int = 0


@dataclass(frozen=True)
class Guidance:
  """What the executor returns each tick: the intent fields it owns, plus what the link and status act on.

  Enum fields take the capnp enumerant names (desire 'turnLeft', side 'left', phase 'armed'). An alert counts as raised on
  each tick it appears in `alerts`; navd lists it from its first raise until ALERT_LIST_S after its last (AlertList), so a
  one-tick raise is listed for ALERT_LIST_S and an executor that raises for its own listing time adds ALERT_LIST_S to it."""
  counters: Counters = Counters()
  desire: str = 'none'
  repulse_ok: bool = False
  lane_need: str = 'none'
  lane_ok: bool = False
  turn_zone: bool = False
  v_target: float = NO_CAP
  maneuver_idx: int = -1
  maneuver_kind: str = 'none'
  maneuver_side: str = 'none'
  maneuver_angle: float = 0.
  maneuver_distance: float = 0.
  phase: str = 'pending'
  v_turn: float = 0.
  stopping: bool = False
  turn_in_distance: float = 0.
  hold_prompt: bool = False
  alerts: tuple[Alert, ...] = ()
  # for the link and the status document, not in the intent message
  committed: bool = False  # a maneuver is at committed or executing: replacements and cancels wait for a terminal phase
  reroute: Reroute | None = None
  done: bool = False  # a maneuver reached done this tick, which ends a run of reroutes (plan 3.6 step 6)
  arrived: bool = False  # within 40 m of the destination: navigation ends (5.12)
  lane_why: str | None = None
  lane_stage: str = 'Off'  # the app's LaneStage: Off, Waiting or Changing


def idle_guidance(counters: Counters) -> Guidance:
  """No executor (no route, a held route, rerouting): no desire, no speed cap, the counters carried unchanged."""
  return Guidance(counters=counters)


def intent_msg(guidance: Guidance, *, route_id: str, state: str, gps: str, position_std: float, fault: bool, fault_cause: str,
               alerts: list[Alert], request_seq: int):
  """The customReserved19 intent message. The one place intent fields are written."""
  msg = messaging.new_message(TP_INTENT, valid=True)
  intent = getattr(msg, TP_INTENT)
  intent.version = INTENT_VERSION
  intent.routeId = route_id
  intent.state = state
  intent.desire = guidance.desire
  intent.pulseSeq = guidance.counters.pulse_seq
  intent.repulseOk = guidance.repulse_ok
  intent.clearSeq = guidance.counters.clear_seq
  intent.laneNeed = guidance.lane_need
  intent.laneNeedId = guidance.counters.lane_need_id
  intent.laneOk = guidance.lane_ok
  intent.turnZone = guidance.turn_zone
  intent.vTarget = float(guidance.v_target)
  intent.maneuverIdx = guidance.maneuver_idx
  intent.maneuverKind = guidance.maneuver_kind
  intent.maneuverSide = guidance.maneuver_side
  intent.maneuverAngle = float(guidance.maneuver_angle)
  intent.maneuverDistance = float(guidance.maneuver_distance)
  intent.phase = guidance.phase
  intent.vTurn = float(guidance.v_turn)
  intent.stopping = guidance.stopping
  intent.positionStd = float(position_std)
  intent.gps = gps
  intent.fault = fault
  intent.faultCause = fault_cause
  entries = intent.init('alerts', len(alerts))
  for entry, alert in zip(entries, alerts, strict=True):
    entry.event = EVENT_IDS[alert.event]
    entry.text1 = alert.text1
    entry.text2 = alert.text2
  intent.requestSeq = request_seq
  intent.turnInDistance = float(guidance.turn_in_distance)
  intent.holdPrompt = guidance.hold_prompt
  return msg


@dataclass
class Listing:
  alert: Alert
  raised: float
  until: float | None = None  # listed through this time; None until its turn comes with selfdrived running


class AlertList:
  """The intent alerts list: one entry per event, each listed for ALERT_LIST_S after its last raise (WP11: at least 3 ticks,
  and short enough that a prompt repeating every 3 s chimes again).

  Raised again while listed, an alert keeps listing without a new chime. A different alert for an event that is listed waits
  for that listing to end (the newest one waiting wins), so a one-tick raise is never cut short, and the listed one stops
  extending so the waiting one gets its turn. Alerts wait for selfdrived to run, up to ALERT_PENDING_MAX_S, so a prompt
  raised at the onroad transition reaches the driver."""

  def __init__(self) -> None:
    self.entries: dict[str, Listing] = {}
    self.waiting: dict[str, Listing] = {}

  def _current(self, event: str, now: float) -> Listing | None:
    """The event's listing at `now`: the waiting one takes over when the listed one ends."""
    entry = self.entries.get(event)
    if entry is not None and entry.until is not None and now > entry.until:
      entry = self.waiting.pop(event, None)
      if entry is None:
        del self.entries[event]
      else:
        self.entries[event] = entry
    return entry

  def raise_alert(self, alert: Alert, now: float) -> Listing:
    current = self._current(alert.event, now)
    if current is None:
      self.entries[alert.event] = Listing(alert, now)
      return self.entries[alert.event]
    if current.alert == alert:
      if current.until is not None and alert.event not in self.waiting:
        current.until = now + ALERT_LIST_S
      return current
    waiting = self.waiting.get(alert.event)
    if waiting is None or waiting.alert != alert:
      self.waiting[alert.event] = Listing(alert, now)
    return self.waiting[alert.event]

  def finished(self, listing: Listing, now: float) -> bool:
    """The listing went out for its full time, or was replaced or dropped."""
    if self.entries.get(listing.alert.event) is not listing and self.waiting.get(listing.alert.event) is not listing:
      return True
    return listing.until is not None and now > listing.until

  def listed(self, now: float, relayed: bool) -> list[Alert]:
    """The alerts to put in this tick's intent. relayed: selfdrived is running, so a listed alert reaches the driver."""
    out = []
    for event in list(self.entries):
      entry = self._current(event, now)
      if entry is None:
        continue
      if entry.until is None:
        if not relayed:
          if now - entry.raised > ALERT_PENDING_MAX_S:
            cloudlog.warning(f'navd: dropped unrelayed alert {entry.alert}')
            del self.entries[event]
            self.waiting.pop(event, None)
          continue
        entry.until = now + ALERT_LIST_S
      out.append(entry.alert)
    return out


# Geometry for navRoute

def _segment_distance(points: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
  ab = b - a
  t = np.clip(((points - a) @ ab) / max(float(ab @ ab), 1e-12), 0., 1.)
  return np.linalg.norm(points - (a + t[:, None] * ab), axis=1)


def simplify(path: np.ndarray, tolerance: float = SIMPLIFY_M) -> np.ndarray:
  """Indices of the (longitude, latitude) points Douglas-Peucker keeps at `tolerance` meters. Iterative, so a long route
  cannot hit the recursion limit."""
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
    distance = _segment_distance(xy[a + 1:b], xy[a], xy[b])
    i = int(distance.argmax())
    if distance[i] > tolerance:
      k = a + 1 + i
      keep[k] = True
      stack += [(a, k), (k, b)]
  return np.flatnonzero(keep)


@dataclass(frozen=True)
class NavPath:
  """The route geometry navRoute draws: simplified once, in the parse worker."""
  points: np.ndarray  # (n, 2) longitude, latitude
  s: np.ndarray  # m along the route at each point

  @classmethod
  def of(cls, doc: RouteDoc) -> 'NavPath':
    keep = simplify(doc.path)
    return cls(doc.path[keep], doc.path_s[keep])

  def window(self, s: float, start: int | None) -> int:
    """First point of the navRoute window around progress s. It stays put until the car nears its end, because mapsd
    restarts its tracker and re-fetches tiles whenever the coordinates change."""
    if len(self.points) <= NAV_ROUTE_MAX_POINTS:
      return 0
    i = int(np.searchsorted(self.s, s))
    if start is not None and start <= i <= start + NAV_ROUTE_MAX_POINTS - NAV_ROUTE_BEHIND:
      return start
    return min(max(i - NAV_ROUTE_BEHIND, 0), len(self.points) - NAV_ROUTE_MAX_POINTS)


def nav_route_msg(points: np.ndarray):
  msg = messaging.new_message('navRoute', valid=True)
  coordinates = msg.navRoute.init('coordinates', len(points))
  for coordinate, (lon, lat) in zip(coordinates, points.tolist(), strict=True):
    coordinate.longitude = lon
    coordinate.latitude = lat
  return msg


# RawData0: the accepted OSM route, once per route

def _part_header(route_id: str, part: int, parts: int) -> bytes:
  return json.dumps({'tp': RAW_TAG, 'v': 1, 'id': route_id[:RAW_ID_MAX], 'part': part, 'parts': parts},
                    separators=(',', ':'), ensure_ascii=False).encode() + b'\n'


def raw_parts(doc: RouteDoc) -> list[bytes]:
  """RouteDoc.compact() as UTF-8 JSON, split into parts of at most RAW_PART_BYTES. Each part is a one-line JSON header
  {tp, v, id, part, parts} followed by a slice of the body; join_parts() puts them back together."""
  body = json.dumps(doc.compact(), separators=(',', ':'), ensure_ascii=False).encode()
  room = RAW_PART_BYTES - len(_part_header(doc.id, 99_999, 99_999))
  chunks = [body[i:i + room] for i in range(0, len(body), room)]
  return [_part_header(doc.id, i, len(chunks)) + chunk for i, chunk in enumerate(chunks)]


def join_parts(parts: list[bytes]) -> dict:
  """The compact route document from all of its RawData0 parts, in any order. Raises ValueError when one is missing."""
  pieces = []
  for part in parts:
    header, _, chunk = part.partition(b'\n')
    pieces.append((json.loads(header), chunk))
  pieces.sort(key=lambda piece: piece[0]['part'])
  if not pieces or [h['part'] for h, _ in pieces] != list(range(pieces[0][0]['parts'])):
    raise ValueError('RawData0 parts are missing')
  return json.loads(b''.join(chunk for _, chunk in pieces))


# navInstruction

def next_maneuver(maneuvers: list[Maneuver], s: float) -> int | None:
  """Index of the maneuver navInstruction shows at progress s: the first after the start that is ahead, or passed by under
  PASSED_HOLD m."""
  return next((i for i, m in enumerate(maneuvers) if i > 0 and m.s > s - PASSED_HOLD), None)


def step_index(doc: RouteDoc, s: float) -> int:
  return int(np.clip(np.searchsorted(doc.step_s, s, side='right') - 1, 0, len(doc.steps) - 1))


def seconds_left(doc: RouteDoc, s: float) -> float:
  i = step_index(doc, s)
  end = doc.step_s[i + 1] if i + 1 < len(doc.steps) else doc.length
  done = np.clip((s - doc.step_s[i]) / max(end - doc.step_s[i], 1.), 0., 1.)
  return float(doc.steps[i].seconds * (1. - done) + sum(step.seconds for step in doc.steps[i + 1:]))


def banner_fields(banners: list[dict], distance: float) -> dict:
  """Stock navd's banner choice: the last banner still ahead of the car, else the first. Lanes come from the banner's `sub`
  lane components, as sunnypilot's parse_banner_instructions reads them."""
  if not banners:
    return {}
  banner = next((b for b in reversed(banners) if distance < b.get('distanceAlongGeometry', 0.)), banners[0])
  primary = banner.get('primary') or {}
  fields = {'showFull': distance < banner.get('distanceAlongGeometry', 0.), 'maneuverPrimaryText': primary.get('text') or '',
            'maneuverSecondaryText': (banner.get('secondary') or {}).get('text') or ''}
  lanes = []
  for component in (banner.get('sub') or {}).get('components', []):
    if component.get('type') != 'lane':
      continue
    lane = {'active': bool(component.get('active')), 'directions': [string_to_direction(d) for d in component.get('directions', [])]}
    if component.get('active_direction'):
      lane['activeDirection'] = string_to_direction(component['active_direction'])
    lanes.append(lane)
  fields['lanes'] = lanes
  return fields


def nav_instruction_msg(doc: RouteDoc | None, maneuvers: list[Maneuver], s: float, index: int | None, valid: bool,
                        withholding: Withholding):
  """navInstruction in the stock schema. The type and modifier are the car's own reading of the maneuver (adapters.mapbox_pair);
  the banner text is the provider's, left empty when withheld. Invalid without a route, a next maneuver or a trusted fix."""
  msg = messaging.new_message('navInstruction', valid=False)
  if doc is None or index is None:
    return msg
  msg.valid = valid
  maneuver = maneuvers[index]
  distance = maneuver.s - s
  instruction = msg.navInstruction
  instruction.maneuverDistance = distance
  instruction.maneuverType, instruction.maneuverModifier = mapbox_pair(maneuver)
  fields = banner_fields(doc.steps[maneuver.step - 1].banners, distance)
  instruction.showFull = fields.get('showFull', False)
  if not withholding.banner_text:
    instruction.maneuverPrimaryText = fields.get('maneuverPrimaryText', '')
    instruction.maneuverSecondaryText = fields.get('maneuverSecondaryText', '')
  instruction.lanes = fields.get('lanes', [])
  instruction.distanceRemaining = max(doc.length - s, 0.)
  instruction.timeRemaining = instruction.timeRemainingTypical = seconds_left(doc, s)
  ahead = maneuvers[index:index + ALL_MANEUVERS_MAX]
  entries = instruction.init('allManeuvers', len(ahead))
  for entry, later in zip(entries, ahead, strict=True):
    entry.distance = later.s - s
    entry.type, entry.modifier = mapbox_pair(later)
  return msg


@dataclass
class Outputs:
  """navd's publishing state: navInstruction at 1 Hz, navRoute on change and every 10 s, RawData0 one part per tick."""
  pm: object
  refusing: set = field(default_factory=set)  # services whose last send was refused: navd reports fault msgSize
  next_instruction: float = -np.inf
  next_route: float = -np.inf
  route_key: tuple | None = None  # (route id, window start) of the last non-empty navRoute
  window: int | None = None
  raw: deque = field(default_factory=deque)
  logged: set = field(default_factory=set)

  def send(self, service: str, msg) -> bool:
    if safe_send(self.pm, service, msg):
      self.refusing.discard(service)
      return True
    self.refusing.add(service)
    return False

  @property
  def cause(self) -> str | None:
    return MSG_SIZE if self.refusing else None

  def instruction(self, now: float, build) -> None:
    """build() makes the navInstruction message; called only when one is due."""
    if now >= self.next_instruction:
      self.next_instruction = now + NAV_INSTRUCTION_PERIOD
      self.send('navInstruction', build())

  def route(self, now: float, route_id: str | None, path: NavPath | None, s: float) -> None:
    """Send the route on change and every NAV_ROUTE_PERIOD; one empty navRoute when a drawn route goes away."""
    if path is None or route_id is None:
      if self.route_key is not None:
        self.route_key = self.window = None
        self.send('navRoute', nav_route_msg(np.empty((0, 2))))
      return
    self.window = path.window(s, self.window if self.route_key is not None and self.route_key[0] == route_id else None)
    key = (route_id, self.window)
    if key != self.route_key or now >= self.next_route:
      if self.send('navRoute', nav_route_msg(path.points[self.window:self.window + NAV_ROUTE_MAX_POINTS])):
        self.route_key, self.next_route = key, now + NAV_ROUTE_PERIOD

  def log_route(self, route_id: str, parts: list[bytes]) -> None:
    """Queue a route's RawData0 parts, once per route id."""
    if parts and route_id not in self.logged:
      self.logged.add(route_id)
      self.raw.extend(parts)

  def raw_tick(self) -> None:
    """One RawData0 part per tick: the 250 KB queue holds only about four 60 KB messages."""
    if self.raw and self.send(RAW_SERVICE, messaging.new_message(None, valid=True, **{RAW_SERVICE: self.raw[0]})):
      self.raw.popleft()
