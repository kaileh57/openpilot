"""What navd publishes (plan 2, 3.2, 4, 5.9): stock navInstruction and navRoute, the TurnPilot intent, and the RawData0 route log.

Every message goes through `safe_send`, which refuses anything over 80,000 serialized bytes: msgq aborts the whole process with
a C assert when one message exceeds a third of its 250 KB queue (msgq.cc:246). navRoute is therefore simplified to at most
5,000 points, the RawData0 log is split into parts of at most 60,000 bytes and sent one part per tick, and navInstruction
lists at most 100 maneuvers.

This module also defines the executor seam: the executor (WP7, wired into navd by WP17) returns a `Guidance` every tick,
and navd fills the intent message from it in one place, `intent_msg`.
"""
import json
import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.route import local_meters
from openpilot.sunnypilot.navd.helpers import string_to_direction
from openpilot.turnpilot.events import ALERT_DURATION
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
SIMPLIFY_WORK = 8.  # x n log2 n point distances Douglas-Peucker may spend before it splits the rest in the middle (real routes: < 1)
ALERT_TEXT_MAX = 512  # characters of an alert text in the intent: above any text a legal document makes ('Resuming route to'
# plus a 256-character name), and small enough that five alerts of four-byte characters keep the intent under MAX_MSG_BYTES
NAV_INSTRUCTION_PERIOD = 1.  # s; the mici panel needs navInstruction alive at 1 Hz
NAV_ROUTE_PERIOD = 10.  # s; resent this often in case mapsd missed it (mapsd ignores a route equal to the one it draws)
# After mapsd starts (Outputs.mapsd_started), navRoute goes out every NAV_ROUTE_START_PERIOD for NAV_ROUTE_START_S: mapsd
# subscribes only once its imports and setup are done, and misses everything sent before (msgq). Its imports take 0.15 s on
# a Mac; the device's startup time is unmeasured (R6 bench), and the window leaves it a wide margin.
NAV_ROUTE_START_S = 10.
NAV_ROUTE_START_PERIOD = 1.
ALL_MANEUVERS_MAX = 100
PASSED_HOLD = 10.  # m past a vertex during which navInstruction still shows that maneuver (stock MANEUVER_TRANSITION_THRESHOLD)
ALERT_LIST_S = 0.5  # each alert stays listed this long after its last raise: over 3 ticks, and short enough to re-chime
ALERT_PENDING_MAX_S = 30.  # an alert raised while nothing relays it (selfdrived not up) waits this long, then is dropped
# An event's next listing starts this long after selfdrived's alert for the one before has left the screen: the relay to
# selfdrived lags navd by up to about 0.1 s (plannerd, then longitudinalPlanSP at 20 Hz), and soundd, polling at 20 Hz,
# must see alertSound fall before the next alert so that it chimes again
CHIME_MARGIN_S = 0.2
SUSTAINED_GAP_S = 0.15  # an alert raised again within this of its last raise is still being raised ...
SUSTAINED_RAISES = 3  # ... and one raised this many times in a row is sustained: raised every tick while its condition holds
# An urgent alert queues as if raised this much earlier: one alert's turn on an event (on screen ALERT_DURATION, then the
# margin). A turn prompt goes ahead of notices raised less than one turn before it, and behind older ones; a notice waits
# behind the urgent alerts raised less than one turn after it
URGENT_LEAD_S = ALERT_DURATION + CHIME_MARGIN_S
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
class Signal:
  """The turn prompt the car plays (plan 5.3), for status next.signal: the maneuver's side and road, the exact first line the
  car shows and speaks, and the driver's answer. Until turn-in: 'on' while the driver's same-side blinker is on (not hazards;
  a same-side stalk still on from the maneuver before counts), 'wanted' while it is off, except that a keep stays 'on' once
  its blinker has been on since the prompt. At turn-in it latches: 'on', or 'late' (turn-in passed unsignalled, the
  maneuver's 'unsignalled' log)."""
  side: str  # 'left' or 'right'
  road: str | None
  text: str
  state: str  # 'wanted', 'on' or 'late'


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
  # the turn prompt up now: the route's current maneuver's, which for up to 10 m after a turn is the one after the turn shown
  signal: Signal | None = None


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
    entry.text1 = _clip(alert.text1)
    entry.text2 = _clip(alert.text2)
  intent.requestSeq = request_seq
  intent.turnInDistance = float(guidance.turn_in_distance)
  intent.holdPrompt = guidance.hold_prompt
  return msg


def _clip(text: str) -> str:
  """An alert text cut to ALERT_TEXT_MAX characters, ending in an ellipsis when cut."""
  return text if len(text) <= ALERT_TEXT_MAX else text[:ALERT_TEXT_MAX - 1] + '…'


@dataclass(eq=False)
class Listing:
  """One alert's turn on its event. Compared by identity: navd keeps the one it raised to ask whether it went out."""
  alert: Alert
  raised: float  # first raise
  last: float = -math.inf  # latest raise
  run: int = 0  # raises in a row, each within SUSTAINED_GAP_S of the one before
  since: float | None = None  # first tick listed
  until: float | None = None  # listed through this time; None until its turn comes with selfdrived running
  urgent: bool = False  # time-critical (the executor's): queues URGENT_LEAD_S ahead of its raise
  yielded: bool = False  # a sustained alert that gave its turn to those waiting: it waits behind them

  def __post_init__(self) -> None:
    self.again(self.raised)

  def again(self, now: float) -> None:
    self.run = self.run + 1 if now - self.last <= SUSTAINED_GAP_S else 1
    self.last = now

  @property
  def sustained(self) -> bool:
    return self.run >= SUSTAINED_RAISES

  @property
  def key(self) -> float:
    """Its place in the event's queue: its first raise, URGENT_LEAD_S earlier when urgent."""
    return self.raised - (URGENT_LEAD_S if self.urgent else 0.)

  def shown_until(self) -> float:
    """When selfdrived's alert for this listing leaves the screen: ALERT_DURATION after it started, or when the listing
    ends if that is later (alertmanager.py: end_frame = max(frame + 1, start_frame + duration))."""
    assert self.since is not None and self.until is not None
    return max(self.since + ALERT_DURATION, self.until)


class AlertList:
  """The intent alerts list: at most one entry per event, each listed from its turn until ALERT_LIST_S after its last raise
  (WP11: at least 3 ticks, and short enough that a prompt repeating every 3 s chimes again).

  selfdrived keeps one alert per event and chimes only when alertSound changes (alertmanager.py, soundd.py), so two
  listings of one event back to back would show as one alert with one chime, the second text overwriting the first. Each
  event therefore takes its alerts one at a time, in turn (K9):
  - Raised again while listed, an alert keeps listing without a new chime, unless another alert waits for its event: then
    it stops extending, though still raised, so the waiting one gets its turn. Still raised when its listing ends, it has
    yielded: it waits behind every alert that was waiting, urgent or not, so a sustained alert cannot starve the others.
  - Every other raise waits in the event's queue, and nothing in the queue is replaced, so no producer's alert is lost.
    Raising an alert already waiting adds nothing. The queue is first in, first out, except that an urgent alert (the
    executor's: a turn prompt, a skip, the arrival, the RES prompt) queues as if raised URGENT_LEAD_S earlier: it goes
    ahead of notices (navd's and the link's) raised less than that before it, and waits one turn, about ALERT_DURATION +
    CHIME_MARGIN_S, for the alert on screen and for each older alert still waiting. So the queue is not strictly first in,
    first out, and every alert on an event delays the next by about one turn: a pile of notices at the start of a drive
    delays the first turn prompts by seconds. Only a separate event for the notices removes that.
  - The next alert's turn comes CHIME_MARGIN_S after the one before has left selfdrived's screen, so it chimes and does
    not cut the one before. A waiting alert is listed from its turn, not from its raise.
  - A sustained alert (raised on SUSTAINED_RAISES ticks in a row) whose producer stopped raising it while it waited is not
    news any more, and is skipped when its turn comes. A one-tick raise always goes out.
  Alerts wait for selfdrived to run, each up to ALERT_PENDING_MAX_S after its first raise, so a prompt raised at the onroad
  transition reaches the driver."""

  def __init__(self) -> None:
    self.entries: dict[str, Listing] = {}  # the listing whose turn it is, per event
    self.waiting: dict[str, deque[Listing]] = {}
    self.free_at: dict[str, float] = {}  # the event's last alert has left the screen, with CHIME_MARGIN_S to spare
    self.ended: dict[str, Listing] = {}  # the event's last listing that ended

  def _current(self, event: str, now: float) -> Listing | None:
    """The event's listing at `now`: when the listed one ends, the next waiting one takes over once the event is free."""
    entry = self.entries.get(event)
    if entry is not None and entry.until is not None and now > entry.until:
      del self.entries[event]
      self.free_at[event] = entry.shown_until() + CHIME_MARGIN_S
      self.ended[event] = entry
      entry = None
    queue = self.waiting.get(event)
    while entry is None and queue and now >= self.free_at.get(event, -math.inf):
      entry = queue.popleft()
      if entry.sustained and now - entry.last > ALERT_LIST_S:
        cloudlog.debug(f'navd: skipped {entry.alert}: no longer raised')
        entry = None
      else:
        self.entries[event] = entry
    if queue is not None and not queue:
      del self.waiting[event]
    return entry

  def raise_alert(self, alert: Alert, now: float, urgent: bool = False) -> Listing:
    event = alert.event
    current = self._current(event, now)
    if current is not None and current.alert == alert:
      current.again(now)
      if current.until is not None and event not in self.waiting:
        current.until = now + ALERT_LIST_S
      return current
    queue = self.waiting.get(event, deque())
    for listing in queue:
      if listing.alert == alert:
        listing.again(now)
        if urgent and not listing.urgent and not listing.yielded:  # raised again by the executor: it moves up
          queue.remove(listing)
          listing.urgent = True
          self._enqueue(listing)
        return listing
    listing = Listing(alert, now, urgent=urgent)
    ended = self.ended.get(event)
    if ended is not None and ended.alert == alert and now - ended.last <= SUSTAINED_GAP_S:
      # raised all along: its listing ended because others waited, and it waits behind them (its key is now)
      listing.urgent, listing.yielded, listing.run = False, True, ended.run + 1
    if current is None and not queue and now >= self.free_at.get(event, -math.inf):
      self.entries[event] = listing
    else:
      self._enqueue(listing)
    return listing

  def _enqueue(self, listing: Listing) -> None:
    queue = self.waiting.setdefault(listing.alert.event, deque())
    queue.insert(next((k for k, waiting in enumerate(queue) if waiting.key > listing.key), len(queue)), listing)

  def finished(self, listing: Listing, now: float) -> bool:
    """The listing went out for its full time, or was dropped or skipped."""
    event = listing.alert.event
    if self.entries.get(event) is not listing and not any(w is listing for w in self.waiting.get(event, ())):
      return True
    return listing.until is not None and now > listing.until

  def _drop_unrelayed(self, event: str, now: float) -> None:
    """Nothing relays the alerts (selfdrived not up): any still waiting ALERT_PENDING_MAX_S after its first raise goes."""
    for listing in [self.entries.get(event), *self.waiting.get(event, ())]:
      if listing is not None and listing.until is None and now - listing.raised > ALERT_PENDING_MAX_S:
        cloudlog.warning(f'navd: dropped unrelayed alert {listing.alert}')
        if self.entries.get(event) is listing:
          del self.entries[event]
        else:
          self.waiting[event].remove(listing)
    if event in self.waiting and not self.waiting[event]:
      del self.waiting[event]

  def listed(self, now: float, relayed: bool) -> list[Alert]:
    """The alerts to put in this tick's intent. relayed: selfdrived is running, so a listed alert reaches the driver."""
    out = []
    for event in list(dict.fromkeys([*self.entries, *self.waiting])):
      if not relayed:
        self._drop_unrelayed(event, now)
      entry = self._current(event, now)
      if entry is None:
        continue
      if entry.until is None:
        if not relayed:
          continue
        entry.since, entry.until = now, now + ALERT_LIST_S
      out.append(entry.alert)
    return out


# Geometry for navRoute

def _segment_distance(points: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
  ab = b - a
  t = np.clip(((points - a) @ ab) / max(float(ab @ ab), 1e-12), 0., 1.)
  return np.linalg.norm(points - (a + t[:, None] * ab), axis=1)


def simplify(path: np.ndarray, tolerance: float = SIMPLIFY_M) -> np.ndarray:
  """Indices of the (longitude, latitude) points Douglas-Peucker keeps at `tolerance` meters. Iterative, so a long route
  cannot hit the recursion limit.

  Douglas-Peucker costs n^2 point distances when each split peels off one point (a zigzag every point of which lies off
  its chord), which held the parse worker for a minute on an 80,000-point document. So it may spend SIMPLIFY_WORK x n log2 n
  distances, about eight times what real routes take; past that, every range still open is split at its middle point
  instead of its farthest, which costs n log2 n more at most. Every dropped point still lies within `tolerance` of the line
  kept around it, and a route that stays within the budget keeps exactly the points Douglas-Peucker keeps."""
  n = len(path)
  if n <= 2:
    return np.arange(n)
  xy = local_meters(path, path[0])
  keep = np.zeros(n, dtype=bool)
  keep[[0, -1]] = True
  budget = SIMPLIFY_WORK * n * math.log2(n)
  stack = [(0, n - 1)]
  while stack:
    a, b = stack.pop()
    if b - a < 2:
      continue
    distance = _segment_distance(xy[a + 1:b], xy[a], xy[b])
    budget -= b - a - 1
    i = int(distance.argmax())
    if distance[i] > tolerance:
      k = a + 1 + i if budget >= 0 else (a + b) // 2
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
  """navd's publishing state: navInstruction at 1 Hz, navRoute on change and every 10 s (every second for 10 s after mapsd
  starts), RawData0 one part per tick."""
  pm: object
  refusing: set = field(default_factory=set)  # services whose last send was refused: navd reports fault msgSize
  next_instruction: float = -np.inf
  next_route: float = -np.inf
  start_until: float = -np.inf  # mapsd started: navRoute goes out every NAV_ROUTE_START_PERIOD until then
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

  def mapsd_started(self, now: float) -> None:
    """managerState shows mapsd running after it was not: it has just started, mid-drive once NavDestination is written
    (DRV-4). It reads navRoute only once it has subscribed, and a msgq subscriber gets nothing sent before its first read,
    so one send now may well be lost, and the map would stay blank until the next NAV_ROUTE_PERIOD. The route goes out on
    this tick and every NAV_ROUTE_START_PERIOD for NAV_ROUTE_START_S; mapsd ignores a route equal to the one it draws."""
    self.next_route = now
    self.start_until = now + NAV_ROUTE_START_S

  def route(self, now: float, route_id: str | None, path: NavPath | None, s: float) -> None:
    """Send the route on change and every NAV_ROUTE_PERIOD (NAV_ROUTE_START_PERIOD while mapsd starts); one empty navRoute
    when a drawn route goes away."""
    if path is None or route_id is None:
      if self.route_key is not None:
        self.route_key = self.window = None
        self.send('navRoute', nav_route_msg(np.empty((0, 2))))
      return
    self.window = path.window(s, self.window if self.route_key is not None and self.route_key[0] == route_id else None)
    key = (route_id, self.window)
    if key != self.route_key or now >= self.next_route:
      if self.send('navRoute', nav_route_msg(path.points[self.window:self.window + NAV_ROUTE_MAX_POINTS])):
        period = NAV_ROUTE_START_PERIOD if now < self.start_until else NAV_ROUTE_PERIOD
        self.route_key, self.next_route = key, now + period

  def log_route(self, route_id: str, parts: list[bytes]) -> None:
    """Queue a route's RawData0 parts, once per route id."""
    if parts and route_id not in self.logged:
      self.logged.add(route_id)
      self.raw.extend(parts)

  def raw_tick(self) -> None:
    """One RawData0 part per tick: the 250 KB queue holds only about four 60 KB messages."""
    if self.raw and self.send(RAW_SERVICE, messaging.new_message(None, valid=True, **{RAW_SERVICE: self.raw[0]})):
      self.raw.popleft()
