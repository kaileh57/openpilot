"""The phone link (plan 2.3, 3): which route the car follows, and what it tells the phone.

- Documents: `prepare()` turns the param's bytes into a parsed route with its maneuvers, navRoute geometry and RawData0 parts
  (navd runs it in its worker thread). `Link.offer()` applies the provider gate, abandoned ids, the reroute handshake and the
  onroad replacement rule, and defers a replacement or a cancel while a maneuver is committed.
- Requests: the car asks for a reroute (off route, skipped or missed maneuver) or a route (bare destination), times out
  after 15 s with a handback, resumes on a late answer, and ends navigation after 3 reroutes within 2 km.
- Status: `TurnPilotNavStatus` is written on every transition and every 60 s while a route is present.
- Phone presence from `TurnPilotPhone` and, on BLE, `SunnylinkLocalBluetoothStatus.connected`.
- `NavDestination` mirrors `{tpRouteId}` only, with the removal rule that tells an athena cancel from a chestnut retry. An
  athena destination is offered once per value, and never drops a running route.
- Expiry 30 minutes after the later of receipt and last activity, on the monotonic clock.
- The route param: the link removes it only while it holds a document the link has read (compare-and-remove), and never leaves
  a refused document there that a restarted navd would drive. A restarted navd reads the last status back: the ids it
  abandoned, and an open reroute request with the same seq.
- A route that reached the link without the car's pose is checked against the first fix onroad; far from the car, it turns
  into a reroute request from the car's pose.

Every failure is loud: a status reason and an alert with its cause. TurnPilot never disengages openpilot (D15).
"""
import json
import math
import time
from dataclasses import asdict, dataclass, replace

import numpy as np

from openpilot.common.swaglog import cloudlog
from openpilot.turnpilot.nav import providers, route_doc
from openpilot.turnpilot.nav.maneuvers import Maneuver, derive
from openpilot.turnpilot.nav.outputs import Alert, Guidance, NavPath, next_maneuver, raw_parts, seconds_left, step_index
from openpilot.turnpilot.nav.position import LOST, OK, Progress
from openpilot.selfdrive.navigation.route import local_meters
from openpilot.turnpilot.nav.route_doc import (ABANDONED, CANCEL, DESTINATION, FAR_FROM_CAR, HEADING_SPEED_MIN, NEAR_CAR_MIN, NOT_PARENT,
                                               PROVIDER, PROVIDERS, STALE, STARTS_BEHIND, UNKNOWN_PROVIDER, Control, Destination, Pose,
                                               Reject, RouteDoc, parse)

ROUTE_KEY = 'TurnPilotRoute'
STATUS_KEY = 'TurnPilotNavStatus'
PHONE_KEY = 'TurnPilotPhone'
DESTINATION_KEY = 'NavDestination'
BLE_STATUS_KEY = 'SunnylinkLocalBluetoothStatus'

PROTO = {'min': 0, 'max': 1}
CAPS = ['v0', 'gz', 'osrm', 'cancel', 'bare_destination', 'lanes', 'keep']
LINKS = ('ble', 'sunnylink', 'ssh', 'local')

EXPIRY_S = 30 * 60.
REROUTE_TIMEOUT_S = 15.
ROUTE_PROMPT_S = 30.  # "Route needed from phone" repeats this often while a bare destination waits
STATUS_REFRESH_S = 60.
CAR_WRITE_S = 1.  # a change confined to the car section is written at most this often: the phone polls status at 1 Hz
REJECT_SHOW_S = 10.  # status shows a rejected document this long, then the route that kept running
REROUTE_CAP = 3  # this many reroutes in a row ...
REROUTE_CAP_M = 2000.  # ... within this much driving end navigation
ARRIVAL_CLEAR_M = 25.  # the route param is removed once the car is this far past the destination (stock navd's rule)
REMOVAL_WINDOW_S = 3.  # NavDestination removal rule: started this long before and after the removal
RETRY_WINDOW_S = 10.  # and no ChestnutRetry or OnroadCycleRequested in this long before it
SAME_MANEUVER_M = 30.  # a replacement whose next maneuver lies this close, with the same kind and side, changes nothing
ABANDONED_LISTED = 8  # status lists this many of the latest abandoned ids, so a restarted navd refuses them too
ABANDONED_KEPT = 64  # the link remembers this many, oldest forgotten first: a manager session's routes, kept small
CARRY_MARGIN_M = 50.  # carried_start looks this far either side of where the replacement was parsed and the car drove since
# status.car is written on a change of the whole section while the next maneuver is near (these phases), a lane need is
# active or a turn prompt is up (next.signal): the phone shows the blinker against what the car asks for (the BLE driving
# topic has none). car.blinker is written on every change, parked and with no route too, so the owner can check the
# stalk's read (0x614) from the app. A change confined to the car section, or to next.signal.state (which follows the
# stalk), is written at most once per CAR_WRITE_S.
CAR_PHASES = ('prepare', 'armed', 'committed', 'executing')
CHECK_ACCURACY_M = NEAR_CAR_MIN  # the near-car check of an unchecked route waits for a fix at least this accurate

# Route states as status reports them (status.v1.json); the intent's NavState for each
IDLE, PENDING, HELD, ACTIVE, REROUTING, REPLACE_PENDING = 'idle', 'pending', 'held', 'active', 'rerouting', 'replace_pending'
SUSPENDED, ARRIVED, ENDED, REJECTED = 'suspended', 'arrived', 'ended', 'rejected'
NAV_STATE = {IDLE: 'idle', PENDING: 'pending', HELD: 'idle', ACTIVE: 'active', REROUTING: 'rerouting', REPLACE_PENDING: 'active',
             SUSPENDED: 'suspended', ARRIVED: 'arrived', ENDED: 'ended'}
EXECUTING = (ACTIVE, REPLACE_PENDING)  # states in which the executor steps the current route

# Alert texts (plan 3, 6)
ROUTE_ACCEPTED = Alert('tpNavInfo', 'Route accepted')
REROUTE_STARTED = Alert('tpNavInfo', 'Rerouting')
RESUMED = Alert('tpNavInfo', 'Navigation resumed')
CANCELLED = Alert('tpNavInfo', 'Route cancelled')
EXPIRED = Alert('tpNavInfo', 'Previous route expired')
ROUTE_NEEDED = Alert('tpNavPrompt', 'Route needed from phone')
PHONE_DISCONNECTED = Alert('tpNavPrompt', 'Phone disconnected: route continues, no reroutes')
NO_NEW_ROUTE = Alert('tpNavHandback', 'No new route')
PHONE_GONE = Alert('tpNavHandback', 'Navigation ended: phone not connected')
REPEATED_REROUTES = Alert('tpNavHandback', 'Navigation ended: repeated reroutes')
GPS_LOST = Alert('tpNavHandback', 'Navigation ended: GPS lost')
ROUTE_UNUSABLE = Alert('tpNavSkip', 'Route not usable: navd error')
ATHENA_IGNORED = Alert('tpNavSkip', 'New destination ignored: cancel the route first')


@dataclass(eq=False)
class Prepared:
  """A document as the worker thread leaves it: parsed, with everything navd derives from it."""
  result: RouteDoc | Control | Reject
  maneuvers: list[Maneuver]
  path: NavPath | None  # navRoute geometry; None when withheld
  parts: list[bytes]  # RawData0 parts; empty when withheld
  withholding: providers.Withholding
  doc_id: str | None = None  # the document's top-level id, so status can name a rejected document
  posed: bool = False  # parsed with the car's pose, so doc.start_s is the car's projection
  raw: bytes | None = None  # the route param's bytes it was parsed from, so navd can put the document back (item 6)
  parent: str | None = None  # a bare destination's parent (handshake rule 5); a route's is doc.parent
  athena: bool = False  # comma connect's setNavDestination, read from NavDestination
  odometer: float | None = None  # navd's odometer when the car's pose for the parse was taken (posed), for carried_start


def _scrub(doc: RouteDoc) -> None:
  """Withholding: no road or destination names anywhere downstream of a gated document (plan 4)."""
  for step in doc.steps:
    step.road, step.spoken, step.banners = '', None, []
  doc.destination = replace(doc.destination, name=None)


def _control_parent(result: Control, raw: bytes | str | dict) -> str | None:
  """A bare destination's `parent`, read from the document (a gz one included): route_doc's Control does not carry it. Any
  value that is not a string counts as none, so rule 5 fails closed."""
  if hasattr(result, 'parent'):
    parent = result.parent
  else:
    try:
      doc = route_doc._load(raw)
      if isinstance(doc, dict) and 'gz' in doc:
        doc = route_doc._gunzip(doc['gz'])
    except (route_doc._Refused, TypeError, ValueError):
      return None
    parent = doc.get('parent') if isinstance(doc, dict) else None
  return parent if isinstance(parent, str) else None


def _loads(raw: bytes) -> object:
  """A document the link has read, for comparing with the route param; None when json cannot read it, such as nesting
  deeper than it goes (NAV-13: a refused document stays the last one offered)."""
  try:
    return json.loads(raw)
  except (ValueError, RecursionError, MemoryError):
    return None


def _drivable(result: RouteDoc | Control | Reject) -> bool:
  """A document a navd holding no route would act on: an executable route, or a bare destination it asks the phone about."""
  if isinstance(result, RouteDoc):
    return providers.executable(result.provider)
  return isinstance(result, Control) and result.kind == DESTINATION


def prepare(raw: bytes | str | dict, pose: Pose | None = None) -> Prepared:
  """Everything navd needs from one document. Pure Python and numpy, so it runs in navd's worker thread."""
  result = parse(raw, pose)
  kept = raw if isinstance(raw, bytes) else None
  if not isinstance(result, RouteDoc):
    parent = _control_parent(result, raw) if isinstance(result, Control) and result.kind == DESTINATION else None
    # A refused document is named only by an id parse() would take (NAV-2, NAV-13); its raw read never raises
    return Prepared(result, [], None, [], providers.WITHHOLD_NOTHING, getattr(result, 'id', None) or route_doc.top_id(raw),
                    raw=kept, parent=parent)
  rules = providers.withhold(result)
  if rules.road_names:
    _scrub(result)
  return Prepared(result, derive(result), None if rules.nav_route else NavPath.of(result), [] if rules.raw_log else raw_parts(result),
                  rules, result.id, pose is not None, kept)


@dataclass(frozen=True)
class Context:
  """What one navd tick knows about the car."""
  now: float  # time.monotonic() on the device
  onroad: bool = False
  pose: Pose | None = None
  accuracy: float | None = None  # m, of the fix behind pose
  progress: Progress | None = None
  odometer: float = 0.  # m driven since navd started, by vEgo
  car: dict | None = None  # status `car` section
  vehicle: dict | None = None  # status `vehicle`: the last car seen (CarParamsPersistent), across drives and boots
  # navd's reason the driver takes the turns of the route the link executes (navd._driver_turns): 'noProfile', 'capLost' or
  # 'degraded'; None while, as far as navd knows, the car steers them. Status route.turns and route.reason
  driver: str | None = None


@dataclass(eq=False)
class Route:
  prepared: Prepared
  received: float  # monotonic time of receipt
  last_active: float  # monotonic time it was last followed onroad
  executable: bool
  checked: bool = False  # passed the near-car check against a fix this drive (parsed with the pose, or checked since)
  # where the car was on it as it took over from the route before (carried_start): navd's tracker starts there, the tick
  # after (navd._start uses it once). None: from doc.start_s, the car's projection when it was parsed
  start_s: float | None = None

  @property
  def doc(self) -> RouteDoc:
    return self.prepared.result

  @property
  def maneuvers(self) -> list[Maneuver]:
    return self.prepared.maneuvers


@dataclass
class Request:
  seq: int
  kind: str  # 'reroute' or 'route'
  reason: str | None
  since: float  # monotonic
  since_ms: int  # wall clock, for the phone
  pose: dict | None
  avoid: dict | None
  timed_out: bool = False


@dataclass(frozen=True)
class Shown:
  """The route status describes when no route is held: the last one that ended, or a rejected document."""
  id: str | None
  state: str
  reason: str | None
  provider: str | None = None
  until: float = math.inf


@dataclass(frozen=True)
class Previous:
  """The last TurnPilotNavStatus of a navd that ran earlier in this boot, checked field by field (NAV-7)."""
  route_id: str | None = None
  state: str | None = None
  reason: str | None = None
  received: float | None = None  # monotonic
  last_active: float | None = None  # monotonic
  request_seq: int = 0  # the last request seq issued, so request numbers never repeat within the boot
  reroute: dict | None = None  # an open reroute request: {seq, reason, since_ms, pose, avoid}
  abandoned: tuple[str, ...] = ()


def _finite(value: object) -> bool:
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return False
  try:
    return math.isfinite(value)
  except OverflowError:  # an integer too large for a float
    return False


def _number(value: object) -> float | None:
  return float(value) if _finite(value) and value >= 0 else None


def _count(value: object) -> int | None:
  return value if isinstance(value, int) and not isinstance(value, bool) and value >= 0 else None


def _text(value: object) -> str | None:
  return value if isinstance(value, str) and value else None


def _point(obj: dict) -> bool:
  lat, lon = obj.get('lat'), obj.get('lon')
  return _finite(lat) and _finite(lon) and abs(lat) <= 90 and abs(lon) <= 180


def _pose(value: object) -> dict | None:
  ok = isinstance(value, dict) and _point(value) and (value.get('bearing') is None or _finite(value['bearing'])) and \
    all(value.get(k) is None or _number(value[k]) is not None for k in ('speed', 'acc'))
  return value if ok else None


def _avoid(value: object) -> dict | None:
  ok = isinstance(value, dict) and _point(value) and _count(value.get('step')) is not None and \
    value.get('kind') in ('none', 'turn', 'keep', 'manual', 'arrive') and value.get('side') in ('none', 'left', 'right')
  return value if ok else None


def _previous(value: object) -> Previous | None:
  """What TurnPilotNavStatus held when navd started. navd is its only writer (params_guard blocks remote writes), but a value
  of the wrong type is dropped rather than trusted: a list or a string in place of the document, or a time that is not a
  finite number, never blocks a route."""
  if not isinstance(value, dict):
    if value is not None:
      cloudlog.event('turnpilot.previous_status_ignored', kind=type(value).__name__, error=True)
    return None
  route = value.get('route') if isinstance(value.get('route'), dict) else {}
  state = route.get('state') if route.get('state') in (*NAV_STATE, REJECTED) else None
  request = value.get('request') if isinstance(value.get('request'), dict) else {}
  seq = _count(request.get('seq')) or 0
  issued = max(seq, _count(value.get('request_seq')) or 0)
  reroute = None
  if seq and request.get('kind') == 'reroute':
    reroute = {'seq': seq, 'reason': _text(request.get('reason')), 'since_ms': _count(request.get('since_ms')) or wall_ms(),
               'pose': _pose(request.get('pose')), 'avoid': _avoid(request.get('avoid'))}
  listed = value.get('abandoned') if isinstance(value.get('abandoned'), list) else []
  abandoned = tuple(dict.fromkeys(i for i in listed if _text(i)))[-ABANDONED_LISTED:]
  return Previous(_text(route.get('id')), state, _text(route.get('reason')), _number(route.get('received_mono')),
                  _number(value.get('last_active_mono')), issued, reroute, abandoned)


def wall_ms() -> int:
  """Wall-clock milliseconds for the phone's display only. Every navd timer runs on the monotonic clock."""
  return int(time.time() * 1000)  # noqa: TID251


def phone_presence(phone: object, ble: object) -> tuple[str, str | None]:
  """(state, link) from the TurnPilotPhone hello and the BLE status. Only BLE has a liveness signal (plan 3.4): 0 connected
  sessions is lost, 1 or more is present. Every other link, or no hello, is unknown."""
  link = phone.get('link') if isinstance(phone, dict) else None
  link = link if link in LINKS else None
  connected = ble.get('connected') if isinstance(ble, dict) else None
  if link == 'ble' and isinstance(connected, int) and not isinstance(connected, bool):
    return ('ok' if connected >= 1 else 'lost'), link
  return 'unknown', link


def describe(maneuver: Maneuver) -> str:
  """A maneuver in a few words, for "New route: <next maneuver>". The road is empty when withheld."""
  if maneuver.kind == 'arrive':
    words = 'Arrive'
  elif maneuver.kind == 'manual':
    words = {'uturn': 'U-turn', 'roundabout': 'Roundabout'}.get(maneuver.action, 'Manual turn')
  elif maneuver.kind in ('turn', 'keep') and maneuver.side in ('left', 'right'):
    words = f'{maneuver.kind.capitalize()} {maneuver.side}'
  else:
    words = 'Continue'
  return f'{words}: {maneuver.road}' if maneuver.road else words


def _provider(provider: str | None) -> str | None:
  """Status names a provider the contract does not know as 'unknown' (status.v1.json)."""
  return provider if provider is None or provider in (*PROVIDERS, UNKNOWN_PROVIDER) else UNKNOWN_PROVIDER


def carried_start(old: Route, progress: Progress | None, doc: RouteDoc, travelled: float | None = None) -> float | None:
  """Where the car is on `doc` as it takes over from `old`: the car's s on old (its tracker's, fix-corrected or dead
  reckoned) as a point on old's path, projected onto doc. A replacement parsed while a turn is committed takes over once the
  turn winds down, up to WIND_HOLD_S later and 40 m on: its doc.start_s, the car's projection when it was parsed, then lies
  behind the car, with the turn just taken ahead of it. None without a usable s, or off doc.

  Where doc passes that point more than once (review3 M2: a replacement back over the car's own road), the car's heading,
  old's direction at s, picks the pass it drives along; with none along it, the nearest, as before. With `travelled`, the
  odometer meters since doc was parsed with the car's pose, only the part of doc from CARRY_MARGIN_M before doc.start_s to
  CARRY_MARGIN_M past doc.start_s + travelled counts: the same street twice the same way is then the pass the parse chose."""
  if progress is None or progress.off_route is not None or not math.isfinite(progress.s) or not math.isfinite(progress.s_std):
    return None
  path, path_s = old.doc.path, old.doc.path_s
  lon, lat = (float(np.interp(progress.s, path_s, path[:, i])) for i in (0, 1))
  k = int(np.clip(np.searchsorted(path_s, progress.s, side='right') - 1, 0, len(path_s) - 2))
  east, north = local_meters(path[k + 1], path[k])
  bearing = math.degrees(math.atan2(east, north)) if east or north else None
  window = None
  if travelled is not None and math.isfinite(travelled):
    window = (doc.start_s - CARRY_MARGIN_M, doc.start_s + max(travelled, 0.) + CARRY_MARGIN_M)
  for heading in dict.fromkeys((bearing, None)):
    try:
      return route_doc._start(doc, Pose(lat, lon, heading, HEADING_SPEED_MIN if heading is not None else 0.), window)
    except route_doc._Refused as e:
      if e.reject.cause != STARTS_BEHIND:
        return None
  return None


def _ahead(route: Route, s: float) -> Maneuver | None:
  return next((m for m in route.maneuvers if m.kind != 'none' and m.s > s), None)


def _same(a: Maneuver | None, b: Maneuver | None) -> bool:
  if a is None or b is None:
    return a is b
  apart = math.hypot((a.lon - b.lon) * math.cos(math.radians(a.lat)), a.lat - b.lat) * 111_195.
  return a.kind == b.kind and a.side == b.side and apart <= SAME_MANEUVER_M


class Mirror:
  """`NavDestination` = {tpRouteId} for the stock panel gate, and the rule that tells an athena clearNavDestination (a cancel)
  from the manager clearing offroad keys during a chestnut retry (plan 2.3)."""

  def __init__(self, params) -> None:
    self.params = params
    self.route_id: str | None = None  # the id navd mirrors; None when navd owns no mirror
    self.removed_at: float | None = None  # when navd saw its mirror gone
    self.started_before = False  # started had been true for REMOVAL_WINDOW_S at that moment
    self.started_since: float | None = None
    self.retry_at = -math.inf  # last rising edge of ChestnutRetry or OnroadCycleRequested
    self.retry_flags = (False, False)

  def set(self, route_id: str) -> None:
    # blocking, so the next poll can never read a write still in flight as a removal
    self.params.put(DESTINATION_KEY, {'tpRouteId': route_id}, block=True)
    self.route_id, self.removed_at = route_id, None

  def clear(self) -> None:
    """Remove navd's own mirror. A value someone else wrote (an athena destination) stays."""
    value = self.params.get(DESTINATION_KEY) if self.route_id is not None else None
    if isinstance(value, dict) and value.get('tpRouteId') == self.route_id:
      self.params.remove(DESTINATION_KEY)
    self.route_id, self.removed_at = None, None

  def observe(self, now: float, started: bool) -> None:
    """Every tick, from deviceState.started."""
    if not started:
      self.started_since = None
    elif self.started_since is None:
      self.started_since = now

  def poll(self, now: float, value: object, flags: tuple[bool, bool]) -> None:
    """At 2 Hz: the NavDestination value and (ChestnutRetry, OnroadCycleRequested). hardwared clears OnroadCycleRequested
    at once and ChestnutRetry stays set for the ignition cycle, so only rising edges count, and the started window is the
    real guard."""
    if any(flag and not prev for flag, prev in zip(flags, self.retry_flags, strict=True)):
      self.retry_at = now
    self.retry_flags = flags
    if self.route_id is None:
      return
    if value is None and self.removed_at is None:
      self.removed_at = now
      self.started_before = self.started_since is not None and now - self.started_since >= REMOVAL_WINDOW_S
    elif isinstance(value, dict) and value.get('tpRouteId') not in (None, self.route_id):
      self.set(self.route_id)  # another route's mirror, such as a stale queued write: ours is the route that runs

  def decide(self, now: float, started: bool, offroad: bool) -> str | None:
    """'cancel' when a removal meets every condition of the rule, 'remirror' as soon as one fails, None while it waits."""
    if self.removed_at is None:
      return None
    if not started or offroad or not self.started_before or self.retry_at >= self.removed_at - RETRY_WINDOW_S:
      return 'remirror'
    return 'cancel' if now - self.removed_at >= REMOVAL_WINDOW_S else None


@dataclass(frozen=True)
class StatusKey:
  """What decides a status write: main, everything the phone acts on, and car, the watched part of the car section and
  next.signal.state."""
  main: object
  car: object = None


class StatusWriter:
  """Writes TurnPilotNavStatus on every transition and every STATUS_REFRESH_S while a route is present. A transition
  confined to the car section or next.signal.state (a StatusKey whose main part is unchanged) is written at most once per
  CAR_WRITE_S: a hand resting on the wheel flips car.pilot, and a stalk at the detent edge the signal's state, faster than
  the phone polls, and each write is a fsync'd params file. Its latest
  state lands within CAR_WRITE_S, on the first tick after. Params.put is non-blocking by default, so a write never stalls
  the 20 Hz loop."""

  def __init__(self, params) -> None:
    self.params = params
    self.seq = 0
    self.key: object = None
    self.last_write = -math.inf
    self.last: dict | None = None

  def write(self, doc: dict, key: object, now: float, refresh: bool) -> bool:
    if key == self.key:
      if not (refresh and now - self.last_write >= STATUS_REFRESH_S):
        return False
    elif isinstance(key, StatusKey) and isinstance(self.key, StatusKey) and key.main == self.key.main and \
         now - self.last_write < CAR_WRITE_S:
      return False
    self.seq += 1
    doc['seq'] = self.seq
    self.params.put(STATUS_KEY, doc)
    self.key, self.last_write, self.last = key, now, doc
    return True


class Link:
  def __init__(self, params, boot: str) -> None:
    self.params = params
    self.boot = boot
    self.state = IDLE
    self.reason: str | None = None
    self.route: Route | None = None
    self.destination: Control | None = None  # a bare destination waiting for a route
    self.destination_doc: Prepared | None = None  # the document it came in
    self.destination_since = 0.  # monotonic time it arrived
    # ('route', (Prepared, answered)), ('destination', Prepared) or ('cancel', reason), released when free
    self.deferred: tuple[str, object] | None = None
    self.request: Request | None = None
    self.request_seq = 0
    self.abandoned: dict[str, None] = {}  # ids the link gave up on, in order; never taken again
    self.marks: list[float] = []  # odometer at each reroute since the last completed maneuver
    self.shown: Shown | None = None
    self.committed = False  # the executor's last word: a maneuver is committed
    self.phone_state, self.phone_link = 'unknown', None
    self.phone: dict | None = None
    self.alerts: list[Alert] = []  # raised since navd last took them
    self.last_alert: Alert | None = None
    self.alert_seq = 0  # counts raises, so raising the same alert again is a status transition
    self.next_route_prompt = math.inf
    self.mirror = Mirror(params)
    self.status = StatusWriter(params)
    self.offroad_param = False
    self.athena_seen: object = None  # the athena NavDestination value last offered: each value is offered once
    self.offered_raw: bytes | None = None  # the route param document last offered
    self.fresh = True  # this tick's progress and guidance describe the route the link holds (not one it just replaced)
    # A navd restart within one boot keeps receipt and activity times, abandoned ids and an open reroute request (NAV-5, -7)
    self.previous = _previous(params.get(STATUS_KEY))
    self.reopen = self.previous  # read back at the first tick, which brings the clock
    self.restoring: str | None = None  # the abandoned route a reopened request belongs to, until its document is read
    self.restoring_since = 0.  # monotonic time of the restore, for expiry
    self.arrived_id: str | None = None  # the route a restarted navd found arrived: never taken again (_restore)

  # Alerts and small helpers

  def raise_alert(self, alert: Alert) -> None:
    self.alerts.append(alert)
    self.last_alert = alert
    self.alert_seq += 1

  def take_alerts(self) -> list[Alert]:
    alerts, self.alerts = self.alerts, []
    return alerts

  @property
  def current_id(self) -> str | None:
    return self.route.doc.id if self.route is not None else None

  @property
  def nav_state(self) -> str:
    return NAV_STATE[self.state]

  @property
  def executing(self) -> bool:
    return self.route is not None and self.route.executable and self.state in EXECUTING

  @property
  def guarded(self) -> str | None:
    """Handshake rule 5 applies onroad: while the link holds a route the car drives (or, after a navd restart, waits to read
    back the one it abandoned), a replacement must name it as parent. Returns that id."""
    if self.route is not None and self.route.executable and self.state not in (ENDED, ARRIVED):
      return self.route.doc.id
    return self.restoring

  @property
  def running(self) -> str | None:
    """status route.running: the route the car drives (any state, arrived until the arrival is final), or, after a navd
    restart, the one it waits to read back. route.id, except while status shows a refused document (REJECT_SHOW_S): the
    phone keeps that route's readouts and names it as parent. Whenever `guarded` names a route, it is this one."""
    if self.route is not None and self.route.executable:
      return self.route.doc.id
    return self.restoring

  @property
  def waiting(self) -> str | None:
    """status route.waiting: the id of a document the link took and holds until the turn winds down (deferred), a route or
    a bare destination. A cancel naming it ends guidance (`cancels`)."""
    if self.deferred is None or self.deferred[0] == 'cancel':
      return None
    kind, value = self.deferred
    return (value[0] if kind == 'route' else value).doc_id

  def cancels(self, cancel_id: str | None) -> bool:
    """A cancel the link takes: one with no id, or naming the route it holds, the bare destination it waits on, the route a
    restarted navd waits to read back, or the document waiting for the turn to wind down. navd's quick cancel asks too."""
    pending = self.destination.id if self.destination is not None else None
    return cancel_id is None or cancel_id in (self.current_id, pending, self.restoring, self.waiting)

  def _abandon(self, route_id: str) -> None:
    """The link never takes this id again, for the rest of the manager session (status lists the latest for a restarted
    navd). An id already listed keeps its place. The oldest beyond ABANDONED_KEPT are forgotten."""
    self.abandoned.setdefault(route_id, None)
    while len(self.abandoned) > ABANDONED_KEPT:
      del self.abandoned[next(iter(self.abandoned))]

  @property
  def kept(self) -> Prepared | None:
    """The document the route param should hold after one the link did not take (item 6): the route or bare destination
    waiting to replace the current one, else the waiting bare destination, else the current route, unless the reroute
    handshake abandoned it or the car arrived on it. None, with a cancel waiting or no route: then the link removes a
    refused document that a restarted navd would act on (offer). An arrived route is not put back: a navd restart while
    status shows the refusal would read it back as a new route (review5 F2)."""
    if self.deferred is not None:
      kind, value = self.deferred
      return value[0] if kind == 'route' else value if kind == 'destination' else None
    if self.destination is not None:
      return self.destination_doc
    if self.route is None or self.route.doc.id in self.abandoned or self.state == ARRIVED:
      return None
    return self.route.prepared

  def _remove_route_param(self, candidates: tuple[bytes | None, ...], why: str) -> None:
    """Compare-and-remove (NAV-9): the route param goes only while it holds one of these documents, compared by content
    because Params and BLE re-serialize. Anything else is a write the link has not read yet; the next poll reads it."""
    try:
      value = self.params.get(ROUTE_KEY)
    except (RecursionError, MemoryError):
      # NAV-13: Params decodes the JSON itself, and a document nested deeper than json reads raises. parse refused it
      # (format, with its alert) and nothing drives it, so it stays, and navigation still ends.
      cloudlog.event('turnpilot.route_param_kept', why=why, route_id=None, unreadable=True, error=True)
      return
    if value is None:
      return
    if any(raw is not None and _loads(raw) == value for raw in candidates):
      self.params.remove(ROUTE_KEY)
    else:
      cloudlog.event('turnpilot.route_param_kept', why=why, route_id=route_doc.top_id(value))

  def _restore(self, ctx: Context) -> None:
    """Once, at a restarted navd's first tick (NAV-5): the ids the last navd abandoned stay refused, and its open reroute
    request reopens with the same seq, pose and avoid point, so an answer in flight is still taken. The abandoned route waits
    as before the restart, not executing, until its document is read back (`_offer_route`)."""
    previous, self.reopen = self.reopen, None
    if previous is None:
      return
    self.abandoned.update(dict.fromkeys(previous.abandoned))
    self.request_seq = max(self.request_seq, previous.request_seq)
    if previous.state == ARRIVED and previous.route_id is not None:
      # arrived before the restart: the arrival stands. Not yet final, the document read back is not taken again (review4
      # F3: it was, as a new route with "Route accepted"), and the mirror the last navd wrote for it goes as the final
      # arrival's would (review5 F3). Final, the id is already abandoned and a resend is refused as without a restart
      if previous.route_id not in self.abandoned:
        self.arrived_id = previous.route_id
        self._abandon(previous.route_id)
        self.mirror.route_id = previous.route_id
        self.mirror.clear()
      self._set_state(ARRIVED)
      self.shown = Shown(previous.route_id, ARRIVED, None)
      cloudlog.event('turnpilot.arrival_restored', route_id=previous.route_id)
      return
    reroute = previous.reroute
    held = previous.state in (REROUTING, SUSPENDED) and previous.route_id in self.abandoned
    route_id = previous.route_id if held else previous.abandoned[-1] if previous.abandoned else None
    if reroute is None or route_id is None or self.route is not None or self.destination is not None:
      return
    timed_out = held and previous.state == SUSPENDED
    self.request = Request(reroute['seq'], 'reroute', reroute['reason'], ctx.now, reroute['since_ms'], reroute['pose'],
                           reroute['avoid'], timed_out)
    self.restoring, self.restoring_since = route_id, ctx.now
    self._set_state(*((previous.state, previous.reason) if held else (REROUTING, reroute['reason'])))
    cloudlog.event('turnpilot.request_reopened', seq=reroute['seq'], route_id=route_id, timed_out=timed_out)

  def _set_state(self, state: str, reason: str | None = None) -> None:
    if (state, reason) != (self.state, self.reason):
      cloudlog.event('turnpilot.nav_state', state=state, reason=reason, route_id=self.current_id)
    self.state, self.reason = state, reason

  def _reject(self, now: float, prepared: Prepared | None, reject: Reject, provider: str | None = None) -> bool:
    doc_id = prepared.doc_id if prepared is not None else None
    cloudlog.event('turnpilot.route_rejected', route_id=doc_id, cause=reject.cause, detail=reject.detail, error=True)
    self.shown = Shown(doc_id, REJECTED, reject.cause, provider, now + REJECT_SHOW_S)
    self.raise_alert(Alert('tpNavSkip', reject.text))
    return False

  def unusable(self, now: float) -> None:
    """navd failed to process a document (a bug, logged with its traceback): the phone and the driver hear about it."""
    self.shown = Shown(None, REJECTED, 'error', None, now + REJECT_SHOW_S)
    self.raise_alert(ROUTE_UNUSABLE)

  def _end(self, state: str, reason: str | None, alert: Alert | None) -> None:
    """Navigation ends: the mirror goes, the request closes, and so does the route param while it holds a document the link
    has read (the route, a waiting one, or the cancel); a document the phone wrote since stays for the next poll (NAV-9).
    openpilot keeps driving."""
    route_id = self.current_id or (self.destination.id if self.destination is not None else None) or self.restoring
    if route_id is not None:
      self._abandon(route_id)  # ended (cancelled, expired, arrived, repeated reroutes): a resend, as on a reconnect, is refused
    provider = self.route.doc.provider if self.route is not None else None
    waiting = self.kept
    self._remove_route_param((self.offered_raw, self.route.prepared.raw if self.route is not None else None,
                              self.destination_doc.raw if self.destination_doc is not None else None,
                              waiting.raw if waiting is not None else None), state)
    self.mirror.clear()
    self.route = self.destination = self.destination_doc = self.request = self.deferred = self.restoring = None
    self.marks = []
    self.next_route_prompt = math.inf
    self._set_state(state, reason)
    self.shown = Shown(route_id, state, reason, provider)
    if alert is not None:
      self.raise_alert(alert)

  # Documents

  def offer(self, prepared: Prepared, ctx: Context) -> bool:
    """A new document from the route param (or an athena destination). Returns whether the link took it (applied, waiting
    or held); False when it rejected or ignored it, and then navd puts `kept` back in the param (item 6). When there is
    nothing to put back, a refused document that a restarted navd would act on leaves the param here (NAV-5)."""
    self._restore(ctx)
    if prepared.raw is not None:
      self.offered_raw = prepared.raw
    if prepared.posed and prepared.odometer is None:
      prepared.odometer = ctx.odometer  # navd records it as it submits the parse; this is the next best
    taken = self._offer(prepared, ctx)
    if not taken and prepared.raw is not None and _drivable(prepared.result) and (self.kept is None or self.kept.raw is None):
      self._remove_route_param((prepared.raw,), 'refused')
    return taken

  def _offer(self, prepared: Prepared, ctx: Context) -> bool:
    result = prepared.result
    if isinstance(result, Reject):
      return self._reject(ctx.now, prepared, result)
    if isinstance(result, Control) and result.kind == CANCEL:
      return self._cancel_doc(result, ctx)
    if isinstance(result, Control):
      if result.id is not None and result.id in self.abandoned:
        return self._reject(ctx.now, prepared, Reject(ABANDONED, result.id))
      if ctx.onroad and (held := self.guarded) is not None and prepared.parent != held:
        if prepared.athena:
          return self._athena_refused(held, ctx)
        return self._reject(ctx.now, prepared, Reject(NOT_PARENT, f'destination parent {prepared.parent}, current {held}'))
      self._wait_free(('destination', prepared), ctx)
      return True
    return self._offer_route(prepared, result, ctx)

  def _athena_refused(self, held: str, ctx: Context) -> bool:
    """comma connect's setNavDestination while a route runs (NAV-6): no parent can name that route, and nothing confirms a
    drop mid-drive, so the route keeps running. The driver hears why, status shows the refusal, and NavDestination names the
    running route again."""
    cloudlog.event('turnpilot.route_rejected', route_id=None, cause=NOT_PARENT, detail='athena destination while a route runs',
                   error=True)
    self.shown = Shown(None, REJECTED, NOT_PARENT, None, ctx.now + REJECT_SHOW_S)
    self.raise_alert(ATHENA_IGNORED)
    self.mirror.set(held)
    return False

  def _cancel_doc(self, cancel: Control, ctx: Context) -> bool:
    if not self.cancels(cancel.id):
      cloudlog.event('turnpilot.cancel_ignored', cancel_id=cancel.id, route_id=self.current_id)
      return False
    self._cancel('cancelled', ctx)
    return True

  def _cancel(self, reason: str, ctx: Context) -> None:
    """Navigation ends, once no turn is committed. A document waiting for the turn is dropped now, never takes over, and is
    not taken again: the cancel takes its place (APP_FINDINGS trip-end-ignored-while-answer-waits)."""
    if (dropped := self.waiting) is not None:
      self._abandon(dropped)
      if self.route is not None and self.route.doc.id in self.abandoned:
        # a reroute request stays open until the cancel applies: its route stays the latest abandoned, the one a restarted
        # navd reads back (_restore)
        self.abandoned.pop(self.route.doc.id)
        self._abandon(self.route.doc.id)
      cloudlog.event('turnpilot.waiting_dropped', route_id=dropped, reason=reason)
      self.deferred = None
      if self.state == REPLACE_PENDING:
        self._set_state(ACTIVE)
    self._wait_free(('cancel', reason), ctx)

  def _offer_route(self, prepared: Prepared, doc: RouteDoc, ctx: Context) -> bool:
    if doc.id is not None and (doc.id == self.arrived_id or (self.state == ARRIVED and doc.id == self.current_id)):
      # the route the car arrived on, resent (a phone reconnect) or read back by a restarted navd: the trip is over, so it is
      # not taken again and nothing plays (review4 F3). The param does not keep it (kept): offer removes the resend
      cloudlog.event('turnpilot.arrived_route_ignored', route_id=doc.id)
      return False
    executable = providers.executable(doc.provider)
    if doc.id in self.abandoned:
      if doc.id == self.restoring and executable and self.route is None and self.destination is None:
        return self._readopt(prepared, ctx)
      return self._reject(ctx.now, prepared, Reject(ABANDONED, doc.id), doc.provider)
    if not executable:
      # Onroad, or offroad over a stored route the car may drive (NAV-14): refused, and the stored route stays (D1 either way)
      if ctx.onroad or self.executing:
        return self._reject(ctx.now, prepared, Reject(PROVIDER, doc.provider), doc.provider)
      self._hold(prepared, ctx)
      return True
    answered = False
    if doc.answers is not None and self.request is not None:
      if doc.answers != self.request.seq:
        return self._reject(ctx.now, prepared, Reject(STALE, f'answers {doc.answers}, open request {self.request.seq}'), doc.provider)
      answered = True
    elif ctx.onroad and (held := self.guarded) is not None:
      if doc.answers is not None:
        return self._reject(ctx.now, prepared, Reject(STALE, f'answers {doc.answers}, no open request'), doc.provider)
      if doc.parent != held:
        return self._reject(ctx.now, prepared, Reject(NOT_PARENT, f'parent {doc.parent}, current {held}'), doc.provider)
    self._wait_free(('route', (prepared, answered)), ctx)
    return True

  def _readopt(self, prepared: Prepared, ctx: Context) -> bool:
    """A restarted navd reads back the route its predecessor abandoned (NAV-5): held as before the restart, in the reopened
    request's state, so it never executes, the phone still finds its destination, and the answer to the request is taken."""
    doc: RouteDoc = prepared.result
    received, last_active = self._times(doc.id, ctx.now)
    self.route = Route(prepared, received, last_active, executable=True)
    self.restoring, self.shown = None, None
    self.mirror.set(doc.id)
    cloudlog.event('turnpilot.route_readopted', route_id=doc.id, state=self.state)
    return True

  def _times(self, route_id: str, now: float) -> tuple[float, float]:
    """Receipt and last activity of a route the last navd of this boot held (status), each kept only when it is not later
    than now (NAV-7). Otherwise both are now."""
    previous, self.previous = self.previous, None
    if previous is None or previous.route_id != route_id:
      return now, now
    received = previous.received if previous.received is not None and previous.received <= now else now
    last_active = previous.last_active if previous.last_active is not None and previous.last_active <= now else received
    if (received, last_active) == (now, now) and (previous.received, previous.last_active) != (None, None):
      cloudlog.event('turnpilot.previous_times_ignored', route_id=route_id, received=previous.received,
                     last_active=previous.last_active, now=now)
    return received, last_active

  def _hold(self, prepared: Prepared, ctx: Context) -> None:
    """Offroad, a document D1 does not let the car drive: parsed, validated and reported, never executed."""
    self.mirror.clear()
    self.route = Route(prepared, ctx.now, ctx.now, executable=False)
    self.destination = self.destination_doc = self.request = self.restoring = None
    self.shown = None
    self._set_state(HELD, PROVIDER)

  def _wait_free(self, action: tuple[str, object], ctx: Context) -> None:
    """Nothing replaces or cancels a committed maneuver: the action waits for its terminal phase. A replacement of the
    route that runs shows replace_pending. A reroute answer waiting behind the abandoned route's wind-down keeps the state
    it found (rerouting, or suspended once timed out): replace_pending is an executing state, and the abandoned route must
    not execute again, nor raise a further reroute that would discard the answer."""
    if ctx.onroad and self.committed and self.route is not None:
      self.deferred = action
      if action[0] == 'route' and self.state in EXECUTING:
        self._set_state(REPLACE_PENDING)
      return
    self._apply(action, ctx)

  def _apply(self, action: tuple[str, object], ctx: Context) -> None:
    kind, value = action
    if kind == 'cancel':
      self._end(ENDED, str(value), CANCELLED)
    elif kind == 'destination':
      self._wait_for_route(value, ctx)
    else:
      prepared, answered = value
      self._activate(prepared, answered, ctx)

  def _wait_for_route(self, prepared: Prepared, ctx: Context) -> None:
    """A bare destination: state pending, a route request with the car's pose, and the prompt every 30 s."""
    self.mirror.clear()
    self.route, self.destination, self.destination_doc, self.shown, self.restoring = None, prepared.result, prepared, None, None
    self.destination_since = ctx.now
    self._set_state(PENDING)
    self._open_request('route', 'destination', ctx, None)
    self.next_route_prompt = ctx.now

  def _activate(self, prepared: Prepared, answered: bool, ctx: Context) -> None:
    doc: RouteDoc = prepared.result
    old, late = self.route, self.request is not None and self.request.timed_out
    # a replacement of the route the car drives (not a reroute answer, nor one after a suspension: the old route's s may
    # then lie on a road the car has left, or be dead reckoned through a long GPS loss)
    replacing = old is not None and old.executable
    following = replacing and self.state in EXECUTING
    received, last_active = self._times(doc.id, ctx.now)
    self.route = Route(prepared, received, last_active, executable=True, checked=prepared.posed)
    self.destination = self.destination_doc = self.request = self.deferred = self.restoring = None
    self.shown = None
    self.next_route_prompt = math.inf
    self._set_state(ACTIVE)
    self.mirror.set(doc.id)
    phone = self.phone or {}
    cloudlog.event('turnpilot.route_accepted', route_id=doc.id, provider=doc.provider, answered=answered, onroad=ctx.onroad,
                   phone_link=phone.get('link'), phone_ver=phone.get('ver'))
    if not self._near_car(ctx):
      return  # parsed without the car's pose, and far from it: rerouting instead
    s = ctx.progress.s if ctx.progress is not None else 0.
    if following and ctx.onroad:
      travelled = ctx.odometer - prepared.odometer if prepared.posed and prepared.odometer is not None else None
      self.route.start_s = carried_start(old, ctx.progress, doc, travelled)
    here = doc.start_s if self.route.start_s is None else self.route.start_s
    before, after = (_ahead(old, s) if replacing else None), _ahead(self.route, here)
    if replacing and not _same(before, after) and after is not None:
      self.raise_alert(Alert('tpNavPrompt', f'New route: {describe(after)}'))
    elif not late:
      self.raise_alert(ROUTE_ACCEPTED)
    if late:
      self.raise_alert(RESUMED)

  def _near_car(self, ctx: Context) -> bool:
    """route_doc's near-car check, for a route the link holds that has not passed it this drive (NAV-12): one stored
    offroad and resumed, or parsed offroad and collected onroad. It waits for a fix within CHECK_ACCURACY_M. A route far from
    the car, or running against its heading, becomes a reroute request from the car's pose, with the cause on tpNavSkip.
    Returns False then."""
    route = self.route
    if not ctx.onroad or not self.executing or route.checked or ctx.pose is None or ctx.accuracy is None or \
       ctx.accuracy > CHECK_ACCURACY_M:
      return True
    try:
      route_doc._start(route.doc, ctx.pose)
    except route_doc._Refused as e:
      if e.reject.cause not in (FAR_FROM_CAR, STARTS_BEHIND):
        return True  # a pose route_doc cannot use: the next fix
      cloudlog.event('turnpilot.route_far', route_id=route.doc.id, cause=e.reject.cause, detail=e.reject.detail, error=True)
      self.raise_alert(Alert('tpNavSkip', e.reject.text))
      self.request_reroute(e.reject.cause, ctx)
      return False
    route.checked = True
    return True

  # Requests

  def _open_request(self, kind: str, reason: str, ctx: Context, avoid: dict | None) -> None:
    self.request_seq += 1
    pose = None
    if ctx.pose is not None:
      pose = {'lat': ctx.pose.lat, 'lon': ctx.pose.lon, 'bearing': ctx.pose.bearing, 'speed': max(ctx.pose.speed, 0.),
              'acc': ctx.accuracy}
    self.request = Request(self.request_seq, kind, reason, ctx.now, wall_ms(), pose, avoid)
    cloudlog.event('turnpilot.nav_request', seq=self.request_seq, kind=kind, reason=reason)

  def request_reroute(self, reason: str, ctx: Context, avoid: int | None = None) -> None:
    """Abandon the current route and ask the phone for a new one (plan 3.6). The third in a row within 2 km ends navigation."""
    if self.route is None:
      return
    self._abandon(self.route.doc.id)
    self.marks = [*self.marks, ctx.odometer][-REROUTE_CAP:]
    if len(self.marks) == REROUTE_CAP and self.marks[-1] - self.marks[0] <= REROUTE_CAP_M:
      return self._end(ENDED, 'repeatedReroutes', REPEATED_REROUTES)
    target = self.route.maneuvers[avoid] if avoid is not None and 0 <= avoid < len(self.route.maneuvers) else None
    avoid_doc = None if target is None else {'step': target.step, 'lat': target.lat, 'lon': target.lon, 'kind': target.kind,
                                            'side': target.side}
    self._open_request('reroute', reason, ctx, avoid_doc)
    self.deferred = None
    self._set_state(REROUTING, reason)
    self.raise_alert(REROUTE_STARTED)

  # Every tick

  def update(self, ctx: Context, guidance: Guidance) -> None:
    self._restore(ctx)
    self.committed = guidance.committed
    held = self.route
    if self.deferred is not None and not (ctx.onroad and self.committed):
      action, self.deferred = self.deferred, None
      self._apply(action, ctx)
    # navd tracked and stepped the route held before a release on this tick: that progress and guidance are not the new
    # route's, so they neither judge it nor go into its status (NAV-16). The next tick brings its own.
    self.fresh = self.route is held
    if self.route is not None and ctx.onroad:
      self.route.last_active = ctx.now  # a route in hand while driving is in use, whatever its state
    elif self.restoring is not None and ctx.onroad:
      self.restoring_since = ctx.now
    if self.fresh:
      self._near_car(ctx)
      self._guidance(ctx, guidance)
      self._progress(ctx)
    self._timeouts(ctx)

  def _guidance(self, ctx: Context, guidance: Guidance) -> None:
    if not self.executing:
      return
    if guidance.done:
      self.marks = []
    if guidance.reroute is not None:
      self.request_reroute(guidance.reroute.reason, ctx, guidance.reroute.avoid)
    elif guidance.arrived and self.state != ARRIVED:
      self._set_state(ARRIVED)

  def _progress(self, ctx: Context) -> None:
    """Off route and GPS loss (plan 3.6, 5.1). Neither touches a committed maneuver: done and the clear run on yaw."""
    progress = ctx.progress
    if self.route is None or not self.route.executable or progress is None or self.committed:
      return
    gps_lost = self.state == SUSPENDED and self.reason == 'gpsLost'
    if progress.off_route is not None and (self.state in EXECUTING or gps_lost):
      self.request_reroute('offRoute', ctx)  # a fix returned far from the route, or the car left it
    elif self.state in EXECUTING and progress.gps_state == LOST:
      self._set_state(SUSPENDED, 'gpsLost')
      self.raise_alert(GPS_LOST)
    elif gps_lost and progress.gps_state == OK:
      self._set_state(ACTIVE)
      self.raise_alert(RESUMED)

  def _timeouts(self, ctx: Context) -> None:
    now = ctx.now
    since = max(self.route.received, self.route.last_active) if self.route is not None else \
      self.destination_since if self.destination is not None else self.restoring_since if self.restoring is not None else math.inf
    if now - since >= EXPIRY_S:
      return self._end(ENDED, 'expired', EXPIRED)
    if self.state == ARRIVED and self.route is not None and self._past_destination(ctx):
      self._end(ARRIVED, None, None)
    request = self.request
    # A route waiting behind a committed turn or the wind-down (deferred) closes the request when it applies: the phone has
    # answered, so the 15 s clock stops (K8). So does a cancel waiting there: navigation ends then. The wait is bounded: while
    # a request is open the executor steps only through the wind-down (navd's WIND_HOLD_S).
    answered = self.deferred is not None and self.deferred[0] in ('route', 'cancel')
    if request is not None and not request.timed_out and not answered and now - request.since >= REROUTE_TIMEOUT_S:
      request.timed_out = True
      if self.phone_state == 'lost':
        self._set_state(SUSPENDED, 'phoneLost')
        self.raise_alert(PHONE_GONE)
      elif request.kind == 'reroute':
        self._set_state(SUSPENDED, 'noNewRoute')
        self.raise_alert(NO_NEW_ROUTE)
    if self.destination is not None and now >= self.next_route_prompt:
      self.next_route_prompt = now + ROUTE_PROMPT_S
      self.raise_alert(ROUTE_NEEDED)

  def _past_destination(self, ctx: Context) -> bool:
    """Stock navd's rule: the car is more than 25 m from the destination, at the end of the route."""
    if ctx.pose is None:
      return False
    destination: Destination = self.route.doc.destination
    apart = math.hypot((ctx.pose.lon - destination.lon) * math.cos(math.radians(destination.lat)), ctx.pose.lat - destination.lat)
    near_end = ctx.progress is None or ctx.progress.s >= self.route.doc.length - ARRIVAL_CLEAR_M
    return near_end and apart * 111_195. > ARRIVAL_CLEAR_M

  # Onroad and offroad transitions

  def on_offroad(self) -> None:
    """Parked after arriving: the trip is over, so a later drive does not resume it."""
    if self.state == ARRIVED and self.route is not None:
      self._end(ARRIVED, None, None)

  def on_onroad(self, ctx: Context) -> Alert | None:
    """A held document is refused now; a stored route gets the chimed "Resuming route to <name>" (plan 3.2), which navd
    lists before any maneuver is armed."""
    if self.route is None:
      return None
    if not self.route.executable:
      doc = self.route.doc
      prepared, self.route = self.route.prepared, None
      self._set_state(IDLE)
      self._reject(ctx.now, prepared, Reject(PROVIDER, doc.provider), doc.provider)
      return None
    if self.state not in EXECUTING:
      return None
    self.route.checked = False  # a new drive: the car may be anywhere (NAV-12)
    if not self._near_car(ctx):
      return None  # far from the car: rerouting, and nothing to resume
    name = self.route.doc.destination.name
    return Alert('tpNavPrompt', f'Resuming route to {name}' if name else 'Resuming route to destination')

  # Params polled at 2 Hz

  def poll(self, ctx: Context, values: dict) -> Prepared | None:
    """Phone presence, NavDestination and the retry flags. Returns an athena bare destination to offer, if one appeared."""
    self.phone = values.get(PHONE_KEY) if isinstance(values.get(PHONE_KEY), dict) else None
    state, link = phone_presence(self.phone, values.get(BLE_STATUS_KEY))
    if state == 'lost' and self.phone_state == 'ok' and self.executing:
      self.raise_alert(PHONE_DISCONNECTED)
    self.phone_state, self.phone_link = state, link
    self.offroad_param = bool(values.get('IsOffroad'))
    value = values.get(DESTINATION_KEY)
    self.mirror.poll(ctx.now, value, (bool(values.get('ChestnutRetry')), bool(values.get('OnroadCycleRequested'))))
    if not isinstance(value, dict) or 'tpRouteId' in value:
      self.athena_seen = None
      return None
    if value == self.athena_seen:
      return None  # offered once, whatever became of it (NAV-17): taken, refused or waiting
    self.athena_seen = value
    return None if self._waiting_on(value) else self._athena_destination(value)

  def _waiting_on(self, value: dict) -> bool:
    destination = self.destination.destination if self.destination is not None else None
    return destination is not None and (destination.lat, destination.lon) == (value.get('latitude'), value.get('longitude'))

  @staticmethod
  def _athena_destination(value: dict) -> Prepared:
    """comma connect's setNavDestination: {latitude, longitude}. The car asks the phone for a route to it."""
    doc = {'v': 1, 'destination': {'lat': value.get('latitude'), 'lon': value.get('longitude')}}
    return Prepared(parse(doc), [], None, [], providers.WITHHOLD_NOTHING, athena=True)

  def check_mirror(self, ctx: Context, started: bool) -> None:
    """The NavDestination removal rule, every tick."""
    self.mirror.observe(ctx.now, started)
    decision = self.mirror.decide(ctx.now, started, self.offroad_param)
    if decision == 'remirror' and self.mirror.route_id is not None:
      cloudlog.event('turnpilot.nav_destination_remirrored', route_id=self.mirror.route_id)
      self.mirror.set(self.mirror.route_id)
    elif decision == 'cancel':
      cloudlog.event('turnpilot.nav_destination_cleared', route_id=self.mirror.route_id)
      self.mirror.removed_at = None
      self._cancel('clearNavDestination', ctx)

  # Status

  def _turns(self, ctx: Context, nxt: dict | None) -> tuple[str, str | None]:
    """status route.turns, and the cause route.reason names while the route is active: 'car' while TurnPilot will steer
    the upcoming turns of the route it drives, 'driver' for as long as it will not. Only an executing route's turns are the
    car's (route.state says why not: pending, held, rerouting, suspended, arrived, ended or none), and of those not while
    navd cannot execute it (ctx.driver: noProfile, capLost, degraded) or the next maneuver is handed to the driver
    (manual: "... ahead: you take it", until "Navigation resumed")."""
    if not self.executing:
      return 'driver', None
    if ctx.driver is not None:
      return 'driver', ctx.driver
    if nxt is not None and nxt['phase'] == 'manual':
      return 'driver', 'manual'
    return 'car', None

  def _route_section(self, ctx: Context, nxt: dict | None) -> dict:
    now = ctx.now
    turns, cause = self._turns(ctx, nxt)
    # the app contract (CONTRACT.md status): the route the car drives, a document waiting for the turn, who takes the turns
    contract = {'running': self.running, 'waiting': self.waiting, 'turns': turns}
    shown = self.shown
    if shown is not None and shown.state == REJECTED and now >= shown.until:
      shown = self.shown = None
    if shown is not None and (shown.state == REJECTED or (self.route is None and self.destination is None)):
      return {'id': shown.id, 'state': shown.state, 'reason': shown.reason, 'provider': _provider(shown.provider), 'executable': False,
              **contract}
    if self.route is not None:
      doc = self.route.doc
      reason = cause if cause is not None and self.state in EXECUTING else self.reason
      return {'id': doc.id, 'state': self.state, 'reason': reason, 'provider': _provider(doc.provider), 'answers': doc.answers,
              'received_mono': self.route.received, 'executable': self.route.executable, **contract}
    if self.destination is not None:
      return {'id': self.destination.id, 'state': self.state, 'reason': self.reason, 'provider': None, 'executable': False, **contract}
    if self.restoring is not None:  # a reopened request whose abandoned route the restarted navd has not read back yet
      return {'id': self.restoring, 'state': self.state, 'reason': self.reason, 'provider': None, 'executable': False, **contract}
    return {'id': None, 'state': IDLE, 'reason': None, **contract}

  def _progress_sections(self, ctx: Context, guidance: Guidance) -> tuple[dict | None, dict | None]:
    if self.route is None or not self.route.executable or ctx.progress is None or not self.fresh:
      return None, None
    doc, maneuvers, s = self.route.doc, self.route.maneuvers, ctx.progress.s
    index = guidance.maneuver_idx if 0 <= guidance.maneuver_idx < len(maneuvers) else next_maneuver(maneuvers, s)
    progress = {'step': step_index(doc, s), 's': round(s, 1), 'm_left': round(max(doc.length - s, 0.), 1),
                'm_to_next': round(maneuvers[index].s - s, 1) if index is not None else 0.,
                's_left': round(seconds_left(doc, s), 1), 'gps': ctx.progress.gps_state}
    if index is None:
      return progress, None
    m = maneuvers[index]
    phase = guidance.phase if index == guidance.maneuver_idx else 'pending'
    # signal is the turn prompt the car plays, with its own side and road: up to 10 m past a turn, next still shows that
    # turn while the prompt of the one after it already plays. None unless the executor steps this route (not while
    # rerouting or suspended, though an executor winding down a turn still steps); the executor's own None covers off route
    # and no position (Executor._signal)
    signal = None if guidance.signal is None or not self.executing else asdict(guidance.signal)
    return progress, {'step': m.step, 'turn': m.turn, 'kind': m.kind, 'side': m.side, 'angle': round(max(-180., min(180., m.theta)), 1),
                      'road': m.road, 'phase': phase, 'v_turn': None if m.v_turn is None else round(m.v_turn, 2), 'manual': m.manual,
                      'signal': signal}

  def write_status(self, ctx: Context, guidance: Guidance) -> bool:
    """Write status if anything the phone acts on changed, or the 60 s refresh is due while a route is present."""
    progress, nxt = self._progress_sections(ctx, guidance)
    route = self._route_section(ctx, nxt)
    lane = {'need': guidance.lane_need, 'why': guidance.lane_why, 'stage': guidance.lane_stage,
            'by': 'nav' if guidance.lane_need != 'none' else None}
    request = None
    if self.request is not None:
      r = self.request
      request = {'seq': r.seq, 'kind': r.kind, 'reason': r.reason, 'since_ms': r.since_ms, 'avoid': r.avoid, 'destination': None}
      if r.pose is not None:
        request['pose'] = r.pose
      if r.kind == 'route' and self.destination is not None and self.destination.destination is not None:
        # where a route request wants to go (a bare destination, comma connect's included): the phone routes there only
        goal = self.destination.destination
        request['destination'] = {'lat': goal.lat, 'lon': goal.lon, 'name': goal.name}
    alert = None if self.last_alert is None else {'event': self.last_alert.event, 'text': self.last_alert.text1}
    phone = {'state': self.phone_state, 'link': self.phone_link}
    last_active = self.route.last_active if self.route is not None else None
    abandoned = list(self.abandoned)[-ABANDONED_LISTED:]
    doc = {'v': 1, 'proto': PROTO, 'caps': CAPS, 'exec_providers': providers.exec_providers(), 'boot': self.boot, 'seq': 0,
           'ts_ms': wall_ms(), 'onroad': ctx.onroad, 'route': route, 'progress': progress, 'next': nxt, 'lane': lane,
           'car': ctx.car, 'vehicle': ctx.vehicle, 'request': request, 'phone': phone, 'alert': alert, 'abandoned': abandoned,
           'request_seq': self.request_seq}
    if last_active is not None:
      doc['last_active_mono'] = last_active
    # progress itself moves every tick and is not a transition, but its arrival is: a route released on this tick is written
    # without the old route's progress, and again once navd tracks it (NAV-16)
    signal = None if nxt is None else nxt['signal']
    car_watched = guidance.lane_need != 'none' or (nxt is not None and (nxt['phase'] in CAR_PHASES or signal is not None))
    car = None if ctx.car is None else (ctx.car.get('blinker'), json.dumps(ctx.car, sort_keys=True) if car_watched else None)
    # the prompt (its side, road and text) is a transition; its state follows the stalk, and a stalk resting at the detent
    # edge flips it faster than the phone polls: written as a change of the car section is (review3 L3)
    prompt = None if signal is None else {k: v for k, v in signal.items() if k != 'state'}
    limited = (car, None if signal is None else signal['state'])
    main = (json.dumps(route, sort_keys=True), None if nxt is None else (nxt['step'], nxt['phase']), json.dumps(prompt, sort_keys=True),
            lane['need'], lane['stage'],
            None if request is None else (request['seq'], request['kind'], self.request.timed_out), self.phone_state,
            self.phone_link, self.alert_seq, ctx.onroad, json.dumps(ctx.vehicle, sort_keys=True), progress is None,
            tuple(abandoned))
    present = self.route is not None or self.destination is not None
    return self.status.write(doc, StatusKey(main, limited), ctx.now, refresh=present)
