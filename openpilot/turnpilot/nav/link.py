"""The phone link (plan 2.3, 3): which route the car follows, and what it tells the phone.

- Documents: `prepare()` turns the param's bytes into a parsed route with its maneuvers, navRoute geometry and RawData0 parts
  (navd runs it in its worker thread). `Link.offer()` applies the provider gate, abandoned ids, the reroute handshake and the
  onroad replacement rule, and defers a replacement or a cancel while a maneuver is committed.
- Requests: the car asks for a reroute (off route, skipped or missed maneuver) or a route (bare destination), times out
  after 15 s with a handback, resumes on a late answer, and ends navigation after 3 reroutes within 2 km.
- Status: `TurnPilotNavStatus` is written on every transition and every 60 s while a route is present.
- Phone presence from `TurnPilotPhone` and, on BLE, `SunnylinkLocalBluetoothStatus.connected`.
- `NavDestination` mirrors `{tpRouteId}` only, with the removal rule that tells an athena cancel from a chestnut retry.
- Expiry 30 minutes after the later of receipt and last activity, on the monotonic clock.

Every failure is loud: a status reason and an alert with its cause. TurnPilot never disengages openpilot (D15).
"""
import json
import math
import time
from dataclasses import dataclass, replace

from openpilot.common.swaglog import cloudlog
from openpilot.turnpilot.nav import providers
from openpilot.turnpilot.nav.maneuvers import Maneuver, derive
from openpilot.turnpilot.nav.outputs import Alert, Guidance, NavPath, next_maneuver, raw_parts, seconds_left, step_index
from openpilot.turnpilot.nav.position import LOST, OK, Progress
from openpilot.turnpilot.nav.route_doc import (ABANDONED, CANCEL, NOT_PARENT, PROVIDER, PROVIDERS, STALE, UNKNOWN_PROVIDER, Control,
                                               Destination, Pose, Reject, RouteDoc, parse)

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
REJECT_SHOW_S = 10.  # status shows a rejected document this long, then the route that kept running
REROUTE_CAP = 3  # this many reroutes in a row ...
REROUTE_CAP_M = 2000.  # ... within this much driving end navigation
ARRIVAL_CLEAR_M = 25.  # the route param is removed once the car is this far past the destination (stock navd's rule)
REMOVAL_WINDOW_S = 3.  # NavDestination removal rule: started this long before and after the removal
RETRY_WINDOW_S = 10.  # and no ChestnutRetry or OnroadCycleRequested in this long before it
SAME_MANEUVER_M = 30.  # a replacement whose next maneuver lies this close, with the same kind and side, changes nothing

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


def _scrub(doc: RouteDoc) -> None:
  """Withholding: no road or destination names anywhere downstream of a gated document (plan 4)."""
  for step in doc.steps:
    step.road, step.spoken, step.banners = '', None, []
  doc.destination = replace(doc.destination, name=None)


def _top_id(raw: bytes | str | dict) -> str | None:
  try:
    doc = json.loads(raw) if isinstance(raw, (bytes, str)) else raw
  except ValueError:
    return None
  return doc.get('id') if isinstance(doc, dict) and isinstance(doc.get('id'), str) else None


def prepare(raw: bytes | str | dict, pose: Pose | None = None) -> Prepared:
  """Everything navd needs from one document. Pure Python and numpy, so it runs in navd's worker thread."""
  result = parse(raw, pose)
  kept = raw if isinstance(raw, bytes) else None
  if not isinstance(result, RouteDoc):
    return Prepared(result, [], None, [], providers.WITHHOLD_NOTHING, getattr(result, 'id', None) or _top_id(raw), raw=kept)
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


@dataclass(eq=False)
class Route:
  prepared: Prepared
  received: float  # monotonic time of receipt
  last_active: float  # monotonic time it was last followed onroad
  executable: bool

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


class StatusWriter:
  """Writes TurnPilotNavStatus on every transition and every STATUS_REFRESH_S while a route is present. Params.put is
  non-blocking by default, so a write never stalls the 20 Hz loop."""

  def __init__(self, params) -> None:
    self.params = params
    self.seq = 0
    self.key: object = None
    self.last_write = -math.inf
    self.last: dict | None = None

  def write(self, doc: dict, key: object, now: float, refresh: bool) -> bool:
    if key == self.key and not (refresh and now - self.last_write >= STATUS_REFRESH_S):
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
    self.destination_since = 0.  # monotonic time it arrived
    self.deferred: tuple[str, object] | None = None  # ('route', (Prepared, answered)) or ('cancel', reason), released when free
    self.request: Request | None = None
    self.request_seq = 0
    self.abandoned: set[str] = set()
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
    self.previous = params.get(STATUS_KEY)  # a navd restart within one boot keeps receipt and activity times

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
  def kept(self) -> Prepared | None:
    """The document the route param should hold after one the link did not take (item 6): the route waiting to replace
    the current one, else the current route, unless the reroute handshake abandoned it (a navd restart would run it
    again). None, with a cancel or a destination waiting, or no route: the param stays as it is."""
    if self.deferred is not None:
      kind, value = self.deferred
      return value[0] if kind == 'route' else None
    if self.route is None or self.route.doc.id in self.abandoned:
      return None
    return self.route.prepared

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
    """Navigation ends: the route param and the mirror go, the request closes. openpilot keeps driving."""
    route_id = self.current_id or (self.destination.id if self.destination is not None else None)
    provider = self.route.doc.provider if self.route is not None else None
    self.params.remove(ROUTE_KEY)
    self.mirror.clear()
    self.route = self.destination = self.request = self.deferred = None
    self.marks = []
    self.next_route_prompt = math.inf
    self._set_state(state, reason)
    self.shown = Shown(route_id, state, reason, provider)
    if alert is not None:
      self.raise_alert(alert)

  # Documents

  def offer(self, prepared: Prepared, ctx: Context) -> bool:
    """A new document from the route param (or an athena destination). Returns whether the link took it (applied, waiting
    or held); False when it rejected or ignored it, and then navd puts `kept` back in the param (item 6)."""
    result = prepared.result
    if isinstance(result, Reject):
      return self._reject(ctx.now, prepared, result)
    if isinstance(result, Control) and result.kind == CANCEL:
      return self._cancel_doc(result, ctx)
    if isinstance(result, Control):
      self._wait_free(('destination', result), ctx)
      return True
    return self._offer_route(prepared, result, ctx)

  def _cancel_doc(self, cancel: Control, ctx: Context) -> bool:
    pending_id = self.destination.id if self.destination is not None else None
    if cancel.id is not None and cancel.id not in (self.current_id, pending_id):
      cloudlog.event('turnpilot.cancel_ignored', cancel_id=cancel.id, route_id=self.current_id)
      return False
    self._wait_free(('cancel', 'cancelled'), ctx)
    return True

  def _offer_route(self, prepared: Prepared, doc: RouteDoc, ctx: Context) -> bool:
    if doc.id in self.abandoned:
      return self._reject(ctx.now, prepared, Reject(ABANDONED, doc.id), doc.provider)
    executable = providers.executable(doc.provider)
    if not executable:
      if ctx.onroad:
        return self._reject(ctx.now, prepared, Reject(PROVIDER, doc.provider), doc.provider)
      self._hold(prepared, ctx)
      return True
    answered = False
    if doc.answers is not None and self.request is not None:
      if doc.answers != self.request.seq:
        return self._reject(ctx.now, prepared, Reject(STALE, f'answers {doc.answers}, open request {self.request.seq}'), doc.provider)
      answered = True
    elif ctx.onroad and self.route is not None and self.route.executable and self.state not in (ENDED, ARRIVED):
      if doc.answers is not None:
        return self._reject(ctx.now, prepared, Reject(STALE, f'answers {doc.answers}, no open request'), doc.provider)
      if doc.parent != self.route.doc.id:
        return self._reject(ctx.now, prepared, Reject(NOT_PARENT, f'parent {doc.parent}, current {self.route.doc.id}'), doc.provider)
    self._wait_free(('route', (prepared, answered)), ctx)
    return True

  def _hold(self, prepared: Prepared, ctx: Context) -> None:
    """Offroad, a document D1 does not let the car drive: parsed, validated and reported, never executed."""
    self.mirror.clear()
    self.route = Route(prepared, ctx.now, ctx.now, executable=False)
    self.destination = self.request = None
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

  def _wait_for_route(self, destination: Control, ctx: Context) -> None:
    """A bare destination: state pending, a route request with the car's pose, and the prompt every 30 s."""
    self.mirror.clear()
    self.route, self.destination, self.shown = None, destination, None
    self.destination_since = ctx.now
    self._set_state(PENDING)
    self._open_request('route', 'destination', ctx, None)
    self.next_route_prompt = ctx.now

  def _activate(self, prepared: Prepared, answered: bool, ctx: Context) -> None:
    doc: RouteDoc = prepared.result
    old, late = self.route, self.request is not None and self.request.timed_out
    received, last_active = ctx.now, ctx.now
    if self.previous and (self.previous.get('route') or {}).get('id') == doc.id:
      received = self.previous['route'].get('received_mono') or ctx.now
      last_active = self.previous.get('last_active_mono') or received
    self.previous = None
    self.route = Route(prepared, received, last_active, executable=True)
    self.destination = self.request = self.deferred = None
    self.shown = None
    self.next_route_prompt = math.inf
    self._set_state(ACTIVE)
    self.mirror.set(doc.id)
    s = ctx.progress.s if ctx.progress is not None else 0.
    before, after = (_ahead(old, s) if old is not None and old.executable else None), _ahead(self.route, doc.start_s)
    if old is not None and old.executable and not _same(before, after) and after is not None:
      self.raise_alert(Alert('tpNavPrompt', f'New route: {describe(after)}'))
    elif not late:
      self.raise_alert(ROUTE_ACCEPTED)
    if late:
      self.raise_alert(RESUMED)
    phone = self.phone or {}
    cloudlog.event('turnpilot.route_accepted', route_id=doc.id, provider=doc.provider, answered=answered, onroad=ctx.onroad,
                   phone_link=phone.get('link'), phone_ver=phone.get('ver'))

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
    self.abandoned.add(self.route.doc.id)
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
    self.committed = guidance.committed
    if self.deferred is not None and not (ctx.onroad and self.committed):
      action, self.deferred = self.deferred, None
      self._apply(action, ctx)
    if self.route is not None and ctx.onroad:
      self.route.last_active = ctx.now  # a route in hand while driving is in use, whatever its state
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
      self.destination_since if self.destination is not None else math.inf
    if now - since >= EXPIRY_S:
      return self._end(ENDED, 'expired', EXPIRED)
    if self.state == ARRIVED and self.route is not None and self._past_destination(ctx):
      self._end(ARRIVED, None, None)
    request = self.request
    # A route waiting behind a committed turn or the wind-down (deferred) closes the request when it applies: the phone has
    # answered, so the 15 s clock stops (K8). The wait is bounded: while a request is open the executor steps only through
    # the wind-down (navd's WIND_HOLD_S).
    answered = self.deferred is not None and self.deferred[0] == 'route'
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
    if isinstance(value, dict) and 'tpRouteId' not in value and not self._waiting_on(value):
      return self._athena_destination(value)
    return None

  def _waiting_on(self, value: dict) -> bool:
    destination = self.destination.destination if self.destination is not None else None
    return destination is not None and (destination.lat, destination.lon) == (value.get('latitude'), value.get('longitude'))

  @staticmethod
  def _athena_destination(value: dict) -> Prepared:
    """comma connect's setNavDestination: {latitude, longitude}. The car asks the phone for a route to it."""
    doc = {'v': 1, 'destination': {'lat': value.get('latitude'), 'lon': value.get('longitude')}}
    return Prepared(parse(doc), [], None, [], providers.WITHHOLD_NOTHING)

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
      self._wait_free(('cancel', 'clearNavDestination'), ctx)

  # Status

  def _route_section(self, now: float) -> dict:
    shown = self.shown
    if shown is not None and shown.state == REJECTED and now >= shown.until:
      shown = self.shown = None
    if shown is not None and (shown.state == REJECTED or (self.route is None and self.destination is None)):
      return {'id': shown.id, 'state': shown.state, 'reason': shown.reason, 'provider': _provider(shown.provider), 'executable': False}
    if self.route is not None:
      doc = self.route.doc
      return {'id': doc.id, 'state': self.state, 'reason': self.reason, 'provider': _provider(doc.provider), 'answers': doc.answers,
              'received_mono': self.route.received, 'executable': self.route.executable}
    if self.destination is not None:
      return {'id': self.destination.id, 'state': self.state, 'reason': self.reason, 'provider': None, 'executable': False}
    return {'id': None, 'state': IDLE, 'reason': None}

  def _progress_sections(self, ctx: Context, guidance: Guidance) -> tuple[dict | None, dict | None]:
    if self.route is None or not self.route.executable or ctx.progress is None:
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
    return progress, {'step': m.step, 'turn': m.turn, 'kind': m.kind, 'side': m.side, 'angle': round(max(-180., min(180., m.theta)), 1),
                      'road': m.road, 'phase': phase, 'v_turn': None if m.v_turn is None else round(m.v_turn, 2), 'manual': m.manual}

  def write_status(self, ctx: Context, guidance: Guidance) -> bool:
    """Write status if anything the phone acts on changed, or the 60 s refresh is due while a route is present."""
    route = self._route_section(ctx.now)
    progress, nxt = self._progress_sections(ctx, guidance)
    lane = {'need': guidance.lane_need, 'why': guidance.lane_why, 'stage': guidance.lane_stage,
            'by': 'nav' if guidance.lane_need != 'none' else None}
    request = None
    if self.request is not None:
      r = self.request
      request = {'seq': r.seq, 'kind': r.kind, 'reason': r.reason, 'since_ms': r.since_ms, 'avoid': r.avoid}
      if r.pose is not None:
        request['pose'] = r.pose
    alert = None if self.last_alert is None else {'event': self.last_alert.event, 'text': self.last_alert.text1}
    phone = {'state': self.phone_state, 'link': self.phone_link}
    last_active = self.route.last_active if self.route is not None else None
    doc = {'v': 1, 'proto': PROTO, 'caps': CAPS, 'exec_providers': providers.exec_providers(), 'boot': self.boot, 'seq': 0,
           'ts_ms': wall_ms(), 'onroad': ctx.onroad, 'route': route, 'progress': progress, 'next': nxt, 'lane': lane,
           'car': ctx.car, 'request': request, 'phone': phone, 'alert': alert}
    if last_active is not None:
      doc['last_active_mono'] = last_active
    key = (json.dumps(route, sort_keys=True), None if nxt is None else (nxt['step'], nxt['phase']), lane['need'], lane['stage'],
           None if request is None else (request['seq'], request['kind'], self.request.timed_out), self.phone_state, self.phone_link,
           self.alert_seq, ctx.onroad, json.dumps(ctx.car, sort_keys=True) if guidance.lane_need != 'none' else None)
    present = self.route is not None or self.destination is not None
    return self.status.write(doc, key, ctx.now, refresh=present)
