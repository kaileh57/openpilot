"""TurnPilot navd (plan 2, 3, 5.9; WP5, WP17): follows the route the phone writes to `TurnPilotRoute`, and replaces stock navd
(U1).

The loop runs at 20 Hz onroad and offroad, so the intent is never older than one period wherever plannerd reads it: at
drive start before navd sees deviceState.started, and at shutdown after it stops (K7). Each tick, after the caller has
updated the SubMaster:
1. notes the onroad and offroad transitions;
2. at 2 Hz, compares the bytes of the route param's file, hands a changed document to a worker thread to parse, and reads
   the other params it follows (phone, NavDestination, TurnPilotModelStatus, the car's facts);
3. offers a parsed document to the link (provider gate, handshake, replacement rules);
4. onroad, updates the route tracker (position.Position) and steps the executor, which returns a `Guidance`;
5. writes status, and publishes navInstruction, navRoute, RawData0 and the intent, every message through `safe_send`.

The executor seam is `executor_factory`, called once per followed route with the route, the turn timing profile and the
intent counters, and the executor's `step(progress, sm, now) -> Guidance`, called every onroad tick while the route executes.
The manager's navd (`main`) runs the WP7 executor, built by `Car` from what navd knows of the car: CarParams (openpilot
longitudinal, maxLateralAccel), the desire memory length Q from TurnPilotModelStatus, the curb side from IsRhdDetected,
AutoLaneChangeTimer, and one ResumePrompt shared by every executor and navd. With a `Car`, navd also:
  - builds an executor only once CarParams is read and every executor input is arriving; a route that waits longer than
    START_WAIT_S says why, and an input that stops arriving while a route executes is announced;
  - tells the executor about modelV2.big flips, logs its maneuver events, keeps its Q current, and keeps stepping it after
    a committed turn ends until that turn's speed cap and over-rotation watch end (at most WIND_HOLD_S), holding
    replacements and cancels so long, and off-route and GPS-lost handling with them (link._progress);
  - runs the "Car holding: press RES when clear" prompt itself whenever no executor steps.
Without one (the WP5 seam tests), executor_factory=None publishes idle guidance.

navd also watches TurnPilotModelStatus (an unknown runner layout, a failed clear, or a published clearSeq the desire helper
never applied: "Turn memory clear unsupported on this model", once per drive) and managerState ("Map display stopped" when
mapsd should run and does not, once per drive). Every alert, the executor's, the link's and navd's own, goes through one
AlertList, which takes each event's alerts one at a time and never replaces one waiting (K9); the executor's go ahead of
navd's and the link's notices.

A tick that raises, or a message `safe_send` refuses, is logged; three in a row set the intent's `fault` with the cause, which
every consumer treats as navd stopped. navd itself keeps running, and it never disengages openpilot (D15).
"""
import json
import math
import time
import uuid
from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass, field, replace
from typing import Protocol

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.turnpilot.intent import TP_INTENT
from openpilot.turnpilot.nav import lanes, position, tuning
from openpilot.turnpilot.nav.executor import DEFAULT_Q, Executor
from openpilot.turnpilot.nav.link import (BLE_STATUS_KEY, DESTINATION_KEY, EXECUTING, PHONE_KEY, ROUTE_KEY, Context, Link, Route,
                                          prepare)
from openpilot.turnpilot.nav.outputs import (RAW_SERVICE, Alert, AlertList, Counters, Guidance, Listing, Outputs, idle_guidance,
                                             intent_msg, nav_instruction_msg, next_maneuver)
from openpilot.turnpilot.nav.position import Position, Progress, newest_fix
from openpilot.turnpilot.nav.providers import WITHHOLD_NOTHING
from openpilot.turnpilot.nav.resume import RES_TEXT, ResumePrompt
from openpilot.turnpilot.nav.route_doc import Pose, RouteDoc

# 20 Hz onroad and offroad. plannerd's NavSpeed counts intent older than intent.stale_s (0.5 s) as navd stopped and raises
# tpNavHandback, and plannerd runs while navd is still offroad at drive start and already offroad at shutdown, so a 2 Hz
# offroad intent read as navd not responding (K7). The params are still read at 2 Hz (PARAM_POLL_S).
PERIOD = 0.05
PARAM_POLL_S = 0.5
FAULT_TICKS = 3  # consecutive failed ticks before the intent reports fault
SELFDRIVE_FRESH_S = 1.  # selfdriveState this recent means selfdrived relays the alerts navd lists
INPUT_STALE_S = 1.  # an executor input older than this (by recv_time) is not arriving
START_WAIT_S = 15.  # a followed route still without an executor this long after it started says what it waits for
CLEAR_CONFIRM_S = 2.  # the desire helper reports a published clearSeq applied within this (2 Hz poll, async param write)
CAR_PARAMS_WAIT_S = 2.  # onroad this long before CarParams is read: the manager clears the last drive's at the transition
WIND_HOLD_S = 10.  # a turn that ended holds its executor (cap, over-rotation watch) at most this long, e.g. stopped past it
MIGRATED_KEY = 'TurnPilotNavMigrated'
MODEL_STATUS_KEY = 'TurnPilotModelStatus'
CAR_PARAMS_KEY = 'CarParams'
RHD_KEY = 'IsRhdDetected'
LANE_TIMER_KEY = 'AutoLaneChangeTimer'
POLLED = (PHONE_KEY, BLE_STATUS_KEY, DESTINATION_KEY, 'IsOffroad', 'ChestnutRetry', 'OnroadCycleRequested', LANE_TIMER_KEY, RHD_KEY,
          MODEL_STATUS_KEY)
EXECUTOR_INPUTS = ('carState', 'carControl', 'controlsState', 'modelV2', 'longitudinalPlan', 'radarState', 'deviceMotion')
SUBSCRIBES = (*position.SERVICES, *EXECUTOR_INPUTS, 'deviceState', 'selfdriveState', 'managerState')
PUBLISHES = ('navInstruction', 'navRoute', TP_INTENT, RAW_SERVICE)
MAPSD = 'mapsd'
UNKNOWN_LAYOUT = 'unknown'  # modeld_hooks.UNKNOWN (importing modeld_hooks pulls in tinygrad)
PROMPT = 'tpNavPrompt'
MODEL_CHANGED = Alert(PROMPT, 'Model changed: turn timing not calibrated')
UNCALIBRATED = Alert(PROMPT, 'Turn timing not calibrated for this model')
CLEAR_UNSUPPORTED = Alert(PROMPT, 'Turn memory clear unsupported on this model')
MAP_STOPPED = Alert(PROMPT, 'Map display stopped')
NO_SPEED_CONTROL = Alert(PROMPT, 'Turn speed control unavailable')
RES_PROMPT = Alert(PROMPT, RES_TEXT)


def degraded(missing: str) -> Alert:
  """A route that cannot run, or runs on data that stopped arriving, says which (a service, or CarParams)."""
  return Alert(PROMPT, f'Navigation degraded: no {missing}')


class Tracker(Protocol):
  def update(self, sm, t: float) -> Progress: ...


class Stepper(Protocol):
  def step(self, progress: Progress, sm, now: float) -> Guidance: ...


TrackerFactory = Callable[[RouteDoc, float | None], Tracker]
ExecutorFactory = Callable[[Route, tuning.Profile, Counters], Stepper]


def migrate(params) -> None:
  """One time per install (C12): turn NavigationEnabled on where an older build stored "0". The user's later choice stands."""
  if not params.get_bool(MIGRATED_KEY):
    params.put_bool('NavigationEnabled', True, block=True)
    params.put_bool(MIGRATED_KEY, True, block=True)
    cloudlog.event('turnpilot.nav_migrated')


def read_bytes(path: str) -> bytes | None:
  """The param file's bytes. Params writes a temporary file and renames it, so a read is never torn."""
  try:
    with open(path, 'rb') as f:
      return f.read()
  except FileNotFoundError:
    return None


def pilot(sd) -> str:
  if sd.state == 'overriding':
    return 'Overriding'
  if sd.enabled:
    return 'Engaged'
  return 'Ready' if sd.engageable else 'Off'


def car_section(sm, lane_timer: object) -> dict | None:
  if not (sm.seen['carState'] and sm.seen['selfdriveState']):
    return None
  cs = sm['carState']
  return {'pilot': pilot(sm['selfdriveState']), 'blinker': 'Left' if cs.leftBlinker else 'Right' if cs.rightBlinker else None,
          'blindSpot': 'Left' if cs.leftBlindspot else 'Right' if cs.rightBlindspot else None,
          'laneTimer': lane_timer if isinstance(lane_timer, int) else 0}


@dataclass
class Car:
  """What the WP7 executor needs to know about the car, from navd's 2 Hz polls, and the ResumePrompt every executor and navd
  share. Nothing is assumed: until this drive's CarParams is read, no executor is built."""
  q: int = DEFAULT_Q  # frames a desire edge stays in model memory (TurnPilotModelStatus.q)
  rhd: bool = False  # IsRhdDetected: the curb is on the left
  lane_changes: bool = True  # AutoLaneChangeTimer is not OFF
  params: 'car.CarParams | None' = None  # this drive's CarParams, once card has written it
  resume: ResumePrompt = field(default_factory=ResumePrompt)

  @property
  def long_control(self) -> bool:
    return self.params is not None and self.params.openpilotLongitudinalControl

  def executor(self, route: Route, profile: tuning.Profile, counters: Counters) -> Executor:
    assert self.params is not None
    return Executor(route.maneuvers, profile, counters, q=self.q, curb=lanes.curb_side(self.rhd), long_control=self.long_control,
                    lane_changes=self.lane_changes, max_lateral_accel=self.params.maxLateralAccel, resume=self.resume)


class NavD:
  def __init__(self, sm, pm, params, executor_factory: ExecutorFactory | None = None,
               tracker_factory: TrackerFactory = Position, car: Car | None = None) -> None:
    self.sm, self.params = sm, params
    migrate(params)
    self.route_path = params.get_param_path(ROUTE_KEY)
    self.link = Link(params, uuid.uuid4().hex)
    self.outputs = Outputs(pm)
    self.alerts = AlertList()
    self.car = car
    self.executor_factory = car.executor if car is not None else executor_factory
    self.tracker_factory = tracker_factory
    self.profiles, self.profile_error = self._profiles(params)
    self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='navd-parse')
    self.job: Future | None = None
    self.job_raw = b''  # the param bytes the job parses
    self.queued: tuple[bytes, Pose | None] | None = None  # the newest document waiting for the worker
    self.last_raw: bytes | None = None
    self.next_poll = -math.inf
    self.lane_timer: object = 0
    self.counters = Counters()
    self.guidance = idle_guidance(self.counters)
    self.tracking: Route | None = None  # the route the tracker and executor follow
    self.tracker: Tracker | None = None
    self.executor: Stepper | None = None  # with a Car, always the WP7 Executor
    self.following_since = math.inf  # when the tracker started on the followed route
    self.progress: Progress | None = None
    self.stepped = False  # the executor stepped this tick
    self.wound: tuple[object, float] | None = None  # (the ended turn, when navd first saw it ended) while winding
    self.winding = False  # after this tick's step, see _winding
    self.gate: Listing | None = None  # a prompt the driver hears before the executor arms anything
    self.model_status: dict | None = None
    self.drive_status: dict | None = None  # the first TurnPilotModelStatus read this drive: maybe the last drive's
    self.clear_check: tuple[int, float] | None = None  # (clearSeq, deadline) the desire helper must report applied
    self.told: set[Alert] = set()  # once-per-drive prompts already raised this drive
    self.onroad = False
    self.onroad_since = -math.inf
    self.selfdrive_at = -math.inf
    self.odometer = 0.
    self.last_tick: float | None = None
    self.failures = 0
    self.cause = ''

  @staticmethod
  def _profiles(params) -> tuple[tuning.ProfileTracker | None, str]:
    try:
      return tuning.ProfileTracker(params), ''
    except tuning.ProfileError as e:
      cloudlog.exception('navd: no turn timing profile')
      return None, str(e)

  @property
  def period(self) -> float:
    return PERIOD

  @property
  def fault(self) -> bool:
    return self.failures >= FAULT_TICKS

  def _winding(self, now: float) -> bool:
    """The WP7 executor's last committed turn ended, and its speed cap (to 10 m past the vertex) and over-rotation watch
    (30 m of odometer) still run, for at most WIND_HOLD_S: until then navd keeps stepping that executor whatever the link
    does, and the link holds replacements and cancels as for a committed turn."""
    watch = self.executor.watch if isinstance(self.executor, Executor) else None
    if watch is None:
      self.wound = None
      return False
    if self.wound is None or self.wound[0] is not watch:
      self.wound = (watch, now)
    return now - self.wound[1] < WIND_HOLD_S

  def close(self) -> None:
    self.pool.shutdown(wait=False, cancel_futures=True)

  # The loop

  def tick(self, now: float) -> None:
    """One loop iteration at `now` (time.monotonic(), the clock of sm.recv_time), after sm.update()."""
    try:
      self._step(now)
      cause = self.outputs.cause
    except Exception as e:
      cloudlog.exception('navd: tick failed')
      cause = f'{type(e).__name__}: {e}'[:200]
    self.failures = 0 if cause is None else self.failures + 1
    self.cause = cause or ''
    if self.failures == FAULT_TICKS:
      cloudlog.error(f'navd: fault: {self.cause}')
    self._publish_intent(now)

  def _step(self, now: float) -> None:
    dt = 0. if self.last_tick is None else now - self.last_tick
    self.last_tick = now
    started = bool(self.sm.seen['deviceState'] and self.sm['deviceState'].started)
    if self.sm.updated['selfdriveState']:
      self.selfdrive_at = now
    if started and self.sm.seen['carState']:
      self.odometer += max(self.sm['carState'].vEgo, 0.) * dt
    ctx = self._context(now, started)
    if started != self.onroad:
      self._transition(ctx)
    self._poll(ctx)
    self._collect(ctx)
    self.link.check_mirror(ctx, started)
    self._track(ctx)
    self._profile(now)
    self._watch_mapsd(now)
    ctx = replace(ctx, progress=self.progress)
    # a committed turn, and an ended one while it winds down, hold replacements and cancels (link._wait_free)
    self.winding = self._winding(now)
    self.link.update(ctx, replace(self.guidance, committed=self.guidance.committed or self.winding))
    for alert in self.guidance.alerts:  # the executor's, and the RES prompt: time-critical
      self.alerts.raise_alert(alert, now, urgent=True)
    for alert in self.link.take_alerts():
      self.alerts.raise_alert(alert, now)
    self.link.write_status(ctx, self.guidance)
    self._publish(ctx)

  def _context(self, now: float, started: bool) -> Context:
    fix = newest_fix(self.sm)
    pose = accuracy = None
    if fix is not None and now - fix.recv <= position.FIX_TIMEOUT:
      speed = max(self.sm['carState'].vEgo, 0.) if self.sm.seen['carState'] else 0.
      pose, accuracy = Pose(fix.lat, fix.lon, fix.bearing, speed), fix.accuracy
    return Context(now, started, pose, accuracy, self.progress, self.odometer, car_section(self.sm, self.lane_timer) if started else None)

  def _transition(self, ctx: Context) -> None:
    self.onroad = ctx.onroad
    self._drop_tracker()
    self.gate = None
    self.alerts = AlertList()  # an alert raised on the other side of the transition is no longer news
    self.told = set()
    self.drive_status = None
    self.clear_check = None
    if self.car is not None:
      self.car.params = None  # the manager clears CarParams at the onroad transition, and card writes this drive's
    if self.onroad:
      self.onroad_since = ctx.now
      if (alert := self.link.on_onroad(ctx)) is not None:
        self.gate = self.alerts.raise_alert(alert, ctx.now, urgent=True)
    else:
      self.link.on_offroad()

  def _once(self, alert: Alert, now: float, cause: str = '') -> None:
    """A prompt the driver hears at most once per drive, logged with its cause when raised."""
    if alert not in self.told:
      self.told.add(alert)
      self.alerts.raise_alert(alert, now)
      if cause:
        cloudlog.error(f'navd: {alert.text1}: {cause}')

  # Documents and params

  def _poll(self, ctx: Context) -> None:
    if ctx.now < self.next_poll:
      return
    self.next_poll = ctx.now + PARAM_POLL_S
    raw = read_bytes(self.route_path)
    if raw != self.last_raw:
      self.last_raw = raw
      if raw is not None:
        self._submit(raw, ctx.pose if ctx.onroad else None)
    values = {key: self.params.get(key) for key in POLLED}
    self.lane_timer = values[LANE_TIMER_KEY]
    if (destination := self.link.poll(ctx, values)) is not None:
      self.link.offer(destination, ctx)
    if self.car is not None:
      self._poll_car(ctx, values)
    if ctx.onroad:
      self._poll_model_status(ctx.now, values[MODEL_STATUS_KEY])

  def _poll_car(self, ctx: Context, values: dict) -> None:
    self.car.rhd = bool(values[RHD_KEY])
    self.car.lane_changes = self.lane_timer != AutoLaneChangeMode.OFF
    if (ctx.onroad and self.car.params is None and ctx.now - self.onroad_since >= CAR_PARAMS_WAIT_S and
        (raw := self.params.get(CAR_PARAMS_KEY)) is not None):
      self.car.params = messaging.log_from_bytes(raw, car.CarParams)

  def _poll_model_status(self, now: float, status: object) -> None:
    """The desire helper's report from modeld (plan 5.6): Q, the runner layout and each clear's result. A clear that cannot
    work, or a published clearSeq not applied within CLEAR_CONFIRM_S, gets one prompt per drive; the turn still runs and the
    over-rotation watch is the backstop. No status at all is a clear nobody applied. A desire helper that started after the
    clear was published reports that clearSeq as its baseline, which is not a failure: a fresh model holds no pulse to
    clear. A report that lands after the deadline does not take back the prompt. The param is cleared only at manager
    start, so a failed clear counts only once the status has changed this drive."""
    status = status if isinstance(status, dict) else {}
    if status != self.model_status:
      cloudlog.event('turnpilot.model_status', **status)
    self.model_status = status
    if self.drive_status is None:
      self.drive_status = status
    q = status.get('q')
    if self.car is not None and isinstance(q, int) and q > 0 and q != self.car.q:
      self.car.q = q
      if isinstance(self.executor, Executor):
        self.executor.q = q
    if status.get('layout') == UNKNOWN_LAYOUT or (status.get('clear_ok') is False and status != self.drive_status):
      self._once(CLEAR_UNSUPPORTED, now, str(status))
    if self.clear_check is not None:
      seq, deadline = self.clear_check
      applied, baseline = status.get('clear_seq_applied'), status.get('clear_seq_baseline')
      if isinstance(applied, int) and applied >= seq:
        self.clear_check = None
      elif isinstance(baseline, int) and baseline >= seq:
        # modeld started or restarted after this clear was published: its desire helper took the clearSeq as its baseline,
        # and its fresh model holds no pulse of navd's to clear (K10)
        self.clear_check = None
        cloudlog.event('turnpilot.clear_baseline', clear_seq=seq, status=status)
      elif now > deadline:
        self.clear_check = None
        self._once(CLEAR_UNSUPPORTED, now, f'clearSeq {seq} not applied within {CLEAR_CONFIRM_S} s: {status}')

  def _submit(self, raw: bytes, pose: Pose | None) -> None:
    if self.job is not None:
      self.queued = (raw, pose)
    else:
      self.job, self.job_raw = self.pool.submit(prepare, raw, pose), raw

  def _collect(self, ctx: Context) -> None:
    if self.job is None or not self.job.done():
      return
    job, raw, self.job = self.job, self.job_raw, None
    if self.queued is not None:
      self._submit(*self.queued)
      self.queued = None
    try:
      prepared = job.result()
    except Exception:
      self.link.unusable(ctx.now)  # status and tpNavSkip say so; the exception fails this tick
      self._put_back(raw, ctx.now)
      raise
    if not self.link.offer(prepared, ctx):
      self._put_back(raw, ctx.now)

  def _put_back(self, refused: bytes, now: float) -> None:
    """Item 6: a document the link rejected or ignored must not stay in the route param, or a navd restart within the boot
    (navigation switched off and on) would load it in place of the route the link keeps, and lose that route. navd writes
    the kept document back, unless the param has moved on since: a newer document gets its own turn. Status already reports
    the refused document. A write blocks the tick for one disk write, and only after a refusal."""
    kept = self.link.kept
    if kept is None or kept.raw is None or read_bytes(self.route_path) != refused:
      return
    doc = json.loads(kept.raw)
    self.params.put(ROUTE_KEY, doc, block=True)
    self.last_raw = json.dumps(doc).encode()  # the bytes Params writes for a JSON param: navd does not parse its own write
    cloudlog.event('turnpilot.route_put_back', route_id=kept.doc_id, refused_bytes=len(refused), mono=now)

  # Following the route

  def _drop_tracker(self) -> None:
    self.tracking = self.tracker = self.executor = self.progress = None

  def _start(self, route: Route, now: float) -> None:
    posed = route.prepared.posed and route.received >= self.onroad_since
    self.tracker = self.tracker_factory(route.doc, route.doc.start_s if posed else None)
    self.executor = None
    self.tracking = route
    self.following_since = now

  def _missing(self, now: float) -> list[str]:
    """What the WP7 executor still waits for: this drive's CarParams, and executor inputs not arriving."""
    missing = [] if self.car.params is not None else [CAR_PARAMS_KEY]
    return missing + [s for s in EXECUTOR_INPUTS if now - self.sm.recv_time[s] > INPUT_STALE_S]

  def _build(self, route: Route, now: float) -> None:
    """The executor for the followed route. With a Car it waits, quietly at first, for CarParams and every input."""
    if self.executor_factory is None:
      return
    if self.profiles is None:
      raise RuntimeError(f'no turn timing profile: {self.profile_error}')
    if self.car is not None and (missing := self._missing(now)):
      if now - self.following_since >= START_WAIT_S:
        self._degraded(missing, now)
      return
    self.executor = self.executor_factory(route, self.profiles.profile, self.counters)
    if self.car is not None and not self.car.long_control:
      self._once(NO_SPEED_CONTROL, now)

  def _degraded(self, missing: list[str], now: float) -> None:
    self._once(degraded(missing[0]), now, f'missing {missing}')

  def _profile(self, now: float) -> None:
    """The turn timing profile follows modelV2.big (plan 2.1, 5.5). A stepping WP7 executor re-pulses or warns mid-turn and
    raises the "Model changed" prompt itself; otherwise navd raises it, and an executor that is not stepping (the resume gate,
    a reroute) is rebuilt with the new profile before it steps."""
    if self.profiles is None or not self.sm.updated['modelV2']:
      return
    if self.profiles.update(self.sm['modelV2'].big):
      cloudlog.event('turnpilot.model_changed', big=self.profiles.big, profile=self.profiles.profile.model)
      if isinstance(self.executor, Executor) and self.stepped:
        self.executor.model_changed(self.profiles.profile, now)
      else:
        if isinstance(self.executor, Executor):
          self.executor = None
        self.alerts.raise_alert(MODEL_CHANGED, now)
    if not self.profiles.profile.calibrated and self.tracking is not None:
      self._once(UNCALIBRATED, now)

  def _watch_mapsd(self, now: float) -> None:
    """mapsd draws the panel map from navRoute; selfdrived ignores its death (U17), so navd says so (plan 2, D7)."""
    if not self.onroad or not self.sm.updated['managerState']:
      return
    for proc in self.sm['managerState'].processes:
      if proc.name == MAPSD and proc.shouldBeRunning and not proc.running:
        self._once(MAP_STOPPED, now, f'exit code {proc.exitCode}')

  def _gate_open(self, now: float) -> bool:
    """The resume prompt goes out, and finishes its listing, before the executor steps (plan 3.2)."""
    if self.gate is not None and not self.alerts.finished(self.gate, now):
      return False
    self.gate = None
    return True

  def _track(self, ctx: Context) -> None:
    route = self.link.route
    self.stepped = False
    if self._winding(ctx.now) and not (self.tracking is route and self.link.state in EXECUTING):
      # the link left the route (reroute, arrival, ended) just as a turn ended: its cap and watch still run on this route
      self.progress = self.tracker.update(self.sm, ctx.now)
      self._step_executor(ctx.now)
      return
    if not self.onroad or route is None or not route.executable:
      self._drop_tracker()
      self.guidance = self._idle(ctx.now)
      return
    if self.tracking is not route:
      self._start(route, ctx.now)
    self.progress = self.tracker.update(self.sm, ctx.now)
    if self.executor is None:
      self._build(route, ctx.now)
    if self.executor is not None and self.link.state in EXECUTING and self._gate_open(ctx.now):
      self._step_executor(ctx.now)
    else:
      self.guidance = self._idle(ctx.now)

  def _step_executor(self, now: float) -> None:
    self.stepped = True
    guidance = self.executor.step(self.progress, self.sm, now)
    self._take_counters(guidance.counters, now)
    self.guidance = guidance
    if isinstance(self.executor, Executor):
      route_id = self.tracking.doc.id
      for event in self.executor.drain_events():
        what = event.pop('event')
        cloudlog.event('turnpilot.maneuver', what=what, route_id=route_id, **event)
      if stale := [s for s in EXECUTOR_INPUTS if now - self.sm.recv_time[s] > INPUT_STALE_S]:
        self._degraded(stale, now)

  def _idle(self, now: float) -> Guidance:
    """No executor steps: no desire and no cap, but the RES prompt still runs onroad with openpilot longitudinal (plan 5.10)."""
    guidance = idle_guidance(self.counters)
    if self.onroad and self.car is not None and self.car.long_control and self.car.resume.update(self.sm, now):
      return replace(guidance, hold_prompt=True, alerts=(RES_PROMPT,))
    return guidance

  def _take_counters(self, counters: Counters, now: float) -> None:
    """Consumers act on every change of a counter, so one going backwards is a bug, never a reset."""
    held = self.counters
    if counters.pulse_seq < held.pulse_seq or counters.clear_seq < held.clear_seq or counters.lane_need_id < held.lane_need_id:
      raise RuntimeError(f'intent counters went backwards: {held} to {counters}')
    if counters.clear_seq > held.clear_seq:
      self.clear_check = (counters.clear_seq, now + CLEAR_CONFIRM_S)
    self.counters = counters

  # Publishing

  def _publish(self, ctx: Context) -> None:
    route = self.link.route
    drawn = route if route is not None and route.executable and route.prepared.path is not None else None
    s = self.progress.s if self.progress is not None and self.tracking is route else 0.
    self.outputs.route(ctx.now, drawn.doc.id if drawn else None, drawn.prepared.path if drawn else None, s)
    self.outputs.instruction(ctx.now, self._instruction)
    if self.onroad and route is not None and route.executable:
      self.outputs.log_route(route.doc.id, route.prepared.parts)
    self.outputs.raw_tick()

  def _instruction(self):
    route, progress = self.tracking, self.progress
    if route is None or progress is None or route is not self.link.route:
      return nav_instruction_msg(None, [], 0., None, False, WITHHOLD_NOTHING)
    maneuvers, idx = route.maneuvers, self.guidance.maneuver_idx
    index = idx if 0 < idx < len(maneuvers) else next_maneuver(maneuvers, progress.s)
    return nav_instruction_msg(route.doc, maneuvers, progress.s, index, progress.trusted, route.prepared.withholding)

  def _gps(self, now: float) -> tuple[str, float]:
    if self.progress is not None:
      return self.progress.gps_state, self.progress.s_std
    fix = newest_fix(self.sm)
    fresh = fix is not None and now - fix.recv <= position.FIX_TIMEOUT
    return (position.OK, fix.accuracy) if fresh else (position.LOST, math.inf)

  def _publish_intent(self, now: float) -> None:
    gps, std = self._gps(now)
    link = self.link
    route_id = link.current_id or (link.destination.id if link.destination is not None else None) or ''
    relayed = now - self.selfdrive_at <= SELFDRIVE_FRESH_S
    alerts = self.alerts.listed(now, relayed)
    # U19 hides stock resumeRequired only while holdPrompt is set, so it stays set while the RES prompt is listed (WP11)
    guidance = replace(self.guidance, hold_prompt=self.guidance.hold_prompt or RES_PROMPT in alerts)
    msg = intent_msg(guidance, route_id=route_id, state=link.nav_state, gps=gps, position_std=std, fault=self.fault,
                     fault_cause=self.cause if self.fault else '', alerts=alerts,
                     request_seq=link.request.seq if link.request is not None else 0)
    self.outputs.send(TP_INTENT, msg)


def run(navd: NavD, sm, until: float = math.inf) -> None:
  """The loop: 20 Hz onroad and offroad, until time.monotonic() passes `until`. Ticks keep to a schedule, so sleep
  overshoot does not slow the rate. A tick that ends past the next slot restarts the schedule from its end, rather than
  running the missed ticks back to back."""
  slot = time.monotonic()
  while time.monotonic() < until:
    sm.update(0)
    navd.tick(time.monotonic())
    slot += navd.period
    if slot < time.monotonic():
      slot = time.monotonic() + navd.period
    time.sleep(max(slot - time.monotonic(), 0.))


def main() -> None:
  sm = messaging.SubMaster(list(SUBSCRIBES))
  navd = NavD(sm, messaging.PubMaster(list(PUBLISHES)), Params(), car=Car())
  try:
    run(navd, sm)
  finally:
    navd.close()


if __name__ == "__main__":
  main()
