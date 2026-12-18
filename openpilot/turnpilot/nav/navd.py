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
    a maneuver ends until its speed cap (and a committed turn's over-rotation watch) ends, at most WIND_HOLD_S, holding
    replacements and cancels so long, and off-route and GPS-lost handling with them (link._progress);
  - runs the "Car holding: press RES when clear" prompt itself while it follows a route and no executor steps;
  - checks that plannerd applies its cap (longitudinalPlanSP): while it does not, no edge goes out (_check_cap).
Without one (the WP5 seam tests), executor_factory=None publishes idle guidance.

With no route navd lists no alert and never sets holdPrompt (DRV-1), so plannerd's outputs and the alerts and sounds the
driver gets equal stock 88990b7f7's (D16, test_no_route_parity.py). The process set does not: navd itself runs onroad and
offroad, and mapsd runs only while a route or bare destination is loaded (DRV-4). While it follows a route navd also
watches TurnPilotModelStatus (an unknown runner layout, a failed clear, or a published clearSeq the desire helper never
applied: "Turn memory clear unsupported on this model", once per drive), and managerState while it follows a route or
NavDestination is set ("Map display stopped" when mapsd should run and does not, once per stop). mapsd starting gets the
route at once and every second for a while (Outputs.mapsd_started). Without a turn timing profile a route is shown but not
executed, with a handback that names the cause (_no_profile). Every alert, the executor's, the link's and navd's own, goes
through one AlertList, which takes each event's alerts one at a time and never replaces one waiting (K9). navd's notices are
on tpNavInfo and wait for a screen free of other TurnPilot alerts (_post_notice), so they never hold a turn prompt back.
status.alert carries the link's alerts, and the executor's skips and handbacks too, so the phone can say why the car
rerouted or handed a turn back (_tell_phone).

A tick that raises, an output that cannot be built, or a message `safe_send` refuses, is logged; three in a row set the
intent's `fault` with the cause, which every consumer treats as navd stopped. An intent that cannot be built is replaced by
the minimal fault intent, so nothing a document holds raises out of tick() (NAV-1). navd itself keeps running, and it never
disengages openpilot (D15).
"""
import json
import math
import time
import uuid
from collections import deque
from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass, field, replace
from typing import Protocol

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from opendbc.car.values import PLATFORMS
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.turnpilot.intent import TP_INTENT
from openpilot.turnpilot.nav import lanes, position, tuning
from openpilot.turnpilot.nav.executor import DEFAULT_Q, Executor
from openpilot.turnpilot.nav.link import (BLE_STATUS_KEY, DESTINATION_KEY, EXECUTING, PHONE_DISCONNECTED, PHONE_KEY, ROUTE_KEY,
                                          Context, Link, Route, prepare)
from openpilot.turnpilot.nav.outputs import (RAW_SERVICE, Alert, AlertList, Counters, Guidance, Listing, Outputs, idle_guidance,
                                             intent_msg, nav_instruction_msg, next_maneuver)
from openpilot.turnpilot.nav.position import Position, Progress, newest_fix
from openpilot.turnpilot.nav.providers import WITHHOLD_NOTHING
from openpilot.turnpilot.nav.resume import RES_TEXT, ResumePrompt
from openpilot.turnpilot.nav.route_doc import CANCEL, Control, Pose, RouteDoc

# 20 Hz onroad and offroad. plannerd's NavSpeed counts intent older than intent.stale_s (0.5 s) as navd stopped and raises
# tpNavHandback, and plannerd runs while navd is still offroad at drive start and already offroad at shutdown, so a 2 Hz
# offroad intent read as navd not responding (K7). The params are still read at 2 Hz (PARAM_POLL_S).
PERIOD = 0.05
PARAM_POLL_S = 0.5
FAULT_TICKS = 3  # consecutive failed ticks before the intent reports fault
SELFDRIVE_FRESH_S = 1.  # selfdriveState this recent means selfdrived relays the alerts navd lists
INPUT_STALE_S = 1.  # an executor input older than this (by recv_time) is not arriving
START_WAIT_S = 15.  # a followed route still without an executor this long after it started says what it waits for
MOCK_FINGERPRINT, MOCK_BRAND = 'MOCK', 'mock'  # opendbc's mock interface: card's CarParams for a car it does not recognise
CLEAR_CONFIRM_S = 2.  # the desire helper reports a published clearSeq applied within this (2 Hz poll, async param write)
CAR_PARAMS_WAIT_S = 2.  # onroad this long before CarParams is read: the manager clears the last drive's at the transition
WIND_HOLD_S = 10.  # a turn that ended holds its executor (cap, over-rotation watch) at most this long, e.g. stopped past it
MIGRATED_KEY = 'TurnPilotNavMigrated'
NNLC_KEY = 'NeuralNetworkLateralControl'
NNLC_MIGRATED_KEY = 'TurnPilotNnlcMigrated'  # navd's one-time NNLC flip over a stored "0" is done (nnlc_on)
CAR_PARAMS_PERSISTENT_KEY = 'CarParamsPersistent'  # the last car card saw, across drives and boots: the key the UI gates on
# sunnypilot turns NNLC off together with either of these when both are on (ui_state._enforce_constraints, card's
# _cleanup_unsupported_params), so navd never turns NNLC on against them
NNLC_EXCLUSIVE = ('EnforceTorqueControl', 'LateralJerkTorqueController')
MODEL_STATUS_KEY = 'TurnPilotModelStatus'
CAR_PARAMS_KEY = 'CarParams'
RHD_KEY = 'IsRhdDetected'
LANE_TIMER_KEY = 'AutoLaneChangeTimer'
POLLED = (PHONE_KEY, BLE_STATUS_KEY, DESTINATION_KEY, 'IsOffroad', 'ChestnutRetry', 'OnroadCycleRequested', LANE_TIMER_KEY, RHD_KEY,
          MODEL_STATUS_KEY)
EXECUTOR_INPUTS = ('carState', 'carControl', 'controlsState', 'modelV2', 'longitudinalPlan', 'radarState', 'deviceMotion')
# plannerd's plan: whether NavSpeed applies navd's cap. Not an executor input: the replay harnesses do not feed it, and a plan
# never seen says nothing (see _check_cap)
PLAN_SP = 'longitudinalPlanSP'
SUBSCRIBES = (*position.SERVICES, *EXECUTOR_INPUTS, 'deviceState', 'selfdriveState', 'managerState', PLAN_SP)
PUBLISHES = ('navInstruction', 'navRoute', TP_INTENT, RAW_SERVICE)
MAPSD = 'mapsd'
UNKNOWN_LAYOUT = 'unknown'  # modeld_hooks.UNKNOWN (importing modeld_hooks pulls in tinygrad)
# The cap check. NavSpeed follows an intent at most intent.stale_s (0.5 s) old, so the planner's target is held against the
# highest cap navd published in the last CAP_WINDOW_S; CAP_TOL covers Float32 in longitudinalPlanSP.
CAP_WINDOW_S = 0.5
CAP_TOL = 0.05  # m/s
CAP_LOST_TICKS = 3  # ticks in a row of the planner's target above every recent cap: plannerd does not apply it
CAP_BACK_TICKS = 10  # ticks in a row of turnPilot binding at a recent cap: plannerd applies it again
NOTICE_WAIT_MAX_S = 10.  # a notice waits at most this long for a screen free of TurnPilot alerts (a sustained RES prompt)
QUICK_CANCEL_BYTES = 512  # a plain cancel document no larger than this is read on the loop while the parse worker is busy
INFO, PROMPT, SKIP, HANDBACK, TAKE_CONTROL = 'tpNavInfo', 'tpNavPrompt', 'tpNavSkip', 'tpNavHandback', 'tpNavTakeControl'
# The executor's alerts that status.alert also carries, so the phone can say why the car rerouted or handed a turn back
PHONE_EVENTS = (SKIP, HANDBACK)
# navd's notices go on tpNavInfo, so they never hold a turn prompt back (each alert of an event waits its turn, K9). What the
# driver must act on for the upcoming turn stays on tpNavPrompt, and what ends navigation on tpNavHandback.
MODEL_CHANGED = Alert(INFO, 'Model changed: turn timing not calibrated')
UNCALIBRATED = Alert(INFO, 'Turn timing not calibrated for this model')
CLEAR_UNSUPPORTED = Alert(INFO, 'Turn memory clear unsupported on this model')
MAP_STOPPED = Alert(INFO, 'Map display stopped')
NO_SPEED_CONTROL = Alert(INFO, 'Turn speed control unavailable')
RES_PROMPT = Alert(PROMPT, RES_TEXT)
CAP_LOST = Alert(HANDBACK, 'Turn speed control lost: you take the turns')
CAP_LOST_MID_TURN = Alert(TAKE_CONTROL, 'TAKE CONTROL', 'Turn speed control lost')
CAP_BACK = Alert(INFO, 'Turn speed control back')
# No turn timing profile loaded: a route is shown but not executed. A handback, raised through the link so that status.alert
# names the cause for the phone (status carries text1 only), and held for a free screen like a notice (_no_profile)
NO_PROFILE = Alert(HANDBACK, 'Turn timing profile unreadable: you take the turns')
# the link's notices that navd lists on tpNavInfo too (link.py raises them on tpNavPrompt)
LINK_NOTICES = (PHONE_DISCONNECTED.text1,)


def degraded(missing: str) -> Alert:
  """A route that cannot run, or runs on data that stopped arriving, says which (a service, or CarParams)."""
  return Alert(INFO, f'Navigation degraded: no {missing}')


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


def a_car(CP) -> bool:
  """CarParams that name a car. card writes them for a car it does not recognise too (a bench, or a car openpilot does not
  support): opendbc's mock interface, fingerprint MOCK and brand mock, in dashcam mode. Those, and an empty CarParams, name
  no car the comma saw (review3 L7). A recognised platform in dashcam mode is a car."""
  fingerprint = str(CP.carFingerprint)
  return bool(fingerprint) and fingerprint != MOCK_FINGERPRINT and str(CP.brand) != MOCK_BRAND


def nnlc_allowed(params) -> bool:
  """The last car card saw (CarParamsPersistent, the key sunnypilot's UI gates on) is one sunnypilot runs NNLC on: a car
  (a_car), steered by torque, with neither EnforceTorqueControl nor LateralJerkTorqueController on (sunnypilot turns NNLC off
  with either, ui_state._enforce_constraints and card's _cleanup_unsupported_params)."""
  raw = params.get(CAR_PARAMS_PERSISTENT_KEY)
  if raw is None or any(params.get_bool(key) for key in NNLC_EXCLUSIVE):
    return False
  try:
    CP = messaging.log_from_bytes(raw, car.CarParams)
    steer, known = CP.steerControlType, a_car(CP)
  except Exception:
    cloudlog.exception('navd: CarParamsPersistent unreadable')
    return False
  return known and steer == car.CarParams.SteerControlType.torque


def nnlc_on(params) -> bool:
  """Neural-network lateral control on, its default (NAV_PLAN 2.3): the comma four has no NNLC toggle, and the Prius's
  NNLC model matches TOYOTA_PRIUS exactly. sunnypilot's UI removes the key while no car has been seen or for a car that
  does not steer by torque (ui_state._enforce_constraints), the manager writes the default back only at its next start,
  and card reads the key once per drive, before it writes CarParams. So a fresh device drives the first time without
  NNLC, and would stay without it until a reboot. navd calls this at its start and as every drive ends (a drive that
  never moved included), and once a car NNLC can run on has been seen (nnlc_allowed) turns it on where the key is unset,
  and once per install (TurnPilotNnlcMigrated) over a stored "0" too: sunnypilot's old default, which every v2 build before
  this one wrote for the Prius. The flag is set only once such a car has been seen, so a "0" after it is the owner's and
  stands. Returns whether it wrote NNLC."""
  value, migrated = params.get(NNLC_KEY), params.get_bool(NNLC_MIGRATED_KEY)
  if migrated and value is not None:
    return False
  if not nnlc_allowed(params):
    return False
  wrote = value is not True
  if wrote:
    params.put_bool(NNLC_KEY, True, block=True)
  if not migrated:
    params.put_bool(NNLC_MIGRATED_KEY, True, block=True)
  cloudlog.event('turnpilot.nnlc_on', stored=value, migrated=not migrated)
  return wrote


def vehicle_section(raw: bytes | None, last: dict | None = None) -> dict | None:
  """status.vehicle from CarParamsPersistent's bytes: the platform, its brand and a human name for it (the first car_docs
  name opendbc lists for the platform, or the fingerprint where it lists none). None before any car has been seen. CarParams
  that name no car (a_car: an unrecognised car, an empty CarParams) leave `last`, the last car seen, as it was."""
  if raw is None:
    return None
  try:
    CP = messaging.log_from_bytes(raw, car.CarParams)
    fingerprint, brand, known = str(CP.carFingerprint), str(CP.brand), a_car(CP)
  except Exception:
    cloudlog.exception('navd: CarParamsPersistent unreadable')
    return None
  if not known:
    cloudlog.event('turnpilot.vehicle_not_a_car', fingerprint=fingerprint, brand=brand, kept=last is not None)
    return last
  platform = PLATFORMS.get(fingerprint)
  docs = platform.config.car_docs if platform is not None else []
  return {'fingerprint': fingerprint, 'brand': brand, 'name': docs[0].name if docs and docs[0].name else fingerprint}


def read_bytes(path: str) -> bytes | None:
  """The param file's bytes. Params writes a temporary file and renames it, so a read is never torn."""
  try:
    with open(path, 'rb') as f:
      return f.read()
  except FileNotFoundError:
    return None


def fault_cause(e: BaseException) -> str:
  """The cause an intent carries: always encodable, whatever text the exception holds (a document's own strings included)."""
  try:
    text = f'{type(e).__name__}: {e}'
  except Exception:
    text = type(e).__name__
  return text.encode('utf-8', 'backslashreplace').decode('utf-8')[:200]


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


class LateralOff:
  """The SubMaster as the executor sees it while plannerd does not apply navd's cap (NavD._check_cap): carControl.latActive
  reads False, everything else is the real message. The executor then sends no edge (_edge_ok), holds its too-fast skip
  until lateral is back, keeps its prompts going out by distance, and judges a turn the car reaches unpulsed by what the car
  does (ladder K6): taken by the driver, or missed and rerouted."""

  def __init__(self, sm) -> None:
    self._sm = sm

  def __getitem__(self, service: str):
    msg = self._sm[service]
    return _NoLateral(msg) if service == 'carControl' else msg

  def __getattr__(self, name: str):
    return getattr(self._sm, name)


class _NoLateral:
  latActive = False

  def __init__(self, msg) -> None:
    self._msg = msg

  def __getattr__(self, name: str):
    return getattr(self._msg, name)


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
    nnlc_on(params)
    self.route_path = params.get_param_path(ROUTE_KEY)
    # status.vehicle: CarParamsPersistent's bytes are read with the 2 Hz poll (one small file) and parsed when they change
    self.vehicle_path = params.get_param_path(CAR_PARAMS_PERSISTENT_KEY)
    self.vehicle_raw = read_bytes(self.vehicle_path)
    self.vehicle = vehicle_section(self.vehicle_raw)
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
    self.job_odometer = 0.  # the odometer when the job's pose was taken (Prepared.odometer, for link.carried_start)
    self.queued: tuple[bytes, Pose | None] | None = None  # the newest document waiting for the worker
    self.queued_odometer = 0.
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
    # (the ended maneuvers, when navd first saw the newest of them end) while winding
    self.wound: tuple[tuple[object, ...], float] | None = None
    self.winding = False  # after this tick's step, see _winding
    self.caps: deque[tuple[float, float]] = deque()  # (time, vTarget) of each intent sent in the last CAP_WINDOW_S
    self.cap_lost = False  # plannerd does not apply navd's cap: no edge goes out (see _check_cap)
    self.cap_over = self.cap_back = 0  # ticks in a row of the planner's target above the caps, of turnPilot binding at them
    self.cap_told = False  # this loss of the cap has been announced
    self.superseded = False  # a cancel read on the loop took the place of the document the worker parses (_quick_cancel)
    self.publish_error = ''  # why the last intent could not be built or sent ('' when it was)
    self.output_error = ''  # this tick's failed navRoute, navInstruction or RawData0 output, see _publish
    self.instruction_error = ''  # the last navInstruction build failed: until one succeeds (it is built once a second)
    self.failing: set[str] = set()  # outputs whose failure is logged, until they work again
    self.gate: Listing | None = None  # a prompt the driver hears before the executor arms anything
    self.model_status: dict | None = None
    self.drive_status: dict | None = None  # the first TurnPilotModelStatus read this drive: maybe the last drive's
    self.clear_check: tuple[int, float] | None = None  # (clearSeq, deadline) the desire helper must report applied
    self.told: set[Alert] = set()  # once-per-drive prompts already raised this drive
    self.notices: list[tuple[Alert, float]] = []  # (notice, when queued) waiting for a free screen (_post_notice)
    self.phone_raised: tuple[Alert, ...] = ()  # the executor's PHONE_EVENTS alerts raised last tick (_tell_phone)
    self.unprofiled: Route | None = None  # the route told this drive that it runs without a turn timing profile (_no_profile)
    self.destination_set = False  # NavDestination is set (2 Hz poll): mapsd's gate is open (DRV-4)
    self.mapsd_running = False  # managerState last showed mapsd running
    self.mapsd_told = False  # this stop of mapsd has been announced: until it runs again, or the next drive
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
    """A maneuver of the WP7 executor ended and its speed cap still runs: a committed turn's to 10 m past the vertex with
    its over-rotation watch (30 m of odometer, executor.watch), or the cap of a maneuver that ended without a pulse, to 10
    m past its vertex by odometry (executor.passing). For at most WIND_HOLD_S after the newest of them ended, navd keeps
    stepping that executor whatever the link does, and the link holds replacements and cancels as for a committed turn."""
    ex = self.executor
    ended = tuple(t for t in (ex.watch, ex.passing) if t is not None) if isinstance(ex, Executor) else ()
    if not ended:
      self.wound = None
      return False
    if self.wound is None or any(all(t is not seen for seen in self.wound[0]) for t in ended):
      self.wound = (ended, now)  # a maneuver that ended since: its own hold
    else:
      self.wound = (ended, self.wound[1])  # one of them released its cap: the hold runs on
    return now - self.wound[1] < WIND_HOLD_S

  def close(self) -> None:
    self.pool.shutdown(wait=False, cancel_futures=True)

  # The loop

  def tick(self, now: float) -> None:
    """One loop iteration at `now` (time.monotonic(), the clock of sm.recv_time), after sm.update(). Nothing raises out of
    it, whatever a document holds (NAV-1): a failed step counts toward the fault, and an intent that cannot be built or sent
    is replaced by the minimal fault intent (_publish_fault)."""
    try:
      self._step(now)
      cause = self.outputs.cause or self.output_error or None
    except Exception as e:
      cloudlog.exception('navd: tick failed')
      cause = fault_cause(e)
    self.failures = 0 if cause is None else self.failures + 1
    self.cause = cause or ''
    if self.failures == FAULT_TICKS:
      cloudlog.error(f'navd: fault: {self.cause}')
    try:
      self._publish_intent(now)
      self.publish_error = ''
    except Exception as e:
      self._publish_fault(now, e)

  def _publish_fault(self, now: float, e: Exception) -> None:
    """The intent could not be built or sent, e.g. a document's string capnp cannot encode: send the minimal fault intent
    in its place, so every consumer treats navd as stopped. NavSpeed raises tpNavHandback (loud, with a chime) and holds a
    committed turn's cap by dead reckoning, and the desire helper drops the desire and finishes a committed turn on its own.
    The counters carry on unchanged, because consumers act on every change. Logged once per run of failed ticks."""
    cause = fault_cause(e)
    first = not self.publish_error
    self.publish_error = cause
    if first:
      cloudlog.exception(f'navd: intent not published, sending the fault intent: {cause}')
    try:
      gps, std = self._gps(now)
    except Exception:
      gps, std = position.LOST, math.inf
    try:
      msg = intent_msg(idle_guidance(self.counters), route_id='', state='idle', gps=gps, position_std=std, fault=True,
                       fault_cause=cause, alerts=[], request_seq=0)
      self.outputs.send(TP_INTENT, msg)
    except Exception:
      if first:
        cloudlog.exception('navd: the fault intent was not sent either')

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
    self._check_cap(now)
    self._track(ctx)
    self._profile(now)
    self._watch_mapsd(now)
    ctx = replace(ctx, progress=self.progress, vehicle=self.vehicle, driver=self._driver_turns(now))
    # a committed turn, and an ended one while it winds down, hold replacements and cancels (link._wait_free)
    self.winding = self._winding(now)
    self.link.update(ctx, replace(self.guidance, committed=self.guidance.committed or self.winding))
    link_alerts = self.link.take_alerts()
    self._tell_phone(link_alerts)
    for alert in self.guidance.alerts:  # the executor's, and the RES prompt: time-critical
      self.alerts.raise_alert(alert, now, urgent=True)
    for alert in link_alerts:
      if alert.text1 in LINK_NOTICES:
        self._notice(replace(alert, event=INFO), now)
      elif alert == NO_PROFILE:  # navd's own, raised through the link for status: it waits for a free screen
        self._notice(alert, now)
      else:
        self.alerts.raise_alert(alert, now)
    self._post_notice(now)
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
    self.notices = []
    self.unprofiled = None
    self.mapsd_told = False
    if self.onroad:
      self.mapsd_running = False  # mapsd starts with the drive: its first running state is a start (Outputs.mapsd_started)
    self.drive_status = None
    self.clear_check = None
    self.caps.clear()
    self.cap_lost, self.cap_over, self.cap_back, self.cap_told = False, 0, 0, False
    if self.car is not None:
      self.car.params = None  # the manager clears CarParams at the onroad transition, and card writes this drive's
    if self.onroad:
      self.onroad_since = ctx.now
      if (alert := self.link.on_onroad(ctx)) is not None:
        self.gate = self.alerts.raise_alert(alert, ctx.now, urgent=True)
    else:
      self.link.on_offroad()
      nnlc_on(self.params)  # card has written this drive's car; the next drive reads NNLC at its start

  def _once(self, alert: Alert, now: float, cause: str = '', any_time: bool = False) -> None:
    """A notice the driver hears at most once per drive, logged with its cause when raised. Only while navd follows a route
    (unless any_time): with no route navd lists nothing, as stock (DRV-1), and a condition that holds is raised once a route
    is followed."""
    if not any_time and self.tracking is None:
      return
    if alert not in self.told:
      self.told.add(alert)
      self._notice(alert, now)
      if cause:
        cloudlog.error(f'navd: {alert.text1}: {cause}')

  def _notice(self, alert: Alert, now: float) -> None:
    """A notice of navd's (tpNavInfo, K9): it waits in navd until no TurnPilot alert is on selfdrived's screen, because
    selfdrived shows the alert that started last among equal priorities, so a notice listed together with a prompt would
    never be seen. A prompt raised while a notice is up shows at once, over it. Nothing waiting is dropped."""
    if all(alert != waiting for waiting, _ in self.notices):
      self.notices.append((alert, now))

  def _post_notice(self, now: float) -> None:
    """The next notice goes out once no TurnPilot alert of navd's is listed or waiting and the last one has left the
    screen (AlertList.free_at: ALERT_DURATION after it started, with CHIME_MARGIN_S to spare), one at a time. Never over a
    prompt, skip, handback or take-control alert: a sustained one (the RES prompt) holds notices back until it ends. Only
    other notices, e.g. one the executor or the link sustains, are passed after NOTICE_WAIT_MAX_S: the notice then queues on
    tpNavInfo, where AlertList gives each alert its turn."""
    if not self.notices:
      return
    alerts = self.alerts
    busy = {*alerts.entries, *alerts.waiting} | {e for e, t in alerts.free_at.items() if t > now}
    if busy - {INFO}:
      return
    if not busy or now - self.notices[0][1] >= NOTICE_WAIT_MAX_S:
      alerts.raise_alert(self.notices.pop(0)[0], now)

  def _tell_phone(self, link_alerts: list[Alert]) -> None:
    """Raise the executor's skips and handbacks through the link too, so status.alert (text1 only) says why the car rerouted
    or handed a turn back. Each once, on the tick it is first raised, since every raise writes status. Raised after the
    link's own alerts of the tick (link_alerts, already taken), so a skip's text stands over its "Rerouting" (status.route
    and status.request carry the reroute itself), but never over the link's own skip or handback of the tick, such as
    "Navigation ended: repeated reroutes". Nor when the link has just released a replacement (link.fresh false): that status
    describes the new route, and the skip was the old one's. navd lists them from the guidance, so the link's copies are
    taken back at once."""
    raised = tuple(alert for alert in self.guidance.alerts if alert.event in PHONE_EVENTS)
    new = [alert for alert in raised if alert not in self.phone_raised]
    self.phone_raised = raised
    if not new or not self.link.fresh or any(alert.event in PHONE_EVENTS for alert in link_alerts):
      return
    for alert in new:
      self.link.raise_alert(alert)
    self.link.take_alerts()

  # Documents and params

  def _poll(self, ctx: Context) -> None:
    if ctx.now < self.next_poll:
      return
    self.next_poll = ctx.now + PARAM_POLL_S
    raw = read_bytes(self.route_path)
    if raw != self.last_raw:
      self.last_raw = raw
      if raw is not None:
        self._submit(raw, ctx)
    vehicle_raw = read_bytes(self.vehicle_path)
    if vehicle_raw != self.vehicle_raw:
      self.vehicle_raw, self.vehicle = vehicle_raw, vehicle_section(vehicle_raw, self.vehicle)
    values = {key: self.params.get(key) for key in POLLED}
    self.lane_timer = values[LANE_TIMER_KEY]
    self.destination_set = values[DESTINATION_KEY] is not None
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
    changed, self.model_status = status != self.model_status, status
    if changed:  # one value: the param is writable over BLE, and a key such as 'event' must not fail the tick (NAV-15)
      cloudlog.event('turnpilot.model_status', status=status)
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
        # navd's own clear, published while it followed a route: announced even if the route has just ended
        self._once(CLEAR_UNSUPPORTED, now, f'clearSeq {seq} not applied within {CLEAR_CONFIRM_S} s: {status}', any_time=True)

  def _submit(self, raw: bytes, ctx: Context) -> None:
    pose = ctx.pose if ctx.onroad else None
    if self.job is None:
      self.job, self.job_raw, self.job_odometer = self.pool.submit(prepare, raw, pose), raw, ctx.odometer
    elif not self._quick_cancel(raw, ctx):
      self.queued, self.queued_odometer = (raw, pose), ctx.odometer

  def _quick_cancel(self, raw: bytes, ctx: Context) -> bool:
    """NAV-3: a cancel must not wait behind the worker, which can be busy for seconds with a large document. A small plain
    (not gz) document that is a cancel the link takes now (no id, or the current or pending id) is parsed on the loop with the
    same parse and offered at once. The documents written before it, the one the worker parses and any queued, are then
    superseded and dropped: the route param has moved on past them, as when a queued document gives way to a newer one.
    Anything else waits its turn: a gz document is never inflated on the loop."""
    if len(raw) > QUICK_CANCEL_BYTES:
      return False
    try:
      doc = json.loads(raw)
    except ValueError:
      return False
    if not isinstance(doc, dict) or 'cancel' not in doc or 'gz' in doc:
      return False
    try:
      prepared = prepare(raw, None)
    except Exception:
      cloudlog.exception('navd: a small cancel failed to parse on the loop; it waits for the worker')
      return False
    result, link = prepared.result, self.link
    if not (isinstance(result, Control) and result.kind == CANCEL and link.cancels(result.id)):
      return False
    self.superseded, self.queued = True, None
    cloudlog.event('turnpilot.quick_cancel', cancel_id=result.id, route_id=link.current_id)
    self._offer(prepared, raw, ctx)
    return True

  def _collect(self, ctx: Context) -> None:
    if self.job is None or not self.job.done():
      return
    job, raw, odometer, self.job = self.job, self.job_raw, self.job_odometer, None
    superseded, self.superseded = self.superseded, False
    if self.queued is not None:
      queued, self.queued = self.queued, None
      self.job, self.job_raw, self.job_odometer = self.pool.submit(prepare, *queued), queued[0], self.queued_odometer
    if superseded:  # a cancel read on the loop took its place
      cloudlog.event('turnpilot.route_superseded', bytes=len(raw), failed=job.exception() is not None)
      return
    try:
      prepared = job.result()
    except Exception:
      self.link.unusable(ctx.now)  # status and tpNavSkip say so; the exception fails this tick
      self._put_back(raw, ctx.now)
      raise
    if prepared.posed:
      prepared.odometer = odometer
    self._offer(prepared, raw, ctx)

  def _offer(self, prepared, raw: bytes, ctx: Context) -> None:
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
    """The tracker for the route followed now: from where the car was on it as it took over from the route before
    (Route.start_s, used once: the tick after the takeover), else from the car's projection when it was parsed this drive,
    else from its first fix."""
    posed = route.prepared.posed and route.received >= self.onroad_since
    start_s = route.start_s if route.start_s is not None else route.doc.start_s if posed else None
    route.start_s = None
    self.tracker = self.tracker_factory(route.doc, start_s)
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
      self._no_profile(route)
      return
    if self.car is not None and (missing := self._missing(now)):
      if now - self.following_since >= START_WAIT_S:
        self._degraded(missing, now)
      return
    self.executor = self.executor_factory(route, self.profiles.profile, self.counters)
    if self.car is not None and not self.car.long_control:
      self._once(NO_SPEED_CONTROL, now)

  def _no_profile(self, route: Route) -> None:
    """No turn timing profile loaded (ProfileTracker failed when navd started): the route is shown (navRoute,
    navInstruction, status) but never executed, so the car runs as with no route (no desire, no cap, no RES prompt, _idle),
    and the driver takes the turns. Once per route and drive, the driver hears NO_PROFILE (tpNavHandback), and status.alert
    names the cause for the phone: it is raised through the link, and navd holds it, like a notice, for a screen free of
    other TurnPilot alerts, or the link's "Route accepted", listed on the same tick, could hide it and its chime. The intent
    does not fault: a faulted intent shows every alert as "navd not responding", never the cause. plannerd's NavSpeed relays
    it even when it failed on the same profile at drive start (provisional.json broken): selfdrived, without a profile too,
    then shows it as "Navigation stopped" with the cause on its second line."""
    if self.unprofiled is route:
      return
    self.unprofiled = route
    cloudlog.error(f'navd: route {route.doc.id} not executed, no turn timing profile: {self.profile_error}')
    self.link.raise_alert(NO_PROFILE)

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
        if self.tracking is not None:  # with no route, nothing is listed, as stock
          self._notice(MODEL_CHANGED, now)
    if not self.profiles.profile.calibrated and self.tracking is not None:
      self._once(UNCALIBRATED, now)

  def _watch_mapsd(self, now: float) -> None:
    """mapsd draws the panel map from navRoute; selfdrived ignores its death (U17), so navd says so (plan 2, D7).

    mapsd runs while NavDestination is set (DRV-4). It stopped when the manager means it to run (shouldBeRunning) and it
    does not, whatever its exit code: the manager's own stop when the gate closes shows shouldBeRunning false, with a
    nonzero exit code until it is reaped, and is not a stop. "Map display stopped" goes out once per stop, onroad, while
    navd follows a route or NavDestination is set, so also before following starts (an athena destination waiting for the
    phone's route). With neither, nothing is listed, as stock (DRV-1). A stop is announced again only after mapsd ran again,
    or in the next drive. mapsd seen running after it was not has just started: it gets the route now (Outputs.mapsd_started)."""
    if not self.sm.updated['managerState']:
      return
    for proc in self.sm['managerState'].processes:
      if proc.name != MAPSD:
        continue
      if proc.running and not self.mapsd_running:
        self.outputs.mapsd_started(now)
      self.mapsd_running = proc.running
      if proc.running:
        self.mapsd_told = False
      elif (proc.shouldBeRunning and self.onroad and not self.mapsd_told and
            (self.tracking is not None or self.destination_set)):
        self.mapsd_told = True
        cloudlog.error(f'navd: {MAP_STOPPED.text1}: exit code {proc.exitCode}, following {self.tracking is not None}')
        self._notice(MAP_STOPPED, now)

  def _check_cap(self, now: float) -> None:
    """Whether plannerd applies navd's cap; while it does not, the executor sends no edge (LateralOff), and the driver hears
    why when it next steps. plannerd takes the lowest of its targets, turnPilot's among them (U13), so while NavSpeed applies
    the cap, longitudinalPlanSP.vTarget is never above the cap of an intent it can be following: the highest cap navd sent in
    the last CAP_WINDOW_S. A target above that on CAP_LOST_TICKS plans in a row means NavSpeed is not applying it: a NavSpeed
    fault (stock outputs for the episode), or navd's intent stale or faulted as NavSpeed sees it. A level, not NavSpeed's
    handback: that is raised once per episode, and navd's own handbacks reach longitudinalPlanSP.events too. A target at or
    below the caps says nothing while another target is lower, so the loss holds until turnPilot is seen binding at a recent
    cap on CAP_BACK_TICKS plans in a row. Only with openpilot longitudinal: without it NavSpeed never binds and the executor
    assumes no cap. A plan never seen, or no longer arriving, says nothing: the replays do not feed one, and a dead plannerd
    shows as a stale longitudinalPlan, an executor input."""
    if (self.car is None or not self.car.long_control or not self.sm.seen[PLAN_SP] or not self.sm.updated[PLAN_SP] or
        now - self.sm.recv_time[PLAN_SP] > INPUT_STALE_S or not self.caps):
      return
    plan = self.sm[PLAN_SP]
    low, high = min(cap for _, cap in self.caps), max(cap for _, cap in self.caps)
    if plan.vTarget > high + CAP_TOL:
      self.cap_over, self.cap_back = self.cap_over + 1, 0
    elif plan.longitudinalPlanSource == 'turnPilot' and plan.vTarget >= low - CAP_TOL:
      self.cap_over, self.cap_back = 0, self.cap_back + 1
    else:
      self.cap_over = self.cap_back = 0
    if not self.cap_lost and self.cap_over >= CAP_LOST_TICKS:
      self.cap_lost = True
      cloudlog.error(f'navd: plannerd does not apply the turn speed cap: target {plan.vTarget:.2f} m/s, ' +
                     f'caps {low:.2f} to {high:.2f} m/s, source {plan.longitudinalPlanSource}')
    elif self.cap_lost and self.cap_back >= CAP_BACK_TICKS:
      self.cap_lost = False
      cloudlog.event('turnpilot.cap_back', announced=self.cap_told)
      if self.cap_told and self.tracking is not None:
        self._notice(CAP_BACK, now)
      self.cap_told = False

  def _driver_turns(self, now: float) -> str | None:
    """Why the driver takes the turns of the route the link executes, as status route.turns and route.reason say for as
    long as it lasts (CONTRACT.md status): no turn timing profile ('noProfile', for navd's run), plannerd not applying the
    cap ('capLost': no edge goes out), or no executor START_WAIT_S into following the route ('degraded': this drive's
    CarParams or an executor input missing, the alert names which). None while, as far as navd knows, the car steers them."""
    if self.profiles is None:
      return 'noProfile'
    if self.cap_lost:
      return 'capLost'
    if self.car is not None and self.tracking is not None and self.executor is None and now - self.following_since >= START_WAIT_S:
      return 'degraded'
    return None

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
    if self.cap_lost and not self.cap_told:
      self.cap_told = True
      committed = isinstance(self.executor, Executor) and self.executor.committed
      self.alerts.raise_alert(CAP_LOST_MID_TURN if committed else CAP_LOST, now, urgent=True)
      cloudlog.error(f'navd: turn speed control lost, no further edges (committed={committed})')
    # without the cap the executor sees openpilot lateral off: no edge goes out, the prompts still do, and a turn the car
    # reaches unpulsed is judged by what the car does (the driver takes it, or it is missed and rerouted)
    guidance = self.executor.step(self.progress, LateralOff(self.sm) if self.cap_lost else self.sm, now)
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
    """No executor steps: no desire and no cap. The RES prompt still runs, with openpilot longitudinal, while navd follows a
    route the link executes (plan 5.10), e.g. before the executor is built or while the resume prompt finishes. With no
    route it never does (DRV-1): holdPrompt stays false, so U19 leaves stock's silent resumeRequired banner as it is. Nor
    with no turn timing profile, which no route can be executed without (_no_profile): the car then runs as with no route."""
    guidance = idle_guidance(self.counters)
    wants_go = self.onroad and self.car is not None and self.car.long_control and self.car.resume.update(self.sm, now)
    if wants_go and self.tracking is not None and self.link.executing and self.profiles is not None:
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
    """navRoute, navInstruction and RawData0. One that raises (a document's string capnp cannot encode) stops neither the
    others nor the intent: it fails the tick with its cause, and FAULT_TICKS failed ticks in a row fault the intent, which is
    loud. navInstruction is built once a second, so a build that raised stays the tick's failure until a build succeeds, or
    the fault would never come. Each output's failure is logged once until it works again."""
    route = self.link.route
    drawn = route if route is not None and route.executable and route.prepared.path is not None else None
    s = self.progress.s if self.progress is not None and self.tracking is route else 0.
    errors = [
      self._output('navRoute', lambda: self.outputs.route(ctx.now, drawn.doc.id if drawn else None,
                                                          drawn.prepared.path if drawn else None, s)),
      self._output('navInstruction', lambda: self.outputs.instruction(ctx.now, self._build_instruction)) or self.instruction_error,
      self._output(RAW_SERVICE, lambda: self._raw(route)),
    ]
    self.output_error = next((e for e in errors if e), '')

  def _output(self, service: str, send: Callable[[], None]) -> str:
    try:
      send()
    except Exception as e:
      if service not in self.failing:
        self.failing.add(service)
        cloudlog.exception(f'navd: {service} failed')
      error = f'{service}: {fault_cause(e)}'
      if service == 'navInstruction':
        self.instruction_error = error
      return error
    if service != 'navInstruction' or not self.instruction_error:
      self.failing.discard(service)
    return ''

  def _raw(self, route: Route | None) -> None:
    if self.onroad and route is not None and route.executable:
      self.outputs.log_route(route.doc.id, route.prepared.parts)
    self.outputs.raw_tick()

  def _build_instruction(self):
    self.instruction_error = ''  # a build is due: its result, or its send's (_output), stands until the next one
    return self._instruction()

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
    # U19 hides stock resumeRequired while holdPrompt is set, so it is set exactly while the RES prompt is listed (WP11):
    # a RES prompt still waiting its turn on the prompt event, or not relayed, leaves stock's banner up, never nothing
    guidance = replace(self.guidance, hold_prompt=RES_PROMPT in alerts)
    msg = intent_msg(guidance, route_id=route_id, state=link.nav_state, gps=gps, position_std=std, fault=self.fault,
                     fault_cause=self.cause if self.fault else '', alerts=alerts,
                     request_seq=link.request.seq if link.request is not None else 0)
    if self.outputs.send(TP_INTENT, msg):
      self.caps.append((now, guidance.v_target))  # what plannerd's NavSpeed can be applying (_check_cap)
    while self.caps and now - self.caps[0][0] > CAP_WINDOW_S:
      self.caps.popleft()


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
