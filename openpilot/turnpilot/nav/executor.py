"""TurnPilot's maneuver executor (plan 5.2-5.12; D2, D8, D11, D13): one route's per-maneuver state machine at 20 Hz.

navd builds one Executor per followed route through its executor_factory, with the route's maneuvers, the turn timing
profile and the intent counters, and calls step() every onroad tick while the route executes. step() returns an
outputs.Guidance, which navd copies into CustomReserved19. The counters (pulseSeq, clearSeq, laneNeedId) carry over from
the counters given, because the desire helper treats any change as an edge, a clear or a new lane request.

Per maneuver: pending -> prepare -> armed -> committed -> executing -> done, with exits to skipped, missed and manual.
  - prepare: within the lane-request distance, max(400 m, 15 s x v) for a turn and n x max(800 m, 30 s x v) for a keep, n
    the lanes to cross (EX-10). Lane requests, the skip test and the turn-ahead announcement run here. A lane request goes
    out only toward a lane lanes.lane_ok establishes; a lane it cannot (a turn pocket, a lane the route only counts) is
    the driver's to take, said once (EX-2).
  - armed: turnZone (the turn prompt, or 40 m / 4 s ahead): the turn-side blinker now means "turn" (plan 5.3).
  - committed: the first rising edge. From here the maneuver only moves forward and nothing skips it. The distance to
    the vertex is the commit distance less the odometry since, so a GPS jump near a corner cannot end it early.
  - executing: 15 deg turned (turns) or 5 m before the gore (keeps).
A skip (before commit) or a miss asks for a reroute; the executor then idles on that maneuver until navd replaces it.

Edges follow plan 5.5 and 5.7: never while stopping (standstill included), never without latActive, never before the start
heading is verified, and for turns no new edge after 15 deg turned or while the plan already curves toward the side (first
pulses and the resume edge excepted). The response check reads the plan, not desireState, which echoes every pulse (WP0;
tuning.Response). A missed response gets one more edge, then the maneuver is missed. Turned angle comes from
deviceMotion.orientationNED yaw, unwrapped, from the incoming leg: the yaw the car held YAW_REF_M before the vertex, so a
turn the driver began before the pulse still counts in full (ladder K5).

Before commit the distance to the vertex is the tracker's, except after a tracker jump: a one-tick change of d far beyond
the odometry and the tracker's own s_std (a corner projection jump, ladder K1/K4). The jump is logged (positionJump); near
the vertex the executor then carries d by odometry from the last consistent reading, with that reading's s_std. A turn
whose vertex the car passes without a pulse (openpilot lateral off, a jump, an unverified heading) is not missed there: what
the car does decides (ladder K4, K6). Turned onto the exit leg, it ends done without a chime (causes driver, noPulse,
positionJump); straight on 10 m past the vertex, or into another exit, it is the loud missed path (a skip, positionJump,
after a jump). A keep is judged by route progress instead, because yaw cannot tell a gentle diverge.

navd also injects q (TurnPilotModelStatus), the curb side (lanes.curb_side(isRHD)), lane_changes (AutoLaneChangeTimer is
not OFF), long_control (openpilot longitudinal), the car's maxLateralAccel and a shared ResumePrompt, and calls
model_changed() when modelV2.big flips. It raises the once-per-drive "Turn speed control unavailable" itself.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from openpilot.cereal import log
from openpilot.turnpilot.events import ALERT_DURATION
from openpilot.turnpilot.intent import NO_CAP
from openpilot.turnpilot.nav import lanes
from openpilot.turnpilot.nav.maneuvers import MANUAL_ANGLE, PRIUS, Maneuver
from openpilot.turnpilot.nav.outputs import ALERT_LIST_S, Alert, Counters, Guidance, Reroute, Signal
from openpilot.turnpilot.nav.position import Progress
from openpilot.turnpilot.nav.resume import RES_TEXT, ResumePrompt
from openpilot.turnpilot.nav.speed_model import (Cap, TurnSpeed, approach_hold, braked_speed, corner_command, corner_limits,
                                                 plan_corner, plan_curvature, predict, skip_tolerance, turn_speed)
from openpilot.turnpilot.nav.tuning import Profile, Response

LaneChangeState = log.LaneChangeState

INFO, PROMPT, SKIP, HANDBACK, TAKE_CONTROL = 'tpNavInfo', 'tpNavPrompt', 'tpNavSkip', 'tpNavHandback', 'tpNavTakeControl'
LANE_CHANGES_OFF = "Lane changes are off: maneuvers that need one will be skipped"
MODEL_CHANGED = "Model changed: turn timing not calibrated"
ARRIVING = "Arriving: take over to park"
SLOW_FOR_TURN = "Slow for turn"
WAITING_GPS, WAITING_GPS_2 = "Waiting for GPS", "Turns resume with a fix"
# EX-2: a needed lane the car cannot establish (a turn pocket, a lane the route only counts) is the driver's to take
LANE_YOURSELF, LANE_YOURSELF_2 = "Take the {} lane yourself", "The car cannot confirm that lane"

# phases (CustomReserved19.Phase names)
PENDING, PREPARE, ARMED, COMMITTED, EXECUTING = 'pending', 'prepare', 'armed', 'committed', 'executing'
DONE, SKIPPED, MISSED, MANUAL = 'done', 'skipped', 'missed', 'manual'
TERMINAL = (DONE, SKIPPED, MISSED)

# skip and miss causes, logged with the maneuver
TOO_FAST, POSITION_UNTRUSTED, DRIVER_OVERRIDE, STARTS_BEHIND = 'tooFast', 'positionUntrusted', 'driverOverride', 'startsBehind'
POSITION_JUMP = 'positionJump'  # the tracker jumped near the vertex and no pulse went out
ALREADY_PASSED = 'alreadyPassed'  # first seen behind the car once the route is underway (_unreached, EX6-UNREACHED-MIDROUTE-TEXT)
HEADING_UNVERIFIED = 'headingUnverified'  # the first pulse fell due before the start heading could be verified (EX-11)
LANE_NOT_REACHED = lanes.LANE_NOT_REACHED
NO_RESPONSE, WRONG_EXIT, NOT_TAKEN = 'noResponse', 'wrongExit', 'notTaken'
SKIP_TEXT = {TOO_FAST: "too fast", LANE_NOT_REACHED: "lane not reached", POSITION_UNTRUSTED: "position uncertain",
             DRIVER_OVERRIDE: "signalled away", STARTS_BEHIND: "too close at start", POSITION_JUMP: "position uncertain",
             HEADING_UNVERIFIED: "heading uncertain", ALREADY_PASSED: "already passed"}
# causes of a turn taken without a pulse, logged with its quiet done: the driver steered (latActive never seen in turnZone),
# or openpilot steered and the car turned without one
DRIVER, NO_PULSE = 'driver', 'noPulse'
# reroute reasons (status request.reason)
SKIPPED_TURN, MISSED_TURN, START_HEADING = 'skippedTurn', 'missedTurn', 'startHeading'

# pulse triggers, logged with each edge
ANCHOR, GPS, LEAD, KEEP_LEAD, ENTRY, RETRY, MODEL, RESUME = 'anchor', 'gps', 'lead', 'keep', 'entry', 'retry', 'model', 'resume'
FIRST_TRIGGERS = (ANCHOR, GPS, LEAD, KEEP_LEAD)

DT_MDL = 0.05  # s per model frame: Q frames of desire memory last Q x DT_MDL
DEFAULT_Q = 132  # desire.STOCK_Q, until navd reads TurnPilotModelStatus (desire.py pulls in tinygrad, so it is not imported)
MAX_DT = 1.  # s: a longer gap between steps integrates as this much

# plan 5.3: the turn prompt and turnZone
PROMPT_SIGNAL_M = 30.5  # 100 ft of signal before turn-in (Texas 545.104(b), California 22108)
PROMPT_REACT_S = 2.
PROMPT_REPEAT_S = 3.
# The turn prompt chimes at most PROMPT_CHIMES times per maneuver, never repeated at standstill (below MOVING_MPS: 60 s at
# a red inside the prompt zone chimed 19 times), though while the car brakes for a red it does, the last only within
# PROMPT_LAST_S of turn-in at the car's speed, so one still lands close to it. Approaches from 10 to 45 mph chime 3 or 4
# times as before; a crawl is trimmed (EX10-LANE-PROMPT-NAG's spirit).
PROMPT_CHIMES = 4
PROMPT_LAST_S = 3.
# A same-side blinker that goes off before turn-in brings the prompt back once it has stayed off this long: the driver of the
# ladder's 874 s right on track 14-15 (r4) let the stalk off for 0.55 s and put it straight back. A lane change's tail
# that goes off as the prompt falls due chimes SIGNAL_OFF_S later.
SIGNAL_OFF_S = 1.
# A keep (a fork, a ramp, or a 15-45 deg slight turn) is signalled for good once the driver's same-side blinker, put on after
# its prompt fell due, has stayed on this long: its blinker goes off as the car moves over (the ladder's keep onto La Jolla
# Village Drive, r4 OSM: on 2.1 s, off 38 m before turn-in, chimed 0.53 s before turn-in and logged unsignalled). A blinker
# already on as the prompt falls due (a lane change's tail, the stalk of a turn just done) does not latch it (review5 F1)
KEEP_SIGNAL_S = 1.
# Signal.state: the driver's answer to the turn prompt (status next.signal)
SIGNAL_WANTED, SIGNAL_ON, SIGNAL_LATE = 'wanted', 'on', 'late'
# A stalk carried from the maneuver before: a Toyota stalk self-cancels only as the wheel comes back after a turn, which the
# executor marks done at angle - 10 deg turned, before that (0-2 s after the done). A blinker on the side of the last
# maneuver the executor acted on, on without a break since its done, is no signal away from the next maneuver until CARRY_S
# after that done, or while under CARRY_M driven since it, but never past CARRY_MAX_S: above 3.3 m/s the window is 3 s, from
# 2.5 m/s down (a standstill included) it is 4 s. The cap leaves 2 s over the 0-2 s cancel measured at the 1.44 m/s crawl
# out of a turn (2.9 m) for a wheel that comes back slower, and ends before a left 25 m after a right commits at that crawl
# (4.7 s; held, the right stalk skips it 4.2 s after the done): CARRY_M alone took 6.9 s there, and a left 30 m on
# committed inside it against the driver's held right (review3 M1). Once it has been off, the next on is the driver's;
# still on past the window, it is a signal. A blinker on the other side is never carried: the driver moved the stalk. The
# turn prompt does not use the window: a same-side stalk still on is the next maneuver's signal, and one that cancels
# brings the prompt back SIGNAL_OFF_S later (review3 L1).
CARRY_S = 3.
CARRY_M = 10.
CARRY_MAX_S = 4.
ZONE_MIN_M = 40.
ZONE_S = 4.
OVERRIDE_S = 0.15  # an opposite blinker held this long in turnZone before commit is a driverOverride (3 ticks)
# plan 5.2: exits from executing
EXIT_PAST_VERTEX_M = 30.
EXIT_CALM_DPS = 3.
EXIT_CALM_S = 2.
EXIT_MOVING_S = 15.
MOVING_MPS = 0.3
EXIT_HEADING_DEG = 20.
KEEP_EXECUTING_M = 5.  # keeps execute from this far before the gore
# plan 5.7: the stopping verdict
STOP_PLAN_MPS = 0.5
STOP_PAST_JUNCTION_M = 5.
# plan 5.11
UNDERSHOOT_SHARE = 0.3
UNDERSHOOT_MIN_CURV = 0.03
UNDERSHOOT_S = 0.5
EXIT_MISS_M = 1.5
OVER_ROTATION_DEG = 30.
# plan 5.12 and 3.6
MANUAL_ANNOUNCE_M = 200.
MANUAL_PASSED_M = 30.  # back on the route this far past a manual maneuver: "Navigation resumed"
MANUAL_TEXT = {'uturn': "U-turn", 'roundabout': "Roundabout", 'rotary': "Roundabout", 'ferry': "Ferry"}
THEN_TEXT = {'uturn': "U-turn", 'roundabout': "roundabout", 'rotary': "roundabout", 'ferry': "ferry"}
# EX-1: a route is placed while s_std is within the position gate, and stays placed until s_std passes it by this much, so
# a cap is not dropped and raised again tick by tick as s_std wanders across the gate
PLACED_HYST_M = 1.
# EX1-SKIPS-WHERE-BASE-TURNED: an estimate within this std, though over the gate, still says which first-pulse window the
# car is in (the curb window and the far lead without openings are 20 m): a turn ahead is capped on its near edge. Dead
# reckoning through a 300 m GPS gap reaches 15.6 m and a cold first fix starts at 23 m; a posed route without a fix is
# 50 m and no fix at all is inf, and neither is capped. Left again only once the std passes it by PLACED_HYST_M.
COARSE_STD_M = 20.
GPS_WAIT_S = 3.  # no fix and no usable position this long with a maneuver near: "Waiting for GPS" (EX-1)
# EX-3: the approach hold aims this far inside the skip tolerance, about where an approach from steady cruise arrives
# (v_turn + 0.04 to 0.07), and guards turns whose turn-in is at most HOLD_RANGE_M ahead: from further out a car below the
# curve meets it early enough to settle on it (a start from a stop 75 m before turn-in arrives at v_turn + 0.05)
HOLD_MARGIN_MPS = 0.05
HOLD_RANGE_M = 100.
ARRIVE_M = 40.
HEADING_MAX_DEG = 60.
HEADING_RUN_M = 50.
HEADING_SPEED = 3.
OPENING_PAST_M = 1.  # far side: the car is past an opening's mouth once this far beyond it
# provisional debounce for lanes.py's one-frame verdicts (WP8)
LANE_HOLD_S = 0.5
LANE_SETTLE_S = 1.  # after a finished lane change, the debounced verdicts catch up before a further lane is requested
# EX10-LANE-PROMPT-NAG: a lane request's chimed "Signal right to change lanes" is said when the request starts, again at
# half and a quarter of the time it had left to its deadline, while that is over LANE_LAST_S + PROMPT_REPEAT_S away, and a
# last time LANE_LAST_S before the deadline (PROMPT_REPEAT_S after the one before at the earliest): LANE_CHIMES at most,
# where a 3 s repeat chimed 9 to 21 times for one keep
LANE_LAST_S = 8.
LANE_CHIMES = 4
ANCHOR_FRAMES = 2
# K5: the turned angle's reference follows the yaw until this far before the vertex, then holds. It lies inside the 15-30 m
# chord that gives the maneuver's theta (maneuvers._chord), before any driver or corner swing (R4: the human had turned
# about 25 deg by the 5 m deadline).
YAW_REF_M = 20.
# K4: tracker jumps. A change of d over one regular tick more than max(JUMP_MIN_M, JUMP_STD x s_std) beyond the odometry is a
# jump (R3: along-route error p95 0.71 m; the corner jump 13.5 m at s_std 1.5 m). Within JUMP_NEAR_M of the vertex (the
# farthest first pulse is the 40 m far lead) the executor holds odometry over it, until the tracker agrees within JUMP_MIN_M.
JUMP_MIN_M = 3.
JUMP_STD = 3.
JUMP_NEAR_M = 40.
# K6: a keep passed without a pulse is judged once the route and the other branch lie KEEP_APART_M apart at the keep's
# angle (taken within half of that), and at the latest KEEP_JUDGE_MAX_M past the gore.
KEEP_APART_M = 8.
KEEP_JUDGE_MAX_M = 150.
# One event's alerts chime one at a time: navd lists a raise ALERT_LIST_S, selfdrived shows it ALERT_DURATION longer, and
# the next raise must find that alert ended to chime again
CHIME_GAP_S = ALERT_LIST_S + ALERT_DURATION + DT_MDL


class Alerts:
  """Paces the executor's alerts for navd's AlertList, which lists one alert per event. A posted alert is raised on one
  tick, at least CHIME_GAP_S after the previous raise of its event; a sustained one is raised every tick its condition
  holds and goes ahead of those waiting. An urgent one (a skip, a miss, the arrival) is raised on the tick it is posted:
  navd stops stepping the executor once it acts on that tick's guidance, so a queued one would never go out. Every urgent
  one posted on a tick is raised on it, two on one event too (a turn skipped and the next one's, EX-14): navd's AlertList
  takes them one at a time, in turn (K9)."""

  def __init__(self) -> None:
    self.waiting: dict[str, list[Alert]] = {}
    self.held: dict[str, tuple[Alert, float]] = {}
    self.free_at: dict[str, float] = {}
    self.urgent: dict[str, list[Alert]] = {}

  def post(self, alert: Alert, urgent: bool = False) -> None:
    if urgent:
      queue = self.urgent.setdefault(alert.event, [])
      if alert not in queue:
        queue.append(alert)
      return
    queue = self.waiting.setdefault(alert.event, [])
    if alert not in queue:
      queue.append(alert)

  def sustain(self, alert: Alert, now: float) -> None:
    self.held[alert.event] = (alert, now)

  def raised(self, now: float) -> tuple[Alert, ...]:
    out = []
    for event in sorted(self.waiting.keys() | self.held.keys() | self.urgent.keys()):
      held = self.held.pop(event, None)
      queue = self.waiting.get(event)
      if event in self.urgent:
        out += self.urgent.pop(event)
      elif held is not None and held[1] >= now:
        out.append(held[0])
      elif queue and now >= self.free_at.get(event, -math.inf):
        out.append(queue.pop(0))
      else:
        continue
      self.free_at[event] = now + CHIME_GAP_S
    return tuple(out)


class _Hold:
  """A verdict that changes only once the new value has held for `hold` s (WP8: lanes.py judges one frame at a time)."""

  def __init__(self, hold: float, value=None) -> None:
    self.hold = hold
    self.value = value
    self.candidate = value
    self.since = -math.inf

  def update(self, raw, now: float):
    if raw != self.candidate:
      self.candidate, self.since = raw, now
    if raw != self.value and now - self.since >= self.hold:
      self.value = raw
    return self.value


@dataclass
class _Track:
  i: int  # index into the route's maneuvers (Guidance.maneuver_idx, Reroute.avoid)
  m: Maneuver
  speed: TurnSpeed | None
  rl: lanes.RouteLanes
  phase: str = PENDING
  cause: str = ''
  seen: bool = False
  passed: bool = False  # behind the car when first seen, or a manual maneuver driven past
  d: float = math.inf  # m to the vertex (the gore for keeps)
  latch: tuple[float, float] | None = None  # (d, odometer) at commit
  # before commit
  odo: float = 0.  # odometer when d was last read
  raw: float = math.nan  # the published s's d at that reading, for the jump test (continuous s, P-1)
  hold: tuple[float, float] | None = None  # (d, odometer): d by odometry from here, after a jump or once the vertex is passed
  hold_std: float = math.inf  # s_std of the reading the hold carries
  jumped: bool = False  # d is held over a tracker jump near the vertex
  unpulsed: bool = False  # the car passed the vertex without a pulse: what it does decides
  lat_seen: bool = False  # latActive in turnZone before commit
  lat_off_said: bool = False
  # announcements and the turn prompt
  ahead_said: bool = False
  slow_said: bool = False
  zone: bool = False
  prompted: bool = False  # the turn prompt fell due: up from here until the maneuver ends (Guidance.signal)
  prompt_t: float = -math.inf  # its last chime
  due_t: float = math.inf  # when the prompt fell due
  keep_signalled: bool = False  # a keep's blinker, put on after due_t, held KEEP_SIGNAL_S
  off_t: float = -math.inf  # when the same-side blinker last went off before turn-in
  chimes: int = 0
  # the driver's same-side blinker (not hazards; a stalk still on from the maneuver before counts) is on, from the prompt on;
  # a keep's stays set once keep_signalled; latched at turn-in
  signalled: bool = False
  turned_in: bool = False
  override_s: float = 0.
  # lanes
  need: str | None = None
  need_t: float = -math.inf
  need_chimes: int = 0  # "Signal X to change lanes" said for the current request (EX10-LANE-PROMPT-NAG)
  need_points: list[float] = field(default_factory=list)  # its paced points: s left to the request deadline
  next_need_at: float = math.inf
  need_hold: _Hold = field(default_factory=lambda: _Hold(LANE_HOLD_S))  # (side, lane_ok, waits_for_pocket) or None
  skip_hold: _Hold = field(default_factory=lambda: _Hold(LANE_HOLD_S))
  ready_hold: _Hold | None = None  # a keep's (ready, ask, tell) from _keep_ready
  yourself: str | None = None  # the side of the lane the driver was told to take (EX-2)
  pocket: bool = False  # the turn waits on a pocket only the driver can take: the deadline is the first pulse (EX-9)
  lane_wrong: bool = False  # past the deadline, the car is proven in a wrong lane: no first pulse
  # schedule
  gate_checked: bool = False
  fast_frames: int = 0
  judged: float | None = None  # the tick (Executor.t) of the last skip-test verdict, `fast`
  fast: bool = False
  was_fast: bool = False  # some verdict has judged the turn too fast: its first pulse waits for calm_frames (R2)
  calm_frames: int = 0  # consecutive verdicts not too fast since the last one that was
  anchor_frames: int = 0
  yaw_ref: float | None = None  # deg: the incoming leg's yaw, held from YAW_REF_M before the vertex or the first edge
  last_edge: float = -math.inf
  entry_done: bool = False
  cleared: bool = False  # a stop cleared the pulse: the next edge is a new first pulse inside the window
  stopped: bool = False
  model_repulse: bool = False
  check_until: float | None = None  # end of the open response window
  retried: bool = False
  retry_due: bool = False
  responded: bool = False
  r_plan: float = math.inf  # the tightest corner radius the plan has shown since it took the pulse
  complete: bool = False  # a plan reading showed the whole corner (EX-7)
  wide: TurnSpeed | None = None  # the plan's whole corner, wider than the route's: the corner speed from turn-in on
  # executing
  moving_s: float = 0.
  calm_s: float = 0.
  still_s: float = 0.
  resume_due: bool = False
  under_s: float = 0.
  watch_until: float = 0.  # odometer reading that ends the over-rotation watch

  @property
  def sign(self) -> float:
    return 1. if self.m.side == lanes.RIGHT else -1.

  @property
  def turn(self) -> bool:
    return self.m.kind == 'turn'


def plan_response(model_v2, side: float, d: float, response: Response) -> bool:
  """The model has taken a turn pulse: its plan's lateral offset toward `side` (+1 right) at the response reach (or the
  plan's end) reaches plan_dy_min_m, or its heading toward the side within that reach passes plan_heading_min_deg."""
  x = np.asarray(model_v2.position.x, dtype=float)
  y = np.asarray(model_v2.position.y, dtype=float)
  heading = np.asarray(model_v2.orientation.z, dtype=float)
  if len(x) < 2 or not (len(x) == len(y) == len(heading)):
    return False
  s = np.concatenate(([0.], np.cumsum(np.hypot(np.diff(x), np.diff(y)))))
  reach = min(max(response.plan_arc_m, d + response.past_vertex_m), s[-1])
  if side * np.interp(reach, s, y) >= response.plan_dy_min_m:
    return True
  return bool(np.degrees(np.max(side * heading[s <= reach])) >= response.plan_heading_min_deg)


def stopping_verdict(sm, d: float | None) -> bool:
  """Red always means stop (plan 5.7): the model or the planner wants to stop, the car is at standstill, or the plan
  falls below 0.5 m/s no more than 5 m past the junction d ahead."""
  model = sm['modelV2']
  if model.action.shouldStop or sm['longitudinalPlan'].shouldStop or sm['carState'].standstill:
    return True
  if d is None:
    return False
  vx = np.asarray(model.velocity.x, dtype=float)
  px = np.asarray(model.position.x, dtype=float)
  return len(vx) == len(px) and bool(np.any((vx < STOP_PLAN_MPS) & (px <= d + STOP_PAST_JUNCTION_M)))


def _wrap(angle: float) -> float:
  return (angle + 180.) % 360. - 180.


class Executor:
  def __init__(self, maneuvers: list[Maneuver], profile: Profile, counters: Counters, *, q: int = DEFAULT_Q,
               curb: str = lanes.RIGHT, long_control: bool = True, lane_changes: bool = True,
               max_lateral_accel: float = PRIUS.max_lateral_accel, resume: ResumePrompt | None = None) -> None:
    self.q = q
    self.curb = self.car_curb = curb  # the curb side navd passes, modeld's convention; self.curb becomes the route's (EX-17)
    self.long_control = long_control
    self.lane_changes = lane_changes
    self.max_lateral_accel = max_lateral_accel
    self._set_profile(profile)
    self.pulse_seq, self.clear_seq, self.lane_need_id = counters.pulse_seq, counters.clear_seq, counters.lane_need_id
    self.alerts = Alerts()
    self.resume = resume if resume is not None else ResumePrompt()
    self.events: list[dict] = []
    self.tracks = [self._track(i, m) for i, m in enumerate(maneuvers)]
    self.idx = 0
    self.t: float | None = None
    self.odometer = 0.
    self.yaw = 0.  # deg, unwrapped NED yaw: right turns increase it
    self.yaw_raw: float | None = None
    self.yaw_rate = 0.
    self.lc_busy = self.lc_done = False
    self.lc_end_t = -math.inf  # when the last lane change ended (EX-10)
    self.heading_ok = self.heading_failed = False
    self.heading_run_m = 0.
    self.arrived = False
    self.active: _Track | None = None  # the one maneuver at committed or executing
    self.watch: _Track | None = None  # the last committed turn after it ended: speed cap and over-rotation watch
    self.passing: _Track | None = None  # a maneuver that ended without a pulse, capped by odometry to 10 m past its vertex
    self.s_std = self.s_std_prev = math.inf  # the published s's
    self.est_std = self.est_std_prev = math.inf  # the tracker's estimate's, s + residual (P-1)
    self.regular = False  # this step followed the last within MAX_DT, so the odometer covers the gap
    self.stopping = False
    self.done_now = False
    self.blinker_on: dict[str, float | None] = dict.fromkeys(lanes.SIDES)  # when each blinker last came on; None: off
    # (time, odometer, side) of the last done of a maneuver the executor acted on
    self.carry: tuple[float, float, str] | None = None
    self.placed = False  # the tracker's s is good enough to act on: s_std within the gate, with PLACED_HYST_M (EX-1)
    self.coarse = False  # good enough to cap on its near edge: s_std within COARSE_STD_M, with PLACED_HYST_M
    self.underway = False  # a maneuver has been seen ahead of the car: one first seen behind from now on was not reached
    self.gps_wait = _Hold(GPS_WAIT_S, False)
    self.gps_said = False
    self.hold = math.inf  # the approach hold last published (EX-3); inf: none
    self.progress: Progress | None = None  # this step's
    if not lane_changes:
      self.alerts.post(Alert(PROMPT, LANE_CHANGES_OFF))
    # The road edge lanes are counted from is the route's own curb side (its driving_side, which also set each maneuver's
    # curb flag and corner), not modeld's convention from the driver's seat that navd passes: one side for the lanes and
    # the pulse schedule alike. A route on the other side is said once and logged (EX-17).
    road = next((m.side if m.curb else lanes.other_side(m.side) for m in maneuvers
                 if m.kind in ('turn', 'keep') and m.side in lanes.SIDES), curb)
    self.curb_note = {'route': road, 'car': curb} if road != curb else None  # logged on the first step
    if road != curb:
      self.curb = road
      self.alerts.post(Alert(INFO, f"Route drives on the {road}: lanes read from the {road}"))

  def _set_profile(self, profile: Profile) -> None:
    self.profile = profile
    self.limits = corner_limits(profile.turn, self.max_lateral_accel)
    self.anchor_thresholds = lanes.AnchorThresholds(**profile.anchor)

  def _track(self, i: int, m: Maneuver) -> _Track:
    rl = lanes.RouteLanes(tuple(lane.valid for lane in m.lanes), m.lane_count or 0, tuple(lane.indications for lane in m.lanes))
    return _Track(i, m, self._speed(m), rl)

  def _speed(self, m: Maneuver) -> TurnSpeed | None:
    # keeps get no corner cap: the tangent radius of a gentle diverge would brake a freeway car to walking pace at the gore
    return turn_speed(m.R, self.limits) if m.kind == 'turn' and m.R is not None else None

  # navd's calls

  @property
  def committed(self) -> bool:
    return self.active is not None

  def model_changed(self, profile: Profile, now: float) -> None:
    """modelV2.big flipped mid-drive (tuning.ProfileTracker.update() returned True): the new model never saw the pulse."""
    self._set_profile(profile)
    for t in self.tracks:
      if t.latch is None:
        t.speed = self._speed(t.m)
    self.alerts.post(Alert(PROMPT, MODEL_CHANGED))
    t = self.active
    self._log(now, 'modelChanged', t)
    if t is not None and t.phase == EXECUTING:
      if t.turn:
        self.alerts.post(Alert(TAKE_CONTROL, "TAKE CONTROL", "Model changed mid-turn"))
    elif t is not None:
      t.model_repulse = True

  def drain_events(self) -> list[dict]:
    """Pulse triggers, skips, misses, done and unsignalled turns since the last call, for navd to log."""
    events, self.events = self.events, []
    return events

  def step(self, progress: Progress, sm, now: float) -> Guidance:
    gap = None if self.t is None else now - self.t
    dt = 0. if gap is None else min(max(gap, 0.), MAX_DT)
    self.regular = gap is not None and 0. <= gap <= MAX_DT
    self.t = now
    if self.curb_note is not None:
      self._log(now, 'curbSide', None, **self.curb_note)
      self.curb_note = None
    self.odometer += max(sm['carState'].vEgo, 0.) * dt
    self._update_blinkers(sm['carState'], now)
    self._update_yaw(sm['deviceMotion'].orientationNED.z, dt)
    self._update_lane_change(sm['modelV2'].meta.laneChangeState)
    if self.lc_done:
      self.lc_end_t = now
    self.s_std_prev, self.s_std = self.s_std, progress.s_std
    # where the tracker puts the car is s + residual, known to s_std less the residual (P-1): a turn just after a turn is
    # placed and judged from there while the published s still slews the corner's correction in
    self.est_std_prev, self.est_std = self.est_std, progress.s_std - abs(progress.residual)
    self.stopping = stopping_verdict(sm, None)
    self.done_now = False
    self.progress = progress
    gate = self.profile.position.gate_std_m
    self.placed = self.est_std <= gate or (self.placed and self.est_std <= gate + PLACED_HYST_M)
    self.coarse = self.est_std <= COARSE_STD_M or (self.coarse and self.est_std <= COARSE_STD_M + PLACED_HYST_M)

    hold = self.long_control and self.resume.update(sm, now)
    if hold:
      self.alerts.sustain(Alert(PROMPT, RES_TEXT), now)
    reroute = self._committed(self.active, sm, now, dt) if self.active is not None else None
    reroute = self._route_step(progress, sm, now, dt) or reroute
    self._wait_for_gps(progress, sm['carState'].vEgo, now)
    self._watch_ended(now)
    self._passing_ended()
    return self._guidance(progress, sm, now, hold, reroute)

  # shared state

  def _update_blinkers(self, cs, now: float) -> None:
    for side, on in ((lanes.LEFT, cs.leftBlinker), (lanes.RIGHT, cs.rightBlinker)):
      if not on:
        self.blinker_on[side] = None
      elif self.blinker_on[side] is None:
        self.blinker_on[side] = now

  def _carried(self, side: str, now: float) -> bool:
    """The stalk of the last maneuver the executor acted on, not yet cancelled by the wheel coming back: `side` is that
    maneuver's side, its blinker has been on since the done, and the done is within CARRY_S, or under CARRY_M of driving
    and within CARRY_MAX_S."""
    on, carry = self.blinker_on[side], self.carry
    if on is None or carry is None or side != carry[2] or on > carry[0]:
      return False
    elapsed = now - carry[0]
    return elapsed < CARRY_S or (self.odometer - carry[1] < CARRY_M and elapsed < CARRY_MAX_S)

  @staticmethod
  def _blinker(side: str, cs) -> bool:
    """The `side` blinker is on, without hazards."""
    on = cs.rightBlinker if side == lanes.RIGHT else cs.leftBlinker
    return bool(on) and not (cs.leftBlinker and cs.rightBlinker)

  def _update_yaw(self, raw: float, dt: float) -> None:
    deg = math.degrees(raw)
    delta = 0. if self.yaw_raw is None else _wrap(deg - self.yaw_raw)
    self.yaw_raw = deg
    self.yaw += delta
    self.yaw_rate = delta / dt if dt > 0. else 0.

  def _update_lane_change(self, state) -> None:
    busy = state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    self.lc_done = self.lc_busy and not busy
    self.lc_busy = busy

  def _turned(self, t: _Track) -> float:
    """Degrees turned toward the maneuver side from the incoming leg (t.yaw_ref); 0 until the approach has a reference."""
    return t.sign * (self.yaw - t.yaw_ref) if t.yaw_ref is not None else 0.

  def _odometry_d(self, t: _Track) -> float:
    assert t.latch is not None
    return t.latch[0] - (self.odometer - t.latch[1])

  def _turn_in(self, t: _Track) -> float:
    return self.profile.turn.d_ti_m if t.turn else KEEP_EXECUTING_M

  def _log(self, now: float, event: str, t: _Track | None, **kw) -> None:
    where = {} if t is None else {'idx': t.i, 'step': t.m.step, 'kind': t.m.kind, 'side': t.m.side, 'd': round(t.d, 2)}
    self.events.append({'t': now, 'event': event, **where, **kw})

  # the route's current maneuver, before commit

  def _route_step(self, progress: Progress, sm, now: float, dt: float) -> Reroute | None:
    if not math.isfinite(progress.s_std):
      return None  # no fix yet: nothing on the route can be placed
    reroute = self._check_heading(progress, sm['carState'].vEgo, now, dt)
    t, unreached = self._current(progress, now)
    if t is not None and unreached is not None:
      return reroute or self._skip(t, unreached, now)
    if (reroute is not None or self.heading_failed or t is None or self.active is not None or t.phase in TERMINAL or
        progress.off_route is not None):
      return reroute  # one maneuver at committed or later; nothing new starts once navd is rerouting
    if t.m.kind == 'arrive':
      self._arrive(t, now)
    elif t.m.kind == 'manual' or t.phase == MANUAL:
      self._manual(t, progress, now)
    else:
      return self._approach(t, progress, sm, now, dt)
    return None

  def _current(self, progress: Progress, now: float) -> tuple[_Track | None, str | None]:
    """The route's current maneuver, and the skip cause when it was first seen inside its turn-in distance, too late to
    reach (startsBehind). One first seen behind the car once the route is underway is said and passed (_unreached, EX-6),
    as alreadyPassed: "too close at start" is for the route's start only (EX6-UNREACHED-MIDROUTE-TEXT);
    the route's start may lie past a maneuver, which is passed quietly; a maneuver handed to the driver with a manual one
    is theirs. One reached only after a manual maneuver ended late, its end held back by an unusable position, is
    skipped for the position."""
    while self.idx < len(self.tracks):
      t = self.tracks[self.idx]
      if t.m.kind == 'none' or t.passed or (t.phase == DONE and t.m.kind != 'arrive'):
        self.idx += 1
        continue
      if t.m.kind in ('turn', 'keep') and t.m.side not in lanes.SIDES:
        t.passed = True  # a ramp or fork label straight through: nothing to signal or pulse
        self._log(now, 'noSide', t)
        continue
      if t.latch is None:
        t.d = self._approach_d(t, progress, now) if t.seen else self._belief_d(t, progress)
        t.odo, t.raw = self.odometer, t.m.s - progress.s
      if not t.seen:
        t.seen = True
        late = POSITION_UNTRUSTED if self._after_manual(t) else STARTS_BEHIND
        if t.d < 0. and t.m.kind != 'arrive':
          if t.phase == MANUAL:
            self._manual_passed(t, now)  # the driver's, announced with the manual maneuver before it
            continue
          if self.underway:
            self._unreached(t, late if late == POSITION_UNTRUSTED else ALREADY_PASSED, now)
            continue
          t.passed = True  # the route starts past it
          self._log(now, 'behind', t)
          continue
        # too close to reach is for the route's start only: once underway, a turn a few metres after the last one (5-8 m,
        # EX-12) is approached as any other, and its first pulse goes out at once
        if t.m.kind in ('turn', 'keep') and t.d < self._turn_in(t) and t.phase != MANUAL and (
            late == POSITION_UNTRUSTED or not self.underway):
          return t, late
        self.underway = True
      return t, None
    return None, None

  def _unreached(self, t: _Track, cause: str, now: float) -> None:
    """A maneuver first seen behind the car once the route is underway (a manual maneuver's end held back by an unusable
    position, a tracker jump past it): never reached, so never prompted or pulsed. Said as any skip is, but with no
    reroute: the driver may have taken it, and the tracker tells. Off the route, navd reroutes as for any wrong turn
    (plan 3.6); a reroute here would abandon a route the car may be on, and with the phone gone end navigation."""
    t.phase, t.cause, t.passed = SKIPPED, cause, True
    self.alerts.post(Alert(SKIP, f"Turn skipped: {SKIP_TEXT[cause]}"), urgent=True)
    self._log(now, 'skipped', t, cause=cause, behind=True)

  def _after_manual(self, t: _Track) -> bool:
    """The maneuver before t on the route was handed to the driver (a manual maneuver or one announced with it)."""
    before = [b for b in self.tracks[:t.i] if self._acted_on(b)]
    return bool(before) and before[-1].phase == MANUAL

  @staticmethod
  def _acted_on(t: _Track) -> bool:
    """Not a step the executor passes without acting: a name change (kind none), or a turn label straight on (noSide)."""
    return t.m.kind != 'none' and not (t.m.kind in ('turn', 'keep') and t.m.side not in lanes.SIDES)

  def _approach_d(self, t: _Track, progress: Progress, now: float) -> float:
    """d before commit: the tracker's, or odometry from the last consistent reading over a tracker jump (ladder K4).

    At a curb-side corner the raw fix projects onto the outgoing leg before the vertex, and the tracker's d once went from
    6.72 to -7.2 m in one tick with the car 5.4 m short (K1). A jump is a change more than max(JUMP_MIN_M, JUMP_STD x s_std)
    beyond the odometry over one regular tick. Every jump is logged. Within JUMP_NEAR_M of a turn or keep the executor holds
    odometry from the reading before it, with that reading's s_std, until the tracker agrees again within JUMP_MIN_M; farther
    out a jump is a correction (a fix after dead reckoning) and is followed.

    The test runs on the published s, which position.py keeps continuous through a corner; d is where the tracker puts
    the car, s + residual (_belief_d), so a corner's correction still slewing into s places the next turn at once (P-1)."""
    raw, d = t.m.s - progress.s, self._belief_d(t, progress)
    if t.hold is not None:
      held = t.hold[0] - (self.odometer - t.hold[1])
      if t.unpulsed or abs(d - held) > JUMP_MIN_M:
        return held
      t.hold, t.jumped = None, False  # the tracker is back: its d, and the first pulse's usual rules
      self._log(now, 'positionAgrees', t, d_tracker=round(d, 2))
      return d
    if not self.regular or not math.isfinite(t.raw) or t.m.kind not in ('turn', 'keep'):
      return d
    moved = self.odometer - t.odo
    if abs(raw - (t.raw - moved)) <= max(JUMP_MIN_M, JUMP_STD * self.s_std_prev):
      return d
    expected = t.d - moved
    held = expected <= JUMP_NEAR_M
    self._log(now, POSITION_JUMP, t, d_tracker=round(d, 2), d_odometry=round(expected, 2), s_std=round(self.s_std_prev, 2),
              held=held, turned=round(self._turned(t), 1))
    if not held:
      return d
    t.hold, t.hold_std, t.jumped = (expected, self.odometer), self.est_std_prev, True
    return expected

  @staticmethod
  def _belief_d(t: _Track, progress: Progress) -> float:
    """d before commit from where the tracker puts the car: s plus the corner's correction still slewing into s (P-1)."""
    return t.m.s - progress.s - progress.residual

  def _check_heading(self, progress: Progress, v: float, now: float, dt: float) -> Reroute | None:
    """No edge before the start heading is verified, and over the first 50 m above 3 m/s, more than 60 deg off the route
    asks for a reroute (plan 3.6). Verification latches, because heading_err is None below 3 m/s (1 m/s with the fuser's
    gyro-held heading, EX-11) and without a fix."""
    if self.heading_ok or self.heading_failed:
      return None
    err = progress.heading_err
    if err is not None and abs(err) <= HEADING_MAX_DEG:
      self.heading_ok = True
      return None
    if v >= HEADING_SPEED:
      self.heading_run_m += v * dt
    if err is not None and self.heading_run_m >= HEADING_RUN_M:
      self.heading_failed = True
      self._log(now, 'startHeading', None, heading_err=round(err, 1))
      return Reroute(START_HEADING)
    return None

  def _approach(self, t: _Track, progress: Progress, sm, now: float, dt: float) -> Reroute | None:
    cs, model = sm['carState'], sm['modelV2']
    v, d = cs.vEgo, t.d
    self.stopping = stopping_verdict(sm, d)
    if t.yaw_ref is None or (d > YAW_REF_M and not t.unpulsed):
      t.yaw_ref = self.yaw
    if t.unpulsed or d <= 0.:
      return self._unpulsed(t, progress, sm, v, d, now, dt)
    if t.phase == PENDING and d > self._request_start(t, model, v) and not t.zone:
      return None
    if t.phase == PENDING:
      t.phase = PREPARE
    if t.turn and not t.rl.count and not t.ahead_said:
      t.ahead_said = True
      # the signal prompt names the side and the road: due now or within a chime gap (a turn first seen close after the
      # last), "turn ahead" would only hold it back CHIME_GAP_S on the prompt event (EX-14). A turn first seen inside its
      # turn-in (a few metres after the last, EX-12) gets no signal prompt, and "turn ahead" is its announcement.
      if d > self._prompt_distance(v) + v * CHIME_GAP_S or d <= self._turn_in(t):
        self.alerts.post(Alert(PROMPT, f"{t.m.side.capitalize()} turn ahead"))

    if (cause := self._lanes(t, model, v, d, now)) is not None:
      return self._skip(t, cause, now)
    self._slow_prompt(t, v, d)
    # the skip guards a pulse, and none goes out while openpilot does not steer: the driver takes the corner at their own
    # speed and the vertex decides (ladder K6). The test keeps counting, so it skips at once if lateral comes on too fast.
    if t.speed is not None and self._too_fast(t, sm, v, d) and sm['carControl'].latActive:
      return self._skip(t, TOO_FAST, now)
    self._prompt(t, cs, v, d, now)
    if t.zone:
      self._lateral_seen(t, sm['carControl'].latActive, now)
    if t.zone and self._override(t, cs, dt, now):
      return self._skip(t, DRIVER_OVERRIDE, now)
    gate = self.profile.position.gate_std_m
    s_std = t.hold_std if t.hold is not None else self.est_std  # a held d carries the s_std of the reading it holds
    if not t.gate_checked and d <= self._window_centre(t, v):
      t.gate_checked = True
      if s_std > gate:
        return self._skip(t, POSITION_UNTRUSTED, now)

    if s_std <= gate and self._edge_ok(t, sm, first=True, heading=False):  # d > 0 here
      trigger = self._first_due(t, model, v, d, s_std)
      if trigger == POSITION_UNTRUSTED:
        return self._skip(t, POSITION_UNTRUSTED, now)
      if trigger is not None and not t.lane_wrong:  # never from a lane proven wrong: the skip, or the right lane, comes first
        if self.heading_ok:
          if not self._commit_blocked(t, sm, v, d):
            self._commit(t, trigger, now)
        elif d <= self._turn_in(t):
          # the first pulse is due and only the unverified start heading withholds it (a start too slow to measure it,
          # EX-11): said where the turn would begin, never left to pass the vertex without a pulse
          return self._skip(t, HEADING_UNVERIFIED, now)
    return None

  def _lateral_seen(self, t: _Track, lat_active: bool, now: float) -> None:
    """Whether openpilot steered in turnZone before commit, for the cause of a turn taken without a pulse; logs once when
    it does not (ladder K6). Nothing here waits on it: the turn prompt goes out by distance whatever latActive is."""
    if lat_active:
      t.lat_seen = True
    elif not t.lat_off_said:
      t.lat_off_said = True
      self._log(now, 'latInactive', t)

  def _unpulsed(self, t: _Track, progress: Progress, sm, v: float, d: float, now: float, dt: float) -> Reroute | None:
    """The car passed the vertex without a pulse: openpilot lateral off, a tracker jump, an unverified heading. One tick of d
    is no verdict, because a correct turn is about half done at the vertex, so what the car does decides (ladder K4, K6).
    For turns, from the incoming leg's yaw: the done angle, or the exits of plan 5.2 within 20 deg of the exit leg, is the
    route's turn taken, which ends done with no chime, clear or reroute (nothing was pulsed). Under 15 deg turned where the
    speed cap releases (10 m past by odometry) is straight on, and another exit is a wrong one: the loud missed path, or,
    after a tracker jump, a skip with the position cause. Keeps are judged by route progress (_keep_passed)."""
    if not t.unpulsed:
      t.unpulsed = True
      if t.hold is None:
        t.hold, t.hold_std = (d, self.odometer), self.est_std
      self._log(now, 'unpulsed', t, turned=round(self._turned(t), 1), lat_active=bool(sm['carControl'].latActive),
                jumped=t.jumped, heading_ok=self.heading_ok)
    self._prompt(t, sm['carState'], v, d, now)
    moving = v > MOVING_MPS
    t.moving_s += dt if moving else 0.
    if not t.turn:
      return self._keep_passed(t, progress, d, now)
    pulse = self.profile.pulse
    turned, angle = self._turned(t), abs(t.m.theta)
    if turned >= max(pulse.done_min_deg, angle - pulse.done_margin_deg):
      return self._taken(t, now)
    if moving and turned >= pulse.no_edge_turned_deg:
      t.calm_s = t.calm_s + dt if abs(self.yaw_rate) < EXIT_CALM_DPS else 0.
    if turned < pulse.no_edge_turned_deg and d <= -self.profile.approach.release_past_vertex_m:
      return self._not_taken(t, NOT_TAKEN, now)
    if d <= -EXIT_PAST_VERTEX_M or t.calm_s >= EXIT_CALM_S or t.moving_s >= EXIT_MOVING_S:
      if abs(turned - angle) <= EXIT_HEADING_DEG:
        return self._taken(t, now)
      return self._not_taken(t, WRONG_EXIT, now)
    return None

  def _keep_passed(self, t: _Track, progress: Progress, d: float, now: float) -> Reroute | None:
    """A keep passed without a pulse: once the branches lie KEEP_APART_M apart at the keep's angle, a car within half of
    that of the route took it. Without a fix by KEEP_JUDGE_MAX_M past the gore it is the missed path, which reroutes from
    where the car is."""
    past = -d
    if past * math.sin(math.radians(abs(t.m.theta))) < KEEP_APART_M and past < KEEP_JUDGE_MAX_M:
      return None
    if progress.lateral is not None and abs(progress.lateral) <= KEEP_APART_M / 2:
      return self._taken(t, now)
    if progress.lateral is None and past < KEEP_JUDGE_MAX_M:
      return None
    return self._not_taken(t, NOT_TAKEN, now)

  def _taken(self, t: _Track, now: float) -> None:
    """The route's maneuver taken without a pulse: done, with no chime, no clear and no over-rotation watch. The speed cap
    holds to 10 m past the vertex as after a pulsed turn (_passing_ended)."""
    t.phase, t.need = DONE, None
    self.passing = t
    t.cause = POSITION_JUMP if t.jumped else NO_PULSE if t.lat_seen else DRIVER
    self.done_now = True
    self.carry = (now, self.odometer, t.m.side)
    self._log(now, 'done', t, turned=round(self._turned(t), 1), cause=t.cause, pulsed=False)

  def _not_taken(self, t: _Track, cause: str, now: float) -> Reroute:
    """The route's maneuver not taken without a pulse: after a tracker jump a skip with the position cause, as no pulse
    went out because of it; otherwise the missed path. A wrong exit short of 10 m past the vertex keeps the cap to there."""
    self.passing = t
    return self._skip(t, POSITION_JUMP, now) if t.jumped else self._miss(t, cause, now)

  def _too_fast(self, t: _Track, sm, v: float, d: float) -> bool:
    """The skip test (plan 5.8): the predicted speed at turn-in is over v_turn plus the tolerance for skip_frames frames.
    With openpilot longitudinal it runs the cruise law against vTarget; without, the driver brakes at decel_mps2. It
    pauses while stopping: the car then reaches the junction from a stop. It also pauses while the turn's d stands on
    no usable position (EX-1): a coarse estimate is capped on its near edge (_ahead_d) but is no basis for a skip, and
    the position gate decides; once placed, the count starts, and no first pulse goes out on a tick it counts
    (EX1-UNPLACED-COMMIT). The cruise law is integrated under exactly what NavSpeed is sent (EX-4): the lowest command of
    every cap, the last committed turn's included, under the approach hold (EX-3), so a turn just after another is not
    skipped for a pull the car never gets."""
    assert t.speed is not None
    if self.stopping or not self._placed(t):  # red always means stop: the car reaches the junction from a standstill
      t.fast_frames = 0
      return False
    t.fast_frames = t.fast_frames + 1 if self._arrives_fast(t, sm, v, d) else 0
    return t.fast_frames >= self.profile.approach.skip_frames

  def _arrives_fast(self, t: _Track, sm, v: float, d: float) -> bool:
    """This tick's skip-test verdict for t (plan 5.8): the predicted speed at turn-in is over v_turn plus the tolerance. One
    prediction per tick, shared by the skip count and the commit guard, so a tick that counts toward a skip never also
    commits the first pulse (EX1-UNPLACED-COMMIT). With openpilot longitudinal it integrates the law NavSpeed is sent
    (EX-4): every cap, under the approach hold, as _v_target publishes it; without, the driver brakes at decel_mps2. Each
    fresh verdict also keeps the run of calm ones the commit guard needs (_commit_blocked)."""
    if t.speed is None:
      return False
    if t.judged != self.t:
      approach, d_ti = self.profile.approach, self.profile.turn.d_ti_m
      if self.long_control:
        caps, k, _ = self._caps(self.progress, t)
        predicted = self._predict(sm, v, caps, k, self.hold)
      else:
        predicted = braked_speed(v, d, approach, d_ti)
      t.judged, t.fast = self.t, predicted > t.speed.v_turn + skip_tolerance(t.speed, approach)
      if t.fast:
        t.was_fast, t.calm_frames = True, 0
      else:
        t.calm_frames += 1
    return t.fast

  def _commit_blocked(self, t: _Track, sm, v: float, d: float) -> bool:
    """The commit guard, the whole of it (EX1-UNPLACED-COMMIT, R2-GUARD-FLICKER): True withholds the first pulse due this
    tick. Never into a turn the car cannot slow for, however it got here (a fix that became usable inside the window):
    not on a tick whose verdict is too fast, and, once any verdict has judged the turn too fast, not before skip_frames
    consecutive verdicts say it is not, the same debounce the skip has. So one low aEgo or aTarget reading during the
    skip count cannot commit a turn the count would skip, and the count skips it. Verdicts that settle into neither count
    can carry a turn past its vertex unpulsed: _unpulsed then judges it as any other (taken, or the loud missed path). A
    turn never judged fast commits on its first verdict: a turn a few metres after the last (EX-12) pulses at once. Keeps
    have no corner speed and are never withheld. One method, so a harness can lift the whole guard
    (replay_nav_model.BypassExecutor)."""
    if t.speed is None:
      return False
    if self._arrives_fast(t, sm, v, d):
      return True
    return t.was_fast and t.calm_frames < self.profile.approach.skip_frames

  def _slow_prompt(self, t: _Track, v: float, d: float) -> None:
    """Without openpilot longitudinal nothing slows the car: "Slow for turn" once per turn, 2 s before the driver must
    start braking at decel_mps2 to reach v_turn at turn-in (plan 5.8)."""
    if self.long_control or t.speed is None or t.slow_said or v <= t.speed.v_turn:
      return
    braking = (v ** 2 - t.speed.v_turn ** 2) / (2. * self.profile.approach.decel_mps2)
    if d - self.profile.turn.d_ti_m <= braking + PROMPT_REACT_S * v:
      t.slow_said = True
      self.alerts.post(Alert(PROMPT, SLOW_FOR_TURN))

  def _lanes(self, t: _Track, model, v: float, d: float, now: float) -> str | None:
    """Nav lane requests, the driver's lanes and laneNotReached (plan 5.4, 5.12). Returns a skip cause.

    A request (laneNeed) goes out only toward a lane lanes.lane_ok establishes (EX-2). A needed lane it cannot establish
    (a turn pocket, a lane the route only counts) is the driver's: "Take the left lane yourself", and no laneNeed, so
    TurnPilot neither asks for nor allows that change; outside turnZone the driver's stalk reaches the stock lane change,
    with its own checks, as with no route. A turn that then waits on a pocket only the driver can take is skipped at the
    first-pulse distance, not at the request deadline (EX-9). Past the deadline no first pulse goes out while the car is
    proven in a wrong lane. A lane change under way, or ended under LANE_SETTLE_S ago, puts the skip off, down to the
    first-pulse distance for a turn and keep_lead_min_m before the gore for a keep; below those it is too late (EX-10)."""
    if t.turn:
      side = lanes.lane_need(model, t.rl, self.curb)
      raw = None if side is None else (side, bool(lanes.lane_ok(model, side, t.rl, self.curb)),
                                       lanes.waits_for_pocket(model, t.rl, self.curb))
      held = t.need_hold.update(raw, now)
      if held is not None and not held[1]:
        t.pocket = t.pocket or held[2]
        self._yourself(t, held[0], now)
      # requests end by `end`, which is never later than turnZone: from there the turn-side blinker means "turn"
      end = max(lanes.lane_deadline(lanes.TURN, v, self._prompt_distance(v)), self._zone_distance(v))
      first = self._retry_window(t, v)  # where the first pulse goes out
      wrong = lanes.lane_skip(model, t.rl, d, first if t.pocket else end, self.curb)
      held_wrong = t.skip_hold.update(wrong, now)
      t.lane_wrong = wrong is not None or held_wrong is not None
      deadline = end
      if d <= end:
        t.need = None
        late = wrong is not None and held_wrong is not None and not self._changing(d, first, now)
        return LANE_NOT_REACHED if late else None
      need = held[0] if held is not None and held[1] else None
    else:
      raw = self._keep_ready(t, model)
      if t.ready_hold is None:
        t.ready_hold = _Hold(LANE_HOLD_S, raw[:2] + (False,))  # the driver is told only on a verdict that has held
      ready, ask, tell = t.ready_hold.update(raw, now)
      if tell:
        self._yourself(t, t.m.side, now)
      deadline = lanes.lane_deadline(lanes.KEEP, v)
      if not ready and d <= deadline:
        if not self._changing(d, self.profile.pulse.keep_lead_min_m, now):
          return LANE_NOT_REACHED
        return None  # a change under way past the deadline: no new request, the skip waits for it to end
      need = None if ready or not ask else t.m.side
    if need is not None and not self.lane_changes:  # AutoLaneChangeTimer is OFF: a maneuver that needs a lane change is skipped
      if t.turn or d <= lanes.lane_request_start(v):
        return LANE_NOT_REACHED
      need = None  # a keep from where turns start asking, as before the keep's earlier requests (EX-10); nothing asked before
    if need is None:
      t.next_need_at = math.inf
    elif need != t.need:
      self._new_need(t, need, now)
    elif self.lc_done:
      t.next_need_at = now + LANE_SETTLE_S  # another lane, if the verdict still asks once it has seen the finished change
    elif now >= t.next_need_at:
      self._new_need(t, need, now)
    t.need = need
    if (need is not None and not self.lc_busy and lanes.lane_ok(model, need, t.rl, self.curb) and
        self._need_chime(t, (d - deadline) / max(v, 1.), now)):
      self.alerts.post(Alert(PROMPT, f"Signal {need} to change lanes"))
    return None

  @staticmethod
  def _need_chime(t: _Track, left_s: float, now: float) -> bool:
    """Whether the request's "Signal X to change lanes" is due now, `left_s` s before its deadline (EX10-LANE-PROMPT-NAG):
    when the request starts, at its paced points (half and a quarter of the time it then had left, each over
    LANE_LAST_S + PROMPT_REPEAT_S before the deadline), and LANE_LAST_S before the deadline unless the request started
    inside that; PROMPT_REPEAT_S apart at least, LANE_CHIMES at most. Points passed together are said once."""
    if t.need_chimes >= LANE_CHIMES or now - t.need_t < PROMPT_REPEAT_S:
      return False
    if t.need_chimes == 0:
      t.need_points = [x for x in (left_s / 2., left_s / 4.) if x > LANE_LAST_S + PROMPT_REPEAT_S]
      if left_s > LANE_LAST_S:
        t.need_points.append(LANE_LAST_S)
    elif not t.need_points or left_s > t.need_points[0]:
      return False
    while t.need_points and left_s <= t.need_points[0]:
      t.need_points.pop(0)
    t.need_chimes += 1
    t.need_t = now
    return True

  def _changing(self, d: float, floor: float, now: float) -> bool:
    """A lane change is under way, or ended under LANE_SETTLE_S ago so the debounced verdicts have not seen it, and d is
    still over `floor`: a lane skip waits (EX-10). Below the floor it is too late for the maneuver, change or not."""
    return d > floor and (self.lc_busy or now - self.lc_end_t < LANE_SETTLE_S)

  def _yourself(self, t: _Track, side: str, now: float) -> None:
    """The driver must take the lane on `side` themselves: said once per maneuver and side (EX-2), so a lane verdict that
    wavers in the pocket does not chime again."""
    if t.yourself != side:
      t.yourself = side
      self.alerts.post(Alert(HANDBACK, LANE_YOURSELF.format(side), LANE_YOURSELF_2))
      self._log(now, 'laneYourself', t, lane=side, pocket=t.pocket)

  def _new_need(self, t: _Track, need: str, now: float) -> None:
    """A new nav lane request: the desire helper runs one lane change per laneNeedId."""
    self.lane_need_id += 1
    t.need_t, t.next_need_at, t.need_chimes = -math.inf, math.inf, 0
    self._log(now, 'laneNeed', t, need=need, id=self.lane_need_id)

  def _keep_ready(self, t: _Track, model) -> tuple[bool, bool, bool]:
    """(ready, ask, tell) for one frame: whether a keep pulse may go out, whether a lane request toward the keep's side may,
    and whether the driver is to take that lane themselves (plan 5.12). _lanes debounces all three together.

    Toward a lane lanes.lane_ok establishes, ready once route lane data marks every lane the car may be in valid, and the
    car is asked to change lanes until then. When the route lists a lane beyond the car on that side that it cannot
    establish (a lane it only counts, an exit or fork lane that may open only near the gore), nothing is asked and, unless
    the car may already be in a valid lane, the driver is told to take it (EX-2); the keep is then ready unless the list
    proves every lane the car may be in wrong, so a car left in such a lane is skipped at the deadline rather than pulsed
    from it. Otherwise (no lane data, the curb edge unseen, no lane on that side) lanes.py finds no qualifying lane between
    the car and the ramp: ready."""
    side, rl = t.m.side, t.rl
    valid = rl.valid_from(self.curb)
    candidates = lanes.lane_candidates(model, rl, self.curb)
    settled = candidates is not None and any(valid) and len(candidates) > 0 and all(valid[i] for i in candidates)
    ok = lanes.lane_ok(model, side, rl, self.curb)
    if ok:
      return settled, True, False
    bounds = lanes.lane_bounds(model, self.curb)
    if ok.reason in (lanes.UNLISTED, lanes.LANE_COUNT) and bounds is not None and rl.count >= bounds[1] + 2:
      return lanes.lane_skip(model, rl, 0., 0., self.curb) is None, False, not settled  # lane_skip: proven wrong
    return True, False, False

  def _request_start(self, t: _Track, model, v: float) -> float:
    if t.turn:
      return lanes.lane_request_start(v)
    return lanes.lane_request_start(v, lanes.KEEP, lanes.lanes_to_cross(model, t.m.side, t.rl, self.curb))

  def _prompt_distance(self, v: float) -> float:
    """The turn prompt leads turn-in by 100 ft of signal plus 2 s, judged one tick ahead so it is never late."""
    return self.profile.turn.d_ti_m + PROMPT_SIGNAL_M + PROMPT_REACT_S * v + v * DT_MDL

  def _zone_distance(self, v: float) -> float:
    return max(self._prompt_distance(v), ZONE_MIN_M, ZONE_S * v)

  def _prompt(self, t: _Track, cs, v: float, d: float, now: float) -> None:
    """turnZone and the chimed "Signal left" prompt (plan 5.3). The prompt falls due at the prompt distance (or at commit)
    short of turn-in, and is up from then until the maneuver ends (Guidance.signal). Until turn-in the maneuver is signalled
    while the driver's same-side blinker is on (_blinker: not hazards), and at turn-in that latches: unsignalled there, it is
    logged. The stalk of a same-side maneuver just done counts too (not _carried): held through both, it signals this one;
    cancelled by the wheel, it goes off like any other. The prompt chimes as it falls due unless the driver already
    signals, then while unsignalled PROMPT_REPEAT_S after the last chime, never at standstill, PROMPT_CHIMES at most, the
    last only within PROMPT_LAST_S of turn-in. A blinker that goes off before turn-in brings the chimes back once it has
    stayed off SIGNAL_OFF_S, except on a keep the driver signalled after its prompt for KEEP_SIGNAL_S: that stays signalled."""
    if not t.zone and d <= self._zone_distance(v):
      t.zone = True
      t.need = None
    if t.zone and t.phase == PREPARE:
      t.phase = ARMED
    turned_in = d <= self._turn_in(t) or t.phase == EXECUTING
    due = not t.prompted and not turned_in and (d <= self._prompt_distance(v) or t.latch is not None)
    t.prompted = t.prompted or due
    if due:
      t.due_t = now
    if not t.turned_in:
      on = self._blinker(t.m.side, cs)
      since = self.blinker_on[t.m.side]
      # a keep's blinker goes off as the car moves over: put on after the prompt and held KEEP_SIGNAL_S, it signals the keep
      # for good. A turn's stays on through the turn, so it has to be on at turn-in
      t.keep_signalled = t.keep_signalled or (t.m.kind == 'keep' and on and since is not None and since >= t.due_t and
                                              now - since >= KEEP_SIGNAL_S)
      signalled, t.signalled = t.signalled, t.prompted and (on or t.keep_signalled)
      if signalled and not t.signalled:
        t.off_t = now
    still = bool(cs.standstill) or v < MOVING_MPS
    if not turned_in and self._prompt_chime(t, due, still, v, d, now):
      self.alerts.post(Alert(PROMPT, self._signal_text(t)))
    if turned_in and not t.turned_in:
      t.turned_in = True
      if not t.signalled:
        self._log(now, 'unsignalled', t)

  def _prompt_chime(self, t: _Track, due: bool, still: bool, v: float, d: float, now: float) -> bool:
    """Whether the turn prompt chimes now: when it falls due, and while unsignalled PROMPT_REPEAT_S after the last chime,
    unless the car stands still (a red inside the prompt zone chimed every 3 s; braking for it, the car still moves and the
    prompt still chimes), PROMPT_CHIMES at most, the last held until turn-in is within PROMPT_LAST_S at the car's speed, as
    LANE_LAST_S holds a lane request's last chime."""
    if t.signalled or not t.prompted or t.chimes >= PROMPT_CHIMES:
      return False
    if not due:
      if still or now - t.prompt_t < PROMPT_REPEAT_S or now - t.off_t < SIGNAL_OFF_S:
        return False
      if t.chimes == PROMPT_CHIMES - 1 and (d - self._turn_in(t)) / max(v, 1.) > PROMPT_LAST_S:
        return False
    t.chimes += 1
    t.prompt_t = now
    return True

  @staticmethod
  def _signal_text(t: _Track) -> str:
    """The turn prompt's first line, as the car shows and speaks it and status next.signal carries it."""
    text = f"Signal {t.m.side}"
    return f"{text}: {t.m.road}" if t.m.road else text

  def _signal(self) -> Signal | None:
    """The turn prompt up now, for status next.signal: the route's current maneuver's, from the tick its prompt falls due
    until the maneuver ends. That may be the maneuver after the one the guidance shows: a turn just done stays shown to 10 m
    past its vertex (_held) while the next one's prompt already plays. None while the car does not play it: off the route
    or without a position (_route_step stops before the approach), unless the maneuver is committed (_committed prompts)."""
    t = self.tracks[self.idx] if self.idx < len(self.tracks) else None
    if t is None or not t.prompted or t.phase in TERMINAL:
      return None
    progress = self.progress
    if t is not self.active and progress is not None and (progress.off_route is not None or not math.isfinite(progress.s_std)):
      return None
    state = SIGNAL_ON if t.signalled else SIGNAL_LATE if t.turned_in else SIGNAL_WANTED
    return Signal(t.m.side, t.m.road or None, self._signal_text(t), state)

  def _override(self, t: _Track, cs, dt: float, now: float) -> bool:
    """The driver signals away from the maneuver in turnZone before commit (plan 5.3): the opposite blinker held
    OVERRIDE_S, one already on as the zone begins included. Hazards are no signal, and neither is the stalk of the maneuver
    before while it is carried (_carried: that maneuver's side only); still on past that, it is one."""
    away = lanes.other_side(t.m.side)
    t.override_s = t.override_s + dt if self._blinker(away, cs) and not self._carried(away, now) else 0.
    return t.override_s >= OVERRIDE_S

  def _far_lead(self, t: _Track, v: float) -> float:
    pulse = self.profile.pulse
    lead = float(np.clip(pulse.far_lead_s * v, pulse.far_lead_min_m, pulse.far_lead_max_m))
    if t.m.openings:
      return min(lead, min(o.m_before for o in t.m.openings) - OPENING_PAST_M)
    return min(lead, pulse.far_lead_no_openings_m)

  def _keep_lead(self, v: float) -> float:
    pulse = self.profile.pulse
    return max(pulse.keep_lead_min_m, pulse.keep_lead_s * v)

  def _window_centre(self, t: _Track, v: float) -> float:
    """The position gate is judged once, at the centre of the pulse window (plan 5.1)."""
    pulse = self.profile.pulse
    if not t.turn:
      return (self._keep_lead(v) + KEEP_EXECUTING_M) / 2
    if t.m.curb:
      return (pulse.curb_window_m + pulse.curb_deadline_m) / 2
    return (self._far_lead(t, v) + pulse.entry_pulse_m) / 2

  def _first_due(self, t: _Track, model, v: float, d: float, s_std: float) -> str | None:
    """The trigger of a first pulse when the schedule says now (plan 5.5), or POSITION_UNTRUSTED at the curb deadline."""
    pulse = self.profile.pulse
    if not t.turn:
      ready = t.ready_hold is not None and t.ready_hold.value[0]
      return KEEP_LEAD if ready and d <= self._keep_lead(v) else None
    if not t.m.curb:
      return LEAD if d <= self._far_lead(t, v) else None
    if d > pulse.curb_window_m:
      t.anchor_frames = 0
      return None
    seen = lanes.anchor(model, t.m.side, self.anchor_thresholds)
    agree = (seen is not None and seen <= pulse.curb_anchor_max_m and
             abs(d - seen) <= max(pulse.anchor_agree_m, pulse.anchor_agree_std_scale * s_std))
    t.anchor_frames = t.anchor_frames + 1 if agree else 0
    if t.anchor_frames >= ANCHOR_FRAMES:
      return ANCHOR
    if d <= pulse.curb_deadline_m:
      return GPS if s_std <= pulse.curb_deadline_max_std_m else POSITION_UNTRUSTED
    return None

  def _edge_ok(self, t: _Track, sm, first: bool, heading: bool = True) -> bool:
    """No edge while stopping (standstill included), without latActive or before the start heading is verified. For
    turns, none after 15 deg turned, and none but a first pulse while the plan already curves toward the side.
    heading=False leaves the start heading to the caller, which skips a turn it alone withholds (EX-11).

    The maneuver's first pulse before commit goes out whatever the car has turned on its own (as when the angle ran from
    the first edge): a driver or model already in the corner is only helped, and done and the clear bound it. After a
    tracker jump it does not: the odometry d stands on a reading taken before the swing, and a car 15 deg into the corner
    is past where that reading can place a pulse (ladder K4). Re-entry and model pulses after commit obey the rule too."""
    if self.stopping or not sm['carControl'].latActive or (heading and not self.heading_ok):
      return False
    if not t.turn:
      return True
    pulse = self.profile.pulse
    exempt = first and t.latch is None and not t.jumped
    if not exempt and self._turned(t) >= pulse.no_edge_turned_deg:
      return False
    return first or plan_curvature(sm['modelV2'], t.sign) <= pulse.no_edge_curvature_per_m

  def _edge(self, t: _Track, trigger: str, now: float, first: bool = False, check: bool = False) -> None:
    """One fresh rising edge: pulseSeq + 1. first is a new first pulse (ends a stop's clear); check opens a response
    window. The turned angle keeps its incoming-leg reference: a re-entry after a stop counts what was turned before it."""
    self.pulse_seq += 1
    t.last_edge = now
    if t.yaw_ref is None:
      t.yaw_ref = self.yaw
    if first:
      t.cleared = False
    if check and t.turn:
      t.check_until = now + self.profile.response.window_s
      t.responded = t.retry_due = False
    self._log(now, 'pulse', t, trigger=trigger, seq=self.pulse_seq, s_std=round(self.est_std, 2),
              residual=round(self.progress.residual, 2))

  def _commit(self, t: _Track, trigger: str, now: float) -> None:
    t.phase, t.latch, t.need, t.zone = COMMITTED, (t.d, self.odometer), None, True
    self.active = t
    self._edge(t, trigger, now, first=True, check=True)

  def _skip(self, t: _Track, cause: str, now: float) -> Reroute:
    """Before commit only: no desire, a chimed skip and a reroute request; the car keeps its lane at normal speed."""
    assert t.latch is None
    t.phase, t.cause, t.need = SKIPPED, cause, None
    self.alerts.post(Alert(SKIP, f"Turn skipped: {SKIP_TEXT[cause]}"), urgent=True)
    self._log(now, 'skipped', t, cause=cause)
    return Reroute(SKIPPED_TURN, t.i)

  def _miss(self, t: _Track, cause: str, now: float) -> Reroute:
    if t.latch is not None:
      if t.turn:
        self.clear_seq += 1  # an abort or a wrong exit: no pulse may stay in the model's memory
        self.watch, t.watch_until = t, self.odometer + EXIT_PAST_VERTEX_M
      self.active = None
    t.phase, t.cause, t.need = MISSED, cause, None
    self.alerts.post(Alert(SKIP, "Turn missed"), urgent=True)
    self._log(now, 'missed', t, cause=cause, turned=round(self._turned(t), 1))
    return Reroute(MISSED_TURN, t.i)

  def _done(self, t: _Track, now: float) -> None:
    t.phase = DONE
    self.active = None
    self.done_now = True
    self.carry = (now, self.odometer, t.m.side)
    if t.turn:
      self.clear_seq += 1
      self.watch, t.watch_until = t, self.odometer + EXIT_PAST_VERTEX_M
    self._log(now, 'done', t, turned=round(self._turned(t), 1))

  def _manual(self, t: _Track, progress: Progress, now: float) -> None:
    """U-turns, roundabouts and turns past 135 deg are announced at 200 m and never pulsed (plan 5.12, D11). The executor
    stays on one until the car is MANUAL_PASSED_M past it with a usable position, so maneuvers too close after it to be
    reached from there (vertex within MANUAL_PASSED_M plus turn-in of the one before) are the driver's too (EX-6): named in
    the same announcement, never pulsed, capped like any turn the driver takes, and passed the same way."""
    if t.phase == PENDING and t.d <= MANUAL_ANNOUNCE_M:
      t.phase = MANUAL
      folded = self._fold(t)
      then = ''.join(f", then {self._then_text(f.m)}" for f in folded)
      what = MANUAL_TEXT.get(t.m.action, "Sharp turn" if self._sharp(t.m) else "Turn")
      self.alerts.post(Alert(HANDBACK, f"{what} ahead{then}: you take it"))
      self._log(now, 'manual', t, folded=[f.i for f in folded])
    if t.phase == MANUAL and t.d <= -MANUAL_PASSED_M and (progress.trusted or self.placed):
      self._manual_passed(t, now)

  def _fold(self, t: _Track) -> list[_Track]:
    folded, last = [], t
    for nxt in self.tracks[t.i + 1:]:
      if not self._acted_on(nxt):
        continue  # a name change, or straight through: passed without a word
      if nxt.m.kind not in ('turn', 'keep', 'manual') or nxt.m.s - last.m.s > MANUAL_PASSED_M + self._turn_in(nxt):
        break
      nxt.phase = MANUAL
      folded.append(nxt)
      last = nxt
    return folded

  @staticmethod
  def _then_text(m: Maneuver) -> str:
    if m.kind == 'manual':
      return THEN_TEXT.get(m.action, "sharp turn" if Executor._sharp(m) else "turn")
    return f"keep {m.side}" if m.kind == 'keep' else f"{m.side} turn"

  @staticmethod
  def _sharp(m: Maneuver) -> bool:
    """A manual maneuver is a "sharp turn" only when its corner was measured past MANUAL_ANGLE. One the car could not
    measure (too little road on a side of the vertex for a bearing: theta is then 0) or the provider marks manual is a
    plain "turn" (EX-13)."""
    return m.bearing_in is not None and m.bearing_out is not None and abs(m.theta) > MANUAL_ANGLE

  def _manual_passed(self, t: _Track, now: float) -> None:
    """A maneuver handed to the driver is behind the car: "Navigation resumed" once the last of a run of them is."""
    t.passed = True
    self._log(now, 'manualPassed', t)
    nxt = next((n for n in self.tracks[t.i + 1:] if self._acted_on(n)), None)
    if nxt is None or nxt.phase != MANUAL:
      self.alerts.post(Alert(INFO, "Navigation resumed"))

  def _arrive(self, t: _Track, now: float) -> None:
    if t.d <= ARRIVE_M and not self.arrived:
      self.arrived = True
      t.phase = DONE
      self.alerts.post(Alert(PROMPT, ARRIVING), urgent=True)
      self._log(now, 'arrived', t)

  # the committed maneuver

  def _committed(self, t: _Track, sm, now: float, dt: float) -> Reroute | None:
    cs, model = sm['carState'], sm['modelV2']
    pulse = self.profile.pulse
    t.d = d = self._odometry_d(t)
    v = cs.vEgo
    self.stopping = stopping_verdict(sm, d)
    turned = self._turned(t)
    self._prompt(t, cs, v, d, now)
    if t.phase == COMMITTED and (turned >= pulse.no_edge_turned_deg if t.turn else d <= KEEP_EXECUTING_M):
      t.phase = EXECUTING
      t.check_until, t.retry_due, t.responded = None, False, True

    if self.stopping and not t.stopped:
      t.stopped = True
      if t.turn and t.phase == COMMITTED and turned < pulse.stop_clear_max_deg and not t.cleared:
        self.clear_seq += 1  # the queued pulse must not pull the car through a red (plan 5.7)
        t.cleared, t.check_until, t.retry_due, t.retried = True, None, False, False
        self._log(now, 'stopClear', t, turned=round(turned, 1))
    elif not self.stopping:
      t.stopped = False

    if t.turn and (reroute := self._response(t, model, d, now)) is not None:
      return reroute
    self._edges(t, sm, v, d, now)
    if t.phase == EXECUTING:
      return self._executing(t, sm, v, d, now, dt)
    # Under 15 deg turned here. A stop cleared the pulse and the car may wait in the junction at or past the vertex by
    # odometry (a far-side left giving way): it is still to turn, and gets its new first pulse when it moves. Straight on
    # to where the speed cap releases is not taken, as for a turn passed without a pulse (EX-5).
    if d <= -EXIT_PAST_VERTEX_M or (t.cleared and d <= -self.profile.approach.release_past_vertex_m):
      return self._miss(t, NOT_TAKEN, now)
    return None

  def _response(self, t: _Track, model, d: float, now: float) -> Reroute | None:
    """The plan must take the pulse within the window; one more edge, then missed (plan 5.5, redesigned by WP0)."""
    if t.responded:
      if t.phase == COMMITTED or t.wide is not None:  # a raised corner speed stands only while the plan bears it out
        min_turn = self.profile.response.plan_heading_min_deg
        remaining = max(abs(t.m.theta) - self._turned(t), min_turn)
        reading = plan_corner(model, t.sign, min_turn, remaining, self.profile.pulse.done_margin_deg)
        if reading is not None:
          t.r_plan, t.complete = min(t.r_plan, reading[0]), t.complete or reading[1]
          self._corner_speeds(t)
      return None
    if t.check_until is not None:
      if plan_response(model, t.sign, d, self.profile.response):
        t.responded, t.check_until = True, None
        self._log(now, 'responded', t)
      elif now > t.check_until:
        t.check_until = None
        if t.retried:
          return self._miss(t, NO_RESPONSE, now)
        t.retry_due = True
    if t.retry_due and d <= 0.:
      return self._miss(t, NO_RESPONSE, now)
    return None

  def _corner_speeds(self, t: _Track) -> None:
    """The corner speed re-taken from the plan once it has taken the pulse (plan 5.8), under EX-7's rules. Up to turn-in
    the plan only tightens the route's corner: a first reading is often wider than the corner (a clothoid entry partly in
    view, a junction not yet resolved), and the car must still be able to meet the route's corner, or a later, tighter
    reading, when it turns in. From turn-in, where that speed has been met, the plan's corner may raise it, once a reading
    has shown the whole corner: then a wide turn is not crawled at the route's corner speed. Readings go on into the turn
    while a raised speed stands, so a later, tighter one takes it back at once, and the raise climbs from the route
    corner's speed along speed_model.corner_command, never faster than the car could still shed it again."""
    route_r = t.m.R if t.m.R is not None else math.inf
    t.speed = turn_speed(min(route_r, t.r_plan), self.limits)
    t.wide = turn_speed(t.r_plan, self.limits) if t.complete and t.r_plan > route_r else None

  def _speed_at(self, t: _Track, d: float) -> TurnSpeed | None:
    """The corner speed a cap on t uses at d from the vertex: the plan's whole wide corner from turn-in on (EX-7)."""
    return t.wide if t.wide is not None and d <= self._turn_in(t) else t.speed

  def _edges(self, t: _Track, sm, v: float, d: float, now: float) -> None:
    pulse = self.profile.pulse
    if t.phase == EXECUTING:
      if t.resume_due and sm['carControl'].latActive and not self.stopping:
        t.resume_due = False  # exactly one, after a standstill long enough to empty the desire memory (plan 5.5)
        self._edge(t, RESUME, now)
      return
    if t.cleared or t.model_repulse:
      # a new first pulse, after a stop or for a model that never saw the old one, waits for the schedule window; the
      # distance is odometry from a committed fix, so the curb deadline needs no s_std. After a stop it may go out at or
      # past the vertex, up to where the speed cap releases: a car that waited in the junction still turns (EX-5)
      if d > (-self.profile.approach.release_past_vertex_m if t.cleared else 0.) and self._edge_ok(t, sm, first=True):
        trigger = self._first_due(t, sm['modelV2'], v, d, 0.)
        if trigger in FIRST_TRIGGERS:
          self._edge(t, trigger if t.cleared else MODEL, now, first=t.cleared, check=True)
          t.model_repulse = t.retried = False
      return
    if t.retry_due:
      if 0. < d <= self._retry_window(t, v) and self._edge_ok(t, sm, first=False):
        self._edge(t, RETRY, now, check=True)
        t.retried = True
      return
    if t.turn and not t.m.curb and not t.entry_done and d <= pulse.entry_pulse_m:
      t.entry_done = True
      if now - t.last_edge >= pulse.entry_quiet_s and self._edge_ok(t, sm, first=False):
        self._edge(t, ENTRY, now)

  def _retry_window(self, t: _Track, v: float) -> float:
    return self.profile.pulse.curb_window_m if t.m.curb else self._far_lead(t, v)

  def _executing(self, t: _Track, sm, v: float, d: float, now: float, dt: float) -> Reroute | None:
    """Done at the done angle; otherwise the first of 30 m past the vertex, 2 s of moving time without turning, or 15 s of
    moving time ends it, done within 20 deg of the exit leg and missed otherwise (plan 5.2). Keeps end 20 m past the gore."""
    pulse = self.profile.pulse
    moving = v > MOVING_MPS
    t.moving_s += dt if moving else 0.
    if not t.turn:
      if d <= -pulse.keep_stop_past_gore_m or t.moving_s >= EXIT_MOVING_S:
        if self._keep_mainline(t, d):
          return self._miss(t, WRONG_EXIT, now)
        self._done(t, now)
      return None

    turned, angle = self._turned(t), abs(t.m.theta)
    if sm['carState'].standstill:
      t.still_s += dt
    else:
      if t.still_s >= (self.q - pulse.refresh_margin_frames) * DT_MDL and turned < angle - pulse.resume_margin_deg:
        t.resume_due = True
      t.still_s = 0.
    self._undershoot(t, sm['controlsState'], turned, angle, now, dt)
    if turned > angle + OVER_ROTATION_DEG:
      self.alerts.sustain(Alert(TAKE_CONTROL, "TAKE CONTROL", "Turning too far"), now)

    if turned >= max(pulse.done_min_deg, angle - pulse.done_margin_deg):
      self._done(t, now)
      return None
    if moving:
      t.calm_s = t.calm_s + dt if abs(self.yaw_rate) < EXIT_CALM_DPS else 0.
    if d <= -EXIT_PAST_VERTEX_M or t.calm_s >= EXIT_CALM_S or t.moving_s >= EXIT_MOVING_S:
      if abs(turned - angle) <= EXIT_HEADING_DEG:
        self._done(t, now)
        return None
      return self._miss(t, WRONG_EXIT, now)
    return None

  def _keep_mainline(self, t: _Track, d: float) -> bool:
    """A pulsed keep's end: where the branches already lie KEEP_APART_M apart at the keep's angle, a car more than half of
    that off the route stayed on the other branch (EX-16, the rule _keep_passed applies to a keep passed without a pulse).
    Closer than that, or without a fix, the end is done as before, and off-route detection decides."""
    progress = self.progress
    apart = -d * math.sin(math.radians(abs(t.m.theta))) >= KEEP_APART_M
    return apart and progress is not None and progress.lateral is not None and abs(progress.lateral) > KEEP_APART_M / 2

  def _undershoot(self, t: _Track, controls, turned: float, angle: float, now: float, dt: float) -> None:
    """Turn too tight (plan 5.11): for 0.5 s the car curves 30 % less than desired, or at its present curvature it would
    leave the turn more than 1.5 m wide of the exit leg. A take-control warning only: the car keeps steering."""
    want, have = t.sign * controls.desiredCurvature, t.sign * controls.curvature
    under = False
    if want > UNDERSHOOT_MIN_CURV:
      under = want - have > UNDERSHOOT_SHARE * want
      if not under:  # have is at least 0.7 want here
        remaining = math.radians(max(angle - turned, 0.))
        under = (1. / have - 1. / want) * (1. - math.cos(remaining)) > EXIT_MISS_M
    t.under_s = t.under_s + dt if under else 0.
    if t.under_s >= UNDERSHOOT_S:
      self.alerts.sustain(Alert(TAKE_CONTROL, "TAKE CONTROL", "Turn too tight"), now)

  def _watch_ended(self, now: float) -> None:
    """After a committed turn ends, a memory clear that did not take shows as turning on past angle + 30 deg (plan 5.11).
    Once a later maneuver commits, its first edge out, the yaw is that one's: a second turn to the same side within the
    watch is the route, not this turn's over-rotation (EX-8), and the executing turn watches its own. The watch still
    carries this turn's cap and display until 10 m past its vertex."""
    t = self.watch
    if t is None:
      return
    t.d = self._odometry_d(t)
    if self.active is None and self._turned(t) > abs(t.m.theta) + OVER_ROTATION_DEG:
      self.alerts.sustain(Alert(TAKE_CONTROL, "TAKE CONTROL", "Turning too far"), now)
    if self.odometer >= t.watch_until:
      self.watch = None

  def _passing_ended(self) -> None:
    """A maneuver that ended without a pulse keeps its d by odometry from the hold _unpulsed set, until the cap releases."""
    t = self.passing
    if t is None:
      return
    assert t.hold is not None
    t.d = t.hold[0] - (self.odometer - t.hold[1])
    if t.d <= -self.profile.approach.release_past_vertex_m:
      self.passing = None

  def _wait_for_gps(self, progress: Progress, v: float, now: float) -> None:
    """EX-1: a route the executor cannot place is never a silent pending. No trusted fix and no placed route, with the
    route not placed at all or its next maneuver within the lane-request distance, for GPS_WAIT_S: "Waiting for GPS", once
    until the position is back. A fix that is merely coarse (trusted, s_std over the gate) is left to the position gate,
    whose skip says so, so a coarse area does not chime at every turn."""
    t = self.tracks[self.idx] if self.idx < len(self.tracks) else None
    unplaced = not math.isfinite(progress.s_std)
    near = t is not None and t.phase not in TERMINAL and (unplaced or t.d <= lanes.lane_request_start(v))
    waiting = self.gps_wait.update(self.active is None and not progress.trusted and not self.placed and near, now)
    if waiting and not self.gps_said:
      self.gps_said = True
      self.alerts.post(Alert(HANDBACK, WAITING_GPS, WAITING_GPS_2))
      self._log(now, 'waitingGps', None if unplaced else t, s_std=None if unplaced else round(progress.s_std, 2),
                gps=progress.gps_state)  # cloudlog's JSON has no Infinity
    elif not waiting:
      self.gps_said = False

  def _placed(self, t: _Track) -> bool:
    """A cap, and the skip test, stand on a turn's d before commit only where the executor could act on it (EX-1): its
    position gate passed at the window centre, a held d whose reading was within the gate, or else a placed route."""
    if t.gate_checked:
      return True
    if t.hold is not None:
      return t.hold_std <= self.profile.position.gate_std_m
    return self.placed

  def _ahead_d(self, t: _Track, progress: Progress) -> float | None:
    """The d an unlatched turn is capped on (EX1-SKIPS-WHERE-BASE-TURNED). Placed (_placed): its d. Coarse, its estimate
    within COARSE_STD_M (a cold first fix decaying, dead reckoning through a GPS gap, a coarse area): the near edge of
    the estimate, d less the std beyond the position gate, so the car is already slow when the fix becomes usable inside
    the pulse window, and the cap rises to d without a step as the std comes down to the gate. Unplaced, beyond
    COARSE_STD_M (no fix, a posed route's projection): None, no cap, so a route the tracker cannot place never crawls the
    car (EX-1); the commit guard and the skip test decide once it is placed."""
    d = t.d if t.hold is not None else self._belief_d(t, progress)
    if self._placed(t):
      return d
    std = t.hold_std if t.hold is not None else self.est_std
    if not (std <= COARSE_STD_M if t.hold is not None else self.coarse):
      return None
    return d - max(std - self.profile.position.gate_std_m, 0.)

  # output

  def _capped(self, progress: Progress) -> list[tuple[_Track, float]]:
    """Every turn NavSpeed caps on now, with its d (plan 5.8): the committed turn, the last committed turn until 10 m past
    its vertex, and the turns ahead up to the first skipped or missed one, where the car leaves the route. A turn whose d
    the executor holds by odometry (a tracker jump, a vertex passed without a pulse) is capped on that d, so a jump does not
    release the cap early (ladder K1), and it too releases 10 m past the vertex, also when it ended there unpulsed. Before
    commit a turn is capped on its d where the executor could act on it (_placed), on the near edge of a coarse estimate
    (_ahead_d), and not at all on an unplaced route (EX-1)."""
    release = -self.profile.approach.release_past_vertex_m
    out = [(t, self._odometry_d(t)) for t in (self.active, self.watch) if t is not None and t.speed is not None]
    t = self.passing
    if t is not None and t.speed is not None and t.hold is not None and self._placed(t):
      out.append((t, t.hold[0] - (self.odometer - t.hold[1])))
    if progress.off_route is None:
      for t in self.tracks[self.idx:]:
        if t.phase in (SKIPPED, MISSED):
          break
        if t.latch is None and t.speed is not None and not t.passed and t.phase != DONE:
          d = self._ahead_d(t, progress)
          if d is not None:
            out.append((t, d))
    # a turn still executing keeps its cap until it ends, wherever its vertex is: one begun late, from a wait in the
    # junction past the vertex (EX-5), is still in its corner 10 m past it
    executing = self.active if self.active is not None and self.active.phase == EXECUTING else None
    return [(t, d) for t, d in out if d > release or t is executing]

  def _caps(self, progress: Progress, target: _Track | None = None) -> tuple[list[Cap], int | None, _Track | None]:
    """The turns _capped lists as speed_model Caps, the index of `target` among them, or else of the turn the approach
    hold guards (the nearest whose turn-in is ahead, within HOLD_RANGE_M), and that turn's track."""
    d_ti = self.profile.turn.d_ti_m
    caps, k, guarded = [], None, None
    for t, d in self._capped(progress):
      after = t.wide if t.wide is not None else t.speed
      caps.append(Cap(d, t.speed.v_turn, after.v_turn))
      if target is not None:
        if t is target:
          k, guarded = len(caps) - 1, t
      elif d_ti < d <= d_ti + HOLD_RANGE_M and (k is None or d < caps[k].d):
        k, guarded = len(caps) - 1, t
    if target is not None and k is None:  # a turn not capped: its own command only, as before
      caps.append(Cap(target.d, target.speed.v_turn, target.speed.v_turn))
      k, guarded = len(caps) - 1, target
    return caps, k, guarded

  def _predict(self, sm, v: float, caps: list[Cap], k: int, hold: float) -> float:
    cs = sm['carState']
    return predict(v, cs.aEgo, sm['longitudinalPlan'].aTarget, caps, k, self._v_set(cs, v), hold, self.profile.approach,
                   self.profile.turn.d_ti_m)

  @staticmethod
  def _v_set(cs, v: float) -> float:
    v_set = cs.vCruise / 3.6
    return max(v_set, v) if 0. < v_set < 70. else v  # unset (0 or 255 km/h): cruise holds the current speed

  def _v_target(self, progress: Progress, sm) -> float:
    """NavSpeed's command (plan 5.8): the lowest v_cmd(d) of the turns _capped lists, under the approach hold (EX-3). A car
    below that curve, after a stop or a slow start near a turn, would be pulled up toward v_cmd(d) at up to ACCEL_MAX and
    reach turn-in faster than it can shed; the hold keeps the command at the highest speed from which the stock cruise law
    still reaches the guarded turn's turn-in at v_turn + skip_tol_rate_mps - HOLD_MARGIN_MPS at most. It is never above
    the plain command, so a car on or above the curve gets plan 5.8's law unchanged, and the skip test (_too_fast)
    integrates the same command. Before commit a hold that no command down to the floor makes meet aim is released, and
    the skip test decides; for the committed turn no skip test runs, so the hold stays at its floor (R1). Without
    openpilot longitudinal nothing follows the command and there is no hold."""
    approach, d_ti = self.profile.approach, self.profile.turn.d_ti_m
    caps, k, guarded = self._caps(progress)
    if not caps:
      self.hold = math.inf
      return NO_CAP
    plain = min(corner_command(c.d, c.v_turn, c.v_after, approach, d_ti) for c in caps)
    hold = math.inf
    if self.long_control and k is not None:
      cs = sm['carState']
      v = cs.vEgo
      aim = caps[k].v_turn + approach.skip_tol_rate_mps - HOLD_MARGIN_MPS
      hold = approach_hold(v, cs.aEgo, sm['longitudinalPlan'].aTarget, caps, k, aim, self._v_set(cs, v), approach, d_ti,
                           self.hold, committed=guarded is not None and guarded is self.active)
    if math.isinf(hold) != math.isinf(self.hold):  # a hold starts or ends: logged once each, not as it rises
      self._log(self.t, 'hold', None, hold=None if math.isinf(hold) else round(hold, 2), plain=round(plain, 2))
    self.hold = hold
    return min(plain, hold)

  def _held(self) -> _Track | None:
    """The last committed maneuver stays shown until 10 m past its vertex, as stock navInstruction holds a passed one."""
    t = self.watch
    return t if t is not None and t.d > -self.profile.approach.release_past_vertex_m else None

  def _guidance(self, progress: Progress, sm, now: float, hold: bool, reroute: Reroute | None) -> Guidance:
    counters = Counters(self.pulse_seq, self.clear_seq, self.lane_need_id)
    common = {'counters': counters, 'v_target': self._v_target(progress, sm), 'stopping': self.stopping, 'hold_prompt': hold,
              'alerts': self.alerts.raised(now), 'committed': self.active is not None, 'reroute': reroute,
              'done': self.done_now, 'arrived': self.arrived, 'signal': self._signal()}
    t = self.active or self._held() or (self.tracks[self.idx] if self.idx < len(self.tracks) else None)
    if t is None:
      return Guidance(**common)
    m = t.m
    shown = {'maneuver_idx': t.i, 'maneuver_kind': m.kind, 'maneuver_side': m.side, 'maneuver_angle': m.theta,
             'maneuver_distance': t.d, 'phase': t.phase}
    if m.kind in ('turn', 'keep'):
      speed = self._speed_at(t, t.d)
      shown |= {'turn_in_distance': self._turn_in(t), 'v_turn': speed.v_turn if speed is not None else 0.,
                'turn_zone': t.zone and t.phase not in TERMINAL}
    if t is self.active and not t.cleared:
      shown['desire'] = f"{'turn' if t.turn else 'keep'}{m.side.capitalize()}"
      # a keep is refreshed up to its gore, where it has chosen its branch; past it a refresh would only hold the keep in the
      # model's memory into the next maneuver (EX-15)
      shown['repulse_ok'] = ((t.phase == COMMITTED and self._edge_ok(t, sm, first=False)) if t.turn else
                             not self.stopping and t.d > 0.)
    if t.need is not None:
      shown |= {'lane_need': t.need, 'lane_ok': bool(lanes.lane_ok(sm['modelV2'], t.need, t.rl, self.curb)),
                'lane_why': 'lanes' if t.turn else 'keep', 'lane_stage': 'Changing' if self.lc_busy else 'Waiting'}
    return Guidance(**common, **shown)
