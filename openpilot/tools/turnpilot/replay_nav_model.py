"""R4, the MVP gate: live navd and TurnPilotDesireHelper in front of the stock small model on logged frames, A/B
(NAV_PLAN 7 WP13, 8 R4).

  python -m openpilot.tools.turnpilot.replay_nav_model --route $DEMO --segments 10-13 \\
    --doc openpilot/turnpilot/nav/tests/fixtures/osm/demo_osm.doc.json --ab --out $TP_DATA/research/r4

Each model frame runs modeld.main's order on desire_probe's in-process Runner (stock ModelState on Metal): navd ticks on
the logged messages up to the frame (with gps_fuser in process, as replay_follow), the helper's desire goes into the model,
its before_run() may clear the turn memory, the model runs, and the helper's update() reads the intent navd published.
navd reads the replayed model's modelV2 (the previous frame's, with the helper's lane change state), never the logged one.
The logged carControl is blocked: the harness publishes latActive = vEgo > 0.3, because the logged latActive drops in
t = 640-660 s. The helper reads intents through its own IntentReader, handed each one as it is published.

Arms, on the same frames:
- B (nav): the route document. The skip test (plan 5.8) records its verdict but never skips: on human-driven frames the
  car approaches at the driver's speed, not TurnPilot's capped one, so the live executor skips every turn the driver
  took fast (the La Jolla right at 7 m/s against v_turn 1.6 m/s). --live keeps the unmodified executor instead.
- A (baseline, --ab): the same harness with no route.
- A phone stand-in answers each reroute request 2 s after it opens with the same document under a new id, which navd
  parses posed at the car, so the route's later maneuvers stay live after a skip or a miss.
- No-clear forks: at each turn-memory clear in B the model state just before the clear is forked and run on without it,
  with B's desires, for Q + 20 frames.

Times are drive times (replay_follow). It reports, against the plan's R4 pass criteria:
- the logged carControl blocked, and latActive = vEgo > 0.3 published;
- each pulse's trigger, navd's d, the true d (replay_follow.Truth: raw fixes, then odometry for the last 30 m), the planned
  trigger distance (the curb deadline, the
  agreeing anchor reading, the far or keep lead), whether it landed within 2 m of it, and whether the position gate would
  have skipped the maneuver at its window centre;
- every anchor reading in the curb windows against the true d (agreement within 4 m);
- the largest one-tick jump in the tracker's d within 30 m of each vertex: the vertex's route s less Progress.s (d_jump),
  and less s + residual (d_jump_estimate, where the executor places a maneuver before commit since P-1), with the
  executor's own positionJump events. The stage 2 number, navd's maneuverDistance (d_jump_held_old), is kept beside it:
  since K4 the executor holds that d by odometry over a jump, so it no longer shows one;
- each turn or keep's outcome (outcome_of): pulsed; skipped (with the cause; behind when first seen behind the car);
  taken unpulsed (done with pulsed=False: cause driver, noPulse or positionJump); missed unpulsed; manual (handed to the
  driver); behind (the route started past it); or no end in the clip;
- each turn pulse's response within response.window_s: plan_response (WP7's profile keys) on B and on A at the same
  frames, and the margins B - A of its two numbers (lateral offset, heading toward the side);
- model edges at standstill or while the executor's stopping verdict holds;
- for each clear, desireState[turn] after it in B against the fork;
- model outputs on non-turn frames (no edge or clear in either arm within Q frames) against A, bit for bit;
- navd tick CPU and durations with the executor running.
It writes a nav log (zstd rlog: the drive's carParams, the logged carState, radarState, controlsState and
longitudinalPlan, B's modelV2 and navd's intents, on the log's clock) for replay_planner (R5).
"""
import argparse
import itertools
import json
import math
import sys
import time
from collections import Counter
from collections.abc import Sequence
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from unittest import mock

import numpy as np
import zstandard as zstd

from openpilot.tools.turnpilot import desire_probe as probe  # enables the offline guard on import
from openpilot.tools.turnpilot import offline
from openpilot.tools.turnpilot import replay_follow as follow
from openpilot.tools.turnpilot import track_to_doc

from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.turnpilot import desire as desire_module
from openpilot.turnpilot.desire import TurnPilotDesireHelper
from openpilot.turnpilot.intent import TP_INTENT
from openpilot.turnpilot.nav import lanes, tuning
from openpilot.turnpilot.nav import navd as navd_module
from openpilot.turnpilot.nav.link import ROUTE_KEY
from openpilot.turnpilot.nav.executor import ANCHOR, ARMED, COMMITTED, ENTRY, GPS, KEEP_LEAD, LEAD, PREPARE, Executor, plan_response
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.route_doc import RouteDoc, parse

Desire = log.Desire
NAVD_LOGGED = tuple(s for s in follow.LOGGED if s != 'modelV2')  # navd reads the replayed model, never the logged one
NAV_LOG_SERVICES = ('carState', 'radarState', 'controlsState', 'longitudinalPlan')
TRIGGER_TOL_M = 2.  # a pulse lands within this of its planned trigger
STANDSTILL_V = 0.05
FORK_EXTRA = 20  # frames past Q each no-clear fork runs
ANSWER_S = 2.  # s after a reroute request opens that the phone stand-in answers it
DECAY_PROB = 0.1  # desireState[turn] below this counts as decayed


# Inputs

@dataclass
class Clip:
  """Consecutive segments: their model frames (desire_probe), and the logged messages navd and the fuser read."""
  segs: list[probe.Segment]
  frames: list[tuple[int, int, int]]  # (segment, frame index in it, logMonoTime of its narrowRoadCameraState)
  messages: list
  car_params: bytes  # the drive's own carParams event: card would have written its CarParams
  blocked: int  # logged carControl messages navd never sees
  logged_lat_off: int  # frames above 0.3 m/s where the logged latActive was False


def load_clip(names: Sequence[str]) -> Clip:
  from openpilot.tools.lib.logreader import LogReader
  segs, frames, messages = [], [], []
  car_params, blocked, lat_off = None, 0, 0
  for si, name in enumerate(names):
    seg = probe.load_segment(name, replay=True)  # raises OfflineError when the video is not cached
    with offline.offline():
      msgs = list(LogReader(offline.cached_file(name, 'rlog.zst'), sort_by_time=True))
    cam = {m.narrowRoadCameraState.frameId: m.logMonoTime for m in msgs if m.which() == 'narrowRoadCameraState'}
    frames += [(si, fi, cam[f.frame_id]) for fi, f in enumerate(seg.frames)]
    messages += [m for m in msgs if m.which() in NAVD_LOGGED]
    blocked += sum(m.which() == 'carControl' for m in msgs)
    lat_off += sum(f.v_ego > follow.LAT_ACTIVE_V and not f.lat_active for f in seg.frames)
    if car_params is None:
      car_params = next(m.as_builder().to_bytes() for m in msgs if m.which() == 'carParams')
    segs.append(seg)
  assert car_params is not None
  return Clip(segs, frames, messages, car_params, blocked, lat_off)


# The skip-test bypass (harness only)

class BypassExecutor(Executor):
  """The live executor, except that the skip test records its verdict (the first time per maneuver) and never skips, and
  the commit guard (Executor._commit_blocked, stage 3c) never withholds a first pulse: arm B pulses a turn the human drove
  too fast on its schedule, as the stage 2-3b harness did, so its pulse and response can be compared with arm A's."""

  def __init__(self, *args, **kwargs) -> None:
    super().__init__(*args, **kwargs)
    self.would_skip: dict[int, dict] = {}

  def _too_fast(self, t, sm, v: float, d: float) -> bool:
    if super()._too_fast(t, sm, v, d) and t.i not in self.would_skip:
      self.would_skip[t.i] = {'d': round(d, 2), 'v': round(v, 2), 'v_turn': round(t.speed.v_turn, 2)}
    return False

  def _commit_blocked(self, t, sm, v: float, d: float) -> bool:
    return False


@dataclass
class BypassCar(navd_module.Car):
  would_skip: dict[int, dict] = field(default_factory=dict)  # every BypassExecutor's verdicts, by maneuver index

  def executor(self, route, profile, counters) -> Executor:
    with mock.patch.object(navd_module, 'Executor', BypassExecutor):
      ex = super().executor(route, profile, counters)
    ex.would_skip = self.would_skip
    return ex


# One arm

@dataclass(frozen=True)
class Focus:
  """The maneuver the executor works on at a tick: the committed one, else the route's current one."""
  idx: int
  side: int  # +1 right
  kind: str
  curb: bool
  phase: str
  d: float  # navd's m to the vertex
  centre: float  # m: the executor's window centre at this speed


@dataclass
class FrameRow:
  k: int
  t: float  # drive time
  v: float
  standstill: bool
  lat_logged: bool
  desire: int  # what the model was given
  edge: int  # the rising edge it took, 0 for none
  digest: str
  turn: tuple[float, float]  # desireState[turnLeft], desireState[turnRight]
  plan: tuple[float, float, bool] | None = None  # toward the focus side: offset at reach, heading, plan_response


@dataclass
class TickRow:
  k: int
  t: float
  s: float | None
  s_std: float | None
  link: str
  stopping: bool | None
  focus: Focus | None
  intent: tuple[int, int, int, bool] | None  # desire, pulseSeq, clearSeq, fault
  residual: float = 0.  # Progress.residual (P-1): the tracker puts the car at s + residual
  cap_lost: bool = False  # navd's NavSpeed-fault latch (it sends no edge while set); inert without longitudinalPlanSP


@dataclass
class Fork:
  start: int  # frame of the clear
  snap: object
  side: int  # +1 right: the side of the turn the clear ended
  rows: list[tuple[int, str, tuple[float, float]]] = field(default_factory=list)  # (k, digest, turn probs)


@dataclass
class Arm:
  name: str
  rows: list[FrameRow] = field(default_factory=list)
  ticks: list[TickRow] = field(default_factory=list)
  events: list[dict] = field(default_factory=list)
  forks: list[Fork] = field(default_factory=list)
  anchors: list[dict] = field(default_factory=list)
  raw: list[tuple] = field(default_factory=list)
  speeds: list[tuple[float, float]] = field(default_factory=list)  # (drive time, logged vEgo)
  would_skip: dict[int, dict] = field(default_factory=dict)
  timing: follow.Timing = field(default_factory=follow.Timing)
  q: int = 0
  profile: tuning.Profile | None = None


def plan_numbers(model, side: int, d: float, response) -> tuple[float, float]:
  """plan_response's two numbers: the plan's lateral offset toward `side` at the response reach, and its largest heading
  toward the side (deg) within the reach."""
  x, y = np.asarray(model.position.x, dtype=float), np.asarray(model.position.y, dtype=float)
  heading = np.asarray(model.orientation.z, dtype=float)
  if len(x) < 2 or not (len(x) == len(y) == len(heading)):
    return math.nan, math.nan
  s = np.concatenate(([0.], np.cumsum(np.hypot(np.diff(x), np.diff(y)))))
  reach = min(max(response.plan_arc_m, d + response.past_vertex_m), s[-1])
  return float(side * np.interp(reach, s, y)), float(np.degrees(np.max(side * heading[s <= reach])))


def focus_of(navd: navd_module.NavD, v: float) -> Focus | None:
  ex = navd.executor
  if not isinstance(ex, Executor):
    return None
  track = ex.active or (ex.tracks[ex.idx] if ex.idx < len(ex.tracks) else None)
  if track is None or track.m.kind not in ('turn', 'keep'):
    return None
  return Focus(track.i, int(track.sign), track.m.kind, bool(track.m.curb), track.phase, float(track.d),
               float(ex._window_centre(track, v)))


def planned_trigger(ex: Executor, event: dict, model, v: float) -> float | None:
  """The distance the schedule plans an edge at (plan 5.5): None for repeat edges (retry, model, resume)."""
  track, pulse = ex.tracks[event['idx']], ex.profile.pulse
  trigger = event.get('trigger')
  if trigger == GPS:
    return pulse.curb_deadline_m
  if trigger == ANCHOR:
    return lanes.anchor(model, track.m.side, ex.anchor_thresholds)
  if trigger == LEAD:
    return ex._far_lead(track, v)
  if trigger == KEEP_LEAD:
    return ex._keep_lead(v)
  if trigger == ENTRY:
    return pulse.entry_pulse_m
  return None


def run_arm(name: str, clip: Clip, doc: dict | None, t0_ns: int, live: bool = False, focus: Sequence[Focus | None] | None = None,
            nav_log: list[bytes] | None = None) -> Arm:
  """One pass over the clip's frames. With a document navd follows it; `focus` (B's, per frame) scores the plan of an arm
  without one. Runs inside its own OpenpilotPrefix."""
  arm = Arm(name)
  state = {'k': 0}
  real_clear = desire_module.clear_turn_memory

  def record(event_name: str, **kw) -> None:
    arm.events.append({'name': event_name, 'k': state['k'], **kw})

  def clear(runners) -> bool:
    ended = (e for e in reversed(arm.events) if e.get('what') in ('done', 'missed', 'stopClear') and e.get('kind') == 'turn')
    side = next((1 if e.get('side') == lanes.RIGHT else -1 for e in ended), 0)
    arm.forks.append(Fork(state['k'], runner.snapshot(), side))
    return real_clear(runners)

  first = probe.Frames(clip.segs[0])
  runner = probe.Runner(first.w, first.h)
  arm.q = runner.q
  with (OpenpilotPrefix(f'tp_r4_{name}'), mock.patch.object(navd_module.cloudlog, 'event', side_effect=record),
        mock.patch.object(desire_module, 'clear_turn_memory', clear)):
    params = Params()
    params.put('CarParams', messaging.log_from_bytes(clip.car_params).carParams.as_builder().to_bytes())
    car = navd_module.Car() if live else BypassCar()
    rig = follow.NavRig(params, car=car)
    helper = TurnPilotDesireHelper()
    arm.profile = helper.profile
    try:
      _frames(arm, clip, doc, t0_ns, rig, helper, runner, first, state, focus, nav_log)
    finally:
      arm.would_skip = car.would_skip if isinstance(car, BypassCar) else {}
      arm.timing = rig.timing
      rig.close()
  return arm


def _frames(arm: Arm, clip: Clip, doc: dict | None, t0_ns: int, rig: follow.NavRig, helper: TurnPilotDesireHelper,
            runner: probe.Runner, frames: probe.Frames, state: dict, focus: Sequence[Focus | None] | None,
            nav_log: list[bytes] | None) -> None:
  feed, fuser = follow.Feed(clip.messages), follow.Fuser()
  car_state = controls = None
  model_event = None
  seg_index = 0
  t0 = t0_ns * 1e-9
  answered: set[int] = set()
  if doc is not None:
    rig.send_route(doc, clip.frames[0][2] * 1e-9)
  for k, (si, fi, ns) in enumerate(clip.frames):
    state['k'] = k
    if si != seg_index:
      seg_index, frames = si, probe.Frames(clip.segs[si])
    f, t = clip.segs[si].frames[fi], ns * 1e-9
    msgs = []
    for m in feed.until(ns):
      which = m.which()
      if which == 'carState':
        car_state = m
        arm.speeds.append((m.logMonoTime * 1e-9 - t0, m.carState.vEgo))
      elif which == 'controlsState':
        controls = m
      elif which == follow.EXTERNAL and m.gpsLocationExternal.hasFix:
        g = m.gpsLocationExternal
        arm.raw.append((m.logMonoTime * 1e-9 - t0 - follow.LATENCY, g.latitude, g.longitude, g.horizontalAccuracy, g.speed))
      if (fused := fuser.feed(m)) is not None:
        msgs.append(fused)
      if which != 'extrinsicsCalibration':
        msgs.append(m)
      if nav_log is not None and which in NAV_LOG_SERVICES:
        nav_log.append(m.as_builder().to_bytes())
    cs = car_state.carState if car_state is not None else messaging.new_message('carState').as_reader().carState
    inputs = [*follow.newest(msgs).values(), *follow.onroad_inputs(t, cs)]
    if model_event is not None:
      inputs.append(model_event)
    published = rig.pm.sent.get(TP_INTENT, 0)
    n_events = len(arm.events)
    rig.tick(t, inputs)
    intent = rig.pm.latest[TP_INTENT] if rig.pm.sent.get(TP_INTENT, 0) > published else None
    here = focus_of(rig.navd, cs.vEgo) if focus is None else focus[k]
    _after_tick(arm, rig, k, t - t0, cs.vEgo, here, intent, arm.events[n_events:])
    if doc is not None:
      _answer(rig, doc, t, answered)

    desire = helper.desire
    cc = controls if controls is not None else messaging.new_message('controlsState').as_reader()
    helper.before_run({'carState': cs, 'controlsState': cc.controlsState}, (runner.model,))
    lat = f.v_ego > follow.LAT_ACTIVE_V
    bufs = frames.get(f)
    out = runner.step(replace(f, lat_active=lat), bufs, desire)
    _step_forks(arm, runner, replace(f, lat_active=lat), bufs, desire, k)
    probs = out.msg.meta.desireState
    if intent is not None:
      helper.reader.sm.update_msgs(time.monotonic(), [messaging.log_from_bytes(intent)])
    helper.update(cs, lat, probs[Desire.laneChangeLeft] + probs[Desire.laneChangeRight])

    event = messaging.new_message('modelV2')
    event.modelV2 = out.msg
    event.modelV2.meta.laneChangeState = helper.lane_change_state
    event.modelV2.meta.laneChangeDirection = helper.lane_change_direction
    event.logMonoTime = ns
    model_event = event.as_reader()
    plan = None
    if here is not None and arm.profile is not None:
      y, head = plan_numbers(out.msg, here.side, here.d, arm.profile.response)
      plan = (y, head, plan_response(out.msg, here.side, here.d, arm.profile.response))
    arm.rows.append(FrameRow(k, t - t0, f.v_ego, cs.standstill, f.lat_active, desire, out.edge, out.digest,
                             (float(probs[Desire.turnLeft]), float(probs[Desire.turnRight])), plan))
    if nav_log is not None:
      nav_log.append(event.to_bytes())
      if intent is not None:
        stamped = messaging.log_from_bytes(intent).as_builder()
        stamped.logMonoTime = ns
        nav_log.append(stamped.to_bytes())


def _after_tick(arm: Arm, rig: follow.NavRig, k: int, t: float, v: float, here: Focus | None, intent: bytes | None,
                new_events: list[dict]) -> None:
  navd = rig.navd
  ex = navd.executor if isinstance(navd.executor, Executor) else None
  p = navd.progress
  msg = messaging.log_from_bytes(intent).customReserved19 if intent is not None else None
  arm.ticks.append(TickRow(k, t, None if p is None else p.s, None if p is None else p.s_std, navd.link.state,
                           None if ex is None else ex.stopping, here,
                           None if msg is None else (int(msg.desire.raw), msg.pulseSeq, msg.clearSeq, msg.fault),
                           0. if p is None else float(getattr(p, 'residual', 0.)), bool(getattr(navd, 'cap_lost', False))))
  if ex is None:
    return
  model = navd.sm['modelV2']
  for event in new_events:
    if event.get('what') == 'pulse':
      event['planned_d'] = planned_trigger(ex, event, model, v)
      event['v'], event['stopping'] = round(v, 2), ex.stopping
  pulse = ex.profile.pulse
  if (here is not None and here.kind == 'turn' and here.curb and 0. < here.d <= pulse.curb_window_m and
      here.phase in (PREPARE, ARMED, COMMITTED)):
    side = lanes.RIGHT if here.side > 0 else lanes.LEFT
    arm.anchors.append({'k': k, 't': round(t, 3), 'idx': here.idx, 'd': round(here.d, 2),
                        'seen': lanes.anchor(model, side, ex.anchor_thresholds)})


def _answer(rig: follow.NavRig, doc: dict, t: float, answered: set[int]) -> None:
  """The phone stand-in: a reroute request open ANSWER_S is answered with the same document under a new id, which navd
  parses posed at the car (the route from where the car is on it; refused farFromCar once the car has left it)."""
  req = rig.navd.link.request
  if req is None or req.seq in answered or t - req.since < ANSWER_S:
    return
  answered.add(req.seq)
  answer = {**doc, 'id': f"{doc['id']}-r{req.seq}", 'answers': req.seq}
  if (parent := rig.navd.link.current_id) is not None:
    answer['parent'] = parent
  rig.params.put(ROUTE_KEY, answer, block=True)


def _step_forks(arm: Arm, runner: probe.Runner, f: probe.FrameInput, bufs: dict, desire: int, k: int) -> None:
  """Run each open no-clear fork on this frame, from its own state, and put the main arm's state back."""
  open_forks = [fork for fork in arm.forks if k - fork.start < arm.q + FORK_EXTRA]
  if not open_forks:
    return
  main = runner.snapshot()
  for fork in open_forks:
    runner.restore(fork.snap)
    out = runner.step(f, bufs, desire)
    probs = out.msg.meta.desireState
    fork.rows.append((k, out.digest, (float(probs[Desire.turnLeft]), float(probs[Desire.turnRight]))))
    fork.snap = runner.snapshot()
  runner.restore(main)


# Analysis (pure: rows, events and the reference)

def maneuver_events(arm: Arm) -> list[dict]:
  return [e for e in arm.events if e['name'] == 'turnpilot.maneuver']


def pulse_rows(arm: Arm, truths: dict[int, follow.Truth], t0: float) -> list[dict]:
  """Each executor edge with where it landed: navd's d, the true d (replay_follow.Truth), the planned trigger distance."""
  rows = []
  for e in maneuver_events(arm):
    if e.get('what') != 'pulse':
      continue
    t = e['t'] - t0
    dr = truths[e['idx']].d(t)
    planned = e.get('planned_d')
    landed = None if dr is None or planned is None else abs(dr - planned) <= TRIGGER_TOL_M
    rows.append({'k': e['k'], 't': round(t, 2), 'idx': e['idx'], 'step': e.get('step'), 'kind': e.get('kind'), 'side': e.get('side'),
                 'trigger': e.get('trigger'), 'seq': e.get('seq'), 'd_navd': e.get('d'), 'd_ref': None if dr is None else round(dr, 2),
                 'planned_d': None if planned is None else round(planned, 2), 'landed': landed, 's_std': e.get('s_std'),
                 'v': e.get('v'), 'stopping': e.get('stopping')})
  return rows


def edge_frame(rows: Sequence[FrameRow], k: int, horizon: int = 10) -> FrameRow | None:
  """The first frame at or after k where the model took a nonzero rising edge."""
  return next((r for r in rows[k:k + horizon] if r.edge), None)


def responses(b: Sequence[FrameRow], a: Sequence[FrameRow] | None, pulses: Sequence[dict], profile: tuning.Profile) -> list[dict]:
  """For each turn pulse: did B's plan take it within response.window_s, did A's at the same frames, and the margins."""
  window = int(round(profile.response.window_s / probe.DT_MDL))
  out = []
  for p in pulses:
    if p['kind'] != 'turn':
      continue
    edge = edge_frame(b, p['k'])
    if edge is None:
      out.append({**p, 'edge_k': None})
      continue
    span = range(edge.k, min(edge.k + window + 1, len(b)))
    b_plan = [b[k].plan for k in span if b[k].plan is not None]
    a_plan = [a[k].plan for k in span if a is not None and a[k].plan is not None]
    first = next((k - edge.k for k in span if b[k].plan is not None and b[k].plan[2]), None)
    row = {**p, 'edge_k': edge.k, 'edge_desire': probe.DESIRE_NAME.get(edge.edge, edge.edge), 'b_responded_after': first,
           'a_responded': any(x[2] for x in a_plan) if a is not None else None,
           'b_y_max': round(max(x[0] for x in b_plan), 2) if b_plan else None,
           'b_head_max': round(max(x[1] for x in b_plan), 1) if b_plan else None}
    if a is not None and b_plan and a_plan:
      dy = max(bp[0] - ap[0] for bp, ap in zip(b_plan, a_plan, strict=False))
      dh = max(bp[1] - ap[1] for bp, ap in zip(b_plan, a_plan, strict=False))
      row.update(a_y_max=round(max(x[0] for x in a_plan), 2), a_head_max=round(max(x[1] for x in a_plan), 1),
                 margin_y=round(dy, 2), margin_head=round(dh, 1),
                 beats=first is not None and (dy >= profile.response.plan_dy_min_m or dh >= profile.response.plan_heading_min_deg))
    out.append(row)
  return out


def nav_edges(b: Sequence[FrameRow], a: Sequence[FrameRow] | None) -> list[FrameRow]:
  """B's model edges that A did not take on the same frame (all of B's without A)."""
  return [r for r in b if r.edge and (a is None or a[r.k].edge != r.edge)]


def bad_edges(edges: Sequence[FrameRow], ticks: Sequence[TickRow]) -> list[dict]:
  """Nav edges the model took at standstill, or while the executor's stopping verdict held (at the edge's tick or the
  tick that requested it, two frames before)."""
  out = []
  for r in edges:
    stopping = any(ticks[j].stopping for j in range(max(r.k - 2, 0), r.k + 1))
    if r.standstill or r.v < STANDSTILL_V or stopping:
      out.append({'k': r.k, 't': round(r.t, 2), 'edge': probe.DESIRE_NAME.get(r.edge, r.edge), 'v': round(r.v, 2),
                  'standstill': r.standstill, 'stopping': stopping})
  return out


def decay(arm: Arm) -> list[dict]:
  """For each clear: frames until desireState[turn] on the maneuver's side falls below DECAY_PROB, and its mean over the
  fork, with the clear (B) and without (the fork)."""
  out = []
  for fork in arm.forks:
    side = fork.side
    col = 1 if side > 0 else 0
    with_clear = [arm.rows[k].turn[col] for k, _, _ in fork.rows if k < len(arm.rows)]
    without = [p[col] for _, _, p in fork.rows][:len(with_clear)]
    below = lambda xs: next((i for i, x in enumerate(xs) if x < DECAY_PROB), None)  # noqa: E731
    fb, fw = below(with_clear), below(without)
    out.append({'k': fork.start, 't': round(arm.rows[fork.start].t, 2), 'side': side, 'frames': len(with_clear),
                'at_clear': round(with_clear[0], 3) if with_clear else None,
                'frames_to_decay': {'clear': fb, 'no_clear': fw},
                'mean': {'clear': round(float(np.mean(with_clear)), 4) if with_clear else None,
                         'no_clear': round(float(np.mean(without)), 4) if without else None},
                'rejoined_k': next((k for k, digest, _ in fork.rows if k < len(arm.rows) and arm.rows[k].digest == digest), None),
                'faster': (fb is not None and (fw is None or fb < fw)) or
                          (bool(with_clear) and bool(without) and float(np.mean(with_clear)) < float(np.mean(without)))})
  return out


def non_turn_match(b: Sequence[FrameRow], a: Sequence[FrameRow], clears: Sequence[int], q: int) -> dict:
  """Frames with no differing edge between the arms and no clear in the last Q frames must give A's outputs bit for bit."""
  last = -math.inf
  clear_set = set(clears)
  checked, mismatched = 0, []
  for rb, ra in zip(b, a, strict=True):
    if rb.edge != ra.edge or rb.k in clear_set:
      last = rb.k
    if rb.k - last > q:
      checked += 1
      if rb.digest != ra.digest:
        mismatched.append(rb.k)
  return {'checked': checked, 'mismatched': len(mismatched), 'first_mismatches': mismatched[:10], 'frames': len(b)}


def anchor_rows(anchors: Sequence[dict], truths: dict[int, follow.Truth], profile: tuning.Profile) -> dict:
  """Per curb-side turn: frames in the curb window, frames with an anchor reading, readings within curb_anchor_max_m, and
  those agreeing with the true d within anchor_agree_m."""
  pulse = profile.pulse
  by_idx: dict[int, dict] = {}
  for a in anchors:
    row = by_idx.setdefault(a['idx'], {'frames': 0, 'seen': 0, 'in_range': 0, 'agree': 0, 'errors': []})
    row['frames'] += 1
    if a['seen'] is None:
      continue
    row['seen'] += 1
    dr = truths[a['idx']].d(a['t'])
    if a['seen'] <= pulse.curb_anchor_max_m:
      row['in_range'] += 1
      if dr is not None:
        row['errors'].append(round(a['seen'] - dr, 2))
        row['agree'] += abs(a['seen'] - dr) <= pulse.anchor_agree_m
  return by_idx


def gate_rows(ticks: Sequence[TickRow], gate_std: float) -> dict[int, dict]:
  """s_std where each maneuver's window centre was reached, and whether the 4 m gate would skip it there: on the published
  s_std (the stage 2 number) and on the estimate's, s_std less |residual|, which the executor gates on since P-1."""
  out: dict[int, dict] = {}
  for r in ticks:
    f = r.focus
    if f is None or f.idx in out or r.s_std is None or f.d > f.centre:
      continue
    est = r.s_std - abs(r.residual)
    out[f.idx] = {'t': round(r.t, 2), 'centre_m': round(f.centre, 1), 's_std': round(r.s_std, 2), 'gate_would_skip': r.s_std > gate_std,
                  'est_std': round(est, 2), 'gate_would_skip_estimate': est > gate_std}
  return out


def d_jumps(ticks: Sequence[TickRow], rows: Sequence[FrameRow], near_m: float) -> dict[int, dict]:
  """Per maneuver, the largest one-tick change in navd's d (the executor's, as published in maneuverDistance) beyond the
  distance driven, within near_m of the vertex. The stage 2 measure (d_jump_held_old): since K4 the executor holds d by
  odometry over a tracker jump, so this no longer shows the jump; s_jumps does."""
  out: dict[int, dict] = {}
  for prev, cur in itertools.pairwise(ticks):
    a, b = prev.focus, cur.focus
    if a is None or b is None or a.idx != b.idx or a.d > near_m:
      continue
    jump = (a.d - b.d) - rows[cur.k].v * (cur.t - prev.t)
    if abs(jump) > abs(out.get(a.idx, {}).get('jump', 0.)):
      out[a.idx] = {'t': round(cur.t, 2), 'd_before': round(a.d, 2), 'd_after': round(b.d, 2), 'jump': round(jump, 2)}
  return out


def s_jumps(ticks: Sequence[TickRow], rows: Sequence[FrameRow], maneuvers: Sequence, near_m: float,
            estimate: bool = False) -> dict[int, dict]:
  """Per maneuver, the largest one-tick change in the tracker's distance to the vertex beyond the distance driven, within
  near_m of the vertex (and past it while the executor still works on it, as d_jumps): the vertex's route s less
  Progress.s, which nothing holds, or (estimate) less s + residual, where the executor places it before commit (P-1)."""
  out: dict[int, dict] = {}
  for prev, cur in itertools.pairwise(ticks):
    a, b = prev.focus, cur.focus
    if a is None or b is None or a.idx != b.idx or prev.s is None or cur.s is None:
      continue
    s_v = maneuvers[a.idx].s
    d_a = s_v - prev.s - (prev.residual if estimate else 0.)
    d_b = s_v - cur.s - (cur.residual if estimate else 0.)
    if d_a > near_m:
      continue
    jump = (d_a - d_b) - rows[cur.k].v * (cur.t - prev.t)
    if abs(jump) > abs(out.get(a.idx, {}).get('jump', 0.)):
      out[a.idx] = {'t': round(cur.t, 2), 'd_before': round(d_a, 2), 'd_after': round(d_b, 2), 'jump': round(jump, 2)}
  return out


# executor event fields kept in each maneuver row (stage 2 kept the first six)
EVENT_KEYS = ('what', 't', 'd', 'trigger', 'cause', 'turned', 'pulsed', 'behind', 'held', 'd_tracker', 'd_odometry', 's_std',
              'residual', 'folded', 'lane', 'need', 'lat_active')
TAKEN_UNPULSED_OK = ('driver',)  # a turn the driver took with openpilot lateral off: no pulse could go out
ROUTE_EVENT_KEYS = ('what', 'hold', 'plain', 'cause', 'reason', 'lane', 'need', 'side', 'v')  # events bound to no maneuver


def route_events(arm: Arm, t0: float) -> list[dict]:
  """The executor events bound to no maneuver (the approach hold's start and end, waitingGps, ...), with the log time."""
  return [{'t': round(e['t'] - t0, 2), **{k: e[k] for k in ROUTE_EVENT_KEYS if k in e}}
          for e in maneuver_events(arm) if 'idx' not in e]


def outcome_of(m: dict) -> dict:
  """A turn or keep's outcome from its row (pure: re-applies to stored results). label is one of pulsed, skipped,
  takenUnpulsed, missedUnpulsed, manual, behind, noEnd; cause is the executor's. A pulsed maneuver is labelled by its pulse,
  whatever ended it; one folded into a manual maneuver's announcement (row folded_into) is manual."""
  ev = m['events']
  whats = [e['what'] for e in ev]
  end = next((e for e in reversed(ev) if e['what'] in ('done', 'skipped', 'missed')), None)
  if m.get('first_trigger') is not None or 'pulse' in whats:
    return {'label': 'pulsed', 'cause': None if end is None else end.get('cause'), 'end': None if end is None else end['what']}
  if 'manual' in whats or 'manualPassed' in whats or m.get('folded_into') is not None:
    return {'label': 'manual', 'cause': None, 'end': None if end is None else end['what']}
  skip = next((e for e in ev if e['what'] == 'skipped'), None)
  if skip is not None:
    return {'label': 'skipped', 'cause': skip.get('cause'), 'end': 'skipped', 'behind': bool(skip.get('behind', False)), 'd': skip.get('d')}
  if end is not None and end['what'] == 'done':
    return {'label': 'takenUnpulsed', 'cause': end.get('cause'), 'end': 'done'}
  if end is not None and end['what'] == 'missed':
    return {'label': 'missedUnpulsed', 'cause': end.get('cause'), 'end': 'missed'}
  if 'behind' in whats:
    return {'label': 'behind', 'cause': None, 'end': None}
  return {'label': 'noEnd', 'cause': None, 'end': None}


def maneuver_rows(arm: Arm, maneuvers: Sequence, pulses: Sequence[dict], gates: dict[int, dict]) -> list[dict]:
  events = maneuver_events(arm)
  jumps = d_jumps(arm.ticks, arm.rows, follow.TRUTH_ODO_M)
  tracker = s_jumps(arm.ticks, arm.rows, maneuvers, follow.TRUTH_ODO_M)
  estimate = s_jumps(arm.ticks, arm.rows, maneuvers, follow.TRUTH_ODO_M, estimate=True)
  seen = sorted({e['idx'] for e in events if 'idx' in e} | set(gates))
  # EX-6: a manual maneuver's announcement names the maneuvers folded into it; they are the driver's too, and may log
  # nothing of their own
  folded_into = {f: e['idx'] for e in events if e.get('what') == 'manual' and 'idx' in e for f in e.get('folded') or ()}
  rows = []
  for i in seen:
    m = maneuvers[i]
    own = [e for e in events if e.get('idx') == i]
    first = next((p for p in pulses if p['idx'] == i), None)
    row = {'idx': i, 'step': m.step, 'kind': m.kind, 'side': m.side, 'curb': m.curb, 's': round(m.s, 1),
           'events': [{k: v for k, v in e.items() if k in EVENT_KEYS} for e in own],
           'first_trigger': None if first is None else first['trigger'], 'first_landed': None if first is None else first['landed'],
           'gate': gates.get(i), 'would_skip_tooFast': arm.would_skip.get(i),
           'd_jump': tracker.get(i), 'd_jump_estimate': estimate.get(i), 'd_jump_held_old': jumps.get(i),
           'position_jumps': [{k: e.get(k) for k in ('t', 'd', 'd_tracker', 'd_odometry', 's_std', 'held', 'turned')}
                              for e in own if e.get('what') == 'positionJump']}
    row['folded_into'] = folded_into.get(i)
    row['outcome'] = outcome_of(row)
    rows.append(row)
  return rows


def pulses_on_trigger_old(r: dict) -> dict:
  """The stage 2 definition, kept beside the new one: a turn or keep whose window centre the car reached without a first
  pulse and without a skip is never_pulsed, whatever ended it."""
  judged = [p for p in r['pulses'] if p['landed'] is not None]
  missing = [m for m in r['maneuvers'] if m['kind'] in ('turn', 'keep') and m['gate'] is not None and m['first_trigger'] is None]
  skipped = [(m['idx'], m['kind'], e['cause'], e['d']) for m in missing for e in m['events'] if e['what'] == 'skipped'][:len(missing)]
  unpulsed = [(m['idx'], m['kind'], [e['what'] for e in m['events']]) for m in missing
              if not any(e['what'] == 'skipped' for e in m['events'])]
  return {'pass': bool(judged) and all(p['landed'] for p in judged) and not unpulsed,
          'measured': {'landed': [(p['idx'], p['trigger'], p['d_ref'], p['planned_d']) for p in judged],
                       'never_pulsed': unpulsed, 'skipped_in_window': skipped}}


def verdicts(r: dict) -> dict[str, dict]:
  judged = [p for p in r['pulses'] if p['landed'] is not None]
  # A turn or keep whose pulse window centre the car reached without a first pulse gets its own outcome (outcome_of).
  # Listed beside, not failing: a skip (the executor's own loud outcome, any cause), a maneuver handed to the driver
  # (manual), and a turn the driver took with lateral off (takenUnpulsed, cause driver). Failing, each under its label:
  # taken unpulsed with noPulse or positionJump (the harness publishes latActive, so a pulse could have gone out: on the
  # car the model would not have turned), missed unpulsed, and no end. So a keep's pulse alone cannot pass this criterion
  # while a turn went without one.
  missing = [m for m in r['maneuvers'] if m['kind'] in ('turn', 'keep') and m['gate'] is not None and m['first_trigger'] is None]
  outcomes = [(m, m.get('outcome') or outcome_of(m)) for m in missing]
  skipped = [(m['idx'], m['kind'], o['cause'], o.get('d')) for m, o in outcomes if o['label'] == 'skipped']
  handed = [(m['idx'], m['kind'], o['label'], o['cause']) for m, o in outcomes
            if o['label'] == 'manual' or (o['label'] == 'takenUnpulsed' and o['cause'] in TAKEN_UNPULSED_OK)]
  unpulsed_taken = [(m['idx'], m['kind'], o['cause']) for m, o in outcomes
                    if o['label'] == 'takenUnpulsed' and o['cause'] not in TAKEN_UNPULSED_OK]
  unpulsed = [(m['idx'], m['kind'], [e['what'] for e in m['events']]) for m, o in outcomes
              if o['label'] in ('missedUnpulsed', 'noEnd', 'behind', 'pulsed')]
  turn_first = [x for x in r['responses'] if x.get('trigger') in (ANCHOR, GPS, LEAD) and 'beats' in x]
  anchors = [a for a in r['anchors'].values() if a['in_range']]
  return {
    'blocks_logged_carControl': {'pass': r['blocked_carControl'] > 0, 'measured': {'blocked': r['blocked_carControl'],
                                                                                    'logged_latActive_off_frames': r['logged_lat_off']}},
    'pulses_on_trigger': {'pass': bool(judged) and all(p['landed'] for p in judged) and not unpulsed and not unpulsed_taken,
                          'measured': {'landed': [(p['idx'], p['trigger'], p['d_ref'], p['planned_d']) for p in judged],
                                       'never_pulsed': unpulsed, 'taken_unpulsed': unpulsed_taken, 'skipped_in_window': skipped,
                                       'handed_to_driver': handed,
                                       'outcomes': [(m['idx'], m['kind'], o['label'], o['cause']) for m, o in outcomes]}},
    'anchor_agrees': {'pass': bool(anchors) and all(a['agree'] == a['in_range'] for a in anchors), 'measured': r['anchors']},
    'responses_beat_baseline': {'pass': bool(turn_first) and all(x['beats'] for x in turn_first),
                                'measured': [(x['idx'], x['trigger'], x.get('margin_y'), x.get('margin_head'), x['b_responded_after'],
                                              x.get('a_responded')) for x in turn_first]},
    'no_pulses_at_standstill_or_stopping': {'pass': not r['bad_edges'], 'measured': {'nav_edges': r['nav_edges'], 'bad': r['bad_edges']}},
    'clear_decays_faster': {'pass': bool(r['decay']) and all(x['faster'] for x in r['decay']), 'measured': r['decay']},
    'non_turn_frames_match': {'pass': r['non_turn'] is not None and r['non_turn']['checked'] > 0 and r['non_turn']['mismatched'] == 0,
                              'measured': r['non_turn']},
    'no_faults': {'pass': r['faults'] == 0, 'measured': r['faults']},
    'cpu_under_5pct': {'pass': r['timing'].get('core_share_at_20hz', 1.) < 0.05, 'measured': r['timing']},
  }


def summarize(b: Arm, a: Arm | None, doc: dict, clip: Clip, t0: float) -> dict:
  parsed = parse(doc)
  assert isinstance(parsed, RouteDoc)
  maneuvers = derive(parsed)
  assert b.profile is not None
  ref, odo = follow.reference(parsed, sorted(b.raw)), follow.Odo.build(b.speeds)
  truths = {i: follow.Truth(ref, odo, m.s) for i, m in enumerate(maneuvers)}
  pulses = pulse_rows(b, truths, t0)
  edges = nav_edges(b.rows, a.rows if a is not None else None)
  gates = gate_rows(b.ticks, b.profile.position.gate_std_m)
  maneuvers_rows = maneuver_rows(b, maneuvers, pulses, gates)
  result = {
    'doc': parsed.id, 'provider': parsed.provider, 'frames': len(b.rows), 'q': b.q, 'profile': b.profile.model,
    'span_t': [round(b.rows[0].t, 2), round(b.rows[-1].t, 2)],
    'blocked_carControl': clip.blocked, 'logged_lat_off': clip.logged_lat_off,
    'maneuvers': maneuvers_rows,
    'pulses': pulses,
    'responses': responses(b.rows, a.rows if a is not None else None, pulses, b.profile),
    'anchors': anchor_rows(b.anchors, truths, b.profile),
    'nav_edges': [{'k': r.k, 't': round(r.t, 2), 'edge': probe.DESIRE_NAME.get(r.edge, r.edge), 'v': round(r.v, 2)} for r in edges],
    'bad_edges': bad_edges(edges, b.ticks),
    'decay': decay(b),
    'non_turn': non_turn_match(b.rows, a.rows, [f.start for f in b.forks], b.q) if a is not None else None,
    'requests': [{k: v for k, v in e.items() if k != 'name'} for e in b.events if e['name'] == 'turnpilot.nav_request'],
    'links': sorted({r.link for r in b.ticks}),
    'faults': sum(r.intent is not None and r.intent[3] for r in b.ticks),
    'timing': b.timing.summary(),
    # every executor event by name, maneuver-bound or not (hold, waitingGps, curbSide, ...), and navd's other logs
    'executor_events': dict(sorted(Counter(e.get('what') for e in maneuver_events(b)).items())),
    'navd_logs': dict(sorted(Counter(e['name'] for e in b.events if e['name'] != 'turnpilot.maneuver').items())),
    'cap_lost_ticks': sum(r.cap_lost for r in b.ticks),
    'route_events': route_events(b, t0),
    'outcomes': [{'idx': m['idx'], 'kind': m['kind'], 'side': m['side'], **m['outcome']} for m in maneuvers_rows
                 if m['kind'] in ('turn', 'keep')],
  }
  result['verdicts'] = verdicts(result)
  # stage 2 definitions, reported beside the new ones; they do not set the PASS/FAIL lines or the exit status
  result['old_verdicts'] = {'pulses_on_trigger': pulses_on_trigger_old(result)}
  return result


def report(result: dict, out=None) -> None:
  out = out if out is not None else sys.stdout
  head = f"{result['frames']} frames, t {result['span_t']}, Q {result['q']}, profile {result['profile']}, faults {result['faults']}"
  print(f"R4 doc {result['doc']} ({result['provider']}), {head}", file=out)
  for m in result['maneuvers']:
    first = f"first trigger {m['first_trigger']} landed {m['first_landed']}, would skip tooFast {m['would_skip_tooFast']}"
    print(f"  maneuver {m['idx']} {m['kind']} {m['side']} curb {m['curb']}: {first}, gate {m['gate']}", file=out)
    print(f"    outcome {m['outcome']}", file=out)
    jumps = f"tracker (Progress.s) {m['d_jump']}, estimate (s + residual) {m['d_jump_estimate']}, held d (old) {m['d_jump_held_old']}"
    print(f"    d jump: {jumps}; positionJump events {m['position_jumps']}", file=out)
    print(f"    events {m['events']}", file=out)
  for p in result['responses']:
    keep = ('idx', 'trigger', 'd_navd', 'd_ref', 'edge_k', 'b_responded_after', 'a_responded', 'b_y_max', 'a_y_max', 'margin_y',
            'b_head_max', 'a_head_max', 'margin_head', 'beats')
    print(f"  response {({k: p.get(k) for k in keep})}", file=out)
  print(f"  anchors {result['anchors']}", file=out)
  print(f"  nav edges {result['nav_edges']}", file=out)
  print(f"  decay {result['decay']}", file=out)
  print(f"  non-turn frames {result['non_turn']}", file=out)
  print(f"  requests {result['requests']}; link states {result['links']}", file=out)
  print(f"  executor events {result['executor_events']}; navd logs {result['navd_logs']}; cap lost ticks {result['cap_lost_ticks']}",
        file=out)
  if result['route_events']:
    print(f"  executor events bound to no maneuver {result['route_events']}", file=out)
  print(f"  timing {result['timing']}", file=out)
  for name, v in result['verdicts'].items():
    print(f"  {'PASS' if v['pass'] else 'FAIL'} {name}", file=out)
  for name, v in result['old_verdicts'].items():
    print(f"  ({'PASS' if v['pass'] else 'FAIL'} {name}, stage 2 definition: {v['measured']})", file=out)


def write_nav_log(path: Path, entries: list[bytes]) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_bytes(zstd.ZstdCompressor(level=3).compress(b''.join(entries)))


def track_doc(route: str, names: Sequence[str], span: str, t0_ns: int, qlog: bool = False) -> dict:
  """A provider 'sim' document along the logged track between two drive times: track_to_doc on the segments' 10 Hz rlog
  fixes, or (qlog) on the route's 1 Hz qlog fixes as track_to_doc reads them. The two can derive different maneuvers: a
  slow turn spread over many 10 Hz fixes may stay under track_to_doc.TURN_DEG at every vertex."""
  start, end = (float(x) for x in span.split(':'))
  if qlog:
    fixes = track_to_doc.fixes_from_logs('/'.join(route.strip('/').split('/')[:2]))  # drive time from the first qlog fix
  else:
    fixes = np.array([(m.logMonoTime * 1e-9 - t0_ns * 1e-9, g.latitude, g.longitude, g.speed, g.bearingDeg, g.horizontalAccuracy)
                      for m in follow.stream(names, (follow.EXTERNAL,)) if (g := m.gpsLocationExternal).hasFix])
  return track_to_doc.build(fixes, start, end, route_id=f"track{'q' if qlog else ''}-{start:.0f}-{end:.0f}")


def main(argv: Sequence[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
  ap.add_argument('--route', required=True, help="'<dongle>/<log>' with --segments, or one segment '<dongle>/<log>/<n>'")
  ap.add_argument('--segments', help='e.g. 10-13')
  ap.add_argument('--doc', type=Path, help='the route document')
  ap.add_argument('--track', help="instead of --doc, a 'sim' document along the logged track between drive times START:END")
  ap.add_argument('--track-qlog', action='store_true', help="build --track from the 1 Hz qlog fixes instead of the rlog's")
  ap.add_argument('--ab', action='store_true', help='also run the no-route baseline (A) on the same frames')
  ap.add_argument('--live', action='store_true', help='the unmodified executor: its skip test may skip')
  ap.add_argument('--out', type=Path, help='directory for the result JSON and the nav log')
  ap.add_argument('--name', default='r4')
  args = ap.parse_args(argv)
  if (args.doc is None) == (args.track is None):
    ap.error('give exactly one of --doc and --track')
  offline.enable()
  names = follow.segment_names(args.route, args.segments)
  t0_ns = follow.drive_t0(args.route)
  doc = json.loads(args.doc.read_text()) if args.doc is not None else track_doc(args.route, names, args.track, t0_ns, args.track_qlog)
  clip = load_clip(names)
  nav_log: list[bytes] | None = [clip.car_params] if args.out is not None else None  # carParams first: R5 reads maxLateralAccel
  b = run_arm('nav', clip, doc, t0_ns, live=args.live, nav_log=nav_log)
  a = run_arm('base', clip, None, t0_ns, focus=[t.focus for t in b.ticks]) if args.ab else None
  result = summarize(b, a, doc, clip, t0_ns * 1e-9)
  result.update(segments=names, live=args.live, ab=args.ab, doc_json=doc if args.track else None)
  report(result)
  if args.out is not None:
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / f'{args.name}.json').write_text(json.dumps(result, indent=1, default=_json) + '\n')
    assert nav_log is not None
    write_nav_log(args.out / f'{args.name}_nav.rlog.zst', nav_log)
    (args.out / f'{args.name}_doc.json').write_text(json.dumps(doc) + '\n')  # what R5 reads with --doc
    print(f"  wrote {args.out / (args.name + '.json')}, {args.name}_nav.rlog.zst and {args.name}_doc.json")
  return 0 if all(v['pass'] for v in result['verdicts'].values()) else 1


def _json(o):
  if isinstance(o, (np.floating, np.integer)):
    return o.item()
  if hasattr(o, '__dataclass_fields__'):
    return asdict(o)
  return str(o)


if __name__ == '__main__':
  sys.exit(main())
