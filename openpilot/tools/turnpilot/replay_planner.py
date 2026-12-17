"""R5: the real longitudinal planner on R4's nav log, closed loop on a point-mass car (NAV_PLAN 7 WP13, 8 R5).

  python -m openpilot.tools.turnpilot.replay_planner --route $DEMO/10 \\
    --nav-log $TP_DATA/research/r4/r4_osm_10-13_nav.rlog.zst --closed-loop --out $TP_DATA/research/r5

The planner is stock LongitudinalPlanner with sunnypilot's and TurnPilot's hunks (U13, U14), built for the 2016 Prius with
openpilot longitudinal (SmartDSU), as plannerd builds it. Each 20 Hz frame it gets the nav log's modelV2 (R4's nav arm:
the replayed small model with TurnPilot's desires) and navd's intent through NavSpeed's own reader, the logged radarState,
and a carState from the simulated car: a point mass whose acceleration follows the planner's aTarget through a first-order
lag (approach.lag_s, as test_nav_speed's approach test), engaged, with the logged set speed.

Closed loop, the log is indexed by distance, not time: each frame uses the last logged frame the logged car reached at or
before the simulated car's odometer, so the model's plan and navd's distances describe where the simulated car is. While
both cars stand, the log advances in time (a logged stop runs its course); a simulated car standing where the logged car
moved is a stall, reported, and the log then advances in time. Without --closed-loop the planner runs on the logged
speeds (open loop), for comparison.

With --no-e2e the model's own accel is neutralised (desiredAcceleration +2 m/s^2, shouldStop False), so only the cruise law,
where turnPilot binds, and the MPC can slow the car. The logged model's plan was made for the human's speed on those frames,
not the simulated car's, so its e2e candidate can brake the simulated car below the cap; the no-e2e run is turnPilot's own
bound (the planner takes a min, so the full planner is never faster).

It reports, against the plan's R5 pass criteria, per turn the intents describe (judged once the run reaches its turn-in):
- where the turnPilot source first binds, and whether before the turn;
- the speed at turn-in (the first frame within turnInDistance of the vertex) against v_turn plus the skip tolerance of
  the limit that binds there (approach.skip_tol_rate_mps where the steering-rate limit binds, skip_tol_lateral_mps where
  the lateral one does, from the route document's radius and navd's maxLateralAccel);
- turnPilot's own command against approach.a_cruise_min_mps2 (-1.5): the cruise law's accel (planner.a_cruise) on every
  frame where turnPilot sets the cruise target, whether or not it wins the planner's min(). This is the accel criterion.
  The planner's aTarget and the achieved acceleration on every frame, and the source and winning candidate of each frame
  below -1.5, are reported as information only: the stock lead MPC brakes harder than -1.5 when a lead calls for it, and
  the achieved accel lags that braking for a few frames after turnPilot's command wins again;
- every planner event (longitudinalPlanSP events) and its types: TurnPilot's must never change engagement.

The stage 2 accel criterion (the planner's aTarget, and closed loop also the achieved accel, at least -1.5 on every frame,
whatever source and candidate won) is kept beside the new one under old_verdicts; it does not set the exit status.
"""
import argparse
import json
import math
import sys
import time
from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

from openpilot.tools.turnpilot import offline

from opendbc.car.structs import car
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR
from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET
from openpilot.turnpilot.events import TP_EVENTS_SP
from openpilot.turnpilot.intent import NO_CAP, TP_INTENT
from openpilot.turnpilot.nav import tuning
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.route_doc import RouteDoc, parse
from openpilot.turnpilot.nav.speed_model import corner_limits, turn_speed

LPS = custom.LongitudinalPlanSP.LongitudinalPlanSource
MpcSource = log.LongitudinalPlan.LongitudinalPlanSource
NEUTRAL_E2E_ACCEL = 2.  # m/s^2: with --no-e2e the model's own accel never binds (test_nav_speed's approach test)
ENGAGEMENT_TYPES = {ET.ENABLE, ET.PRE_ENABLE, ET.OVERRIDE_LATERAL, ET.OVERRIDE_LONGITUDINAL, ET.NO_ENTRY, ET.USER_DISABLE,
                    ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE}
DEMO_DOC = Path(__file__).resolve().parents[2] / 'turnpilot/nav/tests/fixtures/osm/demo_osm.doc.json'
STOPPED_V = 0.05
STALL_FRAMES = 100  # a simulated car standing this long where the logged car moved advances the log in time
CREEP_FRAMES = 400  # and one moving this long without reaching the next log frame
ODO_FROM_M = 30.  # m before a vertex from which turn-in is found by the simulated car's odometer (replay_follow.TRUTH_ODO_M)
V_TURN_MATCH = 0.01  # m/s: a document maneuver whose v_turn is this close to the intent's is the one the intent describes


# The nav log

@dataclass
class Frame:
  ns: int
  odo: float  # m the logged car had driven by this frame
  model: object  # modelV2 event
  intent: object | None  # customReserved19 event
  car_state: object | None  # the logged carState
  radar: object | None  # the logged radarState


@dataclass
class NavLog:
  frames: list[Frame]
  max_lateral_accel: float | None  # the CarParams navd ran with in R4, when the log carries it


def read_nav_log(path: Path, start_ns: int = 0, end_ns: int = 2 ** 63) -> NavLog:
  from openpilot.tools.lib.logreader import LogReader
  frames: list[Frame] = []
  car_state = radar = None
  odo, last_t = 0., None
  max_lat = None
  for m in LogReader(str(path), sort_by_time=False):
    which = m.which()
    if which == 'carParams':
      max_lat = m.carParams.maxLateralAccel
    elif which == 'carState':
      t = m.logMonoTime * 1e-9
      if last_t is not None and car_state is not None:
        odo += max(car_state.carState.vEgo, 0.) * (t - last_t)
      car_state, last_t = m, t
    elif which == 'radarState':
      radar = m
    elif which == 'modelV2' and start_ns <= m.logMonoTime <= end_ns:
      frames.append(Frame(m.logMonoTime, odo, m, None, car_state, radar))
    elif which == TP_INTENT and frames and frames[-1].ns == m.logMonoTime:
      frames[-1].intent = m
  return NavLog(frames, max_lat)


def segment_span(route: str) -> tuple[int, int]:
  """logMonoTime of a segment's first and last rlog message; the whole log for a route without a segment."""
  if route.strip('/').count('/') < 2:
    return 0, 2 ** 63
  from openpilot.tools.lib.logreader import LogReader
  with offline.offline():
    times = [m.logMonoTime for m in LogReader(offline.cached_file(route, 'rlog.zst'))]
  return min(times), max(times)


# The planner and the car

def prius_params():
  """2016 Prius CarParams with openpilot longitudinal (SmartDSU), as test_nav_speed builds them."""
  cp = CarInterface.get_non_essential_params(CAR.TOYOTA_PRIUS)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.TOYOTA_PRIUS)
  cp.openpilotLongitudinalControl = True  # after get_params_sp, which recomputes it
  return cp, cp_sp


def v_cruise_of(frame: Frame, v: float) -> float:
  """The logged set speed in m/s, or the car's own speed when cruise was unset (0 or 255 km/h)."""
  cs = frame.car_state.carState if frame.car_state is not None else None
  v_set = cs.vCruise * CV.KPH_TO_MS if cs is not None else 0.
  return v_set if 0. < v_set < 70. else max(v, 1.)


def frame_inputs(frame: Frame, e2e: bool = True) -> tuple:
  """The frame's modelV2 and radarState as builders, made once per frame: a log reader counts every read against capnp's
  traversal limit, and a car held on one frame reads it every step. Without e2e the model's action is neutralised, so only
  the cruise law (where turnPilot binds) and the MPC can slow the car."""
  model = frame.model.modelV2.as_builder()
  if not e2e:
    model.action.desiredAcceleration, model.action.shouldStop = NEUTRAL_E2E_ACCEL, False
  radar = frame.radar.radarState.as_builder() if frame.radar is not None else log.RadarState()
  return model, radar


def planner_inputs(frame: Frame, model, radar, v: float, a: float) -> dict:
  """The dict LongitudinalPlanner.update reads: the simulated car, engaged, with the frame's model and radar (frame_inputs)."""
  v_set = v_cruise_of(frame, v) * CV.MS_TO_KPH
  return {
    'radarState': radar,
    'modelV2': model,
    'carState': car.CarState(vEgo=v, aEgo=a, standstill=v < STOPPED_V, vCruise=v_set, vCruiseCluster=v_set),
    'controlsState': log.ControlsState(longControlState=LongCtrlState.pid),
    'selfdriveState': log.SelfdriveState(enabled=True),
    'vehicleParameters': log.VehicleParameters(),
    'carControl': car.CarControl(enabled=True),
    'carStateSP': custom.CarStateSP(),
    'liveMapDataSP': custom.LiveMapDataSP(),
    'gpsLocation': log.GpsLocationData(),
    'gpsLocationExternal': log.GpsLocationData(),
  }


@dataclass
class Row:
  i: int  # log frame
  t: float  # s since the run's first frame
  x: float  # m the simulated car has driven
  v: float
  a: float  # achieved
  a_target: float  # planner output
  source: int  # longitudinalPlanSP source
  candidate: int  # the planner candidate that won the min(): mpc.source (cruise, lead0-2, e2e)
  v_target: float  # NavSpeed's cap (intent.NO_CAP for none)
  idx: int | None  # the intent's maneuver
  kind: str | None
  d: float | None  # m to that maneuver's vertex, at the simulated car
  v_turn: float | None
  d_ti: float | None
  events: tuple[int, ...]
  stalled: bool = False  # the log advanced in time while the car stood where the logged car had moved on
  a_cruise: float = math.nan  # the cruise law's accel (planner.a_cruise): turnPilot's own command where source is turnPilot


@dataclass
class Run:
  rows: list[Row] = field(default_factory=list)

  @property
  def stalls(self) -> int:
    return sum(r.stalled for r in self.rows)


def point_mass(v: float, a: float, a_target: float, lag: float) -> tuple[float, float, float]:
  """One frame of the car: acceleration follows the target through a first-order lag; a stopped car holds still (its
  acceleration is zero, not the braking it is asked for). Returns (v, a, distance driven)."""
  a += (a_target - a) * DT_MDL / lag
  v_next = max(v + a * DT_MDL, 0.)
  if v_next == 0.:
    a = max(a, 0.)
  return v_next, a, (v + v_next) / 2 * DT_MDL


def next_index(frames: Sequence[Frame], i: int, x: float, v: float, still: int) -> tuple[int, int, bool]:
  """The log frame for the simulated car at odometer x (closed loop), the stall count, and whether the log advanced in
  time past a stall. By distance: the last frame the logged car reached at or before x, never going back. While the logged
  car stands the log runs on in time (the simulated car may stand too, or still be rolling up). A car that reaches no new
  frame while the logged car moved on runs the log on in time, a frame a step, until it reaches one: after STALL_FRAMES
  stopped, or CREEP_FRAMES creeping (behind a lead frozen in one frame's radarState it may never reach the next)."""
  start = i
  while i + 1 < len(frames) and frames[i + 1].odo <= x and frames[i + 1].odo > frames[i].odo:
    i += 1
  if i > start or i + 1 >= len(frames):
    return i, 0, False
  if frames[i + 1].odo <= frames[i].odo:
    return i + 1, 0, False
  if still >= (STALL_FRAMES if v < STOPPED_V else CREEP_FRAMES):
    return i + 1, still, True
  return i, still + 1, False


def intent_at(frame: Frame, x_offset: float) -> tuple[int | None, str | None, float | None, float | None, float | None]:
  it = frame.intent.customReserved19 if frame.intent is not None else None
  if it is None or not math.isfinite(it.maneuverDistance):
    return None, None, None, None, None
  return it.maneuverIdx, str(it.maneuverKind), it.maneuverDistance - x_offset, it.vTurn, it.turnInDistance


def intent_for(frames: Sequence[Frame], i: int, x: float):
  """The intent the planner gets at the simulated car's odometer x: frame i's (the last the logged car reached at or before
  x), its maneuverDistance and vTarget interpolated toward frame i+1's when both describe the same maneuver with a cap.
  Frames are the logged car's v * DT_MDL apart (0.5 m at 10 m/s); a cap read up to a frame behind the car runs as much as
  0.25 m/s high at turn-in."""
  a = frames[i].intent
  if a is None or i + 1 >= len(frames) or frames[i + 1].intent is None or frames[i + 1].odo <= frames[i].odo:
    return a
  ia, ib = getattr(a, TP_INTENT), getattr(frames[i + 1].intent, TP_INTENT)
  same = ia.routeId == ib.routeId and ia.maneuverIdx == ib.maneuverIdx
  if not same or not all(math.isfinite(v) for v in (ia.maneuverDistance, ib.maneuverDistance)) or max(ia.vTarget, ib.vTarget) >= NO_CAP:
    return a
  w = min(max((x - frames[i].odo) / (frames[i + 1].odo - frames[i].odo), 0.), 1.)
  msg = a.as_builder()
  it = getattr(msg, TP_INTENT)
  it.maneuverDistance = ia.maneuverDistance + w * (ib.maneuverDistance - ia.maneuverDistance)
  it.vTarget = ia.vTarget + w * (ib.vTarget - ia.vTarget)
  return msg.as_reader()


def simulate(log_: NavLog, closed_loop: bool, profile: tuning.Profile, e2e: bool = True) -> Run:
  """The planner over the nav log's frames. Runs inside the caller's OpenpilotPrefix."""
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  frames = log_.frames
  first = frames[0].car_state.carState if frames[0].car_state is not None else None
  v = max(first.vEgo, 0.) if first is not None else 0.
  a = first.aEgo if first is not None else 0.
  planner = LongitudinalPlanner(*prius_params(), init_v=v)
  run = Run()
  x, i, still, stalled = frames[0].odo, 0, 0, False
  held: tuple = (-1, None, None)  # (frame, model, radar)
  lag = profile.approach.lag_s
  for step in range(10 ** 7):
    frame = frames[i]
    if not closed_loop:
      cs = frame.car_state.carState if frame.car_state is not None else None
      v, a, x = (max(cs.vEgo, 0.), cs.aEgo, frame.odo) if cs is not None else (v, a, frame.odo)
    if (intent := intent_for(frames, i, x)) is not None:
      planner.nav_speed.reader.sm.update_msgs(time.monotonic(), [intent])
    if held[0] != i:
      held = (i, *frame_inputs(frame, e2e))
    planner.update(planner_inputs(frame, held[1], held[2], v, a))
    idx, kind, d, v_turn, d_ti = intent_at(frame, x - frame.odo)
    run.rows.append(Row(i, step * DT_MDL, x, v, a, float(planner.output_a_target), int(planner.source), int(planner.mpc.source),
                        float(planner.nav_speed.cap), idx, kind, d, v_turn, d_ti, tuple(planner.events_sp.names), stalled,
                        a_cruise=float(planner.a_cruise)))
    if closed_loop:
      v, a, dx = point_mass(v, a, float(planner.output_a_target), lag)
      x += dx
      i_next, still, stalled = next_index(frames, i, x, v, still)
    else:
      i_next = i + 1
    if i == len(frames) - 1:
      break
    i = min(i_next, len(frames) - 1)
  return run


# Analysis

def doc_speeds(doc: dict, max_lateral_accel: float, profile: tuning.Profile) -> list[tuple[float, bool]]:
  """(v_turn, rate_bound) of each turn of the route document, with navd's corner limits."""
  parsed = parse(doc)
  assert isinstance(parsed, RouteDoc)
  limits = corner_limits(profile.turn, max_lateral_accel)
  return [(s.v_turn, s.rate_bound) for m in derive(parsed) if m.kind == 'turn' and m.R is not None
          for s in (turn_speed(m.R, limits),)]


def rate_bound_for(v_turn: float, speeds: Sequence[tuple[float, bool]]) -> bool | None:
  match = [rb for vt, rb in speeds if abs(vt - v_turn) <= V_TURN_MATCH]
  return match[0] if match and all(rb == match[0] for rb in match) else None


def odometer_d(rows: Sequence[Row]) -> list[float]:
  """Each row's distance to the vertex: navd's (from the intent) until ODO_FROM_M, then the simulated car's odometer
  from the last row outside it. navd's d can jump at a corner, where the car's position projects onto the next leg."""
  inside = next((k for k, r in enumerate(rows) if r.d is not None and r.d < ODO_FROM_M), None)
  if not inside:  # never inside, or first seen inside: navd's d throughout
    return [float(r.d) for r in rows if r.d is not None]
  anchor = rows[inside - 1]
  assert anchor.d is not None
  return [float(r.d) if k < inside else anchor.d - (r.x - anchor.x) for k, r in enumerate(rows) if r.d is not None]


def turns(run: Run, speeds: Sequence[tuple[float, bool]], profile: tuning.Profile) -> list[dict]:
  """Per turn the intents describe (by maneuver index, in the order reached): bind, turn-in speed, accel on approach.
  Turn-in is the first frame within turnInDistance by odometer_d; a turn the run reached within ODO_FROM_M is judged."""
  approach = profile.approach
  out = []
  for idx in dict.fromkeys(r.idx for r in run.rows if r.kind == 'turn' and r.idx is not None):
    rows = [r for r in run.rows if r.idx == idx and r.kind == 'turn' and r.d is not None]
    v_turn, d_ti = rows[0].v_turn, rows[0].d_ti
    d_odo = odometer_d(rows)
    bind = next((r for r in rows if r.source == LPS.turnPilot and r.d > d_ti), None)
    turn_in = next((r for r, d in zip(rows, d_odo, strict=True) if d <= d_ti), None)
    navd_turn_in = next((r for r in rows if r.d <= d_ti), None)
    rate_bound = rate_bound_for(v_turn, speeds)
    tol = None if rate_bound is None else (approach.skip_tol_rate_mps if rate_bound else approach.skip_tol_lateral_mps)
    approach_rows = [r for r in rows if turn_in is None or r.x <= turn_in.x]
    stalled = any(r.stalled for r in approach_rows)
    out.append({
      'idx': idx, 'v_turn': round(v_turn, 3), 'turn_in_distance': d_ti, 'rate_bound': rate_bound, 'tolerance': tol,
      'first_d': round(rows[0].d, 1), 'judged': min(d_odo) < ODO_FROM_M, 'stalled': stalled,
      'bind': None if bind is None else {'d': round(bind.d, 1), 'v': round(bind.v, 2), 't': round(bind.t, 2)},
      'turn_in': None if turn_in is None else {'d': round(turn_in.d, 2), 'v': round(turn_in.v, 3), 't': round(turn_in.t, 2),
                                               'source': _source(turn_in.source), 'candidate': _candidate(turn_in.candidate),
                                               'v_target': round(turn_in.v_target, 3)},
      'navd_turn_in': None if navd_turn_in is None else {'d': round(navd_turn_in.d, 2), 'v': round(navd_turn_in.v, 3),
                                                         'x_before_turn_in': round(turn_in.x - navd_turn_in.x, 2) if turn_in else None},
      'turn_in_ok': turn_in is not None and tol is not None and not stalled and turn_in.v <= v_turn + tol,
      'min_a_target': round(min(r.a_target for r in approach_rows), 3),
      'min_a': round(min(r.a for r in approach_rows), 3),
      'min_a_target_turnpilot': turnpilot_min(approach_rows),
      'sources': sorted({_source(r.source) for r in approach_rows}),
      'candidates': sorted({_candidate(r.candidate) for r in approach_rows}),
    })
  return out


def turnpilot_min(rows: Sequence[Row]) -> float | None:
  """turnPilot's own command: the lowest cruise-law accel on the frames where turnPilot set the cruise target (whatever
  candidate won the planner's min()); None if it never did."""
  return min((round(r.a_cruise, 3) for r in rows if r.source == LPS.turnPilot), default=None)


def _source(raw: int) -> str:
  return {v: k for k, v in LPS.schema.enumerants.items()}.get(raw, str(raw))


def _candidate(raw: int) -> str:
  return {v: k for k, v in MpcSource.schema.enumerants.items()}.get(raw, str(raw))


def events(run: Run) -> dict:
  """Every event the planner raised, its types, and whether a TurnPilot one could change engagement."""
  names = sorted({e for r in run.rows for e in r.events})
  name_of = {v: k for k, v in custom.OnroadEventSP.EventName.schema.enumerants.items()}
  out = {}
  for e in names:
    types = sorted(EVENTS_SP.get(e, {}).keys())
    out[name_of.get(e, str(e))] = {'types': types, 'turnpilot': e in TP_EVENTS_SP, 'engagement': bool(set(types) & ENGAGEMENT_TYPES)}
  return out


def verdicts(r: dict, accel_min: float) -> dict[str, dict]:
  t = [x for x in r['turns'] if x['judged']]  # a turn the run ends before reaching is not judged
  ev = r['events']
  own = r['min_a_target_turnpilot']
  return {
    'turnPilot_binds_before_turn': {'pass': bool(t) and all(x['bind'] is not None for x in t),
                                    'measured': [(x['idx'], x['bind']) for x in t]},
    'turn_in_speed': {'pass': bool(t) and all(x['turn_in_ok'] for x in t),
                      'measured': [(x['idx'], x['turn_in'], x['v_turn'], x['tolerance']) for x in t]},
    # turnPilot's own command only (K12): stock's lead MPC may brake harder, and the achieved accel lags that braking. A run
    # where turnPilot never set the target did not exercise the criterion, which is not a pass.
    'accel_at_least_min': {'pass': own is not None and own >= accel_min - 1e-6,
                           'measured': {'min_a_target_turnpilot': own, 'turnpilot_frames': r['turnpilot_frames'],
                                        'turnpilot_below_frames': r['turnpilot_below_frames'],
                                        # information: every frame's planner output and achieved accel, whatever won
                                        'min_a_target': r['min_a_target'], 'min_a_target_at': r['min_a_target_at'],
                                        'min_a': r['min_a'], 'below_frames': r['below_frames'],
                                        'below_by_candidate': r['below_by_candidate'], 'below': r['below']}},
    'no_tp_event_changes_engagement': {'pass': not any(v['turnpilot'] and v['engagement'] for v in ev.values()), 'measured': ev},
  }


def summarize(run: Run, log_: NavLog, doc: dict, closed_loop: bool, profile: tuning.Profile, max_lat: float, e2e: bool = True) -> dict:
  accel_min = profile.approach.a_cruise_min_mps2
  rows = run.rows
  under = [r for r in rows if (r.a_target if not closed_loop else min(r.a_target, r.a)) < accel_min - 1e-6]
  below = [{'t': round(r.t, 2), 'a_target': round(r.a_target, 3), 'a': round(r.a, 3), 'source': _source(r.source),
            'candidate': _candidate(r.candidate), 'v': round(r.v, 2)} for r in under]
  by_candidate = Counter(f"{_source(r.source)}/{_candidate(r.candidate)}" for r in under)  # longitudinalPlanSP source / MPC candidate
  lowest = min(rows, key=lambda r: r.a_target)
  result = {
    'closed_loop': closed_loop, 'e2e': e2e, 'frames': len(rows), 'log_frames': len(log_.frames), 'stalls': run.stalls,
    'max_lateral_accel': max_lat, 'x_m': round(rows[-1].x - rows[0].x, 1), 'v_end': round(rows[-1].v, 2),
    'turns': turns(run, doc_speeds(doc, max_lat, profile), profile),
    'min_a_target': round(lowest.a_target, 3), 'min_a': round(min(r.a for r in rows), 3),
    'min_a_target_at': {'t': round(lowest.t, 2), 'source': _source(lowest.source), 'candidate': _candidate(lowest.candidate)},
    'below': below[:20], 'below_frames': len(below), 'below_by_candidate': dict(by_candidate),
    'min_a_target_turnpilot': turnpilot_min(rows),
    'turnpilot_below_frames': sum(r.source == LPS.turnPilot and r.a_cruise < accel_min - 1e-6 for r in rows),
    'turnpilot_frames': sum(r.source == LPS.turnPilot for r in rows),
    'events': events(run),
  }
  result['verdicts'] = verdicts(result, accel_min)
  # the stage 2 definition, kept beside the new one: it does not set the PASS/FAIL lines or the exit status
  result['old_verdicts'] = {'accel_at_least_min_every_frame': {
    'pass': result['below_frames'] == 0,
    'measured': {'below_frames': result['below_frames'], 'min_a_target': result['min_a_target'], 'min_a': result['min_a'],
                 'below_by_candidate': result['below_by_candidate']}}}
  return result


def report(result: dict, out=None) -> None:
  out = out if out is not None else sys.stdout
  mode = ('closed loop' if result['closed_loop'] else 'open loop') + ('' if result['e2e'] else ', model accel neutralised')
  span = f"{result['frames']} frames over {result['log_frames']} log frames, {result['x_m']} m, stalls {result['stalls']}"
  print(f"R5 planner, {mode}: {span}, turnPilot bound {result['turnpilot_frames']} frames", file=out)
  for t in result['turns']:
    limit = f"v_turn {t['v_turn']} (+{t['tolerance']}, rate bound {t['rate_bound']})"
    accel = f"turnPilot's own min {t['min_a_target_turnpilot']}, min aTarget {t['min_a_target']}, min a {t['min_a']}, {t['sources']}"
    print(f"  turn {t['idx']}: {limit}, bind {t['bind']}, turn-in {t['turn_in']}, ok {t['turn_in_ok']}, {accel}", file=out)
  own = f"turnPilot's own command: min {result['min_a_target_turnpilot']}, frames below {result['turnpilot_below_frames']}"
  print(f"  {own} (judged)", file=out)
  under = f"frames below {result['below_frames']} by source/candidate {result['below_by_candidate']}"
  lowest = f"min aTarget {result['min_a_target']} at {result['min_a_target_at']}, min a {result['min_a']}"
  print(f"  all frames (information): {lowest}, {under}: {result['below'][:3]}", file=out)
  for t in result['turns']:
    navd = f"turn-in by navd's d {t['navd_turn_in']}"
    print(f"  turn {t['idx']} judged {t['judged']}, stalled {t['stalled']}, {navd}, candidates {t['candidates']}", file=out)
  print(f"  events {result['events']}", file=out)
  for name, v in result['verdicts'].items():
    print(f"  {'PASS' if v['pass'] else 'FAIL'} {name}", file=out)
  for name, v in result.get('old_verdicts', {}).items():
    print(f"  ({'PASS' if v['pass'] else 'FAIL'} {name}, stage 2 definition: {v['measured']})", file=out)


def main(argv: Sequence[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
  ap.add_argument('--route', help="a segment '<dongle>/<log>/<n>' limits the run to its span; a route runs the whole log")
  ap.add_argument('--nav-log', type=Path, required=True, help="replay_nav_model's nav log")
  ap.add_argument('--doc', type=Path, default=DEMO_DOC, help='the route document R4 ran (for each turn radius)')
  ap.add_argument('--closed-loop', action='store_true')
  ap.add_argument('--no-e2e', action='store_true', help="neutralise the logged model's own accel: turnPilot's cruise law alone")
  ap.add_argument('--out', type=Path)
  ap.add_argument('--name', default='r5')
  args = ap.parse_args(argv)
  offline.enable()
  start, end = segment_span(args.route) if args.route else (0, 2 ** 63)
  log_ = read_nav_log(args.nav_log, start, end)
  if not log_.frames:
    raise SystemExit(f'no modelV2 frames in {args.nav_log} within the span')
  profile = tuning.load(tuning.PROVISIONAL)
  max_lat = log_.max_lateral_accel if log_.max_lateral_accel is not None else prius_params()[0].maxLateralAccel
  with OpenpilotPrefix('tp_replay_planner'):
    run = simulate(log_, args.closed_loop, profile, e2e=not args.no_e2e)
  result = summarize(run, log_, json.loads(args.doc.read_text()), args.closed_loop, profile, max_lat, e2e=not args.no_e2e)
  result.update(nav_log=str(args.nav_log), route=args.route)
  report(result)
  if args.out is not None:
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / f'{args.name}.json'
    path.write_text(json.dumps(result, indent=1, default=float) + '\n')
    print(f"  wrote {path}")
  return 0 if all(v['pass'] for v in result['verdicts'].values()) else 1


if __name__ == '__main__':
  sys.exit(main())
