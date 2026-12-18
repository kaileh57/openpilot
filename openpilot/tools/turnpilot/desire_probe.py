"""WP0 desire-response probe (NAV_PLAN sections 5.5, 5.6 and 7 WP0).

Runs stock modeld's ModelState in this process on this machine's GPU (Metal on the Mac) over cached segments of a
logged drive. Each frame gets the inputs modeld.main builds from the logged messages: the narrow and wide frames,
the calibration warps, the traffic convention and action_t. Single desire pulses are then compared against a no-pulse
baseline that starts from the same model state, which is snapshotted during the baseline run and restored for each
pulse. The model sees a pulse only as a rising edge (modeld.py ModelState.run), so a pulse here is the desire held
from one frame on, exactly as the TurnPilot desire helper holds it between edges.

Everything is read through the offline guard: a segment whose video is not cached raises OfflineError, and nothing
downloads. Segments given with --logged have no replay; their logged on-device modelV2 feeds only the curb-anchor
report, because it came from whatever model the logging software ran.

Every raw number goes to the --report JSON. The profile is written only with groups measured on the replayed model;
with none, the command exits 1 and writes no profile, because the file's existence alone marks the model calibrated.

  python -m openpilot.tools.turnpilot.desire_probe --route $DEMO/0 --route $DEMO/5 --logged $DEMO/10 \\
    --out openpilot/turnpilot/nav/profiles/small_model.json --report $TP_DATA/research/wp0_probe.json
"""
import argparse
import hashlib
import json
import os
import sys
import time
from collections.abc import Iterable, Sequence
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from openpilot.cereal import log, messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_model_msg
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.tools.lib.framereader import FrameReader
from openpilot.tools.lib.logreader import LogReader
from openpilot.tools.turnpilot import offline
from openpilot.turnpilot.nav import lanes, tuning

Desire = log.Desire
SIDE_OF = {Desire.turnLeft: -1, Desire.turnRight: 1, Desire.laneChangeLeft: -1, Desire.laneChangeRight: 1,
           Desire.keepLeft: -1, Desire.keepRight: 1}
SIDE_NAME = {-1: lanes.LEFT, 1: lanes.RIGHT}
DESIRE_NAME = {v: k for k, v in Desire.schema.enumerants.items()}
EDGE_INDEX = {lanes.LEFT: 0, lanes.RIGHT: 1}       # roadEdges
NEAR_LINE_INDEX = {lanes.LEFT: 1, lanes.RIGHT: 2}  # laneLines: the ego lane's line on that side

LAT_SMOOTH_SECONDS = 0.0   # modeld.py
LONG_SMOOTH_SECONDS = 0.3  # modeld.py
RESPONSE_S = 1.5           # the plan's response window (section 5.5)
RESPONSE_AT_S = (0.5, 1.0, 1.5, 3.0, 5.0)  # times after the pulse at which responses are also recorded
OFFSET_ARC_M = 30.         # the planned lateral offset is read this far along the plan
FAR_PLAN_S = 4.            # the far lateral offset is read at this plan time (a lane change at freeway speed)
CURV_PLAN_S = 3.           # plan curvature is read over this horizon (section 5.8)
V_PLAN_S = 2.              # plan velocity response is read at this plan time
THRESHOLDS = (0.1, 0.2, 0.3, 0.5)
TURN_START_DEG = (15., 45.)  # where the plan's heading, and the driven path's, passes these toward the side
TURN_START_AT_S = (0.5, 1.0)

TURN_STEER_DEG = 90.       # a junction turn: |steering angle| above this ...
TURN_MAX_V = 12.           # ... below this speed
TURN_IN_STEER_DEG = 30.    # turn-in: the steering angle leaves this band on the way to the peak
MIN_TURN_DEG = 30.         # heading change that makes it a junction turn, not a parked wheel or a lane shift
PROBE_DISTANCES_M = (40., 25., 15., 8.)
SPEED_BANDS = ((2., 3.), (4., 5.))
STANDSTILL_V = 0.05
STANDSTILL_FRAMES = 20     # a standstill pulse goes out this many frames into a stop
CRUISE_V = 15.
CRUISE_SPACING = 300       # frames between cruise probes
WARM_FRAMES = 60           # earliest probe frame; probes before frame Q (state_desire_q length) are marked not warm
JUNCTION_CLEAR_FRAMES = 400

ANCHOR_WINDOW_M = 30.      # the anchor is read over the last 30 m before turn-in
NO_JUNCTION_M = 60.        # a frame counts toward false openings with no junction this close ahead ...
AFTER_TURN_M = 20.         # ... and not inside a turn or this soon after one
URBAN_MAX_V = 20.
ANCHOR_GRID = {
  'open_dy_m': (0.5, 0.75, 1.0, 1.5, 2.0, 3.0),
  'edge_std_max': (0.5, 0.65, 0.8, 1.0, 1.2, 1.4),
  'line_prob_min': (0.3, 0.5, 0.7),
}


@dataclass(frozen=True)
class FrameInput:
  frame_id: int
  main: int                  # frame index in fcamera.hevc
  extra: int                 # frame index in ecamera.hevc
  t: float                   # s since the segment's first logged message
  v_ego: float
  odo: float                 # m driven since the segment's first message, from vEgo
  steer_deg: float           # carState.steeringAngleDeg, left positive
  yaw_rate: float            # carState.yawRate, rad/s, left positive
  lat_active: bool
  curvature: float           # controlsState.curvature
  tfm_main: np.ndarray
  tfm_extra: np.ndarray
  action_t: np.ndarray
  logged: object | None      # the on-device modelV2 for this frame


@dataclass
class Segment:
  name: str
  frames: list[FrameInput]
  device_version: str = ''   # initData version and commit of the software that logged it (and ran its logged model)
  fcamera: str | None = None
  ecamera: str | None = None


@dataclass(frozen=True)
class Junction:
  side: int                  # +1 right, -1 left
  turn_in: int               # frame index
  apex: int                  # frame index where half the heading change is done
  end: int                   # last frame of the turn
  angle_deg: float           # heading change through the turn, from yawRate
  v_turn_in: float
  v_min: float


@dataclass(frozen=True)
class Output:
  digest: str                # sha1 of every parsed model output array
  edge: int                  # the desire the model received as a rising edge on this frame, 0 for none
  msg: object                # modelV2 reader


@dataclass
class Snapshot:
  queues: dict[str, np.ndarray]
  prev_desire: np.ndarray
  publish: PublishState
  prev_action: tuple[float, float, bool]


def _first(msgs, which: str):
  return next((m for m in msgs if m.which() == which), None)


def _transforms(calib, device_type: str, sensor: str) -> tuple[np.ndarray, np.ndarray]:
  dc = DEVICE_CAMERAS[(device_type, sensor)]
  euler = np.array(calib.rpyCalib, dtype=np.float32)
  return (get_warp_matrix(euler, dc.narrow_road.intrinsics, False).astype(np.float32),
          get_warp_matrix(euler, dc.wide_road.intrinsics, True).astype(np.float32))


def load_segment(name: str, replay: bool) -> Segment:
  """The per-frame modeld inputs of one segment. With replay, the segment's video must be cached."""
  seg = Segment(name, [])
  if replay:
    seg.fcamera = offline.cached_file(name, 'fcamera.hevc')
    seg.ecamera = offline.cached_file(name, 'ecamera.hevc')
  with offline.offline():  # main turns the guard on for the whole run; a caller that did not still reads offline
    msgs = list(LogReader(offline.cached_file(name, 'rlog.zst'), sort_by_time=True))
  cp = _first(msgs, 'carParams').carParams
  init = _first(msgs, 'initData').initData
  seg.device_version = f"{init.version} {init.gitCommit[:8]}"
  long_delay = cp.longitudinalActuatorDelay + LONG_SMOOTH_SECONDS
  main_idx = {m.narrowRoadEncodeIdx.frameId: m.narrowRoadEncodeIdx.segmentId for m in msgs if m.which() == 'narrowRoadEncodeIdx'}
  extra_idx = {m.wideRoadEncodeIdx.frameId: m.wideRoadEncodeIdx.segmentId for m in msgs if m.which() == 'wideRoadEncodeIdx'}
  logged = {m.modelV2.frameId: m.modelV2 for m in msgs if m.which() == 'modelV2'}
  latest: dict = {}
  t0 = msgs[0].logMonoTime
  odo, last_cs = 0., None
  zero = np.zeros((3, 3), dtype=np.float32)
  tfm = (zero, zero)
  for m in msgs:
    which = m.which()
    if which == 'carState':
      if last_cs is not None:
        odo += max(m.carState.vEgo, 0.) * (m.logMonoTime - last_cs) * 1e-9
      last_cs = m.logMonoTime
    if which == 'extrinsicsCalibration' and 'deviceState' in latest and 'narrowRoadCameraState' in latest:
      tfm = _transforms(m.extrinsicsCalibration, str(latest['deviceState'].deviceType), str(latest['narrowRoadCameraState'].sensor))
    if which != 'narrowRoadCameraState':
      latest[which] = getattr(m, which)
      continue
    latest[which] = m.narrowRoadCameraState
    fid = m.narrowRoadCameraState.frameId
    if fid not in main_idx or fid not in extra_idx or 'carState' not in latest:
      continue
    cs = latest['carState']
    lat_delay = latest['lateralDelay'].lateralDelay if 'lateralDelay' in latest else 0.
    action_t = np.array([lat_delay + LAT_SMOOTH_SECONDS + DT_MDL + DT_MDL / 2, long_delay + DT_MDL + DT_MDL / 2], dtype=np.float32)
    seg.frames.append(FrameInput(
      frame_id=fid, main=main_idx[fid], extra=extra_idx[fid], t=(m.logMonoTime - t0) * 1e-9, v_ego=max(cs.vEgo, 0.), odo=odo,
      steer_deg=cs.steeringAngleDeg, yaw_rate=cs.yawRate,
      lat_active='carControl' in latest and latest['carControl'].latActive,
      curvature=latest['controlsState'].curvature if 'controlsState' in latest else 0.,
      tfm_main=tfm[0], tfm_extra=tfm[1], action_t=action_t, logged=logged.get(fid)))
  if not seg.frames:
    raise RuntimeError(f"{name}: no model frames (no narrowRoadCameraState with both encode indices)")
  return seg


class Frames:
  """Decoded nv12 frames, padded to the VisionIPC buffer layout modeld copies from (process_replay.run_step)."""

  def __init__(self, seg: Segment):
    assert seg.fcamera is not None and seg.ecamera is not None
    self.main = FrameReader(seg.fcamera, pix_fmt='nv12')
    self.extra = FrameReader(seg.ecamera, pix_fmt='nv12')
    self.w, self.h = self.main.w, self.main.h
    stride, y_height, uv_height, _ = get_nv12_info(self.w, self.h)
    self.stride, self.uv_row, self.rows = stride, y_height, y_height + uv_height

  def _pad(self, img: np.ndarray) -> np.ndarray:
    w, h = self.w, self.h
    out = np.zeros((self.rows, self.stride), dtype=np.uint8)
    out[:h, :w] = img[:h * w].reshape(h, w)
    out[self.uv_row:self.uv_row + h // 2, :w] = img[h * w:].reshape(h // 2, w)
    return out.reshape(-1)

  def get(self, f: FrameInput) -> dict[str, np.ndarray]:
    return {'img': self._pad(self.main.get(f.main)), 'big_img': self._pad(self.extra.get(f.extra))}


class Runner:
  """modeld.main's per-frame model step, without VisionIPC or messaging."""

  def __init__(self, cam_w: int, cam_h: int):
    from openpilot.selfdrive.modeld.modeld import ModelState, get_action_from_model
    self.get_action = get_action_from_model
    self.model = ModelState(cam_w, cam_h, False)
    self.model.warmup()
    self.q = self.model.input_shapes['state_desire_q'][0][0]
    self.reset()

  def reset(self) -> None:
    """The state modeld starts in: warmup's zeroed queues."""
    self.model.packed_input[:] = 0
    for key in self.model.state_pairs:
      self.model.input_queues[key].assign(0).realize()
    self.model.prev_desire[:] = 0
    self.publish = PublishState()
    self.prev_action = log.ModelDataV2.Action()

  def snapshot(self) -> Snapshot:
    a = self.prev_action
    return Snapshot({k: self.model.input_queues[k].numpy().copy() for k in self.model.state_pairs}, self.model.prev_desire.copy(),
                    _copy_publish(self.publish), (a.desiredCurvature, a.desiredAcceleration, a.shouldStop))

  def restore(self, snap: Snapshot) -> None:
    from tinygrad.tensor import Tensor
    for k, arr in snap.queues.items():
      q = self.model.input_queues[k]
      q.assign(Tensor(arr, device=q.device)).realize()
    self.model.prev_desire[:] = snap.prev_desire
    self.publish = _copy_publish(snap.publish)
    c, a, s = snap.prev_action
    self.prev_action = log.ModelDataV2.Action(desiredCurvature=c, desiredAcceleration=a, shouldStop=s)

  def step(self, f: FrameInput, bufs: dict[str, np.ndarray], desire: int) -> Output:
    vec = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    if 0 <= desire < ModelConstants.DESIRE_LEN:
      vec[desire] = 1
    inputs = {'desire_pulse': vec, 'traffic_convention': np.array([1., 0.], dtype=np.float32), 'action_t': f.action_t}
    transforms = {'img': f.tfm_main, 'big_img': f.tfm_extra}
    out = self.model.run(bufs, transforms, inputs)
    edge_vec = self.model.npy['desire']
    edge = int(np.argmax(edge_vec)) if edge_vec.any() else 0
    if not f.lat_active:
      self.prev_action.desiredCurvature = f.curvature
    lat_action_t, long_action_t = float(f.action_t[0]), float(f.action_t[1])
    action = self.get_action(out, self.prev_action, lat_action_t, long_action_t, f.v_ego)
    self.prev_action = action
    msg = messaging.new_message('modelV2')
    fill_model_msg(msg, out, action, self.publish, f.frame_id, f.frame_id, f.frame_id, 0., 0, 0., True)
    return Output(_digest(out), edge, msg.as_reader().modelV2)


def _copy_publish(p: PublishState) -> PublishState:
  c = PublishState()
  c.disengage_buffer[:] = p.disengage_buffer
  c.prev_brake_5ms2_probs[:] = p.prev_brake_5ms2_probs
  c.prev_brake_3ms2_probs[:] = p.prev_brake_3ms2_probs
  return c


def _digest(out: dict[str, np.ndarray]) -> str:
  h = hashlib.sha1()
  for k in sorted(out):
    h.update(k.encode())
    h.update(np.ascontiguousarray(out[k]).tobytes())
  return h.hexdigest()


def run(runner: Runner, frames: Frames, seg: Segment, start: int, stop: int, desire: int = Desire.none,
        snapshot_at: Iterable[int] = (), bufs: dict[int, dict] | None = None) -> tuple[list[Output], dict[int, Snapshot]]:
  """Model outputs for seg.frames[start:stop] with `desire` held from `start` on. Snapshots are taken before the
  given frame indices run. `bufs` caches decoded frames across runs of the same window."""
  wanted = set(snapshot_at)
  outs, snaps = [], {}
  for i in range(start, stop):
    if i in wanted:
      snaps[i] = runner.snapshot()
    f = seg.frames[i]
    if bufs is None:
      b = frames.get(f)
    elif i not in bufs:
      b = bufs[i] = frames.get(f)
    else:
      b = bufs[i]
    outs.append(runner.step(f, b, desire))
  return outs, snaps


# --- plan metrics ---

def plan_offset(m, arc_m: float = OFFSET_ARC_M) -> tuple[float, float]:
  """(lateral offset y, m right positive, at `arc_m` along the plan, arc length the plan reaches). With a plan
  shorter than arc_m, y is read at its end."""
  x, y = np.asarray(m.position.x), np.asarray(m.position.y)
  s = np.concatenate(([0.], np.cumsum(np.hypot(np.diff(x), np.diff(y)))))
  keep = np.concatenate(([True], np.diff(s) > 1e-6))
  s, y = s[keep], y[keep]
  return float(np.interp(min(arc_m, s[-1]), s, y)) if len(s) > 1 else float(y[0]), float(s[-1])


def plan_curvature(m, side: int, horizon_s: float = CURV_PLAN_S) -> float:
  """Largest plan curvature toward `side` (1/m, right positive in the device frame) over the first horizon_s with
  velocity above 1 m/s: orientationRate.z / velocity.x (section 5.8)."""
  t = np.asarray(m.orientationRate.t)
  rate, vx = np.asarray(m.orientationRate.z), np.asarray(m.velocity.x)
  ok = (t <= horizon_s) & (vx > 1.)
  return float(np.max(side * rate[ok] / vx[ok])) if ok.any() else 0.


def plan_velocity(m, t_s: float = V_PLAN_S) -> float:
  return float(np.interp(t_s, np.asarray(m.velocity.t), np.asarray(m.velocity.x)))


def plan_y_at(m, t_s: float = FAR_PLAN_S) -> float:
  """The plan's lateral position at plan time t_s."""
  return float(np.interp(t_s, np.asarray(m.position.t), np.asarray(m.position.y)))


def plan_turn_start(m, side: int, deg: float) -> float | None:
  """Arc length along the plan at which its heading has turned `deg` toward `side`; None if it never does."""
  x, y = np.asarray(m.position.x), np.asarray(m.position.y)
  s = np.concatenate(([0.], np.cumsum(np.hypot(np.diff(x), np.diff(y)))))
  hits = np.flatnonzero(side * np.asarray(m.orientation.z) >= np.radians(deg))
  return float(s[hits[0]]) if len(hits) else None


def driven_turn_start(seg: Segment, i: int, side: int, deg: float) -> float | None:
  """Distance the driver covered from frame i until the car had turned `deg` toward `side` (yawRate is left
  positive); None if it never did within the segment."""
  fr = seg.frames[i:]
  dt = np.diff([f.t for f in fr], prepend=fr[0].t)
  turned = -side * np.degrees(np.cumsum([f.yaw_rate for f in fr] * dt))
  hits = np.flatnonzero(turned >= deg)
  return float(fr[hits[0]].odo - fr[0].odo) if len(hits) else None


@dataclass
class Response:
  segment: str
  kind: str                  # turn, standstill or cruise
  frame: int
  t: float
  v_ego: float
  desire: str
  side: int
  own_side: bool | None      # turn probes: the desire is on the side the driver turned
  warm: bool                 # the model had run at least Q frames before the pulse
  d_turn_in_m: float | None  # distance to the junction's turn-in, for turn probes
  plan_arc_m: float          # how far the baseline plan reaches at the pulse frame
  edges: list[int]           # frame offsets at which the model received this desire as an edge
  restore_identical: bool    # a no-pulse run from the snapshot matched the baseline bit for bit
  base_desire_peak: float
  desire_peak: float
  desire_peak_at_s: float
  desire_delta_peak: float
  cross_s: dict[str, float | None]
  base_cross_s: dict[str, float | None]
  dy_max_m: float            # max offset change toward the side within the response window
  dy_max_full_m: float       # the same over the whole horizon
  dy_at_s: dict[str, float]
  y30_at_s: dict[str, list[float]]  # absolute 30 m offsets, [pulse, baseline], m right positive
  dy_far_max_m: float        # max change toward the side of the offset at plan time FAR_PLAN_S, within the window
  dy_far_at_s: dict[str, float]
  turn_start: dict[str, dict[str, float | None]]  # turn probes: where pulse plan, baseline plan and driver turned
  dcurv_action_max: float    # max desiredCurvature change toward the side within the window, 1/m
  dcurv_plan_max: float      # max plan curvature change toward the side within the window, 1/m
  dv_plan_min: float         # min plan velocity change at 2 s within the window, m/s
  daccel_min: float          # min desiredAcceleration change within the window
  lane_change_peak: float    # max desireState[laneChangeLeft + laneChangeRight] within the horizon
  base_lane_change_peak: float
  desire_at: dict[str, list[float]]  # desireState[d], [pulse, baseline], at frame offsets around 0 and Q


def _cross(series: np.ndarray, thr: float) -> float | None:
  hits = np.flatnonzero(series >= thr)
  return float(hits[0] * DT_MDL) if len(hits) else None


def analyze(seg: Segment, kind: str, i: int, desire: int, base: Sequence[Output], pulse: Sequence[Output],
            restore_identical: bool, q: int, d_turn_in: float | None, junction_side: int | None) -> Response:
  side = SIDE_OF[desire]
  n = min(len(base), len(pulse))
  win = min(n, round(RESPONSE_S / DT_MDL) + 1)
  ds = np.array([o.msg.meta.desireState[desire] for o in pulse[:n]])
  db = np.array([o.msg.meta.desireState[desire] for o in base[:n]])
  yb = np.array([plan_offset(o.msg)[0] for o in base[:n]])
  yp = np.array([plan_offset(o.msg)[0] for o in pulse[:n]])
  dy = side * (yp - yb)
  dy_far = side * np.array([plan_y_at(p.msg) - plan_y_at(b.msg) for p, b in zip(pulse[:n], base[:n], strict=True)])
  at = {str(s): k for s in RESPONSE_AT_S if (k := round(s / DT_MDL)) < n}
  dcurv = side * np.array([p.msg.action.desiredCurvature - b.msg.action.desiredCurvature for p, b in zip(pulse[:win], base[:win], strict=True)])
  dplan = np.array([plan_curvature(p.msg, side) - plan_curvature(b.msg, side) for p, b in zip(pulse[:win], base[:win], strict=True)])
  dv = np.array([plan_velocity(p.msg) - plan_velocity(b.msg) for p, b in zip(pulse[:win], base[:win], strict=True)])
  da = np.array([p.msg.action.desiredAcceleration - b.msg.action.desiredAcceleration for p, b in zip(pulse[:win], base[:win], strict=True)])
  lc = [Desire.laneChangeLeft, Desire.laneChangeRight]
  f = seg.frames[i]
  return Response(
    segment=seg.name, kind=kind, frame=i, t=round(f.t, 2), v_ego=round(f.v_ego, 2), desire=DESIRE_NAME[desire],
    side=side, own_side=None if junction_side is None else side == junction_side, warm=i >= q,
    d_turn_in_m=None if d_turn_in is None else round(d_turn_in, 1), plan_arc_m=round(plan_offset(base[0].msg)[1], 1),
    edges=[k for k, o in enumerate(pulse) if o.edge == desire], restore_identical=restore_identical,
    base_desire_peak=float(db.max()), desire_peak=float(ds.max()), desire_peak_at_s=float(np.argmax(ds) * DT_MDL),
    desire_delta_peak=float((ds - db).max()),
    cross_s={str(t): _cross(ds, t) for t in THRESHOLDS}, base_cross_s={str(t): _cross(db, t) for t in THRESHOLDS},
    dy_max_m=float(dy[:win].max()), dy_max_full_m=float(dy.max()),
    dy_at_s={s: float(dy[k]) for s, k in at.items()}, y30_at_s={s: [float(yp[k]), float(yb[k])] for s, k in at.items()},
    dy_far_max_m=float(dy_far[:win].max()), dy_far_at_s={s: float(dy_far[k]) for s, k in at.items()},
    turn_start={} if kind != 'turn' else _turn_start(seg, i, side, base, pulse, n),
    dcurv_action_max=float(dcurv.max()), dcurv_plan_max=float(dplan.max()), dv_plan_min=float(dv.min()), daccel_min=float(da.min()),
    lane_change_peak=float(max(sum(o.msg.meta.desireState[k] for k in lc) for o in pulse[:n])),
    base_lane_change_peak=float(max(sum(o.msg.meta.desireState[k] for k in lc) for o in base[:n])),
    desire_at={str(k): [float(ds[k]), float(db[k])] for k in (0, 1, 10, 30, 60, q - 6, q - 1, q, q + 10) if k < n})


def _turn_start(seg: Segment, i: int, side: int, base: Sequence[Output], pulse: Sequence[Output], n: int) -> dict:
  """For each TURN_START_AT_S after the pulse: where the pulsed plan, the baseline plan and the driver passed each
  TURN_START_DEG toward the side, in m from the car at that time. A pulse plan that turns where the driver did is
  anchored on the junction; one that turns a fixed distance ahead wherever it is sent would take the first opening."""
  out = {}
  for s in TURN_START_AT_S:
    if (k := round(s / DT_MDL)) >= n:
      continue
    for deg in TURN_START_DEG:
      out[f"{s}s_{deg:.0f}deg"] = {'pulse': plan_turn_start(pulse[k].msg, side, deg), 'base': plan_turn_start(base[k].msg, side, deg),
                                    'driven': driven_turn_start(seg, i + k, side, deg)}
  return out


# --- probe placement ---

def find_junctions(seg: Segment) -> list[Junction]:
  """Junction turns the driver made: |steering angle| above TURN_STEER_DEG below TURN_MAX_V."""
  fr = seg.frames
  steer = np.array([f.steer_deg for f in fr])
  hot = (np.abs(steer) > TURN_STEER_DEG) & (np.array([f.v_ego for f in fr]) < TURN_MAX_V)
  out, i = [], 0
  while i < len(fr):
    if not hot[i]:
      i += 1
      continue
    j = i
    while j + 1 < len(fr) and hot[j + 1]:
      j += 1
    peak = i + int(np.argmax(np.abs(steer[i:j + 1])))
    sign = np.sign(steer[peak])
    a = peak
    while a > 0 and sign * steer[a - 1] > TURN_IN_STEER_DEG:
      a -= 1
    b = peak
    while b + 1 < len(fr) and sign * steer[b + 1] > TURN_IN_STEER_DEG:
      b += 1
    dt = np.diff([fr[k].t for k in range(a, b + 2)]) if b + 1 < len(fr) else np.full(b - a + 1, DT_MDL)
    heading = np.cumsum(np.degrees([fr[k].yaw_rate for k in range(a, b + 1)]) * dt)
    apex = a + int(np.argmax(np.abs(heading) >= abs(heading[-1]) / 2))
    i = b + 1
    if abs(heading[-1]) < MIN_TURN_DEG:
      continue
    out.append(Junction(side=-int(sign), turn_in=a, apex=apex, end=b, angle_deg=float(heading[-1]),
                        v_turn_in=fr[a].v_ego, v_min=min(f.v_ego for f in fr[a:b + 1])))
  return out


def turn_probe_frames(seg: Segment, j: Junction) -> list[int]:
  """Pulse frames for one junction: the frames PROBE_DISTANCES_M before turn-in, turn-in itself, and the last frame
  before the apex in each SPEED_BANDS band, which may fall after turn-in when the driver slowed only in the turn."""
  fr = seg.frames
  before = range(WARM_FRAMES, j.turn_in + 1)
  picks = set()
  for d in PROBE_DISTANCES_M:
    if cands := [i for i in before if fr[j.turn_in].odo - fr[i].odo >= d]:
      picks.add(cands[-1])
  for lo, hi in SPEED_BANDS:
    if cands := [i for i in range(WARM_FRAMES, j.apex + 1) if lo <= fr[i].v_ego <= hi]:
      picks.add(cands[-1])
  if j.turn_in >= WARM_FRAMES:
    picks.add(j.turn_in)
  return sorted(picks)


def standstill_probe_frames(seg: Segment) -> list[int]:
  still = [f.v_ego < STANDSTILL_V for f in seg.frames]
  picks, run_len = [], 0
  for i, s in enumerate(still):
    run_len = run_len + 1 if s else 0
    if run_len == STANDSTILL_FRAMES:
      picks.append(i)
  return picks


def cruise_probe_frames(seg: Segment, junctions: Sequence[Junction]) -> list[int]:
  picks, last = [], -CRUISE_SPACING
  for i, f in enumerate(seg.frames):
    clear = all(abs(i - j.turn_in) > JUNCTION_CLEAR_FRAMES for j in junctions)
    if i >= WARM_FRAMES and f.v_ego > CRUISE_V and clear and i - last >= CRUISE_SPACING:
      picks.append(i)
      last = i
  return picks


# --- curb anchor ---

def distance_to_junction(seg: Segment, i: int, junctions: Sequence[Junction]) -> tuple[Junction | None, float]:
  """The next junction at or after frame i and the odometry distance to its turn-in."""
  for j in junctions:
    if j.turn_in >= i:
      return j, seg.frames[j.turn_in].odo - seg.frames[i].odo
  return None, float('inf')


def in_or_after_turn(seg: Segment, i: int, junctions: Sequence[Junction]) -> bool:
  """Frame i is inside a junction turn or within AFTER_TURN_M after it."""
  return any(j.turn_in <= i and seg.frames[i].odo - seg.frames[j.end].odo <= AFTER_TURN_M for j in junctions)


@dataclass
class AnchorSample:
  source: str                # replay or logged
  segment: str
  frame: int
  v_ego: float
  side: str
  d_turn_in_m: float | None  # None: no junction within NO_JUNCTION_M (a false-opening sample)
  junction: str | None       # segment@turn-in frame of the junction ahead
  edge_std: float
  edge_y0: float
  line_prob: float
  readers: object = field(repr=False, default=None)


def anchor_samples(seg: Segment, junctions: Sequence[Junction], source: str, msgs: Sequence) -> list[AnchorSample]:
  out = []
  for i, (f, m) in enumerate(zip(seg.frames, msgs, strict=True)):
    if m is None or f.v_ego < 1.:
      continue
    j, d = distance_to_junction(seg, i, junctions)
    if j is not None and 0. <= d <= ANCHOR_WINDOW_M:
      side, dist = SIDE_NAME[j.side], d
    elif d > NO_JUNCTION_M and f.v_ego < URBAN_MAX_V and not in_or_after_turn(seg, i, junctions):
      side, dist = lanes.RIGHT, None
    else:
      continue
    e, ln = EDGE_INDEX[side], NEAR_LINE_INDEX[side]
    key = None if dist is None else f"{seg.name}@{j.turn_in}"
    out.append(AnchorSample(source, seg.name, i, f.v_ego, side, dist, key, float(m.roadEdgeStds[e]), float(m.roadEdges[e].y[0]),
                            float(m.laneLineProbs[ln]), m))
  return out


def sweep_anchor(samples: Sequence[AnchorSample], curb_anchor_max_m: float, agree_m: float, d_ti_m: float) -> list[dict]:
  """Every grid setting: for junction frames, where the anchor reads relative to the estimated vertex (turn-in plus
  d_ti_m), whether it would fire an agreeing pulse; for frames with no junction ahead, how often it fires."""
  rows = []
  keys = list(ANCHOR_GRID)
  for combo in np.array(np.meshgrid(*ANCHOR_GRID.values(), indexing='ij')).reshape(len(keys), -1).T:
    th = lanes.AnchorThresholds(max_x_m=ANCHOR_WINDOW_M, **dict(zip(keys, map(float, combo), strict=True)))
    junction, quiet = [], []
    for s in samples:
      a = lanes.anchor(s.readers, s.side, th)
      (quiet if s.d_turn_in_m is None else junction).append((s, a))
    fires = [(s, a) for s, a in junction if a is not None and a <= curb_anchor_max_m]
    agree = [(s, a) for s, a in fires if abs(a - (s.d_turn_in_m + d_ti_m)) <= agree_m]
    early = [(s, a) for s, a in junction if a is not None and a <= curb_anchor_max_m and s.d_turn_in_m + d_ti_m - a > agree_m]
    false = [s for s, a in quiet if a is not None and a <= curb_anchor_max_m]
    rows.append({**asdict(th), 'junctions': len({s.junction for s, _ in junction}), 'junctions_agreeing': len({s.junction for s, _ in agree}),
                 'junction_frames': len(junction), 'fires': len(fires), 'agree': len(agree), 'early': len(early),
                 'first_agree_d_vertex_m': max((s.d_turn_in_m + d_ti_m for s, _ in agree), default=None),
                 'quiet_frames': len(quiet), 'false_fires': len(false),
                 'false_fire_rate': len(false) / len(quiet) if quiet else None})
  return rows


def anchor_trace(samples: Sequence[AnchorSample], th: lanes.AnchorThresholds) -> list[dict]:
  return [{'source': s.source, 'segment': s.segment, 'frame': s.frame, 'v': round(s.v_ego, 2), 'side': s.side,
           'd_turn_in_m': None if s.d_turn_in_m is None else round(s.d_turn_in_m, 1),
           'anchor_m': None if (a := lanes.anchor(s.readers, s.side, th)) is None else round(a, 2),
           'edge_std': round(s.edge_std, 3), 'edge_y0': round(s.edge_y0, 2), 'line_prob': round(s.line_prob, 3)}
          for s in samples if s.d_turn_in_m is not None]


# --- experiments ---

@dataclass
class SegmentReport:
  segment: str
  frames: int
  baseline_identical: bool
  baseline_max_diff: dict[str, float]
  junctions: list[dict]
  responses: list[dict]
  logged_vs_replay: dict[str, float]


def _diff_runs(a: Sequence[Output], b: Sequence[Output]) -> dict[str, float]:
  def arr(outs, fn):
    return np.array([fn(o.msg) for o in outs])
  fns = {'desireState': lambda m: list(m.meta.desireState), 'position.y': lambda m: list(m.position.y),
         'velocity.x': lambda m: list(m.velocity.x), 'roadEdges.y': lambda m: [y for e in m.roadEdges for y in e.y]}
  return {k: float(np.abs(arr(a, fn) - arr(b, fn)).max()) for k, fn in fns.items()}


def _logged_vs_replay(seg: Segment, outs: Sequence[Output]) -> dict[str, float]:
  pairs = [(f.logged, o.msg) for f, o in zip(seg.frames, outs, strict=True) if f.logged is not None and f.v_ego > 1.]
  if not pairs:
    return {}
  def mae(fn):
    return float(np.mean([abs(fn(lg) - fn(rp)) for lg, rp in pairs]))
  return {'frames': len(pairs), 'y30_mae_m': mae(lambda m: plan_offset(m)[0]), 'v2s_mae_mps': mae(plan_velocity),
          'right_edge_y0_mae_m': mae(lambda m: m.roadEdges[1].y[0]), 'right_edge_std_mae': mae(lambda m: m.roadEdgeStds[1])}


def probe_segment(runner: Runner, seg: Segment, log_fn) -> tuple[SegmentReport, list[Output]]:
  frames = Frames(seg)
  junctions = find_junctions(seg)
  probes: list[tuple[str, int, list[int], float | None, int | None]] = []
  for j in junctions:
    for i in turn_probe_frames(seg, j):
      probes.append(('turn', i, [Desire.turnRight, Desire.turnLeft], seg.frames[j.turn_in].odo - seg.frames[i].odo, j.side))
  for i in standstill_probe_frames(seg):
    probes.append(('standstill', i, [Desire.turnRight, Desire.turnLeft], None, None))
  cruise = [Desire.keepRight, Desire.laneChangeRight, Desire.keepLeft, Desire.laneChangeLeft, Desire.turnRight]
  for i in cruise_probe_frames(seg, junctions):
    probes.append(('cruise', i, cruise, None, None))
  log_fn(f"{seg.name}: {len(seg.frames)} frames, junctions {[asdict(j) for j in junctions]}, {len(probes)} probe points")

  runner.reset()
  t = time.monotonic()
  base, snaps = run(runner, frames, seg, 0, len(seg.frames), snapshot_at=[p[1] for p in probes])
  log_fn(f"{seg.name}: baseline A {time.monotonic() - t:.1f} s")
  runner.reset()
  base_b, _ = run(runner, frames, seg, 0, len(seg.frames))
  identical = [a.digest for a in base] == [b.digest for b in base_b]
  log_fn(f"{seg.name}: baseline B identical={identical}")

  responses = []
  for kind, i, desires, d, junction_side in probes:
    stop = min(len(seg.frames), i + runner.q + 20)
    bufs: dict[int, dict] = {}
    runner.restore(snaps[i])
    cont, _ = run(runner, frames, seg, i, stop, bufs=bufs)
    restored = [o.digest for o in cont] == [o.digest for o in base[i:stop]]
    for desire in desires:
      runner.restore(snaps[i])
      pulse, _ = run(runner, frames, seg, i, stop, desire=desire, bufs=bufs)
      r = analyze(seg, kind, i, desire, base[i:stop], pulse, restored, runner.q, d, junction_side)
      responses.append(asdict(r))
      peak = f"peak {r.desire_peak:.3f} (base {r.base_desire_peak:.3f})"
      log_fn(f"  {kind} f{i} t={r.t} v={r.v_ego} {r.desire}: {peak} dy {r.dy_max_m:+.2f}/{r.dy_max_full_m:+.2f} m "
             + f"dcurv {r.dcurv_action_max:+.4f} restored={restored}")
  report = SegmentReport(seg.name, len(seg.frames), identical, _diff_runs(base, base_b), [asdict(j) for j in junctions], responses,
                         _logged_vs_replay(seg, base))
  return report, base


def choose_anchor(rows: Sequence[dict]) -> dict | None:
  """The grid setting that fires an agreeing pulse at every junction, never fires early (short of the junction, where
  the model would take that opening) and never fires on a quiet frame; among those, the one agreeing on the most
  frames. None when no setting qualifies."""
  ok = [r for r in rows if r['junctions'] and r['junctions_agreeing'] == r['junctions'] and not r['early'] and not r['false_fires']]
  return max(ok, key=lambda r: (r['agree'], -r['open_dy_m'])) if ok else None


def default_report() -> Path | None:
  return Path(os.environ['TP_DATA']) / 'research' / 'wp0_probe.json' if 'TP_DATA' in os.environ else None


def main(argv: Sequence[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('--route', action='append', default=[], help='segment to replay through modeld (video must be cached)')
  ap.add_argument('--logged', action='append', default=[], help='segment whose logged device modelV2 feeds the anchor sweep')
  ap.add_argument('--out', type=Path, required=True, help='measured profile (tuning.write), written only when a group was measured')
  ap.add_argument('--report', type=Path, default=default_report(), help='JSON file for every raw number (default $TP_DATA/research/wp0_probe.json)')
  args = ap.parse_args(argv)
  if not args.route:
    ap.error('at least one --route is needed')
  if args.report is None:
    ap.error('--report is needed when TP_DATA is not set')
  offline.enable()  # here, not at import: importing this module (replay_nav_model, tests) must leave URLFile alone

  def log_fn(s: str) -> None:
    print(s, flush=True)

  segments = [load_segment(name, replay=True) for name in args.route]
  logged_only = [load_segment(name, replay=False) for name in args.logged]
  provisional = tuning.load(tuning.PROVISIONAL)
  reports, samples = [], []
  with OpenpilotPrefix('tp_desire_probe'):
    first = Frames(segments[0])
    runner = Runner(first.w, first.h)
    for seg in segments:
      rep, base = probe_segment(runner, seg, log_fn)
      reports.append(rep)
      junctions = find_junctions(seg)
      samples += anchor_samples(seg, junctions, 'replay', [o.msg for o in base])
      samples += anchor_samples(seg, junctions, 'logged', [f.logged for f in seg.frames])
  for seg in logged_only:
    junctions = find_junctions(seg)
    log_fn(f"{seg.name} (logged only): junctions {[asdict(j) for j in junctions]}")
    samples += anchor_samples(seg, junctions, 'logged', [f.logged for f in seg.frames])

  p = provisional.pulse
  sweeps = {src: sweep_anchor([s for s in samples if s.source == src], p.curb_anchor_max_m, p.anchor_agree_m, provisional.turn.d_ti_m)
            for src in ('replay', 'logged')}
  anchor_pick = choose_anchor(sweeps['replay'])  # the logged modelV2 came from the software that logged the drive
  versions = {seg.name: seg.device_version for seg in segments + logged_only}
  result = {
    'routes': args.route, 'logged': args.logged, 'model': 'stock modeld small model (ModelState big=False) on this machine',
    'logged_model_versions': versions, 'q_frames': runner.q, 'segments': [asdict(r) for r in reports],
    'anchor_sweep': sweeps, 'anchor_trace_provisional': anchor_trace(samples, lanes.AnchorThresholds(**provisional.anchor)),
    'anchor_pick': anchor_pick,
  }
  args.report.parent.mkdir(parents=True, exist_ok=True)
  args.report.write_text(json.dumps(result, indent=1, default=float) + "\n")
  log_fn(f"report: {args.report}")

  groups = {}
  if anchor_pick is not None:
    groups[tuning.ANCHOR] = {k: float(anchor_pick[k]) for k in ('open_dy_m', 'max_x_m', 'edge_std_max', 'line_prob_min')}
  if not groups:
    # The file's existence alone marks the model calibrated (tuning.load), which would silence navd's
    # "not calibrated" prompt with nothing measured behind it.
    print(f"profile NOT written to {args.out}: no profile group was measured on the replayed model (the desireState "
          + f"response check does not discriminate and no anchor setting fired at a replayed junction); see {args.report}",
          file=sys.stderr, flush=True)
    return 1
  source = (f"WP0 desire_probe: stock small model replayed on {', '.join(args.route)}; measured groups {sorted(groups)}; "
            + f"see {args.report}")
  tuning.write(args.out, source, groups)
  log_fn(f"profile: {args.out} groups {sorted(groups)}")
  return 0


if __name__ == '__main__':
  sys.exit(main())
