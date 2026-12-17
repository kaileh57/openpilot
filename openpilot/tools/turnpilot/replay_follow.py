"""R3: navd's route follower on a logged drive, open loop (NAV_PLAN 7 WP13, 8 R3).

  python -m openpilot.tools.turnpilot.replay_follow --route $DEMO --segments 0-15 \\
    --doc openpilot/turnpilot/nav/tests/fixtures/osm/demo_osm.doc.json --out $TP_DATA/research/r3

navd runs in this process as the manager builds it, but with no executor (the WP5 seam, idle guidance): R3 checks the
follower, the position tracker and the link's off-route handling, not maneuvers, so a skipped turn cannot open a reroute
before the drive leaves the route. Its SubMaster is fed the segments' logged messages (rlog, 10 Hz gpsLocationExternal) on
the log's own clock, at 20 Hz. By default sunnypilot's gps_fuser runs in this process on the logged deviceMotion, carState,
extrinsicsCalibration and GPS, as it would on the device, and publishes gpsLocationSP to navd; --raw leaves it out. The route
document is written parked, then the drive goes onroad. Logs open only under the offline guard.

Times are drive times: seconds after the first gpsLocationExternal fix with hasFix in segment 0, the time base of
demo_gps.json, check_fixture and the plan's 850 s and 855 s.

It reports, against the plan's R3 pass criteria:
- along-route error (information, no criterion): navd's s against a reference built from the raw fixes alone (each fix
  projected onto the route near the previous one, at the time it describes, interpolated between fixes), at every tick
  before 850 s where the reference lies within 15 m of the route. Two numbers, both kept:
  - along_error_all (the stage 2 metric, unchanged): every such tick;
  - along_error_outside_turns (stage 3b): the same ticks less those from 30 m before to 40 m past each turn vertex by the
    true distance (Truth: odometry there). Inside a curb-side corner the raw fix projects onto the next leg up to 13 m
    ahead of the car, while the crossing truth is odometry, so no tracker can meet both there. The excluded ticks' along
    error, and navd's d against the odometry truth over the window's part before the vertex, are reported beside it
    (along_turn_windows);
- the crossing error: navd's distance to each turn or keep vertex the drive reaches against the true distance, over the
  last 100 m. The truth is the raw-fix reference until 30 m before the vertex and the logged odometry (carState.vEgo) from
  there: nearer the vertex a car offset from the route's centreline projects onto the next leg, a jump of about twice the
  offset at a right-angle corner, so no projection is the truth there. The pass is its p95 at most 5 m;
- the reroute requests: one within 5 s of the 855 s departure and none before 850 s;
- gps `ok` never on a trusted fix older than 2 s (plus one tick);
- intent faults: none;
- s_std where each maneuver's pulse window is centred (the executor's own formula) and the share the 4 m position gate
  would skip (target under 10 %, recorded either way);
- navd.tick CPU per tick and the tick durations, against 5 % of one core at 20 Hz.
"""
import argparse
import itertools
import json
import math
import sys
import time
from collections.abc import Iterable, Iterator, Sequence
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from openpilot.tools.turnpilot import offline

import openpilot.cereal.messaging as messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.selfdrive.navigation.route import local_meters, nearest_segment
from openpilot.sunnypilot.selfdrive.locationd.gps_fuser import GPS_LATENCY, GPS_TIMEOUT, GpsFuser
from openpilot.turnpilot.nav import navd as navd_module
from openpilot.turnpilot.nav import tuning
from openpilot.turnpilot.nav.executor import Executor
from openpilot.turnpilot.nav.link import ROUTE_KEY
from openpilot.turnpilot.nav.maneuvers import Maneuver, derive
from openpilot.turnpilot.nav.outputs import Counters
from openpilot.turnpilot.nav.position import FIX_TIMEOUT, TRUSTED_ACCURACY
from openpilot.turnpilot.nav.route_doc import RouteDoc, parse

DT = 0.05  # navd's onroad period
EXTERNAL = 'gpsLocationExternal'
LATENCY = GPS_LATENCY[EXTERNAL]
LOGGED = (EXTERNAL, 'gpsLocation', 'carState', 'controlsState', 'longitudinalPlan', 'radarState', 'deviceMotion', 'selfdriveState',
          'managerState', 'modelV2', 'extrinsicsCalibration')
SYNTHETIC = ('deviceState', 'carControl')  # the harness's own: onroad from the first tick, latActive = vEgo > 0.3
LAT_ACTIVE_V = 0.3  # m/s: the latActive the harness publishes (plan R4), in place of the logged carControl
PARKED_TICKS = 3  # 0.5 s apart, before the drive goes onroad: the route is written and parsed parked

UNTIL_S = 850.  # drive time: no reroute request before this, and the error statistics stop here
DEPARTURE_S = 855.  # the demo drive leaves the OSM route here
REQUEST_WITHIN_S = 5.
CROSSING_P95_M = 5.
APPROACH_M = 100.  # the crossing error is taken over this much route before each maneuver vertex
REF_LATERAL_M = 15.  # a reference fix farther than this from the route is not on it
REF_GAP_S = 0.5  # the reference is interpolated only between fixes this close in time
REF_JUMP_M = 1.  # and only when their projections are this consistent with the distance driven (fix speed): at a corner the
                 # car cuts, or on a parallel lane, the projection jumps and the reference is undefined there
REF_BACK_M, REF_AHEAD_M = 150., 400.  # each fix is projected onto the route this far around the previous projection
TRUTH_ODO_M = 30.  # m before a vertex from which the true distance is carried by odometry
# The along-route error leaves out each turn's corner, from CORNER_BEFORE_M before its vertex to CORNER_AFTER_M past it by the
# true distance, where the raw-fix reference projects onto the next leg ahead of the car (ladder stage 3a, position fixer)
CORNER_BEFORE_M, CORNER_AFTER_M = 30., 40.
CORNER_NEAR_M = 150.  # a tick whose navd s is farther than this from a vertex is not looked up (speed only)
ALONG_DIGITS = 4  # the along numbers differ between stages in the third decimal
GATE_SHARE_TARGET = 0.10


# Logs

def segment_names(route: str, segments: str | None) -> list[str]:
  """'<dongle>/<log>/10' alone, or '<dongle>/<log>' with segments '0-15' or '10,12'."""
  if segments is None:
    offline.segment_parts(route)  # raises on a name without a segment
    return [route.strip('/')]
  out = []
  for part in segments.split(','):
    lo, _, hi = part.partition('-')
    out += [f"{route.strip('/')}/{n}" for n in range(int(lo), int(hi or lo) + 1)]
  return out


def read_segment(name: str, services: Iterable[str]) -> list:
  """The segment's rlog messages of these services in time order. Opens only cached files (offline guard)."""
  from openpilot.tools.lib.logreader import LogReader
  wanted = set(services)
  with offline.offline():
    return [m for m in LogReader(offline.cached_file(name, 'rlog.zst'), sort_by_time=True) if m.which() in wanted]


def stream(names: Sequence[str], services: Iterable[str]) -> Iterator:
  """Messages of consecutive segments in time order, one segment in memory at a time."""
  services = tuple(services)
  for name in names:
    yield from read_segment(name, services)


def drive_t0(route: str) -> int:
  """logMonoTime of the first gpsLocationExternal fix with hasFix in segment 0 of the route (or of the route a segment name
  belongs to): the drive-time origin, as demo_gps.json's t0."""
  first = '/'.join(route.strip('/').split('/')[:2]) + '/0'
  for m in read_segment(first, (EXTERNAL,)):
    if m.gpsLocationExternal.hasFix:
      return m.logMonoTime
  raise ValueError(f'no GPS fix with hasFix in {first}')


class Feed:
  """A time-ordered message stream handed out by tick: every message up to the tick's time."""

  def __init__(self, messages: Iterable) -> None:
    self.it = iter(messages)
    self.head = next(self.it, None)

  @property
  def done(self) -> bool:
    return self.head is None

  @property
  def next_ns(self) -> int | None:
    return None if self.head is None else self.head.logMonoTime

  def until(self, t_ns: int) -> list:
    out = []
    while self.head is not None and self.head.logMonoTime <= t_ns:
      out.append(self.head)
      self.head = next(self.it, None)
    return out


def newest(msgs: Iterable) -> dict:
  """The newest message of each service: what a conflated SubMaster keeps."""
  return {m.which(): m for m in msgs}


def event(name: str, t: float, valid: bool = True, **fields):
  msg = messaging.new_message(name, valid=valid)
  body = getattr(msg, name)
  for key, value in fields.items():
    setattr(body, key, value)
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


class Fuser:
  """sunnypilot's gps_fuser loop (gps_fuser.py main) in this process: a gpsLocationSP for each logged deviceMotion."""

  def __init__(self, service: str = EXTERNAL) -> None:
    self.fuser = GpsFuser()
    self.service = service
    self.latency = GPS_LATENCY[service]
    self.calib_from_device = np.eye(3)
    self.v = 0.
    self.gps = None
    self.gps_t = -math.inf

  def feed(self, msg):
    """Takes one logged message; returns the gpsLocationSP the fuser publishes after a deviceMotion, else None."""
    which = msg.which()
    if which == 'extrinsicsCalibration' and len(rpy := list(msg.extrinsicsCalibration.rpyCalib)) == 3:
      self.calib_from_device = rot_from_euler(rpy).T
    elif which == 'carState':
      self.v = msg.carState.vEgo
    elif which == self.service and msg.valid:
      self.gps, self.gps_t = getattr(msg, which), msg.logMonoTime * 1e-9
      self.fuser.update_gps(self.gps_t, self.gps, self.latency)
    elif which == 'deviceMotion':
      return self._publish(msg)
    return None

  def _publish(self, motion):
    t = motion.logMonoTime * 1e-9
    if motion.valid:
      w = motion.deviceMotion.angularVelocityDevice
      self.fuser.predict(t, self.v, float((self.calib_from_device @ np.array([w.x, w.y, w.z]))[2]))
    f, gps = self.fuser, self.gps
    gps_ok = gps is not None and gps.hasFix and t - self.gps_t < GPS_TIMEOUT
    msg = messaging.new_message('gpsLocationSP', valid=f.valid or gps_ok)
    out = msg.gpsLocationSP
    out.gpsOK, out.fused = gps_ok, f.valid
    if f.valid:
      out.hasFix = True
      out.latitude, out.longitude = f.lat, f.lon
      out.bearingDeg = math.degrees(f.heading) % 360
      out.bearingAccuracyDeg = math.degrees(math.sqrt(f.heading_var))
      out.horizontalAccuracy = math.sqrt(f.pos_var)
      out.speed = self.v
    elif gps_ok:
      out.hasFix = True
      out.latitude, out.longitude = gps.latitude, gps.longitude
      out.bearingDeg, out.bearingAccuracyDeg = gps.bearingDeg, gps.bearingAccuracyDeg
      out.horizontalAccuracy, out.speed = gps.horizontalAccuracy, gps.speed
    msg.logMonoTime = motion.logMonoTime
    return msg.as_reader()


# navd in this process

class Recorder:
  """navd's PubMaster: keeps the newest message of each service and counts them."""

  def __init__(self) -> None:
    self.latest: dict[str, bytes] = {}
    self.sent: dict[str, int] = {}

  def send(self, service: str, data: bytes) -> None:
    self.latest[service] = data
    self.sent[service] = self.sent.get(service, 0) + 1

  def last(self, service: str):
    data = self.latest.get(service)
    return None if data is None else messaging.log_from_bytes(data)


@dataclass
class Timing:
  cpu: list[float] = field(default_factory=list)  # s of this thread's CPU per tick
  wall: list[float] = field(default_factory=list)  # s per tick

  def summary(self) -> dict:
    if not self.cpu:
      return {}
    cpu, wall = np.array(self.cpu), np.array(self.wall)
    pct = lambda a, q: round(float(np.percentile(a, q)) * 1e3, 3)  # noqa: E731
    return {'ticks': len(cpu), 'core_share_at_20hz': round(float(cpu.mean()) / DT, 4),
            'cpu_ms': {'mean': round(float(cpu.mean()) * 1e3, 3), 'p50': pct(cpu, 50), 'p99': pct(cpu, 99), 'max': pct(cpu, 100)},
            'tick_ms': {'p50': pct(wall, 50), 'p99': pct(wall, 99), 'p99.9': pct(wall, 99.9), 'max': pct(wall, 100)},
            'ticks_over_period': int((wall > DT).sum())}


class NavRig:
  """navd with a real SubMaster fed through update_msgs on the log's clock. `car` gives the manager's WP7 executor; without
  one navd follows with idle guidance (no executor)."""

  def __init__(self, params, car: navd_module.Car | None = None) -> None:
    self.params = params
    self.sm = messaging.SubMaster(list(navd_module.SUBSCRIBES))
    self.pm = Recorder()
    self.navd = navd_module.NavD(self.sm, self.pm, params, car=car)
    self.timing = Timing()

  def send_route(self, doc: dict, t: float) -> None:
    """Write the route parked and tick until navd has parsed and taken it; the drive goes onroad at t."""
    self.params.put(ROUTE_KEY, doc, block=True)
    self.navd.next_poll = -math.inf
    for k in range(PARKED_TICKS, 0, -1):
      self.tick(t - 0.5 * k, [event('deviceState', t - 0.5 * k, started=False)], timed=False)

  def tick(self, t: float, msgs: Sequence, timed: bool = True) -> None:
    self.sm.update_msgs(t, list(msgs))
    cpu, wall = time.thread_time(), time.perf_counter()
    self.navd.tick(t)
    if timed:
      self.timing.cpu.append(time.thread_time() - cpu)
      self.timing.wall.append(time.perf_counter() - wall)
    if self.navd.job is not None:
      self.navd.job.result()  # parse documents synchronously, so a replay is the same every run

  def close(self) -> None:
    self.navd.close()
    self.params._finalizer()  # wait for the asynchronous Params writes before the prefix goes


def onroad_inputs(t: float, car_state) -> list:
  """The harness's own messages each tick: onroad, and latActive = vEgo > 0.3 in place of the logged carControl."""
  v = car_state.vEgo if car_state is not None else 0.
  return [event('deviceState', t, started=True), event('carControl', t, latActive=v > LAT_ACTIVE_V)]


# The reference and the R3 numbers

@dataclass(frozen=True)
class RefFix:
  t: float  # drive time the fix describes (logMonoTime less the receiver latency)
  s: float  # m along the route, projected near the previous fix
  lateral: float  # m from the route
  accuracy: float
  speed: float  # m/s, the fix's own


def project(doc: RouteDoc, lat: float, lon: float, near: float | None) -> tuple[float, float]:
  """(s, lateral) of a point on the route, searching REF_BACK_M behind to REF_AHEAD_M ahead of `near` (or everywhere)."""
  idx = np.arange(len(doc.path) - 1)
  if near is not None:
    keep = (doc.path_s[1:] >= near - REF_BACK_M) & (doc.path_s[:-1] <= near + REF_AHEAD_M)
    idx = idx[keep] if keep.any() else idx
  local = local_meters(doc.path, (lon, lat))
  i, along, lateral = nearest_segment(local[idx], local[idx + 1], np.zeros(2))
  k = int(idx[i])
  return float(doc.path_s[k] + along * (doc.path_s[k + 1] - doc.path_s[k])), float(lateral)


def reference(doc: RouteDoc, fixes: Iterable[tuple[float, float, float, float, float]]) -> list[RefFix]:
  """Raw fixes (drive time described, lat, lon, accuracy, speed) projected onto the route in order, each near the last one."""
  out: list[RefFix] = []
  near = None
  for t, lat, lon, accuracy, speed in fixes:
    if accuracy > TRUSTED_ACCURACY:
      continue
    s, lateral = project(doc, lat, lon, near)
    out.append(RefFix(t, s, lateral, accuracy, speed))
    near = s if lateral <= REF_LATERAL_M else near
  return out


def ref_at(ref: Sequence[RefFix], t: float, consistent: bool = True) -> float | None:
  """The reference s at drive time t: interpolated between the two fixes around t when both are on the route and close in
  time, and (consistent) when their projections differ by the distance driven between them within REF_JUMP_M."""
  k = int(np.searchsorted([r.t for r in ref], t))
  if k == 0 or k >= len(ref):
    return None
  a, b = ref[k - 1], ref[k]
  if b.t - a.t > REF_GAP_S or max(a.lateral, b.lateral) > REF_LATERAL_M:
    return None
  if consistent and abs((b.s - a.s) - 0.5 * (a.speed + b.speed) * (b.t - a.t)) > REF_JUMP_M:
    return None
  return a.s + (t - a.t) / (b.t - a.t) * (b.s - a.s)


@dataclass(frozen=True)
class Odo:
  t: np.ndarray  # drive time of each carState
  m: np.ndarray  # m driven by then (vEgo, trapezoidal)

  @staticmethod
  def build(samples: Sequence[tuple[float, float]]) -> 'Odo':
    if not samples:
      return Odo(np.zeros(1), np.zeros(1))
    t = np.array([x[0] for x in samples])
    v = np.maximum(np.array([x[1] for x in samples]), 0.)
    return Odo(t, np.concatenate(([0.], np.cumsum(0.5 * (v[1:] + v[:-1]) * np.diff(t)))))

  def at(self, t: float) -> float:
    return float(np.interp(t, self.t, self.m))


class Truth:
  """The true distance to one vertex: the raw-fix reference until TRUTH_ODO_M before it, then odometry from the first fix
  inside that distance."""

  def __init__(self, ref: Sequence[RefFix], odo: Odo, s_vertex: float) -> None:
    self.ref, self.odo, self.s_vertex = ref, odo, s_vertex
    self.anchor = next((r for r in ref if r.lateral <= REF_LATERAL_M and 0. <= s_vertex - r.s <= TRUTH_ODO_M), None)

  def d(self, t: float) -> float | None:
    a = self.anchor
    if a is not None and t >= a.t:
      return (self.s_vertex - a.s) - (self.odo.at(t) - self.odo.at(a.t))
    s = ref_at(self.ref, t)
    return None if s is None else self.s_vertex - s


@dataclass
class Tick:
  t: float  # drive time
  v: float
  s: float | None
  s_std: float | None
  gps: str
  trusted: bool
  off_route: str | None
  link: str
  request: tuple[int, str | None, float] | None  # (seq, reason, drive time opened)
  fault: bool
  fix_age: float | None  # s since the newest trusted raw fix arrived
  residual: float = 0.  # Progress.residual (P-1): the tracker puts the car at s + residual, with std s_std less |residual|


def percentiles(values: Sequence[float], digits: int = 2) -> dict:
  if not len(values):
    return {'n': 0}
  a = np.abs(np.asarray(values, dtype=float))
  return {'n': len(a), 'p50': round(float(np.percentile(a, 50)), digits), 'p95': round(float(np.percentile(a, 95)), digits),
          'max': round(float(a.max()), digits), 'mean_signed': round(float(np.mean(values)), digits)}


def along_errors(ticks: Sequence[Tick], ref: Sequence[RefFix], until: float, consistent: bool = True) -> list[tuple[float, float, float]]:
  """(t, navd's s, error) at every tick before `until` with an s and a reference."""
  out = []
  for k in ticks:
    if k.t >= until or k.s is None:
      continue
    s_ref = ref_at(ref, k.t, consistent)
    if s_ref is not None:
      out.append((k.t, k.s, k.s - s_ref))
  return out


def turn_truths(maneuvers: Sequence[Maneuver], ref: Sequence[RefFix], odo: Odo) -> list[tuple[Maneuver, Truth]]:
  """Each turn of the route with its true distance (Truth): the corners the along metric leaves out."""
  return [(m, Truth(ref, odo, m.s)) for m in maneuvers if m.kind == 'turn']


def corner_of(t: float, s: float, truths: Sequence[tuple[Maneuver, Truth]]) -> Maneuver | None:
  """The turn whose corner window holds drive time t: true d from CORNER_BEFORE_M before the vertex to CORNER_AFTER_M past
  it. Membership is decided by the truth, never by navd's s (which only skips the lookup far from every vertex)."""
  for m, truth in truths:
    if abs(m.s - s) > CORNER_NEAR_M:
      continue
    d = truth.d(t)
    if d is not None and -CORNER_AFTER_M <= d <= CORNER_BEFORE_M:
      return m
  return None


def along_outside_turns(errors: Sequence[tuple[float, float, float]], truths: Sequence[tuple[Maneuver, Truth]]) -> list[float]:
  """along_errors less the ticks inside a turn's corner window (corner_of)."""
  return [e for t, s, e in errors if corner_of(t, s, truths) is None]


def turn_windows(errors: Sequence[tuple[float, float, float]], ticks: Sequence[Tick], truths: Sequence[tuple[Maneuver, Truth]],
                 until: float) -> list[dict]:
  """Per turn, what the along metric leaves out (information):
  - excluded: the along errors (against the raw-fix reference, as the old metric counts them) of the ticks in its window;
  - approach: navd's d against the true d (odometry) over the window's part before the vertex, true d 0..CORNER_BEFORE_M,
    as the crossing error measures it.
  Past the vertex odometry is not the route's s: a curb-side car cuts the corner, so its path is shorter than the route's
  polyline by about 2 x its offset x tan(theta / 2) plus the radius cut (10-15 m at a 90 deg right from the curb lane), and
  navd's s rightly runs ahead of it. That part has no truth here."""
  rows = []
  for m, truth in truths:
    excluded = [e for t, s, e in errors if abs(m.s - s) <= CORNER_NEAR_M and
                (d := truth.d(t)) is not None and -CORNER_AFTER_M <= d <= CORNER_BEFORE_M]
    approach = []
    for k in ticks:
      if k.t >= until or k.s is None or abs(m.s - k.s) > CORNER_NEAR_M:
        continue
      d = truth.d(k.t)
      if d is not None and 0. <= d <= CORNER_BEFORE_M:
        approach.append((m.s - k.s) - d)
    rows.append({'step': m.step, 'side': m.side, 's': round(m.s, 1), 'excluded': percentiles(excluded, ALONG_DIGITS),
                 'approach_vs_odometry': percentiles(approach, ALONG_DIGITS)})
  return rows


def crossing(ticks: Sequence[Tick], ref: Sequence[RefFix], odo: Odo, maneuvers: Sequence[Maneuver], until: float) -> dict:
  """The crossing error: navd's d minus the true d (Truth) over the APPROACH_M before each turn or keep vertex the drive
  reaches (where the executor's triggers and deadline fall), pooled, with its worst tick in the last TRUTH_ODO_M. The
  criterion is on navd's published s (unchanged). Since P-1 the executor places a maneuver before commit at s + residual,
  the tracker's estimate; that error is reported beside it (error_estimate, pooled_estimate) as information."""
  rows, pooled, pooled_est = [], [], []
  for m in maneuvers:
    if m.kind not in ('turn', 'keep'):
      continue
    truth = Truth(ref, odo, m.s)
    near = []
    for k in ticks:
      if k.t >= until or k.s is None:
        continue
      d = truth.d(k.t)
      if d is not None and 0. <= d <= APPROACH_M:
        near.append((d, k.t, (m.s - k.s) - d, (m.s - k.s - k.residual) - d, k.residual))
    worst = max((x for x in near if x[0] <= TRUTH_ODO_M), key=lambda x: abs(x[2]), default=None)
    pooled += [x[2] for x in near]
    pooled_est += [x[3] for x in near]
    rows.append({'step': m.step, 'kind': m.kind, 'side': m.side, 's': round(m.s, 1), 'error': percentiles([x[2] for x in near]),
                 'worst_last_30m': None if worst is None else {'d_true': round(worst[0], 2), 't': round(worst[1], 2),
                                                               'error': round(worst[2], 2)},
                 's_jump': s_jump(ticks, m.s, until),
                 'error_estimate': percentiles([x[3] for x in near]),
                 'residual_max': round(max((abs(x[4]) for x in near), default=0.), 2)})
  return {'maneuvers': rows, 'pooled': percentiles(pooled), 'pooled_estimate': percentiles(pooled_est)}


def s_jump(ticks: Sequence[Tick], s_vertex: float, until: float) -> dict | None:
  """The largest one-tick change in navd's s beyond the distance driven, from TRUTH_ODO_M before the vertex."""
  best = None
  for a, b in itertools.pairwise(ticks):
    if b.t >= until or a.s is None or b.s is None or not 0. <= s_vertex - a.s <= TRUTH_ODO_M:
      continue
    jump = (b.s - a.s) - b.v * (b.t - a.t)
    if best is None or abs(jump) > abs(best['jump']):
      best = {'t': round(b.t, 2), 'd_before': round(s_vertex - a.s, 2), 'd_after': round(s_vertex - b.s, 2), 'jump': round(jump, 2)}
  return best


def window_centres(maneuvers: list[Maneuver], ticks: Sequence[Tick], profile: tuning.Profile, until: float) -> list[dict]:
  """s_std at the tick where each maneuver's pulse window is centred (Executor._window_centre, the executor's own rule),
  and whether the position gate (s_std over position.gate_std_m) would skip it there. Only ticks before `until` count: after
  the drive leaves the route navd's s is dead reckoning along a road the car is not on. Since P-1 the executor gates on the
  estimate's std, s_std less |residual| (est_std, gate_would_skip_estimate); the published s_std is kept beside it."""
  ex = Executor(maneuvers, profile, Counters())
  rows = []
  for track in ex.tracks:
    if track.m.kind not in ('turn', 'keep'):
      continue
    hit = next((k for k in ticks if k.t < until and k.s is not None and k.s_std is not None and math.isfinite(k.s_std) and
                track.m.s - k.s <= ex._window_centre(track, k.v)), None)
    if hit is None or hit.s - track.m.s > APPROACH_M:
      rows.append({'step': track.m.step, 'kind': track.m.kind, 'side': track.m.side, 'reached': False})
      continue
    est = hit.s_std - abs(hit.residual)
    rows.append({'step': track.m.step, 'kind': track.m.kind, 'side': track.m.side, 'reached': True, 't': round(hit.t, 2),
                 'centre_m': round(ex._window_centre(track, hit.v), 1), 's_std': round(hit.s_std, 2),
                 'gate_would_skip': hit.s_std > profile.position.gate_std_m,
                 'est_std': round(est, 2), 'gate_would_skip_estimate': est > profile.position.gate_std_m})
  return rows


def requests(ticks: Sequence[Tick]) -> list[dict]:
  seen, out = set(), []
  for k in ticks:
    if k.request is not None and k.request[0] not in seen:
      seen.add(k.request[0])
      out.append({'seq': k.request[0], 'reason': k.request[1], 't': round(k.request[2], 2)})
  return out


def verdicts(result: dict, departure: float, until: float) -> dict[str, dict]:
  """The plan's R3 pass criteria, each {pass, measured}."""
  pooled = result['crossing']['pooled']
  reqs = result['requests']
  early = [r for r in reqs if r['t'] < until]
  after = [r for r in reqs if departure <= r['t'] <= departure + REQUEST_WITHIN_S]
  centres = [r for r in result['window_centres'] if r['reached']]
  share = sum(r['gate_would_skip'] for r in centres) / len(centres) if centres else None
  share_est = sum(r.get('gate_would_skip_estimate', r['gate_would_skip']) for r in centres) / len(centres) if centres else None
  return {
    'crossing_error_p95': {'pass': pooled['n'] > 0 and pooled['p95'] <= CROSSING_P95_M, 'measured': pooled},
    'reroute_after_departure': {'pass': bool(after) and not early, 'measured': {'requests': reqs, 'departure': departure}},
    'never_ok_on_old_fix': {'pass': result['ok_on_old_fix'] == 0, 'measured': {'ticks': result['ok_on_old_fix'],
                                                                                'longest_fix_gap_s': result['longest_fix_gap_s']}},
    'no_faults': {'pass': result['faults'] == 0, 'measured': result['faults']},
    'gate_share_recorded': {'pass': share is not None, 'measured': {'share': share, 'target': GATE_SHARE_TARGET,
                                                                     'meets_target': share is not None and share < GATE_SHARE_TARGET,
                                                                     'share_estimate': share_est}},
    'cpu_under_5pct': {'pass': result['timing'].get('core_share_at_20hz', 1.) < 0.05, 'measured': result['timing']},
  }


# The replay

@dataclass
class Options:
  fused: bool = True
  drop: tuple[float, float] | None = None  # drive-time window in which every raw fix is dropped (a GPS outage)
  until: float = math.inf  # drive time at which the replay stops


@dataclass
class Replay:
  ticks: list[Tick]
  ref: list[RefFix]
  odo: Odo
  timing: Timing


def follow(messages: Iterable, doc: dict, t0_ns: int, opts: Options) -> Replay:
  """navd (no executor) over a time-ordered logged message stream, at 20 Hz on the log's clock: its ticks, the raw fix
  reference, the logged odometry and navd's tick timing. Runs inside the caller's OpenpilotPrefix."""
  parsed = parse(doc)
  if not isinstance(parsed, RouteDoc):
    raise ValueError(f'the document does not parse as a route: {parsed}')
  feed = Feed(messages)
  if feed.done:
    raise ValueError('no logged messages')
  from openpilot.common.params import Params
  rig = NavRig(Params())
  fuser = Fuser() if opts.fused else None
  t = feed.next_ns * 1e-9
  rig.send_route(doc, t)
  ticks: list[Tick] = []
  raw: list[tuple[float, float, float, float, float]] = []
  speeds: list[tuple[float, float]] = []
  car_state, last_fix = None, None
  try:
    while not feed.done and (t - t0_ns * 1e-9) < opts.until:
      msgs = []
      for m in feed.until(int(t * 1e9)):
        which = m.which()
        drive_t = m.logMonoTime * 1e-9 - t0_ns * 1e-9
        if which == EXTERNAL and opts.drop is not None and opts.drop[0] <= drive_t < opts.drop[1]:
          continue  # the outage: neither navd nor the fuser sees the fix
        if which == EXTERNAL and m.gpsLocationExternal.hasFix:
          g = m.gpsLocationExternal
          raw.append((drive_t - LATENCY, g.latitude, g.longitude, g.horizontalAccuracy, g.speed))
          if g.horizontalAccuracy <= TRUSTED_ACCURACY:
            last_fix = t
        if which == 'carState':
          car_state = m.carState
          speeds.append((drive_t, car_state.vEgo))
        if fuser is not None and (fused := fuser.feed(m)) is not None:
          msgs.append(fused)
        if which not in ('extrinsicsCalibration', 'carControl', 'deviceState'):
          msgs.append(m)
      rig.tick(t, [*newest(msgs).values(), *onroad_inputs(t, car_state)])
      ticks.append(_tick(rig, t, t0_ns, car_state, last_fix))
      t += DT
  finally:
    rig.close()
  return Replay(ticks, reference(parsed, sorted(raw)), Odo.build(speeds), rig.timing)


def _tick(rig: NavRig, t: float, t0_ns: int, car_state, last_fix: float | None) -> Tick:
  navd = rig.navd
  p, req = navd.progress, navd.link.request
  intent = rig.pm.last(navd_module.TP_INTENT)
  t0 = t0_ns * 1e-9
  return Tick(t - t0, car_state.vEgo if car_state is not None else 0., None if p is None else p.s, None if p is None else p.s_std,
              p.gps_state if p is not None else 'none', p is not None and p.trusted, None if p is None else p.off_route,
              navd.link.state, None if req is None else (req.seq, req.reason, req.since - t0),
              intent is not None and intent.customReserved19.fault, None if last_fix is None else t - last_fix,
              0. if p is None else float(getattr(p, 'residual', 0.)))


def summarize(replay: Replay, doc: dict, opts: Options, departure: float = DEPARTURE_S, until: float = UNTIL_S) -> dict:
  parsed = parse(doc)
  assert isinstance(parsed, RouteDoc)
  maneuvers = derive(parsed)
  ticks, ref = replay.ticks, replay.ref
  gaps = np.diff([r.t for r in ref]) if len(ref) > 1 else np.array([0.])
  along = along_errors(ticks, ref, until)
  truths = turn_truths(maneuvers, ref, replay.odo)
  result = {
    'doc': parsed.id, 'fused': opts.fused, 'drop': opts.drop, 'ticks': len(ticks),
    'along_error_all': percentiles([e for _, _, e in along]),  # the stage 2 metric, unchanged (2 decimals)
    'along_error_all_4dp': percentiles([e for _, _, e in along], ALONG_DIGITS),  # the same, to 4 decimals
    'along_error_outside_turns': percentiles(along_outside_turns(along, truths), ALONG_DIGITS),
    'along_turn_windows': turn_windows(along, ticks, truths, until),
    'crossing': crossing(ticks, ref, replay.odo, maneuvers, until),
    'requests': requests(ticks),
    'off_route_first_t': next((round(k.t, 2) for k in ticks if k.off_route), None),
    'ok_on_old_fix': sum(k.gps == 'ok' and (k.fix_age is None or k.fix_age > FIX_TIMEOUT + DT) for k in ticks),
    'longest_fix_gap_s': round(float(gaps.max()), 2),
    'faults': sum(k.fault for k in ticks),
    'window_centres': window_centres(maneuvers, ticks, tuning.load(tuning.PROVISIONAL), departure),
    'gps_states': {s: sum(k.gps == s for k in ticks) for s in sorted({k.gps for k in ticks})},
    'timing': replay.timing.summary(),
  }
  result['verdicts'] = verdicts(result, departure, until)
  return result


def report(result: dict, out=None) -> None:
  out = out if out is not None else sys.stdout
  mode = 'fused (gps_fuser in process)' if result['fused'] else 'raw gpsLocationExternal only'
  print(f"R3 follower, {mode}, doc {result['doc']}, {result['ticks']} ticks" + (f", GPS dropped {result['drop']}" if result['drop'] else ''),
        file=out)
  print(f"  along-route error vs raw fixes, all ticks before {UNTIL_S:.0f} s (old metric): {result['along_error_all']}", file=out)
  print(f"    the same to {ALONG_DIGITS} decimals: {result['along_error_all_4dp']}", file=out)
  window = f"{CORNER_BEFORE_M:.0f} m before to {CORNER_AFTER_M:.0f} m past each turn vertex by the true d"
  print(f"  along-route error outside the turn corners, {window} (new metric): {result['along_error_outside_turns']}", file=out)
  for row in result['along_turn_windows']:
    approach = f"approach part, navd d - odometry d {row['approach_vs_odometry']}"
    print(f"    left out, step {row['step']} turn {row['side']}: along error {row['excluded']}; {approach}", file=out)
  for row in result['crossing']['maneuvers']:
    worst = f"worst in the last {TRUTH_ODO_M:.0f} m {row['worst_last_30m']}"
    print(f"  step {row['step']} {row['kind']} {row['side']}: last {APPROACH_M:.0f} m {row['error']}, {worst}, s jump {row['s_jump']}",
          file=out)
    print(f"    on the estimate s + residual (information): {row['error_estimate']}, residual max {row['residual_max']}", file=out)
  print(f"  crossing error pooled {result['crossing']['pooled']}; on the estimate {result['crossing']['pooled_estimate']}", file=out)
  for row in result['window_centres']:
    if row['reached']:
      published = f"s_std {row['s_std']} m at {row['centre_m']} m (t {row['t']}), gate would skip: {row['gate_would_skip']}"
      estimate = f"estimate std {row['est_std']}, would skip: {row['gate_would_skip_estimate']}"
      print(f"  window centre step {row['step']} {row['kind']} {row['side']}: {published}; {estimate}", file=out)
    else:
      print(f"  window centre step {row['step']} {row['kind']} {row['side']}: not reached", file=out)
  print(f"  requests {result['requests']}; off route first at {result['off_route_first_t']}; gps states {result['gps_states']}",
        file=out)
  print(f"  timing {result['timing']}", file=out)
  for name, v in result['verdicts'].items():
    print(f"  {'PASS' if v['pass'] else 'FAIL'} {name}", file=out)


def main(argv: Sequence[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
  ap.add_argument('--route', required=True, help="'<dongle>/<log>' with --segments, or one segment '<dongle>/<log>/<n>'")
  ap.add_argument('--segments', help="e.g. 0-15")
  ap.add_argument('--doc', type=Path, required=True)
  ap.add_argument('--raw', action='store_true', help='leave gps_fuser out: navd reads gpsLocationExternal only')
  ap.add_argument('--drop', help='drop every raw fix in this drive-time window, e.g. 300:310 (a GPS outage)')
  ap.add_argument('--out', type=Path, help='directory for r3.json')
  args = ap.parse_args(argv)
  offline.enable()
  names = segment_names(args.route, args.segments)
  doc = json.loads(args.doc.read_text())
  drop = tuple(float(x) for x in args.drop.split(':')) if args.drop else None
  opts = Options(fused=not args.raw, drop=drop)  # type: ignore[arg-type]
  t0 = drive_t0(args.route)
  with OpenpilotPrefix('tp_replay_follow'):
    replay = follow(stream(names, LOGGED), doc, t0, opts)
  result = summarize(replay, doc, opts)
  result['segments'] = names
  report(result)
  if args.out is not None:
    args.out.mkdir(parents=True, exist_ok=True)
    name = 'r3' + ('_raw' if args.raw else '') + (f"_drop{args.drop.replace(':', '-')}" if args.drop else '') + '.json'
    (args.out / name).write_text(json.dumps(result, indent=1, default=float) + '\n')
    print(f"  wrote {args.out / name}")
  return 0 if all(v['pass'] for v in result['verdicts'].values()) else 1


if __name__ == '__main__':
  sys.exit(main())
