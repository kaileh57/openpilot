"""Where the car is along the route (plan 5.1): update(sm, t) -> Progress(s, s_std, lateral, heading_err, gps_state, ...).

Sources. sunnypilot's fuser publishes gpsLocationSP at 20 Hz (gps_fuser.py): latency-compensated and dead-reckoned
between fixes. It is a fix only while `fused` and `gpsOK`; otherwise it carries the raw fix uncompensated, or its own
dead reckoning, and the raw services are read instead. Each raw fix is used once, keyed by its logMonoTime, whichever
message carries it: a fused message carries the newest raw fix published before it. A raw fix is moved forward by the
receiver latency the fuser uses. Freshness comes only from recv_time on navd's clock, never from SubMaster's alive or
freq_ok, which SIMULATION fakes (v1 lesson).

Filter. A 1-D state s (m along the route path) advances by vEgo every frame. Its standard deviation grows with the distance
driven and with every bend the route makes, because the car's path through a corner is shorter than the route's line through
the vertex. A trusted fix (horizontal accuracy 25 m or less) is projected only onto the route between s - W and s + W,
W = max(30 m, 3 s_std). A fix that returns after dead reckoning therefore lands near the prediction, and a correction behind
the prediction reduces s; route.RouteTracker.project() can do neither, because its window follows its own monotonic
progress. A Mahalanobis gate refuses jumps, allowing for any bend between the prediction and the fix, and a refused fix
counts as no fix. A correction never takes s_std below the fix's own accuracy (at least 1.5 m), because successive fixes
are not independent, and never raises it.

Off route (plan 3.6): trusted fixes more than 30 m from the route window for 3 s, or less than 30 m of progress over 60 m
of travel. Until a fix first lies within 30 m of the route, the reach is parse()'s near-the-car rule instead
(max(50 m, 10 s x v)) and progress is not checked, so a car parked beside the route's start can load it and drive onto it.
The cause latches until navd starts a new route.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from openpilot.selfdrive.navigation.route import local_meters, nearest_segment
from openpilot.sunnypilot.selfdrive.locationd.gps_fuser import GPS_LATENCY
from openpilot.turnpilot.nav.route_doc import NEAR_CAR_MIN, NEAR_CAR_SECONDS, RouteDoc

FUSED = 'gpsLocationSP'
RAW = ('gpsLocationExternal', 'gpsLocation')
SERVICES = (FUSED, *RAW)  # navd subscribes to these and carState

OK, DEAD_RECKONING, LOST = 'ok', 'deadReckoning', 'lost'  # intent GpsState names; status progress.gps
GPS_STATES = (OK, DEAD_RECKONING, LOST)
LATERAL, NO_PROGRESS = 'lateral', 'noProgress'  # off-route causes

TRUSTED_ACCURACY = 25.  # m: a fix with a larger horizontal accuracy is ignored
FIX_TIMEOUT = 2.  # s: without a trusted fix this long, gps is deadReckoning (and navInstruction invalid)
DR_MAX_DISTANCE = 480.  # m without a correction before gps is lost (v1's bound)
DR_MAX_TIME = 120.  # s
WINDOW_MIN = 30.  # m each side of s searched for a fix's projection
WINDOW_STDS = 3.  # or this many s_std, whichever is wider
GATE_STDS = 3.  # Mahalanobis gate on the along-route innovation
ACCURACY_FLOOR = 1.5  # m: fix std at least this (route geometry against the driven lane, receiver bias)
ODOMETRY_DRIFT = 0.05  # s_std grows by this share of the distance driven (vEgo scale, path against route length)
CORNER_DRIFT = 5.  # m of s_std per rad the route turns: a corner cut short, a slip lane, a lane offset through a bend
BEND_CHORD = 5.  # m: the route's bends are measured between chords this long, so a short jog in a polyline is no corner
TIME_VARIANCE = 0.01  # m^2/s added however the car moves
INITIAL_STD = 50.  # m around a known start
CAR_STATE_TIMEOUT = 0.5  # s: an older vEgo is not integrated
HEADING_SPEED_MIN = 3.  # m/s: below this a fix's bearing is not trusted
OFF_ROUTE_LATERAL = 30.  # m
OFF_ROUTE_SECONDS = 3.
NO_PROGRESS_TRAVEL = 60.  # m of odometry
NO_PROGRESS_MIN = 30.  # m of route progress expected over that travel


@dataclass(frozen=True)
class Progress:
  s: float  # m along the route path
  s_std: float  # m; inf before the first fix when the start is unknown
  lateral: float | None  # m right of the route window at the newest trusted fix under 2 s old; None without one. Past
                         # the window's ends it is the distance to the nearer end.
  heading_err: float | None  # deg, that fix's bearing minus the route's, right positive; None without one or under 3 m/s
  gps_state: str  # OK: a trusted fix in the last 2 s; else DEAD_RECKONING, or LOST 480 m or 120 s after the last correction
  trusted: bool  # a trusted fix corrected s in the last 2 s: navInstruction.valid
  off_route: str | None = None  # LATERAL or NO_PROGRESS once the car has left the route (latched); None on it


@dataclass(frozen=True)
class Fix:
  key: int  # logMonoTime of the raw fix
  recv: float  # recv_time of the raw fix: its age decides gps ok
  t: float  # time on navd's clock that the position describes
  lat: float
  lon: float
  accuracy: float  # m
  bearing: float  # deg


def _raw_accuracy(gps) -> float:
  """horizontalAccuracy; the qcom receiver reports none, and the fuser then uses sqrt(3) x verticalAccuracy."""
  return gps.horizontalAccuracy if gps.horizontalAccuracy > 0 else math.sqrt(3) * gps.verticalAccuracy


def _sane(gps, accuracy: float) -> bool:
  return (gps.hasFix and math.isfinite(gps.latitude) and math.isfinite(gps.longitude) and abs(gps.latitude) <= 90 and
          abs(gps.longitude) <= 180 and math.isfinite(accuracy) and accuracy > 0)


def newest_fix(sm) -> Fix | None:
  """The newest raw fix, through the fused message when that already carries it."""
  raw = [s for s in RAW if sm.seen[s] and _sane(sm[s], _raw_accuracy(sm[s]))]
  if not raw:
    return None
  service = max(raw, key=lambda s: sm.logMonoTime[s])
  key, recv = sm.logMonoTime[service], sm.recv_time[service]
  fused = sm[FUSED]
  if (sm.seen[FUSED] and fused.fused and fused.gpsOK and _sane(fused, fused.horizontalAccuracy) and
      key <= sm.logMonoTime[FUSED]):
    return Fix(key, recv, sm.recv_time[FUSED], fused.latitude, fused.longitude, fused.horizontalAccuracy, fused.bearingDeg)
  gps = sm[service]
  return Fix(key, recv, recv - GPS_LATENCY[service], gps.latitude, gps.longitude, _raw_accuracy(gps), gps.bearingDeg)


def _wrap(angle: float) -> float:
  return (angle + 180.) % 360. - 180.


def route_turns(path: np.ndarray, path_s: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """(s, cumulative heading change in rad) between successive chords of about BEND_CHORD m along the route. Each change
  counts from the end of the second chord, once the bend is certainly behind."""
  s = np.linspace(0., path_s[-1], max(int(path_s[-1] // BEND_CHORD), 1) + 1)
  lon, lat = np.interp(s, path_s, path[:, 0]), np.interp(s, path_s, path[:, 1])
  east, north = np.diff(lon) * np.cos(np.radians(lat[:-1])), np.diff(lat)
  bends = np.abs((np.diff(np.arctan2(east, north)) + np.pi) % (2 * np.pi) - np.pi)
  return s[2:], np.cumsum(bends)


class Position:
  def __init__(self, doc: RouteDoc, start_s: float | None = None):
    """start_s: where the car is known to be (parse()'s projection of a pose). Without it the first fix searches the
    whole route."""
    self.path, self.path_s, self.length = doc.path, doc.path_s, doc.length
    self.bend_s, self.bends = route_turns(doc.path, doc.path_s)
    self.s = 0. if start_s is None else float(np.clip(start_s, 0., self.length))
    self.var = math.inf if start_s is None else INITIAL_STD ** 2
    self.t: float | None = None
    self.v = 0.  # m/s, the last fresh vEgo
    self.odometer = 0.  # m
    self.used = -1  # key of the newest raw fix used, applied or not
    self.fix: Fix | None = None  # the newest trusted fix
    self.lateral = 0.
    self.heading_err: float | None = None
    self.corrected_recv = -math.inf  # recv of the raw fix behind the last correction
    self.corrected_t = 0.
    self.corrected_odometer = 0.
    self.joined = False  # a fix has lain within OFF_ROUTE_LATERAL of the route
    self.far_since: float | None = None
    self.travel: deque[tuple[float, float]] = deque()  # (odometer, projection) at each correction
    self.off_route: str | None = None

  def update(self, sm, t: float) -> Progress:
    """One frame: sm carries SERVICES and carState; t is time.monotonic(), the clock of sm.recv_time. A fix received more
    than 2 s ago is never applied."""
    if self.t is None:
      self.corrected_t = t
    dt = 0. if self.t is None else max(t - self.t, 0.)
    self.t = t
    self._predict(sm, t, dt)
    fix = newest_fix(sm)
    if fix is not None and fix.key > self.used:
      self.used = fix.key
      if fix.accuracy <= TRUSTED_ACCURACY and t - fix.recv <= FIX_TIMEOUT:
        self._correct(fix, t)
    return self._progress(t)

  def _predict(self, sm, t: float, dt: float) -> None:
    fresh = sm.seen['carState'] and t - sm.recv_time['carState'] <= CAR_STATE_TIMEOUT
    if fresh:
      self.v = abs(sm['carState'].vEgo)
    move = self.v * dt if fresh else 0.
    turned = self._turned(self.s)
    self.s = min(self.s + move, self.length)
    self.odometer += move
    # a stale vEgo moves nothing, so the car may be anywhere within the last speed
    drift = (ODOMETRY_DRIFT if fresh else 1.) * self.v * dt + CORNER_DRIFT * (self._turned(self.s) - turned)
    self.var = (math.sqrt(self.var) + drift) ** 2 + TIME_VARIANCE * dt

  def _turned(self, s: float) -> float:
    """rad the route has turned before s."""
    i = int(np.searchsorted(self.bend_s, s, side='right'))
    return float(self.bends[i - 1]) if i else 0.

  def _correct(self, fix: Fix, t: float) -> None:
    self.fix = fix
    z, self.lateral, tangent = self._project(fix)
    self.heading_err = _wrap(fix.bearing - tangent) if self.v >= HEADING_SPEED_MIN else None
    reach = OFF_ROUTE_LATERAL if self.joined else max(NEAR_CAR_MIN, NEAR_CAR_SECONDS * self.v)
    if abs(self.lateral) > reach:
      if self.far_since is None:
        self.far_since = fix.t
      if fix.t - self.far_since >= OFF_ROUTE_SECONDS:
        self.off_route = self.off_route or LATERAL
      return
    self.far_since = None
    age = max(t - fix.t, 0.)
    z = min(z + self.v * age, self.length)
    r = max(fix.accuracy, ACCURACY_FLOOR) ** 2 + (ODOMETRY_DRIFT * self.v * age) ** 2
    if math.isinf(self.var):
      self.s, self.var = z, r
    else:
      # a fix past a bend the prediction has not reached yet may show the corner cut short
      prior = (math.sqrt(self.var) + CORNER_DRIFT * abs(self._turned(z) - self._turned(self.s))) ** 2
      innovation, total = z - self.s, prior + r
      if innovation ** 2 > GATE_STDS ** 2 * total:
        return
      gain = prior / total
      self.s += gain * innovation
      self.var = min(prior, max(prior * (1. - gain), r))
    self.corrected_recv, self.corrected_t, self.corrected_odometer = fix.recv, t, self.odometer
    self.joined = self.joined or abs(self.lateral) <= OFF_ROUTE_LATERAL
    if self.joined:
      self._check_progress(z)

  def _project(self, fix: Fix) -> tuple[float, float, float]:
    """(s, lateral right positive, route bearing) of the fix's nearest spot on the route within the window."""
    half = WINDOW_STDS * math.sqrt(self.var)
    lo, hi = (0., self.length) if math.isinf(half) else (max(self.s - max(WINDOW_MIN, half), 0.),
                                                          min(self.s + max(WINDOW_MIN, half), self.length))
    inside = (self.path_s > lo) & (self.path_s < hi)
    s = np.r_[lo, self.path_s[inside], hi]
    points = np.column_stack([np.interp(s, self.path_s, self.path[:, 0]), np.interp(s, self.path_s, self.path[:, 1])])
    local = local_meters(points, (fix.lon, fix.lat))  # the fix at the origin
    i, along, distance = nearest_segment(local[:-1], local[1:], np.zeros(2))
    east, north = local[i + 1] - local[i]
    spot = local[i] + along * np.array([east, north])
    left = north * spot[0] - east * spot[1] > 0  # the fix (the origin) lies left of the segment's direction
    return float(s[i] + along * (s[i + 1] - s[i])), -distance if left else distance, math.degrees(math.atan2(east, north))

  def _check_progress(self, z: float) -> None:
    self.travel.append((self.odometer, z))
    while len(self.travel) > 1 and self.travel[1][0] <= self.odometer - NO_PROGRESS_TRAVEL:
      self.travel.popleft()
    odometer, start = self.travel[0]
    if self.odometer - odometer >= NO_PROGRESS_TRAVEL and z - start < NO_PROGRESS_MIN:
      self.off_route = self.off_route or NO_PROGRESS

  def _progress(self, t: float) -> Progress:
    fresh = self.fix is not None and t - self.fix.recv <= FIX_TIMEOUT
    if fresh:
      gps_state = OK
    elif t - self.corrected_t > DR_MAX_TIME or self.odometer - self.corrected_odometer > DR_MAX_DISTANCE:
      gps_state = LOST
    else:
      gps_state = DEAD_RECKONING
    return Progress(s=self.s, s_std=math.sqrt(self.var), lateral=self.lateral if fresh else None,
                    heading_err=self.heading_err if fresh and self.v >= HEADING_SPEED_MIN else None, gps_state=gps_state,
                    trusted=t - self.corrected_recv <= FIX_TIMEOUT, off_route=self.off_route)
