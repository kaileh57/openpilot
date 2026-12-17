"""Where the car is along the route (plan 5.1): update(sm, t) -> Progress(s, s_std, lateral, heading_err, gps_state, ...).

Sources. sunnypilot's fuser publishes gpsLocationSP at 20 Hz (gps_fuser.py): latency-compensated and dead-reckoned
between fixes. It is a fix only while `fused` and `gpsOK`; otherwise it carries the raw fix uncompensated, or its own
dead reckoning, and the raw services are read instead. Each raw fix is used once, keyed by its logMonoTime, whichever
message carries it: a fused message carries the newest raw fix published before it. A raw fix is moved forward by the
receiver latency the fuser uses. Freshness comes only from recv_time on navd's clock, never from SubMaster's alive or
freq_ok, which SIMULATION fakes (v1 lesson).

Filter. A 1-D state s (m along the route path) advances by vEgo every frame. Its standard deviation grows with the distance
driven. A trusted fix (horizontal accuracy 25 m or less) is projected only onto the route within W of the predicted
position, W = max(30 m, 3 x its std and bend term). A fix that returns after dead reckoning therefore lands near the
prediction, and a correction behind the prediction reduces s; route.RouteTracker.project() can do neither, because its
window follows its own monotonic progress. A Mahalanobis gate refuses jumps, and a refused fix counts as no fix. A
correction never takes the filter's std below the fix's own accuracy (at least 1.5 m), because successive fixes are not
independent, and never raises it.

Heading. A fix taken while the car heads phi off the route segment it projects onto lags the car: the projection advances at
v cos(phi) while the car advances at v. In the swing toward a turn (45 deg or more within CORNER_REACH ahead) that lag
reaches about a metre before the vertex. There the tracker integrates vEgo x (1 - cos phi) and adds it back to each fix, so
the swing cannot hold s back. phi is the newest fix's, at 3 m/s or more, or from 1 m/s when its bearing is good to 5 deg
(the fuser holds its heading by gyro at a slow turn-in); without one the lag built so far is kept. Elsewhere a fix is its
plain projection.

Corners. Through a turn s is the car's own progress, carried by odometry: the distance left to a vertex is what the car
still drives before it. A car cutting a turn on the inside projects onto the next leg once it crosses the corner's bisector
(at a curb-side right about 6 m before the vertex, and up to 2 |lateral| tan(theta / 2) ahead of its own progress: 13 m at
the demo's on-ramp). While the prediction has not reached the turn and knows the car's progress better than that cut, such
a fix moves nothing; it agrees if the cut explains it, so gps and trusted stay up. With a wider prediction (after dead
reckoning) it is a measurement whose std includes the cut. Past the vertex the route turns out shorter than the car's path,
by about the cut (longer on the outside of a turn). Within CORNER_REACH after a turn every correction is slewed into s at
no more than CATCHUP_RATE m per m driven, and one behind the car holds s rather than reversing it, so s stays continuous; a
fix that does not agree with the prediction within one std is that difference and is weighed against the corner's
allowance. Each bend the prediction passes since the last correction (CORNER_DRIFT per rad) widens the window and gate for
the next fix, which also weighs more after it. The published s_std carries
that bend term in proportion to the time since the last correction over 2 s, so a bend cannot spike s_std for the frame
before the next fix but shows in full in dead reckoning. While a correction is being slewed in, s_std includes what is
left of it, and Progress.residual gives it: the tracker puts the car at s + residual, and a turn just after a turn is placed
from there, with s_std less |residual| (P-1).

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
from openpilot.turnpilot.nav.maneuvers import MANUAL_ANGLE, TURN_ANGLE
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
CORNER_REACH = 30.  # m past a vertex within which a fix may still show that corner's cut
CATCHUP_RATE = 2.  # m of a corner's correction slewed into s per m driven: s advances at up to 3 x vEgo
TURN = math.radians(TURN_ANGLE)  # rad: a turn this sharp is one a car can cut, and one it swings toward
CUT_ANGLE = math.radians(MANUAL_ANGLE)  # rad: a cut is reckoned for at most this turn
TIME_VARIANCE = 0.01  # m^2/s added however the car moves
INITIAL_STD = 50.  # m around a known start
CAR_STATE_TIMEOUT = 0.5  # s: an older vEgo is not integrated
HEADING_SPEED_MIN = 3.  # m/s: below this a fix's bearing is not trusted
SWING_SPEED_MIN = 1.  # m/s: from here a bearing good to SWING_BEARING_ACCURACY measures the swing toward a turn
SWING_BEARING_ACCURACY = 5.  # deg: the fuser's gyro-held heading at a slow turn-in; a raw receiver's below 3 m/s rarely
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
  heading_err: float | None  # deg, that fix's bearing minus the route's, right positive; None without one, or under 3 m/s
                             # unless the bearing is good to 5 deg from 1 m/s (the fuser's gyro-held heading, EX-11)
  gps_state: str  # OK: a trusted fix in the last 2 s; else DEAD_RECKONING, or LOST 480 m or 120 s after the last correction
  trusted: bool  # a trusted fix corrected s in the last 2 s: navInstruction.valid
  off_route: str | None = None  # LATERAL or NO_PROGRESS once the car has left the route (latched); None on it
  # m of a corner's correction still being slewed into s: the tracker puts the car at s + residual, with std s_std less
  # |residual|. s itself stays continuous (K1), and s_std, the error of s, includes the residual (P-1)
  residual: float = 0.


@dataclass(frozen=True)
class Fix:
  key: int  # logMonoTime of the raw fix
  recv: float  # recv_time of the raw fix: its age decides gps ok
  t: float  # time on navd's clock that the position describes
  lat: float
  lon: float
  accuracy: float  # m
  bearing: float  # deg
  bearing_accuracy: float = math.inf  # deg; inf when the receiver reports none


def _raw_accuracy(gps) -> float:
  """horizontalAccuracy; the qcom receiver reports none, and the fuser then uses sqrt(3) x verticalAccuracy."""
  return gps.horizontalAccuracy if gps.horizontalAccuracy > 0 else math.sqrt(3) * gps.verticalAccuracy


def _bearing_accuracy(gps) -> float:
  accuracy = gps.bearingAccuracyDeg
  return accuracy if math.isfinite(accuracy) and accuracy > 0 else math.inf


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
    return Fix(key, recv, sm.recv_time[FUSED], fused.latitude, fused.longitude, fused.horizontalAccuracy, fused.bearingDeg,
               _bearing_accuracy(fused))
  gps = sm[service]
  return Fix(key, recv, recv - GPS_LATENCY[service], gps.latitude, gps.longitude, _raw_accuracy(gps), gps.bearingDeg,
             _bearing_accuracy(gps))


def _wrap(angle: float) -> float:
  return (angle + 180.) % 360. - 180.


def route_turns(path: np.ndarray, path_s: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """(s, cumulative heading change in rad), in s order. Each change is measured between successive chords of about
  BEND_CHORD m along the route and placed at the route vertex nearest the chords' junction: the corner it belongs to."""
  s = np.linspace(0., path_s[-1], max(int(path_s[-1] // BEND_CHORD), 1) + 1)
  lon, lat = np.interp(s, path_s, path[:, 0]), np.interp(s, path_s, path[:, 1])
  east, north = np.diff(lon) * np.cos(np.radians(lat[:-1])), np.diff(lat)
  bends = np.abs((np.diff(np.arctan2(east, north)) + np.pi) % (2 * np.pi) - np.pi)
  at, vertices = s[1:-1], path_s[1:-1]
  if len(vertices):
    right = np.minimum(np.searchsorted(vertices, at), len(vertices) - 1)
    left = np.maximum(right - 1, 0)
    at = np.where(np.abs(vertices[left] - at) <= np.abs(vertices[right] - at), vertices[left], vertices[right])
  order = np.argsort(at, kind='stable')
  return at[order], np.cumsum(bends[order])


class Position:
  def __init__(self, doc: RouteDoc, start_s: float | None = None):
    """start_s: where the car is known to be (parse()'s projection of a pose). Without it the first fix searches the
    whole route."""
    self.path, self.path_s, self.length = doc.path, doc.path_s, doc.length
    self.bend_s, self.bends = route_turns(doc.path, doc.path_s)
    self.s = 0. if start_s is None else float(np.clip(start_s, 0., self.length))
    self.var = math.inf if start_s is None else INITIAL_STD ** 2
    self.bend = 0.  # m of std from the bends the prediction passed since the last correction
    self.catchup = 0.  # m of a corner's correction still to slew into s
    self.slewing = False  # corrections slew in until one agrees with the car's position within one std
    self.swing_lag = 0.  # m the projection has fallen behind the car since the swing toward the next turn began
    self.swing_phi: float | None = None  # deg, the newest fix's bearing off its route segment, where it measures the swing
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
    slew = min(max(self.catchup, -move), CATCHUP_RATE * move)  # a correction behind the car holds s, never reverses it
    self.catchup -= slew
    s = min(max(self.s + move + slew, 0.), self.length)
    self.bend += CORNER_DRIFT * abs(self._turned(s) - self._turned(self.s))
    self.s = s
    if not self._swinging(s + self.catchup):
      self.swing_lag = 0.
    elif self.swing_phi is not None and self.fix is not None and t - self.fix.recv <= FIX_TIMEOUT:
      self.swing_lag += move * (1. - math.cos(math.radians(self.swing_phi)))
    self.odometer += move
    # a stale vEgo moves nothing, so the car may be anywhere within the last speed
    drift = (ODOMETRY_DRIFT if fresh else 1.) * self.v * dt
    self.var = (math.sqrt(self.var) + drift) ** 2 + TIME_VARIANCE * dt

  def _turned(self, s: float) -> float:
    """rad the route has turned at its vertices up to s."""
    i = int(np.searchsorted(self.bend_s, s, side='right'))
    return float(self.bends[i - 1]) if i else 0.

  def _swinging(self, s: float) -> bool:
    """A turn lies within CORNER_REACH ahead of s: the car may be swinging toward it."""
    return self._turned(s + CORNER_REACH) - self._turned(s) >= TURN

  def _bearing_ok(self, fix: Fix) -> bool:
    """The fix's bearing is the car's heading: at 3 m/s or more, or from 1 m/s when it is good to 5 deg (the fuser's
    gyro-held heading). Slower, or a raw receiver's bearing at walking pace, says nothing about where the car points."""
    return self.v >= HEADING_SPEED_MIN or (self.v >= SWING_SPEED_MIN and fix.bearing_accuracy <= SWING_BEARING_ACCURACY)

  def _correct(self, fix: Fix, t: float) -> None:
    self.fix = fix
    z, self.lateral, tangent = self._project(fix)
    phi = _wrap(fix.bearing - tangent)
    self.heading_err = self.swing_phi = phi if self._bearing_ok(fix) else None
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
      self.s, self.var, self.catchup, self.slewing = z, r, 0., False
    elif not self._fuse(z, r):
      return
    self.bend = 0.
    self.corrected_recv, self.corrected_t, self.corrected_odometer = fix.recv, t, self.odometer
    self.joined = self.joined or abs(self.lateral) <= OFF_ROUTE_LATERAL
    if self.joined:
      self._check_progress(z)

  def _fuse(self, z: float, r: float) -> bool:
    """Moves s toward a fix projected at z with variance r, or sets the correction to slew in; False if the gate refuses
    it. The car's position is s plus what is still to slew in."""
    belief = self.s + self.catchup
    # rad the route turns between z and where the prediction surely is (one std short of its belief)
    ahead = self._turned(z) - self._turned(belief - math.sqrt(self.var)) if z > belief else 0.
    if ahead < TURN and self._swinging(belief):
      z += self.swing_lag  # the projection's lag in the swing toward the turn
    innovation = z - belief
    measured = r
    if ahead >= TURN:
      # past a turn the prediction has not surely reached: a car cutting it on the inside projects there too, up to `cut`
      # ahead
      cut = 2. * abs(self.lateral) * math.tan(min(ahead, CUT_ANGLE) / 2.)
      if math.sqrt(self.var) < cut:
        # the prediction knows the car's progress better than such a fix: it moves nothing, but agrees if the cut explains it
        return innovation ** 2 <= GATE_STDS ** 2 * ((math.sqrt(self.var) + self.bend + cut) ** 2 + r)
      measured = r + cut ** 2
    # rad the route turned in the last CORNER_REACH: the car's path through a corner differs from the route's
    past = self._turned(belief) - self._turned(belief - CORNER_REACH)
    agree = innovation ** 2 <= self.var + measured
    # a bend passed since the last correction may have moved the car against the route: that fix weighs more
    prior = (math.sqrt(self.var) + self.bend) ** 2
    if not self.catchup and not self.slewing and past < TURN and innovation ** 2 <= GATE_STDS ** 2 * (prior + measured):
      gain = prior / (prior + measured)
      self.s += gain * innovation
      self.var = min(self.var, max(prior * (1. - gain), r))
      return True
    if ahead > 0. and not agree:
      # the car short of a bend the prediction has not reached: it agrees if the bend could explain it
      return innovation ** 2 <= GATE_STDS ** 2 * ((math.sqrt(self.var) + self.bend + CORNER_DRIFT * ahead) ** 2 + measured)
    # Just past a turn, or while a correction is being slewed in, a correction is slewed in too, so s stays continuous. One
    # that does not agree within one std is the corner's difference (the route shorter or longer than the car's path), and
    # until a fix agrees, corrections keep slewing.
    prior = self.var if agree else (math.sqrt(self.var) + self.bend + CORNER_DRIFT * past) ** 2
    if innovation ** 2 > GATE_STDS ** 2 * (prior + measured):
      return False
    gain = prior / (prior + measured)
    self.catchup += gain * innovation
    self.slewing = not agree
    self.var = min(self.var, max(prior * (1. - gain), r))
    return True

  def _project(self, fix: Fix) -> tuple[float, float, float]:
    """(s, lateral right positive, route bearing) of the fix's nearest spot on the route within the window."""
    centre, half = self.s + self.catchup, WINDOW_STDS * (math.sqrt(self.var) + self.bend)
    lo, hi = (0., self.length) if math.isinf(half) else (max(centre - max(WINDOW_MIN, half), 0.),
                                                          min(centre + max(WINDOW_MIN, half), self.length))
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
    # a bend counts in full only once the fix that would have tested it is overdue; a slewed correction counts until it is in
    ramp = min(max(t - self.corrected_t, 0.) / FIX_TIMEOUT, 1.)
    s_std = math.sqrt(self.var) + ramp * self.bend + abs(self.catchup)
    return Progress(s=self.s, s_std=s_std, lateral=self.lateral if fresh else None,
                    heading_err=self.heading_err if fresh and self._bearing_ok(self.fix) else None, gps_state=gps_state,
                    trusted=t - self.corrected_recv <= FIX_TIMEOUT, off_route=self.off_route, residual=self.catchup)
