"""WP4: position.py on the demo route's GPS (fixtures/demo_gps.json) and on synthetic fixes (plan 5.1, 3.6).

Every test drives a real SubMaster through SubMaster.update_msgs(t, msgs) under OpenpilotPrefix, so recv_time is set by the
same code as on the car and the clock is simulated.

The fixture has the qlog fixes only (about 1 Hz). The replay synthesizes what the car's other sensors would add, all from the
fixture: vEgo is the fix speed interpolated to 20 Hz, the yaw rate for the fuser is the fix bearing's rate of change above
1 m/s, and the fuser's speedAccuracy and bearingAccuracyDeg are constants. The fused replay runs sunnypilot's GpsFuser
in-process and fills gpsLocationSP as gps_fuser.main() does.
"""
import functools
import itertools
import json
import math
import unittest
from dataclasses import dataclass
from pathlib import Path

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.navigation.route import local_meters, nearest_segment
from openpilot.sunnypilot.selfdrive.locationd.gps_fuser import GPS_LATENCY, GPS_TIMEOUT, GpsFuser
from openpilot.turnpilot.nav import tuning
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.position import (DEAD_RECKONING, DR_MAX_DISTANCE, DR_MAX_TIME, FIX_TIMEOUT, LATERAL, LOST, NO_PROGRESS,
                                              NO_PROGRESS_TRAVEL, OK, SERVICES, Position, Progress, route_turns)
from openpilot.turnpilot.nav.route_doc import RouteDoc, parse
from openpilot.turnpilot.nav.tests.test_route_doc import DEMO_OSM, app_doc, load, walk

DEMO_GPS = Path(__file__).resolve().parent / 'fixtures' / 'demo_gps.json'
CLOCK = 1000.  # s added to fixture times, so recv_time and logMonoTime start well above SubMaster's zero
DT = 0.05  # navd's onroad tick
FUSER_PHASE = DT / 2  # s: the fuser's 20 Hz loop runs this far ahead of navd's, so each fused message waits for navd's tick
EXTERNAL = 'gpsLocationExternal'
LATENCY = GPS_LATENCY[EXTERNAL]
SPEED_ACCURACY = 0.3  # m/s, synthesized: the qlog extract has no accuracies besides horizontal
BEARING_ACCURACY = 1.0  # deg, synthesized; the fuser uses a bearing only above 5 m/s
YAW_SPEED_MIN = 1.0  # m/s: below this the fix bearing is not used for the synthesized yaw rate
DEPARTURE = 855.  # s: the drive leaves the route near the destination (research: understand.json)
ON_ROUTE_UNTIL = 850.  # s: no off-route before this
APPROACH = 100.  # m before a maneuver point where fixes count toward its along-route error


def demo_route() -> RouteDoc:
  route = parse(load(DEMO_OSM))
  assert isinstance(route, RouteDoc), route
  return route


@functools.cache
def demo_fixes() -> np.ndarray:
  """Rows of t, lat, lon, speed, bearing, accuracy (the fixture's columns)."""
  doc = json.loads(DEMO_GPS.read_text())
  assert doc['columns'] == ['t', 'lat', 'lon', 'speed', 'bearing', 'accuracy'], doc['columns']
  fixes = np.array(doc['fixes'], dtype=float)
  fixes.setflags(write=False)
  return fixes


def demo_speed(t: float) -> float:
  """The drive's speed at fixture time t: the fix speeds at their measurement times, interpolated."""
  fixes = demo_fixes()
  return float(np.interp(t, fixes[:, 0] - LATENCY, fixes[:, 3]))


def route_s(route: RouteDoc, lat: float, lon: float) -> float:
  """s of a point's nearest spot on the whole route: the independent reference for the filter."""
  local = local_meters(route.path, (lon, lat))
  i, along, _ = nearest_segment(local[:-1], local[1:], np.zeros(2))
  return float(route.path_s[i] + along * (route.path_s[i + 1] - route.path_s[i]))


def gps_message(service: str, t: float, lat: float, lon: float, speed: float = 10., bearing: float = 0., accuracy: float = 1.):
  msg = messaging.new_message(service, valid=True)
  gps = getattr(msg, service)
  gps.hasFix = True
  gps.latitude, gps.longitude, gps.speed, gps.bearingDeg, gps.horizontalAccuracy = lat, lon, speed, bearing, accuracy
  gps.speedAccuracy, gps.bearingAccuracyDeg = SPEED_ACCURACY, BEARING_ACCURACY
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def car_state(t: float, v: float):
  msg = messaging.new_message('carState', valid=True)
  msg.carState.vEgo = v
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def fused_message(t: float, fuser: GpsFuser, gps, gps_t: float | None, v: float):
  """gpsLocationSP as gps_fuser.main() fills it (gps_fuser.py:154-172)."""
  gps_ok = gps is not None and t - gps_t < GPS_TIMEOUT
  msg = messaging.new_message('gpsLocationSP', valid=fuser.valid or gps_ok)
  out = msg.gpsLocationSP
  out.gpsOK = gps_ok
  out.fused = fuser.valid
  if fuser.valid:
    out.hasFix = True
    out.latitude, out.longitude = fuser.lat, fuser.lon
    out.bearingDeg = math.degrees(fuser.heading) % 360
    out.bearingAccuracyDeg = math.degrees(math.sqrt(fuser.heading_var))
    out.horizontalAccuracy = math.sqrt(fuser.pos_var)
    out.speed = v
  elif gps_ok:
    out.hasFix = True
    out.latitude, out.longitude = gps.latitude, gps.longitude
    out.bearingDeg, out.bearingAccuracyDeg = gps.bearingDeg, gps.bearingAccuracyDeg
    out.horizontalAccuracy, out.speed = gps.horizontalAccuracy, gps.speed
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def submaster() -> messaging.SubMaster:
  return messaging.SubMaster([*SERVICES, 'carState'])


@dataclass(frozen=True)
class Tick:
  t: float  # s, fixture time
  progress: Progress
  fix_t: float | None  # fixture time of the newest raw fix delivered so far
  error: float | None  # on a tick that delivers a fix: the estimate at the fix's time minus the fix's route s, before the fix
  truth: float | None  # that fix's route s


def replay(route: RouteDoc, fused: bool, drops: tuple[tuple[float, float], ...] = (), scale: float = 1.,
           start: float = 0., end: float = math.inf) -> list[Tick]:
  """demo_gps.json from start to end at 20 Hz, with no known start position. Fixes inside a (begin, end) drop are never
  published; scale multiplies vEgo (odometry error)."""
  fixes = demo_fixes()
  fixes = fixes[(fixes[:, 0] >= start) & (fixes[:, 0] <= end)]
  t_meas = fixes[:, 0] - LATENCY
  bearing_rate = np.zeros(len(fixes))
  moving = (fixes[:-1, 3] > YAW_SPEED_MIN) & (fixes[1:, 3] > YAW_SPEED_MIN)
  bearing_rate[:-1] = np.where(moving, ((np.diff(fixes[:, 4]) + 180) % 360 - 180) / np.diff(t_meas), 0.)
  def speed(t: float) -> float:
    return scale * float(np.interp(t, t_meas, fixes[:, 3]))

  sm, position, fuser = submaster(), Position(route), GpsFuser()
  gps = gps_t = fix_t = None
  queued: list[tuple[float, object]] = []  # raw fixes published but not yet read by the fuser
  previous: tuple[float, float, float] | None = None  # t, s, vEgo of the last tick
  ticks, k = [], 0
  for t in np.arange(fixes[0, 0], fixes[-1, 0] + DT, DT).tolist():
    msgs, error, truth = [car_state(CLOCK + t, speed(t))], None, None
    while k < len(fixes) and fixes[k, 0] <= t:
      ft, lat, lon, v, bearing, accuracy = (float(x) for x in fixes[k])
      k += 1
      if any(a <= ft < b for a, b in drops):
        continue
      event = gps_message(EXTERNAL, CLOCK + ft, lat, lon, v, bearing, accuracy)
      msgs.append(event)
      queued.append((CLOCK + ft, event.gpsLocationExternal))
      fix_t, truth = ft, route_s(route, lat, lon)
      if previous is not None:
        error = previous[1] + previous[2] * (ft - LATENCY - previous[0]) - truth
    if fused:
      fuser_t = t - FUSER_PHASE
      while queued and queued[0][0] <= CLOCK + fuser_t:
        gps_t, gps = queued.pop(0)
        fuser.update_gps(gps_t, gps, LATENCY)
      yaw = bearing_rate[min(max(int(np.searchsorted(t_meas, fuser_t)) - 1, 0), len(fixes) - 1)]
      fuser.predict(CLOCK + fuser_t, speed(fuser_t), math.radians(yaw))
      msgs.append(fused_message(CLOCK + fuser_t, fuser, gps, gps_t, speed(fuser_t)))
    sm.update_msgs(CLOCK + t, msgs)
    progress = position.update(sm, CLOCK + t)
    previous = (t, progress.s, speed(t))
    ticks.append(Tick(t, progress, fix_t, error, truth))
  return ticks


def maneuver_points(route: RouteDoc) -> list:
  """The maneuvers past the start that the drive reaches before it leaves the route."""
  fixes = demo_fixes()
  departure_s = route_s(route, *fixes[fixes[:, 0] >= DEPARTURE][0, 1:3])
  return [m for m in derive(route) if 0. < m.s < departure_s]


def approach_errors(route: RouteDoc, ticks: list[Tick]) -> tuple[np.ndarray, np.ndarray]:
  """(errors, s_std before the fix) at the fixes from APPROACH m before each maneuver point up to it, once the filter has
  an estimate."""
  points = [m.s for m in maneuver_points(route)]
  rows = [(tick.error, previous.progress.s_std) for previous, tick in itertools.pairwise(ticks)
          if tick.error is not None and math.isfinite(previous.progress.s_std) and
          any(p - APPROACH <= tick.truth <= p for p in points)]
  return np.array([r[0] for r in rows]), np.array([r[1] for r in rows])


class DemoDrive(unittest.TestCase):
  FUSED = True
  ticks: list[Tick]
  route: RouteDoc

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.route = demo_route()
    with OpenpilotPrefix():
      cls.ticks = replay(cls.route, cls.FUSED)

  def test_maneuver_point_error(self):
    # Plan WP4: median under 3 m and p95 at most 5 m at maneuver points. Stock navd fires steps 17-28 m late (research).
    # The error is the estimate against each fix the filter has not seen yet, over the last 100 m to the four maneuver points
    # driven on the route (on ramp, merge, off ramp, La Jolla right): n is small, so p95 is close to the maximum.
    errors, _ = approach_errors(self.route, self.ticks)
    self.assertEqual([m.step for m in maneuver_points(self.route)], [1, 2, 3, 4])
    self.assertGreaterEqual(len(errors), 12)
    self.assertLess(np.median(np.abs(errors)), 3.)
    self.assertLessEqual(np.percentile(np.abs(errors), 95), 5.)

  def test_s_std_against_gate(self):
    # The provisional 4 m positionUntrusted gate against the measured s_std. The pulsed maneuvers driven once the receiver
    # has settled (the on ramp, 58 m from the start, comes while its accuracy is still 3-10 m) stay under it for their last
    # 50 m, and s_std bounds the approach error: within 3 s_std at 95% or more.
    gate = tuning.load(tuning.PROVISIONAL).position.gate_std_m
    settled = [m for m in maneuver_points(self.route) if m.kind in ('turn', 'keep') and m.s > 1000.]
    self.assertEqual([m.step for m in settled], [3, 4])
    for m in settled:
      approach = [tick.progress.s_std for tick in self.ticks if m.s - 50. <= tick.progress.s < m.s]
      self.assertGreater(len(approach), 10)
      self.assertLess(max(approach), gate, m)
    errors, stds = approach_errors(self.route, self.ticks)
    self.assertGreaterEqual(np.mean(np.abs(errors) <= 3 * stds), 0.95)

  def test_corner_cut_corrected_by_next_fix(self):
    # Through a 90 deg corner the car's path is shorter than the route's line through the vertex (the La Jolla right runs
    # about 12 m short), so the first fix past the vertex is ahead of the odometry. The gate allows for the bend in between,
    # and the next fix agrees with the estimate.
    for m in maneuver_points(self.route):
      if abs(m.theta) >= 45:
        after = [tick for tick in self.ticks if tick.error is not None and tick.truth > m.s][:2]
        self.assertLess(abs(after[1].error), 3., m)

  def test_no_false_off_route(self):
    self.assertTrue(all(tick.progress.off_route is None for tick in self.ticks if tick.t < ON_ROUTE_UNTIL))

  def test_off_route_after_departure(self):
    first = next(tick for tick in self.ticks if tick.progress.off_route is not None)
    self.assertEqual(first.progress.off_route, LATERAL)
    self.assertGreater(first.t, ON_ROUTE_UNTIL)
    self.assertLessEqual(first.t, DEPARTURE + 5.)

  def test_never_ok_on_old_fix(self):
    for tick in self.ticks:
      if tick.progress.gps_state == OK or tick.progress.trusted:  # age counts from receipt, up to a tick after the fix
        self.assertLessEqual(tick.t - tick.fix_t, FIX_TIMEOUT + DT)

  def test_ok_and_trusted_on_route(self):
    on_route = [tick.progress for tick in self.ticks if 30. < tick.t < ON_ROUTE_UNTIL]
    self.assertGreater(np.mean([p.gps_state == OK and p.trusted for p in on_route]), 0.99)
    self.assertFalse(any(p.gps_state == LOST for p in on_route))

  def test_lateral_and_heading(self):
    moving = [tick.progress for tick in self.ticks if 30. < tick.t < ON_ROUTE_UNTIL and tick.progress.heading_err is not None]
    self.assertGreater(len(moving), 10000)
    self.assertLess(np.percentile([abs(p.lateral) for p in moving], 99), 10.)
    self.assertLess(np.percentile([abs(p.heading_err) for p in moving], 95), 15.)
    stopped = [tick for tick in self.ticks if tick.fix_t is not None and demo_speed(tick.t) < 1.]
    self.assertTrue(stopped)
    self.assertTrue(all(tick.progress.heading_err is None for tick in stopped))


class DemoDriveRaw(DemoDrive):
  """The same drive without the fuser: raw gpsLocationExternal fixes only."""
  FUSED = False


class TestDropouts(unittest.TestCase):
  route: RouteDoc

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.route = demo_route()

  def run_drop(self, start: float, drop: tuple[float, float], end: float, scale: float = 1.03) -> list[Tick]:
    with OpenpilotPrefix():
      return replay(self.route, True, drops=(drop,), scale=scale, start=start, end=end)

  def test_20s_dropout_dead_reckons(self):
    # Urban, 10-13 m/s with 3% odometry error: 20 s is under 480 m, so the state goes deadReckoning, never lost, and comes
    # back ok on the first fix. s_std passes the 4 m gate during the dropout, so a maneuver there would be skipped.
    ticks = self.run_drop(740., (760., 780.), 800.)
    last_fix = max(tick.fix_t for tick in ticks if tick.fix_t is not None and tick.fix_t < 760.)
    during = [tick.progress for tick in ticks if last_fix + FIX_TIMEOUT + DT < tick.t < 780.]
    self.assertEqual({p.gps_state for p in during}, {DEAD_RECKONING})
    self.assertFalse(any(p.trusted or p.lateral is not None or p.heading_err is not None for p in during))
    self.assertGreater(during[-1].s_std, tuning.load(tuning.PROVISIONAL).position.gate_std_m)
    back = ticks.index(next(tick for tick in ticks if tick.fix_t is not None and tick.fix_t >= 780.))
    self.assertEqual((ticks[back].progress.gps_state, ticks[back].progress.trusted), (OK, True))
    self.assertLess(abs(ticks[back].error), 3 * ticks[back - 1].progress.s_std)
    self.assertTrue(all(tick.progress.off_route is None for tick in ticks))

  def test_lost_past_480m(self):
    # Freeway, about 29 m/s: lost once dead reckoning passes 480 m, well inside 120 s.
    ticks = self.run_drop(380., (400., 440.), 450., scale=1.)
    last_fix = max(tick.fix_t for tick in ticks if tick.fix_t is not None and tick.fix_t < 400.)
    at_fix = next(tick for tick in ticks if tick.t >= last_fix)
    lost = next(tick for tick in ticks if tick.progress.gps_state == LOST)
    driven = lost.progress.s - at_fix.progress.s  # vEgo is exact here, so s measures the distance driven
    self.assertAlmostEqual(driven, DR_MAX_DISTANCE, delta=2.)
    self.assertLess(lost.t - last_fix, DR_MAX_TIME)
    self.assertTrue(all(tick.progress.gps_state == DEAD_RECKONING for tick in ticks
                        if last_fix + FIX_TIMEOUT + DT < tick.t < lost.t))

  def test_resume_after_dead_reckoning(self):
    # Plan WP4: after 480 m of dead reckoning with 3% odometry error, the returning fix projects near the predicted s and
    # navigation resumes with no reroute.
    ticks = self.run_drop(380., (400., 425.), 445.)
    back = next(tick for tick in ticks if tick.fix_t is not None and tick.fix_t >= 425.)
    before = ticks[ticks.index(back) - 1].progress
    self.assertEqual(before.gps_state, LOST)
    self.assertGreater(abs(back.error), 10.)  # the odometry error built up over about 700 m
    self.assertEqual((back.progress.gps_state, back.progress.trusted, back.progress.off_route), (OK, True, None))
    now = back.truth + demo_speed(back.t) * (back.t - back.fix_t + LATENCY)  # the fix's route s, moved on to this tick
    self.assertLess(abs(back.progress.s - now), 3.)
    self.assertLess(back.progress.s_std, 3.)
    self.assertTrue(all(tick.progress.off_route is None for tick in ticks))


def straight_route(meters: float = 2000.) -> RouteDoc:
  route = parse(app_doc([(0., meters)]))
  assert isinstance(route, RouteDoc), route
  return route


def point(route: RouteDoc, s: float, right: float = 0.) -> tuple[float, float]:
  """(lat, lon) s m along a route that heads north, right m east of it."""
  lat, lon = walk([(0., s), (90., right)] if right else [(0., s)])[-1][-1]
  return lat, lon


class Synthetic(unittest.TestCase):
  """A straight 2 km route north; t is the clock of recv_time."""

  def setUp(self):
    self.prefix = OpenpilotPrefix()
    self.prefix.__enter__()
    self.addCleanup(self.prefix.__exit__, None, None, None)
    self.route = straight_route()
    self.sm = submaster()
    self.t = CLOCK

  def tick(self, position: Position, v: float, *msgs) -> Progress:
    self.t += DT
    self.sm.update_msgs(self.t, [car_state(self.t, v), *msgs])
    return position.update(self.sm, self.t)

  def fix(self, s: float, service: str = EXTERNAL, right: float = 0., accuracy: float = 1., bearing: float = 0.):
    return gps_message(service, self.t + DT, *point(self.route, s, right), bearing=bearing, accuracy=accuracy)


class TestSynthetic(Synthetic):
  def test_backward_correction_reduces_s(self):
    position = Position(self.route, start_s=100.)
    self.tick(position, 1., self.fix(100.))
    for _ in range(10):
      before = self.tick(position, 1.)
    after = self.tick(position, 1., self.fix(before.s - 4.))
    self.assertLess(after.s, before.s)

  def test_window_follows_prediction(self):
    # A fix 40 m ahead is outside the window around s = 100 (30 m with s_std near 1.5 m), so it does not move s.
    position = Position(self.route, start_s=100.)
    self.tick(position, 0., self.fix(100.))
    jumped = self.tick(position, 0., self.fix(140.))
    self.assertAlmostEqual(jumped.s, 100., delta=0.5)
    self.assertGreater(jumped.lateral, -1.)  # the fix lies on the route, past the window's far end
    self.assertGreater(abs(jumped.lateral), 9.)

  def test_gate_refuses_a_jump(self):
    position = Position(self.route, start_s=100.)
    self.tick(position, 0., self.fix(100.))
    refused = self.tick(position, 0., self.fix(115.))
    self.assertAlmostEqual(refused.s, 100., delta=0.5)
    self.assertEqual(refused.gps_state, OK)

  def test_first_fix_searches_whole_route(self):
    position = Position(self.route)
    self.assertTrue(math.isinf(self.tick(position, 0.).s_std))
    seeded = self.tick(position, 0., self.fix(1500.))
    self.assertAlmostEqual(seeded.s, 1500., delta=0.5)
    self.assertTrue(seeded.trusted)

  def test_never_ok_on_old_fix(self):
    position = Position(self.route, start_s=100.)
    self.tick(position, 0., self.fix(100.))
    for sm_flag in ('alive', 'freq_ok'):
      for service in SERVICES:
        getattr(self.sm, sm_flag)[service] = True  # what SIMULATION reports; never consulted
    states = [self.tick(position, 0.) for _ in range(int(3. / DT))]
    fresh, old = states[:int(FIX_TIMEOUT / DT) - 1], states[int(FIX_TIMEOUT / DT) + 1:]
    self.assertTrue(all(p.gps_state == OK and p.trusted and p.lateral is not None for p in fresh))
    self.assertTrue(all(p.gps_state == DEAD_RECKONING and not p.trusted and p.lateral is None for p in old))

  def test_fix_already_old_on_arrival(self):
    # A fix received 2.5 s before navd's next frame (a stall, or a new Position while the SubMaster still holds an old fix)
    # is never applied: s, s_std and the dead-reckoning clock carry on as if it never came.
    runs = []
    for stale in (False, True):
      self.t = CLOCK
      self.sm, position = submaster(), Position(self.route, start_s=100.)
      self.tick(position, 0.)
      self.sm.update_msgs(self.t, [self.fix(103.)] if stale else [])
      self.t += 2.5
      self.sm.update_msgs(self.t, [car_state(self.t, 0.)])
      runs.append(position.update(self.sm, self.t))
    self.assertEqual(runs[0], runs[1])
    self.assertEqual((runs[1].s, runs[1].gps_state, runs[1].trusted), (100., DEAD_RECKONING, False))

  def test_worse_fix_never_raises_s_std(self):
    position = Position(self.route, start_s=100.)
    good = self.tick(position, 10., self.fix(100.))
    worse = self.tick(position, 10., self.fix(100.5, accuracy=20.))
    self.assertLessEqual(worse.s_std, good.s_std + 0.1)
    self.assertTrue(worse.trusted)

  def test_parked_beside_route_start(self):
    # parse() accepts a car within max(50 m, 10 s x v) of the route. Parked 40 m beside its start, the car is not off route;
    # it joins the route by driving onto it, and the 30 m rule holds from then on. Parked 60 m away, it is off route.
    parked = {}
    for right, expected in ((60., LATERAL), (40., None)):
      with self.subTest(right=right):
        parked[right] = position = Position(self.route, start_s=0.)
        for k in range(int(10. / DT)):
          progress = self.tick(position, 0., *([self.fix(0., right=right)] if k % 20 == 0 else []))
        self.assertEqual(progress.off_route, expected)
    position = parked[40.]
    for k in range(int(10. / DT)):  # the 40 m car drives onto the route
      progress = self.tick(position, 0., *([self.fix(0., right=40. - 4. * k * DT)] if k % 20 == 0 else []))
    self.assertIsNone(progress.off_route)
    for k in range(int(5. / DT)):
      progress = self.tick(position, 0., *([self.fix(0., right=40.)] if k % 20 == 0 else []))
    self.assertEqual(progress.off_route, LATERAL)

  def test_untrusted_fix_ignored(self):
    position = Position(self.route, start_s=100.)
    for _ in range(20):
      progress = self.tick(position, 0., self.fix(110., accuracy=26.))
    self.assertEqual((progress.gps_state, progress.trusted), (DEAD_RECKONING, False))
    self.assertEqual(progress.s, 100.)

  def test_raw_latency_compensated(self):
    for service in ('gpsLocation', EXTERNAL):
      with self.subTest(service=service):
        position = Position(self.route)
        progress = self.tick(position, 10., self.fix(500., service=service))
        self.assertAlmostEqual(progress.s, 500. + 10. * GPS_LATENCY[service], delta=0.3)

  def test_qcom_accuracy_from_vertical(self):
    # The qcom receiver reports no horizontal accuracy; the fuser's rule (sqrt(3) x vertical) decides trust.
    position = Position(self.route, start_s=100.)
    msg = messaging.new_message('gpsLocation', valid=True)
    gps = msg.gpsLocation
    gps.hasFix, gps.verticalAccuracy = True, 16.  # 27.7 m horizontal: untrusted
    gps.latitude, gps.longitude = point(self.route, 100.)
    msg.logMonoTime = int((self.t + DT) * 1e9)
    self.assertEqual(self.tick(position, 0., msg.as_reader()).gps_state, DEAD_RECKONING)

  def test_each_raw_fix_applied_once(self):
    # Between raw fixes the fuser keeps publishing at 20 Hz: fused outputs that carry the same raw fix, and while not fused,
    # that raw fix passed through. None of them is a new fix: s matches a run where only the first fused message arrived.
    raw = self.fix(103.)
    runs = []
    for repeat in (False, True):
      sm, position, t = submaster(), Position(self.route, start_s=100.), self.t
      for k in range(20):
        t += DT
        msgs = [car_state(t, 1.)] + ([raw] if k == 0 else [])
        if k == 0 or repeat:
          fused = messaging.new_message('gpsLocationSP', valid=True)
          fused.gpsLocationSP.hasFix, fused.gpsLocationSP.gpsOK, fused.gpsLocationSP.fused = True, True, k % 2 == 0
          fused.gpsLocationSP.latitude, fused.gpsLocationSP.longitude = point(self.route, 103. + k * DT)
          fused.gpsLocationSP.horizontalAccuracy = 1.
          fused.logMonoTime = int(t * 1e9)
          msgs.append(fused.as_reader())
        sm.update_msgs(t, msgs)
        progress = position.update(sm, t)
      runs.append(progress)
    self.assertEqual((runs[0].s, runs[0].s_std), (runs[1].s, runs[1].s_std))

  def test_fused_without_gps_is_not_a_fix(self):
    # gpsOK false: the fuser's own dead reckoning (accuracy under 25 m) neither resets the dead-reckoning bound nor shrinks s_std.
    position = Position(self.route, start_s=100.)
    self.tick(position, 10., self.fix(100.))
    for k in range(int(5. / DT)):
      fused = messaging.new_message('gpsLocationSP', valid=True)
      fused.gpsLocationSP.hasFix, fused.gpsLocationSP.fused, fused.gpsLocationSP.gpsOK = True, True, False
      fused.gpsLocationSP.latitude, fused.gpsLocationSP.longitude = point(self.route, 100. + 10. * k * DT)
      fused.gpsLocationSP.horizontalAccuracy = 3.
      fused.logMonoTime = int((self.t + DT) * 1e9)
      progress = self.tick(position, 10., fused.as_reader())
    self.assertEqual((progress.gps_state, progress.trusted), (DEAD_RECKONING, False))
    self.assertGreater(progress.s_std, 3.)

  def test_lost_after_120s(self):
    position = Position(self.route, start_s=100.)
    self.tick(position, 0., self.fix(100.))
    states = [self.tick(position, 0.).gps_state for _ in range(int(125. / DT))]
    self.assertEqual(states[int(DR_MAX_TIME / DT) - 2], DEAD_RECKONING)
    self.assertEqual(states[int(DR_MAX_TIME / DT) + 1], LOST)

  def test_stale_car_state_not_integrated(self):
    position = Position(self.route, start_s=100.)
    self.tick(position, 10., self.fix(100.))
    for _ in range(40):  # 2 s with no carState
      self.t += DT
      self.sm.update_msgs(self.t, [])
      progress = position.update(self.sm, self.t)
    self.assertLess(progress.s, 100. + 10. * (0.5 + DT) + 0.5)
    self.assertGreater(progress.s_std, 10.)  # the car may have moved anywhere at the last speed

  def test_heading_error_sign(self):
    position = Position(self.route, start_s=100.)
    progress = self.tick(position, 10., self.fix(100., bearing=20.))
    self.assertAlmostEqual(progress.heading_err, 20., delta=0.5)
    progress = self.tick(position, 10., self.fix(101., bearing=340.))
    self.assertAlmostEqual(progress.heading_err, -20., delta=0.5)
    progress = self.tick(position, 2., self.fix(102.))
    self.assertIsNone(progress.heading_err)  # under 3 m/s

  def test_route_turns_ignore_jogs(self):
    jog = parse(app_doc([(0., 100.), (90., 0.3), (0., 100.)], turns=['Ahead'] * 3, precision=6))
    right = parse(app_doc([(0., 100.), (90., 100.)], precision=6))
    self.assertLess(route_turns(jog.path, jog.path_s)[1][-1], 0.1)
    self.assertAlmostEqual(route_turns(right.path, right.path_s)[1][-1], math.pi / 2, delta=0.02)

  def test_lateral_sign(self):
    position = Position(self.route, start_s=100.)
    self.assertAlmostEqual(self.tick(position, 0., self.fix(100., right=5.)).lateral, 5., delta=0.1)
    self.assertAlmostEqual(self.tick(position, 0., self.fix(100., right=-5.)).lateral, -5., delta=0.1)

  def test_off_route_lateral_needs_3s(self):
    position = Position(self.route, start_s=100.)
    self.tick(position, 10., self.fix(100.))  # on the route
    s = 100.
    for k in range(int(6. / DT)):
      s += 10. * DT
      progress = self.tick(position, 10., *([self.fix(s, right=35.)] if k % 20 == 0 else []))
      if k * DT < 3.:
        self.assertIsNone(progress.off_route)
    self.assertEqual(progress.off_route, LATERAL)

  def test_returning_fix_far_from_prediction_asks_reroute(self):
    # Plan 5.1: a fix that returns far from the predicted s (here 280 m ahead of it on the route) is not snapped to: it
    # lies outside the window, so the car is off route after 3 s. GPS itself stays ok; s is no longer trusted.
    position = Position(self.route, start_s=100.)
    self.tick(position, 1., self.fix(100.))
    for _ in range(int(10. / DT)):
      self.tick(position, 1.)
    for k in range(int(5. / DT)):
      progress = self.tick(position, 1., *([self.fix(400. + k * DT)] if k % 20 == 0 else []))
      if k * DT < 3.:
        self.assertIsNone(progress.off_route)
    self.assertEqual((progress.off_route, progress.gps_state, progress.trusted), (LATERAL, OK, False))
    self.assertLess(progress.s, 120.)

  def test_off_route_no_progress(self):
    # Circling 12 m across the route near s = 300 at 2 m/s with 10 Hz fixes: every fix lies within 12 m of the route and
    # the filter follows them, but 60 m of driving brings no progress along the route.
    position = Position(self.route, start_s=300.)
    raised = None
    for k in range(int(45. / DT)):
      angle = 2. * k * DT / 12.
      fix = self.fix(300. + 12. * math.sin(angle), right=12. * math.cos(angle)) if k % 2 == 0 else None
      progress = self.tick(position, 2., *([fix] if fix else []))
      if progress.off_route and raised is None:
        raised = (k * DT, progress.off_route)
    self.assertIsNotNone(raised)
    self.assertEqual(raised[1], NO_PROGRESS)
    self.assertAlmostEqual(raised[0], NO_PROGRESS_TRAVEL / 2., delta=1.)


if __name__ == '__main__':
  unittest.main()
