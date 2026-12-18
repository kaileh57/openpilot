"""WP17: navd as the manager runs it (car=Car()), wired to position, the executor, lanes, resume, tuning, the model status and
managerState (plan 7 WP17), in-process under OpenpilotPrefix on a simulated clock, except the CPU test, which runs the real
loop in a child process at 20 Hz against real msgq.

The demo drive replays demo_gps.json open loop: the car keeps the speeds the human drove, so turns the human took faster than
their corner speed are skipped and rerouted, as on the car without a model that slows. A phone stand-in answers each reroute
from where the car is: the rest of the OSM route while the car is on it (once it is past a turn the request says to avoid),
then the road the car took (track_to_doc). The committed-turn fields come from a closed loop on a synthetic corner, where
test_executor's simulated model and car answer navd's pulses and clears and follow its vTarget.
"""
import contextlib
import copy
import functools
import itertools
import json
import math
import os
import subprocess
import sys
import time
import unittest
from unittest.mock import patch

import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.navigation.route import cumulative_distance, local_meters
from openpilot.sunnypilot.selfdrive.locationd.gps_fuser import GpsFuser
from openpilot.tools.turnpilot.track_to_doc import build as track_doc
from openpilot.system.manager.process_config import managed_processes
from openpilot.turnpilot import desire, modeld_hooks
from openpilot.turnpilot import events as tp_events
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET
from openpilot.turnpilot.events import ALERT_DURATION, NAV_STOPPED, PROFILE_UNREADABLE
from openpilot.turnpilot.intent import INTENT_VERSION, NO_CAP, TP_INTENT, IntentReader
from openpilot.turnpilot.nav import navd as navd_module, tuning
from openpilot.turnpilot.nav.executor import CHIME_GAP_S, DEFAULT_Q, PRIUS, Executor
from openpilot.turnpilot.nav import link as link_module
from openpilot.turnpilot.nav.link import CAR_WRITE_S, DESTINATION_KEY, ROUTE_KEY
from openpilot.turnpilot.nav.navd import (CAP_BACK, CAP_LOST, CAP_LOST_MID_TURN, CAR_PARAMS_KEY, CAR_PARAMS_WAIT_S, CLEAR_CONFIRM_S,
                                          CLEAR_UNSUPPORTED, EXECUTOR_INPUTS,
                                          LANE_TIMER_KEY, MAP_STOPPED, MAPSD, MODEL_CHANGED, MODEL_STATUS_KEY, NO_PROFILE, NO_SPEED_CONTROL,
                                          NOTICE_WAIT_MAX_S,
                                          RHD_KEY, START_WAIT_S, WIND_HOLD_S, SUBSCRIBES, UNCALIBRATED, UNKNOWN_LAYOUT, Car,
                                          NavD, degraded)
from openpilot.turnpilot.nav.outputs import (CHIME_MARGIN_S, EVENT_IDS, NAV_ROUTE_PERIOD, NAV_ROUTE_START_PERIOD, NAV_ROUTE_START_S,
                                             Counters, Guidance)
from openpilot.turnpilot.nav.position import Progress
from openpilot.turnpilot.nav.resume import RES_TEXT
from openpilot.turnpilot.nav.tests.test_executor import PROFILE, Sim, make_model, services
from openpilot.turnpilot.nav.tests.test_navd import REPO, Recorder, device_state, route_doc, selfdrive_state
from openpilot.turnpilot.nav.tests.test_position import (EXTERNAL, FUSER_PHASE, LATENCY, YAW_SPEED_MIN, demo_fixes, demo_route, fused_message,
                                                         gps_message, route_s)
from openpilot.turnpilot.nav.tests.test_route_doc import DEMO_OSM, METERS_PER_DEGREE, ORIGIN, PLANO, app_doc, gz, load
from openpilot.turnpilot.tests.test_desire import FakeReader
from openpilot.turnpilot.nav_speed import HANDBACK_FRAMES
from openpilot.turnpilot.tests.test_nav_speed import LPS, broken_provisional, feed, plan_model, planner_sm, toyota_params

DT = 0.05
CLOCK = 1000.
EVENT_NAMES = {v: k for k, v in EVENT_IDS.items()}
DEMO_END = 863.  # s: past DEPARTURE (855 s), once the drive has left the route and the phone has answered
ANSWER_S = 1.5  # the phone stand-in answers a request this long after it opens
PAST_AVOIDED_M = 5.  # and, when the request names a turn to avoid, once the car is this far past it
ON_ROUTE_M = 30.  # the car is on the OSM route within this
BY_DESIGN_DEFAULT = {'fault', 'faultCause'}  # navd's own tick failures; test_navd injects one
READY_S = CAR_PARAMS_WAIT_S + 1.  # onroad this long, navd has read CarParams and built the executor
CPU_WINDOW_S = 15.
CPU_WARMUP_S = 4.
CPU_LIMIT = 0.05  # of one core
RELEASE_M = PROFILE.approach.release_past_vertex_m  # a turn's cap releases this far past its vertex


def car_params(long_control: bool = True, max_lateral_accel: float = PRIUS.max_lateral_accel) -> bytes:
  cp = car.CarParams.new_message()
  cp.openpilotLongitudinalControl = long_control
  cp.maxLateralAccel = max_lateral_accel
  return cp.to_bytes()


def model_status(layout: str = 'stock', q: int = DEFAULT_Q, applied: int | None = None, ok: bool | None = None,
                 baseline: int | None = None) -> dict:
  return {'layout': layout, 'q': q, 'big': False, 'clear_seq_applied': applied, 'clear_ok': ok, 'local_finish': False,
          'clear_seq_baseline': baseline}


def event(name: str, t: float, body=None):
  msg = messaging.new_message(name, valid=True)
  if body is not None:
    setattr(msg, name, body)
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def manager_state(t: float, running: bool = True, should_run: bool = True, exit_code: int | None = None):
  """mapsd as the manager reports it (ManagerProcess.get_process_state_msg). By default a stopped process that should run
  crashed (-11); the manager's own stop shows should_run False, with a nonzero exit code (-2) until it is reaped."""
  msg = messaging.new_message('managerState', valid=True)
  proc = msg.managerState.init('processes', 1)[0]
  proc.name, proc.running, proc.shouldBeRunning = MAPSD, running, should_run
  proc.exitCode = (0 if running or not should_run else -11) if exit_code is None else exit_code
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def inputs(t: float, v: float = 10., **kw) -> list:
  """Every executor input for one tick, from test_executor's services()."""
  return [event(name, t, body) for name, body in services(kw.pop('model', None) or make_model(v=max(v, 0.1)), v=v, **kw).items()]


def listings(intents: list) -> dict[int, list[tuple[str, int, int]]]:
  """Per event, (text1, first, last tick) of each run of one listing, in order. One intent per tick."""
  out: dict[int, list[tuple[str, int, int]]] = {}
  for k, intent in enumerate(intents):
    for alert in intent.alerts:
      runs = out.setdefault(alert.event, [])
      if runs and runs[-1][0] == alert.text1 and runs[-1][2] == k - 1:
        runs[-1] = (alert.text1, runs[-1][1], k)
      else:
        runs.append((alert.text1, k, k))
  return out


def assert_each_chimes(test: unittest.TestCase, intents: list) -> None:
  """K9: selfdrived keeps one alert per event, on screen ALERT_DURATION from its start or while listed if longer, and
  chimes only when alertSound changes. So each listing of an event starts CHIME_MARGIN_S after the one before has left the
  screen, and none is cut by the next. Intents one tick (DT) apart."""
  for event, runs in listings(intents).items():
    for (_, first, last), (text, nxt, _) in itertools.pairwise(runs):
      test.assertGreaterEqual(nxt * DT + 1e-6, max(first * DT + ALERT_DURATION, last * DT) + CHIME_MARGIN_S,
                              f'{EVENT_NAMES[event]} {text!r} at tick {nxt} cuts the one listed at {first}-{last}')


def rising(intents: list, text1: str) -> int:
  """How many times an alert with this text1 starts being listed."""
  count, before = 0, False
  for intent in intents:
    now = any(a.text1 == text1 for a in intent.alerts)
    count += now and not before
    before = now
  return count


class Rig:
  """navd as main() builds it, on a simulated clock: each tick feeds a real SubMaster through update_msgs."""

  def __init__(self, long_control: bool | None = True, status: dict | None = None, **kw) -> None:
    self.params = Params()
    if long_control is not None:
      self.params.put(CAR_PARAMS_KEY, car_params(long_control, **kw), block=True)
    self.params.put(MODEL_STATUS_KEY, status or model_status(), block=True)
    self.sm = messaging.SubMaster(list(SUBSCRIBES))
    self.pm = Recorder()
    self.navd = NavD(self.sm, self.pm, self.params, car=Car())
    self.t = CLOCK
    self.selfdrive = True  # selfdrived runs, so listed alerts reach the driver
    self.logged: list[tuple[str, dict]] = []

  def log(self, name: str, *args, **kw) -> None:
    self.logged.append((name, kw))

  def tick(self, msgs: list = (), started: bool = True, dt: float = DT) -> None:
    self.t += dt
    selfdrive = [selfdrive_state(self.t)] if started and self.selfdrive else []
    self.sm.update_msgs(self.t, [device_state(self.t, started), *selfdrive, *msgs])
    self.navd.tick(self.t)
    if self.navd.job is not None:
      self.navd.job.result()

  def run(self, seconds: float, make=lambda t: [], started: bool = True, dt: float = DT) -> None:
    for _ in range(round(seconds / dt)):
      self.tick(make(self.t + dt), started, dt)

  def send(self, doc: dict) -> None:
    """Write the route param parked, and tick until navd has parsed and offered it."""
    self.params.put(ROUTE_KEY, doc, block=True)
    self.navd.next_poll = -math.inf
    self.run(1., started=False, dt=0.5)

  def intents(self) -> list:
    return [m.customReserved19 for m in self.pm.messages(TP_INTENT)]

  def maneuver_events(self) -> list[dict]:
    return [kw for name, kw in self.logged if name == 'turnpilot.maneuver']

  def close(self) -> None:
    """Stop the parse worker, and wait for the asynchronous Params writes (the link's status) before the prefix goes."""
    self.navd.close()
    self.params._finalizer()


class Case(unittest.TestCase):
  def setUp(self):
    self.enterContext(OpenpilotPrefix())
    self.log_patch = self.enterContext(patch.object(navd_module.cloudlog, 'event'))

  def rig(self, **kw) -> Rig:
    rig = Rig(**kw)
    self.addCleanup(rig.close)
    self.log_patch.side_effect = rig.log
    return rig


# The demo drive

def trimmed(doc: dict, s_car: float, route_id: str, answers: int, parent: str) -> dict:
  """The OSRM document from s_car on: what a phone answers while the car is still on the route."""
  out = copy.deepcopy(doc)
  steps = out['osrm']['steps']
  lengths = [float(cumulative_distance(np.asarray(step['geometry']['coordinates'], dtype=float))[-1]) for step in steps[:-1]]
  ends = np.cumsum(lengths)
  k = min(int(np.searchsorted(ends, s_car, side='right')), len(lengths) - 1)
  start = float(ends[k] - lengths[k])
  points = np.asarray(steps[k]['geometry']['coordinates'], dtype=float)
  cum = cumulative_distance(points)
  along = min(max(s_car - start, 0.), cum[-1] - 1.)
  j = min(int(np.searchsorted(cum, along, side='right')) - 1, len(points) - 2)
  p0 = points[j] + (along - cum[j]) / max(cum[j + 1] - cum[j], 1e-6) * (points[j + 1] - points[j])
  coords = [p0.tolist(), *points[j + 1:].tolist()]
  first = steps[k]
  meters = float(cumulative_distance(np.asarray(coords))[-1])
  first.update(distance=round(meters, 1), duration=round(first['duration'] * meters / max(first['distance'], 1.), 1),
               geometry={'type': 'LineString', 'coordinates': coords}, intersections=[{'location': p0.tolist(), 'bearings': [0], 'out': 0}],
               maneuver={'type': 'depart', 'location': p0.tolist(), 'bearing_before': 0, 'bearing_after': first['maneuver']['bearing_after']})
  out['osrm']['steps'] = [first, *steps[k + 1:]]
  out.update(id=route_id, answers=answers, parent=parent, origin={'lat': float(p0[1]), 'lon': float(p0[0])})
  return out


class Phone:
  """Answers each reroute request ANSWER_S after it opens, from where the car is."""

  def __init__(self, rig: Rig) -> None:
    self.rig = rig
    self.doc = load(DEMO_OSM)
    self.route = demo_route()
    self.answered: set[int] = set()

  def update(self, fixes: np.ndarray, t: float, k: int, v: float) -> None:
    request = self.rig.navd.link.request
    if request is None or request.seq in self.answered or self.rig.t - request.since < ANSWER_S:
      return
    lat, lon = fixes[max(k - 1, 0), 1:3]
    s_car = route_s(self.route, lat, lon)
    if request.avoid is not None and s_car < route_s(self.route, request.avoid['lat'], request.avoid['lon']) + PAST_AVOIDED_M:
      return
    self.answered.add(request.seq)
    route_id, parent = f'phone-{request.seq}', self.rig.navd.link.current_id
    on_route = np.linalg.norm(local_meters(self.route.path, (lon, lat)), axis=1).min() < ON_ROUTE_M
    if on_route and request.reason != 'offRoute':
      doc = trimmed(self.doc, s_car + v, route_id, request.seq, parent)
    else:
      doc = track_doc(fixes, start=t, route_id=route_id, answers=request.seq, parent=parent)
    self.rig.params.put(ROUTE_KEY, doc, block=True)


@functools.cache
def demo_drive() -> dict:
  """navd over the demo fixtures, from a parked start with the OSM route sent, to DEMO_END."""
  fixes = demo_fixes()
  t_fix = fixes[:, 0] - LATENCY
  bearing = np.degrees(np.unwrap(np.radians(fixes[:, 4])))
  with OpenpilotPrefix(), patch.object(navd_module.cloudlog, 'event') as log:
    rig = Rig()
    log.side_effect = rig.log
    rig.t = CLOCK - 5.
    rig.send(load(DEMO_OSM))
    phone, fuser = Phone(rig), GpsFuser()
    queued: list = []
    gps = gps_t = None
    maneuvers: dict[str, list] = {}
    statuses: list[dict] = []  # every status document navd wrote: route, request and alert
    k = 0
    for t in np.arange(DT, DEMO_END, DT).tolist():
      now = CLOCK + t
      v = float(np.interp(t, t_fix, fixes[:, 3]))
      a = float(np.interp(t + 0.5, t_fix, fixes[:, 3]) - np.interp(t - 0.5, t_fix, fixes[:, 3]))
      yaw_rate = float(np.interp(t + 0.25, t_fix, bearing) - np.interp(t - 0.25, t_fix, bearing)) / 0.5
      msgs = inputs(now, v, a=a, yaw_deg=float(np.interp(t, t_fix, bearing)), v_cruise=40., a_target=a,
                    curvature=(math.radians(yaw_rate) / v if v > 1. else 0.,) * 2, standstill=v < 0.05)
      while k < len(fixes) and fixes[k, 0] <= t:
        msg = gps_message(EXTERNAL, CLOCK + float(fixes[k, 0]), *fixes[k, 1:6].tolist())
        msgs.append(msg)
        queued.append((CLOCK + float(fixes[k, 0]), msg.gpsLocationExternal))
        k += 1
      while queued and queued[0][0] <= now - FUSER_PHASE:
        gps_t, gps = queued.pop(0)
        fuser.update_gps(gps_t, gps, LATENCY)
      fuser.predict(now - FUSER_PHASE, v, math.radians(yaw_rate) if v > YAW_SPEED_MIN else 0.)
      msgs.append(fused_message(now - FUSER_PHASE, fuser, gps, gps_t, v))
      if round(t / DT) % 10 == 0:
        msgs.append(manager_state(now))
      rig.t = now - DT
      rig.tick(msgs)
      phone.update(fixes, t, k, v)
      written = rig.navd.link.status.last
      if written is not None and (not statuses or statuses[-1]['seq'] != written['seq']):
        statuses.append({key: written[key] for key in ('seq', 'route', 'request', 'alert')})
      if rig.navd.tracking is not None:
        maneuvers[rig.navd.tracking.doc.id] = rig.navd.tracking.maneuvers
    rig.close()
    return {'intents': [bytes(m.as_builder().to_bytes()) for m in rig.intents()], 'logged': rig.logged, 'maneuvers': maneuvers,
            'statuses': statuses}


def demo_intents() -> list:
  return [messaging.log_from_bytes(b, custom.CustomReserved19) for b in demo_drive()['intents']]


def original_index(maneuver, original: list) -> int | None:
  """The demo route maneuver at the same junction, within 30 m."""
  for i, m in enumerate(original):
    if m.kind == maneuver.kind and m.side == maneuver.side and \
       np.linalg.norm(local_meters(np.array([[m.lon, m.lat]]), (maneuver.lon, maneuver.lat))) < ON_ROUTE_M:
      return i
  return None


class TestDemoDrive(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.intents = demo_intents()
    cls.run_ = demo_drive()
    cls.original = cls.run_['maneuvers']['fixture-demo-osm']

  def named(self) -> list[tuple[int, object]]:
    """(index on the demo route, intent) for every intent naming a demo route maneuver."""
    out = []
    for intent in self.intents:
      maneuvers = self.run_['maneuvers'].get(intent.routeId)
      if maneuvers is None or not 0 < intent.maneuverIdx < len(maneuvers):
        continue
      i = original_index(maneuvers[intent.maneuverIdx], self.original)
      if i is not None:
        out.append((i, intent))
    return out

  def test_planned_maneuvers_in_order(self):
    order = []
    for i, _ in self.named():
      if not order or order[-1] != i:
        order.append(i)
    planned = [i for i, m in enumerate(self.original) if m.kind not in ('none', 'arrive')]
    self.assertEqual(planned, [1, 3, 4, 5])
    self.assertEqual(order, planned)  # each named in route order, never again after the next

  def test_named_fields_match_the_route(self):
    for i, intent in self.named():
      m = self.original[i]
      self.assertEqual((str(intent.maneuverKind), str(intent.maneuverSide)), (m.kind, m.side))
      self.assertAlmostEqual(intent.maneuverAngle, m.theta, delta=1.)
      if m.kind == 'turn' and str(intent.phase) != 'pending':
        self.assertAlmostEqual(intent.vTurn, m.v_turn, delta=0.5)

  def test_terminal_outcomes(self):
    """The human took the ramp (1) and La Jolla Village Drive (4) at 7-9 m/s against corner speeds under 2 m/s: open loop,
    both are skipped as too fast and rerouted. The keep onto the off-ramp (3) needs no slowing and is done. The drive leaves
    the route before Executive Way (5), which is named but never committed, and the off-route reroute follows."""
    outcomes = {}
    for e in self.run_['logged']:
      if e[0] == 'turnpilot.maneuver' and e[1]['what'] in ('done', 'skipped', 'missed'):
        maneuvers = self.run_['maneuvers'][e[1]['route_id']]
        i = original_index(maneuvers[e[1]['idx']], self.original)
        if i is not None:
          outcomes.setdefault(i, (e[1]['what'], e[1].get('cause')))
    self.assertEqual(outcomes, {1: ('skipped', 'tooFast'), 3: ('done', None), 4: ('skipped', 'tooFast')})
    phases = {}
    for i, intent in self.named():
      phases.setdefault(i, [])
      if not phases[i] or phases[i][-1] != str(intent.phase):
        phases[i].append(str(intent.phase))
    self.assertEqual(phases[1][-1], 'skipped')
    self.assertIn('executing', phases[3])
    self.assertEqual(phases[4][-1], 'skipped')
    self.assertNotIn('committed', phases[5])
    requests = [kw for name, kw in self.run_['logged'] if name == 'turnpilot.nav_request']
    self.assertEqual([r['reason'] for r in requests], ['skippedTurn', 'skippedTurn', 'offRoute'])

  def test_every_message_complete(self):
    self.assertGreater(len(self.intents), (DEMO_END - 1.) / DT)
    for intent in self.intents:
      self.assertEqual(intent.version, INTENT_VERSION)
      self.assertTrue(0. < intent.vTarget <= NO_CAP)
      self.assertFalse(math.isnan(intent.maneuverDistance) or math.isnan(intent.positionStd))
      if str(intent.state) in ('active', 'rerouting'):
        self.assertTrue(intent.routeId)
      if intent.maneuverIdx > 0 and str(intent.phase) != 'pending':
        self.assertNotEqual(str(intent.maneuverKind), 'none')
      for alert in intent.alerts:
        self.assertIn(alert.event, EVENT_NAMES)
        self.assertTrue(alert.text1)

  def test_alerts_listed_three_ticks(self):
    """WP11: each listing lasts at least 3 ticks, so selfdrived's 100 Hz loop cannot miss it."""
    runs: dict[tuple[int, str], int] = {}
    shortest = math.inf
    for intent in self.intents:
      listed = {(a.event, a.text1) for a in intent.alerts}
      for key in list(runs):
        if key not in listed:
          shortest = min(shortest, runs.pop(key))
      for key in listed:
        runs[key] = runs.get(key, 0) + 1
    self.assertGreaterEqual(shortest, 3)

  def test_each_alert_chimes(self):
    """K9: every skip, reroute, new route and prompt of the demo drive goes out on its own, after the one before it on its
    event has left the screen."""
    onroad = [intent for intent in self.intents if intent.state != 'idle' or intent.alerts][2:]
    self.assertGreater(sum(len(runs) for runs in listings(onroad).values()), 10)
    assert_each_chimes(self, self.intents[2:])  # the first two intents are the parked ticks, 0.5 s apart, with nothing listed

  def test_skip_text_reaches_the_phone(self):
    """Each too-fast skip of the drive opens a reroute request, and the status that carries the request names the skip in
    status.alert, so the phone can say why the car rerouted (the request alone says only skippedTurn)."""
    opened = [s for before, s in itertools.pairwise(self.run_['statuses'])
              if s['request'] is not None and (before['request'] is None or before['request']['seq'] != s['request']['seq'])]
    skips = [s for s in opened if s['request']['reason'] == 'skippedTurn']
    self.assertEqual(len(skips), 2)
    for status in skips:
      self.assertEqual(status['alert'], {'event': 'tpNavSkip', 'text': 'Turn skipped: too fast'})
      self.assertEqual(status['route']['state'], 'rerouting')

  def test_maneuver_events_logged(self):
    events = [kw for name, kw in self.run_['logged'] if name == 'turnpilot.maneuver']
    self.assertTrue({'pulse', 'done', 'skipped'} <= {e['what'] for e in events})
    for e in events:
      self.assertIn(e['route_id'], self.run_['maneuvers'])


# A closed-loop corner

class Seat:
  """Fills a test_executor.Sim's executor seat with navd: each step feeds the simulated car and model to navd's SubMaster,
  and, as modeld's desire helper does, reports each clearSeq applied in TurnPilotModelStatus. Also the route tracker."""

  def __init__(self, rig: Rig, extra=lambda t: []) -> None:
    self.rig, self.extra = rig, extra
    self.big = False
    self.applied: int | None = None
    self.progress = Progress(0., 1., 0., 0., 'ok', True, None)

  def update(self, sm, t: float) -> Progress:  # the tracker
    return self.progress

  def step(self, progress: Progress, sm: dict, now: float) -> Guidance:
    self.progress = progress
    model = messaging.new_message('modelV2')
    model.modelV2 = sm['modelV2']
    model.modelV2.big = self.big
    msgs = [event(name, now, model.modelV2 if name == 'modelV2' else body) for name, body in sm.items()]
    self.rig.t = now - DT
    self.rig.tick(msgs + self.extra(now))
    clear_seq = self.rig.navd.counters.clear_seq
    if clear_seq and clear_seq != self.applied:
      self.applied = clear_seq
      self.rig.params.put(MODEL_STATUS_KEY, model_status(applied=clear_seq, ok=True), block=True)
    return self.rig.navd.guidance

  def drain_events(self) -> list[dict]:
    return []


def overriding(t: float):
  """selfdriveState while the driver overrides (status car.pilot 'Overriding')."""
  msg = messaging.new_message('selfdriveState', valid=True)
  msg.selfdriveState.enabled = True
  msg.selfdriveState.state = 'overriding'
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def corner(rig: Rig, seat: Seat) -> Sim:
  """A route with a right turn at 300 m sent parked, then the car 180 m before the corner at 12 m/s."""
  rig.t = CLOCK - 5.
  rig.send(route_doc('corner'))
  sim = Sim(rig.navd.link.route.maneuvers, v=12., s=120.)
  sim.ex = seat
  return sim


class TestClosedLoop(Case):
  def drive(self, **kw):
    rig = self.rig(**kw)
    seat = Seat(rig, lambda t: [manager_state(t)])
    rig.navd.tracker_factory = lambda doc, start_s: seat
    return rig, seat, corner(rig, seat)

  def test_corner_runs_to_done(self):
    rig, _, sim = self.drive()
    sim.until(lambda g: rig.navd.executor is not None and rig.navd.executor.watch is not None, limit_s=60.)
    intents = rig.intents()
    self.assertIn('turnRight', {str(i.desire) for i in intents})
    self.assertGreater(intents[-1].pulseSeq, 0)
    self.assertEqual(intents[-1].clearSeq, 1)
    self.assertTrue(any(i.turnZone for i in intents))
    self.assertLess(min(i.vTarget for i in intents), sim.m.v_turn + 1.)
    whats = [e['what'] for e in rig.maneuver_events()]
    self.assertLess(whats.index('pulse'), whats.index('responded'))
    self.assertLess(whats.index('responded'), whats.index('done'))
    self.assertEqual(rising(intents, CLEAR_UNSUPPORTED.text1), 0)  # the desire helper reported the clear applied

  def test_signal_and_car_reach_the_phone(self):
    """status next.signal follows the corner's turn prompt: the prompt written at once, each change of its state alone
    (wanted, then on with the driver's blinker) within CAR_WRITE_S (review3 L3), and while the turn is near the car section
    is written on a change too, at most once per CAR_WRITE_S: here selfdrived's override, with nothing else changing, lands
    within CAR_WRITE_S, and so does its end."""
    override = [False]
    rig = self.rig()
    seat = Seat(rig, lambda t: [manager_state(t)] + ([overriding(t)] if override[0] else []))
    rig.navd.tracker_factory = lambda doc, start_s: seat
    sim = corner(rig, seat)
    status = rig.navd.link.status
    seen, writes = [], 0  # (state, car pilot, car blinker, phase) at each write
    wanted_t = None
    pilot_writes = []  # (s after the prompt, car pilot) at each write from the prompt on
    while sim.now < CLOCK + 60. and not (seen and seen[-1][3] == 'done'):
      seq = status.seq
      sim.tick()
      doc = status.last
      signal = doc['next']['signal'] if doc['next'] else None
      if status.seq != seq:
        writes += 1
        seen.append((signal and signal['state'], doc['car'] and doc['car']['pilot'], doc['car'] and doc['car']['blinker'],
                     doc['next'] and doc['next']['phase']))
        if wanted_t is not None and doc['car']:
          pilot_writes.append((sim.now - wanted_t, doc['car']['pilot']))
      if signal and signal['state'] == 'wanted' and wanted_t is None:
        wanted_t = sim.now
        self.assertEqual((signal['side'], signal['road'], signal['text']), ('right', 'Road 1', 'Signal right: Road 1'))
      if wanted_t is not None:
        override[0] = 0.25 <= sim.now - wanted_t < 1.5
        if sim.now - wanted_t >= 2.5:
          sim.blinkers = (False, True)
    self.assertIsNotNone(wanted_t)
    states = [state for state, *_ in seen]
    self.assertEqual([s for k, s in enumerate(states) if k == 0 or s != states[k - 1]][-3:], ['wanted', 'on', None])
    # the override and its end, each its own write while the prompt is up and nothing else changed, within CAR_WRITE_S
    pilots = [(state, pilot) for state, pilot, _, _ in seen if state == 'wanted']
    self.assertIn(('wanted', 'Overriding'), pilots)
    self.assertEqual(pilots[-1], ('wanted', 'Engaged'))
    override_t = next(t for t, pilot in pilot_writes if pilot == 'Overriding')
    self.assertLessEqual(override_t, 0.25 + CAR_WRITE_S + DT)
    self.assertLessEqual(next(t for t, pilot in pilot_writes if t > override_t and pilot == 'Engaged'), 1.5 + CAR_WRITE_S + DT)
    self.assertIn(('on', 'Engaged', 'Right'), [(state, pilot, blinker) for state, pilot, blinker, _ in seen])

  def no_signal(self, case: str) -> dict:
    """R6: next.signal is null while the car does not play the prompt: off the route (the link reroutes) or without a
    position (s_std not finite). The corner's prompt is up, then the car parks and loses the route or its position."""
    rig, _, sim = self.drive()
    status = rig.navd.link.status
    sim.until(lambda g: (status.last['next'] or {}).get('signal') is not None, limit_s=30.)
    self.assertEqual(status.last['next']['signal']['state'], 'wanted')
    sim.follow_cap, sim.v, sim.a = False, 0., 0.
    if case == 'off route':
      sim.off_route = 'lateral'
    else:
      sim.s_std = math.inf
    sim.tick(10)
    self.assertIsNone(status.last['next']['signal'] if status.last['next'] else None)
    return status.last

  def test_no_signal_off_route(self):
    self.assertEqual(self.no_signal('off route')['route']['state'], 'rerouting')

  def test_no_signal_without_a_position(self):
    self.assertEqual(self.no_signal('no position')['route']['state'], 'active')

  def test_cap_and_watch_outlive_a_replacement(self):
    """A new route that arrives as a turn ends waits until the turn's speed cap and over-rotation watch end (WP7)."""
    rig, _, sim = self.drive()
    sim.until(lambda g: rig.navd.executor is not None and rig.navd.executor.watch is not None, limit_s=60.)
    old = rig.navd.link.route
    rig.params.put(ROUTE_KEY, route_doc('next', parent='corner'), block=True)
    rig.navd.next_poll = -math.inf
    held = []
    while True:
      sim.tick()
      if not rig.navd.winding:
        break
      held.append((rig.navd.link.route is old, rig.navd.link.state, rig.navd.stepped, rig.intents()[-1].vTarget))
    self.assertGreater(len(held), 3)
    self.assertTrue(all(same and stepped for same, _, stepped, _ in held))
    self.assertEqual(held[-1][1], 'replace_pending')
    self.assertLess(held[0][3], sim.m.v_turn + 1.)  # the turn's cap still holds 6 m past the vertex
    sim.tick(2)
    self.assertEqual(rig.navd.link.route.doc.id, 'next')

  def test_replacement_starts_where_the_car_is(self):
    """N7: a replacement sent as the corner is committed, parsed with the car's pose 5 m before the vertex, waits while the
    turn winds down and takes over 20-40 m past it. Its tracker starts where the car is then, not where the document was
    parsed (with no fix in the last 2 s, position.py dead-reckoned from there, the turn just taken 5 m ahead: "Turn skipped:
    too close at start" and a reroute), and its alert names the maneuver still ahead, not the turn just taken."""
    rig = self.rig()
    fixes: list[tuple[float, float]] = []
    seat = Seat(rig, lambda t: [manager_state(t)] + [gps_message(EXTERNAL, t, *fix) for fix in fixes])
    starts = []

    def tracker(doc, start_s):
      starts.append((doc.id, start_s))
      return seat

    rig.navd.tracker_factory = tracker
    sim = corner(rig, seat)
    sim.until(lambda g: g.phase == 'committed' and sim.d <= 5.5, limit_s=60.)
    fixes.append((ORIGIN[0] + sim.s / METERS_PER_DEGREE, ORIGIN[1]))  # on the first leg, north of the start
    sim.tick()
    # the same road to the corner and past it, then right where the corner route goes left
    rig.params.put(ROUTE_KEY, route_doc('next', legs=[(0, 300), (90, 300), (180, 300)], parent='corner'), block=True)
    rig.navd.next_poll = -math.inf
    sim.tick(2)
    fixes.clear()
    parsed = rig.navd.link.deferred
    self.assertIsNotNone(parsed)
    self.assertAlmostEqual(parsed[1][0].result.start_s, 295., delta=1.5)  # parsed with the pose: 5 m before the vertex
    sim.until(lambda g: rig.navd.link.current_id == 'next', limit_s=20.)
    taken_at = sim.s
    self.assertGreater(taken_at - sim.m.s, 15.)
    sim.tick()
    self.assertEqual(starts[-1][0], 'next')
    # both at once, so a failure shows both: the tracker's start (the car's s then, within 2 m) and the takeover's alert
    start_s = starts[-1][1]
    self.assertEqual((start_s is not None and abs(start_s - taken_at) <= 2., rig.navd.link.last_alert.text1),
                     (True, 'New route: Turn right: Road 2'), f'start_s {start_s}, the car at {taken_at:.1f}')

  def test_arrival_as_a_turn_ends_keeps_the_cap(self):
    """Arrival 40 m past the corner: the link arrives on the tick the turn ends, and navd keeps stepping the executor, its
    cap to 10 m past the vertex and its watch to 30 m, before it goes idle (WP7)."""
    rig = self.rig()
    seat = Seat(rig, lambda t: [manager_state(t)])
    rig.navd.tracker_factory = lambda doc, start_s: seat
    rig.t = CLOCK - 5.
    rig.send(app_doc([(0, 300), (90, 40)], id='arrive'))
    sim = Sim(rig.navd.link.route.maneuvers, v=12., s=120.)
    sim.ex = seat
    sim.until(lambda g: rig.navd.link.state == 'arrived', limit_s=60.)
    self.assertTrue(rig.navd.winding)
    wound = []
    while rig.navd.winding:
      sim.tick()
      wound.append((sim.d, rig.navd.stepped, rig.intents()[-1].vTarget))
    self.assertTrue(all(stepped for _, stepped, _ in wound))
    self.assertTrue(all(v < sim.m.v_turn + 1. for d, _, v in wound if d > -9.))  # the turn's cap, now on an arrived route
    self.assertLess(wound[-1][0], -20.)
    sim.tick()
    self.assertFalse(rig.navd.stepped)
    self.assertEqual(rig.intents()[-1].vTarget, NO_CAP)

  def test_wind_down_hold_is_bounded(self):
    """A car stopped past the corner never ends the 30 m watch: a cancel waits WIND_HOLD_S at most."""
    rig, _, sim = self.drive()
    sim.until(lambda g: rig.navd.winding, limit_s=60.)
    sim.v_set = 0.
    rig.params.put(ROUTE_KEY, {'v': 1, 'cancel': True, 'id': 'corner'}, block=True)
    rig.navd.next_poll = -math.inf
    sim.tick(round((WIND_HOLD_S - 1.) / DT))
    self.assertEqual(sim.v, 0.)
    self.assertEqual((rig.navd.link.route.doc.id, rig.navd.stepped), ('corner', True))
    self.assertIsNotNone(rig.navd.executor.watch)  # never ends while the car stands
    sim.tick(round(2. / DT))
    self.assertIsNone(rig.navd.link.route)
    self.assertEqual(rig.intents()[-1].vTarget, NO_CAP)

  def test_model_flip_mid_route_one_prompt(self):
    """The stepping executor owns the prompt (re-pulse, or TAKE CONTROL mid-turn); navd raises none of its own."""
    rig, seat, sim = self.drive()
    sim.tick(round(READY_S / DT))
    self.assertTrue(rig.navd.stepped)
    seat.big = True
    sim.tick(round(2 * CHIME_GAP_S / DT))  # the executor paces its prompts CHIME_GAP_S apart
    self.assertTrue(rig.navd.profiles.big)
    self.assertEqual(rising(rig.intents(), MODEL_CHANGED.text1), 1)
    self.assertIn('modelChanged', [e['what'] for e in rig.maneuver_events()])

  def test_model_flip_before_the_gate_rebuilds(self):
    """A flip while the executor waits for the resume prompt: navd raises the prompt and rebuilds the executor."""
    rig, seat, sim = self.drive()
    rig.selfdrive = False  # selfdrived not up yet: the resume prompt waits to be listed, and the executor with it
    sim.tick(round(READY_S / DT))
    built = rig.navd.executor
    self.assertIsInstance(built, Executor)
    self.assertFalse(rig.navd.stepped)
    seat.big = True
    sim.tick(2)
    rig.selfdrive = True
    sim.tick(round(4 * CHIME_GAP_S / DT))  # navd's notice goes out after the executor's prompts, which go ahead of it (K9)
    self.assertIsNot(rig.navd.executor, built)
    self.assertEqual(rig.navd.executor.profile, rig.navd.profiles.profile)
    self.assertEqual(rising(rig.intents(), MODEL_CHANGED.text1), 1)

  def test_without_long_control(self):
    rig, _, sim = self.drive(long_control=False)
    # a notice: after "Resuming route to ...", and after the executor's own prompts, which go ahead of it (K9)
    sim.tick(round((READY_S + 10.) / DT))
    self.assertFalse(rig.navd.executor.long_control)
    self.assertEqual(rising(rig.intents(), NO_SPEED_CONTROL.text1), 1)

  def test_unpulsed_turn_cap_outlives_a_replacement(self):
    """Openpilot lateral off: the driver takes the corner, no pulse goes out, and the turn ends done unpulsed (ladder K6),
    its cap held by odometry to 10 m past the vertex (executor.passing). A new route that arrives then waits for that cap
    as for a committed turn's."""
    rig, _, sim = self.drive()
    sim.lat_active, sim.driver_turn_at = False, 6.
    sim.until(lambda g: rig.navd.executor is not None and rig.navd.executor.passing is not None, limit_s=60.)
    self.assertIsNone(rig.navd.executor.watch)  # nothing was committed
    old = rig.navd.link.route
    rig.params.put(ROUTE_KEY, route_doc('next', parent='corner'), block=True)
    rig.navd.next_poll = -math.inf
    held = []
    while sim.d > -RELEASE_M - 2.:
      d = sim.d
      sim.tick()
      held.append((d, rig.navd.link.route is old, rig.navd.stepped, rig.intents()[-1].vTarget))
    capped = [h for h in held if h[0] > -RELEASE_M + 1.]
    self.assertGreater(len(capped), 3)
    self.assertTrue(all(same and stepped for _, same, stepped, _ in capped))
    self.assertTrue(all(v < sim.m.v_turn + 1. for _, _, _, v in capped))  # the turn's cap, the replacement waiting
    sim.tick(2)
    self.assertEqual(rig.navd.link.route.doc.id, 'next')


class Plannerd:
  """plannerd on the closed loop: the longitudinal planner (NavSpeed in it, U13) reads navd's last intent and the simulated
  car each navd tick, and its longitudinalPlanSP (source and vTarget, as publish_longitudinal_plan_sp writes them) goes to
  navd with the next tick's inputs."""

  def __init__(self, rig: Rig, v_cruise: float = 12.) -> None:
    self.rig, self.v_cruise = rig, v_cruise
    self.planner = LongitudinalPlanner(*toyota_params(), init_v=v_cruise)
    self.sim: Sim | None = None
    self.seen = 0  # navd intents already handed to the planner

  def fault(self) -> None:
    """A NavSpeed fault until restore(): its outputs are stock (no cap, no clip)."""
    self.profile, self.planner.nav_speed.profile = self.planner.nav_speed.profile, None

  def restore(self) -> None:
    """The fault clears: NavSpeed applies the cap again after RECOVER_FRAMES clean frames."""
    self.planner.nav_speed.profile = self.profile

  def __call__(self, t: float) -> list:
    sent = self.rig.pm.sent
    for service, data in sent[self.seen:]:
      if service == TP_INTENT:
        feed(self.planner, messaging.log_from_bytes(data))
    self.seen = len(sent)
    sim = self.sim
    self.planner.update(planner_sm(sim.v, self.v_cruise, a=sim.a, model=plan_model(max(sim.v, 0.1), 0.), enabled=True))
    plan = custom.LongitudinalPlanSP.new_message()
    plan.longitudinalPlanSource = self.planner.source
    plan.vTarget = float(self.planner.output_v_target)
    return [event('longitudinalPlanSP', t, plan)]


def route_writes(test: unittest.TestCase) -> list[dict]:
  """The route section of every status document the link writes from now on, in order."""
  writes: list[dict] = []
  real = link_module.StatusWriter.write

  def write(writer, doc, key, now, refresh):
    wrote = real(writer, doc, key, now, refresh)
    if wrote:
      writes.append({**copy.deepcopy(doc['route']), 'request': copy.deepcopy(doc['request'])})
    return wrote

  test.enterContext(patch.object(link_module.StatusWriter, 'write', write))
  return writes


class TestPhoneContract(Case):
  """The companion's contract additions through the real navd and its executor (research/integ/xcheck/APP_FINDINGS.md,
  'Car-side changes'): route.waiting, a cancel naming the waiting document, and route.turns."""

  def missed(self) -> tuple[Rig, Sim]:
    """The corner with a model that never takes the pulse: the car goes straight on, the executor reports the missed turn
    and the link reroutes while the turn's cap and watch wind down (navd.winding)."""
    rig = self.rig()
    seat = Seat(rig, lambda t: [manager_state(t)])
    rig.navd.tracker_factory = lambda doc, start_s: seat
    sim = corner(rig, seat)
    sim.responds = False
    sim.until(lambda g: rig.navd.link.state == 'rerouting', limit_s=60.)
    self.assertTrue(rig.navd.winding)
    return rig, sim

  @staticmethod
  def send(rig: Rig, doc: dict) -> None:
    rig.params.put(ROUTE_KEY, doc, block=True)
    rig.navd.next_poll = -math.inf

  def test_cancel_naming_the_waiting_answer_ends_guidance(self):
    """APP_FINDINGS trip-end-ignored-while-answer-waits: after a missed turn the phone answers the reroute while the turn
    winds down, so the answer waits (route.waiting). The driver taps End and the phone cancels the id it sent. Guidance
    ends as the wind-down ends: the answer never takes over, nor goes back into the route param, and is not taken again."""
    rig, sim = self.missed()
    link = rig.navd.link
    self.send(rig, route_doc('answer', legs=[(0, 600), (90, 300)], answers=link.request.seq, parent='corner'))
    sim.tick(3)
    route = link.status.last['route']
    self.assertEqual((route['id'], route['state'], route['running'], route['waiting']), ('corner', 'rerouting', 'corner', 'answer'))
    self.send(rig, {'v': 1, 'cancel': True, 'id': 'answer'})
    held = []
    for _ in range(round((WIND_HOLD_S + 1.) / DT)):
      sim.tick()
      held.append(link.current_id)
    self.assertNotIn('answer', held)
    status = link.status.last
    self.assertEqual((link.route, link.deferred, status['request']), (None, None, None))
    self.assertEqual((status['route']['id'], status['route']['state'], status['route']['reason'], status['route']['running'],
                      status['route']['waiting']), ('corner', 'ended', 'cancelled', None, None))
    self.assertIn('answer', status['abandoned'])
    self.assertIsNone(rig.params.get(ROUTE_KEY))  # the answer was not put back for a restarted navd to drive
    self.assertEqual(rig.intents()[-1].vTarget, NO_CAP)
    self.assertEqual(rising(rig.intents(), 'No new route'), 0)
    self.send(rig, route_doc('answer', legs=[(0, 600), (90, 300)], answers=1, parent='corner'))  # resent on a reconnect
    sim.tick(3)
    self.assertEqual((link.route, link.status.last['route']['reason']), (None, 'abandoned'))

  def test_answer_waits_then_takes_over(self):
    """Without the cancel, route.waiting names the answer until it takes over as the wind-down ends."""
    rig, sim = self.missed()
    link = rig.navd.link
    self.send(rig, route_doc('answer', legs=[(0, 600), (90, 300)], answers=link.request.seq, parent='corner'))
    waiting = []
    for _ in range(round((WIND_HOLD_S + 1.) / DT)):
      sim.tick()
      route = link.status.last['route']
      waiting.append((route['id'], route['state'], route['waiting']))
    self.assertIn(('corner', 'rerouting', 'answer'), waiting)
    self.assertEqual(waiting[-1], ('answer', 'active', None))

  def test_turns_while_navd_lacks_the_car(self):
    """route.turns 'driver' with route.reason 'degraded' once navd has waited START_WAIT_S for this drive's CarParams, for
    as long as that lasts, and 'car' again once the executor is built."""
    writes = route_writes(self)
    rig = self.rig(long_control=None)
    rig.t = CLOCK - 5.
    rig.send(route_doc('facts'))
    rig.navd.tracker_factory = lambda doc, start_s: Seat(rig)
    rig.run(START_WAIT_S - 1., lambda t: inputs(t))
    self.assertEqual({(w['state'], w['reason'], w['turns']) for w in writes if w['id'] == 'facts'}, {('active', None, 'car')})
    rig.run(13., lambda t: inputs(t))
    self.assertEqual((writes[-1]['state'], writes[-1]['reason'], writes[-1]['turns']), ('active', 'degraded', 'driver'))
    self.assertEqual(rig.navd.link.status.last['route']['turns'], 'driver')  # still, 10 s on
    rig.params.put(CAR_PARAMS_KEY, car_params(), block=True)
    rig.run(1., lambda t: inputs(t))
    self.assertIsInstance(rig.navd.executor, Executor)
    self.assertEqual((writes[-1]['state'], writes[-1]['reason'], writes[-1]['turns']), ('active', None, 'car'))


class TestCapLost(Case):
  """navd stops pulsing, loudly, while plannerd does not apply its cap (a NavSpeed fault): the driver takes the turns."""

  def drive(self, fault_at=None, keep_speed: bool = False, fault_s: float = math.inf):
    """The corner with plannerd in the loop, NavSpeed faulting once fault_at(rig) holds. Then the car keeps its speed
    (keep_speed: the planner's target is the set speed again), or slows for the corner all the same, as behind a car that
    turns there too: the case where the skip test cannot tell that no cap is applied."""
    rig = self.rig()
    plannerd = Plannerd(rig)
    seat = Seat(rig, lambda t: [manager_state(t)] + plannerd(t))
    rig.navd.tracker_factory = lambda doc, start_s: seat
    sim = plannerd.sim = corner(rig, seat)
    lost, faulted = [], None

    def step(g) -> bool:
      nonlocal faulted
      if faulted is None and fault_at is not None and fault_at(rig):
        faulted = sim.now
        plannerd.fault()
        sim.follow_cap = not keep_speed
        lost.append(('fault', len(sim.edges)))
      elif faulted is not None and sim.now - faulted >= fault_s:
        plannerd.restore()
        faulted = math.inf
      lost.append(rig.navd.cap_lost)
      return sim.d < -RELEASE_M - 5.
    sim.until(step, limit_s=60.)
    return rig, sim, lost

  def test_fault_stops_the_pulses(self):
    rig, sim, _ = self.drive(fault_at=lambda rig: True)
    self.assertTrue(rig.navd.cap_lost)
    self.assertEqual(sim.edges, [])  # no edge went out: openpilot did not steer into the corner on navd's word
    intents = rig.intents()
    self.assertEqual(rising(intents, CAP_LOST.text1), 1)
    self.assertIn((EVENT_IDS['tpNavHandback'], CAP_LOST.text1), {(a.event, a.text1) for i in intents for a in i.alerts})
    self.assertEqual(rising(intents, CAP_LOST_MID_TURN.text2), 0)
    whats = [e['what'] for e in rig.maneuver_events()]
    self.assertNotIn('pulse', whats)
    self.assertIn('missed', whats)  # the driver did not turn, the car went straight on: the missed path reroutes, loudly

  def test_status_says_the_driver_takes_the_turns(self):
    """route.turns 'driver' with route.reason 'capLost' while plannerd does not apply the cap (APP_FINDINGS F7)."""
    writes = route_writes(self)
    self.drive(fault_at=lambda rig: True)
    shown = [(w['state'], w['reason'], w['turns']) for w in writes if w['id'] == 'corner']
    self.assertIn(('active', 'capLost', 'driver'), shown)
    lost = shown.index(('active', 'capLost', 'driver'))
    self.assertNotIn(('active', None, 'car'), shown[lost:])

  def test_healthy_planner_keeps_the_cap(self):
    rig, sim, lost = self.drive()
    self.assertFalse(any(lost))  # the planner's target never stood above navd's cap
    self.assertGreater(len(sim.edges), 0)
    self.assertEqual(rising(rig.intents(), CAP_LOST.text1), 0)
    self.assertIn('done', [e['what'] for e in rig.maneuver_events()])

  def test_short_fault_recovers(self):
    """A NavSpeed fault of half a second as the cap starts to bind, 80 m out: navd suspends the edges, says so, and takes
    them up again once turnPilot is seen binding at its cap, so the turn is pulsed and taken."""
    rig, sim, lost = self.drive(fault_at=lambda rig: rig.intents()[-1].vTarget < 11.5, fault_s=0.5)
    flags = [x for x in lost if not isinstance(x, tuple)]
    self.assertTrue(any(flags))
    self.assertFalse(flags[-1])  # back before the corner
    self.assertGreater(len(sim.edges), 0)
    sim.tick(round(NOTICE_WAIT_MAX_S / DT))
    intents = rig.intents()
    self.assertEqual((rising(intents, CAP_LOST.text1), rising(intents, CAP_BACK.text1)), (1, 1))
    self.assertIn('done', [e['what'] for e in rig.maneuver_events()])

  def test_fault_mid_turn_takes_control(self):
    """A fault after the pulse: no further edge, and TAKE CONTROL, since the car is in the turn with no cap."""
    rig, sim, lost = self.drive(fault_at=lambda rig: isinstance(rig.navd.executor, Executor) and rig.navd.executor.committed,
                                keep_speed=True)
    edges = next(n for x, n in (e for e in lost if isinstance(e, tuple)))
    self.assertGreater(edges, 0)
    self.assertEqual(len(sim.edges), edges)
    intents = rig.intents()
    self.assertEqual(rising(intents, CAP_LOST_MID_TURN.text1), 1)
    self.assertIn((EVENT_IDS['tpNavTakeControl'], CAP_LOST_MID_TURN.text2),
                  {(a.event, a.text2) for i in intents for a in i.alerts})
    self.assertEqual(rising(intents, CAP_LOST.text1), 0)


@functools.cache
def corner_intents() -> list[bytes]:
  with OpenpilotPrefix(), patch.object(navd_module.cloudlog, 'event'):
    rig = Rig()
    seat = Seat(rig, lambda t: [manager_state(t)])
    rig.navd.tracker_factory = lambda doc, start_s: seat
    sim = corner(rig, seat)
    sim.until(lambda g: rig.navd.executor is not None and rig.navd.executor.watch is not None, limit_s=60.)
    sim.tick(40)
    rig.close()
    return [bytes(m.as_builder().to_bytes()) for m in rig.intents()]


def hold(rig: Rig) -> None:
  """Openpilot longitudinal: moving, then held at standstill while the model wants to go, then off again. The hold outlasts
  a turn prompt listed as it starts, which the RES prompt waits for on the prompt event (K9)."""
  rig.run(READY_S, lambda t: inputs(t, 5.))
  rig.run(4., lambda t: inputs(t, 0., standstill=True, cruise_standstill=True, model=make_model(v=0.1, accel=0.5)))
  rig.run(1., lambda t: inputs(t, 1.))


def follow(rig: Rig, route_id: str) -> None:
  """Send a route parked and follow it from its start (Seat's tracker) once onroad."""
  rig.t = CLOCK - 5.
  rig.send(route_doc(route_id))
  rig.navd.tracker_factory = lambda doc, start_s: Seat(rig)


@functools.cache
def holding_intents() -> list[bytes]:
  """A route followed with openpilot longitudinal: the car holds at standstill while the model wants to go (plan 5.10)."""
  with OpenpilotPrefix(), patch.object(navd_module.cloudlog, 'event'):
    rig = Rig()
    follow(rig, 'hold')
    hold(rig)
    rig.close()
    return [bytes(m.as_builder().to_bytes()) for m in rig.intents()]


class TestIntentFields(unittest.TestCase):
  def test_every_field_filled(self):
    """Every CustomReserved19 field takes a value other than its default somewhere in the demo drive, the closed-loop corner
    or the RES hold, except the fault fields, which only navd's own failures set."""
    intents = demo_intents() + [messaging.log_from_bytes(b, custom.CustomReserved19) for b in corner_intents() + holding_intents()]
    default = custom.CustomReserved19.new_message()
    unset = []
    for name in custom.CustomReserved19.schema.fieldnames:
      if name == 'alerts':
        filled = any(len(i.alerts) for i in intents)
      else:
        filled = any(getattr(i, name) != getattr(default, name) for i in intents)
      if not filled:
        unset.append(name)
    self.assertEqual(set(unset), BY_DESIGN_DEFAULT)


# No turn timing profile

class TestNoProfile(Case):
  def test_handback_reaches_the_driver(self):
    """navd started without a turn timing profile: the running model's measured profile is broken. plannerd's NavSpeed and
    selfdrived's alert texts read only provisional.json, which loads. A route sent mid-drive is shown but not executed:
    navd's handback goes through the real NavSpeed into longitudinalPlanSP.events, selfdrived's alert shows its text, which
    names the cause, and NavSpeed never caps. (With provisional.json broken too, see the next test.)"""
    broken = tuning.ProfileError('the running model profile: schema must be 1, got 2')
    with patch.object(navd_module.tuning, 'ProfileTracker', side_effect=broken), patch.object(navd_module.cloudlog, 'exception'):
      rig = self.rig()
    self.assertIsNone(rig.navd.profiles)
    planner = LongitudinalPlanner(*toyota_params(), init_v=12.)
    view = tp_events.IntentAlerts()  # selfdrived's view of the intent
    view.reader = FakeReader()
    rig.run(2., lambda t: inputs(t))
    rig.params.put(ROUTE_KEY, route_doc('noProfile'), block=True)  # mid-drive
    rig.navd.next_poll = -math.inf
    seen, shown, caps = len(rig.pm.sent), [], []
    for _ in range(round(8. / DT)):
      rig.tick(inputs(rig.t + DT))
      for service, data in rig.pm.sent[seen:]:
        if service == TP_INTENT:
          msg = messaging.log_from_bytes(data)
          feed(planner, msg)
          view.reader.send(msg.customReserved19)
      seen = len(rig.pm.sent)
      planner.update(planner_sm(10., 12., model=plan_model(10., 0.), enabled=True))
      caps.append(planner.nav_speed.v_target)
      view.reader.now = rig.t
      view.poll(rig.t)
      if custom.OnroadEventSP.EventName.tpNavHandback in planner.events_sp.names:
        shown.append(view.text(custom.OnroadEventSP.EventName.tpNavHandback, rig.t))
    self.assertIsNotNone(rig.navd.link.route)
    self.assertEqual(set(shown), {(NO_PROFILE.text1, '')})
    self.assertGreater(len(shown), 3)
    self.assertFalse(planner.nav_speed.faulted)
    self.assertTrue(all(cap == NO_CAP for cap in caps))

  def test_status_says_the_driver_takes_the_turns(self):
    """route.turns 'driver' with route.reason 'noProfile' from the route's first status write, for as long as navd runs
    without a profile, parked or driving (APP_FINDINGS F7: not a 10 s notice)."""
    writes = route_writes(self)
    broken = tuning.ProfileError('the running model profile: schema must be 1, got 2')
    with patch.object(navd_module.tuning, 'ProfileTracker', side_effect=broken), patch.object(navd_module.cloudlog, 'exception'):
      rig = self.rig()
    rig.t = CLOCK - 5.
    rig.send(route_doc('noProfile'))
    rig.run(30., lambda t: inputs(t))
    self.assertEqual({(w['state'], w['reason'], w['turns']) for w in writes if w['id'] == 'noProfile'},
                     {('active', 'noProfile', 'driver')})
    self.assertEqual(rig.navd.link.status.last['route']['turns'], 'driver')

  def test_broken_provisional_handback_reaches_the_driver(self):
    """provisional.json itself broken: navd, plannerd's NavSpeed and selfdrived's view all lack a profile. NavSpeed faults as
    plannerd starts and hands back once, and its outputs stay stock for the drive, but it still relays what navd lists. A route
    sent mid-drive is shown, not executed: navd's no-profile handback goes into longitudinalPlanSP.events after NavSpeed's own,
    and selfdrived shows it with the cause on its second line."""
    handback = custom.OnroadEventSP.EventName.tpNavHandback
    with broken_provisional(), patch.object(navd_module.cloudlog, 'exception'), patch.object(tp_events, 'cloudlog'), \
         patch.object(tp_events, '_view', None), patch.object(tp_events, '_view_failed', False), \
         patch.object(tp_events, '_profile_broken', False):
      rig = self.rig()
      self.assertIsNone(rig.navd.profiles)
      planner = LongitudinalPlanner(*toyota_params(), init_v=12.)
      self.assertTrue(planner.nav_speed.faulted)
      route_at = round(2. / DT)
      seen, listed, caps, sources = len(rig.pm.sent), [], [], []
      for k in range(round(10. / DT)):
        if k == route_at:
          rig.params.put(ROUTE_KEY, route_doc('brokenProvisional'), block=True)  # mid-drive
          rig.navd.next_poll = -math.inf
        rig.tick(inputs(rig.t + DT))
        for service, data in rig.pm.sent[seen:]:
          if service == TP_INTENT and planner.nav_speed.reader is not None:
            feed(planner, messaging.log_from_bytes(data))
        seen = len(rig.pm.sent)
        planner.update(planner_sm(10., 12., model=plan_model(10., 0.), enabled=True))
        caps.append(planner.nav_speed.v_target)
        sources.append(planner.source)
        if handback in [e.name for e in planner.events_sp.to_msg()]:  # longitudinalPlanSP.events
          listed.append(k)
      shown = tp_events.TP_EVENTS_SP[handback][ET.PERMANENT](toyota_params()[0], car.CarState.new_message(), {}, False, 0, 0)
    self.assertIsNotNone(rig.navd.link.route)
    self.assertEqual(rising(rig.intents(), NO_PROFILE.text1), 1)
    self.assertEqual(listed[:HANDBACK_FRAMES], list(range(HANDBACK_FRAMES)))  # NavSpeed's own, as plannerd starts
    relayed = [k for k in listed if k > route_at]
    self.assertGreaterEqual(len(relayed), HANDBACK_FRAMES, "navd's no-profile handback never reached longitudinalPlanSP.events")
    self.assertEqual((shown.alert_text_1, shown.alert_text_2), (NAV_STOPPED[0], PROFILE_UNREADABLE))
    self.assertTrue(all(cap == NO_CAP for cap in caps))
    self.assertNotIn(LPS.turnPilot, sources)
    self.assertEqual((planner.nav_speed.faults, planner.nav_speed.faulted), (1, True))

  def test_hold_is_stock(self):
    """A route shown but never executed is no route for the car: held at standstill while the model wants to go, navd
    raises no RES prompt and leaves holdPrompt false, so stock's resumeRequired stays (DRV-1), and nothing holds the
    handback back."""
    with patch.object(navd_module.tuning, 'ProfileTracker', side_effect=tuning.ProfileError('broken')), \
         patch.object(navd_module.cloudlog, 'exception'):
      rig = self.rig()
    follow(rig, 'noProfileHold')
    hold(rig)
    intents = rig.intents()
    self.assertIsNotNone(rig.navd.tracking)
    self.assertFalse(any(i.holdPrompt for i in intents))
    self.assertEqual(rising(intents, RES_TEXT), 0)
    self.assertEqual(rising(intents, NO_PROFILE.text1), 1)
    self.assertFalse(any(i.fault for i in intents))


# Resume, the car's facts, freshness

class TestResume(Case):
  def test_hold_prompt_with_route(self):
    intents = [messaging.log_from_bytes(b, custom.CustomReserved19) for b in holding_intents()]
    held = [i.holdPrompt for i in intents]
    self.assertTrue(any(held))
    for i in intents:
      self.assertEqual(i.holdPrompt, any(a.text1 == RES_TEXT for a in i.alerts))
    self.assertFalse(held[-1])
    self.assertEqual(rising(intents, RES_TEXT), 1)

  def test_no_hold_prompt_without_route(self):
    """DRV-1: with no route navd behaves as stock. The same hold raises no RES prompt and leaves holdPrompt false, so U19
    keeps stock's resumeRequired as it is (test_no_route_parity runs the whole chain)."""
    rig = self.rig()
    hold(rig)
    self.assertFalse(any(i.holdPrompt for i in rig.intents()))
    self.assertEqual(rising(rig.intents(), RES_TEXT), 0)
    self.assertFalse(any(len(i.alerts) for i in rig.intents()))

  def test_no_hold_prompt_without_long_control(self):
    rig = self.rig(long_control=False)
    rig.run(READY_S + 2., lambda t: inputs(t, 0., standstill=True, cruise_standstill=True, model=make_model(v=0.1, accel=0.5)))
    self.assertFalse(any(i.holdPrompt for i in rig.intents()))


class TestCarFacts(Case):
  def onroad_route(self, rig: Rig, seconds: float = READY_S) -> None:
    rig.t = CLOCK - 5.
    rig.send(route_doc('facts'))
    rig.navd.tracker_factory = lambda doc, start_s: Seat(rig)
    rig.run(seconds, lambda t: inputs(t))

  def test_executor_built_from_car_facts(self):
    rig = self.rig(max_lateral_accel=2.2, status=model_status(q=100))
    rig.params.put_bool(RHD_KEY, True, block=True)
    rig.params.put(LANE_TIMER_KEY, -1, block=True)
    self.onroad_route(rig)
    ex = rig.navd.executor
    self.assertIsInstance(ex, Executor)
    self.assertEqual((ex.q, ex.car_curb, ex.long_control, ex.lane_changes), (100, 'left', True, False))
    self.assertEqual(ex.curb, 'right')  # lanes are read from the route's own driving side, the mismatch said (EX-17)
    self.assertAlmostEqual(ex.max_lateral_accel, 2.2, places=5)  # Float32 in CarParams
    self.assertIs(ex.resume, rig.navd.car.resume)
    rig.params.put(MODEL_STATUS_KEY, model_status(q=120), block=True)
    rig.run(1., lambda t: inputs(t))
    self.assertEqual(ex.q, 120)

  def test_waits_for_car_params(self):
    rig = self.rig(long_control=None)
    self.onroad_route(rig, START_WAIT_S - 1.)
    self.assertIsNone(rig.navd.executor)
    self.assertTrue(all(i.vTarget == NO_CAP and str(i.desire) == 'none' for i in rig.intents()))
    self.assertEqual(rising(rig.intents(), degraded(CAR_PARAMS_KEY).text1), 0)  # quiet while the car starts
    rig.run(3., lambda t: inputs(t))
    self.assertEqual(rising(rig.intents(), degraded(CAR_PARAMS_KEY).text1), 1)
    rig.params.put(CAR_PARAMS_KEY, car_params(), block=True)
    rig.run(1., lambda t: inputs(t))
    self.assertIsInstance(rig.navd.executor, Executor)

  def test_waits_for_inputs(self):
    rig = self.rig()
    rig.t = CLOCK - 5.
    rig.send(route_doc('facts'))
    rig.navd.tracker_factory = lambda doc, start_s: Seat(rig)
    rig.run(READY_S)
    self.assertIsNotNone(rig.navd.car.params)
    self.assertIsNone(rig.navd.executor)  # modeld, controlsd and the rest not up yet: no executor, and no alarm
    self.assertEqual(rising(rig.intents(), degraded('carState').text1), 0)
    rig.run(1., lambda t: inputs(t))
    self.assertIsInstance(rig.navd.executor, Executor)

  def test_stale_input_announced_once(self):
    rig = self.rig()
    self.onroad_route(rig)
    self.assertTrue(rig.navd.stepped)
    rig.run(6., lambda t: [m for m in inputs(t) if m.which() != 'modelV2'])  # the prompt event is busy for a while at the start
    self.assertTrue(rig.navd.stepped)  # the executor keeps stepping: a turn is never dropped
    self.assertEqual(rising(rig.intents(), degraded('modelV2').text1), 1)

  def test_car_params_reread_each_drive(self):
    rig = self.rig()
    self.onroad_route(rig)
    self.assertTrue(rig.navd.executor.long_control)
    rig.run(1., started=False, dt=0.5)
    rig.params.put(CAR_PARAMS_KEY, car_params(long_control=False), block=True)
    rig.run(1., lambda t: inputs(t))
    self.assertIsNone(rig.navd.executor)  # waits CAR_PARAMS_WAIT_S for this drive's CarParams
    rig.run(READY_S - 1., lambda t: inputs(t))
    self.assertFalse(rig.navd.executor.long_control)


class TestStartPrompts(Case):
  def test_simultaneous_prompts_all_listed(self):
    """Notices raised together at the start of a drive all go out, one after another, each once, and none cut: each alert
    on one event takes about ALERT_DURATION + CHIME_MARGIN_S (K9). navd's notices are on tpNavInfo, so the prompt event
    carries only what the driver acts on: "Resuming route to destination", then the executor's turn prompt."""
    rig = self.rig(long_control=False, status=model_status(layout='unknown'))
    rig.t = CLOCK - 5.
    rig.send(route_doc('start'))
    rig.navd.tracker_factory = lambda doc, start_s: Seat(rig)
    start = len(rig.intents())
    rig.run(16., lambda t: inputs(t) + [manager_state(t, running=False)])
    intents = rig.intents()[start:]
    notices = [text for text, _, _ in listings(intents)[EVENT_IDS['tpNavInfo']]]
    for alert in (NO_SPEED_CONTROL, CLEAR_UNSUPPORTED, MAP_STOPPED, UNCALIBRATED):
      self.assertEqual(rising(intents, alert.text1), 1, alert.text1)
      self.assertIn(alert.text1, notices)
    prompts = [text for text, _, _ in listings(intents)[EVENT_IDS['tpNavPrompt']]]
    self.assertEqual(prompts[0], 'Resuming route to destination')
    self.assertTrue(prompts[1].endswith('turn ahead'), prompts)  # the executor's, raised last
    self.assertEqual(len(prompts), 2)
    assert_each_chimes(self, intents)
    # each notice starts on a screen free of other TurnPilot alerts: selfdrived shows the alert that started last among
    # equal priorities, so a notice listed with a prompt would never show
    runs = listings(intents)
    others = [run for event, event_runs in runs.items() if event != EVENT_IDS['tpNavInfo'] for run in event_runs]
    for text, start, _ in runs[EVENT_IDS['tpNavInfo']]:
      for other, first, last in others:
        if first <= start:
          self.assertGreaterEqual(start * DT + 1e-6, max(first * DT + ALERT_DURATION, last * DT) + CHIME_MARGIN_S,
                                  f'{text!r} listed at tick {start} under {other!r}')

  def test_without_route_nothing_listed(self):
    """DRV-1: the same drive with no route lists nothing, as stock: the notices wait until a route is followed."""
    rig = self.rig(long_control=False, status=model_status(layout='unknown'))
    rig.run(16., lambda t: inputs(t) + [manager_state(t, running=False)])
    self.assertFalse(any(len(i.alerts) for i in rig.intents()))


# The model status poll

class StepStub:
  """An executor that clears the turn memory once, at its 10th step."""

  def __init__(self, route, profile, counters: Counters) -> None:
    self.counters, self.steps = counters, 0

  def step(self, progress, sm, now: float) -> Guidance:
    self.steps += 1
    if self.steps == 10:
      self.counters = Counters(self.counters.pulse_seq, self.counters.clear_seq + 1, self.counters.lane_need_id)
    return Guidance(counters=self.counters)


class TestModelStatus(Case):
  def routed(self, **kw) -> Rig:
    """A followed route: navd announces a clear that cannot work only then (DRV-1)."""
    rig = self.rig(**kw)
    follow(rig, 'status')
    return rig

  def drives(self, rig: Rig, n: int = 2, seconds: float = 6.) -> list[int]:
    counts = []
    for _ in range(n):
      start = len(rig.intents())
      rig.run(seconds)
      counts.append(rising(rig.intents()[start:], CLEAR_UNSUPPORTED.text1))
      rig.run(1., started=False, dt=0.5)
    return counts

  def test_unknown_layout_prompts_once_per_drive(self):
    rig = self.routed(status=model_status(layout='unknown'))
    self.assertEqual(self.drives(rig), [1, 1])

  def test_unknown_layout_quiet_without_route(self):
    rig = self.rig(status=model_status(layout='unknown'))
    self.assertEqual(self.drives(rig), [0, 0])

  def test_failed_clear_prompts_once_per_drive(self):
    """A failed clear reported this drive prompts once; the last drive's, still in the param at the start, does not."""
    rig = self.routed()
    counts = []
    for applied in (3, 4):
      start = len(rig.intents())
      rig.run(3.)
      quiet = rising(rig.intents()[start:], CLEAR_UNSUPPORTED.text1)
      for seq in (applied, applied + 10):
        rig.params.put(MODEL_STATUS_KEY, model_status(applied=seq, ok=False), block=True)
        rig.run(3.)
      counts.append((quiet, rising(rig.intents()[start:], CLEAR_UNSUPPORTED.text1)))
      rig.run(1., started=False, dt=0.5)
    self.assertEqual(counts, [(0, 1), (0, 1)])

  def test_working_clear_is_quiet(self):
    rig = self.rig(status=model_status(applied=3, ok=True))
    self.assertEqual(self.drives(rig), [0, 0])

  def stub_rig(self) -> Rig:
    rig = Rig(status=model_status())
    self.addCleanup(rig.close)
    self.log_patch.side_effect = rig.log
    rig.navd.car, rig.navd.executor_factory = None, StepStub
    rig.navd.tracker_factory = lambda doc, start_s: Seat(rig)
    rig.t = CLOCK - 5.
    rig.send(route_doc('clear'))
    return rig

  def test_clear_not_applied_prompts(self):
    rig = self.stub_rig()
    rig.run(1. + CLEAR_CONFIRM_S + 1.)
    self.assertEqual(rig.intents()[-1].clearSeq, 1)
    self.assertEqual(rising(rig.intents(), CLEAR_UNSUPPORTED.text1), 1)

  def test_clear_without_status_prompts(self):
    """No TurnPilotModelStatus at all: the desire helper is not running, so nothing applies the clear."""
    rig = self.stub_rig()
    rig.params.remove(MODEL_STATUS_KEY)
    rig.run(1. + CLEAR_CONFIRM_S + 1.)
    self.assertEqual(rising(rig.intents(), CLEAR_UNSUPPORTED.text1), 1)

  def test_clear_applied_is_quiet(self):
    rig = self.stub_rig()
    rig.run(1.)
    rig.params.put(MODEL_STATUS_KEY, model_status(applied=1, ok=True), block=True)
    rig.run(CLEAR_CONFIRM_S + 1.)
    self.assertEqual(rising(rig.intents(), CLEAR_UNSUPPORTED.text1), 0)

  def test_clear_taken_as_baseline_is_quiet(self):
    """K10: modeld restarted just after navd bumped clearSeq. The new desire helper took that clearSeq as its baseline, since
    its fresh model holds no pulse of navd's, and reports it: no "Turn memory clear unsupported", and the baseline is logged."""
    rig = self.stub_rig()
    rig.run(1.)
    rig.params.put(MODEL_STATUS_KEY, model_status(baseline=1), block=True)
    rig.run(CLEAR_CONFIRM_S + 1.)
    self.assertEqual(rig.intents()[-1].clearSeq, 1)
    self.assertEqual(rising(rig.intents(), CLEAR_UNSUPPORTED.text1), 0)
    self.assertEqual([kw['clear_seq'] for name, kw in rig.logged if name == 'turnpilot.clear_baseline'], [1])

  def test_older_baseline_is_not_applied(self):
    """A helper whose baseline predates the clear saw it published and did not apply it: that still prompts."""
    rig = self.stub_rig()
    rig.params.put(MODEL_STATUS_KEY, model_status(baseline=0), block=True)
    rig.run(1. + CLEAR_CONFIRM_S + 1.)
    self.assertEqual(rising(rig.intents(), CLEAR_UNSUPPORTED.text1), 1)

  def test_report_after_the_deadline_prompts_once(self):
    """The deadline stands: a report that lands after it does not take the prompt back, and adds no second one."""
    rig = self.stub_rig()
    rig.run(1. + CLEAR_CONFIRM_S + 1.)
    rig.params.put(MODEL_STATUS_KEY, model_status(applied=1, ok=True, baseline=0), block=True)
    rig.run(3.)
    self.assertEqual(rising(rig.intents(), CLEAR_UNSUPPORTED.text1), 1)


# mapsd

class TestMapsd(Case):
  @contextlib.contextmanager
  def own_rig(self):
    """A rig closed on leaving, inside a subtest's own OpenpilotPrefix: no param or socket carries over between subtests."""
    rig = Rig()
    try:
      yield rig
    finally:
      rig.close()

  def test_stopped_prompts_once_per_drive(self):
    rig = self.rig()
    follow(rig, 'mapsd')
    counts = []
    for _ in range(2):
      start = len(rig.intents())
      rig.run(8., lambda t: [manager_state(t, running=False)])
      counts.append(rising(rig.intents()[start:], MAP_STOPPED.text1))
      rig.run(1., lambda t: [manager_state(t, running=False)], started=False, dt=0.5)
    self.assertEqual(counts, [1, 1])

  def test_without_route_quiet(self):
    """DRV-1: no route and no destination, no map to draw: nothing is listed, as stock."""
    rig = self.rig()
    rig.run(8., lambda t: [manager_state(t, running=False)])
    self.assertIsNone(rig.params.get(DESTINATION_KEY))
    self.assertEqual(rising(rig.intents(), MAP_STOPPED.text1), 0)

  def test_running_or_not_started_is_quiet(self):
    rig = self.rig()
    follow(rig, 'mapsd')
    rig.run(3., lambda t: [manager_state(t)])
    rig.run(3., lambda t: [manager_state(t, running=False, should_run=False)])  # NavigationEnabled off: not started
    rig.run(3., lambda t: [manager_state(t, running=False)], started=False, dt=0.5)
    self.assertEqual(rising(rig.intents(), MAP_STOPPED.text1), 0)

  def test_stopped_with_a_destination_before_following(self):
    """comma connect's destination written mid-drive: NavDestination opens mapsd's gate (DRV-4), and the link asks the
    phone for a route, which has not come, so navd follows nothing. mapsd starts and crashes: "Map display stopped" once,
    though no route is followed yet."""
    rig = self.rig()
    rig.run(2., lambda t: inputs(t) + [manager_state(t, running=False, should_run=False)])
    rig.params.put(DESTINATION_KEY, {'latitude': ORIGIN[0] + 0.01, 'longitude': ORIGIN[1]}, block=True)
    rig.run(1., lambda t: inputs(t) + [manager_state(t, running=False, should_run=False)])  # the manager starts mapsd next
    rig.run(2., lambda t: inputs(t) + [manager_state(t)])
    start = len(rig.intents())
    rig.run(12., lambda t: inputs(t) + [manager_state(t, running=False)])
    self.assertIsNone(rig.navd.tracking)
    self.assertEqual(rig.navd.link.nav_state, 'pending')
    self.assertEqual(rising(rig.intents()[start:], MAP_STOPPED.text1), 1)

  def test_each_stop_announced_once(self):
    """Once per stop of mapsd: not again while it stays down, even when the gate flickers (the manager's own stop shows
    should_run false), and again once it ran and stopped again."""
    rig = self.rig()
    follow(rig, 'mapsd')
    told = []
    for seconds, state in ((3., {}), (8., {'running': False}),
                           (1., {'running': False, 'should_run': False, 'exit_code': -2}),
                           (8., {'running': False}),  # down again, never ran in between
                           (3., {}), (8., {'running': False})):  # restarted, and down again
      rig.run(seconds, lambda t, state=state: [manager_state(t, **state)])
      told.append(rising(rig.intents(), MAP_STOPPED.text1))
    self.assertEqual(told, [0, 1, 1, 1, 1, 2])

  def test_manager_stop_is_quiet(self):
    """The route ends or is cancelled: the manager stops mapsd, which shows should_run false with a nonzero exit code until
    it is reaped (ManagerProcess.get_process_state_msg), while navd's 2 Hz poll can still read NavDestination set. That is
    no stop of mapsd, and nothing is listed."""
    rig = self.rig()
    follow(rig, 'mapsd')
    rig.run(3., lambda t: [manager_state(t)])
    self.assertIsNotNone(rig.params.get(DESTINATION_KEY))
    rig.run(1., lambda t: [manager_state(t, running=False, should_run=False, exit_code=-2)])  # stopped, not yet reaped
    rig.run(3., lambda t: [manager_state(t, running=False, should_run=False)])
    self.assertEqual(rising(rig.intents(), MAP_STOPPED.text1), 0)

  def test_route_sent_as_mapsd_starts(self):
    """mapsd starts once NavDestination is written, which can be mid-drive (DRV-4). navd sends the route on the tick
    managerState first shows it running, then every NAV_ROUTE_START_PERIOD for NAV_ROUTE_START_S, then every
    NAV_ROUTE_PERIOD again. With no route, a start sends nothing."""
    for routed in (True, False):
      with self.subTest(routed=routed), OpenpilotPrefix(), self.own_rig() as rig:
        if routed:
          follow(rig, 'map')
        rig.run(4., lambda t: [manager_state(t, running=False, should_run=False)])
        sent = []
        for k in range(round((NAV_ROUTE_START_S + NAV_ROUTE_PERIOD + 1.) / DT)):
          before = sum(1 for service, _ in rig.pm.sent if service == 'navRoute')
          rig.tick([manager_state(rig.t + DT)])
          if sum(1 for service, _ in rig.pm.sent if service == 'navRoute') > before:
            sent.append(round(k * DT, 2))
        if not routed:
          self.assertEqual(sent, [])
          continue
        self.assertEqual(sent[0], 0.)  # within one navd tick
        starting = [t for t in sent if t < NAV_ROUTE_START_S]
        self.assertTrue(all(b - a <= NAV_ROUTE_START_PERIOD + DT + 1e-6 for a, b in itertools.pairwise(starting)), sent)
        after = [t for t in sent if t >= NAV_ROUTE_START_S]
        self.assertEqual(len(after), 2, sent)
        self.assertAlmostEqual(after[1] - after[0], NAV_ROUTE_PERIOD, delta=DT + 1e-6)

  def test_late_subscriber_gets_the_route(self):
    """As on the car: mapsd subscribes only after its imports, some time after managerState shows it running, and msgq gives
    a subscriber nothing sent before its first read. Subscribing within NAV_ROUTE_START_S of its start, mapsd has the route
    within NAV_ROUTE_START_PERIOD: mid-drive once a route arrives, and at drive start with a stored one."""
    for when in ('midDrive', 'driveStart'):
      for delay in (0.3, 1.5, 4.):
        with self.subTest(when=when, delay=delay), OpenpilotPrefix(), self.own_rig() as rig:
          rig.navd.outputs.pm = Tee(rig.pm)
          if when == 'midDrive':
            rig.run(2., lambda t: [manager_state(t, running=False, should_run=False)])
            rig.params.put(ROUTE_KEY, route_doc('late'), block=True)  # accepted at once: NavDestination written
            rig.navd.next_poll = -math.inf
            rig.run(1., lambda t: [manager_state(t, running=False, should_run=False)])
            self.assertIsNotNone(rig.navd.link.route)
          else:
            follow(rig, 'late')  # stored parked; mapsd starts with the drive
          rig.run(delay, lambda t: [manager_state(t)])
          sock = messaging.sub_sock('navRoute', conflate=False, timeout=0)
          messaging.drain_sock_raw(sock)  # mapsd's first read
          waited = 0.
          while waited < NAV_ROUTE_PERIOD + 1.:
            rig.tick([manager_state(rig.t + DT)])
            waited += DT
            if messaging.drain_sock_raw(sock):
              break
          self.assertLessEqual(waited, NAV_ROUTE_START_PERIOD + DT + 1e-6)


class Tee:
  """navd's PubMaster for test_late_subscriber_gets_the_route: the rig's Recorder, and real msgq for navRoute."""

  def __init__(self, recorder: Recorder) -> None:
    self.recorder = recorder
    self.pm = messaging.PubMaster(['navRoute'])

  def send(self, service: str, data: bytes) -> None:
    self.recorder.send(service, data)
    if service == 'navRoute':
      self.pm.send(service, data)


class TestProducers(Case):
  def test_fakes_match_producers(self):
    """The managerState and TurnPilotModelStatus these tests build carry the names and keys their real writers use."""
    self.assertIn(MAPSD, managed_processes)
    self.assertEqual(UNKNOWN_LAYOUT, modeld_hooks.UNKNOWN)
    self.assertEqual(desire.MODEL_STATUS, MODEL_STATUS_KEY)
    self.assertEqual(set(model_status()), set(desire.TurnPilotDesireHelper().status))


# CPU

CHILD = """
import json, sys, time
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.turnpilot.nav import navd
start, end = float(sys.argv[1]), float(sys.argv[2])
sm = messaging.SubMaster(list(navd.SUBSCRIBES))
n = navd.NavD(sm, messaging.PubMaster(list(navd.PUBLISHES)), Params(), car=navd.Car())
ticks = []
tick = n.tick
def timed(now):
  ticks.append(now)
  tick(now)
n.tick = timed
navd.run(n, sm, start)
cpu, thread, wall = time.process_time(), time.thread_time(), time.monotonic()
first = len(ticks)
navd.run(n, sm, end)
cpu, thread, wall = time.process_time() - cpu, time.thread_time() - thread, time.monotonic() - wall
window = ticks[first:]
print(json.dumps({'cpu': cpu / wall, 'loop_thread': thread / wall, 'wall': wall, 'ticks': len(window),
                  'max_gap': max(b - a for a, b in zip(window, window[1:], strict=False)), 'executor': type(n.executor).__name__,
                  'stepped': n.stepped, 'state': n.link.state}))
n.close()
"""


BACKGROUND_QOS = 'TP_BACKGROUND_QOS'  # set to 1 by a run under taskpolicy -b: wall-clock bounds then measure the scheduler
QOS_SKIP = 'wall-clock timing means nothing under background QoS (TP_BACKGROUND_QOS=1): run it alone at normal priority'


def skip_under_background_qos(test: unittest.TestCase) -> None:
  """The two wall-clock tests below time the real loop against real msgq. Under macOS background QoS (taskpolicy -b) the
  scheduler throttles the child and fails them by design, so a run that sets TP_BACKGROUND_QOS=1 skips them, saying why;
  any other run keeps them (review3 L6)."""
  if os.environ.get(BACKGROUND_QOS) == '1':
    test.skipTest(QOS_SKIP)


class TestCpu(unittest.TestCase):
  def test_loop_under_five_percent(self):
    """The real loop in its own process at 20 Hz, onroad on the demo route approaching the keep onto the off-ramp with the
    WP7 executor stepping, over CPU_WINDOW_S of wall time with document parses in flight: the demo document resent under a
    new id (16 kB, prepared in full, about 2 ms, then refused by the link: no parent) and the Valhalla Plano document
    gz-wrapped (12 kB, 71 kB inside, parsed and then refused in prepare as far from the car). process_time() covers both
    threads, the parse worker included. A 50,000-point document parsed without a pose takes about 4.4 s of CPU on its own,
    so this bound is for the loop with phone-sized documents, not for that parse."""
    skip_under_background_qos(self)
    with OpenpilotPrefix():
      params = Params()
      params.put(CAR_PARAMS_KEY, car_params(), block=True)
      params.put(MODEL_STATUS_KEY, model_status(), block=True)
      pm = messaging.PubMaster(['deviceState', 'selfdriveState', 'managerState', EXTERNAL, *EXECUTOR_INPUTS])
      fixes = demo_fixes()
      rows = fixes[fixes[:, 0] >= 600.]
      model = make_model(v=25.)
      start = time.monotonic() + CPU_WARMUP_S
      end = start + CPU_WINDOW_S
      child = subprocess.Popen([sys.executable, '-c', CHILD, str(start), str(end)], cwd=REPO, env=os.environ.copy(),
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
      try:
        self.publish(pm, params, rows, model, start, end)
        out, err = child.communicate(timeout=30.)
      finally:
        child.kill()
      self.assertEqual(child.returncode, 0, err.decode()[-2000:])
      result = json.loads(out.decode().strip().splitlines()[-1])
      print(f'navd CPU: {result}', file=sys.stderr)
      self.assertEqual((result['executor'], result['stepped']), ('Executor', True))
      self.assertGreater(result['ticks'], 0.9 * CPU_WINDOW_S / DT)
      self.assertLess(result['cpu'], CPU_LIMIT, result)

  def publish(self, pm, params: Params, rows: np.ndarray, model, start: float, end: float) -> None:
    """Every service navd reads, at 20 Hz in real time, the fixes from t = 600 s at their own times; the route documents."""
    t0 = time.monotonic()
    sent_route = sent_replacement = sent_plano = False
    k, frame = 0, 0
    while (now := time.monotonic()) < end + 0.5:
      t = 600. + (now - t0)
      for msg in [device_state(now, True), selfdrive_state(now), *inputs(now, 25., model=model)]:
        pm.send(msg.which(), msg.as_builder())
      while k < len(rows) and rows[k, 0] <= t:
        pm.send(EXTERNAL, gps_message(EXTERNAL, now, *rows[k, 1:6].tolist()).as_builder())
        k += 1
      if frame % 10 == 0:
        pm.send('managerState', manager_state(now).as_builder())
      if not sent_route and now > t0 + 1.5:
        params.put(ROUTE_KEY, load(DEMO_OSM), block=True)
        sent_route = True
      if not sent_replacement and now > start + 2.:
        params.put(ROUTE_KEY, {**load(DEMO_OSM), 'id': 'demo-again'}, block=True)
        sent_replacement = True
      if not sent_plano and now > start + 8.:
        params.put(ROUTE_KEY, gz(PLANO.read_bytes()), block=True)
        sent_plano = True
      frame += 1
      time.sleep(max(t0 + frame * DT - time.monotonic(), 0.))


# Intent cadence (K7)

AGE_CHILD = """
import sys
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.turnpilot.nav import navd
sm = messaging.SubMaster(list(navd.SUBSCRIBES))
n = navd.NavD(sm, messaging.PubMaster(list(navd.PUBLISHES)), Params(), car=navd.Car())
navd.run(n, sm, float(sys.argv[1]))
print(n.onroad, n.link.state)
n.close()
"""
AGE_MAX_S = 0.1
AGE_SAMPLE_S = 0.005
DEVICE_STATE_PERIOD = 0.5  # hardwared publishes deviceState at 2 Hz


class TestIntentCadence(unittest.TestCase):
  def test_intent_fresh_across_drive_start_and_shutdown(self):
    """K7: plannerd's NavSpeed counts intent older than intent.stale_s (0.5 s) as navd stopped and raises tpNavHandback,
    and plannerd runs while navd is still offroad at drive start (before it sees deviceState.started) and already offroad
    at shutdown. The real loop in its own process, with deviceState at hardwared's 2 Hz going offroad, onroad and offroad
    again: the intent's age at a reader, sampled every 5 ms from the first message it sees, never exceeds 0.1 s. No route
    document is parsed meanwhile, so the bound measures the loop's cadence alone."""
    skip_under_background_qos(self)
    phases = ((False, 3.), (True, 4.), (False, 3.))  # parked, a drive, shutdown
    with OpenpilotPrefix():
      pm = messaging.PubMaster(['deviceState'])
      start = time.monotonic() + CPU_WARMUP_S
      end = start + sum(seconds for _, seconds in phases)
      child = subprocess.Popen([sys.executable, '-c', AGE_CHILD, str(end + 0.5)], cwd=REPO, env=os.environ.copy(),
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
      try:
        reader = None
        ages: list[tuple[float, bool, float]] = []
        next_state = time.monotonic()
        while (now := time.monotonic()) < end:
          started = now >= start and next((on for on, until in self.bounds(start, phases) if now < until), False)
          if now >= next_state:
            pm.send('deviceState', device_state(now, started).as_builder())
            next_state += DEVICE_STATE_PERIOD
          if reader is None and now >= start - 1.:
            reader = IntentReader()  # after the child's publisher exists: a new publisher resets msgq's readers
          if reader is not None:
            reader.update()
            if now >= start and reader.seen:
              ages.append((now, started, reader.age(now)))
          time.sleep(AGE_SAMPLE_S)
        out, err = child.communicate(timeout=30.)
      finally:
        child.kill()
      self.assertEqual(child.returncode, 0, err.decode()[-2000:])
      self.assertEqual(out.decode().strip().splitlines()[-1].split(), ['False', 'idle'])  # navd went offroad again
      self.assertEqual([on for on, _ in phases], [k for k, _ in itertools.groupby(started for _, started, _ in ages)])
      worst = max(ages, key=lambda sample: sample[2])
      print(f'intent age: max {worst[2]:.3f} s at {worst[0] - start:.2f} s (started {worst[1]}), {len(ages)} samples', file=sys.stderr)
      self.assertLessEqual(worst[2], AGE_MAX_S, worst)

  @staticmethod
  def bounds(start: float, phases) -> list[tuple[bool, float]]:
    out, t = [], start
    for on, seconds in phases:
      t += seconds
      out.append((on, t))
    return out


class TestBackgroundQos(unittest.TestCase):
  """review3 L6: under TP_BACKGROUND_QOS=1 both wall-clock tests skip with the reason, before they start anything."""

  def test_timing_tests_skip(self):
    tests = ((TestCpu, 'test_loop_under_five_percent'), (TestIntentCadence, 'test_intent_fresh_across_drive_start_and_shutdown'))
    for cls, name in tests:
      with self.subTest(name=name), patch.dict(os.environ, {BACKGROUND_QOS: '1'}), \
           patch(f'{__name__}.OpenpilotPrefix', side_effect=AssertionError('the timing test ran')):
        result = unittest.TestResult()
        cls(name).run(result)
        self.assertEqual(([reason for _, reason in result.skipped], result.errors, result.failures), ([QOS_SKIP], [], []))

  def test_otherwise_unchanged(self):
    with patch.dict(os.environ, {BACKGROUND_QOS: '0'}), patch(f'{__name__}.OpenpilotPrefix', side_effect=RuntimeError('ran')):
      result = unittest.TestResult()
      TestCpu('test_loop_under_five_percent').run(result)
    self.assertEqual((result.skipped, len(result.errors)), ([], 1))  # it ran (and met the stub)


if __name__ == '__main__':
  unittest.main()
