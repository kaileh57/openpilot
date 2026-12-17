"""NavSpeed and the planner seam (plan 5.8, 5.9, WP10: U13, U14).

Most tests inject intent straight into NavSpeed's own reader (`SubMaster.update_msgs`) on a fake clock, so freshness and
dead reckoning are exact. Three tests publish through msgq to check the wiring. The planner tests drive the real
LongitudinalPlanner with the hunks applied, fed plain dicts as the longitudinal maneuver suite does.

NavSpeed catches every exception (a plannerd crash disengages openpilot), so the tripwires below (NoSm, CarStateOnly)
cannot fail a test by raising: every test that uses one also asserts that NavSpeed recorded no fault.
"""
import contextlib
import math
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

import openpilot.cereal.messaging as messaging
import openpilot.turnpilot.events as tp_events
from opendbc.car.structs import car
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR
from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver
from openpilot.turnpilot import nav_speed
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET
from openpilot.turnpilot.events import NAV_STOPPED, NAVD_STOPPED, NAVD_UNREADABLE, PROFILE_UNREADABLE, STOPPED_MID_TURN, TP_ALERTS
from openpilot.turnpilot.intent import INTENT_VERSION, NO_CAP, TP_INTENT
from openpilot.turnpilot.nav import tuning
from openpilot.turnpilot.nav.speed_model import command
from openpilot.turnpilot.nav_speed import (ANNOUNCE_MAX_S, HANDBACK_FRAMES, MANAGER_FRESH_S, NOT_RUNNING_S, RECOVER_FRAMES, SHOWN_S,
                                           SILENT_S, NavdWatch, NavSpeed)
from openpilot.turnpilot.tests.test_events import Selfdrive

LPS = custom.LongitudinalPlanSP.LongitudinalPlanSource
MpcSource = log.LongitudinalPlan.LongitudinalPlanSource
EventNameSP = custom.OnroadEventSP.EventName
EventName = log.OnroadEvent.EventName
AudibleAlertSP = custom.SelfdriveStateSP.AudibleAlert
SHOWN = {EventNameSP.tpNavHandback: 'tpNavHandback/permanent', EventNameSP.tpNavTakeControl: 'tpNavTakeControl/warning'}
HANDBACK, TAKE_CONTROL = EventNameSP.tpNavHandback, EventNameSP.tpNavTakeControl
PROFILE = tuning.load(tuning.PROVISIONAL)
APPROACH, D_TI = PROFILE.approach, PROFILE.turn.d_ti_m
RELEASE = APPROACH.release_past_vertex_m
CLIP = APPROACH.a_cruise_min_mps2
RECV_OFFSET = 0.013  # s: a message arrives this long before the planner frame, so no age lands on the stale threshold


def intent_bytes(alerts: tuple[tuple[int, str, str], ...] = (), **fields) -> bytes:
  """A serialized customReserved19 message. vTarget defaults to no cap."""
  msg = messaging.new_message(TP_INTENT, valid=True)
  it = getattr(msg, TP_INTENT)
  it.version = INTENT_VERSION
  it.vTarget = NO_CAP
  for name, value in fields.items():
    setattr(it, name, float(value) if isinstance(value, float | np.floating) else value)
  for entry, (event, text1, text2) in zip(it.init('alerts', len(alerts)), alerts, strict=True):
    entry.event, entry.text1, entry.text2 = event, text1, text2
  return msg.to_bytes()


def intent(alerts: tuple[tuple[int, str, str], ...] = (), **fields):
  """A received intent message, as SubMaster holds it."""
  return messaging.log_from_bytes(intent_bytes(alerts, **fields))


def committed(d: float, v_turn: float = 1.84, phase: str = 'committed', **fields):
  """A committed right turn d m before its vertex, capped at v_cmd(d) as navd publishes it unless vTarget is given."""
  return intent(**{'state': 'active', 'routeId': 'r1', 'maneuverIdx': 3, 'maneuverKind': 'turn', 'maneuverSide': 'right',
                   'phase': phase, 'maneuverDistance': d, 'vTurn': v_turn, 'turnInDistance': D_TI,
                   'vTarget': command(d, v_turn, APPROACH, D_TI), **fields})


def inject(nav: NavSpeed, msg, t: float) -> None:
  nav.reader.sm.update_msgs(t, [msg])


@contextlib.contextmanager
def broken_provisional():
  """provisional.json truncated: every tuning.load meanwhile (NavSpeed's, selfdrived's view's, navd's ProfileTracker's) reads
  it from a scratch profiles directory and raises ProfileError from the real parser."""
  load = tuning.load
  with tempfile.TemporaryDirectory() as d:
    (Path(d) / 'provisional.json').write_text('{"schema": 1, "source": "truncated"')
    with mock.patch.object(tuning, 'load', lambda model, profiles_dir=None: load(model, Path(d))):
      yield


def selfdrive_state(alert_type: str = ''):
  """A received selfdriveState whose current alert is `alert_type` ('' for none)."""
  msg = messaging.new_message('selfdriveState', valid=True)
  msg.selfdriveState.alertType = alert_type
  return messaging.log_from_bytes(msg.to_bytes())


def manager_state(navd: tuple[bool, bool] | None, exit_code: int = 0):
  """A received managerState listing plannerd and modeld running, and navd as (shouldBeRunning, running) unless None."""
  procs = [('plannerd', True, True), ('modeld', True, True)] + ([('navd', *navd)] if navd is not None else [])
  msg = messaging.new_message('managerState', valid=True)
  for proc, (name, should, running) in zip(msg.managerState.init('processes', len(procs)), procs, strict=True):
    proc.name, proc.shouldBeRunning, proc.running = name, should, running
    proc.exitCode = exit_code if name == 'navd' and not running else 0
  return messaging.log_from_bytes(msg.to_bytes())


class NoSm:
  """The planner's sm when NavSpeed must read nothing from it."""
  def __getitem__(self, service):
    raise AssertionError(f"NavSpeed read sm['{service}']")


def reading_nothing(nav: NavSpeed):
  """Hand nav.update a NoSm in place of the planner's sm, and fail at once if NavSpeed caught a fault (a NoSm read)."""
  def update(_, events):
    NavSpeed.update(nav, NoSm(), events)
    assert nav.faults == 0, "NavSpeed faulted (it read the planner's sm?)"
  return mock.patch.object(nav, 'update', side_effect=update)


class CarStateOnly:
  """A dict that holds only carState, recording every read: NavSpeed may read carState.vEgo and nothing else."""
  def __init__(self, v: float) -> None:
    self.v = v
    self.reads: list[str] = []

  def __getitem__(self, service):
    self.reads.append(service)
    if service != 'carState':
      raise KeyError(service)
    return self

  def __getattr__(self, name):
    self.reads.append(name)
    if name != 'vEgo':
      raise AttributeError(name)
    return self.v


class Bench:
  """NavSpeed on a fake clock at the planner's 20 Hz, with intent and managerState injected into its own readers. Every
  step asserts that NavSpeed recorded no fault, unless the test expects one."""
  def __init__(self, long_control: bool = True, faults: int = 0) -> None:
    self.nav = NavSpeed(toyota_params(long_control)[0])
    self.t = 1000.
    self.faults = faults

  def send(self, msg) -> None:
    inject(self.nav, msg, self.t - RECV_OFFSET)

  def send_manager(self, msg) -> None:
    self.nav.watch.sm.update_msgs(self.t - RECV_OFFSET, [msg])

  def send_selfdrive(self, alert_type: str = '') -> None:
    self.nav.echo.sm.update_msgs(self.t - RECV_OFFSET, [selfdrive_state(alert_type)])

  def step(self, v: float = 0., sm=None) -> list[int]:
    events = EventsSP()
    self.nav.update({'carState': car.CarState(vEgo=v)} if sm is None else sm, events, self.t)
    assert self.nav.faults == self.faults, f"NavSpeed recorded {self.nav.faults} faults"
    self.t += DT_MDL
    return list(events.names)


# the planner

def toyota_params(long_control: bool = True):
  """Prius CarParams. With long_control, openpilot longitudinal as on Kellen's car (SmartDSU), else stock's default."""
  CP = CarInterface.get_non_essential_params(CAR.TOYOTA_PRIUS)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.TOYOTA_PRIUS)
  CP.openpilotLongitudinalControl = long_control  # set after get_params_sp, which recomputes it
  return CP, CP_SP


def plan_model(v_plan: float, e2e_accel: float, should_stop: bool = False, lead: tuple[float, float] | None = None,
               yaw_rate: float = 1e-3):
  """A plan at v_plan on a gentle curve (SCC vision divides by the plan's curvature) with the given e2e accel; a model
  lead at (distance, speed) when `lead` is set."""
  m = log.ModelDataV2()
  t = list(ModelConstants.T_IDXS)
  zeros = [0.] * len(t)
  m.position = log.XYZTData(t=t, x=[v_plan * x for x in t], y=zeros, z=zeros)
  m.velocity = log.XYZTData(t=t, x=[v_plan] * len(t), y=zeros, z=zeros)
  m.orientation = log.XYZTData(t=t, x=zeros, y=zeros, z=[yaw_rate * x for x in t])
  m.orientationRate = log.XYZTData(t=t, x=zeros, y=zeros, z=[yaw_rate] * len(t))
  m.action.desiredAcceleration = e2e_accel
  m.action.shouldStop = should_stop
  d_lead, v_lead = lead if lead is not None else (200., 0.)
  for j, ml in enumerate(m.init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS))):
    ml.prob = 0.9 if lead is not None else 0.
    ml.probTime = ModelConstants.LEAD_T_OFFSETS[j]
    ml.t = ModelConstants.LEAD_T_IDXS
    ml.x = [d_lead + v_lead * x for x in ModelConstants.LEAD_T_IDXS]
    ml.v = [v_lead] * len(ModelConstants.LEAD_T_IDXS)
    ml.a = [0.] * len(ModelConstants.LEAD_T_IDXS)
  return m


def planner_sm(v: float, v_cruise: float, a: float = 0., model=None, long_on: bool = True, force_decel: bool = False,
               enabled: bool = False, personality: int = 0, lead: tuple[float, float] | None = None) -> dict:
  """The plain dict the longitudinal maneuver suite passes (no selfdriveStateSP, no SubMaster attributes)."""
  radar_lead = log.RadarState.LeadData(dRel=lead[0], vRel=lead[1] - v, vLead=lead[1], vLeadK=lead[1], aLeadTau=1.5,
                                       modelProb=0.9, radar=True, present=True) if lead is not None else log.RadarState.LeadData()
  return {
    'radarState': log.RadarState(leadOne=radar_lead),
    'modelV2': plan_model(v, 2.) if model is None else model,
    'carState': car.CarState(vEgo=v, aEgo=a, standstill=v < 0.01, vCruise=v_cruise * CV.MS_TO_KPH,
                             vCruiseCluster=v_cruise * CV.MS_TO_KPH),
    'controlsState': log.ControlsState(longControlState=LongCtrlState.pid if long_on else LongCtrlState.off, forceDecel=force_decel),
    'selfdriveState': log.SelfdriveState(personality=personality, enabled=enabled),
    'vehicleParameters': log.VehicleParameters(),
    'carControl': car.CarControl(enabled=enabled),
    'carStateSP': custom.CarStateSP(),
    'liveMapDataSP': custom.LiveMapDataSP(),
    'gpsLocation': log.GpsLocationData(),
    'gpsLocationExternal': log.GpsLocationData(),
  }


def feed(planner: LongitudinalPlanner, msg) -> None:
  """Hand the planner's NavSpeed a message received now (the planner reads the monotonic clock)."""
  inject(planner.nav_speed, msg, time.monotonic())


def random_frames(seed: int, n: int):
  """Randomized planner inputs with persistence, so the planner's filters and the MPC see realistic sequences."""
  rng = np.random.default_rng(seed)
  v = float(rng.uniform(0, 30))
  for _ in range(n):
    if rng.random() < 0.02:
      v = float(rng.uniform(0, 35))
    v = max(0., v + float(rng.normal(0, 0.3)))
    lead = (float(rng.uniform(2, 120)), float(rng.uniform(0, 35))) if rng.random() < 0.5 else None
    yield planner_sm(v if rng.random() > 0.03 else 0., float(rng.choice([255. / 3.6, rng.uniform(5, 40)])),
                     a=float(rng.normal(0, 1)),
                     model=plan_model(float(rng.uniform(0, 35)), float(rng.uniform(-3, 2)), bool(rng.random() < 0.05), lead,
                                      float(rng.normal(0, 0.1))),
                     long_on=bool(rng.random() > 0.05), force_decel=bool(rng.random() < 0.05),
                     enabled=bool(rng.random() > 0.05), personality=int(rng.integers(0, 3)), lead=lead)


def planner_state(planner: LongitudinalPlanner) -> tuple:
  return (planner.output_a_target, planner.output_should_stop, planner.a_cruise, planner.source, planner.mpc.source,
          planner.output_v_target, planner.v_desired_filter.x, tuple(planner.v_desired_trajectory),
          tuple(planner.a_desired_trajectory), tuple(planner.events_sp.names))


class TestPlannerSeam(OpenpilotTestCase):
  def planner(self, v0: float = 15.) -> LongitudinalPlanner:
    return LongitudinalPlanner(*toyota_params(), init_v=v0)

  def test_source_switches_to_turnpilot_when_lowest(self):
    # (turnPilot target, set speed, binding source, lowest cruise accel): the car runs at 15 m/s
    for v_target, v_cruise, source, a_min in ((5., 15., LPS.turnPilot, CLIP), (20., 15., LPS.cruise, None),
                                              (NO_CAP, 15., LPS.cruise, None), (NO_CAP, 5., LPS.cruise, -0.5)):
      with self.subTest(v_target=v_target, v_cruise=v_cruise):
        planner = self.planner()
        accels = []
        for _ in range(80):
          feed(planner, intent(state='active', vTarget=v_target))
          planner.update(planner_sm(15., v_cruise))
          accels.append(planner.a_cruise)
          self.assertEqual(planner.source, source)
          self.assertEqual(planner.tp_a_cruise_min, CLIP if source == LPS.turnPilot else 0.)
        # U14: the cruise law brakes to the -1.5 clip only while turnPilot binds, else to stock's -0.5
        if a_min is None:
          self.assertGreater(min(accels), -0.5)
        else:
          self.assertAlmostEqual(min(accels), a_min, places=6)

  def test_returned_a_is_incoming_a_ego(self):
    planner = self.planner()
    feed(planner, intent(state='active', vTarget=3.25))
    planner.nav_speed.update(NoSm(), planner.events_sp)
    v, a = LongitudinalPlannerSP.update_targets(planner, planner_sm(12., 20.), 12., -0.37, 20.)
    self.assertEqual(planner.source, LPS.turnPilot)
    self.assertEqual((v, a), (3.25, -0.37))
    self.assertEqual(planner.tp_a_cruise_min, CLIP)
    self.assertEqual(planner.nav_speed.faults, 0)

  def test_no_intent_identical_to_stock(self):
    """No intent, and idle navd (fresh intent with no cap), leave every planner output as stock computes it.

    Without intent NavSpeed never binds (turnPilot is the last entry, so a tie goes to a stock source), keeps the U14
    clip at 0 (stock's clip is negative, so min() leaves it), raises no event and reads nothing from sm. A planner fed
    idle intent must then match it frame for frame."""
    for seed in range(3):
      bare, idle, uncapped, navd_off = self.planner(10.), self.planner(10.), self.planner(10.), self.planner(10.)
      with reading_nothing(bare.nav_speed):
        for k, sm in enumerate(random_frames(seed, 600)):
          bare.update(sm)
          if k % 10 == 0:  # NavigationEnabled off: the manager lists navd as not meant to run
            navd_off.nav_speed.watch.sm.update_msgs(time.monotonic(), [manager_state((False, False))])
          navd_off.update(sm)
          self.assertEqual(planner_state(navd_off), planner_state(bare))
          feed(idle, intent(state='idle'))
          idle.update(sm)
          feed(uncapped, intent(state='active', phase='armed', maneuverDistance=400., vTarget=60.))
          uncapped.update(sm)
          self.assertNotEqual(bare.source, LPS.turnPilot)
          self.assertEqual(bare.tp_a_cruise_min, 0.)
          self.assertFalse(set(bare.events_sp.names) & TP_ALERTS.keys())
          self.assertEqual(planner_state(idle), planner_state(bare))
          self.assertEqual(planner_state(uncapped), planner_state(bare))
      self.assertEqual([p.nav_speed.faults for p in (bare, idle, uncapped, navd_off)], [0, 0, 0, 0])

  def test_partial_sm_dict(self):
    bench = Bench()
    for _ in range(5):  # no intent: nothing read
      self.assertEqual(bench.step(sm=NoSm()), [])
    bench.send(intent(state='idle'))
    for _ in range(3):  # fresh intent with nothing committed: nothing read
      bench.step(sm=NoSm())
    sm = CarStateOnly(8.)
    bench.send(committed(30.))
    for _ in range(40):  # committed, then stale with the committed cap held: carState.vEgo only
      bench.step(sm=sm)
    self.assertTrue(sm.reads)
    self.assertEqual(set(sm.reads), {'carState', 'vEgo'})
    # the real planner with the longitudinal maneuver suite's own dict and a committed turn
    maneuver = Maneuver('turn approach', duration=1., initial_speed=6.)
    maneuver.track = Track(0, 0., KalmanParams(DT_MDL))
    planner = self.planner(6.)
    for i in range(5):
      feed(planner, committed(20.))
      planner.update(maneuver._make_messages(i))
    self.assertEqual(planner.source, LPS.turnPilot)
    self.assertEqual(planner.nav_speed.faults, 0)


class TestNavSpeed(OpenpilotTestCase):
  def test_relayed_events_carry_own_texts(self):
    texts = {EventNameSP.tpNavPrompt: ("Signal right: Main St", ""), EventNameSP.tpNavTakeControl: ("TAKE CONTROL", "Turn too tight")}
    pm = messaging.PubMaster([TP_INTENT])  # before any reader: a new msgq publisher resets existing readers
    nav = NavSpeed(toyota_params()[0])
    with mock.patch.object(tp_events, '_view', None):
      view = tp_events.intent_alerts()  # selfdrived's reader for the texts
      data = intent_bytes(tuple((e, *t) for e, t in texts.items()), state='active')
      deadline = time.monotonic() + 2.
      while not (nav.reader.last is not None and view.fresh(time.monotonic()) and len(view.texts) == len(texts)):
        pm.send(TP_INTENT, data)
        nav.reader.update()
        view.poll(time.monotonic())
        self.assertLess(time.monotonic(), deadline, "intent never arrived")
        time.sleep(0.002)
      events = EventsSP()
      nav.update(NoSm(), events)
      self.assertEqual(nav.faults, 0)
      self.assertEqual(sorted(events.names), sorted(texts))
      alerts = events.create_alerts([ET.PERMANENT, ET.WARNING], [None, None, NoSm(), False, 0, 'standard'])
      self.assertEqual({a.alert_type.split('/')[0]: (a.alert_text_1, a.alert_text_2) for a in alerts},
                       {events.get_event_name(e): t for e, t in texts.items()})

  def test_relays_only_listed_turnpilot_events(self):
    bench = Bench()
    alerts = ((EventNameSP.tpNavSkip, "Turn skipped: too fast", ""), (EventNameSP.tpNavSkip, "Turn missed", ""),
              (EventNameSP.tpNavInfo, "", ""),  # an empty text1 counts as unlisted in selfdrived
              (EventNameSP.lkasEnable, "an engagement event", ""), (999, "unknown to EVENTS_SP", ""))
    bench.send(intent(alerts, state='active'))
    self.assertEqual(bench.step(), [EventNameSP.tpNavSkip])
    self.assertEqual(bench.step(), [EventNameSP.tpNavSkip])  # still listed while the intent is fresh

  def test_never_seen_intent_is_inert(self):
    bench = Bench()
    for _ in range(40):
      self.assertEqual(bench.step(sm=NoSm()), [])
      self.assertEqual(bench.nav.v_target, NO_CAP)

  def stop_after(self, bench: Bench, msg, v: float = 0., frames: int = 60) -> list[list[int]]:
    bench.send(msg)
    return [bench.step(v) for _ in range(frames)]

  def test_stale_intent(self):
    stop_text = {HANDBACK: NAVD_STOPPED, TAKE_CONTROL: STOPPED_MID_TURN}
    for name, msg in (('idle', intent(state='idle')),
                      ('approach', intent(state='active', phase='armed', maneuverDistance=60., vTurn=1.84, vTarget=5.)),
                      ('rerouting', intent(state='rerouting', phase='skipped'))):
      with self.subTest(name):
        bench = Bench()
        frames = self.stop_after(bench, msg)
        self.assertEqual(sum(HANDBACK in f for f in frames), HANDBACK_FRAMES)  # once per stop, over 3 frames in a row
        first = next(i for i, f in enumerate(frames) if HANDBACK in f)
        self.assertTrue(all(HANDBACK in f for f in frames[first:first + HANDBACK_FRAMES]))
        self.assertFalse(any(TAKE_CONTROL in f for f in frames))
        self.assertEqual(bench.nav.v_target, NO_CAP)  # nothing committed: the cap releases at once
        # selfdrived shows the hard-coded text: its own view of the intent is stale too
        with mock.patch.object(tp_events, '_view', None):
          self.assertEqual(tp_events.intent_alerts().text(HANDBACK, time.monotonic()), stop_text[HANDBACK])

    with self.subTest('committed: cap by dead reckoning to 10 m past the vertex, with TAKE CONTROL'):
      bench = Bench()
      v, d0 = 4.7, 12.
      frames = self.stop_after(bench, committed(d0), v=v, frames=1)
      caps = []
      for k in range(1, 200):
        frames.append(bench.step(v))
        caps.append((d0 - v * DT_MDL * k, bench.nav.v_target, frames[-1]))
      stale = [i for i, (_, _, f) in enumerate(caps) if HANDBACK in f]
      self.assertEqual(len(stale), HANDBACK_FRAMES)
      held = [(d, cap) for d, cap, f in caps[stale[0]:] if TAKE_CONTROL in f]
      self.assertGreater(len(held), 10)
      for d, cap in held:
        self.assertGreater(d, -RELEASE - 1e-6)
        self.assertAlmostEqual(cap, min(command(d0, 1.84, APPROACH, D_TI), command(d, 1.84, APPROACH, D_TI)), places=5)
      released = caps[stale[0] + len(held):]
      self.assertTrue(released)
      self.assertLessEqual(released[0][0], -RELEASE + 1e-6)
      self.assertTrue(all(cap == NO_CAP and TAKE_CONTROL not in f for _, cap, f in released))
      with mock.patch.object(tp_events, '_view', None):
        self.assertEqual(tp_events.intent_alerts().text(TAKE_CONTROL, time.monotonic()), stop_text[TAKE_CONTROL])

    with self.subTest('fault counts as stopped'):
      bench = Bench()
      bench.send(committed(12.))
      bench.step(3.)
      bench.send(committed(11.85, fault=True, faultCause='msgSize'))
      frames = [bench.step(3.) for _ in range(5)]
      self.assertEqual([HANDBACK in f for f in frames], [True] * HANDBACK_FRAMES + [False] * (5 - HANDBACK_FRAMES))
      self.assertTrue(all(TAKE_CONTROL in f for f in frames))
      self.assertLess(bench.nav.v_target, NO_CAP)

    with self.subTest('a non-finite vTarget counts as stopped'):
      bench = Bench()
      bench.send(intent(state='active', vTarget=6.))
      bench.step()
      bench.send(intent(state='active', vTarget=float('nan')))
      frames = [bench.step() for _ in range(5)]
      self.assertEqual(sum(HANDBACK in f for f in frames), HANDBACK_FRAMES)
      self.assertEqual(bench.nav.v_target, NO_CAP)

    with self.subTest('navd already stopped when plannerd starts'):
      # navd latched its fault offroad and keeps publishing it, or published once and stopped
      for name, msg, repeat in (('fault', intent(state='idle', fault=True, faultCause='msgSize'), True),
                                ('stale', intent(state='idle'), False)):
        bench = Bench()
        if not repeat:
          bench.send(msg)
          bench.t += 1.
        frames = []
        for _ in range(10):
          if repeat:
            bench.send(msg)
          frames.append(bench.step())
        self.assertEqual([HANDBACK in f for f in frames], [True] * HANDBACK_FRAMES + [False] * (10 - HANDBACK_FRAMES), name)

    with self.subTest('fresh intent again re-arms the handback'):
      bench = Bench()
      frames = self.stop_after(bench, intent(state='idle'), frames=20)
      frames += self.stop_after(bench, intent(state='idle'), frames=20)
      self.assertEqual(sum(HANDBACK in f for f in frames), 2 * HANDBACK_FRAMES)

  def test_cap_releases_10m_past_vertex_whatever_phase(self):
    # navd stopped (here by its fault flag, so the stop starts on the next frame): the dead-reckoned cap releases on the
    # first frame 10 m past the vertex, at committed or executing alike
    for phase, d0 in (('committed', 2.), ('executing', -4.), ('executing', -9.9)):
      with self.subTest(phase=phase, d0=d0):
        bench = Bench()
        v = 2.3
        bench.send(committed(d0, phase=phase))
        bench.step(v)
        bench.send(committed(d0, phase=phase, fault=True))
        k = 0
        while bench.nav.v_target != NO_CAP:
          k += 1
          bench.step(v)
          self.assertLess(k, 400)
        self.assertLessEqual(d0 - v * DT_MDL * k, -RELEASE + 1e-6)
        self.assertGreater(d0 - v * DT_MDL * (k - 1), -RELEASE - 1e-6)
    # fresh intent: navd's executor releases each maneuver's cap 10 m past its vertex in any phase, and NavSpeed follows it
    for phase in ('committed', 'executing', 'done', 'missed', 'skipped'):
      with self.subTest(fresh=phase):
        bench = Bench()
        bench.send(committed(-RELEASE - 0.5, phase=phase, vTarget=NO_CAP))
        bench.step(2.)
        self.assertEqual(bench.nav.v_target, NO_CAP)
    # a cap navd still publishes there belongs to the turn after (the executor dropped this one's), so it stays
    bench = Bench()
    bench.send(committed(-RELEASE - 5., phase='executing', vTarget=4.25))
    bench.step(2.)
    self.assertEqual(bench.nav.v_target, 4.25)

  def test_no_cap_without_openpilot_longitudinal(self):
    """Without openpilot longitudinal the target never binds, but events still go to selfdrived."""
    planner = LongitudinalPlanner(*toyota_params(long_control=False), init_v=12.)
    prompt = ((EventNameSP.tpNavPrompt, "Slow for turn", ""),)
    for _ in range(20):
      feed(planner, committed(20., alerts=prompt))
      planner.update(planner_sm(12., 15.))
      self.assertEqual(planner.source, LPS.cruise)
      self.assertEqual(planner.tp_a_cruise_min, 0.)
      self.assertIn(EventNameSP.tpNavPrompt, planner.events_sp.names)
    bench = Bench(long_control=False)
    frames = self.stop_after(bench, committed(20.), v=5., frames=20)
    self.assertTrue(any(TAKE_CONTROL in f for f in frames))
    self.assertEqual(bench.nav.v_target, NO_CAP)

  def test_committed_keep_has_no_cap(self):
    bench = Bench()
    keep = intent(state='active', routeId='r1', maneuverIdx=2, maneuverKind='keep', maneuverSide='right', phase='committed',
                  maneuverDistance=30., vTurn=0., turnInDistance=20., vTarget=NO_CAP)
    frames = self.stop_after(bench, keep, v=25., frames=40)
    self.assertTrue(any(TAKE_CONTROL in f for f in frames))
    self.assertEqual(bench.nav.v_target, NO_CAP)


class TestUnreadableIntent(OpenpilotTestCase):
  """DRV-3: modeld treats an intent with an enum raw outside the schema as no intent (desire.py), so NavSpeed counts it as
  navd stopped too: one handback, the cap released (or a committed maneuver's cap kept, with TAKE CONTROL), navd's listed
  events not relayed. selfdrived's text names the cause (test_events.TestUnreadableIntent)."""
  RAWS = {'desire 5': {'desire': 5}, 'laneNeed 3': {'laneNeed': 3}, 'maneuverSide 3': {'maneuverSide': 3},
          'phase 9': {'phase': 9}, 'state 7': {'state': 7}, 'maneuverKind 5': {'maneuverKind': 5}, 'gps 3': {'gps': 3}}
  ALERTS = ((EventNameSP.tpNavPrompt, "Signal left: Main St", ""),)

  def test_unreadable_intent_is_navd_stopped(self):
    for name, raws in self.RAWS.items():
      with self.subTest(name):
        bench = Bench()
        bench.send(intent(self.ALERTS, state='active', vTarget=8.))
        self.assertEqual(bench.step(), [EventNameSP.tpNavPrompt])
        self.assertEqual(bench.nav.v_target, 8.)
        frames = []
        with mock.patch.object(nav_speed.cloudlog, 'event') as log:
          for _ in range(10):  # fresh every frame
            bench.send(intent(self.ALERTS, **{'state': 'active', 'vTarget': 8., **raws}))
            frames.append(bench.step())
        self.assertEqual([HANDBACK in f for f in frames], [True] * HANDBACK_FRAMES + [False] * (10 - HANDBACK_FRAMES))
        self.assertFalse(any(EventNameSP.tpNavPrompt in f or TAKE_CONTROL in f for f in frames))
        self.assertEqual(bench.nav.v_target, NO_CAP)
        (stop,) = log.call_args_list
        self.assertEqual((stop.kwargs['cause'], stop.kwargs['unknown_raws']), ('unreadable', raws))
        bench.send(intent(self.ALERTS, state='active', vTarget=8.))  # readable again: followed again
        self.assertEqual(bench.step(), [EventNameSP.tpNavPrompt])
        self.assertEqual(bench.nav.v_target, 8.)

  def test_unreadable_mid_turn_keeps_the_committed_cap(self):
    bench = Bench()
    bench.send(committed(12.))
    bench.step(3.)
    frames = []
    for k in range(5):
      bench.send(committed(12. - 0.15 * (k + 1), desire=7))
      frames.append(bench.step(3.))
    self.assertEqual([HANDBACK in f for f in frames], [True] * HANDBACK_FRAMES + [False] * (5 - HANDBACK_FRAMES))
    self.assertTrue(all(TAKE_CONTROL in f for f in frames))
    self.assertLess(bench.nav.v_target, NO_CAP)

  def test_selfdrived_text_names_the_cause(self):
    bench = Bench()
    bench.send(intent(state='active', phase=9))
    self.assertIn(HANDBACK, bench.step())
    pm = messaging.PubMaster([TP_INTENT])  # before the reader: a new publisher resets msgq's readers
    with mock.patch.object(tp_events, '_view', None):
      view = tp_events.intent_alerts()
      data = intent_bytes(state='active', phase=9)
      deadline = time.monotonic() + 2.
      while view.reader.last is None:
        pm.send(TP_INTENT, data)
        view.poll(time.monotonic())
        self.assertLess(time.monotonic(), deadline, "intent never arrived")
        time.sleep(0.002)
      self.assertEqual(view.text(HANDBACK, time.monotonic()), NAVD_UNREADABLE)


class Boom(Exception):
  """The injected fault."""


class Raising:
  """A value whose truth, float value and equality each call `boom`, which raises."""
  def __init__(self, boom) -> None:
    self.boom = boom

  def __bool__(self):
    return self.boom()

  def __float__(self):
    return self.boom()

  def __eq__(self, other):
    return self.boom()

  __hash__ = None  # type: ignore[assignment]


def raising_after(original, boom, calls: set[int]):
  """`original`, except that the calls numbered in `calls` (from 1) go to `boom`, which raises."""
  count = [0]
  def call(*args, **kwargs):
    count[0] += 1
    return boom(*args, **kwargs) if count[0] in calls else original(*args, **kwargs)
  return call


# Faults that start at construction (patched while the planner is built), and ones patched on a built planner's NavSpeed.
# Each value: (patch, first frame that lists the handback, a maneuver committed when the fault starts).
INIT_FAULTS = {
  'init: turn timing profile': (lambda boom: mock.patch.object(nav_speed.tuning, 'load', boom), 0, False),
  'init: intent reader': (lambda boom: mock.patch.object(nav_speed, 'IntentReader', boom), 0, False),
  'init: managerState reader': (lambda boom: mock.patch.object(nav_speed, 'NavdWatch', boom), 0, False),
}
RUNTIME_FAULTS = {
  'update: intent reader': (lambda nav, boom: mock.patch.object(nav.reader, 'update', boom), 0, False),
  'update: intent age': (lambda nav, boom: mock.patch.object(nav.reader, 'get', boom), 0, False),
  'update: managerState reader': (lambda nav, boom: mock.patch.object(nav.watch, 'update', boom), 0, False),
  # _follow has committed the maneuver when the relay raises
  'update: event relay': (lambda nav, boom: mock.patch.object(nav_speed, 'TP_ALERTS', SimpleNamespace(keys=boom)), 0, True),
  # update ran clean; the accessors raise after it, so the handback is listed from the next frame
  'v_target: long control flag': (lambda nav, boom: mock.patch.object(nav, 'long_control', Raising(boom)), 1, True),
  'v_target: turn timing profile': (lambda nav, boom: mock.patch.object(nav, 'profile', SimpleNamespace(
    intent=PROFILE.intent, approach=SimpleNamespace(a_cruise_min_mps2=Raising(boom)))), 1, True),
}


class TestFaults(OpenpilotTestCase):
  """No exception in NavSpeed reaches plannerd (a plannerd crash disengages openpilot). Each entry point falls back to stock
  outputs (v_target NO_CAP, a_cruise_min 0) and is loud: one cloudlog.exception and one tpNavHandback per episode."""

  def setup_method(self):
    patcher = mock.patch.object(nav_speed, 'cloudlog')
    self.log = patcher.start()
    self.addCleanup(patcher.stop)

  def planner(self, v0: float = 10.) -> LongitudinalPlanner:
    return LongitudinalPlanner(*toyota_params(), init_v=v0)

  def assert_stock_from_start(self, name: str, build, first: int, take_control: bool) -> None:
    """The faulting planner, fed a committed turn whose cap binds on most frames, gives exactly what a planner without
    intent gives on every frame, apart from the handback (and take-control alert) on HANDBACK_FRAMES frames."""
    boom = mock.Mock(side_effect=Boom(name))
    self.log.reset_mock()
    with ExitStack() as stack:
      faulty = build(stack, boom)
      bare = self.planner()
      for k, sm in enumerate(random_frames(7, 300)):
        if faulty.nav_speed.reader is not None:  # an init fault can leave NavSpeed without one
          feed(faulty, committed(20.))
        faulty.update(sm)  # never raises
        bare.update(sm)
        self.assertEqual(planner_state(faulty)[:-1], planner_state(bare)[:-1], (name, k))
        self.assertEqual(faulty.nav_speed.v_target, NO_CAP)
        self.assertNotEqual(faulty.source, LPS.turnPilot)
        self.assertEqual(faulty.tp_a_cruise_min, 0.)
        listed = first <= k < first + HANDBACK_FRAMES
        expected = ([HANDBACK] if listed else []) + ([TAKE_CONTROL] if listed and take_control else [])
        self.assertEqual(list(faulty.events_sp.names), sorted(expected), (name, k))
        self.assertEqual(list(bare.events_sp.names), [])
    self.assertTrue(boom.called, name)
    self.assertEqual(faulty.nav_speed.faults, 1, name)  # the fault recurs every frame: one episode
    self.assertTrue(faulty.nav_speed.faulted)
    self.assertEqual(self.log.exception.call_count, 1, name)

  def test_fault_at_every_entry_point_gives_stock_outputs(self):
    for name, (patch, first, take_control) in INIT_FAULTS.items():
      with self.subTest(name):
        def build(stack, boom, patch=patch):
          with patch(boom):
            return self.planner()
        self.assert_stock_from_start(name, build, first, take_control)
    for name, (patch, first, take_control) in RUNTIME_FAULTS.items():
      with self.subTest(name):
        def build(stack, boom, patch=patch):
          planner = self.planner()
          stack.enter_context(patch(planner.nav_speed, boom))
          return planner
        self.assert_stock_from_start(name, build, first, take_control)

  def test_a_cruise_min_fault(self):
    """a_cruise_min runs after the cap has reached this frame's plan: that frame keeps stock's clip, later ones are stock."""
    planner = self.planner(15.)
    boom = mock.Mock(side_effect=Boom('a_cruise_min'))
    sources = []
    with mock.patch.object(nav_speed, 'LongitudinalPlanSource', SimpleNamespace(turnPilot=Raising(boom))):
      for _ in range(40):
        feed(planner, committed(20.))
        planner.update(planner_sm(15., 15.))
        sources.append((planner.source, planner.tp_a_cruise_min, HANDBACK in planner.events_sp.names))
    self.assertTrue(boom.called)
    self.assertEqual(sources[0], (LPS.turnPilot, 0., False))  # the cap bound before the clip was read; the clip failed closed
    self.assertTrue(all(src != LPS.turnPilot and clip == 0. for src, clip, _ in sources[1:]))
    self.assertEqual([k for k, (_, _, handback) in enumerate(sources) if handback], [1, 2, 3])
    self.assertEqual((planner.nav_speed.faults, self.log.exception.call_count), (1, 1))

  def test_transient_fault_hands_back_once_and_recovers(self):
    planner = self.planner(15.)
    nav = planner.nav_speed
    boom = mock.Mock(side_effect=Boom('one frame'))
    rows = []
    with mock.patch.object(nav.reader, 'get', raising_after(nav.reader.get, boom, {30})):
      for _ in range(100):
        feed(planner, committed(20.))
        planner.update(planner_sm(15., 15.))
        rows.append((planner.source, planner.tp_a_cruise_min, tuple(planner.events_sp.names)))
    self.assertEqual(boom.call_count, 1)
    bound = [k for k, (src, _, _) in enumerate(rows) if src == LPS.turnPilot]
    stock = [k for k in range(len(rows)) if k not in bound]
    self.assertEqual(stock, list(range(29, 29 + RECOVER_FRAMES)))  # the 30th update raised; RECOVER_FRAMES clean ones end it
    self.assertTrue(all(rows[k][1] == 0. for k in stock) and all(rows[k][1] == CLIP for k in bound))
    self.assertEqual([k for k, r in enumerate(rows) if HANDBACK in r[2]], [29, 30, 31])
    self.assertEqual([k for k, r in enumerate(rows) if TAKE_CONTROL in r[2]], [29, 30, 31])  # the committed turn lost its cap
    self.assertEqual((nav.faults, nav.faulted, self.log.exception.call_count), (1, False, 1))
    self.log.event.assert_any_call('turnpilot.nav_speed_recovered', faults=1)

  def test_recurring_fault_is_one_episode(self):
    planner = self.planner(15.)
    nav = planner.nav_speed
    boom = mock.Mock(side_effect=Boom('every other frame'))
    rows = []
    with mock.patch.object(nav.reader, 'get', raising_after(nav.reader.get, boom, set(range(11, 111, 2)))):
      for _ in range(160):
        feed(planner, committed(20.))
        planner.update(planner_sm(15., 15.))
        rows.append((planner.source, HANDBACK in planner.events_sp.names))
    self.assertEqual(boom.call_count, 50)
    self.assertEqual([k for k, (_, h) in enumerate(rows) if h], [10, 11, 12])
    last_fault = 108  # the update of frame k makes call k + 1
    self.assertTrue(all(src == LPS.turnPilot for src, _ in rows[:10]))
    self.assertTrue(all(src != LPS.turnPilot for src, _ in rows[10:last_fault + RECOVER_FRAMES]))
    self.assertTrue(all(src == LPS.turnPilot for src, _ in rows[last_fault + RECOVER_FRAMES:]))
    self.assertEqual((nav.faults, self.log.exception.call_count), (1, 1))

  def test_fault_after_a_stop_hands_back_once(self):
    """navd stopped mid-turn, then dead reckoning raises: the stop's handback is the only one, the take-control alert
    stays up, and the cap is gone."""
    bench = Bench()
    boom = mock.Mock(side_effect=Boom('dead reckoning'))
    bench.send(committed(12.))
    bench.step(4.)
    bench.send(committed(11.8, fault=True))
    bench.faults = 1
    with mock.patch.object(nav_speed, 'command', boom):
      frames = [bench.step(4.) for _ in range(10)]
    self.assertTrue(boom.called)
    self.assertEqual(sum(HANDBACK in f for f in frames), HANDBACK_FRAMES)
    self.assertTrue(all(TAKE_CONTROL in f for f in frames))
    self.assertEqual(bench.nav.v_target, NO_CAP)
    self.assertEqual(self.log.exception.call_count, 1)

  def test_failure_inside_the_fault_handler_is_contained(self):
    planner = self.planner()
    self.log.exception.side_effect = Boom('log')
    with mock.patch.object(planner.nav_speed.reader, 'get', mock.Mock(side_effect=Boom('get'))):
      for _ in range(5):
        feed(planner, committed(20.))
        planner.update(planner_sm(10., 15.))
    self.assertNotEqual(planner.source, LPS.turnPilot)
    events = mock.Mock(names=[], add=mock.Mock(side_effect=Boom('add')))
    planner.nav_speed.update({'carState': car.CarState(vEgo=5.)}, events)  # events_sp.add raising is contained too

  def test_broken_profile_still_relays_navd(self):
    """DRV-2 with provisional.json broken: NavSpeed faults as plannerd starts, hands back once, and its outputs stay stock for
    the whole run (no recovery without a profile), but it still reads navd's intent through its own reader, fresh within
    FALLBACK_STALE_S, and relays the TurnPilot events navd lists, such as navd's own no-profile handback mid-drive."""
    with broken_provisional():
      bench = Bench(faults=1)
    self.assertIsNotNone(bench.nav.reader, "NavSpeed has no intent reader: nothing navd lists reaches the driver")
    self.assertEqual(nav_speed.FALLBACK_STALE_S, PROFILE.intent.stale_s)
    no_profile = (HANDBACK, 'Turn timing profile unreadable: you take the turns', '')
    skip = (EventNameSP.tpNavSkip, 'Turn skipped: too fast', '')
    prompt = (EventNameSP.tpNavPrompt, 'Route needed from phone', '')
    rows = []
    for k in range(260):
      if k < 170:  # then navd stops publishing: the last intent, listing the prompt, goes stale
        alerts = (no_profile,) if 100 <= k < 103 else (skip,) if 150 <= k < 153 else (prompt,) if k == 169 else ()
        bench.send(committed(30., alerts=alerts) if k < 50 else intent(alerts, state='active', routeId='r1'))
      rows.append((bench.step(8.), bench.nav.v_target, bench.nav.a_cruise_min(LPS.turnPilot)))
    listed = {event: [k for k, (names, _, _) in enumerate(rows) if event in names] for event in (HANDBACK, skip[0], prompt[0])}
    self.assertEqual(listed[HANDBACK], [0, 1, 2, 100, 101, 102])  # its own, then navd's
    self.assertEqual(listed[skip[0]], [150, 151, 152])
    self.assertEqual(listed[prompt[0]], list(range(169, 179)))  # fresh for FALLBACK_STALE_S
    self.assertFalse(any(TAKE_CONTROL in names for names, _, _ in rows))
    self.assertTrue(all(cap == NO_CAP and clip == 0. for _, cap, clip in rows))
    self.assertTrue(bench.nav.faulted)
    self.assertEqual(self.log.exception.call_count, 1)
    self.assertFalse(any(c.args[0] == 'turnpilot.nav_speed_recovered' for c in self.log.event.call_args_list))

  def test_broken_profile_relay_reaches_the_plan(self):
    """The same through the real planner: navd's listed handback goes into longitudinalPlanSP.events (the planner's events_sp,
    as publish_longitudinal_plan_sp writes them) after NavSpeed's own, and the planner never takes NavSpeed's target."""
    with broken_provisional():
      planner = self.planner(12.)
    handbacks, sources = [], []
    for k in range(100):
      if planner.nav_speed.reader is not None:
        feed(planner, intent(((HANDBACK, 'Turn timing profile unreadable: you take the turns', ''),) if 60 <= k < 63 else (),
                             state='active', routeId='r1', phase='armed', maneuverDistance=40., vTurn=1.84, vTarget=6.5))
      planner.update(planner_sm(12., 15.))
      sources.append(planner.source)
      if HANDBACK in [e.name for e in planner.events_sp.to_msg()]:
        handbacks.append(k)
    self.assertEqual(handbacks, [0, 1, 2, 60, 61, 62])
    self.assertNotIn(LPS.turnPilot, sources)
    self.assertEqual((planner.nav_speed.faults, planner.nav_speed.faulted), (1, True))


class TestNavdWatch(OpenpilotTestCase):
  """K11: navd that never published since plannerd started is loud when managerState shows it crashed or hung, and
  inert otherwise (no managerState, navd not listed, navd not meant to run, managerState stale)."""

  def setup_method(self):
    patcher = mock.patch.object(nav_speed, 'cloudlog')
    self.log = patcher.start()
    self.addCleanup(patcher.stop)

  def run_manager(self, bench: Bench, seconds: float, navd: tuple[bool, bool] | None, exit_code: int = 0,
                  intent_msg=None, manager_until: float = math.inf) -> list[tuple[float, list[int]]]:
    """Steps at 20 Hz for `seconds`, with managerState at 2 Hz (until `manager_until` s) and, if given, intent every frame."""
    out = []
    t0 = bench.t
    for k in range(round(seconds / DT_MDL)):
      if k % 10 == 0 and bench.t - t0 < manager_until:
        bench.send_manager(manager_state(navd, exit_code))
      if intent_msg is not None:
        bench.send(intent_msg)
      out.append((bench.t - t0, bench.step()))
    return out

  def handbacks(self, frames) -> list[float]:
    return [t for t, events in frames if HANDBACK in events]

  def test_crashed_navd_hands_back_once(self):
    bench = Bench()
    frames = self.run_manager(bench, 10., (True, False), exit_code=1)
    times = self.handbacks(frames)
    self.assertEqual(len(times), HANDBACK_FRAMES)
    self.assertGreaterEqual(times[0], NOT_RUNNING_S - 1e-6)
    self.assertLess(times[0], NOT_RUNNING_S + DT_MDL)
    self.assertEqual(bench.nav.v_target, NO_CAP)
    self.assertFalse(any(TAKE_CONTROL in events for _, events in frames))
    self.log.event.assert_any_call('turnpilot.navd_stopped', cause='notRunning', fault_cause='', exit_code=1, committed=None)

  def test_navd_that_never_publishes_hands_back_once(self):
    bench = Bench()
    times = self.handbacks(self.run_manager(bench, SILENT_S + 5., (True, True)))
    self.assertEqual(len(times), HANDBACK_FRAMES)
    self.assertGreaterEqual(times[0], SILENT_S - 1e-6)
    self.assertLess(times[0], SILENT_S + DT_MDL)
    self.log.event.assert_any_call('turnpilot.navd_stopped', cause='silent', fault_cause='', exit_code=0, committed=None)

  def test_inert_cases(self):
    cases = {
      'no managerState': {'navd': None, 'manager_until': 0.},
      'navd not listed': {'navd': None},
      'navd not meant to run (NavigationEnabled off)': {'navd': (False, False)},
      'one stale managerState': {'navd': (True, False), 'manager_until': DT_MDL},
      'navd running and publishing': {'navd': (True, True), 'intent_msg': intent(state='idle')},
    }
    for name, kwargs in cases.items():
      with self.subTest(name):
        bench = Bench()
        frames = self.run_manager(bench, SILENT_S + 5., **kwargs)
        self.assertEqual([events for _, events in frames if events], [], name)
        self.assertEqual(bench.nav.v_target, NO_CAP)

  def test_crash_after_publishing_hands_back_once(self):
    """Intent goes stale first (the existing stop), then managerState shows navd dead: still one handback."""
    bench = Bench()
    frames = self.run_manager(bench, 2., (True, True), intent_msg=intent(state='idle'))
    frames += self.run_manager(bench, 10., (True, False), exit_code=1)
    self.assertEqual(len(self.handbacks(frames)), HANDBACK_FRAMES)

  def test_watch_alone(self):
    watch = NavdWatch()
    t = 50.
    self.assertIsNone(watch.update(t))
    watch.sm.update_msgs(t, [manager_state((True, False), exit_code=-11)])
    self.assertIsNone(watch.update(t))
    for k in range(1, 5):
      watch.sm.update_msgs(t + 0.5 * k, [manager_state((True, False), exit_code=-11)])
      self.assertEqual(watch.update(t + 0.5 * k), 'notRunning' if 0.5 * k >= NOT_RUNNING_S else None)
    self.assertEqual(watch.exit_code, -11)
    self.assertIsNone(watch.update(t + 2. + MANAGER_FRESH_S + 0.1))  # stale: says nothing

  def test_planner_reads_manager_state_over_msgq(self):
    pm = messaging.PubMaster(['managerState'])  # before the planner's reader
    planner = LongitudinalPlanner(*toyota_params(), init_v=12.)
    data = manager_state((True, False), exit_code=1).as_builder().to_bytes()
    deadline = time.monotonic() + 3.
    with mock.patch.object(nav_speed, 'NOT_RUNNING_S', 0.2):
      while HANDBACK not in planner.events_sp.names:
        pm.send('managerState', data)
        planner.update(planner_sm(12., 15.))
        self.assertNotEqual(planner.source, LPS.turnPilot)
        self.assertEqual(planner.tp_a_cruise_min, 0.)
        self.assertLess(time.monotonic(), deadline, "the planner never handed back")
        time.sleep(0.01)
    self.assertEqual(planner.nav_speed.faults, 0)


class TestAnnouncements(OpenpilotTestCase):
  """NavSpeed's own alerts are listed until selfdrived has shown them for SHOWN_S, waiting at most ANNOUNCE_MAX_S to be
  shown: selfdrived drops plannerd's events until it initializes, and its startup alert outranks every TurnPilot alert."""

  def setup_method(self):
    patcher = mock.patch.object(nav_speed, 'cloudlog')
    self.log = patcher.start()
    self.addCleanup(patcher.stop)

  def assert_held(self, listed: list[int], shown_at: int) -> None:
    """Listed on every frame from the first, until SHOWN_S after selfdrived first showed it (frame shown_at)."""
    self.assertEqual(listed, list(range(len(listed))))
    self.assertAlmostEqual((len(listed) - shown_at) * DT_MDL, SHOWN_S, delta=1.01 * DT_MDL)

  def listed(self, bench: Bench, frames: int, shown_at: int | None = None, intent_at: int | None = None) -> list[int]:
    """Frames listing the handback; selfdriveState shows nothing, then (from shown_at) the handback."""
    out = []
    for k in range(frames):
      bench.send_selfdrive(SHOWN[HANDBACK] if shown_at is not None and k >= shown_at else '')
      if intent_at is not None and k >= intent_at:
        bench.send(intent(state='idle'))
      if HANDBACK in bench.step():
        out.append(k)
    return out

  def test_held_until_shown(self):
    bench = Bench()
    bench.send(intent(state='idle'))
    bench.step()
    bench.t += 1.  # navd stops
    self.assert_held(self.listed(bench, 200, shown_at=60), 60)
    self.assertFalse(any(c.args[0] == 'turnpilot.announcement_not_shown' for c in self.log.event.call_args_list))

  def test_never_shown_stops_after_the_bound(self):
    bench = Bench()
    bench.send(intent(state='idle'))
    bench.step()
    bench.t += 1.
    listed = self.listed(bench, round((ANNOUNCE_MAX_S + 5.) / DT_MDL))
    self.assertEqual(listed, list(range(len(listed))))
    self.assertAlmostEqual(len(listed) * DT_MDL, ANNOUNCE_MAX_S, delta=2 * DT_MDL)
    self.log.event.assert_any_call('turnpilot.announcement_not_shown', event='tpNavHandback', frames=len(listed), error=True)

  def test_fresh_intent_withdraws_an_unshown_stop(self):
    bench = Bench()
    bench.send(intent(state='idle'))
    bench.step()
    bench.t += 1.
    self.assertEqual(self.listed(bench, 100, intent_at=40), list(range(40)))

  def test_fault_alerts_are_held_too(self):
    bench = Bench()
    bench.send(committed(30.))
    bench.send_selfdrive()
    bench.step(8.)
    bench.faults = 1
    frames = []
    with mock.patch.object(bench.nav.reader, 'get', mock.Mock(side_effect=Boom('get'))):
      for k in range(200):
        bench.send_selfdrive(SHOWN[TAKE_CONTROL] if k >= 50 else SHOWN[HANDBACK] if k >= 30 else '')
        frames.append(bench.step(8.))
    self.assert_held([k for k, f in enumerate(frames) if HANDBACK in f], 30)
    self.assert_held([k for k, f in enumerate(frames) if TAKE_CONTROL in f], 50)

  def test_echo_failures_degrade_to_three_frames(self):
    """A failing echo is dropped and logged, never a fault: NavSpeed's alerts are then listed for HANDBACK_FRAMES frames,
    and its outputs are untouched."""
    cases = {
      'init': lambda: mock.patch.object(nav_speed, 'AlertEcho', mock.Mock(side_effect=Boom('echo'))),
      'update': lambda: mock.patch.object(nav_speed.AlertEcho, 'update', mock.Mock(side_effect=Boom('echo'))),
      'seen': lambda: mock.patch.object(nav_speed.AlertEcho, 'seen', property(lambda _: Raising(mock.Mock(side_effect=Boom('echo'))))),
      'showing': lambda: mock.patch.object(nav_speed.AlertEcho, 'showing', mock.Mock(side_effect=Boom('echo'))),
      'showing returns junk': lambda: mock.patch.object(nav_speed.AlertEcho, 'showing', mock.Mock(return_value=Raising(mock.Mock(side_effect=Boom('echo'))))),
    }
    for name, patch in cases.items():
      with self.subTest(name), patch():
        self.log.reset_mock()
        bench = Bench()
        bench.send(committed(30.))
        if bench.nav.echo is not None:
          bench.send_selfdrive()
        bench.step(8.)
        bench.t += 1.  # navd stops mid-maneuver: the cap is kept, the handback listed
        frames, caps = [], []
        for _ in range(100):
          frames.append(bench.step(8.))
          caps.append(bench.nav.v_target)
        self.assertEqual([k for k, f in enumerate(frames) if HANDBACK in f], list(range(HANDBACK_FRAMES)))
        self.assertIsNone(bench.nav.echo)
        self.assertLess(max(caps[:20]), NO_CAP)  # the committed cap is kept until 10 m past the vertex
        self.assertEqual(bench.nav.faults, 0)
        self.assertEqual(self.log.exception.call_count, 1, name)
        self.assertIn('alert echo', self.log.exception.call_args.args[0])

  def drive_start(self, bench: Bench, manager: tuple[bool, bool] | None, echo: bool = True) -> dict:
    """Plannerd's NavSpeed (20 Hz) and the real selfdrived (100 Hz) for the first 15 s of a drive: selfdrived initializes
    3 s in, and its 5 s startup alert is up from the start. NavSpeed's events reach selfdrived through
    longitudinalPlanSP, and selfdrived's current alert reaches NavSpeed through selfdriveState (unless echo is False)."""
    if not echo:
      bench.nav.echo = None
    with mock.patch.object(tp_events, '_view', None):
      car_ = Selfdrive(self)
      car_.sd.initialized = False
      car_.sd.startup_event = EventName.startup
      alert_type, current, sounds, listed, texts = '', [], [], [], set()
      for k in range(1500):
        if k == 300:
          car_.sd.initialized = True
        if k % 5 == 0:  # a plannerd frame
          if manager is not None and k % 50 == 0:
            bench.send_manager(manager_state(manager, exit_code=1))
          if echo:
            bench.send_selfdrive(alert_type)
          events = bench.step()
          listed.append(HANDBACK in events)
          car_.raise_tp(tuple(events))
        ss = car_.step()
        alert_type = ss.alertType
        current.append(alert_type)
        if alert_type == SHOWN[HANDBACK]:
          texts.add((ss.alertText1, ss.alertText2))
        sounds.append(ss.alertSound.raw == AudibleAlertSP.tpHandback)
    chimes = sum(now and not before for before, now in zip([False, *sounds], sounds, strict=False))
    shown = [k for k, a in enumerate(current) if a == SHOWN[HANDBACK]]
    return {'shown': shown, 'chimes': chimes, 'listed': [k for k, x in enumerate(listed) if x], 'startup': current[0],
            'texts': texts}

  def test_handback_at_drive_start_reaches_the_driver(self):
    cases = {
      'navd crashed before plannerd started (K11)': lambda: (Bench(), (True, False)),
      'fault building NavSpeed': lambda: (self.faulty_bench(), None),
    }
    for name, build in cases.items():
      with self.subTest(name):
        bench, manager = build()
        r = self.drive_start(bench, manager)
        self.assertEqual(r['startup'], 'startup/permanent')
        self.assertTrue(r['shown'], name)
        self.assertGreater(r['shown'][0], 500)  # after the startup alert
        self.assertEqual(r['chimes'], 1, name)
        self.assertGreaterEqual(len(r['shown']) * 0.01, SHOWN_S - 0.1)  # on screen for its full duration
        self.assertLess(r['listed'][-1] * 5, r['shown'][0] + (SHOWN_S + 0.1) * 100)

    with self.subTest('control: listed for HANDBACK_FRAMES frames only, as without selfdriveState'):
      r = self.drive_start(Bench(), (True, False), echo=False)
      self.assertEqual(len(r['listed']), HANDBACK_FRAMES)
      self.assertEqual((r['shown'], r['chimes']), ([], 0))  # under the startup alert: never shown

  def test_broken_profile_handback_gives_the_cause(self):
    """DRV-2: with provisional.json broken, NavSpeed faults at init and selfdrived's view fails to build on the same file.
    The handback still reaches the driver once, and its second line says why."""
    bad = mock.Mock(side_effect=tuning.ProfileError('provisional.json: not a profile'))
    with mock.patch.object(tuning, 'load', bad), mock.patch.object(tp_events, '_view_failed', False), \
         mock.patch.object(tp_events, '_profile_broken', False), mock.patch.object(tp_events, 'cloudlog'):
      r = self.drive_start(Bench(faults=1), None)
    self.assertTrue(r['shown'])
    self.assertEqual(r['chimes'], 1)
    self.assertEqual(r['texts'], {(NAV_STOPPED[0], PROFILE_UNREADABLE)})

  def faulty_bench(self) -> Bench:
    with mock.patch.object(nav_speed.tuning, 'load', mock.Mock(side_effect=Boom('profile'))):
      return Bench(faults=1)


class TestApproach(OpenpilotTestCase):
  def run_approach(self, v0: float, v_turn: float, lag: float = 0.3) -> dict:
    """The real planner (U13, U14) on a point-mass car with a first-order actuator lag, no lead and a non-binding e2e
    accel, set speed v0, fed v_cmd(d) as navd publishes it. Runs from a steady v0 until turn-in."""
    planner = LongitudinalPlanner(*toyota_params(), init_v=v0)
    d = D_TI + ((v0 + APPROACH.command_offset_mps) ** 2 - v_turn ** 2) / (2 * APPROACH.decel_mps2) + 100.  # starts unbound
    v, a = v0, 0.
    rows = []
    model = plan_model(v0, 2.)
    while d > D_TI:
      phase = 'committed' if d <= PROFILE.pulse.far_lead_max_m else 'armed'
      feed(planner, intent(state='active', routeId='r1', maneuverIdx=1, maneuverKind='turn', maneuverSide='right', phase=phase,
                           maneuverDistance=d, vTurn=v_turn, turnInDistance=D_TI, vTarget=command(d, v_turn, APPROACH, D_TI)))
      planner.update(planner_sm(v, v0, a, model=model, enabled=True))
      rows.append((d, v, a, float(planner.output_a_target), planner.source, planner.mpc.source))
      a += (float(planner.output_a_target) - a) * DT_MDL / lag
      v_next = max(v + a * DT_MDL, 0.)
      d -= (v + v_next) / 2 * DT_MDL
      v = v_next
    onset = next(row[0] for row in rows if row[2] < -0.05)
    return {'v_turn_in': v, 'onset': onset, 'rows': rows, 'faults': planner.nav_speed.faults,
            'peak_decel': -min(row[2] for row in rows if row[0] <= onset)}

  def test_approach_achieved_speed(self):
    for v_turn in (1.84, 2.71):  # 90 deg curb-side right and far-side left; both rate-bound
      for v0 in (8.9, 11.2, 13.4, 15.6):
        with self.subTest(v0=v0, v_turn=v_turn):
          r = self.run_approach(v0, v_turn)
          self.assertLessEqual(r['v_turn_in'], v_turn + APPROACH.skip_tol_rate_mps)
          self.assertGreater(r['v_turn_in'], v_turn - APPROACH.command_floor_mps)
          self.assertGreaterEqual(min(row[3] for row in r['rows']), CLIP)  # planner accel on every frame
          self.assertGreaterEqual(min(row[2] for row in r['rows']), CLIP)  # achieved accel
          self.assertEqual(r['faults'], 0)
          self.assertLessEqual(r['peak_decel'], 1.1)
          if v0 == 15.6:
            self.assertLessEqual(r['onset'], 145.)
          # the slowing is turnPilot's: once it binds, the planner's own min() picks the cruise law, not the MPC or e2e
          bound = [row for row in r['rows'] if row[4] == LPS.turnPilot]
          self.assertTrue(bound)
          self.assertTrue(all(row[5] == MpcSource.cruise for row in bound))
          self.assertTrue(all(row[2] > -0.05 for row in r['rows'] if row[4] != LPS.turnPilot))

  def test_planner_reads_intent_over_msgq(self):
    pm = messaging.PubMaster([TP_INTENT])  # before the planner's reader
    planner = LongitudinalPlanner(*toyota_params(), init_v=12.)
    data = intent_bytes(state='active', phase='armed', maneuverDistance=40., vTurn=1.84, vTarget=6.5)
    deadline = time.monotonic() + 2.
    while planner.source != LPS.turnPilot:
      pm.send(TP_INTENT, data)
      planner.update(planner_sm(12., 15.))
      self.assertLess(time.monotonic(), deadline, "the planner never took the intent")
      time.sleep(0.002)
    self.assertEqual(planner.output_v_target, 6.5)
    self.assertEqual(planner.nav_speed.faults, 0)
