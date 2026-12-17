"""NavSpeed and the planner seam (plan 5.8, 5.9, WP10: U13, U14).

Most tests inject intent straight into NavSpeed's own reader (`SubMaster.update_msgs`) on a fake clock, so freshness and
dead reckoning are exact. Two tests publish through msgq to check the wiring. The planner tests drive the real
LongitudinalPlanner with the hunks applied, fed plain dicts as the longitudinal maneuver suite does.
"""
import time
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
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET
from openpilot.turnpilot.events import NAVD_STOPPED, STOPPED_MID_TURN, TP_ALERTS
from openpilot.turnpilot.intent import INTENT_VERSION, NO_CAP, TP_INTENT
from openpilot.turnpilot.nav import tuning
from openpilot.turnpilot.nav.speed_model import command
from openpilot.turnpilot.nav_speed import HANDBACK_FRAMES, NavSpeed

LPS = custom.LongitudinalPlanSP.LongitudinalPlanSource
MpcSource = log.LongitudinalPlan.LongitudinalPlanSource
EventNameSP = custom.OnroadEventSP.EventName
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


class NoSm:
  """The planner's sm when NavSpeed must read nothing from it."""
  def __getitem__(self, service):
    raise AssertionError(f"NavSpeed read sm['{service}']")


def reading_nothing(nav: NavSpeed):
  """Hand nav.update a NoSm in place of the planner's sm."""
  return mock.patch.object(nav, 'update', side_effect=lambda _, events: NavSpeed.update(nav, NoSm(), events))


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
  """NavSpeed on a fake clock at the planner's 20 Hz, with intent injected into its own reader."""
  def __init__(self, long_control: bool = True) -> None:
    self.nav = NavSpeed(toyota_params(long_control)[0])
    self.t = 1000.

  def send(self, msg) -> None:
    inject(self.nav, msg, self.t - RECV_OFFSET)

  def step(self, v: float = 0., sm=None) -> list[int]:
    events = EventsSP()
    self.nav.update({'carState': car.CarState(vEgo=v)} if sm is None else sm, events, self.t)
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

  def test_no_intent_identical_to_stock(self):
    """No intent, and idle navd (fresh intent with no cap), leave every planner output as stock computes it.

    Without intent NavSpeed never binds (turnPilot is the last entry, so a tie goes to a stock source), keeps the U14
    clip at 0 (stock's clip is negative, so min() leaves it), raises no event and reads nothing from sm. A planner fed
    idle intent must then match it frame for frame."""
    for seed in range(3):
      bare, idle, uncapped = self.planner(10.), self.planner(10.), self.planner(10.)
      with reading_nothing(bare.nav_speed):
        for sm in random_frames(seed, 600):
          bare.update(sm)
          feed(idle, intent(state='idle'))
          idle.update(sm)
          feed(uncapped, intent(state='active', phase='armed', maneuverDistance=400., vTarget=60.))
          uncapped.update(sm)
          self.assertNotEqual(bare.source, LPS.turnPilot)
          self.assertEqual(bare.tp_a_cruise_min, 0.)
          self.assertFalse(set(bare.events_sp.names) & TP_ALERTS.keys())
          self.assertEqual(planner_state(idle), planner_state(bare))
          self.assertEqual(planner_state(uncapped), planner_state(bare))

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
    return {'v_turn_in': v, 'onset': onset, 'rows': rows,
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
