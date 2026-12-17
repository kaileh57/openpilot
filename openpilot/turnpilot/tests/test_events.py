"""TurnPilot events, chimes and the selfdrived hunks (plan section 6, WP11: U15, U16, U17, U19).

Engagement, priority and RES tests drive a real SelfdriveD (update_events, both state machines, update_alerts and the
selfdriveState it publishes). Only its sockets are replaced: messages go in through SubMaster.update_msgs.
"""
import random
import subprocess
import sys
import tempfile
import time
import wave
from collections.abc import Callable
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import capnp

import openpilot.cereal.messaging as messaging
import openpilot.selfdrive.selfdrived.selfdrived as selfdrived
import openpilot.turnpilot.events as tp_events
from opendbc.car.structs import car
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import ToyotaFlags
from openpilot.cereal import custom, log
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.version import BuildMetadata, OpenpilotMetadata
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.ui import soundd
from openpilot.sunnypilot.mads.state import StateMachine as MadsStateMachine
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENT_NAME_SP, EVENTS_SP, EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import Alert, Priority
from openpilot.tools.turnpilot import make_sounds, play_sounds
from openpilot.turnpilot.events import (FALLBACK_ALERTS, NAV_STOPPED, NAVD_STOPPED, NAVD_UNREADABLE, PROFILE_UNREADABLE, STOPPED_MID_TURN,
                                        TP_ALERTS, TP_EVENTS_SP)
from openpilot.turnpilot.intent import INTENT_VERSION, TP_INTENT
from openpilot.turnpilot.nav import tuning

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
AlertSize = log.SelfdriveState.AlertSize
AudibleAlert = log.SelfdriveState.AudibleAlert
AudibleAlertSP = custom.SelfdriveStateSP.AudibleAlert
AlertLevel = log.DriverMonitoringState.AlertLevel
MonitoringPolicy = log.DriverMonitoringState.MonitoringPolicy
State = log.SelfdriveState.OpenpilotState
MadsState = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState

TP_EVENTS = tuple(TP_EVENTS_SP)
ENGAGEMENT_TYPES = {ET.ENABLE, ET.PRE_ENABLE, ET.OVERRIDE_LATERAL, ET.OVERRIDE_LONGITUDINAL, ET.NO_ENTRY,
                    ET.USER_DISABLE, ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE}
DM_EVENTS = {  # event -> (alertLevel, activePolicy) that raises it in selfdrived
  EventName.driverDistracted1: (AlertLevel.one, MonitoringPolicy.vision),
  EventName.driverDistracted2: (AlertLevel.two, MonitoringPolicy.vision),
  EventName.driverDistracted3: (AlertLevel.three, MonitoringPolicy.vision),
  EventName.driverUnresponsive1: (AlertLevel.one, MonitoringPolicy.wheeltouch),
  EventName.driverUnresponsive2: (AlertLevel.two, MonitoringPolicy.wheeltouch),
  EventName.driverUnresponsive3: (AlertLevel.three, MonitoringPolicy.wheeltouch),
}
EVENT_NAME = {v: k for k, v in EventName.schema.enumerants.items()}
NAVD_TEXTS = {  # what navd lists for each event in these tests
  EventNameSP.tpNavInfo: ("Route accepted", ""),
  EventNameSP.tpNavPrompt: ("Signal left: Main St", ""),
  EventNameSP.tpNavSkip: ("Turn skipped: too fast", ""),
  EventNameSP.tpNavHandback: ("Navigation ended: phone disconnected", ""),
  EventNameSP.tpNavTakeControl: ("TAKE CONTROL", "Turn too tight"),
}
ENGAGED = (State.enabled, True, True, MadsState.enabled, True, True)  # stock and MADS: state, enabled, active
DISENGAGED = (State.disabled, False, False, MadsState.disabled, False, False)
RES_PROMPT = ("Car holding: press RES when clear", "")
SOUNDS_DIR = Path(BASEDIR) / "openpilot/turnpilot/assets/sounds"

Alerts = dict[int, tuple[str, str]] | list[tuple[int, tuple[str, str]]]  # navd's alerts list, by event


def stale_s() -> float:
  return tp_events.intent_alerts().stale_s


class NoSubMaster:
  """A SubMaster stand-in for alert callbacks: TurnPilot's must read nothing from selfdrived's sm."""
  def __getitem__(self, service):
    raise AssertionError(f"TurnPilot alert callback read sm['{service}']")


def callback_alert(event: int) -> Alert:
  (callback,) = TP_EVENTS_SP[event].values()
  return callback(car.CarParams.new_message(), car.CarState.new_message(), NoSubMaster(), False, 0, 'standard')


class IntentFeed:
  """navd's side of the intent service, delivering each message into selfdrived's lazily created reader."""

  def __init__(self) -> None:
    self.pm = messaging.PubMaster([TP_INTENT])  # before the reader: a new publisher resets msgq's readers
    self.view = tp_events.intent_alerts()
    self.seq = 0

  def message(self, alerts: Alerts, hold_prompt: bool, fault: bool, **fields) -> bytes:
    entries = list(alerts.items()) if isinstance(alerts, dict) else alerts
    self.seq += 1
    msg = messaging.new_message(TP_INTENT, valid=True)
    intent = getattr(msg, TP_INTENT)
    intent.version = INTENT_VERSION
    intent.requestSeq = self.seq
    intent.holdPrompt = hold_prompt
    intent.fault = fault
    for name, value in fields.items():
      setattr(intent, name, value)
    for entry, (event, (text1, text2)) in zip(intent.init('alerts', len(entries)), entries, strict=True):
      entry.event = event
      entry.text1 = text1
      entry.text2 = text2
    return msg.to_bytes()

  def send(self, alerts: Alerts | None = None, hold_prompt: bool = False, fault: bool = False, **fields) -> None:
    """Publish until the reader holds this message, received fresh (a poll dates a message to the previous poll)."""
    data = self.message(alerts or {}, hold_prompt, fault, **fields)
    deadline = time.monotonic() + 2.
    while True:
      self.pm.send(TP_INTENT, data)
      now = time.monotonic()
      self.view.poll(now)
      last = self.view.reader.last
      if last is not None and last.requestSeq == self.seq and now - self.view.arrived < stale_s() / 2:
        return
      assert time.monotonic() < deadline, "intent never arrived"
      time.sleep(0.002)


class Selfdrive:
  """A real SelfdriveD on Prius CarParams (openpilot longitudinal, hybrid), engaged, with MADS on and engaged.

  Every service is kept alive and only the messages a test changes differ from a healthy car, so the baseline raises
  no event at all (checked in `test_harness_baseline_is_engaged_and_quiet`).
  """
  UNFED = ('deviceMotion', 'alertDebug', 'lateralManeuverPlan', 'userBookmark')  # receiving these raises events

  def __init__(self, testcase: OpenpilotTestCase) -> None:
    patcher = mock.patch.object(selfdrived, 'get_build_metadata',  # no git subprocess (it refreshes the git index)
                                return_value=BuildMetadata('test', OpenpilotMetadata('0', '', '0', '', '', 'test', False)))
    patcher.start()
    testcase.addCleanup(patcher.stop)
    Params().put_bool('Mads', True)
    CP = CarInterface.get_non_essential_params('TOYOTA_PRIUS')
    CP.openpilotLongitudinalControl = True
    CP.flags |= ToyotaFlags.HYBRID.value
    self.sd = selfdrived.SelfdriveD(CP.as_reader(), custom.CarParamsSP.new_message().as_reader())
    self.sd.pm = self
    self.sd.data_sample = lambda: self.CS.as_reader()
    self.sd.initialized = True
    self.sd.startup_event = None
    self.sd.startup_cruise_checked = True
    self.CS = car.CarState.new_message(canValid=True, gearShifter=car.CarState.GearShifter.drive, vEgo=10.)
    self.CS.cruiseState.available = True
    self.CS.cruiseState.enabled = True
    self.sd.CS_prev = self.CS.as_reader()
    self.fields: dict[str, Callable] = {}
    self.sent: dict[str, capnp.lib.capnp._DynamicStructBuilder] = {}
    self.engage(True)

  def engage(self, engaged: bool) -> None:
    self.sd.state_machine.state = State.enabled if engaged else State.disabled
    self.sd.enabled = self.sd.active = engaged
    self.sd.mads.state_machine.state = MadsState.enabled if engaged else MadsState.disabled
    self.sd.mads.enabled = self.sd.mads.active = engaged
    self.CS.cruiseState.enabled = engaged
    self.sd.CS_prev = self.CS.as_reader()

  def send(self, service: str, msg) -> None:
    self.sent[service] = msg

  def override(self, service: str, fill: Callable | None) -> None:
    """`fill(msg_builder)` runs on every step's message for `service`; None returns it to the healthy default."""
    if fill is None:
      self.fields.pop(service, None)
    else:
      self.fields[service] = fill

  def message(self, service: str):
    try:
      msg = messaging.new_message(service, valid=True)
    except capnp.lib.capnp.KjException:
      msg = messaging.new_message(service, 0, valid=True)  # list services
    if service == 'deviceState':
      msg.deviceState.freeSpacePercent = 100
      msg.deviceState.memoryUsagePercent = 10
      msg.deviceState.started = True
    elif service == 'extrinsicsCalibration':
      msg.extrinsicsCalibration.calStatus = log.ExtrinsicsCalibration.Status.calibrated
      msg.extrinsicsCalibration.rpyCalib = [0., 0., 0.]
    elif service == 'vehicleParameters':
      msg.vehicleParameters.valid = True
    if service in self.fields:
      self.fields[service](msg)
    return msg.as_reader()

  def step(self):
    sm = self.sd.sm
    sm.update_msgs(time.monotonic(), [self.message(s) for s in sm.services if s not in self.UNFED])
    for flags in (sm.alive, sm.freq_ok, sm.valid):
      flags.update(dict.fromkeys(sm.services, True))
    self.sd.step()
    return self.sent['selfdriveState'].selfdriveState

  def engagement(self) -> tuple:
    sd = self.sd
    return sd.state_machine.state, sd.enabled, sd.active, sd.mads.state_machine.state, sd.mads.enabled, sd.mads.active

  def raise_tp(self, events: tuple[int, ...]) -> None:
    """NavSpeed's relay: the TurnPilot events arrive in longitudinalPlanSP.events."""
    def fill(msg):
      for entry, event in zip(msg.longitudinalPlanSP.init('events', len(events)), events, strict=True):
        entry.name = event
    self.override('longitudinalPlanSP', fill if events else None)

  def raise_dm(self, event: int | None) -> None:
    def fill(msg):
      msg.driverMonitoringState.alertLevel, msg.driverMonitoringState.activePolicy = DM_EVENTS[event]
    self.override('driverMonitoringState', fill if event is not None else None)

  def processes(self, dead: set[str]) -> None:
    names = ('plannerd', 'controlsd', 'modeld', 'navd', 'mapsd')
    def fill(msg):
      for proc, name in zip(msg.managerState.init('processes', len(names)), names, strict=True):
        proc.name = name
        proc.shouldBeRunning = True
        proc.running = name not in dead
    self.override('managerState', fill)


class TpEventsTestCase(OpenpilotTestCase):
  def setup_method(self):
    patcher = mock.patch.object(tp_events, '_view', None)  # the reader binds to this test's msgq prefix
    patcher.start()
    self.addCleanup(patcher.stop)


class TestEngagement(TpEventsTestCase):
  def test_tp_events_never_change_engagement(self):
    for event, types in TP_EVENTS_SP.items():
      assert set(types) <= {ET.PERMANENT, ET.WARNING}, EVENT_NAME_SP[event]
      assert not set(types) & ENGAGEMENT_TYPES, EVENT_NAME_SP[event]

    # stock and MADS state machines, randomized events, with and without TurnPilot events, in one process
    rng = random.Random(1102)
    stock_events = [e for e, types in EVENTS.items() if types]
    sp_events = [e for e in EVENTS_SP if e not in TP_EVENTS_SP]
    for _ in range(3000):
      start = (rng.choice(list(State.schema.enumerants.values())), rng.choice(list(MadsState.schema.enumerants.values())))
      base = (rng.sample(stock_events, rng.randint(0, 3)), rng.sample(sp_events, rng.randint(0, 2)))
      tp = rng.sample(TP_EVENTS, rng.randint(1, len(TP_EVENTS)))
      assert run_state_machines(start, *base, []) == run_state_machines(start, *base, tp), (start, base, tp)

    # the real selfdrived, engaged and disengaged, with TurnPilot events raised (fresh intent listing their texts)
    feed = IntentFeed()
    feed.send(NAVD_TEXTS)
    car_ = Selfdrive(self)
    for engaged in (True, False):
      runs = {}
      for events in ((), *((e,) for e in TP_EVENTS), TP_EVENTS):
        car_.engage(engaged)
        car_.raise_tp(events)
        runs[events] = [(car_.step(), car_.engagement())[1] for _ in range(30)]
        assert set(events) <= set(car_.sd.events_sp.names)
      assert all(run == runs[()] for run in runs.values()), engaged
      assert runs[()][-1] == (ENGAGED if engaged else DISENGAGED)

  def test_no_tp_events_gives_stock_results(self):
    """Without TurnPilot events, U15 and U19 change nothing: the same random drive, frame by frame, as sunnypilot."""
    def drive(car_: Selfdrive) -> list[tuple]:
      rng = random.Random(1031)
      frames = []
      for _ in range(400):
        field = rng.choice(('doorOpen', 'seatbeltUnlatched', 'brakePressed', 'gasPressed', 'steeringPressed', 'standstill',
                            'enabled', 'dm', 'none'))
        if field == 'standstill':
          car_.CS.standstill = car_.CS.cruiseState.standstill = not car_.CS.standstill
          car_.CS.vEgo = 0. if car_.CS.standstill else 10.
        elif field == 'enabled':
          car_.CS.cruiseState.enabled = not car_.CS.cruiseState.enabled
        elif field == 'dm':
          car_.raise_dm(rng.choice((None, *DM_EVENTS)))
        elif field != 'none':
          setattr(car_.CS, field, not getattr(car_.CS, field))
        ss = car_.step()
        frames.append((car_.sd.events.names.copy(), car_.sd.events_sp.names.copy(), car_.engagement(),
                       car_.sd.AM.current_alert.alert_type, ss.alertSound.raw, ss.alertText1, ss.alertText2))
      return frames

    IntentFeed()  # a publisher exists but navd sends nothing
    turnpilot = drive(Selfdrive(self))
    without_tp = {e: types for e, types in EVENTS_SP.items() if e not in TP_EVENTS_SP}
    with mock.patch.dict(EVENTS_SP, without_tp, clear=True), \
         mock.patch('openpilot.sunnypilot.selfdrive.car.car_specific.tp_hold_prompt', return_value=False):
      sunnypilot = drive(Selfdrive(self))
    assert any(EventName.resumeRequired in frame[0] for frame in sunnypilot)  # the drive does reach the RES banner
    assert turnpilot == sunnypilot

  def test_navd_death_keeps_engagement(self):
    car_ = Selfdrive(self)
    assert {'navd', 'mapsd'} <= car_.sd.ignored_processes
    car_.processes(set())
    for _ in range(20):
      car_.step()
    healthy = car_.engagement()
    assert healthy == ENGAGED
    assert not car_.sd.events.names

    for route_pending in (False, True):
      if route_pending:
        Params().put('TurnPilotRoute', {'version': 1, 'id': 'r1'}, block=True)
      for dead in ({'navd'}, {'mapsd'}, {'navd', 'mapsd'}):
        car_.processes(dead)
        for _ in range(50):
          car_.step()
          assert EventName.processNotRunning not in car_.sd.events.names, dead
        assert car_.engagement() == healthy, (dead, route_pending)
        assert not car_.sd.events.names and not car_.sd.events_sp.names

    # control: the same harness does raise processNotRunning, and disengages, for a process that is not ignored
    car_.processes({'plannerd'})
    car_.step()
    assert EventName.processNotRunning in car_.sd.events.names
    assert car_.engagement()[0] == State.softDisabling


class TestAlerts(TpEventsTestCase):
  def test_harness_baseline_is_engaged_and_quiet(self):
    car_ = Selfdrive(self)
    for _ in range(10):
      ss = car_.step()
    assert not car_.sd.events.names and not car_.sd.events_sp.names
    assert car_.engagement() == ENGAGED
    assert ss.alertSound == AudibleAlert.none and car_.sd.AM.current_alert.alert_type == ''

  def test_dm_alerts_win(self):
    feed = IntentFeed()
    feed.send(NAVD_TEXTS)
    car_ = Selfdrive(self)
    for dm_event in DM_EVENTS:
      dm_alert = EVENTS[dm_event][ET.PERMANENT]
      for tp_event in TP_EVENTS:
        for delay in (0, 1, 7):  # the TurnPilot event starts on the same frame as the DM alert, or later
          car_.sd.AM = AlertManager()
          car_.raise_tp(())
          car_.raise_dm(dm_event)
          for frame in range(delay + 15):
            if frame == delay:
              car_.raise_tp((tp_event,))
            ss = car_.step()
            assert dm_event in car_.sd.events.names
            assert car_.sd.AM.current_alert.alert_type == f"{EVENT_NAME[dm_event]}/permanent", (dm_event, tp_event, delay)
            assert ss.alertSound == dm_alert.audible_alert and ss.alertText1 == dm_alert.alert_text_1
          assert tp_event in car_.sd.events_sp.names

          # control: without the DM alert, the TurnPilot alert and its sound are what selfdrived shows
          car_.raise_dm(None)
          for _ in range(2):
            ss = car_.step()
          assert car_.sd.AM.current_alert.alert_type.startswith(EVENT_NAME_SP[tp_event]), (dm_event, tp_event)
          assert ss.alertSound.raw == TP_ALERTS[tp_event].sound

  def test_dm_priorities(self):
    for spec in TP_ALERTS.values():
      assert spec.priority < Priority.LOW
    lowest_dm = min(EVENTS[e][ET.PERMANENT].priority for e in DM_EVENTS)
    assert lowest_dm == Priority.LOW

  def test_alert_text_per_event(self):
    feed = IntentFeed()
    car_ = Selfdrive(self)
    feed.send(NAVD_TEXTS)
    for event, text in NAVD_TEXTS.items():
      alert = callback_alert(event)
      assert (alert.alert_text_1, alert.alert_text_2) == text, EVENT_NAME_SP[event]

    # two concurrent TurnPilot alerts in the real selfdrived each keep their own text
    car_.raise_tp((EventNameSP.tpNavPrompt, EventNameSP.tpNavSkip))
    car_.step()
    for event in (EventNameSP.tpNavPrompt, EventNameSP.tpNavSkip):
      alert = car_.sd.AM.alerts[f"{EVENT_NAME_SP[event]}/permanent"].alert
      assert (alert.alert_text_1, alert.alert_text_2) == NAVD_TEXTS[event]

    # relay lag: plannerd relays an event from an intent that selfdrived's reader has already moved past
    feed.send({EventNameSP.tpNavPrompt: ("Signal right: Oak Ave", "")})
    feed.send({})
    assert callback_alert(EventNameSP.tpNavPrompt).alert_text_1 == "Signal right: Oak Ave"

    # listed longer ago than the stale threshold, while newer intent keeps arriving: never navd's old text
    end = time.monotonic() + stale_s() + 0.05
    while time.monotonic() < end:
      feed.send({})
    assert callback_alert(EventNameSP.tpNavPrompt).alert_text_1 == TP_ALERTS[EventNameSP.tpNavPrompt].unlisted[0]

    # unlisted while intent is fresh: NavSpeed raised these on its own (a fault in plannerd, or its view of the intent went
    # stale first), so the handback says only that navigation stopped, and the take-control alert why to take control
    handback = callback_alert(EventNameSP.tpNavHandback)
    assert (handback.alert_text_1, handback.alert_text_2) == NAV_STOPPED
    take_control = callback_alert(EventNameSP.tpNavTakeControl)
    assert (take_control.alert_text_1, take_control.alert_text_2) == STOPPED_MID_TURN

    # stale intent (navd reports a fault): the hard-coded texts, never navd's (more cases in the test below)
    feed.send(NAVD_TEXTS, fault=True)
    for event, spec in TP_ALERTS.items():
      alert = callback_alert(event)
      assert (alert.alert_text_1, alert.alert_text_2) == spec.stale != NAVD_TEXTS[event], EVENT_NAME_SP[event]

  def test_alert_entries(self):
    feed = IntentFeed()
    # the first entry per event wins; an entry without text1 counts as unlisted
    feed.send([(EventNameSP.tpNavSkip, ("Turn missed", "")), (EventNameSP.tpNavSkip, ("Other", "")),
               (EventNameSP.tpNavInfo, ("", "No first line"))])
    assert callback_alert(EventNameSP.tpNavSkip).alert_text_1 == "Turn missed"
    info = callback_alert(EventNameSP.tpNavInfo)
    assert (info.alert_text_1, info.alert_text_2) == TP_ALERTS[EventNameSP.tpNavInfo].unlisted

  def test_stale_intent_shows_hard_coded_texts(self):
    feed = IntentFeed()
    expected = {event: spec.stale for event, spec in TP_ALERTS.items()}
    assert set(expected.values()) == {NAVD_STOPPED, STOPPED_MID_TURN}

    def assert_hard_coded():
      for event, text in expected.items():
        alert = callback_alert(event)
        assert (alert.alert_text_1, alert.alert_text_2) == text, EVENT_NAME_SP[event]

    # no intent ever received
    assert_hard_coded()

    # navd reports a fault
    feed.send(NAVD_TEXTS, hold_prompt=True, fault=True)
    assert_hard_coded()
    assert not tp_events.tp_hold_prompt()

    # navd stops publishing: older than the stale threshold
    feed.send(NAVD_TEXTS, hold_prompt=True)
    assert tp_events.tp_hold_prompt()
    time.sleep(stale_s() + 0.05)
    assert_hard_coded()
    assert not tp_events.tp_hold_prompt()

    # navd's last message drained after a gap in polling: dated to the previous poll, so stale, never navd's text
    feed.send(NAVD_TEXTS)
    time.sleep(stale_s() + 0.05)
    feed.pm.send(TP_INTENT, feed.message(NAVD_TEXTS, hold_prompt=True, fault=False))
    alert = callback_alert(EventNameSP.tpNavPrompt)
    assert feed.view.reader.last.requestSeq == feed.seq  # the callback's own poll drained it
    assert (alert.alert_text_1, alert.alert_text_2) == NAVD_STOPPED
    assert not tp_events.tp_hold_prompt()

  def test_tp_alert_sanity(self):
    feed = IntentFeed()
    cases = {
      'navd, one line': {e: (f"Line for {EVENT_NAME_SP[e]}", "") for e in TP_EVENTS},
      'navd, two lines': {e: (f"Line for {EVENT_NAME_SP[e]}", "Second line") for e in TP_EVENTS},
      'unlisted': {},
    }
    alerts = []
    for listed in cases.values():
      feed.send(listed)
      alerts += [(e, callback_alert(e)) for e in TP_EVENTS]
    feed.send(fault=True)
    alerts += [(e, callback_alert(e)) for e in TP_EVENTS]
    feed.send(desire=5)  # unreadable: NAVD_UNREADABLE
    alerts += [(e, callback_alert(e)) for e in TP_EVENTS]
    assert any((a.alert_text_1, a.alert_text_2) == NAVD_UNREADABLE for _, a in alerts)
    alerts += list(tp_events.PROFILE_ALERTS.items())  # the reader failed on a broken profile

    for event, a in alerts:
      (event_type,) = TP_EVENTS_SP[event]
      assert isinstance(a, Alert)
      assert len(a.alert_text_1) > 0
      if a.alert_size == AlertSize.small:
        assert len(a.alert_text_2) == 0
      else:
        assert a.alert_size == AlertSize.mid and len(a.alert_text_2) > 0
      assert a.duration >= 0. and a.creation_delay == 0.
      assert a.priority < Priority.LOW
      assert event_type in (ET.WARNING, ET.PERMANENT)
      assert a.audible_alert == AudibleAlert.none or a.audible_alert in soundd.sound_list, EVENT_NAME_SP[event]

  def test_res_prompt_outranks_stock(self):
    feed = IntentFeed()
    car_ = Selfdrive(self)
    car_.CS.vEgo = 0.
    car_.CS.standstill = True
    car_.CS.cruiseState.standstill = True
    car_.raise_tp((EventNameSP.tpNavPrompt,))

    # fresh intent with holdPrompt: the TurnPilot prompt and its chime, stock's silent banner removed
    feed.send({EventNameSP.tpNavPrompt: RES_PROMPT}, hold_prompt=True)
    for _ in range(5):
      ss = car_.step()
      feed.send({EventNameSP.tpNavPrompt: RES_PROMPT}, hold_prompt=True)
    assert EventName.resumeRequired not in car_.sd.events.names
    assert car_.sd.AM.current_alert.alert_type == "tpNavPrompt/permanent"
    assert (ss.alertText1, ss.alertText2) == RES_PROMPT
    assert ss.alertSound.raw == AudibleAlertSP.tpPrompt

    # controls: stock raises resumeRequired here, and it wins whenever the hold prompt is not fresh
    for hold_prompt, fault in ((False, False), (True, True)):
      car_.sd.AM = AlertManager()
      feed.send({EventNameSP.tpNavPrompt: RES_PROMPT}, hold_prompt=hold_prompt, fault=fault)
      ss = car_.step()
      assert EventName.resumeRequired in car_.sd.events.names, (hold_prompt, fault)
      assert car_.sd.AM.current_alert.alert_type == "resumeRequired/warning"
      assert ss.alertSound == AudibleAlert.none
    feed.send({EventNameSP.tpNavPrompt: RES_PROMPT}, hold_prompt=True)
    time.sleep(stale_s() + 0.1)  # navd stops: holdPrompt goes stale and the stock banner returns
    car_.sd.AM = AlertManager()
    car_.step()
    assert EventName.resumeRequired in car_.sd.events.names
    assert car_.sd.AM.current_alert.alert_type == "resumeRequired/warning"


class TestUnreadableIntent(TpEventsTestCase):
  """DRV-3: an intent with an enum raw outside the schema is navd stopped in modeld and NavSpeed (which hands back), so
  selfdrived reads nothing from it: not navd's texts, not the hold prompt. Its events say why."""

  def test_unreadable_intent(self):
    feed = IntentFeed()
    for raws in ({'desire': 5}, {'laneNeed': 3}, {'phase': 9}, {'state': 7}, {'gps': 3}):
      feed.send(NAVD_TEXTS, hold_prompt=True)
      assert tp_events.tp_hold_prompt()
      assert callback_alert(EventNameSP.tpNavPrompt).alert_text_1 == NAVD_TEXTS[EventNameSP.tpNavPrompt][0]
      feed.send(NAVD_TEXTS, hold_prompt=True, **raws)
      assert tp_events.tp_hold_prompt() is False, raws  # stock's resumeRequired banner stays
      for event, spec in TP_ALERTS.items():
        alert = callback_alert(event)
        expected = NAVD_UNREADABLE if spec.stale == NAVD_STOPPED else spec.stale
        assert (alert.alert_text_1, alert.alert_text_2) == expected, (raws, EVENT_NAME_SP[event])


class Boom(Exception):
  """The injected fault."""


class TestFaults(TpEventsTestCase):
  """selfdrived calls tp_hold_prompt() every frame and the alert callbacks whenever a TurnPilot event is up: an exception
  there must never reach selfdrived. The hold prompt falls back to False (stock's banner stays), each alert to its generic
  text, and each failing entry point is logged at most once per LOG_EVERY_S."""

  def setup_method(self):
    for name, value in (('_view_failed', False), ('_profile_broken', False), ('_logged', {})):
      patcher = mock.patch.object(tp_events, name, value)
      patcher.start()
      self.addCleanup(patcher.stop)
    patcher = mock.patch.object(tp_events, 'cloudlog')
    self.log = patcher.start()
    self.addCleanup(patcher.stop)

  def assert_fallbacks(self) -> None:
    assert tp_events.tp_hold_prompt() is False
    for event, spec in TP_ALERTS.items():
      alert = callback_alert(event)
      assert alert is FALLBACK_ALERTS[event]
      assert (alert.alert_text_1, alert.alert_text_2) == spec.unlisted, EVENT_NAME_SP[event]

  def test_reader_that_fails_to_build(self):
    boom = mock.Mock(side_effect=Boom("no intent reader"))
    with mock.patch.object(tp_events, 'IntentAlerts', boom):
      for _ in range(100):
        self.assert_fallbacks()
    assert boom.call_count == 1  # not rebuilt every frame
    assert self.log.exception.call_count == 2  # once per entry point (tp_hold_prompt, alert) within LOG_EVERY_S
    with mock.patch.object(tp_events.time, 'monotonic', return_value=time.monotonic() + tp_events.LOG_EVERY_S + 1.):
      self.assert_fallbacks()
    assert self.log.exception.call_count == 4

  def test_reader_that_fails_on_a_broken_profile(self):
    """DRV-2: provisional.json broken. NavSpeed hands back on its own fault (test_nav_speed), and every alert names the
    cause on its free second line; the reader is not rebuilt every frame."""
    bad = mock.Mock(side_effect=tuning.ProfileError("provisional.json: not a profile"))
    with mock.patch.object(tuning, 'load', bad):
      for _ in range(100):
        assert tp_events.tp_hold_prompt() is False
        for event, spec in TP_ALERTS.items():
          alert = callback_alert(event)
          assert (alert.alert_text_1, alert.alert_text_2) == (spec.unlisted[0], spec.unlisted[1] or PROFILE_UNREADABLE)
          assert alert.alert_size == AlertSize.mid
          assert (alert.priority, alert.audible_alert, alert.alert_status) == \
                 (FALLBACK_ALERTS[event].priority, spec.sound, spec.status)
    assert bad.call_count == 1
    assert self.log.exception.call_count == 2

  def test_reader_that_fails_to_read(self):
    feed = IntentFeed()
    feed.send(NAVD_TEXTS, hold_prompt=True)
    assert tp_events.tp_hold_prompt()
    boom = mock.Mock(side_effect=Boom("bad intent"))
    with mock.patch.object(feed.view.reader, 'update', boom):
      self.assert_fallbacks()
    assert boom.called
    assert tp_events.tp_hold_prompt()  # the fault passed: the view reads again
    assert callback_alert(EventNameSP.tpNavPrompt).alert_text_1 == NAVD_TEXTS[EventNameSP.tpNavPrompt][0]

  def test_selfdrived_survives_view_faults(self):
    """The real selfdrived at a hold with the RES prompt up: a failing view leaves stock's resumeRequired banner and
    engagement as they were, and the TurnPilot alert plannerd relayed still shows, with its generic text."""
    feed = IntentFeed()
    car_ = Selfdrive(self)
    car_.CS.vEgo = 0.
    car_.CS.standstill = True
    car_.CS.cruiseState.standstill = True
    car_.raise_tp((EventNameSP.tpNavPrompt,))
    feed.send({EventNameSP.tpNavPrompt: RES_PROMPT}, hold_prompt=True)
    car_.step()
    assert car_.sd.AM.current_alert.alert_type == "tpNavPrompt/permanent"  # control: the prompt replaces stock's banner

    boom = mock.Mock(side_effect=Boom("view"))
    for patch in (mock.patch.object(tp_events.IntentAlerts, 'poll', boom),
                  mock.patch.object(tp_events, 'intent_alerts', boom)):
      car_.sd.AM = AlertManager()
      with patch:
        for _ in range(10):
          car_.step()
      assert boom.called
      assert EventName.resumeRequired in car_.sd.events.names
      assert car_.sd.AM.current_alert.alert_type == "resumeRequired/warning"
      prompt = car_.sd.AM.alerts["tpNavPrompt/permanent"].alert
      assert (prompt.alert_text_1, prompt.alert_text_2) == TP_ALERTS[EventNameSP.tpNavPrompt].unlisted
      assert car_.engagement() == ENGAGED
      boom.reset_mock()


class TestImports(OpenpilotTestCase):
  def test_import_orders(self):
    """No import cycle: selfdrived, plannerd and card import these modules in different orders."""
    modules = ("openpilot.turnpilot.events", "openpilot.sunnypilot.selfdrive.selfdrived.events",
               "openpilot.selfdrive.selfdrived.events", "openpilot.sunnypilot.selfdrive.car.car_specific")
    check = ("from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP",
             "from openpilot.turnpilot.events import TP_EVENTS_SP",
             "assert TP_EVENTS_SP.items() <= EVENTS_SP.items()")
    for first in modules:
      code = "; ".join((f"import {first}", *check))
      subprocess.run([sys.executable, "-W", "error", "-c", code], cwd=BASEDIR, check=True, capture_output=True)


class TestSounds(OpenpilotTestCase):
  def test_sounds_not_lfs(self):
    loaded = soundd.Soundd().loaded_sounds  # soundd's own path rule and its mono, 16-bit, 48 kHz asserts
    for name, raw in AudibleAlertSP.schema.enumerants.items():
      if raw < AudibleAlertSP.promptSingleLow:  # stock sounds and the reserved block
        continue
      assert raw in soundd.sound_list_sp and raw in loaded, name
      if not name.startswith('tp'):
        continue
      path = (Path(BASEDIR) / "openpilot/selfdrive/assets/sounds" / soundd.sound_list_sp[raw][0]).resolve()
      assert path.parent == SOUNDS_DIR.resolve(), name
      rel = path.relative_to(Path(BASEDIR).resolve())
      out = subprocess.run(["git", "check-attr", "filter", "diff", "merge", "text", "--", str(rel)],
                           cwd=BASEDIR, capture_output=True, text=True, check=True).stdout
      assert out.splitlines() == [f"{rel}: {attr}: unset" for attr in ("filter", "diff", "merge", "text")], out

  def test_make_sounds_byte_identical(self):
    with tempfile.TemporaryDirectory() as tmp:
      paths = make_sounds.make_sounds(Path(tmp))
      assert [p.name for p in paths] == ["tp_prompt.wav", "tp_skip.wav", "tp_handback.wav"]
      for path in paths:
        assert path.read_bytes() == (SOUNDS_DIR / path.name).read_bytes(), path.name

  def test_chimes_are_distinct_and_soft(self):
    samples = {}
    for name in make_sounds.CHIMES:
      with wave.open(str(SOUNDS_DIR / f"{name}.wav")) as wav:
        assert (wav.getnchannels(), wav.getsampwidth(), wav.getframerate()) == (1, 2, 48000)
        frames = wav.readframes(wav.getnframes())
      data = [int.from_bytes(frames[i:i + 2], 'little', signed=True) for i in range(0, len(frames), 2)]
      samples[name] = data
      assert 0.3 < len(data) / 48000 < 1.5, name
      assert max(abs(s) for s in data) <= 0.7 * 32767, name  # no louder than stock chimes
      assert abs(data[0]) < 50 and abs(data[-1]) < 50, name  # no click at either end
    assert len({tuple(s) for s in samples.values()}) == len(samples)

  def test_play_sounds_chimes(self):
    chimes = play_sounds.chimes()
    assert {name: raw for name, (raw, _) in chimes.items()} == {
      "tp_prompt": AudibleAlertSP.tpPrompt, "tp_skip": AudibleAlertSP.tpSkip, "tp_handback": AudibleAlertSP.tpHandback}
    for name, (raw, length) in chimes.items():
      with wave.open(str(SOUNDS_DIR / f"{name}.wav")) as wav:
        assert length == wav.getnframes() / wav.getframerate()
      assert play_sounds.selfdrive_state(raw).selfdriveState.alertSound.raw == raw


def run_state_machines(start: tuple, stock_events: list[int], sp_events: list[int], tp_events: list[int]) -> tuple:
  """One selfdrived frame of the stock and MADS state machines, in selfdrived's order."""
  events, events_sp = Events(), EventsSP()
  for e in stock_events:
    events.add(e)
  for e in (*sp_events, *tp_events):
    events_sp.add(e)
  stock = StateMachine()
  stock.state = start[0]
  selfdrive = SimpleNamespace(state_machine=stock, events=events, events_sp=events_sp, enabled=False)
  mads = MadsStateMachine(SimpleNamespace(selfdrive=selfdrive))
  mads.state = start[1]
  selfdrive.enabled, active = stock.update(events)
  mads_engagement = mads.update()
  return stock.state, selfdrive.enabled, active, stock.soft_disable_timer, sorted(stock.current_alert_types), mads.state, mads_engagement
