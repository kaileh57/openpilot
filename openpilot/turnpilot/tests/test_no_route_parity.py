"""No-route parity (owner rule, scoped by NAV_PLAN D16): with no route loaded, plannerd's outputs and the alerts and sounds the
driver gets equal stock sunnypilot 88990b7f7's. The process set is not stock and is not compared here: navd runs onroad and
offroad, and mapsd runs only while a route or bare destination is loaded (DRV-4).

The real chain runs side by side with the stock one, frame by frame:
  - navd: the manager's NavD (car=Car(), Prius CarParams with openpilot longitudinal), idle with no route, on test_navd_integration's
    simulated clock;
  - its intent, through intent_msg, into the planner's NavSpeed (HEAD's LongitudinalPlanner, U13/U14) and over msgq into
    selfdrived's intent view (turnpilot/events.py);
  - selfdrived's car events (CarEvents, unchanged from stock), CarSpecificEventsSP with the U19 hunk, the merged event specs and
    a real AlertManager at 100 Hz.
The stock arm runs 88990b7f7's planner and CarSpecificEventsSP, loaded with `git show` (no checkout, no network), on the same
inputs. Every frame must give the same onroad events, the same longitudinalPlanSP.events, the same planner outputs, the same
current alert and the same alert sound.

The drive: moving, a stop, holds at standstill while the model wants to go (the RES prompt's condition), wants to stop, or a
lead stands within 4 m, a creep off, another stop; meanwhile modeld reports an unknown runner layout, mapsd should run and
does not, and modelV2.big flips. Each of these is something navd would announce with a route loaded.
"""
import os
import subprocess
import sys
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch

import openpilot.cereal.messaging as messaging
import openpilot.turnpilot.events as tp_events
from opendbc.car.structs import car
from opendbc.car.toyota.values import ToyotaFlags
from openpilot.cereal import log
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET
from openpilot.turnpilot.intent import TP_INTENT
from openpilot.turnpilot.nav import navd as navd_module
from openpilot.turnpilot.nav.navd import MAPSD
from openpilot.turnpilot.nav.tests.test_executor import make_model
from openpilot.turnpilot.nav.tests.test_navd_integration import DT, READY_S, Rig, inputs, model_status
from openpilot.turnpilot.tests.test_nav_speed import feed, plan_model, planner_sm, planner_state, toyota_params

STOCK = '88990b7f7'
REPO = Path(__file__).resolve().parents[3]
FRAMES_PER_TICK = 5  # selfdrived runs at 100 Hz, navd and plannerd at 20 Hz
V_CRUISE = 15.  # m/s, the set speed
EventName = log.OnroadEvent.EventName


def stock_source(path: str) -> str:
  """A file as it is at the stock base, from the local object store only."""
  result = subprocess.run(['git', '-C', str(REPO), 'show', f'{STOCK}:{path}'], capture_output=True,
                          env={**os.environ, 'GIT_NO_LAZY_FETCH': '1'})
  if result.returncode != 0:
    raise AssertionError(f'{STOCK}:{path} is not in the local git objects (fetch the full history): {result.stderr.decode()}')
  return result.stdout.decode()


def stock_module(name: str, path: str, replace: tuple[tuple[str, str], ...] = ()) -> types.ModuleType:
  if name in sys.modules:
    return sys.modules[name]
  src = stock_source(path)
  for old, new in replace:
    assert old in src, old
    src = src.replace(old, new)
  module = types.ModuleType(name)
  sys.modules[name] = module
  exec(compile(src, f'{STOCK}:{path}', 'exec'), module.__dict__)
  return module


def stock_modules() -> tuple[types.ModuleType, types.ModuleType]:
  """88990b7f7's LongitudinalPlanner (with its LongitudinalPlannerSP) and its CarSpecificEventsSP."""
  stock_module('tp_stock_sp_planner', 'openpilot/sunnypilot/selfdrive/controls/lib/longitudinal_planner.py')
  planner = stock_module('tp_stock_planner', 'openpilot/selfdrive/controls/lib/longitudinal_planner.py', (
    ('from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP',
     'from tp_stock_sp_planner import LongitudinalPlannerSP'),))
  car_specific = stock_module('tp_stock_car_specific', 'openpilot/sunnypilot/selfdrive/car/car_specific.py')
  return planner, car_specific


def manager_state(t: float, mapsd_running: bool):
  msg = messaging.new_message('managerState', valid=True)
  proc = msg.managerState.init('processes', 1)[0]
  proc.name, proc.running, proc.shouldBeRunning, proc.exitCode = MAPSD, mapsd_running, True, 0 if mapsd_running else -11
  msg.logMonoTime = int(t * 1e9)
  return msg.as_reader()


def big_model(model, big: bool):
  msg = messaging.new_message('modelV2')
  msg.modelV2 = model
  msg.modelV2.big = big
  return msg.as_reader().modelV2


class Frame:
  """One navd tick of the drive: what the car, the model and the radar show."""

  def __init__(self, v: float, accel: float = 0., should_stop: bool = False, lead: float | None = None, big: bool = False,
               mapsd_running: bool = True) -> None:
    self.v, self.accel, self.should_stop, self.lead, self.big, self.mapsd_running = v, accel, should_stop, lead, big, mapsd_running

  @property
  def standstill(self) -> bool:
    return self.v <= 0.

  def navd_msgs(self, t: float) -> list:
    model = big_model(make_model(v=max(self.v, 0.1), should_stop=self.should_stop, accel=self.accel), self.big)
    return inputs(t, self.v, standstill=self.standstill, cruise_standstill=self.standstill, v_cruise=V_CRUISE * 3.6,
                  model=model, lead=self.lead) + [manager_state(t, self.mapsd_running)]

  def planner_sm(self) -> dict:
    lead = (self.lead, 0.) if self.lead is not None else None
    return planner_sm(self.v, V_CRUISE, model=plan_model(max(self.v, 0.1), self.accel, self.should_stop, lead), enabled=True,
                      lead=lead)

  def car_state(self) -> car.CarState:
    cs = car.CarState.new_message(vEgo=self.v, standstill=self.standstill, gearShifter=car.CarState.GearShifter.drive)
    cs.cruiseState.enabled = cs.cruiseState.available = True
    cs.cruiseState.standstill = self.standstill
    cs.cruiseState.speed = V_CRUISE
    return cs.as_reader()


def drive() -> list[Frame]:
  frames: list[Frame] = []

  def hold(seconds: float, **kw) -> None:
    frames.extend(Frame(**kw) for _ in range(round(seconds / DT)))

  hold(READY_S + 1., v=10.)  # navd has read CarParams
  frames.extend(Frame(v=10. * (1. - k / 40), accel=-1.5, should_stop=True) for k in range(40))  # a stop
  hold(3., v=0., accel=0.5)  # holding, the model wants to go and the way is clear: the RES prompt's condition
  hold(1.5, v=0., accel=-0.5, should_stop=True)  # the model wants to stop
  hold(1.5, v=0., accel=0.5, lead=3.)  # a lead within 4 m
  hold(2.5, v=0., accel=0.5, mapsd_running=False)  # clear again; mapsd should run and does not
  frames.extend(Frame(v=0.1 * k, accel=0.5) for k in range(1, 21))  # creeping off
  hold(1., v=2., big=True)  # modelV2.big flips
  frames.extend(Frame(v=2. * (1. - k / 20), accel=-1., should_stop=True, big=True) for k in range(20))  # another stop
  hold(3., v=0., accel=0.5, big=True)
  return frames


class Arm:
  """selfdrived's alert path for one build: car events, CarSpecificEventsSP, the planner's events, AlertManager."""

  def __init__(self, CP, CP_SP, planner, car_specific_cls) -> None:
    self.CP, self.CP_SP = CP, CP_SP
    self.planner = planner
    self.car_events = CarEvents(CP)
    self.car_specific = car_specific_cls(CP, CP_SP)
    self.am = AlertManager()
    self.CS_prev = car.CarState.new_message().as_reader()

  def frame(self, frame: int, CS, CC) -> tuple:
    events = self.car_events.update(CS, self.CS_prev, CC)
    self.CS_prev = CS
    events_sp = EventsSP()
    events_sp.add_from_msg(self.planner.events_sp.to_msg())
    events_sp.add_from_msg(self.car_specific.update(CS, events).to_msg())
    args = [self.CP, CS, None, False, 0, log.LongitudinalPersonality.standard]
    alerts = events.create_alerts([ET.PERMANENT, ET.WARNING], args) + events_sp.create_alerts([ET.PERMANENT, ET.WARNING], args)
    self.am.add_many(frame, alerts)
    self.am.process_alerts(frame, set())
    alert = self.am.current_alert
    return (tuple(events.names), tuple(events_sp.names), alert.alert_type, alert.alert_text_1, alert.alert_text_2,
            alert.audible_alert)


class TestNoRouteParity(unittest.TestCase):
  def setUp(self):
    self.enterContext(OpenpilotPrefix())
    self.enterContext(patch.object(navd_module.cloudlog, 'event'))
    # selfdrived's intent view is process-wide: give this test its own, on this prefix's msgq
    view, failed = tp_events._view, tp_events._view_failed
    tp_events._view, tp_events._view_failed = None, False
    self.addCleanup(setattr, tp_events, '_view', view)
    self.addCleanup(setattr, tp_events, '_view_failed', failed)

  def test_alerts_and_sounds_match_stock(self):
    stock_planner, stock_car_specific = stock_modules()
    CP, CP_SP = toyota_params()
    CP.flags |= ToyotaFlags.HYBRID.value  # the Prius: stock raises resumeRequired at every held standstill
    rig = Rig(status=model_status(layout='unknown'))  # navd as main() builds it, CarParams with openpilot longitudinal
    self.addCleanup(rig.close)
    head = Arm(CP, CP_SP, LongitudinalPlanner(CP, CP_SP, init_v=10.), CarSpecificEventsSP)
    base = Arm(CP, CP_SP, stock_planner.LongitudinalPlanner(CP, CP_SP, init_v=10.), stock_car_specific.CarSpecificEventsSP)
    pm = messaging.PubMaster([TP_INTENT])
    CC = car.CarControl.new_message(enabled=True, latActive=True, longActive=True).as_reader()

    differences, stock_resume, frame = [], 0, 0
    for k, f in enumerate(drive()):
      rig.tick(f.navd_msgs(rig.t + DT))
      intent = rig.pm.sent[-1]
      self.assertEqual(intent[0], TP_INTENT)
      # plannerd: NavSpeed reads the intent that just arrived, then both planners run on the same inputs
      feed(head.planner, messaging.log_from_bytes(intent[1]))
      sm = f.planner_sm()
      head.planner.update(sm)
      base.planner.update(sm)
      if planner_state(head.planner) != planner_state(base.planner):
        differences.append((k, 'planner', planner_state(head.planner)[-1], planner_state(base.planner)[-1]))
      # selfdrived: the intent over msgq for turnpilot/events.py, then 100 Hz frames
      pm.send(TP_INTENT, intent[1])
      time.sleep(0.002)
      CS = f.car_state()
      for _ in range(FRAMES_PER_TICK):
        got, want = head.frame(frame, CS, CC), base.frame(frame, CS, CC)
        stock_resume += want[2] == 'resumeRequired/warning'
        if got != want:
          differences.append((k, frame, got, want))
        frame += 1

    self.assertGreater(stock_resume, 0, 'the drive never reached the held standstill where stock shows resumeRequired')
    self.assertEqual(rig.navd.model_status.get('layout'), 'unknown')  # navd read the status it would announce on a route
    self.assertEqual(differences[:5], [], f'{len(differences)} frames differ from {STOCK}')


if __name__ == '__main__':
  unittest.main()
