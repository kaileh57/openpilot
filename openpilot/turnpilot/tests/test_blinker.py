"""blinker_view: the blinker on the side TurnPilot owns is hidden from stock code (plan 5.3, D14, U18)."""
import time
from types import SimpleNamespace
from unittest import mock

from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.turnpilot import blinker
from openpilot.turnpilot.blinker import BlinkerMask, IntentBlinker, blinker_view, owned_sides
from openpilot.turnpilot.intent import TP_INTENT
from openpilot.turnpilot.tests.test_desire import FakeReader, intent_msg

STALE_S = 0.5


def car_state(v_ego: float = 4., left: bool = False, right: bool = False):
  cs = car.CarState.new_message()
  cs.vEgo, cs.leftBlinker, cs.rightBlinker = v_ego, left, right
  return cs.as_reader()


def turn_zone(side: str = 'left', **fields):
  return intent_msg(**({'turnZone': True, 'maneuverSide': side, 'maneuverKind': 'turn', 'phase': 'prepare'} | fields))


class TestBlinkerMask(OpenpilotTestCase):
  def test_nothing_owned_returns_the_raw_message(self):
    mask = BlinkerMask()
    cs = car_state(left=True)
    mask.update(cs, False, False)
    self.assertIs(mask.view(cs), cs)
    self.assertFalse(mask.active)

  def test_owned_side_hidden_other_fields_read_through(self):
    mask = BlinkerMask()
    cs = car_state(v_ego=7., left=True)
    mask.update(cs, True, False)
    view = mask.view(cs)
    self.assertEqual((view.leftBlinker, view.rightBlinker, view.vEgo), (False, False, 7.))

  def test_opposite_side_and_hazards_pass_through(self):
    mask = BlinkerMask()
    for cs in (car_state(right=True), car_state(left=True, right=True)):
      mask.update(cs, True, False)
      self.assertIs(mask.view(cs), cs)  # hiding one side of the hazards would invent a lone right blinker

  def test_owned_side_latches_until_release(self):
    mask = BlinkerMask()
    held = car_state(left=True)
    mask.update(held, True, False)
    mask.update(held, False, False)  # ownership ended (zone over, laneNeed cleared or intent stale), stalk still on
    self.assertFalse(mask.view(held).leftBlinker)
    released = car_state()
    mask.update(released, False, False)
    self.assertFalse(mask.active)
    mask.update(held, False, False)  # a new signal after release is the driver's own
    self.assertIs(mask.view(held), held)

  def test_owned_sides(self):
    self.assertEqual(owned_sides(turn_zone('left')), (True, False))
    self.assertEqual(owned_sides(turn_zone('right', turnZone=False)), (False, False))
    self.assertEqual(owned_sides(intent_msg(laneNeed='right')), (False, True))
    self.assertEqual(owned_sides(turn_zone('left', laneNeed='right')), (True, True))
    self.assertEqual(owned_sides(intent_msg()), (False, False))


class TestBlinkerPauseExemption(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    Params().put('BlinkerPauseLateralControl', 1, block=True)
    self.reader = FakeReader()
    patcher = mock.patch.object(blinker, '_intent_blinker', IntentBlinker(self.reader, STALE_S))
    patcher.start()
    self.addCleanup(patcher.stop)
    self.bpl = BlinkerPauseLateral()
    self.bpl.get_params()  # 20 mph floor, no re-engage delay by default

  def paused(self, cs, intent=None, dt: float = 0.05) -> bool:
    self.reader.now += dt
    if intent is not None:
      self.reader.send(intent)
    return self.bpl.update(blinker_view(cs))

  def test_blinker_pause_exemption(self):
    self.assertTrue(self.bpl.enabled)
    self.assertTrue(self.paused(car_state(left=True)))  # control: without TurnPilot a blinker pauses steering
    self.assertFalse(self.paused(car_state()))

    self.assertFalse(self.paused(car_state(left=True), turn_zone('left')))  # same side in turnZone: a turn signal
    self.assertTrue(self.paused(car_state(right=True), turn_zone('left')))  # the opposite side still pauses
    self.assertFalse(self.paused(car_state(), intent_msg()))

    self.assertFalse(self.paused(car_state(right=True), intent_msg(laneNeed='right')))  # the requested lane change side
    self.assertFalse(self.paused(car_state(), intent_msg()))

    # intent goes stale mid-turn with the stalk on: still no pause until that blinker turns off
    self.assertFalse(self.paused(car_state(left=True), turn_zone('left', phase='executing')))
    for _ in range(30):
      self.assertFalse(self.paused(car_state(left=True)))
    self.assertTrue(self.reader.stopped(STALE_S))
    self.assertFalse(self.paused(car_state()))
    self.assertTrue(self.paused(car_state(left=True)))  # after release, with nothing owned, a blinker pauses again

  def test_faulted_intent_owns_nothing(self):
    self.assertTrue(self.paused(car_state(left=True), turn_zone('left', fault=True)))

  def test_controlsd_ext_hunk(self):
    """U18: ControlsExt._get_lat_active passes blinker_view(carState) to BlinkerPauseLateral."""
    controls = SimpleNamespace(blinker_pause_lateral=self.bpl)
    mads = SimpleNamespace(available=True, active=True)

    def lat_active(cs) -> bool:
      self.reader.now += 0.01
      return ControlsExt._get_lat_active(controls, {'carState': cs, 'selfdriveStateSP': SimpleNamespace(mads=mads)})

    self.assertFalse(lat_active(car_state(left=True)))
    self.reader.send(turn_zone('left'))
    self.assertTrue(lat_active(car_state(left=True)))
    self.assertFalse(lat_active(car_state(right=True)))


class TestRealIntent(OpenpilotTestCase):
  def test_blinker_view_reads_published_intent(self):
    pm = messaging.PubMaster([TP_INTENT])  # before the reader: a new publisher resets msgq's readers
    with mock.patch.object(blinker, '_intent_blinker', None):
      cs = car_state(left=True)
      deadline = time.monotonic() + 2.
      while blinker_view(cs) is cs:
        msg = messaging.new_message(TP_INTENT)
        msg.customReserved19 = turn_zone('left')
        pm.send(TP_INTENT, msg)
        self.assertLess(time.monotonic(), deadline, "intent never reached blinker_view")
        time.sleep(0.002)
      self.assertFalse(blinker_view(cs).leftBlinker)
      self.assertIsInstance(blinker._intent_blinker, IntentBlinker)
