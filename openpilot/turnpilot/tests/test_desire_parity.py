"""With no route, TurnPilotDesireHelper is the stock DesireHelper, frame for frame (plan WP9 "Regression").

The stock tests build stock DesireHelper, so passing them proves nothing about the subclass. This file reruns their test
classes with the module-level DesireHelper rebound to TurnPilotDesireHelper, and drives both classes side by side for
10,000 randomized frames in modeld's call order, once with no intent publisher and once with navd's fresh idle intent.
"""
from dataclasses import dataclass, fields
from types import SimpleNamespace
from unittest import mock

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState, TurnDirection
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.tests import test_auto_lane_change, test_lane_turn_desire
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_lane_turn_desire import set_lane_turn_params  # noqa: F401  fixture
from openpilot.turnpilot.desire import TurnPilotDesireHelper
from openpilot.turnpilot.intent import INTENT_VERSION, TP_INTENT
from openpilot.turnpilot.tests.test_modeld_hooks import fill, stock_runner, turn_memory, wait_status

FRAMES = 10_000
COMPARED = ('desire', 'lane_change_state', 'lane_change_direction', 'lane_turn_direction', 'lane_change_timer', 'prev_one_blinker',
            'turn_frames')


class Rebound:
  """Runs a stock test class with its module's DesireHelper bound to TurnPilotDesireHelper, for this test only."""
  stock_module = None

  def setUp(self):
    patcher = mock.patch.object(self.stock_module, 'DesireHelper', TurnPilotDesireHelper)
    patcher.start()
    self.addCleanup(patcher.stop)
    super().setUp()


class TestLaneTurnDesireTurnPilot(Rebound, test_lane_turn_desire.TestLaneTurnDesire):
  stock_module = test_lane_turn_desire


class TestDesireHelperIntegrationTurnPilot(Rebound, test_lane_turn_desire.TestDesireHelperIntegration):
  stock_module = test_lane_turn_desire


class TestAutoLaneChangeControllerTurnPilot(Rebound, test_auto_lane_change.TestAutoLaneChangeController):
  stock_module = test_auto_lane_change


class TestRebinding(OpenpilotTestCase):
  def test_rebound_classes_build_the_subclass(self):
    for case in (TestLaneTurnDesireTurnPilot('test_lane_turn_desire_disabled'),
                 TestDesireHelperIntegrationTurnPilot('test_nudge_overrides_edge_detection'),
                 TestAutoLaneChangeControllerTurnPilot('test_reset')):
      with self.subTest(type(case).__name__):
        case.setUp()
        try:
          self.assertIs(case.stock_module.DesireHelper, TurnPilotDesireHelper)
        finally:
          case.doCleanups()
        self.assertIs(case.stock_module.DesireHelper, DesireHelper)


@dataclass
class CarState:
  vEgo: float = 0.
  leftBlinker: bool = False
  rightBlinker: bool = False
  leftBlindspot: bool = False
  rightBlindspot: bool = False
  steeringPressed: bool = False
  steeringTorque: float = 0.
  brakePressed: bool = False
  standstill: bool = False


class Inputs:
  """Randomized frames that hold each input for a while, so multi-frame lane changes and lane turns happen."""
  def __init__(self, seed: int) -> None:
    self.rng = np.random.default_rng(seed)
    self.cs = CarState()
    self.target_speed = 0.
    self.blinker_hold = 0
    self.lateral_active = True
    self.high_prob = True
    self.left_edge = self.right_edge = False

  def chance(self, p: float) -> bool:
    return bool(self.rng.random() < p)

  def next(self) -> tuple[CarState, bool, float, bool, bool]:
    cs, rng = self.cs, self.rng
    if self.chance(0.01):
      self.target_speed = float(rng.choice([0., 3., 6., 8.5, 9.5, 12., 20., 30.]))
    cs.vEgo = float(np.clip(cs.vEgo + np.clip(self.target_speed - cs.vEgo, -0.3, 0.3) + rng.normal(0, 0.05), 0, 35))
    cs.standstill = cs.vEgo < 0.01
    self.blinker_hold -= 1
    if self.blinker_hold <= 0:  # some holds outlast the stock lane-turn re-pulse period (98 frames)
      cs.leftBlinker, cs.rightBlinker = [(False, False), (True, False), (False, True), (True, True)][rng.choice(4, p=[.4, .27, .27, .06])]
      self.blinker_hold = int(rng.choice([3, 10, 30, 80, 250]))
    if self.chance(0.05):
      cs.steeringPressed = not cs.steeringPressed
      cs.steeringTorque = float(rng.normal(0, 1))
    if self.chance(0.02):
      cs.brakePressed = not cs.brakePressed
    if self.chance(0.01):
      cs.leftBlindspot = not cs.leftBlindspot
    if self.chance(0.01):
      cs.rightBlindspot = not cs.rightBlindspot
    if self.chance(0.02):
      self.left_edge = not self.left_edge
    if self.chance(0.02):
      self.right_edge = not self.right_edge
    if self.chance(0.005):
      self.lateral_active = not self.lateral_active
    if self.chance(0.04):
      self.high_prob = not self.high_prob
    prob = float(rng.uniform(0.3, 1.) if self.high_prob else rng.uniform(0., 0.03))
    return CarState(**{f.name: getattr(cs, f.name) for f in fields(CarState)}), self.lateral_active, prob, self.left_edge, self.right_edge

  def params(self) -> None:
    rng, params = self.rng, Params()
    params.put('AutoLaneChangeTimer', int(rng.choice([AutoLaneChangeMode.OFF, AutoLaneChangeMode.NUDGE, AutoLaneChangeMode.NUDGELESS,
                                                      AutoLaneChangeMode.HALF_SECOND, AutoLaneChangeMode.ONE_SECOND,
                                                      AutoLaneChangeMode.TWO_SECONDS, AutoLaneChangeMode.THREE_SECONDS])), block=True)
    params.put_bool('AutoLaneChangeBsmDelay', self.chance(0.5), block=True)
    params.put_bool('LaneTurnDesire', self.chance(0.7), block=True)
    params.put('LaneTurnValue', float(rng.uniform(5, 25)), block=True)


def idle_intent() -> bytes:
  msg = messaging.new_message(TP_INTENT)
  intent = getattr(msg, TP_INTENT)
  intent.version = INTENT_VERSION
  intent.state = 'idle'
  return msg.to_bytes()


class TestParity(OpenpilotTestCase):
  def run_side_by_side(self, seed: int, publish: bool) -> None:
    inputs = Inputs(seed)
    inputs.params()
    pm = messaging.PubMaster([TP_INTENT]) if publish else None  # before the reader: a new publisher resets msgq's readers
    stock, tp = DesireHelper(), TurnPilotDesireHelper()
    runner = stock_runner()
    queue = turn_memory(runner)[1][0]
    fill(queue)

    seen = {name: set() for name in ('desire', 'lane_change_state', 'lane_turn_direction')}
    repulses = 0
    for frame in range(FRAMES):
      if frame and frame % 250 == 0:
        inputs.params()  # both helpers re-read params on the same frame counter
      if pm is not None:
        pm.send(TP_INTENT, idle_intent())
      cs, lateral_active, prob, left_edge, right_edge = inputs.next()
      sm = {'carState': SimpleNamespace(vEgo=cs.vEgo, standstill=cs.standstill), 'controlsState': SimpleNamespace(curvature=0.02)}
      tp.before_run(sm, (runner,))
      stock.update(cs, lateral_active, prob, left_edge, right_edge)
      tp.update(cs, lateral_active, prob, left_edge, right_edge)
      for name in COMPARED:
        self.assertEqual(getattr(tp, name), getattr(stock, name), f"frame {frame}: {name}")
      for name, values in seen.items():
        values.add(getattr(stock, name))
      repulses += stock.lane_turn_direction != TurnDirection.none and stock.desire == log.Desire.none

    if publish:
      self.assertTrue(tp.reader.seen)
      self.assertTrue(tp.reader.fresh(tp.profile.intent.fresh_s))
    np.testing.assert_array_equal(queue.numpy(), 1)  # no clear without a route
    self.assertEqual(tp.status['clear_ok'], None)
    self.assertEqual(tp.status['clear_seq_baseline'], 0 if publish else None)  # K10: written only on the first followed intent
    wait_status(tp.status)

    # the randomized drive reached every state the comparison is meant to cover
    self.assertEqual(seen['lane_change_state'], {LaneChangeState.off, LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting})
    self.assertEqual(seen['desire'], {log.Desire.none, log.Desire.turnLeft, log.Desire.turnRight, log.Desire.laneChangeLeft,
                                      log.Desire.laneChangeRight})
    self.assertEqual(seen['lane_turn_direction'], {TurnDirection.none, TurnDirection.turnLeft, TurnDirection.turnRight})
    self.assertGreater(repulses, 0)  # the stock lane-turn re-pulse (turn_frames % turn_repulse) fired

  def test_parity_no_intent(self):
    self.run_side_by_side(seed=11, publish=False)

  def test_parity_idle_intent(self):
    self.run_side_by_side(seed=23, publish=True)
