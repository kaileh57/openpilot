"""TurnPilotDesireHelper behaviour (plan 5.3, 5.5, 5.6, 5.9; WP9), driven frame by frame in modeld's order."""
import math
import time
from dataclasses import dataclass
from types import SimpleNamespace
from unittest import mock

import numpy as np

from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.vehicle_model import VehicleModel
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeDirection, LaneChangeState, TurnDirection
from openpilot.turnpilot import desire as desire_module
from openpilot.turnpilot.desire import INTENT_DESIRES, STOCK_Q, TurnPilotDesireHelper
from openpilot.turnpilot.intent import INTENT_VERSION, TP_INTENT, Intent, IntentReader
from openpilot.turnpilot.modeld_hooks import clear_turn_memory, turn_memory
from openpilot.turnpilot.nav import tuning
from openpilot.turnpilot.tests.test_modeld_hooks import fill, stock_runner, stockdep_runner, wait_status

MPH = 0.44704
Desire = log.Desire
PRIUS = VehicleModel(interfaces[TOYOTA.TOYOTA_PRIUS].get_non_essential_params(TOYOTA.TOYOTA_PRIUS))


def controls_curvature(steering_deg: float, v_ego: float) -> float:
  """controlsState.curvature as controlsd computes it (controlsd.py:92) for a steeringAngleDeg, which is left-positive."""
  return -PRIUS.calc_curvature(math.radians(steering_deg), v_ego, 0.)


@dataclass
class CarState:
  vEgo: float = 10.
  leftBlinker: bool = False
  rightBlinker: bool = False
  leftBlindspot: bool = False
  rightBlindspot: bool = False
  steeringPressed: bool = False
  steeringTorque: float = 0.
  brakePressed: bool = False
  standstill: bool = False


def intent_msg(**fields):
  msg = messaging.new_message(TP_INTENT)
  intent = getattr(msg, TP_INTENT)
  intent.version = INTENT_VERSION
  intent.state = 'active'
  for name, value in fields.items():
    setattr(intent, name, value)
  return getattr(messaging.log_from_bytes(msg.to_bytes()), TP_INTENT)


class FakeSubMaster:
  def __init__(self) -> None:
    self.seen = {TP_INTENT: False}
    self.updated = {TP_INTENT: False}
    self.recv_time = {TP_INTENT: 0.}
    self.msg = None

  def __getitem__(self, service: str):
    return self.msg


class FakeReader(IntentReader):
  """IntentReader's own freshness logic on a fake clock and a fake socket."""
  def __init__(self) -> None:
    self.sm = FakeSubMaster()
    self.now = 1000.
    self.pending = None

  def send(self, intent) -> None:
    self.pending = intent

  def update(self) -> bool:
    new = self.pending is not None
    if new:
      self.sm.msg, self.sm.seen[TP_INTENT], self.sm.recv_time[TP_INTENT] = self.pending, True, self.now
      self.pending = None
    self.sm.updated[TP_INTENT] = new
    return new

  def age(self, now: float | None = None) -> float:
    return super().age(self.now if now is None else now)


class Navd:
  """The intent fields navd would publish, at 20 Hz while alive."""
  def __init__(self, **fields) -> None:
    self.fields = {'pulseSeq': 0, 'clearSeq': 0} | fields
    self.alive = True

  def pulse(self, desire: str = 'turnLeft', **fields) -> None:
    self.fields |= {'desire': desire, 'pulseSeq': self.fields['pulseSeq'] + 1} | fields

  def clear(self, **fields) -> None:
    self.fields |= {'desire': 'none', 'clearSeq': self.fields['clearSeq'] + 1} | fields

  def message(self):
    return intent_msg(**self.fields) if self.alive else None


def turn_left(**fields) -> Navd:
  return Navd(**({'maneuverKind': 'turn', 'maneuverSide': 'left', 'maneuverAngle': 90., 'phase': 'armed', 'turnZone': True} | fields))


class Drive:
  """One modeld frame per step: read DH.desire for the model input, before_run, model.run, update."""
  def __init__(self, dh: TurnPilotDesireHelper, reader: FakeReader, navd: Navd | None = None, runner=None) -> None:
    self.dh, self.reader, self.navd = dh, reader, navd
    self.runner = stock_runner() if runner is None else runner
    self.prev = np.zeros(8, dtype=np.float32)
    self.frame = 0
    self.edges: list[tuple[int, int]] = []   # (frame, desire index) rising edges in the model input (modeld.py:213-216)
    self.desires: list[int] = []
    self.states: list[int] = []
    self.turns: list[int] = []

  def step(self, cs: CarState, lateral_active: bool = True, lane_change_prob: float = 0., curvature: float = 0.,
           left_edge: bool = False, right_edge: bool = False) -> None:
    self.reader.now += DT_MDL
    if self.navd is not None and (msg := self.navd.message()) is not None:
      self.reader.send(msg)
    pulse = np.zeros(8, dtype=np.float32)
    pulse[self.dh.desire] = 1
    pulse[0] = 0
    edge = np.where(pulse - self.prev > .99, pulse, 0)
    self.prev[:] = pulse
    if edge.any():
      self.edges.append((self.frame, int(edge.argmax())))
    sm = {'carState': SimpleNamespace(vEgo=cs.vEgo, standstill=cs.standstill), 'controlsState': SimpleNamespace(curvature=curvature)}
    self.dh.before_run(sm, (self.runner,))
    self.dh.update(cs, lateral_active, lane_change_prob, left_edge, right_edge)
    self.desires.append(self.dh.desire)
    self.states.append(self.dh.lane_change_state)
    self.turns.append(self.dh.lane_turn_direction)
    self.frame += 1

  def run(self, frames: int, cs: CarState, **kwargs) -> None:
    for _ in range(frames):
      self.step(cs, **kwargs)


def set_params(**values) -> None:
  params = Params()
  for key, value in values.items():
    params.put(key, value, block=True)


class DesireTestCase(OpenpilotTestCase):
  def drive(self, navd: Navd | None = None, runner=None, **params) -> Drive:
    set_params(**({'AutoLaneChangeTimer': 0, 'LaneTurnDesire': True, 'LaneTurnValue': 20.} | params))
    reader = FakeReader()
    dh = TurnPilotDesireHelper(reader=reader)
    self.addCleanup(self.flush_status, dh)
    return Drive(dh, reader, navd, runner)

  @staticmethod
  def flush_status(dh: TurnPilotDesireHelper) -> None:
    # the status write is non-blocking: let it land before the test's params directory goes away. It is written on a
    # runner change and when the first intent sets the clearSeq baseline
    if dh.runners or dh.clear_seq is not None:
      wait_status(dh.status)

  def commit(self, d: Drive, cs: CarState, desire: str = 'turnLeft') -> None:
    """Baseline frames, then one pulse; returns once the desire is held."""
    d.run(3, cs)
    d.navd.pulse(desire, phase='committed')
    d.run(3, cs)
    self.assertEqual(d.dh.desire, INTENT_DESIRES[Intent.schema.enumerants[desire]])


class TestEdges(DesireTestCase):
  def test_one_edge_per_pulse_seq(self):
    d = self.drive(turn_left())
    cs = CarState(vEgo=6.)
    d.run(5, cs)
    self.assertEqual(d.edges, [])  # the first pulseSeq seen is a baseline, never an edge
    d.navd.pulse(phase='committed')
    start = d.frame
    d.run(60, cs)
    self.assertEqual(d.edges, [(start + 2, Desire.turnLeft)])  # one none frame, then the desire
    self.assertEqual(d.desires[start], Desire.none)
    self.assertEqual(set(d.desires[start + 1:]), {Desire.turnLeft})

    d.navd.pulse(phase='executing')  # a fresh pulseSeq on a held desire: none frame, then a new edge
    start = d.frame
    d.run(10, cs)
    self.assertEqual(d.edges[1:], [(start + 2, Desire.turnLeft)])

  def test_no_edge_while_lateral_inactive(self):
    d = self.drive(turn_left())
    cs = CarState(vEgo=6.)
    d.run(5, cs)
    d.navd.pulse(phase='committed')
    d.run(20, cs, lateral_active=False)
    d.run(20, cs)  # lateral back with the same pulseSeq: the dropped edge is not replayed
    self.assertEqual(d.edges, [])
    self.assertEqual(set(d.desires), {Desire.none})
    d.navd.pulse(phase='committed')  # navd's response check re-requests it
    d.run(5, cs)
    self.assertEqual([e[1] for e in d.edges], [Desire.turnLeft])

  def test_hold_across_lat_active_gap(self):
    d = self.drive(turn_left())
    cs = CarState(vEgo=3.)
    self.commit(d, cs)
    d.run(20, cs, lateral_active=False)
    d.run(20, cs)
    self.assertEqual(len(d.edges), 1)
    self.assertEqual(set(d.desires[-40:]), {Desire.turnLeft})

  def test_keep_maps_by_name(self):
    self.assertEqual(INTENT_DESIRES[Intent.keepLeft], Desire.keepLeft)
    self.assertEqual(INTENT_DESIRES[Intent.keepRight], Desire.keepRight)
    d = self.drive(Navd(maneuverKind='keep', maneuverSide='right', maneuverAngle=-20., phase='armed'))
    self.commit(d, CarState(vEgo=25.), 'keepRight')
    self.assertEqual([e[1] for e in d.edges], [Desire.keepRight])

  def test_clear_and_pulse_in_one_message(self):
    # back-to-back maneuvers: navd clears the finished turn and pulses the next in the same intent frame
    runner = stock_runner()
    d = self.drive(turn_left(), runner=runner)
    cs = CarState(vEgo=4.)
    self.commit(d, cs)
    fill(turn_memory(runner)[1][0])
    d.navd.clear()
    d.navd.pulse('turnRight', maneuverSide='right', phase='committed')
    start = d.frame
    with mock.patch.object(desire_module, 'clear_turn_memory', wraps=clear_turn_memory) as clear:
      d.run(10, cs)
      clear.assert_called_once()
    self.assertEqual(d.edges[1:], [(start + 2, Desire.turnRight)])
    self.assertEqual(d.dh.status['clear_seq_applied'], 1)
    self.assertTrue(d.dh.status['clear_ok'])
    np.testing.assert_array_equal(turn_memory(runner)[1][0].numpy()[..., 1:3], 0)  # cleared before the new edge ran

  def test_first_clear_seq_is_reported_as_baseline(self):
    """K10: modeld starting just after navd bumped clearSeq takes that clearSeq as its baseline, clears nothing for it, and
    says so in TurnPilotModelStatus, so navd does not read it as a clear never applied. Later clears are applied."""
    runner = stock_runner()
    d = self.drive(turn_left(clearSeq=7), runner=runner)
    cs = CarState(vEgo=4.)
    with mock.patch.object(desire_module, 'clear_turn_memory', wraps=clear_turn_memory) as clear:
      d.run(5, cs)
      clear.assert_not_called()
    self.assertEqual((d.dh.status['clear_seq_baseline'], d.dh.status['clear_seq_applied']), (7, None))
    self.assertEqual(wait_status(d.dh.status)['clear_seq_baseline'], 7)
    d.navd.clear()
    d.run(3, cs)
    self.assertEqual((d.dh.status['clear_seq_baseline'], d.dh.status['clear_seq_applied']), (7, 8))
    self.assertEqual(wait_status(d.dh.status)['clear_seq_applied'], 8)

  def test_no_status_write_without_intent(self):
    """With no intent the helper writes nothing on the frame path: the baseline is set only by a followed intent."""
    d = self.drive(runner=stock_runner())
    d.run(3, CarState(vEgo=4.))  # the first before_run writes the runner layout
    with mock.patch.object(d.dh, '_write_status') as write:
      d.run(20, CarState(vEgo=4.))
      write.assert_not_called()
    self.assertIsNone(d.dh.status['clear_seq_baseline'])

  def test_navd_release_drops_desire(self):
    d = self.drive(turn_left())
    cs = CarState(vEgo=4.)
    self.commit(d, cs)
    d.navd.clear(phase='done')
    d.run(10, cs)
    self.assertEqual(d.dh.desire, Desire.none)
    self.assertEqual(len(d.edges), 1)


class TestRefresh(DesireTestCase):
  def refresh_edges(self, d: Drive, repulse_ok: bool) -> list[int]:
    cs = CarState(vEgo=8.)
    d.navd.fields['repulseOk'] = repulse_ok
    self.commit(d, cs)
    d.run(3 * d.dh.q, cs)
    return [frame for frame, _ in d.edges]

  def test_refresh_only_with_repulse_ok(self):
    edges = self.refresh_edges(self.drive(turn_left()), True)
    self.assertGreaterEqual(len(edges), 3)
    self.assertEqual(set(np.diff(edges)), {STOCK_Q - 6 + 1})  # a none frame at Q - 6, the desire on the next frame
    self.assertEqual(len(self.refresh_edges(self.drive(turn_left()), False)), 1)

  def test_q_from_modeld_v2_assignment(self):
    d = self.drive(turn_left())
    self.assertEqual(d.dh.q, STOCK_Q)
    self.assertEqual(d.dh.turn_repulse, 98)  # the stock lane-turn re-pulse is unchanged
    small = stockdep_runner()
    # modeld_v2/modeld.py:378-380
    desire_frames = [q.shape[0] for m in (small, None) if m is not None for name, q in m.adapter.input_queues.items() if 'desire' in name]
    d.dh.turn_repulse = min(desire_frames) - 2
    self.assertEqual(d.dh.q, 100)
    self.assertEqual(d.dh.turn_repulse, 98)

    d = self.drive(turn_left(), runner=small)
    d.dh.turn_repulse = min(desire_frames) - 2
    self.assertEqual(set(np.diff(self.refresh_edges(d, True))), {100 - 6 + 1})


class TestIntentGaps(DesireTestCase):
  def test_intent_gap_no_edge(self):
    d = self.drive(turn_left())
    cs = CarState(vEgo=3.)
    self.commit(d, cs)
    d.navd.fields['phase'] = 'executing'
    d.run(5, cs)

    d.navd.alive = False
    d.run(6, cs)  # 0.3 s gap: below the 0.5 s stale threshold, the desire holds
    self.assertEqual(set(d.desires[-6:]), {Desire.turnLeft})
    d.navd.alive = True
    d.run(20, cs)
    self.assertEqual(len(d.edges), 1)
    self.assertFalse(d.dh.finishing)

    d.navd.alive = False
    d.run(12, cs)  # 0.6 s: navd counts as stopped, the local finish starts and the desire drops
    self.assertTrue(d.dh.finishing)
    self.assertEqual(d.dh.desire, Desire.none)
    d.navd.alive = True
    d.run(40, cs)  # intent returns with the same pulseSeq: no edge, the desire stays none
    self.assertEqual(len(d.edges), 1)
    self.assertEqual(set(d.desires[-40:]), {Desire.none})

    d.navd.pulse(phase='executing')
    d.run(5, cs)
    self.assertEqual(len(d.edges), 2)

  def test_fault_counts_as_stopped(self):
    d = self.drive(turn_left())
    cs = CarState(vEgo=3.)
    self.commit(d, cs)
    d.navd.fields |= {'phase': 'executing', 'fault': True}
    d.run(2, cs)
    self.assertEqual(d.dh.desire, Desire.none)
    self.assertTrue(d.dh.finishing)

  def test_stale_before_commit_has_no_local_finish(self):
    d = self.drive(turn_left())
    cs = CarState(vEgo=8.)
    d.run(5, cs)
    d.navd.alive = False
    d.run(20, cs)
    self.assertFalse(d.dh.finishing)
    self.assertEqual(d.edges, [])


class TestLocalFinish(DesireTestCase):
  def finish(self, angle: float):
    runner = stock_runner()
    d = self.drive(turn_left(maneuverAngle=angle), runner=runner)
    cs = CarState(vEgo=3.)
    self.commit(d, cs)
    d.navd.fields['phase'] = 'executing'
    d.run(2, cs)
    d.navd.alive = False
    return d, cs, runner

  def test_local_finish(self):
    d, cs, runner = self.finish(90.)
    queue = turn_memory(runner)[1][0]
    fill(queue)
    curvature = controls_curvature(300., cs.vEgo)  # Prius wheel 300 deg left at 3 m/s
    self.assertLess(curvature, 0.)  # controlsState.curvature is right-positive
    with mock.patch.object(desire_module, 'clear_turn_memory', wraps=clear_turn_memory) as clear:
      for _ in range(74):  # about 78 deg at 1.05 deg per frame
        d.step(cs, curvature=curvature)
        clear.assert_not_called()
      self.assertGreater(d.dh.yaw, 70.)  # counted as a left turn
      self.assertTrue(d.dh.finishing)
      self.assertEqual(d.dh.desire, Desire.none)
      for _ in range(5):
        d.step(cs, curvature=curvature)
      clear.assert_called_once()  # at max(25, 90 - 10) = 80 deg, once
    self.assertGreaterEqual(d.dh.yaw, 80.)
    self.assertFalse(d.dh.finishing)
    np.testing.assert_array_equal(queue.numpy()[..., 1:3], 0)
    self.assertTrue(d.dh.status['local_finish'])
    self.assertTrue(d.dh.status['clear_ok'])
    self.assertEqual(len(d.edges), 1)
    self.standstill_clears_at_once()

  def test_local_finish_right_turn_counts_right_yaw(self):
    runner = stock_runner()
    d = self.drive(Navd(maneuverKind='turn', maneuverSide='right', maneuverAngle=-90., phase='armed', turnZone=True), runner=runner)
    cs = CarState(vEgo=3.)
    self.commit(d, cs, 'turnRight')
    d.navd.fields['phase'] = 'executing'
    d.run(2, cs)
    d.navd.alive = False
    with mock.patch.object(desire_module, 'clear_turn_memory', wraps=clear_turn_memory) as clear:
      d.run(15, cs, curvature=controls_curvature(300., cs.vEgo))  # turning left is not progress on a right turn
      clear.assert_not_called()
      self.assertTrue(d.dh.finishing)
      d.run(100, cs, curvature=controls_curvature(-300., cs.vEgo))
      clear.assert_called_once()
    self.assertFalse(d.dh.finishing)
    self.assertLessEqual(d.dh.yaw, 0.)

  def standstill_clears_at_once(self) -> None:
    d, cs, _ = self.finish(90.)
    with mock.patch.object(desire_module, 'clear_turn_memory', wraps=clear_turn_memory) as clear:
      d.run(12, cs, curvature=controls_curvature(5., cs.vEgo))
      clear.assert_not_called()
      self.assertTrue(d.dh.finishing)
      d.step(CarState(vEgo=0., standstill=True))
      clear.assert_called_once()
    self.assertFalse(d.dh.finishing)

  def test_finish_ends_when_pulse_leaves_memory(self):
    d, cs, _ = self.finish(90.)
    with mock.patch.object(desire_module, 'clear_turn_memory') as clear:
      d.run(STOCK_Q + 5, cs, curvature=0.)  # a turn that never progresses: nothing left to clear once Q frames pass
      clear.assert_not_called()
    self.assertFalse(d.dh.finishing)


class TestNavLaneChange(DesireTestCase):
  def lane_need(self, **fields) -> Navd:
    return Navd(**({'laneNeed': 'left', 'laneNeedId': 7, 'laneOk': True} | fields))

  def signal(self, d: Drive, cs: CarState, frames: int = 20, **kwargs) -> None:
    d.run(3, cs, **kwargs)
    cs.leftBlinker = True
    d.run(frames, cs, **kwargs)

  def test_lane_change_needs_stalk(self):
    for mph in (5, 25):
      with self.subTest(mph=mph):
        d = self.drive(self.lane_need())
        cs = CarState(vEgo=mph * MPH)
        d.run(40, cs, lane_change_prob=0.5)
        self.assertEqual(set(d.states), {LaneChangeState.off})  # no stalk, no change

        cs.leftBlinker = True
        d.step(cs, lane_change_prob=0.5)
        self.assertEqual(d.dh.lane_change_state, LaneChangeState.laneChangeStarting)
        self.assertEqual(d.dh.lane_change_direction, LaneChangeDirection.left)
        d.run(10, cs, lane_change_prob=0.5)
        self.assertEqual(d.dh.desire, Desire.laneChangeLeft)
        self.assertNotIn(LaneChangeState.preLaneChange, d.states)

  def test_stalk_already_on_must_cycle(self):
    navd = self.lane_need()
    navd.fields['laneNeed'] = 'none'
    d = self.drive(navd)
    cs = CarState(vEgo=8., leftBlinker=True)
    d.run(5, cs)
    navd.fields['laneNeed'] = 'left'
    d.run(20, cs, lane_change_prob=0.5)
    self.assertNotIn(LaneChangeState.laneChangeStarting, d.states)
    cs.leftBlinker = False
    d.run(3, cs)
    cs.leftBlinker = True
    d.step(cs, lane_change_prob=0.5)
    self.assertEqual(d.dh.lane_change_state, LaneChangeState.laneChangeStarting)

  def test_entry_blocked(self):
    for name, cs_fields, kwargs, navd_fields in (('blind spot', {'leftBlindspot': True}, {}, {}),
                                                 ('edge', {}, {'left_edge': True}, {}),
                                                 ('laneOk', {}, {}, {'laneOk': False})):
      with self.subTest(name):
        d = self.drive(self.lane_need(**navd_fields))
        self.signal(d, CarState(vEgo=8., **cs_fields), lane_change_prob=0.5, **kwargs)
        self.assertEqual(set(d.states), {LaneChangeState.off})
        self.assertNotIn(Desire.laneChangeLeft, d.desires)

  def test_held_stalk_after_completion(self):
    d = self.drive(self.lane_need())
    cs = CarState(vEgo=8.)
    self.signal(d, cs, frames=20, lane_change_prob=0.5)
    self.assertEqual(d.dh.lane_change_state, LaneChangeState.laneChangeStarting)
    d.run(5, cs, lane_change_prob=0.01)  # the model finishes the change
    self.assertEqual(d.dh.lane_change_state, LaneChangeState.off)
    start = len(d.states)
    d.run(100, cs, lane_change_prob=0.5)  # stalk still held, request unchanged
    self.assertEqual(set(d.states[start:]), {LaneChangeState.off})
    self.assertEqual(set(d.desires[start:]), {Desire.none})

  def test_opposite_blinker_cancels(self):
    d = self.drive(self.lane_need())
    cs = CarState(vEgo=8.)
    self.signal(d, cs, frames=5, lane_change_prob=0.5)
    cs.leftBlinker, cs.rightBlinker = False, True
    d.step(cs, lane_change_prob=0.5)
    self.assertNotEqual(d.dh.lane_change_state, LaneChangeState.laneChangeStarting)
    self.assertNotEqual(d.dh.desire, Desire.laneChangeLeft)

  def test_alc_off_no_nav_lane_change_but_turns_pulse(self):
    d = self.drive(self.lane_need(), AutoLaneChangeTimer=-1)
    cs = CarState(vEgo=8.)
    self.signal(d, cs, frames=30, lane_change_prob=0.5)
    self.assertEqual(set(d.states), {LaneChangeState.off})

    d = self.drive(turn_left(), AutoLaneChangeTimer=-1)
    self.commit(d, CarState(vEgo=4.))
    self.assertEqual([e[1] for e in d.edges], [Desire.turnLeft])


class TestTurnZone(DesireTestCase):
  def test_prompted_blinker_never_changes_lane(self):
    # turn prompt at 75 m on a two-lane two-way road; the driver obeys at 70 m and 22 mph, with a nudge
    cs = CarState(vEgo=22 * MPH, steeringPressed=True, steeringTorque=1.)
    stock = DesireHelper()  # control: unmasked, stock DesireHelper does start a lane change here
    d = self.drive(turn_left(maneuverDistance=75., phase='prepare'))
    for i in range(30):
      cs.leftBlinker = i >= 3
      stock.update(cs, True, 1.)
      d.step(cs, lane_change_prob=1.)
    self.assertEqual(stock.lane_change_state, LaneChangeState.laneChangeStarting)
    self.assertEqual(set(d.states), {LaneChangeState.off})
    self.assertEqual(set(d.turns), {TurnDirection.none})
    self.assertEqual(set(d.desires), {Desire.none})

  def test_same_side_blinker_in_turn_zone(self):
    # below LaneTurnValue the stock helper would start a lane turn, above 20 mph with a nudge a lane change
    for v_ego, nudge, stock_effect in ((5., False, 'lane_turn_direction'), (13., True, 'lane_change_state')):
      with self.subTest(v_ego=v_ego):
        cs = CarState(vEgo=v_ego, steeringPressed=nudge, steeringTorque=float(nudge))
        d = self.drive(turn_left(phase='prepare'))
        stock = DesireHelper()
        for i in range(30):
          cs.leftBlinker = i >= 3
          stock.update(cs, True, 1.)
          d.step(cs, lane_change_prob=1.)
        self.assertNotEqual(getattr(stock, stock_effect), 0)  # control: unmasked, the stock helper acts
        self.assertEqual(set(d.turns), {TurnDirection.none})
        self.assertEqual(set(d.states), {LaneChangeState.off})
        self.assertEqual(set(d.desires), {Desire.none})

  def test_lane_turn_direction_none_while_nav_holds(self):
    d = self.drive(turn_left())
    cs = CarState(vEgo=4.)
    self.commit(d, cs)
    cs.rightBlinker = True  # opposite side: not masked, the stock lane turn would steer right
    d.run(10, cs)
    self.assertEqual(set(d.turns[-10:]), {TurnDirection.none})
    self.assertEqual(set(d.desires[-10:]), {Desire.turnLeft})

  def test_mask_holds_until_release(self):
    navd = turn_left(phase='prepare')
    d = self.drive(navd)
    cs = CarState(vEgo=5.)
    d.run(3, cs)
    cs.leftBlinker = True
    d.run(10, cs)
    navd.fields |= {'turnZone': False, 'phase': 'done'}
    d.run(10, cs)  # zone over, stalk still on: no lane-turn edge
    self.assertEqual(set(d.turns), {TurnDirection.none})
    cs.leftBlinker = False
    d.run(3, cs)
    cs.leftBlinker = True  # a new signal after release is the driver's own
    d.run(3, cs)
    self.assertEqual(d.dh.lane_turn_direction, TurnDirection.turnLeft)


class TestStockWhenIdle(DesireTestCase):
  def test_stale_intent_nothing_committed_is_stock(self):
    rng = np.random.default_rng(7)
    navd = turn_left(phase='prepare', laneNeed='right', laneNeedId=3, laneOk=True)
    d = self.drive(navd)
    stock = DesireHelper()
    d.run(5, CarState())
    navd.alive = False
    d.run(12, CarState())  # stale: nothing held, the turn-zone side released with its blinker off
    cs = CarState()
    for _ in range(600):
      if rng.random() < 0.05:
        cs.leftBlinker, cs.rightBlinker = bool(rng.random() < 0.5), bool(rng.random() < 0.3)
      cs.vEgo = float(np.clip(cs.vEgo + rng.normal(0, 0.5), 0, 30))
      cs.steeringPressed, cs.steeringTorque = bool(rng.random() < 0.3), float(rng.normal())
      prob = float(rng.random())
      stock.update(cs, True, prob)
      d.step(cs, lane_change_prob=prob)
      self.assertEqual((d.dh.desire, d.dh.lane_change_state, d.dh.lane_change_direction, d.dh.lane_turn_direction),
                       (stock.desire, stock.lane_change_state, stock.lane_change_direction, stock.lane_turn_direction))

  def test_no_profile_is_stock(self):
    """DRV-2: provisional.json is broken, so no turn timing profile loads at all. modeld's helper then never raises: it is
    the stock DesireHelper frame for frame and ignores intent, clears nothing and writes no status. navd and plannerd load
    the same file and report it."""
    bad = mock.Mock(side_effect=tuning.ProfileError('provisional.json: schema must be 1, got 2'))
    runner = stock_runner()
    queue = turn_memory(runner)[1][0]
    fill(queue)
    navd = turn_left(laneNeed='right', laneNeedId=1, laneOk=True)
    with mock.patch.object(desire_module.tuning, 'load', bad), mock.patch.object(desire_module, 'cloudlog') as log:
      d = self.drive(navd, runner=runner)
      self.assertIsNone(d.dh.profile)
      self.assertEqual(log.exception.call_count, 2)  # the running model's profile, then the provisional one
      stock = DesireHelper()
      rng = np.random.default_rng(5)
      cs = CarState(vEgo=12.)
      with mock.patch.object(d.dh, '_write_status') as write:
        for frame in range(600):
          if frame % 50 == 0:  # navd pulses and clears a committed turn, and asks for a lane change on the right
            if frame % 100:
              navd.clear()
            else:
              navd.pulse(phase='committed')
          if rng.random() < 0.05:
            cs.leftBlinker, cs.rightBlinker = [(False, False), (True, False), (False, True)][rng.integers(3)]
          prob = float(rng.random())
          stock.update(cs, True, prob)
          d.step(cs, lane_change_prob=prob, curvature=0.05)
          self.assertEqual((d.dh.desire, d.dh.lane_change_state, d.dh.lane_change_direction, d.dh.lane_turn_direction),
                           (stock.desire, stock.lane_change_state, stock.lane_change_direction, stock.lane_turn_direction))
        write.assert_not_called()
    self.assertEqual(bad.call_count, 2)  # loaded once at start, never retried per frame
    np.testing.assert_array_equal(queue.numpy(), 1)  # no clear


class TestUnknownEnumRaws(DesireTestCase):
  """DRV-3: an intent whose enum raws fall outside this build's schema (another publisher on the service, or schema skew
  between the writer and modeld) is no intent. modeld never raises on it: the helper acts as when navd stops, logs one
  cloudlog error per LOG_EVERY_S, and with nothing held is the stock DesireHelper."""

  def setUp(self):
    super().setUp()
    self.log = self.enterContext(mock.patch.object(desire_module, 'cloudlog'))

  def test_unknown_raws_are_stock(self):
    cases = {**{f'desire {raw}': {'desire': raw} for raw in range(5, 9)},
             'laneNeed 3': {'laneNeed': 3, 'laneNeedId': 1, 'laneOk': True},
             'laneNeed 4': {'laneNeed': 4, 'laneNeedId': 1, 'laneOk': True},
             'maneuverSide 3': {'maneuverSide': 3},
             'phase 9': {'phase': 9}}
    for name, fields in cases.items():
      with self.subTest(name):
        self.log.reset_mock()
        rng = np.random.default_rng(3)
        navd = turn_left(**fields)  # a turn zone on the left: a valid message would hide the left blinker
        d = self.drive(navd)
        stock = DesireHelper()
        cs = CarState(vEgo=12.)
        for frame in range(400):
          if frame % 60 == 0:
            navd.pulse(**fields)
          if rng.random() < 0.05:  # the stalk cycles on both sides
            cs.leftBlinker, cs.rightBlinker = [(False, False), (True, False), (False, True)][rng.integers(3)]
          prob = float(rng.random())
          stock.update(cs, True, prob)
          d.step(cs, lane_change_prob=prob)
          self.assertEqual((d.dh.desire, d.dh.lane_change_state, d.dh.lane_change_direction, d.dh.lane_turn_direction),
                           (stock.desire, stock.lane_change_state, stock.lane_change_direction, stock.lane_turn_direction),
                           f'frame {frame}')
        self.assertEqual(self.log.error.call_count, 1)  # 400 frames is 20 s, inside LOG_EVERY_S

  def test_log_is_rate_limited(self):
    clock = [100.]
    self.enterContext(mock.patch.object(desire_module, 'time', SimpleNamespace(monotonic=lambda: clock[0]), create=True))
    d = self.drive(turn_left(desire=6))
    d.run(20, CarState())
    self.assertEqual(self.log.error.call_count, 1)
    self.assertIn("'desire': 6", self.log.error.call_args.args[0])
    clock[0] += 60.
    d.run(20, CarState())
    self.assertEqual(self.log.error.call_count, 2)

  def test_bad_message_mid_turn_is_navd_stopped(self):
    d = self.drive(turn_left())
    cs = CarState(vEgo=3.)
    self.commit(d, cs)
    d.navd.fields['desire'] = 6
    d.run(2, cs)
    self.assertEqual(d.dh.desire, Desire.none)
    self.assertTrue(d.dh.finishing)  # the committed turn finishes on the helper's own turned angle, as when navd stops
    d.navd.fields['desire'] = 'turnLeft'
    d.run(10, cs)
    self.assertEqual(len(d.edges), 1)  # good intent again with the same pulseSeq: no edge navd did not plan
    d.navd.pulse(phase='executing')
    d.run(5, cs)
    self.assertEqual(len(d.edges), 2)


class TestRunnerSwap(DesireTestCase):
  def test_fallback_runner_gets_no_implicit_edge(self):
    big, small = stock_runner(chestnut=True), stock_runner()
    d = self.drive(turn_left(), runner=big)
    cs = CarState(vEgo=3.)
    self.commit(d, cs)
    big.prev_desire[:] = 0
    big.prev_desire[Desire.turnLeft] = 1  # what big's last run saw
    d.runner = small
    d.step(cs)
    np.testing.assert_array_equal(small.prev_desire, big.prev_desire)

  def test_no_priming_without_nav_desire(self):
    big, small = stock_runner(chestnut=True), stock_runner()
    d = self.drive(turn_left(), runner=big)
    d.run(3, CarState())
    big.prev_desire[Desire.laneChangeLeft] = 1
    d.runner = small
    d.step(CarState())
    np.testing.assert_array_equal(small.prev_desire, 0)


class TestRealIntent(OpenpilotTestCase):
  def test_edge_from_published_intent(self):
    set_params(AutoLaneChangeTimer=0)
    pm = messaging.PubMaster([TP_INTENT])  # before the reader: a new publisher resets msgq's readers
    dh = TurnPilotDesireHelper()
    self.addCleanup(DesireTestCase.flush_status, dh)
    navd = turn_left()
    cs = CarState(vEgo=4.)
    desires = []
    for frame in range(40):
      if frame == 10:
        navd.pulse(phase='committed')
      msg = messaging.new_message(TP_INTENT)
      msg.customReserved19 = navd.message()
      pm.send(TP_INTENT, msg)
      time.sleep(0.002)
      dh.update(cs, True, 0.)
      desires.append(dh.desire)
    self.assertEqual(desires[:10], [Desire.none] * 10)
    self.assertIn(Desire.turnLeft, desires)
    first = desires.index(Desire.turnLeft)
    self.assertEqual(set(desires[first:]), {Desire.turnLeft})
