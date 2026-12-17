"""clear_turn_memory on CPU builds of the real runner classes (plan 5.6, WP9 "Memory clear")."""
import codecs
import pickle
import statistics
import time
from types import SimpleNamespace
from unittest import mock

import numpy as np
from tinygrad.tensor import Tensor

import openpilot.selfdrive.modeld.modeld as stock_modeld
import openpilot.sunnypilot.modeld_v2.modeld as v2_modeld
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.modeld_v2.model_adapters import LegacyModelAdapter, NativeTinygradAdapter
from openpilot.sunnypilot.modeld_v2.tests.helpers import ARCHETYPES, CAM_H, CAM_W, make_pkl_data
from openpilot.turnpilot import modeld_hooks
from openpilot.turnpilot.desire import MODEL_STATUS, TurnPilotDesireHelper
from openpilot.turnpilot.modeld_hooks import NATIVE, STOCK, STOCKDEP, UNKNOWN, clear_turn_memory, distinct, queue_frames, runners_layout, turn_memory

# the stock models' inputs (driving_tinygrad.pkl input_specs; research), with the small model's feature width
STOCK_SHAPES = {
  'new_img': ((2, 6, 128, 256), 'uint8'),
  'desire': ((8,), 'float32'),
  'traffic_convention': ((1, 2), 'float32'),
  'action_t': ((1, 2), 'float32'),
  'state_img_q': ((2, 5, 6, 128, 256), 'uint8'),
  'state_desire_q': ((132, 1, 8), 'float32'),
  'state_feat_q': ((128, 1, 512), 'float32'),
}
STATES = {name: f'next_{name}' for name in STOCK_SHAPES if name.startswith('state_')}


def stock_runner(chestnut: bool = False) -> stock_modeld.ModelState:
  """openpilot.selfdrive.modeld ModelState with its real input packing on CPU (no model file)."""
  runner = stock_modeld.ModelState.__new__(stock_modeld.ModelState)
  runner.input_shapes = {name: (shape, np.dtype(dtype)) for name, (shape, dtype) in STOCK_SHAPES.items()}
  runner.state_pairs = dict(STATES)
  runner.model_device = 'CPU'
  runner.frame_copy_size = 64
  runner.prev_desire = np.zeros(8, dtype=np.float32)
  runner.chestnut = chestnut
  runner.pack_inputs()
  return runner


def native_runner(chestnut: bool = False) -> v2_modeld.ModelState:
  """modeld_v2 ModelState around a real NativeTinygradAdapter built from a stand-in for the compiled model's header."""
  jits = {
    'input_specs': {name: (shape, dtype, 'CPU') for name, (shape, dtype) in STOCK_SHAPES.items()},
    'metadata': {'output_shapes': {nxt: STOCK_SHAPES[name][0] for name, nxt in STATES.items()},
                 'metadata': {'output_slices': codecs.encode(pickle.dumps({}), 'base64').decode()}},
    'run': SimpleNamespace(input_names=[]),
    'output_specs': {},
  }
  runner = v2_modeld.ModelState.__new__(v2_modeld.ModelState)
  runner.adapter = NativeTinygradAdapter(jits, CAM_W, CAM_H, 'CPU', 'CPU', 'CPU', chestnut=chestnut)
  runner.prev_desire = np.zeros(8, dtype=np.float32)
  runner.chestnut = chestnut
  return runner


def stockdep_runner(archetype: str = 'supercombo_non20hz', chestnut: bool = False) -> v2_modeld.ModelState:
  """modeld_v2 ModelState around a real LegacyModelAdapter (the modeld_v2 test archetypes)."""
  runner = v2_modeld.ModelState.__new__(v2_modeld.ModelState)
  runner.adapter = LegacyModelAdapter(make_pkl_data(ARCHETYPES[archetype]), CAM_W, CAM_H, 'CPU', 'CPU', 'CPU', chestnut=chestnut)
  runner.prev_desire = np.zeros(8, dtype=np.float32)
  runner.chestnut = chestnut
  return runner


def fill(tensor: Tensor, value: float = 1.) -> None:
  tensor.assign(Tensor(np.full(tensor.shape, value, dtype=tensor.numpy().dtype), device=tensor.device)).realize()


def desire_queue(runner) -> Tensor:
  return turn_memory(runner)[1][0]


def wait_status(expected: dict) -> dict:
  """TurnPilotModelStatus is written non-blocking (plan 2.3); wait for the write to land."""
  params, deadline = Params(), time.monotonic() + 2.
  while (status := params.get(MODEL_STATUS)) != expected and time.monotonic() < deadline:
    time.sleep(0.005)
  return status


class TestLayouts(OpenpilotTestCase):
  def test_layouts_and_queue_lengths(self):
    self.assertEqual(turn_memory(stock_runner())[0], STOCK)
    self.assertEqual(turn_memory(native_runner())[0], NATIVE)
    for archetype in ('supercombo_non20hz', 'vision_policy_split'):
      for chestnut in (False, True):
        with self.subTest(archetype=archetype, chestnut=chestnut):
          runner = stockdep_runner(archetype, chestnut)
          self.assertEqual(turn_memory(runner)[0], STOCKDEP)
          self.assertEqual(queue_frames((runner,)), 100)
    self.assertEqual(queue_frames((stock_runner(),)), 132)
    self.assertEqual(queue_frames((native_runner(),)), 132)

  def test_stock_target_is_the_state_queue_not_the_pulse_view(self):
    runner = stock_runner()
    self.assertIn('desire', runner.input_queues)  # the pulse view pack_inputs adds (modeld.py:196-198)
    self.assertIs(desire_queue(runner), runner.input_queues['state_desire_q'])
    self.assertEqual(desire_queue(runner).shape, (132, 1, 8))

  def test_unknown_layouts(self):
    shapes_8 = Tensor(np.zeros((10, 1, 8), dtype=np.float32), device='CPU')
    for runner in (object(), SimpleNamespace(adapter=SimpleNamespace(input_queues={})),
                   SimpleNamespace(state_pairs={'state_feat_q': 'next_state_feat_q'}, input_queues={'state_feat_q': shapes_8}),
                   SimpleNamespace(state_pairs={'state_desire_q': 'x'}, input_queues={'state_desire_q': Tensor.zeros(10, 1, 6)})):
      self.assertEqual(turn_memory(runner), (UNKNOWN, []))
    self.assertEqual(runners_layout((native_runner(), object())), UNKNOWN)
    self.assertEqual(runners_layout(()), UNKNOWN)
    self.assertEqual(runners_layout((native_runner(), stockdep_runner())), NATIVE)


class TestClearTurnMemory(OpenpilotTestCase):
  def assert_cleared(self, queue: Tensor) -> None:
    host = queue.numpy()
    np.testing.assert_array_equal(host[..., 1:3], 0)
    np.testing.assert_array_equal(host[..., [0, 3, 4, 5, 6, 7]], 1)

  def test_stock_clear_leaves_pulse_view_and_other_states(self):
    runner = stock_runner()
    for name in STATES:
      fill(runner.input_queues[name])
    runner.npy['desire'][:] = 1  # the pulse view lives in the packed upload
    runner.copy_inputs()
    buffer = desire_queue(runner)._buffer()

    self.assertTrue(clear_turn_memory((runner,)))
    self.assert_cleared(runner.input_queues['state_desire_q'])
    self.assertIs(runner.input_queues['state_desire_q']._buffer(), buffer)  # the same buffer the next run reads
    np.testing.assert_array_equal(runner.input_queues['desire'].numpy(), 1)
    np.testing.assert_array_equal(runner.input_queues['state_feat_q'].numpy(), 1)

  def test_native_clear(self):
    runner = native_runner()
    for name in STATES:
      fill(runner.adapter.input_queues[name])
    runner.adapter.numpy_inputs['desire'][:] = 1
    self.assertTrue(clear_turn_memory((runner,)))
    self.assert_cleared(runner.adapter.input_queues['state_desire_q'])
    np.testing.assert_array_equal(runner.adapter.numpy_inputs['desire'], 1)
    np.testing.assert_array_equal(runner.adapter.input_queues['state_feat_q'].numpy(), 1)

  def test_stockdep_clear(self):
    for archetype in ('supercombo_non20hz', 'vision_policy_split'):
      for chestnut in (False, True):
        with self.subTest(archetype=archetype, chestnut=chestnut):
          runner = stockdep_runner(archetype, chestnut)
          fill(runner.adapter.input_queues['desire_q'])
          fill(runner.adapter.input_queues['feat_q'])
          self.assertTrue(clear_turn_memory((runner,)))
          self.assert_cleared(runner.adapter.input_queues['desire_q'])
          np.testing.assert_array_equal(runner.adapter.input_queues['feat_q'].numpy(), 1)

  def test_clear_takes_2ms_or_less(self):
    for runner in (stock_runner(), native_runner(), stockdep_runner()):
      clear_turn_memory((runner,))  # first call builds the copy path
      times = []
      for _ in range(21):
        fill(desire_queue(runner))
        start = time.perf_counter()
        clear_turn_memory((runner,))
        times.append(time.perf_counter() - start)
      self.assertLessEqual(statistics.median(times), 0.002, turn_memory(runner)[0])

  def test_duplicates_and_none_clear_each_runner_once(self):
    big, small = native_runner(chestnut=True), stockdep_runner()
    self.assertEqual(distinct((big, None, small, big, small)), (big, small))
    with mock.patch.object(modeld_hooks, '_zero_turns', wraps=modeld_hooks._zero_turns) as zero:
      self.assertTrue(clear_turn_memory((big, None, big)))
      self.assertEqual(zero.call_count, 1)
      zero.reset_mock()
      self.assertTrue(clear_turn_memory((small, small)))  # after a modeld_v2 fallback model is small_model
      self.assertEqual(zero.call_count, 1)

  def test_unknown_or_failed_clear_reports_false(self):
    runner = stock_runner()
    fill(desire_queue(runner))
    self.assertFalse(clear_turn_memory((runner, object())))
    self.assert_cleared(desire_queue(runner))  # the known runner is still cleared
    with mock.patch.object(modeld_hooks, '_zero_turns', side_effect=RuntimeError("device lost")):
      self.assertFalse(clear_turn_memory((runner,)))


class TestModelStatus(OpenpilotTestCase):
  def sm(self) -> dict:
    return {'carState': SimpleNamespace(vEgo=0., standstill=False), 'controlsState': SimpleNamespace(curvature=0.)}

  def test_status_records_layout_q_and_runner_changes(self):
    dh = TurnPilotDesireHelper()
    big, small = native_runner(chestnut=True), stockdep_runner()
    dh.before_run(self.sm(), (big, small))
    expected = {'layout': NATIVE, 'q': 100, 'big': True, 'clear_seq_applied': None, 'clear_ok': None, 'local_finish': False,
                'clear_seq_baseline': None}
    self.assertEqual(wait_status(expected), expected)

    with mock.patch.object(dh, '_write_status', wraps=dh._write_status) as write:
      dh.before_run(self.sm(), (big, small))  # same runners: no rewrite
      write.assert_not_called()
      dh.before_run(self.sm(), (small, small))  # fallback: model is small_model
      write.assert_called_once()
    expected |= {'layout': STOCKDEP, 'big': False}
    self.assertEqual(wait_status(expected), expected)

  def test_status_unknown_layout(self):
    dh = TurnPilotDesireHelper()
    dh.before_run(self.sm(), (object(),))
    expected = {'layout': UNKNOWN, 'q': 132, 'big': False, 'clear_seq_applied': None, 'clear_ok': None, 'local_finish': False,
                'clear_seq_baseline': None}
    self.assertEqual(wait_status(expected), expected)

  def test_status_records_each_clear(self):
    dh = TurnPilotDesireHelper()
    runner = stock_runner()
    dh.before_run(self.sm(), (runner,))
    dh.clear_pending, dh.clear_seq = True, 4
    dh.before_run(self.sm(), (runner,))
    expected = {'layout': STOCK, 'q': 132, 'big': False, 'clear_seq_applied': 4, 'clear_ok': True, 'local_finish': False,
                'clear_seq_baseline': None}
    self.assertEqual(wait_status(expected), expected)

    dh.clear_pending, dh.clear_seq = True, 5
    with mock.patch.object(modeld_hooks, '_zero_turns', side_effect=RuntimeError("device lost")):
      dh.before_run(self.sm(), (runner,))
    expected |= {'clear_seq_applied': 5, 'clear_ok': False}
    self.assertEqual(wait_status(expected), expected)
