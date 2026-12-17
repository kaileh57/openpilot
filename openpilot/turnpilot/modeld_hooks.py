"""Turn-memory clear for the driving model runners (plan 5.6).

modeld feeds the model only rising edges of the desire, and the model keeps each edge in a recurrent desire queue for Q
frames (6.6 s at Q = 132). After a turn is done, a pulse left in that queue can keep the car turning (v1 measured
122-126 deg into a curb), so TurnPilot zeroes the turn channels of the queue before the next run. Three runner layouts
hold the queue:

- stock: openpilot.selfdrive.modeld ModelState. `state_pairs` keys containing "desire" (state_desire_q, (132, 1, 8)),
  read from `input_queues`. `input_queues['desire']` is the pulse view into the packed upload and is never touched.
- native: modeld_v2 NativeTinygradAdapter, the same rule on `runner.adapter`.
- stockdep: modeld_v2 LegacyModelAdapter (stock_dependencies.py and compile_modeld.py queues), which has no
  `state_pairs`: `adapter.input_queues['desire_q']`, (frame_skip * N, 1, 8), shifted inside the jitted graph.

Anything else is `unknown`, and its clear reports failure.
"""
from tinygrad.tensor import Tensor

from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.constants import ModelConstants

STOCK = 'stock'
NATIVE = 'native'
STOCKDEP = 'stockdep'
UNKNOWN = 'unknown'

TURN_CHANNELS = slice(log.Desire.turnLeft, log.Desire.turnRight + 1)


def distinct(runners) -> tuple:
  """The runners in order, each once (by identity), without None: modeld_v2 passes (model, small_model)."""
  out: list = []
  for runner in runners:
    if runner is not None and not any(runner is seen for seen in out):
      out.append(runner)
  return tuple(out)


def _is_queue(tensor) -> bool:
  return isinstance(tensor, Tensor) and len(tensor.shape) >= 2 and tensor.shape[-1] == ModelConstants.DESIRE_LEN


def _state_queues(owner) -> list[Tensor]:
  pairs, queues = getattr(owner, 'state_pairs', None), getattr(owner, 'input_queues', None)
  if not isinstance(pairs, dict) or not isinstance(queues, dict):
    return []
  return [queues[name] for name in pairs if 'desire' in name and name in queues]


def turn_memory(runner) -> tuple[str, list[Tensor]]:
  """(layout, the desire-history tensors to clear); unknown layouts have none."""
  adapter = getattr(runner, 'adapter', None)
  if adapter is None:
    layout, queues = STOCK, _state_queues(runner)
  elif hasattr(adapter, 'state_pairs'):
    layout, queues = NATIVE, _state_queues(adapter)
  else:
    layout, queues = STOCKDEP, [q for name, q in getattr(adapter, 'input_queues', {}).items() if name == 'desire_q']
  if not queues or not all(_is_queue(q) for q in queues):
    return UNKNOWN, []
  return layout, queues


def runners_layout(runners) -> str:
  """The active (first) runner's layout, or unknown if any runner's queue is not recognised."""
  layouts = [turn_memory(runner)[0] for runner in distinct(runners)]
  return UNKNOWN if not layouts or UNKNOWN in layouts else layouts[0]


def queue_frames(runners) -> int | None:
  """Q: frames a desire edge stays in memory, the shortest desire queue among the runners (as modeld_v2.py:378)."""
  lengths = [q.shape[0] for runner in distinct(runners) for q in turn_memory(runner)[1]]
  return min(lengths) if lengths else None


def _zero_turns(queue: Tensor) -> None:
  # warmup's pattern (modeld.py:245): about 4 KB read to host, zeroed, written back into the same buffer
  host = queue.numpy()
  host[..., TURN_CHANNELS] = 0
  queue.assign(Tensor(host, device=queue.device, dtype=queue.dtype)).realize()


def clear_turn_memory(runners) -> bool:
  """Zero turnLeft and turnRight in every runner's desire history. True when every runner was recognised and cleared."""
  ok = True
  for runner in distinct(runners):
    layout, queues = turn_memory(runner)
    if layout == UNKNOWN:
      ok = False
      continue
    try:
      for queue in queues:
        _zero_turns(queue)
    except Exception:
      cloudlog.exception(f"turnpilot: turn memory clear failed on the {layout} layout")
      ok = False
  return ok
