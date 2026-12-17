"""The driver's blinker as stock code sees it while TurnPilot owns a side (plan 5.3, D14).

From the turn prompt on, a blinker on the turn side is a turn signal, and while navd requests a lane change the stalk on
that side is TurnPilot's start signal. Stock code must read neither as a lane-change request (DesireHelper), a lane-turn
request (LaneTurnController) or a reason to pause steering (BlinkerPauseLateral), so it gets a view of carState in which
the blinker on the owned side is off.

- An owned side stays owned until its blinker turns off, whatever intent says later (zone ended, laneNeed cleared, intent
  stale), so stock code never sees a rising edge the driver did not make.
- Hazards (both blinkers on) are never masked: hiding one side would invent a lone blinker on the other.
- With nothing to hide, the view is the raw carState object itself.

DesireHelper's subclass keeps its own BlinkerMask (it also owns the side of a nav lane change under way and of a local
finish). Processes that only read intent, such as controlsd for U18, call blinker_view().

blinker_view() never raises, because an exception would crash controlsd (DRV-2). A blinker that fails to build (a broken
turn timing profile, which navd and plannerd also load and report) gives stock's view, the raw carState, and is not
rebuilt every frame. An intent read that fails is no intent for that frame, as a stale one is, and so is an intent with an
enum raw outside the schema (intent.unknown_raws, as in modeld, plannerd and selfdrived). Each failure is logged at most
once per LOG_EVERY_S.
"""
import math
import time

from openpilot.common.swaglog import cloudlog
from openpilot.turnpilot.intent import IntentReader, Side, unknown_raws
from openpilot.turnpilot.nav import tuning

LOG_EVERY_S = 60.  # s: a failing step is logged at most this often (controlsd runs at 100 Hz)


class BlinkerView:
  """carState with both blinkers reading off; every other field reads through to the real message."""
  leftBlinker = False
  rightBlinker = False

  def __init__(self, car_state) -> None:
    self._car_state = car_state

  def __getattr__(self, name: str):
    return getattr(self._car_state, name)


class BlinkerMask:
  def __init__(self) -> None:
    self.left = False
    self.right = False

  @property
  def active(self) -> bool:
    return self.left or self.right

  def update(self, car_state, own_left: bool, own_right: bool) -> None:
    """Take the sides TurnPilot owns this frame; a side owned earlier stays owned while its blinker is on."""
    self.left = own_left or (self.left and bool(car_state.leftBlinker))
    self.right = own_right or (self.right and bool(car_state.rightBlinker))

  def view(self, car_state):
    left, right = bool(car_state.leftBlinker), bool(car_state.rightBlinker)
    if (left and not right and self.left) or (right and not left and self.right):
      return BlinkerView(car_state)
    return car_state


def owned_sides(intent) -> tuple[bool, bool]:
  """(left, right): the side of a turn or keep in turnZone, and the side of a requested nav lane change."""
  sides = {intent.laneNeed.raw}
  if intent.turnZone:
    sides.add(intent.maneuverSide.raw)
  return Side.left in sides, Side.right in sides


class IntentBlinker:
  """The mask for a process that reads intent itself; never blocks its host loop (IntentReader.update)."""
  def __init__(self, reader: IntentReader | None = None, stale_s: float | None = None) -> None:
    self.reader = IntentReader() if reader is None else reader
    self.stale_s = tuning.load(tuning.PROVISIONAL).intent.stale_s if stale_s is None else stale_s
    self.mask = BlinkerMask()

  def view(self, car_state):
    own = (False, False)
    try:
      self.reader.update()
      if not self.reader.stopped(self.stale_s) and not unknown_raws(self.reader.last):  # unreadable: navd stopped (DRV-3)
        own = owned_sides(self.reader.last)
    except Exception:  # no intent this frame: a side owned earlier stays hidden only while its blinker is on
      _failed('read')
    self.mask.update(car_state, *own)
    return self.mask.view(car_state)


_intent_blinker: IntentBlinker | None = None  # created on first use, inside the caller's process
_build_failed = False  # building it raised once: it is not rebuilt every frame
_logged: dict[str, float] = {}  # failing step -> time of its last log


def _failed(where: str) -> None:
  """Called from an except block: log the exception, at most once per LOG_EVERY_S for each step."""
  try:
    now = time.monotonic()
    if now - _logged.get(where, -math.inf) >= LOG_EVERY_S:
      _logged[where] = now
      cloudlog.exception(f"turnpilot.blinker: {where} failed, stock blinker view")
  except Exception:
    pass


def blinker_view(car_state):
  """carState with the blinker on the side TurnPilot owns hidden (U18: BlinkerPauseLateral in controlsd). Never raises."""
  global _intent_blinker, _build_failed
  try:
    if _intent_blinker is None:
      if _build_failed:
        _failed('build')
        return car_state
      try:
        _intent_blinker = IntentBlinker()
      except Exception:
        _build_failed = True
        raise
    return _intent_blinker.view(car_state)
  except Exception:
    _failed('build' if _intent_blinker is None else 'view')
    return car_state
