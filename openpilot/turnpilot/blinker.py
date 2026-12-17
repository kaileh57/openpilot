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
"""
from openpilot.turnpilot.intent import IntentReader, Side
from openpilot.turnpilot.nav import tuning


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
    self.reader.update()
    own = (False, False) if self.reader.stopped(self.stale_s) else owned_sides(self.reader.last)
    self.mask.update(car_state, *own)
    return self.mask.view(car_state)


_intent_blinker: IntentBlinker | None = None  # created on first use, inside the caller's process


def blinker_view(car_state):
  """carState with the blinker on the side TurnPilot owns hidden (U18: BlinkerPauseLateral in controlsd)."""
  global _intent_blinker
  if _intent_blinker is None:
    _intent_blinker = IntentBlinker()
  return _intent_blinker.view(car_state)
