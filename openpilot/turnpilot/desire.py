"""TurnPilot's desire seam: DesireHelper for both modeld runners (plan 5.3, 5.5, 5.6, 5.9; U9-U12).

Intent from navd reaches the driving model only as the 8-wide desire pulse. modeld feeds the model rising edges only
(modeld.py:213-216, modeld_v2/modeld.py:169-173), so every nav edge is one `none` frame and then the desire, made only
when navd's `pulseSeq` changes (or for a Q - 6 refresh while `repulseOk`), and held unchanged between edges, through
latActive gaps and through intent gaps shorter than the stale threshold. After any `none` frame a desire is never
re-emitted until `pulseSeq` changes, so an intent gap cannot make an edge navd did not plan.

With nothing held, owned, requested or finishing, update() is exactly the stock DesireHelper.update() on the raw carState
(test_desire_parity.py). Otherwise it:
  1. may start a stalk-confirmed nav lane change (lane_change_state = laneChangeStarting before super(), so the stock
     rising-edge branch at desire_helper.py:61 and its 20 mph floor, nudge and brake latches never run for it);
  2. calls super().update() with the blinker on the side TurnPilot owns masked (blinker.py);
  3. writes the nav desire after super() returns and keeps lane_turn_direction at none while it holds one.

before_run() runs once per frame just ahead of model.run (U10, U12): it watches the runners, integrates the turned angle
from carState.vEgo and controlsState.curvature, and clears the model's turn memory on a new clearSeq or when the local
finish reaches its clear point. When navd stops (stale or faulted intent) during a committed maneuver, the helper drops
the desire and finishes locally: clear at max(25 deg, angle - 10 deg) turned, or at once at standstill under 5 deg.

modeld must not crash on TurnPilot input. An intent with an enum raw outside this build's schema (intent.unknown_raws:
another publisher on the service, or schema skew between the writer and modeld) is no intent, as if navd had stopped, and is
logged at most once per LOG_EVERY_S (DRV-3); plannerd's NavSpeed hands back on the same message. With no turn timing profile
at all (provisional.json broken), the helper is the stock DesireHelper and reads no intent (DRV-2); plannerd loads the same
file and hands back, and selfdrived shows the cause.
"""
import math
import time

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeDirection, LaneChangeState, TurnDirection
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.turnpilot.blinker import BlinkerMask, owned_sides
from openpilot.turnpilot.intent import Intent, IntentReader, Phase, Side, unknown_raws
from openpilot.turnpilot.modeld_hooks import clear_turn_memory, distinct, queue_frames, runners_layout
from openpilot.turnpilot.nav import tuning

MODEL_STATUS = 'TurnPilotModelStatus'
STOCK_Q = 132  # state_desire_q length in the stock model header (plan 5.5); modeld_v2 reports its own via turn_repulse

# by name: Intent.keepLeft is 3 in the intent schema but log.Desire.keepLeft is 5 (3 is laneChangeLeft)
INTENT_DESIRES = {raw: log.Desire.schema.enumerants[name] for name, raw in Intent.schema.enumerants.items()}
COMMITTED = (Phase.committed, Phase.executing)
LANE_CHANGE_DIRECTIONS = {Side.left: LaneChangeDirection.left, Side.right: LaneChangeDirection.right}
NONE = log.Desire.none
LOG_EVERY_S = 60.  # s: an intent with unknown enum raws is logged at most this often (modeld runs at 20 Hz)


def _load_profiles(params: Params) -> tuple[tuning.ProfileTracker | None, tuning.Profile | None]:
  # a bad profile must not take modeld down; navd loads the same file and reports the error
  try:
    tracker = tuning.ProfileTracker(params)
    return tracker, tracker.profile
  except tuning.ProfileError:
    cloudlog.exception("turnpilot: model profile failed to load, the desire helper runs on the provisional profile")
  try:
    return None, tuning.load(tuning.PROVISIONAL)
  except tuning.ProfileError:
    cloudlog.exception("turnpilot: provisional profile failed to load, the desire helper runs as stock DesireHelper")
    return None, None


class TurnPilotDesireHelper(DesireHelper):
  def __init__(self, reader: IntentReader | None = None) -> None:
    super().__init__()
    self.q = STOCK_Q
    self.params = Params()
    self.reader = IntentReader() if reader is None else reader
    self.tracker, self.profile = _load_profiles(self.params)
    self.mask = BlinkerMask()

    # nav desire: held between edges; an edge is one none frame, then edge_desire on the next frame
    self.nav_desire = NONE
    self.edge_desire = NONE
    self.edge_age = 0             # update() calls since the last edge's desire frame
    self.pulse_seq: int | None = None
    self.clear_seq: int | None = None
    self.clear_pending = False

    # the maneuver as of the last fresh intent, for the local finish
    self.side = Side.none
    self.angle = 0.
    self.committed = False
    self.finishing = False
    self.yaw = 0.                 # deg turned since the maneuver's first edge, left positive (-vEgo * curvature)

    # stalk-confirmed nav lane change
    self.lc_request: tuple[int, int] | None = None
    self.lc_used: int | None = None   # laneNeedId already executed
    self.lc_armed = False
    self.lc_side = Side.none
    self.prev_left = False
    self.prev_right = False

    self.unknown_logged = -math.inf  # time.monotonic() of the last log of an intent with unknown enum raws

    self.runners: tuple = ()
    # clear_seq_baseline: the clearSeq of the first intent this helper followed. navd bumped it before this modeld could
    # hold any pulse of navd's, so it is not a clear to apply, and navd reads it as taken, not as not applied (K10)
    self.status: dict = {'layout': None, 'q': self.q, 'big': None, 'clear_seq_applied': None, 'clear_ok': None,
                         'local_finish': False, 'clear_seq_baseline': None}

  @property
  def turn_repulse(self) -> int:
    return self._turn_repulse

  @turn_repulse.setter
  def turn_repulse(self, value: int) -> None:
    # modeld_v2 sets the stock re-pulse period to its shortest desire queue - 2 (modeld_v2/modeld.py:378-380);
    # __init__ resets q after DesireHelper.__init__'s own assignment
    self._turn_repulse = value
    self.q = value + 2

  # --- frame update (after model.run) ---

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False):
    if self.profile is None:  # no turn timing profile at all: stock, and no intent is read
      super().update(carstate, lateral_active, lane_change_prob, left_edge_detected, right_edge_detected)
      return
    self.reader.update()
    intent = None if self.reader.stopped(self.profile.intent.stale_s) else self.reader.last
    if intent is not None and not self._known(intent):
      intent = None
    fresh = intent is not None and self.reader.fresh(self.profile.intent.fresh_s)

    if self.edge_desire != NONE:  # the edge's none frame went out last frame
      self.nav_desire, self.edge_desire, self.edge_age = self.edge_desire, NONE, 0
    if intent is None:
      self._stopped()
    elif fresh:
      self._follow(intent, lateral_active)
    if self.finishing and self.edge_age >= self.q:  # the pulse has left the model's memory: nothing left to clear
      self.finishing = False

    self._lane_change(carstate, intent, fresh, lateral_active, left_edge_detected, right_edge_detected)
    own_left, own_right = owned_sides(intent) if intent is not None else (False, False)
    owned = {self.lc_side, self.side if self.finishing else Side.none}
    self.mask.update(carstate, own_left or Side.left in owned, own_right or Side.right in owned)

    super().update(self.mask.view(carstate), lateral_active, lane_change_prob, left_edge_detected, right_edge_detected)

    if self.lc_side != Side.none and self.lane_change_state != LaneChangeState.laneChangeStarting:
      self.lc_side = Side.none
    if self.nav_desire != NONE or self.edge_desire != NONE:
      self.desire = self.nav_desire
      self.lane_turn_direction = TurnDirection.none
    self.edge_age += 1
    self.prev_left, self.prev_right = bool(carstate.leftBlinker), bool(carstate.rightBlinker)

  def _known(self, intent) -> bool:
    """False, logged at most once per LOG_EVERY_S, when an enum field of the intent holds a raw outside the schema."""
    unknown = unknown_raws(intent)
    if unknown:
      now = time.monotonic()
      if now - self.unknown_logged >= LOG_EVERY_S:
        self.unknown_logged = now
        cloudlog.error(f"turnpilot: intent with enum raws outside the schema {unknown}, treated as no intent")
    return not unknown

  def _drop(self) -> None:
    self.nav_desire = self.edge_desire = NONE

  def _stopped(self) -> None:
    """navd stopped (plan 5.9): drop the desire; a committed maneuver finishes on the helper's own turned angle."""
    if self.nav_desire != NONE or self.edge_desire != NONE:
      self.finishing = self.committed
      self._drop()

  def _follow(self, intent, lateral_active: bool) -> None:
    self.side = intent.maneuverSide.raw
    self.angle = abs(intent.maneuverAngle)
    self.committed = intent.phase.raw in COMMITTED

    if self.clear_seq is None:  # the first intent followed: its clearSeq is the baseline, reported so navd can tell (K10)
      self.status['clear_seq_baseline'] = intent.clearSeq
      self._write_status()
    elif intent.clearSeq != self.clear_seq:
      self.clear_pending = True
      self._drop()
    self.clear_seq = intent.clearSeq

    desire = INTENT_DESIRES[intent.desire.raw]
    if self.nav_desire != NONE and desire != self.nav_desire:  # navd released or changed it
      self._drop()

    if self.pulse_seq is not None and intent.pulseSeq != self.pulse_seq:
      if lateral_active and desire != NONE:  # an edge requested without lateral is dropped; navd re-requests it
        self._start_edge(desire)
    elif (self.nav_desire != NONE and intent.repulseOk and lateral_active and
          self.edge_age >= self.q - self.profile.pulse.refresh_margin_frames):
      self._start_edge(self.nav_desire)
    self.pulse_seq = intent.pulseSeq

  def _start_edge(self, desire: int) -> None:
    if self.nav_desire == NONE and not self.finishing:  # a maneuver's first edge
      self.yaw = 0.
    self.finishing = False
    self.nav_desire, self.edge_desire = NONE, desire

  # --- stalk-confirmed nav lane change (plan 5.3) ---

  def _lane_change(self, carstate, intent, fresh: bool, lateral_active: bool, left_edge: bool, right_edge: bool) -> None:
    left_on, right_on = bool(carstate.leftBlinker), bool(carstate.rightBlinker)
    if self.lc_side != Side.none and (right_on if self.lc_side == Side.left else left_on):  # signalled the other way
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.
      self.lc_side = Side.none

    request = (intent.laneNeed.raw, intent.laneNeedId) if intent is not None else None
    if request != self.lc_request:
      self.lc_request, self.lc_armed = request, False
    if request is None or request[0] == Side.none or request[1] == self.lc_used:
      self.lc_armed = False
      return

    side = request[0]
    on, was_on = (left_on, self.prev_left) if side == Side.left else (right_on, self.prev_right)
    self.lc_armed = on and (self.lc_armed or not was_on)  # a stalk already on must be cycled
    blocked = ((carstate.leftBlindspot or left_edge) if side == Side.left else (carstate.rightBlindspot or right_edge))
    if (self.lc_armed and fresh and intent.laneOk and not blocked and lateral_active and
        self.lane_change_state == LaneChangeState.off and self.alc.lane_change_set_timer != AutoLaneChangeMode.OFF):
      self.lane_change_state = LaneChangeState.laneChangeStarting
      self.lane_change_direction = LANE_CHANGE_DIRECTIONS[side]
      self.lane_change_timer = 0.
      self.lc_side, self.lc_used, self.lc_armed = side, request[1], False

  # --- once per frame, before model.run (U10, U12) ---

  def before_run(self, sm, runners) -> None:
    if self.profile is None:  # stock: no clears, no status
      return
    runners = distinct(runners)
    if len(runners) != len(self.runners) or any(a is not b for a, b in zip(runners, self.runners, strict=False)):
      self._runners_changed(runners)

    car_state = sm['carState']
    # controlsState.curvature is right-positive (device frame: controlsd.py:92 negates the vehicle model's left-positive
    # curvature), and yaw counts left turns positive
    self.yaw -= math.degrees(car_state.vEgo * sm['controlsState'].curvature * DT_MDL)
    if self.clear_pending or (self.finishing and self._finish_point(car_state.standstill)):
      # the held desire was already dropped where the clear was set; an edge started on the same intent frame survives
      self.status['clear_ok'] = clear_turn_memory(runners)
      self.status['local_finish'] = self.finishing
      if self.clear_pending:
        self.status['clear_seq_applied'] = self.clear_seq
      self.clear_pending = self.finishing = False
      self._write_status()

  def _finish_point(self, standstill: bool) -> bool:
    turned = -self.yaw if self.side == Side.right else (self.yaw if self.side == Side.left else abs(self.yaw))
    pulse = self.profile.pulse
    return turned >= max(pulse.done_min_deg, self.angle - pulse.done_margin_deg) or (standstill and turned < pulse.stop_clear_max_deg)

  def _runners_changed(self, runners: tuple) -> None:
    previous = self.runners[0] if self.runners else None
    self.runners = runners
    active = runners[0] if runners else None
    if self.nav_desire != NONE and previous is not None and active is not None:
      # a runner that never ran has prev_desire zero, so the held desire would reach it as a fresh edge (plan 5.5:
      # after a big-to-small fallback, navd decides whether the new model gets a pulse)
      prev_desire, active_prev = getattr(previous, 'prev_desire', None), getattr(active, 'prev_desire', None)
      if prev_desire is not None and active_prev is not None:
        active_prev[:] = prev_desire

    big = bool(getattr(active, 'chestnut', False))
    if self.tracker is not None:
      try:
        self.tracker.update(big)
        self.profile = self.tracker.profile
      except tuning.ProfileError:
        cloudlog.exception("turnpilot: model profile failed to load, the desire helper keeps its current profile")

    self.q = queue_frames(runners) or self.q
    self.status.update(layout=runners_layout(runners), q=self.q, big=big)
    self._write_status()

  def _write_status(self) -> None:
    self.params.put(MODEL_STATUS, dict(self.status))  # non-blocking; navd polls it at 2 Hz (plan 2.3)
