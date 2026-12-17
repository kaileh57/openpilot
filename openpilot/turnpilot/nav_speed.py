"""NavSpeed: TurnPilot's turn speed in the longitudinal planner (plan 5.8, 5.9; hunks U13, U14).

navd publishes the approach command of the binding maneuver as intent.vTarget: v_cmd(d) from speed_model.command, or 255
for no cap. NavSpeed hands it to LongitudinalPlannerSP as the `turnPilot` target with the planner's incoming a_ego (U13).
While that target binds, the cruise clip drops to the profile's a_cruise_min_mps2 (-1.5 m/s^2), the clip navd's skip test
assumes (U14). NavSpeed also relays the alert events navd lists into longitudinalPlanSP.events. It raises event names
only; selfdrived resolves each text from the same intent (turnpilot/events.py).

When navd stops (its intent is older than the stale threshold, or navd reports its own fault), NavSpeed:
- raises tpNavHandback once per stop, in any state, idle included;
- if the last fresh intent had a maneuver at committed or executing, keeps that maneuver's cap. It dead-reckons the distance
  to the vertex with carState.vEgo, publishes v_cmd(d) until 10 m past the vertex, and raises tpNavTakeControl meanwhile;
- otherwise releases the cap at once.
TurnPilot never disengages openpilot (D15): both events are PERMANENT or WARNING. Intent never seen (navd not running
since plannerd started) is not a stop.

Without openpilot longitudinal the target never binds: nothing acts on it except sunnypilot's cruise-button management,
which would walk the set speed down at every turn and leave it there. navd's skip test then assumes no automatic decel.

NavSpeed reads intent through its own IntentReader. From the planner's sm it reads only carState.vEgo, and only while it
tracks a committed maneuver, so stock callers that pass a partial dict (the longitudinal maneuver suite) are unaffected.
"""
import math
import time
from dataclasses import dataclass

import openpilot.cereal.messaging as messaging
from opendbc.car import structs
from openpilot.cereal import custom
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import EventsBase
from openpilot.turnpilot.events import TP_ALERTS
from openpilot.turnpilot.intent import NO_CAP, IntentReader, Phase
from openpilot.turnpilot.nav import tuning
from openpilot.turnpilot.nav.speed_model import command

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
EventNameSP = custom.OnroadEventSP.EventName

COMMITTED = (Phase.committed, Phase.executing)
# The handback is listed on this many planner frames per stop: still one alert and one chime, but a selfdrived frame
# that misses one longitudinalPlanSP message does not lose it (WP11 lists navd's alerts for 3 ticks for the same reason).
HANDBACK_FRAMES = 3
MAX_DT = 1.  # s: the longest gap between two updates counted as travel


@dataclass(frozen=True)
class Committed:
  """The committed maneuver of the last fresh intent, carried on NavSpeed's own odometer (plan 5.9)."""
  route_id: str
  idx: int
  d: float  # m to the vertex in that intent
  odometer: float  # NavSpeed's odometer when it arrived
  v_target: float  # the cap navd published then
  v_turn: float
  d_ti: float  # turnInDistance

  def distance(self, odometer: float) -> float:
    return self.d - (odometer - self.odometer)

  def cap(self, odometer: float, approach: tuning.Approach) -> float:
    """v_cmd(d) by dead reckoning, never above the last published cap. A maneuver navd did not cap (a keep has vTurn 0)
    stays uncapped."""
    if self.v_target >= NO_CAP or self.v_turn <= 0.:
      return NO_CAP
    return min(self.v_target, command(self.distance(odometer), self.v_turn, approach, self.d_ti))


class NavSpeed:
  def __init__(self, CP: structs.CarParams, reader: IntentReader | None = None, profile: tuning.Profile | None = None):
    self.long_control = CP.openpilotLongitudinalControl
    # The provisional profile, as in turnpilot/events.py: the planner's sm says nothing about which model runs, and the
    # stale threshold must match the one selfdrived uses for the alert texts.
    self.profile = tuning.load(tuning.PROVISIONAL) if profile is None else profile
    self.reader = IntentReader() if reader is None else reader
    self.cap = NO_CAP  # m/s; NO_CAP never binds
    self.stopped = False  # navd counts as stopped and this stop has been announced
    self.intent = None  # the last message followed
    self.committed: Committed | None = None
    self.odometer = 0.  # m, advanced only while a committed maneuver is tracked
    self.t: float | None = None
    self.handback_frames = 0

  @property
  def v_target(self) -> float:
    """The turnPilot target (U13), m/s."""
    return self.cap if self.long_control else NO_CAP

  def a_cruise_min(self, source: int) -> float:
    """The U14 cruise clip: a_cruise_min_mps2 while turnPilot is the binding source, else 0, which leaves stock's
    negative clip unchanged."""
    return self.profile.approach.a_cruise_min_mps2 if source == LongitudinalPlanSource.turnPilot else 0.

  def update(self, sm: messaging.SubMaster, events_sp: EventsBase, now: float | None = None) -> None:
    """Once per planner frame, before update_targets: read intent, set the cap, add events to events_sp."""
    now = time.monotonic() if now is None else now
    dt = 0. if self.t is None else min(max(now - self.t, 0.), MAX_DT)
    self.t = now
    if self.committed is not None:
      self.odometer += max(sm['carState'].vEgo, 0.) * dt
    self.reader.update()
    intent = self.reader.get(self.profile.intent.stale_s, now)
    if intent is not None and not intent.fault and math.isfinite(intent.vTarget):
      self._follow(intent, events_sp)
    elif self.reader.seen:
      self._stopped(intent, events_sp)

  def _follow(self, intent, events_sp: EventsBase) -> None:
    self.stopped = False
    self.handback_frames = 0
    if intent is not self.intent:
      self.intent = intent
      self.committed = self._commitment(intent)
    self.cap = intent.vTarget
    listed = {entry.event for entry in intent.alerts if entry.text1}
    # only TurnPilot events: any other id could change engagement, and one unknown to EVENTS_SP crashes selfdrived
    for event in sorted(listed & TP_ALERTS.keys()):
      events_sp.add(event)

  def _commitment(self, intent) -> Committed | None:
    if intent.phase not in COMMITTED or not math.isfinite(intent.maneuverDistance):
      return None
    return Committed(intent.routeId, intent.maneuverIdx, intent.maneuverDistance, self.odometer, intent.vTarget,
                     intent.vTurn, intent.turnInDistance)

  def _stopped(self, intent, events_sp: EventsBase) -> None:
    if not self.stopped:  # after fresh intent, or the first frame if navd was already stopped when plannerd started
      self.stopped = True
      self.handback_frames = HANDBACK_FRAMES
      cause = 'stale' if intent is None else ('fault' if intent.fault else 'vTarget')
      c = self.committed
      cloudlog.event('turnpilot.navd_stopped', cause=cause, fault_cause=intent.faultCause if intent is not None else '',
                     committed=None if c is None else {'route': c.route_id, 'idx': c.idx, 'd': c.distance(self.odometer)})
    if self.handback_frames > 0:
      self.handback_frames -= 1
      events_sp.add(EventNameSP.tpNavHandback)
    c = self.committed
    if c is not None and c.distance(self.odometer) <= -self.profile.approach.release_past_vertex_m:
      self.committed = c = None
    if c is None:
      self.cap = NO_CAP
      return
    events_sp.add(EventNameSP.tpNavTakeControl)
    self.cap = c.cap(self.odometer, self.profile.approach)
