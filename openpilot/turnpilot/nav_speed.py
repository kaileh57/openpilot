"""NavSpeed: TurnPilot's turn speed in the longitudinal planner (plan 5.8, 5.9; hunks U13, U14).

navd publishes the approach command of the binding maneuver as intent.vTarget: v_cmd(d) from speed_model.command, or 255
for no cap. NavSpeed hands it to LongitudinalPlannerSP as the `turnPilot` target with the planner's incoming a_ego (U13).
While that target binds, the cruise clip drops to the profile's a_cruise_min_mps2 (-1.5 m/s^2), the clip navd's skip test
assumes (U14). NavSpeed also relays the alert events navd lists into longitudinalPlanSP.events. It raises event names
only; selfdrived resolves each text from the same intent (turnpilot/events.py).

When navd stops (its intent is older than the stale threshold, navd reports its own fault, or the intent holds an enum
raw outside this build's schema, which modeld also treats as no intent: intent.unknown_raws), NavSpeed:
- raises tpNavHandback once per stop, in any state, idle included (see Announcements);
- if the last fresh intent had a maneuver at committed or executing, keeps that maneuver's cap. It dead-reckons the distance
  to the vertex with carState.vEgo, publishes v_cmd(d) until 10 m past the vertex, and raises tpNavTakeControl meanwhile;
- otherwise releases the cap at once.
TurnPilot never disengages openpilot (D15): both events are PERMANENT or WARNING.

Intent never seen since plannerd started is not a stop by itself, so a planner without navd (tests, process replay, navd
off) stays inert. It is a stop when NavSpeed's own managerState reader shows the manager means to run navd and navd is
not running for NOT_RUNNING_S (it crashed; the manager never restarts a dead process, system/manager/process.py), or has
run for SILENT_S without one intent arriving (hung before its first publish). managerState never seen, older than
MANAGER_FRESH_S, without navd, or with navd not meant to run (NavigationEnabled off) says nothing.

Faults. A plannerd crash disengages openpilot, so no exception leaves NavSpeed: the constructor, update(), v_target and
a_cruise_min each catch it. A fault starts a fault episode: NavSpeed's outputs are stock (v_target NO_CAP, a_cruise_min 0),
the exception is logged once with cloudlog.exception, tpNavHandback is raised once (unless a navd stop was already
announced), and tpNavTakeControl once if a maneuver was committed, whose cap is now gone. NavSpeed keeps running its logic
every frame, and its own outputs return only after RECOVER_FRAMES planner frames in a row without a fault, so a fault that
recurs keeps the outputs stock and raises nothing more. navd is not told: it keeps executing turns. Its skip test assumes
the cap, so it skips an approach the car is now too fast for, but that test pauses while stopping, so a turn taken from a
stop runs without TurnPilot's cap.

A turn timing profile that does not load (provisional.json broken, DRV-2) is a fault that lasts the plannerd run: every
update raises without a profile, so the episode never ends. The intent reader is built apart from the profile, and
NavSpeed still relays the TurnPilot events that intent fresh within FALLBACK_STALE_S lists, so navd's handbacks (its
no-profile one, the link's) reach the driver. selfdrived's view fails on the same file and shows each with its event's
generic text and the cause on the second line (turnpilot/events.py). Without a profile NavSpeed tracks no maneuver and
announces no navd stop: its own handback has already said that navigation stopped.

Announcements. selfdrived drops plannerd's events until it has initialized (up to 6 s into a drive), and its 5 s startup
alert outranks every TurnPilot alert, so an alert listed for only a few frames at drive start is never shown. Each alert
NavSpeed raises on its own (a stop's or a fault's handback, a fault's take-control alert) is listed for HANDBACK_FRAMES
frames, and on until selfdriveState, read through NavSpeed's own SubMaster, has shown it as the current alert for SHOWN_S
(selfdrived times an alert's duration from when it was first added, hidden or not). It waits at most ANNOUNCE_MAX_S to be
shown. With no selfdriveState received (unit tests), or after the echo itself fails (logged, never a fault), it is listed
for HANDBACK_FRAMES frames. Fresh intent withdraws a stop's handback. selfdrived shows a WARNING alert (tpNavTakeControl) only
while openpilot is active, so when it is not, that alert is listed for ANNOUNCE_MAX_S and logged as not shown.

Without openpilot longitudinal the target never binds: nothing acts on it except sunnypilot's cruise-button management,
which would walk the set speed down at every turn and leave it there. navd's skip test then assumes no automatic decel.

NavSpeed reads intent through its own IntentReader, and managerState and selfdriveState through its own SubMasters. From the
planner's sm it
reads only carState.vEgo, and only while it tracks a committed maneuver, so stock callers that pass a partial dict
(the longitudinal maneuver suite) are unaffected.
"""
import math
import time
from dataclasses import dataclass

import openpilot.cereal.messaging as messaging
from opendbc.car import structs
from openpilot.cereal import custom
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import EventsBase
from openpilot.turnpilot.events import ALERT_DURATION, TP_ALERTS
from openpilot.turnpilot.intent import NO_CAP, IntentReader, Phase, unknown_raws
from openpilot.turnpilot.nav import tuning
from openpilot.turnpilot.nav.speed_model import command

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
EventNameSP = custom.OnroadEventSP.EventName

COMMITTED = (Phase.committed, Phase.executing)
# NavSpeed's own alerts are listed on at least this many planner frames: still one alert and one chime, but a selfdrived
# frame that misses one longitudinalPlanSP message does not lose it (WP11 lists navd's alerts for 3 ticks for the same reason).
HANDBACK_FRAMES = 3
# ...then until selfdrived has shown them for SHOWN_S, waiting at most ANNOUNCE_MAX_S to be shown: selfdrived initializes
# within 6 s, its startup alert lasts 5 s, and a DM alert can hold the screen meanwhile
ANNOUNCE_MAX_S = 15.
SHOWN_S = ALERT_DURATION
SELFDRIVE_STATE = 'selfdriveState'
EVENT_NAME_SP = {v: k for k, v in EventNameSP.schema.enumerants.items()}
OWN_ALERTS = (EventNameSP.tpNavHandback, EventNameSP.tpNavTakeControl)
MAX_DT = 1.  # s: the longest gap between two updates counted as travel
RECOVER_FRAMES = 20  # planner frames in a row without a fault (1 s) that end a fault episode
FALLBACK_STALE_S = 0.5  # s: provisional.json's intent.stale_s, which intent is read with while no profile loaded

NAVD = 'navd'
MANAGER_STATE = 'managerState'
UNREADABLE = 'unreadable'  # stop cause: an enum raw outside the schema
MANAGER_FRESH_S = 1.5  # the manager publishes at 2 Hz: an older managerState says nothing about navd now
NOT_RUNNING_S = 2.  # navd meant to run and not running this long (over MANAGER_FRESH_S, so not one message): it crashed
SILENT_S = 10.  # navd running this long while no intent ever arrived: hung before its first publish
NOT_RUNNING, SILENT = 'notRunning', 'silent'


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


class NavdWatch:
  """navd's process state, from managerState through NavSpeed's own SubMaster (plannerd's sm does not carry it)."""

  def __init__(self) -> None:
    self.sm = messaging.SubMaster([MANAGER_STATE])
    self.navd: tuple[bool, int] | None = None  # (running, exitCode) of a navd the manager means to run, else None
    self.parsed: int | None = None  # recv_frame of the managerState self.navd was read from (SubMaster counts from 0)
    self.state: str | None = None
    self.since = 0.  # when self.state began

  @property
  def exit_code(self) -> int:
    return self.navd[1] if self.navd is not None else 0

  def update(self, now: float) -> str | None:
    """NOT_RUNNING once navd has been meant to run and not running for NOT_RUNNING_S; SILENT once it has been running for
    SILENT_S (whether intent arrived meanwhile is the caller's to judge); else None."""
    self.sm.update(0)
    if self.sm.seen[MANAGER_STATE] and self.sm.recv_frame[MANAGER_STATE] != self.parsed:  # each message read once
      self.parsed = self.sm.recv_frame[MANAGER_STATE]
      self.navd = next(((p.running, p.exitCode) for p in self.sm[MANAGER_STATE].processes
                        if p.name == NAVD and p.shouldBeRunning), None)
    fresh = self.sm.seen[MANAGER_STATE] and now - self.sm.recv_time[MANAGER_STATE] <= MANAGER_FRESH_S
    state = None if not fresh or self.navd is None else (SILENT if self.navd[0] else NOT_RUNNING)
    if state != self.state:
      self.state, self.since = state, now
    if state is None or now - self.since < (SILENT_S if state == SILENT else NOT_RUNNING_S):
      return None
    return state


class AlertEcho:
  """What selfdrived shows: the current alert in selfdriveState, through NavSpeed's own SubMaster."""

  def __init__(self) -> None:
    self.sm = messaging.SubMaster([SELFDRIVE_STATE])

  def update(self) -> None:
    self.sm.update(0)

  @property
  def seen(self) -> bool:
    return self.sm.seen[SELFDRIVE_STATE]

  def showing(self, event: int) -> bool:
    return self.sm[SELFDRIVE_STATE].alertType == f"{EVENT_NAME_SP[event]}/{TP_ALERTS[event].event_type}"


class Announcement:
  """An alert NavSpeed raises on its own: listed for HANDBACK_FRAMES frames, then until selfdrived has shown it for
  SHOWN_S, waiting at most ANNOUNCE_MAX_S to be shown (see the module docstring)."""

  def __init__(self, event: int) -> None:
    self.event = event
    self.active = False
    self.frames = 0  # frames listed
    self.since: float | None = None  # when first listed
    self.shown: float | None = None  # when selfdrived was first seen showing it

  def start(self) -> None:
    self.active, self.frames, self.since, self.shown = True, 0, None, None

  def due(self, now: float, showing: bool | None) -> bool:
    """Whether to list it this frame. showing: whether selfdrived shows it now, None if nothing says."""
    if not self.active:
      return False
    if self.since is None:
      self.since = now
    if showing and self.shown is None:
      self.shown = now
    if self.frames >= HANDBACK_FRAMES:
      if showing is None:
        done = True
      elif self.shown is not None:
        done = now - self.shown >= SHOWN_S
      else:
        done = now - self.since >= ANNOUNCE_MAX_S
        if done:
          cloudlog.event('turnpilot.announcement_not_shown', event=EVENT_NAME_SP[self.event], frames=self.frames, error=True)
      if done:
        self.active = False
        return False
    self.frames += 1
    return True


def stop_cause(intent) -> str | None:
  """Why intent (fresh, or None when stale) counts as navd stopped, or None to follow it."""
  if intent is None:
    return 'stale'
  if intent.fault:
    return 'fault'
  if unknown_raws(intent):
    return UNREADABLE
  if not math.isfinite(intent.vTarget):
    return 'vTarget'
  return None


class NavSpeed:
  def __init__(self, CP: structs.CarParams, reader: IntentReader | None = None, profile: tuning.Profile | None = None,
               watch: NavdWatch | None = None, echo: AlertEcho | None = None):
    # Stock outputs from the start: if anything below raises, plannerd still gets a NavSpeed that never binds.
    self.long_control = False
    self.profile: tuning.Profile | None = None
    self.reader: IntentReader | None = None
    self.watch: NavdWatch | None = None
    self.echo: AlertEcho | None = None
    self.cap = NO_CAP  # m/s; NO_CAP never binds
    self.stopped = False  # navd counts as stopped and this stop has been announced
    self.intent = None  # the last message followed
    self.committed: Committed | None = None
    self.odometer = 0.  # m, advanced only while a committed maneuver is tracked
    self.t: float | None = None
    self.stop_handback = Announcement(EventNameSP.tpNavHandback)
    self.fault_handback = Announcement(EventNameSP.tpNavHandback)
    self.fault_take_control = Announcement(EventNameSP.tpNavTakeControl)
    self.faulted = False  # a fault episode is under way: outputs are stock
    self.faults = 0  # fault episodes since plannerd started
    self.clean = 0  # updates in a row without a fault, during an episode
    try:  # first, so an alert about a fault below can still wait until it is shown
      self.echo = AlertEcho() if echo is None else echo
    except Exception:
      self._echo_failed('init')
    try:
      self.long_control = CP.openpilotLongitudinalControl
      # The provisional profile, as in turnpilot/events.py: the planner's sm says nothing about which model runs, and the
      # stale threshold must match the one selfdrived uses for the alert texts.
      self.profile = tuning.load(tuning.PROVISIONAL) if profile is None else profile
    except Exception:
      self._fault('init')
    try:  # apart from the profile: without one, NavSpeed still relays what navd lists
      self.reader = IntentReader() if reader is None else reader
      self.watch = NavdWatch() if watch is None else watch
    except Exception:
      self._fault('init')

  @property
  def v_target(self) -> float:
    """The turnPilot target (U13), m/s. NO_CAP during a fault episode. The target binds only with its U14 clip, so the
    clip is read here too: a profile without one faults before the cap reaches the planner."""
    try:
      cap = self.cap if self.long_control else NO_CAP
      if not math.isfinite(cap) or not math.isfinite(self.profile.approach.a_cruise_min_mps2):
        raise ValueError(f"non-finite cap {cap} or clip")
    except Exception:
      self._fault('v_target')
      return NO_CAP
    return NO_CAP if self.faulted else cap

  def a_cruise_min(self, source: int) -> float:
    """The U14 cruise clip: a_cruise_min_mps2 while turnPilot is the binding source, else 0, which leaves stock's
    negative clip unchanged. 0 during a fault episode. Every branch runs every frame, so a fault that would show only
    while turnPilot binds keeps a fault episode going instead of ending and restarting it."""
    try:
      turnpilot = source == LongitudinalPlanSource.turnPilot
      clip = self.profile.approach.a_cruise_min_mps2
    except Exception:
      self._fault('a_cruise_min')
      return 0.
    return clip if turnpilot and not self.faulted else 0.

  def update(self, sm: messaging.SubMaster, events_sp: EventsBase, now: float | None = None) -> None:
    """Once per planner frame, before update_targets: read intent, set the cap, add events to events_sp. Never raises."""
    now = time.monotonic() if now is None else now
    try:
      self._update(sm, events_sp, now)
      if self.faulted:
        self.clean += 1
        if self.clean >= RECOVER_FRAMES:
          self.faulted = False
          cloudlog.event('turnpilot.nav_speed_recovered', faults=self.faults)
    except Exception:
      self._fault('update')
    self._announce(events_sp, now)

  def _fault(self, where: str) -> None:
    """Called from an except block: stock outputs until RECOVER_FRAMES clean frames, and one log, handback and (if a
    maneuver was committed) take-control alert per episode."""
    self.clean = 0
    if self.faulted:
      return
    self.faulted = True
    self.faults += 1
    if not self.stopped:  # a navd stop already handed back
      self.fault_handback.start()
    if self.committed is not None:
      self.fault_take_control.start()
    try:
      cloudlog.exception(f"turnpilot.nav_speed: {where} failed, turn speed off")
    except Exception:
      pass

  def _announce(self, events_sp: EventsBase, now: float) -> None:
    """List NavSpeed's own alerts that are due: a stop's or a fault's handback, a fault's take-control alert."""
    showing = self._showing()
    try:
      for announcement in (self.stop_handback, self.fault_handback, self.fault_take_control):
        if announcement.due(now, None if showing is None else showing[announcement.event]) \
           and announcement.event not in events_sp.names:
          events_sp.add(announcement.event)
    except Exception:
      self._fault('announce')

  def _showing(self) -> dict[int, bool] | None:
    """Which of NavSpeed's own alerts selfdrived shows now, or None without selfdriveState. A failing echo is dropped for
    the drive (logged): NavSpeed's alerts are then listed for HANDBACK_FRAMES frames, as without selfdriveState."""
    if self.echo is None:
      return None
    try:
      self.echo.update()
      if not self.echo.seen:
        return None
      return {event: bool(self.echo.showing(event)) for event in OWN_ALERTS}
    except Exception:
      self.echo = None
      self._echo_failed('read')
      return None

  def _echo_failed(self, where: str) -> None:
    try:
      cloudlog.exception(f"turnpilot.nav_speed: alert echo {where} failed, own alerts listed for {HANDBACK_FRAMES} frames")
    except Exception:
      pass

  def _update(self, sm: messaging.SubMaster, events_sp: EventsBase, now: float) -> None:
    dt = 0. if self.t is None else min(max(now - self.t, 0.), MAX_DT)
    self.t = now
    if self.committed is not None:
      self.odometer += max(sm['carState'].vEgo, 0.) * dt
    self.reader.update()
    down = self.watch.update(now)
    intent = self.reader.get(FALLBACK_STALE_S if self.profile is None else self.profile.intent.stale_s, now)
    cause = stop_cause(intent)
    if self.profile is None:  # the fault lasts: outputs stay stock, but what navd lists still reaches the driver
      if cause is None:
        self._relay(intent, events_sp)
      raise tuning.ProfileError("no turn timing profile loaded")
    if cause is None:
      self._follow(intent, events_sp)
    elif self.reader.seen:
      self._stopped(intent, events_sp, cause)
    elif down is not None:  # navd never published since plannerd started: the manager says why
      self._stopped(None, events_sp, down)

  def _follow(self, intent, events_sp: EventsBase) -> None:
    self.stopped = False
    self.stop_handback.active = False  # navd is back: a stop not yet shown is withdrawn
    if intent is not self.intent:
      self.intent = intent
      self.committed = self._commitment(intent)
    self.cap = intent.vTarget
    self._relay(intent, events_sp)

  def _relay(self, intent, events_sp: EventsBase) -> None:
    listed = {entry.event for entry in intent.alerts if entry.text1}
    # only TurnPilot events: any other id could change engagement, and one unknown to EVENTS_SP crashes selfdrived
    for event in sorted(listed & TP_ALERTS.keys()):
      events_sp.add(event)

  def _commitment(self, intent) -> Committed | None:
    if intent.phase not in COMMITTED or not math.isfinite(intent.maneuverDistance):
      return None
    return Committed(intent.routeId, intent.maneuverIdx, intent.maneuverDistance, self.odometer, intent.vTarget,
                     intent.vTurn, intent.turnInDistance)

  def _stopped(self, intent, events_sp: EventsBase, cause: str) -> None:
    if not self.stopped:  # after fresh intent, or the first frame if navd was already stopped when plannerd started
      self.stopped = True
      self.stop_handback.start()
      c = self.committed
      cloudlog.event('turnpilot.navd_stopped', cause=cause, fault_cause=intent.faultCause if intent is not None else '',
                     exit_code=self.watch.exit_code if cause == NOT_RUNNING else 0,
                     committed=None if c is None else {'route': c.route_id, 'idx': c.idx, 'd': c.distance(self.odometer)},
                     **({'unknown_raws': unknown_raws(intent)} if cause == UNREADABLE else {}))
    c = self.committed
    if c is not None and c.distance(self.odometer) <= -self.profile.approach.release_past_vertex_m:
      self.committed = c = None
    if c is None:
      self.cap = NO_CAP
      return
    events_sp.add(EventNameSP.tpNavTakeControl)
    self.cap = c.cap(self.odometer, self.profile.approach)
