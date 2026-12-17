"""TurnPilot onroad events (plan section 6): `TP_EVENTS_SP`, merged into sunnypilot's EVENTS_SP (U15).

Every TurnPilot event is PERMANENT or WARNING, so none can change engagement (D15), and every one ranks below LOW, where
driver-monitoring alerts start, so none can replace a DM alert or its sound (D13).

Texts: each event shows the text navd listed for it in the intent `alerts` list, so two TurnPilot alerts never show each
other's text. selfdrived's own SubMaster lacks the intent service, so this module keeps one lazily created reader,
polled every selfdrived frame through `tp_hold_prompt()` (U19). When intent is stale, or navd reports a fault, every
event shows a hard-coded "navd not responding" text, never whatever navd wrote last. An intent with an enum raw outside
this build's schema (intent.unknown_raws), which modeld and NavSpeed treat as navd stopped, is not read at all: its events
show "navd message unreadable".

Faults. selfdrived calls `tp_hold_prompt()` every frame and the alert callbacks whenever a TurnPilot event is up; an
exception there would crash selfdrived. Both catch it, log it (at most once per LOG_EVERY_S per entry point), and fall
back: the hold prompt to False, so stock's resumeRequired banner stays, and each alert to its event's generic `unlisted`
text, so the alert plannerd raised still shows and chimes. A reader that failed to build is not rebuilt every frame. When
it failed because the turn timing profile did not load (NavSpeed then hands back on its own fault), each alert gives that
cause on its second line (DRV-2).

This module imports only events_base, opendbc.car.structs, openpilot.cereal and TurnPilot modules, never sunnypilot's
events.py, so either can be imported first.
"""
import math
import time
from dataclasses import dataclass

from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, Alert, AlertCallbackType, Priority
from openpilot.turnpilot.intent import IntentReader, unknown_raws
from openpilot.turnpilot.nav import tuning

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
AudibleAlertSP = custom.SelfdriveStateSP.AudibleAlert
EventNameSP = custom.OnroadEventSP.EventName

# Shorter than the 3 s prompt repeat (D2): the alert ends and alertSound returns to none before the next raise, so soundd
# chimes again and the mici navigation panel comes back between prompts.
ALERT_DURATION = 2.5
LOG_EVERY_S = 60.  # s: a failing entry point is logged at most this often (selfdrived runs at 100 Hz)

NAVD_STOPPED = ("Navigation stopped: navd not responding", "")
NAVD_UNREADABLE = ("Navigation stopped: navd message unreadable", "")  # an enum raw outside the schema
PROFILE_UNREADABLE = "Turn timing profile unreadable"  # second line when the reader failed on a broken profile
NAV_STOPPED = ("Navigation stopped", "")  # NavSpeed's own handback while selfdrived still sees navd's intent fresh
STOPPED_MID_TURN = ("TAKE CONTROL", "Navigation stopped mid-turn")

Text = tuple[str, str]


@dataclass(frozen=True)
class TpAlert:
  event_type: str      # ET.PERMANENT or ET.WARNING, never an engagement type
  status: int          # AlertStatus
  priority: Priority
  visual: int          # VisualAlert
  sound: int           # AudibleAlert or AudibleAlertSP raw value
  stale: Text          # intent stale or faulted: navd is not responding
  unlisted: Text       # intent fresh, but navd listed no text for this event in the last stale_s

  def alert(self, text: Text) -> Alert:
    text1, text2 = text
    size = AlertSize.mid if text2 else AlertSize.small
    return Alert(text1, text2, self.status, size, self.priority, self.visual, self.sound, ALERT_DURATION)


TP_ALERTS: dict[int, TpAlert] = {
  EventNameSP.tpNavInfo: TpAlert(ET.PERMANENT, AlertStatus.normal, Priority.LOWEST, VisualAlert.none,
                                 AudibleAlert.none, NAVD_STOPPED, ("Navigation update", "")),
  EventNameSP.tpNavPrompt: TpAlert(ET.PERMANENT, AlertStatus.userPrompt, Priority.LOWEST, VisualAlert.none,
                                   AudibleAlertSP.tpPrompt, NAVD_STOPPED, ("Navigation prompt", "")),
  EventNameSP.tpNavSkip: TpAlert(ET.PERMANENT, AlertStatus.normal, Priority.LOWEST, VisualAlert.none,
                                 AudibleAlertSP.tpSkip, NAVD_STOPPED, ("Turn skipped", "")),
  # NavSpeed raises these two on its own: when intent stops (plan 5.9), and on its own faults, while intent is fresh
  EventNameSP.tpNavHandback: TpAlert(ET.PERMANENT, AlertStatus.userPrompt, Priority.LOWEST, VisualAlert.none,
                                     AudibleAlertSP.tpHandback, NAVD_STOPPED, NAV_STOPPED),
  EventNameSP.tpNavTakeControl: TpAlert(ET.WARNING, AlertStatus.userPrompt, Priority.LOWER, VisualAlert.steerRequired,
                                        AudibleAlert.promptRepeat, STOPPED_MID_TURN, STOPPED_MID_TURN),
}


class IntentAlerts:
  """selfdrived's view of navd's intent: the text navd listed per event, and the RES hold prompt."""

  def __init__(self) -> None:
    self.reader = IntentReader()
    self.stale_s = tuning.load(tuning.PROVISIONAL).intent.stale_s
    self.polled = -math.inf   # time of the previous poll
    self.arrived = -math.inf  # earliest time the last intent can have arrived
    self.texts: dict[int, tuple[Text, float]] = {}  # event -> (text, arrival of the last intent that listed it)
    self.unreadable = False  # the last intent holds an enum raw outside the schema: nothing in it is read

  def poll(self, now: float) -> None:
    # The socket is conflated, so a message drained now arrived after the previous poll. Dating it to that poll keeps a
    # gap in polling (canValid false, no frames) from making navd's last message look fresh.
    if self.reader.update():
      self.arrived = self.polled
      self.unreadable = bool(unknown_raws(self.reader.last))
      listed: dict[int, Text] = {}
      for entry in () if self.unreadable else self.reader.last.alerts:
        if entry.text1:
          listed.setdefault(entry.event, (entry.text1, entry.text2))  # the first entry per event wins
      for event, text in listed.items():
        self.texts[event] = (text, self.arrived)
    self.polled = now

  def fresh(self, now: float) -> bool:
    intent = self.reader.last
    return intent is not None and not intent.fault and not self.unreadable and now - self.arrived <= self.stale_s

  def text(self, event: int, now: float) -> Text:
    self.poll(now)
    spec = TP_ALERTS[event]
    if not self.fresh(now):
      return NAVD_UNREADABLE if self.unreadable and spec.stale == NAVD_STOPPED else spec.stale
    text, arrived = self.texts.get(event, (spec.unlisted, -math.inf))
    return text if now - arrived <= self.stale_s else spec.unlisted

  def hold_prompt(self, now: float) -> bool:
    self.poll(now)
    return self.fresh(now) and self.reader.last.holdPrompt


# What an alert shows when its text cannot be read: the event's generic text, built once at import
FALLBACK_ALERTS: dict[int, Alert] = {event: spec.alert(spec.unlisted) for event, spec in TP_ALERTS.items()}
# ...with the cause on a free second line, when the reader failed to build on a broken turn timing profile
PROFILE_ALERTS: dict[int, Alert] = {event: spec.alert((spec.unlisted[0], spec.unlisted[1] or PROFILE_UNREADABLE))
                                    for event, spec in TP_ALERTS.items()}

_view: IntentAlerts | None = None
_view_failed = False  # building the reader raised once: it is not rebuilt every frame
_profile_broken = False  # ...because the turn timing profile did not load
_logged: dict[str, float] = {}  # entry point -> time of its last logged failure


class ViewUnavailable(Exception):
  pass


def intent_alerts() -> IntentAlerts:
  global _view, _view_failed, _profile_broken
  if _view is None:
    if _view_failed:
      raise ViewUnavailable("the intent reader failed to build")
    try:
      _view = IntentAlerts()
    except Exception as e:
      _view_failed = True
      _profile_broken = isinstance(e, tuning.ProfileError)
      raise
  return _view


def _failed(where: str) -> None:
  """Called from an except block: log the exception, at most once per LOG_EVERY_S for each entry point."""
  try:
    now = time.monotonic()
    if now - _logged.get(where, -math.inf) >= LOG_EVERY_S:
      _logged[where] = now
      cloudlog.exception(f"turnpilot.events: {where} failed")
  except Exception:
    pass


def tp_hold_prompt() -> bool:
  """True while fresh intent shows "Car holding: press RES when clear" (plan 5.10). Called every selfdrived frame.
  False on any fault: stock's resumeRequired banner then stays."""
  try:
    return bool(intent_alerts().hold_prompt(time.monotonic()))
  except Exception:
    _failed('tp_hold_prompt')
    return False


def _callback(event: int) -> AlertCallbackType:
  def tp_alert(CP: car.CarParams, CS: car.CarState, sm, metric: bool, soft_disable_time: int, personality) -> Alert:
    try:
      return TP_ALERTS[event].alert(intent_alerts().text(event, time.monotonic()))
    except Exception:
      _failed('alert')
      return (PROFILE_ALERTS if _view_failed and _profile_broken else FALLBACK_ALERTS)[event]
  return tp_alert


TP_EVENTS_SP: dict[int, dict[str, Alert | AlertCallbackType]] = {
  event: {spec.event_type: _callback(event)} for event, spec in TP_ALERTS.items()
}
