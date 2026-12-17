"""The "Car holding: press RES when clear" prompt (plan 5.10, D3).

Without the stop-and-go hack or an interceptor, the Prius holds at standstill until the driver presses RES, and stock's
only cue is the silent resumeRequired banner. navd chimes this prompt instead when `wants_go` holds: cruise is at
standstill, the model has wanted to move off (desiredAcceleration above 0.2 m/s^2) for 0.5 s, it does not want to stop,
and no lead is closer than 4 m. The `stopping` verdict and longitudinalPlan.shouldStop are left out on purpose: both are
true at any standstill and would suppress the prompt forever. The wording asks the driver to judge the road, so it is
not a go cue at a light. It runs with or without a route, whenever openpilot longitudinal is on.
"""
import math

RES_TEXT = "Car holding: press RES when clear"
GO_ACCEL = 0.2  # m/s^2: the model wants to move off above this
GO_HOLD_S = 0.5  # for this long
LEAD_MIN_M = 4.  # m: no lead closer than this


def way_clear(sm) -> bool:
  """Holding at standstill, the model does not want to stop, and no lead is closer than LEAD_MIN_M."""
  lead = sm['radarState'].leadOne
  return (sm['carState'].cruiseState.standstill and not sm['modelV2'].action.shouldStop and
          not (lead.present and lead.dRel < LEAD_MIN_M))


class ResumePrompt:
  def __init__(self) -> None:
    self.since = math.inf  # time desiredAcceleration rose above GO_ACCEL, while it stays there

  def update(self, sm, now: float) -> bool:
    """wants_go: True while the prompt should be up. navd keeps holdPrompt set for as long as this holds, because U19
    hides stock resumeRequired only while it is set."""
    if sm['modelV2'].action.desiredAcceleration > GO_ACCEL:
      self.since = min(self.since, now)
    else:
      self.since = math.inf
    return way_clear(sm) and now - self.since >= GO_HOLD_S
