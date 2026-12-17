"""Read TurnPilot nav intent (navd -> modeld, plannerd, controlsd, selfdrived) without blocking the host loop.

Freshness comes only from the receipt time on this process's clock. SubMaster's `alive` and `freq_ok` are never used:
with SIMULATION=1 they report true for a service that has never published (v1 lesson).
"""
import math
import time

import capnp

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom

TP_INTENT = 'customReserved19'  # the log.capnp union field (and service) that carries custom.CustomReserved19
INTENT_VERSION = 1

NavState = custom.CustomReserved19.NavState
Intent = custom.CustomReserved19.Intent
Side = custom.CustomReserved19.Side
Kind = custom.CustomReserved19.Kind
Phase = custom.CustomReserved19.Phase
GpsState = custom.CustomReserved19.GpsState

NO_CAP = 255.  # vTarget value meaning "no speed cap"; also the schema default

# every enum field of the intent, with the raws this build's schema knows
ENUM_RAWS: dict[str, frozenset[int]] = {
  name: frozenset(field.schema.enumerants.values()) for name, field in custom.CustomReserved19.schema.fields.items()
  if field.proto.which() == 'slot' and field.proto.slot.type.which() == 'enum'
}


def unknown_raws(intent) -> dict[str, int]:
  """The enum fields of an intent message that hold a raw outside this build's schema, by name (empty when all are known).
  pycapnp reads such a raw back without complaint, so only this check catches another publisher on the service or schema
  skew between navd and a reader. Every intent reader (modeld, plannerd, controlsd, selfdrived) treats such a message as
  navd stopped (DRV-3)."""
  return {name: raw for name, raws in ENUM_RAWS.items() if (raw := getattr(intent, name).raw) not in raws}


class IntentReader:
  def __init__(self) -> None:
    self.sm = messaging.SubMaster([TP_INTENT])

  def update(self) -> bool:
    """Drain the socket without waiting. Returns True when a new intent message arrived."""
    self.sm.update(0)
    return self.sm.updated[TP_INTENT]

  @property
  def seen(self) -> bool:
    return self.sm.seen[TP_INTENT]

  @property
  def last(self) -> capnp.lib.capnp._DynamicStructReader | None:
    """The last intent received, however old, or None if none ever arrived."""
    return self.sm[TP_INTENT] if self.seen else None

  def age(self, now: float | None = None) -> float:
    """Seconds since the last intent arrived (time.monotonic clock); inf if none ever arrived."""
    if not self.seen:
      return math.inf
    return (time.monotonic() if now is None else now) - self.sm.recv_time[TP_INTENT]

  def fresh(self, max_age: float, now: float | None = None) -> bool:
    return self.age(now) <= max_age

  def get(self, max_age: float, now: float | None = None) -> capnp.lib.capnp._DynamicStructReader | None:
    """The last intent if it arrived within max_age seconds, else None."""
    return self.last if self.fresh(max_age, now) else None

  def stopped(self, stale_s: float, now: float | None = None) -> bool:
    """navd counts as stopped when its intent is older than the stale threshold or reports its own fault (plan 5.9)."""
    intent = self.get(stale_s, now)
    return intent is None or intent.fault
