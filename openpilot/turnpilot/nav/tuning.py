"""Per-model TurnPilot constants (plan 5.2, 5.5, 5.8).

`profiles/provisional.json` carries every constant. A measured profile, `profiles/<model key>.json`, has the same shape
but may carry only the groups and keys it measured; `load()` lays it over the provisional values. A model with no
measured profile runs on the provisional constants with `calibrated=False`, which navd announces once ("Turn timing not
calibrated for this model"). A malformed profile raises ProfileError; it is never skipped.

Model keys: when the tinygrad runner (modeld_v2) runs a bundle, the key is that bundle's `ref` (chestnut slot for the
big model, qcom slot for the small one). Otherwise stock modeld runs its built-in `small_model` or `big_model`.
"""
import json
import re
from collections.abc import Mapping
from dataclasses import dataclass, fields
from pathlib import Path
from types import MappingProxyType

from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.sunnypilot.models.helpers import get_active_model_runner, get_selected_bundle

PROFILES_DIR = Path(__file__).with_name('profiles')
SCHEMA_VERSION = 1
PROVISIONAL = 'provisional'
SMALL_MODEL = 'small_model'
BIG_MODEL = 'big_model'


class ProfileError(Exception):
  pass


@dataclass(frozen=True)
class Pulse:
  """Desire pulse schedule (plan 5.5, 5.7). Distances are to the junction vertex unless named otherwise."""
  refresh_margin_frames: int        # refresh edge when the last edge is Q - this many frames old
  curb_window_m: float              # curb side: GPS opens the anchor window this far out
  curb_anchor_max_m: float          # curb side: fire on an agreeing anchor at most this far ahead
  curb_deadline_m: float            # curb side: GPS-only deadline
  curb_deadline_max_std_m: float    # curb side: the deadline pulse needs s_std at most this
  anchor_agree_m: float             # anchor agrees with GPS within max(this, scale * s_std)
  anchor_agree_std_scale: float
  far_lead_s: float                 # far side: first pulse at clamp(far_lead_s * v, min, max)
  far_lead_min_m: float
  far_lead_max_m: float
  far_lead_no_openings_m: float     # far side: lead cap without junction openings data
  entry_pulse_m: float              # far side: entry pulse distance
  entry_quiet_s: float              # no entry pulse if an edge went out this recently
  keep_lead_min_m: float            # keep: first pulse at max(this, keep_lead_s * v) before the gore
  keep_lead_s: float
  keep_stop_past_gore_m: float
  no_edge_turned_deg: float         # no new edge after this much turned
  no_edge_curvature_per_m: float    # no new edge while planned curvature toward the side exceeds this
  resume_margin_deg: float          # resume edge after a long stop only below angle - this
  stop_clear_max_deg: float         # clear memory when stopping starts below this much turned
  done_min_deg: float               # done at turned >= max(done_min_deg, angle - done_margin_deg)
  done_margin_deg: float


@dataclass(frozen=True)
class Response:
  """Turn-pulse response check (plan 5.5, redesigned after WP0). desireState is not used: it echoes every pulse, even at
  standstill or on the wrong side. Within window_s of the edge, the model has taken the pulse when its plan's lateral
  offset toward the side at `reach` m of arc reaches plan_dy_min_m, or its heading toward the side within that arc
  passes plan_heading_min_deg. reach = max(plan_arc_m, d + past_vertex_m), d the distance to the vertex, so a far-side
  lead pulse is read past its junction; a shorter plan is read at its end."""
  window_s: float
  plan_dy_min_m: float
  plan_heading_min_deg: float
  plan_arc_m: float
  past_vertex_m: float


@dataclass(frozen=True)
class Turn:
  """Corner speed and turn-in geometry (plan 5.3, 5.8)."""
  lat_accel_scale: float            # v_lat = sqrt(scale * CP.maxLateralAccel * R)
  omega_max_dps: float              # v_rate = omega_max * l_ramp / wheel angle(R)
  l_ramp_m: float
  d_ti_m: float                     # turn-in offset before the vertex


@dataclass(frozen=True)
class Approach:
  """Approach speed law, skip test and release (plan 5.8)."""
  decel_mps2: float                 # v_cap(d) = sqrt(v_turn^2 + 2 * decel * max(d - d_ti, 0))
  a_cruise_min_mps2: float          # cruise clip while turnPilot binds
  command_offset_mps: float         # v_cmd = max(v_turn - floor, v_cap - offset)
  command_floor_mps: float
  skip_tol_lateral_mps: float       # skip tolerance where the lateral limit binds
  skip_tol_rate_mps: float          # skip tolerance where the steering-rate limit binds
  skip_frames: int                  # consecutive too-fast frames before a skip
  release_past_vertex_m: float
  lag_s: float                      # actuator lag in the skip-test simulation


@dataclass(frozen=True)
class Position:
  gate_std_m: float                 # skip positionUntrusted above this s_std (plan 5.1)


@dataclass(frozen=True)
class IntentTiming:
  """Intent age thresholds (plan 5.3, 5.9), by IntentReader.age."""
  fresh_s: float                    # older than this: the desire helper takes the stock path
  stale_s: float                    # older than this: navd counts as stopped


GROUPS: dict[str, type] = {'pulse': Pulse, 'response': Response, 'turn': Turn, 'approach': Approach,
                           'position': Position, 'intent': IntentTiming}
ANCHOR = 'anchor'  # curb-pulse anchor thresholds, name -> number: lanes.AnchorThresholds(**profile.anchor) (WP0, WP8)
HEADER = ('schema', 'source')


@dataclass(frozen=True)
class Profile:
  model: str
  calibrated: bool                  # a measured profile exists for this model
  source: str
  pulse: Pulse
  response: Response
  turn: Turn
  approach: Approach
  position: Position
  intent: IntentTiming
  anchor: Mapping[str, float]


def _number(value, kind: type, where: str) -> int | float:
  if isinstance(value, bool) or not isinstance(value, int | float) or (kind is int and not isinstance(value, int)):
    raise ProfileError(f"{where}: expected {kind.__name__}, got {value!r}")
  return kind(value)


def _check_group(group, cls: type, where: str, complete: bool) -> None:
  if not isinstance(group, dict):
    raise ProfileError(f"{where}: expected an object")
  names = {f.name for f in fields(cls)}
  if unknown := sorted(set(group) - names):
    raise ProfileError(f"{where}: unknown keys {unknown}")
  if complete and (missing := sorted(names - set(group))):
    raise ProfileError(f"{where}: missing keys {missing}")
  for f in fields(cls):
    if f.name in group:
      _number(group[f.name], f.type, f"{where}.{f.name}")


def check(doc, where: str, complete: bool) -> None:
  """Raise ProfileError unless doc is a valid profile; complete=True also requires every group and key."""
  if not isinstance(doc, dict):
    raise ProfileError(f"{where}: expected an object")
  if doc.get('schema') != SCHEMA_VERSION:
    raise ProfileError(f"{where}: schema must be {SCHEMA_VERSION}, got {doc.get('schema')!r}")
  if not isinstance(doc.get('source'), str) or not doc['source']:
    raise ProfileError(f"{where}: source must be a non-empty string")
  if unknown := sorted(set(doc) - {*HEADER, ANCHOR, *GROUPS}):
    raise ProfileError(f"{where}: unknown keys {unknown}")
  for name, cls in GROUPS.items():
    if name in doc:
      _check_group(doc[name], cls, f"{where}:{name}", complete)
    elif complete:
      raise ProfileError(f"{where}: missing group {name}")
  anchor = doc.get(ANCHOR, {})
  if not isinstance(anchor, dict):
    raise ProfileError(f"{where}:{ANCHOR}: expected an object")
  for key, value in anchor.items():
    _number(value, float, f"{where}:{ANCHOR}.{key}")


def _read(path: Path, complete: bool) -> dict:
  try:
    doc = json.loads(path.read_text())
  except (OSError, ValueError) as e:
    raise ProfileError(f"{path}: {e}") from e
  check(doc, str(path), complete)
  return doc


def profile_path(model: str, profiles_dir: Path = PROFILES_DIR) -> Path:
  return profiles_dir / f"{re.sub(r'[^A-Za-z0-9._-]', '_', model)}.json"


def load(model: str, profiles_dir: Path = PROFILES_DIR) -> Profile:
  """The provisional profile with the measured profile for `model`, if one exists, laid over it."""
  base = _read(profile_path(PROVISIONAL, profiles_dir), complete=True)
  path = profile_path(model, profiles_dir)
  calibrated = model != PROVISIONAL and path.exists()
  overlay = _read(path, complete=False) if calibrated else {}
  merged = {name: {**base[name], **overlay.get(name, {})} for name in (*GROUPS, ANCHOR)}
  groups = {name: cls(**{f.name: f.type(merged[name][f.name]) for f in fields(cls)}) for name, cls in GROUPS.items()}
  anchor = {key: float(value) for key, value in merged[ANCHOR].items()}
  return Profile(model=model, calibrated=calibrated, source=overlay.get('source', base['source']),
                 anchor=MappingProxyType(anchor), **groups)


def write(path: Path, source: str, groups: dict) -> None:
  """Write a measured profile (WP0, WP14): only the groups and keys given, validated first."""
  doc = {'schema': SCHEMA_VERSION, 'source': source, **groups}
  check(doc, str(path), complete=False)
  path.write_text(json.dumps(doc, indent=2) + "\n")


def model_key(params: Params, big: bool) -> str:
  """The key of the model modeld runs: the active bundle's ref under modeld_v2, else the built-in model."""
  if get_active_model_runner(params) == custom.ModelManagerSP.Runner.tinygrad:
    if bundle := get_selected_bundle(params, 'chestnut' if big else 'qcom'):
      return bundle.ref or bundle.internalName
  return BIG_MODEL if big else SMALL_MODEL


class ProfileTracker:
  """The profile for the running model, reloaded when modelV2.big flips.

  Until the first modelV2 it follows ChestnutActive, which modeld sets only once the big model has loaded. The first
  modelV2 therefore only syncs the profile; a flip is a change between two modelV2 values (a mid-drive fallback).
  """
  def __init__(self, params: Params, profiles_dir: Path = PROFILES_DIR):
    self.params = params
    self.profiles_dir = profiles_dir
    self.big = params.get_bool('ChestnutActive')
    self.synced = False
    self.profile = load(model_key(params, self.big), profiles_dir)

  def update(self, big: bool) -> bool:
    """Call with each modelV2.big. Returns True when big flipped since the previous modelV2."""
    flipped = self.synced and big != self.big
    self.synced = True
    if big != self.big:
      self.big = big
      self.profile = load(model_key(self.params, big), self.profiles_dir)
    return flipped
