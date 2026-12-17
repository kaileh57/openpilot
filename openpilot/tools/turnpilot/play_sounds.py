#!/usr/bin/env python3
"""Play TurnPilot's chimes through the running soundd (plan R6).

soundd plays only the sound named in selfdriveState.alertSound, and the alertDebug path plays only `prompt`, so this tool
stops selfdrived and publishes selfdriveState itself: each chime for its own length, then `none` for a gap, because
soundd starts a sound only when alertSound changes. It refuses to stop selfdrived while openpilot or MADS is engaged.
The manager does not restart selfdrived: restart openpilot afterwards.

Usage: python -m openpilot.tools.turnpilot.play_sounds [--sound tp_prompt ...] [--gap 1.0]
"""
import argparse
import subprocess
import time
import wave
from pathlib import Path

import capnp

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from openpilot.common.basedir import BASEDIR
from openpilot.common.realtime import Ratekeeper
from openpilot.selfdrive.ui.soundd import sound_list_sp

AudibleAlert = log.SelfdriveState.AudibleAlert
AudibleAlertSP = custom.SelfdriveStateSP.AudibleAlert

SELFDRIVED = "openpilot.selfdrive.selfdrived.selfdrived"  # selfdrived's process title, set by the manager's launcher
SOUNDS_DIR = BASEDIR + "/openpilot/selfdrive/assets/sounds/"  # soundd's path rule
RATE_HZ = 20
QUIET_S = 0.5  # selfdrived counts as stopped after this long without a selfdriveState
STOP_TIMEOUT_S = 5.


def chimes() -> dict[str, tuple[int, float]]:
  """TurnPilot chime name -> (AudibleAlertSP raw value, length in s), read through soundd's own list and path rule."""
  found = {}
  for name, raw in AudibleAlertSP.schema.enumerants.items():
    if name.startswith("tp"):
      filename = sound_list_sp[raw][0]
      with wave.open(SOUNDS_DIR + filename) as wav:
        found[Path(filename).stem] = (raw, wav.getnframes() / wav.getframerate())
  return found


def selfdrive_state(sound: int) -> capnp.lib.capnp._DynamicStructBuilder:
  msg = messaging.new_message("selfdriveState", valid=True)
  msg.selfdriveState.alertSound = sound
  return msg


def listen(sm: messaging.SubMaster) -> bool | None:
  """Listen for QUIET_S. None when selfdrived is silent, else whether openpilot or MADS is engaged."""
  heard = engaged = False
  end = time.monotonic() + QUIET_S
  while time.monotonic() < end:
    sm.update(50)
    if sm.updated["selfdriveState"]:
      heard = True
      engaged = engaged or sm["selfdriveState"].enabled or sm["selfdriveStateSP"].mads.enabled
  return engaged if heard else None


def stop_selfdrived() -> bool:
  """Stop selfdrived if it is publishing. Returns True when it had to be stopped."""
  sm = messaging.SubMaster(["selfdriveState", "selfdriveStateSP"])
  engaged = listen(sm)
  if engaged is None:
    return False
  if engaged:
    raise SystemExit("openpilot or MADS is engaged: disengage before playing chimes")
  subprocess.run(["pkill", "-INT", "-f", SELFDRIVED], check=False)
  deadline = time.monotonic() + STOP_TIMEOUT_S
  while listen(sm) is not None:
    if time.monotonic() > deadline:
      raise SystemExit("selfdrived is still publishing selfdriveState")
  return True


def play(names: list[str], gap: float) -> None:
  sounds = chimes()
  pm = messaging.PubMaster(["selfdriveState"])
  rk = Ratekeeper(RATE_HZ, print_delay_threshold=None)
  for name in names:
    raw, length = sounds[name]
    print(f"{name}: alertSound {raw}, {length:.2f} s")
    sound_frames = round(length * RATE_HZ)
    for frame in range(sound_frames + round(gap * RATE_HZ)):
      pm.send("selfdriveState", selfdrive_state(raw if frame < sound_frames else AudibleAlert.none))
      rk.keep_time()


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--sound", action="append", choices=sorted(chimes()), help="chime to play (default: all, in order)")
  parser.add_argument("--gap", type=float, default=1.0, help="seconds of silence after each chime")
  args = parser.parse_args()
  stopped = stop_selfdrived()
  play(args.sound or list(chimes()), args.gap)
  if stopped:
    print("selfdrived was stopped: restart openpilot to bring it back")


if __name__ == "__main__":
  main()
