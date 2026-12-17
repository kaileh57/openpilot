#!/usr/bin/env python3
"""Generate TurnPilot's three chimes (plan section 6) as 48 kHz mono 16-bit wavs.

The output is deterministic: running this again writes byte-identical files. It needs only numpy and the stdlib `wave`
module (v1's generator imported scipy, which is not in the venv).

- tp_prompt: two notes rising (E5, B5), "look, then act"
- tp_skip: two notes falling (A5, E5), "plan changed"
- tp_handback: three notes falling (C6, G5, C5), longer, "navigation is yours"

Each note is a sine with soft 2nd and 3rd harmonics, an 8 ms attack and a bell-like decay, so nothing clicks or buzzes.

Usage: python -m openpilot.tools.turnpilot.make_sounds [--out DIR]
"""
import argparse
import wave
from pathlib import Path

import numpy as np

SAMPLE_RATE = 48000
PEAK = 0.65  # of full scale; the stock chimes peak at 0.6 to 1.0
ATTACK_S = 0.008
RELEASE_S = 0.010
HARMONICS = ((1, 1.0), (2, 0.25), (3, 0.08))  # (multiple of the fundamental, relative amplitude)
OUT_DIR = Path(__file__).resolve().parents[2] / "turnpilot/assets/sounds"

# name -> notes as (frequency Hz, start s, length s)
CHIMES: dict[str, tuple[tuple[float, float, float], ...]] = {
  "tp_prompt": ((659.25, 0.0, 0.30), (987.77, 0.13, 0.42)),
  "tp_skip": ((880.0, 0.0, 0.30), (659.25, 0.15, 0.42)),
  "tp_handback": ((1046.5, 0.0, 0.30), (783.99, 0.17, 0.32), (523.25, 0.34, 0.60)),
}


def note(freq: float, length: float) -> np.ndarray:
  t = np.arange(round(length * SAMPLE_RATE)) / SAMPLE_RATE
  tone = sum(amp * np.sin(2 * np.pi * mult * freq * t) for mult, amp in HARMONICS)
  attack = np.minimum(t / ATTACK_S, 1.0)
  release = np.minimum((length - t) / RELEASE_S, 1.0)
  decay = np.exp(-4.0 * t / length)
  return tone * attack * release * decay


def render(notes: tuple[tuple[float, float, float], ...]) -> np.ndarray:
  """The chime as little-endian int16 samples."""
  total = max(round((start + length) * SAMPLE_RATE) for _, start, length in notes)
  mix = np.zeros(total)
  for freq, start, length in notes:
    samples = note(freq, length)
    begin = round(start * SAMPLE_RATE)
    mix[begin:begin + len(samples)] += samples
  mix *= PEAK / np.max(np.abs(mix))
  return np.round(mix * 32767).astype("<i2")


def write_wav(path: Path, samples: np.ndarray) -> None:
  with wave.open(str(path), "wb") as wav:
    wav.setnchannels(1)
    wav.setsampwidth(2)
    wav.setframerate(SAMPLE_RATE)
    wav.writeframes(samples.tobytes())


def make_sounds(out_dir: Path) -> list[Path]:
  out_dir.mkdir(parents=True, exist_ok=True)
  paths = []
  for name, notes in CHIMES.items():
    path = out_dir / f"{name}.wav"
    write_wav(path, render(notes))
    paths.append(path)
  return paths


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--out", type=Path, default=OUT_DIR, help=f"output directory (default: {OUT_DIR})")
  args = parser.parse_args()
  for path in make_sounds(args.out):
    print(path)


if __name__ == "__main__":
  main()
