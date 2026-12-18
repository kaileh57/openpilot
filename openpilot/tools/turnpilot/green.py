"""Run tools/test_runner.py on the given paths and fail on anything outside baseline_failures.txt.

Usage: python -m openpilot.tools.turnpilot.green [-j N] <paths...>

Unless the caller sets them, the child runs with SCALE=1, so a test that imports a UI module opens no raylib window
(application.py sizes the UI with a 1x1 window when SCALE is unset), and with -j min(4, CPUs) instead of test_runner's
one worker per CPU. The first line printed says which values it used.
"""
import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
BASELINE = Path(__file__).with_name("baseline_failures.txt")
# test_runner prints each failure as a heading centred in "=" padding: "==== FAILED pkg.mod.Class.test ====".
BAD = re.compile(r"^=*\s(FAILED|ERROR|XPASSED)\s([\w.]+(?:::[\w.]+)*)\s=*$")
COLLECTION = re.compile(r"^=+ COLLECTION ERROR \d+ =+$")
DEFAULT_JOBS_MAX = 4  # leaves the machine usable; test_runner alone takes every CPU


def baseline() -> set[str]:
  return {ln.strip() for ln in BASELINE.read_text().splitlines() if ln.strip() and not ln.startswith("#")}


def given_jobs(argv: list[str]) -> str | None:
  """The -j/--jobs value the caller gave test_runner (any spelling its argparse takes), or None."""
  p = argparse.ArgumentParser(add_help=False)
  p.add_argument("-j", "--jobs")
  return p.parse_known_args(argv)[0].jobs


def default_jobs() -> int:
  return min(DEFAULT_JOBS_MAX, os.cpu_count() or 1)


def defaults(argv: list[str]) -> list[str]:
  """Arguments that go ahead of the caller's: -j min(4, CPUs) unless the caller gave -j."""
  return [] if given_jobs(argv) is not None else ["-j", str(default_jobs())]


def jobs_note(argv: list[str]) -> str:
  given = given_jobs(argv)
  return f"-j {given} (given)" if given is not None else f"-j {default_jobs()} (default min({DEFAULT_JOBS_MAX}, CPUs); pass -j N to change)"


def main(argv: list[str]) -> int:
  if not argv:
    print(__doc__)
    return 2
  cmd = [sys.executable, str(ROOT / "tools/test_runner.py"), "-v", *defaults(argv), *argv]
  env = dict(os.environ, NO_COLOR="1")
  scale = "SCALE=" + (f"{env['SCALE']} (given)" if "SCALE" in env else "1 (default, no UI window)")
  env.setdefault("SCALE", "1")
  print(f"green: using {jobs_note(argv)}, {scale}", flush=True)
  proc = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
  out = proc.stdout + proc.stderr
  sys.stdout.write(out)
  allowed = baseline()
  bad = sorted({m.group(2) for ln in out.splitlines() if (m := BAD.match(ln))})
  unexpected = [t for t in bad if t not in allowed]
  summary = [ln for ln in out.splitlines() if re.search(r"\d+ passed", ln)]
  if any(COLLECTION.match(ln) for ln in out.splitlines()):
    print("\ngreen: RED, collection error")
    return 1
  if proc.returncode != 0 and not bad:
    print(f"\ngreen: test_runner exited {proc.returncode} with no parsed failures; treating as red")
    return 1
  if unexpected:
    print("\ngreen: RED, unexpected failures:")
    for t in unexpected:
      print("  " + t)
    return 1
  print(f"\ngreen: GREEN ({summary[-1].strip() if summary else 'no summary'}; {len(bad)} baseline failure(s) ignored)")
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
