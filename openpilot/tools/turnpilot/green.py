"""Run tools/test_runner.py on the given paths and fail on anything outside baseline_failures.txt.

Usage: python -m openpilot.tools.turnpilot.green <paths...>
"""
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


def baseline() -> set[str]:
  return {ln.strip() for ln in BASELINE.read_text().splitlines() if ln.strip() and not ln.startswith("#")}


def main(argv: list[str]) -> int:
  if not argv:
    print(__doc__)
    return 2
  cmd = [sys.executable, str(ROOT / "tools/test_runner.py"), "-v", *argv]
  env = dict(os.environ, NO_COLOR="1")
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
