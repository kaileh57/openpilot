#!/usr/bin/env python3
"""Check a route fixture against the contract and against a logged drive (NAV_PLAN R2; WP12).

  python -m openpilot.tools.turnpilot.check_fixture openpilot/turnpilot/nav/tests/fixtures/osm/demo_osm.doc.json --route $DEMO
  python -m openpilot.tools.turnpilot.check_fixture $TP_DATA/fixtures/google/demo_main.json --gps <demo_gps.json>

The file is a route document, or a google_fixture file ({raw, doc, expires_ms}). It passes when:
- a google_fixture file has not expired (Google's terms allow 30 days) and holds a converted document;
- the document (and the document inside a gz wrapper) conforms to schemas/route.v1.json;
- parse() reads it as a route, which also checks polylines, joins, lengths and size;
- with --route or --gps: at least 95% of the logged fixes before --until (855 s, where the demo drive leaves the route) lie
  within 15 m of the route.

It prints what it found, PASS or FAIL for each check, and exits 1 on any failure. A Google route that diverges from the drive
is a finding to record, never a reason for a second fetch.
"""
import argparse
import base64
import datetime
import gzip
import json
import sys
from pathlib import Path

import numpy as np

from openpilot.selfdrive.navigation.route import local_meters, nearest_segment
from openpilot.tools.turnpilot import offline
from openpilot.tools.turnpilot.track_to_doc import fixes_from_logs, load_fixes
from openpilot.turnpilot.nav import providers
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.route_doc import RouteDoc, parse
from openpilot.turnpilot.nav.tests import mini_schema

UNTIL_S = 855.  # the demo drive leaves the OSM route near here (plan R2, R3)
WITHIN_M = 15.
SHARE = 0.95


def now_ms() -> int:
  return int(datetime.datetime.now(datetime.UTC).timestamp() * 1000)


def document(data: object, at_ms: int) -> tuple[dict | None, list[str]]:
  """(the route document in a file, failures). A google_fixture file must be unexpired and hold a converted document."""
  if not isinstance(data, dict):
    return None, ['the file is not a JSON object']
  if 'raw' not in data or 'doc' not in data:
    return data, []
  failures = []
  expires = data.get('expires_ms')
  if not isinstance(expires, int) or expires <= at_ms:
    failures.append(f'expired at {data.get("expires")}: delete the fixture (Google allows 30 days)')
  if not isinstance(data['doc'], dict):
    failures.append(f'no converted document ({data.get("error") or "run google_fixture convert"})')
    return None, failures
  return data['doc'], failures


def schema_errors(doc: dict, schema: dict) -> list[str]:
  problems = mini_schema.errors(doc, schema)
  if not problems and 'gz' in doc:
    try:
      inner = json.loads(gzip.decompress(base64.b64decode(doc['gz'], validate=True)))
    except (ValueError, OSError, EOFError) as e:
      return [f'gz does not decode: {e}']
    problems = [f'gz: {p}' for p in mini_schema.errors(inner, schema)]
  return problems


def lateral(route: RouteDoc, lat: float, lon: float) -> float:
  """m from a point to the route path."""
  local = local_meters(route.path, (lon, lat))
  return nearest_segment(local[:-1], local[1:], np.zeros(2))[2]


def follow_share(route: RouteDoc, fixes: np.ndarray, until: float, within: float) -> tuple[float, int]:
  """(share of the fixes before `until` that lie within `within` m of the route, how many fixes that is)."""
  rows = fixes[fixes[:, 0] < until]
  if not len(rows):
    return 0., 0
  near = sum(lateral(route, lat, lon) <= within for lat, lon in rows[:, 1:3])
  return near / len(rows), len(rows)


def check(path: Path, fixes: np.ndarray | None, until: float = UNTIL_S, within: float = WITHIN_M, share: float = SHARE,
          at_ms: int | None = None, out=None) -> bool:
  out = out if out is not None else sys.stdout
  failures: list[str] = []

  def verdict(name: str, problems: list[str]) -> None:
    print(f'{"PASS" if not problems else "FAIL"} {name}' + ''.join(f'\n  {p}' for p in problems), file=out)
    failures.extend(problems)

  try:
    data = json.loads(path.read_text())
  except (OSError, ValueError) as e:
    verdict('readable', [str(e)])
    return False
  doc, problems = document(data, now_ms() if at_ms is None else at_ms)
  verdict('unexpired fixture' if isinstance(data, dict) and 'raw' in data else 'document', problems)
  if doc is None:
    return False
  verdict('schema route.v1.json', schema_errors(doc, mini_schema.load('route.v1.json')))
  result = parse(doc)
  if not isinstance(result, RouteDoc):
    verdict('parses as a route', [str(result)])
    return False
  verdict('parses as a route', [])
  kinds = ', '.join(f'{m.kind} {m.side}' for m in derive(result) if m.kind not in ('none', 'arrive')) or 'none'
  shape = result.shape + (' gz' if result.gz else '')
  gate = 'drives' if providers.executable(result.provider) else 'held, never driven'
  size = f'{len(result.steps)} steps, {result.length:.0f} m, {result.size} bytes'
  print(f'  {result.id}: {shape}, provider {result.provider} ({gate}), {size}; maneuvers: {kinds}', file=out)
  if fixes is not None:
    got, count = follow_share(result, fixes, until, within)
    print(f'  {got:.1%} of {count} fixes before t = {until:.0f} s lie within {within:.0f} m of the route', file=out)
    verdict(f'follows the drive (at least {share:.0%})', [] if count and got >= share else [f'{got:.1%} of {count} fixes'])
  return not failures


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
  parser.add_argument('path', type=Path)
  source = parser.add_mutually_exclusive_group()
  source.add_argument('--route', help='compare against this route\'s logged GPS (qlogs from the download cache, offline)')
  source.add_argument('--gps', type=Path, help='compare against a GPS extract such as demo_gps.json')
  parser.add_argument('--until', type=float, default=UNTIL_S, help='only fixes before this many s after the first')
  parser.add_argument('--within', type=float, default=WITHIN_M)
  args = parser.parse_args(argv)
  try:
    fixes = load_fixes(args.gps) if args.gps else fixes_from_logs(args.route) if args.route else None
  except (ValueError, OSError, KeyError, offline.OfflineError) as e:
    print(f'check_fixture: no fixes: {e}', file=sys.stderr)
    return 1
  return 0 if check(args.path, fixes, args.until, args.within) else 1


if __name__ == '__main__':
  sys.exit(main())
