#!/usr/bin/env python3
"""A route document from a logged GPS track (NAV_PLAN 4; WP12).

The reroute fixture needs no Google request: the demo drive leaves the OSM route near t = 855 s, and the road it took from
there is in its own GPS track. This tool turns any stretch of a track into a v1 route document (shape 2) that the car parses
and drives:

  python -m openpilot.tools.turnpilot.track_to_doc --gps openpilot/turnpilot/nav/tests/fixtures/demo_gps.json --start 855 \
      --parent fixture-demo-osm --answers 1 --out $TP_DATA/fixtures/track/demo_reroute.json
  python -m openpilot.tools.turnpilot.track_to_doc --route $DEMO --start 855 --out ...   # qlogs, under the offline guard

Fixes worse than 25 m are dropped, and so are fixes within 1 m of the last one kept (a stopped car). A vertex where the
heading turns 45 deg or more, measured over 20 m on each side, starts a new step whose turn word names the side. The provider
is `sim`: a logged track is neither OSM nor Google, and the provider gate lets the car drive it.

Columns everywhere: t (s after the first fix), lat, lon, speed (m/s), bearing (deg), accuracy (m), as demo_gps.json has them.
"""
import argparse
import hashlib
import json
import math
import sys
from collections.abc import Sequence
from pathlib import Path

import numpy as np

from openpilot.selfdrive.navigation.route import cumulative_distance, local_meters
from openpilot.tools.turnpilot import offline
from openpilot.turnpilot.nav.adapters import encode_polyline
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.position import TRUSTED_ACCURACY
from openpilot.turnpilot.nav.route_doc import MAX_DOC_BYTES, RouteDoc, doc_size, parse

COLUMNS = ('t', 'lat', 'lon', 'speed', 'bearing', 'accuracy')
PROVIDER = 'sim'
PRECISION = 6
TURN_DEG = 45.  # a heading change this large at a vertex is a maneuver (the car's own turn threshold)
ARM_M = 20.  # bearings into and out of a vertex are measured over this much track
MIN_MOVE_M = 1.  # a fix this close to the last one kept adds nothing
MIN_STEP_M = 30.  # turn vertices closer than this are one maneuver, at the sharpest of them


def load_fixes(path: Path) -> np.ndarray:
  """Rows of COLUMNS from a GPS extract such as demo_gps.json ({"columns": [...], "fixes": [[...]]})."""
  data = json.loads(Path(path).read_text())
  columns = list(data['columns'])
  missing = [c for c in COLUMNS if c not in columns]
  if missing:
    raise ValueError(f'{path}: no {missing} columns')
  rows = np.asarray(data['fixes'], dtype=np.float64).reshape((-1, len(columns)))
  return rows[:, [columns.index(c) for c in COLUMNS]]


def cached_segments(route: str) -> list[int]:
  """Segments 0, 1, ... of a route whose qlog the download cache holds, up to the first it does not."""
  segments: list[int] = []
  while True:
    try:
      offline.cached_file(f'{route}/{len(segments)}', 'qlog.zst')
    except offline.OfflineError:
      break
    segments.append(len(segments))
  if not segments:
    raise offline.OfflineError(f'offline: no cached qlog for {route}/0')
  return segments


def fixes_from_logs(route: str, segments: Sequence[int] | None = None) -> np.ndarray:
  """Every gpsLocationExternal fix with hasFix in the segments' qlogs. Logs open only under the offline guard."""
  from openpilot.tools.lib.logreader import LogReader
  rows = []
  with offline.offline():
    for segment in cached_segments(route) if segments is None else segments:
      for msg in LogReader(offline.cached_file(f'{route}/{segment}', 'qlog.zst')):
        if msg.which() == 'gpsLocationExternal' and msg.gpsLocationExternal.hasFix:
          g = msg.gpsLocationExternal
          rows.append((msg.logMonoTime, g.latitude, g.longitude, g.speed, g.bearingDeg, g.horizontalAccuracy))
  if not rows:
    raise ValueError(f'no GPS fixes in {route}')
  rows.sort()
  t0 = rows[0][0]
  return np.array([((t - t0) / 1e9, *rest) for t, *rest in rows], dtype=np.float64)


def track(fixes: np.ndarray, start: float, end: float) -> tuple[np.ndarray, np.ndarray]:
  """(points as longitude, latitude; their times) of the trusted, moving fixes in [start, end]."""
  rows = fixes[(fixes[:, 0] >= start) & (fixes[:, 0] <= end) & (fixes[:, 5] <= TRUSTED_ACCURACY)]
  kept: list[np.ndarray] = []
  for row in rows:
    if not kept or np.linalg.norm(local_meters(row[[2, 1]], kept[-1][[2, 1]])) >= MIN_MOVE_M:
      kept.append(row)
  if len(kept) < 2:
    raise ValueError(f'fewer than 2 trusted, moving fixes between t = {start} and {end} s')
  rows = np.array(kept)
  return rows[:, [2, 1]], rows[:, 0]


def _bearing(a: np.ndarray, b: np.ndarray) -> float:
  east, north = b - a
  return math.degrees(math.atan2(east, north))


def turn_vertices(points: np.ndarray) -> list[tuple[int, float]]:
  """(index, heading change in deg, right positive) at each maneuver vertex of a (longitude, latitude) track."""
  xy = local_meters(points, points[0])
  s = cumulative_distance(points)
  candidates = []
  for i in range(1, len(points) - 1):
    before = np.flatnonzero(s[:i] <= s[i] - ARM_M)
    after = np.flatnonzero(s[i + 1:] >= s[i] + ARM_M)
    if not len(before) or not len(after):
      continue
    theta = (_bearing(xy[i], xy[i + 1 + after[0]]) - _bearing(xy[before[-1]], xy[i]) + 180) % 360 - 180
    if abs(theta) >= TURN_DEG:
      candidates.append((i, theta))
  vertices: list[tuple[int, float]] = []
  for i, theta in candidates:
    if vertices and s[i] - s[vertices[-1][0]] < MIN_STEP_M:
      if abs(theta) > abs(vertices[-1][1]):
        vertices[-1] = (i, theta)
    else:
      vertices.append((i, theta))
  return vertices


def _modifier(theta: float) -> str:
  side = 'right' if theta > 0 else 'left'
  return f'sharp {side}' if abs(theta) >= 120 else side


def build(fixes: np.ndarray, start: float = 0., end: float = math.inf, *, route_id: str | None = None, name: str | None = None,
          answers: int | None = None, parent: str | None = None) -> dict:
  """A v1 route document along the track between start and end (seconds on the fixes' clock)."""
  points, times = track(fixes, start, end)
  vertices = turn_vertices(points)
  bounds = [0, *(i for i, _ in vertices), len(points) - 1]
  steps = []
  for k in range(len(bounds) - 1):
    a, b = bounds[k], bounds[k + 1]
    line = encode_polyline([(lat, lon) for lon, lat in points[a:b + 1]], PRECISION)
    if k == 0:
      turn, maneuver = 'Ahead', 'depart|'
    else:
      theta = vertices[k - 1][1]
      turn, maneuver = ('Right' if theta > 0 else 'Left'), f'turn|{_modifier(theta)}'
    steps.append({'line': line, 'turn': turn, 'road': '', 'seconds': round(float(times[b] - times[a]), 1), 'maneuver': maneuver})
  first = fixes[np.flatnonzero(fixes[:, 0] == times[0])[0]]
  route_id = route_id or 'track-' + hashlib.sha1('\n'.join(s['line'] for s in steps).encode()).hexdigest()[:16]
  doc = {'v': 1, 'id': route_id, 'provider': PROVIDER, 'precision': PRECISION,
         'origin': {'lat': float(points[0][1]), 'lon': float(points[0][0]), 'heading': round(float(first[4]), 1)},
         'destination': {'lat': float(points[-1][1]), 'lon': float(points[-1][0]), 'name': name},
         'route': {'seconds': round(float(times[-1] - times[0]), 1), 'steps': steps}}
  doc.update({k: v for k, v in (('answers', answers), ('parent', parent)) if v is not None})
  return doc


def summary(doc: dict) -> str:
  result = parse(doc)
  if not isinstance(result, RouteDoc):
    raise ValueError(f'the built document does not parse: {result}')
  turns = [f'{m.kind} {m.side} at {m.s:.0f} m' for m in derive(result) if m.kind not in ('none', 'arrive')]
  size = doc_size(doc)
  note = '' if size <= MAX_DOC_BYTES else ' (over the cap: phone.py sends it gz-wrapped)'
  return f'{result.id}: {len(result.steps)} steps, {result.length:.0f} m, {size} bytes{note}; maneuvers: {", ".join(turns) or "none"}'


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
  source = parser.add_mutually_exclusive_group(required=True)
  source.add_argument('--gps', type=Path, help='a GPS extract such as demo_gps.json')
  source.add_argument('--route', help='a route whose qlogs are in the download cache (opened offline)')
  parser.add_argument('--start', type=float, default=0., help='s after the first fix')
  parser.add_argument('--end', type=float, default=math.inf)
  parser.add_argument('--id')
  parser.add_argument('--name', help='destination name')
  parser.add_argument('--answers', type=int, help='the request seq this document answers')
  parser.add_argument('--parent', help='the route id this document replaces')
  parser.add_argument('--out', type=Path, help='write the document here (default stdout)')
  args = parser.parse_args(argv)
  try:
    fixes = load_fixes(args.gps) if args.gps else fixes_from_logs(args.route)
    doc = build(fixes, args.start, args.end, route_id=args.id, name=args.name, answers=args.answers, parent=args.parent)
    line = summary(doc)
  except (ValueError, OSError, KeyError, offline.OfflineError) as e:
    print(f'track_to_doc: {e}', file=sys.stderr)
    return 1
  text = json.dumps(doc, separators=(',', ':'), ensure_ascii=False)
  if args.out:
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(text)
  else:
    print(text)
  print(line, file=sys.stderr)
  return 0


if __name__ == '__main__':
  sys.exit(main())
