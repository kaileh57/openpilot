#!/usr/bin/env python3
"""Route on local OSM tiles with Valhalla, for phone.py (NAV_PLAN 4, D5, D6; WP12).

This runs under $TP_DATA/vh-venv/bin/python, the one environment where pyvalhalla imports. That venv has no numpy and none of
openpilot's dependencies, so this file uses only the standard library and `valhalla`. phone.py (in the repo venv) runs it as a
subprocess and builds the route document from its output.

It never touches the network: pyvalhalla routes on the region's tiles under $TP_DATA/valhalla/<region>/, which are built
once by hand and never by this tool.

  $TP_DATA/vh-venv/bin/python openpilot/tools/turnpilot/valhalla_route.py --region indiana \
      --origin 39.7684,-86.1581 --heading 90 --destination 39.779,-86.145 [--exclude LAT,LON ...] [--out response.json]

Writes Valhalla's `format=osrm` response, unchanged, to --out (stdout by default; Valhalla's own log goes to stderr). Exits 1
with the cause on stderr when Valhalla finds no route, and 2 when the region's tiles are missing.
"""
import argparse
import json
import os
import sys
from pathlib import Path

HEADING_TOLERANCE = 45  # deg: Valhalla matches only edges within this of the car's heading
TP_DATA = Path(os.environ.get('TP_DATA', Path.home() / 'turnpilot_data'))


def region_config(region: str, data: Path | None = None) -> Path:
  return (data or TP_DATA) / 'valhalla' / region / 'valhalla.json'


def request(origin: tuple[float, float], destination: tuple[float, float], heading: float | None = None,
            exclude: tuple[tuple[float, float], ...] = ()) -> dict:
  """A Valhalla route request whose answer the car parses as shape 3 (CONTRACT.md): format=osrm with banner instructions."""
  start: dict = {'lat': origin[0], 'lon': origin[1], 'type': 'break'}
  if heading is not None:
    start.update(heading=round(heading % 360), heading_tolerance=HEADING_TOLERANCE)
  body = {'locations': [start, {'lat': destination[0], 'lon': destination[1], 'type': 'break'}], 'costing': 'auto', 'format': 'osrm',
          'banner_instructions': True, 'voice_instructions': False, 'directions_options': {'units': 'kilometers'}}
  if exclude:
    body['exclude_locations'] = [{'lat': lat, 'lon': lon} for lat, lon in exclude]
  return body


def route(config: Path, body: dict) -> dict:
  """Valhalla's answer for one request. Raises RuntimeError (pyvalhalla's ValhallaError) when there is no route."""
  from valhalla import Actor  # only vh-venv has it
  settings = json.loads(config.read_text())
  settings['logging'] = {'type': 'std_err', 'color': False}  # stdout carries the response
  answer = Actor(settings).route(body)
  return json.loads(answer) if isinstance(answer, str) else answer


def point(text: str) -> tuple[float, float]:
  try:
    lat, lon = (float(x) for x in text.split(','))
  except ValueError as e:
    raise argparse.ArgumentTypeError(f'expected LAT,LON, got {text!r}') from e
  if not (-90 <= lat <= 90 and -180 <= lon <= 180):
    raise argparse.ArgumentTypeError(f'{text!r} is not a latitude and longitude')
  return lat, lon


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
  parser.add_argument('--region', required=True, help='tiles under $TP_DATA/valhalla/<region>/')
  parser.add_argument('--origin', type=point, required=True, metavar='LAT,LON')
  parser.add_argument('--heading', type=float, help='deg the car is heading at the origin')
  parser.add_argument('--destination', type=point, required=True, metavar='LAT,LON')
  parser.add_argument('--exclude', type=point, action='append', default=[], metavar='LAT,LON', help='a point the route must avoid')
  parser.add_argument('--out', default='-', help='file for the response (default stdout)')
  args = parser.parse_args(argv)

  config = region_config(args.region)
  if not config.is_file():
    print(f'valhalla_route: no tiles for region {args.region!r}: {config} does not exist', file=sys.stderr)
    return 2
  try:
    answer = route(config, request(args.origin, args.destination, args.heading, tuple(args.exclude)))
  except RuntimeError as e:
    print(f'valhalla_route: no route: {e}', file=sys.stderr)
    return 1
  text = json.dumps(answer, separators=(',', ':'), ensure_ascii=False)
  if args.out == '-':
    sys.stdout.write(text)
  else:
    Path(args.out).write_text(text)
  return 0


if __name__ == '__main__':
  sys.exit(main())
