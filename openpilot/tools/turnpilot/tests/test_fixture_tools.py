"""WP12: track_to_doc.py, check_fixture.py and valhalla_route.py, on the committed demo fixtures. No network: Valhalla is a
stub module (and, when this machine has them, the real vh-venv on local tiles), and logs are fake LogReader messages. Also
green.py's defaults for the test_runner child (SCALE and -j), with the child mocked out."""
import contextlib
import io
import json
import os
import shlex
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from openpilot.common.params import Params
from openpilot.tools.turnpilot import check_fixture, green, offline, phone, track_to_doc, valhalla_route
from openpilot.tools.turnpilot.tests.test_phone import DEMO_END, DEMO_START, Car, PhoneCase, demo_response
from openpilot.turnpilot.nav.link import ROUTE_KEY
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.route_doc import RouteDoc, parse
from openpilot.turnpilot.nav.tests import mini_schema
from openpilot.turnpilot.nav.tests.test_route_doc import DEMO_OSM, FIXTURES, PLANO, gz, load

DEMO_GPS = FIXTURES / 'demo_gps.json'
DEPARTURE_S = 855.  # the demo drive leaves the OSM route here (test_position)
VH_REGION = 'indiana'
VH_ORIGIN, VH_DESTINATION = (39.7684, -86.1581), (39.779, -86.145)  # downtown Indianapolis


def turns(doc: dict) -> list[tuple[str, str, float]]:
  return [(m.kind, m.side, m.s) for m in derive(parse(doc)) if m.kind not in ('none', 'arrive')]


class TestTrackToDoc(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.fixes = track_to_doc.load_fixes(DEMO_GPS)

  def test_whole_drive_matches_the_osm_route(self):
    doc = track_to_doc.build(self.fixes)
    mini_schema.validate(doc, mini_schema.load('route.v1.json'))
    route = parse(doc)
    self.assertIsInstance(route, RouteDoc)
    self.assertEqual((route.provider, route.shape), ('sim', 'v1'))
    self.assertEqual((doc['route']['steps'][0]['turn'], doc['route']['steps'][0]['maneuver']), ('Ahead', 'depart|'))
    track, osm = turns(doc), turns(load(DEMO_OSM))
    # the right onto the I-5 ramp and the right onto La Jolla Village Drive, each within 50 m of where OSM puts it
    for want in (osm[0], osm[2]):
      self.assertTrue(any(kind == 'turn' and side == want[1] and abs(s - want[2]) < 50 for kind, side, s in track), (want, track))

  def test_reroute_fixture_from_the_departure(self):
    doc = track_to_doc.build(self.fixes, DEPARTURE_S, parent='fixture-demo-osm', answers=1, name='Executive Way')
    route = parse(doc)
    self.assertIsInstance(route, RouteDoc)
    self.assertEqual((doc['parent'], doc['answers'], doc['destination']['name']), ('fixture-demo-osm', 1, 'Executive Way'))
    start = self.fixes[np.searchsorted(self.fixes[:, 0], DEPARTURE_S)]
    self.assertAlmostEqual(doc['origin']['lat'], start[1], places=6)
    self.assertAlmostEqual(doc['origin']['lon'], start[2], places=6)
    self.assertAlmostEqual(doc['destination']['lat'], self.fixes[-1][1], places=4)  # the last fix that moved
    self.assertEqual([(kind, side) for kind, side, _ in turns(doc)], [('turn', 'right'), ('turn', 'right')])
    self.assertEqual(track_to_doc.build(self.fixes, DEPARTURE_S), track_to_doc.build(self.fixes, DEPARTURE_S))  # stable ids

  def test_untrusted_and_standing_fixes_are_dropped(self):
    rows = self.fixes[(self.fixes[:, 0] >= 100) & (self.fixes[:, 0] <= 200) & (self.fixes[:, 5] <= 25)].copy()
    noisy = rows.copy()
    noisy[::3, 1] += 0.01  # 1.1 km off, every third fix ...
    noisy[::3, 5] = 50.  # ... with the accuracy that says so
    standing = np.repeat(rows[:1], 20, axis=0)  # parked at the first fix for 20 s
    standing[:, 0] = rows[0, 0] - np.arange(20, 0, -1)
    points, times = track_to_doc.track(np.concatenate([standing, noisy]), 0, 1e9)
    kept = np.ones(len(rows), dtype=bool)
    kept[::3] = False
    want, want_times = track_to_doc.track(np.concatenate([standing[:1], rows[kept]]), 0, 1e9)
    np.testing.assert_array_equal(points, want)
    np.testing.assert_array_equal(times, want_times)
    with self.assertRaisesRegex(ValueError, 'fewer than 2'):
      track_to_doc.track(standing, 0, 1e9)

  def test_turn_vertices(self):
    # 300 m north, then 300 m east (a right), then 300 m north (a left), one point every 10 m
    lat0, lon0, m_lat, m_lon = 32.75, -117.19, 1 / 111_195, 1 / (111_195 * np.cos(np.radians(32.75)))
    north = [(0, 10 * i) for i in range(30)]
    east = [(10 * i, 290) for i in range(1, 30)]
    north2 = [(290, 290 + 10 * i) for i in range(1, 30)]
    points = np.array([(lon0 + x * m_lon, lat0 + y * m_lat) for x, y in north + east + north2])
    found = track_to_doc.turn_vertices(points)
    self.assertEqual([(i, round(theta)) for i, theta in found], [(29, 90), (58, -90)])

  def test_command_line(self):
    with tempfile.TemporaryDirectory() as tmp:
      out = Path(tmp) / 'track' / 'reroute.json'
      err = io.StringIO()
      with contextlib.redirect_stderr(err):
        code = track_to_doc.main(['--gps', str(DEMO_GPS), '--start', str(DEPARTURE_S), '--parent', 'p', '--answers', '2', '--out', str(out)])
      self.assertEqual(code, 0, err.getvalue())
      self.assertEqual(json.loads(out.read_text())['answers'], 2)
      self.assertIn('steps', err.getvalue())
      with contextlib.redirect_stderr(io.StringIO()) as err:
        self.assertEqual(track_to_doc.main(['--gps', str(DEMO_GPS), '--start', '5000']), 1)
      self.assertIn('fewer than 2', err.getvalue())


class FakeMsg:
  def __init__(self, t: float, lat: float, lon: float, has_fix: bool = True) -> None:
    self.logMonoTime = int(t * 1e9)
    self.gpsLocationExternal = types.SimpleNamespace(hasFix=has_fix, latitude=lat, longitude=lon, speed=10., bearingDeg=90.,
                                                     horizontalAccuracy=3.)

  def which(self) -> str:
    return 'gpsLocationExternal'


class TestLogs(unittest.TestCase):
  def test_fixes_from_logs_under_the_offline_guard(self):
    """--route reads qlogs from the download cache only, with every URLFile request refused."""
    segments = {'r/0': [FakeMsg(5., 32.0, -117.0), FakeMsg(6., 0., 0., has_fix=False)], 'r/1': [FakeMsg(65., 32.001, -117.0)]}
    opened = []

    def cached_file(segment: str, name: str) -> str:
      if segment not in segments:
        raise offline.OfflineError(f'offline: {segment} not cached')
      return segment

    def log_reader(path: str):
      opened.append((path, offline.enabled()))
      return segments[path]

    with mock.patch.object(offline, 'cached_file', cached_file), \
         mock.patch('openpilot.tools.lib.logreader.LogReader', log_reader):
      self.assertEqual(track_to_doc.cached_segments('r'), [0, 1])
      fixes = track_to_doc.fixes_from_logs('r')
      with self.assertRaisesRegex(offline.OfflineError, 'no cached qlog'):
        track_to_doc.cached_segments('missing')
    self.assertEqual(opened, [('r/0', True), ('r/1', True)])
    np.testing.assert_allclose(fixes[:, :3], [[0., 32.0, -117.0], [60., 32.001, -117.0]])
    self.assertFalse(offline.enabled())


class TestCheckFixture(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.fixes = track_to_doc.load_fixes(DEMO_GPS)

  def check(self, path: Path, fixes=None, **kwargs) -> tuple[bool, str]:
    out = io.StringIO()
    return check_fixture.check(path, fixes, out=out, **kwargs), out.getvalue()

  def test_demo_osm_follows_the_drive(self):
    ok, text = self.check(DEMO_OSM, self.fixes)
    self.assertTrue(ok, text)
    share, count = check_fixture.follow_share(parse(load(DEMO_OSM)), self.fixes, DEPARTURE_S, 15.)
    self.assertGreaterEqual(share, 0.95)
    self.assertEqual(count, int((self.fixes[:, 0] < DEPARTURE_S).sum()))
    self.assertIn('fixture-demo-osm: osrm, provider fixture_osm (drives)', text)

  def test_wrong_route_fails(self):
    ok, text = self.check(PLANO, self.fixes)  # Plano, Texas: over the cap unwrapped, and nowhere near San Diego
    self.assertFalse(ok)
    self.assertIn('FAIL parses as a route', text)
    with tempfile.TemporaryDirectory() as tmp:
      path = Path(tmp) / 'plano.gz.json'
      path.write_text(json.dumps(gz(load(PLANO))))
      ok, text = self.check(path, self.fixes)
      self.assertFalse(ok)
      self.assertIn('PASS schema', text)
      self.assertIn('FAIL follows the drive', text)
      self.assertIn('0.0% of 694 fixes', text)

  def test_schema_and_file_failures(self):
    with tempfile.TemporaryDirectory() as tmp:
      bad = Path(tmp) / 'bad.json'
      bad.write_text(json.dumps({**load(DEMO_OSM), 'provider': 'mapbox'}))
      ok, text = self.check(bad)
      self.assertFalse(ok)
      self.assertIn('FAIL schema', text)
      inner = Path(tmp) / 'inner.json'
      inner.write_text(json.dumps(gz({**load(DEMO_OSM), 'v': 2})))
      ok, text = self.check(inner)
      self.assertFalse(ok)
      self.assertIn('gz:', text)
      unconverted = Path(tmp) / 'raw_only.json'
      unconverted.write_text(json.dumps({'raw': {}, 'doc': None, 'expires_ms': 2 ** 62, 'error': 'fallbackInfo'}))
      ok, text = self.check(unconverted)
      self.assertFalse(ok)
      self.assertIn('no converted document (fallbackInfo)', text)
      self.assertFalse(self.check(Path(tmp) / 'missing.json')[0])

  def test_command_line(self):
    with contextlib.redirect_stdout(io.StringIO()) as out:
      self.assertEqual(check_fixture.main([str(DEMO_OSM), '--gps', str(DEMO_GPS)]), 0)
      self.assertEqual(check_fixture.main([str(DEMO_OSM), '--gps', str(DEMO_GPS), '--until', '1000']), 1)  # past the departure
    self.assertIn('PASS follows the drive', out.getvalue())


def stub_valhalla(directory: Path, response: dict) -> Path:
  """A `valhalla` package whose Actor records its settings and request beside itself and answers `response`, or raises
  RuntimeError (as ValhallaError does) for a destination at latitude 0."""
  package = directory / 'valhalla'
  package.mkdir(parents=True)
  (package / 'response.json').write_text(json.dumps(response))
  (package / '__init__.py').write_text(f"""\
import json, pathlib
HERE = pathlib.Path({str(package)!r})
class Actor:
  def __init__(self, settings):
    (HERE / 'settings.json').write_text(json.dumps(settings))
  def route(self, body):
    (HERE / 'request.json').write_text(json.dumps(body))
    if body['locations'][-1]['lat'] == 0:
      raise RuntimeError('No suitable edges near location')
    return (HERE / 'response.json').read_text()
""")
  return package


class TestValhallaRoute(unittest.TestCase):
  def test_request(self):
    body = valhalla_route.request((1., 2.), (3., 4.), heading=-90.4, exclude=((5., 6.),))
    self.assertEqual(body['locations'][0], {'lat': 1., 'lon': 2., 'type': 'break', 'heading': 270, 'heading_tolerance': 45})
    self.assertEqual(body['locations'][1], {'lat': 3., 'lon': 4., 'type': 'break'})
    self.assertEqual((body['format'], body['banner_instructions'], body['voice_instructions']), ('osrm', True, False))
    self.assertEqual(body['exclude_locations'], [{'lat': 5., 'lon': 6.}])
    self.assertNotIn('heading', valhalla_route.request((1., 2.), (3., 4.))['locations'][0])
    self.assertNotIn('exclude_locations', valhalla_route.request((1., 2.), (3., 4.)))

  def test_router_runs_the_script_on_local_tiles(self):
    """phone.ValhallaRouter -> valhalla_route.py in a separate python -> the (stub) valhalla module -> a document."""
    with tempfile.TemporaryDirectory() as tmp:
      tmp = Path(tmp)
      package = stub_valhalla(tmp / 'stub', demo_response())
      config = tmp / 'valhalla' / 'test' / 'valhalla.json'
      config.parent.mkdir(parents=True)
      config.write_text(json.dumps({'mjolnir': {'tile_dir': str(config.parent)}}))
      python = tmp / 'python'  # vh-venv's python, played by this one with the stub on its path (-I would hide it)
      python.write_text(f'#!/bin/sh\nshift\nPYTHONPATH={shlex.quote(str(tmp / "stub"))} exec {shlex.quote(sys.executable)} "$@"\n')
      python.chmod(0o755)
      with mock.patch.object(valhalla_route, 'TP_DATA', tmp), mock.patch.dict(os.environ, {'TP_DATA': str(tmp)}):
        router = phone.ValhallaRouter('test', python=python)
        doc = phone.valhalla_doc(router, DEMO_START, 219., DEMO_END, 'Office', exclude=((32.8, -117.2),), answers=4)
        self.assertEqual(parse(doc).id, doc['id'])
        self.assertEqual((doc['provider'], doc['answers'], doc['destination']['name']), ('valhalla_osrm', 4, 'Office'))
        request = json.loads((package / 'request.json').read_text())
        self.assertEqual(request, valhalla_route.request(DEMO_START, DEMO_END, 219., ((32.8, -117.2),)))
        settings = json.loads((package / 'settings.json').read_text())
        self.assertEqual(settings['logging'], {'type': 'std_err', 'color': False})
        with self.assertRaisesRegex(phone.PhoneError, 'exit 1: valhalla_route: no route: No suitable edges'):
          router(DEMO_START, None, (0., 0.))
        with self.assertRaisesRegex(phone.PhoneError, "no Valhalla tiles for region 'nowhere'"):
          phone.ValhallaRouter('nowhere', python=python)(DEMO_START, None, DEMO_END)
        with self.assertRaisesRegex(phone.PhoneError, 'no routing venv'):
          phone.ValhallaRouter('test', python=tmp / 'absent')(DEMO_START, None, DEMO_END)

  def test_missing_tiles_exit_2(self):
    with tempfile.TemporaryDirectory() as tmp, mock.patch.object(valhalla_route, 'TP_DATA', Path(tmp)), \
         contextlib.redirect_stderr(io.StringIO()) as err:
      self.assertEqual(valhalla_route.main(['--region', 'x', '--origin', '1,2', '--destination', '3,4']), 2)
    self.assertIn("no tiles for region 'x'", err.getvalue())

  @unittest.skipUnless(phone.VH_PYTHON.exists() and valhalla_route.region_config(VH_REGION).is_file(), 'no vh-venv or Indiana tiles')
  def test_real_valhalla_on_local_tiles(self):
    """The real pyvalhalla on this machine's Indiana tiles: its answer parses on the car side as shape 3."""
    doc = phone.valhalla_doc(phone.ValhallaRouter(VH_REGION), VH_ORIGIN, 0., VH_DESTINATION, 'Downtown', exclude=((39.77, -86.155),))
    route = parse(doc)
    self.assertIsInstance(route, RouteDoc)
    self.assertEqual((route.shape, route.provider), ('osrm', 'valhalla_osrm'))
    self.assertGreater(len(route.steps), 2)
    self.assertFalse(any('voiceInstructions' in step for step in doc['osrm']['steps']))
    mini_schema.validate(doc, mini_schema.load('route.v1.json'))


class TestGreen(unittest.TestCase):
  """green.py runs test_runner with SCALE=1 (importing a UI module then opens no raylib window) and min(4, CPUs) workers,
  unless the caller set them, and says which it used. The child is mocked: these tests start no process."""

  def run_green(self, argv: list[str], scale: str | None, cpus: int | None) -> tuple[list[str], dict, str]:
    calls = []

    def run(cmd, **kwargs):
      calls.append((cmd, kwargs['env']))
      return green.subprocess.CompletedProcess(cmd, 0, '==== 3 passed in 0.1s ====\n', '')

    out = io.StringIO()
    with mock.patch.dict(os.environ), mock.patch.object(green.subprocess, 'run', run), \
         mock.patch.object(green.os, 'cpu_count', lambda: cpus), contextlib.redirect_stdout(out):
      os.environ.pop('SCALE', None)
      if scale is not None:
        os.environ['SCALE'] = scale
      self.assertEqual(green.main(argv), 0)
    self.assertEqual(len(calls), 1)
    return calls[0][0], calls[0][1], out.getvalue()

  def jobs(self, cmd: list[str]) -> list[str]:
    """Every -j value test_runner gets, in order (argparse keeps the last)."""
    return [cmd[i + 1] for i, a in enumerate(cmd) if a == '-j']

  def test_defaults_scale_and_jobs_when_the_caller_gave_neither(self):
    cmd, env, out = self.run_green(['some/tests'], scale=None, cpus=18)
    self.assertEqual(env['SCALE'], '1')
    self.assertEqual(cmd[2:], ['-v', '-j', '4', 'some/tests'])
    said = [ln for ln in out.splitlines() if ln.startswith('green: using')]
    self.assertEqual(len(said), 1, out)
    self.assertIn('-j 4 (default', said[0])
    self.assertIn('SCALE=1 (default', said[0])

  def test_default_jobs_never_exceed_the_cpus(self):
    for cpus, want in ((2, '2'), (1, '1'), (None, '1'), (4, '4'), (5, '4')):
      with self.subTest(cpus=cpus):
        cmd, _, _ = self.run_green(['t'], scale=None, cpus=cpus)
        self.assertEqual(self.jobs(cmd), [want])

  def test_keeps_the_callers_jobs_and_scale(self):
    for argv in (['-j', '2', 't'], ['-j2', 't'], ['--jobs', '2', 't'], ['--jobs=2', 't'], ['t', '-j', '2']):
      with self.subTest(argv=argv):
        cmd, env, out = self.run_green(argv, scale='2', cpus=18)
        self.assertEqual(env['SCALE'], '2')
        self.assertEqual(cmd[2:], ['-v', *argv])  # nothing added: the caller's -j is the only one
        self.assertIn('-j 2 (given)', out)
        self.assertIn('SCALE=2 (given)', out)


class TestRerouteFixtureDrives(PhoneCase):
  def test_track_document_answers_a_reroute(self):
    """The reroute fixture is what the car accepts as the answer to its request: parent and answers match."""
    fixes = track_to_doc.load_fixes(DEMO_GPS)
    start = fixes[np.searchsorted(fixes[:, 0], DEPARTURE_S)]
    car: Car = self.car
    car.phone(phone.LocalLink()).send(load(DEMO_OSM))
    car.h.speed = 10.
    car.h.fix = (float(start[1]), float(start[2]), 10., float(start[4]), 1.)
    car.h.drive(0.5)
    h = car.h
    h.navd.link.request_reroute('missedTurn', h.navd._context(h.t, True))
    car.advance(0.)
    seq = car.h.status['request']['seq']
    doc = track_to_doc.build(fixes, DEPARTURE_S, parent='fixture-demo-osm', answers=seq)
    status = car.phone(phone.LocalLink()).send(doc)
    self.assertEqual((status['route']['id'], status['route']['state'], status['route']['answers']), (doc['id'], 'active', seq))
    self.assertEqual(Params().get(ROUTE_KEY)['id'], doc['id'])


if __name__ == '__main__':
  unittest.main()
