"""WP12: google_fixture.py's guards, key handling and converter. No test reaches the network or the Keychain: every test runs
with urlopen, socket connects and subprocess.run replaced, and google_fixture.post replaced by a fake or a tripwire."""
import contextlib
import datetime
import io
import json
import os
import re
import socket
import subprocess
import tempfile
import threading
import traceback
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest import mock

from openpilot.tools.turnpilot import check_fixture
from openpilot.tools.turnpilot import google_fixture as gf
from openpilot.turnpilot.nav import providers
from openpilot.turnpilot.nav.adapters import encode_polyline
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.route_doc import RouteDoc, parse
from openpilot.turnpilot.nav.tests import mini_schema
from openpilot.turnpilot.nav.tests.test_route_doc import DEMO_OSM, FIXTURES, load

REPO = Path(__file__).resolve().parents[4]
REAL_POST = gf.post  # before any test replaces it
DEMO_GPS = FIXTURES / 'demo_gps.json'
FAKE_KEY = 'fake-maps-key-for-tests_0123456789'  # the Keychain item's format, not a real key's shape
PLAN_FIELD_MASK = ','.join(['routes.distanceMeters', 'routes.duration', 'routes.legs.endLocation', 'routes.legs.steps.distanceMeters',
                            'routes.legs.steps.staticDuration', 'routes.legs.steps.polyline', 'routes.legs.steps.navigationInstruction',
                            'routes.legs.steps.startLocation', 'routes.legs.steps.endLocation'])

# (maneuver, instruction) for each step of the demo route, as Google words them
DEMO_CUES = [('DEPART', 'Head southwest on Arista St'), ('RAMP_RIGHT', 'Turn right onto the I-5 N ramp'), ('MERGE', 'Merge onto I-5 N'),
             ('RAMP_RIGHT', 'Take exit 28B toward La Jolla Village Dr'), ('TURN_RIGHT', 'Turn right onto La Jolla Village Dr'),
             ('TURN_LEFT', 'Turn left onto Executive Way\nDestination will be on the left')]


def google_response(echo: str = '') -> dict:
  """A computeRoutes response for the demo route, in the plan's field mask, built from the OSM fixture's geometry."""
  steps = []
  for (maneuver, text), step in zip(DEMO_CUES, load(DEMO_OSM)['osrm']['steps'][:-1], strict=True):
    points = [(lat, lon) for lon, lat in step['geometry']['coordinates']]
    steps.append({'distanceMeters': round(step['distance']), 'staticDuration': f"{round(step['duration'])}s",
                  'polyline': {'encodedPolyline': encode_polyline(points, 5)},
                  'startLocation': {'latLng': {'latitude': points[0][0], 'longitude': points[0][1]}},
                  'endLocation': {'latLng': {'latitude': points[-1][0], 'longitude': points[-1][1]}},
                  'navigationInstruction': {'maneuver': maneuver, 'instructions': text + echo}})
  end = {'latLng': {'latitude': gf.DEMO_DESTINATION[0], 'longitude': gf.DEMO_DESTINATION[1]}}
  return {'routes': [{'distanceMeters': 16989, 'duration': '1040s', 'legs': [{'steps': steps, 'endLocation': end}]}]}


def keychain(key: str = FAKE_KEY):
  """subprocess.run as `security find-generic-password -w` answers with the fake key."""
  def run(argv, **kwargs):
    assert argv == ['security', 'find-generic-password', '-s', 'comma-maps-api-key', '-w'], argv
    return subprocess.CompletedProcess(argv, 0, (key + '\n').encode(), b'')
  return mock.Mock(side_effect=run)


class FakePost:
  def __init__(self, status: int = 200, body: bytes | None = None, error: Exception | None = None) -> None:
    self.status, self.error = status, error
    self.body = body if body is not None else json.dumps(google_response()).encode()
    self.calls: list[tuple] = []

  def __call__(self, url, data, headers, timeout):
    self.calls.append((url, json.loads(data), dict(headers), timeout))
    if self.error is not None:
      raise self.error
    return self.status, self.body


class GoogleFixtureCase(unittest.TestCase):
  def setUp(self):
    self.dir = Path(self.enterContext(tempfile.TemporaryDirectory()))
    tripwire = AssertionError('a test reached the network')
    self.enterContext(mock.patch.object(urllib.request, 'urlopen', side_effect=tripwire))
    self.enterContext(mock.patch.object(socket.socket, 'connect', side_effect=tripwire))
    self.security = self.enterContext(mock.patch.object(gf.subprocess, 'run', side_effect=AssertionError('a test ran a command')))
    self.post = self.enterContext(mock.patch.object(gf, 'post', side_effect=AssertionError('a test sent a request')))

  def main(self, *argv: str) -> tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
      code = gf.main(list(argv), self.dir)
    return code, out.getvalue(), err.getvalue()

  def write_ledger(self, count: int) -> None:
    (self.dir / gf.LEDGER).write_text(json.dumps({'requests': [{'name': f'old{i}', 'status': 'ok'} for i in range(count)]}))

  def write_fixture(self, name: str, expires: datetime.datetime) -> None:
    (self.dir / f'{name}.json').write_text(json.dumps({'name': name, 'expires_ms': gf.ms(expires), 'raw': {}, 'doc': None}))

  def assertRefused(self, *argv: str, cause: str) -> None:
    self.security.reset_mock()
    self.post.reset_mock()
    code, out, err = self.main(*argv)
    self.assertEqual(code, 2, out + err)
    self.assertRegex(err, cause)
    self.security.assert_not_called()  # refused before the Keychain
    self.post.assert_not_called()  # and before the network


class TestGuards(GoogleFixtureCase):
  def test_google_fixture_needs_confirm(self):
    self.assertRefused('fetch', 'demo_main', cause='without --confirm demo_main')
    self.assertRefused('fetch', 'demo_main', '--confirm', 'demo_mian', cause='does not match')
    self.assertEqual(list(self.dir.iterdir()), [])  # refused before the ledger lock: nothing written, not even the lock

    self.write_fixture('demo_main', gf.now() + datetime.timedelta(days=1))
    self.assertRefused('fetch', 'demo_main', '--confirm', 'demo_main', cause='has not expired')

    self.write_ledger(3)
    self.assertRefused('fetch', 'other', '--confirm', 'other', cause='already holds 3 of 3 requests')
    self.assertEqual(len(json.loads((self.dir / gf.LEDGER).read_text())['requests']), 3)  # a refusal adds nothing

  def test_bad_names_and_ledgers_are_refused(self):
    self.assertRefused('fetch', '../escape', '--confirm', '../escape', cause='use lowercase')
    self.assertRefused('fetch', 'ledger', '--confirm', 'ledger', cause='not the ledger')
    (self.dir / gf.LEDGER).write_text('{not json')
    self.assertRefused('fetch', 'demo_main', '--confirm', 'demo_main', cause='unreadable')
    (self.dir / 'broken.json').write_text('{')
    self.assertRefused('fetch', 'broken', '--confirm', 'broken', cause='exists and is unreadable')

  def test_ledger_is_written_before_the_request(self):
    self.write_fixture('demo_main', gf.now() - datetime.timedelta(days=1))  # expired: a new fetch is allowed
    self.write_ledger(2)
    self.security.side_effect = keychain()

    def post(url, data, headers, timeout):
      entries = json.loads((self.dir / gf.LEDGER).read_text())['requests']
      self.assertEqual((len(entries), entries[-1]['name'], entries[-1]['status']), (3, 'demo_main', 'sending'))
      raise TimeoutError('timed out')

    self.post.side_effect = post
    code, _, err = self.main('fetch', 'demo_main', '--confirm', 'demo_main')
    self.assertEqual(code, 1)
    self.assertIn('the request failed: TimeoutError: timed out', err)
    self.assertEqual(self.post.call_count, 1)  # no retry
    entry = json.loads((self.dir / gf.LEDGER).read_text())['requests'][-1]
    self.assertTrue(entry['status'].startswith('failed'))
    self.assertRefused('fetch', 'another', '--confirm', 'another', cause='3 of 3')  # a failed request still counts

  def test_keychain_failure_is_loud_and_quiet(self):
    self.security.side_effect = lambda argv, **kw: subprocess.CompletedProcess(argv, 44, b'', b'could not be found')
    code, _, err = self.main('fetch', 'demo_main', '--confirm', 'demo_main')
    self.assertEqual(code, 2)
    self.assertIn('comma-maps-api-key is not readable (security exit 44)', err)
    self.security.side_effect = keychain('not a key!')
    code, _, err = self.main('fetch', 'demo_main', '--confirm', 'demo_main')
    self.assertEqual(code, 2)
    self.assertNotIn('not a key', err)
    self.post.assert_not_called()


class TestKey(GoogleFixtureCase):
  def leaks(self, error: BaseException | None = None) -> list[str]:
    """Every place the fake key shows up: files under the fixture directory, and the error with its whole chain."""
    found = [str(p) for p in self.dir.rglob('*') if p.is_file() and FAKE_KEY in p.read_text(errors='replace')]
    if error is not None and FAKE_KEY in ''.join(traceback.format_exception(error)):
      found.append('exception')
    return found

  def fetch(self, post: FakePost) -> tuple[BaseException | None, str]:
    self.security.side_effect = keychain()
    self.post.side_effect = post
    out = io.StringIO()
    error = None
    try:
      with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
        gf.fetch('demo_main', 'demo_main', self.dir, out=out)
    except Exception as e:
      error = e
    self.assertEqual(len(post.calls), 1)
    return error, out.getvalue()

  def test_key_never_leaks(self):
    cases = {
      'network error naming the key': FakePost(error=OSError(f'connection reset (key={FAKE_KEY})')),
      'HTTP error echoing the key': FakePost(400, json.dumps({'error': {'message': f'API key {FAKE_KEY} not valid'}}).encode()),
      'non-JSON reply echoing the key': FakePost(200, f'<html>{FAKE_KEY}</html>'.encode()),
      'response echoing the key': FakePost(200, json.dumps(google_response(echo=f' {FAKE_KEY}')).encode()),
    }
    for name, post in cases.items():
      with self.subTest(name), tempfile.TemporaryDirectory() as tmp:
        self.dir = Path(tmp)
        error, output = self.fetch(post)
        self.assertNotIn(FAKE_KEY, output)
        self.assertEqual(self.leaks(error), [])
        self.assertEqual(post.calls[0][2]['X-Goog-Api-Key'], FAKE_KEY)  # it did go in the header
        _, out, err = self.main('fetch', 'again', '--confirm', 'again')
        self.assertNotIn(FAKE_KEY, out + err)
        self.assertEqual(self.leaks(), [])

  def test_one_request_to_the_plan(self):
    post = FakePost()
    error, output = self.fetch(post)
    self.assertIsNone(error, output)
    (url, body, headers, timeout), = post.calls
    self.assertEqual(timeout, gf.TIMEOUT_S)
    self.assertEqual(url, 'https://routes.googleapis.com/directions/v2:computeRoutes')
    self.assertEqual(headers['X-Goog-FieldMask'], PLAN_FIELD_MASK)
    self.assertEqual((body['routingPreference'], body['polylineQuality'], body['travelMode']), ('TRAFFIC_UNAWARE', 'HIGH_QUALITY', 'DRIVE'))
    self.assertNotIn('heading', json.dumps(body))  # a heading leaves the Essentials SKU
    self.assertFalse(body['computeAlternativeRoutes'])
    self.assertEqual(body['origin']['location']['latLng'], {'latitude': gf.DEMO_ORIGIN[0], 'longitude': gf.DEMO_ORIGIN[1]})

    record = json.loads((self.dir / 'demo_main.json').read_text())
    self.assertEqual(record['raw'], google_response())
    self.assertEqual(record['expires_ms'] - record['created_ms'], 30 * 24 * 3600 * 1000)
    doc = record['doc']
    self.assertEqual((doc['provider'], doc['id']), ('fixture_google', 'fixture-google-demo_main'))
    ledger = json.loads((self.dir / gf.LEDGER).read_text())['requests']
    self.assertEqual([(e['name'], e['status']) for e in ledger], [('demo_main', 'ok')])
    self.assertNotIn('X-Goog-Api-Key', json.dumps(ledger))

  def test_fallback_is_a_loud_error(self):
    response = {**google_response(), 'fallbackInfo': {'routingMode': 'FALLBACK_TRAFFIC_UNAWARE', 'reason': 'SERVER_ERROR'}}
    error, _ = self.fetch(FakePost(200, json.dumps(response).encode()))
    self.assertIsInstance(error, gf.FetchError)
    self.assertIn('fallbackInfo', str(error))
    record = json.loads((self.dir / 'demo_main.json').read_text())
    self.assertEqual((record['doc'], record['error']), (None, 'fallbackInfo'))  # the paid response is kept, never used
    with self.assertRaisesRegex(gf.ConvertError, 'downgraded'):
      gf.convert_saved(self.dir / 'demo_main.json')


class TestConcurrency(GoogleFixtureCase):
  """NAV-11: two fetches at once (two shells, or a script that loops). The ledger lock is held from the fixture and ledger
  checks until a fetch has written its ledger entries and its fixture, so a second fetch reads the ledger only after the
  first: the cap holds, no ledger entry is lost, a name is fetched once, and a refusal still comes before the Keychain."""

  def setUp(self):
    super().setUp()
    self.results: dict[str, object] = {}
    self.threads: list[threading.Thread] = []
    self.release = threading.Event()
    self.addCleanup(self.join)

  def join(self) -> None:
    self.release.set()  # never leave a parked fetch behind a failed assertion
    for thread in self.threads:
      thread.join(10)
      self.assertFalse(thread.is_alive(), thread.name)

  def start(self, label: str, name: str) -> threading.Thread:
    def run() -> None:
      try:
        self.results[label] = gf.fetch(name, name, self.dir, out=io.StringIO())
      except Exception as e:
        self.results[label] = e
    thread = threading.Thread(target=run, name=label)
    self.threads.append(thread)
    thread.start()
    return thread

  def park_first(self, answer):
    """A side effect that runs `answer`, but parks the first call until self.release. Returns (side effect, parked, callers)."""
    parked, callers = threading.Event(), []
    def call(*args, **kwargs):
      callers.append(threading.current_thread().name)
      if len(callers) == 1:
        parked.set()
        self.release.wait(10)
      return answer(*args, **kwargs)
    return call, parked, callers

  def ledger(self) -> list[tuple[str, str]]:
    return [(e['name'], e['status']) for e in json.loads((self.dir / gf.LEDGER).read_text())['requests']]

  def assert_no_temp_files(self) -> None:
    self.assertEqual([p.name for p in self.dir.iterdir() if p.name.endswith('.tmp')], [])

  def test_cap_holds(self):
    self.write_ledger(2)
    self.post.side_effect = FakePost()
    self.security.side_effect, parked, readers = self.park_first(keychain())
    a = self.start('a', 'race_a')
    self.assertTrue(parked.wait(5))  # a passed every guard and waits on the Keychain (a prompt can take seconds)
    b = self.start('b', 'race_b')
    b.join(0.5)
    self.assertEqual(readers, ['a'])  # b waits on the ledger lock, before the Keychain
    self.release.set()
    a.join(10)
    b.join(10)
    self.assertEqual(self.results['a']['name'], 'race_a')
    self.assertIsInstance(self.results['b'], gf.Refused)
    self.assertIn('already holds 3 of 3 requests', str(self.results['b']))
    self.assertEqual((readers, self.post.call_count), (['a'], 1))  # the refusal still came before the Keychain
    self.assertEqual(self.ledger(), [('old0', 'ok'), ('old1', 'ok'), ('race_a', 'ok')])
    self.assert_no_temp_files()

  def test_no_ledger_entry_lost(self):
    self.write_ledger(1)
    self.security.side_effect = keychain()
    self.post.side_effect, parked, senders = self.park_first(FakePost())
    a = self.start('a', 'race_a')
    self.assertTrue(parked.wait(5))  # a's request is out, its ledger entry 'sending'
    b = self.start('b', 'race_b')
    b.join(0.5)
    self.release.set()
    a.join(10)
    b.join(10)
    self.assertEqual((self.results['a']['name'], self.results['b']['name']), ('race_a', 'race_b'))
    self.assertEqual(senders, ['a', 'b'])
    self.assertEqual(self.ledger(), [('old0', 'ok'), ('race_a', 'ok'), ('race_b', 'ok')])
    self.assert_no_temp_files()

  def test_same_name_fetched_once(self):
    self.post.side_effect = FakePost()
    self.security.side_effect, parked, readers = self.park_first(keychain())
    self.start('a', 'demo_main')
    self.assertTrue(parked.wait(5))
    self.start('b', 'demo_main')
    self.join()
    self.assertEqual(self.results['a']['name'], 'demo_main')
    self.assertIsInstance(self.results['b'], gf.Refused)
    self.assertIn('has not expired', str(self.results['b']))
    self.assertEqual((readers, self.post.call_count), (['a'], 1))
    self.assertEqual(self.ledger(), [('demo_main', 'ok')])

  def test_writers_never_share_a_temp_file(self):
    path = self.dir / gf.LEDGER
    both_written = threading.Barrier(2, timeout=5)
    real_replace = os.replace
    errors = []

    def replace(src, dst):
      both_written.wait()  # each writer has written its temp file before either renames it
      real_replace(src, dst)

    def write(i: int) -> None:
      try:
        gf.write_json(path, {'requests': [{'name': f'w{i}'}]})
      except Exception as e:
        errors.append(e)

    with mock.patch.object(gf.os, 'replace', replace):
      threads = [threading.Thread(target=write, args=(i,)) for i in range(2)]
      for thread in threads:
        thread.start()
      for thread in threads:
        thread.join(10)
    self.assertEqual(errors, [])
    self.assertIn(json.loads(path.read_text())['requests'][0]['name'], ('w0', 'w1'))
    self.assert_no_temp_files()


class FakeReply:
  status = 200

  def __enter__(self):
    return self

  def __exit__(self, *exc) -> None:
    pass

  def read(self) -> bytes:
    return b'{"routes": []}'


class TestPost(unittest.TestCase):
  """The one function that touches the network, with urlopen replaced."""

  def test_post_sends_one_request(self):
    with mock.patch.object(urllib.request, 'urlopen', return_value=FakeReply()) as urlopen:
      result = REAL_POST(gf.ENDPOINT, b'{"x": 1}', {'X-Goog-Api-Key': FAKE_KEY, 'X-Goog-FieldMask': gf.FIELD_MASK}, gf.TIMEOUT_S)
    self.assertEqual(result, (200, b'{"routes": []}'))
    (request,), kwargs = urlopen.call_args
    self.assertEqual(urlopen.call_count, 1)
    self.assertEqual((request.full_url, request.get_method(), request.data, kwargs), (gf.ENDPOINT, 'POST', b'{"x": 1}', {'timeout': gf.TIMEOUT_S}))
    self.assertEqual(request.get_header('X-goog-api-key'), FAKE_KEY)
    self.assertEqual(request.get_header('X-goog-fieldmask'), gf.FIELD_MASK)

  def test_http_error_is_a_status(self):
    error = urllib.error.HTTPError(gf.ENDPOINT, 403, 'Forbidden', {}, io.BytesIO(b'{"error": "denied"}'))
    with mock.patch.object(urllib.request, 'urlopen', side_effect=error):
      self.assertEqual(REAL_POST(gf.ENDPOINT, b'{}', {}, 1.), (403, b'{"error": "denied"}'))


class TestConvert(unittest.TestCase):
  def test_converted_demo_parses_and_follows_the_drive(self):
    doc = gf.convert(google_response(), 'demo', gf.DEMO_ORIGIN, gf.DEMO_DESTINATION)
    mini_schema.validate(doc, mini_schema.load('route.v1.json'))
    route = parse(doc)
    self.assertIsInstance(route, RouteDoc)
    self.assertEqual((route.provider, route.shape), ('fixture_google', 'v1'))
    self.assertFalse(providers.executable(route.provider))  # D1: parsed and classified, never driven
    steps = doc['route']['steps']
    self.assertEqual([s['turn'] for s in steps], ['Ahead', 'Right', 'Ahead', 'Right', 'Right', 'Left'])
    self.assertEqual([s['road'] for s in steps], ['Arista St', 'I-5 N ramp', 'I-5 N', 'La Jolla Village Dr', 'La Jolla Village Dr',
                                                  'Executive Way'])
    self.assertEqual(steps[-1]['spoken'], 'Turn left onto Executive Way')
    self.assertEqual((steps[0]['seconds'], steps[0]['meters'], steps[0]['maneuver']), (11., 58, 'DEPART'))
    kinds = [(m.kind, m.side) for m in derive(route) if m.kind not in ('none', 'arrive')]
    self.assertEqual(kinds, [(m.kind, m.side) for m in derive(parse(load(DEMO_OSM))) if m.kind not in ('none', 'arrive')])

    with tempfile.TemporaryDirectory() as tmp:
      path = Path(tmp) / 'demo.json'
      now = gf.now()
      path.write_text(json.dumps({'name': 'demo', 'expires': 'later', 'created_ms': gf.ms(now), 'expires_ms': gf.ms(now) + 1000,
                                  'request': {'body': gf.request_body()}, 'raw': google_response(), 'doc': None}))
      record = gf.convert_saved(path)
      self.assertEqual(record['doc'], doc)
      out = io.StringIO()
      self.assertTrue(check_fixture.check(path, check_fixture.load_fixes(DEMO_GPS), at_ms=gf.ms(now), out=out), out.getvalue())
      self.assertIn('held, never driven', out.getvalue())
      self.assertFalse(check_fixture.check(path, None, at_ms=gf.ms(now) + 1000, out=io.StringIO()))  # expired

  def test_converter_refuses_bad_responses(self):
    for raw, cause in (({}, 'no route'), ({'routes': [{'duration': '1s', 'legs': [{'steps': []}]}]}, 'no steps'),
                       ({'routes': [{'legs': [{'steps': [{'polyline': {}}]}]}]}, 'no encoded polyline')):
      with self.subTest(cause), self.assertRaisesRegex(gf.ConvertError, cause):
        gf.convert(raw, 'x', gf.DEMO_ORIGIN, gf.DEMO_DESTINATION)

  def test_demo_endpoints_are_the_demo_route(self):
    demo = load(DEMO_OSM)
    self.assertEqual(gf.DEMO_ORIGIN, (demo['origin']['lat'], demo['origin']['lon']))
    self.assertEqual(gf.DEMO_DESTINATION, (demo['destination']['lat'], demo['destination']['lon']))


class TestIsolation(unittest.TestCase):
  def test_nothing_under_turnpilot_imports_google_fixture(self):
    pattern = re.compile(r'^\s*(from|import)\s.*google_fixture|import_module\(.*google_fixture|__import__\(.*google_fixture', re.M)
    found = [str(p.relative_to(REPO)) for p in (REPO / 'openpilot' / 'turnpilot').rglob('*.py') if pattern.search(p.read_text())]
    self.assertEqual(found, [])


if __name__ == '__main__':
  unittest.main()
