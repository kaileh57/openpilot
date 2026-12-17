"""WP6: the phone link (link.py) on a fake clock and a dict-backed Params (plan 3.4, 3.6, 2.3)."""
import copy
import json
import unittest
from unittest.mock import patch

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.sunnylink.athena.params_guard import BLOCKED_PARAMS
from openpilot.sunnypilot.system.ble.rpc import Rpc
from openpilot.turnpilot.nav.link import (DESTINATION_KEY, EXPIRY_S, REJECT_SHOW_S, REROUTE_TIMEOUT_S, ROUTE_KEY, ROUTE_PROMPT_S,
                                          STATUS_KEY, STATUS_REFRESH_S, Context, Link, describe, phone_presence, prepare)
from openpilot.turnpilot.nav.outputs import Alert, Guidance, Reroute
from openpilot.turnpilot.nav.position import LATERAL, LOST, OK, Progress
from openpilot.turnpilot.nav.route_doc import NOT_PARENT, PROVIDER, Pose, Reject
from openpilot.turnpilot.nav.tests import mini_schema
from openpilot.turnpilot.nav.tests.test_route_doc import METERS_PER_DEGREE, ORIGIN, app_doc, gz

STATUS_SCHEMA = mini_schema.load('status.v1.json')
LEGS_RIGHT = [(0, 300), (90, 300), (0, 300)]
LEGS_LEFT = [(0, 300), (270, 300), (0, 300)]
TERMINAL = ('done', 'skipped', 'missed', 'manual')


class FakeParams:
  def __init__(self) -> None:
    self.store: dict = {}
    self.writes: list[str] = []

  def get(self, key):
    return copy.deepcopy(self.store.get(key))

  def put(self, key, value, block=False):
    self.store[key] = copy.deepcopy(value)
    self.writes.append(key)

  def remove(self, key):
    self.store.pop(key, None)


def route(route_id: str, legs=None, turns=None, **envelope) -> dict:
  turns = turns or (['Ahead', 'Left', 'Right'] if legs is LEGS_LEFT else None)
  return app_doc(legs or LEGS_RIGHT, turns, id=route_id, **envelope)


def progress(s: float = 0., gps: str = OK, off_route: str | None = None) -> Progress:
  return Progress(s, 3., 0., 0., gps, gps == OK, off_route)


def raw(doc: dict) -> bytes:
  """A document as navd hands it to prepare(): the route param's bytes."""
  return json.dumps(doc).encode()


NEAR = Pose(*ORIGIN, 0., 10.)  # at the start of every test route, heading along it
FAR = Pose(ORIGIN[0] - 5000. / METERS_PER_DEGREE, ORIGIN[1], 0., 0.)  # 5 km south of it, parked


class LinkCase(unittest.TestCase):
  def setUp(self):
    self.params = FakeParams()
    self.link = Link(self.params, 'boot-1')
    self.now = 100.
    self.onroad = True
    self.odometer = 0.
    self.pose: Pose | None = NEAR
    self.progress: Progress | None = progress()
    self.events: list[tuple[str, dict]] = []
    self.enterContext(patch('openpilot.turnpilot.nav.link.cloudlog.event', lambda name, **kw: self.events.append((name, kw))))

  def ctx(self) -> Context:
    return Context(self.now, self.onroad, self.pose, 3., self.progress if self.onroad else None, self.odometer)

  def offer(self, doc: dict) -> bool:
    return self.link.offer(prepare(raw(doc)), self.ctx())  # as navd offers: the route param's bytes, parsed without a pose

  def tick(self, guidance: Guidance | None = None, seconds: float = 0.05) -> None:
    self.now += seconds
    ctx = self.ctx()
    self.link.update(ctx, guidance or Guidance())
    self.link.write_status(ctx, guidance or Guidance())
    mini_schema.validate(self.link.status.last, STATUS_SCHEMA)

  def alerts(self) -> list[Alert]:
    return self.link.take_alerts()

  def texts(self) -> list[str]:
    return [a.text1 for a in self.alerts()]

  def accept(self, route_id: str = 'A', **envelope) -> None:
    self.offer(route(route_id, **envelope))
    self.tick()
    self.assertEqual(self.link.current_id, route_id)
    self.alerts()

  def status_route(self) -> dict:
    return self.link.status.last['route']


class TestPhone(LinkCase):
  def test_ble_presence_is_a_session_count(self):
    hello = {'link': 'ble', 'ver': '1.0'}
    self.assertEqual(phone_presence(hello, {'enabled': True, 'connected': 0}), ('lost', 'ble'))
    self.assertEqual(phone_presence(hello, {'enabled': True, 'connected': 1}), ('ok', 'ble'))
    self.assertEqual(phone_presence(hello, {'enabled': True, 'connected': 3}), ('ok', 'ble'))
    self.assertEqual(phone_presence(hello, None), ('unknown', 'ble'))
    self.assertEqual(phone_presence({'link': 'sunnylink'}, {'connected': 0}), ('unknown', 'sunnylink'))
    self.assertEqual(phone_presence(None, {'connected': 2}), ('unknown', None))

  def test_lost_phone_alerts_once_and_reports(self):
    self.accept()
    hello = {'link': 'ble', 'ver': '1.0'}
    self.link.poll(self.ctx(), {'TurnPilotPhone': hello, 'SunnylinkLocalBluetoothStatus': {'connected': 1}})
    self.tick()
    self.assertEqual(self.link.status.last['phone'], {'state': 'ok', 'link': 'ble'})
    for _ in range(2):
      self.link.poll(self.ctx(), {'TurnPilotPhone': hello, 'SunnylinkLocalBluetoothStatus': {'connected': 0}})
    self.tick()
    self.assertEqual(self.texts(), ['Phone disconnected: route continues, no reroutes'])
    self.assertEqual(self.link.status.last['phone'], {'state': 'lost', 'link': 'ble'})
    self.assertEqual(self.link.current_id, 'A')  # the route continues


class TestReroute(LinkCase):
  def test_reroute_answered(self):
    self.accept()
    self.link.request_reroute('offRoute', self.ctx())
    self.tick()
    request = self.link.status.last['request']
    self.assertEqual((request['seq'], request['kind'], request['reason']), (1, 'reroute', 'offRoute'))
    self.assertEqual(request['pose']['lat'], ORIGIN[0])
    self.assertEqual(self.status_route()['state'], 'rerouting')
    self.assertEqual(self.texts(), ['Rerouting'])
    self.offer(route('B', answers=1))
    self.tick()
    self.assertEqual((self.link.current_id, self.link.state, self.link.request), ('B', 'active', None))
    self.assertIsNone(self.link.status.last['request'])

  def test_stale_answer_rejected(self):
    self.accept()
    self.link.request_reroute('offRoute', self.ctx())
    self.link.request_reroute('offRoute', self.ctx())  # a second request supersedes the first
    self.alerts()
    self.offer(route('B', answers=1))
    self.tick()
    self.assertEqual(self.status_route()['state'], 'rejected')
    self.assertEqual(self.status_route()['reason'], 'stale')
    self.assertEqual([a.event for a in self.alerts()], ['tpNavSkip'])
    self.assertEqual(self.link.request.seq, 2)  # still open
    self.offer(route('C', answers=2))
    self.tick()
    self.assertEqual(self.link.current_id, 'C')

  def test_answer_without_request_is_stale(self):
    self.accept()
    self.offer(route('B', answers=5, parent='A'))
    self.tick()
    self.assertEqual((self.link.current_id, self.status_route()['reason']), ('A', 'stale'))

  def test_timeout_then_late_answer_resumes(self):
    self.accept()
    self.link.request_reroute('missedTurn', self.ctx())
    self.alerts()
    self.tick(seconds=REROUTE_TIMEOUT_S - 0.1)
    self.assertEqual(self.link.state, 'rerouting')
    self.tick(seconds=0.2)
    self.assertEqual((self.link.state, self.link.reason), ('suspended', 'noNewRoute'))
    self.assertEqual(self.alerts(), [Alert('tpNavHandback', 'No new route')])
    self.tick(seconds=30.)
    self.assertEqual(self.alerts(), [])  # one handback
    self.offer(route('B', answers=1))
    self.tick()
    self.assertEqual((self.link.current_id, self.link.state), ('B', 'active'))
    self.assertEqual(self.texts(), ['Navigation resumed'])

  def test_answer_deferred_behind_a_turn_never_times_out(self):
    """K8: the phone answered within 15 s, but the answer waits behind a committed turn (or navd's wind-down) past the
    request's 15 s: no "No new route" handback, the link stays rerouting rather than executing the abandoned route, and the
    answer applies when the turn ends, as an answer, not as a late one."""
    for phone_lost in (False, True):
      with self.subTest(phone_lost=phone_lost):
        self.setUp()
        self.accept()
        if phone_lost:
          self.link.poll(self.ctx(), {'TurnPilotPhone': {'link': 'ble'}, 'SunnylinkLocalBluetoothStatus': {'connected': 0}})
        self.link.request_reroute('skippedTurn', self.ctx())
        self.alerts()
        winding = Guidance(committed=True, phase='committed')
        self.tick(winding, seconds=2.)
        self.offer(route('B', answers=1, parent='A'))
        for _ in range(round(2 * REROUTE_TIMEOUT_S)):
          self.tick(winding, seconds=1.)
          self.assertEqual((self.link.state, self.link.current_id, self.link.request.timed_out), ('rerouting', 'A', False))
          self.assertEqual(self.status_route()['state'], 'rerouting')
        self.assertEqual(self.alerts(), [])
        self.tick()
        self.assertEqual((self.link.current_id, self.link.state, self.link.request), ('B', 'active', None))
        self.assertEqual(self.texts(), ['Route accepted'])

  def test_abandoned_route_raises_nothing_while_an_answer_waits(self):
    """K8: guidance computed on the abandoned route (its wind-down) can neither discard the waiting answer with a second
    reroute nor time the request out."""
    self.accept()
    self.link.request_reroute('missedTurn', self.ctx())
    self.tick(Guidance(committed=True, phase='committed'))
    self.offer(route('B', answers=1, parent='A'))
    self.tick(Guidance(committed=True, phase='committed', reroute=Reroute('missedTurn', avoid=2)))
    self.assertEqual((self.link.request_seq, self.link.state, self.link.deferred[0]), (1, 'rerouting', 'route'))
    self.tick()
    self.assertEqual((self.link.current_id, self.link.state), ('B', 'active'))

  def test_late_answer_deferred_then_resumes(self):
    """An answer that arrives after the timeout and then waits behind a wind-down still resumes when it is released."""
    self.accept()
    self.link.request_reroute('missedTurn', self.ctx())
    self.tick(seconds=REROUTE_TIMEOUT_S + 0.1)
    self.assertEqual(self.texts(), ['Rerouting', 'No new route'])
    self.tick(Guidance(committed=True, phase='committed'))
    self.offer(route('B', answers=1))
    self.tick(Guidance(committed=True, phase='committed'), seconds=5.)
    self.assertEqual((self.link.state, self.link.reason), ('suspended', 'noNewRoute'))
    self.tick()
    self.assertEqual((self.link.current_id, self.link.state, self.texts()), ('B', 'active', ['Navigation resumed']))

  def test_timeout_with_phone_lost_ends_with_cause(self):
    self.accept()
    self.link.poll(self.ctx(), {'TurnPilotPhone': {'link': 'ble'}, 'SunnylinkLocalBluetoothStatus': {'connected': 0}})
    self.link.request_reroute('offRoute', self.ctx())
    self.alerts()
    self.tick(seconds=REROUTE_TIMEOUT_S + 0.1)
    self.assertEqual((self.link.state, self.link.reason), ('suspended', 'phoneLost'))
    self.assertEqual(self.texts(), ['Navigation ended: phone not connected'])

  def test_executor_reroute_abandons_and_names_the_maneuver(self):
    self.accept()
    self.tick(Guidance(reroute=Reroute('skippedTurn', avoid=1)))
    avoid = self.link.status.last['request']['avoid']
    self.assertEqual((avoid['step'], avoid['kind'], avoid['side']), (1, 'turn', 'right'))
    self.offer(route('A', seq=2, answers=1))  # the abandoned id again
    self.tick()
    self.assertEqual((self.status_route()['state'], self.status_route()['reason']), ('rejected', 'abandoned'))

  def test_off_route_requests_reroute(self):
    self.accept()
    self.progress = progress(100., off_route=LATERAL)
    self.tick()
    self.assertEqual((self.link.state, self.link.reason), ('rerouting', 'offRoute'))
    self.assertIn('A', self.link.abandoned)

  def test_gps_lost_hands_back_and_resumes(self):
    self.accept()
    self.progress = progress(100., gps=LOST)
    self.tick()
    self.assertEqual((self.link.state, self.link.reason), ('suspended', 'gpsLost'))
    self.assertEqual(self.alerts(), [Alert('tpNavHandback', 'Navigation ended: GPS lost')])
    self.progress = progress(120.)
    self.tick()
    self.assertEqual((self.link.state, self.texts()), ('active', ['Navigation resumed']))


class TestReplacement(LinkCase):
  def test_onroad_replacement_needs_parent_or_answer(self):
    self.accept()
    for parent in (None, 'other'):
      envelope = {} if parent is None else {'parent': parent}
      self.offer(route('B', **envelope))
      self.tick()
      self.assertEqual((self.link.current_id, self.status_route()['reason']), ('A', 'notParent'))
      self.assertEqual(self.alerts(), [Alert('tpNavSkip', Reject(NOT_PARENT).text)])
    self.offer(route('B', parent='A'))
    self.tick()
    self.assertEqual(self.link.current_id, 'B')

  def test_offroad_replacement_needs_no_parent(self):
    self.onroad = False
    self.accept()
    self.accept('B')

  def test_changed_next_maneuver_chimes_and_logs_link(self):
    self.params.store['TurnPilotPhone'] = {'link': 'ble', 'ver': '2.1'}
    self.link.poll(self.ctx(), {'TurnPilotPhone': {'link': 'ble', 'ver': '2.1'}})
    self.accept()
    self.offer(route('B', legs=LEGS_LEFT, parent='A'))
    self.tick()
    self.assertEqual(self.alerts(), [Alert('tpNavPrompt', 'New route: Turn left: Road 1')])
    accepted = [kw for name, kw in self.events if name == 'turnpilot.route_accepted' and kw['route_id'] == 'B']
    self.assertEqual((accepted[0]['phone_link'], accepted[0]['phone_ver']), ('ble', '2.1'))

  def test_same_next_maneuver_is_quiet(self):
    self.accept()
    self.offer(route('B', parent='A'))
    self.tick()
    self.assertEqual(self.alerts(), [Alert('tpNavInfo', 'Route accepted')])

  def test_deferred_during_commit_released_at_terminal_phase(self):
    for phase in TERMINAL:
      with self.subTest(phase=phase):
        self.setUp()
        self.accept()
        self.tick(Guidance(committed=True, phase='committed'))
        self.offer(route('B', legs=LEGS_LEFT, parent='A'))
        for committed_phase in ('committed', 'executing'):
          self.tick(Guidance(committed=True, phase=committed_phase))
          self.assertEqual((self.link.current_id, self.status_route()['state']), ('A', 'replace_pending'))
        self.tick(Guidance(phase=phase))
        self.assertEqual((self.link.current_id, self.link.state), ('B', 'active'))

  def test_cancel(self):
    self.accept()
    self.params.store[ROUTE_KEY] = route('A')
    self.assertEqual(self.params.store[DESTINATION_KEY], {'tpRouteId': 'A'})
    self.offer({'v': 1, 'cancel': True, 'id': 'other'})
    self.tick()
    self.assertEqual(self.link.current_id, 'A')  # another route's cancel is ignored
    self.tick(Guidance(committed=True, phase='executing'))
    self.offer({'v': 1, 'cancel': True, 'id': 'A'})
    self.tick(Guidance(committed=True, phase='executing'))
    self.assertEqual(self.link.current_id, 'A')  # waits for the committed maneuver
    self.tick(Guidance(phase='done'))
    self.assertEqual((self.link.current_id, self.status_route()['state'], self.status_route()['reason']), (None, 'ended', 'cancelled'))
    self.assertEqual(self.texts(), ['Route cancelled'])
    self.assertNotIn(ROUTE_KEY, self.params.store)
    self.assertNotIn(DESTINATION_KEY, self.params.store)


class TestKept(LinkCase):
  """Item 6: offer() says whether the link took a document, and `kept` names the one the route param should hold after a
  document it did not take."""

  def offered(self, doc: dict) -> bool:
    return self.link.offer(prepare(json.dumps(doc).encode()), self.ctx())

  def offer(self, doc: dict) -> None:
    self.offered(doc)  # as navd offers: the route param's bytes

  def test_refused_documents_keep_the_route(self):
    self.accept()
    for doc in ({'v': 9, 'id': 'future'}, route('B'), route('C', answers=4), {'v': 1, 'cancel': True, 'id': 'other'}):
      with self.subTest(doc=doc.get('id')):
        self.assertFalse(self.offered(doc))
        self.assertEqual(self.link.kept.doc_id, 'A')
        self.assertEqual(json.loads(self.link.kept.raw), route('A'))

  def test_taken_documents(self):
    self.assertTrue(self.offered(route('A')))
    self.assertTrue(self.offered(route('B', parent='A')))
    self.assertTrue(self.offered({'v': 1, 'cancel': True, 'id': 'B'}))
    self.assertIsNone(self.link.kept)  # ended: the param is gone
    self.onroad = False
    self.assertTrue(self.offered(route('G', provider='google_routes_v2')))  # held offroad
    self.assertEqual(self.link.kept.doc_id, 'G')

  def test_waiting_replacement_is_kept(self):
    self.accept()
    self.tick(Guidance(committed=True, phase='committed'))
    self.assertTrue(self.offered(route('B', parent='A')))
    self.assertFalse(self.offered(route('C', parent='A', answers=2)))
    self.assertEqual((self.link.current_id, self.link.kept.doc_id), ('A', 'B'))
    self.assertTrue(self.offered({'v': 1, 'cancel': True, 'id': 'A'}))
    self.assertIsNone(self.link.kept)  # a cancel waits: nothing to put back

  def test_abandoned_route_is_not_kept(self):
    self.accept()
    self.link.request_reroute('missedTurn', self.ctx())
    self.assertFalse(self.offered(route('A', answers=1)))
    self.assertIsNone(self.link.kept)

  def test_prepare_keeps_only_param_bytes(self):
    self.assertIsNone(prepare(route('A')).raw)
    raw = json.dumps(route('A')).encode()
    self.assertIs(prepare(raw).raw, raw)
    self.assertEqual(prepare(b'not json').raw, b'not json')


class TestDestination(LinkCase):
  def test_bare_destination(self):
    self.offer({'v': 1, 'id': 'trip-1', 'destination': {'lat': 32.71, 'lon': -117.1, 'name': 'Home'}})
    self.tick()
    status = self.link.status.last
    self.assertEqual((status['route']['id'], status['route']['state']), ('trip-1', 'pending'))
    self.assertEqual((status['request']['kind'], status['request']['seq']), ('route', 1))
    self.assertEqual(status['request']['pose']['lon'], ORIGIN[1])
    self.assertEqual(self.texts(), ['Route needed from phone'])
    self.tick(seconds=ROUTE_PROMPT_S - 1)
    self.assertEqual(self.texts(), [])
    self.tick(seconds=1.)
    self.assertEqual(self.texts(), ['Route needed from phone'])
    self.offer(route('trip-1-r', answers=1))
    self.tick()
    self.assertEqual((self.link.current_id, self.link.state, self.link.request), ('trip-1-r', 'active', None))

  def test_athena_destination_asks_the_phone(self):
    athena = {'latitude': 32.71, 'longitude': -117.1}
    found = self.link.poll(self.ctx(), {DESTINATION_KEY: athena})
    self.link.offer(found, self.ctx())
    self.tick()
    self.assertEqual((self.link.state, self.link.status.last['request']['kind']), ('pending', 'route'))
    self.assertIsNone(self.link.poll(self.ctx(), {DESTINATION_KEY: athena}))  # already waiting on it


class TestCap(LinkCase):
  def reroute(self, n: int, odometer: float) -> None:
    self.odometer = odometer
    self.link.request_reroute('missedTurn', self.ctx())
    self.offer(route(f'R{n}', answers=self.link.request_seq))
    self.tick()

  def test_three_reroutes_in_two_km_end_navigation(self):
    self.accept()
    self.reroute(1, 0.)
    self.reroute(2, 900.)
    self.alerts()
    self.odometer = 1800.
    self.link.request_reroute('missedTurn', self.ctx())
    self.tick()
    self.assertEqual((self.status_route()['state'], self.status_route()['reason']), ('ended', 'repeatedReroutes'))
    self.assertEqual(self.alerts(), [Alert('tpNavHandback', 'Navigation ended: repeated reroutes')])

  def test_spread_out_reroutes_continue(self):
    self.accept()
    for n, odometer in enumerate((0., 1500., 2500., 3200.)):
      self.reroute(n, odometer)
    self.assertEqual(self.link.state, 'active')

  def test_completed_maneuver_resets_the_count(self):
    self.accept()
    self.reroute(1, 0.)
    self.reroute(2, 100.)
    self.tick(Guidance(done=True, phase='done'))
    self.reroute(3, 200.)
    self.assertEqual(self.link.state, 'active')


class TestArrival(LinkCase):
  def test_route_clears_once_past_the_destination(self):
    self.accept()
    self.params.store[ROUTE_KEY] = route('A')
    self.tick(Guidance(arrived=True))
    self.assertEqual((self.status_route()['state'], self.link.current_id), ('arrived', 'A'))
    self.progress = progress(self.link.route.doc.length - 5.)  # at the end of the route, the car more than 25 m away
    self.tick()
    self.assertEqual((self.status_route()['id'], self.status_route()['state'], self.link.route), ('A', 'arrived', None))
    self.assertNotIn(ROUTE_KEY, self.params.store)
    self.assertNotIn(DESTINATION_KEY, self.params.store)

  def test_parking_after_arrival_ends_the_trip(self):
    self.accept()
    self.tick(Guidance(arrived=True))
    self.link.on_offroad()
    self.onroad = False
    self.tick()
    self.assertEqual((self.status_route()['state'], self.link.route), ('arrived', None))


class TestExpiry(LinkCase):
  def test_expires_after_receipt_and_activity(self):
    self.onroad = False
    self.accept()
    self.tick(seconds=EXPIRY_S - 1)
    self.assertEqual(self.link.current_id, 'A')
    self.onroad = True
    self.tick(seconds=0.5)  # followed onroad: activity
    self.onroad = False
    self.tick(seconds=EXPIRY_S - 1)
    self.assertEqual(self.link.current_id, 'A')
    self.tick(seconds=1.)
    self.assertEqual((self.status_route()['state'], self.status_route()['reason']), ('ended', 'expired'))
    self.assertEqual(self.texts(), ['Previous route expired'])


class TestStatus(LinkCase):
  def test_write_count_is_transitions_plus_refreshes(self):
    self.onroad = False
    start = self.now
    script = {10.: lambda: self.offer(route('A')), 150.: lambda: self.link.request_reroute('offRoute', self.ctx())}
    written = []
    for k in range(400):
      self.now = start + k * 0.5
      if k * 0.5 in script:
        script[k * 0.5]()
      self.tick(seconds=0.)
      if self.link.status.last_write == self.now:
        written.append(self.now - start)
    # transitions: the first write, the route accepted (10 s), the request (150 s), its timeout (165 s);
    # refreshes: STATUS_REFRESH_S after the previous write while a route is present (70 s, 130 s)
    transitions, refreshes = [0., 10., 150., 165.], [10. + STATUS_REFRESH_S, 10. + 2 * STATUS_REFRESH_S]
    self.assertEqual(written, sorted(transitions + refreshes))
    self.assertEqual(self.params.writes.count(STATUS_KEY), len(transitions) + len(refreshes))
    self.assertEqual(self.link.status.seq, len(written))

  def test_status_names_route_and_next_maneuver(self):
    self.accept()
    self.progress = progress(250.)
    self.tick(Guidance(maneuver_idx=1, phase='armed', lane_need='right', lane_stage='Waiting', lane_why='turn'))
    status = self.link.status.last
    self.assertEqual(status['next']['step'], 1)
    self.assertEqual((status['next']['turn'], status['next']['phase'], status['next']['road']), ('Right', 'armed', 'Road 1'))
    self.assertEqual(status['lane'], {'need': 'right', 'why': 'turn', 'stage': 'Waiting', 'by': 'nav'})
    self.assertAlmostEqual(status['progress']['m_to_next'], 50., delta=1.)
    self.assertEqual(describe(self.link.route.maneuvers[1]), 'Turn right: Road 1')


ATHENA_IGNORED = Alert('tpNavSkip', 'New destination ignored: cancel the route first')


def bare(**envelope) -> dict:
  return {'v': 1, 'id': 'trip-2', 'destination': {'lat': 32.71, 'lon': -117.1, 'name': 'Home'}, **envelope}


class TestBareDestinationOnroad(LinkCase):
  """NAV-6: handshake rule 5 covers a bare destination too, and comma connect never drops a running route."""

  def test_needs_the_current_id_as_parent(self):
    self.accept()
    for doc in (bare(), bare(parent='other'), gz(bare()), gz(bare(parent='other'))):
      with self.subTest(doc=doc):
        self.assertFalse(self.offer(doc))
        self.tick()
        self.assertEqual((self.link.current_id, self.link.state, self.link.request), ('A', 'active', None))
        self.assertTrue(self.link.executing)
        self.assertEqual((self.status_route()['state'], self.status_route()['reason']), ('rejected', 'notParent'))
        self.assertEqual(self.alerts(), [Alert('tpNavSkip', Reject(NOT_PARENT).text)])
        self.assertEqual(self.link.kept.doc_id, 'A')  # navd puts the running route back

  def test_parent_replaces_the_route(self):
    for doc in (bare(parent='A'), gz(bare(parent='A'))):
      with self.subTest(gz='gz' in doc):
        self.setUp()
        self.accept()
        self.assertTrue(self.offer(doc))
        self.tick()
        self.assertEqual((self.link.current_id, self.link.state, self.link.request.kind), (None, 'pending', 'route'))
        self.assertEqual(self.texts(), ['Route needed from phone'])

  def test_no_parent_needed_offroad_or_without_a_route(self):
    self.onroad = False
    self.accept()
    self.assertTrue(self.offer(bare()))
    self.assertEqual(self.link.state, 'pending')
    self.onroad = True
    self.assertTrue(self.offer(bare(id='trip-3')))  # a pending destination is no running route
    self.assertEqual((self.link.destination.id, self.link.state), ('trip-3', 'pending'))

  def test_athena_destination_never_drops_a_running_route(self):
    """comma connect's setNavDestination while a route runs: loud, the route keeps running, and NavDestination names it
    again. 10 s of 2 Hz polls give one alert and one refusal."""
    self.accept()
    self.params.store[DESTINATION_KEY] = {'latitude': 32.71, 'longitude': -117.1}
    alerts, offers = [], 0
    for _ in range(20):
      found = self.link.poll(self.ctx(), {DESTINATION_KEY: self.params.get(DESTINATION_KEY)})
      if found is not None:
        offers += 1
        self.assertFalse(self.link.offer(found, self.ctx()))
      self.tick(seconds=0.5)
      alerts += self.alerts()
      self.assertTrue(self.link.executing)
    self.assertEqual((self.link.current_id, self.link.state, self.link.request), ('A', 'active', None))
    self.assertEqual((offers, alerts), (1, [ATHENA_IGNORED]))
    self.assertEqual(self.params.store[DESTINATION_KEY], {'tpRouteId': 'A'})

  def test_athena_destination_offroad_still_asks_the_phone(self):
    self.onroad = False
    self.accept()
    found = self.link.poll(self.ctx(), {DESTINATION_KEY: {'latitude': 32.71, 'longitude': -117.1}})
    self.assertTrue(self.link.offer(found, self.ctx()))
    self.assertEqual((self.link.current_id, self.link.state), (None, 'pending'))


class TestAthenaValues(LinkCase):
  """NAV-17: an athena NavDestination is offered once per value, whatever it holds."""

  def test_bad_values_are_offered_once(self):
    for value in ({'latitude': '32.71', 'longitude': '-117.1'}, {'latitude': None, 'longitude': None}, {'latitude': 91., 'longitude': 0.}):
      with self.subTest(value=value):
        self.setUp()
        offers, writes, alerts = 0, self.link.status.seq, []
        for _ in range(20):  # 10 s of 2 Hz polls
          found = self.link.poll(self.ctx(), {DESTINATION_KEY: value})
          if found is not None:
            offers += 1
            self.link.offer(found, self.ctx())
          self.tick(seconds=0.5)
          alerts += self.alerts()
        self.assertEqual(offers, 1)
        self.assertLessEqual(self.link.request_seq, 1)
        self.assertEqual(len(alerts), 1)
        self.assertLessEqual(self.link.status.seq - writes, 3)

  def test_a_new_value_is_offered(self):
    first, second = {'latitude': 32.71, 'longitude': -117.1}, {'latitude': 32.72, 'longitude': -117.1}
    self.assertIsNotNone(self.link.poll(self.ctx(), {DESTINATION_KEY: first}))
    self.assertIsNone(self.link.poll(self.ctx(), {DESTINATION_KEY: first}))
    self.assertIsNotNone(self.link.poll(self.ctx(), {DESTINATION_KEY: second}))
    self.assertIsNone(self.link.poll(self.ctx(), {DESTINATION_KEY: None}))
    self.assertIsNotNone(self.link.poll(self.ctx(), {DESTINATION_KEY: second}))  # set again after it was cleared


class TestParamRemoval(LinkCase):
  """NAV-9 and NAV-5: the link removes the route param only while it holds a document the link was offered, and never leaves
  a document it refused there for a restarted navd to drive."""

  def arrive(self) -> None:
    self.accept()
    self.params.store[ROUTE_KEY] = route('A')
    self.tick(Guidance(arrived=True))

  def test_parking_keeps_a_document_written_since(self):
    self.arrive()
    self.params.store[ROUTE_KEY] = route('NEXT')  # the phone's next leg, written after navd's last poll
    self.link.on_offroad()
    self.assertEqual((self.status_route()['id'], self.link.route), ('A', None))
    self.assertEqual(self.params.store[ROUTE_KEY], route('NEXT'))

  def test_parking_removes_the_route_it_followed(self):
    self.arrive()
    self.params.store[ROUTE_KEY] = json.loads(json.dumps(route('A')))  # navd's put-back: re-serialized, not the same bytes
    self.link.on_offroad()
    self.assertNotIn(ROUTE_KEY, self.params.store)

  def test_expiry_keeps_a_document_written_since(self):
    self.onroad = False
    self.accept()
    self.params.store[ROUTE_KEY] = route('NEXT')
    self.tick(seconds=EXPIRY_S)
    self.assertEqual((self.status_route()['state'], self.status_route()['reason']), ('ended', 'expired'))
    self.assertEqual(self.params.store[ROUTE_KEY], route('NEXT'))

  def test_cancel_removes_the_cancel(self):
    self.accept()
    cancel = {'v': 1, 'cancel': True, 'id': 'A'}
    self.params.store[ROUTE_KEY] = cancel
    self.offer(cancel)
    self.tick()
    self.assertNotIn(ROUTE_KEY, self.params.store)

  def test_refused_route_is_removed_when_nothing_is_put_back(self):
    """While the link reroutes from A (abandoned, so not put back), a stale queued route is refused: it leaves the param."""
    self.accept()
    self.link.request_reroute('missedTurn', self.ctx())
    for doc in (route('B', parent='other'), route('A', answers=1), bare(parent='other')):
      with self.subTest(doc=doc['id']):
        self.params.store[ROUTE_KEY] = doc
        self.assertFalse(self.offer(doc))
        self.assertIsNone(self.link.kept)
        self.assertNotIn(ROUTE_KEY, self.params.store)
    future = {'v': 9, 'id': 'future'}  # nothing drives this one, so it stays
    self.params.store[ROUTE_KEY] = future
    self.assertFalse(self.offer(future))
    self.assertEqual(self.params.store[ROUTE_KEY], future)

  def test_pending_destination_is_kept(self):
    self.offer(bare())
    self.tick()
    self.assertFalse(self.offer(route('B', answers=7)))
    self.assertEqual((self.link.state, self.link.kept.doc_id), ('pending', 'trip-2'))
    self.assertEqual(json.loads(self.link.kept.raw), bare())


class TestGateOffroad(LinkCase):
  """NAV-14: offroad, a document the car may not drive does not replace a stored route it may drive (D1 still holds)."""

  def test_gated_document_does_not_replace_a_stored_route(self):
    self.onroad = False
    self.accept()
    for doc in (route('G', provider='google_routes_v2'), {'steps': route('V')['route']['steps'], 'seconds': 60}):  # Google, v0
      with self.subTest(doc=doc.get('id')):
        self.assertFalse(self.offer(doc))
        self.tick()
        self.assertEqual((self.link.current_id, self.link.state), ('A', 'active'))
        self.assertEqual((self.status_route()['state'], self.status_route()['reason']), ('rejected', PROVIDER))
        self.assertEqual(self.link.kept.doc_id, 'A')
    self.onroad = True
    self.assertEqual(self.link.on_onroad(self.ctx()), Alert('tpNavPrompt', 'Resuming route to destination'))
    self.assertTrue(self.link.executing)

  def test_gated_document_is_held_without_a_stored_route(self):
    self.onroad = False
    self.assertTrue(self.offer(route('G', provider='google_routes_v2')))
    self.assertEqual((self.link.current_id, self.link.state, self.link.executing), ('G', 'held', False))


class TestPrevious(LinkCase):
  """NAV-7: what TurnPilotNavStatus held when navd started is checked before the link trusts it."""

  def test_malformed_status_never_blocks_a_route(self):
    nan = float('nan')
    for status in ([1], 'x', {'route': [1]}, {'route': {'id': 'A', 'received_mono': 'x'}, 'last_active_mono': 'x'},
                   {'route': {'id': 'A', 'received_mono': nan}, 'last_active_mono': nan},
                   {'route': {'id': 'A', 'received_mono': 1e12}, 'last_active_mono': 1e12},
                   {'route': {'id': 'A', 'received_mono': True}, 'last_active_mono': -5},
                   {'route': {'id': 'A', 'received_mono': 10 ** 400}, 'request_seq': 'x', 'abandoned': 'A',
                    'request': {'seq': 3, 'kind': 'reroute', 'pose': {'lat': 10 ** 400, 'lon': 0}, 'avoid': [1]}}):
      with self.subTest(status=status):
        self.setUp()
        self.onroad = False  # no activity: receipt and activity stay as the link set them
        self.params.store[STATUS_KEY] = status
        self.link = Link(self.params, 'boot-2')
        received = self.now
        self.accept()
        self.assertEqual((self.link.route.received, self.link.route.last_active), (received, received))
        self.assertEqual(self.status_route()['received_mono'], received)

  def test_valid_status_keeps_receipt_and_activity(self):
    self.onroad = False
    self.params.store[STATUS_KEY] = {'route': {'id': 'A', 'received_mono': 40.}, 'last_active_mono': 60.}
    self.link = Link(self.params, 'boot-2')
    self.accept()
    self.assertEqual((self.link.route.received, self.link.route.last_active), (40., 60.))

  def test_status_is_navd_only(self):
    """No phone or sunnylink write reaches TurnPilotNavStatus; BLE still reads it."""
    self.assertIn(STATUS_KEY, BLOCKED_PARAMS)
    with OpenpilotPrefix():
      params = Params()
      params.put(STATUS_KEY, {'v': 1, 'seq': 3}, block=True)
      rpc = Rpc(params)

      def call(method: str, args: dict) -> dict:
        response, _ = rpc.handle('token', json.dumps({'id': 1, 'method': method, 'params': args}).encode(), [], None, 0.)
        return response

      self.assertIn('error', call('params.set', {'values': {STATUS_KEY: [1]}}))
      self.assertEqual(params.get(STATUS_KEY), {'v': 1, 'seq': 3})
      self.assertEqual(call('params.get', {'keys': [STATUS_KEY]})['result']['values'][STATUS_KEY], {'v': 1, 'seq': 3})


class TestRelease(LinkCase):
  """NAV-16: on the tick a waiting replacement takes over, the progress and guidance navd computed belong to the route it
  replaces."""

  def wait_behind_a_turn(self) -> None:
    self.accept()
    self.progress = progress(250.)
    self.tick(Guidance(committed=True, phase='committed', maneuver_idx=1))
    self.offer(route('B', legs=LEGS_LEFT, parent='A'))
    self.tick(Guidance(committed=True, phase='executing', maneuver_idx=1))
    self.assertEqual(self.link.state, 'replace_pending')

  def test_status_carries_the_new_routes_progress(self):
    self.wait_behind_a_turn()
    self.tick(Guidance(phase='done', maneuver_idx=1))  # released: ctx.progress is still A's
    self.assertEqual(self.status_route()['id'], 'B')
    self.assertIsNone(self.link.status.last['progress'])
    self.progress = progress(0.)  # navd's tracker on B
    seq = self.link.status.seq
    self.tick()
    self.assertEqual(self.link.status.seq, seq + 1)
    self.assertEqual((self.link.status.last['progress']['s'], self.link.status.last['progress']['m_left']),
                     (0., round(self.link.route.doc.length, 1)))

  def test_the_old_routes_guidance_never_judges_the_new_route(self):
    for guidance, off_route in ((Guidance(phase='missed', maneuver_idx=1, reroute=Reroute('missedTurn', avoid=1)), None),
                                (Guidance(phase='done', maneuver_idx=1, arrived=True), None),
                                (Guidance(phase='done', maneuver_idx=1), LATERAL)):
      with self.subTest(guidance=guidance, off_route=off_route):
        self.setUp()
        self.wait_behind_a_turn()
        self.progress = progress(250., off_route=off_route)
        self.tick(guidance)
        self.assertEqual((self.link.current_id, self.link.state, self.link.request), ('B', 'active', None))
        self.assertNotIn('B', self.link.abandoned)


class TestNearCar(LinkCase):
  """NAV-12: a route that was not checked against the car's pose onroad is checked at the first fix, and one far from the car
  turns into a reroute request from the car's pose instead of running."""

  def far(self) -> None:
    self.assertEqual((self.link.state, self.link.reason), ('rerouting', 'farFromCar'))
    self.assertFalse(self.link.executing)
    self.assertIn('A', self.link.abandoned)
    self.assertEqual(self.texts(), ['Route rejected: farFromCar', 'Rerouting'])
    pose = self.link.status.last['request']['pose']
    self.assertEqual((pose['lat'], pose['lon'], self.link.status.last['request']['kind']), (FAR.lat, FAR.lon, 'reroute'))

  def test_stored_route_far_at_the_transition(self):
    self.onroad = False
    self.accept()
    self.onroad, self.pose = True, FAR
    self.assertIsNone(self.link.on_onroad(self.ctx()))  # no "Resuming route"
    self.tick()
    self.far()

  def test_stored_route_checked_at_the_first_fix(self):
    self.onroad = False
    self.accept()
    self.onroad, self.pose = True, None
    self.assertIsNotNone(self.link.on_onroad(self.ctx()))
    self.tick()
    self.assertEqual(self.link.state, 'active')
    self.pose = FAR
    self.tick()
    self.far()

  def test_route_parsed_without_a_pose_collected_onroad(self):
    self.pose = FAR
    self.offer(route('A'))  # parsed offroad, collected after the onroad transition
    self.tick()
    self.far()

  def test_near_route_runs_and_is_checked_once(self):
    self.onroad = False
    self.accept()
    self.onroad = True
    self.assertIsNotNone(self.link.on_onroad(self.ctx()))
    self.tick()
    self.pose = FAR  # later fixes are the tracker's business (off route), not this check
    self.tick()
    self.assertEqual((self.link.current_id, self.link.state), ('A', 'active'))

  def test_parked_again_and_driven_checks_again(self):
    self.accept()
    self.onroad = False
    self.link.on_offroad()
    self.tick()
    self.onroad, self.pose = True, FAR
    self.assertIsNone(self.link.on_onroad(self.ctx()))
    self.tick()
    self.far()

  def test_stored_route_against_the_heading(self):
    """At the start of the route at 10 m/s, heading the other way: route_doc's startsBehind, at the first fix."""
    self.onroad = False
    self.accept()
    self.onroad, self.pose = True, None
    self.assertIsNotNone(self.link.on_onroad(self.ctx()))
    self.pose = Pose(*ORIGIN, 180., 10.)
    self.tick()
    self.assertEqual((self.link.state, self.link.reason, self.link.executing), ('rerouting', 'startsBehind', False))
    self.assertEqual(self.texts(), ['Route rejected: startsBehind', 'Rerouting'])
    self.assertEqual(self.link.status.last['request']['pose']['bearing'], 180.)


class TestRestart(LinkCase):
  """NAV-5: navd restarted within the boot (NavigationEnabled off and on, or a crash) reads its last status back. An
  abandoned route stays abandoned, its reroute request stays open with the same seq, and the answer is accepted."""

  def restart(self) -> None:
    self.params.store[STATUS_KEY] = copy.deepcopy(self.link.status.last)  # as it reached Params
    self.link = Link(self.params, 'boot-2')

  def rerouting(self) -> int:
    self.accept()
    self.tick(Guidance(reroute=Reroute('missedTurn', avoid=1)))
    self.alerts()
    return self.link.request.seq

  def test_abandoned_route_is_not_driven_and_its_answer_is_taken(self):
    seq = self.rerouting()
    self.restart()
    self.assertTrue(self.offer(route('A')))  # the route param still holds A: the phone routes to its destination
    self.tick()
    self.assertFalse(self.link.executing)
    self.assertEqual((self.link.current_id, self.link.state, self.link.request.seq), ('A', 'rerouting', seq))
    self.assertEqual((self.status_route()['id'], self.status_route()['state'], self.link.status.last['request']['seq']),
                     ('A', 'rerouting', seq))
    self.assertEqual(self.alerts(), [])
    self.assertTrue(self.offer(route('B', answers=seq, parent='A')))
    self.tick()
    self.assertEqual((self.link.current_id, self.link.state, self.link.request), ('B', 'active', None))

  def test_answer_read_first(self):
    seq = self.rerouting()
    self.restart()
    self.tick()
    self.assertEqual((self.status_route()['id'], self.status_route()['state'], self.link.status.last['request']['seq']),
                     ('A', 'rerouting', seq))
    self.assertFalse(self.offer(route('C', answers=seq + 5)))  # stale
    self.assertTrue(self.offer(route('B', answers=seq, parent='A')))
    self.tick()
    self.assertEqual((self.link.current_id, self.link.state), ('B', 'active'))

  def test_timeout_and_abandoned_ids_survive(self):
    seq = self.rerouting()
    self.tick(seconds=REROUTE_TIMEOUT_S + 0.1)
    self.assertEqual(self.texts(), ['No new route'])
    self.restart()
    self.offer(route('A'))
    self.tick(seconds=REROUTE_TIMEOUT_S + 0.1)
    self.assertEqual((self.link.state, self.link.reason, self.link.request.seq), ('suspended', 'noNewRoute', seq))
    self.assertEqual(self.alerts(), [])  # the handback was heard before the restart
    self.assertFalse(self.offer(route('A', answers=seq)))
    self.tick()
    self.assertEqual(self.status_route()['reason'], 'abandoned')
    self.assertTrue(self.offer(route('B', answers=seq)))
    self.assertEqual(self.link.current_id, 'B')

  def test_a_restart_during_the_rejection_window_keeps_the_request(self):
    seq = self.rerouting()
    self.offer(route('S', parent='other'))  # refused: status shows it for REJECT_SHOW_S
    self.tick()
    self.assertEqual(self.status_route()['id'], 'S')
    self.restart()
    self.offer(route('A'))
    self.tick()
    self.assertFalse(self.link.executing)
    self.assertEqual((self.link.state, self.link.request.seq), ('rerouting', seq))
    self.tick(seconds=REJECT_SHOW_S)
    self.assertEqual(self.link.status.last['request']['seq'], seq)

  def test_rule_5_holds_before_the_route_is_read_back(self):
    """The param lost the abandoned route (a refused document removed in its place): the reopened request still guards it."""
    seq = self.rerouting()
    self.restart()
    self.tick()
    self.assertEqual((self.link.current_id, self.link.state, self.status_route()['id']), (None, 'rerouting', 'A'))
    self.assertFalse(self.offer(route('S')))
    self.assertFalse(self.offer(bare()))
    self.assertEqual(self.link.request.seq, seq)
    self.assertTrue(self.offer(route('B', parent='A')))
    self.assertEqual(self.link.current_id, 'B')

  def test_cancel_before_the_route_is_read_back(self):
    self.rerouting()
    self.restart()
    self.tick()
    self.assertTrue(self.offer({'v': 1, 'cancel': True, 'id': 'A'}))
    self.tick()
    self.assertEqual((self.link.state, self.link.request, self.status_route()['id']), ('ended', None, 'A'))
    self.restart()  # from the ended status: nothing reopens
    self.tick()
    self.assertEqual((self.link.state, self.link.request), ('idle', None))

  def test_expiry_before_the_route_is_read_back(self):
    self.rerouting()
    self.restart()
    self.tick()
    self.tick(seconds=REROUTE_TIMEOUT_S + 0.1)
    self.tick(seconds=EXPIRY_S)  # onroad, the request is in use
    self.assertEqual((self.link.state, self.link.reason), ('suspended', 'noNewRoute'))
    self.onroad = False
    self.tick(seconds=EXPIRY_S)
    self.assertEqual((self.link.state, self.link.reason, self.link.request), ('ended', 'expired', None))

  def test_requests_continue_the_old_numbering(self):
    seq = self.rerouting()
    self.restart()
    self.offer(route('B', answers=seq))
    self.tick()
    self.link.request_reroute('offRoute', self.ctx())
    self.assertEqual(self.link.request.seq, seq + 1)

  def test_numbering_continues_with_no_request_open(self):
    """A stale answer queued before the restart must not answer a new request that reuses its seq."""
    seq = self.rerouting()
    self.offer(route('B', answers=seq))
    self.tick()
    self.assertIsNone(self.link.status.last['request'])
    self.restart()
    self.offer(route('B'))
    self.tick()
    self.link.request_reroute('offRoute', self.ctx())
    self.assertEqual(self.link.request.seq, seq + 1)
    self.assertFalse(self.offer(route('C', answers=seq)))


NESTED = ('[' * 30_000 + ']' * 30_000).encode()  # 60,000 bytes of route param, nested deeper than json reads


class TestRefusedIds(LinkCase):
  """NAV-2, NAV-13: status names a refused document only by an id parse() would take (1 to 128 characters, valid Unicode),
  and no document raises out of prepare() or the link."""

  def refuse(self, data: bytes) -> dict:
    prepared = prepare(data)  # the route param's bytes, as navd's worker hands them over
    self.assertIsInstance(prepared.result, Reject)
    self.assertFalse(self.link.offer(prepared, self.ctx()))
    self.tick()
    return self.link.status.last

  def test_nested_document_is_refused_as_format(self):
    self.accept()
    status = self.refuse(NESTED)
    self.assertEqual((status['route']['id'], status['route']['state'], status['route']['reason']), (None, 'rejected', 'format'))
    self.assertEqual(self.texts(), ['Route rejected: format'])
    self.assertEqual(self.link.current_id, 'A')

  def test_route_ends_after_a_nested_document(self):
    """The nested document is the last one offered: ending the route compares it with the param, and must not raise."""
    self.accept()
    self.params.store[ROUTE_KEY] = route('A')  # navd put A back after the refusal
    self.refuse(NESTED)
    self.tick(Guidance(arrived=True))
    self.progress = progress(self.link.route.doc.length - 5.)
    self.tick()
    self.assertEqual((self.status_route()['id'], self.status_route()['state'], self.link.route), ('A', 'arrived', None))
    self.assertNotIn(ROUTE_KEY, self.params.store)

  def test_route_ends_with_a_nested_document_in_the_param(self):
    """Real Params decodes a JSON param itself. A nested document refused while the route was abandoned has nothing put back
    in its place, so it stays; navigation that ends later must not raise reading it. No status write here: those are
    non-blocking, and the prefix goes at the end of the test."""
    with OpenpilotPrefix():
      self.params = Params()
      self.link = Link(self.params, 'boot-1')
      self.assertTrue(self.link.offer(prepare(raw(route('A'))), self.ctx()))
      self.link.update(self.ctx(), Guidance())
      self.link.request_reroute('missedTurn', self.ctx())
      self.assertIsNone(self.link.kept)
      path = self.params.get_param_path(ROUTE_KEY)
      with open(path, 'wb') as f:
        f.write(NESTED)
      self.assertFalse(self.link.offer(prepare(NESTED), self.ctx()))
      self.onroad = False
      self.now += EXPIRY_S + 1.
      self.link.update(self.ctx(), Guidance())  # Params.get(ROUTE_KEY) raises RecursionError on this param (json.loads)
      self.assertEqual((self.link.state, self.link.reason, self.link.route, self.link.request), ('ended', 'expired', None, None))
      texts = self.texts()
      self.assertIn('Route rejected: format', texts)
      self.assertEqual(texts[-1], 'Previous route expired')
      with open(path, 'rb') as f:
        self.assertEqual(f.read(), NESTED)  # kept: a restarted navd refuses it again, loudly, and never drives it

  def test_ids_parse_refused_never_reach_status(self):
    for label, route_id in (('50,000 characters', 'x' * 50_000), ('lone surrogate', '\ud800'), ('129 characters', 'i' * 129)):
      with self.subTest(label):
        self.setUp()
        status = self.refuse(raw(route(route_id)))  # json.dumps escapes the surrogate, as a phone would send it
        self.assertEqual((status['route']['id'], status['route']['state'], status['route']['reason']), (None, 'rejected', 'format'))
        text = json.dumps(status, ensure_ascii=False)
        text.encode('utf-8')  # raises on a lone surrogate
        self.assertNotIn(route_id, text)
        self.assertLess(len(text), 1024)
        self.assertEqual(self.texts(), ['Route rejected: format'])

  def test_refused_documents_still_name_their_id(self):
    bad_line = route('R-2')
    bad_line['route']['steps'][0]['line'] = 5
    for doc, route_id, cause in (({'v': 9, 'id': 'future'}, 'future', 'version'), (bad_line, 'R-2', 'format'),
                                 ({'v': 9, 'id': 'i' * 128}, 'i' * 128, 'version'), ({'v': 9, 'id': 'i' * 129}, None, 'version')):
      with self.subTest(route_id=str(route_id)[:12], cause=cause):
        self.setUp()
        status = self.refuse(raw(doc))
        self.assertEqual((status['route']['id'], status['route']['state'], status['route']['reason']), (route_id, 'rejected', cause))


class TestStatusSchema(LinkCase):
  """status.v1.json describes the restart fields the link writes (NAV-5): `abandoned` and `request_seq`."""

  def test_restart_fields(self):
    self.accept()
    for n in range(10):  # ten reroutes, spread out so the cap never ends navigation: A and R0..R8 are abandoned
      self.odometer = 2500. * (n + 1)
      self.link.request_reroute('missedTurn', self.ctx())
      self.offer(route(f'R{n}', answers=self.link.request_seq))
      self.tick()  # validates against the schema
    status = self.link.status.last
    self.assertEqual((status['abandoned'], status['request_seq']), ([f'R{n}' for n in range(1, 9)], 10))
    mini_schema.validate(status, STATUS_SCHEMA)
    for field, value in (('abandoned', status['abandoned'] + ['R9']), ('abandoned', ['R1', 7]), ('abandoned', ['']),
                         ('abandoned', 'R1'), ('request_seq', -1), ('request_seq', 1.5), ('request_seq', True)):
      with self.subTest(field=field, value=value):
        self.assertTrue(mini_schema.errors(dict(status, **{field: value}), STATUS_SCHEMA))

  def test_route_id_is_one_parse_takes(self):
    self.accept('i' * 128)
    status = self.link.status.last
    self.assertEqual(status['route']['id'], 'i' * 128)
    for route_id in ('i' * 129, ''):
      with self.subTest(length=len(route_id)):
        self.assertTrue(mini_schema.errors(dict(status, route=dict(status['route'], id=route_id)), STATUS_SCHEMA))


if __name__ == "__main__":
  unittest.main()
