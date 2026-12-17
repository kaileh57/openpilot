"""WP6: the phone link (link.py) on a fake clock and a dict-backed Params (plan 3.4, 3.6, 2.3)."""
import copy
import json
import unittest
from unittest.mock import patch

from openpilot.turnpilot.nav.link import (DESTINATION_KEY, EXPIRY_S, REROUTE_TIMEOUT_S, ROUTE_KEY, ROUTE_PROMPT_S, STATUS_KEY,
                                          STATUS_REFRESH_S, Context, Link, describe, phone_presence, prepare)
from openpilot.turnpilot.nav.outputs import Alert, Guidance, Reroute
from openpilot.turnpilot.nav.position import LATERAL, LOST, OK, Progress
from openpilot.turnpilot.nav.route_doc import NOT_PARENT, Pose, Reject
from openpilot.turnpilot.nav.tests import mini_schema
from openpilot.turnpilot.nav.tests.test_route_doc import ORIGIN, app_doc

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


class LinkCase(unittest.TestCase):
  def setUp(self):
    self.params = FakeParams()
    self.link = Link(self.params, 'boot-1')
    self.now = 100.
    self.onroad = True
    self.odometer = 0.
    self.progress: Progress | None = progress()
    self.events: list[tuple[str, dict]] = []
    self.enterContext(patch('openpilot.turnpilot.nav.link.cloudlog.event', lambda name, **kw: self.events.append((name, kw))))

  def ctx(self) -> Context:
    pose = Pose(*ORIGIN, 0., 10.)
    return Context(self.now, self.onroad, pose, 3., self.progress if self.onroad else None, self.odometer)

  def offer(self, doc: dict) -> None:
    self.link.offer(prepare(doc), self.ctx())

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


if __name__ == "__main__":
  unittest.main()
