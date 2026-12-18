"""WP6: the phone link (link.py) on a fake clock and a dict-backed Params (plan 3.4, 3.6, 2.3)."""
import copy
import json
import math
import unittest
from dataclasses import replace
from unittest.mock import patch

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.sunnylink.athena.params_guard import BLOCKED_PARAMS
from openpilot.sunnypilot.system.ble.rpc import Rpc
from openpilot.turnpilot.nav.link import (CAR_WRITE_S, DESTINATION_KEY, EXPIRY_S, REJECT_SHOW_S, REROUTE_TIMEOUT_S, ROUTE_KEY,
                                          ROUTE_PROMPT_S, STATUS_KEY, STATUS_REFRESH_S, Context, Link, describe, phone_presence,
                                          prepare)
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
    self.car: dict | None = None  # the status car section navd reads (navd.car_section)
    self.vehicle: dict | None = None  # status.vehicle (navd.vehicle_section)
    self.driver: str | None = None  # navd's reason the driver takes the turns (navd._driver_turns)
    self.events: list[tuple[str, dict]] = []
    self.enterContext(patch('openpilot.turnpilot.nav.link.cloudlog.event', lambda name, **kw: self.events.append((name, kw))))

  def ctx(self) -> Context:
    ctx = Context(self.now, self.onroad, self.pose, 3., self.progress if self.onroad else None, self.odometer, self.car,
                  self.vehicle)
    return ctx if self.driver is None else replace(ctx, driver=self.driver)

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


CAR = {'pilot': 'Engaged', 'blinker': None, 'blindSpot': None, 'laneTimer': 0}


class TestCarAndSignal(LinkCase):
  """The car section and next.signal. The whole car section is written on a change while a lane need is active, the next
  maneuver is prepare, armed, committed or executing, or a turn prompt is up (next.signal); car.blinker on every change of
  it, parked and without a route too. A change confined to the car section is written at most once per CAR_WRITE_S, its
  last state within CAR_WRITE_S. next.signal is written on every change of it."""

  def written(self, guidance: Guidance, seconds: float = CAR_WRITE_S, **car) -> bool:
    self.car = {**CAR, **car}
    self.tick(guidance, seconds)
    return self.link.status.last_write == self.now

  def test_car_written_while_a_maneuver_is_near(self):
    self.accept()
    self.progress = progress(250.)
    for phase in ('prepare', 'armed', 'committed', 'executing'):
      with self.subTest(phase=phase):
        guidance = Guidance(maneuver_idx=1, phase=phase)
        self.written(guidance)
        self.assertTrue(self.written(guidance, blinker='Right'))
        self.assertEqual(self.link.status.last['car']['blinker'], 'Right')
        self.assertTrue(self.written(guidance, blinker='Right', pilot='Overriding'))
        self.assertFalse(self.written(guidance, blinker='Right', pilot='Overriding'))  # no change, no write
        self.assertTrue(self.written(guidance))
    # far from the next maneuver, without a lane need or a prompt: the blinker is still written, the rest of the car section
    # rides along with the 60 s refresh only
    guidance = Guidance(maneuver_idx=1, phase='pending')
    self.written(guidance)
    self.assertTrue(self.written(guidance, blinker='Left'))
    self.assertFalse(self.written(guidance, blinker='Left', pilot='Overriding'))
    self.assertFalse(self.written(guidance, blinker='Left', pilot='Overriding', blindSpot='Left'))
    # a lane need, as before
    guidance = Guidance(maneuver_idx=1, phase='pending', lane_need='right', lane_stage='Waiting', lane_why='lanes')
    self.written(guidance)
    self.assertTrue(self.written(guidance, blinker='Right'))

  def test_car_changes_are_written_once_per_second(self):
    # R4: a resting hand's torque flips selfdrived's override at 2 Hz and more while the next turn is in prepare; each
    # write is a fsync'd params file. The phone polls at 1 Hz: at most one write a second, the last state within one
    self.accept()
    self.progress = progress(250.)
    guidance = Guidance(maneuver_idx=1, phase='prepare')
    for hz in (2., 10.):
      with self.subTest(hz=hz):
        self.written(guidance)
        seq, start = self.link.status.seq, self.now
        while self.now - start < 60.:
          pilot = 'Overriding' if int((self.now - start) * 2 * hz) % 2 else 'Engaged'
          self.written(guidance, 0.05, pilot=pilot, blinker='Right' if int(self.now - start) % 4 == 0 else None)
        self.assertLessEqual(self.link.status.seq - seq, 60 / CAR_WRITE_S + 1)
        self.assertGreater(self.link.status.seq - seq, 60 / CAR_WRITE_S / 2)
        last = dict(self.car)
        for _ in range(round(CAR_WRITE_S / 0.05) + 1):  # the flicker stops: its last state lands within CAR_WRITE_S
          self.written(guidance, 0.05, **last)
        self.assertEqual(self.link.status.last['car'], last)

  def test_other_changes_are_not_held_back(self):
    self.accept()
    self.progress = progress(250.)
    self.assertTrue(self.written(Guidance(maneuver_idx=1, phase='prepare')))
    self.assertFalse(self.written(Guidance(maneuver_idx=1, phase='prepare'), 0.05, pilot='Overriding'))  # held: 0.05 s on
    # a phase change is written at once, with the car section as it is then
    self.assertTrue(self.written(Guidance(maneuver_idx=1, phase='armed'), 0.05, pilot='Overriding'))
    self.assertEqual((self.link.status.last['next']['phase'], self.link.status.last['car']['pilot']), ('armed', 'Overriding'))

  def test_blinker_written_parked_without_a_route(self):
    # the owner checks the stalk's read (0x614) from the app, parked with no route: the car section is not watched, but
    # car.blinker reaches status within CAR_WRITE_S of every change
    self.tick()
    for blinker in ('Left', None, 'Right', None):
      with self.subTest(blinker=blinker):
        self.written(Guidance(), 0.05, blinker=blinker)
        for _ in range(round(CAR_WRITE_S / 0.05)):
          self.written(Guidance(), 0.05, blinker=blinker)
        self.assertEqual(self.link.status.last['car']['blinker'], blinker)
    self.written(Guidance(), CAR_WRITE_S)
    self.assertFalse(self.written(Guidance(), CAR_WRITE_S, pilot='Ready'))  # the rest of it is not watched

  def test_signal_in_next(self):
    from openpilot.turnpilot.nav.outputs import Signal
    self.accept()
    self.progress = progress(250.)
    self.tick(Guidance(maneuver_idx=1, phase='prepare'))
    self.assertIsNone(self.link.status.last['next']['signal'])
    for state in ('wanted', 'on', 'late'):
      with self.subTest(state=state):
        signal = Signal('right', 'Road 1', 'Signal right: Road 1', state)
        # the prompt is written at once, a change of its state alone within CAR_WRITE_S (review3 L3)
        self.assertTrue(self.written(Guidance(maneuver_idx=1, phase='armed', signal=signal), 0.05 if state == 'wanted' else CAR_WRITE_S))
        self.assertEqual(self.link.status.last['next']['signal'],
                         {'side': 'right', 'road': 'Road 1', 'text': 'Signal right: Road 1', 'state': state})
        self.assertFalse(self.written(Guidance(maneuver_idx=1, phase='armed', signal=signal), 0.05))
    # the prompt of the turn after a turn the car still shows (to 10 m past its vertex): the car section is written too
    signal = Signal('left', None, 'Signal left', 'wanted')
    guidance = Guidance(maneuver_idx=1, phase='done', signal=signal)
    self.assertTrue(self.written(guidance, 0.05))
    self.assertEqual(self.link.status.last['next']['signal'], {'side': 'left', 'road': None, 'text': 'Signal left', 'state': 'wanted'})
    self.assertTrue(self.written(guidance, blinker='Left'))
    self.assertTrue(self.written(guidance, blindSpot='Left'))
    self.assertTrue(self.written(Guidance(maneuver_idx=1, phase='done'), 0.05))  # the prompt ends
    self.assertIsNone(self.link.status.last['next']['signal'])
    # status.v1.json describes it (every write above was validated against it)
    status = self.link.status.last
    good = {'side': 'left', 'road': None, 'text': 'Signal left', 'state': 'on'}
    self.assertEqual(mini_schema.errors(dict(status, next=dict(status['next'], signal=good)), STATUS_SCHEMA), [])
    for bad in (dict(good, state='maybe'), dict(good, side='straight'), dict(good, text=''), dict(good, road=3),
                {k: v for k, v in good.items() if k != 'text'}):
      with self.subTest(bad=bad):
        self.assertTrue(mini_schema.errors(dict(status, next=dict(status['next'], signal=bad)), STATUS_SCHEMA))

  def test_signal_state_written_once_per_second(self):
    """review3 L3: next.signal.state follows the stalk (wanted, on) with no delay, and a stalk resting at the detent edge
    flips it faster than the phone polls; each write is a fsync'd params file. A change confined to the state is written at
    most once per CAR_WRITE_S, as a change confined to the car section is, and its last state lands within CAR_WRITE_S. The
    prompt itself (its side, road or text) is written at once."""
    from openpilot.turnpilot.nav.outputs import Signal
    self.accept()
    self.progress = progress(250.)
    self.tick(Guidance(maneuver_idx=1, phase='prepare'))
    wanted = Signal('right', 'Road 1', 'Signal right: Road 1', 'wanted')
    self.assertTrue(self.written(Guidance(maneuver_idx=1, phase='armed', signal=wanted), 0.05))  # the prompt falls due
    for hz in (1., 2., 5.):
      with self.subTest(hz=hz):
        seq, start = self.link.status.seq, self.now
        while self.now - start < 60.:
          on = int((self.now - start) * 2 * hz) % 2 == 1
          signal = replace(wanted, state='on' if on else 'wanted')
          self.written(Guidance(maneuver_idx=1, phase='armed', signal=signal), 0.05, blinker='Right' if on else None)
        self.assertLessEqual(self.link.status.seq - seq, 60 / CAR_WRITE_S + 1)
        for _ in range(round(CAR_WRITE_S / 0.05) + 1):  # the stalk rests on: on lands within CAR_WRITE_S
          self.written(Guidance(maneuver_idx=1, phase='armed', signal=replace(wanted, state='on')), 0.05, blinker='Right')
        self.assertEqual(self.link.status.last['next']['signal']['state'], 'on')
    # turn-in passed unsignalled: late lands within CAR_WRITE_S too
    late = Guidance(maneuver_idx=1, phase='committed', signal=replace(wanted, state='late'))
    self.assertTrue(self.written(late, 0.05))  # the phase changed: at once, with the state as it is then
    self.assertEqual(self.link.status.last['next']['signal']['state'], 'late')
    # the next maneuver's prompt (another side, road and text) is written at once
    self.assertTrue(self.written(Guidance(maneuver_idx=1, phase='committed', signal=Signal('left', None, 'Signal left', 'wanted')),
                                 0.05))
    self.assertEqual(self.link.status.last['next']['signal']['text'], 'Signal left')

  def test_no_signal_unless_the_route_executes(self):
    # R6: rerouting or suspended, the executor does not step the route and no prompt plays: next.signal is null. (Off route
    # and without a position before the link acts, the executor's own guidance has none: test_navd_integration.)
    from openpilot.turnpilot.nav.outputs import Signal
    signal = Signal('right', 'Road 1', 'Signal right: Road 1', 'wanted')
    for case in ('rerouting', 'suspended'):
      with self.subTest(case=case):
        self.setUp()
        self.accept()
        self.progress = progress(250.)
        self.tick(Guidance(maneuver_idx=1, phase='armed', signal=signal))
        self.assertEqual(self.link.status.last['next']['signal']['state'], 'wanted')
        self.progress = progress(250., off_route=LATERAL) if case == 'rerouting' else progress(250., gps=LOST)
        self.tick(Guidance(maneuver_idx=1, phase='armed', signal=signal))
        self.assertEqual(self.link.state, case)
        self.tick(Guidance(maneuver_idx=1, phase='armed', signal=signal))
        self.assertIsNone(self.link.status.last['next']['signal'])


def pose_at(s: float) -> Pose:
  """The car s m up the first leg of a test route (north from its start), heading along it."""
  return Pose(ORIGIN[0] + s / METERS_PER_DEGREE, ORIGIN[1], 0., 10.)


OUT_AND_BACK = [(0., 300.), (180., 299.), (90., 200.)]  # north, back over the same road, then east (review3 M2)
LAPS = [(0., 300.), (90., 100.), (180., 300.), (270., 100.), (0., 300.)]  # the first leg's street north twice


class TestCarriedStart(LinkCase):
  """N7: a replacement parsed with the car's pose (doc.start_s) that takes over later, the car 40 m on and past a turn."""

  def replacement(self, route_id: str = 'B', **envelope) -> dict:
    return route(route_id, legs=[(0, 300), (90, 300), (180, 300)], **envelope)  # right at 300, then right where A goes left

  def test_replacement_starts_where_the_car_is(self):
    self.accept()
    parsed = prepare(raw(self.replacement(parent='A')), pose_at(295.))
    self.assertAlmostEqual(parsed.result.start_s, 295., delta=0.5)
    self.progress = progress(337.)  # A's tracker: 37 m past the right at 300
    self.link.offer(parsed, self.ctx())
    self.tick()
    self.assertEqual(self.link.current_id, 'B')
    self.assertAlmostEqual(self.link.route.start_s, 337., delta=0.5)
    self.assertEqual(self.texts(), ['New route: Turn right: Road 2'])  # not the right at 300, behind the car

  def test_reroute_answer_starts_from_its_own_start(self):
    # a reroute answer, or one after a suspension, starts where the phone's document puts the car (its pose when parsed):
    # the abandoned route's s may lie on a road the car has left
    for case in ('rerouting', 'suspended'):
      with self.subTest(case=case):
        self.setUp()
        self.accept()
        self.progress = progress(250., off_route=LATERAL) if case == 'rerouting' else progress(250., gps=LOST)
        self.tick()
        self.assertEqual(self.link.state, case)
        self.alerts()
        self.progress = progress(250.)
        envelope = {'answers': 1} if case == 'rerouting' else {'parent': 'A'}
        self.link.offer(prepare(raw(self.replacement(**envelope)), pose_at(120.)), self.ctx())
        self.tick()
        self.assertEqual(self.link.current_id, 'B')
        self.assertIsNone(self.link.route.start_s)
        self.assertAlmostEqual(self.link.route.doc.start_s, 120., delta=0.5)

  def test_out_and_back_replacement_starts_on_the_leg_the_car_drives(self):
    """review3 M2: a replacement back over the car's own road (north 300 m, back 299 m, then east) takes over from a route
    straight north. The car's spot lies on both legs; its tracker starts on the one the car drives along, at every position
    (float noise put it on the return leg 22% of the time, the U-turn then behind it, never prompted or driven)."""
    from openpilot.turnpilot.nav.link import Route, carried_start
    from openpilot.turnpilot.nav.route_doc import parse
    old = Route(prepare(raw(app_doc([(0., 600.)], turns=['Ahead'], precision=6, id='A'))), 0., 0., executable=True)
    new = parse(app_doc(OUT_AND_BACK, turns=['Ahead', 'Left', 'Left'], precision=6, id='B'))
    wrong = [(s, c) for s in range(1, 300) if (c := carried_start(old, progress(float(s)), new)) is None or abs(c - s) > 1.]
    self.assertEqual(wrong, [])
    # through the link: parsed with the car's pose 40 m back, taken over where the car is now
    for s in (60., 150., 240.):
      with self.subTest(s=s):
        self.setUp()
        self.offer(app_doc([(0., 600.)], turns=['Ahead'], precision=6, id='A'))
        self.tick()
        self.alerts()
        self.progress = progress(s)
        self.link.offer(prepare(raw(app_doc(OUT_AND_BACK, turns=['Ahead', 'Left', 'Left'], precision=6, id='B', parent='A')),
                                pose_at(s - 40.)), self.ctx())
        self.tick()
        self.assertEqual(self.link.current_id, 'B')
        self.assertAlmostEqual(self.link.route.start_s, s, delta=1.)
        self.assertEqual(self.texts(), ['New route: Manual turn: Road 1'])  # the turnaround ahead, not the left after it

  def test_takeover_stays_near_where_the_replacement_was_parsed(self):
    """The tracker's start lies within a margin of where the replacement was parsed (doc.start_s) and that plus the distance
    driven since: on a route over the same street twice the same way, the pass the parse put the car on."""
    from openpilot.turnpilot.nav.link import Route, carried_start
    from openpilot.turnpilot.nav.route_doc import parse
    old = Route(prepare(raw(app_doc([(0., 600.)], turns=['Ahead'], precision=6, id='A'))), 0., 0., executable=True)
    new = parse(app_doc(LAPS, precision=6, id='B'))
    for parsed_at in (110., 910.):  # 40 m back on the first pass, or on the second
      with self.subTest(parsed_at=parsed_at):
        new.start_s = parsed_at
        self.assertAlmostEqual(carried_start(old, progress(150.), new, travelled=40.), parsed_at + 40., delta=1.)
    self.assertAlmostEqual(carried_start(old, progress(150.), new), 150., delta=1.)  # no window: the first pass

  def test_no_usable_position_keeps_the_documents_start(self):
    # off the route, without a position estimate, or with no tracker yet: the document's own start, as before
    for p in (progress(337., off_route=LATERAL), Progress(337., math.inf, 0., 0., OK, False, None), None):
      with self.subTest(progress=p):
        self.setUp()
        self.accept()
        self.progress = p
        self.link.offer(prepare(raw(self.replacement(parent='A')), pose_at(295.)), self.ctx())
        self.tick()
        self.assertEqual(self.link.current_id, 'B')
        self.assertIsNone(self.link.route.start_s)


class TestVehicle(LinkCase):
  """status.vehicle: the last car the comma saw, from navd (vehicle_section), null before any car."""

  def test_vehicle_in_status(self):
    self.tick()
    self.assertIsNone(self.link.status.last['vehicle'])
    self.vehicle = {'fingerprint': 'TOYOTA_PRIUS', 'brand': 'toyota', 'name': 'Toyota Prius 2016'}
    self.tick()
    self.assertEqual(self.link.status.last['vehicle'], self.vehicle)
    self.assertEqual(self.link.status.last_write, self.now)  # a change is written at once
    for bad in ({'fingerprint': 'TOYOTA_PRIUS', 'brand': 'toyota'}, {'fingerprint': '', 'brand': 'toyota', 'name': 'x'}, 'TOYOTA_PRIUS'):
      with self.subTest(bad=bad):
        self.assertTrue(mini_schema.errors(dict(self.link.status.last, vehicle=bad), STATUS_SCHEMA))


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


# The companion's contract additions (research/integ/xcheck/APP_FINDINGS.md, 'Car-side changes'): route.running,
# route.waiting, route.turns, request.destination, a cancel naming the waiting document, and ended routes refused as abandoned

CANCEL_A = {'v': 1, 'cancel': True, 'id': 'A'}


class TestRunning(LinkCase):
  """route.running: the route the car drives. It is route.id, except while status shows a refused document (REJECT_SHOW_S),
  when it still names the route that keeps running: the phone keeps that route's readouts and takes its parent from it."""

  def test_refusal_of_another_senders_document(self):
    self.accept()
    self.assertEqual((self.status_route()['id'], self.status_route()['running']), ('A', 'A'))
    self.offer(route('S', parent='other'))  # a document from another sender: notParent
    self.tick()
    r = self.status_route()
    self.assertEqual((r['id'], r['state'], r['reason'], r['running'], r['turns']), ('S', 'rejected', 'notParent', 'A', 'car'))
    self.assertTrue(self.offer(route('B', parent=r['running'])))  # inside the window, the phone's parent from running
    self.tick()
    r = self.status_route()
    self.assertEqual((self.link.current_id, r['id'], r['state'], r['running']), ('B', 'B', 'active', 'B'))

  def test_athena_refusal_and_a_navd_error(self):
    self.accept()
    found = self.link.poll(self.ctx(), {DESTINATION_KEY: {'latitude': 32.71, 'longitude': -117.1}})
    self.link.offer(found, self.ctx())
    self.tick()
    r = self.status_route()
    self.assertEqual((r['id'], r['state'], r['reason'], r['running']), (None, 'rejected', 'notParent', 'A'))
    self.link.unusable(self.now)
    self.tick()
    self.assertEqual((self.status_route()['reason'], self.status_route()['running']), ('error', 'A'))
    self.tick(seconds=REJECT_SHOW_S)
    self.assertEqual((self.status_route()['id'], self.status_route()['state'], self.status_route()['running']), ('A', 'active', 'A'))

  def test_every_state(self):
    """The route the car holds to drive (active, replace_pending, suspended, rerouting, arrived until the arrival is final);
    null when there is none (idle, pending, held, ended, arrived once final)."""
    def shown() -> tuple:
      return self.status_route()['state'], self.status_route()['running']

    self.tick()
    self.assertEqual(shown(), ('idle', None))
    self.accept()
    self.assertEqual(shown(), ('active', 'A'))
    self.tick(Guidance(committed=True, phase='committed'))
    self.offer(route('B', legs=LEGS_LEFT, parent='A'))
    self.tick(Guidance(committed=True, phase='executing'))
    self.assertEqual(shown(), ('replace_pending', 'A'))
    self.tick(Guidance(phase='done'))
    self.progress = progress(250., gps=LOST)
    self.tick()
    self.assertEqual(shown(), ('suspended', 'B'))
    self.progress = progress(250., off_route=LATERAL)
    self.tick()
    self.assertEqual(shown(), ('rerouting', 'B'))
    self.offer(route('C', answers=self.link.request.seq))
    self.progress = progress()
    self.tick()
    self.tick(Guidance(arrived=True))
    self.assertEqual(shown(), ('arrived', 'C'))
    self.link.on_offroad()
    self.onroad = False
    self.tick()
    self.assertEqual(shown(), ('arrived', None))
    self.offer(bare())
    self.tick()
    self.assertEqual(shown(), ('pending', None))
    self.offer(route('G', provider='google_routes_v2'))
    self.tick()
    self.assertEqual(shown(), ('held', None))
    self.offer({'v': 1, 'cancel': True, 'id': 'G'})
    self.tick()
    self.assertEqual(shown(), ('ended', None))


class TestWaiting(LinkCase):
  """route.waiting: a document the car took and holds until the current turn winds down. While the id the phone sent is
  waiting, the phone shows that it waits for the turn, not that the car did not take it."""

  def test_replacement_behind_a_committed_turn(self):
    self.accept()
    self.tick(Guidance(committed=True, phase='committed'))
    self.assertIsNone(self.status_route()['waiting'])
    self.offer(route('B', legs=LEGS_LEFT, parent='A'))
    self.tick(Guidance(committed=True, phase='executing'))
    r = self.status_route()
    self.assertEqual((r['id'], r['state'], r['running'], r['waiting']), ('A', 'replace_pending', 'A', 'B'))
    self.assertEqual(self.link.status.last_write, self.now)  # written at once
    self.tick(Guidance(phase='done'))
    r = self.status_route()
    self.assertEqual((r['id'], r['state'], r['running'], r['waiting']), ('B', 'active', 'B', None))

  def test_reroute_answer_behind_the_wind_down(self):
    self.accept()
    self.tick(Guidance(reroute=Reroute('missedTurn', avoid=1)))
    winding = Guidance(committed=True, phase='missed')
    self.tick(winding)
    self.offer(route('B', answers=self.link.request.seq, parent='A'))
    self.tick(winding)
    r = self.status_route()
    self.assertEqual((r['id'], r['state'], r['running'], r['waiting']), ('A', 'rerouting', 'A', 'B'))
    self.tick(Guidance(phase='missed'))
    r = self.status_route()
    self.assertEqual((r['id'], r['state'], r['waiting'], self.link.status.last['request']), ('B', 'active', None, None))

  def test_bare_destination_behind_a_committed_turn(self):
    self.accept()
    self.tick(Guidance(committed=True, phase='committed'))
    self.offer(bare(parent='A'))
    self.tick(Guidance(committed=True, phase='committed'))
    self.assertEqual((self.status_route()['id'], self.status_route()['waiting']), ('A', 'trip-2'))
    self.tick(Guidance(phase='done'))
    self.assertEqual((self.status_route()['id'], self.status_route()['state'], self.status_route()['waiting']),
                     ('trip-2', 'pending', None))


class TestTurns(LinkCase):
  """route.turns: 'car' while TurnPilot will steer the upcoming turns of the route status shows, 'driver' otherwise, for as
  long as that lasts. route.state and route.reason say why: while the route is active, route.reason names navd's cause
  (noProfile, capLost, degraded) or a maneuver handed to the driver (manual)."""

  def turns(self) -> tuple:
    r = self.status_route()
    return r['state'], r['reason'], r['turns']

  def test_the_car_steers_an_active_route(self):
    self.accept()
    self.assertEqual(self.turns(), ('active', None, 'car'))
    self.onroad = False
    self.tick()
    self.assertEqual(self.turns(), ('active', None, 'car'))  # parked: the next drive steers it

  def test_navd_causes(self):
    self.accept()
    for cause in ('noProfile', 'capLost', 'degraded'):
      with self.subTest(cause=cause):
        self.driver = cause
        self.tick()
        self.assertEqual(self.turns(), ('active', cause, 'driver'))
        self.assertEqual(self.link.status.last_write, self.now)  # written at once
        self.tick(seconds=REJECT_SHOW_S + 1.)
        self.assertEqual(self.turns(), ('active', cause, 'driver'))  # for as long as it lasts
        self.driver = None
        self.tick()
        self.assertEqual(self.turns(), ('active', None, 'car'))

  def test_manual_handback(self):
    self.accept()
    self.progress = progress(250.)
    self.tick(Guidance(maneuver_idx=1, phase='pending'))
    self.assertEqual(self.turns(), ('active', None, 'car'))
    self.tick(Guidance(maneuver_idx=1, phase='manual'))  # "Turn ahead: you take it", 200 m before
    self.assertEqual(self.turns(), ('active', 'manual', 'driver'))
    self.tick(Guidance(maneuver_idx=2, phase='pending'))  # 30 m past it: "Navigation resumed"
    self.assertEqual(self.turns(), ('active', None, 'car'))

  def test_states_the_car_does_not_steer(self):
    self.accept()
    self.progress = progress(250., gps=LOST)
    self.tick()
    self.assertEqual(self.turns(), ('suspended', 'gpsLost', 'driver'))
    self.progress = progress(250., off_route=LATERAL)
    self.tick()
    self.assertEqual(self.turns(), ('rerouting', 'offRoute', 'driver'))
    self.offer(route('B', answers=self.link.request.seq))
    self.progress = progress()
    self.tick()
    self.assertEqual(self.turns(), ('active', None, 'car'))
    self.tick(Guidance(arrived=True))
    self.assertEqual(self.turns(), ('arrived', None, 'driver'))
    self.setUp()
    self.tick()
    self.assertEqual(self.turns(), ('idle', None, 'driver'))
    self.onroad = False
    self.offer(route('G', provider='google_routes_v2'))
    self.tick()
    self.assertEqual(self.turns(), ('held', 'provider', 'driver'))
    self.offer(bare())
    self.tick()
    self.assertEqual(self.turns(), ('pending', None, 'driver'))

  def test_through_a_rejection(self):
    self.accept()
    self.driver = 'noProfile'
    self.offer(route('S', parent='other'))
    self.tick()
    r = self.status_route()
    self.assertEqual((r['state'], r['reason'], r['running'], r['turns']), ('rejected', 'notParent', 'A', 'driver'))


class TestRequestDestination(LinkCase):
  """request.destination: where a route request (kind 'route', a bare destination) wants to go, so a phone routes there and
  nowhere else; null for a reroute."""

  def test_bare_destination(self):
    self.offer(bare())
    self.tick()
    request = self.link.status.last['request']
    self.assertEqual((request['kind'], request['destination']), ('route', {'lat': 32.71, 'lon': -117.1, 'name': 'Home'}))

  def test_athena_destination(self):
    found = self.link.poll(self.ctx(), {DESTINATION_KEY: {'latitude': 32.72, 'longitude': -117.11}})
    self.link.offer(found, self.ctx())
    self.tick()
    request = self.link.status.last['request']
    self.assertEqual((request['kind'], request['destination']), ('route', {'lat': 32.72, 'lon': -117.11, 'name': None}))

  def test_none_for_a_reroute(self):
    self.accept()
    self.link.request_reroute('offRoute', self.ctx())
    self.tick()
    request = self.link.status.last['request']
    self.assertEqual((request['kind'], request['destination']), ('reroute', None))


class TestCancelWaiting(LinkCase):
  """A cancel naming the document that waits for the turn to wind down ends guidance (APP_FINDINGS
  trip-end-ignored-while-answer-waits): that document is dropped, never takes over and is not taken again, and the running
  route ends as it would for its own cancel, once the turn is done."""

  def test_waiting_reroute_answer(self):
    self.accept()
    self.tick(Guidance(reroute=Reroute('missedTurn', avoid=1)))
    winding = Guidance(committed=True, phase='missed')
    self.tick(winding)
    self.offer(route('B', answers=self.link.request.seq, parent='A'))
    self.tick(winding)
    self.alerts()
    self.assertTrue(self.offer({'v': 1, 'cancel': True, 'id': 'B'}))
    for _ in range(round((REROUTE_TIMEOUT_S + 1.) / 0.5)):  # no "No new route" while the cancel waits
      self.tick(winding, 0.5)
    r = self.status_route()
    self.assertEqual((r['id'], r['state'], r['waiting'], self.texts()), ('A', 'rerouting', None, []))
    self.tick(Guidance(phase='missed'))
    r = self.status_route()
    self.assertEqual((r['id'], r['state'], r['reason'], r['running'], r['waiting']), ('A', 'ended', 'cancelled', None, None))
    self.assertEqual((self.texts(), self.link.route, self.link.status.last['request']), (['Route cancelled'], None, None))
    # both refused from now on; the rerouted route stays the latest abandoned until the request closes (_restore reads it)
    self.assertEqual(self.link.status.last['abandoned'], ['B', 'A'])
    self.assertFalse(self.offer(route('B', answers=1, parent='A')))
    self.tick()
    self.assertEqual((self.status_route()['state'], self.status_route()['reason']), ('rejected', 'abandoned'))

  def test_waiting_replacement(self):
    self.accept()
    self.tick(Guidance(committed=True, phase='committed'))
    self.offer(route('B', legs=LEGS_LEFT, parent='A'))
    self.tick(Guidance(committed=True, phase='executing'))
    self.assertTrue(self.offer({'v': 1, 'cancel': True, 'id': 'B'}))
    self.tick(Guidance(committed=True, phase='executing'))
    self.assertEqual((self.link.current_id, self.status_route()['waiting']), ('A', None))
    self.tick(Guidance(phase='done'))
    r = self.status_route()
    self.assertEqual((self.link.route, r['id'], r['state'], r['reason']), (None, 'A', 'ended', 'cancelled'))

  def test_another_id_is_still_ignored(self):
    self.accept()
    self.tick(Guidance(committed=True, phase='committed'))
    self.offer(route('B', legs=LEGS_LEFT, parent='A'))
    self.assertFalse(self.offer({'v': 1, 'cancel': True, 'id': 'X'}))
    self.tick(Guidance(phase='done'))
    self.assertEqual((self.link.current_id, self.link.state), ('B', 'active'))


class TestEndedRoutes(LinkCase):
  """A route the car ended (cancelled, expired, arrived, repeated reroutes) joins `abandoned` for the rest of the manager
  session, so the phone's resend of it, as on a reconnect, is refused with cause abandoned (APP_FINDINGS
  route-ended-resent-on-reconnect). An arrival counts once it is final."""

  def athena_cancel(self) -> None:
    """comma connect's clearNavDestination onroad: NavDestination removed 3 s into the drive, and gone for 3 s more."""
    for _ in range(80):
      self.link.check_mirror(self.ctx(), True)
      self.tick()
    self.link.poll(self.ctx(), {DESTINATION_KEY: None})
    for _ in range(70):
      self.link.check_mirror(self.ctx(), True)
      self.tick()

  def end(self, how: str) -> str:
    """End route A (or the last of the reroutes) as named; returns the id of the route that ended."""
    if how == 'expired':
      self.onroad = False
    self.accept()
    if how == 'cancelled':
      self.offer(CANCEL_A)
    elif how == 'clearNavDestination':
      self.athena_cancel()
    elif how == 'expired':
      self.tick(seconds=EXPIRY_S)
    elif how in ('arrived', 'parked after arriving'):
      self.tick(Guidance(arrived=True))
      self.assertEqual(self.status_route()['state'], 'arrived')
      self.assertNotIn('A', self.link.status.last['abandoned'])  # not final yet
      if how == 'arrived':
        self.progress = progress(self.link.route.doc.length - 5.)  # at the end, the car more than 25 m away
      else:
        self.link.on_offroad()
        self.onroad = False
    elif how == 'repeatedReroutes':
      for n, odometer in enumerate((0., 900.)):
        self.odometer = odometer
        self.link.request_reroute('missedTurn', self.ctx())
        self.offer(route(f'R{n}', answers=self.link.request_seq))
        self.tick()
      self.odometer = 1800.
      self.link.request_reroute('missedTurn', self.ctx())
      return 'R1'
    return 'A'

  def test_resend_is_refused(self):
    for how in ('cancelled', 'clearNavDestination', 'expired', 'arrived', 'parked after arriving', 'repeatedReroutes'):
      with self.subTest(how=how):
        self.setUp()
        ended = self.end(how)
        self.tick()
        r = self.status_route()
        self.assertEqual((r['id'], r['state'], r['running']), (ended, 'arrived' if 'arriv' in how else 'ended', None))
        self.assertEqual(self.link.status.last['abandoned'][-1], ended)
        self.alerts()
        self.assertFalse(self.offer(route(ended)))  # the phone reconnects and resends its trip
        self.tick()
        r = self.status_route()
        self.assertEqual((r['id'], r['state'], r['reason'], self.link.route), (ended, 'rejected', 'abandoned', None))
        self.assertEqual(self.texts(), ['Route rejected: abandoned'])
        self.assertTrue(self.offer(route('NEW')))  # a new id is taken

  def test_arrived_route_is_not_taken_again(self):
    # review4 F3: arrived, the arrival not yet final (state arrived, A not yet abandoned). The phone's resend of A (a
    # reconnect), or a restarted navd reading A back from the param, took it as a new route with "Route accepted"
    for how in ('resend', 'navd restart'):
      with self.subTest(how=how):
        self.setUp()
        self.accept()
        self.tick(Guidance(arrived=True))
        self.assertEqual((self.status_route()['state'], self.link.current_id), ('arrived', 'A'))
        self.assertNotIn('A', self.link.status.last['abandoned'])
        self.alerts()
        if how == 'navd restart':
          self.assertEqual(self.params.store[DESTINATION_KEY], {'tpRouteId': 'A'})
          self.params.store[STATUS_KEY] = copy.deepcopy(self.link.status.last)
          self.link = Link(self.params, 'boot-1')
        self.assertFalse(self.offer(route('A')))
        self.tick()
        r = self.status_route()
        self.assertEqual((r['id'], r['state']), ('A', 'arrived'))
        self.assertNotIn('Route accepted', self.texts())
        self.assertEqual(self.texts(), [])
        if how == 'navd restart':
          self.assertIn('A', self.link.status.last['abandoned'])
          self.assertIsNone(self.link.route)
          self.assertNotIn(DESTINATION_KEY, self.params.store)  # review5 F3: the last navd's mirror goes with the arrival
        self.assertTrue(self.offer(route('NEW')))  # a new trip is taken

  def test_arrived_route_is_not_put_back(self):
    # review5 F2: a document refused while the car is arrived (a Google route onroad) showed `rejected` for 10 s, and navd
    # put the arrived route back in the param: a navd restart then read previous state `rejected` and took it back as a new
    # route. The link keeps nothing while arrived, so navd puts nothing back and offer removes the refused document
    self.accept()
    self.tick(Guidance(arrived=True))
    self.assertIsNone(self.link.kept)
    self.assertFalse(self.offer(route('G', provider='google_routes_v2')))
    self.tick()
    self.assertEqual((self.status_route()['state'], self.status_route()['running']), ('rejected', 'A'))
    self.assertIsNone(self.link.kept)

  def test_final_arrival_resend_after_a_restart_is_refused(self):
    # review5 F7: after an arrival is final, a resend is refused `abandoned` with or without a navd restart in between
    self.accept()
    self.tick(Guidance(arrived=True))
    self.link.on_offroad()
    self.onroad = False
    self.tick()
    self.assertIn('A', self.link.status.last['abandoned'])
    self.params.store[STATUS_KEY] = copy.deepcopy(self.link.status.last)
    self.link = Link(self.params, 'boot-1')
    self.alerts()
    self.assertFalse(self.offer(route('A')))
    self.tick()
    self.assertEqual((self.status_route()['state'], self.status_route()['reason']), ('rejected', 'abandoned'))

  def test_a_cancelled_bare_destination(self):
    self.offer(bare())
    self.tick()
    self.offer({'v': 1, 'cancel': True, 'id': 'trip-2'})
    self.tick()
    self.assertFalse(self.offer(bare()))
    self.tick()
    self.assertEqual((self.status_route()['id'], self.status_route()['reason'], self.link.destination), ('trip-2', 'abandoned', None))

  def test_after_a_navd_restart(self):
    self.accept()
    self.offer(CANCEL_A)
    self.tick()
    self.params.store[STATUS_KEY] = copy.deepcopy(self.link.status.last)
    self.link = Link(self.params, 'boot-2')
    self.assertFalse(self.offer(route('A')))
    self.tick()
    self.assertEqual((self.status_route()['state'], self.status_route()['reason']), ('rejected', 'abandoned'))

  def test_memory_is_bounded(self):
    from openpilot.turnpilot.nav.link import ABANDONED_KEPT, ABANDONED_LISTED
    self.onroad = False
    n = ABANDONED_KEPT + 20
    for k in range(n):
      self.accept(f'R{k}')
      self.offer({'v': 1, 'cancel': True, 'id': f'R{k}'})
      self.tick()
    self.assertEqual(list(self.link.abandoned), [f'R{k}' for k in range(20, n)])
    self.assertEqual(self.link.status.last['abandoned'], [f'R{k}' for k in range(n - ABANDONED_LISTED, n)])
    self.assertFalse(self.offer(route('R20')))
    self.assertTrue(self.offer(route('R19')))  # the oldest ids are forgotten


class TestStatusSchema(LinkCase):
  """status.v1.json describes the restart fields the link writes (NAV-5): `abandoned` and `request_seq`."""

  def test_app_contract_fields(self):
    """route.running, route.waiting, route.turns and request.destination (every write above was validated against it)."""
    self.offer(bare())
    self.tick()
    status = self.link.status.last
    for section, field, value in (('route', 'running', 'r' * 129), ('route', 'running', ''), ('route', 'running', 3),
                                  ('route', 'waiting', 'w' * 129), ('route', 'turns', 'both'), ('route', 'turns', None),
                                  ('request', 'destination', {'lat': 91., 'lon': 0.}), ('request', 'destination', {'lat': 0.}),
                                  ('request', 'destination', {'lat': 0., 'lon': 0., 'name': 3}), ('request', 'destination', 'home')):
      with self.subTest(field=field, value=value):
        self.assertTrue(mini_schema.errors(dict(status, **{section: dict(status[section], **{field: value})}), STATUS_SCHEMA))
    self.assertEqual(mini_schema.errors(dict(status, request=dict(status['request'], destination=None)), STATUS_SCHEMA), [])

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
