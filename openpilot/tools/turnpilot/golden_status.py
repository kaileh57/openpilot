"""Golden TurnPilotNavStatus documents for the companion app, written by the car's real navd (nav/CONTRACT.md, Status document).

Every case runs navd as the manager runs it (test_navd_integration.Rig: the real link, executor, outputs and status writer)
on a simulated clock, under its own OpenpilotPrefix. Every turn phase, prompt and lane request comes from the real executor,
and every route state, request and alert from the real link. Stood in for, as navd's closed-loop tests do:
  - the car and its model: test_executor's Sim, in the executor's seat (test_navd_integration.Seat);
  - the route tracker (position.py): the Seat again, so progress, the GPS state and the off-route latch come from the Sim,
    and the off-route and GPS-lost cases set them directly;
  - the parse worker: run inline (Inline), or one tick late for the restart case (NextTick);
  - a broken turn timing profile and a navd parse failure, by patch, for those two cases.
The phone is on BLE with one session unless the case says otherwise. The comma has seen the owner's 2016 Prius
(CarParamsPersistent as card writes it for TOYOTA_PRIUS, so status.vehicle names it) except on the fresh device of idle_parked.
Each stored file is the first status document navd writes that matches its case; a case that no document matches raises, so a
regenerated corpus cannot silently store a different situation under the same name.

Fixed values, so every file is byte-stable:
  boot            BOOT, and BOOT_RESTARTED for the navd a restart starts (navd draws a uuid4)
  ts_ms           WALL_MS at the simulated monotonic CLOCK, advancing with it (link.wall_ms); request.since_ms the same
  received_mono and last_active_mono are readings of the simulated monotonic clock, as navd writes them
  GPS fixes lie on the route's legs at the simulated car's distance, rounded to 1e-7 deg
Nothing in a document is masked or rewritten.

  python -m openpilot.tools.turnpilot.golden_status [OUTDIR]

writes OUTDIR/<case>.json for every case (default: openpilot/turnpilot/nav/tests/fixtures/status/) and lists any other .json
file there. openpilot/turnpilot/nav/tests/test_golden_status.py regenerates the corpus and requires byte equality.
"""
import contextlib
import json
import math
import sys
from collections.abc import Callable
from concurrent import futures
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import openpilot.cereal.messaging as messaging
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import CAR
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.turnpilot.nav import link as link_module, navd as navd_module, tuning
from openpilot.turnpilot.nav.adapters import encode_polyline
from openpilot.turnpilot.nav.link import BLE_STATUS_KEY, CAR_WRITE_S, DESTINATION_KEY, PHONE_KEY, REROUTE_TIMEOUT_S, ROUTE_KEY, prepare
from openpilot.turnpilot.nav.navd import CAR_PARAMS_PERSISTENT_KEY, NO_PROFILE
from openpilot.turnpilot.nav.position import LATERAL, LOST, OK
from openpilot.turnpilot.nav.route_doc import doc_size
from openpilot.turnpilot.nav.tests.test_executor import Sim
from openpilot.turnpilot.nav.tests.test_navd import device_state, selfdrive_state
from openpilot.turnpilot.nav.tests.test_navd_integration import CLOCK, DT, Rig, Seat, manager_state
from openpilot.turnpilot.nav.tests.test_position import gps_message
from openpilot.turnpilot.nav.tests.test_route_doc import METERS_PER_DEGREE, ORIGIN, app_doc, walk

FIXTURES = Path(__file__).resolve().parents[2] / 'turnpilot' / 'nav' / 'tests' / 'fixtures' / 'status'
BOOT = '0' * 31 + '1'
BOOT_RESTARTED = '0' * 31 + '2'
WALL_MS = 1_765_900_000_000  # the phone-facing wall clock at the simulated monotonic CLOCK
HELLO = {'v': 1, 'app': 'commacompanion', 'ver': '0.4.0', 'link': 'ble', 'seq': 1, 'ts_ms': WALL_MS}
TRIP = 'trip-1'
LEGS = [(0, 300), (90, 300), (0, 300)]  # north 300 m, right onto Oak St, left onto Elm St
ROADS = ('First Ave', 'Oak St', 'Elm St')
TURNS = ('Ahead', 'Right', 'Left')
OPEN: list['Drive'] = []  # the drives of the running scenario
LANE_LEGS = [(0, 600), (270, 300), (0, 300)]  # north 600 m, left onto Oak St from a turn pocket, right onto Elm St
PAIR_GAP_M = 30.  # the pair cases' second turn this far after the right onto Oak St: its prompt is due as the right is done
LEFT_PAIR_LEGS = [(0, 300), (90, PAIR_GAP_M), (0, 300)]  # right onto Oak St, then left onto Elm St
RIGHT_PAIR_LEGS = [(0, 300), (90, PAIR_GAP_M), (180, 300)]  # right onto Oak St, then right onto Elm St
# the left turn's approach: a 2+2 arterial whose junction adds a left-turn pocket (test_executor_lanes.POCKET)
POCKET = [{'ind': ['left'], 'valid': True}, {'ind': ['straight'], 'valid': False}, {'ind': ['straight', 'right'], 'valid': False}]
ARRIVAL_LEGS = [(0, 300), (90, 40)]  # the destination 40 m past the right turn
FAR_M = 5000.  # a car this far south of the route
# the driver holds the stalk this long before the model starts a lane change, or before the case is read: a change confined to
# status.car is written at most once per CAR_WRITE_S, so the blinker has reached status by then
STALK_S = CAR_WRITE_S + 0.5


def on_legs(legs, s: float, lateral: float = 0.) -> tuple[float, float, float]:
  """(lat, lon, heading) s m along the legs (test_route_doc.walk's geometry) and `lateral` m to the right; past the end, on
  along the last leg. Rounded to 1e-7 deg, so a last-digit difference in libm never reaches a fix."""
  lat, lon = ORIGIN
  heading = legs[0][0]
  for heading, meters in legs:
    if s <= meters:
      break
    lat, lon = (lat + meters * math.cos(math.radians(heading)) / METERS_PER_DEGREE,
                lon + meters * math.sin(math.radians(heading)) / (METERS_PER_DEGREE * math.cos(math.radians(lat))))
    s -= meters
  h = math.radians(heading)
  north, east = s * math.cos(h) - lateral * math.sin(h), s * math.sin(h) + lateral * math.cos(h)
  return round(lat + north / METERS_PER_DEGREE, 7), round(lon + east / (METERS_PER_DEGREE * math.cos(math.radians(lat))), 7), heading


def trip(route_id: str = TRIP, legs=LEGS, roads=ROADS, turns=TURNS, steps: list[dict] | None = None, **envelope) -> dict:
  """A v1 envelope as the app sends it: OSM-routed, named roads, the destination at the last vertex."""
  lat, lon = walk(legs)[-1][-1]
  extra = [{'road': road, **more} for road, more in zip(roads, steps or [{}] * len(roads), strict=True)]
  envelope = {'provider': 'valhalla_osrm', 'driving_side': 'right',
              'destination': {'lat': round(lat, 6), 'lon': round(lon, 6), 'name': 'Office'}, **envelope}
  return app_doc(legs, list(turns), extra, id=route_id, **envelope)


def line_doc(route_id: str, start: tuple[float, float], heading: float, meters: float = 300.) -> dict:
  """A one-step route from `start` along `heading`."""
  line = walk([(heading, meters)], start)[0]
  return {'v': 1, 'id': route_id, 'provider': 'valhalla_osrm', 'precision': 5,
          'route': {'seconds': 30, 'steps': [{'line': encode_polyline(line, 5), 'turn': 'Ahead', 'road': 'Pine St'}]}}


class Inline:
  """navd's parse worker (a one-thread pool) run inline: navd reads, parses and offers a document on the same tick, whatever
  the machine's load. On the worker thread a parse that has not finished when the tick collects is offered a tick later."""

  def submit(self, fn, *args) -> futures.Future:
    future: futures.Future = futures.Future()
    try:
      future.set_result(fn(*args))
    except Exception as e:
      future.set_exception(e)
    return future

  def shutdown(self, wait: bool = True, cancel_futures: bool = False) -> None:
    pass

  def finish(self) -> None:
    pass


class NextTick(Inline):
  """The worker as a slow parse runs on it: a document read on one tick is parsed after that tick, and navd offers it on the
  next. Used where the write between the two is a case (rerouting_after_navd_restart)."""

  def __init__(self) -> None:
    self.waiting: list[tuple[futures.Future, Callable, tuple]] = []

  def submit(self, fn, *args) -> futures.Future:
    future: futures.Future = futures.Future()
    self.waiting.append((future, fn, args))
    return future

  def finish(self) -> None:
    waiting, self.waiting = self.waiting, []
    for future, fn, args in waiting:
      done = super().submit(fn, *args)
      if done.exception() is None:
        future.set_result(done.result())
      else:
        future.set_exception(done.exception())


class SimCar(Sim):
  """test_executor's Sim with the tracker's GPS state settable (Sim reports a trusted fix on every tick), its clock kept to
  the microsecond."""
  gps = OK

  def tick(self, n: int = 1):
    g = None
    for _ in range(n):
      g = super().tick()
      self.now = round(self.now, 6)
    return g

  def progress(self):
    p = super().progress()
    return p if self.gps == OK else replace(p, gps_state=self.gps, trusted=False)


def prius() -> bytes:
  """CarParams as card writes them to CarParamsPersistent for the owner's 2016 Prius: opendbc's TOYOTA_PRIUS, without
  sunnypilot's interface setup (test_navd.prius_seen), which writes params of its own."""
  return interfaces[CAR.TOYOTA_PRIUS].get_non_essential_params(CAR.TOYOTA_PRIUS).to_bytes()


class Drive:
  """navd on a simulated clock, parked or driven, keeping every status document it writes (allow_nan=False: no NaN or
  infinity reaches the phone). car_seen: card has written CarParamsPersistent for the Prius (any device that has been
  onroad with it); False for a fresh device, which has never been onroad."""

  def __init__(self, boot: str = BOOT, t: float = CLOCK - 10., phone: int | None = 1, legs=LEGS, car_seen: bool = True,
               **rig_kw) -> None:
    self.t0, self.rig = t, None
    self.stack = contextlib.ExitStack()
    OPEN.append(self)  # run() closes it if the scenario fails
    for quiet in ('event', 'warning'):
      self.stack.enter_context(patch.object(navd_module.cloudlog, quiet))
    self.stack.enter_context(patch.object(link_module, 'wall_ms', self.wall_ms))
    if car_seen:  # before navd starts: it reads the key as it starts
      Params().put(CAR_PARAMS_PERSISTENT_KEY, prius(), block=True)
    self.engaged = True  # openpilot engaged onroad (status car.pilot Engaged); False: in P, not engageable (Off)
    self.rig = Rig(**rig_kw)
    self.rig.t = t
    self.rig.navd.link.boot = boot
    self.rig.navd.pool.shutdown()
    self.rig.navd.pool = Inline()
    self.docs: list[dict] = []
    status = self.rig.navd.link.status
    write = status.write

    def recorded(doc: dict, key: object, now: float, refresh: bool) -> bool:
      wrote = write(doc, key, now, refresh)
      if wrote:
        self.docs.append(json.loads(json.dumps(doc, allow_nan=False)))
      return wrote

    status.write = recorded
    self.rig.tick = self._rig_tick
    self.legs, self.lateral, self.south = legs, 0., 0.
    self.seat = Seat(self.rig, self._extra)
    self.rig.navd.tracker_factory = lambda doc, start_s: self.seat
    self.sim: SimCar | None = None
    if phone is not None:
      self.phone(phone)

  def _rig_tick(self, msgs: list = (), started: bool = True, dt: float = DT) -> None:
    """Rig.tick on a clock kept to the microsecond, so the monotonic readings in status carry no float drift. The parse runs
    inline, or just after the tick (NextTick), so there is no job to wait for."""
    rig = self.rig
    rig.t = round(rig.t + dt, 6)
    selfdrive = [self._selfdrive(rig.t)] if started and rig.selfdrive else []
    rig.sm.update_msgs(rig.t, [device_state(rig.t, started), *selfdrive, *msgs])
    rig.navd.tick(rig.t)
    rig.navd.pool.finish()

  def _selfdrive(self, t: float):
    if self.engaged:
      return selfdrive_state(t)
    msg = messaging.new_message('selfdriveState', valid=True)  # enabled and engageable False: the car is in P
    msg.logMonoTime = int(t * 1e9)
    return msg.as_reader()

  def wall_ms(self) -> int:
    return WALL_MS + round(((self.rig.t if self.rig is not None else self.t0) - CLOCK) * 1000)

  def close(self) -> None:
    if self in OPEN:
      OPEN.remove(self)
      if self.rig is not None:
        self.rig.close()
      self.stack.close()

  def phone(self, connected: int) -> None:
    self.rig.params.put(PHONE_KEY, HELLO, block=True)
    self.rig.params.put(BLE_STATUS_KEY, {'enabled': True, 'connected': connected}, block=True)

  def _extra(self, t: float) -> list:
    msgs = [manager_state(t)]
    lat, lon, heading = on_legs(self.legs, self.sim.s, self.lateral)
    lat = round(lat - self.south / METERS_PER_DEGREE, 7)
    msgs.append(gps_message('gpsLocationExternal', t, lat, lon, speed=self.sim.v, bearing=heading))
    return msgs

  # The clock

  def start(self, s: float = 20., v: float = 10., **kw) -> SimCar:
    """Onroad from CLOCK: the simulated car s m along the route at v m/s. Its model and car act on the route's first turn,
    or on the legs' own route while navd holds none."""
    assert self.rig.t < CLOCK
    route = self.rig.navd.link.route
    maneuvers = route.maneuvers if route is not None else prepare(json.dumps(trip(legs=self.legs)).encode()).maneuvers
    self.sim = SimCar(maneuvers, v=v, s=s, **kw)
    self.sim.ex = self.seat
    return self.sim

  def adopt(self, sim: SimCar) -> None:
    """Drive on with another navd's simulated car (a navd restart): the clock carries on."""
    self.sim, sim.ex = sim, self.seat

  def park(self, seconds: float, dt: float = 0.5) -> None:
    self.rig.run(seconds, started=False, dt=dt)

  def drive(self, seconds: float) -> None:
    self.sim.tick(round(seconds / DT))

  def until(self, done: Callable[[], bool], seconds: float = 30.) -> None:
    t_end = self.rig.t + seconds
    while not done():
      if self.rig.t >= t_end:
        raise LookupError(f'condition not reached within {seconds} s')
      self.tick()

  def tick(self) -> None:
    if self.sim is None:
      self.park(0.5)
    else:
      self.sim.tick()

  def send(self, doc: object) -> None:
    """The phone writes the route param; navd polls, parses and offers it."""
    self.rig.params.put(ROUTE_KEY, doc, block=True)
    self.rig.navd.next_poll = -math.inf
    for _ in range(2):
      self.tick()
    assert self.rig.navd.job is None

  @property
  def mark(self) -> int:
    return len(self.docs)

  def first(self, match: Callable[[dict], bool], since: int | None = None, seconds: float = 30.) -> dict:
    """The first document written since `since` (default: now) that matches, ticking on for up to `seconds`."""
    k = self.mark if since is None else since
    t_end = self.rig.t + seconds
    while True:
      for doc in self.docs[k:]:
        if match(doc):
          return doc
      k = self.mark
      if self.rig.t >= t_end:
        raise LookupError(f'no status document matched within {seconds} s')
      self.tick()


# Matchers

def state(name: str, reason: object = ...) -> Callable[[dict], bool]:
  return lambda doc: doc['route']['state'] == name and (reason is ... or doc['route']['reason'] == reason)


def phase(name: str, signal: object = ...) -> Callable[[dict], bool]:
  def match(doc: dict) -> bool:
    nxt = doc['next']
    return nxt is not None and nxt['phase'] == name and (signal is ... or (nxt['signal'] or {}).get('state') == signal)
  return match


def signal(name: str | None, blinker: object = ...) -> Callable[[dict], bool]:
  """next.signal.state is `name` (None: next.signal is null under a non-null next), and car.blinker is `blinker` if given."""
  def match(doc: dict) -> bool:
    nxt = doc['next']
    if nxt is None or (nxt['signal'] or {}).get('state') != name:
      return False
    return blinker is ... or (doc['car'] or {}).get('blinker') == blinker
  return match


def alert(text: str) -> Callable[[dict], bool]:
  return lambda doc: doc['alert'] is not None and doc['alert']['text'] == text


# Scenarios: each runs one drive and returns its cases

def following(drive: Drive, seconds: float = 4.) -> None:
  """trip-1 sent parked, then driven from 20 m along it at 10 m/s, its first turn 280 m ahead."""
  drive.park(1.)
  drive.send(trip())
  drive.start()
  drive.drive(seconds)


def fresh() -> dict[str, dict]:
  """A fresh device: navd started, parked, and no car seen yet (no CarParamsPersistent), so vehicle is null."""
  d = Drive(car_seen=False)
  d.park(1.)
  out = {'idle_parked': d.first(state('idle'), since=0)}
  d.close()
  return out


def parked() -> dict[str, dict]:
  d = Drive()
  d.park(1.)
  d.send(trip())
  out = {'active_parked_accepted': d.first(state('active'), since=0)}
  k = d.mark
  d.park(1800., dt=60.)
  out['ended_expired'] = d.first(state('ended', 'expired'), since=k, seconds=120.)
  d.close()
  return out


def held() -> dict[str, dict]:
  d = Drive()
  d.park(1.)
  k = d.mark
  d.send(trip('google-1', provider='google_routes_v2'))
  out = {'held_provider_parked': d.first(state('held', 'provider'), since=k)}
  d.close()
  return out


def parked_blinker() -> dict[str, dict]:
  """Ignition on with no route, the car standing in P (openpilot not engageable): the owner holds the stalk left to check
  the comma reads it (0x614). status.car comes with the ignition (carState), so the document is onroad."""
  d = Drive()
  d.engaged = False
  d.park(1.)
  sim = d.start(v=0.)
  d.drive(1.)
  k = d.mark
  sim.blinkers = (True, False)
  d.drive(STALK_S)
  out = {'idle_parked_blinker_left': d.first(lambda doc: doc['route']['state'] == 'idle' and (doc['car'] or {}).get('blinker') == 'Left',
                                             since=k, seconds=0.)}
  assert sim.s == 20. and out['idle_parked_blinker_left']['car']['pilot'] == 'Off', (sim.s, out['idle_parked_blinker_left']['car'])
  d.close()
  return out


def no_route_onroad() -> dict[str, dict]:
  d = Drive()
  d.park(1.)
  d.start()
  out = {'idle_onroad': d.first(lambda doc: doc['onroad'] and doc['route']['state'] == 'idle', since=0)}
  d.drive(3.)
  k = d.mark
  lat, lon = walk(LEGS)[-1][-1]
  d.send({'v': 1, 'id': 'dest-1', 'destination': {'lat': round(lat, 6), 'lon': round(lon, 6), 'name': 'Office'}})
  out['pending_destination'] = d.first(state('pending'), since=k)
  d.close()
  return out


def big_doc() -> dict:
  doc = trip('too-big')
  doc['pad'] = ''
  doc['pad'] = 'x' * (60_001 - doc_size(doc))
  assert doc_size(doc) == 60_001
  return doc


def polyline_doc() -> dict:
  doc = trip('bad-line')
  doc['route']['steps'][1]['line'] = encode_polyline([ORIGIN])  # one point
  return doc


def gap_doc() -> dict:
  doc = trip('gap-1')
  shifted = [(lat + 20 / METERS_PER_DEGREE, lon) for lat, lon in walk(LEGS)[1]]
  doc['route']['steps'][1]['line'] = encode_polyline(shifted)  # starts 20 m from where the first step ends
  return doc


def format_doc() -> dict:
  doc = trip('bad-name')
  doc['destination']['name'] = 'x' * 257
  return doc


# what the phone sends while the car follows trip-1, before its first turn; and the rejection cause it draws
REFUSED: dict[str, tuple[Callable[[], object], str]] = {
  'rejected_version': (lambda: {'v': 9, 'id': 'future-1'}, 'version'),
  'rejected_size': (big_doc, 'size'),
  'rejected_format': (format_doc, 'format'),
  'rejected_format_no_id': (lambda: {'v': 1, 'gz': 'not base64!'}, 'format'),
  'rejected_polyline': (polyline_doc, 'polyline'),
  'rejected_gap': (gap_doc, 'gap'),
  'rejected_empty': (lambda: {'v': 1, 'id': 'empty-1'}, 'empty'),
  'rejected_provider_onroad': (lambda: trip('google-1', provider='google_routes_v2', parent=TRIP), 'provider'),
  'rejected_not_parent': (lambda: trip('trip-9'), 'notParent'),
}


def refused(name: str) -> Callable[[], dict[str, dict]]:
  make, cause = REFUSED[name]

  def scenario() -> dict[str, dict]:
    d = Drive()
    following(d)
    k = d.mark
    d.send(make())
    out = {name: d.first(state('rejected', cause), since=k)}
    d.close()
    return out
  return scenario


def far_and_behind() -> dict[str, dict]:
  """Onroad, routes parsed with the car's pose: one that starts 5 km away, one that runs back the way the car came."""
  out = {}
  for name, cause in (('rejected_far_from_car', 'farFromCar'), ('rejected_starts_behind', 'startsBehind')):
    d = Drive()
    following(d)
    lat, lon, _ = on_legs(LEGS, d.sim.s)
    doc = (line_doc('far-1', (lat - FAR_M / METERS_PER_DEGREE, lon), 0.) if cause == 'farFromCar' else
           line_doc('behind-1', (lat, lon), 180.) | {'parent': TRIP})
    k = d.mark
    d.send(doc)
    out[name] = d.first(state('rejected', cause), since=k)
    d.close()
  return out


def athena() -> dict[str, dict]:
  d = Drive()
  following(d)
  k = d.mark
  d.rig.params.put(DESTINATION_KEY, {'latitude': 32.71, 'longitude': -117.09}, block=True)
  out = {'rejected_not_parent_athena': d.first(state('rejected', 'notParent'), since=k)}
  d.close()
  return out


def navd_error() -> dict[str, dict]:
  d = Drive()
  following(d)
  k = d.mark
  failure = RuntimeError('injected parse failure')
  with patch.object(navd_module, 'prepare', side_effect=failure), patch.object(navd_module.cloudlog, 'exception'):
    d.send(trip('trip-2', parent=TRIP))
    out = {'rejected_error': d.first(state('rejected', 'error'), since=k)}
  d.close()
  return out


def off_route(d: Drive) -> None:
  """The car leaves the route: 40 m right of it, the tracker latched off route for one tick."""
  d.lateral, d.sim.off_route = 40., LATERAL
  d.tick()
  d.sim.off_route = None


def reroute() -> dict[str, dict]:
  """Off route, then answers from the phone: a wrong seq, no answers and a wrong parent, the abandoned id, the right one."""
  d = Drive()
  following(d)
  k = d.mark
  off_route(d)
  out = {'rerouting_off_route': d.first(state('rerouting', 'offRoute'), since=k)}
  d.drive(1.)
  for name, doc, cause in (('rejected_stale_answer', trip('trip-2', answers=2, parent=TRIP), 'stale'),
                           ('rejected_not_parent_answer', trip('trip-2', parent='trip-0'), 'notParent'),
                           ('rejected_abandoned', trip(TRIP, answers=1), 'abandoned')):
    k = d.mark
    d.send(doc)
    out[name] = d.first(state('rejected', cause), since=k)
    assert out[name]['request'] is not None
  d.lateral = 0.
  k = d.mark
  d.send(trip('trip-2', answers=1, parent=TRIP))
  out['active_rerouted'] = d.first(state('active'), since=k)
  d.close()
  return out


def no_answer() -> dict[str, dict]:
  d = Drive()
  following(d)
  off_route(d)
  d.lateral = 0.
  out = {'suspended_no_new_route': d.first(state('suspended', 'noNewRoute'), seconds=REROUTE_TIMEOUT_S + 2.)}
  k = d.mark
  d.send(trip('trip-2', answers=1, parent=TRIP))
  out['active_resumed_late_answer'] = d.first(state('active'), since=k)
  d.close()
  return out


def phone_lost() -> dict[str, dict]:
  d = Drive()
  following(d)
  d.phone(0)
  out = {'active_phone_lost': d.first(lambda doc: doc['phone']['state'] == 'lost', seconds=2.)}
  off_route(d)
  out['suspended_phone_lost'] = d.first(state('suspended', 'phoneLost'), seconds=REROUTE_TIMEOUT_S + 2.)
  d.close()
  return out


def gps_lost() -> dict[str, dict]:
  d = Drive()
  following(d)
  d.sim.gps = LOST
  out = {'suspended_gps_lost': d.first(state('suspended', 'gpsLost'), seconds=2.)}
  d.close()
  return out


def repeated() -> dict[str, dict]:
  d = Drive()
  following(d)
  for seq in (1, 2):
    off_route(d)
    d.drive(1.)
    d.lateral = 0.
    d.send(trip(f'trip-{seq + 1}', answers=seq, parent=f'trip-{seq}'))
    d.drive(1.)
  k = d.mark
  off_route(d)
  out = {'ended_repeated_reroutes': d.first(state('ended', 'repeatedReroutes'), since=k, seconds=2.)}
  d.close()
  return out


def cancelled() -> dict[str, dict]:
  """The phone's cancel of trip-1, then trip-1 sent again, as an app that resends a route on reconnect: a route the car
  ended is abandoned, and the resend is refused."""
  d = Drive()
  following(d)
  k = d.mark
  d.send({'v': 1, 'cancel': True, 'id': TRIP})
  out = {'ended_cancelled': d.first(state('ended', 'cancelled'), since=k)}
  k = d.mark
  d.send(trip())
  out['rejected_abandoned_after_cancel'] = d.first(state('rejected', 'abandoned'), since=k)
  d.close()
  return out


def corner_signalled() -> dict[str, dict]:
  """The right turn onto Oak St, approached at 12 m/s from 180 m. The driver signals a second after the prompt and lets the
  stalk go once the car has committed; as the turn starts, before the vertex, the phone sends a replacement, which waits for
  the turn's cap and over-rotation watch to end, then takes over from where the car is (link.carried_start)."""
  d = Drive()
  d.park(1.)
  d.send(trip())
  sim = d.start(s=120., v=12.)
  out = {'active_cruising': d.first(phase('pending'), since=0)}
  out['active_prepare'] = d.first(phase('prepare'))
  out['active_armed_signal_wanted'] = d.first(phase('armed', 'wanted'))
  d.drive(1.)
  sim.blinkers = (False, True)
  out['active_armed_signal_on'] = d.first(phase('armed', 'on'))
  out['active_committed'] = d.first(phase('committed'))
  sim.blinkers = (False, False)
  out['active_executing'] = d.first(phase('executing'))
  assert sim.d > 0., sim.d
  k = d.mark
  d.send(trip('trip-2', parent=TRIP))
  out['replace_pending'] = d.first(state('replace_pending'), since=k)
  out['active_replacement_taken_over'] = d.first(lambda doc: doc['route']['id'] == 'trip-2' and doc['route']['state'] == 'active')
  d.close()
  return out


def corner_unsignalled() -> dict[str, dict]:
  d = Drive()
  d.park(1.)
  d.send(trip())
  d.start(s=120., v=12.)
  out = {'active_signal_late': d.first(lambda doc: doc['next'] is not None and (doc['next']['signal'] or {}).get('state') == 'late',
                                       since=0)}
  out['active_done'] = d.first(phase('done'))
  d.close()
  return out


def corner_cancelled() -> dict[str, dict]:
  """The right turn onto Oak St as in corner_signalled. The driver signals a second after the prompt and cancels the stalk
  STALK_S later, before turn-in: the prompt is wanted again. Still unsignalled at turn-in it latches late, and stays late
  when the driver signals once the car has committed."""
  d = Drive()
  d.park(1.)
  d.send(trip())
  sim = d.start(s=120., v=12.)
  d.first(phase('armed', 'wanted'), since=0)
  d.drive(1.)
  sim.blinkers = (False, True)
  on = d.first(phase('armed', 'on'))
  d.drive(STALK_S)
  k = d.mark
  sim.blinkers = (False, False)
  out = {'active_armed_signal_cancelled': d.first(signal('wanted', None), since=k)}
  assert d.docs[d.docs.index(out['active_armed_signal_cancelled']) - 1] is on  # the write before it is the signal on
  d.first(signal('late', None))
  k = d.mark
  sim.blinkers = (False, True)
  d.drive(STALK_S)
  out['active_signal_late_then_signalled'] = d.first(signal('late', 'Right'), since=k, seconds=0.)
  d.close()
  return out


def pair(name: str, second: str, held: bool) -> Callable[[], dict[str, dict]]:
  """The right onto Oak St, then `second` onto Elm St PAIR_GAP_M on, approached at 12 m/s from 180 m. The driver signals a
  second after the right's prompt, and lets the stalk go once the car has committed, or holds it on (`held`), as a stalk
  the wheel has not cancelled yet: a Toyota stalk self-cancels only as the wheel comes back, after the executor marks the
  turn done. The case is the write on the tick the right is done: next still shows the right (to 10 m past its vertex),
  and next.signal already the prompt of the turn onto Elm St, due at once so close."""
  legs = LEFT_PAIR_LEGS if second == 'Left' else RIGHT_PAIR_LEGS

  def scenario() -> dict[str, dict]:
    d = Drive(legs=legs)
    d.park(1.)
    d.send(trip(legs=legs, turns=('Ahead', 'Right', second)))
    sim = d.start(s=120., v=12.)
    d.first(phase('armed', 'wanted'), since=0)
    d.drive(1.)
    sim.blinkers = (False, True)
    d.first(phase('committed'))
    if not held:
      sim.blinkers = (False, False)
    k = d.mark
    out = {name: d.first(lambda doc: doc['next'] is not None and doc['next']['phase'] == 'done' and
                         (doc['next']['signal'] or {}).get('road') == ROADS[2], since=k)}
    nxt = out[name]['next']
    assert (nxt['step'], nxt['road'], nxt['signal']['side']) == (1, ROADS[1], second.lower()), nxt
    assert sim.blinkers == ((False, True) if held else (False, False))
    d.close()
    return out
  return scenario


def lose_gps(d: Drive) -> None:
  d.sim.gps = LOST


def prompt_lost(name: str, lose: Callable[[Drive], None]) -> Callable[[], dict[str, dict]]:
  """The right turn's prompt up (signal wanted), then the car leaves the route (off_route), or GPS is lost (lose_gps):
  rerouting or suspended, the car plays no prompt. The write on that tick still shows the turn armed, with no signal."""

  def scenario() -> dict[str, dict]:
    d = Drive()
    d.park(1.)
    d.send(trip())
    d.start(s=120., v=12.)
    up = d.first(phase('armed', 'wanted'), since=0)
    k = d.mark
    lose(d)
    out = {name: d.first(signal(None), since=k, seconds=2.)}
    assert d.docs[d.docs.index(out[name]) - 1] is up and name.startswith(out[name]['route']['state']), out[name]['route']
    d.close()
    return out
  return scenario


def skipped() -> dict[str, dict]:
  """The right turn approached at 17 m/s by a car that does not slow: too fast to turn."""
  d = Drive()
  d.park(1.)
  d.send(trip())
  d.start(s=60., v=17., follow_cap=False)
  out = {'rerouting_skipped_turn': d.first(state('rerouting', 'skippedTurn'), since=0)}
  d.close()
  return out


def missed() -> dict[str, dict]:
  """The right turn, and a model that never takes the pulse: the car goes straight on. The phone answers the reroute request
  at once, from request.pose on along the car's road: the answer waits while the missed turn's cap winds down (navd's
  WIND_HOLD_S), and status names it in route.waiting while the route stays rerouting with the request open."""
  d = Drive()
  d.park(1.)
  d.send(trip())
  d.start(s=120., v=12., responds=False)
  out = {'rerouting_missed_turn': d.first(state('rerouting', 'missedTurn'), since=0, seconds=60.)}
  pose = out['rerouting_missed_turn']['request']['pose']
  k = d.mark
  d.send(line_doc('trip-2', (pose['lat'], pose['lon']), 0.) | {'answers': 1, 'parent': TRIP})
  out['rerouting_answer_waiting'] = d.first(lambda doc: doc['route']['waiting'] == 'trip-2', since=k, seconds=0.)
  assert out['rerouting_answer_waiting']['route']['state'] == 'rerouting', out['rerouting_answer_waiting']['route']
  d.close()
  return out


def manual() -> dict[str, dict]:
  """The phone marks the right turn manual: the car announces it and leaves it to the driver."""
  d = Drive()
  d.park(1.)
  d.send(trip(steps=[{}, {'manual': True}, {}]))
  d.start(s=20., v=12.)
  out = {'active_manual_handback': d.first(alert('Turn ahead: you take it'), since=0, seconds=60.)}
  d.close()
  return out


def lane_change() -> dict[str, dict]:
  """A left turn from a pocket on a 2+2 arterial, the car in the curb lane: the car asks for the left lane, the driver
  signals, and the model runs the change."""
  d = Drive(legs=LANE_LEGS)
  d.park(1.)
  d.send(trip(legs=LANE_LEGS, turns=('Ahead', 'Left', 'Right'), steps=[{}, {'lanes': POCKET, 'lane_count': 3}, {}]))
  sim = d.start(s=50., v=13.4, v_set=13.4, lines='twoWayCurb')
  out = {'active_lane_waiting': d.first(lambda doc: doc['lane']['stage'] == 'Waiting', since=0)}
  d.until(lambda: d.rig.navd.guidance.lane_need == 'left' and d.rig.navd.guidance.lane_ok)
  k = d.mark
  sim.blinkers = (True, False)
  d.drive(STALK_S)
  out['active_lane_waiting_signalled'] = d.first(lambda doc: doc['lane']['stage'] == 'Waiting' and doc['car']['blinker'] == 'Left',
                                                 since=k, seconds=0.)
  sim.lcs = 'laneChangeStarting'
  out['active_lane_changing'] = d.first(lambda doc: doc['lane']['stage'] == 'Changing', since=k)
  d.close()
  return out


def arrival() -> dict[str, dict]:
  d = Drive(legs=ARRIVAL_LEGS)
  d.park(1.)
  d.send(trip('trip-arrive', legs=ARRIVAL_LEGS, roads=ROADS[:2], turns=TURNS[:2]))
  d.start(s=120., v=12.)
  out = {'arrived': d.first(state('arrived'), since=0, seconds=60.)}
  out['arrived_route_cleared'] = d.first(lambda doc: doc['route']['state'] == 'arrived' and doc['progress'] is None)
  d.close()
  return out


def no_profile() -> dict[str, dict]:
  broken = tuning.ProfileError('provisional.json: schema must be 1, got 2')
  with patch.object(navd_module.tuning, 'ProfileTracker', side_effect=broken), patch.object(navd_module.cloudlog, 'exception'):
    d = Drive()
  with patch.object(navd_module.cloudlog, 'error'):
    following(d, 0.)
    out = {'active_no_profile_handback': d.first(alert(NO_PROFILE.text1), since=0)}
  d.close()
  return out


def first_fix_far() -> dict[str, dict]:
  """A route stored parked, and the next drive starts 5 km from it: the first fix fails the near-car check."""
  d = Drive()
  d.park(1.)
  d.send(trip())
  d.south = FAR_M
  d.start()
  out = {'rerouting_far_at_first_fix': d.first(state('rerouting', 'farFromCar'), since=0)}
  d.close()
  return out


def restart() -> dict[str, dict]:
  """navd restarts (navigation switched off and on) while a reroute request is open. The new navd reopens the request at its
  first tick, before its parse of the route param (one tick late, NextTick) gives the abandoned route back."""
  d = Drive()
  following(d)
  off_route(d)
  d.lateral = 0.
  d.drive(1.)
  d.close()
  again = Drive(boot=BOOT_RESTARTED, t=d.rig.t)
  again.rig.navd.pool = NextTick()
  again.adopt(d.sim)
  again.tick()
  out = {'rerouting_after_navd_restart': again.first(state('rerouting'), since=0)}
  out['rerouting_after_navd_restart_read_back'] = again.first(lambda doc: doc['route'].get('provider') is not None, since=0)
  again.close()
  return out


SCENARIOS: tuple[Callable[[], dict[str, dict]], ...] = (
  fresh, parked, held, parked_blinker, no_route_onroad, *(refused(name) for name in REFUSED), far_and_behind, athena, navd_error,
  reroute, no_answer, phone_lost, gps_lost, repeated, cancelled, corner_signalled, corner_unsignalled, corner_cancelled,
  pair('active_done_left_prompt', 'Left', held=False), pair('active_done_right_stalk_held', 'Right', held=True),
  prompt_lost('rerouting_off_route_after_prompt', off_route), prompt_lost('suspended_gps_lost_after_prompt', lose_gps), skipped,
  missed, manual, lane_change, arrival, no_profile, first_fix_far, restart)


def run(scenario: Callable[[], dict[str, dict]]) -> dict[str, dict]:
  """One scenario under its own OpenpilotPrefix. Its drives are closed, and their patches undone, even when it fails."""
  with OpenpilotPrefix():
    try:
      return scenario()
    finally:
      while OPEN:
        OPEN[-1].close()


def generate() -> dict[str, bytes]:
  """Every case's file content, by case name."""
  out: dict[str, bytes] = {}
  for scenario in SCENARIOS:
    for name, doc in run(scenario).items():
      assert name not in out, name
      out[name] = serialize(doc)
  return dict(sorted(out.items()))


def serialize(doc: dict) -> bytes:
  return (json.dumps(doc, indent=2, ensure_ascii=False, allow_nan=False) + '\n').encode()


def write(outdir: Path) -> dict[str, bytes]:
  outdir.mkdir(parents=True, exist_ok=True)
  files = generate()
  for name, data in files.items():
    (outdir / f'{name}.json').write_bytes(data)
  return files


def main(argv: list[str]) -> int:
  outdir = Path(argv[0]) if argv else FIXTURES
  files = write(outdir)
  print(f'{len(files)} status documents in {outdir}')
  stray = sorted(p.name for p in outdir.glob('*.json') if p.stem not in files)
  if stray:
    print('not a case (remove them):', ' '.join(stray))
  return 0


if __name__ == '__main__':
  sys.exit(main(sys.argv[1:]))
