"""The golden TurnPilotNavStatus corpus (fixtures/status/, written by openpilot/tools/turnpilot/golden_status.py) against the
car's navd.

- Regenerating every case from the real navd gives the stored files byte for byte, so the documents the app tests against
  cannot drift from what the car writes. On a mismatch: python -m openpilot.tools.turnpilot.golden_status, then review the diff
  against CONTRACT.md before committing it.
- Every stored document validates against schemas/status.v1.json, and its file name starts with its route.state.
- The directory holds exactly the cases, and README.md names each of them.
- Together the documents cover every route.state, next.phase and next.signal state, both lane stages with the blinker, every
  rejection cause the car can produce, both request kinds, a navd restart and a lost phone.
- They show the owner's Prius in vehicle once a car has been seen, and null on a fresh device; the blinker parked with no
  route; the turn prompt against the blinker (wanted, on, late, and late with the blinker on after turn-in), never wanted
  with its own side's blinker on, a stalk still on from the turn just done included; the prompt of the maneuver after a
  turn just done, while next still shows that turn; and no prompt while the route is rerouting or suspended, also where
  one was up.
- route.running names the route the car drives, also while status shows a refused document, and is null when it drives
  none; route.waiting names a document held for the turn to wind down (a replacement, and a reroute answer after a missed
  turn); route.turns is car only while TurnPilot steers the route's turns; a route request carries its destination; and a
  route the car ended is abandoned, so a resend of it is refused.
"""
import json
import re
import unittest

from openpilot.tools.turnpilot import golden_status
from openpilot.turnpilot.nav.route_doc import ABANDONED, CAUSES
from openpilot.turnpilot.nav.tests import mini_schema

FIXTURES = golden_status.FIXTURES
PRIUS = {'fingerprint': 'TOYOTA_PRIUS', 'brand': 'toyota', 'name': 'Toyota Prius 2016'}  # navd.vehicle_section's
STATUS_SCHEMA = mini_schema.load('status.v1.json')
NAVD_ERROR = 'error'  # link.unusable: navd failed on a document (a navd bug), not a parse cause


def enum(*path: str) -> set[str]:
  node = STATUS_SCHEMA
  for key in path:
    node = node['properties'][key]
  return set(node['enum'])


def stored() -> dict[str, dict]:
  return {p.stem: json.loads(p.read_text()) for p in sorted(FIXTURES.glob('*.json'))}


class TestGoldenStatus(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.generated = golden_status.generate()
    cls.docs = stored()

  def test_regenerated_documents_are_byte_identical(self):
    for name, data in self.generated.items():
      with self.subTest(name=name):
        path = FIXTURES / f'{name}.json'
        self.assertTrue(path.is_file(), f'{path.name} missing: python -m openpilot.tools.turnpilot.golden_status')
        # on a mismatch: python -m openpilot.tools.turnpilot.golden_status, then review the diff against CONTRACT.md
        self.assertEqual(data.decode(), path.read_text(), name)

  def test_directory_holds_exactly_the_cases(self):
    self.assertEqual(set(self.docs), set(self.generated))
    self.assertGreaterEqual(len(self.docs), 40)

  def test_every_document_validates_against_the_schema(self):
    for name, doc in self.docs.items():
      with self.subTest(name=name):
        mini_schema.validate(doc, STATUS_SCHEMA)

  def test_file_name_says_the_state(self):
    for name, doc in self.docs.items():
      with self.subTest(name=name):
        state = doc['route']['state']
        self.assertTrue(name == state or name.startswith(f'{state}_'), f'{name} holds route.state {state}')

  def test_readme_lists_every_case(self):
    readme = (FIXTURES / 'README.md').read_text()
    listed = set(re.findall(r'`([a-z_]+)\.json`', readme))
    self.assertEqual(listed, set(self.docs))

  def test_coverage(self):
    docs = list(self.docs.values())
    self.assertEqual({d['route']['state'] for d in docs}, enum('route', 'state'))
    self.assertEqual({d['next']['phase'] for d in docs if d['next']}, enum('next', 'phase'))
    signals = {d['next']['signal']['state'] for d in docs if d['next'] and d['next']['signal']}
    self.assertEqual(signals, set(STATUS_SCHEMA['properties']['next']['properties']['signal']['properties']['state']['enum']))
    lanes = {(d['lane']['stage'], d['car']['blinker'] is not None) for d in docs if d['lane']['need'] != 'none'}
    self.assertLessEqual({('Waiting', False), ('Waiting', True), ('Changing', True)}, lanes)
    rejected = {d['route']['reason'] for d in docs if d['route']['state'] == 'rejected'}
    self.assertEqual(rejected, {*CAUSES, NAVD_ERROR})
    self.assertIn(None, {d['route']['id'] for d in docs if d['route']['state'] == 'rejected'})  # a refused document with no id
    self.assertEqual({d['request']['kind'] for d in docs if d['request']}, {'route', 'reroute'})
    self.assertTrue(all('pose' in d['request'] for d in docs if d['request']))  # the phone always gets the car's pose
    self.assertTrue(any(d['request']['avoid'] for d in docs if d['request']))
    self.assertTrue(any(d['abandoned'] for d in docs))
    self.assertEqual({d['phone']['state'] for d in docs}, {'ok', 'lost'})
    self.assertEqual({d['boot'] for d in docs}, {golden_status.BOOT, golden_status.BOOT_RESTARTED})
    restarted = [d for d in docs if d['boot'] == golden_status.BOOT_RESTARTED]
    self.assertEqual({d['route']['executable'] for d in restarted}, {False, True})  # before and after the route is read back
    self.assertEqual({d['onroad'] for d in docs}, {False, True})
    # next.signal for the maneuver after the one next shows (up to 10 m past a turn), while wanted and while on (review3 L4)
    ahead = {d['next']['signal']['state'] for d in docs if d['next'] and d['next']['signal'] and
             (d['next']['signal']['side'], d['next']['signal']['road']) != (d['next']['side'], d['next']['road'])}
    self.assertLessEqual({'wanted', 'on'}, ahead)
    self.assertEqual({d['route']['turns'] for d in docs}, {'car', 'driver'})
    self.assertEqual({d['route']['state'] for d in docs if d['route']['waiting']}, {'replace_pending', 'rerouting'})
    self.assertEqual({d['request']['kind'] for d in docs if d['request'] and d['request']['destination']}, {'route'})
    rejected_running = [d['route']['running'] for d in docs if d['route']['state'] == 'rejected']
    self.assertIn(None, rejected_running)  # a refused document while the car drives no route
    self.assertTrue(any(d['route']['running'] not in (None, d['route']['id']) for d in docs if d['route']['state'] == 'rejected'))

  def test_vehicle(self):
    # the owner's 2016 Prius once card has seen it (CarParamsPersistent); null only on a fresh device, which has never been
    # onroad (card writes the key as the first drive starts)
    vehicles = [d['vehicle'] for d in self.docs.values()]
    self.assertIn(None, vehicles)
    self.assertIn(PRIUS, vehicles)
    self.assertTrue(all(v in (None, PRIUS) for v in vehicles))
    self.assertFalse([name for name, d in self.docs.items() if d['vehicle'] is None and d['onroad']])

  def test_parked_blinker(self):
    # ignition on and parked with no route, the owner checks the stalk's read (0x614): car.blinker, openpilot not engaged
    parked = [d for d in self.docs.values() if d['route']['state'] == 'idle' and d['onroad'] and d['progress'] is None and
              d['car'] is not None and d['car']['blinker'] == 'Left' and d['car']['pilot'] != 'Engaged']
    self.assertTrue(parked)

  def test_signal_against_the_blinker(self):
    # until turn-in next.signal follows the same-side blinker; at turn-in it latches, so a signal after it stays late. A
    # blinker on the prompt's side always answers it, a stalk still on from the turn just done included (review3 L1: held
    # through two rights, it signals the second): never wanted with that blinker on
    seen = {(d['next']['signal']['state'], d['car']['blinker'] == d['next']['signal']['side'].capitalize())
            for d in self.docs.values() if d['next'] and d['next']['signal']}
    self.assertLessEqual({('wanted', False), ('on', True), ('late', False), ('late', True)}, seen)
    self.assertNotIn(('wanted', True), seen)
    # the right onto Oak St just done, its stalk still on: the next right's prompt, already up, is on from the done tick
    held = self.docs['active_done_right_stalk_held']
    nxt, sig = held['next'], held['next']['signal']
    self.assertEqual((nxt['side'], nxt['road'], nxt['phase']), ('right', 'Oak St', 'done'))
    self.assertEqual((sig['side'], sig['road'], sig['state'], held['car']['blinker']), ('right', 'Elm St', 'on', 'Right'))

  def test_signal_names_the_maneuver_after_a_turn_just_done(self):
    # up to 10 m past a turn next still shows it, while next.signal is already the prompt of the maneuver after it: the app
    # takes side and road from next.signal (review3 L4)
    left = self.docs['active_done_left_prompt']
    nxt, sig = left['next'], left['next']['signal']
    self.assertEqual((nxt['side'], nxt['road'], nxt['phase']), ('right', 'Oak St', 'done'))
    self.assertEqual((sig['side'], sig['road'], sig['text'], sig['state']), ('left', 'Elm St', 'Signal left: Elm St', 'wanted'))
    self.assertIsNone(left['car']['blinker'])
    self.assertTrue(-10. <= left['progress']['m_to_next'] < 0., left['progress'])  # past the right's vertex

  def test_signal_off_before_turn_in_is_wanted_again(self):
    # the same approach as active_armed_signal_on, further on: the driver let the stalk go before turn-in
    on, off = self.docs['active_armed_signal_on'], self.docs['active_armed_signal_cancelled']
    self.assertEqual((off['next']['phase'], off['next']['signal']['state'], off['car']['blinker']), ('armed', 'wanted', None))
    self.assertLess(off['progress']['m_to_next'], on['progress']['m_to_next'])

  def test_no_signal_unless_the_route_executes(self):
    # the car plays no prompt while rerouting or suspended, also for a maneuver whose prompt was up (armed or committed)
    idle = [d for d in self.docs.values() if d['route']['state'] in ('rerouting', 'suspended')]
    self.assertTrue(all(d['next'] is None or d['next']['signal'] is None for d in idle))
    prompted = {d['route']['state'] for d in idle if d['next'] and d['next']['phase'] in ('armed', 'committed')}
    self.assertEqual(prompted, {'rerouting', 'suspended'})

  def test_replacement_sent_before_the_vertex(self):
    # trip-2 is sent as the turn starts, before its vertex, and takes over once the turn winds down, from where the car is
    # (link.carried_start): its alert is not a "New route" naming the turn the car has just taken
    sent, took = self.docs['replace_pending'], self.docs['active_replacement_taken_over']
    self.assertEqual((sent['next']['phase'], sent['route']['id']), ('executing', golden_status.TRIP))
    self.assertGreater(sent['progress']['m_to_next'], 0.)
    self.assertEqual(took['alert']['text'], 'Route accepted')

  def test_running_names_the_route_the_car_drives(self):
    # route.running is route.id while the car drives that route (executing, rerouting or suspended, arrived until final, or
    # read back after a navd restart), null when it drives none (idle, pending, held, ended, arrived once final). While
    # status shows a refused document it names the route that keeps running: trip-1, or none after the route ended
    for name, d in self.docs.items():
      r = d['route']
      with self.subTest(name=name):
        if r['state'] == 'rejected':
          self.assertEqual(r['running'], None if d['progress'] is None else golden_status.TRIP)
        else:
          drives = r.get('executable') or r['state'] in ('rerouting', 'suspended')
          self.assertEqual(r['running'], r['id'] if drives else None)

  def test_waiting_names_a_document_held_for_the_turn(self):
    # a replacement sent as the turn starts (replace_pending), and a reroute answer sent as a missed turn winds down: the
    # route stays rerouting with its request open, and route.waiting names the answer (APP_FINDINGS F6)
    waiting = {name: d['route']['waiting'] for name, d in self.docs.items() if d['route']['waiting'] is not None}
    self.assertEqual(waiting, {'replace_pending': 'trip-2', 'rerouting_answer_waiting': 'trip-2'})
    answer = self.docs['rerouting_answer_waiting']
    route, request = answer['route'], answer['request']
    self.assertEqual((route['id'], route['reason'], route['running'], answer['next']['phase']),
                     (golden_status.TRIP, 'missedTurn', golden_status.TRIP, 'missed'))
    self.assertEqual((request['kind'], request['seq']), ('reroute', 1))  # still open: the answer has not been applied

  def test_turns_say_who_takes_them(self):
    # route.turns follows the route the car drives (link._turns): car while it executes it and steers, driver while it only
    # shows it (pending, held, rerouting, suspended, arrived, ended, none) or hands the turns back (route.reason says why)
    for name, d in self.docs.items():
      r = d['route']
      with self.subTest(name=name):
        if r['state'] == 'rejected':  # trip-1's own: rerouting while its request is open, active otherwise; none ended
          steers = r['running'] is not None and d['request'] is None
        else:
          steers = r['state'] in ('active', 'replace_pending') and r['reason'] is None
        self.assertEqual(r['turns'], 'car' if steers else 'driver')
    handbacks = {name: (self.docs[name]['route']['turns'], self.docs[name]['route']['reason'])
                 for name in ('active_no_profile_handback', 'active_manual_handback')}
    self.assertEqual(handbacks, {'active_no_profile_handback': ('driver', 'noProfile'), 'active_manual_handback': ('driver', 'manual')})

  def test_route_request_names_its_destination(self):
    # a route request (a bare destination) carries where to route to; a reroute request carries none
    for name, d in self.docs.items():
      if d['request'] is not None:
        with self.subTest(name=name):
          self.assertEqual(d['request']['destination'] is not None, d['request']['kind'] == 'route')
    lat, lon = golden_status.walk(golden_status.LEGS)[-1][-1]
    self.assertEqual(self.docs['pending_destination']['request']['destination'], {'lat': round(lat, 6), 'lon': round(lon, 6), 'name': 'Office'})

  def test_ended_routes_are_abandoned(self):
    # a route the car ended (cancelled, expired, repeated reroutes) or finished (arrived, once final) joins abandoned, and a
    # resend of it, as an app that resends on reconnect would, is refused abandoned (APP_FINDINGS F1)
    for name, d in self.docs.items():
      r = d['route']
      if r['state'] == 'ended' or (r['state'] == 'arrived' and d['progress'] is None):
        with self.subTest(name=name):
          self.assertIn(r['id'], d['abandoned'])
    resent = self.docs['rejected_abandoned_after_cancel']
    self.assertEqual((resent['route']['id'], resent['route']['reason'], resent['route']['running']), (golden_status.TRIP, ABANDONED, None))
    self.assertEqual((resent['progress'], resent['next'], resent['request']), (None, None, None))
    self.assertIn(golden_status.TRIP, resent['abandoned'])


if __name__ == '__main__':
  unittest.main()
