"""The params guard (NAV_PLAN U20) as a paired phone meets it: BLE params.set through the real Rpc and the real Params.

The car-written TurnPilot keys (TurnPilotNavStatus, TurnPilotModelStatus, TurnPilotNavMigrated, TurnPilotNnlcMigrated)
refuse remote writes, and the keys the phone owns (TurnPilotRoute, TurnPilotPhone, NavigationEnabled) still go through.
Reads stay allowed.
"""
import base64
import json

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.sunnylink.athena import sunnylinkd
from openpilot.sunnypilot.system.ble.rpc import REFUSED, Rpc

ROUTE = {'v': 1, 'id': 'guard-1', 'provider': 'valhalla_osrm', 'destination': {'lat': 0.0301, 'lon': 0.0402, 'name': 'Test'}}
HELLO = {'v': 1, 'app': 'commacompanion', 'ver': '0.4.0', 'link': 'ble', 'seq': 1, 'ts_ms': 1_765_900_000_000}
PHONE_WRITES = {'TurnPilotRoute': ROUTE, 'TurnPilotPhone': HELLO, 'NavigationEnabled': True}

# what the car's own writers store, and what a phone might try to put over it
MODEL_STATUS = {'layout': 'stock', 'q': 132, 'big': False, 'clear_seq_applied': 3, 'clear_ok': True, 'local_finish': False,
                'clear_seq_baseline': 0}
NAV_STATUS = {'v': 1, 'route': {'id': 'r-42'}, 'state': 'active'}
CAR_WRITTEN = {
  'TurnPilotModelStatus': (MODEL_STATUS, {'layout': 'native', 'q': 1, 'big': True, 'clear_seq_applied': 99, 'clear_ok': True}),
  'TurnPilotNavMigrated': (True, False),
  'TurnPilotNnlcMigrated': (True, False),
  'TurnPilotNavStatus': (NAV_STATUS, {'v': 1, 'route': {'id': 'forged'}, 'state': 'arrived'}),
}


class TestBleParamsGuard(OpenpilotTestCase):
  def setUp(self):
    self.params = Params()
    self.rpc = Rpc(self.params)
    self.rid = 0

  def call(self, method: str, args: dict) -> dict:
    self.rid += 1
    body = json.dumps({'jsonrpc': '2.0', 'id': self.rid, 'method': method, 'params': args}, separators=(',', ':')).encode()
    response, after = self.rpc.handle('/org/bluez/hci0/dev_A', body, [], None, 0.0)
    self.assertIsNone(after)
    self.assertEqual(response['id'], self.rid)
    return response

  def assert_refused(self, values: dict, key: str):
    response = self.call('params.set', {'values': values})
    # the guard's own message: an "unknown param" or "bad value" refusal would not prove the key is guarded
    self.assertEqual(response.get('error'), {'code': REFUSED, 'message': f'{key} is not available'}, response)

  def test_car_written_keys_refuse_ble_writes(self):
    for key, (stored, forged) in CAR_WRITTEN.items():
      with self.subTest(key=key):
        self.params.put(key, stored, block=True)
        self.assert_refused({key: forged}, key)
        self.assertEqual(self.params.get(key), stored)

  def test_unset_car_written_keys_stay_unset(self):
    for key, (_, forged) in CAR_WRITTEN.items():
      with self.subTest(key=key):
        self.params.remove(key)
        self.assert_refused({key: forged}, key)
        self.assertIsNone(self.params.get(key))

  def test_one_guarded_key_refuses_the_whole_call(self):
    for key, (stored, forged) in CAR_WRITTEN.items():
      with self.subTest(key=key):
        self.params.put(key, stored, block=True)
        for phone_key in PHONE_WRITES:
          self.params.remove(phone_key)
        self.assert_refused({**PHONE_WRITES, key: forged}, key)
        self.assertEqual(self.params.get(key), stored)
        for phone_key in ('TurnPilotRoute', 'TurnPilotPhone'):
          self.assertIsNone(self.params.get(phone_key), phone_key)

  def test_phone_keys_are_accepted(self):
    # one by one, then together as the phone sends them with each route (CONTRACT.md, Transports)
    for key, value in PHONE_WRITES.items():
      with self.subTest(key=key):
        self.assertEqual(self.call('params.set', {'values': {key: value}}), {'jsonrpc': '2.0', 'id': self.rid, 'result': {'ok': [key]}})
        self.assertEqual(self.params.get(key), value)
    self.params.put_bool('NavigationEnabled', False)
    response = self.call('params.set', {'values': PHONE_WRITES})
    self.assertEqual(response.get('result'), {'ok': list(PHONE_WRITES)}, response)
    for key, value in PHONE_WRITES.items():
      self.assertEqual(self.params.get(key), value, key)

  def test_car_written_keys_stay_readable(self):
    for key, (stored, _) in CAR_WRITTEN.items():
      self.params.put(key, stored, block=True)
    response = self.call('params.get', {'keys': list(CAR_WRITTEN)})
    self.assertEqual(response.get('result'), {'values': {key: stored for key, (stored, _) in CAR_WRITTEN.items()}}, response)

  def test_phone_keys_take_only_their_exact_json_type(self):
    # the table in docs/turnpilot/BLE_PHONE.md: the car converts nothing, and a refused value writes nothing
    for key, value in (('NavigationEnabled', 1), ('NavigationEnabled', None), ('TurnPilotRoute', 'x'), ('TurnPilotRoute', None),
                       ('TurnPilotRoute', 5), ('TurnPilotPhone', 'hello')):
      with self.subTest(key=key, value=value):
        self.params.remove(key)
        response = self.call('params.set', {'values': {key: value}})
        self.assertEqual(response.get('error'), {'code': REFUSED, 'message': f'bad value for {key}'}, response)
        self.assertIsNone(self.params.get(key))
    self.assertEqual(self.call('params.set', {'values': {'TurnPilotRoute': [ROUTE]}}).get('result'), {'ok': ['TurnPilotRoute']})

  def test_other_keys_in_the_doc_table(self):
    # NavDestination is stock and unguarded (navd mirrors the route id into it); every SunnylinkLocal key is refused
    self.assertEqual(self.call('params.set', {'values': {'NavDestination': {'tpRouteId': 'guard-1'}}}).get('result'), {'ok': ['NavDestination']})
    self.assert_refused({'SunnylinkLocalBluetoothStatus': {'enabled': True, 'connected': 1, 'phones': 1}}, 'SunnylinkLocalBluetoothStatus')
    self.assertEqual(self.call('params.get', {'keys': ['TurnPilotNavStatus', 'NoSuchKey']}).get('result'),
                     {'values': {'TurnPilotNavStatus': {}, 'NoSuchKey': None}})


class TestSunnylinkParamsGuard(OpenpilotTestCase):
  def test_save_params_skips_car_written_keys(self, mocker):
    # the same set guards sunnylink's saveParams (sunnylinkd.py); its module-level Params predates this test's prefix
    mocker.patch.object(sunnylinkd, 'params', Params())
    saved = mocker.patch.object(sunnylinkd, 'save_param_from_base64_encoded_string')
    b64 = {key: base64.b64encode(json.dumps(forged).encode()).decode() for key, (_, forged) in CAR_WRITTEN.items()}
    b64['TurnPilotRoute'] = base64.b64encode(json.dumps(ROUTE).encode()).decode()
    sunnylinkd.saveParams(b64)
    self.assertEqual([c.args[0] for c in saved.call_args_list], ['TurnPilotRoute'])
