import json
import math
import tempfile
from pathlib import Path

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from openpilot.cereal.services import SERVICE_LIST, QueueSize, build_header
from openpilot.common.params import ParamKeyFlag, ParamKeyType, Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.sunnylink.athena.params_guard import BLOCKED_PARAMS, is_local_param
from openpilot.sunnypilot.system.ble.rpc import Rpc
from openpilot.system.manager.process_config import managed_processes
from openpilot.turnpilot.desire import TurnPilotDesireHelper
from openpilot.turnpilot.intent import NO_CAP, TP_INTENT
from openpilot.turnpilot.nav import lanes, tuning
from openpilot.turnpilot.tests.test_desire import FakeReader
from opendbc.car.toyota.values import CAR

Intent = custom.CustomReserved19
EventNameSP = custom.OnroadEventSP.EventName
DONT_LOG = 0x20  # params.h ParamKeyFlag; the Python enum leaves it out
SERVICES_H = Path(__file__).resolve().parents[2] / "cereal/services.h"

# plan 2.4, in ordinal order; every value is exact in its wire type
FIELDS = {
  'version': 1,
  'routeId': 'r-42',
  'state': 'rerouting',
  'desire': 'keepRight',
  'pulseSeq': 4_000_000_000,
  'repulseOk': True,
  'clearSeq': 7,
  'laneNeed': 'left',
  'laneNeedId': 3,
  'laneOk': True,
  'turnZone': True,
  'vTarget': 1.5,
  'maneuverIdx': -2,
  'maneuverKind': 'arrive',
  'maneuverSide': 'right',
  'maneuverAngle': -87.5,
  'maneuverDistance': 55.25,
  'phase': 'executing',
  'vTurn': 2.75,
  'stopping': True,
  'positionStd': 3.5,
  'gps': 'deadReckoning',
  'fault': True,
  'faultCause': 'msgSize',
  'alerts': [
    {'event': int(EventNameSP.tpNavPrompt), 'text1': 'Signal left: Elm St', 'text2': ''},
    {'event': int(EventNameSP.tpNavTakeControl), 'text1': 'TAKE CONTROL', 'text2': 'turn too tight'},
  ],
  'requestSeq': 9,
  'turnInDistance': 5.5,
  'holdPrompt': True,
}

ENUMS = {
  'NavState': ['idle', 'pending', 'active', 'rerouting', 'suspended', 'arrived', 'ended'],
  'Intent': ['none', 'turnLeft', 'turnRight', 'keepLeft', 'keepRight'],
  'Side': ['none', 'left', 'right'],
  'Kind': ['none', 'turn', 'keep', 'manual', 'arrive'],
  'Phase': ['pending', 'prepare', 'armed', 'committed', 'executing', 'done', 'skipped', 'missed', 'manual'],
  'GpsState': ['ok', 'deadReckoning', 'lost'],
}

ROUTE = {'v': 1, 'id': 'r-42', 'provider': 'valhalla_osrm', 'steps': [{'maneuver': 'turn', 'modifier': 'left'}]}
PHONE = {'v': 1, 'app': 'phone.py', 'connected_ms': 1_700_000_000_000}
KEYS = {
  'TurnPilotRoute': ROUTE,
  'TurnPilotNavStatus': {'v': 1, 'route': {'id': 'r-42'}, 'state': 'active'},
  'TurnPilotPhone': PHONE,
  'TurnPilotModelStatus': {'layout': 'stock', 'q': 132, 'big': False, 'clear_seq_applied': 0, 'clear_ok': True, 'local_finish': False,
                           'clear_seq_baseline': 0},
  'TurnPilotNavMigrated': True,
  'TurnPilotNnlcMigrated': True,
}
FLAGS = ('TurnPilotNavMigrated', 'TurnPilotNnlcMigrated')  # navd's one-time migration flags: persistent bools


def enum_names(enum) -> list[str]:
  return [name for name, _ in sorted(enum.schema.enumerants.items(), key=lambda kv: kv[1])]


class TestIntentSchema(OpenpilotTestCase):
  def test_fields_in_plan_order(self):
    self.assertEqual(list(Intent.schema.fields), list(FIELDS))  # every field in FIELDS, at its ordinal

  def test_round_trip_every_field(self):
    msg = messaging.new_message(TP_INTENT)
    intent = getattr(msg, TP_INTENT)
    for name, value in FIELDS.items():
      if name != 'alerts':
        setattr(intent, name, value)
    alerts = intent.init('alerts', len(FIELDS['alerts']))
    for alert, value in zip(alerts, FIELDS['alerts'], strict=True):
      alert.event, alert.text1, alert.text2 = value['event'], value['text1'], value['text2']

    with log.Event.from_bytes(msg.to_bytes()) as event:
      self.assertEqual(event.which(), TP_INTENT)
      got = getattr(event, TP_INTENT).to_dict()
    self.assertEqual(got, FIELDS)

  def test_nested_enums(self):
    for name, values in ENUMS.items():
      self.assertEqual(enum_names(getattr(Intent, name)), values, name)
    self.assertEqual(list(Intent.Alert.schema.fields), ['event', 'text1', 'text2'])

  def test_alert_event_is_an_event_name(self):
    alert = Intent.Alert.new_message(event=int(EventNameSP.tpNavHandback))
    self.assertEqual(EventNameSP.schema.enumerants['tpNavHandback'], alert.event)

  def test_new_message_has_no_speed_cap(self):
    self.assertEqual(getattr(messaging.new_message(TP_INTENT), TP_INTENT).vTarget, NO_CAP)


class TestEnumAppends(OpenpilotTestCase):
  def test_onroad_events(self):
    names = enum_names(EventNameSP)
    self.assertEqual(names[25:], ['bigModelReady', 'tpNavInfo', 'tpNavPrompt', 'tpNavSkip', 'tpNavHandback', 'tpNavTakeControl'])
    self.assertEqual(EventNameSP.tpNavInfo, 26)
    self.assertEqual(EventNameSP.tpNavTakeControl, 30)

  def test_sounds_after_stock(self):
    names = enum_names(custom.SelfdriveStateSP.AudibleAlert)
    self.assertEqual(names[31:], ['promptSingleLow', 'promptSingleHigh', 'tpPrompt', 'tpSkip', 'tpHandback'])
    self.assertLess(max(log.SelfdriveState.AudibleAlert.schema.enumerants.values()), 33)  # no stock sound collides

  def test_plan_source(self):
    names = enum_names(custom.LongitudinalPlanSP.LongitudinalPlanSource)
    self.assertEqual(names, ['cruise', 'sccVision', 'sccMap', 'speedLimitAssist', 'turnPilot'])


class TestService(OpenpilotTestCase):
  def test_service(self):
    service = SERVICE_LIST[TP_INTENT]
    self.assertEqual((service.should_log, service.frequency, service.decimation, service.queue_size), (True, 20., 10, QueueSize.SMALL))

  def test_header_is_fresh(self):
    # the C++ side (loggerd, replay) reads services.h: a stale build would not know the service
    self.assertEqual(SERVICES_H.read_text().rstrip('\n'), build_header().rstrip('\n'))

  def test_largest_intent_fits_the_queue(self):
    msg = messaging.new_message(TP_INTENT)
    intent = getattr(msg, TP_INTENT)
    intent.routeId = 'r' * 64
    intent.faultCause = 'c' * 256
    for alert in intent.init('alerts', 8):
      alert.text1, alert.text2 = 't' * 128, 't' * 128
    self.assertLess(len(msg.to_bytes()), QueueSize.SMALL // 3)  # msgq asserts above a third of the queue


class TestParams(OpenpilotTestCase):
  def test_keys_known_to_the_built_library(self):
    params = Params()
    for key in KEYS:
      params.check_key(key)  # UnknownKeyName here means libparams_c was not rebuilt after params_keys.h changed
    self.assertIs(params.get_default_value('NavigationEnabled'), True)

  def test_nnlc_on_by_default(self):
    """The comma four has no NNLC toggle, and the Prius's NNLC model matches TOYOTA_PRIUS exactly: NNLC defaults on, kept
    across backups like sunnypilot's own setting. navd turns it on where the UI removed it, and once per install
    (TurnPilotNnlcMigrated) where it was stored off (test_navd.TestNnlc)."""
    params = Params()
    self.assertIs(params.get_default_value('NeuralNetworkLateralControl'), True)
    self.assertEqual(params.get_type('NeuralNetworkLateralControl'), ParamKeyType.BOOL)
    for flag in (ParamKeyFlag.PERSISTENT, ParamKeyFlag.BACKUP):
      self.assertIn(b'NeuralNetworkLateralControl', params.all_keys(flag), flag)

  def test_types_and_flags(self):
    params = Params()
    for key in KEYS:
      self.assertEqual(params.get_type(key), ParamKeyType.BOOL if key in FLAGS else ParamKeyType.JSON, key)

    def keys(flag) -> set[str]:
      return {k.decode() for k in params.all_keys(flag)} & set(KEYS)

    self.assertEqual(keys(DONT_LOG), {'TurnPilotRoute', 'TurnPilotNavStatus', 'TurnPilotPhone'})
    self.assertEqual(keys(ParamKeyFlag.CLEAR_ON_MANAGER_START), set(KEYS) - set(FLAGS))
    self.assertEqual(keys(ParamKeyFlag.PERSISTENT), set(FLAGS))
    # a chestnut retry cycles onroad, and the route must survive it
    self.assertEqual(keys(ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION | ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION |
                          ParamKeyFlag.CLEAR_ON_IGNITION_ON), set())

  def test_put_get(self):
    params = Params()
    for key, value in KEYS.items():
      params.put(key, value, block=True)
    for key, value in KEYS.items():
      self.assertEqual(params.get(key), value, key)

  def test_ble_reachable(self):
    for key in KEYS:
      # the keys only the car writes (navd's status and migration flags, modeld's model status) refuse remote writes, and
      # reads stay allowed (test_ble_params_set, test_params_guard)
      self.assertEqual(key in BLOCKED_PARAMS, key in ('TurnPilotNavStatus', 'TurnPilotModelStatus', *FLAGS), key)
      self.assertFalse(is_local_param(key))

  def test_ble_params_set(self):
    params = Params()
    rpc = Rpc(params)

    def call(rid: int, method: str, args: dict) -> dict:
      body = json.dumps({'id': rid, 'method': method, 'params': args}).encode()
      response, after = rpc.handle('token', body, [], None, 0.0)
      self.assertIsNone(after)
      self.assertNotIn('error', response, response)
      return response['result']

    phone_writes = {'TurnPilotRoute': ROUTE, 'TurnPilotPhone': PHONE, 'NavigationEnabled': True}
    for rid, (key, value) in enumerate(phone_writes.items()):
      self.assertEqual(call(rid, 'params.set', {'values': {key: value}}), {'ok': [key]})
      self.assertEqual(params.get(key), value)

    params.put('TurnPilotNavStatus', KEYS['TurnPilotNavStatus'], block=True)
    got = call(9, 'params.get', {'keys': ['TurnPilotNavStatus', *phone_writes]})
    self.assertEqual(got['values'], {'TurnPilotNavStatus': KEYS['TurnPilotNavStatus'], **phone_writes})

  def test_model_status_sample_matches_the_writer(self):
    """The sample above carries every key the desire helper writes to TurnPilotModelStatus."""
    self.assertEqual(set(KEYS['TurnPilotModelStatus']), set(TurnPilotDesireHelper(reader=FakeReader()).status))


class TestProcesses(OpenpilotTestCase):
  def test_mapsd_runs_only_with_a_destination(self):
    """DRV-4: NavigationEnabled defaults on, so mapsd is gated on what the mici nav panel shows on (ui_state
    nav_destination_set: NavDestination is set). A drive with no route or destination runs stock's process set."""
    mapsd = managed_processes['mapsd']
    self.assertEqual(mapsd.module, 'openpilot.selfdrive.navigation.mapsd')
    params = Params()
    tp_route, athena = {'tpRouteId': 'r-42'}, {'latitude': 32.75, 'longitude': -117.19}
    for started, enabled, destination, runs in ((True, True, None, False),  # NavigationEnabled on, no route: stock
                                                (True, True, tp_route, True),  # a TurnPilot route (link mirrors its id)
                                                (True, True, athena, True),  # a comma connect destination
                                                (False, True, tp_route, False),  # offroad
                                                (True, False, tp_route, False)):  # NavigationEnabled off
      with self.subTest(started=started, enabled=enabled, destination=destination):
        params.put_bool('NavigationEnabled', enabled, block=True)
        if destination is None:
          params.remove('NavDestination')
        else:
          params.put('NavDestination', destination, block=True)
        self.assertEqual(mapsd.should_run(started, params, None), runs)


def wheel_angle_deg(radius: float) -> float:
  specs = CAR.TOYOTA_PRIUS.config.specs
  return specs.steerRatio * math.degrees(math.atan(specs.wheelbase / radius))


class TestTuning(OpenpilotTestCase):
  def setUp(self):
    self.dir = Path(self.enterContext(tempfile.TemporaryDirectory()))
    (self.dir / 'provisional.json').write_bytes(tuning.profile_path(tuning.PROVISIONAL).read_bytes())

  def test_provisional_values(self):
    p = tuning.load(tuning.PROVISIONAL)
    self.assertFalse(p.calibrated)
    self.assertEqual((p.turn.omega_max_dps, p.turn.l_ramp_m, p.turn.d_ti_m), (90., 6., 5.))
    self.assertEqual((p.pulse.curb_window_m, p.pulse.curb_anchor_max_m, p.pulse.curb_deadline_m), (20., 8., 5.))
    self.assertEqual((p.intent.fresh_s, p.intent.stale_s), (0.25, 0.5))
    self.assertEqual(p.position.gate_std_m, 4.)
    self.assertEqual(p.approach.command_floor_mps, 0.4)
    self.assertEqual((p.approach.skip_tol_lateral_mps, p.approach.skip_tol_rate_mps), (0.5, 0.15))
    self.assertEqual(p.approach.a_cruise_min_mps2, -1.5)
    self.assertEqual(dict(p.anchor), {'open_dy_m': 1.5, 'max_x_m': 30., 'edge_std_max': 0.65, 'line_prob_min': 0.5})

  def test_response_is_plan_based(self):
    # WP0: desireState echoes every pulse, so the response check reads the plan; provisional from one junction
    p = tuning.load(tuning.PROVISIONAL)
    self.assertEqual(p.response, tuning.Response(window_s=1., plan_dy_min_m=5., plan_heading_min_deg=15., plan_arc_m=30.,
                                                 past_vertex_m=10.))
    self.assertIn('provisional', p.source)
    self.assertIn('response', p.source)
    path = tuning.profile_path(tuning.SMALL_MODEL, self.dir)
    path.write_text(json.dumps({'schema': 1, 'source': 'x', 'response': {'desire_prob': 0.3}}))
    with self.assertRaises(tuning.ProfileError):  # the old desireState key is gone, so a profile carrying it is loud
      tuning.load(tuning.SMALL_MODEL, self.dir)

  def test_anchor_group_feeds_lanes(self):
    lanes.AnchorThresholds(**tuning.load(tuning.PROVISIONAL).anchor)  # every key is one lanes.anchor takes

  def test_provisional_rate_bound_matches_plan(self):
    # plan 5.8: 1.84 m/s at R = 8 m and 2.71 m/s at R = 12 m on the Prius
    turn = tuning.load(tuning.PROVISIONAL).turn
    for radius, v_turn in ((8., 1.84), (12., 2.71)):
      self.assertAlmostEqual(turn.omega_max_dps * turn.l_ramp_m / wheel_angle_deg(radius), v_turn, places=2)

  def test_unmeasured_model_is_provisional(self):
    p = tuning.load(tuning.SMALL_MODEL, self.dir)
    self.assertEqual(p.model, tuning.SMALL_MODEL)
    self.assertFalse(p.calibrated)
    self.assertEqual(p.pulse, tuning.load(tuning.PROVISIONAL, self.dir).pulse)

  def test_measured_profile_overlays(self):
    tuning.write(tuning.profile_path(tuning.SMALL_MODEL, self.dir), 'WP0 desire probe, demo segment 10',
                 {'response': {'plan_dy_min_m': 4.5}, 'anchor': {'open_dy_m': 2.5}, 'pulse': {'refresh_margin_frames': 8}})
    p = tuning.load(tuning.SMALL_MODEL, self.dir)
    self.assertTrue(p.calibrated)
    self.assertEqual(p.source, 'WP0 desire probe, demo segment 10')
    self.assertEqual((p.response.plan_dy_min_m, p.response.window_s), (4.5, 1.))
    self.assertEqual(p.pulse.refresh_margin_frames, 8)
    self.assertEqual(p.pulse.curb_window_m, 20.)
    self.assertEqual((p.anchor['open_dy_m'], p.anchor['max_x_m']), (2.5, 30.))

  def test_malformed_profiles_raise(self):
    bad = [
      'not json',
      {'source': 'x'},
      {'schema': 1, 'source': 'x', 'pulse': {'curb_window_mm': 20.}},
      {'schema': 1, 'source': 'x', 'pulse': {'curb_window_m': '20'}},
      {'schema': 1, 'source': 'x', 'pulse': {'refresh_margin_frames': 6.5}},
      {'schema': 1, 'source': 'x', 'turn': {'d_ti_m': True}},
      {'schema': 1, 'source': 'x', 'steering': {}},
      {'schema': 1, 'source': 'x', 'anchor': {'edge_gap_m': None}},
    ]
    path = tuning.profile_path(tuning.SMALL_MODEL, self.dir)
    for doc in bad:
      path.write_text(doc if isinstance(doc, str) else json.dumps(doc))
      with self.assertRaises(tuning.ProfileError, msg=doc):
        tuning.load(tuning.SMALL_MODEL, self.dir)

  def test_provisional_must_be_complete(self):
    doc = json.loads((self.dir / 'provisional.json').read_text())
    del doc['approach']['lag_s']
    (self.dir / 'provisional.json').write_text(json.dumps(doc))
    with self.assertRaises(tuning.ProfileError):
      tuning.load(tuning.SMALL_MODEL, self.dir)

  def test_model_key(self):
    params = Params()
    self.assertEqual((tuning.model_key(params, False), tuning.model_key(params, True)), (tuning.SMALL_MODEL, tuning.BIG_MODEL))
    bundle = {'index': 1, 'internalName': 'springbock', 'ref': 'abc123', 'runner': 'tinygrad', 'minimumSelectorVersion': 21}
    params.put('ModelManager_ActiveBundleChestnut', bundle, block=True)
    params.put('ModelRunnerTypeCache', int(custom.ModelManagerSP.Runner.tinygrad), block=True)
    self.assertEqual((tuning.model_key(params, False), tuning.model_key(params, True)), (tuning.SMALL_MODEL, 'abc123'))
    params.put('ModelRunnerTypeCache', int(custom.ModelManagerSP.Runner.stock), block=True)  # stock modeld: built-in models
    self.assertEqual(tuning.model_key(params, True), tuning.BIG_MODEL)

  def test_tracker_reloads_on_big_flip(self):
    params = Params()
    tuning.write(tuning.profile_path(tuning.BIG_MODEL, self.dir), 'test', {'turn': {'d_ti_m': 4.}})
    tracker = tuning.ProfileTracker(params, self.dir)  # ChestnutActive unset: modeld has not loaded the big model yet
    self.assertEqual((tracker.big, tracker.profile.model, tracker.profile.calibrated), (False, tuning.SMALL_MODEL, False))
    self.assertFalse(tracker.update(True))  # the first modelV2 syncs, it is not a mid-drive model change
    self.assertEqual((tracker.profile.model, tracker.profile.calibrated, tracker.profile.turn.d_ti_m), (tuning.BIG_MODEL, True, 4.))
    self.assertFalse(tracker.update(True))
    self.assertTrue(tracker.update(False))  # big-to-small fallback
    self.assertEqual(tracker.profile.model, tuning.SMALL_MODEL)
