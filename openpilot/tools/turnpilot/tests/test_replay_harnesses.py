"""Smoke tests of the WP13 replay harnesses that need no video: R3's bookkeeping, reference and crossing error, R4's skip-test
bypass and A/B analysis on synthetic rows, the R4 -> R5 nav log, R5's planner loop on a synthetic straight approach, and
where the offline guard turns on (main, not import). One R3 test follows the cached segment-0 rlog of the demo drive and is
skipped when the cache does not hold it."""
import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

from openpilot.tools.turnpilot import desire_probe as probe
from openpilot.tools.turnpilot import offline
from openpilot.tools.turnpilot import replay_follow as follow
from openpilot.tools.turnpilot import replay_nav_model as r4
from openpilot.tools.turnpilot import replay_planner as r5

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.turnpilot.intent import INTENT_VERSION, TP_INTENT
from openpilot.turnpilot.nav import tuning
from openpilot.turnpilot.nav.executor import ALREADY_PASSED, GPS, LEAD, TOO_FAST, Executor
from openpilot.turnpilot.nav.maneuvers import derive
from openpilot.turnpilot.nav.outputs import Counters
from openpilot.turnpilot.nav.route_doc import parse
from openpilot.turnpilot.nav.speed_model import command

PROFILE = tuning.load(tuning.PROVISIONAL)
DEMO = '5beb9b58bd12b691/0000010a--a51155e496'
SEG0 = f'{DEMO}/0'
EventNameSP = custom.OnroadEventSP.EventName


def ref_fix(t: float, s: float, lateral: float = 0., speed: float = 10.) -> follow.RefFix:
  return follow.RefFix(t, s, lateral, 1., speed)


def straight(v: float = 10., until: float = 10., vertex: float = 100.) -> tuple[list[follow.RefFix], follow.Odo, float]:
  """A car at constant speed along the route: fixes every 0.1 s, odometry every 0.05 s."""
  ref = [ref_fix(round(t, 2), round(v * t, 2), speed=v) for t in np.arange(0., until + 1e-6, 0.1)]
  odo = follow.Odo.build([(round(t, 2), v) for t in np.arange(0., until + 2., 0.05)])
  return ref, odo, vertex


def tick(t: float, s: float, v: float = 10., request=None) -> follow.Tick:
  return follow.Tick(t=t, v=v, s=s, s_std=1.5, gps='ok', trusted=True, off_route=None, link='active', request=request, fault=False,
                     fix_age=0.1)


def corner_ticks(jump_at_d: float = 6., jump: float = 14.) -> list[follow.Tick]:
  """10 m/s toward a vertex at s 100 whose projection jumps `jump` m ahead once d falls under jump_at_d."""
  out = []
  for t in np.arange(0., 10.5, 0.05):
    s = 10. * round(t, 2)
    out.append(tick(round(t, 2), s + (jump if 100. - s < jump_at_d else 0.)))
  return out


class TestFollowBookkeeping(unittest.TestCase):
  def test_feed_hands_out_messages_up_to_each_tick(self):
    feed = follow.Feed([follow.event('carState', t, vEgo=t) for t in (0.1, 0.2, 0.3)])
    self.assertEqual(feed.next_ns, int(0.1 * 1e9))
    self.assertEqual(len(feed.until(int(0.25e9))), 2)
    self.assertEqual(feed.until(int(0.25e9)), [])
    self.assertEqual(len(feed.until(int(1e9))), 1)
    self.assertTrue(feed.done)
    self.assertIsNone(feed.next_ns)

  def test_newest_keeps_the_last_message_of_each_service(self):
    got = follow.newest([follow.event('carState', 0.1, vEgo=1.), follow.event('carState', 0.2, vEgo=2.),
                         follow.event('gpsLocationExternal', 0.15)])
    self.assertEqual(set(got), {'carState', 'gpsLocationExternal'})
    self.assertEqual(got['carState'].carState.vEgo, 2.)

  def test_recorder_keeps_the_newest_and_counts(self):
    rec = follow.Recorder()
    self.assertIsNone(rec.last('carState'))
    for v in (1., 2.):
      msg = messaging.new_message('carState')
      msg.carState.vEgo = v
      rec.send('carState', msg.to_bytes())
    self.assertEqual(rec.sent, {'carState': 2})
    self.assertEqual(rec.last('carState').carState.vEgo, 2.)

  def test_ref_at_interpolates_and_refuses_what_it_cannot_trust(self):
    ref = [ref_fix(0., 0.), ref_fix(0.1, 1.), ref_fix(0.2, 2.)]
    self.assertAlmostEqual(follow.ref_at(ref, 0.15), 1.5)
    self.assertIsNone(follow.ref_at(ref, -1.))  # before the first fix
    self.assertIsNone(follow.ref_at(ref, 1.))  # after the last
    self.assertIsNone(follow.ref_at([ref_fix(0., 0.), ref_fix(1., 10.)], 0.5))  # a gap over REF_GAP_S
    self.assertIsNone(follow.ref_at([ref_fix(0., 0., lateral=20.), ref_fix(0.1, 1.)], 0.05))  # off the route
    jump = [ref_fix(0., 0.), ref_fix(0.1, 15.)]  # 15 m in 0.1 s at 10 m/s: a projection jump, not driving
    self.assertIsNone(follow.ref_at(jump, 0.05))
    self.assertAlmostEqual(follow.ref_at(jump, 0.05, consistent=False), 7.5)

  def test_truth_carries_the_last_30m_on_odometry(self):
    ref, odo, vertex = straight()
    truth = follow.Truth(ref, odo, vertex)
    self.assertAlmostEqual(truth.anchor.t, 7.)  # the first fix within TRUTH_ODO_M of the vertex
    self.assertAlmostEqual(truth.d(5.05), 49.5)  # before it: the projection
    self.assertAlmostEqual(truth.d(9.5), 5., places=3)  # after it: odometry
    self.assertAlmostEqual(truth.d(11.), -10., places=3)  # past the vertex and the fixes: still odometry

  def test_crossing_error_and_s_jump_see_a_corner_jump(self):
    ref, odo, vertex = straight(until=12.)
    turn = SimpleNamespace(kind='turn', s=vertex, step=4, side='right')
    clean = follow.crossing([tick(round(t, 2), 10. * round(t, 2)) for t in np.arange(0., 10.5, 0.05)], ref, odo, [turn], math.inf)
    self.assertLess(clean['pooled']['p95'], 0.01)
    jumped = follow.crossing(corner_ticks(), ref, odo, [turn], math.inf)
    row = jumped['maneuvers'][0]
    self.assertAlmostEqual(row['worst_last_30m']['error'], -14., places=1)  # navd says 8 m past, the car is 6 m short
    self.assertGreater(jumped['pooled']['p95'], follow.CROSSING_P95_M)
    self.assertAlmostEqual(row['s_jump']['jump'], 14., places=1)
    self.assertLess(row['s_jump']['d_after'], 0.)
    self.assertIsNone(follow.crossing(corner_ticks(), ref, odo, [SimpleNamespace(kind='arrive', s=200., step=6, side='none')],
                                      math.inf)['maneuvers'] or None)  # only turns and keeps

  def test_along_metric_leaves_out_each_turn_corner_by_the_true_d(self):
    """Stage 3b: the along error outside the turns drops the ticks from 30 m before to 40 m past each turn vertex by the
    true d, and reports navd's d against the true d there; the old all-tick metric is unchanged."""
    ref, odo, vertex = straight(until=20.)
    turn = SimpleNamespace(kind='turn', s=vertex, step=4, side='right')
    keep = SimpleNamespace(kind='keep', s=40., step=3, side='right')
    truths = follow.turn_truths([keep, turn], ref, odo)
    self.assertEqual([m.step for m, _ in truths], [4])  # turns only: the keep is not a corner
    ticks = corner_ticks(jump_at_d=6., jump=13.)  # navd's s jumps 13 m ahead inside the corner, as the raw projection did
    errors = follow.along_errors(ticks, ref, math.inf)
    inside = [e for t, s, e in errors if 70. - 1e-6 <= 10. * t <= 140. + 1e-6]
    self.assertGreater(max(abs(e) for e in inside), 12.)
    outside = follow.along_outside_turns(errors, truths)
    self.assertLess(max(abs(e) for e in outside), 1e-6)  # every corner tick left out, nothing else
    self.assertIn(len(errors) - len(outside), range(len(inside) - 1, len(inside) + 2))
    self.assertEqual(len(follow.along_outside_turns(errors, [])), len(errors))  # no turn: the old metric's ticks
    window = follow.turn_windows(errors, ticks, truths, math.inf)[0]
    self.assertEqual(window['step'], 4)
    self.assertAlmostEqual(window['excluded']['max'], 13., places=3)  # what was left out, against the reference
    self.assertAlmostEqual(window['approach_vs_odometry']['max'], 13., places=3)  # before the vertex, against odometry
    self.assertEqual(window['excluded']['n'], len(errors) - len(outside))
    self.assertEqual(follow.percentiles([0.71084, -0.2], follow.ALONG_DIGITS)['max'], 0.7108)
    self.assertEqual(follow.percentiles([0.71084, -0.2])['max'], 0.71)  # the old rounding stays the default

  def test_crossing_reports_the_estimate_beside_the_published_s(self):
    ref, odo, vertex = straight(until=12.)
    turn = SimpleNamespace(kind='turn', s=vertex, step=4, side='right')
    ticks = [follow.Tick(**{**tick(round(t, 2), 10. * round(t, 2)).__dict__, 'residual': 2.}) for t in np.arange(0., 10.5, 0.05)]
    got = follow.crossing(ticks, ref, odo, [turn], math.inf)
    self.assertLess(got['pooled']['p95'], 0.01)  # the criterion: published s, unchanged
    self.assertAlmostEqual(got['pooled_estimate']['p50'], 2., places=2)  # s + residual sits 2 m ahead: d 2 m short
    self.assertEqual(got['maneuvers'][0]['residual_max'], 2.)

  def test_requests_are_listed_once_per_seq(self):
    ticks = [tick(1., 10., request=(1, 'offRoute', 858.)), tick(1.05, 10.5, request=(1, 'offRoute', 858.)),
             tick(2., 20., request=(2, 'missedTurn', 870.))]
    self.assertEqual([r['seq'] for r in follow.requests(ticks)], [1, 2])

  def test_verdicts_follow_the_r3_criteria(self):
    result = {'crossing': {'pooled': {'n': 10, 'p95': 1.}}, 'requests': [{'seq': 1, 'reason': 'offRoute', 't': 858.}],
              'ok_on_old_fix': 0, 'longest_fix_gap_s': 0.2, 'faults': 0,
              'window_centres': [{'reached': True, 'gate_would_skip': False}, {'reached': False}],
              'timing': {'core_share_at_20hz': 0.002}}
    v = follow.verdicts(result, departure=855., until=850.)
    self.assertTrue(all(x['pass'] for x in v.values()), v)
    self.assertEqual(v['gate_share_recorded']['measured']['share'], 0.)
    early = dict(result, requests=[{'seq': 1, 'reason': 'offRoute', 't': 840.}, {'seq': 2, 'reason': 'offRoute', 't': 858.}])
    self.assertFalse(follow.verdicts(early, 855., 850.)['reroute_after_departure']['pass'])
    late = dict(result, requests=[{'seq': 1, 'reason': 'offRoute', 't': 861.}])
    self.assertFalse(follow.verdicts(late, 855., 850.)['reroute_after_departure']['pass'])
    self.assertFalse(follow.verdicts(dict(result, ok_on_old_fix=1), 855., 850.)['never_ok_on_old_fix']['pass'])
    wide = dict(result, crossing={'pooled': {'n': 10, 'p95': 12.}})
    self.assertFalse(follow.verdicts(wide, 855., 850.)['crossing_error_p95']['pass'])
    self.assertFalse(follow.verdicts(dict(result, faults=1), 855., 850.)['no_faults']['pass'])

  @unittest.skipUnless(offline.is_cached(offline.blob_url(SEG0, 'rlog.zst')), 'demo segment 0 rlog not cached')
  def test_follow_runs_on_the_cached_segment_0_rlog(self):
    doc = json.loads(Path(r5.DEMO_DOC).read_text())
    opts = follow.Options(until=60.)
    with OpenpilotPrefix('tp_replay_harness_test'):
      replay = follow.follow(follow.stream([SEG0], follow.LOGGED), doc, follow.drive_t0(DEMO), opts)
    result = follow.summarize(replay, doc, opts, until=60.)
    self.assertGreater(len(replay.ticks), 1000)
    self.assertEqual(result['faults'], 0)
    self.assertEqual(result['ok_on_old_fix'], 0)
    self.assertGreater(result['crossing']['pooled']['n'], 0)  # the on-ramp right at s 58.5 is in segment 0
    self.assertLess(result['timing']['core_share_at_20hz'], 0.05)


def frame_row(k: int, edge: int = 0, digest: str = 'a', v: float = 5., standstill: bool = False,
              turn: tuple[float, float] = (0., 0.)) -> r4.FrameRow:
  return r4.FrameRow(k, k * DT_MDL, v, standstill, True, 0, edge, digest, turn)


def tick_row(k: int, stopping: bool = False, focus: r4.Focus | None = None) -> r4.TickRow:
  return r4.TickRow(k, k * DT_MDL, None, 1.5, 'active', stopping, focus, None)


def focus(d: float, idx: int = 4) -> r4.Focus:
  return r4.Focus(idx=idx, side=1, kind='turn', curb=True, phase='armed', d=d, centre=12.5)


class TestNavModelAnalysis(unittest.TestCase):
  def test_bypass_records_the_first_skip_verdict_and_never_skips(self):
    ex = r4.BypassExecutor.__new__(r4.BypassExecutor)
    ex.would_skip = {}
    track = SimpleNamespace(i=4, speed=SimpleNamespace(v_turn=1.6436))
    with mock.patch.object(Executor, '_too_fast', side_effect=[False, True, True]):
      self.assertFalse(ex._too_fast(track, None, 12., 60.))
      self.assertFalse(ex._too_fast(track, None, 10.434, 41.049))
      self.assertFalse(ex._too_fast(track, None, 9., 30.))
    self.assertEqual(ex.would_skip, {4: {'d': 41.05, 'v': 10.43, 'v_turn': 1.64}})

  def test_bypass_arm_pulses_a_turn_the_skip_test_would_skip(self):
    # 3c ladder regression: the stage 3c commit guard withheld arm B's first pulse on every turn the human drove faster than
    # v_turn (BypassExecutor lifted only the skip), so pulses_on_trigger and clear_decays_faster failed on all four --ab
    # runs. A far-side left placed at once 40 m ahead at 11.2 m/s that the car does not slow for: the live executor skips
    # it too fast with no pulse; arm B records that verdict and pulses on the far lead, as through stage 3b
    from openpilot.turnpilot.nav.tests.test_executor import Sim, far_left
    for bypass in (False, True):
      with self.subTest(bypass=bypass):
        sim = Sim(far_left(s=40., R=12.), v=11.2, v_set=11.2, follow_cap=False)
        if bypass:
          sim.ex = r4.BypassExecutor(sim.maneuvers, PROFILE, Counters())
        t = sim.ex.tracks[1]
        sim.until(lambda g, t=t: t.phase in ('done', 'skipped', 'missed') or t.latch is not None, limit_s=10.)
        pulses = [e for e in sim.events if e['event'] == 'pulse' and e['idx'] == 1]
        if not bypass:
          self.assertEqual((t.phase, t.cause, pulses), ('skipped', TOO_FAST, []))
          continue
        self.assertEqual([e['trigger'] for e in pulses], [LEAD])
        self.assertLessEqual(pulses[0]['d'], PROFILE.pulse.far_lead_no_openings_m)
        self.assertEqual(t.phase, 'committed')
        self.assertIn(1, sim.ex.would_skip)  # the verdict it bypassed is on record
        self.assertGreater(sim.ex.would_skip[1]['d'], pulses[0]['d'])

  def test_bypass_car_builds_bypass_executors_that_share_its_verdicts(self):
    from opendbc.car.structs import car
    route = SimpleNamespace(maneuvers=derive(parse(json.loads(Path(r5.DEMO_DOC).read_text()))))
    vehicle = r4.BypassCar(params=car.CarParams(maxLateralAccel=2.5))
    first, second = (vehicle.executor(route, PROFILE, Counters()) for _ in range(2))
    self.assertIsInstance(first, r4.BypassExecutor)
    self.assertIs(first.would_skip, vehicle.would_skip)
    self.assertIs(second.would_skip, vehicle.would_skip)
    self.assertIs(r4.navd_module.Executor, Executor)  # the patch ends with the call

  def test_non_turn_frames_skip_q_frames_after_an_edge_or_clear(self):
    q = 4
    b = [frame_row(k, edge=3 if k == 5 else 0) for k in range(30)]
    a = [frame_row(k, digest='z' if k in (8, 17, 20) else 'a') for k in range(30)]
    got = r4.non_turn_match(b, a, clears=[15], q=q)
    self.assertEqual(got['checked'], 20)  # 0-4, 10-14 and 20-29
    self.assertEqual(got['first_mismatches'], [20])  # 8 follows the edge at 5, 17 the clear at 15

  def test_bad_edges_are_at_standstill_or_while_stopping(self):
    edges = [frame_row(2, edge=6, standstill=True, v=0.), frame_row(4, edge=6), frame_row(8, edge=6)]
    ticks = [tick_row(k, stopping=k == 3) for k in range(10)]
    self.assertEqual([e['k'] for e in r4.bad_edges(edges, ticks)], [2, 4])

  def test_nav_edges_are_the_ones_only_the_route_arm_took(self):
    b = [frame_row(k, edge=6 if k in (3, 7) else 0) for k in range(10)]
    a = [frame_row(k, edge=6 if k == 7 else 0) for k in range(10)]
    self.assertEqual([r.k for r in r4.nav_edges(b, a)], [3])
    self.assertEqual([r.k for r in r4.nav_edges(b, None)], [3, 7])

  def test_d_jumps_find_a_corner_projection_jump(self):
    ticks, rows = [], []
    d = 20.
    for k in range(40):
      d = d - 0.5 if k else d
      if k == 28:
        d -= 14.
      ticks.append(tick_row(k, focus=focus(d)))
      rows.append(frame_row(k, v=10.))
    got = r4.d_jumps(ticks, rows, follow.TRUTH_ODO_M)[4]
    self.assertAlmostEqual(got['jump'], 14.)
    self.assertLess(got['d_after'], 0.)

  def test_decay_compares_the_clear_with_its_fork(self):
    arm = r4.Arm('B')
    after = [0.5, 0.2, 0.05] + [0.01] * 17
    arm.rows = [frame_row(k, digest='b', turn=(0., 0.9 if k < 10 else after[k - 10])) for k in range(30)]
    no_clear = [0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.15, 0.08, 0.05]
    arm.forks = [r4.Fork(10, None, 1, [(10 + j, 'b' if j == 7 else 'f', (0., p)) for j, p in enumerate(no_clear)])]
    got = r4.decay(arm)[0]
    self.assertEqual(got['frames_to_decay'], {'clear': 2, 'no_clear': 8})
    self.assertEqual(got['rejoined_k'], 17)
    self.assertTrue(got['faster'])

  def test_verdicts_name_turns_that_never_pulsed(self):
    def maneuver(idx: int, events: list[dict], trigger=None) -> dict:
      return {'idx': idx, 'kind': 'turn', 'gate': {'s_std': 1.5}, 'first_trigger': trigger, 'events': events}
    base = {'blocked_carControl': 10, 'logged_lat_off': 0, 'pulses': [{'idx': 2, 'trigger': GPS, 'd_ref': 4.99, 'planned_d': 5.,
                                                                       'landed': True}],
            'maneuvers': [maneuver(2, [{'what': 'pulse'}], GPS),
                          maneuver(1, [{'what': 'skipped', 'cause': 'positionUntrusted', 'd': 4.91}])],
            'responses': [], 'anchors': {}, 'nav_edges': [], 'bad_edges': [], 'decay': [], 'non_turn': None, 'faults': 0,
            'timing': {'core_share_at_20hz': 0.004}}
    v = r4.verdicts(base)
    self.assertTrue(v['pulses_on_trigger']['pass'])
    self.assertEqual(v['pulses_on_trigger']['measured']['skipped_in_window'], [(1, 'turn', 'positionUntrusted', 4.91)])
    missed = dict(base, maneuvers=base['maneuvers'] + [maneuver(4, [{'what': 'missed', 'cause': 'notTaken'}])])
    v = r4.verdicts(missed)
    self.assertFalse(v['pulses_on_trigger']['pass'])
    self.assertEqual(v['pulses_on_trigger']['measured']['never_pulsed'], [(4, 'turn', ['missed'])])
    self.assertFalse(v['non_turn_frames_match']['pass'])  # not exercised is not a pass
    self.assertFalse(v['clear_decays_faster']['pass'])

  def test_unpulsed_turns_get_their_own_outcome(self):
    """Stage 3a/3b executor: a turn done without a pulse (cause driver, noPulse, positionJump) or skipped positionJump has
    its own outcome, not never_pulsed. Only a driver's turn (lateral off) and a manual hand-over stay beside the verdict:
    the harness publishes latActive, so noPulse or positionJump means no pulse where one could go out, and the keep's
    pulse alone cannot pass the criterion. The stage 2 verdict is kept beside it."""
    def maneuver(idx: int, events: list[dict], kind: str = 'turn', trigger=None) -> dict:
      return {'idx': idx, 'kind': kind, 'gate': {'s_std': 1.5}, 'first_trigger': trigger, 'events': events}
    keep = maneuver(3, [{'what': 'pulse', 'trigger': 'keep'}, {'what': 'done'}], kind='keep', trigger='keep')
    base = {'blocked_carControl': 10, 'logged_lat_off': 0,
            'pulses': [{'idx': 3, 'trigger': 'keep', 'd_ref': 123.7, 'planned_d': 123.2, 'landed': True}],
            'maneuvers': [keep], 'responses': [], 'anchors': {}, 'nav_edges': [], 'bad_edges': [], 'decay': [],
            'non_turn': None, 'faults': 0, 'timing': {'core_share_at_20hz': 0.004}}
    jump_done = maneuver(4, [{'what': 'positionJump', 'd': 6.7}, {'what': 'done', 'cause': 'positionJump', 'pulsed': False}])
    self.assertEqual(r4.outcome_of(jump_done), {'label': 'takenUnpulsed', 'cause': 'positionJump', 'end': 'done'})
    r = dict(base, maneuvers=[keep, jump_done])
    v = r4.verdicts(r)['pulses_on_trigger']
    self.assertFalse(v['pass'])  # the keep's pulse alone does not pass while the turn went without one
    self.assertEqual((v['measured']['taken_unpulsed'], v['measured']['never_pulsed']), ([(4, 'turn', 'positionJump')], []))
    old = r4.pulses_on_trigger_old(r)
    self.assertFalse(old['pass'])
    self.assertEqual(old['measured']['never_pulsed'], [(4, 'turn', ['positionJump', 'done'])])
    for cause in ('noPulse',):
      v = r4.verdicts(dict(base, maneuvers=[keep, maneuver(4, [{'what': 'done', 'cause': cause, 'pulsed': False}])]))
      self.assertFalse(v['pulses_on_trigger']['pass'])
    driver = maneuver(4, [{'what': 'latInactive'}, {'what': 'done', 'cause': 'driver', 'pulsed': False}])
    v = r4.verdicts(dict(base, maneuvers=[keep, driver]))['pulses_on_trigger']
    self.assertTrue(v['pass'], v)
    self.assertEqual(v['measured']['handed_to_driver'], [(4, 'turn', 'takenUnpulsed', 'driver')])
    self.assertFalse(r4.pulses_on_trigger_old(dict(base, maneuvers=[keep, driver]))['pass'])  # stage 2 called it never_pulsed
    jump_skip = maneuver(4, [{'what': 'skipped', 'cause': 'positionJump', 'd': -3.1}])
    v = r4.verdicts(dict(base, maneuvers=[keep, jump_skip]))['pulses_on_trigger']
    self.assertTrue(v['pass'])
    self.assertEqual(v['measured']['skipped_in_window'], [(4, 'turn', 'positionJump', -3.1)])
    # a turn first seen behind the car mid-route: since stage 3c the executor logs it alreadyPassed (startsBehind is the
    # route start's, never behind)
    behind = maneuver(5, [{'what': 'skipped', 'cause': ALREADY_PASSED, 'behind': True, 'd': -2.}])
    self.assertEqual(r4.outcome_of(behind)['behind'], True)
    folded = maneuver(6, [{'what': 'manualPassed'}])
    self.assertEqual(r4.outcome_of(folded)['label'], 'manual')
    self.assertTrue(r4.verdicts(dict(base, maneuvers=[keep, folded]))['pulses_on_trigger']['pass'])
    self.assertEqual(r4.outcome_of(maneuver(7, [{'what': 'pulse'}], trigger='gps'))['label'], 'pulsed')
    self.assertEqual(r4.outcome_of(maneuver(8, [{'what': 'behind'}]))['label'], 'behind')
    self.assertEqual(r4.outcome_of(maneuver(9, []))['label'], 'noEnd')

  def test_d_jump_reads_the_tracker_not_the_held_d(self):
    """K4 holds the executor's d by odometry over a tracker jump, so navd's maneuverDistance no longer shows it; the
    vertex's route s less Progress.s does (and less s + residual, the estimate)."""
    ticks, rows = [], []
    s = 80.
    maneuvers = [SimpleNamespace(s=100.)] * 5
    for k in range(40):
      s = s + 0.5 if k else s
      jumped = s + (14. if k >= 28 else 0.)
      ticks.append(r4.TickRow(k, k * DT_MDL, jumped, 1.5, 'active', False, focus(100. - s), None,
                              residual=-14. if k >= 28 else 0.))
      rows.append(frame_row(k, v=10.))
    self.assertLess(abs(r4.d_jumps(ticks, rows, follow.TRUTH_ODO_M)[4]['jump']), 1e-6)  # the held d: smooth
    got = r4.s_jumps(ticks, rows, maneuvers, follow.TRUTH_ODO_M)[4]
    self.assertAlmostEqual(got['jump'], 14.)
    self.assertAlmostEqual(got['d_after'], 100. - ticks[28].s)
    est = r4.s_jumps(ticks, rows, maneuvers, follow.TRUTH_ODO_M, estimate=True)
    self.assertLess(abs(est[4]['jump']), 1e-6)  # a residual that undoes the jump: the estimate stayed put

  def test_a_maneuver_folded_into_a_manual_one_is_manual(self):
    """EX-6 folds the turns just past a manual maneuver into its announcement (manual, folded=[...]); a folded turn that
    logs nothing of its own is the driver's, not a noEnd that fails pulses_on_trigger."""
    arm = r4.Arm('B')
    arm.events = [{'name': 'turnpilot.maneuver', 'k': 1, 'what': 'manual', 't': 1., 'idx': 2, 'folded': [3]}]
    maneuvers = [SimpleNamespace(step=i, kind=('manual' if i == 2 else 'turn'), side='right', curb=False, s=100. * i)
                 for i in range(5)]
    rows = r4.maneuver_rows(arm, maneuvers, [], {3: {'s_std': 1.5}})
    folded = next(r for r in rows if r['idx'] == 3)
    self.assertEqual((folded['folded_into'], folded['outcome']['label']), (2, 'manual'))
    self.assertIsNone(next(r for r in rows if r['idx'] == 2)['folded_into'])
    self.assertEqual(r4.outcome_of({'events': [], 'first_trigger': None})['label'], 'noEnd')  # unfolded: as before

  def test_events_bound_to_no_maneuver_are_listed(self):
    """The approach hold (EX-3) logs with no maneuver: it is listed on its own, not dropped from every maneuver row."""
    arm = r4.Arm('B')
    arm.events = [{'name': 'turnpilot.maneuver', 'k': 3, 'what': 'hold', 't': 105.5, 'hold': 6.2, 'plain': 8.},
                  {'name': 'turnpilot.maneuver', 'k': 4, 'what': 'pulse', 't': 106., 'idx': 1},
                  {'name': 'turnpilot.nav_state', 'k': 4, 't': 106.}]
    self.assertEqual(r4.route_events(arm, 100.), [{'t': 5.5, 'what': 'hold', 'hold': 6.2, 'plain': 8.}])


def intent_event(ns: int, d: float, v_turn: float = 1.84, d_ti: float = 5.):
  msg = messaging.new_message(TP_INTENT, valid=True)
  it = getattr(msg, TP_INTENT)
  it.version = INTENT_VERSION
  it.state, it.routeId, it.maneuverIdx, it.maneuverKind, it.maneuverSide = 'active', 'r1', 1, 'turn', 'right'
  it.phase = 'committed' if d <= PROFILE.pulse.far_lead_max_m else 'armed'
  it.maneuverDistance, it.vTurn, it.turnInDistance = d, v_turn, d_ti
  it.vTarget = command(d, v_turn, PROFILE.approach, d_ti)
  msg.logMonoTime = ns
  return msg


def stamped(name: str, ns: int, **fields):
  msg = messaging.new_message(name)
  for key, value in fields.items():
    setattr(getattr(msg, name), key, value)
  msg.logMonoTime = ns
  return msg


def model_event(ns: int, v: float):
  """A straight plan at v (a whisker of yaw rate: SCC vision divides by it) with no lead."""
  msg = messaging.new_message('modelV2')
  t = [float(x) for x in ModelConstants.T_IDXS]
  zeros = [0.] * len(t)
  m = msg.modelV2
  m.position = log.XYZTData(t=t, x=[v * x for x in t], y=zeros, z=zeros)
  m.velocity = log.XYZTData(t=t, x=[v] * len(t), y=zeros, z=zeros)
  m.orientation = log.XYZTData(t=t, x=zeros, y=zeros, z=[1e-3 * x for x in t])
  m.orientationRate = log.XYZTData(t=t, x=zeros, y=zeros, z=[1e-3] * len(t))
  for j, lead in enumerate(m.init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS))):
    lead.probTime = ModelConstants.LEAD_T_OFFSETS[j]
    lead.t = ModelConstants.LEAD_T_IDXS
    lead.x = [200.] * len(ModelConstants.LEAD_T_IDXS)
    lead.v = lead.a = [0.] * len(ModelConstants.LEAD_T_IDXS)
  msg.logMonoTime = ns
  return msg


def approach_log(v_logged: float = 10., d0: float = 200., past: float = 20.) -> list[bytes]:
  """A nav log of a logged car that never slows, its intents counting down to a 90 deg curb-side right (v_turn 1.84)."""
  out = [stamped('carParams', 0, maxLateralAccel=2.5).to_bytes()]
  n = int((d0 + past) / (v_logged * DT_MDL))
  for k in range(n):
    ns = int(1e9 + k * DT_MDL * 1e9)
    out.append(stamped('carState', ns - 1000, vEgo=v_logged, vCruise=v_logged * 3.6).to_bytes())
    out.append(model_event(ns, v_logged).to_bytes())
    out.append(intent_event(ns, d0 - k * v_logged * DT_MDL).to_bytes())
  return out


class TestPlannerHarness(unittest.TestCase):
  def test_point_mass_lags_the_target_and_holds_at_standstill(self):
    v, a, dx = r5.point_mass(10., 0., 1., 0.25)
    self.assertAlmostEqual(a, 0.2)
    self.assertAlmostEqual(v, 10.01)
    self.assertAlmostEqual(dx, 10.005 * DT_MDL)
    v, a, _ = r5.point_mass(0.02, -1., -1., 0.25)
    self.assertEqual(v, 0.)
    self.assertEqual(a, 0.)  # a stopped car is not braking

  def test_next_index_goes_by_distance_and_runs_on_through_stops(self):
    frames = [r5.Frame(k, odo, None, None, None, None) for k, odo in enumerate((0., 1., 2., 2., 2., 3., 4.))]
    self.assertEqual(r5.next_index(frames, 0, 1.5, 5., 0), (1, 0, False))
    self.assertEqual(r5.next_index(frames, 1, 2., 5., 0), (2, 0, False))  # never into the logged car's stop by distance
    self.assertEqual(r5.next_index(frames, 2, 2., 0., 0), (3, 0, False))  # both stand: the log runs on in time
    self.assertEqual(r5.next_index(frames, 2, 2.5, 3., 0), (3, 0, False))  # the logged car stands, this one rolls up
    moving = [r5.Frame(k, float(k), None, None, None, None) for k in range(4)]
    self.assertEqual(r5.next_index(moving, 1, 1., 0., r5.STALL_FRAMES - 1), (1, r5.STALL_FRAMES, False))
    self.assertEqual(r5.next_index(moving, 1, 1., 0., r5.STALL_FRAMES), (2, r5.STALL_FRAMES, True))
    self.assertEqual(r5.next_index(moving, 1, 1.2, 0.06, 0), (1, 1, False))  # creeping short of the next frame
    self.assertEqual(r5.next_index(moving, 1, 1.2, 0.06, r5.STALL_FRAMES), (1, r5.STALL_FRAMES + 1, False))
    self.assertEqual(r5.next_index(moving, 1, 1.2, 0.06, r5.CREEP_FRAMES), (2, r5.CREEP_FRAMES, True))
    self.assertEqual(r5.next_index(moving, 1, 2.1, 3., r5.STALL_FRAMES), (2, 0, False))  # reaching a frame ends the stall

  def test_intent_follows_the_simulated_car_between_log_frames(self):
    frames = [r5.Frame(k, 0.5 * k, None, messaging.log_from_bytes(intent_event(k, 50. - 0.5 * k).to_bytes()), None, None)
              for k in range(3)]
    mid = getattr(r5.intent_for(frames, 0, 0.25), TP_INTENT)
    self.assertAlmostEqual(mid.maneuverDistance, 49.75)
    first, second = (getattr(frames[k].intent, TP_INTENT).vTarget for k in range(2))
    self.assertAlmostEqual(mid.vTarget, (first + second) / 2, places=4)
    self.assertIs(r5.intent_for(frames, 2, 1.25), frames[2].intent)  # the last frame: nothing to interpolate toward
    other = messaging.log_from_bytes(intent_event(1, 49.5).to_bytes()).as_builder()
    getattr(other, TP_INTENT).maneuverIdx = 2
    frames[1].intent = other.as_reader()
    self.assertIs(r5.intent_for(frames, 0, 0.25), frames[0].intent)  # a different maneuver ahead: no blend

  def test_odometer_d_replaces_navd_d_inside_30m(self):
    rows = [SimpleNamespace(d=d, x=x) for d, x in ((40., 0.), (35., 5.), (31., 9.), (28., 12.), (20., 20.), (-8., 26.))]
    self.assertEqual(r5.odometer_d(rows), [40., 35., 31., 28., 20., 14.])
    first_inside = [SimpleNamespace(d=d, x=x) for d, x in ((20., 0.), (-8., 6.))]
    self.assertEqual(r5.odometer_d(first_inside), [20., -8.])

  def test_rate_bound_is_read_from_the_document_turn(self):
    speeds = [(3.68, False), (1.6436, True)]
    self.assertTrue(r5.rate_bound_for(1.64, speeds))
    self.assertFalse(r5.rate_bound_for(3.683, speeds))
    self.assertIsNone(r5.rate_bound_for(2.5, speeds))

  def test_tp_events_never_change_engagement(self):
    rows = [r5.Row(0, 0., 0., 5., 0., 0., 0, 0, 255., None, None, None, None, None, (EventNameSP.tpNavInfo, EventNameSP.tpNavSkip))]
    got = r5.events(r5.Run(rows))
    self.assertEqual(set(got), {'tpNavInfo', 'tpNavSkip'})
    self.assertTrue(all(e['turnpilot'] and not e['engagement'] for e in got.values()))

  def test_accel_verdict_judges_turnpilots_own_command(self):
    """K12: the stock lead MPC braking below -1.5, and the achieved accel lagging it, are information; the verdict is
    turnPilot's own command (the cruise law's accel on every frame turnPilot sets the target, won or not)."""
    TP, CRUISE, MPC = r5.LPS.turnPilot, r5.LPS.cruise, r5.MpcSource
    def row(k: int, a_target: float, source: int, candidate: int, a_cruise: float, a: float | None = None) -> r5.Row:
      return r5.Row(k, k * DT_MDL, 0.5 * k, 10., a_target if a is None else a, a_target, source, candidate, 255., None, None,
                    None, None, None, (), a_cruise=a_cruise)
    lead_braking = [row(0, -0.2, CRUISE, MPC.cruise, -0.2),
                    row(1, -1.2, TP, MPC.cruise, -1.2),
                    row(2, -3.5, TP, MPC.lead0, -1.3),  # a lead wins while turnPilot sets the target
                    row(3, -3.5, CRUISE, MPC.lead1, -0.5),
                    row(4, -1.4, TP, MPC.cruise, -1.4, a=-2.6)]  # turnPilot wins again; the car still lags the braking
    doc = json.loads(r5.DEMO_DOC.read_text())

    def accel(rows: list[r5.Row]) -> dict:
      return r5.summarize(r5.Run(rows), r5.NavLog([], None), doc, True, PROFILE, 2.5)['verdicts']['accel_at_least_min']

    v = accel(lead_braking)
    self.assertTrue(v['pass'], v)
    old = r5.summarize(r5.Run(lead_braking), r5.NavLog([], None), doc, True, PROFILE, 2.5)['old_verdicts']
    self.assertFalse(old['accel_at_least_min_every_frame']['pass'])  # stage 2: every frame, whatever won
    self.assertEqual(old['accel_at_least_min_every_frame']['measured']['below_frames'], 3)
    m = v['measured']
    self.assertEqual((m['min_a_target_turnpilot'], m['turnpilot_frames'], m['turnpilot_below_frames']), (-1.4, 3, 0))
    # the all-frame minimum stays in the report, with what won the planner's min() on each frame below -1.5
    self.assertEqual((m['min_a_target'], m['min_a'], m['below_frames']), (-3.5, -3.5, 3))
    self.assertEqual(m['min_a_target_at'], {'t': 0.1, 'source': 'turnPilot', 'candidate': 'lead0'})
    self.assertEqual(m['below_by_candidate'], {'turnPilot/lead0': 1, 'cruise/lead1': 1, 'turnPilot/cruise': 1})
    self.assertEqual([(b['source'], b['candidate']) for b in m['below']],
                     [('turnPilot', 'lead0'), ('cruise', 'lead1'), ('turnPilot', 'cruise')])

    v = accel(lead_braking + [row(5, -1.6, TP, MPC.cruise, -1.6)])
    self.assertFalse(v['pass'])
    self.assertEqual(v['measured']['turnpilot_below_frames'], 1)
    v = accel(lead_braking + [row(5, -3.5, TP, MPC.lead0, -1.55)])  # turnPilot's own command, even where a lead won
    self.assertFalse(v['pass'])
    v = accel([r for r in lead_braking if r.source != TP] + [row(5, -0.5, CRUISE, MPC.cruise, -2.)])
    self.assertFalse(v['pass'])  # turnPilot never set the target: not exercised is not a pass
    self.assertIsNone(v['measured']['min_a_target_turnpilot'])

  def test_nav_log_round_trip_and_planner_on_a_straight_approach(self):
    with tempfile.TemporaryDirectory() as tmp:
      path = Path(tmp) / 'approach_nav.rlog.zst'
      r4.write_nav_log(path, approach_log())
      nav_log = r5.read_nav_log(path)
    self.assertEqual(nav_log.max_lateral_accel, 2.5)
    self.assertEqual(len(nav_log.frames), 440)
    self.assertTrue(all(f.intent is not None for f in nav_log.frames))
    self.assertAlmostEqual(nav_log.frames[100].odo - nav_log.frames[0].odo, 50., places=3)

    with OpenpilotPrefix('tp_replay_planner_test'):
      run = r5.simulate(nav_log, True, PROFILE, e2e=False)
    turn = r5.turns(run, [(1.84, True)], PROFILE)[0]
    self.assertIsNotNone(turn['bind'])
    self.assertIsNotNone(turn['turn_in'])
    self.assertTrue(turn['turn_in_ok'], turn)
    self.assertLess(turn['turn_in']['v'], 1.84 + PROFILE.approach.skip_tol_rate_mps)
    self.assertGreaterEqual(turn['min_a'], PROFILE.approach.a_cruise_min_mps2 - 1e-6)
    self.assertIsNotNone(turn['min_a_target_turnpilot'])
    self.assertGreaterEqual(turn['min_a_target_turnpilot'], PROFILE.approach.a_cruise_min_mps2 - 1e-6)
    # where the cruise law wins while turnPilot sets the target, turnPilot's command is the planner's output
    won = [r for r in run.rows if r.source == r5.LPS.turnPilot and r.candidate == r5.MpcSource.cruise]
    self.assertTrue(won)
    self.assertTrue(all(abs(r.a_cruise - r.a_target) < 1e-9 for r in won))
    self.assertEqual(run.stalls, 0)
    self.assertGreater(len(run.rows), len(nav_log.frames))  # the simulated car slows; the logged one did not


class Stop(Exception):
  """Raised by a stand-in once it has recorded what the test needs."""


class TestOfflineGuard(unittest.TestCase):
  """The harnesses turn the offline guard on in main, never at import: a test process that imports them must keep
  URLFile as it was, or every later test in that process runs with the network refused (review3 L5)."""

  def setUp(self):
    self.was_enabled = offline.enabled()
    offline.disable()
    self.addCleanup(offline.enable if self.was_enabled else offline.disable)

  def test_importing_the_harnesses_leaves_the_guard_off(self):
    # a fresh interpreter: this process imported them at collection
    code = ("from openpilot.tools.turnpilot import desire_probe, replay_nav_model, offline; "
            + "print('guard', offline.enabled())")
    env = dict(os.environ)
    env.setdefault('SCALE', '1')
    out = subprocess.run([sys.executable, '-c', code], env=env, capture_output=True, text=True, timeout=120)
    self.assertEqual(out.returncode, 0, out.stderr)
    self.assertEqual(out.stdout.strip().splitlines()[-1], 'guard False')

  def test_desire_probe_main_reads_under_the_guard(self):
    seen = []

    def load_segment(name: str, replay: bool):
      seen.append((name, replay, offline.enabled()))
      raise Stop

    with tempfile.TemporaryDirectory() as tmp, mock.patch.object(probe, 'load_segment', load_segment):
      with self.assertRaises(Stop):
        probe.main(['--route', SEG0, '--out', f'{tmp}/profile.json', '--report', f'{tmp}/report.json'])
    self.assertEqual(seen, [(SEG0, True, True)])

  def test_load_segment_reads_its_log_under_the_guard_and_restores_it(self):
    seen = []

    def log_reader(path: str, sort_by_time: bool = False):
      seen.append((path, offline.enabled()))
      raise Stop

    with mock.patch.object(offline, 'cached_file', lambda segment, name: f'{segment}:{name}'), \
         mock.patch.object(probe, 'LogReader', log_reader):
      with self.assertRaises(Stop):
        probe.load_segment(SEG0, replay=False)
    self.assertEqual(seen, [(f'{SEG0}:rlog.zst', True)])
    self.assertFalse(offline.enabled())


if __name__ == '__main__':
  unittest.main()
