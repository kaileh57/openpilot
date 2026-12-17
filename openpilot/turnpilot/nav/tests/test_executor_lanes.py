"""Stage 3b lane findings, closed-loop through test_executor's simulated car: turn pockets (EX-2, EX-9), the keep request
window (EX-10) and the end of a keep (EX-15, EX-16). Stage 3c: the lane prompt is paced, not repeated every 3 s
(EX10-LANE-PROMPT-NAG)."""
import itertools
import math
import unittest

from openpilot.turnpilot.nav.adapters import Lane
from openpilot.turnpilot.nav.executor import (HANDBACK, LANE_CHIMES, LANE_HOLD_S, LANE_NOT_REACHED, LANE_YOURSELF, LANE_YOURSELF_2,
                                              PROMPT_REPEAT_S, WRONG_EXIT, Executor)
from openpilot.turnpilot.nav.tests.test_executor import DT, PROFILE, Sim, ended, maneuver, route

# EX-2: a 2+2 arterial whose junction adds a left-turn pocket. Valhalla lists the junction's lanes: [left, straight,
# straight right], lane_count 3. Upstream the road has two lanes each way, so left of the left through lane is the centre line.
POCKET = (Lane(('left',), True), Lane(('straight',), False), Lane(('straight', 'right'), False))
BAY = (Lane(('left',), True), Lane(('straight',), False), Lane(('straight',), False), Lane(('right',), False))  # and a right bay
CHANGE_S = (2., 1.)  # laneChangeStarting, then laneChangeFinishing


def pocket_turn(s: float = 500., lanes=POCKET, lane_count: int = 3) -> list:
  return route(maneuver('turn', 'left', s=s, R=12., lanes=lanes, lane_count=lane_count, curb=False))


class Driver:
  """Drives a Sim: signals and changes lanes for every nav lane request with laneOk (a stalk-confirmed change that runs
  CHANGE_S), and moves into the pocket on their own from `enter_at` m before the vertex, as the driver must."""

  def __init__(self, sim: Sim, after: dict[str, str], enter_at: float | None = None) -> None:
    self.sim, self.after, self.enter_at = sim, after, enter_at
    self.change_t: float | None = None
    self.requests: list[tuple[float, str, str, bool]] = []  # (d, the lane the model shows, laneNeed, laneOk)

  def tick(self):
    sim = self.sim
    g = sim.tick()
    if g.lane_need != 'none':
      self.requests.append((sim.log[-1][1], sim.lines, g.lane_need, g.lane_ok))  # d as the executor saw it
      if g.lane_ok and self.change_t is None and sim.lines in self.after:
        self.change_t = sim.now
    if self.change_t is not None:
      el = sim.now - self.change_t
      if el < CHANGE_S[0]:
        sim.lcs = 'laneChangeStarting'
      elif el < sum(CHANGE_S):
        sim.lcs = 'laneChangeFinishing'
      else:
        sim.lcs, sim.lines, self.change_t = 'off', self.after[sim.lines], None
    if self.enter_at is not None and sim.d <= self.enter_at and sim.lines == 'twoWay':
      sim.lines = 'pocket'
    return g

  def until_ended(self, limit_s: float = 150.):
    for _ in range(int(limit_s / DT)):
      g = self.tick()
      if ended(g):
        return g
    raise AssertionError('maneuver never ended')


def drive_pocket(enter_at: float | None, v: float = 13.4, **kw) -> tuple[Sim, Driver]:
  sim = Sim(pocket_turn(**kw), v=v, v_set=v, lines='twoWayCurb')
  driver = Driver(sim, {'twoWayCurb': 'twoWay'}, enter_at)
  driver.until_ended()
  return sim, driver


def handbacks(sim: Sim) -> list[tuple[float, str, str]]:
  return [(d, a.text1, a.text2) for _, d, g in sim.log for a in g.alerts if a.event == HANDBACK]


class TestPocket(unittest.TestCase):
  def test_never_requested_into_a_lane_not_there(self):
    """EX-2: the car asks for the left through lane, which the junction carries straight on, and never for the pocket: in
    the left through lane nothing establishes a lane further left, so laneNeed stays none and the driver is told."""
    sim, driver = drive_pocket(enter_at=None)
    allowed = [(d, lines, need) for d, lines, need, ok in driver.requests if ok]
    self.assertTrue(allowed)
    for d, lines, need in allowed:
      self.assertEqual((lines, need), ('twoWayCurb', 'left'), f'request at {d:.0f} m')
    # the request just run shows laneOk false in the left through lane until the debounced verdict has seen the change
    late = [d for d, lines, _, ok in driver.requests if lines != 'twoWayCurb']
    self.assertLessEqual(len(late), round((LANE_HOLD_S + 0.1) / DT))
    told = handbacks(sim)
    self.assertEqual([(t1, t2) for _, t1, t2 in told], [(LANE_YOURSELF.format('left'), LANE_YOURSELF_2)])
    self.assertLess(told[0][0], allowed[-1][0])  # once the car is in the left through lane
    self.assertTrue(all(d > told[0][0] for d in late))
    self.assertEqual(sum("Signal left to change lanes" == a.text1 for _, d, g in sim.log for a in g.alerts if d < told[0][0]), 0)

  def test_not_taken_is_skipped_before_any_pulse(self):
    """EX-9: a driver who never takes the pocket: the skip comes where the first pulse would, and no pulse goes out."""
    sim, _ = drive_pocket(enter_at=None)
    self.assertEqual(sim.g.phase, 'skipped')
    skip = [e for e in sim.events if e['event'] == 'skipped']
    self.assertEqual([e['cause'] for e in skip], [LANE_NOT_REACHED])
    self.assertLessEqual(skip[0]['d'], PROFILE.pulse.far_lead_no_openings_m)
    self.assertGreater(skip[0]['d'], PROFILE.pulse.entry_pulse_m)
    self.assertEqual(sim.pulses(), [])

  def test_short_pocket_is_turned(self):
    """EX-9: pockets that open 30-60 m before the vertex, entered by the driver: the turn goes on from the pocket. With a
    right-turn bay in the list (BAY) the model counts the bay only once it opens, so the pocket frame (1, 2) is also that of
    a car left in the leftmost through lane after the bay opened. That frame proves no lane wrong, and by the rule for a
    lane range that includes a valid lane (lanes.lane_skip) the turn goes on from it."""
    for lanes, count in ((POCKET, 3), (BAY, 4)):
      for enter_at in (60., 40., 30.):
        with self.subTest(lanes=len(lanes), enter_at=enter_at):
          self.short_pocket(enter_at, lanes=lanes, lane_count=count)

  def short_pocket(self, enter_at: float, **kw) -> None:
    sim, driver = drive_pocket(enter_at=enter_at, **kw)
    self.assertEqual(sim.g.phase, 'done')
    self.assertEqual([e for e in sim.events if e['event'] == 'skipped'], [])
    self.assertLessEqual(sim.pulses()[0]['d'], PROFILE.pulse.far_lead_no_openings_m)
    self.assertTrue(all(lines == 'twoWayCurb' for _, lines, _, ok in driver.requests if ok))

  def test_one_lane_road_widening_at_the_junction(self):
    """EX-2: a 1+1 road whose junction lists [left, straight right]. The curb-lane frame is that of a two-lane one-way road,
    and lane_count 2 used to allow a change left into oncoming traffic from 400 m."""
    lanes = (Lane(('left',), True), Lane(('straight', 'right'), False))
    sim = Sim(pocket_turn(lanes=lanes, lane_count=2), v=13.4, v_set=13.4, lines='twoCurb')
    driver = Driver(sim, {}, enter_at=None)
    g = driver.until_ended()
    self.assertEqual(driver.requests, [])
    self.assertEqual([t1 for _, t1, _ in handbacks(sim)], [LANE_YOURSELF.format('left')])
    self.assertEqual((g.phase, sim.pulses()), ('skipped', []))


class TestKeepWindow(unittest.TestCase):
  """EX-10: a keep's lane requests start n x max(800 m, 30 s x v) before the gore, and a lane change under way is never cut
  off by the deadline."""

  @staticmethod
  def keep(s: float) -> list:
    return route(maneuver('keep', 'right', s=s, theta=20., R=60., action='ramp', road='Exit 12'))

  def first_request(self, v: float, lines: str) -> float:
    sim = Sim(self.keep(2200.), v=v, v_set=v, lines=lines, follow_cap=False)
    sim.until(lambda g: g.lane_need != 'none')
    return sim.log[-1][1]

  def test_requests_start_by_speed_and_lanes(self):
    self.assertAlmostEqual(self.first_request(30., 'two'), 900., delta=2.)
    self.assertAlmostEqual(self.first_request(20., 'two'), 800., delta=2.)
    self.assertAlmostEqual(self.first_request(30., 'three'), 1800., delta=2.)  # two lanes between the car and the curb

  def drive(self, v: float, change_at: float, change_s: float) -> tuple[Sim, object]:
    """The driver ignores the requests until change_at m before the gore, then signals; the change runs change_s."""
    sim = Sim(self.keep(1500.), v=v, v_set=v, lines='two', follow_cap=False)
    sim.until(lambda g: sim.d <= change_at)
    start = sim.now
    while not (ended(sim.g) or sim.g.phase == 'committed'):
      el = sim.now - start
      sim.lcs = 'laneChangeStarting' if el < 0.6 * change_s else 'laneChangeFinishing' if el < change_s else 'off'
      if el >= change_s:
        sim.lines = 'twoCurb'
      sim.tick()
    return sim, sim.g

  def test_change_under_way_at_the_deadline_is_not_cut_off(self):
    for v in (25., 29., 33.):
      deadline = max(300., 12. * v)
      with self.subTest(v=v):
        sim, g = self.drive(v, change_at=deadline + 0.5 * v, change_s=4.)
        self.assertEqual(g.phase, 'committed')
        self.assertEqual([e for e in sim.events if e['event'] == 'skipped'], [])
        self.assertEqual(g.desire, 'keepRight')

  def test_change_unfinished_near_the_gore_is_skipped(self):
    # still changing lanes keep_lead_min_m before the gore: too late for the keep, a loud skip
    sim, g = self.drive(25., change_at=max(300., 12. * 25.) + 1., change_s=12.)
    self.assertEqual(g.phase, 'skipped')
    skip = [e for e in sim.events if e['event'] == 'skipped']
    self.assertEqual([e['cause'] for e in skip], [LANE_NOT_REACHED])
    self.assertAlmostEqual(skip[0]['d'], PROFILE.pulse.keep_lead_min_m, delta=2.)
    self.assertIn("Turn skipped: lane not reached", [a.text1 for a in g.alerts])

  def test_driver_who_reacts_in_time_reaches_the_exit(self):
    """The finder's sweep (f4_keep_window): the driver signals 1 s after the first prompt."""
    for v in (20., 25., 29., 33.):
      for change_s in (3., 4., 5.):
        with self.subTest(v=v, change_s=change_s):
          sim = Sim(self.keep(1500.), v=v, v_set=v, lines='two', follow_cap=False)
          sim.until(lambda g: any(a.text1 == "Signal right to change lanes" for a in g.alerts))
          sim.tick(int(1. / DT))
          start = sim.now
          while not (ended(sim.g) or sim.g.phase == 'committed'):
            el = sim.now - start
            sim.lcs = 'laneChangeStarting' if el < 0.6 * change_s else 'laneChangeFinishing' if el < change_s else 'off'
            if el >= change_s:
              sim.lines = 'twoCurb'
            sim.tick()
          self.assertEqual(sim.g.phase, 'committed')

  def test_prompt_is_paced_not_repeated(self):
    """EX10-LANE-PROMPT-NAG (stage3b review r5b): a driver who never signals. Through navd's AlertList and the real
    AlertManager at 100 Hz, as selfdrived plays it, the chimed "Signal right to change lanes" sounded every 3 s of the
    request window: 9 times (two lanes, 20 m/s), 6 (two, 30 m/s), 21 (three, 20 m/s) and 16 (three, 30 m/s). Now at most
    LANE_CHIMES per request, and once in the last 10 s before the request deadline."""
    from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
    from openpilot.turnpilot.events import TP_ALERTS
    from openpilot.turnpilot.nav.outputs import EVENT_IDS, AlertList
    names = {i: name for name, i in EVENT_IDS.items()}
    text = "Signal right to change lanes"
    for lines in ('two', 'three'):
      for v in (20., 30.):
        with self.subTest(lines=lines, v=v):
          sim = Sim(self.keep(4000.), v=v, v_set=v, lines=lines, follow_cap=False)
          al, am, frame, starts, last, deadline_t = AlertList(), AlertManager(), 0, [], None, None
          while not (ended(sim.g) if sim.log else False) and sim.d > 0.:
            g = sim.tick()
            if deadline_t is None and sim.d <= max(300., 12. * v):
              deadline_t = sim.now
            for a in g.alerts:
              al.raise_alert(a, sim.now, urgent=True)  # as NavD._step raises them
            listed = {}
            for a in al.listed(sim.now, True):
              listed.setdefault(EVENT_IDS[a.event], (a.text1, a.text2))
            for _ in range(5):  # selfdrived's 100 Hz under navd's 20 Hz
              alerts = []
              for event, texts in listed.items():
                spec = TP_ALERTS[event]
                alert = spec.alert(texts)
                alert.alert_type, alert.event_type = f'{names[event]}/{spec.event_type}', spec.event_type
                alerts.append(alert)
              am.add_many(frame, alerts)
              am.process_alerts(frame, set())
              cur = am.current_alert
              key = (cur.alert_text_1, am.alerts[cur.alert_type].start_frame if cur.alert_type in am.alerts else None)
              if cur.alert_text_1 == text and key != last and str(cur.audible_alert) != 'none':
                starts.append(sim.now)
              last = key
              frame += 1
          self.assertIsNotNone(deadline_t)
          self.assertGreaterEqual(len(starts), 2, starts)  # said when the request starts, and again before the deadline
          self.assertLessEqual(len(starts), LANE_CHIMES, starts)
          self.assertTrue(any(deadline_t - 10. <= t <= deadline_t for t in starts), (starts, deadline_t))
          self.assertEqual(sim.g.phase, 'skipped')  # still loud at the deadline: the keep is skipped, lane not reached

  def test_prompt_schedule(self):
    # the same pacing for any time a request has left to its deadline, at a steady speed: said when it starts, never
    # under PROMPT_REPEAT_S apart, LANE_CHIMES at most, and once in the last 10 s (a request started 10.5 s out included)
    t = Sim(self.keep(1500.)).ex.tracks[1]
    for start in (65., 25., 12., 10.5, 6.):
      with self.subTest(start=start):
        t.need_chimes, t.need_t = 0, -math.inf
        lefts = [start - i * DT for i in range(int(start / DT))]
        said = [left for left in lefts if Executor._need_chime(t, left, start - left)]
        self.assertEqual(said[0], start)
        self.assertLessEqual(len(said), LANE_CHIMES)
        self.assertTrue(all(a - b >= PROMPT_REPEAT_S - 1e-6 for a, b in itertools.pairwise(said)), said)
        self.assertTrue(any(left <= 10. for left in said), said)


class TestTurnLaneChange(unittest.TestCase):
  def test_change_under_way_at_the_turn_deadline_is_not_cut_off(self):
    """EX-10's rule for turns: a nav lane change toward the curb lane started just before the deadline finishes, and the turn
    is pulsed from the right lane."""
    lanes = (Lane(('straight',), False), Lane(('right',), True))
    sim = Sim(route(maneuver('turn', 'right', s=400., lanes=lanes, lane_count=2)), v=10., v_set=10., lines='two',
              anchor_before=2.)
    sim.until(lambda g: g.lane_need == 'right' and sim.d <= 66.)
    start = sim.now
    while not ended(sim.g) and sim.g.phase not in ('committed', 'executing'):
      el = sim.now - start
      sim.lcs = 'laneChangeStarting' if el < 2.5 else 'laneChangeFinishing' if el < 4. else 'off'
      if el >= 4.:
        sim.lines = 'twoCurb'
      sim.tick()
    self.assertIn(sim.g.phase, ('committed', 'executing'))
    self.assertEqual([e for e in sim.events if e['event'] == 'skipped'], [])


class TestKeepAwayFromCurb(unittest.TestCase):
  def test_counted_lane_is_the_drivers(self):
    """EX-2 for a left exit whose route gives only lane_count 3: the count once allowed nav lane changes left from the curb
    lane; it establishes no lane now, so the driver is told to take the lane, and the keep goes out as with no lane data."""
    keep = maneuver('keep', 'left', s=1500., theta=-30., R=200., action='off ramp', road='Exit 12', lane_count=3)
    sim = Sim(route(keep), v=25., v_set=25., lines='twoCurb', follow_cap=False)
    g = sim.until(lambda g: ended(g) or g.phase == 'committed')
    self.assertEqual(g.phase, 'committed')
    self.assertEqual([g.lane_need for _, _, g in sim.log if g.lane_need != 'none'], [])
    self.assertEqual([(t1, t2) for _, t1, t2 in handbacks(sim)], [(LANE_YOURSELF.format('left'), LANE_YOURSELF_2)])
    self.assertEqual(g.desire, 'keepLeft')

  def test_listed_exit_lane_is_the_drivers(self):
    """EX-2 for a left exit listed [slight left (valid), straight, straight]: the exit lane may open only near the gore, so
    from the left through lane the car neither asks for it nor pulses from a lane the list proves wrong: the driver is told,
    and a car still in that lane at the deadline is skipped."""
    lanes = (Lane(('slight left',), True), Lane(('straight',), False), Lane(('straight',), False))
    keep = maneuver('keep', 'left', s=1500., theta=-30., R=200., action='off ramp', road='Exit 12', lanes=lanes, lane_count=3)
    sim = Sim(route(keep), v=25., v_set=25., lines='two', follow_cap=False)
    g = sim.until(lambda g: ended(g) or g.phase == 'committed')
    self.assertEqual(g.phase, 'skipped')
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'skipped'], [LANE_NOT_REACHED])
    self.assertEqual(sim.pulses(), [])
    self.assertEqual([g.lane_need for _, _, g in sim.log if g.lane_need != 'none'], [])
    self.assertEqual([t1 for _, t1, _ in handbacks(sim)], [LANE_YOURSELF.format('left')])

  def test_one_frame_does_not_tell_the_driver(self):
    """The handback chimes once and cannot be taken back, so it waits for a verdict that has held: one frame that reads
    the car a lane further left says nothing, and the same reading held does."""
    lanes = (Lane(('slight left',), True), Lane(('straight',), False), Lane(('straight',), False))
    keep = maneuver('keep', 'left', s=1500., theta=-30., R=200., action='off ramp', road='Exit 12', lanes=lanes, lane_count=3)
    for frames, told in ((1, []), (round((LANE_HOLD_S + 0.1) / DT), [LANE_YOURSELF.format('left')])):
      with self.subTest(frames=frames):
        sim = Sim(route(keep), v=25., v_set=25., lines='twoCurb', follow_cap=False)
        sim.until(lambda g: g.lane_need == 'left')  # asked for the left through lane, which the list establishes
        sim.lines = 'two'
        sim.tick(frames)
        sim.lines = 'twoCurb'
        sim.tick(round(3. / DT))
        self.assertEqual([t1 for _, t1, _ in handbacks(sim)], told)


class TestKeepEnd(unittest.TestCase):
  KEEP = maneuver('keep', 'right', s=700., theta=30., R=200., action='off ramp', road='Exit 12')

  def committed(self) -> Sim:
    sim = Sim(route(self.KEEP), v=20., v_set=20., lines='twoCurb', follow_cap=False)
    sim.until(lambda g: g.phase == 'committed')
    return sim

  def test_no_refresh_past_the_gore(self):
    """EX-15: the desire helper refreshes a keep only while repulseOk; past the gore the keep has chosen its branch."""
    sim = self.committed()
    sim.until(lambda g: g.maneuver_distance < 0.)
    self.assertEqual(sim.g.phase, 'executing')
    self.assertEqual(sim.g.desire, 'keepRight')
    self.assertFalse(sim.g.repulse_ok)
    self.assertTrue(any(g.repulse_ok for _, d, g in sim.log if 0. < d < 50.))

  def test_mainline_after_a_keep_pulse_is_missed(self):
    """EX-16: the keep was pulsed but the car stayed on the main road: once the branches are 8 m apart that is a wrong exit,
    not done."""
    sim = self.committed()
    while not ended(sim.g):
      sim.lateral = min(sim.d, 0.) * math.sin(math.radians(30.))
      sim.tick()
    self.assertEqual((sim.g.phase, sim.g.reroute.reason), ('missed', 'missedTurn'))
    self.assertEqual([e['cause'] for e in sim.events if e['event'] == 'missed'], [WRONG_EXIT])
    # on the ramp it is done, as before
    sim = self.committed()
    sim.until(ended)
    self.assertEqual(sim.g.phase, 'done')
    self.assertLessEqual(sim.log[-1][1], -PROFILE.pulse.keep_stop_past_gore_m)


if __name__ == '__main__':
  unittest.main()
