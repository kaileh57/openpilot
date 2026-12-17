import math
import os
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.turnpilot.intent import INTENT_VERSION, TP_INTENT, IntentReader

STALE_S = 0.5


def intent_msg(pulse_seq: int, fault: bool = False) -> bytes:
  msg = messaging.new_message(TP_INTENT)
  intent = getattr(msg, TP_INTENT)
  intent.version = INTENT_VERSION
  intent.pulseSeq = pulse_seq
  intent.fault = fault
  return msg.to_bytes()


class TestIntentReader(OpenpilotTestCase):
  def publisher(self) -> messaging.PubMaster:
    return messaging.PubMaster([TP_INTENT])  # before the reader: a new publisher resets msgq's readers

  def receive(self, pm: messaging.PubMaster, reader: IntentReader, msg: bytes) -> None:
    deadline = time.monotonic() + 2.
    while True:
      pm.send(TP_INTENT, msg)
      if reader.update():
        return
      self.assertLess(time.monotonic(), deadline, "intent never arrived")
      time.sleep(0.001)

  def test_update_never_blocks_without_publisher(self):
    reader = IntentReader()
    durations = []
    for _ in range(21):
      start = time.monotonic()
      reader.update()
      durations.append(time.monotonic() - start)
    self.assertLess(sorted(durations)[len(durations) // 2], 0.005)  # a blocking update waits 100 ms per call

  def test_no_publisher(self):
    reader = IntentReader()
    self.assertFalse(reader.update())
    self.assertFalse(reader.seen)
    self.assertIsNone(reader.last)
    self.assertEqual(reader.age(), math.inf)
    self.assertIsNone(reader.get(STALE_S))
    self.assertTrue(reader.stopped(STALE_S))

  def test_fresh_then_stale_by_receipt_time(self):
    pm = self.publisher()
    reader = IntentReader()
    self.receive(pm, reader, intent_msg(7))
    received = reader.sm.recv_time[TP_INTENT]
    self.assertEqual(reader.get(STALE_S).pulseSeq, 7)
    self.assertFalse(reader.stopped(STALE_S))
    self.assertFalse(reader.update())  # nothing new

    self.assertTrue(reader.fresh(0.25, now=received + 0.25))
    self.assertFalse(reader.fresh(0.25, now=received + 0.3))
    self.assertEqual(reader.get(STALE_S, now=received + 0.3).pulseSeq, 7)
    self.assertIsNone(reader.get(STALE_S, now=received + 0.6))
    self.assertTrue(reader.stopped(STALE_S, now=received + 0.6))
    self.assertEqual(reader.last.pulseSeq, 7)  # the last values stay readable for a local finish

  def test_fault_counts_as_stopped(self):
    pm = self.publisher()
    reader = IntentReader()
    self.receive(pm, reader, intent_msg(1, fault=True))
    self.assertIsNotNone(reader.get(STALE_S))
    self.assertTrue(reader.stopped(STALE_S))

  def test_conflated(self):
    pm = self.publisher()
    reader = IntentReader()
    for seq in (1, 2):
      pm.send(TP_INTENT, intent_msg(seq))
    self.receive(pm, reader, intent_msg(3))
    self.assertEqual(reader.last.pulseSeq, 3)
    self.assertFalse(reader.update())

  def test_simulation_alive_is_not_freshness(self):
    os.environ['SIMULATION'] = '1'
    pm = self.publisher()
    reader = IntentReader()
    self.receive(pm, reader, intent_msg(1))
    time.sleep(STALE_S + 0.1)
    reader.update()
    self.assertTrue(reader.sm.alive[TP_INTENT] and reader.sm.freq_ok[TP_INTENT])  # what SIMULATION reports
    self.assertIsNone(reader.get(STALE_S))
    self.assertTrue(reader.stopped(STALE_S))
