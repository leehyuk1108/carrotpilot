# ruff: noqa: B006, B023, B905, E731
import asyncio
from contextlib import nullcontext
from datetime import UTC, datetime
import errno
import json
import math
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace
import unittest  # noqa: TID251
from unittest.mock import AsyncMock, MagicMock, patch  # noqa: TID251

from openpilot.selfdrive.carrot.phone_doors.doors import DoorCommand
from openpilot.selfdrive.carrot.phone_doors.motion import MOVED, STEPPED, STILL, UNSURE, WALKED
from openpilot.selfdrive.carrot.phone_doors.monitor import (
  Approach, car_heard_locked, door_open, CONNECT_NOT_READY, LINK_ERROR, LocalLockEdge, LockGrace, finish_door_action, monitor,
  Car, record_intent, secure_sample, standing, Handle, UnlockTiming, FAST_PERIOD_S, RECEIVED_PERIOD_S, UNLOCK_TRACE_MAX_SAMPLES,
)

NOW = 1_800_000_000
WALK, REST = [40] * 16, [0] * 16   # what the phone answers: 2 m/s² of shaking every second, or none
PICKED_UP = [29, 80, 15] + [0] * 13   # indoors, at -15
CARRIED = [9, 11, 13, 32, 80, 22, 26, 21, 5, 4, 5, 13, 10, 12, 12, 6]   # indoors, at -18


def setUpModule():
  """Never touch a real car. Run on a comma, this file once left a time to come in /data/wayon-door, which blocked every
  automatic unlock for a day."""
  if Path("/data/openpilot").exists():
    raise unittest.SkipTest("these tests do not run on a comma")
  folder = tempfile.TemporaryDirectory()
  unittest.addModuleCleanup(folder.cleanup)
  (Path(folder.name) / "key").touch()
  for name, value in (("openpilot.selfdrive.carrot.phone_doors.by_phone.BOARD_KEY", str(Path(folder.name) / "key")),   # a car with the board
                      ("openpilot.selfdrive.carrot.phone_doors.monitor.PRIVATE_DIR", Path(folder.name)),
                      ("openpilot.selfdrive.carrot.phone_doors.doors.PRIVATE_DIR", Path(folder.name)),
                      ("openpilot.selfdrive.carrot.phone_doors.monitor.HANDLE_STATE", Path(folder.name) / "b1-handle.json"),
                      ("openpilot.selfdrive.carrot.phone_doors.monitor.CAR_STATE", Path(folder.name) / "car.json"),
                      ("openpilot.selfdrive.carrot.phone_doors.monitor.STANDING_STATE", Path(folder.name) / "carrot_parked.json"),
                      ("openpilot.selfdrive.carrot.phone_doors.monitor.DOOR_SWITCH", Path(folder.name) / "OffroadDoorOpen"),
                      ("openpilot.selfdrive.carrot.phone_doors.monitor.LOCAL_LOCK_STATE", Path(folder.name) / "door_lock_status.json")):
    aside = patch(name, value)
    aside.start()
    unittest.addModuleCleanup(aside.stop)


def iso(seconds):
  return datetime.fromtimestamp(seconds, UTC).isoformat()


class UnlockTest(unittest.IsolatedAsyncioTestCase):
  def test_real_far_then_first_near_only_once(self):
    p = Approach(-12, -27)
    self.assertFalse(any(p.observe(t, -9) for t in range(6)))
    self.assertFalse(any(p.observe(t, -32) for t in range(6, 11)))
    self.assertEqual([p.observe(t, -10) for t in range(11, 17)], [True, False, False, False, False, False])
    self.assertTrue(p.still_near(17))
    self.assertFalse(p.still_near(19))
    for t in range(17, 22):
      p.observe(t, -34)
    p.observe(22, None)
    self.assertEqual([p.observe(t, -10) for t in range(23, 29)], [True] + [False] * 5)
    with self.assertRaises(ValueError):
      Approach(-25, -27)

  def test_three_db_gap_keeps_two_neutral_values(self):
    p = Approach(-11, -14)
    for t in range(6):
      self.assertIsNone(p.transition(t, -14, enable_lock=True))
    for t, signal in enumerate((-13, -12), 6):
      self.assertIsNone(p.transition(t, signal, enable_lock=True))
    self.assertIs(p.transition(8, -11, enable_lock=True), DoorCommand.UNLOCK)

  def test_confirmed_departure_carries_two_misses_but_not_three_or_a_hard_link_error(self):
    for misses, return_at, expected in (
      ([(5, None)], 6, DoorCommand.UNLOCK),
      ([(5, None), (6, LINK_ERROR)], 7, DoorCommand.UNLOCK),
      ([(5, None), (6, None), (7, None)], 8, None),
      ([(5, None)], 15, None),
      ([(5, LINK_ERROR)], 6, None),
    ):
      with self.subTest(misses=misses, return_at=return_at):
        p = Approach(-8, -12)
        for t in range(5):
          self.assertIsNone(p.transition(t, -12))
        for t, reading in misses:
          soft_error = reading is LINK_ERROR and len(misses) == 2
          self.assertIsNone(p.transition(t, reading, connect_not_ready=soft_error))
        self.assertIs(p.transition(return_at, -8), expected)
        self.assertIsNone(p.transition(return_at + 1, -7))

  def test_manual_lock_discards_retained_departure_until_new_measured_departure(self):
    p = Approach(-8, -12)
    for t in range(5):
      p.transition(t, -12)
    p.transition(5, None)
    p.hold_after_local_lock(5.5)
    self.assertIsNone(p.transition(6, -7))
    self.assertIsNone(p.transition(7, None))
    self.assertIsNone(p.transition(8, -7))
    # A short RSSI dip and another strong sample are not a new departure.
    for t in range(9, 13):
      self.assertIsNone(p.transition(t, -12))
    self.assertIsNone(p.transition(13, -8))
    # Long RF loss alone also must not reopen the local lock.
    for t in (14, 20, 26, 32):
      self.assertIsNone(p.transition(t, None))
    self.assertIsNone(p.transition(34, -7))
    for t in range(35, 41):
      self.assertIsNone(p.transition(t, -12))
    self.assertIsNone(p.transition(41, None))
    self.assertIs(p.transition(42, -8), DoorCommand.UNLOCK)
    self.assertIsNone(p.transition(43, -7))

  def test_local_lock_edges_distinguish_new_external_lock_from_own_and_stale(self):
    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / "door-state.json"
      edge = LocalLockEdge(path)

      def write(locked, timestamp):
        path.write_text(json.dumps({"locked": locked, "observedAt": iso(timestamp)}))

      write(True, NOW - 40)
      self.assertFalse(edge.external_lock(NOW))
      write(False, NOW - 1)
      self.assertFalse(edge.external_lock(NOW))
      write(True, NOW)
      self.assertTrue(edge.external_lock(NOW))
      self.assertFalse(edge.external_lock(NOW + 1))
      write(False, NOW + 1.5)
      self.assertFalse(edge.external_lock(NOW + 1.5))
      edge.auto_lock_at = NOW + 2, NOW + 3
      write(True, NOW + 6)
      self.assertFalse(edge.external_lock(NOW + 6))
      write(False, NOW + 6.5)
      self.assertFalse(edge.external_lock(NOW + 6.5))
      write(True, NOW + 7)
      self.assertTrue(edge.external_lock(NOW + 7))

  def test_the_first_state_heard_after_a_restart_is_not_a_lock_by_hand(self):
    # The comma had restarted, the car merely woke, and the unlock was held as local_lock.
    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / "door-state.json"
      edge = LocalLockEdge(path)

      def write(locked, timestamp):
        path.write_text(json.dumps({"locked": locked, "observedAt": iso(timestamp) if timestamp else None}))

      write(None, None)
      self.assertFalse(edge.external_lock(NOW))
      write(True, NOW + 1)
      self.assertFalse(edge.external_lock(NOW + 1))
      write(None, None)
      self.assertFalse(edge.external_lock(NOW + 2))
      write(True, NOW + 3)
      self.assertFalse(edge.external_lock(NOW + 3))
      write(False, NOW + 60)   # read late: too old to act on, but still what the car last said
      self.assertFalse(edge.external_lock(NOW + 100))
      write(True, NOW + 101)
      self.assertTrue(edge.external_lock(NOW + 101))

  def test_unlock_timing_is_bounded_and_only_repeats_new_blocked_states(self):
    timing = UnlockTiming()
    timing.record(0, 2, "not_seen", None)
    for i in range(1000):
      at = 90 + i / 10
      timing.record(at - .05, at, "received", -12)
    self.assertEqual(len(timing.samples), UNLOCK_TRACE_MAX_SAMPLES)
    timing.record(299.8, 300, "received", -8, "return_not_armed")
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.say") as log:
      timing.blocked(300, 6, "return_not_armed")
      timing.blocked(321, 6, "return_not_armed")
      timing.blocked(322, 6, "local_lock")
    self.assertEqual(log.call_count, 2)
    trace = json.loads(log.call_args_list[0].args[1])
    self.assertEqual(trace["samples"], [[0, .2, "received", -8, "return_not_armed"]])

  async def test_vehicle_unlock_without_automatic_request_retains_detection_history(self):
    class EndOfSamples(Exception):
      pass

    clock = [0]
    readings = iter([(3, None), (3.01, CONNECT_NOT_READY), (6, -13)])
    edge = SimpleNamespace(last_observed=0, last_locked=None)

    async def sample(_address, _parked):
      item = next(readings, None)
      if item is None:
        raise EndOfSamples
      clock[0], value = item
      return value

    def observe(now):
      if now == NOW + 6:
        edge.last_observed, edge.last_locked = NOW + 5.9, False
      return False

    edge.external_lock = observe
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0], time=lambda: NOW + clock[0])), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action") as send, patch("openpilot.selfdrive.carrot.phone_doors.monitor.say") as log:
      with self.assertRaises(EndOfSamples):
        await monitor(SimpleNamespace(parked=lambda: True), "fixture", Approach(-8, -12), True, False, lock_edge=edge)
    send.assert_not_called()
    trace = json.loads(log.call_args.args[1])
    self.assertEqual(trace["outcome"], "vehicle_unlock_observed")
    self.assertEqual(trace["vehicle_observed_at"], NOW + 5.9)
    self.assertEqual([row[2] for row in trace["samples"]], ["not_seen", "enotconn", "received"])

  def test_user_thresholds_lock_on_departure_and_keep_unlock_on_return(self):
    p = Approach(-80, -93)
    self.assertEqual([p.transition(t, -80, enable_lock=True) for t in range(4)], [None] * 4)
    self.assertEqual([p.transition(t, -92, enable_lock=True) for t in range(4, 6)], [None] * 2)
    self.assertEqual([p.transition(t, -93, enable_lock=True) for t in range(6, 13)],
                     [None] * 5 + [DoorCommand.LOCK, None])
    self.assertEqual([p.transition(t, -80, enable_lock=True) for t in range(13, 17)],
                     [DoorCommand.UNLOCK] + [None] * 3)

  def test_no_departure_on_startup_disconnect_or_when_lock_disabled(self):
    p = Approach(-80, -93)
    self.assertTrue(all(p.transition(t, -94, enable_lock=True) is None for t in range(9)))
    p.reset()
    for t in range(4):
      p.transition(t, -78, enable_lock=True)
    self.assertTrue(all(p.transition(t, -96) is None for t in range(4, 10)))
    self.assertIsNone(p.transition(10, None, enable_lock=True))
    self.assertTrue(all(p.transition(t, -96, enable_lock=True) is None for t in range(11, 21)))

  def test_one_near_sample_can_unlock_but_cannot_arm_a_lock(self):
    p = Approach(-80, -93)
    self.assertTrue(all(p.transition(t, -93, enable_lock=True) is None for t in range(5)))
    self.assertIs(p.transition(5, -80, enable_lock=True), DoorCommand.UNLOCK)
    self.assertTrue(all(p.transition(t, -93, enable_lock=True) is None for t in range(6, 15)))

  def test_measured_walk_gap_locks_and_reacquired_near_unlocks_once(self):
    p = Approach(-80, -93)
    samples = [(0, -30), (1.4, -13), (2.8, -28), (4.2, -41),
               (8, None), (14, None), (20, None), (26, None), (32, None),
               (38, -30), (39.4, -31), (40.8, -29), (42.2, -28), (43.6, -30)]
    self.assertEqual([p.transition(t, v, enable_lock=True) for t, v in samples],
                     [None] * 5 + [DoorCommand.LOCK] + [None] * 3 + [DoorCommand.UNLOCK] + [None] * 4)

  def test_weakening_signal_then_two_misses_locks_at_five_seconds(self):
    p = Approach(-80, -93)
    trace = [(0, -79), (1, -79), (2, -80), (3, -80), (4, -88), (5, -90),
             (8, None), (9.9, None)]
    self.assertTrue(all(p.transition(t, value, enable_lock=True) is None for t, value in trace))
    self.assertIs(p.transition(10, None, enable_lock=True), DoorCommand.LOCK)
    self.assertIsNone(p.transition(13, None, enable_lock=True))

  def test_quick_return_after_confirmed_loss_unlocks_without_eighteen_seconds(self):
    for auto_lock in (False, True):
      with self.subTest(auto_lock=auto_lock):
        p = Approach(-80, -93)
        trace = [(0, -30), (1, -31), (2, -32), (3, -31), (4, -40), (7, None), (10, None),
                 (11, -32), (12, -30)]
        actions = [p.transition(t, value, enable_lock=auto_lock) for t, value in trace]
        self.assertEqual(actions, [None] * 6 + [DoorCommand.LOCK if auto_lock else None, DoorCommand.UNLOCK, None])

  def test_link_error_or_unobserved_gap_cancels_short_return(self):
    for extra, return_at in (((11, LINK_ERROR), 12), (None, 20)):
      with self.subTest(extra=extra):
        p = Approach(-80, -93)
        for t, value in ((0, -30), (1, -30), (2, -30), (3, -30), (7, None), (10, None)):
          p.transition(t, value)
        if extra:
          p.transition(*extra)
        self.assertIsNone(p.transition(return_at, -30))

  def test_single_miss_startup_and_link_errors_do_not_lock(self):
    cases = (
      [(8, None), (9, -80), (10, -80)],
      [(8, None), (9, LINK_ERROR), (13, None), (18, None)],
      [(8, LINK_ERROR), (13, LINK_ERROR), (18, LINK_ERROR)],
      [(14, None), (19, None)],
    )
    for trace in cases:
      with self.subTest(trace=trace):
        p = Approach(-80, -93)
        for t in range(4):
          p.transition(t, -80, enable_lock=True)
        self.assertTrue(all(p.transition(t, value, enable_lock=True) is None for t, value in trace))
    p = Approach(-80, -93)
    self.assertTrue(all(p.transition(t, None, enable_lock=True) is None for t in range(0, 30, 3)))

  def test_measured_lock_is_not_duplicated_by_later_signal_loss(self):
    p = Approach(-80, -93)
    for t in range(4):
      p.transition(t, -80, enable_lock=True)
    self.assertEqual([p.transition(t, -93, enable_lock=True) for t in range(4, 10)],
                     [None] * 5 + [DoorCommand.LOCK])
    self.assertTrue(all(p.transition(t, None, enable_lock=True) is None for t in (13, 17, 21)))

  async def test_secure_sample_distinguishes_unreachable_from_link_failure(self):
    link = MagicMock()
    link.__enter__.return_value = link
    link.getsockopt.return_value = struct.pack("BB", 4, 16)
    bluetooth = SimpleNamespace(AF_BLUETOOTH=31, SOCK_SEQPACKET=5, BTPROTO_L2CAP=0, socket=lambda *_: link)
    connect = AsyncMock()
    read = AsyncMock(return_value=-31)
    loop = SimpleNamespace(sock_connect=connect)
    for failure, expected in ((TimeoutError(), None), (OSError(errno.EHOSTDOWN, "remote"), None),
                              (OSError(errno.ENOTCONN, "retry"), CONNECT_NOT_READY),
                              (OSError(errno.EACCES, "authentication"), LINK_ERROR),
                              (OSError(errno.ENETDOWN, "adapter"), LINK_ERROR), (None, -31)):
      with self.subTest(failure=failure):
        connect.side_effect = failure
        with patch("openpilot.selfdrive.carrot.phone_doors.monitor.socket", bluetooth), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.get_running_loop", return_value=loop), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.read_link_rssi", read):
          self.assertEqual(await secure_sample("fixture", lambda: True), expected)
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.socket", bluetooth), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.get_running_loop", return_value=loop), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.read_link_rssi", read):
      link.getsockopt.return_value = struct.pack("BB", 3, 16)
      self.assertIs(await secure_sample("fixture", lambda: True), LINK_ERROR)

  def test_return_needs_continuous_misses(self):
    for samples in (
      [(0, None), (6, None), (12, None), (18, None)],
      [(0, -24), (1, -26), (2, -25), (3, -23), (8, None), (26, None)],
      [(0, -24), (1, -26), (2, -25), (3, -23), (23, None)],
    ):
      with self.subTest(samples=samples):
        p = Approach(-80, -93)
        for t, value in samples:
          self.assertIsNone(p.transition(t, value, enable_lock=True))
        self.assertTrue(all(p.transition(t, -35, enable_lock=True) is None for t in range(29, 36)))

  def test_startup_absence_unlocks_on_first_qualifying_sample_without_prior_near(self):
    p = Approach(-80, -93)
    for t in range(0, 60, 6):
      self.assertIsNone(p.transition(t, None, enable_lock=True))
    self.assertIs(p.transition(60, -25, enable_lock=True), DoorCommand.UNLOCK)
    self.assertIsNone(p.transition(61.3, -20, enable_lock=True))

  def test_startup_absence_requires_full_wait_and_is_not_reopened_by_a_short_gap(self):
    p = Approach(-80, -93)
    for t in (0, 6, 12):
      self.assertIsNone(p.transition(t, None, enable_lock=True))
    self.assertIsNone(p.transition(17.9, -81, enable_lock=True))
    for t in (20, 26, 32, 38):
      self.assertIsNone(p.transition(t, None, enable_lock=True))
    self.assertIsNone(p.transition(44, -80, enable_lock=True))

  def test_first_recovery_sample_below_near_waits_until_threshold(self):
    p = Approach(-80, -93)
    samples = [(0, -40), (1, -41), (2, -42), (3, -40), (8, None), (14, None),
               (20, None), (26, None), (28, -81), (29, -88), (30, None)]
    self.assertTrue(all(p.transition(t, v) is None for t, v in samples))
    self.assertIs(p.transition(34, -80, enable_lock=True), DoorCommand.UNLOCK)
    self.assertIsNone(p.transition(35, -85, enable_lock=True))
    self.assertIsNone(p.transition(36, -80, enable_lock=True))

  def test_return_candidate_expires_if_signal_remains_between_thresholds(self):
    p = Approach(-80, -93)
    samples = [(0, -40), (1, -41), (2, -42), (3, -40), (8, None), (14, None),
               (20, None), (26, None)] + [(t, -86) for t in range(28, 46)] + [(t, -31) for t in range(46, 51)]
    self.assertTrue(all(p.transition(t, v) is None for t, v in samples))

  def test_lock_grace_cancels_on_near_stale_or_invalid_evidence(self):
    approach = Approach(-6, -14)
    for value, at, reason in ((-6, 13.9, "returned_near"), (-6, 14, "returned_near"),
                              (LINK_ERROR, 13, "evidence_interrupted"), (None, 21.1, "evidence_interrupted"),
                              (-9, 14, "departure_not_confirmed")):
      with self.subTest(value=value, at=at):
        grace = LockGrace()
        self.assertEqual(grace.apply(10, -14, DoorCommand.LOCK, approach), (None, "pending: grace=4s"))
        self.assertEqual(grace.apply(12, None, None, approach), (None, None))
        self.assertEqual(grace.apply(at, value, None, approach), (None, "canceled: " + reason))
        self.assertEqual(grace.apply(26, -14, None, approach), (None, None))

  def test_lock_grace_uses_fresh_away_evidence_at_deadline_only_once(self):
    approach = Approach(-6, -14)
    for value in (None, -14):
      grace = LockGrace()
      grace.apply(10, value, DoorCommand.LOCK, approach)
      self.assertEqual(grace.apply(12, value, None, approach), (None, None))
      self.assertEqual(grace.apply(13.99, value, DoorCommand.LOCK, approach), (None, None))
      self.assertEqual(grace.apply(14, value, None, approach), (DoorCommand.LOCK, None))
      grace.reset()
      self.assertEqual(grace.apply(15, value, None, approach), (None, None))

  async def test_pending_lock_survives_cooldown_but_near_return_cancels_it(self):
    class EndOfSamples(Exception):
      pass

    for returned in (False, True):
      with self.subTest(returned=returned):
        clock = [-1]
        readings = iter([-6] * 4 + [-14] * 17 + ([-6] if returned else [-14]) + [-14] * 4)

        async def sample(_address, _parked):
          clock[0] += 1
          try:
            return next(readings)
          except StopIteration:
            raise EndOfSamples from None

        with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.time",
                   SimpleNamespace(monotonic=lambda: clock[0], time=lambda: NOW + clock[0])), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.intent_cooldown_left",
                   side_effect=lambda _p, when, _a: max(0, NOW + 22 - when)), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", return_value="done") as send:
          with self.assertRaises(EndOfSamples):
            await monitor(SimpleNamespace(parked=lambda: True), "fixture", Approach(-6, -14), True, True)
          expected = (DoorCommand.UNLOCK, True, 21) if returned else (DoorCommand.LOCK, True, 22)
          send.assert_called_once_with(*expected)

  async def test_persisted_race_can_wait_but_unknown_provider_result_is_not_retried(self):
    class EndOfSamples(Exception):
      pass

    clock = [-1]
    readings = iter([-6] * 4 + [-14] * 20)

    async def sample(_address, _parked):
      clock[0] += 1
      try:
        return next(readings)
      except StopIteration:
        raise EndOfSamples from None

    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0])), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", side_effect=["rate_limited", "unknown"]) as send:
      with self.assertRaises(EndOfSamples):
        await monitor(SimpleNamespace(parked=lambda: True), "fixture", Approach(-6, -14), False, True)
      self.assertEqual([call.args for call in send.call_args_list],
                       [(DoorCommand.LOCK, False, 13), (DoorCommand.LOCK, False, 14)])

  async def test_monitor_waits_four_seconds_after_measured_departure_without_status_fetch(self):
    class EndOfSamples(Exception):
      pass

    clock = [99]
    samples = iter([-80] * 4 + [-93] * 16 + [-80] * 4)

    async def sample(_address, _parked):
      clock[0] += 1
      value = next(samples, None)
      if value is None:
        raise EndOfSamples
      return value

    car = SimpleNamespace(parked=lambda: True)
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0])), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", return_value="dry_run") as send:
      with self.assertRaises(EndOfSamples):
        await monitor(car, "fixture", Approach(-80, -93), False, True)
      self.assertEqual([call.args for call in send.call_args_list],
                       [(DoorCommand.LOCK, False, 113), (DoorCommand.UNLOCK, False, 120)])

  async def test_monitor_reacquires_without_status_fetch_and_resets_when_blocked(self):
    class EndOfSamples(Exception):
      pass

    for interruption in (None, "ignition", "diagnostic"):
      with self.subTest(interruption=interruption):
        clock = [0]
        samples = iter([(0, -35), (1, -35), (2, -35), (3, -35), (8, None), (14, None),
                        (20, None), (26, None), (28, -30), (29, -30), (30, -30), (31, -30)])

        async def sample(_address, parked):
          item = next(samples, None)
          if item is None:
            raise EndOfSamples
          clock[0], value = item
          return value if parked() else None

        car = SimpleNamespace(parked=lambda: not (interruption == "ignition" and clock[0] == 20))
        with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0])), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting",
                   side_effect=lambda: interruption == "diagnostic" and clock[0] == 20), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", return_value="dry_run") as send:
          with self.assertRaises(EndOfSamples):
            await monitor(car, "fixture", Approach(-80, -93), False, False)
          if interruption is None:
            send.assert_called_once_with(DoorCommand.UNLOCK, False, 28)
          else:
            send.assert_not_called()

  async def test_idle_miss_retries_immediately_after_timeout_and_unlocks_on_first_near(self):
    class EndOfSamples(Exception):
      pass

    for elapsed, failure, expected in ((3.0, None, 103.125), (0.0, None, 100.625),
                                       (0.0, CONNECT_NOT_READY, 100.625)):
      with self.subTest(elapsed=elapsed, failure=failure):
        clock = [100.0]
        starts = []
        approach = Approach(-8, -12)
        for t in (81, 87, 93, 99):
          approach.transition(t, None, enable_lock=True)
        readings = iter(((elapsed, failure), (.125, -8), (0.0, LINK_ERROR)))

        async def sample(_address, parked):
          item = next(readings, None)
          if item is None:
            raise EndOfSamples
          self.assertTrue(parked())
          starts.append(clock[0])
          duration, value = item
          clock[0] += duration
          return value

        async def sleep(seconds):
          clock[0] += seconds

        with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", side_effect=sleep) as pauses, \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0])), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", return_value="dry_run") as send, \
             patch.object(approach, "transition", wraps=approach.transition) as transition:
          with self.assertRaises(EndOfSamples):
            await monitor(SimpleNamespace(parked=lambda: True), "fixture", approach, False, True)
        self.assertEqual(starts[1], expected - .125)
        self.assertIs(transition.call_args_list[0].args[1], LINK_ERROR if failure is CONNECT_NOT_READY else None)
        self.assertEqual([c.args[0] for c in pauses.await_args_list], [0 if elapsed else .5, 1.25, 3])
        send.assert_called_once_with(DoorCommand.UNLOCK, False, expected)

  async def test_startup_monitor_only_counts_parked_receive_attempts(self):
    class EndOfSamples(Exception):
      pass

    for pause in (None, 12):
      with self.subTest(pause=pause):
        clock = [0]
        samples = iter([(0, None), (6, None), (12, None), (18, None), (21, -80)])

        async def sample(_address, parked):
          item = next(samples, None)
          if item is None:
            raise EndOfSamples
          clock[0], value = item
          return value if parked() else None

        car = SimpleNamespace(parked=lambda: clock[0] != pause)
        with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0])), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
             patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", return_value="dry_run") as send:
          with self.assertRaises(EndOfSamples):
            await monitor(car, "fixture", Approach(-80, -93), False, True)
          if pause is None:
            send.assert_called_once_with(DoorCommand.UNLOCK, False, 21)
          else:
            send.assert_not_called()

  async def test_monitor_uses_external_lock_to_block_short_return_but_allows_a_new_departure(self):
    class EndOfSamples(Exception):
      pass

    readings = iter([(t, -12) for t in range(5)] + [(5, None), (6, CONNECT_NOT_READY), (7, -8), (8, -7)] +
                    [(t, -12) for t in range(9, 15)] + [(15, None), (16, -8), (17, -7)])
    clock = [0]

    async def sample(_address, _parked):
      item = next(readings, None)
      if item is None:
        raise EndOfSamples
      clock[0], value = item
      return value

    edge = SimpleNamespace(external_lock=lambda now: now == NOW + 7)
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0], time=lambda: NOW + clock[0])), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", return_value="dry_run") as send:
      with self.assertRaises(EndOfSamples):
        await monitor(SimpleNamespace(parked=lambda: True), "fixture", Approach(-8, -12), False, False, lock_edge=edge)
    self.assertEqual([c.args for c in send.call_args_list], [(DoorCommand.UNLOCK, False, 16)])

  async def test_monitor_dispatches_loss_lock_with_current_evidence_or_blocks_when_not_parked(self):
    class EndOfSamples(Exception):
      pass

    for blocked in (False, True):
      clock = [0]
      samples = iter([(0, -80), (1, -80), (2, -80), (3, -80), (4, -90),
                      (7.4, None), (10.9, None), (16, None), (20.9, None), (24, None)])

      async def sample(_address, parked):
        item = next(samples, None)
        if item is None:
          raise EndOfSamples
        clock[0], value = item
        return value if parked() else LINK_ERROR

      car = SimpleNamespace(parked=lambda: not (blocked and clock[0] == 16))
      with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock) as sleep, \
           patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0])), \
           patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
           patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
           patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", return_value="dry_run") as send:
        with self.assertRaises(EndOfSamples):
          await monitor(car, "fixture", Approach(-80, -93), False, True)
        sleep.assert_any_await(.5)
        if blocked:
          send.assert_not_called()
        else:
          send.assert_called_once_with(DoorCommand.LOCK, False, 16)

  async def test_monitor_publishes_exact_readings_with_active_revision_after_reload(self):
    class EndOfSamples(Exception):
      pass

    readings = iter([-25, 0, None, LINK_ERROR])

    async def sample(_address, _parked):
      try:
        return next(readings)
      except StopIteration:
        raise EndOfSamples from None

    profiles = [({"near": -80, "far": -93}, 0)] * 2 + [({"near": -25, "far": -44}, 1)] * 3
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.link_settings.profile", side_effect=profiles), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.link_settings.publish") as publish, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action") as send:
      with self.assertRaises(EndOfSamples):
        await monitor(SimpleNamespace(parked=lambda: True), "fixture", Approach(-80, -93), False, True, Path("/fixture"))
      self.assertEqual([call.args for call in publish.call_args_list],
                       [(0, -25, "received"), (0, 0, "received"), (1, None, "not_seen"), (1, None, "link_error")])
      send.assert_not_called()

  async def test_quick_reentry_cancels_pending_lock_without_blocking_unlock(self):
    class EndOfSamples(Exception):
      pass

    clock = [0]
    samples = iter([(0, -30), (1, -31), (2, -31), (3, -31), (7, None), (10, None), (11, -31),
                    (12, -31), (13, -31), (14, -31), (18, None), (21, None), (22, -31)])

    async def sample(_address, _parked):
      item = next(samples, None)
      if item is None:
        raise EndOfSamples
      clock[0], value = item
      return value

    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0])), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", return_value="dry_run") as send:
      with self.assertRaises(EndOfSamples):
        await monitor(SimpleNamespace(parked=lambda: True), "fixture", Approach(-80, -93), False, True)
      self.assertEqual([call.args for call in send.call_args_list],
                       [(DoorCommand.UNLOCK, False, 11), (DoorCommand.UNLOCK, False, 22)])

  async def test_new_departure_can_lock_again_within_old_sixty_second_window(self):
    class EndOfSamples(Exception):
      pass

    clock = [-1]
    readings = iter([-6] * 4 + [-15] * 16 + [-6] * 9 + [-15] * 16)

    async def sample(_address, _parked):
      clock[0] += 1
      try:
        return next(readings)
      except StopIteration:
        raise EndOfSamples from None

    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", new_callable=AsyncMock), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0])), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", return_value="dry_run") as send:
      with self.assertRaises(EndOfSamples):
        await monitor(SimpleNamespace(parked=lambda: True), "fixture", Approach(-6, -14), False, True)
      self.assertEqual([call.args for call in send.call_args_list],
                       [(DoorCommand.LOCK, False, 13), (DoorCommand.UNLOCK, False, 20),
                        (DoorCommand.LOCK, False, 38)])

  def test_dispatch_is_unlock_only_and_rechecks_ignition(self):
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.one_request", return_value=nullcontext()), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.link_settings.registered", return_value="AA:BB:CC:00:11:22"), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.time", return_value=NOW), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.monotonic", return_value=100), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.vehicle_check", side_effect=[None, "ignition_not_confirmed_off"]) as check, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.send_command") as send:
      self.assertEqual(finish_door_action(DoorCommand.UNLOCK, True, 100), "ignition_not_confirmed_off")
      self.assertEqual([args.args for args in check.call_args_list], [(DoorCommand.UNLOCK,)] * 2)
      send.assert_not_called()
      self.assertEqual(finish_door_action(DoorCommand.UNLOCK, True, 96), "observation_expired")

  def test_persisted_intent_prevents_duplicate_use_after_restart(self):
    with tempfile.TemporaryDirectory() as temp:
      path = Path(temp)
      self.assertTrue(record_intent(path, NOW - 5))
      self.assertFalse(record_intent(path, NOW - 5))
      self.assertFalse(record_intent(path, NOW - 6))
      self.assertFalse(record_intent(path, NOW + 2))
      self.assertTrue(record_intent(path, NOW + 3))
      self.assertTrue(record_intent(path, NOW, DoorCommand.LOCK))
      self.assertFalse(record_intent(path, NOW, DoorCommand.LOCK))
      self.assertFalse(record_intent(path, NOW + 9, DoorCommand.LOCK))
      self.assertTrue(record_intent(path, NOW + 10, DoorCommand.LOCK))
      # An attempt recorded in the future says nothing about a recent one and must not block for days.
      self.assertTrue(record_intent(path, NOW + 9_000_000))
      self.assertTrue(record_intent(path, NOW + 20))
      self.assertEqual((path / "system-unlock-last-intent").stat().st_mode & 0o777, 0o600)

  def test_unlock_rechecks_local_lock_before_sending(self):
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.one_request", return_value=nullcontext()), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.link_settings.registered", return_value="AA:BB:CC:00:11:22"), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.monotonic", return_value=100), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.vehicle_check", return_value=None), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.record_intent") as intent, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.send_command") as send:
      allowed = iter((True, True, True, False))
      self.assertEqual(finish_door_action(DoorCommand.UNLOCK, True, 100, unlock_allowed=lambda: next(allowed)),
                       "local_lock_guard")
      intent.assert_not_called()
      send.assert_not_called()

  def test_dispatch_is_once_per_action_and_dry_run_never_sends(self):
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.one_request", return_value=nullcontext()), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.link_settings.registered", return_value="AA:BB:CC:00:11:22"), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.time", return_value=NOW), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.monotonic", return_value=100), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.vehicle_check", return_value=None), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.record_intent", side_effect=[True, False]), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.send_command", return_value=SimpleNamespace(state="done")) as send:
      self.assertEqual(finish_door_action(DoorCommand.UNLOCK, False, 100), "dry_run")
      self.assertEqual(finish_door_action(DoorCommand.UNLOCK, True, 100), "done")
      self.assertEqual(finish_door_action(DoorCommand.UNLOCK, True, 100), "rate_limited")
      send.assert_called_once()
      self.assertIs(send.call_args.args[0], DoorCommand.UNLOCK)

  def test_automatic_lock_skips_only_closure_and_rechecks_ignition(self):
    with tempfile.TemporaryDirectory() as temp, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.PRIVATE_DIR", Path(temp)), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.one_request", return_value=nullcontext()), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.time", return_value=NOW), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.monotonic", return_value=100), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.vehicle_check") as check, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.link_settings.registered", return_value=None) as registered, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.send_command", return_value=SimpleNamespace(state="done")) as send:
      self.assertEqual(finish_door_action(DoorCommand.LOCK, True, 100), "observation_expired")
      check.assert_not_called()
      registered.return_value = "AA:BB:CC:00:11:22"
      check.side_effect = [None, None, "ignition_not_confirmed_off"]
      self.assertEqual(finish_door_action(DoorCommand.LOCK, True, 100), "ignition_not_confirmed_off")
      send.assert_not_called()
      check.side_effect = None
      check.return_value = None
      with patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.time", return_value=NOW + 60):
        self.assertEqual(finish_door_action(DoorCommand.LOCK, True, 100), "done")
        self.assertEqual(finish_door_action(DoorCommand.LOCK, True, 100), "rate_limited")
      self.assertTrue(all(call.args == (DoorCommand.LOCK,) for call in check.call_args_list))
      send.assert_called_once()
      self.assertIs(send.call_args.args[0], DoorCommand.LOCK)

  async def _run_timed_monitor(self, approach, reading, *, execute=False, stop=None, duration=.05,
                               enable_lock=False, unlock_result="done", car=None, motion=None, ask_s=.2, handle=None,
                               lock_edge=None, watch=None, lock_result="done"):
    """Drive monitor with a clock that only moves by sample time and requested sleeps."""
    class EndOfSamples(Exception):
      pass

    clock = [0.0]
    starts, pauses, sent, asked = [], [], [], []

    async def ask(_address):
      asked.append(clock[0])
      answer = motion(clock[0])
      clock[0] += ask_s
      return answer

    async def sample(_address, parked):
      if stop is not None and stop(clock[0], sent):
        raise EndOfSamples
      if not parked():
        clock[0] += .001
        return LINK_ERROR
      starts.append(clock[0])
      value = reading(clock[0])
      clock[0] += duration
      return value

    async def sleep(seconds):
      pauses.append(seconds)
      clock[0] += seconds

    def send(action, _execute, observed_at, **kwargs):
      allowed = kwargs.get("unlock_allowed")
      if allowed is not None and not allowed():
        return "local_lock_guard"
      sent.append((action, observed_at))
      if action is DoorCommand.UNLOCK:
        return unlock_result
      return lock_result(clock[0]) if callable(lock_result) else lock_result

    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.asyncio.sleep", side_effect=sleep), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time", SimpleNamespace(monotonic=lambda: clock[0], time=lambda: NOW + clock[0])), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.secure_sample", side_effect=sample), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.finish_door_action", side_effect=send), \
         patch.object(approach, "transition", wraps=approach.transition) as transition, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.say") as log:
      with self.assertRaises(EndOfSamples):
        await monitor(car(clock) if car else SimpleNamespace(parked=lambda: True), "fixture", approach, execute,
                      enable_lock, lock_edge=lock_edge, ask_motion=ask if motion else None,
                      handle=handle(clock) if handle else None, watch=watch(clock) if watch else None)
    return SimpleNamespace(starts=starts, pauses=pauses, sent=sent, log=log, asked=asked,
                           said=[" ".join(map(str, c.args)) for c in log.call_args_list],
                           transitions=[(c.args[0], c.args[1]) for c in transition.call_args_list])

  def test_only_a_phone_that_was_walked_here_unlocks(self):
    def arrive(motion, value):
      p = Approach(-15, -20)
      for t in range(5):
        p.transition(t, -26, motion=motion)
      p.transition(5, -21, motion=motion)
      return p, p.transition(6, value, motion=motion)

    for motion, value, expected in ((STILL, -15, None), (STILL, -5, None), (STILL, -18, None),
                                    (WALKED, -15, DoorCommand.UNLOCK), (WALKED, -18, DoorCommand.UNLOCK),
                                    (WALKED, -19, None), (MOVED, -15, None), (MOVED, -5, None),
                                    (STEPPED, -10, DoorCommand.UNLOCK), (STEPPED, -11, None), (STEPPED, -18, None),
                                    (UNSURE, -15, None),
                                    # Without an answer from the phone the rule is the one from before.
                                    (None, -15, DoorCommand.UNLOCK), (None, -18, DoorCommand.UNLOCK), (None, -19, None)):
      with self.subTest(motion=motion, value=value):
        self.assertIs(arrive(motion, value)[1], expected)
    p, _ = arrive(STILL, -15)
    self.assertIs(p.transition(8, -15, motion=WALKED), DoorCommand.UNLOCK)   # held, not used up
    p, _ = arrive(STEPPED, -15)
    self.assertIs(p.transition(8, -9, motion=STEPPED), DoorCommand.UNLOCK)   # and so up to the door itself

  async def test_monitor_asks_the_phone_only_when_a_reading_could_unlock(self):
    def reading(t):
      return -26 if t < 10 else -14

    approach = Approach(-15, -20)
    run = await self._run_timed_monitor(approach, reading, execute=True, motion=lambda _t: WALK,
                                        stop=lambda t, _sent: t > 40)
    self.assertEqual([action for action, _at in run.sent], [DoorCommand.UNLOCK])
    self.assertEqual(len(run.asked), 1)            # not while far, and not again at the car
    self.assertTrue(10 <= run.sent[0][1] < 11.6, run.sent)
    self.assertTrue(any(line.startswith("motion: walked rssi=-14") for line in run.said))

  async def test_a_phone_lying_at_home_is_asked_once_a_second_at_most_and_opens_nothing(self):
    def reading(t):
      return -26 if t < 10 else -14

    run = await self._run_timed_monitor(Approach(-15, -20), reading, execute=True, motion=lambda _t: REST,
                                        stop=lambda t, _sent: t > 80)
    self.assertEqual(run.sent, [])
    self.assertTrue(run.asked and all(b - a >= 1 for a, b in zip(run.asked, run.asked[1:])))
    self.assertLess(run.asked[-1], 57)             # the departure evidence runs out after 45 s
    run = await self._run_timed_monitor(Approach(-15, -20), reading, execute=True,
                                        motion=lambda t: WALK if t > 20 else REST, stop=lambda t, _sent: t > 80)
    self.assertEqual(len(run.sent), 1)
    self.assertTrue(20 < run.sent[0][1] < 23, run.sent)

  async def test_a_phone_picked_up_at_home_or_not_answering_opens_nothing(self):
    for name, answer in (("picked up", PICKED_UP), ("no answer", [])):
      with self.subTest(name):
        run = await self._run_timed_monitor(Approach(-15, -20), lambda t: -26 if t < 10 else -14, execute=True,
                                            motion=lambda _t, a=answer: a, stop=lambda t, _sent: t > 80)
        self.assertTrue(run.asked)
        self.assertEqual(run.sent, [])
    # An answer that comes a second later still opens for its walking holder.
    run = await self._run_timed_monitor(Approach(-15, -20), lambda t: -26 if t < 10 else -14, execute=True,
                                        motion=lambda t: WALK if t > 11.6 else [], stop=lambda t, _sent: t > 40)
    self.assertEqual(len(run.sent), 1)
    self.assertLess(run.sent[0][1], 14)

  async def test_a_phone_carried_about_at_home_opens_nothing_on_a_sudden_rise(self):
    # Far for twenty seconds, then -19 and -18, and never the near threshold.
    def reading(t):
      return -33 if t < 20 else -19 if t < 21.5 else -18

    for name, answer, expected in (("carried about", CARRIED, 0), ("walked to the car", WALK, 1)):
      with self.subTest(name):
        run = await self._run_timed_monitor(Approach(-15, -20), reading, execute=True, motion=lambda _t, a=answer: a,
                                            stop=lambda t, _sent: t > 60)
        self.assertTrue(run.asked)
        self.assertEqual(len(run.sent), expected)

  async def test_leaving_a_car_that_is_locked_already_sends_nothing(self):
    # A phone at home came near for a while without a walk and went away again.
    def reading(t):
      return -26 if t < 10 else -14 if t < 20 else -30

    class Edge:
      auto_lock_at = None

      def __init__(self, locked, observed=NOW - 400):
        self.last_locked, self.last_observed = locked, observed

      def external_lock(self, _now):
        return False

    with tempfile.TemporaryDirectory() as directory:
      board = Path(directory) / "car.json"
      for name, seen, heard, answer, expected in (
        ("both say locked", True, True, REST, []),
        ("open", False, False, REST, [DoorCommand.LOCK]),
        ("only one bus says locked", True, False, REST, [DoorCommand.LOCK]),
        ("only the board says locked", False, True, REST, [DoorCommand.LOCK]),
        ("the board has not said", True, None, REST, [DoorCommand.LOCK]),
        # Opened by the walk just now; the car has not said so yet, so both still tell the old state.
        ("opened by us", True, True, WALK, [DoorCommand.UNLOCK, DoorCommand.LOCK])):
        with self.subTest(name):
          board.write_text(json.dumps({"known": {} if heard is None else {"lock": heard}}))
          with patch("openpilot.selfdrive.carrot.phone_doors.monitor.CAR_STATE", board):
            run = await self._run_timed_monitor(Approach(-15, -20), reading, execute=True, enable_lock=True,
                                                motion=lambda _t, a=answer: a, stop=lambda t, _sent: t > 60,
                                                lock_edge=Edge(seen))
          self.assertEqual([action for action, _at in run.sent], expected)
          self.assertEqual(sum("already_locked" in line for line in run.said), 0 if expected else 1)

  def test_what_the_board_heard_is_locked_only_when_it_says_so(self):
    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / "car.json"
      self.assertFalse(car_heard_locked(path))
      for text, expected in (('{"known": {"lock": true}}', True), ('{"known": {"lock": false}}', False), ('{"known": {"lock": 1}}', False),
                             ("{}", False), ("[]", False), ("{", False)):
        path.write_text(text)
        self.assertIs(car_heard_locked(path), expected)

  async def test_without_the_phone_app_the_old_rule_still_opens(self):
    run = await self._run_timed_monitor(Approach(-15, -20), lambda t: -26 if t < 10 else -14, execute=True,
                                        motion=lambda _t: None, stop=lambda t, _sent: t > 40)
    self.assertEqual([action for action, _at in run.sent], [DoorCommand.UNLOCK])

  def _button(self, at, opened=lambda _t: False):
    def build(clock):
      class Button(Handle):
        def __init__(self):
          self.used = float("-inf")

        def pressed(self, now):
          return at if 0 <= now - at <= 3 and at > self.used and not opened(now) else None

        def opened(self, press):
          return opened(clock[0])
      return Button()
    return build

  async def test_the_door_handle_opens_only_for_a_near_phone_that_was_walked_here(self):
    # Around the car all along (never far, so nothing is armed), pressing at 20 s.
    for name, value, answer, opened, expected in (
      ("walked", -17, WALK, False, 1), ("stopped a moment ago", -17, [0] * 5 + [40] * 11, False, 1),
      ("phone lies still", -17, REST, False, 0), ("no app", -17, None, False, 0),
      ("no answer", -17, [], False, 0), ("taken out at the door", -17, PICKED_UP, False, 1),
      ("too far", -20, WALK, False, 0), ("the key opened it", -17, WALK, True, 0)):
      with self.subTest(name):
        run = await self._run_timed_monitor(Approach(-15, -20), lambda _t, v=value: v, execute=True,
                                            motion=lambda _t, a=answer: a, stop=lambda t, _sent: t > 40,
                                            handle=self._button(20, lambda t, o=opened: o and t >= 20.05))
        self.assertEqual(len(run.sent), expected)
        if expected:
          self.assertIs(run.sent[0][0], DoorCommand.UNLOCK)
          self.assertLess(run.sent[0][1], 20.6)    # the wait between readings ends at the press
          self.assertTrue(any("trigger=handle" in line for line in run.said))
          self.assertTrue(any("lock armed" in line for line in run.said))

  async def test_the_door_handle_opens_a_car_locked_by_hand(self):
    class Edge:
      last_observed, last_locked, auto_lock_at = 0, True, None

      def external_lock(self, now, told=[]):
        if now - NOW > 5 and not told:
          told.append(True)
          return True
        return False

    run = await self._run_timed_monitor(Approach(-15, -20), lambda _t: -12, execute=True, motion=lambda _t: WALK,
                                        stop=lambda t, _sent: t > 40, handle=self._button(20), lock_edge=Edge())
    self.assertEqual([action for action, _at in run.sent], [DoorCommand.UNLOCK])
    self.assertTrue(20 <= run.sent[0][1] < 20.6)

  def test_a_handle_press_counts_once_and_only_while_fresh(self):
    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / "b1-handle.json"
      handle = Handle(path)
      self.assertIsNone(handle.pressed(100))
      path.write_text(json.dumps({"mono": 100.0, "opened": False}))
      self.assertEqual(handle.pressed(100.1), 100.0)
      self.assertIsNone(handle.pressed(99))
      self.assertIsNone(handle.pressed(103.1))
      self.assertFalse(handle.opened(100.0))
      handle.used = 100.0
      self.assertIsNone(handle.pressed(100.2))
      path.write_text(json.dumps({"mono": 101.0, "opened": True}))
      self.assertIsNone(handle.pressed(101.1))
      self.assertTrue(handle.opened(101.0))
      for bad in ("", "[]", '{"mono": "x"}', '{"mono": 102.0}', '{"mono": true, "opened": false}'):
        path.write_text(bad)
        self.assertIsNone(handle.pressed(102.1))
        self.assertFalse(handle.opened(102.0))

  async def test_fast_near_readings_unlock_between_regular_samples(self):
    def reading(t):
      return -25 if t < 10 else -15 if t < 13.3 else -3

    run = await self._run_timed_monitor(Approach(-8, -12), reading, execute=True,
                                        stop=lambda _t, sent: bool(sent))
    self.assertEqual(len(run.sent), 1)
    action, observed_at = run.sent[0]
    self.assertIs(action, DoorCommand.UNLOCK)
    # Regular 1.3 s sampling would only see -3 at ~14.35 s; the fast reads catch it within one fast period.
    self.assertTrue(13.3 <= observed_at < 13.3 + FAST_PERIOD_S + .06, observed_at)
    far_gaps = [b - a for a, b in zip(run.starts, run.starts[1:]) if b < 10]
    self.assertGreaterEqual(min(far_gaps), RECEIVED_PERIOD_S)
    self.assertGreaterEqual(sum(10 <= t < 13.3 for t in run.starts), 12)
    # Fast readings below the unlock threshold never reach the band/departure state machine.
    self.assertLessEqual(sum(value == -15 for _now, value in run.transitions), 4)
    self.assertEqual(run.pauses[-1], RECEIVED_PERIOD_S)
    traces = [json.loads(c.args[1]) for c in run.log.call_args_list if c.args[:1] == ("unlock timing:",)]
    decisions = [row[4] for row in traces[-1]["samples"]]
    self.assertIn("fast", decisions)
    self.assertEqual(decisions[-1], "candidate")

  async def test_fast_reads_only_while_a_near_reading_could_unlock(self):
    # In the car (near from startup, never armed) the regular cadence is kept and nothing is sent.
    run = await self._run_timed_monitor(Approach(-8, -12), lambda _t: -3, stop=lambda t, _sent: t > 12)
    self.assertEqual(run.sent, [])
    self.assertTrue(all(pause == RECEIVED_PERIOD_S for pause in run.pauses))
    # Armed at the desk but below the fast zone (near - 10): regular cadence as well.
    run = await self._run_timed_monitor(Approach(-8, -12), lambda _t: -19, stop=lambda t, _sent: t > 12)
    self.assertEqual(run.sent, [])
    self.assertTrue(all(pause == RECEIVED_PERIOD_S for pause in run.pauses))

  async def test_miss_during_fast_reads_is_handled_as_a_regular_sample(self):
    def reading(t):
      return -25 if t < 10 else -15 if t < 10.9 else None if t < 11.2 else -15

    run = await self._run_timed_monitor(Approach(-8, -12), reading, stop=lambda t, _sent: t > 13)
    miss_at = [now for now, value in run.transitions if value is None]
    self.assertEqual(len(miss_at), 1)
    index = run.starts.index(next(t for t in run.starts if reading(t) is None))
    self.assertAlmostEqual(run.pauses[index], .45)
    self.assertEqual(run.sent, [])

  def test_unlock_ready_mirrors_the_near_unlock_conditions(self):
    p = Approach(-8, -12)
    for t in range(5):
      p.transition(t, -20)
    self.assertTrue(p.unlock_ready(4.5))
    self.assertFalse(p.unlock_ready(4 + 6.5))  # regular evidence gap too old
    p.far_at = 4 - 46
    self.assertFalse(p.unlock_ready(4.5))  # departure too old
    p.far_at = 4
    p.hold_after_local_lock(4.2)
    self.assertFalse(p.unlock_ready(4.5))
    q = Approach(-8, -12)
    for t in (0, 6, 12, 18):
      q.transition(t, None)
    self.assertIsNone(q.transition(19, -15))
    self.assertTrue(q.unlock_ready(25))
    self.assertFalse(q.unlock_ready(19 + 15.5))

  def _arrive_with_one_near_sample(self, p):
    """Measured far approach, then a single near reading unlocks (no 3 s near run)."""
    for t in range(5):
      p.transition(t, -20, enable_lock=True)
    self.assertIs(p.transition(5, -10, enable_lock=True), DoorCommand.UNLOCK)

  def test_auto_unlock_arms_walk_away_lock_without_near_run(self):
    for presence in (False, True):
      with self.subTest(presence=presence):
        p = Approach(-12, -15)
        self._arrive_with_one_near_sample(p)
        if presence:
          p.note_unlock(5)
        # Lingering beside the car between thresholds for a minute keeps the arrival evidence fresh.
        self.assertEqual([p.transition(t, -13, enable_lock=True) for t in range(6, 66)], [None] * 60)
        actions = [p.transition(t, -20, enable_lock=True) for t in range(66, 75)]
        self.assertEqual(actions.count(DoorCommand.LOCK), 1 if presence else 0)
        if presence:
          self.assertEqual(actions.index(DoorCommand.LOCK), 5)  # 3 far readings over 3 s, then 5 s away
          self.assertIsNone(p.presence_at)

  def test_auto_unlock_then_signal_loss_locks(self):
    for presence in (False, True):
      with self.subTest(presence=presence):
        p = Approach(-12, -15)
        self._arrive_with_one_near_sample(p)
        if presence:
          p.note_unlock(5)
        self.assertIsNone(p.transition(6, -13, enable_lock=True))
        actions = [p.transition(t, None, enable_lock=True) for t in (9.5, 13, 16.5)]
        self.assertEqual(actions, [None, DoorCommand.LOCK, None] if presence else [None] * 3)

  def test_arrival_evidence_is_dropped_by_external_lock_or_reset(self):
    p = Approach(-12, -15)
    self._arrive_with_one_near_sample(p)
    p.note_unlock(5)
    p.hold_after_local_lock(6)
    self.assertNotIn(DoorCommand.LOCK, [p.transition(t, -20, enable_lock=True) for t in range(7, 20)])
    p = Approach(-12, -15)
    self._arrive_with_one_near_sample(p)
    p.note_unlock(5)
    p.reset()
    self.assertNotIn(DoorCommand.LOCK, [p.transition(t, -20, enable_lock=True) for t in range(6, 20)])
    # The hold after an external lock also keeps a later unlock from re-arming presence.
    p = Approach(-12, -15)
    p.hold_after_local_lock(0)
    p.note_unlock(1)
    self.assertIsNone(p.presence_at)

  async def test_monitor_locks_after_walking_away_from_an_automatic_unlock(self):
    def reading(t):
      return -20 if t < 6 else -10 if t < 7 else -13 if t < 40 else -22

    for result, locks in (("done", 1), ("unknown", 1), ("not_sent", 0)):
      with self.subTest(result=result):
        run = await self._run_timed_monitor(Approach(-12, -15), reading, enable_lock=True, unlock_result=result,
                                            stop=lambda t, _sent: t > 65)
        actions = [action for action, _at in run.sent]
        self.assertEqual(actions.count(DoorCommand.UNLOCK), 1)
        self.assertEqual(actions.count(DoorCommand.LOCK), locks)
        if locks:
          lock_at = run.sent[actions.index(DoorCommand.LOCK)][1]
          # 5 s of measured departure plus the 4 s grace after leaving at 40 s.
          self.assertTrue(40 + 5 + 4 <= lock_at < 40 + 5 + 4 + 2.6, lock_at)

  async def _leave(self, *, motion=lambda _t: WALK, away=lambda _t: -26, until=70, **more):
    """Arrive, open, stand at the car until 40 s, then go. Returns the run and when the locks were decided."""
    def reading(t):
      return -26 if t < 6 else -10 if t < 7 else -13 if t < 40 else away(t)

    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.intent_cooldown_left", return_value=0):
      run = await self._run_timed_monitor(Approach(-15, -20), reading, execute=True, enable_lock=True, motion=motion,
                                          stop=lambda t, _sent: t > until, **more)
    return run, [round(at - 40, 2) for action, at in run.sent if action is DoorCommand.LOCK]

  async def test_walking_away_locks_within_five_seconds(self):
    run, locks = await self._leave()
    self.assertEqual(len(locks), 1)
    self.assertTrue(2.6 <= locks[0] <= 4.8, locks)
    self.assertTrue(any("dispatch: trigger=walked_away" in line for line in run.said))
    self.assertEqual([action for action, _at in run.sent], [DoorCommand.UNLOCK, DoorCommand.LOCK])

  async def test_without_a_walk_or_an_answer_the_measured_departure_still_locks(self):
    arrived = lambda answer: lambda t: WALK if t < 40 else answer
    for name, answer in (("still", REST), ("picked up", PICKED_UP), ("carried", CARRIED), ("silent", []), ("no app", None)):
      with self.subTest(name):
        run, locks = await self._leave(motion=arrived(answer))
        self.assertEqual(len(locks), 1)
        self.assertTrue(5 + 4 <= locks[0] <= 12.5, locks)
        self.assertTrue(any("trigger=measured_departure" in line for line in run.said))
        if not answer:   # a phone that keeps silent is not asked over and over
          self.assertLessEqual(sum(at > 40 for at in run.asked), 3)

  async def test_a_walk_that_begins_during_the_grace_ends_the_wait(self):
    run, locks = await self._leave(motion=lambda t: WALK if t < 40 or t > 47 else REST)
    self.assertEqual(len(locks), 1)
    self.assertTrue(7 <= locks[0] <= 8.6, locks)
    self.assertTrue(any("lock pending" in line for line in run.said))
    self.assertTrue(any("confirmed: walking_away" in line for line in run.said))

  async def test_a_weak_signal_beside_the_car_does_not_lock_early(self):
    for name, away in (("just below the threshold", lambda t: -21 if t < 44 else -13),
                       ("a short dip", lambda t: -28 if t < 42.3 else -13),
                       ("strong again and again", lambda t: -14 if int(t * 5) % 10 == 0 else -26 if t < 60 else -13)):
      with self.subTest(name):
        run, locks = await self._leave(away=away, until=62)
        self.assertEqual(locks, [])

  async def _engine_on(self, reading, *, on=0, off=math.inf, stands=lambda t: t >= 20, silent=lambda _t: False,
                       door=lambda t: 50 <= t < 52, until=100, motion=lambda _t: WALK, approach=None, **more):
    """The real Car with the ignition on from `on` to `off`, in P at a standstill while `stands`; `silent` while the
    manager writes nothing. Returns the run and what was sent."""
    from openpilot.selfdrive.carrot.phone_doors import monitor as code
    self.addCleanup(code.STANDING_STATE.unlink, missing_ok=True)
    self.addCleanup(code.DOOR_SWITCH.unlink, missing_ok=True)

    class World:
      reason = "waiting"

      def __init__(self, clock):
        self.clock, self.was = clock, None

      def __call__(self):
        t = self.clock[0]
        running = on <= t < off
        self.reason = "not_offroad" if running else "off"
        if not silent(t):
          code.STANDING_STATE.write_text(json.dumps({"t": t - .3, "ignition": running, "parked": bool(running and stands(t))}))
        if door(t) != self.was:
          self.was = door(t)
          code.DOOR_SWITCH.write_text("1" if self.was else "0")
        return not running

    def car(clock):
      made = Car(MagicMock())
      made.ignition = World(clock)
      return made

    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.intent_cooldown_left", return_value=0):
      run = await self._run_timed_monitor(approach or Approach(-15, -20), reading, execute=True, enable_lock=True,
                                          motion=motion, stop=lambda t, _sent: t > until, car=car, **more)
    return run, [(action.name, round(at, 1)) for action, at in run.sent]

  async def test_getting_out_with_the_engine_on_locks_and_coming_back_opens(self):
    # Out at 50 s, away from 54 s, back at 120 s.
    def reading(t):
      return -6 if t < 52 else -11 if t < 54 else -28 if t < 120 else -21 if t < 121 else -13

    run, sent = await self._engine_on(reading, until=150)
    self.assertEqual([name for name, _at in sent], ["LOCK", "UNLOCK"], sent)
    self.assertTrue(56 <= sent[0][1] <= 60, sent)
    self.assertTrue(120 <= sent[1][1] <= 124, sent)
    self.assertGreaterEqual(run.starts[0], 50)             # the phone is left alone until a door opens
    self.assertLess(run.starts[0], 51.1)
    self.assertTrue(any("lock armed: got_out rssi=-6" in line for line in run.said))
    # Without a walk or an answer the slower rule locks as well.
    _run, sent = await self._engine_on(reading, until=100, motion=lambda _t: [])
    self.assertEqual([name for name, _at in sent], ["LOCK"], sent)
    self.assertTrue(54 + 9 <= sent[0][1] <= 54 + 13, sent)

  async def test_with_the_engine_on_nothing_happens_while_nobody_gets_out(self):
    for name, more in (("sitting in P", {"door": lambda _t: False}),
                       ("no word from the doors", {"door": lambda _t: None}),
                       ("a door opened at a red light", {"stands": lambda _t: False}),
                       ("a door opened long before the stop", {"stands": lambda t: t >= 80}),
                       ("no word from the manager", {"silent": lambda _t: True})):
      with self.subTest(name):
        run, sent = await self._engine_on(lambda t: -6 if t < 60 else -28 if t < 80 else -13, until=130, **more)
        self.assertEqual((run.starts, sent), ([], []))

  async def test_a_door_opened_by_somebody_else_does_not_lock_the_car(self):
    for name, reading in (("the holder stays inside", lambda _t: -6), ("the phone is far away", lambda _t: -30),
                          ("the phone is in the house", lambda t: -17 if t < 60 else -28)):
      with self.subTest(name):
        run, sent = await self._engine_on(reading, until=140)
        self.assertTrue(run.starts)
        self.assertEqual(sent, [])

  async def test_driving_off_ends_it_and_the_next_stop_starts_over(self):
    run, sent = await self._engine_on(lambda _t: -6, stands=lambda t: 20 <= t < 70 or t >= 200, until=260)
    self.assertEqual(sent, [])
    self.assertTrue(all(50 <= at < 70 for at in run.starts), run.starts[-1])

  async def test_a_pause_of_the_manager_while_the_holder_is_away_is_no_new_stop(self):
    # Two seconds without a word and then its five seconds of holding again.
    def reading(t):
      return -6 if t < 54 else -28 if t < 120 else -21 if t < 121 else -13

    for name, more in (("held again", {"stands": lambda t: t >= 20 and not 80 <= t < 88}),
                       ("silent", {"silent": lambda t: 80 <= t < 88})):
      with self.subTest(name):
        run, sent = await self._engine_on(reading, until=150, **more)
        self.assertEqual([name for name, _at in sent], ["LOCK", "UNLOCK"], sent)
        self.assertFalse(any(83 <= at < 88 for at in run.starts))

  async def test_starting_and_stopping_the_engine_keeps_the_rule_for_a_parked_car(self):
    # Started at 30 s with the holder inside, stopped at 60 s, out at 70 s, gone from 75 s.
    run, sent = await self._engine_on(lambda t: -6 if t < 75 else -28, on=30, off=60, stands=lambda t: t >= 35,
                                      door=lambda t: 5 <= t < 8 or 70 <= t < 72, until=110)
    self.assertFalse(any(30 <= at < 60 for at in run.starts))
    self.assertEqual([name for name, _at in sent], ["LOCK"], sent)
    self.assertTrue(77 <= sent[0][1] <= 81, sent)

  # What the phone read after the drive of 2026-12-24 19:59, seconds after the ignition went off. The door closed at 14 s.
  OUT_OF_THE_CAR = ((0, -12), (1.5, -11), (3.1, -18), (4.6, -32), (6, -24), (7.4, -15), (8.8, -11), (10.1, -11), (11.4, -17),
                    (12.6, -13), (13.9, -17), (15.2, -15), (16.5, -27), (17.8, -28), (19.1, -23), (20.4, -19), (21.6, -14))

  @classmethod
  def _out_of_the_car(cls, off, then):
    def reading(t):
      if t > off + 23:
        return then(t - off)
      return [value for at, value in cls.OUT_OF_THE_CAR if at <= max(0, t - off)][-1]
    return reading

  async def test_switching_the_engine_off_and_walking_away_locks(self):
    for name, then in (("walks out of range", lambda _t: -28), ("the signal just ends", lambda t: -18 if t < 26 else None)):
      for motion in (lambda _t: WALK, lambda _t: []):
        with self.subTest(name, answers=bool(motion(0))):
          run, sent = await self._engine_on(self._out_of_the_car(300, then), off=300, stands=lambda t: t >= 295,
                                            door=lambda t: 307 <= t < 314, motion=motion, until=360)
          self.assertEqual({name for name, _at in sent} , {"LOCK"}, sent)
          self.assertTrue(308 <= sent[-1][1] <= 342, sent)
          self.assertTrue(any("lock armed: got_out" in line for line in run.said))

  async def test_the_door_may_open_before_the_engine_stops(self):
    # Opened at 297 s, before the manager calls the car parked, engine off at 300 s, door closed at 304 s, gone at 305 s.
    reading = lambda t: -11 if t < 305 else -28
    for door in (lambda t: 297 <= t < 304, lambda t: t >= 297):
      _run, sent = await self._engine_on(reading, off=300, stands=lambda _t: False, door=door, until=340)
      self.assertEqual([name for name, _at in sent], ["LOCK"], sent)
      self.assertTrue(308 <= sent[0][1] <= 320, sent)

  async def test_without_a_door_switch_the_stop_itself_has_to_do(self):
    from openpilot.selfdrive.carrot.phone_doors import monitor as code
    with patch.object(code, "door_switch", return_value=(False, None)):
      _run, sent = await self._engine_on(self._out_of_the_car(300, lambda _t: -28), off=300, until=360)
    self.assertEqual({name for name, _at in sent}, {"LOCK"}, sent)

  async def test_after_a_drive_nothing_locks_without_a_holder_who_got_out(self):
    shaded = lambda t: -12 if t < 302 else -26   # a phone in a pocket reads as low as one far away
    for name, reading, more in (
        ("still sitting inside", shaded, {"door": lambda _t: False}),
        ("a passenger gets out", lambda _t: -9, {"door": lambda t: 305 <= t < 308}),
        ("somebody else drove", lambda _t: -30, {"door": lambda t: 305 <= t < 308}),
        ("only woke for a moment", lambda t: -19 if t < 303 else -12 if t < 305 else -26,
         {"on": 285, "door": lambda t: 303 <= t < 306}),
        ("doors long after the drive", lambda t: -19 if t < 700 else -12 if t < 702 else -26,
         {"door": lambda t: 700 <= t < 703, "until": 740})):
      with self.subTest(name):
        _run, sent = await self._engine_on(reading, off=300, **{"until": 360, **more})
        self.assertEqual(sent, [])

  async def test_a_lock_by_hand_before_the_drive_no_longer_counts_after_it(self):
    approach = Approach(-15, -20)
    approach.hold_after_local_lock(0.0)
    _run, sent = await self._engine_on(self._out_of_the_car(300, lambda _t: None), off=300, door=lambda t: 307 <= t < 314,
                                       until=360, approach=approach)
    self.assertEqual([name for name, _at in sent], ["LOCK"], sent)

  async def test_with_the_engine_on_an_open_door_waits_and_an_old_locked_state_is_not_believed(self):
    from openpilot.selfdrive.carrot.phone_doors import monitor as code
    reading = lambda t: -6 if t < 52 else -11 if t < 54 else -28
    _run, sent = await self._engine_on(reading, door=lambda t: t >= 50)   # stands open: the slower rule
    self.assertEqual([name for name, _at in sent], ["LOCK"], sent)
    self.assertGreaterEqual(sent[0][1], 54 + 9)
    self.addCleanup(code.CAR_STATE.unlink, missing_ok=True)
    code.CAR_STATE.write_text(json.dumps({"known": {"lock": True}}))
    edge = SimpleNamespace(last_locked=True, last_observed=NOW + 5, auto_lock_at=None, external_lock=lambda _now: False)
    _run, sent = await self._engine_on(reading, lock_edge=edge)
    self.assertEqual([name for name, _at in sent], ["LOCK"], sent)

  def test_standing_needs_a_fresh_word_from_the_manager(self):
    from openpilot.selfdrive.carrot.phone_doors import monitor as code
    self.addCleanup(code.STANDING_STATE.unlink, missing_ok=True)
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.monotonic", return_value=100):
      self.assertFalse(standing())
      for text, expected in (('{"t": 99.8, "parked": true}', True), ('{"t": 98.4, "parked": true}', False),
                             ('{"t": 100.5, "parked": true}', False), ('{"t": 99.8, "parked": false}', False),
                             ('{"t": 99.8, "parked": 1}', False), ('{"t": true, "parked": true}', False),
                             ('{"parked": true}', False), ("[]", False), ("{", False)):
        code.STANDING_STATE.write_text(text)
        self.assertIs(standing(), expected, text)

  def test_the_last_check_before_sending_takes_a_standing_car_but_not_one_that_left(self):
    with tempfile.TemporaryDirectory() as temp, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.PRIVATE_DIR", Path(temp)), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.one_request", return_value=nullcontext()), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.diagnostic_waiting", return_value=False), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.time.monotonic", return_value=100), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.record_intent", return_value=True), \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.vehicle_check") as check, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.link_settings.registered", return_value=None) as registered, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.standing") as stands, \
         patch("openpilot.selfdrive.carrot.phone_doors.monitor.send_command", return_value=SimpleNamespace(state="done")) as send:
      registered.return_value = "AA:BB:CC:00:11:22"
      for command in DoorCommand:
        check.return_value, stands.return_value, stands.side_effect = "ignition_not_confirmed_off", True, None
        self.assertEqual(finish_door_action(command, True, 100), "done")
        stands.side_effect = [True, True, False]
        self.assertEqual(finish_door_action(command, True, 100), "ignition_not_confirmed_off")
        stands.side_effect = None
        check.return_value = "vehicle_not_confirmed"
        self.assertEqual(finish_door_action(command, True, 100), "vehicle_not_confirmed")
      self.assertEqual([call.args[0] for call in send.call_args_list], list(DoorCommand))

  async def test_an_open_door_or_trunk_keeps_the_slower_lock(self):
    from openpilot.selfdrive.carrot.phone_doors import monitor as code
    for path, state in ((code.LOCAL_LOCK_STATE, {"locked": False, "observedAt": None, "doorOpen": True}),
                        (code.CAR_STATE, {"known": {"trunk": True}})):
      with self.subTest(path.name):
        path.write_text(json.dumps(state))
        self.addCleanup(path.unlink, missing_ok=True)
        _run, locks = await self._leave()
        path.unlink()
        self.assertEqual(len(locks), 1)
        self.assertTrue(5 + 4 <= locks[0] <= 12.5, locks)

  async def test_the_early_lock_waits_for_the_cooldown_and_is_sent_once(self):
    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.intent_cooldown_left", side_effect=lambda _p, when, _a: max(0, NOW + 50 - when)):
      def reading(t):
        return -26 if t < 6 else -10 if t < 7 else -13 if t < 40 else -26
      run = await self._run_timed_monitor(Approach(-15, -20), reading, execute=True, enable_lock=True,
                                          motion=lambda _t: WALK, stop=lambda t, _sent: t > 75)
    locks = [at for action, at in run.sent if action is DoorCommand.LOCK]
    self.assertEqual(len(locks), 1)
    self.assertTrue(50 <= locks[0] <= 51.5, locks)
    self.assertEqual(sum("confirmed: walking_away" in line for line in run.said), 1)

  async def test_a_lock_by_hand_or_no_visit_asks_nothing(self):
    for prepare in (lambda p: p.hold_after_local_lock(0), lambda p: None):
      p = Approach(-15, -20)
      prepare(p)
      run = await self._run_timed_monitor(p, lambda _t: -26, enable_lock=True, motion=lambda _t: WALK,
                                          stop=lambda t, _sent: t > 30)
      self.assertEqual((run.sent, run.asked), ([], []))

  def test_guard_reset_keeps_only_a_recent_arrival_when_asked(self):
    p = Approach(-12, -15)
    p.note_unlock(5)
    p.guard_reset(keep_presence=True)
    self.assertEqual((p.presence_at, p.loss_near_at, p.seen_near), (5, 5, True))
    self.assertIsNone(p.last)
    p.guard_reset(keep_presence=False)
    self.assertEqual((p.presence_at, p.loss_near_at, p.seen_near), (None, None, False))

  async def test_short_park_guard_blip_after_unlock_keeps_walk_away_lock(self):
    def reading(t):
      return -20 if t < 6 else -10 if t < 7 else -13 if t < 40 else -22

    for blocked_until, locks in ((10, 1), (30, 0)):
      with self.subTest(blocked_until=blocked_until):
        def car(clock):
          return SimpleNamespace(parked=lambda: not 7 <= clock[0] < blocked_until,
                                 ignition=SimpleNamespace(reason="stale_or_invalid_panda"))
        run = await self._run_timed_monitor(Approach(-12, -15), reading, enable_lock=True, car=car,
                                            stop=lambda t, _sent: t > 65)
        actions = [action for action, _at in run.sent]
        self.assertEqual(actions.count(DoorCommand.UNLOCK), 1)
        self.assertEqual(actions.count(DoorCommand.LOCK), locks)
        if locks:
          self.assertTrue(49 <= run.sent[actions.index(DoorCommand.LOCK)][1] < 51.6)

  async def test_park_guard_logs_its_reason_once_per_block(self):
    def car(clock):
      return SimpleNamespace(parked=lambda: not 3 <= clock[0] < 9, ignition=SimpleNamespace(reason="ignition_on"))
    run = await self._run_timed_monitor(Approach(-12, -15), lambda _t: -20, execute=True, car=car,
                                        stop=lambda t, _sent: t > 14)
    lines = [" ".join(map(str, c.args)) for c in run.log.call_args_list if "park guard" in str(c.args[0])]
    self.assertEqual(len(lines), 2, lines)
    self.assertIn("blocked reason=ignition_on", lines[0])
    self.assertIn("cleared after=", lines[1])

  async def test_lock_dispatch_reports_the_samples_before_it(self):
    def reading(t):
      return -20 if t < 6 else -10 if t < 7 else -13 if t < 20 else -22

    with patch("openpilot.selfdrive.carrot.phone_doors.monitor.intent_cooldown_left", return_value=0):
      run = await self._run_timed_monitor(Approach(-12, -15), reading, execute=True, enable_lock=True,
                                          stop=lambda _t, sent: len(sent) >= 2)
    self.assertEqual([action for action, _at in run.sent], [DoorCommand.UNLOCK, DoorCommand.LOCK])
    traces = [json.loads(c.args[1]) for c in run.log.call_args_list if c.args[:1] == ("unlock timing:",)]
    self.assertEqual([trace["outcome"] for trace in traces], ["done", "lock_done"])
    values = [row[3] for row in traces[-1]["samples"]]
    self.assertIn(-13, values)
    self.assertEqual(values[-1], -22)

  def _armed_on_plateau(self, p, level=-28, until=10.4):
    t, out = 0.0, []
    while t < until:
      out.append(p.transition(t, level, enable_lock=True))
      t = round(t + 1.3, 3)
    self.assertNotIn(DoorCommand.UNLOCK, out)
    return t

  def test_sudden_rise_unlocks_before_the_near_threshold(self):
    p = Approach(-14, -17)
    t = self._armed_on_plateau(p)
    self.assertIsNone(p.transition(t, -15, enable_lock=True))  # straight from the plateau: not trusted alone
    self.assertIs(p.transition(t + .2, -15, enable_lock=True), DoorCommand.UNLOCK)
    self.assertEqual(p.unlock_trigger, "rise")
    p = Approach(-14, -17)
    t = self._armed_on_plateau(p)
    self.assertIsNone(p.transition(t, -19, enable_lock=True))
    self.assertIs(p.transition(t + .2, -15, enable_lock=True), DoorCommand.UNLOCK)
    self.assertEqual(p.unlock_trigger, "rise")
    # A slow drift (1 dB per reading) is not a step: it waits for the near threshold.
    p = Approach(-14, -17)
    t = self._armed_on_plateau(p)
    for value in range(-27, -14):
      self.assertIsNone(p.transition(t, value, enable_lock=True), value)
      t = round(t + 1.3, 3)
    self.assertIs(p.transition(t, -14, enable_lock=True), DoorCommand.UNLOCK)
    self.assertEqual(p.unlock_trigger, "near")

  def test_sudden_rise_needs_arming_floor_history_and_no_manual_hold(self):
    p = Approach(-14, -17)
    for t in (0, 1, 2):  # three weak readings in under 3 s do not confirm a departure
      p.transition(t, -28, enable_lock=True)
    p.record(2.3, -19)
    self.assertFalse(p.armed)
    self.assertTrue(p.sudden_rise(2.5, -15))
    self.assertIsNone(p.transition(2.5, -15, enable_lock=True))
    p = Approach(-14, -17)
    t = self._armed_on_plateau(p)
    self.assertIsNone(p.transition(t, -17, enable_lock=True))  # +11 dB but still in the far band
    p = Approach(-14, -17)
    t = self._armed_on_plateau(p)
    p.hold_after_local_lock(t)
    self.assertIsNone(p.transition(t + .1, -15, enable_lock=True))
    p = Approach(-14, -17)
    self.assertEqual(p.rise_floor(), -16)
    p.record(0, -28)
    p.record(1, -28)
    self.assertFalse(p.sudden_rise(2, -15))  # only two earlier readings
    p.record(2, -28)
    self.assertFalse(p.sudden_rise(3, -15))  # the reading just before is still on the plateau
    p.record(2.8, -19)
    self.assertTrue(p.sudden_rise(3, -15))
    self.assertFalse(p.sudden_rise(5, -15))  # that reading is older than 1.5 s
    self.assertFalse(p.sudden_rise(13.5, -15))  # the earlier readings left the 10 s window
    self.assertEqual(Approach(-12, -15).rise_floor(), -14)

  async def test_fast_reading_can_unlock_on_a_sudden_rise(self):
    def reading(t):
      return -28 if t < 10 else -24 if t < 13.0 else -19 if t < 13.3 else -15  # -24: inside the fast zone

    run = await self._run_timed_monitor(Approach(-14, -17), reading, execute=True,
                                        stop=lambda t, sent: bool(sent) or t > 30)
    self.assertEqual(len(run.sent), 1)
    self.assertTrue(13.3 <= run.sent[0][1] < 13.3 + FAST_PERIOD_S + .06, run.sent[0][1])
    dispatch = [" ".join(map(str, c.args)) for c in run.log.call_args_list if "unlock dispatch" in str(c.args[0])]
    self.assertEqual(dispatch, ["unlock dispatch: authenticated_rssi=-15 trigger=rise"])

  def test_doorstep_step_of_the_1745_walk_unlocks_at_minus_19(self):
    # A walk with thresholds -16/-21: plateau, a few seconds around -20..-27 at the door, then -19.
    p = Approach(-16, -21)
    self.assertEqual(p.rise_floor(), -19)
    t = self._armed_on_plateau(p, level=-30)
    readings = [(t + 1.3, -26), (t + 2.6, -23), (t + 2.8, -25), (t + 3.0, -27), (t + 3.2, -24), (t + 3.4, -20)]
    for at, value in readings:
      self.assertIsNone(p.transition(at, value, enable_lock=True), (at, value))
    self.assertIs(p.transition(t + 3.6, -19, enable_lock=True), DoorCommand.UNLOCK)
    self.assertEqual(p.unlock_trigger, "rise")

  def test_desk_spike_from_the_plateau_does_not_unlock_but_a_walk_through_the_doorstep_does(self):
    # Thresholds -16/-19 (floor -18). One -18 right after -22 or -27 with the phone lying still.
    for before in ((-33, -32, -30, -34, -33, -32, -22, -22), (-38, -35, -36, -40, -28, -27, -28, -30, -27)):
      p = Approach(-16, -19)
      t = self._armed_on_plateau(p, level=-33)
      for value in before:
        self.assertIsNone(p.transition(t, value, enable_lock=True))
        t = round(t + .2, 3)
      self.assertIsNone(p.transition(t, -18, enable_lock=True), before)
    # The walk came through -21 just before the -18.
    p = Approach(-16, -19)
    t = self._armed_on_plateau(p, level=-30)
    for value in (-24, -34, -33, -34, -33, -26, -26, -28, -32, -30, -21, -22, -22, -24, -25, -21, -21, -21, -21,
                  -22, -21):
      self.assertIsNone(p.transition(t, value, enable_lock=True))
      t = round(t + .2, 3)
    self.assertIs(p.transition(t, -18, enable_lock=True), DoorCommand.UNLOCK)
    self.assertEqual(p.unlock_trigger, "rise")


class ByPhoneTest(UnlockTest):
  """The same car without the board: whatever the board did, the phone does. Everything above holds for it as well."""

  def setUp(self):
    from openpilot.selfdrive.carrot.phone_doors import by_phone
    self.by_phone, self.told = by_phone, []
    aside = patch.object(by_phone, "BOARD_KEY", "/tmp/no-such-board")
    aside.start()
    self.addCleanup(aside.stop)

  def _watch(self, answer=lambda _t: "done", cost=.5):
    def make(clock):
      async def tell(_address, command):
        self.told.append((round(clock[0], 1), command))
        clock[0] += cost
        return answer(clock[0])
      self.watch = self.by_phone.Watch("fixture", tell, lambda: clock[0])
      return self.watch
    return make

  async def _run_timed_monitor(self, *args, **more):
    more.setdefault("watch", self._watch())
    return await super()._run_timed_monitor(*args, **more)

  def _edge(self, *states):
    """states: (seconds, locked) as the car's own bus tells them."""
    directory = tempfile.TemporaryDirectory()
    self.addCleanup(directory.cleanup)
    path = Path(directory.name) / "state.json"
    edge, left = LocalLockEdge(path), list(states)
    real = edge.external_lock

    def look(now):
      while left and left[0][0] <= now - NOW:
        at, locked = left.pop(0)
        path.write_text(json.dumps({"locked": locked, "observedAt": iso(NOW + at)}))
      return real(now)
    edge.external_lock = look
    return edge

  # These are about what the board hears. What takes their place comes below.
  test_an_open_door_or_trunk_keeps_the_slower_lock = None
  test_leaving_a_car_that_is_locked_already_sends_nothing = None
  test_what_the_board_heard_is_locked_only_when_it_says_so = None

  async def test_an_open_door_keeps_the_slower_lock(self):
    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / "door.json"
      with patch("openpilot.selfdrive.carrot.phone_doors.monitor.LOCAL_LOCK_STATE", path):
        for is_open in (False, True):
          path.write_text(json.dumps({"doorOpen": is_open}))
          run, locks = await self._leave()
          self.assertEqual((len(locks), any("walked_away" in line for line in run.said)), (1, not is_open))

  def test_what_the_board_heard_last_does_not_count(self):
    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / "car.json"
      path.write_text(json.dumps({"known": {"lock": True, "trunk": True}}))
      with patch("openpilot.selfdrive.carrot.phone_doors.monitor.CAR_STATE", path):
        self.assertFalse(car_heard_locked(path))
        self.assertFalse(door_open(Path(directory) / "none"))   # or a trunk that stood open when the board went would keep the car open

  async def test_the_phone_knows_of_the_visit_from_the_unlock_itself(self):
    run, locks = await self._leave()
    self.assertEqual((len(locks), self.told, self.watch.on), (1, [], False))
    self.assertTrue(any("trigger=walked_away" in line for line in run.said))

  async def test_a_lock_that_was_not_taken_on_leaves_the_phone_watching(self):
    for result, on in (("done", False), ("unknown", False), ("rate_limited", True), (self.by_phone.UNREACHABLE, True)):
      await self._leave(until=46, lock_result=result)
      self.assertIs(self.watch.on, on, result)

  async def test_a_holder_who_gets_out_is_told_to_the_phone(self):
    for reading, told in ((lambda t: -8 if t < 30 else -26, True), (lambda _t: -18, False), (lambda _t: -26, False)):
      self.told.clear()
      await self._run_timed_monitor(Approach(-15, -20), reading, enable_lock=True, stop=lambda t, _sent: t > 25)
      self.assertEqual([command for _at, command in self.told], [self.by_phone.WATCH] if told else [])

  async def test_a_phone_out_of_reach_locks_when_it_is_heard_again(self):
    """Gone at once behind a steel door; then seen again from afar, still leaving."""
    def reading(back):
      return lambda t: None if 40 <= t < back else -26
    for back, reached, expected in ((60, 58, 2), (60, 90, None), (500, 0, 1)):
      with self.subTest(back=back, reached=reached), patch("openpilot.selfdrive.carrot.phone_doors.monitor.intent_cooldown_left", return_value=0):
        run, locks = await self._leave(away=reading(back), until=80 if back == 60 else 120, motion=lambda t: WALK if t < 40 else REST,
                                       lock_result=lambda t: "done" if t > reached else self.by_phone.UNREACHABLE)
        if expected is None:
          self.assertGreater(len(locks), 2)   # as long as it is not heard
        else:
          self.assertEqual(len(locks), expected, locks)

  async def test_a_lock_that_is_owed_is_dropped_when_the_holder_comes_back(self):
    run, locks = await self._leave(away=lambda t: None if t < 60 else -8, until=100, motion=lambda t: WALK if t < 40 else REST,
                                   lock_result=self.by_phone.UNREACHABLE)
    self.assertEqual(len(locks), 1)
    self.assertFalse(any("owed" in line for line in run.said))

  async def test_the_lock_of_the_phone_is_not_taken_for_somebody_elses(self):
    """It locks after the link is lost, before or long after this side decides. Coming back opens again."""
    for locked_at in (46, 49.5, 75):
      with self.subTest(locked_at=locked_at):
        edge = self._edge((0, True), (8, False), (locked_at, True))
        run, _locks = await self._leave(away=lambda t: None if t < 100 else -26 if t < 104 else -10, until=125, lock_edge=edge,
                                        lock_result=self.by_phone.UNREACHABLE)
        self.assertFalse(any("local_lock" in line for line in run.said), run.said)
        self.assertEqual([a for a, _at in run.sent].count(DoorCommand.UNLOCK), 2)
    # While somebody who locks the car by hand next to it still keeps it locked.
    edge = self._edge((0, True), (8, False), (20, True))
    run, _locks = await self._leave(until=45, lock_edge=edge)
    self.assertTrue(any("unlock held: local_lock" in line for line in run.said))

  async def test_a_phone_lying_near_a_locked_car_does_not_lock_it_again(self):
    for motion, locks in ((REST, 0), (WALK, 1)):
      edge = self._edge((0, True), (8, False), (12, True))
      edge.auto_lock_at = NOW, NOW + 12
      _run, sent = await self._leave(motion=lambda t: WALK if t < 40 else motion, lock_edge=edge)
      self.assertEqual(len(sent), locks)

  async def test_the_phone_is_told_when_the_car_is_used(self):
    def car(clock):
      def parked():
        return clock[0] < 20 or 21 < clock[0] < 24 or clock[0] > 60
      return SimpleNamespace(parked=parked)
    await self._run_timed_monitor(Approach(-15, -20), lambda _t: -8, enable_lock=True, car=car, stop=lambda t, _sent: t > 50)
    self.assertEqual([command for _at, command in self.told], [self.by_phone.WATCH, self.by_phone.REST])
    self.assertTrue(29 <= self.told[1][0] <= 35, self.told)


class ServiceTest(unittest.IsolatedAsyncioTestCase):
  """Which phone is watched, and by whom."""

  def setUp(self):
    from openpilot.selfdrive.carrot.phone_doors import monitor as code, settings
    self.code, self.settings = code, settings
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.directory = Path(folder.name) / "door"
    self.old = Path(folder.name) / "wayon-system-phone-unlock.service"
    for name, value in (("PRIVATE_DIR", self.directory), ("OLD_TOOL", self.old), ("say", MagicMock())):
      aside = patch.object(code, name, value)
      aside.start()
      self.addCleanup(aside.stop)
    settings.register("AA:BB:CC:00:11:22", self.directory)

  async def _follow(self, change):
    state = {}

    async def watch(car, address, approach, execute, enable_lock, directory, revision, *_rest):
      state["started"] = (address, approach.near, approach.far, execute, enable_lock, directory, revision)
      try:
        await asyncio.sleep(60)
      finally:
        state["stopped"] = True

    with patch.object(self.code, "monitor", watch):
      task = asyncio.create_task(self.code.follow(None, "AA:BB:CC:00:11:22"))
      await asyncio.sleep(.05)
      self.assertFalse(task.done())
      change()
      await asyncio.wait_for(task, 2)
    return state

  async def test_watching_stops_at_once_when_the_phone_is_forgotten_or_another_one_comes(self):
    for change in (lambda: self.settings.forget(self.directory),
                   lambda: self.settings.register("AA:BB:CC:00:11:33", self.directory), self.old.touch):
      self.settings.register("AA:BB:CC:00:11:22", self.directory)
      state = await self._follow(change)
      self.assertEqual(state["started"][:6], ("AA:BB:CC:00:11:22", -15, -20, True, True, self.directory))
      self.assertTrue(state["stopped"])

  async def test_a_failure_of_the_watch_is_not_swallowed(self):
    with patch.object(self.code, "monitor", side_effect=RuntimeError("x")), self.assertRaises(RuntimeError):
      await self.code.follow(None, "AA:BB:CC:00:11:22")

  def test_the_older_tool_is_stopped_only_where_it_runs(self):
    with patch.object(self.code.subprocess, "run") as run:
      self.code.take_over()
      run.assert_not_called()
      self.old.mkdir()
      self.code.take_over()
      self.assertEqual(run.call_args.args[0], ["sudo", "-n", "systemctl", "stop", "wayon-system-phone-unlock.service"])

  def test_nothing_is_sent_for_a_phone_forgotten_a_moment_ago(self):
    with patch.object(self.code, "vehicle_check", return_value=None), patch.object(self.code, "send_command") as send, \
         patch.object(self.code.time, "monotonic", return_value=100):
      self.settings.forget(self.directory)
      for command in DoorCommand:
        self.assertEqual(finish_door_action(command, True, 100), "observation_expired")
      send.assert_not_called()

  async def test_link_strength_is_read_from_hcitool(self):
    async def say(text, code=0):
      made = SimpleNamespace(returncode=code, communicate=AsyncMock(return_value=(text, None)))
      with patch.object(self.code.asyncio, "create_subprocess_exec", AsyncMock(return_value=made)):
        return await self.code.read_link_rssi("AA:BB:CC:00:11:22")

    self.assertEqual(await say(b"RSSI return value: -17\n"), -17)
    for text, code in ((b"RSSI return value: -17\n", 1), (b"Not connected.\n", 0), (b"", 0), (b"RSSI return value: 127\n", 0)):
      self.assertIsNone(await say(text, code))
