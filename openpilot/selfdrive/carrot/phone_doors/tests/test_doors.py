from contextlib import contextmanager
import fcntl
import json
from pathlib import Path
import shutil
import socket
import sys
import tempfile
from threading import Thread
from types import SimpleNamespace
import unittest  # noqa: TID251
from unittest.mock import Mock, patch  # noqa: TID251

from openpilot.selfdrive.carrot import obd_control
from openpilot.selfdrive.carrot.phone_doors import doors


class DoorsTest(unittest.TestCase):
  def setUp(self):
    aside = patch("openpilot.selfdrive.carrot.phone_doors.by_phone.wanted", return_value=False)   # a car with the board
    aside.start()
    self.addCleanup(aside.stop)

  @contextmanager
  def board(self, answer):
    """The b1_alerts side of the socket: one line in, one line out."""
    seen = []
    directory = tempfile.mkdtemp(dir="/tmp")
    path = directory + "/s"

    def serve():
      link, _ = server.accept()
      with link:
        seen.append(json.loads(link.makefile().readline()))
        if answer is not None:
          link.sendall(answer)

    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
      server.bind(path)
      server.listen()
      worker = Thread(target=serve)
      worker.start()
      try:
        yield path, seen
      finally:
        worker.join(3)
        shutil.rmtree(directory)

  def test_command_goes_to_the_board_once_and_the_answer_is_kept_apart(self):
    for answer, state in ((b'{"status": "done", "message": "x"}\n', "done"), (b'{"status": "failed"}\n', "not_sent"),
                          (b'{"status": "unknown"}\n', "unknown"), (b'{"status": "new"}\n', "unknown"), (b"[]\n", "unknown"),
                          (b"broken\n", "unknown"), (b"", "unknown"), (None, "unknown")):
      for command in doors.DoorCommand:
        with self.board(answer) as (path, seen):
          self.assertEqual(doors.send_command(command, path=path), doors.Result(state))
        self.assertEqual(seen, [{"command": command.value}])
    self.assertEqual(doors.send_command(doors.DoorCommand.LOCK, path="/tmp/none-here"), doors.Result("not_sent"))
    with self.assertRaises(ValueError):
      doors.send_command("VEHICLE_START")

  def test_the_car_is_checked_twice_and_a_dry_run_sends_nothing(self):
    send, command = Mock(return_value=doors.Result("done")), doors.DoorCommand.LOCK
    self.assertEqual(doors.run_command(command, False, check=lambda _: None, send=send).state, "dry_run")
    self.assertEqual(doors.run_command(command, True, check=Mock(side_effect=[None, "ignition_not_confirmed_off"]), send=send).state,
                     "ignition_not_confirmed_off")
    send.assert_not_called()
    self.assertEqual(doors.run_command(command, True, check=lambda _: None, send=send).state, "done")
    send.assert_called_once_with(command)

  def test_one_request_at_a_time_in_a_private_directory(self):
    with tempfile.TemporaryDirectory() as temp:
      directory = Path(temp)
      with doors.one_request(directory):
        with self.assertRaises(BlockingIOError), doors.one_request(directory):
          self.fail("an overlapping operation must not proceed")
      directory.chmod(0o755)
      with self.assertRaises(ValueError), doors.one_request(directory):
        self.fail("a shared directory must be refused")

  def test_ignition_is_off_only_when_a_fresh_panda_says_so(self):
    panda = SimpleNamespace(pandaType="tres", ignitionLine=False, ignitionCan=False)
    message = SimpleNamespace(valid=True, logMonoTime=4_000_000_000, pandaStates=[panda])
    now, offroad = [4_000_000_000], [True]
    guard = doors.IgnitionGuard(lambda: message, lambda: now[0], lambda: offroad[0])
    self.assertTrue(guard())
    for name in ("ignitionLine", "ignitionCan"):
      setattr(panda, name, True)
      self.assertEqual((guard(), guard.reason), (False, "ignition_on"))
      setattr(panda, name, False)
    message.pandaStates = [panda, SimpleNamespace(pandaType="tres", ignitionLine=True, ignitionCan=False)]
    self.assertEqual((guard(), guard.reason), (False, "ignition_on"))
    for pandas in ([], [SimpleNamespace(pandaType="unknown", ignitionLine=False, ignitionCan=False)]):
      message.pandaStates = pandas
      self.assertEqual((guard(), guard.reason), (False, "unknown_panda"))
    message.pandaStates = [panda]
    now[0] += doors.PANDA_MAX_AGE_NS + 1
    self.assertEqual((guard(), guard.reason), (False, "stale_or_invalid_panda"))
    now[0], message.valid = 4_000_000_000, False
    self.assertFalse(guard())
    message.valid, offroad[0] = True, False
    self.assertEqual((guard(), guard.reason), (False, "not_offroad"))
    self.assertEqual((doors.IgnitionGuard(lambda: None, offroad=lambda: True)()), False)
    self.assertFalse(doors.IgnitionGuard(Mock(side_effect=RuntimeError), offroad=lambda: True)())

  def test_waiting_for_the_ignition(self):
    clock = [0.]

    def step(seconds):
      clock[0] += seconds

    late = Mock(side_effect=lambda: clock[0] > 1, reason="missing_panda")
    self.assertIsNone(doors.wait_for_ignition(late, lambda: clock[0], step))
    never = Mock(return_value=False, reason="missing_panda")
    self.assertEqual(doors.wait_for_ignition(never, lambda: clock[0], step), "ignition_not_confirmed_off")
    self.assertGreaterEqual(clock[0], 3)
    before, on = clock[0], Mock(return_value=False, reason="ignition_on")
    self.assertEqual(doors.wait_for_ignition(on, lambda: clock[0], step), "ignition_not_confirmed_off")
    self.assertEqual(clock[0], before)

  def test_only_a_gm_car(self):
    obd_control.is_gm("CHEVROLET_TRAVERSE")   # reads its list before the stand-ins below
    params = Mock()
    car = SimpleNamespace(CarParams=SimpleNamespace(from_bytes=lambda _b: _Opened(params)))
    messaging = SimpleNamespace(sub_sock=Mock(), recv_one_or_none=Mock())
    with patch.dict(sys.modules, {"openpilot.cereal": SimpleNamespace(car=car, messaging=messaging)}), \
         patch.object(Path, "read_bytes", return_value=b"fixture"), \
         patch.object(doors, "wait_for_ignition", return_value=None):
      params.carFingerprint = "CHEVROLET_TRAVERSE"
      self.assertIsNone(doors.vehicle_check())
      params.carFingerprint = "HYUNDAI_IONIQ_5"
      self.assertEqual(doors.vehicle_check(), "vehicle_not_confirmed")
    with patch.dict(sys.modules, {"openpilot.cereal": SimpleNamespace(car=car, messaging=messaging)}), \
         patch.object(doors, "CAR_PARAMS", Path("/tmp/none-here")):
      self.assertEqual(doors.vehicle_check(), "vehicle_not_confirmed")

  def test_nobody_measures_where_there_is_no_such_tool(self):
    with tempfile.TemporaryDirectory() as temp, patch.object(doors, "PRIVATE_DIR", Path(temp)):
      self.assertFalse(doors.diagnostic_waiting())
      lock = Path(temp) / doors.DIAGNOSTIC_LOCK
      lock.touch()
      self.assertFalse(doors.diagnostic_waiting())
      with lock.open() as held:
        fcntl.flock(held, fcntl.LOCK_EX)
        self.assertTrue(doors.diagnostic_waiting())


class _Opened:
  def __init__(self, params):
    self.params = params

  def __enter__(self):
    return self.params

  def __exit__(self, *_):
    return False
