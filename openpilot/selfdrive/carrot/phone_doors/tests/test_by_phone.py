import asyncio
import socket
import tempfile
from pathlib import Path
import unittest  # noqa: TID251
from unittest.mock import patch  # noqa: TID251

from openpilot.selfdrive.carrot.phone_doors import by_phone as bp, doors, settings

PHONE = "AA:BB:CC:00:11:22"
NONCE = bytes(range(16))


class Phone:
  """The phone's end of the link. Each connection plays the next of `plays`: (step, answers) or what goes wrong."""

  def __init__(self, *plays):
    self.plays, self.commands, self.tasks = list(plays), [], []

  async def find_channel(self, address):
    assert address == PHONE
    if self.plays[0] == "no app":
      self.plays.pop(0)
      return None
    return 7

  def socket(self, *_args):
    ours, theirs = socket.socketpair()

    class Quiet(socket.socket):
      def setsockopt(self, *_args):
        """Bluetooth options mean nothing on a socket pair."""
    theirs.setblocking(False)
    self.theirs = theirs
    return Quiet(fileno=ours.detach())

  async def connect(self, _link, address):
    assert address == (PHONE, 7)
    play = self.plays.pop(0)
    if play == "away":
      raise OSError("Host is down")
    self.tasks.append(asyncio.create_task(self.answer(play, self.theirs)))

  async def answer(self, play, link):
    loop = asyncio.get_running_loop()
    try:
      assert await loop.sock_recv(link, 1) == bytes([bp.OP])
      if play == "old app":
        return
      step, answers = play
      await loop.sock_sendall(link, bytes([bp.OP, 17, step]) + NONCE)
      said = b""
      while len(said) < 33:
        said += await loop.sock_recv(link, 33 - len(said))
      assert said[1:] == bp.proof("wayon_test", NONCE, said[0])
      self.commands.append(said[0])
      for code in answers:
        await loop.sock_sendall(link, bytes([bp.OP, 1, code]))
      if answers and answers[-1] == bp.ACCEPTED:
        await asyncio.sleep(1)
    finally:
      link.close()


class ByPhoneTest(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.directory = Path(folder.name) / "door"
    for name, value in (("PAUSE_S", 0), ("key", lambda: "wayon_test"), ("ANSWER_S", {bp.UNLOCK: .3, bp.LOCK: .3}), ("SHORT_ANSWER_S", .3)):
      aside = patch.object(bp, name, value)
      aside.start()
      self.addCleanup(aside.stop)
    aside = patch.object(settings, "DIRECTORY", self.directory)
    aside.start()
    self.addCleanup(aside.stop)
    settings.register(PHONE)

  def tell(self, command, *plays):
    phone = Phone(*plays)

    class Socket:
      AF_BLUETOOTH = SOCK_STREAM = BTPROTO_RFCOMM = 0
      socket = phone.socket

    async def go():
      loop = asyncio.get_running_loop()
      with patch.object(bp, "socket", Socket), patch.object(bp.motion, "find_channel", phone.find_channel), \
           patch.object(loop, "sock_connect", phone.connect):
        state = await bp.tell(PHONE, command)
      for task in phone.tasks:
        task.cancel()
      await asyncio.gather(*phone.tasks, return_exceptions=True)
      for task in phone.tasks:
        if not task.cancelled() and task.exception():
          raise task.exception()
      return state
    return asyncio.run(go()), phone.commands

  def test_the_proof_is_the_one_of_the_app(self):
    # The same as in the tests of the phone app, PhoneDoorsTest.kt.
    self.assertEqual(bp.proof("wayon_test", NONCE, bp.UNLOCK).hex(), "2821d5629aacc2e5d001e3b6413ab58cd633bdb3cf283523264204e92d93660d")

  def test_answers(self):
    for answers, state in (([bp.ACCEPTED, bp.DONE], "done"), ([bp.DONE], "done"), ([bp.ACCEPTED, bp.NOT_SENT], "not_sent"),
                           ([bp.ACCEPTED, bp.UNKNOWN], "unknown"), ([bp.NO_ACCOUNT], "no_account"), ([bp.WRONG_KEY], "wrong_key"),
                           ([bp.ACCEPTED], "unknown"), ([], "unknown"), ([99], "unknown")):
      for command in (bp.CHECK, bp.UNLOCK, bp.LOCK):
        with self.subTest(answers=answers, command=command):
          self.assertEqual(self.tell(command, (0, answers)), (state, [command]))

  def test_only_a_command_that_did_not_get_through_is_tried_again(self):
    self.assertEqual(self.tell(bp.LOCK, "away", "away", (0, [bp.DONE])), ("done", [bp.LOCK]))
    self.assertEqual(self.tell(bp.UNLOCK, "away", "away", "away"), (bp.UNREACHABLE, []))
    self.assertEqual(self.tell(bp.WATCH, "away", (0, [bp.DONE])), (bp.UNREACHABLE, []))   # this can wait
    self.assertEqual(self.tell(bp.UNLOCK, (0, []), (0, [bp.DONE])), ("unknown", [bp.UNLOCK]))

  def test_an_app_that_cannot(self):
    for play in ("no app", "old app"):
      self.assertEqual(self.tell(bp.CHECK, play), (bp.NO_APP, []))
    with patch.object(bp, "key", lambda: None):
      self.assertEqual(self.tell(bp.LOCK, "away"), (bp.NO_KEY, []))

  def test_the_step_chosen_in_the_app_is_taken_over(self):
    for step, near in ((0, -15), (5, -17), (1, -12), (9, -12), (3, -15)):
      self.tell(bp.WATCH, (step, [bp.DONE]))
      self.assertEqual((settings.profile()[0]["near"], settings.profile()[0]["far"]), (near, -20))
    revision = settings.profile()[1]
    self.tell(bp.WATCH, (3, [bp.DONE]))
    self.assertEqual(settings.profile()[1], revision)   # nothing new, nothing written

  def test_a_car_with_the_board_never_goes_through_the_phone(self):
    board = self.directory / "key"
    with patch.object(bp, "BOARD_KEY", str(board)), patch.object(bp, "send", return_value="done") as send:
      for command, sent in ((doors.DoorCommand.LOCK, bp.LOCK), (doors.DoorCommand.UNLOCK, bp.UNLOCK)):
        self.assertEqual(doors.send_command(command, path="/tmp/none-here").state, "done")
        send.assert_called_once_with(sent)
        send.reset_mock()
      board.touch()
      self.assertEqual(doors.send_command(doors.DoorCommand.LOCK, path="/tmp/none-here").state, "not_sent")
      send.assert_not_called()

  def test_nothing_is_said_without_a_phone(self):
    settings.forget()
    with patch.object(bp, "tell") as tell:
      self.assertEqual(bp.send(bp.LOCK), bp.UNREACHABLE)
      tell.assert_not_called()


class WatchTest(unittest.IsolatedAsyncioTestCase):
  async def test_the_phone_is_told_once_at_the_car_and_once_when_the_car_is_used(self):
    now, said, answer = [0], [], ["done"]

    async def tell(address, command):
      said.append((now[0], address, command))
      return answer[0]
    watch = bp.Watch(PHONE, tell, lambda: now[0])
    await watch.in_use()
    self.assertEqual(said, [])
    self.assertTrue(await watch.at_the_car())
    self.assertFalse(await watch.at_the_car())
    self.assertEqual(said, [(0, PHONE, bp.WATCH)])
    for t in (10, 12, 13):       # the car wakes for a remote command
      now[0] = t
      await watch.in_use()
    watch.parked()
    self.assertEqual(len(said), 1)
    for t in range(20, 60):
      now[0] = t
      await watch.in_use()
    self.assertEqual((said[1:], watch.on), ([(25, PHONE, bp.REST)], False))

  async def test_a_phone_that_does_not_hear_is_told_again_but_not_for_ever(self):
    now, said = [0], []

    async def tell(_address, command):
      said.append((now[0], command))
      return "unreachable"
    watch = bp.Watch(PHONE, tell, lambda: now[0])
    for t in range(12):
      now[0] = t
      self.assertFalse(await watch.at_the_car())
    self.assertEqual([t for t, _ in said], [0, 5, 10])
    said.clear()
    watch.on = True
    for t in range(20, 200):
      now[0] = t
      await watch.in_use()
    self.assertEqual(len(said), bp.Watch.TRIES)


if __name__ == "__main__":
  unittest.main()
