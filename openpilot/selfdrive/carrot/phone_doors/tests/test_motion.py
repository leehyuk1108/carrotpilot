import asyncio
import math
import random
import socket
import unittest  # noqa: TID251
from unittest.mock import patch  # noqa: TID251

from openpilot.selfdrive.carrot.phone_doors import motion as pm
from openpilot.selfdrive.carrot.phone_doors.motion import MOVED, NO_DATA, STEPPED, STILL, UNSURE, WALKED, ask, channel_of, channel_request, gait


def course(*parts):
  """Eight seconds as the phone sends them, newest first. parts: (seconds, m/s² over gravity at a time)."""
  values = [9.8 + at(i * pm.SLOT_S) for seconds, at in parts for i in range(round(seconds / pm.SLOT_S))]
  assert len(values) == pm.SLOTS
  return [min(254, max(0, round(v / pm.WAVE_UNIT))) for v in reversed(values)]


def steps(t):   # two steps a stride, the left and the right one not quite alike
  return 2 * math.sin(2 * math.pi * 1.9 * t) + .7 * math.sin(2 * math.pi * .95 * t + 1)


def busy(seed):   # a phone turned about in the hands: single jerks at odd moments, as strong as steps
  rng = random.Random(seed)
  jerks = [(rng.uniform(0, 8), rng.choice((-4, -3, 3, 4)), rng.uniform(.08, .3)) for _ in range(16)]
  return lambda t: sum(force * math.exp(-((t - at) / width) ** 2) for at, force, width in jerks)


class PhoneMotionTest(unittest.IsolatedAsyncioTestCase):
  def test_gait(self):
    for levels, expected in (
      ([0] * 16, STILL), ([2, 5, 3, 8, 4, 6, 2, 1] * 2, STILL), ([60] + [0] * 15, STILL),
      # Picked up indoors, then held in the hand.
      ([29, 80, 15] + [0] * 13, MOVED), ([0, 0, 29, 80, 15] + [0] * 11, MOVED),
      ([16, 10, 7, 2, 1, 2, 1, 4, 9, 4, 3, 9, 5, 12, 66, 0], STILL),
      ([5, 16, 10, 7, 2, 1, 1, 2, 4, 9, 4, 3, 7, 8, 11, 66], STILL),
      ([30] * 4 + [0] * 12, MOVED), ([30, 30, 0, 0, 30, 30, 0, 0] * 2, MOVED),
      ([30] * 16, WALKED), ([30] * 8 + [0] * 8, WALKED), ([30] * 7 + [0] * 9, MOVED), ([30, 30, 5, 30, 30, 30] + [0] * 10, MOVED),
      ([0] * 6 + [30] * 10, WALKED), ([0] * 7 + [30] * 9, MOVED),       # at the door for a moment
      # Walks to the car, at -18, -15, -12 and -17:
      ([58, 61, 59, 66, 57, 61, 57, 67, 60, 61, 65, 42, 22, 9, 6, 8], WALKED),
      ([65, 78, 18, 8, 86, 46, 94, 69, 57, 35, 31, 22, 30, 23, 28, 36], WALKED),
      ([32, 88, 91, 94, 59, 47, 12, 25, 71, 46, 29, 3, 4, 4, 9, 2], WALKED),
      ([58, 48, 9, 51, 120, 131, 42, 25, 43, 70, 47, 62, 30, 39, 9, 10], WALKED),
      # Handled in one spot indoors, which opened a car under a shorter rule, at -13, -15 and -15 ...
      ([20, 10, 24, 18, 20, 24, 6, 7, 8, 13, 81, 2, 0, 0, 0, 0], MOVED),
      ([18, 44, 27, 28, 20, 12, 4, 6, 13, 4, 2, 5, 2, 1, 1, 1], MOVED),
      ([7, 9, 5, 5, 7, 7, 11, 16, 24, 31, 39, 30, 8, 11, 21, 10], MOVED),
      # ... and at -17 and -18.
      ([5, 9, 24, 51, 11, 17, 63, 19, 11, 16, 15, 9, 6, 2, 4, 10], MOVED),
      ([9, 11, 13, 32, 80, 22, 26, 21, 5, 4, 5, 13, 10, 12, 12, 6], MOVED),
      # Too few steps to tell from those: the handle opens for them.
      ([21, 35, 53, 72, 55, 3, 3, 3, 2, 5, 13, 2, 3, 2, 28, 99], MOVED),
      ([9, 6, 17, 39, 26, 16, 24, 9, 6, 8, 12, 7, 4, 5, 14, 12], MOVED),
      ([20, 16, 18, 27, 11, 9, 15, 78, 48, 16, 2, 2, 1, 2, 26, 13], MOVED),
      # Handled at home, and moved by the car.
      ([0, 22, 12, 21, 12, 8, 9, 12, 9, 6, 3, 11, 21, 24, 15, 7], MOVED),
      ([24, 16, 6, 4, 5, 13, 5, 7, 21, 31, 16, 10, 0, 0, 0, 0], MOVED),
      ([15, 8, 21, 24, 8, 13, 17, 45, 3, 0, 0, 0, 0, 0, 1, 0], MOVED),
      ([51, 6, 28, 7, 15, 1, 1, 1, 1, 1, 1, 2, 2, 4, 1, 1], MOVED),
      ([20, 12] * 8, MOVED), ([20, 20, 12] * 5 + [0], MOVED), ([20, 20, 20, 20, 7] * 3 + [0], WALKED),
      ([20, 20, 12] * 3 + [NO_DATA] * 7, MOVED),
      ([NO_DATA] * 16, UNSURE), ([], UNSURE), (None, None), ([NO_DATA] * 14 + [0, 0], STILL),
    ):
      with self.subTest(levels=levels):
        self.assertEqual(gait(levels), expected)

  def test_a_few_steps_are_known_by_their_rhythm(self):
    def judge(wave, levels=(30, 30, 30, 30) + (0,) * 12):
      answer = pm.Answer(levels)
      answer.wave, answer.rhythm = wave, pm.rhythm(wave)
      return gait(answer)

    def quiet(_t):
      return 0

    walked = course((4, quiet), (4, steps))
    self.assertEqual(judge(walked), STEPPED)
    self.assertEqual(judge(course((3, quiet), (4, steps), (1, quiet))), STEPPED)      # at the door for a moment
    self.assertEqual(judge([NO_DATA if i % 11 == 3 else v for i, v in enumerate(walked)]), STEPPED)
    self.assertEqual(judge(walked, [30] * 10 + [0] * 6), WALKED)
    self.assertEqual(judge(course((6, quiet), (2, steps))), MOVED)                   # two or three steps
    self.assertEqual(judge(course((4, quiet), (4, lambda t: steps(t) / 4))), MOVED)  # rocked, hardly
    self.assertLess(sum(judge(course((8, busy(seed)))) == STEPPED for seed in range(200)), 6)   # shaken hard by hand
    for wave in ((), [98] * 200, [NO_DATA] * 200, walked[:150], [NO_DATA] * 30 + walked[30:]):
      self.assertEqual(judge(wave), MOVED)

  def test_the_log_shows_the_course_of_a_phone_that_moved(self):
    answer = pm.Answer([30, 30, 0])
    self.assertEqual(f"{answer}", "[30, 30, 0] rhythm=0.00")          # an app before v88
    answer.wave, answer.rhythm = [98, 255], .5
    self.assertEqual(f"{answer}", "[30, 30, 0] rhythm=0.50 wave=62ff")
    answer[:] = [0, 0, 0]
    self.assertEqual(f"{answer}", "[0, 0, 0] rhythm=0.50")

  def test_service_search(self):
    request = channel_request()
    self.assertEqual(request[0], 6)
    self.assertEqual(int.from_bytes(request[3:5], "big"), len(request) - 5)
    self.assertIn(pm.SERVICE.bytes, request)
    head = b"\x07\x00\x01\x00\x20\x00\x1d"
    record = b"\x35\x1b\x35\x19\x09\x00\x04\x35\x14\x35\x03\x19\x01\x00\x35\x05\x19\x00\x03\x08"
    self.assertEqual(channel_of(head + record + b"\x0b\x00"), 11)
    for answer in (b"", b"\x07\x00\x01\x00\x05\x00\x02\x35\x00\x00", head + record, head + record + b"\0\0",
                   b"\x01" + (head + record + b"\x0b")[1:]):
      self.assertIsNone(channel_of(answer))

  async def _phone(self, reply, channel=7, wave=None):
    class Quiet(socket.socket):
      def setsockopt(self, *_args):
        """Bluetooth options mean nothing on a socket pair."""

    ours, theirs = socket.socketpair()
    ours = Quiet(fileno=ours.detach())
    self.addCleanup(ours.close)
    loop = asyncio.get_running_loop()
    theirs.setblocking(False)

    class Link:
      """The comma's end of the RFCOMM link, over a socket pair."""
      def __init__(self, *_args):
        self.link = ours

      def __enter__(self):
        return self.link

      def __exit__(self, *_exc):
        self.link.close()

    async def phone():
      self.assertEqual(await loop.sock_recv(theirs, 8), b"\x01")
      for part in reply:
        await loop.sock_sendall(theirs, part)
        await asyncio.sleep(0)
      if wave is not None:
        self.assertEqual(await loop.sock_recv(theirs, 8), b"\x02")
        for part in wave:
          await loop.sock_sendall(theirs, part)
          await asyncio.sleep(0)
      elif reply:
        theirs.close()

    class Socket:
      AF_BLUETOOTH = SOCK_STREAM = SOCK_SEQPACKET = BTPROTO_RFCOMM = BTPROTO_L2CAP = 0
      socket = Link

    async def found(_address):
      return channel

    async def connected(_link, address):
      self.assertEqual(address, ("fixture", channel))

    with patch.object(pm, "socket", Socket), patch.object(pm, "_find_channel", found), \
         patch.object(loop, "sock_connect", connected):
      task = asyncio.create_task(phone())
      try:
        return await ask("fixture", .3)
      finally:
        task.cancel()
        theirs.close()

  def test_in_step_tells_a_walk_under_way_from_a_phone_that_was_only_handled(self):
    walks = ([58, 61, 59, 66, 57], [65, 78, 18, 8, 86], [21, 35, 53, 72, 55], [22, 20, 33, 32, 29], [20, 16, 18, 27, 11],
             [58, 48, 9, 51, 120])
    others = ([29, 80, 15, 0, 0], [9, 11, 13, 32, 80], [9, 6, 17, 39, 26], [10, 9, 10, 19, 64], [27, 11, 8, 13, 20],
              [0] * 16, [255] * 16, [], None)
    self.assertEqual([pm.in_step(levels) for levels in walks], [True] * len(walks))
    self.assertEqual([pm.in_step(levels) for levels in others], [False] * len(others))

  async def test_answer_in_pieces(self):
    self.assertEqual(await self._phone([b"\x01", b"\x03\x28", b"\x00\xff"]), [40, 0, 255])

  async def test_the_course_follows_when_asked_on(self):
    wave = course((4, lambda _t: 0), (4, steps))
    whole = b"\x02\xc8" + bytes(wave)
    answer = await self._phone([b"\x01\x01\x28"], wave=[whole[:90], whole[90:]])
    self.assertEqual((answer, answer.wave), ([40], wave))
    self.assertGreater(answer.rhythm, .9)
    with patch.object(pm, "WAVE_TIMEOUT_S", .05):      # it does not come, or not whole: the levels still count
      for sent in ([], [whole[:90]], [b"\x03" + whole[1:]]):
        answer = await self._phone([b"\x01\x01\x28"], wave=sent)
        self.assertEqual((answer, answer.wave, answer.rhythm), ([40], (), 0))

  async def test_a_failed_answer_is_not_a_phone_without_the_app(self):
    for reply in ([b"\x01\x03\x28"], [b"\x02\x01\x28"], [b"\x01"], []):
      with self.subTest(reply=reply):
        self.assertEqual(await self._phone(reply), [])
    self.assertIsNone(await self._phone([b"\x01\x00"], channel=None))
