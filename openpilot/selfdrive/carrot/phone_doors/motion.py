"""Ask the phone app how much the phone has been moving, over the bonded Bluetooth link.

The phone answers with the shake strength of each of the last seconds, newest first, and when asked on with the course
of the last eight (app v88). The phone's own step counter is not used: it reports the first step seconds late. Only a
phone without the app gives None, and the caller then goes by the signal alone."""

import asyncio
from contextlib import suppress
import socket
import struct
import uuid

SERVICE = uuid.UUID("6f0c1c4e-0b1a-4b7e-9a52-3f1f5b1d0a01")
UNSURE, STILL, MOVED, STEPPED, WALKED = range(5)   # STEPPED: a few steps
NAMES = {None: "no app", UNSURE: "no answer", STILL: "still", MOVED: "moved", STEPPED: "stepped", WALKED: "walked"}
UNIT = .05          # m/s² per step of the answer
NO_DATA = 255
MOVED_SHAKE = .6 / UNIT   # standard deviation of the acceleration within one second
MOVED_WINDOW_S, MOVED_MIN = 10, 2
# Walked with: strong shaking in eight of ten seconds that ended a moment ago. Do not shorten this: a phone handled in one
# spot indoors shook for five or six seconds and opened the car, and the signal alone does not tell that spot from the
# car's door. Fewer steps count when the phone also sends the course of the last eight seconds: steps are alike and come
# in time, a phone in busy hands moves this way and that. Whoever comes with fewer still presses the door handle, which
# asks only for a phone that was moved.
WALK_SHAKE = .8 / UNIT
WALK_S, WALK_MIN = 10, 8
WALK_ENDED_S = 4   # and two seconds more, for the two that may be weak
# In step: 2.4 seconds without a pause that look the same one stride (two steps, 0.8 to 1.4 s) earlier, and somewhat
# alike one step earlier; so about three and a half seconds of walking. Of simulated walks of that length this knows nine
# in ten, and it takes one in 50 to 1000 eight-second stretches of simulated handling for one. To be checked against real
# answers, which is why they are printed.
SLOT_S, SLOTS = .04, 200
WAVE_UNIT = .1      # m/s² per step of the course
STRIDE_SLOTS = range(20, 36)
ALIKE_SLOTS, STRIDE_ALIKE, STEP_ALIKE = 60, .75, .2
NO_PAUSE = .3       # the least power of a third of them, of their mean power
MAX_GAPS = 20
# Being walked with at this moment: three of the last four seconds.
STEPS_S, STEPS_MIN = 4, 3
ASK_TIMEOUT_S = 1.2
BT_SECURITY = 274, 4   # SOL_BLUETOOTH / BT_SECURITY
SDP_PSM, SDP_ANSWER = 1, 672
VERSION, WAVE = 1, 2
WAVE_TIMEOUT_S = .4


class Answer(list):
  """The shake strength of each of the last seconds, newest first."""
  wave = ()     # the acceleration every 40 ms, if it was sent
  rhythm = 0

  def __str__(self):
    """For the log. A phone that moved is shown with its course, to check the rule against."""
    moved = self.wave and gait(self) >= MOVED
    return f"{super().__repr__()} rhythm={self.rhythm:.2f}" + (f" wave={bytes(self.wave).hex()}" if moved else "")


def likeness(a, b):
  """Correlation of two stretches, 0 when one of them hardly moves."""
  n = len(a)
  mean_a, mean_b = sum(a) / n, sum(b) / n
  a, b = [x - mean_a for x in a], [x - mean_b for x in b]
  power_a, power_b = sum(x * x for x in a), sum(x * x for x in b)
  if min(power_a, power_b) < n * (MOVED_SHAKE * UNIT / WAVE_UNIT) ** 2:
    return 0
  return sum(x * y for x, y in zip(a, b, strict=True)) / (power_a * power_b) ** .5


def paused(values):
  mean = sum(values) / len(values)
  powers = [(x - mean) ** 2 for x in values]
  third = len(powers) // 3
  return min(sum(powers[i:i + third]) for i in range(0, 3 * third, third)) * 3 < NO_PAUSE * sum(powers)


def rhythm(wave):
  """How alike the strides within the last seconds were, up to 1; 0 when there is no telling."""
  if len(wave) < SLOTS or wave.count(NO_DATA) > MAX_GAPS:
    return 0
  filled = [wave[0] if wave[0] != NO_DATA else next(x for x in wave if x != NO_DATA)]
  for x in wave[1:]:
    filled.append(x if x != NO_DATA else filled[-1])
  best = 0
  for start in range(0, SLOTS - ALIKE_SLOTS - STRIDE_SLOTS[0] + 1, 5):
    now = filled[start:start + ALIKE_SLOTS]
    if paused(now):
      continue
    for stride in STRIDE_SLOTS:
      if start + stride + ALIKE_SLOTS > SLOTS:
        break
      alike = likeness(now, filled[start + stride:start + stride + ALIKE_SLOTS])
      if alike > best and likeness(now, filled[start + stride // 2:start + stride // 2 + ALIKE_SLOTS]) >= STEP_ALIKE:
        best = alike
  return best


def gait(levels):
  """Whether the phone was just walked with, for a few steps or longer, only moved, or lay still. None when the phone has
  no app to ask."""
  if levels is None:
    return None
  if all(level == NO_DATA for level in levels):
    return UNSURE

  def shaken(seconds, least):
    return sum(least <= level < NO_DATA for level in seconds)

  if any(shaken(levels[ended:ended + WALK_S], WALK_SHAKE) >= WALK_MIN for ended in range(WALK_ENDED_S + 1)):
    return WALKED
  if getattr(levels, "rhythm", 0) >= STRIDE_ALIKE:
    return STEPPED
  return MOVED if shaken(levels[:MOVED_WINDOW_S], MOVED_SHAKE) >= MOVED_MIN else STILL


def in_step(levels):
  """Whether the phone is being walked with right now. False too when it did not answer."""
  return sum(WALK_SHAKE <= level < NO_DATA for level in (levels or [])[:STEPS_S]) >= STEPS_MIN


def channel_request(transaction=1):
  body = b"\x35\x11\x1c" + SERVICE.bytes + struct.pack(">H", SDP_ANSWER - 64) + b"\x35\x03\x09\x00\x04" + b"\0"
  return struct.pack(">BHH", 6, transaction, len(body)) + body


def channel_of(answer):
  """The RFCOMM channel in a service search answer, or None when the app does not offer the service."""
  mark = b"\x19\x00\x03\x08"
  at = answer.find(mark)
  if answer[:1] != b"\x07" or at < 0 or len(answer) <= at + len(mark):
    return None
  channel = answer[at + len(mark)]
  return channel if 1 <= channel <= 30 else None


async def find_channel(address):
  loop = asyncio.get_running_loop()
  with socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP) as link:
    link.setblocking(False)
    link.setsockopt(*BT_SECURITY, struct.pack("BB", 4, 0))
    await loop.sock_connect(link, (address, SDP_PSM))
    await loop.sock_sendall(link, channel_request())
    return channel_of(await loop.sock_recv(link, SDP_ANSWER))


async def receive(link, kind):
  """The bytes of one answer, or None when the phone hung up or said something else. The next answer stays in the link."""
  answer = b""
  while len(answer) < 2 or len(answer) < 2 + answer[1]:
    part = await asyncio.get_running_loop().sock_recv(link, 2 + (answer[1] if len(answer) > 1 else 0) - len(answer))
    if not part:
      return None
    answer += part
  return list(answer[2:2 + answer[1]]) if answer[0] == kind else None


async def _ask(address):
  channel = await find_channel(address)
  if channel is None:
    return None
  loop = asyncio.get_running_loop()
  with socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM) as link:
    link.setblocking(False)
    link.setsockopt(*BT_SECURITY, struct.pack("BB", 3, 0))   # encrypted with the bonded key; RFCOMM allows no higher
    await loop.sock_connect(link, (address, channel))
    await loop.sock_sendall(link, bytes([VERSION]))
    answer = Answer(await receive(link, VERSION) or [])
    if answer:
      with suppress(OSError, TimeoutError):   # an app before v88 hangs up here
        await loop.sock_sendall(link, bytes([WAVE]))
        answer.wave = await asyncio.wait_for(receive(link, WAVE), WAVE_TIMEOUT_S) or ()
        answer.rhythm = rhythm(answer.wave)
  return answer


async def ask(address, timeout=ASK_TIMEOUT_S):
  """Shake levels of the last seconds, none when no answer came in time, or None when the phone has no app to ask."""
  try:
    return await asyncio.wait_for(_ask(address), timeout)
  except (OSError, TimeoutError):
    return []
