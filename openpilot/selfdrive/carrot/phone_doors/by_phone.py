"""The doors of a car without the Carrot-B1 board: the registered phone works them, with its own Multipack account.

Everything is decided here as ever; the phone is only told, over the bonded link on which it is asked about walking. So
the account stays on the phone, and it does not matter that a parked comma often has no internet. The phone app (v95)
tries an unlock for 20 s and a lock for five minutes. Once told that its holder is at the car it also locks by itself when
the link is lost while it is walked with, for then nobody can tell it any more.

The phone takes commands only from whoever has the same HLINK key: each one carries a proof made from it and from a number
that the phone has just made up. The other end is PhoneDoors.kt in the phone app.
"""
import asyncio
from contextlib import suppress
import hashlib
import hmac
import os
import socket
import struct
import time

from . import motion, settings

OP = 3
CHECK, UNLOCK, LOCK, WATCH, REST = range(5)
ACCEPTED, DONE, NOT_SENT, UNKNOWN, NO_ACCOUNT, WRONG_KEY = range(1, 7)
# What the monitor makes of the answers. Nothing was sent to the car after any but "done" and "unknown".
STATES = {ACCEPTED: "unknown", DONE: "done", NOT_SENT: "not_sent", UNKNOWN: "unknown", NO_ACCOUNT: "no_account", WRONG_KEY: "wrong_key"}
NO_KEY, NO_APP, UNREACHABLE = "no_key", "no_app", "unreachable"
NONCE = 16
BOARD_KEY = "/data/carrot-b1/key"
HELLO_S = 2.5         # to connect and hear the phone's number
TRIES, PAUSE_S = 3, .5
ANSWER_S = {UNLOCK: 60, LOCK: 15}   # the phone goes on with a lock; whoever comes back meanwhile must not find nobody looking
SHORT_ANSWER_S = 2


def wanted():
  """Whether this car's doors go through the phone: only without the board."""
  return not os.path.isfile(BOARD_KEY)


def key():
  from openpilot.system.wayon_identity import ensure_wayon_identity
  try:
    config = ensure_wayon_identity()
  except Exception:
    return None
  return config["token"] if config else None


def proof(token, nonce, command):
  return hmac.new(token.encode(), b"hlink-doors-1" + nonce + bytes([command]), hashlib.sha256).digest()


def take_step(step):
  """The sensitivity chosen in the phone app. It counts from the next approach on."""
  with suppress(OSError, ValueError):
    if 1 <= step <= len(settings.OPEN) and settings.sensitivity() != step - 1:
      settings.set_sensitivity(step - 1)


async def _once(address, command, token):
  """One of STATES, NO_APP, or UNREACHABLE when the command certainly did not get through."""
  loop, told, state = asyncio.get_running_loop(), False, UNKNOWN
  link = None
  try:
    async with asyncio.timeout(HELLO_S):
      channel = await motion.find_channel(address)
      if channel is None:
        return NO_APP
      link = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
      link.setblocking(False)
      link.setsockopt(*motion.BT_SECURITY, struct.pack("BB", 3, 0))
      await loop.sock_connect(link, (address, channel))
      await loop.sock_sendall(link, bytes([OP]))
      hello = await motion.receive(link, OP)
    if hello is None or len(hello) != NONCE + 1:   # an app before v95 hangs up
      return NO_APP
    take_step(hello[0])
    told = True
    async with asyncio.timeout(ANSWER_S.get(command, SHORT_ANSWER_S)):
      await loop.sock_sendall(link, bytes([command]) + proof(token, bytes(hello[1:]), command))
      while True:
        answer = await motion.receive(link, OP)
        if not answer:
          break
        state = answer[0]
        if state != ACCEPTED:
          break
  except (OSError, TimeoutError):
    if not told:
      return UNREACHABLE
  finally:
    if link is not None:
      link.close()
  return STATES.get(state, "unknown")


async def tell(address, command):
  token = key()
  if token is None:
    return NO_KEY
  for attempt in range(TRIES if command in ANSWER_S else 1):
    if attempt:
      await asyncio.sleep(PAUSE_S)
    state = await _once(address, command, token)
    if state != UNREACHABLE:
      break
  return state


def send(command):
  """From the thread that works the doors. Never sent again once the phone may have it."""
  address = settings.registered()
  return UNREACHABLE if address is None else asyncio.run(tell(address, command))


class Watch:
  """Keeps the phone knowing whether its holder is at the car, so that it locks by itself when it goes out of reach."""
  AGAIN_S, USED_S, TRIES = 5, 5, 4

  def __init__(self, address, tell=tell, clock=time.monotonic):
    self.address, self.tell, self.clock = address, tell, clock
    self.on, self.after, self.used_at, self.left = False, 0, None, 0

  async def _say(self, on):
    if await self.tell(self.address, WATCH if on else REST) == "done":
      self.on = on
      return True
    self.after = self.clock() + self.AGAIN_S
    return False

  def parked(self):
    self.used_at = None

  async def at_the_car(self):
    if not self.on and self.clock() >= self.after:
      return await self._say(True)
    return False

  async def in_use(self):
    """The car is not parked. It wakes for a remote command as well, so not at once."""
    if not self.on:
      return
    now = self.clock()
    if self.used_at is None:
      self.used_at, self.left = now, self.TRIES
    elif now - self.used_at >= self.USED_S and now >= self.after and self.left:
      self.left -= 1
      await self._say(False)
