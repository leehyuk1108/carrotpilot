"""Mirrors that fold when the car is locked from outside and unfold when it is unlocked, switched on and off in the app."""
import asyncio
import json
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import b1_remote as b1

LOCK = 0x0C414040
LOCKED, KEY_LOCKED, AUTO_LOCKED, INSIDE_LOCKED = "00017b07", "00017b05", "00017b06", "00017b00"
OPENED, DRIVER_OPENED = "0000fb07", "0000c106"
OK = {8: ["[tx] FOLD OK req=ack sides=2/2 bcm_ms=12 way=0 rx=9"], 9: ["[tx] UNFOLD OK req=ack sides=2/2 bcm_ms=12 way=0 rx=9"]}


def door(data, ms=0):
  return NS(address=LOCK, data=bytes.fromhex(data), extended=True, remote=False, seq=0, board_ms=ms)


class Cloud:
  def __init__(self):
    self.posts = []

  def post(self, path, body):
    self.posts.append((path.rsplit("/", 1)[1], body))
    return 200


class Board:
  state = "connected"

  def __init__(self, remote, says):
    self.remote, self.says, self.sent, self.firmware = remote, {0x80: ["[tx] ARMED 15s"], **says}, [], "tx20-20261223"

  async def send(self, op, body=b""):
    if op != b1.CAR:
      return
    self.sent.append(body[0])
    said = self.says.get(body[0], [])
    for t in said.pop(0) if said and isinstance(said[0], list) else said:
      self.remote.lost() if t is None else self.remote.reply(op, 0, t)


@pytest.fixture
def make(tmp_path):
  def build(auto=True, onroad=False, says=None, locked=False):
    now = NS(t=1000.0)

    async def nap(s):
      now.t += s
      await asyncio.sleep(0)
    r = b1.Remote(lambda s: r.lines.append(s), Cloud(), None, tmp_path, clock=lambda: now.t, sleep=nap)
    r.lines, r.now = [], now
    r.attach(Board(r, says or OK))
    r.status(NS(uptime=100, rate=100))
    r.set_onroad(onroad)
    r.mirrors.save(auto=auto)
    r.mirrors.door = locked
    return r
  return build


def play(r, *steps):
  """Each step: door frames heard together, or a function. Returns the board commands, without the arming."""
  async def go():
    for step in steps:
      step() if callable(step) else r.frames([door(d) for d in ([step] if isinstance(step, str) else step)], False)
      while r.tasks:
        await asyncio.gather(*r.tasks)
  asyncio.run(go())
  return [c for c in r.board.sent if c != 0x80]


@pytest.mark.parametrize("how", [LOCKED, KEY_LOCKED, AUTO_LOCKED])
@pytest.mark.parametrize("opened", [OPENED, DRIVER_OPENED])
def test_folds_when_locked_and_unfolds_when_opened(make, how, opened):
  assert play(make(), how, opened) == [8, 9]


def test_the_switch_is_off_until_turned_on(tmp_path):
  assert b1.Mirrors(tmp_path / "mirrors.json").auto is False


def test_nothing_moves_with_the_switch_off(make):
  assert play(make(auto=False), LOCKED, OPENED) == []


def test_switched_off_while_folded_still_unfolds_once(make):
  r = make()
  assert play(r, LOCKED, lambda: r.mirrors.save(auto=False), OPENED, LOCKED, OPENED) == [8, 9]


def test_locking_from_inside_or_while_driving_folds_nothing(make):
  assert play(make(), INSIDE_LOCKED) == []
  assert play(make(onroad=True), LOCKED, AUTO_LOCKED) == []


def test_opening_from_inside_unfolds_only_what_this_folded(make):
  assert play(make(locked=True), "0000fb00") == []   # the driver may have folded them with the switch in the car
  assert play(make(), LOCKED, "0000fb00") == [8, 9]


def test_repeated_state_and_an_unknown_first_state_move_nothing(make):
  r = make(locked=True)
  assert play(r, LOCKED, KEY_LOCKED, (LOCKED, LOCKED)) == []   # a waking car announces the state again
  r = make(locked=None)
  assert play(r, LOCKED) == [] and play(r, OPENED) == [9]


@pytest.mark.parametrize("ago,sent", [(3, [8]), (60, [])])
def test_a_lock_learned_late(make, ago, sent):
  r = make()
  assert play(r, lambda: r.frames([door(LOCKED, (100 - ago) * 1000)], True)) == sent


def test_waits_for_the_lamps_of_the_door_command(make):
  busy = ["[tx] FOLD REFUSED cooldown"]
  r = make(says={8: [busy, busy, busy, OK[8]]})
  assert play(r, LOCKED) == [8, 8, 8, 8] and 0.8 < r.now.t - 1000 < 1.5
  r = make(says={8: [busy] * 99})
  play(r, LOCKED)
  assert b1.FOLD_TRY_S <= r.now.t - 1000 < b1.FOLD_TRY_S + 1


def test_opened_again_before_the_mirrors_moved(make):
  r = make(says={8: [["[tx] FOLD REFUSED cooldown"]] * 99, 9: OK[9]})

  async def go():
    r.frames([door(LOCKED)], False)
    for _ in range(12):
      await asyncio.sleep(0)
    r.frames([door(OPENED)], False)
    while r.tasks:
      await asyncio.gather(*r.tasks)
  asyncio.run(go())
  assert r.board.sent[-1] == 9 and not r.mirrors.folded and r.now.t - 1000 < b1.FOLD_TRY_S


def test_an_order_from_the_app_waits_for_the_mirrors(make):
  r = make(says={2: ["[tx] UNLOCK OK req=ack release=ack bcm=yes"], 8: []}, locked=False)

  async def go():
    r.frames([door(LOCKED)], False)
    while 8 not in r.board.sent:
      await asyncio.sleep(0)
    order = asyncio.create_task(r.ordered("DOOR_UNLOCK", "x" * 12))
    for _ in range(20):
      await asyncio.sleep(0.001)
    assert 2 not in r.board.sent
    r.reply(b1.CAR, 0, OK[8][0])
    await order
  asyncio.run(go())
  assert r.board.sent[-1] == 2 and [b["status"] for p, b in r.cloud.posts if p == "ack"][-1] == "done"


@pytest.mark.parametrize("says", [["[tx] FOLD PART req=ack sides=1/2 way=0 rx=9"], ["[tx] FOLD NO_REACTION req=ack sides=0/2 way=0 rx=9"], [None]])
def test_unclear_result_counts_as_folded(make, tmp_path, says):
  r = make(says={8: says, 9: OK[9]})
  assert play(r, LOCKED) == [8]
  assert json.loads((tmp_path / "mirrors.json").read_text()) == {"auto": True, "folded": True}


def test_never_drives_off_folded(make, tmp_path):
  (tmp_path / "mirrors.json").write_text('{"auto": true, "folded": true}')
  r = make(onroad=True, locked=True)
  assert play(r, lambda: r.mirrors.driving(True) and r.begin(r.turn_mirrors())) == [9]
  assert not r.mirrors.driving(True) and not r.mirrors.folded
  r = make(onroad=True, says={9: ["[tx] UNFOLD NO_REACTION req=ack sides=0/2"]})
  r.mirrors.save(folded=True)
  for _ in range(6):
    play(r, lambda: r.mirrors.driving(True) and r.begin(r.turn_mirrors()))
  assert r.board.sent.count(9) == 3
  assert not r.mirrors.driving(False) and r.mirrors.driving(True)   # the next start tries again


def test_watch_unfolds_after_the_ignition(make):
  r = make(onroad=True, locked=True)
  r.mirrors.save(folded=True)

  async def go():
    task = asyncio.create_task(r.watch())
    for _ in range(200):
      await asyncio.sleep(0)
    task.cancel()
  asyncio.run(go())
  assert [c for c in r.board.sent if c != 0x80] == [9]


@pytest.mark.parametrize("command,on", [("LOCK_FOLDING_ON", True), ("LOCK_FOLDING_OFF", False)])
def test_switch_in_the_app(make, tmp_path, command, on):
  r = make(auto=not on)
  r.car.seen[0x414000] = (999.0, bytes.fromhex(OPENED))
  asyncio.run(r.ordered(command, "x" * 12))
  assert [b["status"] for p, b in r.cloud.posts if p == "ack"] == ["running", "done"] and r.board.sent == []   # nothing goes to the car
  assert [b["data"]["details"]["lockFolding"] for p, b in r.cloud.posts if p == "status"] == [{"enabled": on}]
  assert b1.Mirrors(tmp_path / "mirrors.json").auto is on
  import base64
  text = base64.urlsafe_b64encode(json.dumps({"command": command, "id": "x" * 12}).encode()).decode().rstrip("=")
  assert b1.decode(b1.PREFIX + text) == (command, "x" * 12)


def test_the_switch_is_not_for_other_programs_on_the_comma(tmp_path):
  assert not set(b1.FOLDING) & {"DOOR_LOCK", "DOOR_UNLOCK"} and not set(b1.FOLDING) & set(b1.CAR_COMMANDS)


def test_broken_settings_file_is_off(tmp_path):
  for text in ("", "[]", '{"auto": 1}', '{"auto": "yes"}'):
    (tmp_path / "m.json").write_text(text)
    assert b1.Mirrors(tmp_path / "m.json").auto is False
