"""The rear parking sensors on the HUD while reversing: b1_remote writes what the board hears, cluster_rear_park reads it."""
import asyncio
import math
import os
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))

import cluster_layout3 as L3
from cluster_live import OpenpilotLiveSource
from cluster_models import HudRearPark, SimulatorInput
from cluster_rear_park import REAR_PARK_MAX_AGE_S, REAR_PARK_PATH, REAR_PARK_READ_S, RearParkReader, decode_rear_park
from cluster_simulator import ClusterSimulator
from openpilot.selfdrive.carrot import b1_remote as b1

WRITES = b1.REAR   # the real path: conftest.py moves it aside during a test
OFF, NOTHING, NEAR = "0fff0000", "1fff0000", "101c2100"   # 2026-12-23 12:40, reversing: before R, in R, 28 cm


def frame(data, ms, ident=0x103A80BB):
  return NS(address=ident, data=bytes.fromhex(data), extended=True, remote=False, seq=0, board_ms=ms)


OTHER = frame("0000", 0, 0x1072C0B9)


class Clock:
  mono = 50.0

  def __call__(self):
    return self.mono


@pytest.fixture
def link(tmp_path):
  c = Clock()
  path = str(tmp_path / "b1-rear.json")
  writer, reader = b1.RearPark(path, c), RearParkReader(path, c)

  def step(frames, snapshot=False, after=0.1):
    c.mono += after
    writer.take(frames, snapshot)
    if os.path.exists(path):
      st = os.stat(path)
      os.utime(path, ns=(st.st_atime_ns, int(c.mono * 1e9)))   # a new mtime even within one tick
    return reader.read()
  return NS(clock=c, writer=writer, reader=reader, step=step)


def test_both_sides_use_the_same_file():
  assert REAR_PARK_PATH == WRITES


@pytest.mark.parametrize("data, want", [
  ("109c4000", HudRearPark(1.56, (0, 4, 0, 0))), ("10633004", HudRearPark(0.99, (0, 3, 4, 0))),
  (NEAR, HudRearPark(0.28, (1, 2, 0, 0))), (NOTHING, HudRearPark(None, (0, 0, 0, 0))), (OFF, None), ("10", None), ("", None)])
def test_the_values_of_the_drive(data, want):
  assert decode_rear_park(bytes.fromhex(data)) == want


def test_a_still_distance_stays_only_while_the_board_keeps_talking(link):
  assert link.step([frame(NEAR, 1000)]).distance_m == 0.28
  for _ in range(40):
    assert link.step([OTHER]).distance_m == 0.28   # the sensors only send changes
  link.clock.mono += REAR_PARK_MAX_AGE_S + 0.4
  assert link.reader.read() is None                # board gone: no frozen number


def test_what_the_board_remembered_fills_in_but_never_goes_back(link):
  assert link.step([frame(NOTHING, 900)], snapshot=True) == HudRearPark(None, (0, 0, 0, 0))
  assert link.step([frame("109c4000", 5000)]).distance_m == 1.56
  assert link.step([frame(NOTHING, 5050)], snapshot=True).distance_m == 1.56   # read before the live one arrived
  assert link.step([frame(NEAR, 7000)], snapshot=True).distance_m == 0.28      # a frame lost on the way


def test_a_new_link_starts_empty(link):
  link.step([frame(NEAR, 9000)])
  link.writer.clear()
  assert link.step([OTHER]) is None
  assert link.step([frame(NOTHING, 40)], snapshot=True).distance_m is None     # the board started again: its clock too


def test_broken_file_is_no_reading(tmp_path):
  p = tmp_path / "f"
  c = Clock()
  r = RearParkReader(str(p), c)
  for text in ("", "[]", "{}", '{"mono": 50, "data": "zz"}', '{"mono": null, "data": "101c2100"}'):
    p.write_text(text)
    c.mono += REAR_PARK_READ_S
    r.mtime_ns = None
    assert r.read() is None


# --- b1_remote: the live stream only in R ---------------------------------------------------------------------------
class Board:
  state = "connected"

  def __init__(self):
    self.sent = []

  async def send(self, op, body=b""):
    self.sent.append((op, body[0] if body else None))


def remote(tmp_path, phone=True):
  r = b1.Remote(lambda s: None, NS(post=lambda *a: 200), lambda: None, tmp_path, phone=lambda: phone)
  r.attach(Board())
  r.status(NS(uptime=100, rate=100))
  r.set_onroad(True)
  return r


async def watch(r, turns):
  n = [0]

  async def sleep(s):
    n[0] += 1
    if n[0] > turns:
      raise asyncio.CancelledError
  r.sleep = sleep
  with pytest.raises(asyncio.CancelledError):
    await r.watch()


@pytest.mark.parametrize("phone", [True, False])
def test_the_stream_runs_in_reverse_and_stops_after(tmp_path, monkeypatch, phone):
  monkeypatch.setattr(b1, "lamps_state", lambda: None)
  r = remote(tmp_path, phone)

  async def drive():
    await watch(r, 2)
    r.board.sent.clear()
    for _ in range(5):
      await r.follow_reverse(True)
    await watch(r, 3)
    streams = [b for op, b in r.board.sent if op == b1.STREAM]
    assert streams == [1] and r.streaming is True
    r.frames([frame(NEAR, 1000)], False)
    assert os.path.exists(r.rear.path)
    await r.follow_reverse(False)
    assert not os.path.exists(r.rear.path)
    await watch(r, 2)
    assert [b for op, b in r.board.sent if op == b1.STREAM] == [1, 0]
  asyncio.run(drive())


def test_a_lost_link_drops_the_distance_and_asks_again(tmp_path):
  r = remote(tmp_path)

  async def drive():
    await r.follow_reverse(True)
    r.frames([frame(NEAR, 1000)], False)
    r.lost()
    assert not os.path.exists(r.rear.path)
    r.frames([OTHER], False)
    assert not os.path.exists(r.rear.path)
    await r.follow_reverse(True)
    assert r.board.sent == [(b1.STREAM, 1), (b1.STREAM, 1)]
  asyncio.run(drive())


def test_nothing_is_written_out_of_reverse(tmp_path):
  r = remote(tmp_path)
  r.frames([frame(NEAR, 1000)], False)
  assert not os.path.exists(r.rear.path)


# --- the HUD ---------------------------------------------------------------------------------------------------------
def state(**changes):
  from dataclasses import replace
  return replace(ClusterSimulator().update(SimulatorInput(), 0.05), **changes)


@pytest.mark.parametrize("brand, gear, shown", [("gm", "reverse", True), ("gm", "park", False), ("gm", "drive", False),
                                               ("hyundai", "reverse", False)])
def test_only_in_reverse_on_a_gm(brand, gear, shown):
  rear = HudRearPark(0.28, (1, 2, 0, 0))
  source = object.__new__(OpenpilotLiveSource)
  source.parser, source.sm = NS(car_brand=brand), {"carState": NS(gearShifter=gear)}
  source.__dict__["_rear_park_reader"] = NS(read=lambda: rear)
  assert (source._with_rear_park(state()).rear_park is rear) is shown
  assert source._with_rear_park(state(rear_park=rear)).rear_park is (rear if shown else None)


def test_it_fades_in_and_out_and_keeps_the_last_reading_meanwhile():
  anim, rear = L3.Layout3Animator(), HudRearPark(0.5, (3, 2, 0, 0))
  assert anim.update(state(), 0.0).rear is None
  for i in range(1, 6):
    v = anim.update(state(rear_park=rear), i * 0.05)
  assert v.rear is rear and v.rear_alpha == 1.0
  v = anim.update(state(), 0.35)
  assert v.rear is rear and 0.0 < v.rear_alpha < 1.0
  v = anim.update(state(), 0.6)
  assert v.rear is None and v.rear_alpha == 0.0


def test_zones_1_and_2_light_the_right_and_the_centre():
  # 2026-12-23 13:03 the car sent this while its own cluster showed the centre and the right
  parts = L3.rear_sectors(decode_rear_park(bytes.fromhex("101b1100")))
  assert [p[2] for p in parts] == [0, 0, 1, 1]
  left_of = [math.cos(math.radians((a + b) / 2)) for a, b, _ in parts]
  assert left_of == sorted(left_of) and left_of[0] < 0 < left_of[-1], "left to right on the screen"
  assert parts[0][0] == L3.REAR_FROM and parts[-1][1] == L3.REAR_TO
  assert all(a[1] > b[0] for a, b in zip(parts, parts[1:], strict=False)), "a gap between zones"
  assert not any(p[2] for p in L3.rear_sectors(HudRearPark()))


def test_the_number():
  assert L3.rear_text(HudRearPark(1.56)) == ("156", "cm") and L3.rear_text(HudRearPark(0.28)) == ("28", "cm")
  assert L3.rear_text(HudRearPark(0.254), False) == ("10", "in") and L3.rear_text(HudRearPark()) is None


def test_the_rings_stay_on_the_panel_and_under_the_car():
  bottom = L3.REAR_CY + L3.REAR_RINGS[-1][1] + L3.REAR_RING_W
  assert bottom < L3.PANEL_H and L3.REAR_CY + L3.REAR_RINGS[0][1] - L3.REAR_RING_W > 372   # the ego's wheels
  assert len(L3.REAR_RINGS) == len(L3.REAR_COLORS) == 4
