"""A press of an outside door handle on the locked car, passed on to the phone proximity lock."""
import asyncio
import json
import os
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import b1_remote as b1

HANDLE, LOCK = 0x0C66E0AF, 0x0C414040
LOCKED, OPENED = "00017b07", "0000c106"   # 2026-12-22/23: locked by us, driver's door opened by the car with its key near


def frame(ident, data, **change):
  return NS(**{**dict(address=ident, data=bytes.fromhex(data), extended=True, remote=False, seq=0, board_ms=0), **change})


@pytest.fixture
def car(tmp_path):
  remote = b1.Remote(lambda s: None, NS(post=None), None, tmp_path)
  clock = NS(mono=50.0)
  remote.handle = b1.Handle(str(tmp_path / "b1-handle.json"), lambda: clock.mono)

  def hear(*frames, after=0.05, snapshot=False):
    clock.mono += after
    remote.frames([frame(i, d) for i, d in frames], snapshot)
    try:
      with open(remote.handle.path) as f:
        return json.load(f)
    except OSError:
      return None
  return NS(remote=remote, clock=clock, hear=hear)


@pytest.mark.parametrize("side", ["01", "02", "08", "10"])
def test_press_on_the_locked_car(car, side):
  assert car.hear((LOCK, LOCKED)) is None
  # 2026-12-22 18:21:42: pressed for 0.13 s, so both edges may arrive together
  assert car.hear((HANDLE, side), (HANDLE, "00")) == {"mono": car.clock.mono, "opened": False}
  first = car.clock.mono
  assert car.hear((HANDLE, "00"))["mono"] == first
  assert car.hear((HANDLE, side))["mono"] == car.clock.mono > first


def test_holding_the_button_is_one_press_and_a_missed_release_does_not_block_the_next(car):
  car.hear((LOCK, LOCKED))
  first = car.hear((HANDLE, "01"))["mono"]
  assert car.hear((HANDLE, "01"), after=0.5)["mono"] == first
  assert car.hear((HANDLE, "01"), after=b1.HANDLE_AGAIN_S + 0.1)["mono"] == car.clock.mono


@pytest.mark.parametrize("before", [((LOCK, "0000fb07"),), ()])
def test_press_on_an_open_or_unknown_car_is_not_passed_on(car, before):
  car.hear(*before)
  assert car.hear((HANDLE, "01"), (LOCK, LOCKED)) is None   # with the key near, this press locks the car


def test_remembered_values_are_not_a_press(car):
  car.hear((LOCK, LOCKED))
  assert car.hear((HANDLE, "01"), snapshot=True) is None


def test_car_that_opened_by_itself(car):
  car.hear((LOCK, LOCKED))
  at = car.hear((HANDLE, "01"))["mono"]
  assert car.hear((LOCK, OPENED), after=0.4) == {"mono": at, "opened": True}
  car.hear((HANDLE, "00"), (LOCK, LOCKED))
  assert car.hear((HANDLE, "01"), (LOCK, OPENED)) == {"mono": car.clock.mono, "opened": True}


def test_opening_much_later_is_not_because_of_the_press(car):
  car.hear((LOCK, LOCKED))
  at = car.hear((HANDLE, "01"))["mono"]
  assert car.hear((LOCK, OPENED), after=b1.HANDLE_OPENS_S + 1) == {"mono": at, "opened": False}


def test_an_old_press_is_gone_when_the_program_starts_again(car):
  car.hear((LOCK, LOCKED))
  assert car.hear((HANDLE, "01"))
  b1.Handle(car.remote.handle.path)
  assert not os.path.exists(car.remote.handle.path)


def test_file_that_cannot_be_written_does_not_stop_the_status(car):
  car.remote.handle.path = "/nonexistent/x"
  car.hear((LOCK, LOCKED), (HANDLE, "01"))
  assert car.remote.locked() is True and asyncio.iscoroutinefunction(car.remote.watch)
