"""Bolt No-ACC: the first inactive LKA command goes out at the active rate when steering turns off (user request
2026-12-25). Real GM CarController on a simulated bus: the camera's counter at 10 Hz and our command echoed back."""
import itertools

import pytest

from opendbc.car import structs
from opendbc.car.gm.values import CAR, DBC
from opendbc.car.gm.tests.test_display_speed import MemoryParams, runtime, build_cp, controller_state  # noqa: F401
from opendbc.car.gm.tests.test_traverse_steering_timing import violations_at_any_phase

START_NS = 1_000_000_000
FRAME_MS = 10
OFF_FRAMES = range(300, 320)   # every phase of the 100 ms camera period, twice


def lka_commands(runtime, monkeypatch, candidate, off_frame, cam_counter, prompt=None, on_again=None, torque=0.3, echo_ms=6, frames=420):
  """[(ms, active, torque, counter)] of every 0x180 sent; steering is on until off_frame. The bus
  echoes a command echo_ms after it is sent, read in the next frame."""
  monkeypatch.setattr(runtime.controller, "Params", MemoryParams)
  controller = runtime.controller.CarController(DBC[candidate], build_cp(runtime, candidate, alpha=False))
  if prompt is not None:
    controller.prompt_steer_off = prompt
  state = controller_state()
  sent, echo_frame = [], None
  for frame in range(frames):
    active = 50 <= frame < off_frame or (on_again is not None and frame >= on_again)
    cc = structs.CarControl(enabled=True, latActive=active)
    cc.actuators.torque = torque if active else 0.
    state.cam_lka_steering_cmd_counter = (cam_counter + frame // 10) % 4
    state.loopback_lka_steering_cmd_updated = echo_frame == frame
    if echo_frame == frame:
      state.loopback_lka_steering_cmd_ts_nanos = START_NS + ((frame - 1) * FRAME_MS + echo_ms) * 1_000_000
    _, sends = controller.update(cc.as_reader(), state, START_NS + frame * FRAME_MS * 1_000_000)
    for addr, data, _bus in sends:
      if addr == 0x180:
        raw = ((data[0] & 0x7) << 8) | data[1]
        sent.append((frame * FRAME_MS, bool(data[0] & 0x8), raw - 2048 if raw & 0x400 else raw, (data[0] >> 4) & 0x3))
        echo_frame = frame + 1
  return sent


def off_gap(sent):
  gaps = [(b[0] - a[0], a, b) for a, b in itertools.pairwise(sent) if a[1] and not b[1]]
  assert len(gaps) == 1
  return gaps[0]


def all_runs(runtime, monkeypatch, candidate, **kwargs):
  return [lka_commands(runtime, monkeypatch, candidate, off, cam, **kwargs) for off in OFF_FRAMES for cam in range(4)]


@pytest.mark.parametrize("echo_ms", [1, 6, 9])   # with a fast echo only the 3-frame step keeps commands 30 ms apart
def test_bolt_no_acc_sends_the_first_inactive_command_without_a_gap(runtime, monkeypatch, echo_ms):
  for sent in all_runs(runtime, monkeypatch, CAR.CHEVROLET_BOLT_CC, echo_ms=echo_ms):
    gap, last_on, first_off = off_gap(sent)
    assert last_on[2] != 0             # steering was applying torque
    assert gap == 30 and first_off[2] == 0


def test_the_gap_is_up_to_100_ms_without_it(runtime, monkeypatch):
  gaps = {off_gap(sent)[0] for sent in all_runs(runtime, monkeypatch, CAR.CHEVROLET_BOLT_CC, prompt=False)}
  assert min(gaps) == 30 and max(gaps) == 100


def test_counter_and_spacing_stay_valid_and_the_inactive_rate_returns(runtime, monkeypatch):
  for sent in all_runs(runtime, monkeypatch, CAR.CHEVROLET_BOLT_CC):
    for a, b in itertools.pairwise(sent[2:]):   # the first commands start the counter from the bus
      assert (a[3] + 1) % 4 == b[3]
      assert 30 <= b[0] - a[0] <= 100
    assert [b[0] - a[0] for a, b in itertools.pairwise(sent)][-3:] == [100] * 3


def test_turning_off_from_full_torque_stays_inside_the_panda_limits(runtime, monkeypatch):
  for sent in all_runs(runtime, monkeypatch, CAR.CHEVROLET_BOLT_CC, torque=1.0):
    assert off_gap(sent)[1][2] == 300
    assert violations_at_any_phase([(ms * 1000, torque) for ms, _, torque, _ in sent]) == {}


def test_only_the_first_inactive_command_moves(runtime, monkeypatch):
  # up to the last active command every byte and time is the same: when and how strongly it steers does not change
  for off, cam in itertools.product(OFF_FRAMES, range(4)):
    new = lka_commands(runtime, monkeypatch, CAR.CHEVROLET_BOLT_CC, off, cam)
    old = lka_commands(runtime, monkeypatch, CAR.CHEVROLET_BOLT_CC, off, cam, prompt=False)
    assert [x for x in new if x[0] < off * FRAME_MS] == [x for x in old if x[0] < off * FRAME_MS]
    assert all(not x[1] and x[2] == 0 for x in new if x[0] >= off * FRAME_MS)


@pytest.mark.parametrize("on_after", range(1, 13))
def test_steering_that_returns_at_once_keeps_the_spacing(runtime, monkeypatch, on_after):
  for off in OFF_FRAMES:
    sent = lka_commands(runtime, monkeypatch, CAR.CHEVROLET_BOLT_CC, off, 1, on_again=off + on_after)
    assert all(30 <= b[0] - a[0] <= 100 and (a[3] + 1) % 4 == b[3] for a, b in itertools.pairwise(sent[2:]))
    assert sent[-1][1]


# the Yukon CC has no torque parameters, so no controller can be built for it
@pytest.mark.parametrize("candidate", [c for c in CAR if c not in (CAR.CHEVROLET_BOLT_CC, CAR.GMC_YUKON_CC)])
def test_no_other_gm_car_takes_it(runtime, candidate):
  assert not runtime.controller.CarController(DBC[candidate], build_cp(runtime, candidate, alpha=False)).prompt_steer_off


@pytest.mark.parametrize("candidate", [CAR.CHEVROLET_BOLT_EUV, CAR.CHEVROLET_BOLT_ACC_PEDAL, CAR.CHEVROLET_TRAVERSE])
def test_other_cars_keep_their_timing(runtime, monkeypatch, candidate):
  assert max(off_gap(sent)[0] for sent in all_runs(runtime, monkeypatch, candidate)) == 100
