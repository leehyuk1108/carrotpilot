"""Traverse with a comma pedal (traverse_pedal.py): CarParams, CarState gas, the standstill tap through the real controller
and CAN codec, and the compiled panda hooks. No vehicle I/O."""
# ruff: noqa: INP001
import ctypes

import numpy as np
import pytest

from opendbc.car import Bus, crc8_pedal, create_gas_interceptor_command, gen_empty_fingerprint, structs
from opendbc.car.gm.fingerprints import FINGERPRINTS
from opendbc.car.gm.manual_auto_hold import manual_hold_supported
from opendbc.car.gm.traverse_pedal import GAS_PRESSED_THRESHOLD, PEDAL_MAX_AGE_NS, TAP_COUNTS_PER_STEP, TAP_DEFAULT, \
  TAP_ENGAGE_WAIT_FRAMES, TAP_MAX, TAP_MAX_ABOVE_REST, TAP_MAX_COMMANDS, TAP_MAX_NANOS, TAP_MAX_SPEED, \
  TAP_REQUEST_MIN_ACCEL, TAP_START_COUNTS, TAP_WEAK_COMMANDS, TAP_WEAK_MIN_ACCEL, TraversePedalTap, \
  create_traverse_pedal_command, pedal_healthy, supports_traverse_pedal, tap_command, tap_strength
from opendbc.car.gm.values import AccState, CAR, DBC, GMSafetyFlags
from opendbc.car.gm.tests.test_display_speed import MemoryParams, controller_state, runtime  # noqa: F401

TRAVERSE = CAR.CHEVROLET_TRAVERSE
PEDAL_MSG = 0x201
# the re-tuned pedal at rest (2026-12-13): APP D on channel 2 ~566 counts, E ~283, the panda's track average ~425
REST_D = 566
REST_AVG = 425
TAP_D = REST_D + TAP_START_COUNTS + round(TAP_DEFAULT * TAP_COUNTS_PER_STEP)  # 733


def fingerprint(pedal, real=True):
  fp = gen_empty_fingerprint()
  if real:
    fp[0] = dict(FINGERPRINTS[TRAVERSE][0])
  if pedal:
    fp[0][PEDAL_MSG] = 6
  return fp


def traverse_cp(runtime, pedal=True, alpha=True, real=True):
  return runtime.interface.CarInterface.get_params(TRAVERSE, fingerprint(pedal, real), [], alpha, True, False)


# --- CarParams


@pytest.mark.parametrize("real", [True, False])
@pytest.mark.parametrize("alpha", [True, False])
def test_car_params_change_only_with_the_pedal_on_openpilot_long(runtime, alpha, real):
  without, with_pedal = traverse_cp(runtime, False, alpha, real), traverse_cp(runtime, True, alpha, real)
  before, after = without.to_dict(), with_pedal.to_dict()
  if not alpha:
    assert before == after  # the stock ACC leaves the pedal alone
    assert not with_pedal.enableGasInterceptorDEPRECATED and not supports_traverse_pedal(with_pedal)
    return
  assert with_pedal.enableGasInterceptorDEPRECATED and not without.enableGasInterceptorDEPRECATED
  assert (without.startAccel, with_pedal.startAccel) == (2.0, 1.0)
  required = (GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG | GMSafetyFlags.HW_SDGM | GMSafetyFlags.MANUAL_AUTO_HOLD)
  assert without.safetyConfigs[0].safetyParam & required == required
  assert with_pedal.safetyConfigs[0].safetyParam == without.safetyConfigs[0].safetyParam | GMSafetyFlags.GAS_INTERCEPTOR
  assert supports_traverse_pedal(with_pedal) and not supports_traverse_pedal(without)
  assert manual_hold_supported(with_pedal) and manual_hold_supported(without)
  for key in ("enableGasInterceptorDEPRECATED", "startAccel", "safetyConfigs"):
    before.pop(key)
    after.pop(key)
  assert before == after  # stop/start speeds, autoResumeSng, networkLocation, pcmCruise, tuning: all the Traverse's own


# --- CarState


def traverse_gas_pressed(runtime, raw1, raw2, states=None):
  cp = traverse_cp(runtime)
  ci = runtime.interface.CarInterface.__new__(runtime.interface.CarInterface)
  ci.CS = runtime.state.CarState(cp)
  ci.can_parsers = ci.CS.get_can_parsers(cp)
  ci.v_ego_cluster_seen = False
  ci.CS.update(ci.can_parsers)  # first access registers GAS_SENSOR
  packer = runtime.CANPacker(DBC[TRAVERSE][Bus.pt])
  (scale1, offset1), (scale2, offset2) = runtime.state.INTERCEPTOR_GAS_SCALE
  ret = None
  for tick in range(5):
    frame = packer.make_can_msg("GAS_SENSOR", 0, {"INTERCEPTOR_GAS": raw1 * scale1 + offset1,
                                                  "INTERCEPTOR_GAS2": raw2 * scale2 + offset2})
    ret = ci.update([(1_000_000_000 + tick * 10_000_000, [frame])])
  if states is not None:
    states.append(ci.CS)
  return bool(ret.gasPressed)


@pytest.mark.parametrize("raw1,raw2", [(283, 566), (295, 595), (425, 425), (480, 480), (481, 480), (481, 481), (320, 640),
                                       (321, 641), (260, 700), (960, 0), (962, 1), (550, 550)])
def test_gas_pressed_is_the_pandas_decision(runtime, raw1, raw2):
  """The panda's (track1 + track2) // 2 > 480 on the same frame: the re-tuned pedal resting at 283/566 (average ~425,
  at most 445 measured) is no press, and host and panda see the same edges."""
  assert GAS_PRESSED_THRESHOLD == 480
  assert traverse_gas_pressed(runtime, raw1, raw2) == ((raw1 + raw2) // 2 > GAS_PRESSED_THRESHOLD)


@pytest.mark.parametrize("raw1,raw2,depth", [(283, 566, -56 / 55), (480, 480, 0), (535, 535, 1)])
def test_the_depth_of_the_pedal_for_the_gas_taps(runtime, raw1, raw2, depth):
  states = []
  traverse_gas_pressed(runtime, raw1, raw2, states)
  assert states[0].gas_pedal_sample == (1_040_000_000, pytest.approx(depth))  # when the last of its frames came




def traverse_interface(runtime):
  cp = traverse_cp(runtime)
  ci = runtime.interface.CarInterface.__new__(runtime.interface.CarInterface)
  ci.CS = runtime.state.CarState(cp)
  ci.can_parsers = ci.CS.get_can_parsers(cp)
  ci.v_ego_cluster_seen = False
  ci.CS.update(ci.can_parsers)
  return ci, runtime.CANPacker(DBC[TRAVERSE][Bus.pt])


def sensor_frame(runtime, packer, raw=REST_AVG, state=0):
  (scale1, offset1), (scale2, offset2) = runtime.state.INTERCEPTOR_GAS_SCALE
  return packer.make_can_msg("GAS_SENSOR", 0, {"INTERCEPTOR_GAS": raw * scale1 + offset1,
                                               "INTERCEPTOR_GAS2": raw * scale2 + offset2, "STATE": state})


def pedal_ok(ci, now):
  return pedal_healthy(ci.CS.traverse_pedal_state, ci.CS.traverse_pedal_ts_nanos, now)


def test_pedal_ok_needs_a_fresh_full_sensor_frame_without_a_fault(runtime):
  ci, packer = traverse_interface(runtime)
  t = 1_000_000_000
  for tick in range(5):
    ci.update([(t + tick * 10_000_000, [sensor_frame(runtime, packer)])])
  assert pedal_ok(ci, t + 40_000_000)
  ci.update([(t + 50_000_000, [sensor_frame(runtime, packer, state=5)])])  # FAULT_TIMEOUT
  assert not pedal_ok(ci, t + 50_000_000)
  addr, dat, bus = sensor_frame(runtime, packer)
  ci.update([(t + 60_000_000, [(addr, dat[:4], bus)])])  # a short frame has no STATE: it would read as 0 (Codex R2)
  assert ci.CS.traverse_pedal_state == -1 and not pedal_ok(ci, t + 60_000_000)
  last = t + 70_000_000
  ci.update([(last, [sensor_frame(runtime, packer)])])
  assert pedal_ok(ci, last)
  # judged at command time: no CAN event at all since then (the parser's clock stands still) still ages it (Codex R2)
  assert pedal_ok(ci, last + PEDAL_MAX_AGE_NS)
  assert not pedal_ok(ci, last + PEDAL_MAX_AGE_NS + 1)


def pedal_frame(runtime, packer, e, d, state=0):
  (scale1, offset1), (scale2, offset2) = runtime.state.INTERCEPTOR_GAS_SCALE
  return packer.make_can_msg("GAS_SENSOR", 0, {"INTERCEPTOR_GAS": e * scale1 + offset1,
                                               "INTERCEPTOR_GAS2": d * scale2 + offset2, "STATE": state})


def test_carstate_learns_the_resting_d_only_with_the_foot_off(runtime):
  """The tap presses from the pedal's own resting APP D (channel 2), learned from healthy foot-off frames only."""
  ci, packer = traverse_interface(runtime)
  ci.CS.traverse_pedal_rest_d = None
  t = 1_000_000_000
  ci.update([(t, [pedal_frame(runtime, packer, 283, 566)])])
  assert ci.CS.traverse_pedal_rest_d == 566  # the first healthy frame
  for tick in range(1, 200):
    ci.update([(t + tick * 10_000_000, [pedal_frame(runtime, packer, 290, 580)])])
  assert ci.CS.traverse_pedal_rest_d == pytest.approx(580, abs=0.5)  # follows the pedal at rest within 2 s
  rest = ci.CS.traverse_pedal_rest_d
  for i, (e, d, state) in enumerate([(321, 641, 0), (400, 800, 0), (283, 566, 5), (283, 566, 1)]):  # foot, faults
    ci.update([(t + (300 + i) * 10_000_000, [pedal_frame(runtime, packer, e, d, state)])])
    assert ci.CS.traverse_pedal_rest_d == rest
  addr, dat, bus = pedal_frame(runtime, packer, 200, 400)
  ci.update([(t + 400 * 10_000_000, [(addr, dat[:4], bus)])])  # a short frame
  assert ci.CS.traverse_pedal_rest_d == rest


@pytest.mark.parametrize("rest,strength,e,d", [
  (566, TAP_DEFAULT, 366, 733), (566, TAP_MAX, 503, 1006), (566.4, 2, 314, 629), (640, TAP_MAX, 540, 1080),
  (700, TAP_MAX, 550, 1100), (566, 0, 0, 0), (566, -3, 0, 0), (None, TAP_DEFAULT, 0, 0)])
def test_tap_command_lifts_d_over_rest_with_e_half(rest, strength, e, d):
  """D about 6.5 counts per AcceleratorPedal2 step past the 50 where the ECM starts to see it, E = D / 2 as the
  pedal's own passthrough makes it (no APP D/E disagreement), at most 450 over rest and never past the panda's 1100."""
  assert tap_command(rest, strength) == (e, d)
  assert TAP_START_COUNTS + round(TAP_MAX * TAP_COUNTS_PER_STEP) <= TAP_MAX_ABOVE_REST


def test_traverse_pedal_command_bytes(runtime):
  addr, dat, bus = create_traverse_pedal_command(366, 733, 5)
  assert (addr, bus) == (0x200, 0)
  assert dat[:5] == bytes([0x01, 0x6E, 0x02, 0xDD, 0x85]) and dat[5] == crc8_pedal(dat[:5])
  packer = runtime.CANPacker(DBC[TRAVERSE][Bus.pt])
  for idx in range(16):
    assert create_traverse_pedal_command(0, 0, idx) == create_gas_interceptor_command(packer, 0, idx)  # the same release


@pytest.mark.parametrize("state,ts,now,ok", [
  (0, 1_000, 1_000, True), (0, 1_000, 1_000 + PEDAL_MAX_AGE_NS, True), (0, 1_000, 1_001 + PEDAL_MAX_AGE_NS, False),
  (0, 0, 100, False), (0, 2_000, 1_000, False), (1, 1_000, 1_000, False), (5, 1_000, 1_000, False),
  (-1, 1_000, 1_000, False),
])
def test_pedal_healthy(state, ts, now, ok):
  assert pedal_healthy(state, ts, now) == ok


# --- the tap itself


def cc(long_active=True, state="starting", accel=1.0):
  control = structs.CarControl(enabled=long_active, longActive=long_active)
  control.actuators.longControlState = state
  control.actuators.accel = accel
  return control.as_reader()


def cs(pcm=AccState.STANDSTILL, v=0., gas=False, brake=False, standstill=None, pedal_ok=True, pedal_age=0,
       rest_d=float(REST_D)):
  state = controller_state()
  state.out = structs.CarState(vEgo=v, gasPressed=gas, brakePressed=brake,
                               standstill=abs(v) < 0.01 if standstill is None else standstill)
  state.out.cruiseState.enabled = True
  state.pcm_acc_status = pcm
  state.traverse_pedal_state = 0 if pedal_ok else 5
  state.pedal_age = pedal_age  # run_controller stamps the last GAS_SENSOR frame this long before each command
  state.traverse_pedal_ts_nanos = 0
  state.traverse_pedal_rest_d = rest_d
  return state


PRESS = TAP_DEFAULT


def press(tap, control=None, state=None, stopping=False, manual_hold=False, start_guard=False, pedal_ok=True, now=0):
  control, state = control or cc(), state or cs()
  tap.observe(control, state)
  return tap.update(control, state, stopping, manual_hold, start_guard, pedal_ok, now)


def stopped_engaged(tap=None):
  """A tap that has driven engaged and then stopped: the stop gets its tap."""
  tap = tap or TraversePedalTap()
  tap.strength = TAP_DEFAULT
  assert press(tap, cc(state="pid"), cs(pcm=AccState.ACTIVE, v=5.)) == 0.
  assert press(tap, cc(state="stopping"), cs(pcm=AccState.ACTIVE, v=0.3)) == 0.
  assert press(tap, cc(state="stopping"), cs()) == 0.
  return tap


def test_tap_presses_for_one_second_per_engaged_stop():
  tap = stopped_engaged()
  presses = [press(tap) for _ in range(TAP_MAX_COMMANDS + 10)]
  assert presses == [PRESS] * TAP_MAX_COMMANDS + [0.] * 10
  stopped_engaged(tap)  # driven and stopped again: a new second
  assert press(tap) == PRESS


def test_no_tap_until_the_setting_is_read():
  tap = TraversePedalTap()
  assert tap.strength == 0  # off until the controller has read TraversePedalTap
  assert all(press(tap) == 0. for _ in range(TAP_ENGAGE_WAIT_FRAMES + 10))


def test_engaged_at_a_standstill_taps_once_the_ecm_has_settled():
  """0000034e 14:25:19 (2026-12-25): RES while standing, the lead left 34 s later and the car only crept."""
  tap = TraversePedalTap()
  tap.strength = TAP_DEFAULT
  assert press(tap, cc(long_active=False), cs(pcm=AccState.OFF)) == 0.
  assert press(tap, cc(state="stopping"), cs(pcm=AccState.OFF)) == 0.  # the ECM follows a moment later
  assert [press(tap) for _ in range(TAP_ENGAGE_WAIT_FRAMES - 1)] == [0.] * (TAP_ENGAGE_WAIT_FRAMES - 1)
  assert [press(tap) for _ in range(TAP_MAX_COMMANDS + 5)] == [PRESS] * TAP_MAX_COMMANDS + [0.] * 5  # still 1 s at most


def test_the_wait_after_engaging_starts_over_with_each_engagement():
  tap = stopped_engaged()
  for _ in range(3):
    assert press(tap, cc(long_active=False)) == 0.
    assert [press(tap) for _ in range(TAP_ENGAGE_WAIT_FRAMES - 1)] == [0.] * (TAP_ENGAGE_WAIT_FRAMES - 1)
  assert press(tap) == PRESS


def test_no_tap_while_the_start_creeps_or_waits_for_the_plan():
  """creep_start.py's creep asks for 0, a waiting start (longcontrol.py START_PLAN_MIN_ACCEL) for the plan: the tap stays
  for the gas that follows."""
  for accel in (-1.1, -0.1, 0., TAP_WEAK_MIN_ACCEL - 0.001):
    for state in ("starting", "pid"):
      tap = stopped_engaged()
      assert [press(tap, cc(state=state, accel=accel), cs(v=0.4)) for _ in range(100)] == [0.] * 100
      assert press(tap, cc(state=state, accel=0.3), cs(v=0.4)) == PRESS


def test_a_weak_request_taps_after_a_second():
  """Codex review 2026-12-25 R9: pid stayed at 0.23 behind a lead that drove off, and the ECM ignored that gas for 5 s."""
  tap = stopped_engaged()
  weak = cc(state="pid", accel=TAP_REQUEST_MIN_ACCEL - 0.02)
  assert [press(tap, weak, cs(v=0.75)) for _ in range(TAP_WEAK_COMMANDS - 1)] == [0.] * (TAP_WEAK_COMMANDS - 1)
  assert press(tap, cc(state="pid", accel=0.), cs(v=0.75)) == 0.  # a dip costs one
  assert [press(tap, weak, cs(v=0.75)) for _ in range(2)] == [0., PRESS]
  assert press(tap, cc(state="stopping", accel=-0.3), cs(v=0.75)) == 0.  # a stop starts it over
  assert [press(tap, weak, cs(v=0.75)) for _ in range(TAP_WEAK_COMMANDS)] == [0.] * (TAP_WEAK_COMMANDS - 1) + [PRESS]


def test_engaging_again_at_the_same_stop_shares_the_second():
  """Codex review 2026-12-25 R2: each engagement had its own 25 commands, 50 at one stop."""
  tap = stopped_engaged()
  now = pressed = 0
  for n in range(6 * 300):  # on for 3 s, off for 0.2 s
    now += 40_000_000
    pressed += press(tap, cc(long_active=n % 80 < 75), now=now) > 0
  assert pressed == TAP_MAX_COMMANDS
  assert press(tap, cc(long_active=False), cs(pcm=AccState.OFF, v=3.), now=now) == 0.  # the driver drives on and stops
  assert press(tap, cc(long_active=False), cs(pcm=AccState.OFF), now=now) == 0.
  assert sum(press(tap, now=now + n * 40_000_000) > 0 for n in range(300)) == TAP_MAX_COMMANDS


def test_slow_commands_share_the_second_over_engagements_too():
  tap = stopped_engaged()
  now, held, down = 0, 0, False
  for n in range(400):  # 48 ms commands, on for 0.53 s of pressing at a time (Codex review N5: 1.056 s in all)
    now += 48_000_000
    held += 48_000_000 * down  # a press stays until the next command
    down = press(tap, cc(long_active=n % 130 < 111 if n > 110 else n < 11), now=now) > 0
  assert 0.9e9 < held <= TAP_MAX_NANOS + 48_000_000


def test_no_tap_without_a_stop():
  """Codex review 2026-12-25 R10: the ECM fell into its standstill at 0.7 m/s and pid's gas pressed the pedal."""
  tap = TraversePedalTap()
  tap.strength = TAP_DEFAULT
  for v in (4., 2., 0.7):
    assert press(tap, cc(state="pid", accel=0.4), cs(pcm=AccState.ACTIVE, v=v)) == 0.
  assert [press(tap, cc(state="pid", accel=0.4), cs(v=0.7)) for _ in range(200)] == [0.] * 200


@pytest.mark.parametrize("state", ["starting", "pid"])
@pytest.mark.parametrize("v", [-0.2, 0., 0.2, 0.75, 1.4, TAP_MAX_SPEED])
def test_the_tap_comes_with_the_gas_on_turning_wheels(state, v):
  """The driver's own presses woke the ECM at 2.7 and 5.1 km/h (0000034e, 2026-12-25)."""
  tap = stopped_engaged()
  assert press(tap, cc(state=state, accel=0.3), cs(v=v)) == PRESS
  assert press(tap, cc(state=state, accel=0.4), cs(pcm=AccState.ACTIVE, v=v)) == 0.  # awake
  assert [press(tap, cc(state=state, accel=0.5), cs(v=v)) for _ in range(5)] == [0.] * 5  # and done for this stop


def test_a_creep_faster_than_moved_speed_keeps_its_own_tap():
  tap = stopped_engaged()
  assert [press(tap, cc(accel=0.), cs(v=v)) for v in (0.2, 0.6, 1.2)] == [0.] * 3
  assert [press(tap, cc(state="pid", accel=0.4), cs(v=1.2)) for _ in range(TAP_MAX_COMMANDS + 5)] == \
    [PRESS] * TAP_MAX_COMMANDS + [0.] * 5  # one second, though the car moves


def test_a_second_start_at_the_same_stop_shares_the_tap():
  tap = stopped_engaged()
  assert [press(tap) for _ in range(10)] == [PRESS] * 10
  assert press(tap, cc(state="stopping")) == 0.  # the planner stopped again before moving
  assert [press(tap) for _ in range(TAP_MAX_COMMANDS)] == [PRESS] * (TAP_MAX_COMMANDS - 10) + [0.] * 10


def test_the_stop_ends_once_the_ecm_leaves_its_standstill():
  tap = stopped_engaged()
  assert [press(tap) for _ in range(3)] == [PRESS] * 3
  assert press(tap, state=cs(pcm=AccState.ACTIVE)) == 0.
  assert all(press(tap) == 0. for _ in range(10))  # 4 -> 1 -> 4 without moving: no second tap


def test_the_stop_ends_when_the_ecm_wakes_while_creeping():
  """The ECM leaving its standstill ends the stop even while the car creeps below MOVED_SPEED (Codex review R2)."""
  tap = stopped_engaged()
  assert press(tap) == PRESS
  assert press(tap, state=cs(pcm=AccState.ACTIVE, v=0.2)) == 0.
  assert all(press(tap) == 0. for _ in range(10))  # stopped again, the ECM back in 4: no second tap


@pytest.mark.parametrize("request_", [-0.2, 0., 0.1])
def test_a_press_ends_with_the_request(request_):
  """Codex review Q1: the weak commands counted down one by one, and two more presses replaced a brake of -0.2."""
  tap = stopped_engaged()
  assert [press(tap, cc(state="pid", accel=0.18), cs(v=0.75)) for _ in range(TAP_WEAK_COMMANDS + 3)][-3:] == [PRESS] * 3
  assert press(tap, cc(state="pid", accel=request_), cs(v=0.75)) == 0


def test_real_controller_keeps_the_brake_after_weak_requests(runtime, settings):
  _, runs = run_controller(runtime, traverse_cp(runtime), DRIVE_AND_STOP + [
    (4 * (TAP_WEAK_COMMANDS + 3), control("pid", 0.18), cs(v=0.75)), (4 * 6, control("pid", -0.4), cs(v=0.75))])
  assert sum(tapped(r) for r in runs[2]) > 0
  assert all(released(r) for r in runs[3]) and runs[3][-1]["brake"] > 0


def test_the_budget_counts_only_the_time_it_pressed():
  """Codex review P6: one press, 1.24 s without, and the second it had was gone."""
  tap = stopped_engaged()
  assert press(tap, now=0) == PRESS
  assert not any(press(tap, starting(0.), now=40_000_000 * n) for n in range(1, 32))
  assert sum(press(tap, now=40_000_000 * n) > 0 for n in range(32, 90)) == TAP_MAX_COMMANDS - 1


@pytest.mark.parametrize("low", [0.14, 0.05])
def test_a_weak_request_with_dips_is_a_request(low):
  """Codex review P5: pid at 0.23 with 50 ms of 0.14 in every 0.8 s, and no tap in 5 s."""
  tap = stopped_engaged()
  weak = [low if n % 20 == 19 else 0.23 for n in range(125)]
  assert sum(press(tap, control("pid", a), now=40_000_000 * n) > 0 for n, a in enumerate(weak)) == TAP_MAX_COMMANDS


@pytest.mark.parametrize("v, frames, taps", [(0.45, 200, True), (0.1, 300, False), (0.02, 500, False)])
def test_a_slow_move_is_a_new_stop_too(v, frames, taps):
  """Codex review N6: 0.9 m at 0.45 m/s and a stop, and the next start had no tap left."""
  tap = stopped_engaged()
  assert press(tap) == PRESS
  for _ in range(frames):
    tap.observe(cc(state="pid"), cs(pcm=AccState.ACTIVE, v=v))
  tap.observe(cc(state="stopping"), cs())
  assert (press(tap) == PRESS) == taps


@pytest.mark.parametrize("between", [dict(control=cc(long_active=False)), dict(state=cs(pcm=AccState.ACTIVE))])
def test_a_single_frame_between_commands_is_seen(between):
  tap = stopped_engaged()
  assert press(tap) == PRESS
  tap.observe(between.get("control", cc()), between.get("state", cs()))  # a controller frame without a command
  assert all(press(tap) == 0. for _ in range(10))


@pytest.mark.parametrize("period_ms", [40, 48, 80])
def test_the_tap_never_presses_past_one_second(period_ms):
  """Slow commands: the budget is also 1 s from the first press, not only 25 commands (Codex review R2)."""
  tap = stopped_engaged()
  presses = [(n * period_ms, press(tap, now=n * period_ms * 1_000_000)) for n in range(40)]
  pressed = [t for t, p in presses if p > 0.]
  assert pressed[0] == 0 and max(pressed) < TAP_MAX_NANOS / 1e6
  assert len(pressed) == min(TAP_MAX_COMMANDS, -(-1000 // period_ms))


def test_disengaging_starts_the_wait_over():
  tap = stopped_engaged()
  assert press(tap, cc(long_active=False)) == 0.
  assert all(press(tap) == 0. for _ in range(10))  # re-engaged at the same stop: not at once


@pytest.mark.parametrize("blocked", [
  dict(control=cc(state="pid", accel=0.2)), dict(control=cc(state="stopping")), dict(control=cc(state="off")),
  dict(state=cs(pcm=AccState.ACTIVE)), dict(state=cs(pcm=AccState.STANDBY)), dict(state=cs(pcm=AccState.FAULTED)),
  dict(state=cs(pcm=AccState.OFF)),
  dict(state=cs(gas=True)), dict(state=cs(brake=True)),
  dict(state=cs(v=TAP_MAX_SPEED + 0.1)), dict(state=cs(v=-TAP_MAX_SPEED - 0.1)),
  dict(stopping=True), dict(manual_hold=True), dict(start_guard=True), dict(pedal_ok=False),
])
def test_tap_never_presses_when_blocked(blocked):
  tap = stopped_engaged()
  assert press(tap, **blocked) == 0.
  # a blocked command neither spends nor ends the stop's tap
  assert tap.commands == 0
  assert press(tap) == PRESS


def test_strength_zero_turns_it_off():
  tap = stopped_engaged()
  tap.strength = 0
  assert all(press(tap) == 0. for _ in range(10))


@pytest.mark.parametrize("stored,current,strength", [
  (None, 0, 0), (None, 24, 24), ("x", 0, 0), ("x", 30, 30), (float("inf"), 18, 18),
  (-5, 18, 0), (0, 18, 0), (24, 0, 24), (TAP_MAX, 0, TAP_MAX), (255, 0, TAP_MAX), ("30", 0, 30),
])
def test_tap_strength_reads_the_setting(stored, current, strength):
  assert tap_strength(stored, current) == strength


def test_setting_is_registered_with_default_18():
  from pathlib import Path
  import json
  root = Path(__file__).resolve().parents[5]
  keys = (root / "openpilot/common/params_keys.h").read_text()
  assert '{"TraversePedalTap", {PERSISTENT, INT, "18"}},' in keys
  settings = {p["name"]: p for p in json.loads((root / "openpilot/selfdrive/carrot_settings.json").read_text())["params"]}
  entry = settings["TraversePedalTap"]
  assert (entry["min"], entry["max"], entry["default"]) == (0, TAP_MAX, TAP_DEFAULT)
  assert "gm" not in entry["hidden_brands"]


# --- the real controller and CAN codec


@pytest.fixture
def settings(runtime, monkeypatch):
  """Every Params() the controller and AutoResume make reads these (TraversePedalTap at its default); the plan asks to go."""
  import opendbc.car.gm.auto_resume as auto_resume
  values = {"TraversePedalTap": TAP_DEFAULT}

  class SettingParams(MemoryParams):
    def __init__(self, *args):
      super().__init__(*args)
      self.values.update(values)

  monkeypatch.setattr(runtime.controller, "Params", SettingParams)
  monkeypatch.setattr(auto_resume, "Params", SettingParams)
  read = auto_resume.GMAutoResume._update_lead

  def with_a_plan(self):
    read(self)
    self.plan_accel = 0.5
  monkeypatch.setattr(auto_resume.GMAutoResume, "_update_lead", with_a_plan)
  return values


def decode(runtime, now, sends, parser):
  """One 25 Hz command: the pedal frame (None if not sent), its GAS_COMMAND in carstate units (None when released), any
  press byte, ENABLE, COUNTER_PEDAL, the 0x2CB gas and the 0x315 brake."""
  pedal = [dat for addr, dat, bus in sends if addr == 0x200]
  gas = [(addr, dat, bus) for addr, dat, bus in sends if addr == 0x2CB]
  parser.update([(now, gas)])
  brakes = [dat for addr, dat, bus in sends if addr == 0x315]
  assert all(bus == 2 for addr, dat, bus in sends if addr == 0x315)
  assert all(bus == 0 for addr, dat, bus in sends if addr == 0x200)
  brake = (-int.from_bytes(brakes[0][:2], "big")) & 0xFFF if brakes else None
  record = dict(frame=pedal[0] if pedal else None, e=None, d=None, pressed=False, enable=0, counter=None,
                regen=parser.vl["ASCMGasRegenCmd"]["GasRegenCmd"], brake=brake)
  if pedal:
    dat = pedal[0]
    assert len(dat) == 6 and dat[5] == crc8_pedal(dat[:5])
    record.update(e=int.from_bytes(dat[:2], "big"), d=int.from_bytes(dat[2:4], "big"), pressed=any(dat[:4]),
                  enable=dat[4] >> 7, counter=dat[4] & 0xF)
  return record


def step(controller, control, state, now):
  """One controller frame at now, with the last GAS_SENSOR frame state.pedal_age before it."""
  state.traverse_pedal_ts_nanos = now - state.pedal_age
  return controller.update(control, state, now)


def run_controller(runtime, cp, steps, setup=None):
  """steps: (frames, CarControl reader, CarState) runs; returns the decoded 25 Hz commands of each run."""
  controller = runtime.controller.CarController(DBC[TRAVERSE], cp)
  if setup is not None:
    setup(controller)
  parser = runtime.CANParser(DBC[TRAVERSE][Bus.pt], [("ASCMGasRegenCmd", float("nan"))], 0)
  runs, frame = [], 0
  for frames, control, state in steps:
    records = []
    for _ in range(frames):
      now = 1_000_000_000 + frame * 10_000_000
      _, sends = step(controller, control, state, now)
      if any(addr == 0x2CB for addr, _, _ in sends):
        records.append(decode(runtime, now, sends, parser))
      frame += 1
    runs.append(records)
  return controller, runs


def control(state, accel, long_active=True):
  c = structs.CarControl(enabled=long_active, longActive=long_active)
  c.actuators.longControlState = state
  c.actuators.accel = accel
  return c.as_reader()


def starting(accel=1.0):
  return control("starting", accel)


DRIVE_AND_STOP = [(40, control("pid", 0.5), cs(pcm=AccState.ACTIVE, v=5.)), (40, control("stopping", -0.5), cs())]


def tapped(record):
  """The tap at the default strength: APP D 167 counts over the resting 566 and E = D / 2, as a real press makes."""
  return record["d"] == TAP_D and record["e"] == TAP_D // 2 and record["enable"] == 1


def released(record):
  return record["frame"] is not None and not record["pressed"] and record["enable"] == 0


def test_real_controller_taps_out_of_the_ecm_standstill(runtime, settings):
  cp = traverse_cp(runtime)
  controller, (drive, stop, start) = run_controller(runtime, cp, DRIVE_AND_STOP + [(4 * (TAP_MAX_COMMANDS + 8), starting(), cs())])
  assert all(released(r) for r in drive + stop)  # the pedal is commanded on every longitudinal command, released
  taps = start[:TAP_MAX_COMMANDS]
  assert all(tapped(r) and r["regen"] == controller.params.INACTIVE_REGEN and r["brake"] == 0 for r in taps)
  after = start[TAP_MAX_COMMANDS:]
  assert all(released(r) for r in after)  # 1 s and no more
  assert all(r["regen"] > 0 for r in after)  # the start's own gas again


def test_real_controller_stops_tapping_once_the_ecm_is_active(runtime, settings):
  cp = traverse_cp(runtime)
  _, runs = run_controller(runtime, cp, DRIVE_AND_STOP + [(4 * 5, starting(), cs()), (4 * 10, starting(), cs(pcm=AccState.ACTIVE)),
                                                          (4 * 10, starting(), cs())])
  assert all(tapped(r) for r in runs[2])
  assert all(released(r) and r["regen"] > 0 for r in runs[3])
  assert all(released(r) for r in runs[4])  # the ECM back in its standstill without moving: no second tap


def test_real_controller_taps_once_per_engaged_stop(runtime, settings):
  cp = traverse_cp(runtime)
  _, runs = run_controller(runtime, cp, [(4 * 30, starting(), cs())] + DRIVE_AND_STOP +
                           [(4 * 10, starting(), cs()), (4 * 5, control("stopping", -0.5), cs()), (4 * 30, starting(), cs())] +
                           DRIVE_AND_STOP + [(4 * 5, starting(), cs())])
  wait = TAP_ENGAGE_WAIT_FRAMES // 4  # engaged at a standstill: the ECM settles for a second, then the tap
  assert all(released(r) for r in runs[0][:wait]) and all(tapped(r) for r in runs[0][wait:]) and len(runs[0]) > wait
  first_stop = runs[3] + runs[4] + runs[5]
  # both starts at that stop share one second of pressing: 10 presses, 0.2 s stopping, 15 more
  assert [sum(tapped(r) for r in run) for run in runs[3:6]] == [10, 0, TAP_MAX_COMMANDS - 10]
  assert all(tapped(r) or released(r) for r in first_stop)
  assert all(tapped(r) for r in runs[8])  # the next engaged stop has its own


@pytest.mark.parametrize("state", [cs(v=TAP_MAX_SPEED + 0.1), cs(pedal_ok=False), cs(pedal_age=PEDAL_MAX_AGE_NS + 1),
                                   cs(gas=True), cs(brake=True), cs(rest_d=None)])
def test_real_controller_never_taps_at_speed_or_without_a_healthy_pedal(runtime, settings, state):
  cp = traverse_cp(runtime)
  _, runs = run_controller(runtime, cp, DRIVE_AND_STOP + [(4 * 10, starting(), state), (4 * 3, starting(), cs())])
  assert all(released(r) for r in runs[2])
  assert all(tapped(r) for r in runs[3])  # still the same stop's tap


def test_real_controller_creeps_without_brake_gas_or_tap_and_then_taps(runtime, settings):
  """creep_start.py: the brake leaves, the car rolls, the gas comes with the tap in pid."""
  cp = traverse_cp(runtime)
  _, runs = run_controller(runtime, cp, DRIVE_AND_STOP + [
    (4 * 20, starting(0.), cs()), (4 * 10, control("pid", 0.), cs(v=0.6)), (4 * 4, control("pid", 0.35), cs(v=0.7)),
    (4 * 4, control("pid", 0.5), cs(pcm=AccState.ACTIVE, v=0.8))])
  assert all(released(r) and r["brake"] == 0 and r["regen"] == 0 for r in runs[2] + runs[3])
  assert all(tapped(r) and r["brake"] == 0 for r in runs[4])
  assert all(released(r) and r["regen"] > 0 for r in runs[5])


def test_real_controller_sees_the_ecm_wake_between_commands(runtime, settings):
  """One controller frame of the ECM out of its standstill between two commands ends the stop (Codex review R2)."""
  cp = traverse_cp(runtime)
  _, runs = run_controller(runtime, cp, DRIVE_AND_STOP + [(4 * 3 + 1, starting(), cs()), (1, starting(), cs(pcm=AccState.ACTIVE)),
                                                          (4 * 10, starting(), cs())])
  assert runs[3] == []  # that frame carried no command
  assert sum(tapped(r) for r in runs[2]) == 4
  assert all(released(r) for r in runs[4])


def test_real_controller_setting_zero_turns_it_off(runtime, settings):
  settings["TraversePedalTap"] = 0
  cp = traverse_cp(runtime)
  _, runs = run_controller(runtime, cp, DRIVE_AND_STOP + [(4 * 30, starting(), cs())])
  assert all(released(r) for r in runs[2])


def test_pedal_counter_steps_by_one_through_its_four_bits(runtime, settings):
  cp = traverse_cp(runtime)
  _, runs = run_controller(runtime, cp, DRIVE_AND_STOP + [(4 * 30, starting(), cs())])
  counters = [r["counter"] for run in runs for r in run]
  assert len(counters) > 40 and 15 in counters
  assert all((b - a) % 16 == 1 for a, b in zip(counters, counters[1:], strict=False))


def auto_engage(values):
  def setup(controller):
    controller.auto_resume.params_.values.update(values)
  return setup


def test_auto_resume_gas_pulse_never_rides_the_pedal(runtime, settings):
  """AutoEngage 2's AccelForce pulse pushes 0x2CB to 1346 at a start; with the pedal the start is the tap and then the
  controller's own gas (Codex review 2026-12-13 R1)."""
  settings.update(AutoEngage=2, AccelForce=1346)
  steps = DRIVE_AND_STOP + [(4 * (TAP_MAX_COMMANDS + 20), starting(), cs())]
  plain = run_controller(runtime, traverse_cp(runtime, pedal=False), steps)[1][2]
  assert any(r["regen"] == 1346 for r in plain)  # the scenario does fire the pulse without a pedal
  controller, runs = run_controller(runtime, traverse_cp(runtime), steps)
  assert all(tapped(r) and r["regen"] == controller.params.INACTIVE_REGEN for r in runs[2][:TAP_MAX_COMMANDS])
  settings.update(AutoEngage=0)
  _, without_pulse = run_controller(runtime, traverse_cp(runtime), steps)
  assert [r["regen"] for r in runs[2]] == [r["regen"] for r in without_pulse[2]]  # the pulse changes nothing


@pytest.mark.parametrize("plan, taps", [(-0.1, 0), (-0.01, 0), (0., TAP_MAX_COMMANDS), (0.12, TAP_MAX_COMMANDS)])
def test_real_controller_never_taps_against_a_plan_that_slows_down(runtime, settings, monkeypatch, plan, taps):
  """Codex review 2026-12-25 N2: pid's speed error made a gas request of it."""
  import opendbc.car.gm.auto_resume as auto_resume
  monkeypatch.setattr(auto_resume.GMAutoResume, "_update_lead", lambda self: setattr(self, "plan_accel", plan))
  _, runs = run_controller(runtime, traverse_cp(runtime), DRIVE_AND_STOP + [(4 * 40, control("pid", 0.4), cs(v=0.6))])
  assert sum(tapped(r) for r in runs[2]) == taps


def test_real_controller_never_taps_against_a_plan_that_stops(runtime, settings, monkeypatch):
  """Codex review 2026-12-25 S1: pid holds a stop for a few frames before stopping takes it."""
  import opendbc.car.gm.auto_resume as auto_resume
  monkeypatch.setattr(auto_resume.GMAutoResume, "_update_lead", lambda self: (setattr(self, "plan_accel", 0.2), setattr(self, "plan_stops", True)))
  _, runs = run_controller(runtime, traverse_cp(runtime), DRIVE_AND_STOP + [(4 * 40, control("pid", 0.5), cs(v=0.1))])
  assert all(released(r) for r in runs[2])


def test_real_controller_does_not_tap_for_the_float32_of_a_tenth(runtime, settings):
  """Codex review N1: LongControl waits for a plan over 0.1, and 25 commands of a Float32 0.1 pressed the pedal."""
  _, runs = run_controller(runtime, traverse_cp(runtime), DRIVE_AND_STOP + [(4 * 80, control("starting", float(np.float32(0.1))), cs())])
  assert all(released(r) for r in runs[2])


def test_real_controller_reads_the_newest_start_guard(runtime, settings, monkeypatch):
  """A red-light start guard that arrives in this command holds this command's tap (Codex review 2026-12-13 R1)."""
  import opendbc.car.gm.auto_resume as auto_resume
  guard = {"hold": False}

  reads = []

  def update_lead(self):
    reads.append(guard["hold"])
    self.start_guard_hold = guard["hold"]
    self.plan_accel = 0.5
  monkeypatch.setattr(auto_resume.GMAutoResume, "_update_lead", update_lead)

  cp = traverse_cp(runtime)
  controller = runtime.controller.CarController(DBC[TRAVERSE], cp)
  frame = 0

  def command(state, control_):
    nonlocal frame
    pedal = []
    while not pedal:
      _, sends = step(controller, control_, state, 1_000_000_000 + frame * 10_000_000)
      pedal = [dat for addr, dat, _ in sends if addr == 0x200]
      frame += 1
    return pedal[0]

  for _ in range(10):
    command(cs(pcm=AccState.ACTIVE, v=5.), control("pid", 0.5))
  for _ in range(10):
    command(cs(), control("stopping", -0.5))
  guard["hold"] = True  # arrives just before the first starting command
  held = command(cs(), starting())
  assert not any(held[:4]) and held[4] >> 7 == 0
  guard["hold"] = False
  assert command(cs(), starting())[4] >> 7 == 1
  # one plan reading per command: the tap and AutoResume never decide on two different start guards (Codex review R2)
  assert len(reads) == 22


# Everything but a start from the ECM's standstill after an engaged stop: driving, braking, stopping, a start with the ECM
# already active, a start with the driver's foot, a stopped car disengaged
UNTAPPED = [
  (40, control("pid", 0.8), cs(pcm=AccState.ACTIVE, v=12.)),
  (40, control("pid", -1.5), cs(pcm=AccState.ACTIVE, v=8.)),
  (40, control("stopping", -0.6), cs(pcm=AccState.ACTIVE, v=0.4, standstill=False)),
  (40, control("stopping", -0.6), cs(pcm=AccState.STANDSTILL)),
  (40, control("starting", 1.0), cs(pcm=AccState.ACTIVE)),
  (40, control("starting", 1.0), cs(gas=True)),
  (40, control("off", 0., long_active=False), cs(pcm=AccState.STANDBY)),
]


def test_real_controller_is_the_traverses_without_a_tap(runtime, settings):
  """With the pedal fitted and no tap due, every frame but the pedal's own 0x200 is what the Traverse sends without one."""
  with_pedal, without = traverse_cp(runtime), traverse_cp(runtime, pedal=False)
  pedal_controller = runtime.controller.CarController(DBC[TRAVERSE], with_pedal)
  plain_controller = runtime.controller.CarController(DBC[TRAVERSE], without)
  frame = 0
  for frames, c, state in UNTAPPED:
    for _ in range(frames):
      now = 1_000_000_000 + frame * 10_000_000
      pedal_out, pedal_sends = step(pedal_controller, c, state, now)
      plain_out, plain_sends = step(plain_controller, c, state, now)
      assert pedal_out.to_dict() == plain_out.to_dict()
      assert [m for m in pedal_sends if m[0] != 0x200] == plain_sends
      assert all(not any(dat[:4]) and dat[4] >> 7 == 0 for addr, dat, _ in pedal_sends if addr == 0x200)  # released
      frame += 1


def test_host_manual_hold_needs_a_fresh_healthy_pedal_sensor(runtime, monkeypatch):
  """With the pedal, the host hold ends as the panda's does: GAS_SENSOR older than 0.5 s or reporting a fault
  (Codex review R2)."""
  from time import monotonic_ns
  monkeypatch.setattr(MemoryParams, "put_int", MemoryParams.put_int_nonblocking, raising=False)
  cp = traverse_cp(runtime)
  (scale1, offset1), (scale2, offset2) = runtime.state.INTERCEPTOR_GAS_SCALE

  def armed():
    ci = runtime.interface.CarInterface(cp)
    ci.CS.update(ci.can_parsers)
    packer = runtime.CANPacker(DBC[TRAVERSE][Bus.pt])
    drive = next(k for k, v in ci.CS.shifter_values.items() if v == "D")
    values = {"ECMPRDNL2": {"PRNDL2": drive}, "ECMEngineStatus": {"BrakePressed": 1},
              "ECMAcceleratorPos": {"BrakePedalPos": 80}, "BCMDoorBeltStatus": {"LeftSeatBelt": 1},
              "GAS_SENSOR": {"INTERCEPTOR_GAS": REST_AVG * scale1 + offset1, "INTERCEPTOR_GAS2": REST_AVG * scale2 + offset2, "STATE": 0}}

    def update():
      now = monotonic_ns()
      ci.update([(now, [packer.make_can_msg(msg.name, parser.bus, values.get(msg.name, {}))
                        for parser in ci.can_parsers.values() for msg in parser.message_states.values()])])
      ci.apply(structs.CarControl().as_reader(), now)
      return now
    for _ in range(5):
      update()
    assert ci.CS.out.brakeHoldActive
    return ci, values, update

  ci, values, update = armed()
  values["GAS_SENSOR"]["STATE"] = 5
  update()
  assert not ci.CS.out.brakeHoldActive

  ci, values, update = armed()
  now = update()
  ci.can_parsers[Bus.pt].ts_nanos["GAS_SENSOR"]["STATE"] = now - 500_000_001  # only the pedal's sensor went quiet
  ci.apply(structs.CarControl().as_reader(), now)
  assert not ci.CS.out.brakeHoldActive


# --- compiled panda hooks


SDGM_LONG = int(GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG | GMSafetyFlags.HW_SDGM)
PEDAL_FLAGS = SDGM_LONG | int(GMSafetyFlags.MANUAL_AUTO_HOLD | GMSafetyFlags.GAS_INTERCEPTOR)


@pytest.fixture(scope="module")
def native(tmp_path_factory):
  from opendbc.safety.tests.test_gm_sdgm import native_safety
  lib = native_safety.__wrapped__(tmp_path_factory)
  lib.set_timer.argtypes = [ctypes.c_uint32]
  lib.safety_config_valid.restype = ctypes.c_bool
  return lib


@pytest.fixture
def safety(native):
  assert native.set_safety_hooks(structs.CarParams.SafetyModel.gm, PEDAL_FLAGS) == 0
  native.init_tests()
  return native


def rx(lib, addr, data):
  return lib.gm_test_frame(0, addr, 0, data, len(data))


def tx(lib, addr, data, bus=0):
  return bool(lib.gm_test_frame(1, addr, bus, data, len(data)))


def pedal_sensor(raw, state=0):
  return raw.to_bytes(2, "big") * 2 + bytes([state << 4, 0])


def pedal_command(gas):
  return bytes([0, gas, 0, gas, 0x80, 0])


RELEASE = bytes(6)  # what create_gas_interceptor_command sends for 0 (counter and checksum aside)


def feed(lib, pedal=True, accel_pos=True, gas_raw=REST_AVG, brake=False, cruise=1, ecm_gas=0):
  frames = [(0x184, bytes(8)), (0x34A, bytes(5)), (0x1E1, bytes(7)),
            (0x1C4, bytes([0, cruise << 5, 0, 0, 0, ecm_gas, 0, 0])),
            (0xC9, bytes([0, 0, 0, 0x20, 0, int(brake), 0, 0]))]
  if accel_pos:
    frames.append((0xBE, bytes(6)))
  if pedal:
    frames.append((PEDAL_MSG, pedal_sensor(gas_raw)))
  for addr, data in frames:
    assert rx(lib, addr, data)


def run_seconds(lib, seconds, start=0., **inputs):
  """Feeds every input at 10 Hz from `start` s and runs the 1 Hz safety tick, as the firmware does."""
  for step in range(int(seconds * 10)):
    lib.set_timer(int((1. + start) * 1e6) + step * 100_000)
    feed(lib, **inputs)
    if step % 10 == 9:
      lib.safety_tick_current_safety_config()


def test_panda_keeps_control_without_the_ev_regen_paddle(safety):
  """The Traverse never sends 0xBD: the pedal checks used to wait for it and dropped control every tick."""
  safety.set_controls_allowed(True)
  run_seconds(safety, 3)
  assert safety.safety_config_valid()
  assert safety.get_controls_allowed()


def test_panda_drops_control_when_the_pedal_goes_quiet(safety):
  safety.set_controls_allowed(True)
  run_seconds(safety, 1)
  safety.set_controls_allowed(True)
  run_seconds(safety, 3, start=1., pedal=False)
  assert not safety.safety_config_valid()
  assert not safety.get_controls_allowed()


def test_panda_still_waits_for_its_usual_messages(safety):
  safety.set_controls_allowed(True)
  run_seconds(safety, 3, accel_pos=False)
  assert not safety.get_controls_allowed()


def test_other_pedal_setups_keep_the_regen_paddle_check(native):
  """Camera long with a pedal off the SDGM keeps the old checks (0xBD included), so nothing else changes."""
  assert native.set_safety_hooks(structs.CarParams.SafetyModel.gm, int(GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG |
                                                                       GMSafetyFlags.GAS_INTERCEPTOR)) == 0
  native.init_tests()
  native.set_controls_allowed(True)
  run_seconds(native, 3)
  assert not native.get_controls_allowed()


def test_panda_pedal_command_needs_control_and_no_brake(safety):
  run_seconds(safety, 1)
  assert tx(safety, 0x200, RELEASE)  # a released pedal is always allowed
  assert not tx(safety, 0x200, pedal_command(18))
  safety.set_controls_allowed(True)
  assert tx(safety, 0x200, pedal_command(18))
  feed(safety, brake=True)
  assert not tx(safety, 0x200, pedal_command(18))
  assert tx(safety, 0x200, RELEASE)


def test_panda_takes_the_traverse_tap_up_to_its_ceiling(safety):
  run_seconds(safety, 1)
  safety.set_controls_allowed(True)
  for e, d in [(366, 733), (503, 1006), (550, 1100)]:
    assert tx(safety, 0x200, create_traverse_pedal_command(e, d, 0)[1])
  for e, d in [(550, 1101), (551, 1100), (0, 1101), (551, 0), (2047, 4095)]:
    assert not tx(safety, 0x200, create_traverse_pedal_command(e, d, 0)[1] if d else bytes([e >> 8, e & 255, 0, 0, 0x80, 0]))
  assert tx(safety, 0x200, RELEASE)


@pytest.mark.parametrize("frame", [bytes([0, 0, 0, 18, 0x80, 0]), bytes([0, 0, 1, 0, 0, 0]), bytes([0, 0, 0, 0, 0x80, 0]),
                                   bytes([0, 18, 0, 0, 0, 0]), bytes([1, 0, 0, 0, 0, 0])])
def test_panda_any_press_needs_control(safety, frame):
  """Either channel or the enable bit is a press; the shared check reads only the first channel (Codex review R1)."""
  run_seconds(safety, 1)
  assert not tx(safety, 0x200, frame)
  safety.set_controls_allowed(True)
  assert tx(safety, 0x200, frame)


def test_panda_pedal_press_needs_a_fresh_pedal_sensor(safety):
  run_seconds(safety, 1)  # the last pedal frame at 1.9 s
  safety.set_controls_allowed(True)
  safety.set_timer(2_150_000)
  assert tx(safety, 0x200, pedal_command(18))
  safety.set_timer(2_160_000)  # the sensor quiet for more than 0.25 s, well before its RX check gives up
  assert not tx(safety, 0x200, pedal_command(18))
  assert tx(safety, 0x200, RELEASE)
  assert rx(safety, PEDAL_MSG, pedal_sensor(REST_AVG))
  assert tx(safety, 0x200, pedal_command(18))


def test_panda_pedal_press_ends_at_a_fault_or_short_sensor_frame(safety):
  """A sensor frame reporting a fault, or too short to carry STATE, ends the pedal's trust at once (Codex review R2)."""
  run_seconds(safety, 1)
  safety.set_controls_allowed(True)
  assert tx(safety, 0x200, pedal_command(18))
  rx(safety, PEDAL_MSG, pedal_sensor(REST_AVG, state=5))
  assert not tx(safety, 0x200, pedal_command(18))
  assert tx(safety, 0x200, RELEASE)
  assert rx(safety, PEDAL_MSG, pedal_sensor(REST_AVG))
  assert tx(safety, 0x200, pedal_command(18))
  rx(safety, PEDAL_MSG, pedal_sensor(REST_AVG)[:4])
  assert not tx(safety, 0x200, pedal_command(18))
  assert rx(safety, PEDAL_MSG, pedal_sensor(REST_AVG))
  assert tx(safety, 0x200, pedal_command(18))


def test_panda_refuses_pedal_frames_without_a_pedal(native):
  assert native.set_safety_hooks(structs.CarParams.SafetyModel.gm, SDGM_LONG | int(GMSafetyFlags.MANUAL_AUTO_HOLD)) == 0
  native.init_tests()
  native.set_controls_allowed(True)
  assert not tx(native, 0x200, RELEASE)
  assert not tx(native, 0x200, pedal_command(18))


def test_panda_reads_the_drivers_gas_from_the_pedal(safety):
  run_seconds(safety, 1)
  safety.set_controls_allowed(True)
  feed(safety, ecm_gas=40)  # the ECM sees the pedal's own press: not the driver
  assert safety.get_controls_allowed()
  assert tx(safety, 0x200, pedal_command(18))
  feed(safety, gas_raw=480)
  assert safety.get_controls_allowed()
  feed(safety, gas_raw=481)  # the driver's foot on the pedal's sensor (the Traverse's 480, not the usual 550)
  assert not safety.get_controls_allowed()


def brake_command(value=400):
  raw = (-value) & 0xFFF
  return bytes([0xA0 | raw >> 8, raw & 255, 0, 0, 0])


def hold_inputs(lib, gas_raw=REST_AVG, pedal=True):
  frames = [(0x34A, bytes(5)), (0xC9, bytes([0, 0, 0, 0x20, 0, 1, 0, 0])), (0x1C4, bytes(8)), (0xBE, bytes([0, 80, 0, 0, 0, 0]))]
  if pedal:
    frames.append((PEDAL_MSG, pedal_sensor(gas_raw)))
  for addr, data in frames:
    assert rx(lib, addr, data)


def test_panda_manual_hold_works_with_the_pedal(safety):
  assert not tx(safety, 0x315, brake_command(), bus=2)
  for _ in range(3):
    hold_inputs(safety)
  assert tx(safety, 0x315, brake_command(), bus=2)
  hold_inputs(safety, gas_raw=600)  # the driver's foot on the pedal ends the hold
  assert not tx(safety, 0x315, brake_command(), bus=2)


def test_panda_manual_hold_ends_at_a_pedal_fault(safety):
  for _ in range(3):
    hold_inputs(safety)
  assert tx(safety, 0x315, brake_command(), bus=2)
  rx(safety, PEDAL_MSG, pedal_sensor(REST_AVG, state=5))
  assert not tx(safety, 0x315, brake_command(), bus=2)


def test_panda_manual_hold_needs_a_fresh_pedal_sensor(safety):
  safety.set_timer(1_000_000)
  for _ in range(3):
    hold_inputs(safety)
  assert tx(safety, 0x315, brake_command(), bus=2)
  safety.set_timer(1_600_000)  # the driver's gas went unreported for 0.6 s
  hold_inputs(safety, pedal=False)
  assert not tx(safety, 0x315, brake_command(), bus=2)
