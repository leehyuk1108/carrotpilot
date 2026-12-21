"""TurnExitDamp (carrot web, default on, 2026-12-21, every GM car): below 40 km/h, while the wheel turns toward centre
or away from the target angle faster than 100 deg/s, the command loses 0.0015 per deg/s above that, against the
turning. Off must be the current computation exactly; on, it must change nothing while turning in toward a target still
ahead, below the rate, from 40 km/h, or with lateral control inactive; read like the Traverse switches (stored true
only, a failed read keeps the last state, 1 s fade); the same on every GM car; other brands never read it."""
import json
import math
import re
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_traverse_error_blend import make
from openpilot.selfdrive.controls.tests.test_traverse_low_speed_smooth import Stand

ROOT = Path(__file__).resolve().parents[3]
K, R0 = lt.TURN_EXIT_DAMP_K, lt.TURN_EXIT_DAMP_RATE


def build(on=False, name="CHEVROLET_TRAVERSE"):
  lc, CP, CI = make(name, True, 0)
  lc.params = Stand(lc.params, {lt.TURN_EXIT_DAMP_PARAM: on})
  on = on is True and lc.turn_exit_car
  lc.turn_exit_on = on
  lc.turn_exit_frames = lt.CURVE_SMOOTH_FADE_FRAMES if on else 0
  lc.turn_exit_share = 1.0 if on else 0.0
  return lc, CP


def unwind(n=300, start=150.0, rate=-300.0, fade=60):
  """A turn let go (start > 0: left): the wheel from start deg toward centre (and past it) at rate deg/s, the request
  fading out over fade updates. Desired lateral accel > 0 is a right turn here (the controller takes -desired_curvature)."""
  return [(start + rate * k * 0.01, rate, -math.copysign(max(0.0, 2.0 * (1 - k / fade)), start)) for k in range(n)]


def run(lc, CP, v_kph, path, values=None, active=True, offset=0.0, pressed=False):
  """Per update: (torque, pid_log.output, p + i + d + f, switch fade, target angle). path: (angle, rate, desired lat
  accel) per update; pressed: one value or one per update."""
  from openpilot.cereal import car, log
  from opendbc.car.vehicle_model import VehicleModel
  VM = VehicleModel(CP.as_reader())
  params = log.LiveParametersData.new_message(angleOffsetDeg=offset)
  v = v_kph / 3.6
  out = []
  for k, (ang, rate, d) in enumerate(path):
    if values is not None:
      lc.params.values[lt.TURN_EXIT_DAMP_PARAM] = values[k]
    model = NS(orientation=NS(x=[0.0] * 33, y=[0.0] * 33), acceleration=NS(y=[d] * 33))
    CS = car.CarState.new_message(vEgo=v, steeringAngleDeg=ang, steeringRateDeg=rate,
                                  steeringPressed=pressed[k] if isinstance(pressed, list) else pressed)
    torque, angle_des, pid_log = lc.update(active, CS, VM, params, False, d / v ** 2,
                                           NS(angularVelocity=[], orientationNED=[]), False, model_data=model)
    out.append((torque, pid_log.output, pid_log.p + pid_log.i + pid_log.d + pid_log.f, lc.turn_exit_share, angle_des))
  return out


def series(v_kph, path, on=False, name="CHEVROLET_TRAVERSE", **kw):
  lc, CP = build(on, name)
  return run(lc, CP, v_kph, path, **kw)


def same(a, b):
  """Same torque, logged output, controller terms and target (the switch fade itself may differ)."""
  return [(o[0], o[1], o[2], o[4]) for o in a] == [(x[0], x[1], x[2], x[4]) for x in b]


def logged(o):
  """pid_log.output is a float32: the returned torque as logged."""
  return o[1] == pytest.approx(o[0], rel=1e-6, abs=1e-7)


def test_registered_on_by_default():
  keys = (ROOT / "common/params_keys.h").read_text()
  assert re.search(r'\{"TurnExitDamp", \{PERSISTENT, BOOL, "1"\}\}', keys)  # on by default (user request 12/21)
  catalog = json.loads((ROOT / "selfdrive/carrot_settings.json").read_text())
  item = next(p for p in catalog["params"] if p["name"] == "TurnExitDamp")
  assert (item["default"], item["min"], item["max"], item["control"], item["egroup"]) == (1, 0, 1, "toggle", "LAT_TQ")
  assert "gm" not in item["hidden_brands"]
  assert [w["when"] for w in item["inactive_when"]] == [{"vehicle": "brand", "ne": "gm"}, {"ref": "no_torque_steering"}]
  menu = json.dumps({k: v for k, v in catalog.items() if k != "params"}, ensure_ascii=False)
  assert '"TraverseLowSpeedSmooth", "TurnExitDamp"' in menu.replace("\n", "")   # listed next to the others
  assert lt.TURN_EXIT_DAMP_PARAM == "TurnExitDamp" and lt.TURN_EXIT_DAMP_BRANDS == ("gm",)


@pytest.mark.parametrize("v, ang, rate, des, off, expect", [
  (5.0, 100.0, -300.0, 0.0, 0.0, -K * 200),      # unwinding a left turn toward centre: push back left (negative)
  (5.0, -100.0, 300.0, 0.0, 0.0, K * 200),       # the same out of a right turn
  (5.0, 100.0, -300.0, 30.0, 0.0, -K * 200),     # the target lagging on the same side: still toward centre
  (5.0, -30.0, -300.0, 0.0, 0.0, -K * 200),      # past centre and past the target (0 deg)
  (5.0, -5.0, -300.0, 0.0, 0.0, -K * 200),       # 5 deg past both: the centre share half out, the target share half in
  (5.0, 30.0, 300.0, 100.0, 0.0, 0.0),           # turning in toward a target still ahead: untouched
  (5.0, 30.0, 300.0, 20.0, 0.0, K * 200),        # 10 deg past the target: all of it
  (5.0, 30.0, 300.0, 25.0, 0.0, K * 100),        # 5 deg past the target: half
  (5.0, 30.0, -300.0, -80.0, 0.0, 0.0),          # letting go into the next turn the other way (target 80 deg beyond)
  (5.0, 30.0, -300.0, -10.0, 0.0, -K * 100),     # target 10 deg beyond centre: half of the centre share
  (5.0, 100.0, -99.0, 0.0, 0.0, 0.0),            # below the rate
  (5.0, 100.0, -100.0, 0.0, 0.0, 0.0),           # at the rate
  (35 / 3.6, 100.0, -300.0, 0.0, 0.0, -K * 200 * 0.5),   # half way through the 30-40 km/h fade
  (40 / 3.6, 100.0, -300.0, 0.0, 0.0, 0.0),      # none from 40 km/h
  (float(np.float32(40 / 3.6)), 100.0, -300.0, 0.0, 0.0, 0.0),   # 40 km/h as CarState holds it
  (5.0, 3.0, -300.0, 10.0, 5.0, -K * 200),       # toward centre measured from the angle offset (5 deg)
  (5.0, 7.0, 300.0, 10.0, 5.0, 0.0),             # turning in from near centre toward a small target 3 deg ahead
  (5.0, 6.0, 300.0, 5.5, 5.0, K * 200 * (0.9 * 0.975 + 0.05)),   # 1 deg past centre, 0.5 deg past a target at 0.5
  (5.0, 100.0, float("nan"), 0.0, 0.0, 0.0),
  (5.0, float("nan"), -300.0, 0.0, 0.0, 0.0),
  (5.0, 100.0, -300.0, float("inf"), 0.0, 0.0),
])
def test_the_damping_term(v, ang, rate, des, off, expect):
  assert lt.turn_exit_damp(v, ang, rate, des, off) == pytest.approx(expect, rel=1e-6, abs=1e-12)


@pytest.mark.parametrize("rate", [150.0, -490.0])
@pytest.mark.parametrize("off", [0.0, 3.0])
def test_the_term_is_continuous_and_only_against_the_turning(rate, off):
  """Sweeping the wheel and the target through centre and past each other in 0.01 deg steps never jumps the term."""
  grid = np.arange(-40.0, 40.0, 0.01)
  for fixed in (-25.0, -2.0, 0.0, 4.0, 30.0):
    for terms in ([lt.turn_exit_damp(5.0, ang, rate, fixed, off) for ang in grid],
                  [lt.turn_exit_damp(5.0, fixed, rate, des, off) for des in grid]):
      assert max(abs(np.diff(terms))) < 0.004   # v1 jumped 0.3-0.6 in one step
      assert all(t * rate >= 0.0 for t in terms)


@pytest.mark.parametrize("v_kph", [10, 20, 35, 50])
@pytest.mark.parametrize("rate", [-300.0, -80.0, 300.0])
def test_off_is_the_current_computation_exactly(v_kph, rate):
  path = unwind(rate=rate) if rate < 0 else unwind(start=-150.0, rate=rate)
  off = series(v_kph, path, on=False)
  # the current computation: the switch never existed (its reads fail, so it stays off from the start)
  ref = series(v_kph, path, on=KeyError("TurnExitDamp"))
  assert same(off, ref) and all(o[3] == 0.0 for o in off)
  assert all(logged(o) for o in off)


@pytest.mark.parametrize("v_kph, rate", [(50, -300.0), (40, -300.0), (20, -80.0), (20, 80.0)])
def test_on_changes_nothing_from_40_kph_or_below_the_rate(v_kph, rate):
  path = unwind(rate=rate) if rate < 0 else unwind(start=-150.0, rate=rate)
  assert same(series(v_kph, path, on=True), series(v_kph, path, on=False))


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_on_changes_nothing_while_turning_in(side):
  """The wheel turning in at 300 deg/s from 10 deg toward a target still ahead, the command not at its limit."""
  path = [(side * (10.0 + k * 3.0), side * 300.0, -side * 0.35) for k in range(8)]
  on, off = series(20, path, on=True), series(20, path, on=False)
  assert same(on, off)
  assert all(side * (o[4] - ang) > 0 for o, (ang, _, _) in zip(on, path))   # the target is ahead of the wheel throughout
  assert any(abs(o[0]) < 0.9 for o in on)                                    # not passed only by the limit clip
  assert all(lt.turn_exit_damp(20 / 3.6, ang, r, o[4], 0.0) == 0.0 for o, (ang, r, _) in zip(on, path))


@pytest.mark.parametrize("v_kph", [10, 15, 20, 29, 35])
def test_on_takes_the_term_off_the_command_unwinding(v_kph):
  path = unwind(fade=15)   # the request gone before the wheel is back: P pushes it toward centre, as out of a real turn
  on, off = series(v_kph, path, on=True), series(v_kph, path, on=False)
  v = float(np.float32(v_kph / 3.6))     # as the controller reads CarState (float32 fields)
  fade = min(max((40 - v_kph) / 10, 0.0), 1.0)
  pushed = 0
  for (ang, rate, _), o, f in zip(path, on, off):
    assert o[2] == f[2] and o[4] == f[4]   # the controller's own terms and target are unchanged: the damping sits on top
    want = min(max(f[0] - lt.turn_exit_damp(v, float(np.float32(ang)), rate, f[4], 0.0), -1.0), 1.0)
    assert o[0] == pytest.approx(want, abs=1e-12) and logged(o)
    if ang > 0 and f[0] + fade * K * (300 - R0) < 1.0:   # toward centre at 300 deg/s: pushed back left by the term
      assert o[0] - f[0] == pytest.approx(fade * K * (300 - R0), rel=1e-6)
      pushed += 1
  assert pushed > 20


def test_never_against_the_drivers_hands():
  """The driver unwinding the wheel by hand (steeringPressed) gets the current computation exactly."""
  path = unwind()
  assert same(series(15, path, on=True, pressed=True), series(15, path, on=False, pressed=True))


def test_back_over_0_3_s_after_the_driver_lets_go():
  path = unwind(fade=15)
  pressed = [True] * 10 + [False] * 30 + [True] * 5 + [False] * 255
  on, off = (series(20, path, on=v, pressed=pressed) for v in (True, False))
  v = float(np.float32(20 / 3.6))
  hands = 1.0
  for k, ((ang, rate, _), o, f) in enumerate(zip(path, on, off)):
    hands = 0.0 if pressed[k] else min(1.0, hands + 1 / lt.TURN_EXIT_DAMP_HANDS_FRAMES)
    want = min(max(f[0] - hands * lt.turn_exit_damp(v, float(np.float32(ang)), rate, f[4], 0.0), -1.0), 1.0)
    assert o[0] == pytest.approx(want, abs=1e-12)
    if pressed[k]:
      assert o[0] == f[0]


def test_the_command_stays_within_the_limit():
  path = unwind(rate=-900.0)
  for o in series(10, path, on=True):
    assert -1.0 <= o[0] <= 1.0


@pytest.mark.parametrize("on", [True, False])
def test_inactive_returns_zero(on):
  path = unwind()
  for o in series(15, path, on=on, active=False):
    assert o[0] == 0.0 and math.copysign(1.0, o[0]) == -1.0   # -0.0, bit for bit as before


def test_switching_on_and_off_fades_over_one_second():
  path = (unwind(n=150) * 4)[:600]
  values = [False] * 150 + [True] * 200 + [False] * 250
  s = [o[3] for o in series(20, path, on=False, values=values)]
  assert s[:199] == [0.0] * 199 and s[199] == pytest.approx(0.01) and s[298:399] == [1.0] * 101
  assert s[399] == pytest.approx(0.99) and s[498:] == [0.0] * 102


@pytest.mark.parametrize("value", [False, 0, "garbage", "1", 2, 1.5])   # the real BOOL read gives only True/False
def test_any_other_stored_value_is_off(value):
  path = unwind(n=150)
  assert same(series(20, path, on=value, values=[value] * 150), series(20, path, on=False))


@pytest.mark.parametrize("failure", [None, KeyError("TurnExitDamp"), OSError("read")])
@pytest.mark.parametrize("state", [False, True])
def test_a_failed_read_keeps_the_last_value(failure, state):
  path = (unwind(n=150) * 2)[:300]
  for values in ([state] * 150 + [failure] * 60 + [state] * 90, [state] * 150 + [failure] * 150):
    assert all(o[3] == float(state) for o in series(20, path, on=state, values=values))


def have(name):
  from opendbc.car.car_helpers import interfaces
  if name not in interfaces:
    pytest.skip(f"{name} not in this build")


@pytest.mark.parametrize("name", ["CHEVROLET_MALIBU_ASCM", "CHEVROLET_BOLT_EUV", "CHEVROLET_BOLT_ACC_PEDAL",
                                  "CHEVROLET_TRAILBLAZER", "CHEVROLET_MALIBU", "CHEVROLET_VOLT", "GMC_ACADIA"])
def test_the_same_on_every_gm_car(name):
  """Since 2026-12-21 (user request) every GM car: the same term off the command, off still the current computation."""
  have(name)
  path = unwind(fade=15)
  on, off = series(20, path, on=True, name=name), series(20, path, on=False, name=name)
  assert same(off, series(20, path, on=KeyError("TurnExitDamp"), name=name))
  v = float(np.float32(20 / 3.6))
  pushed = 0
  for (ang, rate, _), o, f in zip(path, on, off):
    assert o[2] == f[2] and o[4] == f[4] and logged(o)
    want = min(max(f[0] - lt.turn_exit_damp(v, float(np.float32(ang)), rate, f[4], 0.0), -1.0), 1.0)
    assert o[0] == pytest.approx(want, abs=1e-12)
    pushed += o[0] != f[0]
  assert pushed > 20


def test_every_gm_fingerprint_is_a_gm_car_to_the_advice():
  """The last-drive advice tells GM cars by fingerprint prefix; every GM car opendbc knows must match one."""
  from opendbc.car.gm.values import CAR
  from openpilot.selfdrive.carrot.tuning_advice import advise
  assert all(str(c).startswith(advise.GM_FINGERPRINT_PREFIXES) for c in CAR)
  assert all("TurnExitDamp" in advise.tracked_settings(str(c)) for c in CAR)


@pytest.mark.parametrize("brand", ["hyundai", "toyota", "honda", "volkswagen", ""])
def test_never_read_on_other_brands(brand):
  """Only CarParams.brand decides; the other brands' interfaces do not build on the Mac (generated DBCs, native Params),
  so a GM car's CarParams with another brand stands in for them."""
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from opendbc.car.car_helpers import interfaces
  CarInterface = interfaces["CHEVROLET_TRAVERSE"]
  with OpenpilotPrefix():
    Params().put_bool("TraverseCurveSmooth", True)
    CP = CarInterface.get_non_essential_params("CHEVROLET_TRAVERSE")
    CP.brand = brand
    lc = lt.LatControlTorque(CP.as_reader(), CarInterface(CP))
  assert not lc.turn_exit_car and not lc.turn_exit_on and lc.turn_exit_share == 0.0
  lc.params = Stand(lc.params, {lt.TURN_EXIT_DAMP_PARAM: AssertionError("read on a brand it does not apply to")})
  out = run(lc, CP, 15, unwind(n=250))
  assert all(o[3] == 0.0 and logged(o) for o in out)
  assert lc.params.reads.get(lt.TURN_EXIT_DAMP_PARAM, 0) == 0
  assert not math.isnan(out[-1][0])
