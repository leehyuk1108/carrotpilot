"""TraverseCurveSmooth (carrot web, default on, 2026-12-18): switches the Traverse's two fast-curve changes (half error
blend from 55 km/h, 1 s friction-input low-pass) as one. Off must be the stock computation exactly; on the change
as built; on only for a stored true (as carrot web shows it), a missing value or failed read keeps the last state;
a switch fades over 1 s; other cars never read it."""
import json
import re
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_traverse_error_blend import make
from openpilot.selfdrive.controls.tests.test_traverse_friction_error import expected

ROOT = Path(__file__).resolve().parents[3]


class Switch:
  """lc.params stand-in: TraverseCurveSmooth from .value (an Exception instance is raised), the rest from the real one."""
  def __init__(self, real, value):
    self.real, self.value, self.reads = real, value, 0

  def get(self, key, *a, **k):
    if key == lt.CURVE_SMOOTH_PARAM:
      self.reads += 1
      if isinstance(self.value, Exception):
        raise self.value
      if self.value is None and k.get("return_default"):
        return True      # as the native read: no value (or a failed open) becomes the registry default, "1"
      return self.value
    return self.real.get(key, *a, **k)

  def __getattr__(self, name):
    return getattr(self.real, name)


def run(name, v_kph, angles, values, desired=2.5, steer_ff=0, nnff=True, tables=None):
  """Per update: (torque out, pid_log.error, friction input, share). values[k] is the setting from update k on
  (read by the controller only at its 1 Hz reads); values[0] also stands at construction. tables=(blend, tau)
  replaces the car tables for a stock reference."""
  from openpilot.cereal import car, log
  from opendbc.car.vehicle_model import VehicleModel
  saved = lt.NNFF_ERROR_BLEND_SCALE_CARS, lt.NNFF_FRICTION_ERROR_TAU_CARS
  if tables is not None:
    lt.NNFF_ERROR_BLEND_SCALE_CARS, lt.NNFF_FRICTION_ERROR_TAU_CARS = tables
  try:
    orig_init_read = lt.LatControlTorque.read_curve_smooth
    first = Switch(None, values[0])
    lt.LatControlTorque.read_curve_smooth = lambda self: orig_init_read(NS(curve_smooth_car=self.curve_smooth_car,
                                                                          curve_smooth_on=self.curve_smooth_on,
                                                                          params=first))
    try:
      lc, CP, CI = make(name, nnff, steer_ff)
    finally:
      lt.LatControlTorque.read_curve_smooth = orig_init_read
  finally:
    lt.NNFF_ERROR_BLEND_SCALE_CARS, lt.NNFF_FRICTION_ERROR_TAU_CARS = saved
  if nnff and not CI.use_nnff:
    pytest.skip(f"no NNFF model for {name} in this build")
  sw = Switch(lc.params, values[0])
  lc.params = sw
  calls = []
  orig = lc.torque_from_nn
  lc.torque_from_nn = lambda x: calls.append(list(x)) or orig(x)
  VM = VehicleModel(CP.as_reader())
  params = log.LiveParametersData.new_message()
  model = NS(orientation=NS(x=[0.0] * 33, y=[0.0] * 33), acceleration=NS(y=[desired] * 33))
  v = v_kph / 3.6
  out = []
  for k, ang in enumerate(angles):
    sw.value = values[k]
    calls.clear()
    CS = car.CarState.new_message(vEgo=v, steeringAngleDeg=ang)
    torque, _, pid_log = lc.update(True, CS, VM, params, False, desired / v ** 2, NS(angularVelocity=[], orientationNED=[]),
                                   False, model_data=model)
    out.append((torque, pid_log.error, calls[-1][2] if calls else None, lc.curve_smooth_share))
  return lc, sw, out


JUMPS = [-22.0] * 3 + [-30.0] * 5 + [-16.0] * 5 + [-22.0] * 3   # the stuck wheel jumping in and out of the curve
LONG = (JUMPS * 25)[:380]


def stock(v_kph, angles, desired=2.5, steer_ff=0):
  return run("CHEVROLET_TRAVERSE", v_kph, angles, [True] * len(angles), desired, steer_ff, tables=({}, {}))[2]


def test_registered_on_by_default():
  keys = (ROOT / "common/params_keys.h").read_text()
  assert re.search(r'\{"TraverseCurveSmooth", \{PERSISTENT, BOOL, "1"\}\}', keys)
  catalog = json.loads((ROOT / "selfdrive/carrot_settings.json").read_text())
  item = next(p for p in catalog["params"] if p["name"] == "TraverseCurveSmooth")
  assert (item["default"], item["min"], item["max"], item["control"]) == (1, 0, 1, "toggle")
  assert "gm" not in item["hidden_brands"]
  assert lt.CURVE_SMOOTH_PARAM == "TraverseCurveSmooth"


@pytest.mark.parametrize("steer_ff", [0, 2])
@pytest.mark.parametrize("v_kph, desired", [(30, 2.5), (50, 2.5), (70, 2.5), (80, -1.5), (70, 0.75), (90, 0.3)])
def test_off_is_stock_exactly(steer_ff, v_kph, desired):
  angles = [-a for a in LONG] if desired < 0 else LONG
  _, _, off = run("CHEVROLET_TRAVERSE", v_kph, angles, [False] * len(angles), desired, steer_ff)
  ref = stock(v_kph, angles, desired, steer_ff)
  assert [o[:3] for o in off] == [r[:3] for r in ref]          # torque, error and friction input, bit for bit
  assert all(o[3] == 0.0 for o in off)


@pytest.mark.parametrize("value", [True, 1])
def test_on_when_stored_on(value):
  angles = LONG[:120]
  _, _, on = run("CHEVROLET_TRAVERSE", 70, angles, [value] * len(angles))
  _, _, built = run("CHEVROLET_TRAVERSE", 70, angles, [True] * len(angles))
  assert [o[:3] for o in on] == [b[:3] for b in built]
  assert all(o[3] == 1.0 for o in on)
  ref = stock(70, angles)
  assert max(abs(o[2] - r[2]) for o, r in zip(on, ref)) > 0.05   # on really differs from stock here


@pytest.mark.parametrize("value", [False, 0, "garbage", "1", 2, 1.5])   # the real BOOL read gives only True/False
def test_any_other_stored_value_is_off(value):
  angles = LONG[:120]
  _, _, off = run("CHEVROLET_TRAVERSE", 70, angles, [value] * len(angles))
  assert [o[:3] for o in off] == [r[:3] for r in stock(70, angles)]


@pytest.mark.parametrize("failure", [None, KeyError("TraverseCurveSmooth"), OSError("read")])
@pytest.mark.parametrize("state", [False, True])
def test_a_failed_read_keeps_the_last_value(failure, state):
  """None is what the native read gives when it cannot open the file (Codex review: one EACCES flipped it on)."""
  n = len(LONG)
  # fails at the read of update 200 only, then all of them
  for values in ([state] * 150 + [failure] * 60 + [state] * (n - 210), [state] * 150 + [failure] * (n - 150)):
    _, _, out = run("CHEVROLET_TRAVERSE", 70, LONG, values)
    assert all(o[3] == float(state) for o in out)


@pytest.mark.parametrize("failure", [None, KeyError("TraverseCurveSmooth")])
def test_no_value_at_start_is_off_until_one_is_read(failure):
  n = len(LONG)
  _, _, out = run("CHEVROLET_TRAVERSE", 70, LONG, [failure] * 150 + [True] * (n - 150))
  s = [o[3] for o in out]
  assert s[:199] == [0.0] * 199 and s[298:] == [1.0] * (n - 298)
  ref = stock(70, LONG)
  assert [o[:3] for o in out[:199]] == [r[:3] for r in ref[:199]]


def shares_after_flip(out, start):
  return [o[3] for o in out[start:]]


def test_switching_off_fades_over_one_second():
  n = len(LONG)
  _, sw, out = run("CHEVROLET_TRAVERSE", 70, LONG, [True] * 150 + [False] * (n - 150))
  s = [o[3] for o in out]
  assert s[:199] == [1.0] * 199                          # read at update 200 (the 1 Hz read)
  assert s[199] == pytest.approx(0.99)
  assert all(a > b for a, b in zip(s[199:298], s[200:299]))
  assert s[297] > 0.0 and s[298:] == [0.0] * (n - 298)
  # once faded out, the friction input is the stock one again (it only depends on this update's inputs)
  ref = stock(70, LONG)
  assert [o[2] for o in out[298:]] == [r[2] for r in ref[298:]]
  assert sw.reads == 3


def test_switching_on_fades_in_to_the_running_low_pass():
  n = len(LONG)
  _, _, out = run("CHEVROLET_TRAVERSE", 70, LONG, [False] * 150 + [True] * (n - 150))
  s = [o[3] for o in out]
  assert s[:199] == [0.0] * 199 and s[199] == pytest.approx(0.01) and s[298:] == [1.0] * (n - 298)
  ref = stock(70, LONG)
  # the low-pass ran all along, so once in full the input is what it would have been with the setting on throughout
  want = expected([r[2] for r in ref], 70, 2.5)
  assert [o[2] for o in out[298:]] == pytest.approx(want[298:], rel=1e-9, abs=1e-12)
  # and the switch never steps the input by more than the jumps themselves do
  steps = np.abs(np.diff([o[2] for o in out]))
  assert steps[195:300].max() <= np.abs(np.diff([r[2] for r in ref]))[195:300].max() + 1e-9


@pytest.mark.parametrize("name, nnff, steer_ff", [("CHEVROLET_TRAVERSE", False, 0), ("CHEVROLET_TRAVERSE", True, 3),
                                                  ("CHEVROLET_TRAILBLAZER", True, 0), ("CHEVROLET_BOLT_EUV", True, 0),
                                                  ("CHEVROLET_VOLT", True, 0)])
def test_never_read_where_nothing_switches(name, nnff, steer_ff):
  from opendbc.car.car_helpers import interfaces
  if name not in interfaces:
    pytest.skip(f"{name} not in this build")
  lc, _, CI = make(name, nnff, steer_ff)
  assert not lc.curve_smooth_car and not lc.curve_smooth_on
  sw = Switch(lc.params, AssertionError("read on a car with nothing to switch"))
  lc.params = sw
  for _ in range(250):
    lc.frame += 1
    if lc.frame % 100 == 0:
      lc.curve_smooth_on = lc.read_curve_smooth()
  assert sw.reads == 0
