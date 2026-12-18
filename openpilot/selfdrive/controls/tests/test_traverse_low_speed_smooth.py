"""TraverseLowSpeedSmooth (carrot web, default off, 2026-12-18): the Traverse's two curve changes (half error blend,
1 s friction-input low-pass) below 30 km/h (stock from 35), only while the request holds nearly steady. Off must be
the current computation exactly at every speed; on, below 30 km/h with a steady request, exactly the fast-curve change
as if it reached down there; a request moving faster than 1 m/s^3 gets none of it; read like TraverseCurveSmooth
(stored true only, a failed read keeps the last state, 1 s fade); other cars never read it."""
import json
import re
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_traverse_error_blend import make
from openpilot.selfdrive.controls.tests.test_traverse_curve_smooth import LONG

ROOT = Path(__file__).resolve().parents[3]


class Stand:
  """lc.params stand-in: the two Traverse switches from .values (an Exception instance is raised), the rest real."""
  def __init__(self, real, values):
    self.real, self.values, self.reads = real, dict(values), {}

  def get(self, key, *a, **k):
    if key in self.values:
      self.reads[key] = self.reads.get(key, 0) + 1
      value = self.values[key]
      if isinstance(value, Exception):
        raise value
      return value
    return self.real.get(key, *a, **k)

  def __getattr__(self, name):
    return getattr(self.real, name)


def build(curve=True, low=False, name="CHEVROLET_TRAVERSE", nnff=True, steer_ff=0, tables=None, high_bp=None):
  """A controller with both switches already in full (as if stored so at start). tables=(blend, tau) replaces the
  car tables (({}, {}) = stock); high_bp replaces NNFF_HIGH_SPEED_BP for the whole run (see run())."""
  saved = lt.NNFF_ERROR_BLEND_SCALE_CARS, lt.NNFF_FRICTION_ERROR_TAU_CARS
  if tables is not None:
    lt.NNFF_ERROR_BLEND_SCALE_CARS, lt.NNFF_FRICTION_ERROR_TAU_CARS = tables
  try:
    lc, CP, CI = make(name, nnff, steer_ff)
  finally:
    lt.NNFF_ERROR_BLEND_SCALE_CARS, lt.NNFF_FRICTION_ERROR_TAU_CARS = saved
  if nnff and not CI.use_nnff:
    pytest.skip(f"no NNFF model for {name} in this build")
  lc.params = Stand(lc.params, {lt.CURVE_SMOOTH_PARAM: curve, lt.LOW_SPEED_SMOOTH_PARAM: low})
  for attr, on in (("curve_smooth", curve is True), ("low_smooth", low is True)):
    on = on and lc.curve_smooth_car
    setattr(lc, f"{attr}_on", on)
    setattr(lc, f"{attr}_frames", lt.CURVE_SMOOTH_FADE_FRAMES if on else 0)
    setattr(lc, f"{attr}_share", 1.0 if on else 0.0)
  return lc, CP


def run(lc, CP, v_kph, angles, desired, values=None, high_bp=None):
  """Per update: (torque, pid_log.error, friction input, low share). desired: one value or one per update (m/s^2);
  values[k]: the low switch's stored value from update k on (read only at the 1 Hz reads)."""
  from openpilot.cereal import car, log
  from opendbc.car.vehicle_model import VehicleModel
  saved_bp = lt.NNFF_HIGH_SPEED_BP
  if high_bp is not None:
    lt.NNFF_HIGH_SPEED_BP = high_bp
  try:
    calls = []
    orig = lc.torque_from_nn
    lc.torque_from_nn = lambda x: calls.append(list(x)) or orig(x)
    VM = VehicleModel(CP.as_reader())
    params = log.LiveParametersData.new_message()
    v = v_kph / 3.6
    out = []
    for k, ang in enumerate(angles):
      d = desired[k] if isinstance(desired, list) else desired
      if values is not None:
        lc.params.values[lt.LOW_SPEED_SMOOTH_PARAM] = values[k]
      model = NS(orientation=NS(x=[0.0] * 33, y=[0.0] * 33), acceleration=NS(y=[d] * 33))
      calls.clear()
      CS = car.CarState.new_message(vEgo=v, steeringAngleDeg=ang)
      torque, _, pid_log = lc.update(True, CS, VM, params, False, d / v ** 2, NS(angularVelocity=[], orientationNED=[]),
                                     False, model_data=model)
      out.append((torque, pid_log.error, calls[-1][2] if calls else None, lc.low_smooth_share))
    return out
  finally:
    lt.NNFF_HIGH_SPEED_BP = saved_bp


def series(v_kph, angles, desired, curve=True, low=False, tables=None, values=None, high_bp=None):
  lc, CP = build(curve, low, tables=tables)
  return run(lc, CP, v_kph, angles, desired, values, high_bp)


def same(a, b):
  return [x[:3] for x in a] == [y[:3] for y in b]


def test_registered_off_by_default():
  keys = (ROOT / "common/params_keys.h").read_text()
  assert re.search(r'\{"TraverseLowSpeedSmooth", \{PERSISTENT, BOOL, "0"\}\}', keys)
  catalog = json.loads((ROOT / "selfdrive/carrot_settings.json").read_text())
  item = next(p for p in catalog["params"] if p["name"] == "TraverseLowSpeedSmooth")
  assert (item["default"], item["min"], item["max"], item["control"], item["egroup"]) == (0, 0, 1, "toggle", "LAT_TQ")
  assert "gm" not in item["hidden_brands"]
  assert "TraverseLowSpeedSmooth" in json.dumps(catalog)   # listed in the menu next to TraverseCurveSmooth
  assert lt.LOW_SPEED_SMOOTH_PARAM == "TraverseLowSpeedSmooth"


@pytest.mark.parametrize("curve", [True, False])
@pytest.mark.parametrize("v_kph, desired", [(15, 2.5), (20, -2.0), (25, 1.5), (32, 2.5), (40, 2.5), (70, 2.5), (20, 0.3)])
def test_off_is_the_current_computation_exactly(curve, v_kph, desired):
  angles = [-a for a in LONG] if desired < 0 else LONG
  off = series(v_kph, angles, desired, curve=curve, low=False)
  # the current computation: the low switch never existed (both its reads fail, so it stays off from the start)
  ref = series(v_kph, angles, desired, curve=curve, low=KeyError("TraverseLowSpeedSmooth"))
  assert same(off, ref) and all(o[3] == 0.0 for o in off)
  if v_kph < 45:   # below the fast-curve gate that is stock
    assert same(off, series(v_kph, angles, desired, tables=({}, {})))


@pytest.mark.parametrize("v_kph", [35, 40, 50, 70])
def test_on_changes_nothing_from_35_kph(v_kph):
  assert same(series(v_kph, LONG, 2.5, low=True), series(v_kph, LONG, 2.5, low=False))


@pytest.mark.parametrize("curve", [True, False])
@pytest.mark.parametrize("v_kph, desired", [(15, 2.5), (20, -2.0), (25, 1.5), (29, 0.75)])
def test_on_below_30_with_a_steady_request_is_the_fast_curve_change(curve, v_kph, desired):
  angles = [-a for a in LONG] if desired < 0 else LONG
  on = series(v_kph, angles, desired, curve=curve, low=True)
  # the fast-curve change (TraverseCurveSmooth on) with its speed gate moved below this speed, low switch off
  ref = series(v_kph, angles, desired, curve=True, low=False, high_bp=[0.001, 0.002])
  assert [o[:3] for o in on] == pytest.approx([r[:3] for r in ref], rel=1e-12, abs=1e-12)
  stock = series(v_kph, angles, desired, tables=({}, {}))
  assert max(abs(o[2] - s[2]) for o, s in zip(on, stock)) > 0.05   # it really differs from stock here


def test_fades_out_between_30_and_35_kph():
  stock = series(20, LONG, 2.5, tables=({}, {}))
  full = series(20, LONG, 2.5, low=True)
  part = series(32.5, LONG, 2.5, low=True)
  part_stock = series(32.5, LONG, 2.5, tables=({}, {}))
  d_full = max(abs(a[2] - b[2]) for a, b in zip(full, stock))
  d_part = max(abs(a[2] - b[2]) for a, b in zip(part, part_stock))
  assert 0.0 < d_part < d_full


@pytest.mark.parametrize("rate", [2.0, -2.0, 0.2])
def test_a_moving_request_gets_none_of_it(rate):
  """rate in m/s^3, the request ramping between 1.5 and 3.5 m/s^2 (the accel fade's full part): from 2 m/s^3 the
  error and friction input are the current ones once the 0.1 s rate low-pass has settled (the integrator may still
  hold what the first updates, read as steady, gave it); at 0.2 m/s^3 all of the change applies."""
  n = 100
  desired = [(1.5 if rate > 0 else 3.5) + rate * k * 0.01 for k in range(n)]
  angles = LONG[:n]
  on = series(20, angles, desired, low=True)
  if abs(rate) > 1.0:
    off = series(20, angles, desired, low=False)
    assert [o[1:3] for o in on[40:]] == [f[1:3] for f in off[40:]]
    assert [o[1:3] for o in on[:5]] != [f[1:3] for f in off[:5]]   # before the rate is seen it is steady
  else:
    ref = series(20, angles, desired, curve=True, low=False, high_bp=[0.001, 0.002])
    assert [o[:3] for o in on] == pytest.approx([r[:3] for r in ref], rel=1e-12, abs=1e-12)


def test_switching_on_and_off_fades_over_one_second():
  angles = (LONG * 2)[:600]
  n = len(angles)
  values = [False] * 150 + [True] * 200 + [False] * (n - 350)
  out = series(20, angles, 2.5, low=False, values=values)
  s = [o[3] for o in out]
  assert s[:199] == [0.0] * 199 and s[199] == pytest.approx(0.01) and s[298:399] == [1.0] * 101
  assert s[399] == pytest.approx(0.99) and s[498:] == [0.0] * (n - 498)


@pytest.mark.parametrize("value", [False, 0, "garbage", "1", 2, 1.5])   # the real BOOL read gives only True/False
def test_any_other_stored_value_is_off(value):
  assert same(series(20, LONG[:150], 2.5, low=value, values=[value] * 150), series(20, LONG[:150], 2.5, low=False))


@pytest.mark.parametrize("failure", [None, KeyError("TraverseLowSpeedSmooth"), OSError("read")])
@pytest.mark.parametrize("state", [False, True])
def test_a_failed_read_keeps_the_last_value(failure, state):
  n = len(LONG)
  for values in ([state] * 150 + [failure] * 60 + [state] * (n - 210), [state] * 150 + [failure] * (n - 150)):
    out = series(20, LONG, 2.5, low=state, values=values)
    assert all(o[3] == float(state) for o in out)


@pytest.mark.parametrize("name, nnff, steer_ff", [("CHEVROLET_TRAVERSE", False, 0), ("CHEVROLET_TRAVERSE", True, 3),
                                                  ("CHEVROLET_TRAILBLAZER", True, 0), ("CHEVROLET_BOLT_EUV", True, 0),
                                                  ("CHEVROLET_VOLT", True, 0)])
def test_never_read_where_nothing_switches(name, nnff, steer_ff):
  from opendbc.car.car_helpers import interfaces
  if name not in interfaces:
    pytest.skip(f"{name} not in this build")
  lc, _, CI = make(name, nnff, steer_ff)
  assert not lc.curve_smooth_car and not lc.low_smooth_on
  sw = Stand(lc.params, {lt.LOW_SPEED_SMOOTH_PARAM: AssertionError("read on a car with nothing to switch")})
  lc.params = sw
  for _ in range(250):
    lc.frame += 1
    if lc.frame % 100 == 0:
      lc.low_smooth_on = lc.read_low_speed_smooth()
  assert sw.reads == {}
