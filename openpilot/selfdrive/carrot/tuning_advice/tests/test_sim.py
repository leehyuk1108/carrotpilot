import numpy as np
import pytest

from openpilot.selfdrive.carrot.tuning_advice import sim as S
from openpilot.selfdrive.carrot.tuning_advice.extract import COLS, C


def steady_drive(n=60000):
  """Slow lateral accel sweeps at several speeds with torque = -0.3 x lateral accel (torque + left, accel + right)."""
  a = np.zeros((n, len(COLS)))
  t = np.arange(n) * 0.01
  a[:, C["v"]] = 8 + 2 * (np.arange(n) // 6000)        # 8, 10, ... 26 m/s blocks of a minute
  la = 2.5 * np.sin(2 * np.pi * t / 60.0)
  a[:, C["act"]] = la
  a[:, C["sent"]] = -0.3 * la
  a[:, C["latActive"]] = 1
  return a


def test_plant_curve_inverts_the_logged_torque():
  curve = S.fit_plant_curve([(steady_drive(), C)])
  assert curve is not None
  plant = S.Plant(curve, friction=0.0)
  for v in (10.0, 20.0):
    for la in (-1.5, 0.5, 2.0):
      assert abs(plant.la_ss(-0.3 * la, v) - la) < 0.15


def test_plant_settles_at_the_steady_value():
  curve = S.fit_plant_curve([(steady_drive(), C)])
  plant = S.Plant(curve, friction=0.0)
  plant.reset(0.0, 0.0, 0.0)
  for _ in range(500):
    plant.step(-0.3, 15.0)
  assert abs(plant.la - 1.0) < 0.1


def test_no_curve_without_enough_steady_steering():
  assert S.fit_plant_curve([(steady_drive(3000), C)]) is None


def test_bounded_shift_does_not_pile_up():
  diff = np.full(3000, 0.1)                            # 0.1 m/s^2 for 30 s
  assert S._shift(diff)[-1] > 40                         # unbounded double integral: 45 m
  assert abs(S._shift_bounded(diff)[-1] - 0.5 * 0.1 * 2.0 ** 2) < 0.01   # 2 s horizon: 0.2 m


def test_stand_in_params_read_types_and_drop_writes():
  S.StandInParams.values = {"LateralTorqueKpV": b"160", "NNFF": b"1", "Name": b"abc"}
  p = S.StandInParams()
  assert p.get("LateralTorqueKpV") == 160 and p.get_float("LateralTorqueKpV") == 160.0 and p.get_int("LateralTorqueKpV") == 160
  assert p.get_bool("NNFF") and not p.get_bool("Missing") and p.get("Missing") is None and p.get("Name") == "abc"
  p.put_int("LateralTorqueKpV", 1)
  p.put_nonblocking("X", "1")
  p.remove("NNFF")
  assert S.StandInParams.values == {"LateralTorqueKpV": b"160", "NNFF": b"1", "Name": b"abc"}


def test_stand_in_params_only_in_the_analysis_process(monkeypatch):
  monkeypatch.delenv(S.PROCESS_ENV, raising=False)
  with pytest.raises(RuntimeError):
    S.install_stand_in_params({})


def test_steer_ratio_and_gm_torque_limits_follow_the_drive_settings():
  from types import SimpleNamespace
  sim = object.__new__(S.Simulator)
  sim.base_params = {"SteerRatioRate": b"95", "CustomSR": b"0", "CustomSteerMax": b"250", "CustomSteerDeltaUp": b"40",
                     "CustomSteerDeltaDown": b"6"}
  assert sim.steer_ratio_settings() == (95.0, 0.0)
  gm = SimpleNamespace(STEER_MAX=300, STEER_MAX_EPS=300, STEER_DELTA_UP=10, STEER_DELTA_DOWN=15, PANDA_MAX_RATE_DOWN=25,
                       max_custom_steer_delta_up=lambda: 20)
  S.StandInParams.values = sim.base_params
  sim.torque_limits(gm)
  assert (gm.STEER_MAX, gm.STEER_DELTA_UP, gm.STEER_DELTA_DOWN) == (250, 20, 6)   # up clipped to the panda limit
  gm = SimpleNamespace(STEER_MAX=300, STEER_MAX_EPS=300, STEER_DELTA_UP=10, STEER_DELTA_DOWN=15, PANDA_MAX_RATE_DOWN=25,
                       max_custom_steer_delta_up=lambda: 20)
  S.StandInParams.values = {}
  sim.torque_limits(gm)
  assert (gm.STEER_MAX, gm.STEER_DELTA_UP, gm.STEER_DELTA_DOWN) == (300, 10, 15)  # unset: the car's own


@pytest.mark.parametrize("stored, on", [(b"1", True), (b"0", False), (None, False)])
def test_the_replay_controller_follows_the_drives_traverse_curve_switch(monkeypatch, stored, on):
  """The stand-in Params gives 1/0 (or None for a drive logged before the setting existed, which ran without it)."""
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  monkeypatch.setattr(S.StandInParams, "values", {} if stored is None else {"TraverseCurveSmooth": stored})
  lc = object.__new__(LatControlTorque)
  lc.curve_smooth_car, lc.curve_smooth_on, lc.params = True, False, S.StandInParams()
  assert lc.read_curve_smooth() is on


@pytest.mark.parametrize("stored, on", [(b"1", True), (b"0", False), (None, False)])
def test_the_replay_controller_follows_the_drives_traverse_low_speed_switch(monkeypatch, stored, on):
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  monkeypatch.setattr(S.StandInParams, "values", {} if stored is None else {"TraverseLowSpeedSmooth": stored})
  lc = object.__new__(LatControlTorque)
  lc.curve_smooth_car, lc.low_smooth_on, lc.params = True, False, S.StandInParams()
  assert lc.read_low_speed_smooth() is on


@pytest.mark.parametrize("stored, on", [(b"1", True), (b"0", False), (None, False)])
def test_the_replay_controller_follows_the_drives_turn_exit_switch(monkeypatch, stored, on):
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  monkeypatch.setattr(S.StandInParams, "values", {} if stored is None else {"TurnExitDamp": stored})
  lc = object.__new__(LatControlTorque)
  lc.turn_exit_car, lc.turn_exit_on, lc.params = True, False, S.StandInParams()
  assert lc.read_turn_exit_damp() is on


@pytest.mark.parametrize("fingerprint, marked, own, suggest", [
  ("CHEVROLET_MALIBU_ASCM", False, (10, 15), False),   # a drive from before 2026-12-21: replayed with the steps it ran with
  ("CHEVROLET_MALIBU_ASCM", True, (20, 25), True),
  ("CHEVROLET_TRAVERSE", False, (10, 15), False),
  ("CHEVROLET_EQUINOX", False, (5, 7), True),         # a 25 Hz car never changed
])
def test_old_gm_drives_replay_their_own_steps_and_advise_no_steps(fingerprint, marked, own, suggest):
  """Codex review 2 (2026-12-21): the 33 Hz cars' own steps became 20/25. A drive from before (no GM_STEPS_MARK in its
  params) ran 10/15 with a stored 0, and a step advised against that would move the other way from today's 20/25."""
  from openpilot.cereal import car
  sim = object.__new__(S.Simulator)
  sim.CP = car.CarParams.new_message(brand="gm", carFingerprint=fingerprint)
  sim.base_params = {"CustomSteerDeltaUp": b"0", "CustomSteerDeltaDown": b"0", **({S.GM_STEPS_MARK: b"3"} if marked else {})}
  from opendbc.car.gm.values import FROGPILOT_STEER_TIMING_CAR
  sim.old_steps = S.GM_STEPS_MARK not in sim.base_params and sim.CP.carFingerprint in FROGPILOT_STEER_TIMING_CAR
  assert sim.steps_in_effect() == own
  assert bool(sim.car_torque_limits()) is suggest
  sim.base_params = dict(sim.base_params, CustomSteerDeltaUp=b"12")   # a driver's own value counts as before
  assert sim.steps_in_effect()[0] == 12
