"""The end of a stop on the engine camera-ACC / SDGM Chevrolets (user report 2026-11-26, Traverse: "the brake goes on and
off as it stops"). Logged stops stepped the brake 41 -> 52 when LongControl entered stopping near 1 km/h and 52 -> 40
(CP.stopAccel's fixed hold) in the instant the car stopped. Real DBC, packer and CarController; no device I/O."""
from types import SimpleNamespace

import pytest

from opendbc.car.gm.values import CAR
from opendbc.car.gm.tests.test_display_speed import build_cp, runtime  # noqa: F401
from opendbc.car.gm.tests.test_bolt_acc_pedal import bolt_cp
from opendbc.car.gm.tests.test_gas_brake_hysteresis import Drive, controller

_Drive = Drive


def Drive(runtime, monkeypatch, cp, **params):  # noqa: N802 - these tests pin the creep brake off unless they set it
  params.setdefault("StopCreepBrake", 0)
  return _Drive(runtime, monkeypatch, cp, **params)

ENGINE_CARS = [CAR.CHEVROLET_TRAVERSE, CAR.CHEVROLET_TRAILBLAZER, CAR.CHEVROLET_EQUINOX, CAR.CHEVROLET_SILVERADO]


def brakes(pairs):
  return [b for _, b in pairs]


@pytest.mark.parametrize("car", ENGINE_CARS, ids=lambda c: c.name.lower())
def test_engine_cars_smooth_the_stop_and_evs_do_not(runtime, monkeypatch, car):
  assert controller(runtime, monkeypatch, build_cp(runtime, car, True)).smooth_stop
  assert not controller(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_BOLT_EUV, True)).smooth_stop
  assert not controller(runtime, monkeypatch, bolt_cp(runtime, CAR.CHEVROLET_BOLT_ACC_PEDAL, True, False)).smooth_stop


def test_the_malibus_smooth_the_stop_and_the_acadia_does_not(runtime, monkeypatch):
  """User request 2026-11-26: the Malibus are engine cars too (the ASCM harness with a SASCM, the gateway Malibu); the
  Acadia's gateway long stays out of scope (Codex review 2026-11-26)."""
  from opendbc.car.gm.tests.test_malibu_ascm import malibu_cp
  ascm = malibu_cp(runtime, True)
  assert ascm.openpilotLongitudinalControl and controller(runtime, monkeypatch, ascm).smooth_stop
  gateway = build_cp(runtime, CAR.CHEVROLET_MALIBU, True)
  assert not gateway.openpilotLongitudinalControl or controller(runtime, monkeypatch, gateway).smooth_stop
  acadia = build_cp(runtime, CAR.GMC_ACADIA, True)
  assert not acadia.openpilotLongitudinalControl or not controller(runtime, monkeypatch, acadia).smooth_stop
  assert not controller(runtime, monkeypatch, malibu_cp(runtime, False)).smooth_stop  # stock ACC: not our long


def test_the_brake_does_not_drop_in_the_instant_the_car_stops(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  d.run(-0.41, 1.0, v=0.4)  # pid, braking 41
  entering = brakes(d.run(-0.52, 0.4, state="stopping", v=0.3))  # StoppingAccel -0.52 -> 52
  assert entering[-1] == 52 and entering == sorted(entering)
  assert max(b2 - b1 for b1, b2 in zip([41] + entering, entering)) <= 3  # was one 41 -> 52 step
  near = brakes(d.run(-0.52, 0.3, state="stopping", v=0.05))  # below NEAR_STOP_BRAKE_PHASE
  assert set(near) == {52}  # was CP.stopAccel's 40
  stopped = brakes(d.run(-0.52, 0.5, state="stopping", v=0.0))  # standstill: the full-stop hold
  assert set(stopped) == {52}


def test_a_weaker_stopping_accel_still_reaches_the_hold_without_a_step(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  d.run(-0.3, 1.0, v=0.4)
  d.run(-0.3, 0.4, state="stopping", v=0.3)
  near = brakes(d.run(-0.3, 0.6, state="stopping", v=0.05))  # CP.stopAccel's 40 is the floor of the hold
  assert near[-1] == 40 and near == sorted(near)
  assert max(b2 - b1 for b1, b2 in zip([30] + near, near)) <= 3


def test_stopping_brake_rises_quickly_from_nothing(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  d.run(0.2, 1.0, v=0.6)  # creeping on gas, no brake
  rising = brakes(d.run(-0.5, 0.5, state="stopping", v=0.5))
  assert rising[0] <= 13 and rising[-1] == 50  # a quarter of the gap per command: 50 within half a second
  assert all(b1 <= b2 for b1, b2 in zip(rising, rising[1:]))


def test_pid_braking_is_not_rate_limited(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  d.run(0.0, 1.0, v=5.0)
  assert set(d.run(-1.2, 0.3, v=5.0)[1:]) == {(-540, 120)}  # urgent braking at once, as before


def test_the_bolts_keep_their_stop_hold(runtime, monkeypatch):
  cp = build_cp(runtime, CAR.CHEVROLET_BOLT_EUV, True)
  d = Drive(runtime, monkeypatch, cp)
  d.run(-0.41, 1.0, v=0.4)
  hold = int(-100 * cp.stopAccel)
  assert set(d.run(-0.52, 0.3, state="stopping", v=0.05)[1:]) == {(-500, hold)}  # CP.stopAccel's hold, unchanged


def test_a_stop_entered_at_speed_brakes_at_once(runtime, monkeypatch):
  """Codex review 2026-11-26: stopping entered at 8 m/s right after a -2.0 pid request must not ramp (was 0.5 s late)."""
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  d.run(0.0, 1.0, v=8.0)
  assert brakes(d.run(-2.0, 0.2, state="stopping", v=8.0))[0] == 200


def test_a_strong_stopping_brake_at_low_speed_goes_on_at_once(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  d.run(0.0, 1.0, v=1.0)
  assert brakes(d.run(-1.5, 0.2, state="stopping", v=1.0))[0] == 150  # above STOP_SMOOTH_MAX_BRAKE


def test_a_standstill_hold_after_a_release_comes_back_at_once(runtime, monkeypatch):
  """Codex review 2026-11-26: after an AutoResume creep release (0 sent) or entering soft hold, the standstill hold must
  be back in the next command, not ramp up from 0."""
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  d.run(-0.5, 0.5, state="stopping", v=0.0)
  d.c.last_sent_brake = 0  # as after a creep release
  assert brakes(d.run(-0.5, 0.2, state="stopping", v=0.0))[0] == 50
  soft = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  soft.run(0.2, 0.5, v=0.0)  # standing on no brake
  assert brakes(soft.run(-0.5, 0.2, v=0.0, soft_hold=1))[0] >= 40


def test_rolling_back_brakes_at_once(runtime, monkeypatch):
  """Codex review 2026-11-26: rolling back in drive (negative vEgo) passed the speed check and ramped 12 -> 50."""
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  d.run(0.2, 0.5, v=0.5)
  assert brakes(d.run(-0.5, 0.2, state="stopping", v=-2.1))[0] == 50
  assert brakes(d.run(-0.5, 0.2, state="stopping", v=-0.3))[0] == 50


# ---------------------------------------------------------------------------------------------------------------------
# Easing the brake off before the stop (StopBrakeEase / StopBrakeEaseSpeed, user request 2026-11-26)

EASE = dict(StopBrakeEase=30, StopBrakeEaseSpeed=4)


def into_a_stop(d, accel=-0.5):
  d.run(accel, 1.0, v=1.5)
  d.run(accel, 0.4, state="stopping", v=1.5)  # above the 4 km/h start speed: not eased


def eased_to_the_stop(d):
  seq = []
  for v in (1.0, 0.8, 0.6, 0.4, 0.2, 0.05):
    seq += brakes(d.run(-0.5, 0.2, state="stopping", v=v, a=-0.3))
  return seq


def test_the_brake_eases_off_as_the_car_slows_and_stays_eased_until_the_car_has_really_stopped(runtime, monkeypatch):
  """User report 2026-11-26 "a thump at the very end": the wheel speed reads 0 below about 0.75 km/h and the car rolls
  0.4-0.5 s more; the hold now comes after STOP_SETTLE_COMMANDS, rising by STOP_BRAKE_RISE, instead of at standstill."""
  from opendbc.car.gm.carcontroller import STOP_SETTLE_COMMANDS, STOP_BRAKE_RISE
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  seq = eased_to_the_stop(d)
  assert seq == sorted(seq, reverse=True) and min(seq) >= 30
  assert seq[0] < 50 and seq[-1] <= 38  # 50 * (1 - 0.3 * closeness), near the stop about 36
  stopped = brakes(d.run(-0.5, 1.2, state="stopping", v=0.0))
  assert set(stopped[:STOP_SETTLE_COMMANDS]) == {seq[-1]}  # kept for 0.48 s after standstill
  rise = stopped[STOP_SETTLE_COMMANDS:stopped.index(50)]
  assert rise and all(0 < b2 - b1 <= STOP_BRAKE_RISE for b1, b2 in zip([seq[-1]] + rise, rise + [50]))
  assert set(stopped[stopped.index(50):]) == {50} and stopped.index(50) * 0.04 < 1.0  # before an AutoResume creep release


@pytest.mark.parametrize("setting,commands", [(None, 12), (48, 12), (0, 0), (20, 5), (50, 13), (100, 25), (150, 38), (300, 75), (500, 75),
                                              (-5, 0), ("x", 12)])
def test_the_settle_time_is_a_setting(runtime, monkeypatch, setting, commands):
  """StopBrakeSettleTime (user request 2026-11-26): the eased brake is kept 0-3 s (x0.01 s, one command per 4) after
  standstill, then rises as before; out of range is clipped, unreadable keeps 0.48 s, 0
  starts the rise at once."""
  from opendbc.car.gm.carcontroller import STOP_BRAKE_RISE
  params = dict(EASE) if setting is None else dict(EASE, StopBrakeSettleTime=setting)
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **params)
  into_a_stop(d)
  eased = eased_to_the_stop(d)[-1]
  assert d.c.stop_settle_commands == commands
  stopped = brakes(d.run(-0.5, 4.0, state="stopping", v=0.0))
  assert stopped[:commands] == [eased] * commands
  assert stopped[commands] == eased + STOP_BRAKE_RISE
  rise = stopped[commands:stopped.index(50)]
  assert all(0 < b2 - b1 <= STOP_BRAKE_RISE for b1, b2 in zip(rise, rise[1:] + [50]))
  assert set(stopped[stopped.index(50):]) == {50}
  assert stopped.index(50) * 0.04 < commands * 0.04 + 0.4  # the hold within 0.4 s after the settle time


def test_a_creep_release_called_off_during_the_settle_gets_the_hold_back_at_once(runtime, monkeypatch):
  """Codex review 2026-11-26 P1: with StopBrakeSettleTime 1 s, AutoResume's creep release (from 1 s of standstill) sets
  the brake to 0; when it is called off the next command must send the hold, not the eased brake rising from 36."""
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE, StopBrakeSettleTime=100)
  into_a_stop(d)
  eased = eased_to_the_stop(d)[-1]
  assert set(brakes(d.run(-0.5, 0.6, state="stopping", v=0.0))) == {eased}  # settling
  real = d.c.auto_resume.update
  releases = iter([True, False])

  def creep_release_once(CC, CS, frame, gas, brake, *args, **kwargs):
    out = real(CC, CS, frame, gas, brake, *args, **kwargs)
    return (out[0], 0, *out[2:]) if next(releases, False) else out

  monkeypatch.setattr(d.c.auto_resume, "update", creep_release_once)
  assert brakes(d.run(-0.5, 0.12, state="stopping", v=0.0)) == [0, 50, 50]  # released once, then the hold at once


def malibu_drive(runtime, monkeypatch, **params):
  from opendbc.car.gm.tests.test_malibu_ascm import malibu_cp
  cp = malibu_cp(runtime, True)
  assert int(-100 * cp.stopAccel) == 200  # CP.stopAccel's -2.0 hold
  return Drive(runtime, monkeypatch, cp, **params)


def test_the_malibu_settles_to_its_strong_hold_within_a_second(runtime, monkeypatch):
  """User request 2026-11-26: the Malibu's hold (200) is far above the eased brake, so after the settle time it rises by
  the gap over STOP_SETTLE_RISE_COMMANDS, not 3 per command (that would take 2 s)."""
  from opendbc.car.gm.carcontroller import STOP_SETTLE_COMMANDS, STOP_SETTLE_RISE_COMMANDS
  d = malibu_drive(runtime, monkeypatch, **EASE)
  into_a_stop(d)
  seq = eased_to_the_stop(d)
  assert seq == sorted(seq, reverse=True) and seq[-1] < 50
  stopped = brakes(d.run(-0.5, 1.6, state="stopping", v=0.0))
  assert stopped[:STOP_SETTLE_COMMANDS] == [seq[-1]] * STOP_SETTLE_COMMANDS
  rise = stopped[STOP_SETTLE_COMMANDS:stopped.index(200)]
  assert rise == sorted(rise) and len(rise) <= STOP_SETTLE_RISE_COMMANDS
  assert set(stopped[stopped.index(200):]) == {200} and stopped.index(200) * 0.04 <= 1.0
  assert d.brake_modes[-1] == 0xd  # the full-stop hold


def test_the_malibu_without_easing_gets_its_hold_at_standstill(runtime, monkeypatch):
  d = malibu_drive(runtime, monkeypatch, StopBrakeEase=0)
  into_a_stop(d)
  d.run(-0.5, 0.4, state="stopping", v=0.3)
  assert set(brakes(d.run(-0.5, 0.3, state="stopping", v=0.0))) == {200}


def test_a_strong_stop_request_on_the_malibu_gets_the_hold_at_once(runtime, monkeypatch):
  d = malibu_drive(runtime, monkeypatch, **EASE)
  into_a_stop(d)
  eased_to_the_stop(d)
  assert max(brakes(d.run(-0.5, 0.12, state="stopping", v=0.0))) < 200  # settling
  assert brakes(d.run(-1.0, 0.04, state="stopping", v=0.0)) == [200]  # request 100 > STOP_SMOOTH_MAX_BRAKE: the hold


def malibu_near_the_stop(d, accel=-0.5):
  into_a_stop(d, accel)
  for v in (1.0, 0.6, 0.2):
    d.run(accel, 0.2, state="stopping", v=v, a=-0.3)


def test_the_malibu_hold_comes_back_when_the_car_stops_slowing_near_the_stop(runtime, monkeypatch):
  """Codex review 2026-11-26 P1: the hold floor waited for standstill with no way back; a car that does not slow below
  0.1 m/s ends easing (STOP_EASE_CANCEL_COMMANDS) and so the wait."""
  from opendbc.car.gm.carcontroller import STOP_EASE_CANCEL_COMMANDS
  d = malibu_drive(runtime, monkeypatch, **EASE)
  malibu_near_the_stop(d)
  held = brakes(d.run(-0.5, 1.5, state="stopping", v=0.095, a=0.0))
  first = held.index(200)
  assert 0 < first <= STOP_EASE_CANCEL_COMMANDS + 1 and set(held[first:]) == {200}


def test_the_malibu_hold_waits_at_most_a_second(runtime, monkeypatch):
  from opendbc.car.gm.carcontroller import STOP_HOLD_DELAY_MAX_COMMANDS
  d = malibu_drive(runtime, monkeypatch, **EASE)
  malibu_near_the_stop(d)
  held = brakes(d.run(-0.5, 2.0, state="stopping", v=0.09, a=-0.3))  # slowing, but never standstill
  first = held.index(200)
  assert first == STOP_HOLD_DELAY_MAX_COMMANDS and set(held[first:]) == {200}


@pytest.mark.parametrize("accel", [-0.1, -0.3])
def test_a_weak_stopping_request_on_the_malibu_gets_the_hold_near_the_stop(runtime, monkeypatch, accel):
  """Codex review 2026-11-26 P1: StoppingAccel -10 looks up to brake 0 on the Malibu; a request easing cannot act on
  (STOP_EASE_MIN_BRAKE or less) does not hold off the hold."""
  d = malibu_drive(runtime, monkeypatch, **EASE)
  malibu_near_the_stop(d, accel)
  assert set(brakes(d.run(accel, 0.2, state="stopping", v=0.08, a=-0.3))) == {200}


def test_a_malibu_first_standstill_above_the_near_stop_speed_still_reaches_the_hold_in_time(runtime, monkeypatch):
  """Codex review 2026-11-26 P1: standstill (raw wheels) with vEgo 0.15 still filtering down: that command's target is
  only the stopping brake; the rise is set against the real hold every command."""
  from opendbc.car.gm.carcontroller import STOP_SETTLE_COMMANDS, STOP_SETTLE_RISE_COMMANDS
  d = malibu_drive(runtime, monkeypatch, **EASE)
  malibu_near_the_stop(d)
  eased = brakes(d.run(-0.5, 0.2, state="stopping", v=0.12, a=-0.3))[-1]
  first = brakes(d.run(-0.5, 0.04, state="stopping", v=0.15, a=-0.3, standstill=True))
  stopped = first + brakes(d.run(-0.5, 1.5, state="stopping", v=0.0))
  assert stopped[0] == eased and stopped.index(200) <= STOP_SETTLE_COMMANDS + STOP_SETTLE_RISE_COMMANDS
  assert set(stopped[stopped.index(200):]) == {200}


def test_the_traverse_settle_still_rises_by_three_to_a_stronger_hold(runtime, monkeypatch):
  """Codex review 2026-11-26 P2: StopBrakeEase 60 and a -0.8 stop request (hold 80, kept brake ~36) must keep the rise
  of 3 per command; only a hold floor above STOP_SMOOTH_MAX_BRAKE rises faster."""
  from opendbc.car.gm.carcontroller import STOP_SETTLE_COMMANDS, STOP_BRAKE_RISE
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopBrakeEase=60, StopBrakeEaseSpeed=4)
  into_a_stop(d, accel=-0.8)
  for v in (1.0, 0.8, 0.6, 0.4, 0.2, 0.05):
    d.run(-0.8, 0.2, state="stopping", v=v, a=-0.3)
  stopped = brakes(d.run(-0.8, 2.0, state="stopping", v=0.0))
  rise = stopped[STOP_SETTLE_COMMANDS:stopped.index(80) + 1]
  assert len(rise) > 3 and all(b2 - b1 == STOP_BRAKE_RISE for b1, b2 in zip(rise, rise[1:-1]))


@pytest.mark.parametrize("ease", [30, 0])
def test_a_malibu_rolling_again_after_standstill_gets_the_hold_at_once(runtime, monkeypatch, ease):
  """User report 2026-11-26 (Malibu ASCM 00000050): 1.2 s into the hold the car let go and rolled to 0.37 m/s; the brake
  sent fell from the hold (200) to the stopping brake (73) because standstill was lost. Now the hold stays."""
  d = malibu_drive(runtime, monkeypatch, StopBrakeEase=ease, StopBrakeEaseSpeed=4)
  into_a_stop(d, accel=-0.81)
  for v in (1.0, 0.6, 0.2):
    d.run(-0.81, 0.2, state="stopping", v=v, a=-0.4)
  d.run(-0.81, 1.6, state="stopping", v=0.0)  # stood, settled, holding
  rolling = brakes(d.run(-0.81, 0.4, state="stopping", v=0.35, a=1.0))
  assert set(rolling) == {200}  # was 73
  assert d.brake_modes[-1] == 0xa  # not the full-stop mode while the wheels turn
  assert set(brakes(d.run(-0.81, 0.6, state="stopping", v=0.0))) == {200}  # stood again: the hold, no second settle
  away = brakes(d.run(0.5, 0.2, state="starting", v=0.3))  # LongControl leaves stopping: no hold forced
  assert away[-1] == 0


# ---------------------------------------------------------------------------------------------------------------------
# Low-speed creep brake (StopCreepBrake, user request 2026-11-26: "it crawls at low speed instead of stopping")

@pytest.mark.parametrize("pct,extra", [(None, 24), (100, 24), (0, 0), (200, 47), (300, 71), (500, 71), (-10, 0)])
def test_the_creep_brake_adds_below_six_kmh(runtime, monkeypatch, pct, extra):
  params = {} if pct is None else {"StopCreepBrake": pct}
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **params)
  d.run(-0.43, 1.0, v=0.4, a=-0.1)  # pid, braking 43 looked up
  assert brakes(d.run(-0.43, 0.2, v=0.4, a=-0.1))[-1] == 43 + extra  # 25 at 0.3 m/s, 21 at 0.6: 24 at 0.4


@pytest.mark.parametrize("v,extra", [(0.2, 25), (0.6, 21), (1.0, 16), (1.5, 10), (1.8, 0), (3.0, 0)])
def test_the_creep_brake_follows_the_speed(runtime, monkeypatch, v, extra):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopCreepBrake=100)
  d.run(-0.5, 1.0, v=v, a=-0.3)
  assert brakes(d.run(-0.5, 0.2, v=v, a=-0.3))[-1] == 50 + extra


@pytest.mark.parametrize("req,extra", [(-0.3, 24), (-0.18, 12), (-0.05, 0)])
def test_the_creep_brake_is_scaled_by_the_request(runtime, monkeypatch, req, extra):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopCreepBrake=100)
  d.run(req, 1.0, v=0.4, a=-0.1)
  assert brakes(d.run(req, 0.2, v=0.4, a=-0.1))[-1] == int(round(-100 * req)) + extra


def test_the_creep_brake_holds_through_the_stop_and_is_kept_at_standstill(runtime, monkeypatch):
  """Stopping (-0.51) at 1 km/h gets 51 + 25; at standstill nothing is added, but what was sent is kept for the stop
  instead of dropping to the hold (51) in the instant the car stops."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopCreepBrake=100,
             StopBrakeEase=0)
  d.run(-0.51, 1.0, v=0.6, a=-0.3)
  rolling = brakes(d.run(-0.51, 0.6, state="stopping", v=0.25, a=-0.3))
  assert rolling[-1] == 51 + 25
  stopped = brakes(d.run(-0.51, 1.0, state="stopping", v=0.0))
  assert set(stopped) == {76}  # kept, never below


def test_the_creep_brake_is_eased_off_before_the_stop(runtime, monkeypatch):
  """StopBrakeEase eases from the creep-braked request, so it acts on a car that really decelerates."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopCreepBrake=100,
             StopBrakeEase=60, StopBrakeEaseSpeed=4)
  d.run(-0.51, 1.0, v=1.5, a=-0.3)
  d.run(-0.51, 0.4, state="stopping", v=1.5, a=-0.3)
  seq = []
  for v in (1.0, 0.6, 0.3, 0.1):
    seq += brakes(d.run(-0.51, 0.2, state="stopping", v=v, a=-0.3))
  assert seq[0] > 51 and seq[-1] < seq[0] and min(seq) >= 30
  stopped = brakes(d.run(-0.51, 1.5, state="stopping", v=0.0))
  assert stopped[-1] == 51  # the settle rises to the hold, none of the creep brake at standstill


def test_no_creep_brake_on_the_bolt_or_at_standstill(runtime, monkeypatch):
  bolt = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_BOLT_EUV, True), StopCreepBrake=300)
  bolt.run(-0.43, 1.0, v=0.4, a=-0.1)
  assert not bolt.c.smooth_stop and bolt.c.creep_brake(SimpleNamespace(out=SimpleNamespace(standstill=False, vEgo=0.4)),
                                                       -0.43) == 0
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopCreepBrake=300)
  assert d.c.creep_brake(SimpleNamespace(out=SimpleNamespace(standstill=True, vEgo=0.0)), -0.5) == 0


def test_wheels_turning_again_get_the_hold_at_once_and_a_stop_settles_once(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  eased_to_the_stop(d)
  assert max(brakes(d.run(-0.5, 0.2, state="stopping", v=0.0))) < 50  # settling
  assert brakes(d.run(-0.5, 0.08, state="stopping", v=0.2, a=0.1)) == [50, 50]  # rolling again: the hold at once
  assert set(brakes(d.run(-0.5, 0.6, state="stopping", v=0.0))) == {50}  # standstill again: no second settle


def test_soft_hold_ends_the_settle_at_once(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  eased_to_the_stop(d)
  d.run(-0.5, 0.12, state="stopping", v=0.0)
  assert min(brakes(d.run(-0.5, 0.2, state="stopping", v=0.0, soft_hold=1))) >= 50


@pytest.mark.parametrize("pitch", [0.05, -0.05])
def test_on_a_steep_road_the_hold_comes_at_standstill(runtime, monkeypatch, pitch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  for v in (1.0, 0.6, 0.2):
    d.run(-0.5, 0.2, state="stopping", v=v, a=-0.3, pitch=pitch)
  assert set(brakes(d.run(-0.5, 0.3, state="stopping", v=0.0, pitch=pitch))) == {50}


def test_no_settle_without_easing_or_for_a_strong_hold(runtime, monkeypatch):
  off = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopBrakeEase=0)
  off.run(-0.2, 1.0, v=1.0)  # pid braking 20
  off.run(-0.5, 0.2, state="stopping", v=0.3)
  assert set(brakes(off.run(-0.5, 0.3, state="stopping", v=0.0))[1:]) == {50}
  strong = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(strong, accel=-1.0)
  strong.run(-1.0, 0.3, state="stopping", v=0.4, a=-0.3)
  assert set(brakes(strong.run(-1.0, 0.3, state="stopping", v=0.0))) == {100}  # above STOP_SMOOTH_MAX_BRAKE


def test_easing_ends_for_the_stop_when_the_car_stops_slowing(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  assert brakes(d.run(-0.5, 0.2, state="stopping", v=0.4, a=-0.3))[-1] == 40
  rolling = brakes(d.run(-0.5, 0.6, state="stopping", v=0.4, a=0.1))  # a downhill: not slowing for 0.32 s
  assert rolling[-1] == 50 and rolling == sorted(rolling)  # back to the stopping brake, joined up
  assert set(brakes(d.run(-0.5, 0.2, state="stopping", v=0.3, a=-0.3))) == {50}  # until the car has stopped
  d.run(-0.5, 0.2, state="stopping", v=0.0)
  d.run(0.3, 0.5, v=1.5)
  into_a_stop(d)
  assert brakes(d.run(-0.5, 0.2, state="stopping", v=0.4, a=-0.3))[-1] == 40  # the next stop eases again


def test_no_easing_when_off_strong_or_on_an_ev(runtime, monkeypatch):
  off = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopBrakeEase=0)
  into_a_stop(off)
  assert set(brakes(off.run(-0.5, 0.3, state="stopping", v=0.4, a=-0.3))) == {50}
  strong = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(strong, accel=-1.0)
  assert set(brakes(strong.run(-1.0, 0.3, state="stopping", v=0.4, a=-0.3))) == {100}  # above STOP_SMOOTH_MAX_BRAKE
  ev = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_BOLT_EUV, True), **EASE)
  into_a_stop(ev)
  assert set(brakes(ev.run(-0.5, 0.3, state="stopping", v=0.4, a=-0.3))[1:]) == {50}



def test_a_creeping_or_noisy_car_ends_easing(runtime, monkeypatch):
  """Codex review R1: aEgo 0 (creeping) or accelerating with small negative noise must still end easing."""
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  assert brakes(d.run(-0.5, 0.6, state="stopping", v=0.4, a=0.0))[-1] == 50
  noisy = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(noisy)
  out = []
  for _ in range(6):
    out += brakes(noisy.run(-0.5, 0.12, state="stopping", v=0.4, a=0.1))
    out += brakes(noisy.run(-0.5, 0.04, state="stopping", v=0.4, a=-0.1))
  assert out[-1] == 50


def test_a_stop_that_takes_too_long_ends_easing(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  assert brakes(d.run(-0.5, 4.0, state="stopping", v=0.4, a=-0.3))[-1] == 40
  assert brakes(d.run(-0.5, 1.6, state="stopping", v=0.4, a=-0.3))[-1] == 50  # past 5 s of easing


def test_no_easing_again_after_standstill_in_the_same_stop(runtime, monkeypatch):
  """Codex review R2: the wheel speed going around the standstill threshold must not toggle the hold and easing."""
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  d.run(-0.5, 0.2, state="stopping", v=0.2, a=-0.3)
  seq = []
  for v in (0.0, 0.09, 0.0, 0.09, 0.0):
    seq += brakes(d.run(-0.5, 0.2, state="stopping", v=v, a=-0.1))
  assert seq[-1] == 50 and min(seq[seq.index(50):]) == 50


def test_an_unreadable_setting_turns_easing_off_and_commands_go_on(runtime, monkeypatch):
  """Codex review R3: read through Params.get (None when unreadable), never get_int's C++ parse."""
  from opendbc.car.gm.carcontroller import read_int_param

  class Raising:
    def get(self, key):
      raise RuntimeError("bad")
  assert read_int_param(Raising(), "StopBrakeEase") is None
  assert read_int_param({"StopBrakeEase": None}, "StopBrakeEase") is None
  assert read_int_param({"StopBrakeEase": 35}, "StopBrakeEase") == 35
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopBrakeEase="x", StopBrakeEaseSpeed=4)
  into_a_stop(d)
  assert set(brakes(d.run(-0.5, 0.3, state="stopping", v=0.4, a=-0.3))) == {50}


def test_a_stronger_hold_or_a_steep_road_ends_the_settle_at_once(runtime, monkeypatch):
  """Codex review 2026-11-26 R1: the hold limit and the pitch were only checked when the settle started."""
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  eased_to_the_stop(d)
  assert max(brakes(d.run(-0.5, 0.12, state="stopping", v=0.0))) < 50  # settling
  assert brakes(d.run(-1.0, 0.04, state="stopping", v=0.0)) == [100]  # a stronger stop request: at once
  steep = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(steep)
  eased_to_the_stop(steep)
  assert max(brakes(steep.run(-0.5, 0.12, state="stopping", v=0.0))) < 50
  assert brakes(steep.run(-0.5, 0.04, state="stopping", v=0.0, pitch=0.031)) == [50]  # the road tilts: at once


def test_a_stop_whose_easing_was_given_up_gets_the_hold_at_standstill(runtime, monkeypatch):
  """Codex review 2026-11-26 R2: easing ended for a creep (aEgo 0), then standstill kept 41 for 0.48 s."""
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **EASE)
  into_a_stop(d)
  d.run(-0.5, 0.2, state="stopping", v=0.4, a=-0.3)
  given_up = brakes(d.run(-0.5, 0.32, state="stopping", v=0.2, a=0.0))
  assert given_up[-1] > given_up[0]  # easing ended, the brake is joining back up
  assert set(brakes(d.run(-0.5, 0.3, state="stopping", v=0.0))) == {50}


# ---------------------------------------------------------------------------------------------------------------------
# Easing off gradually, and only while the car keeps slowing (user report 2026-12-23, Traverse 0000033b--ac1f505ba2--1)

STRONG_EASE = dict(StopBrakeEase=90, StopBrakeEaseSpeed=4, StopCreepBrake=85, StopBrakeSettleTime=300)


def steps(sent, seq):
  return [b2 - b1 for b1, b2 in zip([sent] + seq, seq)]


@pytest.mark.parametrize("accel,sent", [(-0.45, 59), (-0.55, 70)])
def test_the_brake_is_let_go_gradually_on_entering_the_stop(runtime, monkeypatch, accel, sent):
  """90 % easing cut the brake 59 -> 30 in the first stopping command at 1.5 km/h."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  before = brakes(d.run(accel, 1.0, v=0.42, a=-0.4))[-1]
  assert abs(before - sent) <= 6
  seq = brakes(d.run(-0.5, 0.6, state="stopping", v=0.40, a=-0.4))
  assert seq == sorted(seq, reverse=True) and seq[-1] <= 35  # the setting is still reached
  assert min(steps(before, seq)) >= -(before - 30) / 4 - 1  # a quarter of the gap at most
  assert seq.index(seq[-1]) >= 5


@pytest.mark.parametrize("car, back_by", [(CAR.CHEVROLET_TRAVERSE, 3), (CAR.CHEVROLET_EQUINOX, 2), (None, 2)])
def test_a_car_that_slows_too_little_gets_brake_back_before_it_rolls_on(runtime, monkeypatch, car, back_by):
  d = malibu_drive(runtime, monkeypatch, **STRONG_EASE) if car is None else \
    _Drive(runtime, monkeypatch, build_cp(runtime, car, True), **STRONG_EASE)
  d.run(-0.45, 1.0, v=0.42, a=-0.4)
  low = brakes(d.run(-0.5, 0.4, state="stopping", v=0.36, a=-0.3))[-1]
  back = brakes(d.run(-0.5, 0.32, state="stopping", v=0.33, a=-0.12))  # slowing, but hardly
  assert back == sorted(back) and set(steps(low, back)) == {back_by}  # gently, not one 30 -> 48 step
  held = brakes(d.run(-0.5, 0.32, state="stopping", v=0.28, a=-0.3))  # it bites: no more, and none is let go again
  assert set(held) == {back[-1]}


def test_brake_that_is_beginning_to_work_is_not_added_to(runtime, monkeypatch):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  d.run(-0.45, 1.0, v=0.42, a=-0.4)
  d.run(-0.5, 0.4, state="stopping", v=0.36, a=-0.3)
  back = brakes(d.run(-0.5, 0.2, state="stopping", v=0.33, a=-0.05))[-1]
  seq = []
  for a in (-0.08, -0.11, -0.14, -0.17):  # still weak, but better every command
    seq += brakes(d.run(-0.5, 0.04, state="stopping", v=0.31, a=a))
  assert set(seq) == {back}


def test_easing_starts_over_in_the_next_stop(runtime, monkeypatch):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  for _ in range(2):
    d.run(-0.45, 1.0, v=0.42, a=-0.4)
    assert brakes(d.run(-0.5, 0.6, state="stopping", v=0.36, a=-0.3))[-1] <= 32
    assert brakes(d.run(-0.5, 0.24, state="stopping", v=0.33, a=-0.1))[-1] > 36
    d.run(-0.5, 0.4, state="stopping", v=0.0)
    d.run(0.4, 1.0, state="starting", v=0.5, a=0.5)


@pytest.mark.parametrize("v", [0.21, 0.3])
def test_easing_is_finished_when_the_wheels_stop_reading_first(runtime, monkeypatch, v):
  """The wheel speed reads 0 below 0.75 km/h, 0.4-0.5 s before the car stops: a stop entered that late still ends on the
  eased brake instead of on what was sent a command or two into easing (or, above the hold, on that for good)."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  before = brakes(d.run(-0.7, 1.0, v=v, a=-0.6))[-1]
  first = brakes(d.run(-0.5, 0.04, state="stopping", v=v, a=-0.6))
  stopped = brakes(d.run(-0.5, 1.0, state="stopping", v=0.0))
  assert first[-1] > 55 and stopped == sorted(stopped, reverse=True)
  assert stopped[-1] == 30 and stopped.index(30) * 0.04 <= 0.5
  assert min(steps(before, first + stopped)) >= -20


def test_without_easing_the_stop_is_unchanged(runtime, monkeypatch):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **dict(STRONG_EASE, StopBrakeEase=0))
  d.run(-0.9, 1.0, v=0.42, a=-0.4)
  assert len(set(brakes(d.run(-0.5, 0.4, state="stopping", v=0.40, a=0.0)))) == 1  # the request at once, never raised


def test_a_strong_request_while_easing_goes_on_at_once(runtime, monkeypatch):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  d.run(-0.45, 1.0, v=0.42, a=-0.4)
  assert brakes(d.run(-0.5, 0.4, state="stopping", v=0.40, a=-0.4))[-1] < 40
  assert brakes(d.run(-1.5, 0.04, state="stopping", v=0.40, a=-0.4))[-1] >= 150


def test_a_weak_but_improving_car_is_not_eased_any_further(runtime, monkeypatch):
  """Codex review 2026-12-23: aEgo -0.07 ... -0.14, a little better every command, was eased 59 -> 30 all the same."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  sent = brakes(d.run(-0.45, 1.0, v=0.42, a=-0.07))[-1]
  seq = []
  for a in (-0.07, -0.08, -0.10, -0.12, -0.14, -0.16, -0.18):
    seq += brakes(d.run(-0.5, 0.04, state="stopping", v=0.40, a=a))
  assert set(seq) == {sent}


def stop_while_easing(d, v=0.42, accel=-0.5):
  d.run(-0.55, 1.0, v=v, a=-0.5)
  return brakes(d.run(accel, 0.08, state="stopping", v=v, a=-0.5))[-1]  # easing, not done yet


def test_a_hold_reached_while_rolling_is_not_let_go_at_standstill(runtime, monkeypatch):
  """Codex review 2026-12-23: the Malibu's hold (200), reached near the stop after easing ended, was eased on to 33 at
  standstill, down to the target from before."""
  d = malibu_drive(runtime, monkeypatch, **EASE)
  malibu_near_the_stop(d)
  assert brakes(d.run(-0.5, 2.0, state="stopping", v=0.09, a=-0.3))[-1] == 200
  assert set(brakes(d.run(-0.5, 2.0, state="stopping", v=0.0))) == {200}


@pytest.mark.parametrize("between", ["reverse", "strong", "soft_hold", "steep"])
def test_an_interrupted_easing_is_not_taken_up_again_at_standstill(runtime, monkeypatch, between):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  assert stop_while_easing(d) > 45
  if between == "reverse":
    held = brakes(d.run(-0.5, 0.2, state="stopping", v=-0.12, standstill=False))[-1]
  elif between == "strong":
    held = min(brakes(d.run(-1.2, 0.2, state="stopping", v=0.3, a=-0.5))[-1], 80)
  elif between == "soft_hold":
    held = brakes(d.run(-0.5, 0.2, state="stopping", v=0.0, soft_hold=1))[-1]
  else:
    held = brakes(d.run(-0.5, 0.2, state="stopping", v=0.0, pitch=0.05))[-1]
  assert held >= 50
  assert min(brakes(d.run(-0.5, 2.0, state="stopping", v=0.0))) >= 50


@pytest.mark.parametrize("settle", [0, 4, 12])
def test_a_short_settle_time_does_not_drop_the_brake_in_one_step(runtime, monkeypatch, settle):
  """Codex review 2026-12-23: with StopBrakeSettleTime 0 the brake fell 68 -> 40 when the settle ended mid-easing."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True),
             **dict(STRONG_EASE, StopBrakeSettleTime=settle, StopCreepBrake=160))
  before = brakes(d.run(-0.8, 1.0, v=0.22, a=-0.5))[-1]
  seq = brakes(d.run(-0.4, 0.04, state="stopping", v=0.22, a=-0.5)) + brakes(d.run(-0.4, 1.5, state="stopping", v=0.0))
  assert min(steps(before, seq)) >= -(before - 30) / 4 - 1
  assert set(seq[-10:]) == {40}  # and the hold in the end


def test_the_malibu_settles_when_the_wheels_stop_reading_above_the_near_stop_speed(runtime, monkeypatch):
  """Codex review 2026-12-23: the brake given back while the car slowed too little (42) was above the stopping brake (41)
  when standstill came with vEgo still over 0.1 m/s, so nothing settled and the next command was the hold, 200."""
  d = malibu_drive(runtime, monkeypatch, **EASE)
  d.run(-0.5, 1.0, v=0.42, a=-0.4)
  d.run(-0.5, 0.6, state="stopping", v=0.36, a=-0.4)
  before = brakes(d.run(-0.5, 0.4, state="stopping", v=0.22, a=-0.1))[-1]
  assert before > 33
  seq = brakes(d.run(-0.5, 0.04, state="stopping", v=0.17, standstill=True))
  seq += brakes(d.run(-0.5, 2.0, state="stopping", v=0.05, standstill=True))
  assert max(steps(before, seq)) <= 20
  assert seq[-1] == 200
  assert seq.index(200) * 0.04 >= 0.4


@pytest.mark.parametrize("creep", [0, 85])
@pytest.mark.parametrize("a_ego", [-0.12, -0.18])
def test_the_malibu_settles_when_it_slows_too_little_to_be_eased_at_all(runtime, monkeypatch, a_ego, creep):
  """Codex review 2026-12-23: weak from the first stopping command on, nothing was eased, so nothing settled: 62 -> 200."""
  d = malibu_drive(runtime, monkeypatch, **dict(EASE, StopCreepBrake=creep))
  d.run(-0.5, 1.0, v=0.35, a=-0.3)
  before = brakes(d.run(-0.5, 0.2, state="stopping", v=0.3, a=a_ego))[-1]
  assert before > 33
  seq = brakes(d.run(-0.5, 2.0, state="stopping", v=0.0))
  assert max(steps(before, seq)) <= 20
  assert seq[-1] == 200 and seq.index(200) * 0.04 >= 0.4


# ---------------------------------------------------------------------------------------------------------------------
# The creep brake growing past STOP_SMOOTH_MAX_BRAKE, and a stop begun with next to no brake (user request 2026-12-24)

def crossing(d, accel=-0.61, *, v=1.05, a=-0.35, until=0.22):
  """A stop at a steady deceleration, from the creep brake's first counts to just above the wheel speed's end."""
  d.run(accel, 1.0, v=v, a=a)
  seq = []
  while v > until:
    seq += brakes(d.run(accel, 0.04, state="stopping", v=v, a=a))
    v += a * 0.04
  return seq


def test_the_growing_creep_brake_does_not_end_an_easing_under_way(runtime, monkeypatch):
  """00000345 01:31:09: request 61, creep brake 16 -> 21. At 81 easing and the joined-up rise both let go: 47 -> 81."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  seq = crossing(d)
  assert max(steps(seq[0], seq)) <= 3 and seq[-1] <= 35
  assert max(brakes(d.run(-0.61, 1.0, state="stopping", v=0.0))) <= 35  # and it settles from there


def test_a_request_over_the_limit_by_itself_is_still_not_eased(runtime, monkeypatch):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  seq = crossing(d, accel=-0.85)
  assert min(seq) >= 85 and seq == sorted(seq)
  d.run(0.3, 0.5, v=1.5)
  assert crossing(d)[-1] <= 35
  assert brakes(d.run(-0.85, 0.04, state="stopping", v=0.22, a=-0.35))[-1] >= 85  # nor one that grows over it


def test_an_easing_is_not_begun_above_the_limit(runtime, monkeypatch):
  """Entering with request and creep brake already over it: the stopping brake is reached, none is let go."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **STRONG_EASE)
  d.run(-0.65, 1.0, v=0.5, a=-0.5)
  seq = brakes(d.run(-0.65, 0.6, state="stopping", v=0.45, a=-0.5))
  assert min(seq) >= 80


@pytest.mark.parametrize("sent", [0, 20])
def test_a_stop_begun_with_hardly_any_brake_waits_for_the_brake_to_bite(runtime, monkeypatch, sent):
  """00000341 21:27:04: 1.4 km/h, aEgo 0. The car answers the 30 counts late; easing was called off before: 24 -> 72."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **dict(STRONG_EASE, StopCreepBrake=0))
  d.run(-sent / 100, 1.0, v=0.4, a=0.0)
  seq = brakes(d.run(-0.5, 0.48, state="stopping", v=0.4, a=0.02))
  for a in (-0.02, -0.06, -0.10, -0.15, -0.2, -0.25, -0.3, -0.3, -0.3):
    seq += brakes(d.run(-0.5, 0.04, state="stopping", v=0.35, a=a))
  assert not d.c.stop_ease_given_up and max(steps(sent, seq)) <= 8


def test_a_car_that_does_not_answer_the_brake_still_ends_easing(runtime, monkeypatch):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **dict(STRONG_EASE, StopCreepBrake=0))
  d.run(0.0, 1.0, v=0.4, a=0.0)
  seq = brakes(d.run(-0.5, 1.2, state="stopping", v=0.4, a=0.02))
  assert seq[-1] == 50 and seq == sorted(seq)


@pytest.mark.parametrize("car", [CAR.CHEVROLET_EQUINOX, CAR.CHEVROLET_TRAILBLAZER])
def test_the_changes_for_the_traverse_stay_on_the_traverse(runtime, monkeypatch, car):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, car, True), **STRONG_EASE)
  assert max(steps(0, crossing(d)[5:])) > 30  # as before
  d = _Drive(runtime, monkeypatch, build_cp(runtime, car, True), **dict(STRONG_EASE, StopCreepBrake=0))
  d.run(0.0, 1.0, v=0.4, a=0.0)
  d.run(-0.5, 0.4, state="stopping", v=0.4, a=0.02)
  assert d.c.stop_ease_given_up


@pytest.mark.parametrize("ease", [0, 90])
def test_a_brake_over_the_limit_that_was_never_eased_goes_on_at_once(runtime, monkeypatch, ease):
  """Request 62 + creep brake 24 = 86 with nothing eased in this stop: not one command later (Codex review 2026-12-24)."""
  cp = build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True)
  d = _Drive(runtime, monkeypatch, cp, **dict(STRONG_EASE, StopBrakeEase=ease, StopCreepBrake=100))
  d.run(0.2, 1.0, v=0.4)
  assert set(brakes(d.run(-0.62, 0.6, state="stopping", v=0.4, a=-0.35))) == {86}


def test_soft_hold_while_rolling_is_not_delayed_over_the_limit(runtime, monkeypatch):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **dict(STRONG_EASE, StopCreepBrake=200))
  d.run(0.0, 1.0, v=0.08, long_active=False)
  assert min(brakes(d.run(-0.42, 0.4, state="stopping", v=0.08, soft_hold=2, standstill=False))) >= 85


def test_soft_hold_does_not_wait_for_the_brake_to_bite(runtime, monkeypatch):
  """Codex review 2026-12-24: soft hold taken at 0.3 km/h reached its brake 0.32 s later than before."""
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True),
             StopBrakeEase=30, StopBrakeEaseSpeed=4, StopCreepBrake=100, StopBrakeSettleTime=48)
  d.run(0.0, 1.0, v=0.095, long_active=False)
  seq = brakes(d.run(-0.42, 0.8, state="stopping", v=0.095, a=0.0, soft_hold=1, standstill=False))
  assert seq.index(max(seq)) <= 14 and max(seq) >= 65


def test_easing_turned_off_during_a_stop_no_longer_holds_the_brake_back(runtime, monkeypatch):
  d = _Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True),
             **dict(STRONG_EASE, StopBrakeEase=30, StopCreepBrake=100))
  d.run(-0.5, 1.0, v=0.4, a=0.0)
  d.run(-0.5, 0.08, state="stopping", v=0.4, a=0.0)
  assert d.c.stop_ease_applied
  d.c.stop_ease_pct = 0
  assert brakes(d.run(-0.62, 0.04, state="stopping", v=0.4, a=0.0))[-1] == 86


# ---------------------------------------------------------------------------------------------------------------------
# A Traverse start that waits for the plan (longcontrol.py START_PLAN_MIN_ACCEL, user request 2026-12-24): the state is
# starting, the request is the plan's

@pytest.mark.parametrize("accel", [-0.1, -0.35, -1.1])
def test_a_waiting_start_brakes_as_pid_does(runtime, monkeypatch, accel):
  sent = {}
  for state in ("starting", "pid"):
    d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), StopCreepBrake=100)
    sent[state] = brakes(d.run(accel, 0.4, state=state, v=0.38))
  assert sent["starting"] == sent["pid"] and sent["starting"][-1] > -100 * accel  # with the creep brake


def test_other_starts_get_no_creep_brake(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAILBLAZER, True), StopCreepBrake=100)
  assert set(brakes(d.run(-0.35, 0.4, state="starting", v=0.38))) == {35}


def auto_resume_drive(runtime, blocks, plan_accel=0., start_guard=False):
  """(gas, brake) of every 25 Hz command and the RES presses of blocks (commands, state, accel, lead relative speed), at a
  standstill 7.5 m behind the lead with gas 100 and brake 10 asked for."""
  import opendbc.car.gm.auto_resume as auto_resume
  CP = build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True)
  resume = auto_resume.GMAutoResume(CP, runtime.controller.CarControllerParams(CP))
  resume._update_params = lambda: None
  resume.auto_resume_enabled, resume.accel_force, resume.resumeDelay_time = True, 1346, 0.06
  sent, frame = [], 1000
  for commands, state, accel, vrel in blocks:
    resume._update_lead = lambda vrel=vrel: vars(resume).update(lead_present=True, lead_distance=7.5, lead_vrel=vrel,
                                                                plan_accel=plan_accel, start_guard_hold=start_guard)
    for _ in range(commands):
      out = SimpleNamespace(vEgo=0., standstill=True, brakePressed=False, gasPressed=False,
                            cruiseState=SimpleNamespace(enabled=True, standstill=False))
      cc = SimpleNamespace(enabled=True, longActive=True, cruiseControl=SimpleNamespace(resume=False),
                           actuators=SimpleNamespace(longControlState=getattr(auto_resume.LongCtrlState, state), accel=accel))
      pressed = []
      gas, brake, *_ = resume.update(cc, SimpleNamespace(out=out), frame, 100, 10, False, pressed.append, False)
      sent.append((gas, brake, len(pressed)))
      frame += 4
  return sent


def test_auto_resume_holds_res_and_the_gas_pulse_while_the_start_waits(runtime):
  stop = (40, "stopping", -0.5, 0.)
  waiting = auto_resume_drive(runtime, [stop, (20, "starting", -0.1, 0.6)])[40:]
  assert set(waiting) == {(100, 10, 0)}
  started = auto_resume_drive(runtime, [stop, (20, "starting", 1.0, 0.6)])[40:]
  assert max(gas for gas, _, _ in started) == 1346 and sum(res for _, _, res in started) > 0  # as before


def test_auto_resume_wakes_the_ecm_while_the_car_creeps(runtime):
  """creep_start.py asks for 0 until the car rolls: the RES goes out, the gas pulse waits for the start's whole request."""
  blocks = [(40, "stopping", -0.5, 0.), (20, "starting", 0., 0.6), (5, "starting", 0.6, 0.6)]
  sent = auto_resume_drive(runtime, blocks, plan_accel=0.3)[40:]
  assert {gas for gas, _, _ in sent} == {100} and sum(res for _, _, res in sent) > 0
  # Codex review 2026-12-25 R11: no plan to go yet, or a red light just read
  assert not sum(res for _, _, res in auto_resume_drive(runtime, blocks[:2], plan_accel=0.1)[40:])
  assert not sum(res for _, _, res in auto_resume_drive(runtime, blocks, plan_accel=0.3, start_guard=True)[40:])


def test_auto_resume_sends_no_gas_pulse_into_the_next_stop(runtime):
  """Codex review 2026-12-25 R13: 1346 with the brake on, when the plan stopped again inside the resume window."""
  sent = auto_resume_drive(runtime, [(40, "stopping", -0.5, 0.), (25, "starting", 0., 0.6), (20, "stopping", -0.5, 0.6)], plan_accel=0.3)
  assert max(gas for gas, _, _ in sent) == 100


def test_auto_resume_that_cannot_read_the_plan_does_not_start(runtime):
  """Codex review 2026-12-25 R12."""
  import opendbc.car.gm.auto_resume as auto_resume
  CP = build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True)
  resume = auto_resume.GMAutoResume(CP, runtime.controller.CarControllerParams(CP))

  def broken(timeout):
    raise RuntimeError
  resume.sm = SimpleNamespace(update=broken)
  resume.refresh_plan(1)
  assert resume.start_guard_hold and not resume.lead_present


@pytest.mark.parametrize("wait", [1, 2, 3, 5, 9])
def test_auto_resume_goes_on_from_the_wait_as_from_a_start(runtime, wait):
  """Codex review 2026-12-24 R4: a stop right after the wait lost its brake for six commands, as the creep release opened
  only then. The windows and timers run in the wait as in a start."""
  runs = [auto_resume_drive(runtime, [(40, "stopping", -0.5, 0.), (wait, "starting", accel, 0.5), (8, "stopping", -0.3, 0.5),
                                      (20, "stopping", -0.5, 0.), (20, "starting", 1.0, 0.6)])[40 + wait:] for accel in (0.05, 1.0)]
  assert runs[0] == runs[1]
