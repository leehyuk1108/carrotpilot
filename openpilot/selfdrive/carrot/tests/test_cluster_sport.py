"""HUD layout 3's sport screen: both pedals at a standstill arm it, letting the brake go runs the clock to 100 km/h."""
import math
import os
import struct
import sys
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cluster_layout3 as L3
import cluster_reverse as RV
import cluster_sport as SP
from cluster_models import ClusterAlert, HudLaunchCar, HudLaunchInput, HudVehicleInfo
from test_cluster_layout3 import base_state, renderer_class  # noqa: F401  (the fixture)

RENDER = pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")


def steady(accel: float, at: float = 0.0):
  """Speed (m/s) of a car that pulls away at `at` with a constant acceleration."""
  return lambda t: max(0.0, accel * (t - at))


class Drive:
  """Feeds a timer the readings of a car, `hz` a second, the comma's clock 5000 s ahead of the screen's."""

  def __init__(self, hz: float = 20.0, offset: float = 0.0, gear: str = "D"):
    self.timer = SP.LaunchTimer()
    self.step, self.n, self.offset, self.gear = 1.0 / hz, 0, offset, gear
    self.phases = [SP.OFF]

  @property
  def t(self) -> float:
    return self.offset + self.n * self.step

  def to(self, end: float, speed=0.0, gas=0.0, brake=False, gear: str | None = None, reading: bool = True) -> "Drive":
    """speed, gas and brake: values, or functions of the time."""
    self.gear = gear or self.gear
    while self.t + self.step <= end + 1e-9:
      self.n += 1
      v, g, b = (x(self.t) if callable(x) else x for x in (speed, gas, brake))
      at = HudLaunchInput(5000.0 + self.t, v, v == 0.0, g > 0.03, bool(b), g) if reading else None
      self.timer.update(at, self.gear, self.t)
      if self.timer.phase != self.phases[-1]:
        self.phases.append(self.timer.phase)
    return self

  def armed(self, until: float = 2.0) -> "Drive":
    return self.to(until - 1.0, brake=True).to(until, gas=1.0, brake=True)


# --- the start and the times ---------------------------------------------------------------------------------------------
@pytest.mark.parametrize("hz", (20.0, 100.0))
@pytest.mark.parametrize("late", (0.0, 0.3, 0.6, 0.9))
def test_times_come_from_the_stamps_not_from_the_readings_rate(hz, late):
  """4 m/s^2 from the moment the brake goes: 0-60 in 4.13 s, 0-100 in 6.91 s, wherever the readings fall."""
  go = 2.0
  car = Drive(hz, offset=late / hz).to(1.0, brake=True)
  car.to(12.0, speed=steady(4.0, go), gas=1.0, brake=lambda t: t < go)
  assert car.phases == [SP.OFF, SP.READY, SP.RUN, SP.DONE]
  record, off = car.timer.record, 0.5 / hz + 0.002
  assert record.first_s == pytest.approx(59.5 / 3.6 / 4.0, abs=off)
  assert record.final_s == pytest.approx(99.5 / 3.6 / 4.0, abs=off)
  assert record.final_s - record.first_s == pytest.approx(40 / 3.6 / 4.0, abs=0.002), "between two crossings: exact"


def test_the_clock_runs_from_the_brake_and_needs_no_reading_to_move():
  car = Drive().armed()
  assert (car.timer.phase, car.timer.elapsed(car.t)) == (SP.READY, 0.0)
  car.to(3.0, speed=steady(4.0, 2.0), gas=1.0)
  assert car.timer.phase == SP.RUN
  assert car.timer.elapsed(3.0) == pytest.approx(1.0, abs=0.026)
  assert car.timer.elapsed(3.033) - car.timer.elapsed(3.0) == pytest.approx(0.033), "a frame between two readings"


def test_both_pedals_must_be_down_together_and_standing():
  assert Drive().to(1.0, brake=True).to(1.2, gas=1.0, brake=True).to(3.0, brake=True).phases == [SP.OFF], "a foot changing over"
  assert Drive().to(3.0, speed=2.0, gas=1.0, brake=True).phases == [SP.OFF], "rolling"
  assert Drive().to(3.0, gas=0.0, brake=True).phases == [SP.OFF]
  assert Drive().armed().timer.phase == SP.READY


def test_letting_go_of_the_accelerator_leaves_the_waiting_screen():
  car = Drive().armed().to(3.0, brake=True)
  assert car.timer.phase == SP.READY, "a moment to press again"
  assert car.to(4.0, brake=True).timer.phase == SP.OFF
  assert Drive().armed().to(4.0).timer.phase == SP.OFF, "both off"
  # brake off first, the accelerator a moment later: the clock starts at the accelerator
  car = Drive().armed().to(2.4).to(3.4, speed=steady(4.0, 2.4), gas=1.0)
  assert car.timer.phase == SP.RUN
  assert car.timer.elapsed(3.4) == pytest.approx(1.0, abs=0.026)


def test_flooring_it_from_a_standstill_is_timed_from_the_press():
  """Without the brake: the pedal goes down over a second, and the time counts from its first touch."""
  car = Drive().to(1.0, brake=True).to(1.3)
  car.to(9.0, speed=steady(4.0, 1.5), gas=lambda t: min(1.0, t - 1.3))
  assert car.phases == [SP.OFF, SP.RUN, SP.DONE], "it never waited"
  assert car.timer.record.final_s == pytest.approx(0.2 + 99.5 / 3.6 / 4.0, abs=0.06)


def test_an_everyday_start_shows_nothing():
  """The hardest one of 90 recorded took 0.40 of the pedal; flooring it later, on the move, is not a start from a
  standstill: it is timed from there."""
  assert Drive().to(1.0, brake=True).to(9.0, speed=steady(1.5, 1.2), gas=0.40).phases == [SP.OFF]
  car = Drive().to(1.0, brake=True).to(5.0, speed=steady(1.5, 1.2), gas=0.2)
  assert car.phases == [SP.OFF]
  car.to(12.0, speed=steady(1.5, 1.2), gas=1.0)
  assert car.timer.from_mps == pytest.approx(1.5 * 3.825, abs=0.1) and car.timer.elapsed(12.0) == pytest.approx(7.0, abs=0.03)


@pytest.mark.parametrize("gas, comes", ((0.5, False), (0.69, False), (0.84, False), (0.97, True), (1.0, True)))
def test_only_a_floored_accelerator_brings_it_up(gas, comes):
  """Asked for by the user (2026-12-30): with half of the pedal it came 18 times in 35 minutes of an Avante's logs."""
  assert (SP.RUN in Drive().to(5.0, speed=20.0, gas=0.1).to(8.0, speed=rolling(3.0, 5.0, 20.0), gas=gas).phases) == comes
  assert (SP.RUN in Drive().to(1.0, brake=True).to(1.3).to(4.0, speed=steady(3.0, 1.5), gas=gas).phases) == comes
  assert (SP.READY in Drive().to(1.0, brake=True).to(2.0, gas=gas, brake=True).phases) == comes


@pytest.mark.parametrize("hz", (5.0, 20.0, 100.0))
def test_a_foot_that_wavers_on_the_floor_keeps_it_armed(hz):
  """Found in review: between 89 and 91% it was no longer armed after 1.5 s, and letting the brake go at 89% started nothing."""
  waver = lambda t: 0.89 if round(t * hz) % 2 else 0.91  # noqa: E731
  car = Drive(hz).to(1.0, brake=True).to(1.6, gas=0.97, brake=True).to(6.0, gas=waver, brake=True)
  assert car.phases == [SP.OFF, SP.READY]
  assert car.to(8.0, speed=steady(4.0, 6.0), gas=0.89).phases == [SP.OFF, SP.READY, SP.RUN]
  assert Drive(hz).armed().to(6.0, gas=0.7, brake=True).timer.phase == SP.READY
  assert Drive(hz).armed().to(4.0, gas=0.3, brake=True).timer.phase == SP.OFF, "a light foot does not"


@pytest.mark.parametrize("hz", (5, 20, 100))
@pytest.mark.parametrize("told", (False, True))
def test_a_car_that_tells_its_pedal_late_is_not_one_that_never_does(hz, told):
  """Found in review: an Avante's pedal is down a moment before it says how far, and then 80% was enough to arm it."""
  timer = SP.LaunchTimer()
  for i in range(8 * hz):
    t = i / hz
    if told and t < 0.5:
      timer.update(HudLaunchInput(t, 0.0, True, True, False, 0.2, car="AVANTE"), "D", t)
      continue
    unsaid = 1.0 <= t < 1.0 + (1.0 if told else 1.0 / hz)   # one reading, or a second once it has told
    timer.update(HudLaunchInput(t, 0.0, True, t >= 1.0, True, None if unsaid else 0.8 if t >= 1.0 else 0.0, car="AVANTE"), "D", t)
    assert timer.phase == SP.OFF, t
  timer.update(HudLaunchInput(8.0, 0.0, True, False, True, 0.0, car="COROLLA"), "D", 8.0)
  for i in range(1, hz):
    timer.update(HudLaunchInput(8.0 + i / hz, 0.0, True, True, True, None, car="COROLLA"), "D", 8.0 + i / hz)
  assert timer.phase == SP.READY, "another car, which never tells"


@pytest.mark.parametrize("hz", (5, 20, 100))
def test_a_change_up_is_one_run_without_knowing_the_pedal(hz):
  """Found in review: the pull fell to 1.7 m/s^2 for a second with the foot down, and one press made two runs."""
  timer, phases = SP.LaunchTimer(), [SP.OFF]
  for i in range(int(5.5 * hz)):
    t = i / hz
    v = 4.0 + 4.5 * min(1.0, max(0.0, t - 1.0)) + 1.7 * min(1.7, max(0.0, t - 2.0)) + 4.5 * max(0.0, t - 3.7)
    timer.update(HudLaunchInput(t, v, False, t >= 1.0, False, None), "D", t)
    if timer.phase != phases[-1]:
      phases.append(timer.phase)
  assert phases == [SP.OFF, SP.RUN]


@pytest.mark.parametrize("hz", (5, 20, 100))
def test_a_reading_without_the_depth_is_no_foot_off_the_pedal(hz):
  """Found in review: held down past a gap in the data it was a new press, and between the two pedals it was no longer armed."""
  for lost in (2, 3):
    timer = SP.LaunchTimer()
    for i in range(5 * hz):
      t, n = i / hz, i - 2 * hz
      gas = 0.0 if t < 1.0 else None if n == lost else 0.97
      timer.update(HudLaunchInput(t, 20.0, False, t >= 1.0, False, gas) if not 1.0 <= t < 2.0 else None, "D", t)
      assert timer.phase == SP.OFF, t
  timer = SP.LaunchTimer()
  for i in range(6 * hz):
    t, n = i / hz, i - 2 * hz
    gas = 0.0 if t < 1.0 else 0.97 if n < 0 else None if n == 0 else 0.89
    timer.update(HudLaunchInput(t, 0.0, True, t >= 1.0, True, gas), "D", t)
  assert timer.phase == SP.READY


@pytest.mark.parametrize("hz", (5, 20, 100))
def test_a_reading_without_the_depth_says_nothing_of_the_foot(hz):
  """Found in review: as the first one after a gap it was a foot off the pedal, and after a single deep one the pedal held down."""
  timer = SP.LaunchTimer()
  for i in range(6 * hz):
    t = i / hz
    if 2.0 <= t < 2.8:
      timer.update(None, "D", t)
      continue
    gas = 0.0 if t < 1.0 else None if t < 2.8 + 1.5 / hz and t >= 2.8 else 0.97
    timer.update(HudLaunchInput(t, 20.0, False, t >= 1.0, False, gas, engaged=t < 2.0), "D", t)
    assert timer.phase == SP.OFF, t
  timer = SP.LaunchTimer()
  for i in range(4 * hz):
    t, n = i / hz, i - 2 * hz
    gas = 0.1 if n < 0 else 0.97 if n == 0 else None if n <= max(2, 0.15 * hz) else 0.2
    timer.update(HudLaunchInput(t, 20.0, False, True, False, gas), "D", t)
    assert timer.phase == SP.OFF, t


@pytest.mark.parametrize("hz", (20, 100))
def test_a_press_that_says_its_depth_late_is_timed_from_its_first_touch(hz):
  """As an Avante's does; without it no time of such a car would be sure enough for a best."""
  timer = SP.LaunchTimer()
  for i in range(12 * hz):
    t = i / hz
    gas = 0.2 if t < 0.5 else 0.0 if t < 2.0 else None if t < 2.1 else 1.0
    timer.update(HudLaunchInput(t, 4.0 * max(0.0, t - 2.2), t <= 2.2, t < 0.5 or t >= 2.0, 0.5 <= t < 1.5, gas), "D", t)
    if timer.phase == SP.DONE:
      break
  assert timer.record.final_s == pytest.approx(0.2 + 99.5 / 3.6 / 4.0, abs=0.04) and [one.sure for one in timer.results()] == [True, True]


def test_the_rest_of_a_reading_without_the_depth_counts():
  """Found in review: left out as a whole, the brake just under 100 made a best, and so did wheels that spun."""
  def drive(hz=20, **last):
    timer = SP.LaunchTimer()
    for i in range(int(9.2 * hz)):
      t = i / hz
      v = 4.0 * max(0.0, t - 2.0)
      at = HudLaunchInput(t, v, v == 0.0, t >= 1.0, t < 2.0, 1.0 if t >= 1.0 else 0.0)
      if 99.0 / 3.6 < v < 99.5 / 3.6:
        at = replace(at, gas=None, **last)
      timer.update(at, "D", t)
    return timer
  assert [one.sure for one in drive().results()] == [True, True]
  braked = drive(brake_on=True)
  assert braked.phase == SP.DONE and braked.record.final_s is None
  assert not any(one.sure for one in drive(speed_sure=False).results())


@pytest.mark.parametrize("hz", (20, 100))
def test_letting_the_brake_go_without_the_depth_starts_on_time(hz):
  timer = SP.LaunchTimer()
  for i in range(10 * hz):
    t = i / hz
    gas = 0.0 if t < 1.0 else None if 2.0 <= t < 2.1 else 0.97
    timer.update(HudLaunchInput(t, 4.0 * max(0.0, t - 2.0), t <= 2.0, t >= 1.0, t < 2.0, gas), "D", t)
  assert [one.sure for one in timer.results()] == [True, True]
  assert timer.record.final_s == pytest.approx(99.5 / 3.6 / 4.0 + 0.5 / hz, abs=0.02)


@pytest.mark.parametrize("hz", (5, 20, 100))
def test_one_deep_reading_does_not_arm_it(hz):
  """Found in review: at 5 Hz one of 97% and one without the depth did, and a run began with 20%."""
  timer = SP.LaunchTimer()
  for i in range(4 * hz):
    t, n = i / hz, i - hz
    gas = 0.0 if n < 0 else 0.97 if n == 0 else None if n <= max(1, 0.4 * hz) else 0.2
    timer.update(HudLaunchInput(t, max(0.0, t - 1.5), t <= 1.5, n >= 0, t < 1.5, gas), "D", t)
    assert timer.phase == SP.OFF, t


def test_a_press_is_not_made_sure_of_over_seconds_without_the_depth():
  """Found in review: 58 km/h was where it began, and 60 to 100 was not timed."""
  timer = SP.LaunchTimer()
  for i in range(200):
    t = i / 20
    gas = 0.0 if t < 1.0 else 0.97 if t < 1.05 or t >= 3.0 else None
    timer.update(HudLaunchInput(t, 58 / 3.6 + 3.0 * max(0.0, t - 1.0), False, t >= 1.0, False, gas), "D", t)
  assert timer.from_mps * 3.6 == pytest.approx(58 + 2.0 * 3.0 * 3.6, abs=0.6)


@pytest.mark.parametrize("percent", range(40, 91, 5))
def test_exactly_the_setting_is_not_past_it(percent):
  """Found in review: carState's Float32 made 40% 0.400000006."""
  gas = struct.unpack("f", struct.pack("f", percent / 100))[0]
  for value, comes in ((gas, False), (gas + 0.004, True)):
    car = Drive()
    car.timer.need(percent)
    assert (car.to(5.0, speed=20.0, gas=0.1).to(8.0, speed=20.0, gas=value).phases != [SP.OFF]) == comes, value


def test_how_far_down_is_a_setting():
  """Asked for by the user (2026-12-30)."""
  assert [SP.gas_percent(v) for v in (b"50", 90, 40, 5, 100, None, 0, b"0", "x")] == [50, 90, 40, 40, 90, 90, 90, 90, 90]
  for percent in (40, 50, 70, 90):
    for gas in (0.3, 0.45, 0.55, 0.75, 0.97):
      comes = gas > percent / 100
      for car, to in ((Drive(), lambda c, g: c.to(5.0, speed=20.0, gas=0.1).to(8.0, speed=rolling(3.0, 5.0, 20.0), gas=g)),
                      (Drive(), lambda c, g: c.to(1.0, brake=True).to(1.3).to(4.0, speed=steady(3.0, 1.5), gas=g)),
                      (Drive(), lambda c, g: c.to(1.0, brake=True).to(2.0, gas=g, brake=True))):
        car.timer.need(percent)
        assert (to(car, gas).phases != [SP.OFF]) == comes, (percent, gas)


@pytest.mark.parametrize("percent, pull", ((90, 4.0), (70, 3.5), (50, 3.0), (40, 2.75)))
def test_the_setting_counts_without_knowing_the_pedal_too(percent, pull):
  for rolls in (False, True):
    for off, comes in ((-0.2, False), (0.2, True)):
      timer = SP.LaunchTimer()
      timer.need(percent)
      for i in range(100):
        t = i / 20
        v = 5.0 * rolls + (pull + off) * min(1.2, max(0.0, t - 2.0))
        timer.update(HudLaunchInput(t, v, v == 0.0, t >= 2.0, False, None), "D", t)
      assert (timer.run > 0) == comes, (rolls, off)


def test_both_pedals_arm_it_where_the_car_does_not_say_how_far():
  timer = SP.LaunchTimer()
  for i in range(40):
    timer.update(HudLaunchInput(i / 20, 0.0, True, i > 10, True, None), "D", i / 20)
  assert timer.phase == SP.READY


def test_a_slow_display_still_times_a_start():
  """ClusterHudFps goes down to 5, and a reading may be missed at the worst moment: both ways of starting work, and the
  start is no further off than the result says."""
  for hz in (5.0, 6.0, 10.0, 20.0):
    for missed in (False, True):
      def run(gas_from, brake_to, hz=hz, missed=missed):
        car = Drive(hz)
        for _ in range(int(12.0 * hz)):
          t = car.t + car.step
          car.to(t, speed=steady(4.0, 2.0), gas=1.0 if t >= gas_from else 0.0, brake=t < brake_to,
                 reading=not (missed and round(t * hz) == round(2.0 * hz)))
        return car.timer.record
      for record in (run(1.0, 2.0), run(2.0, 2.0)):
        assert record.final_s == pytest.approx(99.5 / 3.6 / 4.0, abs=record.off_s + 0.02), (hz, missed)
        assert record.off_s == pytest.approx((2 if missed else 1) * 0.5 / hz)


@pytest.mark.parametrize("hz", (6.0, 10.0, 20.0, 30.0, 100.0))
def test_a_short_hold_arms_it_wherever_the_readings_fall(hz):
  for i in range(10):
    at = 1.0 + 0.02 * i
    car = Drive(hz).to(0.9, brake=True)
    car.to(3.0, gas=lambda t, at=at: 1.0 if t >= at else 0.0, brake=lambda t, at=at: t < at + 0.45, speed=steady(1.0, at + 0.5))
    assert SP.RUN in car.phases, at


def test_a_gap_does_not_count_as_holding_the_pedals():
  """An everyday change of feet, both down for 0.1 s, right after the car's data was away for a while."""
  car = Drive().to(1.0, brake=True).to(1.45, reading=False).to(1.55, gas=1.0, brake=True).to(4.0, speed=steady(1.0, 1.6), gas=0.3)
  assert car.phases == [SP.OFF]
  car = Drive().to(1.0, brake=True).to(1.1, gas=1.0, brake=True).to(1.6, reading=False).to(4.0, speed=steady(1.0, 1.6), gas=0.3)
  assert car.phases == [SP.OFF]


def test_the_clock_never_starts_again_during_a_run():
  """Off the accelerator for a quarter second while the car hardly moves, and down again."""
  car = Drive().armed()
  car.to(11.0, speed=steady(4.0, 2.4), gas=lambda t: 0.0 if 2.15 < t < 2.41 else 0.9)
  assert car.timer.record.final_s == pytest.approx(0.4 + 99.5 / 3.6 / 4.0, abs=0.026)
  # off it for 0.75 s: that run is over, and flooring it from the standstill is a new one
  car = Drive().armed().to(2.25, gas=1.0).to(3.0).to(11.0, speed=steady(4.0, 3.0), gas=1.0)
  assert car.timer.record.final_s == pytest.approx(99.5 / 3.6 / 4.0, abs=0.026)


def test_lifting_off_just_before_a_goal():
  """It rolls past 100 between the same two readings that end the run: that counts. Exactly 0.7 s off does not end it,
  whatever the clock reads."""
  def speed(t):
    return 4.0 * (t - 2.0) if t < 8.89 else 99.5 / 3.6 + (t - 9.625) * 0.26   # the readings are at 9.60 and 9.65
  car = Drive().armed().to(8.9, speed=speed, gas=1.0).to(10.0, speed=speed)
  assert car.timer.record.final_s == pytest.approx(9.625 - 2.0, abs=0.026)
  for offset in (0.0, 0.05, 0.1, 0.15):
    car = Drive(offset=offset).to(1.0 + offset, brake=True).to(2.0 + offset, gas=1.0, brake=True)
    car.to(4.0 + offset, speed=steady(3.0, 2.0 + offset), gas=1.0).to(4.7 + offset, speed=6.0).to(4.8 + offset, speed=6.0, gas=1.0)
    assert car.timer.phase == SP.RUN, offset


# --- how a run ends --------------------------------------------------------------------------------------------------------
def test_braking_or_lifting_before_60_ends_it_without_a_result():
  for ending in ({"gas": 0.0, "brake": True}, {"gas": 0.0}):
    car = Drive().armed().to(4.0, speed=steady(4.0, 2.0), gas=1.0).to(5.0, speed=7.0, **ending)
    assert car.timer.phase == SP.STOPPED, ending
    assert car.timer.record.first_s is None
    assert car.to(5.0 + SP.RESULT_S, speed=7.0).timer.phase == SP.OFF, "back by itself"


def test_a_short_lift_does_not_end_it():
  car = Drive().armed().to(4.0, speed=steady(4.0, 2.0), gas=1.0).to(4.5, speed=steady(4.0, 2.0)).to(12.0, speed=steady(4.0, 2.0), gas=1.0)
  assert car.timer.record.final_s == pytest.approx(99.5 / 3.6 / 4.0, abs=0.026)


def test_past_60_the_result_is_0_to_60():
  car = Drive().armed().to(7.0, speed=steady(4.0, 2.0), gas=1.0).to(7.5, speed=18.0, brake=True)
  assert car.timer.phase == SP.DONE
  assert car.timer.record.first_s == pytest.approx(59.5 / 3.6 / 4.0, abs=0.026)
  assert car.timer.record.final_s is None


def test_a_held_car_and_a_slow_one_do_not_run_for_ever():
  assert Drive().armed().to(8.0, gas=1.0).timer.phase == SP.STOPPED, "the parking brake is on"
  slow = Drive().armed().to(2.0 + SP.MAX_RUN_S + 1.0, speed=lambda t: min(12.0, max(0.0, t - 2.0)), gas=1.0)
  assert slow.timer.phase == SP.STOPPED


def test_half_a_minute_after_a_run_the_driving_layout_is_back():
  end = 2.0 + 99.5 / 3.6 / 4.0
  for after in ({"speed": 25.0}, {"brake": True}, {"speed": 3.0, "gas": 0.2}):   # driving on, stopped, pulling away
    car = Drive().armed().to(9.0, speed=steady(4.0, 2.0), gas=1.0)
    assert car.to(end + SP.RESULT_S - 0.2, **after).timer.phase == SP.DONE
    assert car.to(end + SP.RESULT_S + 0.2, **after).timer.phase == SP.OFF
  car = Drive().armed().to(4.0, speed=steady(4.0, 2.0), gas=1.0).to(4.5, speed=6.0, brake=True)
  assert car.timer.phase == SP.STOPPED, "short of the first goal"
  assert car.to(33.8, speed=6.0).timer.phase == SP.STOPPED and car.to(34.3, speed=6.0).timer.phase == SP.OFF
  assert SP.RESULT_S == 30.0


def test_a_new_hard_press_while_the_result_is_up_starts_the_clock_from_0():
  """Asked for by the user (2026-12-30), and then it is up for its own half a minute."""
  car = Drive().armed().to(9.0, speed=steady(4.0, 2.0), gas=1.0).to(30.0, speed=20.0, gas=0.1)
  assert car.timer.phase == SP.DONE and car.timer.run == 1
  car.to(30.5, speed=20.0, gas=1.0)
  assert car.timer.phase == SP.RUN and car.timer.run == 2 and car.timer.elapsed(30.5) == pytest.approx(0.5, abs=0.05)
  car.to(33.0, speed=20.0, gas=1.0).to(60.0, speed=20.0)
  assert car.timer.phase == SP.DONE and car.to(64.5, speed=20.0).timer.phase == SP.OFF
  car = Drive().armed().to(9.0, speed=steady(4.0, 2.0), gas=1.0).to(20.0, brake=True).to(20.5).to(21.5, speed=steady(4.0, 20.5), gas=1.0)
  assert car.timer.phase == SP.RUN and car.timer.from_mps is None and car.timer.elapsed(21.5) == pytest.approx(1.0, abs=0.05)


def test_a_second_run_starts_over():
  car = Drive().armed().to(9.0, speed=steady(4.0, 2.0), gas=1.0).to(12.0, speed=10.0, brake=True).to(13.0, brake=True)
  assert car.timer.phase == SP.DONE and car.timer.record.final_s is not None
  car.to(14.0, gas=1.0, brake=True)
  assert car.timer.phase == SP.READY
  car.to(15.0, speed=steady(3.0, 14.0), gas=1.0)
  assert car.timer.phase == SP.RUN and car.timer.record.first_s is None
  car.to(16.0, speed=2.0, brake=True)
  assert car.timer.phase == SP.STOPPED


@pytest.mark.parametrize("gear", ("P", "R", "N"))
def test_never_in_p_r_or_n(gear):
  assert Drive(gear=gear).to(1.0, brake=True).to(3.0, gas=1.0, brake=True).to(6.0, speed=steady(2.0, 3.0), gas=1.0).phases == [SP.OFF]
  assert Drive().armed().to(2.1, gas=1.0, brake=True, gear=gear).timer.phase == SP.OFF
  assert Drive().armed().to(3.0, speed=steady(4.0, 2.0), gas=1.0).to(3.1, speed=4.0, gas=1.0, gear=gear).timer.phase == SP.OFF


def test_a_gap_in_the_cars_data():
  def running():
    return Drive().armed().to(4.0, speed=steady(4.0, 2.0), gas=1.0)
  car = running().to(4.4, reading=False).to(12.0, speed=steady(4.0, 2.0), gas=1.0)
  assert car.timer.record.final_s == pytest.approx(99.5 / 3.6 / 4.0, abs=0.026), "a late one: the line across it is short"
  car = running().to(5.0, reading=False)
  assert car.timer.phase == SP.OFF
  assert car.to(12.0, speed=steady(4.0, 2.0), gas=1.0).timer.phase == SP.OFF, "and it does not start in the middle"
  assert car.phases[-1] == SP.OFF
  # 100 passed within a gap: the time ends there, not at the reading after it
  car = Drive().armed().to(8.7, speed=steady(4.0, 2.0), gas=1.0).to(9.1, reading=False).to(9.2, speed=steady(4.0, 2.0), gas=1.0)
  assert car.timer.record.final_s == pytest.approx(99.5 / 3.6 / 4.0, abs=0.026)
  # the same reading again (a frame between two): nothing changes, and it does not count as new
  car = Drive().armed()
  at = car.timer._prev
  assert car.timer.phase == SP.READY
  for i in range(30):
    car.timer.update(at, "D", car.t + 0.03 * i)
  assert car.timer.phase == SP.OFF


# --- on the move --------------------------------------------------------------------------------------------------------------
def rolling(accel: float, at: float, of: float = 60 / 3.6):
  return lambda t: of + accel * max(0.0, t - at)


@pytest.mark.parametrize("hz", (5.0, 10.0, 20.0, 100.0))
def test_flooring_it_on_the_move_is_timed_until_the_foot_eases(hz):
  car = Drive(hz).to(5.0, speed=rolling(3.0, 5.0), gas=0.15)
  assert car.phases == [SP.OFF]
  car.to(5.4, speed=rolling(3.0, 5.0), gas=1.0)
  assert car.timer.phase == SP.RUN, "it comes up at once"
  car.to(9.0, speed=rolling(3.0, 5.0), gas=1.0)
  assert car.timer.from_mps * 3.6 == pytest.approx(60.0, abs=1.5)
  assert car.timer.elapsed(9.0) == pytest.approx(4.0, abs=0.5 / hz + 0.002)
  car.to(9.6, speed=28.67, gas=0.2)
  assert car.timer.phase == SP.RUN and car.timer.elapsed(9.6) == pytest.approx(4.0, abs=1.0 / hz + 0.002), "the clock stands"
  car.to(10.0, speed=28.67, gas=0.2)
  assert car.phases == [SP.OFF, SP.RUN, SP.DONE]
  assert car.timer.stopped_s == pytest.approx(4.0, abs=1.0 / hz + 0.002)
  assert car.timer.to_mps == pytest.approx(28.67, abs=0.35)
  assert (car.timer.record.first_s, car.timer.record.final_s) == (None, None), "no goal"
  assert car.to(39.4, speed=28.0, gas=0.2).timer.phase == SP.DONE and car.to(40.6, speed=28.0, gas=0.2).timer.phase == SP.OFF


def test_everyday_driving_on_the_move_shows_nothing():
  """The most of the pedal in 5 hours of logs but for 8 presses: 0.48. And a single reading over it is none."""
  assert Drive().to(5.0, speed=25.0, gas=0.15).to(15.0, speed=rolling(1.8, 5.0, 25.0), gas=0.48).phases == [SP.OFF]
  car = Drive().to(5.0, speed=25.0, gas=0.15).to(5.05, speed=25.0, gas=1.0).to(8.0, speed=25.0, gas=0.15)
  assert car.phases == [SP.OFF]
  assert Drive().to(5.0, speed=25.0).to(8.0, speed=25.0, gas=1.0, brake=True).phases == [SP.OFF], "both pedals on the move"


def test_braking_ends_a_run_on_the_move_at_once():
  car = Drive().to(5.0, speed=20.0, gas=0.1).to(7.0, speed=rolling(3.0, 5.0, 20.0), gas=1.0).to(7.1, speed=26.0, brake=True)
  assert car.timer.phase == SP.DONE and car.timer.stopped_s == pytest.approx(2.0, abs=0.06)


def test_a_short_lift_on_the_move_goes_on():
  car = Drive().to(5.0, speed=20.0, gas=0.1).to(7.0, speed=rolling(3.0, 5.0, 20.0), gas=1.0).to(7.5, speed=26.0, gas=0.1)
  car.to(9.0, speed=27.0, gas=1.0)
  assert car.phases == [SP.OFF, SP.RUN] and car.timer.elapsed(9.0) == pytest.approx(4.0, abs=0.03)


@pytest.mark.parametrize("hz", (5.0, 20.0, 100.0))
def test_a_long_lift_on_the_move_ends_the_run_however_few_the_readings(hz):
  """Found in review: at 5 Hz the press after 0.8 s off it took the old run on."""
  car = Drive(hz).to(2.0, speed=20.0)
  car.to(8.0, speed=20.0, gas=lambda t: 0.0 if 4.01 < t < 4.81 else 1.0)
  assert car.phases == [SP.OFF, SP.RUN, SP.DONE, SP.RUN]


def test_the_brake_is_not_a_foot_off_the_accelerator():
  """Found in review: held down past openpilot's end, a touch of the brake made it a new press."""
  car = Drive().to(3.0, speed=20.0, gas=1.0)
  car.to(3.5, speed=20.0, gas=1.0, brake=True).to(6.0, speed=20.0, gas=1.0)
  assert car.phases == [SP.OFF]
  car.to(6.2, speed=20.0).to(6.6, speed=20.0, gas=1.0)
  assert car.phases == [SP.OFF, SP.RUN]


def test_the_first_reading_may_say_that_the_foot_is_off():
  """Found in review: after N, a gap or openpilot the press right after the first reading was not a fresh one."""
  car = Drive().to(1.0, speed=20.0, gear="N").to(1.05, speed=20.0, gear="D").to(2.0, speed=20.0, gas=1.0)
  assert car.phases == [SP.OFF, SP.RUN] and car.timer.from_mps == pytest.approx(20.0)


def test_pushed_down_after_a_long_light_press_at_a_standstill_it_is_a_start():
  """Found in review: it said "from 0 km/h", and went on for ever with the parking brake on."""
  car = Drive().to(1.0).to(5.0, gas=0.15).to(8.0, speed=steady(4.0, 5.1), gas=1.0)
  assert car.phases == [SP.OFF, SP.RUN] and car.timer.from_mps is None
  assert car.timer.elapsed(8.0) == pytest.approx(3.0, abs=0.05)
  car = Drive().to(1.0).to(5.0, gas=0.15).to(5.0 + SP.NO_MOVE_S + 0.5, gas=1.0)
  assert car.phases[:3] == [SP.OFF, SP.RUN, SP.STOPPED], "the car does not go"


def test_every_press_on_the_move_is_its_own_and_none_goes_on_for_ever():
  car = Drive().to(5.0, speed=20.0, gas=0.1).to(7.0, speed=rolling(3.0, 5.0, 20.0), gas=1.0).to(9.0, speed=26.0, gas=0.1)
  assert car.timer.phase == SP.DONE
  car.to(10.0, speed=rolling(3.0, 9.0, 26.0), gas=1.0)
  assert car.timer.phase == SP.RUN and car.timer.from_mps == pytest.approx(26.0, abs=0.1), "the next one, over the last one's result"
  car.to(9.0 + SP.MAX_RUN_S + SP.RESULT_S + 1.0, speed=50.0, gas=1.0)
  assert car.timer.phase == SP.OFF
  assert car.to(car.t + 20.0, speed=50.0, gas=1.0).timer.phase == SP.OFF, "the same press does not begin another"


def test_the_result_of_a_start_stays_while_the_foot_stays_down():
  car = Drive().armed().to(12.0, speed=steady(4.0, 2.0), gas=1.0)
  assert car.phases == [SP.OFF, SP.READY, SP.RUN, SP.DONE] and car.timer.from_mps is None
  assert car.to(50.0, speed=45.0, gas=1.0).timer.phase == SP.OFF
  # and the next start from a standstill is one again
  car = Drive().to(5.0, speed=20.0, gas=0.1).to(7.0, speed=rolling(3.0, 5.0, 20.0), gas=1.0).to(9.0, brake=True).to(10.0, gas=1.0, brake=True)
  assert (car.timer.phase, car.timer.from_mps) == (SP.READY, None)
  assert car.to(18.0, speed=steady(4.0, 10.0), gas=1.0).timer.record.final_s == pytest.approx(99.5 / 3.6 / 4.0, abs=0.026)
  car = Drive().to(5.0, speed=20.0, gas=0.1).to(7.0, speed=rolling(3.0, 5.0, 20.0), gas=1.0).to(9.0, brake=True)
  car.to(17.0, speed=steady(4.0, 9.0), gas=1.0)
  assert car.timer.from_mps is None and car.timer.record.final_s == pytest.approx(99.5 / 3.6 / 4.0, abs=0.026), "without the brake"


@pytest.mark.parametrize("gear", ("P", "R", "N", ""))
def test_never_on_the_move_out_of_d(gear):
  assert Drive(gear=gear).to(5.0, speed=20.0, gas=0.1).to(8.0, speed=20.0, gas=1.0).phases == [SP.OFF]


def test_it_needs_a_fresh_press_on_the_move():
  """After a gap in the car's data the foot may have been down for long."""
  car = Drive().to(5.0, speed=20.0, gas=0.1).to(6.0, speed=20.0, gas=0.1, reading=False).to(9.0, speed=22.0, gas=1.0)
  assert car.phases == [SP.OFF]
  assert car.to(10.0, speed=22.0, gas=0.1).to(11.0, speed=22.0, gas=1.0).timer.phase == SP.RUN


@pytest.mark.parametrize("hz", (10, 20, 100))
@pytest.mark.parametrize("kph, pull, comes", ((30, 3.4, False), (30, 4.3, True), (90, 1.8, False), (90, 2.3, True)))
def test_a_hard_pull_on_the_move_without_knowing_the_pedal(hz, kph, pull, comes):
  """The same power pulls less at speed: 4 m/s^2 up to 45 km/h, 2 at 90."""
  timer, of = SP.LaunchTimer(), kph / 3.6
  for i in range(8 * hz):
    t = i / hz
    v = of + pull * min(1.5, max(0.0, t - 3.0))
    timer.update(HudLaunchInput(t, v, False, t < 6.0, False, None), "D", t)
  assert (timer.from_mps is not None) == comes
  if comes:
    assert timer.phase == SP.DONE and timer.from_mps * 3.6 == pytest.approx(kph, abs=2.0)
    assert timer.stopped_s == pytest.approx(1.7, abs=0.4) and timer.record.off_s == 0.25


# --- the car's readings ------------------------------------------------------------------------------------------------------
def car_state(wheels=(0.0,) * 4, raw=0.0, **changes):
  fl, fr, rl, rr = wheels
  return SimpleNamespace(**{"wheelSpeeds": SimpleNamespace(fl=fl, fr=fr, rl=rl, rr=rr), "vEgoRaw": raw, "vEgo": raw,
                            "vEgoCluster": raw, "standstill": False,
                            "gasPressed": True, "brakePressed": False, "gas": 0.5, **changes})


GM = HudLaunchCar("gm", "CHEVROLET_MALIBU_ASCM")
TRAVERSE = HudLaunchCar("gm", "CHEVROLET_TRAVERSE", pedal_board=True)
BOLT = HudLaunchCar("gm", "CHEVROLET_BOLT_ACC_PEDAL", pedal_board=True, single_speed=True)
HYUNDAI = HudLaunchCar("hyundai", "HYUNDAI_ELANTRA")
CANFD_HYBRID = HudLaunchCar("hyundai", flags=SP.HYUNDAI_CANFD | SP.HYUNDAI_HYBRID)


def test_gas_fraction_in_every_unit():
  assert SP.gas_fraction(0.4, True, GM) == 0.4, "AcceleratorPedal2"
  assert SP.gas_fraction(12.84, False, TRAVERSE) == 0.0 and SP.gas_fraction(323.4, True, TRAVERSE) == 1.0, "a comma pedal"
  assert SP.gas_fraction(137.6, True, TRAVERSE) == pytest.approx(0.40, abs=0.005), "the hardest everyday start"
  for rest in (-15.7, 0.6, 1.4, 3.8, 9.3):   # as its logs read with the foot off
    assert SP.gas_fraction(rest, False, BOLT) < 0.03, "a Bolt's board at rest is not the floor"
  assert SP.gas_fraction(160.3, True, BOLT) == pytest.approx(0.69, abs=0.005)
  assert SP.gas_fraction(0.7, True, HYUNDAI) == 0.7 and SP.gas_fraction(70.0, True, HudLaunchCar("chrysler")) == 0.7
  assert SP.gas_fraction(1.0, True, HudLaunchCar("honda")) is None, "1 of 255 there, not the floor"
  assert SP.gas_fraction(0.39, True, HudLaunchCar("subaru")) is None, "the floor on an older one, not on a newer one"
  assert SP.gas_fraction(1022 * 0.25 / 1023, True, CANFD_HYBRID) == pytest.approx(1.0, abs=0.002)
  assert SP.gas_fraction(0.0, True, HudLaunchCar("toyota")) is None, "down, but not how far"
  assert SP.gas_fraction(0.0, False, HudLaunchCar("toyota")) == 0.0
  assert SP.gas_fraction(float("nan"), True, GM) is None


def test_hyundai_flags():
  from opendbc.car.hyundai.values import HyundaiFlags
  assert (SP.HYUNDAI_HYBRID, SP.HYUNDAI_CANFD) == (HyundaiFlags.HYBRID, HyundaiFlags.CANFD)


def test_both_pedals_on_a_hyundai():
  """Its TCS13 says accelerator while both are down; the brake lamp says the rest."""
  both = car_state(gasPressed=True, brakePressed=False, brakeLights=True, brakeHoldActive=False)
  assert SP.launch_input(both, 7.0, HYUNDAI).brake_on
  assert not SP.launch_input(both, 7.0, GM).brake_on, "a GM's own switch is right"
  assert not SP.launch_input(both, 7.0, CANFD_HYBRID).brake_on, "lit by slowing down alone there"
  lifted = car_state(gasPressed=False, brakePressed=False, brakeLights=True, brakeHoldActive=False)
  assert not SP.launch_input(lifted, 7.0, HYUNDAI).brake_on, "lit by regeneration"
  both.brakeHoldActive = True
  assert not SP.launch_input(both, 7.0, HYUNDAI).brake_on, "the hold lights the lamp too"
  both.brakePressed = True
  assert SP.launch_input(both, 7.0, HYUNDAI).brake_on


def test_the_gear_of_every_car():
  gear = SimpleNamespace(valid=True, engaged=3, commanded=4)
  at = SP.launch_input(car_state(transmissionGear=gear, gearStep=2), 7.0, GM)
  assert (at.gear, at.gear_told) == (3, 4)
  at = SP.launch_input(car_state(transmissionGear=gear), 7.0, BOLT)
  assert (at.gear, at.gear_told) == (0, 0), "electric"
  gear.valid = False
  at = SP.launch_input(car_state(transmissionGear=gear, gearStep=2), 7.0, GM)
  assert (at.gear, at.gear_told) == (2, 0), "carState.gearStep"
  for step in (0, -1, 14):
    assert SP.launch_input(car_state(gearStep=step), 7.0, GM).gear == 0


@pytest.mark.parametrize("hz", (10, 20, 100))
@pytest.mark.parametrize("pull, comes", ((3.7, False), (4.3, True), (6.7, True)))
def test_a_hard_start_without_knowing_the_pedal(hz, pull, comes):
  """Most Toyotas, Hyundai's CAN FD engines: the pedal is down, but not how far."""
  timer = SP.LaunchTimer()
  for i in range(10 * hz):
    t = i / hz
    v = min(28.0, max(0.0, pull * (t - 1.3)))
    timer.update(HudLaunchInput(t, v, v == 0.0, t >= 1.0, False, None), "D", t)
    if timer.phase == SP.RUN and timer.from_mps is None and timer.record.final_s is None:
      assert timer.start == pytest.approx(1.0, abs=0.06), "timed from the first touch, not from when it came up"
  assert (timer.record.first_s is not None) == comes


@pytest.mark.parametrize("speed", (2.0, 5.0, 22.0))
@pytest.mark.parametrize("then", (0.0, 1.2))
def test_a_jump_is_no_start(speed, then):
  """As card starts, a car on the move reads 0 km/h and the next moment its speed."""
  timer = SP.LaunchTimer()
  for i in range(80):
    t = i * 0.05
    v = 0.0 if t < 1.0 else speed + then * (t - 1.0)
    timer.update(HudLaunchInput(t, v, v == 0.0, t >= 0.9, False, None), "D", t)
    assert timer.phase == SP.OFF


def test_the_times_go_by_the_cluster():
  """User, 2026-12-26. The Traverse's reads 100 at 95 by the wheels; the g stays the car's."""
  kph = 1 / 3.6
  at = SP.launch_input(car_state((95 * kph,) * 4, 95 * kph, vEgoCluster=100 * kph), 7.0, GM)
  assert at.cluster_mps == pytest.approx(100 * kph) and at.speed_mps == pytest.approx(95 * kph)
  at = SP.launch_input(car_state((97 * kph, 97 * kph, 95 * kph, 95 * kph), 96 * kph, vEgoCluster=101 * kph), 7.0, GM)
  assert at.cluster_mps == pytest.approx(101 * kph), "pulling hard: still the number on the screen"
  at = SP.launch_input(car_state((17.9, 17.9, 13.6, 13.5), 15.7, vEgoCluster=16.8), 7.0, GM)
  assert at.cluster_mps == pytest.approx(13.55 * SP.SLIP * 16.8 / 15.7), "00000312--24: the front wheels spin"
  assert SP.launch_input(car_state((10.0,) * 4, 10.0, vEgoCluster=0.0), 7.0, GM).cluster_mps == 10.0, "a car without one"
  assert SP.launch_input(car_state((10.0,) * 4, 10.0, vEgoCluster=float("nan")), 7.0, GM) is None
  timer = SP.LaunchTimer()
  for i in range(200):
    t = i * 0.05
    v = max(0.0, 4.0 * (t - 2.0))
    timer.update(HudLaunchInput(t, v, v == 0.0, t >= 1.0, t < 2.0, 1.0 if t >= 1.0 else 0.0, cluster_mps=v / 0.95), "D", t)
    if timer.phase == SP.DONE:
      break
  assert timer.record.final_s == pytest.approx(99.5 * 0.95 * kph / 4.0, abs=0.026) and timer.record.first_s == pytest.approx(59.5 * 0.95 * kph / 4.0, abs=0.026)


@pytest.mark.parametrize("top, shown", ((99.45, "99"), (99.55, "100"), (59.45, "59"), (59.55, "60")))
def test_the_time_stands_when_the_screen_reads_it(top, shown):
  """Also when the car goes no faster: carState's Float32 of 60 km/h is a little under 60."""
  timer = SP.LaunchTimer()
  for i in range(250):
    t = i * 0.05
    v = min(top / 3.6, max(0.0, 4.0 * (t - 2.0)))
    timer.update(HudLaunchInput(t, v, v == 0.0, t >= 1.0, t < 2.0, 1.0 if t >= 1.0 else 0.0, cluster_mps=v), "D", t)
  assert L3.speed_text(replace(base_state(), display_speed_kph=top, speed_known=True)) == shown
  assert (timer.record.first_s is not None) == (top > 59.5) and (timer.record.final_s is not None) == (top > 99.5)


def test_spinning_wheels_do_not_count():
  """00000312--24 at 45.7 s: the front wheels at 64 km/h, the rear ones and the car at 49."""
  at = SP.launch_input(car_state((17.9, 17.9, 13.6, 13.5), 15.7), 7.0, GM)
  assert at.speed_mps == pytest.approx(13.55) and at.t_s == 7.0
  assert SP.launch_input(car_state((8.0, 8.0, 0.0, 0.0), 4.0), 7.0, GM).speed_mps == 0.0, "only the front ones turn"
  assert SP.launch_input(car_state((0.0,) * 4, 12.0), 7.0, GM).speed_mps == 12.0, "a car without wheel speeds"
  assert SP.launch_input(car_state((float("nan"),) * 4), 7.0, GM) is None
  assert SP.launch_input(SimpleNamespace(), 7.0, GM) is None


def pose(rate, valid=True):
  return SimpleNamespace(angularVelocityDevice=SimpleNamespace(z=rate, valid=valid))


def test_the_g_sideways_and_the_gear():
  """In the Dec 2026 logs a left turn has a negative rate about the device's z, which points down."""
  at = SP.launch_input(car_state((10.0,) * 4), 7.0, GM, pose(-0.3))
  assert at.lateral_g == pytest.approx(-3.0 / SP.G) and (at.gear, at.gear_told) == (0, 0)
  for bad in (None, pose(-0.3, valid=False), pose(float("nan")), SimpleNamespace()):
    assert SP.launch_input(car_state((10.0,) * 4), 7.0, GM, bad).lateral_g is None
  gear = SimpleNamespace(valid=True, engaged=2, commanded=4)
  at = SP.launch_input(car_state(transmissionGear=gear), 7.0, GM)
  assert (at.gear, at.gear_told) == (2, 4)
  gear.valid = False
  assert SP.launch_input(car_state(transmissionGear=gear), 7.0, GM).gear == 0


def test_the_commas_own_stamp_is_used_on_a_jetson():
  """logMonoTime there follows each message's delay (tools/jetlink/hud.py); generations is what the comma stamped."""
  pytest.importorskip("numpy")
  try:
    from cluster_live import OpenpilotLiveSource
  except Exception as exc:
    pytest.skip(f"live source import unavailable: {exc}")

  class Sm(dict):
    logMonoTime = {"carState": 9_050_000_000}
  source = object.__new__(OpenpilotLiveSource)
  source.parser = SimpleNamespace(launch_car=GM)
  source.sm = Sm(carState=car_state((5.0,) * 4, 5.0, gas=323.4))
  state = source._with_launch(base_state())
  assert state.launch == HudLaunchInput(9.05, 5.0, False, True, False, 1.0, cluster_mps=5.0, car=GM.model), "drawn on the comma"
  source.sm.update(livePose=pose(0.2))
  source.sm.alive = {"livePose": True}
  assert source._with_launch(base_state()).launch.lateral_g == pytest.approx(1.0 / SP.G)
  source.sm.alive = {"livePose": False}
  assert source._with_launch(base_state()).launch.lateral_g is None, "an old one says nothing about now"
  assert not source._with_launch(base_state()).launch.engaged
  source.parser.selfdrive_enabled = True
  assert source._with_launch(base_state(cruise_display_state="off")).launch.engaged, "also with no speed set"
  source.sm.generations = {"carState": 4_000_000_000}
  assert source._with_launch(base_state()).launch.t_s == 4.0
  source.sm.valid = {"carState": False}
  assert source._with_launch(base_state()).launch is None, "the car's messages are not right"
  source.sm.valid = {"carState": True}
  source.sm.generations = {}
  assert source._with_launch(base_state()).launch is None, "nothing came yet"


# --- the screen ---------------------------------------------------------------------------------------------------------------
class Show:
  """Runs the animator 30 frames a second over readings 20 a second."""

  def __init__(self, bests=None):
    self.anim, self.now, self.view, self.car = SP.SportAnimator(bests), 10.0, None, "CAR"

  def to(self, end, speed=0.0, gas=0.0, brake=False, metric=True, lateral=0.0, gears=(1, 1), rpm=3500.0, engaged=False,
         spin=0.0, sure=True, **changes):
    while self.now + 1 / 30 <= 10.0 + end + 1e-9:
      self.now += 1 / 30
      t = math.floor((self.now - 10.0) * 20.0 + 1e-6) / 20.0
      v, b = speed(t) if callable(speed) else speed, brake(t) if callable(brake) else brake
      state = base_state(**{"gear_text": "D", "vehicle_info": HudVehicleInfo(engine_rpm=rpm), **changes})
      reading = HudLaunchInput(t, v, v == 0.0, gas > 0.03, b, gas, lateral, *gears, engaged, spin_mps=spin, car=self.car, speed_sure=sure)
      self.view = self.anim.update(replace(state, launch=reading), self.now, metric)
    return self.view


def test_what_the_screen_says():
  show = Show()
  assert show.to(1.0, brake=True).progress == 0.0
  view = show.to(2.0, gas=1.0, brake=True)
  assert (view.progress, view.phase, view.goal, view.time, view.first) == (1.0, SP.READY, "0 → 100", "0.00", "")
  assert view.ready > 0.0 and not view.reached
  view = show.to(5.0, speed=steady(4.0, 2.0), gas=1.0)
  assert float(view.time) == pytest.approx(3.0, abs=0.06) and view.first == "" and view.ready == 0.0
  view = show.to(8.0, speed=steady(4.0, 2.0), gas=1.0)
  assert float(view.first.removeprefix("0 → 60  ")) == pytest.approx(4.13, abs=0.04) and not view.reached
  view = show.to(9.0, speed=steady(4.0, 2.0), gas=1.0)
  assert view.reached and float(view.time) == pytest.approx(6.91, abs=0.04), "green from here on"
  show.to(12.0, speed=5.0, brake=True)
  view = show.to(14.0, gas=1.0, brake=True)
  assert (view.phase, view.time, view.first, view.reached) == (SP.READY, "0.00", "", False)


def test_what_it_says_on_the_move():
  show = Show()
  assert show.to(3.0, speed=62 / 3.6, gas=0.15).progress == 0.0
  view = show.to(6.0, speed=rolling(3.0, 3.0, 62 / 3.6), gas=1.0)
  assert (view.progress, view.phase, view.goal, view.first, view.reached, view.ready) == (1.0, SP.RUN, "62 km/h부터", view.first, False, 0.0)
  assert float(view.time) == pytest.approx(3.0, abs=0.06)
  assert float(view.first.removeprefix("80 → 120  ")) == pytest.approx(3.0 - 17.5 / 3.6 / 3.0, abs=0.06), "on its way"
  show.to(7.0, speed=rolling(3.0, 3.0, 62 / 3.6), gas=1.0)
  view = show.to(9.0, speed=105.2 / 3.6, gas=0.1)
  assert (view.phase, view.goal, view.first, view.reached) == (SP.DONE, "62 → 105", "", False)
  assert float(view.time) == pytest.approx(4.0, abs=0.06)
  assert show.to(36.0, speed=100 / 3.6).progress == 1.0 and show.to(38.5, speed=100 / 3.6).progress == 0.0
  show = Show()
  show.to(3.0, speed=62 / 3.6, gas=0.15, metric=False)
  assert show.to(5.0, speed=rolling(3.0, 3.0, 62 / 3.6), gas=1.0, metric=False).goal == "39 mph부터"
  assert set(map(ord, "km/h부터mph부터")) <= SP.CODEPOINTS


def test_the_times_between_two_speeds_on_the_move():
  """From 50 at 3 m/s^2: 60 to 100 and 80 to 120 take 3.70 s each, whatever the foot did before."""
  show = Show()
  show.to(3.0, speed=50 / 3.6, gas=0.15)
  pull = rolling(3.0, 3.0, 50 / 3.6)
  view = show.to(6.0, speed=pull, gas=1.0)
  assert view.goal == "50 km/h부터" and view.first.startswith("60 → 100  ") and not view.reached
  view = show.to(8.0, speed=pull, gas=1.0)
  assert (view.phase, view.goal, view.reached) == (SP.RUN, "60 → 100", True)
  assert float(view.time) == pytest.approx(40 / 3.6 / 3.0, abs=0.011), "between two crossings: exact"
  assert view.first.startswith("80 → 120  "), "the next one is on its way"
  view = show.to(10.0, speed=pull, gas=1.0)
  assert (view.goal, view.reached) == ("80 → 120", True) and float(view.time) == pytest.approx(3.70, abs=0.011)
  assert float(view.first.removeprefix("60 → 100  ")) == pytest.approx(3.70, abs=0.011)
  view = show.to(12.0, speed=120 / 3.6)
  assert (view.phase, view.goal, view.reached) == (SP.DONE, "80 → 120", True)


def test_one_time_between_two_speeds_keeps_the_whole_press_under_it():
  show = Show()
  show.to(3.0, speed=62 / 3.6, gas=0.15)
  show.to(9.0, speed=rolling(3.0, 3.0, 62 / 3.6), gas=1.0)
  view = show.to(12.0, speed=126.8 / 3.6)
  assert (view.phase, view.goal) == (SP.DONE, "80 → 120") and view.first.startswith("62 → 127  6.0")
  show = Show()
  show.to(3.0, speed=30 / 2.237, gas=0.15, metric=False)
  view = show.to(8.0, speed=rolling(3.0, 3.0, 28 / 2.237), gas=1.0, metric=False)
  assert view.goal == "30 → 50" and view.first.startswith("50 → 70  ")


def test_slowing_down_under_the_lower_speed_begins_it_again():
  car = Drive(100.0).to(2.0, speed=21.0).to(3.0, speed=lambda t: 21.0 + 2.0 * (t - 2.0), gas=1.0)
  assert [p.low_text for p in car.timer.passing] == ["80"]
  car.to(4.0, speed=lambda t: 23.0 - 2.0 * (t - 3.0), gas=1.0)
  assert not car.timer.passing and car.timer.phase == SP.RUN
  car.to(12.0, speed=lambda t: 21.0 + 2.0 * (t - 4.0), gas=1.0)
  assert [(p.low_text, took) for p, took in car.timer.passed.items()] == [("80", pytest.approx(40 / 3.6 / 2.0, abs=0.01))]


@pytest.mark.parametrize("hz", (5.0, 20.0, 100.0))
@pytest.mark.parametrize("start, key", ((58.0, "60"), (78.0, "80"), (59.3, "60")))
def test_a_speed_passed_while_the_press_is_made_sure_of_counts(hz, start, key):
  """Found in review: from just under 60 it had gone past it before the run began, and nothing was timed."""
  pull = rolling(4.0, 5.0, start / 3.6)
  for blind in (False, True):
    timer, n = SP.LaunchTimer(), 0
    while timer.phase != SP.DONE and n < 30 * hz:
      n += 1
      t = n / hz
      gas = t > 5.0 and pull(t) < 125 / 3.6
      v = min(pull(t), 125 / 3.6)
      timer.update(HudLaunchInput(t, v, False, gas or blind, False, None if blind else 1.0 if gas else 0.0), "D", t)
    want = [took for p, took in timer.passed.items() if p.low_text == key]
    if start != 59.3 or not blind:   # that is within how well the moment of the press is known
      assert want == [pytest.approx(40 / 3.6 / 4.0, abs=0.02)], (blind, timer.passed)


def test_rolling_past_the_upper_speed_with_the_foot_off_is_no_time():
  """Found in review: the press said 50 to 98 and 60 to 100 was a new best."""
  car = Drive(100.0).to(2.0, speed=50 / 3.6)
  car.to(2.0 + 48 / 3.6 / 3.0, speed=rolling(3.0, 2.0, 50 / 3.6), gas=1.0)
  car.to(car.t + 1.5, speed=lambda t: min(102 / 3.6, 98 / 3.6 + 2.0 * (t - 2.0 - 48 / 3.6 / 3.0)))
  assert car.timer.phase == SP.DONE and car.timer.to_mps == pytest.approx(98 / 3.6, abs=0.1) and not car.timer.passed


# --- the best times ------------------------------------------------------------------------------------------------------------
def run_to_100(show, pull, at=0.0, car="CAR"):
  """A start held against the brake, floored `at` + 2 s, until it is over 100."""
  show.car = car
  show.to(at + 1.0, brake=True)
  show.to(at + 2.0, gas=1.0, brake=True)
  waiting = show.view
  return waiting, show.to(at + 2.2 + 99.5 / 3.6 / pull, speed=steady(pull, at + 2.0), gas=1.0)


def test_a_run_is_held_against_the_best_before_it(tmp_path):
  path = tmp_path / "state" / "bests.json"
  show = Show(SP.Bests(path))
  waiting, view = run_to_100(show, 4.0)
  assert waiting.best == "" and (view.best, view.best_new, view.best_last) == ("신기록", True, True)
  first = float(view.time)
  waiting, view = run_to_100(show, 3.9, 20.0)
  assert waiting.best == f"최고 {first:.2f}" and not waiting.best_new
  assert view.best == f"최고 {first:.2f}  +{float(view.time) - first:.2f}" and not (view.best_new or view.best_last)
  waiting, view = run_to_100(show, 4.2, 40.0)
  assert waiting.best == f"최고 {first:.2f}" and (view.best, view.best_new) == (f"신기록  -{first - float(view.time):.2f}", True)
  best = float(view.time)
  waiting, view = run_to_100(show, 4.0, 60.0, "OTHER")
  assert waiting.best == "" and view.best == "신기록", "another car's are its own"
  for _ in range(200):
    kept = SP.Bests(path)
    if kept.get("OTHER", "0-100 km/h"):
      break
    time.sleep(0.01)
  assert kept.get("CAR", "0-100 km/h") == pytest.approx(best, abs=0.011) and kept.get("CAR", "0-60 km/h") < kept.get("CAR", "0-100 km/h")
  assert [p.name for p in path.parent.iterdir()] == ["bests.json"]
  waiting, view = run_to_100(Show(kept), 4.0)
  assert waiting.best == f"최고 {best:.2f}", "also after the ignition was off"


@pytest.mark.parametrize("wrong, at", (((102,), 5.5), ((99, 100), 5.5), ((99, 100, 101, 102), 5.5), ((30,), 5.5), ((250,) * 6, 5.5),
                                       ((84,), 7.8), ((84, 84), 7.9), ((30,), 7.95), ((250,) * 3, 7.8)))
def test_readings_that_jump_make_no_time_and_take_none(wrong, at):
  """Found in review: 102 km/h once at 75, or 99 and then 100, made 60 to 100 a new best of 1.5 s; and 84 once just before
  100 took the real time away."""
  bests, pull = SP.Bests(), rolling(10 / 3.6, 3.0, 50 / 3.6)
  def speed(t):
    i = math.floor((t - at) * 20.0 + 0.5)
    return wrong[i] / 3.6 if 0 <= i < len(wrong) else pull(t)
  show = Show(bests)
  show.to(3.0, speed=50 / 3.6, gas=0.15)
  if at < 7.0:
    assert not show.to(7.8, speed=speed, gas=1.0).reached
  view = show.to(8.6, speed=speed, gas=1.0)
  assert view.goal == "60 → 100" and float(view.time) == pytest.approx(4.0, abs=0.02), "the real one"
  assert bests.get("CAR", "60-100 km/h") is None and view.best == "", "but no best: one cannot be sure"
  show = Show(bests)
  show.to(1.0, brake=True)
  show.to(2.0, gas=1.0, brake=True)
  view = show.to(6.0, speed=lambda t: 104 / 3.6 if 4.0 <= t < 4.1 else steady(4.0, 2.0)(t), gas=1.0)
  assert view.phase == SP.RUN and bests.get("CAR", "0-100 km/h") is None


def test_a_speed_that_jumped_and_stays_is_no_best():
  bests, show = SP.Bests(), None
  show = Show(bests)
  show.to(3.0, speed=50 / 3.6, gas=0.15)
  show.to(9.0, speed=lambda t: rolling(3.0, 3.0, (50 if t < 5.0 else 78) / 3.6)(t), gas=1.0)
  assert show.anim.timer.passed and bests.get("CAR", "60-100 km/h") is None


def test_a_jump_before_the_clock_went_back_is_forgotten():
  timer = SP.LaunchTimer()
  for i, kph in enumerate((50, 50, 150, 50)):
    timer.update(HudLaunchInput(100.0 + i / 20, kph / 3.6, False, False, False, 0.0), "D", i / 20)
  for i in range(200):
    t = i / 20
    timer.update(HudLaunchInput(t, rolling(3.0, 1.0, 50 / 3.6)(t), False, t > 1.0, False, 1.0 if t > 1.0 else 0.0), "D", 1.0 + t)
  assert [result.sure for result in timer.results()] == [True, True]


def test_what_is_told_stays_when_a_later_reading_jumps():
  bests = SP.Bests()
  show = Show(bests)
  run = run_to_100(show, 4.0)[1]
  view = show.to(12.0, speed=lambda t: 200 / 3.6 if 10.0 <= t < 10.1 else 28.0, gas=0.2)
  assert (view.time, view.best) == (run.time, "신기록") and bests.get("CAR", "0-100 km/h") == float(run.time)


def test_a_wheel_of_each_axle_spinning_makes_no_time():
  """Found in review: 107.5 and 92.5 across counted as 100 km/h."""
  def speed(*kph):
    return SP.ground_speed(tuple(v / 3.6 for v in kph), 99.0) * 3.6
  assert speed(107.5, 92.5, 92.5, 107.5) < 96.0 and speed(40, 20, 40, 20) < 24.0
  for wheels, sure in (((108.5, 93.5, 93.5, 108.5), False), ((93.5, 98.5, 98.5, 93.5), False), ((40, 20, 40, 20), False), ((13.6, 17.3, 11.6, 15.6), True),
                       ((44.8, 36.3, 25.1, 25.5), True), ((29.8, 4.9, 5.4, 5.1), True), ((0, 0, 0, 0), True)):
    assert SP.launch_input(car_state(tuple(v / 3.6 for v in wheels)), 7.0, GM).speed_sure is sure, wheels
  bests = SP.Bests()
  show = Show(bests)
  show.to(3.0, speed=50 / 3.6, gas=0.15)
  show.to(5.0, speed=rolling(3.0, 3.0, 50 / 3.6), gas=1.0)
  show.to(5.2, speed=rolling(3.0, 3.0, 50 / 3.6), gas=1.0, sure=False)
  view = show.to(8.0, speed=rolling(3.0, 3.0, 50 / 3.6), gas=1.0)
  assert view.goal == "60 → 100" and view.best == "" and bests.get("CAR", "60-100 km/h") is None
  assert speed(13.6, 17.3, 11.6, 15.6) == pytest.approx(13.6), "a turn is the slower axle's as ever"
  assert speed(44.8, 36.3, 25.1, 25.5) == pytest.approx(25.3)


def test_another_car_begins_anew():
  """Found in review: what one began was the other's best, and one that was not known had a new best that was not kept."""
  bests = SP.Bests()
  for before, after in (("A", "B"), ("", "B")):
    show = Show(bests)
    show.car = before
    show.to(3.0, speed=50 / 3.6, gas=0.15)
    show.to(6.0, speed=rolling(3.0, 3.0, 50 / 3.6), gas=1.0)
    show.car = after
    view = show.to(9.0, speed=rolling(3.0, 3.0, 50 / 3.6), gas=1.0)
    assert view.best == "" and show.anim.timer.phase == SP.OFF and bests.get("B", "60-100 km/h") is None
  timer, at = SP.LaunchTimer(), HudLaunchInput(1.0, 20.0, False, False, False, 0.0)
  timer.update(at, "D", 1.0)
  timer.phase, timer._until = SP.DONE, 30.0
  timer.update(replace(at, car="B"), "D", 1.01)
  assert timer.phase == SP.OFF, "also told with the same reading"


def test_a_span_is_timed_once_in_a_run():
  """Found in review: slowing down with the foot on it and passing it again, slower or in the same time, was a new best again."""
  for pull, end in ((2.4, 20.0), (3.0, 18.0)):
    bests = SP.Bests()
    show = Show(bests)
    show.to(3.0, speed=50 / 3.6, gas=0.15)
    first = show.to(8.0, speed=rolling(3.0, 3.0, 50 / 3.6), gas=1.0)
    show.to(13.0, speed=lambda t: 104 / 3.6 - 3.0 * (t - 8.0), gas=1.0)
    view = show.to(end, speed=lambda t, a=pull: 50 / 3.6 + a * (t - 13.0), gas=1.0)
    assert show.anim.timer.run == 1 and (view.goal, view.time, view.best) == (first.goal, first.time, "신기록")
    assert bests.get("CAR", "60-100 km/h") == 3.7


def test_the_best_is_kept_as_it_is_shown():
  """Found in review: 3.9996 was kept as 4.000, and the slower 3.9998 beat it."""
  bests = SP.Bests()
  bests.offer("CAR", "60-100 km/h", 3.9996)
  assert bests.get("CAR", "60-100 km/h") == 3.99
  bests.offer("CAR", "60-100 km/h", 3.9998)
  assert bests.get("CAR", "60-100 km/h") == 3.99 and SP.seconds_text(3.99) == "3.99"


def test_the_best_between_two_speeds():
  show, start = Show(), 62 / 3.6
  for at, pull, best in ((0.0, 3.0, "신기록"), (20.0, 3.2, "신기록  -0.2"), (40.0, 2.5, "최고 3.47  +0.9")):
    show.car = "CAR"
    show.to(at + 3.0, speed=start, gas=0.15)
    assert show.to(at + 4.0, speed=rolling(pull, at + 3.0, start), gas=1.0).best == "", "nothing to beat is known yet"
    view = show.to(at + 3.3 + 58 / 3.6 / pull, speed=rolling(pull, at + 3.0, start), gas=1.0)
    assert view.goal == "80 → 120" and view.best.startswith(best), view.best


def test_what_cannot_be_a_best(tmp_path):
  bests = SP.Bests(tmp_path / "bests.json")
  show = Show(bests)
  assert run_to_100(show, 13.0)[1].best == "" and bests.get("CAR", "0-100 km/h") is None, "no car does that: a jump of the readings"
  show = Show(bests)
  assert run_to_100(show, 4.0, car="")[1].best == "", "which car it is was not told"
  timer = Drive(5.0, offset=0.1).to(1.0, brake=True)
  timer.to(12.0, speed=steady(4.0, 2.0), gas=1.0, brake=lambda t: t < 2.0)
  assert timer.timer.record.off_s > SP.OFF_SHOWN_S and not any(result.sure for result in timer.timer.results()), "the start is not certain"
  bests.offer("CAR", "0-60 km/h", 3.0)
  bests.offer("CAR", "0-60 km/h", 3.004)
  bests.offer("CAR", "0-60 km/h", 3.5)
  assert bests.get("CAR", "0-60 km/h") == 3.0


@pytest.mark.parametrize("text", ("", "{", "[]", "3",
                                  '{"CAR": 3}', '{"CAR": {"0-100 km/h": "x"}}', '{"CAR": {"0-100 km/h": -1}}', '{"CAR": {"0-100 km/h": NaN}}'))
def test_a_file_that_cannot_be_read_begins_anew(tmp_path, text):
  path = tmp_path / "bests.json"
  path.write_text(text)
  assert SP.Bests(path).get("CAR", "0-100 km/h") is None


def test_a_place_that_cannot_be_written_only_loses_the_file(tmp_path, capsys):
  (tmp_path / "file").write_text("")
  bests = SP.Bests(tmp_path / "file" / "bests.json")
  bests.offer("CAR", "0-60 km/h", 3.0)
  bests._write()
  assert bests.get("CAR", "0-60 km/h") == 3.0 and "could not be kept" in capsys.readouterr().out


# --- wheels that spin ----------------------------------------------------------------------------------------------------------
def test_a_wheel_that_spins_is_told_from_a_turn():
  """Readings of the Traverse's and the Bolts' logs, km/h, fl fr rl rr."""
  def spin(*kph):
    return SP.wheel_spin(tuple(v / 3.6 for v in kph))
  assert spin(44.8, 36.3, 25.1, 25.5) > 4.0, "the Traverse floored from a standstill"
  assert spin(29.8, 4.9, 5.4, 5.1) > 6.0, "one front wheel"
  for turn in ((13.6, 17.3, 11.6, 15.6), (18.4, 22.9, 18.3, 20.7), (8.8, 11.4, 6.7, 9.9), (25.6, 22.4, 24.9, 21.8), (11.1, 14.2, 9.3, 12.1), (0, 0, 0, 0)):
    assert spin(*turn) < SP.SPIN_OFF + 0.05, turn
  for wheels in ((20, 20, 40, 40), (20, 20, 20, 40), (20, 20, 40, 20), (40, 20, 40, 20), (40, 20, 20, 40)):
    assert spin(*wheels) > 2.0, "the rear ones, one of them, both of a side, two across"
  assert spin(5, 15, 15, 15) == 0.0 and spin(15, 15, 15, 5) == 0.0, "one that a brake slows"


def test_the_lamp_of_a_spinning_wheel():
  show = Show()
  show.to(1.0, brake=True)
  show.to(2.0, gas=1.0, brake=True)
  assert show.view.spin == 0.0
  seen = []
  for i in range(70):
    seen.append(show.to(2.0 + (i + 1) / 30, speed=steady(4.0, 2.0), gas=1.0, spin=5.0 if i < 30 else 0.0).spin)
  on = [i for i in range(1, 70) if seen[i] > 0.5 >= seen[i - 1]]
  assert 3 <= len(on) <= 5 and all(b - a >= 11 for a, b in zip(on, on[1:], strict=False)), "two and a half times a second"
  assert min(seen[on[0]:on[1]]) == 0.0 and seen[-1] == 0.0, "it goes out in between, and in the end"
  assert max(seen[31:50]) > 0.9, "a little longer than the spin, so that a short one is seen"


@pytest.mark.parametrize("readings, lit", (((0.0, 5.0, 0.0, 0.0), False), ((0.0, 5.0, 5.0, 0.0), True), ((0.9, 0.9, 0.9, 0.9), False),
                                           ((1.3, 0.7, 0.7, 0.7), False), ((1.3, 1.3, 0.7, 0.7), True)))
def test_it_takes_two_readings_in_a_row(readings, lit):
  anim, seen = SP.SportAnimator(), 0.0
  for i, spin in enumerate(readings):
    for k in range(2):
      anim._wheels(HudLaunchInput(i * 0.05, 5.0, False, True, False, 1.0, spin_mps=spin), i * 0.05 + k * 0.025, 0.025)
      seen = max(seen, anim._spin)
  assert (seen > 0.3) is lit


def test_the_brake_ends_the_blinking():
  anim, seen = SP.SportAnimator(), []
  for i in range(60):
    brake = i >= 20
    anim._wheels(HudLaunchInput(i * 0.05, 5.0, False, not brake, brake, 0.0, spin_mps=5.0), i * 0.05, 0.05)
    seen.append(anim._spin)
  assert max(seen[:20]) > 0.9 and max(seen[26:]) == 0.0


def test_no_lamp_while_braking_or_off_the_accelerator():
  for gas, brake in ((False, False), (True, True), (False, True)):
    anim = SP.SportAnimator()
    for i in range(20):
      anim._wheels(HudLaunchInput(i * 0.05, 5.0, False, gas, brake, 0.0, spin_mps=5.0), i * 0.05, 0.05)
    assert anim._spin == 0.0, "wheels that brake differ too"


def test_a_result_short_of_100():
  show = Show()
  show.to(2.0, gas=1.0, brake=True)
  show.to(7.0, speed=steady(4.0, 2.0), gas=1.0)
  view = show.to(7.5, speed=18.0, brake=True)
  assert (view.phase, view.goal, view.first, view.reached) == (SP.DONE, "0 → 60", "", False)
  assert float(view.time) == pytest.approx(4.13, abs=0.04)


def test_a_start_that_is_not_certain_says_so():
  anim = SP.SportAnimator()
  for off, first in ((0.1, "0 → 60  4.00  ±0.1초"), (0.125, "0 → 60  4.00  ±0.2초"), (0.05, "0 → 60  4.00")):
    anim.timer.phase, anim.timer.record = SP.DONE, SP.Record(4.0, 7.0, off)
    assert anim._content(anim.timer, base_state(), 0.0, SP.METRIC).first == first, "never less than it may be"
  anim.timer.record = SP.Record(4.0, None, 0.1)
  assert anim._content(anim.timer, base_state(), 0.0, SP.METRIC).first == "±0.1초"


def test_a_critical_alert_and_leaving_d_bring_the_driving_layout_back():
  show = Show()
  show.to(1.0, brake=True)
  assert show.to(2.0, gas=1.0, brake=True).progress == 1.0
  assert show.to(3.0, gas=1.0, brake=True, alert=ClusterAlert("초록불로 바뀌었어요", status=0)).progress == 1.0
  assert show.to(4.0, gas=1.0, brake=True, alert=ClusterAlert("핸들을 잡아 주세요", status=1)).progress == 1.0
  assert show.to(5.0, gas=1.0, brake=True, alert=ClusterAlert("즉시 핸들을 잡으세요", status=2)).progress == 0.0
  view = show.to(6.0, gas=1.0, brake=True)
  assert (view.progress, view.driving, view.alpha) == (1.0, 0.0, 1.0)
  view = show.to(6.1, gas=1.0, brake=True, gear_text="P")
  assert 0.0 < view.progress < 1.0 and view.time == "0.00", "it fades with what it said"
  assert show.to(7.0, gas=1.0, brake=True, gear_text="P").progress == 0.0


def test_miles():
  show = Show()
  show.to(1.0, brake=True, metric=False)
  assert show.to(2.0, gas=1.0, brake=True, metric=False).goal == "0 → 60"
  view = show.to(9.0, speed=steady(4.0, 2.0), gas=1.0, metric=False)
  assert float(view.time) == pytest.approx(59.5 * 1.609344 / 3.6 / 4.0, abs=0.03)
  assert view.reached and view.first.startswith("0 → 30  ")


def test_changing_the_units_drops_what_was_timed():
  show = Show()
  show.to(1.0, brake=True)
  show.to(2.0, gas=1.0, brake=True)
  assert show.to(10.0, speed=steady(4.0, 2.0), gas=1.0).reached
  assert show.to(10.5, speed=20.0, metric=False).progress == 0.0


@pytest.mark.parametrize("end, phase", ((2.0, SP.READY), (5.0, SP.RUN), (9.5, SP.DONE)))
def test_engaging_openpilot_brings_the_driving_layout_back_at_once(end, phase):
  show, moves = Show(), {"speed": steady(4.0, 2.0), "gas": 1.0}
  show.to(2.0, gas=1.0, brake=True)
  view = show.to(end, **moves) if end > 2.0 else show.view
  assert (view.phase, view.progress) == (phase, 1.0)
  assert show.to(end + 0.5, **moves, lfa_active=True).progress == 1.0, "steering alone is not engaged"
  view = show.to(end + 0.5 + SP.SPORT_S + 0.1, **moves, engaged=True)
  assert view.progress == 0.0 and show.anim.timer.phase == SP.OFF
  assert show.to(end + 2.0, **moves, engaged=True).progress == 0.0, "nor while it drives"


def test_on_the_move_openpilot_goes_before_it():
  show = Show()
  show.to(3.0, speed=20.0, gas=0.1, engaged=True)
  assert show.to(6.0, speed=22.0, gas=1.0, engaged=True).progress == 0.0, "stepping on it while openpilot drives"
  assert show.to(8.0, speed=24.0, gas=1.0).progress == 1.0, "but when it lets go with the foot still down (user, 2026-12-31)"
  show.to(9.0, speed=24.0, gas=0.1)
  assert show.to(10.0, speed=25.0, gas=1.0).progress == 1.0
  assert show.to(10.5, speed=26.0, gas=1.0, engaged=True).progress == 0.0


def test_the_pedal_half_down_as_openpilot_ends_and_then_floored():
  """2026-12-31 21:02: 40 % while engaged and as it ended, the floor a second later. Half of it alone brings nothing up."""
  show = Show()
  show.to(3.0, speed=26.0, gas=0.4, engaged=True)
  assert show.to(4.0, speed=26.5, gas=0.4).progress == 0.0
  assert show.to(4.8, speed=28.0, gas=1.0).progress == 1.0
  show.to(8.0, speed=34.0, gas=1.0)
  assert show.to(9.5, speed=34.0, gas=0.1).phase == SP.DONE


def test_it_does_not_come_up_while_openpilot_drives():
  show = Show()
  show.to(2.0, brake=True, engaged=True)
  assert show.to(6.0, speed=steady(4.0, 2.0), gas=1.0, engaged=True).progress == 0.0


def test_the_g_meter_is_round():
  """Speeding up rolls the ball down, turning right rolls it left; the rim is G_FULL and holds it."""
  show = Show()
  show.to(2.0, gas=1.0, brake=True)
  view = show.to(5.0, speed=steady(4.0, 2.0), gas=1.0)
  assert view.g == pytest.approx((0.0, 4.0 / SP.G / SP.G_FULL), abs=0.02)
  assert float(view.g_text) == pytest.approx(0.41, abs=0.02) and view.g_peak == f"최대 {show.anim._peak:.2f}"
  view = show.to(6.0, speed=12.0, gas=1.0, lateral=0.3)
  assert view.g == pytest.approx((-0.5, 0.0), abs=0.02)
  view = show.to(6.5, speed=12.0, gas=1.0, lateral=-2.0)
  assert math.hypot(*view.g) == pytest.approx(1.0) and view.g[0] == pytest.approx(1.0, abs=0.01)
  assert 5 < len(view.trail) <= 0.7 * 30 + 2 and all(0.0 <= age <= 1.0 for _x, _y, age in view.trail)
  view = show.to(7.5, speed=lambda t: 12.0 - 5.0 * (t - 6.5), gas=1.0)
  assert view.g[1] < -0.7, "slowing down rolls it up"
  show.to(9.0, brake=True)
  assert show.to(10.0, gas=1.0, brake=True).g_peak == "", "each run its own"


def test_the_highest_g_is_the_runs():
  show = Show()
  show.to(2.0, gas=1.0, brake=True)
  peak = show.to(9.0, speed=steady(4.0, 2.0), gas=1.0).g_peak
  assert peak in ("최대 0.41", "최대 0.42")
  view = show.to(10.5, speed=lambda t: 28.0 - 7.0 * (t - 9.0), brake=True)
  assert view.phase == SP.DONE and float(view.g_text) > 0.6 and view.g_peak == peak, "braking after it is not"
  # still pulling harder as it gets there: the moment it does counts
  show, seen = Show(), []
  show.to(2.0, gas=1.0, brake=True)
  while show.view.phase != SP.DONE:
    show.to(show.now - 10.0 + 1 / 30, speed=lambda t: 0.6 * max(0.0, t - 2.0) ** 2, gas=1.0)
    seen.append(show.anim.meter.total)
  assert len(seen) > 100 and seen[-1] == max(seen) and show.view.g_peak == f"최대 {seen[-1]:.2f}"
  # floored on the way: the time is from the press, and so is this
  show = Show()
  show.to(1.0, brake=True)
  assert show.to(2.0, speed=steady(3.5, 1.0), gas=0.45).progress == 0.0
  show.to(2.4, speed=lambda t: 3.5 + 1.0 * (t - 2.0), gas=0.45)
  view = show.to(4.0, speed=lambda t: 3.9 + 2.0 * (t - 2.4), gas=1.0)
  assert view.phase == SP.RUN and float(view.g_peak.removeprefix("최대 ")) == pytest.approx(3.5 / SP.G, abs=0.02)


def test_the_g_meter_ignores_a_gap_and_another_clock():
  meter = SP.GMeter()
  for t_s, speed in ((1.0, 0.0), (1.05, 0.1), (3.0, 30.0), (0.5, 0.0), (0.55, 0.0)):
    meter.update(HudLaunchInput(t_s, speed, False, True, False), t_s, 0.05)
    assert abs(meter.at[1]) < 0.2
  meter.update(None, 0.6, 1.0)
  assert meter.at == (0.0, 0.0)


def test_the_needle_goes_with_the_engine_and_the_red_zone_flashes_with_it_inside():
  show = Show()
  view = show.to(1.0, brake=True, rpm=700.0)
  view = show.to(2.0, gas=1.0, brake=True, rpm=2150.0)
  assert view.tach == pytest.approx(SP.TACH_ZONE * 2150.0 / 5500.0) and view.flash == 0.0, "it shows from idle on"
  view = show.to(3.0, speed=steady(4.0, 2.0), gas=1.0, rpm=4000.0)
  assert view.tach == pytest.approx(SP.TACH_ZONE * 4000.0 / 5500.0) and not view.rev_full and view.flash == 0.0
  seen = []
  for i in range(60):
    view = show.to(3.0 + (i + 1) / 30, speed=steady(4.0, 2.0), gas=1.0, rpm=5600.0)
    seen.append((view.pulse, view.flash > 0.5))
  assert view.rev_full and SP.TACH_ZONE < view.tach < 1.0 and {pulse for pulse, _lit in seen} == {1.0, SP.REV_BLINK_LOW}
  flashes = sum(lit and not was for (_p, was), (_q, lit) in zip(seen, seen[1:], strict=False))
  assert 5 <= flashes <= 6, "it blinks, three times a second at most"
  assert show.to(5.1, speed=steady(4.0, 2.0), gas=1.0, rpm=5400.0).rev_full, "it does not flicker about its end"
  view = show.to(5.6, speed=steady(4.0, 2.0), gas=1.0, rpm=5200.0)
  assert not view.rev_full and view.pulse == 1.0 and view.flash == 0.0
  assert show.to(5.7, speed=steady(4.0, 2.0), gas=1.0, rpm=9000.0).tach <= 1.0


@pytest.mark.parametrize("swing", (0.05, 0.1, 0.17, 0.25, 0.4))
def test_it_never_flashes_more_than_three_times_a_second(swing):
  """Found in review: coming back into the red zone began the blinking anew, five times a second."""
  show, starts, blinks, was = Show(), [], [], False
  show.to(1.0, brake=True, rpm=700.0)
  show.to(2.0, speed=steady(4.0, 1.0), gas=1.0, rpm=4000.0)
  for i in range(150):
    end = 2.0 + (i + 1) / 30
    view = show.to(end, speed=steady(4.0, 1.0), gas=1.0, rpm=6200.0 if int((end - 2.0) / swing) % 2 == 0 else 4600.0)
    if view.flash > 0.3 and not was:
      starts.append(end)
    was = view.flash > 0.3
    blinks.append(view.pulse)
  assert len(starts) >= 5 and all(b - a > 1.0 for a, b in zip(starts, starts[3:], strict=False)), starts
  assert sum(a < b for a, b in zip(blinks, blinks[1:], strict=False)) <= 15, "nor does the gear to change up to, in 5 s"


def test_a_clock_that_goes_back_leaves_nothing_lit():
  """Found in review: the light stayed on until the clock had caught up, and a press on the move was a start."""
  show = Show()
  show.to(1.0, brake=True, rpm=700.0)
  assert show.to(2.1, speed=steady(4.0, 1.0), gas=1.0, rpm=5800.0).rev_full
  anim, state = show.anim, base_state(gear_text="D", vehicle_info=HudVehicleInfo(engine_rpm=2000.0))
  for i in range(30):
    view = anim.update(replace(state, launch=HudLaunchInput(2.2 + i / 20, 8.0, False, True, False, 1.0)), 1.0 + i / 30)
  assert not view.rev_full and view.flash == 0.0 and view.pulse == 1.0
  timer = SP.LaunchTimer()
  timer.update(HudLaunchInput(100.0, 0.0, True, False, True, 0.0), "D", 100.0)
  for i in range(10):
    timer.update(HudLaunchInput(i / 20, 20.0, False, i > 4, False, 1.0 if i > 4 else 0.0), "D", 100.05 + i / 20)
  assert timer.phase == SP.RUN and timer.from_mps == pytest.approx(20.0)


def test_light_falls_behind_the_needle_after_a_change_up():
  show = Show()
  show.to(1.0, brake=True, rpm=700.0)
  view = show.to(3.0, speed=steady(4.0, 1.0), gas=1.0, rpm=5400.0)
  assert view.tach_trail == pytest.approx(view.tach), "none on its way up"
  view = show.to(3.15, speed=steady(4.0, 1.0), gas=1.0, rpm=3800.0, gears=(2, 2))
  assert view.tach < view.tach_trail < SP.TACH_ZONE
  view = show.to(5.0, speed=steady(4.0, 1.0), gas=1.0, rpm=3800.0, gears=(2, 2))
  assert view.tach_trail == pytest.approx(view.tach)


def test_a_diesel_has_its_own_red_zone_and_a_car_without_an_engine_none():
  show = Show()
  show.to(1.0, brake=True, vehicle_info=HudVehicleInfo(engine_rpm=800.0, diesel=True))
  view = show.to(3.0, speed=steady(4.0, 1.0), gas=1.0, vehicle_info=HudVehicleInfo(engine_rpm=4200.0, diesel=True))
  assert view.limit == SP.REV_LIMIT_DIESEL and view.rev_full and view.tach == pytest.approx(SP.TACH_ZONE)
  show = Show()
  show.to(1.0, brake=True, vehicle_info=HudVehicleInfo())
  view = show.to(3.0, speed=steady(4.0, 1.0), gas=1.0, vehicle_info=HudVehicleInfo())
  assert view.phase == SP.RUN and view.tach is None and view.flash == 0.0


def test_the_needle_turns_red_on_its_way_to_the_zone():
  for stops in (SP.TACH_TONES, SP.TACH_FILLS):
    assert SP.tach_tone(stops, 0.0) == stops[0][1] and SP.tach_tone(stops, SP.TACH_ZONE) == stops[-1][1]
    assert SP.tach_tone(stops, 1.0) == stops[-1][1]
    warm = [r - b for r, _g, b in (SP.tach_tone(stops, SP.TACH_ZONE * n / 100.0) for n in range(101))]
    assert warm == sorted(warm), "it never cools down on the way"


def test_when_to_change_up():
  go = SP.SHIFT_SETTLE_S + 0.1
  petrol, diesel = SP.REV_LIMIT, SP.REV_LIMIT_DIESEL
  assert SP.next_gear(1, 1, 5400.0, go, petrol) == 0 and SP.next_gear(1, 1, 5500.0, go, petrol) == 2
  assert SP.next_gear(2, 4, 4600.0, go, petrol) == 4, "the transmission is on its way, over 3rd"
  assert SP.next_gear(2, 3, 3000.0, go, petrol) == 0, "an everyday change says nothing"
  assert SP.next_gear(4, 3, 5600.0, go, petrol) == 5 and SP.next_gear(9, 9, 6000.0, go, petrol) == 0
  assert SP.next_gear(1, 2, 6000.0, 0.2, petrol) == 0, "right after a change"
  assert SP.next_gear(0, 0, 6000.0, go, petrol) == 0 and SP.next_gear(1, 1, None, go, petrol) == 0
  assert SP.next_gear(1, 1, 4200.0, go, diesel) == 2


def test_the_gear_and_the_change_up():
  show = Show()
  show.to(2.0, gas=1.0, brake=True)
  view = show.to(4.0, speed=steady(4.0, 2.0), gas=1.0, rpm=4700.0, gears=(1, 1))
  assert (view.lever, view.gear, view.shift, view.burst) == ("D", "1", 0.0, 1.0)
  view = show.to(4.5, speed=steady(4.0, 2.0), gas=1.0, rpm=4700.0, gears=(1, 2))
  assert (view.gear, view.next_gear, view.shift) == ("1", "2", 1.0)
  view = show.to(4.6, speed=steady(4.0, 2.0), gas=1.0, rpm=4700.0, gears=(2, 2))
  assert view.gear == "2" and view.gear_in < 1.0 and view.burst < 1.0 and view.shift == 0.0
  view = show.to(6.0, speed=steady(4.0, 2.0), gas=1.0, rpm=4000.0, gears=(2, 2))
  assert (view.gear_in, view.burst) == (1.0, 1.0)
  assert show.to(6.1, speed=steady(4.0, 2.0), gas=1.0, gears=(1, 1)).burst == 1.0, "down: no light"
  view = show.to(6.5, speed=steady(4.0, 2.0), gas=1.0, gears=(0, 0), gear_text="4")
  assert (view.lever, view.gear) == ("D", ""), "a car that does not tell its gear, or only as a number"


def test_the_speed_makes_room_for_the_turn_and_an_alert():
  middle = SP.speed_place(0.0, False, 0.0, 0.0)
  assert middle == (SP.MID_CY, 1.0) == SP.speed_place(1.0, False, 0.0, 0.0), "the turn pill alone has room above it"
  half = SP.SPEED_SIZE * SP.CAP * 0.5
  for nav, has_next, alert_h in ((1.0, True, 0.0), (0.0, False, 74.0), (1.0, False, 74.0), (1.0, True, 74.0), (1.0, True, 114.0)):
    cy, k = SP.speed_place(nav, has_next, 1.0 if alert_h else 0.0, alert_h)
    above = L3.alert_top(400.0, nav, has_next) + alert_h if alert_h else L3.CONTENT_Y + L3.TBT_Y + L3.TBT_H + L3.NEXT_TAB_H
    assert cy - half * k >= above + SP.SPEED_GAP - 1e-6 and cy + half * k <= SP.SPEED_FLOOR + 1e-6, (nav, has_next, alert_h)
    hint = SP.hint_place(cy, k)
    assert hint is None or cy + half * k + 20.0 <= hint <= SP.HINT_LAST
  assert SP.hint_place(*middle) == SP.HINT_CY


def test_the_running_clock_never_shows_what_it_has_not_reached():
  assert [SP.seconds_text(s) for s in (0.0, 6.944, 6.949999, 7.29, 12.0)] == ["0.00", "6.94", "6.94", "7.29", "12.00"]


# --- drawn --------------------------------------------------------------------------------------------------------------------
def raylib_55_atlas(file_name, characters, base, padding=4):
  """GenImageFontAtlas of raylib 5.5, the Jetson's: the atlas it makes and whether every glyph gets a place in it. It
  sizes the atlas by area first; what is left over once the rows are full keeps a rectangle of uninitialised memory.
  (6.0, the comma's, makes the atlas larger.)"""
  from PIL import ImageFont
  import cluster_sport_draw as D
  font = ImageFont.truetype(str(D.FONT_DIR / file_name), base / D.EM_TO_RAYLIB)
  boxes = [font.getmask(ch).getbbox() for ch in characters]
  widths = [right - left for left, _top, right, _bottom in boxes]
  row = base + 2 * padding
  area = (sum(widths) + 2 * padding * len(widths)) * row * 1.2
  side = 2 ** math.ceil(math.log2(math.sqrt(area)))
  height = side // 2 if area < side * side / 2 else side
  x = y = padding
  for width in widths:
    if x >= side - width - 2 * padding:
      x, y = padding, y + row
      if y > height - base - padding:
        return (side, height), False
    x += width + 2 * padding
  return (side, height), True


def test_every_figure_fits_the_atlas():
  """Seen on the Jetson, 2026-12-26: the decimal point was a thin line."""
  import cluster_sport_draw as D
  assert raylib_55_atlas("Inter-SemiBold.ttf", "0123456789.", 200) == ((512, 512), False), "what was seen"
  assert raylib_55_atlas("Inter-SemiBold.ttf", "0123456789-", 440) == ((2048, 1024), True), "and measured there"
  for file_name, characters, base in D.FACES.values():
    assert raylib_55_atlas(file_name, characters, base)[1], (file_name, base)


@RENDER
def test_the_sport_screen_draws_over_the_layout_and_reverse_over_it(renderer_class, monkeypatch):  # noqa: F811
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock, drawn = [0.0], []
  renderer._l2_now = lambda: clock[0]
  step = renderer._draw_ambient_step

  def spy(name, fn):
    drawn.append(name)
    step(name, fn)
  monkeypatch.setattr(renderer, "_draw_ambient_step", spy, raising=False)

  def frames(n, speed=0.0, gas=0.0, brake=True, gear="D", to=None, **changes):
    for i in range(n):
      clock[0] += 0.05
      drawn.clear()
      v = speed if to is None else speed + (to - speed) * (i + 1) / n
      state = base_state(speed_kph=v * 3.6, gear_text=gear, vehicle_info=HudVehicleInfo(engine_rpm=2000.0), **changes)
      renderer.render_to_png_bytes(replace(state, launch=HudLaunchInput(clock[0], v, v == 0.0, gas > 0.0, brake, gas, spin_mps=5.0 * (0 < v < 9))))
    return list(drawn)

  try:
    renderer.open(hidden=True)
    assert "l3.scene" in frames(5) and "l3.sport" not in drawn
    kit, fonts = renderer._sp_kit, {key: entry[1].texture.id for key, entry in renderer._l3_fonts.items()}
    pictures = set(renderer.__dict__.get("_l3_icons", ()))
    clear = (255, 255, 255, 0)
    assert len({renderer._sp_figures(str(n), 0.0, 0.0, 264.0, clear, "speed") for n in range(10, 100)}) == 1, "nothing beside it moves"
    assert set(kit["faces"]) == {"speed", "bold", "lever"} and not kit["borrowed"], "loaded with the driving layout"
    names = frames(20, gas=1.0)
    assert "l3.sport" in names and "l3.scene" not in names, "it takes the driving layout's place"
    assert names[-1] == "l3.alert", "the alert banner stays on top"
    assert "l3.turn" in names and "l3.route" not in names, "the turn stays, the arrival does not"
    frames(60, to=30.0, gas=1.0, brake=False)
    assert renderer._sp_view.phase == SP.DONE and renderer._sp_anim._spin_at > 0.0
    assert {key: entry[1].texture.id for key, entry in renderer._l3_fonts.items()} == fonts, "no font loaded or rebuilt for it"
    assert set(renderer.__dict__.get("_l3_icons", ())) == pictures and renderer._sp_kit is kit, "nor a picture"
    names = frames(20, gear="R")
    assert "l3.reverse" in names and "l3.sport" not in names
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()
  assert not {"_sp_anim", "_sp_kit", "_l3_warm"} & set(renderer.__dict__), "opened again it loads them ahead again"


@RENDER
def test_only_the_red_zone_flashes_and_not_over_a_warning(renderer_class):  # noqa: F811
  """The whole panel in bright red glared (user, 2026-12-30)."""
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock, drawn, tach = [0.0], [], renderer._sp_tach
  renderer._l2_now = lambda: clock[0]
  renderer._sp_tach = lambda view, *rest: (drawn.append(view.flash), tach(view, *rest))

  def brightest(n, rpm=5800.0, **changes):
    """The most red seen in n frames, left of the speed and between the time and the panel's edge."""
    most = [0, 0]
    for _ in range(n):
      clock[0] += 1.0 / 30.0
      speed = max(0.0, clock[0] - 1.0) * 4.0
      state = base_state(speed_kph=speed * 3.6, gear_text="D", vehicle_info=HudVehicleInfo(engine_rpm=rpm), **changes)
      reading = HudLaunchInput(clock[0], speed, speed == 0.0, clock[0] > 0.5, clock[0] < 1.0, 1.0 if clock[0] > 0.5 else 0.0)
      raw, width, height = renderer.render_to_rgba_bytes(replace(state, launch=reading))[:3]
      for i, (x, y) in enumerate(((620, 400), (1860, 400))):
        most[i] = max(most[i], raw[(y * height // 480 * width + x * width // 1920) * 4])
    return most

  try:
    renderer.open(hidden=True)
    brightest(60, rpm=3000.0)
    assert max(brightest(6, rpm=3000.0)) < 110, "nothing is bright on the way there"
    middle, zone = brightest(24)
    assert zone > 200 and middle < 110
    brightest(15, right_blindspot=True)
    assert brightest(12, right_blindspot=True)[1] < 180, "the blind-spot light keeps its colour"
    on, was = [], 0.0
    brightest(20)
    for i in range(60):            # a warning of two frames, now and then: found in review, it cut a flash in two
      drawn.clear()
      brightest(1, **({"right_blindspot": True, "right_signal": True} if i % 9 in (3, 4) else {}))
      if drawn[-1] > 0.3 and was <= 0.3:
        on.append(i)
      was = drawn[-1]
    assert len(on) >= 3 and all(b - a > 30 for a, b in zip(on, on[3:], strict=False)), on
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()


@RENDER
def test_the_lamp_stays_where_it_is(renderer_class):  # noqa: F811
  """Amber at its own place while a wheel spins, whether the speed has one digit or three, and nowhere without."""
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]

  def amber(n, kph, spin):
    """Where it is seen in n frames: left, top, right, bottom in panel px."""
    seen = []
    for _ in range(n):
      clock[0] += 1.0 / 30.0
      state = base_state(speed_kph=kph, gear_text="D", vehicle_info=HudVehicleInfo(engine_rpm=1500.0))
      reading = HudLaunchInput(clock[0], kph / 3.6, False, True, False, 0.1 if clock[0] < 1.0 else 1.0, spin_mps=spin, car="CAR")
      raw, width, height = renderer.render_to_rgba_bytes(replace(state, launch=reading))[:3]
      k = width // 1920
      for y in range(260, 430, 2):
        for x in range(520, 1400, 2):
          r, g, b = raw[(y * k * width + x * k) * 4:(y * k * width + x * k) * 4 + 3]
          if r > 200 and 130 < g < 210 and b < 90:
            seen.append((x, y))
    return (min(x for x, _ in seen), min(y for _, y in seen), max(x for x, _ in seen), max(y for _, y in seen)) if seen else None

  try:
    renderer.open(hidden=True)
    assert amber(50, 8.0, 0.0) is None
    first = amber(14, 8.0, 5.0)
    assert first is not None and all(abs(a - b) <= 6 for a, b in zip(
      first, (SP.SPIN_CX - 28, SP.MID_CY + SP.GEAR_DY - 32, SP.SPIN_CX + 28, SP.MID_CY + SP.GEAR_DY + 32), strict=True)), first
    assert amber(14, 208.0, 5.0) == first
    amber(40, 8.0, 0.0)
    assert amber(6, 8.0, 0.0) is None
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()


def test_the_two_screens_change_the_same_way():
  for progress in (0.0, 0.2, 0.5, 0.8, 1.0):
    a, b = SP.SportView(progress), RV.ReverseView(progress)
    assert (a.driving, a.alpha) == (b.driving, b.alpha)
