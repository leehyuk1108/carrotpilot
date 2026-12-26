"""Too slow to steer: not shown while the car stands, and no second sound when it pulls away (user request 2026-12-26)."""
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, EVENT_NAME, Events
from openpilot.selfdrive.selfdrived.state import StateMachine

AudibleAlert = car.CarControl.HUDControl.AudibleAlert
EventName = log.OnroadEvent.EventName
SLOW, FAST = True, False   # below the minimum steering speed or not
State = log.SelfdriveState.OpenpilotState


class Drive:
  """One selfdrived cycle per step: events, state machine and alert manager, as in update_alerts."""

  def __init__(self, state=State.enabled):
    self.events, self.manager, self.machine, self.frame = Events(), AlertManager(), StateMachine(), 0
    self.machine.state = state

  def run(self, seconds, slow, standstill=False, *others):
    """(shown, sound) of every cycle"""
    seen = []
    for _ in range(round(seconds * 100)):
      self.events.clear()
      for event in ([EventName.belowSteerSpeed] if slow else []) + list(others):
        self.events.add(event)
      self.machine.update(self.events)
      args = [car.CarParams(minSteerSpeed=10 / 3.6), car.CarState(standstill=standstill), None, True, 0, None]
      self.manager.add_many(self.frame, self.events.create_alerts(self.machine.current_alert_types, args))
      self.manager.process_alerts(self.frame, set() if ET.WARNING in self.machine.current_alert_types else {ET.WARNING})
      self.frame += 1
      alert = self.manager.current_alert
      seen.append((alert.alert_type == "belowSteerSpeed/warning", alert.audible_alert == AudibleAlert.prompt))
    return seen


def test_gone_at_a_standstill_and_silent_when_the_car_pulls_away():
  drive = Drive()
  assert not any(shown for shown, _ in drive.run(1, FAST))
  assert all(shown and sound for shown, sound in drive.run(3, SLOW))
  stop = drive.run(20, SLOW, True)
  assert not any(shown for shown, _ in stop) and EventName.belowSteerSpeed in drive.events.names   # stays for the UI
  assert all(shown and not sound for shown, sound in drive.run(2, SLOW))


def test_sounds_again_after_the_car_was_fast_enough():
  drive = Drive()
  drive.run(1, SLOW), drive.run(5, SLOW, True), drive.run(2, SLOW), drive.run(3, FAST)
  assert all(shown and sound for shown, sound in drive.run(1, SLOW))


def test_a_stop_that_is_never_slow_first_stays_quiet():
  drive = Drive()   # engaged while standing
  assert not any(shown for shown, _ in drive.run(5, SLOW, True))
  assert all(shown and not sound for shown, sound in drive.run(1, SLOW))


@pytest.mark.parametrize("moved", [0.01, 0.1, 3])
def test_nothing_is_left_of_it_at_the_next_stop(moved):
  drive = Drive()
  drive.run(1, SLOW), drive.run(1, SLOW, True), drive.run(moved, SLOW)
  assert not any(shown for shown, _ in drive.run(1, SLOW, True))


@pytest.mark.parametrize("fault", [EventName.steerTempUnavailableSilent, EventName.trafficSignChanged])
def test_an_alert_that_came_up_at_the_stop_is_not_covered_when_the_car_pulls_away(fault):
  drive = Drive()
  drive.run(1, SLOW), drive.run(1, SLOW, True), drive.run(2, SLOW, True, fault)
  assert drive.manager.current_alert.alert_type.startswith(EVENT_NAME[fault])
  assert not any(shown for shown, _ in drive.run(2, SLOW, False, fault))


@pytest.mark.parametrize("still_after", [0, 0.01, 1])
def test_silent_after_enabling_with_the_brake_held(still_after):
  drive = Drive(State.preEnabled)
  drive.run(1.5, SLOW, True, EventName.preEnableStandstill)
  drive.run(still_after, SLOW, True)
  assert drive.machine.state == (State.enabled if still_after else State.preEnabled)
  assert all(shown and not sound for shown, sound in drive.run(1, SLOW))


def test_silent_when_the_car_moves_right_after_the_frame_that_enabled_it():
  drive = Drive(State.disabled)
  drive.run(0.01, SLOW, True, EventName.preEnableStandstill, EventName.buttonEnable)
  assert drive.machine.state == State.preEnabled
  shown = [sound for shown, sound in drive.run(3, SLOW) if shown]
  assert shown and not any(shown)


def test_a_stop_while_disengaged_does_not_silence_the_first_notice():
  drive = Drive(State.disabled)
  drive.run(2, SLOW, True)
  drive.machine.state = State.enabled
  assert all(shown and sound for shown, sound in drive.run(1, SLOW))


@pytest.mark.parametrize("standstill", [False, True])
def test_other_alerts_at_the_same_time_are_left_alone(standstill):
  drive = Drive()
  drive.run(1, SLOW, standstill, EventName.fcw)
  assert drive.manager.current_alert.alert_type.startswith("fcw/")
