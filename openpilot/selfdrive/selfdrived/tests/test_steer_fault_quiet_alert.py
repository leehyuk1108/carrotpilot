import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import AlertStatus, EmptyAlert, Events
from openpilot.selfdrive.selfdrived.state import StateMachine

AudibleAlert = car.CarControl.HUDControl.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert
EventName = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState


class Drive:
  """One selfdrived cycle per step: events, state machine and alert manager, as in update_alerts."""

  def __init__(self, state):
    self.events, self.manager, self.machine = Events(), AlertManager(), StateMachine()
    self.machine.state = state
    self.frame = 0

  def step(self, *events):
    self.events.clear()
    for event in events:
      self.events.add(event)
    self.machine.update(self.events)
    args = [car.CarParams(), car.CarState(), None, False, self.machine.soft_disable_timer, log.LongitudinalPersonality.standard]
    self.manager.add_many(self.frame, self.events.create_alerts(self.machine.current_alert_types, args))
    self.manager.process_alerts(self.frame, set())
    self.frame += 1
    return self.manager.current_alert

  def run(self, cycles, *events):
    return [self.step(*events) for _ in range(cycles)]


def loud(alert):
  return alert.alert_status == AlertStatus.critical and alert.audible_alert == AudibleAlert.warningImmediate


def quiet(alert):
  return (alert.alert_type == "steerUnavailable/permanent" and alert.alert_status == AlertStatus.normal and
          alert.audible_alert == AudibleAlert.none and alert.visual_alert == VisualAlert.none)


# disabled covers always-on lateral, which steers without selfdrived being enabled
@pytest.mark.parametrize("state", [State.enabled, State.overriding, State.disabled])
def test_loud_for_four_seconds_then_a_silent_banner_until_the_fault_clears(state):
  drive = Drive(state)
  alerts = drive.run(6000, EventName.steerUnavailable)
  assert all(loud(a) and a.alert_type == "steerUnavailable/permanent" for a in alerts[:401])
  assert all(quiet(a) for a in alerts[401:])
  assert drive.machine.state == State.disabled
  assert drive.run(30)[-1] is EmptyAlert


def test_flickering_fault_does_not_sound_again():
  drive = Drive(State.disabled)
  drive.run(500, EventName.steerUnavailable)
  for _ in range(20):
    drive.run(99)
    assert all(quiet(a) for a in drive.run(50, EventName.steerUnavailable))


def test_flicker_from_the_start_is_loud_for_four_seconds_only():
  drive = Drive(State.disabled)
  alerts = []
  for _ in range(20):
    alerts += drive.run(50, EventName.steerUnavailable) + drive.run(50)
  assert all(loud(a) for a in alerts[:400])
  assert not any(loud(a) for a in alerts[401:])


def test_new_fault_after_a_clear_second_is_loud_again():
  drive = Drive(State.disabled)
  drive.run(500, EventName.steerUnavailable)
  drive.run(100)
  assert all(loud(a) for a in drive.run(400, EventName.steerUnavailable))


def test_short_fault_stays_visible_for_four_seconds():
  drive = Drive(State.disabled)
  alerts = drive.run(10, EventName.steerUnavailable) + drive.run(500)
  assert all(loud(a) for a in alerts[:400])
  assert alerts[-1] is EmptyAlert


def test_engaging_is_still_refused_while_the_banner_is_quiet():
  drive = Drive(State.disabled)
  drive.run(500, EventName.steerUnavailable)
  alert = drive.step(EventName.steerUnavailable, EventName.buttonEnable)
  assert alert.alert_type == "steerUnavailable/noEntry"
  assert drive.machine.state == State.disabled


def test_silent_banner_does_not_hide_a_real_warning():
  drive = Drive(State.disabled)
  drive.run(500, EventName.steerUnavailable)
  assert drive.step(EventName.steerUnavailable, EventName.fcw).alert_type == "fcw/permanent"
