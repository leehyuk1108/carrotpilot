"""Too slow to steer: not shown while the car stands, and no second sound when it pulls away (user request 2026-12-26)."""
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.state import StateMachine

AudibleAlert = car.CarControl.HUDControl.AudibleAlert
EventName = log.OnroadEvent.EventName
SLOW, FAST = EventName.belowSteerSpeed, None


class Drive:
  """One selfdrived cycle per step: events, state machine and alert manager, as in update_alerts."""

  def __init__(self):
    self.events, self.manager, self.machine, self.frame = Events(), AlertManager(), StateMachine(), 0
    self.machine.state = log.SelfdriveState.OpenpilotState.enabled

  def run(self, seconds, slow, standstill=False, *others):
    """(shown, sound) of every cycle"""
    seen = []
    for _ in range(round(seconds * 100)):
      self.events.clear()
      for event in ([SLOW] if slow else []) + list(others):
        self.events.add(event)
      self.machine.update(self.events)
      args = [car.CarParams(minSteerSpeed=10 / 3.6), car.CarState(standstill=standstill), None, True, 0, None]
      self.manager.add_many(self.frame, self.events.create_alerts(self.machine.current_alert_types, args))
      self.manager.process_alerts(self.frame, set())
      self.frame += 1
      alert = self.manager.current_alert
      seen.append((alert.alert_type == "belowSteerSpeed/warning", alert.audible_alert == AudibleAlert.prompt))
    return seen


def test_gone_at_a_standstill_and_silent_when_the_car_pulls_away():
  drive = Drive()
  assert not any(shown for shown, _ in drive.run(1, FAST))
  assert all(shown and sound for shown, sound in drive.run(3, SLOW))
  stop = drive.run(20, SLOW, True)
  assert not any(shown for shown, _ in stop[2:]) and SLOW in drive.events.names   # the event itself stays for the UI
  assert all(shown and not sound for shown, sound in drive.run(2, SLOW))
  assert not any(shown for shown, _ in drive.run(1, SLOW, True)[2:])              # stop and go
  assert all(shown and not sound for shown, sound in drive.run(2, SLOW)[2:])


def test_sounds_again_after_the_car_was_fast_enough():
  drive = Drive()
  drive.run(1, SLOW), drive.run(5, SLOW, True), drive.run(2, SLOW), drive.run(3, FAST)
  assert all(shown and sound for shown, sound in drive.run(1, SLOW))


def test_a_stop_that_is_never_slow_first_stays_quiet():
  drive = Drive()   # engaged while standing
  assert not any(shown for shown, _ in drive.run(5, SLOW, True))
  assert all(shown and not sound for shown, sound in drive.run(1, SLOW))


@pytest.mark.parametrize("standstill", [False, True])
def test_other_alerts_at_the_same_time_are_left_alone(standstill):
  drive = Drive()
  drive.run(1, SLOW, standstill, EventName.fcw)
  assert drive.manager.current_alert.alert_type.startswith("fcw/")
