"""The Bolt without ACC steers from 12 km/h (user request 2026-12-30): the too-slow-to-steer alert comes at that speed and
says it, on the device screens too. The other GM cars keep theirs."""
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.gm.interface import CarInterface
from opendbc.car.gm.values import CAR
from openpilot.cereal import car, log
from openpilot.selfdrive.car.car_specific import CarSpecificEvents
from openpilot.selfdrive.selfdrived.events import ET, Events

EventName = log.OnroadEvent.EventName


def params(candidate):
  cp = CarInterface.get_params(candidate, gen_empty_fingerprint(), [], False, False, False)
  return car.CarParams.new_message(brand="gm", carFingerprint=str(candidate), networkLocation="fwdCamera", pcmCruise=False,
                                   openpilotLongitudinalControl=True, minSteerSpeed=cp.minSteerSpeed)


def too_slow(cp, kph):
  cs = car.CarState.new_message(vEgo=kph / 3.6, gearShifter="drive", latEnabled=True)
  cs.cruiseState.available = True
  return EventName.belowSteerSpeed in CarSpecificEvents(cp).update(cs, car.CarState.new_message(), car.CarControl.new_message()).names


@pytest.mark.parametrize("candidate, kph", [(CAR.CHEVROLET_BOLT_CC, 12), (CAR.CHEVROLET_BOLT_EUV, 10), (CAR.CHEVROLET_TRAVERSE, 10)])
def test_the_alert_follows_the_minimum_speed(candidate, kph):
  cp = params(candidate)
  assert too_slow(cp, kph - 0.1) and not too_slow(cp, kph + 0.1)
  events = Events()
  events.add(EventName.belowSteerSpeed)
  alert, = events.create_alerts([ET.WARNING], [cp.as_reader(), car.CarState.new_message(vEgo=2.).as_reader(), None, True, 0, None])
  assert f"{kph} km/h" in alert.alert_text_1 + alert.alert_text_2
