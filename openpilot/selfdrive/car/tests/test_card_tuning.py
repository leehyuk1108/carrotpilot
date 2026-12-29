"""card._vehicle_tuning: a car's carstate and carcontroller send the same with their settings from the I/O thread, and open no file for them."""
import re
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from openpilot.common.control_io import ControlIO
from openpilot.selfdrive.car.card import Car

DEFAULTS = dict(re.findall(r'\{"(\w+)", \{[^}]*?, "([^"]*)"\}\}', (Path(__file__).parents[3] / 'common/params_keys.h').read_text(encoding='utf-8')))
DEFAULTS['FingerPrints'] = str({bus: {} for bus in range(8)})
CARS = ('CHEVROLET_TRAVERSE', 'CHEVROLET_MALIBU_ASCM', 'CHEVROLET_BOLT_EUV', 'CHEVROLET_BOLT_ACC_PEDAL', 'HYUNDAI_IONIQ_5', 'HYUNDAI_ELANTRA',
        'KIA_NIRO_EV', 'TOYOTA_RAV4', 'HONDA_CIVIC', 'MAZDA_CX5_2022', 'VOLKSWAGEN_ID4_MK1')
VALUES = ({}, {'CustomSteerMax': '200', 'CustomSteerDeltaUp': '3', 'CustomSteerDeltaDown': '5', 'LongPitch': '1', 'EVTable': '0', 'IsMetric': '1',
               'StopBrakeEase': '30', 'StopCreepBrake': '0', 'TraverseCoastBrake': '1', 'BoltLowSpeedBrake': '1', 'AutoStopOff': '1',
               'GmClusterTakeSteering': '1', 'SpeedFromPCM': '2', 'HapticFeedbackWhenSpeedCamera': '1', 'CruiseButtonTest1': '3'})


class Files:
  """Params over params_keys.h's defaults; reads: what was read."""
  values, reads = {}, []

  def __init__(self, *args):
    pass

  def _text(self, key):
    self.reads.append(key)
    return self.values.get(key, DEFAULTS.get(key, ''))

  def get(self, key, block=False, return_default=False):
    text = self._text(key)
    return int(text) if re.fullmatch(r'-?\d+', text) else text or None

  def get_bool(self, key, block=False):
    return self._text(key) == '1'

  def get_int(self, key, block=False):
    return int(float(self._text(key) or 0))

  def get_float(self, key, block=False):
    return float(self._text(key) or 0)

  def put(self, key, value, *args):
    self.values[key] = str(int(value)) if isinstance(value, bool) else str(value)

  put_bool = put_int = put_float = put_nonblocking = put_bool_nonblocking = put_int_nonblocking = put_float_nonblocking = put

  def remove(self, key):
    self.values.pop(key, None)


def drive(fingerprint, values, tuned):
  """The CAN messages of 1.2 s, and the settings read in that loop."""
  Files.values, Files.reads = dict(values), []
  make = interfaces[fingerprint]
  CP = make.get_non_essential_params(fingerprint)
  CI = make(CP)
  if tuned:
    Car._vehicle_tuning(NS(CP=CP, CI=CI, params=Files()), ControlIO(lambda: 0.))
  sent, reads = [], set()
  for frame in range(120):
    Files.reads.clear()
    CC = structs.CarControl(enabled=True, latActive=frame % 60 > 10, longActive=frame % 60 > 20)
    CC.actuators.torque, CC.actuators.accel = .4 - frame * .005, 1. - frame * .02
    CC.actuators.longControlState = structs.CarControl.Actuators.LongControlState.pid
    CI.update([])
    actuators, messages = CI.apply(CC.as_reader(), frame * 10_000_000)
    sent.append((actuators.to_dict(), messages))
    reads.update(Files.reads)
  return sent, reads


@pytest.mark.parametrize('values', VALUES)
@pytest.mark.parametrize('fingerprint', CARS)
def test_the_same_messages_without_a_file(fingerprint, values, monkeypatch):
  for name, module in list(sys.modules.items()):
    if name.startswith(('opendbc.car', 'openpilot.selfdrive.car')) and hasattr(module, 'Params') and not name.endswith(__name__.split('.')[-1]):
      monkeypatch.setattr(module, 'Params', Files)
  before, read_before = drive(fingerprint, values, False)
  after, read_after = drive(fingerprint, values, True)
  assert after == before
  if fingerprint not in ('HYUNDAI_ELANTRA', 'KIA_NIRO_EV'):   # (these wait for the car's own messages first)
    assert any(messages for _, messages in after)
  if not fingerprint.startswith('VOLKSWAGEN'):
    assert read_before
  assert read_after <= {'ControlsReady'}, sorted(read_after)
