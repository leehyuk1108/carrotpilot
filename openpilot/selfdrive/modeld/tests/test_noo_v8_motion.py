"""Which frames Springbok NOO v8 may follow a route with (jetlink/noo_v8.py motion())."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.modeld.jetlink import noo_v8

NOW, BOOT = 1000., 1500.  # s: the camera's clock is not monotonic()


class SM(dict):
  def __init__(self):
    super().__init__(carState=NS(gearShifter='drive', vEgo=10.), carControl=NS(currentCurvature=.002),
                     liveCalibration=NS(calStatus='calibrated'))
    self.valid, self.alive = dict.fromkeys(self, True), dict.fromkeys(self, True)
    self.recv_time, self.logMonoTime = dict.fromkeys(self, NOW - .01), dict.fromkeys(self, int((NOW - .012) * 1e9))


@pytest.fixture(autouse=True)
def clock(monkeypatch):
  now = [NOW]
  monkeypatch.setattr(noo_v8.time, 'monotonic', lambda: now[0])
  monkeypatch.setattr(noo_v8, 'camera_clock', lambda: BOOT + now[0] - NOW)
  return now


def picture(age, frame=7):
  return NS(frame_id=frame, timestamp_eof=round((BOOT - age) * 1e9))


@pytest.mark.parametrize('age', [-.0249, -.0124, -.003, -1e-6, 0., .003, .023, .149])
def test_a_picture_that_is_there_before_its_calculated_end_can_be_followed(age):
  motion = noo_v8.motion(SM(), picture(age))
  assert motion is not None and motion.frame == 7 and motion.timestamp == picture(age).timestamp_eof
  # and not for longer than one that is there on time: the car's own messages are .012 old
  assert motion.until == pytest.approx(NOW + noo_v8.FRESH - max(.012, age), abs=1e-6)


@pytest.mark.parametrize('age', [-1e6, -1., -.0251, .1501, 1.])
def test_a_picture_of_another_time_cannot(age):
  assert noo_v8.motion(SM(), picture(age)) is None


@pytest.mark.parametrize('service', ['carState', 'carControl'])
@pytest.mark.parametrize('stamp', ['recv_time', 'logMonoTime'])
@pytest.mark.parametrize('age', [-.001, .151])
def test_the_messages_of_the_car_get_no_such_allowance(service, stamp, age):
  sm = SM()
  getattr(sm, stamp)[service] = NOW - age if stamp == 'recv_time' else int((NOW - age) * 1e9)
  assert noo_v8.motion(sm, picture(-.003)) is None


def test_the_route_stays_with_the_pictures_of_a_c3x():
  """Those of 2026-12-31 came from 6 ms before to 12 ms after their calculated end, on either side of it in turn."""
  noo, ages = noo_v8.Navigation(), np.random.default_rng(1).uniform(-.006, .012, 200)
  for frame, age in enumerate(ages):
    views = {'navigation': np.zeros((1, 47), np.float32), 'nav_map': np.ones((1, 1, 256, 256), np.float32)}
    views['navigation'][0, [noo_v8.RIGHT, 46]] = 1., .3
    assert noo.prepare(views, noo_v8.motion(SM(), picture(age, frame))) == (True, True)
    assert views['navigation'][0, noo_v8.RIGHT] == 1. and views['nav_map'].all() and noo.command == noo_v8.RIGHT
