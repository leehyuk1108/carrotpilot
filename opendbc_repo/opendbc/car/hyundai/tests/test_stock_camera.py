"""Stock front camera cars of the Elantra AD: decoding, the lead's lateral, and the display-only list."""
import math

import pytest

from opendbc.car import structs
from opendbc.car.hyundai.radar_interface import RadarInterface
from opendbc.car.hyundai.stock_camera import MIN_CYCLES, SCC_LATERAL_SCALE, TRACK_ID_START, StockCameraCars
from opendbc.car.hyundai.values import CAR

BUS = 1
CYCLE_NS = 40_000_000


def cycle_frames(cars, counter, bus=BUS):
  """One camera cycle: 0x738 header, then three frames per car. cars: (id, distance, left-positive lateral, vRel)."""
  frames = [(0x738, (len(cars) | counter << 52).to_bytes(8, 'little'), bus)]
  for slot, (car_id, distance, left, v_rel) in enumerate(cars):
    a = (car_id | round(distance / .05) << 8 | (round(-left / .05) & 0xfff) << 20 | (round(v_rel / .05) & 0xfff) << 40 |
         counter << 52)
    for kind, word in enumerate((a, 36 | counter << 52, counter << 52)):
      frames.append((0x739 + slot * 3 + kind, word.to_bytes(8, 'little'), bus))
  return frames


def feed(camera, cars, cycles=MIN_CYCLES, start=0, bus=BUS):
  for i in range(start, start + cycles):
    camera.update([((i + 1) * CYCLE_NS, cycle_frames(cars, i % 16, bus))])


def test_cars_are_decoded_into_the_comma_camera_frame():
  camera = StockCameraCars(BUS)
  feed(camera, [(3, 30., .75, -2.), (9, 12., -3.25, 5.)])
  lead, side = camera.cars()
  assert (lead.d_rel, lead.y_rel, lead.v_rel) == pytest.approx((30., .5, -2.))
  assert (side.d_rel, side.y_rel, side.v_rel) == pytest.approx((12., -3.5, 5.))


def test_lead_takes_the_camera_position_and_the_others_are_displayed():
  camera = StockCameraCars(BUS)
  feed(camera, [(3, 31., 1.05, -2.), (9, 29., 4.25, -2.), (4, 60., .25, 0.)])
  assert camera.lead_lateral(30., -2., .1) == pytest.approx(.8)
  points = camera.display_points(20.)
  assert [(p.dRel, round(p.yRel, 2), p.vLead) for p in points] == [(29., 4., 18.), (60., 0., 20.)]
  assert all(str(p.radarSource) == "scc" and p.measured and p.trackId >= TRACK_ID_START for p in points)
  assert len({p.trackId for p in points}) == 2


@pytest.mark.parametrize("count", [-1, 0, 1, 2, 3])
def test_radar_count_stands_in_when_the_camera_has_no_such_car(count):
  camera = StockCameraCars(BUS)
  assert camera.lead_lateral(30., -2., count * .1) == pytest.approx(count * .1 * SCC_LATERAL_SCALE)
  # another distance, another speed, another lane
  feed(camera, [(3, 45., .25, -2.), (5, 30., .25, 5.), (7, 30., 7., -2.)])
  assert camera.lead_lateral(30., -2., count * .1) == pytest.approx(count * .85)
  assert len(camera.display_points(20.)) == 3


def test_matched_car_is_kept_between_two_that_fit():
  camera = StockCameraCars(BUS)
  feed(camera, [(3, 30., .25, 0.), (5, 31.2, .25, 0.)])
  camera.lead_lateral(30., 0., 0.)
  first = camera.lead_id
  camera.lead_lateral(30.9, 0., 0.)
  assert camera.lead_id == first


def test_a_new_car_waits_and_a_lost_camera_clears():
  camera = StockCameraCars(BUS)
  feed(camera, [(3, 30., 3.75, 0.)], MIN_CYCLES - 1)
  assert camera.display_points(20.) == []
  feed(camera, [(3, 30., 3.75, 0.)], 1, MIN_CYCLES - 1)
  assert len(camera.display_points(20.)) == 1
  camera.update([((MIN_CYCLES + 5) * CYCLE_NS, [])])
  assert camera.cars() == () and camera.display_points(20.) == []


def test_other_buses_and_far_cars_are_ignored():
  camera = StockCameraCars(BUS)
  feed(camera, [(3, 30., 3.75, 0.)], bus=0)
  assert camera.cars() == ()
  feed(camera, [(3, 120., 3.75, 0.), (4, 60., 14., 0.)], start=20)
  assert len(camera.cars()) == 2 and camera.display_points(20.) == []


def interface(car=CAR.HYUNDAI_ELANTRA):
  CP = structs.CarParams()
  CP.carFingerprint, CP.brand = car, "hyundai"
  CP.safetyConfigs = [structs.CarParams.SafetyConfig()]
  return RadarInterface(CP)


def scc11(distance, v_rel, count):
  word = 1 << 22 | (count + 200) << 24 | round(distance * 10) << 33 | round((v_rel + 170) * 10) << 44
  return word.to_bytes(8, 'little')


def drive(radar, cars, count, updates=80):
  result = None
  for i in range(updates):
    now = (i + 1) * 10_000_000
    frames = [(0x420, scc11(30., -2., count), 0), (0x421, bytes(8), 0)] if i % 2 == 0 else []
    if i % 4 == 0:
      frames += cycle_frames(cars, i // 4 % 16)
    published = radar.update([(now, frames)])
    result = published if published is not None else result
  return result


def test_interface_corrects_the_lead_and_keeps_other_cars_out_of_the_control_points():
  result = drive(interface(), [(3, 30.5, 1.05, -2.), (9, 20., 4.25, 3.)], 1)
  assert [p.trackId for p in result.points] == [0]
  assert result.points[0].yRel == pytest.approx(.8, abs=1e-5)
  assert result.points[0].dRel == pytest.approx(30.)
  assert [(p.dRel, round(p.yRel, 2)) for p in result.displayPoints] == [(20., 4.)]
  assert not result.hasDisplayData and math.isnan(result.displayPoints[0].aRel)


def test_other_cars_keep_the_dbc_lateral():
  radar = interface(CAR.HYUNDAI_SONATA)
  assert radar.stock_camera is None
  result = drive(radar, [(3, 30.5, 1.05, -2.), (9, 20., 4.25, 3.)], 1)
  assert result.points[0].yRel == pytest.approx(-.1, abs=1e-5)
  assert len(result.displayPoints) == 0
