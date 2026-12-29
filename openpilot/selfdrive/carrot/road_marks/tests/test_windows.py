"""Somebody in the lane right beside us, through the windows in the driver camera's picture: windows.py with drawn pictures."""
import cv2
import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks import windows as W

SIZE, STRIDES = (1344, 760), (1408, 704)
SPEED, DT = 14., .05
SILL = W.HORIZON + 26        # the plane's row where the glass ends
PATTERN = np.random.default_rng(3)
ROAD = cv2.GaussianBlur(PATTERN.uniform(-1, 1, (40, 6000)).astype(np.float32), (9, 3), 0) * 90 + 90
FIELD = cv2.GaussianBlur(np.random.default_rng(5).uniform(-1, 1, (1500, 1500)).astype(np.float32), (5, 5), 0) * 160 + 90
SIDE = cv2.GaussianBlur(PATTERN.uniform(-1, 1, (W.HIGH, 900)).astype(np.float32), (9, 3), 0) * 130 + 120


def plane(t, speed=SPEED, car=None, sill=SILL):
  """What is seen through the glass at t: the road, and somebody: (how far his front is along at 0, its speed to the rear in the plane's
  units a second, the row that his body reaches down to, his length)"""
  out = np.full((W.HIGH, W.WIDE), 150., np.float32)
  for row in range(W.HORIZON + 1, W.HIGH):
    below = (row - W.HORIZON) / W.PX * 2                      # the road's distance to the side: height / below
    at = (np.arange(W.WIDE) / W.PX / below * W.HEIGHT - speed * t) * 60
    out[row] = np.interp(at % 5900, np.arange(6000), ROAD[row % 40])
  if car is not None:
    start, moves, bottom, length = car
    at = np.arange(W.WIDE) - (start + moves * t) * W.PX
    his = (at >= 0) & (at < length * W.PX)
    out[W.HORIZON - 25:bottom, his] = SIDE[W.HORIZON - 25:bottom, at[his].astype(int)]
  out[sill:] = 20.                                            # the door
  return out


def look(window, seconds, begin=0., speed=SPEED, dark=None, **what):
  """whether somebody was told at each picture"""
  told = []
  for i in range(int(seconds / DT)):
    light = plane(begin + i * DT, speed, **what)
    told.append(window.step(light, np.zeros_like(light) if dark is None else dark, speed, DT))
  return np.array(told)


@pytest.fixture(scope='module')
def learned():
  window = W.Window()
  assert not look(window, 12).any()                           # the road alone is nobody
  return window.learned


def test_the_glass_is_learned_from_the_road_that_streams_by(learned):
  glass = W.Window(learned=learned).glass
  below = W.ROWS + W.CELL_H <= SILL
  assert glass[below].mean() > .8 and not glass[W.ROWS >= SILL].any()


def test_who_goes_by_shows_how_far_down_the_glass_goes(learned):
  """by night the road just above the sill is black"""
  black, window = SILL - 12, W.Window()

  def night(i, car=None):
    light = plane(i * DT, car=car, sill=SILL)
    ahead = np.arange(W.WIDE) - 0 if car is None else np.arange(W.WIDE) - (car[0] + car[1] * i * DT) * W.PX
    his = np.zeros(W.WIDE, bool) if car is None else (ahead >= 0) & (ahead < car[3] * W.PX)
    light[black:SILL, ~his] = 5.
    return light
  for i in range(300):
    window.step(night(i), np.zeros((W.HIGH, W.WIDE)), SPEED, DT)
  lowest = W.ROWS[window.glass.any(1)].max()
  assert lowest < black
  for _ in range(4):
    for i in range(70):
      window.step(night(i, (.0, .3, SILL, .7)), np.zeros((W.HIGH, W.WIDE)), SPEED, DT)
  assert W.ROWS[window.glass.any(1)].max() >= SILL - W.CELL_H - W.STEP_Y > lowest


def test_nobody_is_told_before_there_is_known_glass():
  window = W.Window()
  assert not look(window, 1.5, car=(.2, .15, SILL, 1.)).any()


@pytest.mark.parametrize('moves', [.25, -.25])                # he falls back, he comes by
def test_who_goes_along_beside_us_is_told(learned, moves):
  told = look(W.Window(learned=learned), 3, car=(.1 if moves > 0 else .7, moves, SILL, .7))
  assert told[20:50].mean() > .9 and told.argmax() * DT < 1.


def test_he_is_gone_soon_after_he_has_gone(learned):
  window = W.Window(learned=learned)
  assert look(window, 2, car=(.1, .25, SILL, .7))[-1]
  assert not look(window, 2, begin=2.)[25:].any()


def test_after_a_while_without_pictures_he_is_not_told_any_more(learned):
  window, still = W.Window(learned=learned), np.zeros((W.HIGH, W.WIDE), np.float32)
  assert look(window, 2, car=(.1, .25, SILL, .7))[-1]
  window.forget(.2)                                           # some pictures were lost
  assert window.beside and window.step(still, still, SPEED, DT)
  assert not any([window.step(still, still, SPEED, DT) for _ in range(20)][10:])                     # no longer than without the gap
  window = W.Window(learned=learned)
  assert look(window, 2, car=(.1, .25, SILL, .7))[-1]
  window.forget(10.)
  assert not window.beside and not window.somebody
  assert not any(window.step(still, still, 0., DT) for _ in range(20))


def test_two_lanes_over_is_not_beside_us(learned):
  """he stands on his wheels above the sill, and the road is seen below him"""
  window = W.Window(learned=learned)
  told = look(window, 3, car=(.1, .2, SILL - 11, .8))
  assert not told.any()


def test_while_we_stand_nobody_is_told(learned):
  window = W.Window(learned=learned)
  assert not look(window, 3, speed=0., car=(.1, .25, SILL, .7)).any()


def test_what_sticks_to_the_glass_is_no_car():
  dirt = (PATTERN.uniform(0, 1, (W.HIGH, W.WIDE)) > .8) * 60.
  dirt[:, 60:] = 0
  window, told = W.Window(), []
  for i in range(500):
    told.append(window.step(plane(i * DT) * (dirt == 0) + dirt, np.zeros((W.HIGH, W.WIDE)), SPEED, DT))
  assert not np.any(told)


def test_who_keeps_beside_us_to_the_centimetre_is_mirrored_in_the_glass(learned):
  window, told = W.Window(learned=learned), []
  for i in range(120):
    light = plane(i * DT)
    light[W.HORIZON - 25:SILL] = plane(min(i, 30) * DT, car=(.1, .25, SILL, .7))[W.HORIZON - 25:SILL]  # he comes, and then nothing moves
    told.append(window.step(light, np.zeros_like(light), SPEED, DT))
  assert any(told[20:40]) and not any(told[70:])


def test_what_looks_like_a_car_by_chance_goes_now_fast_now_slowly(learned):
  window, told, gone = W.Window(learned=learned), [], 0.
  for i in range(80):
    gone += (2 if i // 2 % 2 else 10) / W.PX                  # columns to the next picture
    light = plane(i * DT, car=(gone % .6, 0., SILL, .8))
    told.append(window.step(light, np.zeros_like(light), SPEED, DT))
  assert not any(told)


def turning(t, speed, turn):
  """The ground on our left while we turn to the left, 8 cm for each of FIELD's pixels"""
  row, column = np.mgrid[W.HORIZON + 1:W.HIGH, 0:W.WIDE].astype(np.float32)
  left = W.HEIGHT / ((row - W.HORIZON) / W.PX * 2)
  ahead, angle = -(W.ALONG[0] + column / W.PX) * left, turn * t
  x = speed / turn * np.sin(angle) + ahead * np.cos(angle) - left * np.sin(angle)
  y = speed / turn * (1 - np.cos(angle)) + ahead * np.sin(angle) + left * np.cos(angle)
  out = np.full((W.HIGH, W.WIDE), 150., np.float32)
  out[W.HORIZON + 1:] = cv2.remap(FIELD, (x / .08).astype(np.float32), (y / .08).astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
  out[SILL:] = 20.
  return out


def test_as_we_turn_the_ground_goes_round_us(learned):
  told = {}
  for known in (0., .4):
    window = W.Window(learned=learned, side=1)
    told[known] = [window.step(light := turning(i * DT, 6., .4), np.zeros_like(light), 6., DT, known) for i in range(100)]
  assert not any(told[.4])


def test_the_ground_streams_by_slower_when_the_camera_is_higher_up(learned):
  glass = np.array(learned)
  glass[3:] = W.GROUND[0]
  window = W.Window(learned=glass)
  told = [window.step(light := plane(i * DT, .62 * SPEED), np.zeros_like(light), SPEED, DT) for i in range(400)]
  assert not any(told)
  assert window.learned[3][1:].max() < .65 and learned[3][1:].min() > .85  # but for the first row, where hardly anything can be told


@pytest.mark.parametrize('bottom, beside', [(W.HIGH - 5, False), (W.HIGH, True)])
def test_where_the_glass_goes_on_below_the_picture_he_has_to_fill_it(bottom, beside):
  window = W.Window()
  look(window, 12, sill=W.HIGH)
  assert window.glass[-1].mean() > .8
  assert look(window, 3, car=(.1, .25, bottom, .7), sill=W.HIGH).any() == beside


def test_a_hand_before_the_glass_is_left_out(learned):
  """lit by the camera, it is far brighter in infrared light than all around"""
  window, told = W.Window(learned=learned), []
  for i in range(60):
    light, own = plane(i * DT), np.full((W.HIGH, W.WIDE), 10., np.float32)
    x = 40 + 2 * i
    light[W.HORIZON - 20:SILL, x:x + 90] = SIDE[W.HORIZON - 20:SILL, :90]
    own[W.HORIZON - 20:SILL, x:x + 90] = 160.
    told.append(window.step(light, own, SPEED, DT))
  assert not any(told)


def test_our_own_infrared_light_is_told_from_the_light_outside():
  lamp, own = np.array([200.]), np.array([40.])
  red, blue = W.INFRARED
  light, mine = W.outside(lamp + own * blue, lamp + own, lamp + own * red)
  assert light == pytest.approx(200) and mine == pytest.approx(40)


@pytest.mark.parametrize('size', list(W.FOCAL))
def test_the_places_are_beside_the_car_and_their_heights_right(size):
  for side in (1, -1):
    x, y = W.places(side, size)
    assert ((x - size[0] / 2) * side > 0).all()               # we are on the picture's right half when we look at the left window
    assert (np.diff(y[:, 100]) > 0).all() and (np.diff((x - size[0] / 2) * side, axis=1) < 0).all()       # down is down, back is toward the middle
    inside = (x > 0) & (x < size[0]) & (y > 0) & (y < size[1])
    assert inside[W.TOP:, 40:].all()
  # straight to the side and level is where the lens has a right angle, turned by the camera's tilt
  x, y = W.places(1, size, W.TILT[size])
  column = (1 / np.tan(np.radians(60)) - W.ALONG[0]) * W.PX   # 60 deg off straight back
  assert np.interp(column, np.arange(W.WIDE), x[W.HORIZON]) == pytest.approx(size[0] / 2 + W.FOCAL[size] * np.radians(60), abs=.5)
  assert y[W.HORIZON] == pytest.approx(size[1] / 2)


def test_the_pieces_are_found_where_they_have_gone():
  before, now = PATTERN.normal(0, 20, (2, W.HIGH, W.WIDE)).astype(np.float32)
  now[1:, 9:] = before[:-1, :-9]                              # 9 columns to the rear, one row down
  alike, contrast = W.compare(before, now, (0, len(W.ROWS) - 1, 0, len(W.COLUMNS) - 1))
  assert (W.GONE[alike.argmax(2)][:, :-1] == 9).all() and alike.max(2)[:, :-1].min() > .99 and contrast == pytest.approx(20, rel=.3)
  part, _ = W.compare(before, now, (2, 4, 3, 9))
  assert np.allclose(part, alike[2:5, 3:10], atol=1e-4)
  for i, j, gone in ((0, 0, 5), (3, 7, -20), (6, 10, 30)):    # as OpenCV has it
    row, column = W.ROWS[i] + W.SEEK, W.COLUMNS[j]
    piece = before[row:row + W.CELL_H - 2 * W.SEEK, column:column + W.CELL_W]
    there = max(cv2.matchTemplate(now[row + up:row + up + len(piece), column + gone:column + gone + W.CELL_W], piece, cv2.TM_CCOEFF_NORMED)[0, 0]
                for up in range(-W.SEEK, W.SEEK + 1))
    assert alike[i, j, gone + W.REACH] == pytest.approx(there, abs=1e-3)


def test_where_there_is_nothing_to_be_seen_nothing_is_found():
  """single precision is not enough for a bright even piece: it was as much alike as 2.3"""
  before = np.random.default_rng(12).normal(50, 5, (W.HIGH, W.WIDE)).astype(np.float32)
  now = np.random.default_rng(14).normal(0, 5, before.shape).astype(np.float32)
  now[:, 80:116] = 150.
  everywhere = 0, len(W.ROWS) - 1, 0, len(W.COLUMNS) - 1
  for one, other in ((before, now), (now, before), (now, now), (now * 0, now), (now * 0, now * 0)):
    alike, _ = W.compare(one, other, everywhere)
    assert np.isfinite(alike).all() and np.abs(alike).max() < 1 + 1e-3
  alike, _ = W.compare(before, now, everywhere)
  assert np.array([alike[:, j, W.GONE == 80 - column] for j, column in enumerate(W.COLUMNS) if abs(80 - column) <= W.REACH]).max() < .1


def test_the_whole_way_from_the_cameras_picture(learned):
  """The plane laid into a picture of the driver camera, on the right window only"""
  windows = W.Windows(SIZE, STRIDES, 1., learned=(learned, learned))
  x, y = W.places(-1, SIZE, 1.)
  # where in the plane each of the camera's pixels is
  u, v = np.meshgrid(np.arange(SIZE[0]) + .5, np.arange(SIZE[1]) + .5)
  tilt, focal = np.radians(W.TILT[SIZE] - 1.), W.FOCAL[SIZE]
  dx, dy = SIZE[0] / 2 - u, v - SIZE[1] / 2
  r = np.maximum(np.hypot(dx, dy), 1e-6)
  aside, below, ahead = np.sin(r / focal) * dx / r, np.sin(r / focal) * dy / r, np.cos(r / focal)
  aside = np.where(aside > .05, aside, np.nan)
  up, back = (-below * np.cos(tilt) - ahead * np.sin(tilt)) / aside, (-below * np.sin(tilt) + ahead * np.cos(tilt)) / aside
  at = np.nan_to_num((back - W.ALONG[0]) * W.PX, nan=-1e4).astype(np.float32), np.nan_to_num(W.HORIZON - up * W.PX / 2, nan=-1e4).astype(np.float32)
  row, column = 30, 120
  assert (at[0][int(y[row, column]), int(x[row, column])], at[1][int(y[row, column]), int(x[row, column])]) == pytest.approx((column, row), abs=1.)
  told, grey = [], np.full(STRIDES[1] * SIZE[1] // 2, 128, np.uint8)
  for i in range(45):
    light = cv2.remap(plane(i * DT, car=(.1, .25, SILL, .7)), *at, cv2.INTER_LINEAR, borderValue=90.)
    raw = np.zeros((SIZE[1], STRIDES[0]), np.uint8)
    raw[:, :SIZE[0]] = np.clip(light / 1.164 + 16, 0, 255)
    told.append(windows.step(raw.ravel(), grey, grey, SPEED, DT))
  told = np.array(told)
  assert told[25:, 1].mean() > .9 and not told[:, 0].any() and not windows.night
