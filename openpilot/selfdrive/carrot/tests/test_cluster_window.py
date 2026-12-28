"""The window on the side of the turn signal: where it is in the driver camera's picture, how it is shown, and when."""
import json
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[4]
CLUSTER = ROOT / "openpilot/selfdrive/carrot/cluster"
sys.path[:0] = [path for path in (str(ROOT), str(CLUSTER)) if path not in sys.path]
import cluster_window as W
SIZES = list(W.DEFAULT_AREA)
SHARED = ROOT / "openpilot/selfdrive/carrot/web/tests/fixtures/window_sight.json"


def seen(point, size):
  """The pixel of a point right of, below and ahead of the camera, by the lens itself"""
  focal, bend = W.lens_of(size)
  out = math.hypot(point[0], point[1])
  angle = math.atan2(out, point[2])
  r = focal * angle * (1 - bend * angle ** 2)
  return size[0] / 2 + r * point[0] / out, size[1] / 2 + r * point[1] / out


@pytest.mark.parametrize("size", SIZES)
def test_a_pixels_ray_leads_back_to_the_pixel(size):
  for x in (0.02, 0.3, 0.49, 0.8, 0.97):
    for y in (0.1, 0.5, 0.9):
      ray = W.ray(x, y, size)
      assert math.hypot(*ray) == pytest.approx(1.0)
      assert seen(ray, size) == pytest.approx((x * size[0], y * size[1]), abs=0.01)


@pytest.mark.parametrize("size", SIZES)
@pytest.mark.parametrize("side", W.SIDES)
def test_what_is_straight_outside_is_straight_on_the_panel(size, side):
  """The point of it all (user, 2026-12-28): no bending, and nothing wider than it is"""
  corners = W.DEFAULT_AREA[size][side]
  sight = W.sight(corners, size)
  middle, across = np.array([math.sin(sight.turn), 0.0, math.cos(sight.turn)]), np.array([math.cos(sight.turn), 0.0, -math.sin(sight.turn)])
  down = np.array([0.0, 1.0, 0.0])
  for i, j in ((0.0, 0.0), (0.3, 0.8), (0.5, 0.5), (1.0, 0.2)):       # a flat board facing that way keeps its shape
    x, y = sight.left + i * sight.wide, sight.top + j * sight.high
    assert sight.at(i, j, size) == pytest.approx(seen(5.0 * (middle + across * x + down * y), size), abs=0.01)
  rays = np.array([W.ray(*corner, size) for corner in corners])
  rays /= (rays @ middle)[:, None]
  for told, start, long in ((rays @ across, sight.left, sight.wide), (rays @ down, sight.top, sight.high)):
    at = np.sort((told - start) / long)                                # each edge is between the two corners on its side
    assert at[0] <= 1e-6 and at[1] >= -1e-6 and at[2] <= 1 + 1e-6 and at[3] >= 1 - 1e-6 and at[0] > -0.35 and at[3] < 1.35
  assert (sight.turn > 0) == (side == "left")


@pytest.mark.parametrize("corners, aspect", [
  (((0.80, 0.1), (0.84, 0.1), (0.84, 0.9), (0.80, 0.9)), 0.7), (((0.1, 0.48), (0.9, 0.48), (0.9, 0.52), (0.1, 0.52)), 2.2)])
def test_a_slit_shows_what_is_around_it_rather_than_being_stretched(corners, aspect):
  sight = W.sight(corners, SIZES[0])
  assert sight.aspect == pytest.approx(aspect) and max(sight.wide, sight.high) < 5.0


@pytest.mark.parametrize("size", [*SIZES, (1000, 600)])
@pytest.mark.parametrize("corners", [((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)), ((0.96, 0.9), (1.0, 0.9), (1.0, 1.0), (0.96, 1.0)),
                                     ((0.0, 0.0), (0.04, 0.0), (0.04, 0.04), (0.0, 0.04)), ((0.9, 0.7), (0.7, 0.7), (0.7, 0.3), (0.9, 0.3))])
def test_what_is_read_lies_in_the_picture_whatever_was_set(size, corners):
  x, y, width, height = W.crop(corners, size)
  assert x >= 0 and y >= 0 and x + width <= size[0] and y + height <= size[1] and width >= 16 and height >= 2
  assert x % 16 == width % 16 == 0 and y % 2 == height % 2 == 0


@pytest.mark.parametrize("size", SIZES)
@pytest.mark.parametrize("side", W.SIDES)
def test_all_that_is_shown_is_read(size, side):
  corners = W.DEFAULT_AREA[size][side]
  sight, (x, y, width, height) = W.sight(corners, size), W.crop(corners, size)
  for i in np.linspace(0, 1, 23):
    for j in np.linspace(0, 1, 23):
      px, py = sight.at(i, j, size)
      if 0 <= px < size[0] // 16 * 16 and 0 <= py < size[1]:
        assert x <= px <= x + width and y <= py <= y + height


LINES = ((0.75, 0.30), (0.75, 0.30), (0.95, 0.60), (0.95, 0.60)), ((0.1, 0.2), (0.3, 0.6), (0.3, 0.6), (0.1, 0.2))
LOOKS = (((0.5, 0.5, 0.5), 1.0, 1.0), ((0.8, 0.45, 0.75), 1.0, 1.0), ((0.3, 0.05, 0.28), 2.8, 1.0), ((0.9, 0.1, 0.1), 1.6, 1.0),
         ((0.35, 0.22, 0.02), 2.8, 1.0), ((1.0, 1.0, 1.0), 1.2, 0.0), ((0.1, 0.12, 0.1), 2.0, 0.4))


def look(rgb, gain, glass=1.0):
  """What cluster_window_draw.py's shader makes of a colour, 0..1"""
  def step(low, high, value):
    t = min(1.0, max(0.0, (value - low) / (high - low)))
    return t * t * (3.0 - 2.0 * t)
  rgb, card, white, grain = np.array(rgb, float), np.array((17, 20, 27)) / 255, np.array((0.80, 0.835, 0.89)), min(1.0, max(0.0, gain - 1.1))
  lamp = max(0.0, min(rgb[0], rgb[2]) - rgb[1])
  indoors = grain * step(0.15, 0.45, lamp / max(rgb[0], rgb[2], 0.05))
  rgb = (rgb - (lamp, 0.0, lamp)) * gain * (1.0 - 0.6 * indoors)
  light, dark = rgb @ (0.25, 0.62, 0.13), 0.05 + 0.035 * grain
  tone = min(1.0, max(0.0, (light - dark) / (1.0 - dark))) ** 0.75
  tone += (step(0.0, 1.0, tone) - tone) * 0.5
  seen = card + (white - card) * tone + (rgb - light) * (0.08 + 0.54 * step(0.30, 0.75, rgb.max() - rgb.min()) * (1.0 - indoors))
  return np.clip(card + (seen - card) * (0.1 + 0.9 * glass), 0.0, 1.0)


def test_the_colours_belong_to_the_panel():
  """No pink from the infrared lamp, the panel's own dark, no white that dazzles; a lamp keeps its colour"""
  assert np.ptp(look((0.8, 0.45, 0.75), 1.0) * 255) < 32 and np.ptp(look((0.35, 0.05, 0.3), 2.8) * 255) < 16
  assert look((0.0, 0.0, 0.0), 2.8) == pytest.approx(np.array((17, 20, 27)) / 255, abs=0.01) and look((1.0, 1.0, 1.0), 2.8).max() < 0.9
  red, amber = look((0.9, 0.1, 0.1), 1.0), look((0.9, 0.6, 0.05), 1.0)
  assert red[0] > red[1] + 0.3 and amber[0] > amber[2] + 0.4
  assert look((1.0, 1.0, 1.0), 1.0, 0.0).max() < 0.2                    # what is not the glass


def test_the_glass_is_within_its_four_sides_whichever_way_they_go():
  corners, size = W.DEFAULT_AREA[SIZES[0]]["left"], SIZES[0]
  sight = W.sight(corners, size)
  for order in (corners, corners[::-1]):
    sides = np.array(W.glass(order, size, sight, 400.0, 300.0))
    assert (sides @ (200.0, 150.0, 1.0)).min() > 40.0 and (sides @ (200.0, 400.0, 1.0)).min() < 0.0
  assert (np.array(W.glass((corners[0], corners[0], *corners[2:]), size, sight, 400.0, 300.0)) @ (200.0, 180.0, 1.0)).min() > 0.0
  for flat in LINES:                                                    # only a line of it is left: it has no inside
    assert W.glass(flat, size, W.sight(flat, size), 400.0, 300.0) == [(0.0, 0.0, 1e4)] * 4
    assert not W.valid_corners(flat)
  assert W.valid_corners(corners) and W.valid_corners(corners[::-1]) and not W.valid_corners((corners[0], corners[2], corners[1], corners[3]))
  for more in (0.0017, 0.004, 0.02):                                    # and nearly so: as on the editor's card, which is of another width
    thin = (0.75, 0.3), (0.75 + more, 0.3), (0.95 + more, 0.6), (0.95, 0.6)
    assert not W.valid_corners(thin)
    assert len({tuple(side[2] == 1e4 for side in W.glass(thin, size, W.sight(thin, size), wide, wide * 0.75)) for wide in (150, 416, 640, 1100)}) == 1


def test_the_page_shows_the_same_as_the_panel():
  """web/tests/window_view.test.mjs reads the same numbers."""
  cases = []
  for size in SIZES:
    for side in W.SIDES:
      corners = W.DEFAULT_AREA[size][side]
      sight = W.sight(corners, size)
      cases.append({"size": size, "lens": W.LENSES[size], "corners": corners, "sight": sight, "aspect": sight.aspect,
                    "at": [[i, j, *sight.at(i, j, size)] for i, j in ((0, 0), (1, 0), (0.25, 0.6), (1, 1))],
                    "glass": W.glass(corners, size, sight, 400.0, 300.0),
                    "looks": [[rgb, gain, glass, look(rgb, gain, glass).tolist()] for rgb, gain, glass in LOOKS]})
  now = json.loads(json.dumps(cases))
  if os.environ.get("WRITE_FIXTURES"):
    SHARED.write_text(json.dumps(now, indent=1) + "\n")
  for one, before in zip(now, json.loads(SHARED.read_text()), strict=True):
    assert one["corners"] == before["corners"] and one["lens"] == before["lens"]
    assert np.ravel([*one["sight"], one["aspect"]]) == pytest.approx(np.ravel([*before["sight"], before["aspect"]]))
    assert np.array(one["at"]) == pytest.approx(np.array(before["at"])) and np.array(one["glass"]) == pytest.approx(np.array(before["glass"]))
    assert all(np.array(a[3]) == pytest.approx(np.array(b[3])) for a, b in zip(one["looks"], before["looks"], strict=True))


@pytest.mark.parametrize("text", [None, "", b"", "{", "[]", "3", '{"left": 1}', '{"left": [[0,0],[1,0],[1,1]]}', '{"left": [[0,0],[2,0],[1,1],[0,1]]}',
                                  '{"left": [[0.5,0.5],[0.51,0.5],[0.51,0.51],[0.5,0.51]]}', '{"left": [["a",0],[1,0],[1,1],[0,1]]}',
                                  '{"left": [[NaN,0],[1,0],[1,1],[0,1]]}'])
def test_what_is_no_window_is_not_taken(text):
  assert W.read_area(text) is None


def test_what_was_saved_comes_back_and_the_other_side_stays_the_usual_one():
  left = ((0.7, 0.3), (0.9, 0.3), (0.95, 0.7), (0.75, 0.55))
  text = W.write_area({"left": left})
  for form in (text, text.encode(), json.loads(text)):
    area = W.read_area(form)
    assert area == {"left": left} and W.corners_of(area, "right", SIZES[0]) == W.DEFAULT_AREA[SIZES[0]]["right"]
  assert W.corners_of(None, "left", (640, 480)) is None


def right_of(aspect):
  return W.place("right", aspect, 3)


@pytest.mark.parametrize("layout", W.PLACES)
@pytest.mark.parametrize("aspect", [0.7, 1.33, 2.2])
def test_the_left_one_is_on_the_left_and_the_right_one_as_far_from_the_right(layout, aspect):
  left, right = (W.place(side, aspect, layout) for side in W.SIDES)
  assert left[0] == pytest.approx(1920 - right[0] - right[2]) and left[0] + left[2] < 960 < right[0]
  assert left[1:] == right[1:] and left[2] / left[3] == pytest.approx(aspect) and W.TOP <= left[1] and left[1] + left[3] <= W.BOTTOM
  x, y, wide, high = W.place("left", aspect, 3, 1.0)                    # between the sign and our car, as large but less of it
  assert x == W.BESIDE_SIGN and x + wide <= 886.0 and (y, high) == W.place("left", aspect, 3)[1::2] and W.place("right", aspect, 3, 1.0) == right_of(aspect)
  assert W.sight(W.DEFAULT_AREA[SIZES[0]]["left"], SIZES[0]).narrower(1.0).aspect == pytest.approx(1.0)
  for top, bottom in ((150.0, 464.0), (206.0, 464.0), (112.0, 389.0), (278.0, 389.0)):       # under the other cards, but never tiny
    x, y, wide, high = W.place("right", aspect, layout, 0.0, top, bottom)
    assert min(top, bottom - W.LEAST) - 1e-6 <= y and y + high <= bottom + 1e-6 and wide / high == pytest.approx(aspect)
    assert high >= min(W.LEAST, W.place("right", aspect, layout)[3]) - 1e-6


def test_it_comes_with_the_signal_stays_between_two_flashes_and_goes():
  view, now = W.WindowView(), 10.0

  def run(seconds, *what, **more):
    nonlocal now
    for _ in range(round(seconds / 0.05)):
      now += 0.05
      view.update(now, *what, **more)
  run(0.5, None, True)
  assert not view.looks and view.shown == 0.0
  run(0.5, "left", False)
  assert view.looks and view.side == "left" and view.shown == 0.0       # asked for, but no picture yet
  run(0.3, "left", True)
  assert view.shown == 1.0
  run(0.4, None, True)
  assert view.shown == 1.0                                              # a flash apart
  run(0.6, None, True)
  assert view.shown == 0.0 and not view.looks
  run(0.3, "left", True, danger=True)
  run(0.05, "right", True)
  assert view.side == "right" and view.shown == view.danger == 0.0      # never the other window as this one
  run(0.3, "right", True)
  assert view.shown == 1.0
  run(0.3, "right", False)
  assert view.shown == 0.0                                              # its pictures are old
  run(0.3, "right", True)
  run(0.05, "right", False)
  assert view.shown == 0.0                                              # at once: it stands still
  run(0.1, None, True)
  assert view.shown == 0.0 and view.looks                               # and one that comes after the signal is not shown any more
  run(0.3, "right", True)
  run(0.2, None, True, ends=True)
  assert view.shown == 0.0 and not view.looks                           # the hazard lights, reverse: not as after a flash


def test_the_lamp_says_which_window(monkeypatch):
  """And not a lane change to the other side that has just ended (it lasts some time in the drawing)"""
  pytest.importorskip("pyray")
  import cluster_window_draw as D
  shown = D.Shown.__new__(D.Shown)
  shown.lamp, shown.against = (None, -1e9), None

  def side(at, **what):
    quiet = {"left_signal": False, "right_signal": False, "hazard_lights": False, "lane_change": None, "lane_change_phase": "changing",
             "gear_text": "D", "rear_park": None}
    return shown._side(SimpleNamespace(**{**quiet, **what}), at)
  assert side(0.0) == (None, False)
  assert side(1.0, left_signal=True) == ("left", False)
  assert side(5.0, lane_change="left") == ("left", False)              # the car goes on to there after the driver's flash
  assert side(6.0, lane_change="left", right_signal=True) == ("right", False)
  assert side(6.3, lane_change="left") == (None, False)                # its lamp is dark for a moment
  assert side(6.4, lane_change="left", right_signal=True) == ("right", False)
  for at in (6.5, 7.1, 8.0):                                           # however long that lasts, and what is drawn after it (Codex, 2026-12-28)
    assert side(at, lane_change="left") == (None, False)
  assert side(8.1, lane_change="left", lane_change_phase="recentering") == (None, False) == side(8.2)
  assert side(8.5, lane_change="left") == ("left", False)              # a new one, without a lamp
  assert side(8.6, lane_change="left", lane_change_phase="recentering") == (None, False)        # the car is over
  for what in ({"hazard_lights": True}, {"left_signal": True, "right_signal": True}, {"left_signal": True, "gear_text": "R"}):
    assert side(9.0, lane_change="left", **what) == (None, True)


# --- on the graphics card ----------------------------------------------------------------------------------------------------
@pytest.mark.skipif(not os.environ.get("CLUSTER_RENDER_TESTS"), reason="needs a graphics card")
@pytest.mark.parametrize("side", W.SIDES)
def test_the_shader_does_what_the_sight_says(side):
  """Where the picture is told by its light: across it by Y, so each point of the panel says which one it took"""
  pyray = pytest.importorskip("pyray")
  import cluster_renderer as CR
  import cluster_window_draw as D
  size = SIZES[0]
  corners = W.DEFAULT_AREA[size][side]
  sight, (x, y, width, height) = W.sight(corners, size), W.crop(corners, size)
  renderer = CR.ClusterUiRenderer(1920, 480, theme_mode="dark")
  renderer.open(hidden=True)

  def drawn(luma, u, v, light, danger=0.0):
    """400 px wide, with as much around it as its light reaches"""
    planes = luma, np.full((height // 2, width // 2), u, np.uint8), np.full((height // 2, width // 2), v, np.uint8)
    picture = SimpleNamespace(corners=corners, crop=(x, y, width, height), whole=size, light=light, size=(width, height),
                              strides=(width, width // 2, width // 2), planes=tuple(memoryview(p.tobytes()) for p in planes))
    window, target = D.WindowPicture(), pyray.load_render_texture(500, 500)
    window.prepare(picture)
    pyray.begin_texture_mode(target)
    pyray.clear_background(pyray.BLACK)
    window.show(picture, (50.0, 50.0, 400.0, 400.0 / sight.aspect), 1.0, (255, 152, 88), danger)
    pyray.end_texture_mode()
    image = pyray.load_image_from_texture(target.texture)
    pixels = np.frombuffer(pyray.ffi.buffer(image.data, 500 * 500 * 4), np.uint8).reshape(500, 500, 4)[::-1, :, :3].astype(float) / 255
    pyray.unload_image(image)
    window.close()
    pyray.unload_render_texture(target)
    return pixels
  try:
    for axis in (0, 1):
      ramp = np.linspace(40, 200, (width, height)[axis])
      luma = np.round(np.broadcast_to(ramp[None, :] if axis == 0 else ramp[:, None], (height, width))).astype(np.uint8).copy()
      pixels = drawn(luma, 128, 128, 255.0)
      for i, j in ((0.2, 0.2), (0.5, 0.5), (0.8, 0.3), (0.3, 0.85)):
        at = (np.array(sight.at(i, j, size)) - (x, y))[axis] / (width, height)[axis]
        light = 1.164383 * (np.interp(at, (0, 1), (40, 200)) / 255 - 0.062745)
        px = i * 400, j * 400 / sight.aspect
        within = np.clip((np.array(W.glass(corners, size, sight, 400, 400 / sight.aspect)) @ (*px, 1.0) + 16) / 22, 0, 1)
        glass = np.prod(within * within * (3 - 2 * within))
        assert pixels[50 + int(px[1]), 50 + int(px[0])] == pytest.approx(look([light] * 3, 1.0, glass), abs=0.025)
    middle, under = (50 + int(200 / sight.aspect), 250), (int(50 + 400 / sight.aspect) + 8, 250)
    for (luma, u, v), light in (((90, 150, 160), 90.0), ((120, 90, 200), 200.0), ((160, 60, 160), 255.0)):      # purple, red, amber
      told = 1.164383 * (luma / 255 - 0.062745) + np.array((1.596027 * (v / 255 - 0.501961), -0.391762 * (u / 255 - 0.501961) - 0.812968 * (v / 255 - 0.501961),
                                                             2.017232 * (u / 255 - 0.501961)))
      pixels = drawn(np.full((height, width), luma, np.uint8), u, v, light, 1.0)
      assert pixels[middle] == pytest.approx(look(np.clip(told, 0, 1), 255 / light), abs=0.025)
      assert pixels[under][0] > 0.2 and pixels[under][0] > 2 * pixels[under][2] and pixels[42, 250].max() < 0.02       # light under it, none over it
    assert drawn(np.full((height, width), 90, np.uint8), 128, 128, 200.0)[under].max() < 0.02
  finally:
    renderer.close()
