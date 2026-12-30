"""The window on the side of the turn signal: where it is in the driver camera's picture, how it is shown, and when."""
import json
import math
import itertools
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
  middle, aside = np.array([math.sin(sight.turn), 0.0, math.cos(sight.turn)]), np.array([math.cos(sight.turn), 0.0, -math.sin(sight.turn)])
  upright, cos, sin = np.array([0.0, 1.0, 0.0]), math.cos(sight.lean), math.sin(sight.lean)
  across, down = aside * cos + upright * sin, upright * cos - aside * sin       # leaned, for the ground outside to be level
  for i, j in ((0.0, 0.0), (0.3, 0.8), (0.5, 0.5), (1.0, 0.2)):       # a flat board facing that way keeps its shape
    x, y = sight.left + i * sight.wide, sight.top + j * sight.high
    ray = 5.0 * (middle + across * x + down * y)
    assert sight.at(i, j, size) == pytest.approx(seen(ray, size), abs=0.01) and sight.place(ray) == pytest.approx((x, y))
  sides, spots = np.array(W.glass(corners, size, sight, 660.0, 372.0)), np.stack(np.meshgrid(np.linspace(0, 660, 23), np.linspace(0, 372, 23), [1.0]), -1)
  assert ((spots @ sides.T).min(axis=-1) > 0.0).mean() > 0.75 and (sides @ (330.0, 186.0, 1.0)).min() > 100.0       # nearly all of it is the window
  hand = 1 if side == "left" else -1
  assert sight.turn == hand * W.TURN and sight.lean == hand * W.LEANS[size]


@pytest.mark.parametrize("corners", [((0.80, 0.1), (0.84, 0.1), (0.84, 0.9), (0.80, 0.9)), ((0.1, 0.48), (0.9, 0.48), (0.9, 0.52), (0.1, 0.52)),
                                     *(W.DEFAULT_AREA[size][side] for size in SIZES for side in W.SIDES)])
def test_the_card_is_the_same_whatever_was_set_and_nothing_is_stretched(corners):
  sight = W.sight(corners, SIZES[0])
  assert sight.wide / sight.high == pytest.approx(W.ASPECT) and max(sight.wide, sight.high) < 5.0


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
    assert len({tuple(side[2] == 1e4 for side in W.glass(thin, size, W.sight(thin, size), wide, wide * 0.75)) for wide in (150, 416, 660, 1100)}) == 1


def test_the_page_shows_the_same_as_the_panel():
  """web/tests/window_view.test.mjs reads the same numbers."""
  cases = []
  for size in SIZES:
    for side in W.SIDES:
      corners = W.DEFAULT_AREA[size][side]
      sight = W.sight(corners, size)
      cases.append({"size": size, "lens": W.LENSES[size], "corners": corners, "sight": sight,
                    "at": [[i, j, *sight.at(i, j, size)] for i, j in ((0, 0), (1, 0), (0.25, 0.6), (1, 1))],
                    "glass": W.glass(corners, size, sight, 400.0, 300.0),
                    "looks": [[rgb, gain, glass, look(rgb, gain, glass).tolist()] for rgb, gain, glass in LOOKS]})
  now = json.loads(json.dumps(cases))
  if os.environ.get("WRITE_FIXTURES"):
    SHARED.write_text(json.dumps(now, indent=1) + "\n")
  for one, before in zip(now, json.loads(SHARED.read_text()), strict=True):
    assert one["corners"] == before["corners"] and one["lens"] == before["lens"]
    assert one["sight"] == pytest.approx(before["sight"])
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


def test_the_left_one_is_on_the_left_and_the_right_one_as_far_from_the_right():
  """The square the user chose (2026-12-29), the same in every display mode, clear of the car drawn as ours"""
  assert W.place("left") == pytest.approx((20.0, 90.0, 660.0, 372.0)) and W.place("right") == pytest.approx((1240.0, 90.0, 660.0, 372.0))
  assert list(W.MODES) == [1, 2, 3, 4, 5, 6]


def test_it_fades_in_with_the_signal_stays_between_two_flashes_and_fades_out():
  view, now = W.WindowView(), 10.0

  def run(seconds, *what, **more):
    """What was there frame by frame: never a jump, in no case"""
    nonlocal now
    seen = [view.shown]
    for _ in range(round(seconds / 0.02)):
      now += 0.02
      view.update(now, *what, **more)
      seen.append(view.shown)
    assert max((abs(b - a) for a, b in itertools.pairwise(seen)), default=0.0) <= 0.02 / W.LOST_S + 1e-9
    return seen
  run(0.5, None, True)
  assert not view.looks and view.shown == 0.0
  run(0.5, "left", False)
  assert view.looks and view.side == "left" and view.shown == 0.0       # asked for, but no picture yet
  seen = run(W.IN_S + 0.04, "left", True)
  assert view.shown == 1.0 and sum(0.0 < s < 1.0 for s in seen) >= 15
  run(0.4, None, True)
  assert view.shown == 1.0                                              # a flash apart
  seen = run(0.2 + W.OUT_S + 0.04, None, True)
  assert view.shown == 0.0 and not view.looks and sum(0.0 < s < 1.0 for s in seen) >= 15
  run(0.4, "left", True)
  run(0.1, "right", True)
  assert view.side == "left" and 0.0 < view.shown < 1.0 and view.leaves("right")        # never the other window as this one: it goes first
  run(W.LOST_S, "right", True)
  assert view.side == "right" and view.shown < 0.4
  run(0.4, "right", True)
  assert view.shown == 1.0
  run(W.LOST_S + 0.04, "right", False)
  assert view.shown == 0.0                                              # its pictures are old: it stands still, and goes sooner
  run(0.1, None, True)
  assert view.shown == 0.0 and view.looks                               # and one that comes after the signal is not shown any more
  run(0.4, "right", True)
  run(0.1, None, True, ends=True)
  assert 0.0 < view.shown < 1.0
  run(W.OUT_S, None, True, ends=True)
  assert view.shown == 0.0 and not view.looks                           # the hazard lights, reverse: not as after a flash


def test_the_other_sides_pictures_are_asked_for_while_the_one_that_is_there_goes(monkeypatch):
  pytest.importorskip("pyray")
  import cluster_window_draw as D
  clock, asked = [100.0], []
  video = SimpleNamespace(failed=False, latest=lambda: SimpleNamespace(side=asked[-1] if asked else None, taken=clock[0]),
                          look=lambda side, _area: asked.append(side), close=lambda: None)
  monkeypatch.setattr(D.time, "monotonic", lambda: clock[0])
  shown = D.Shown.__new__(D.Shown)
  shown.params = SimpleNamespace(get_bool=lambda _: True, get=lambda _: None)
  shown.on, shown.area, shown.read = True, None, clock[0]
  shown.view, shown.video, shown.frame = W.WindowView(), video, None
  shown.picture = SimpleNamespace(prepare=lambda _frame: None, close=lambda: None)
  shown.retry = shown.broken = 0.0
  shown.lamp, shown.against = (None, -1e9), None

  def run(seconds, side):
    for _ in range(round(seconds / 0.02)):
      clock[0] += 0.02
      shown.update(SimpleNamespace(onroad=True, hazard_lights=False, left_signal=side == "left", right_signal=side == "right", lane_change=None,
                                   lane_change_phase=None, gear_text="D", rear_park=None), clock[0])
  run(0.6, "left")
  assert shown.view.shown == 1.0 and shown.frame.side == "left"
  run(0.1, "right")
  assert asked[-1] == "right" and shown.view.side == shown.frame.side == "left" and 0.0 < shown.view.shown < 1.0       # what is drawn is still its own
  run(0.6, "right")
  assert shown.view.shown == 1.0 and shown.view.side == shown.frame.side == "right"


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


def test_the_shader_is_made_before_the_first_signal(monkeypatch):
  """(2026-12-30) It held a frame up for 30 ms when the first window was to come in"""
  pytest.importorskip("pyray")
  import cluster_window_draw as D
  made = []
  video = SimpleNamespace(failed=False, latest=lambda: None, look=lambda *_: None, close=lambda: None)
  monkeypatch.setattr(W, "open_video", lambda: video)
  shown = object.__new__(D.Shown)
  shown.params = SimpleNamespace(get_bool=lambda _: True, get=lambda _: None)
  shown.on, shown.area, shown.read, shown.view, shown.picture = False, None, -1e9, W.WindowView(), D.WindowPicture()
  shown.video = shown.frame = None
  shown.retry = shown.broken = 0.0
  shown.lamp, shown.against = (None, -1e9), None

  def make():
    made.append(1)
    if len(made) == 1:
      raise RuntimeError("no shader")
    shown.picture.shader = "shader"
  shown.picture._make_shader = make
  state = SimpleNamespace(onroad=False, hazard_lights=False, left_signal=False, right_signal=False, gear_text="D", rear_park=None, lane_change=None,
                          lane_change_phase="idle")
  shown.update(state, 0.0)
  assert not made
  state.onroad = True
  shown.update(state, 0.1)
  assert made == [1] and shown.video is video            # it is no reason not to have the picture
  shown.video = None
  shown.update(state, 0.2)
  shown.video = None
  shown.update(state, 0.3)
  assert made == [1, 1]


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

  def drawn(luma, u, v, light):
    """400 px wide, with 50 around it"""
    planes = luma, np.full((height // 2, width // 2), u, np.uint8), np.full((height // 2, width // 2), v, np.uint8)
    picture = SimpleNamespace(corners=corners, crop=(x, y, width, height), whole=size, light=light, size=(width, height),
                              strides=(width, width // 2, width // 2), planes=tuple(memoryview(p.tobytes()) for p in planes))
    window, target = D.WindowPicture(), pyray.load_render_texture(500, 500)
    window.prepare(picture)
    pyray.begin_texture_mode(target)
    pyray.clear_background(pyray.BLACK)
    window.show(picture, (50.0, 50.0, 400.0, 400.0 / W.ASPECT), 1.0)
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
        px = i * 400, j * 400 / W.ASPECT
        within = np.clip((np.array(W.glass(corners, size, sight, 400, 400 / W.ASPECT)) @ (*px, 1.0) + 16) / 22, 0, 1)
        glass = np.prod(within * within * (3 - 2 * within))
        assert pixels[50 + int(px[1]), 50 + int(px[0])] == pytest.approx(look([light] * 3, 1.0, glass), abs=0.025)
    middle, under = (50 + int(200 / W.ASPECT), 250), (int(50 + 400 / W.ASPECT) + 3, 250)
    for (luma, u, v), light in (((90, 150, 160), 90.0), ((120, 90, 200), 200.0), ((160, 60, 160), 255.0)):      # purple, red, amber
      told = 1.164383 * (luma / 255 - 0.062745) + np.array((1.596027 * (v / 255 - 0.501961), -0.391762 * (u / 255 - 0.501961) - 0.812968 * (v / 255 - 0.501961),
                                                             2.017232 * (u / 255 - 0.501961)))
      pixels = drawn(np.full((height, width), luma, np.uint8), u, v, light)
      assert pixels[middle] == pytest.approx(look(np.clip(told, 0, 1), 255 / light), abs=0.025)
      assert pixels[under].max() < 0.02 and pixels[46, 250].max() < 0.02
  finally:
    renderer.close()


@pytest.mark.skipif(not os.environ.get("CLUSTER_RENDER_TESTS"), reason="needs a graphics card")
@pytest.mark.parametrize("mode, screen, swapped", [(1, 0, 0), (1, -1, 0), (1, 5, 0), (1, 5, 1), (1, 6, 0), (1, 6, 1),
                                                   (2, 0, 0), (3, 0, 0), (4, 0, 0), (5, 0, 0)])
def test_every_display_mode_shows_it_and_the_speed_it_hides(mode, screen, swapped, monkeypatch):
  """(user, 2026-12-29) The small speed is there only while the left window hides the large one"""
  pytest.importorskip("pyray")
  import cluster_renderer as CR
  import cluster_window_draw as D
  from test_cluster_layout3 import base_state
  size, luma = SIZES[0], 200

  def window(side):
    corners = W.DEFAULT_AREA[size][side]
    x, y, width, height = crop = W.crop(corners, size)
    planes = tuple(memoryview(bytes([value]) * n) for value, n in ((luma, width * height), (128, width * height // 4), (128, width * height // 4)))
    return SimpleNamespace(side=side, corners=corners, crop=crop, whole=size, light=200.0, size=(width, height), strides=(width, width // 2, width // 2),
                           planes=planes, taken=0.0)
  windows = {side: window(side) for side in W.SIDES}
  renderer = CR.ClusterUiRenderer(1920, 480, theme_mode="dark")
  renderer.set_display_layout(3 if mode in (4, 5) else mode)
  renderer.set_ar_mode(mode == 4)
  renderer.set_ffsd_mode(mode == 5)
  renderer.screen_mode, renderer.panel_layout = screen, swapped
  renderer.open(hidden=True)
  monkeypatch.setattr(W, "open_video", lambda: None)
  quiet = SimpleNamespace(get=lambda *_, **__: None, get_bool=lambda *_: False, get_int=lambda *_: 0)      # as on a computer it is not built on
  monkeypatch.setitem(sys.modules, "openpilot.common.params", SimpleNamespace(Params=lambda *_: quiet))
  shown = SimpleNamespace(view=W.WindowView(), picture=D.WindowPicture(), frame=None, update=lambda *_: None, close=lambda: shown.picture.close())
  renderer.__dict__["_window_shown"] = shown

  def drawn(speed, side, whole=1.0):
    shown.view.side, shown.view.shown, shown.frame = side, whole, windows[side]
    shown.picture.prepare(shown.frame)
    with renderer.render_to_rgba_buffer(base_state(speed_kph=speed, display_speed_kph=speed, onroad=True, gear_text="D")) as (data, w, h):
      return np.frombuffer(data, np.uint8, w * h * 4).reshape(h, w, 4)[..., :3].astype(int)
  try:
    for side in W.SIDES:
      x, y, width, height = (round(v) for v in W.place(side))
      drawn(62.0, side)
      pixels = drawn(62.0, side)
      lit = pixels[y + 120:y + 250, x + 200:x + 460]
      assert lit.min() > 100 and np.ptp(lit, axis=2).max() < 40, "the window's picture, with nothing over it"
      changed = np.abs(pixels - drawn(88.0, side)).max(axis=2) > 60
      above = changed[:y, 20:680].any()
      hides = side == "left" and not (swapped and screen != 6)
      assert above == hides and changed[y + 6:y + height - 6, x + 6:x + width - 6].sum() == 0, (side, above)
    assert not renderer._ambient_step_errors_logged
  finally:
    renderer.close()
