"""ClusterHudDisplayMode 4: the custom cluster over the comma's camera picture, on a Jetson only."""
import math
import os
import sys
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cluster_ar as AR
import cluster_map as MAP
from cluster_models import ClusterAlert, HudRouteGuidance
from test_cluster_layout3 import base_state, renderer_class  # noqa: F401  (the fixture)

RENDER = pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
XS = np.array([192.0 * (i / 32.0) ** 2 for i in range(33)])


def seen(n: int, *, curve=0.0, side=0.0, speed=15.0, noise=None, lead=None, stop=None, probs=(0.6, 0.95, 0.95, 0.6), end=192.0, dt=0.05):
  """What the model sees at frame n of a road of one curvature, the car `side` m right of the middle of its lane."""
  xs = XS * end / 192.0
  wiggle = (lambda: noise.normal(0.0, 0.05) + noise.normal(0.0, 0.004) * xs) if noise is not None else (lambda: 0.0)
  middle = curve * xs ** 2 / 2.0 - side
  def line(off):
    return (xs, middle + off + wiggle(), np.zeros_like(xs))
  return AR.ArInput(n, 100.0 + n * dt, (xs, middle + side + wiggle(), np.zeros_like(xs)), tuple(line(off) for off in (-5.1, -1.7, 1.7, 5.1)),
                    probs, (0.0, 0.03, 0.0), 1.36, speed, curve * speed, 0.0, lead, stop=stop)


# --- steady, and not late ---------------------------------------------------------------------------------------------------
def test_the_noise_of_the_lines_is_taken_out():
  noise, roads = np.random.default_rng(4), AR.RoadFilter()
  raw, steady = [], []
  for n in range(160):
    new = seen(n, noise=noise)
    road = roads.update(new)
    raw.append(np.interp(20.0, *new.lanes[1][:2]))
    steady.append(np.interp(20.0, AR.X, road.left))
  assert np.std(np.diff(raw[40:])) > 0.06 and np.std(np.diff(steady[40:])) < 0.012
  assert abs(np.mean(steady[40:]) + 1.7) < 0.03


def test_the_lines_are_not_late_into_a_curve():
  """A road that begins to bend 60 m ahead comes nearer at 20 m/s: only smoothed, its line would trail behind."""
  roads, worst = AR.RoadFilter(), 0.0
  for n in range(200):                              # and it goes on bending: nothing may add up on the way
    begin = 60.0 - n * 20.0 * 0.05

    def bend(x, begin=begin):
      return 0.004 * np.maximum(0.0, x - begin) ** 2 / 2.0 - 0.004 * max(0.0, -begin) ** 2 / 2.0 - 0.004 * max(0.0, -begin) * x
    yaw = 0.004 * 20.0 if begin < 0.0 else 0.0
    new = replace(seen(n, speed=20.0), path=(XS, bend(XS), 0 * XS), lanes=tuple((XS, bend(XS) + off, 0 * XS) for off in (-5.1, -1.7, 1.7, 5.1)),
                  yaw_rate=yaw)
    road = roads.update(new)
    miss = np.abs(road.right - bend(AR.X) - 1.7)
    worst = max(worst, float(miss[AR.X <= 40.0].max()))
  assert worst < 0.25 and miss.max() < 0.15


def test_a_lane_change_keeps_every_line_in_its_place():
  """The model numbers the lines anew when the car crosses one: the drawn ones must not jump with that."""
  roads, last = AR.RoadFilter(), None
  for n in range(120):
    side = 3.4 * float(AR.smoothstep((n - 20) / 80.0))
    crossed = side > 1.7
    drift = 3.4 / 4.0 * (0.5 if 20 < n < 100 else 0.0) * 1.5
    new = replace(seen(n, side=side - (3.4 if crossed else 0.0)), side_speed=drift)
    road = roads.update(new)
    if last is not None and not crossed:
      assert abs(road.lanes[2][4] - last) < 0.25
    last = road.lanes[2][4]


def ahead(road, s):
  """Where the drawn path is, s metres on."""
  return np.array([np.interp(s, AR.S, road.way[:, k]) for k in (0, 1)])


def test_the_path_is_not_late_into_another_lane():
  """The model's path swings over to the next lane within 2 s. It is what the comma's own screen shows, and shows at once."""
  roads, worst = AR.RoadFilter(), 0.0
  for n in range(100):
    over = 3.4 * float(np.clip((n - 20) / 40.0, 0.0, 1.0))
    path = over * AR.smoothstep(XS / 25.0)
    road = roads.update(replace(seen(n), path=(XS, path, 0 * XS)))
    worst = max(worst, abs(float(ahead(road, 25.5)[1]) - float(np.interp(25.0, XS, path))))
  assert worst < 0.35


def test_the_path_shakes_less_than_the_model_s():
  noise, roads, raw, steady = np.random.default_rng(6), AR.RoadFilter(), [], []
  for n in range(200):
    new = seen(n, noise=noise)
    raw.append(np.interp(20.0, *new.path[:2]))
    steady.append(ahead(roads.update(new), 20.0)[1])
  assert np.std(np.diff(steady[40:], 2)) < 0.35 * np.std(np.diff(raw[40:], 2))


def turning(n, *, radius=8.0, straight=False):
  """On a circle to the left at 4 m/s: the path the model sees goes sideways and then back."""
  s = np.linspace(0.0, 20.0, 33)
  arc = (s, 0 * s, 0 * s) if straight else (radius * np.sin(s / radius), -radius * (1.0 - np.cos(s / radius)), 0 * s)
  return replace(seen(n, speed=4.0), path=arc, yaw_rate=-4.0 / radius)


def test_a_sharp_turn_keeps_its_shape():
  roads = AR.RoadFilter()
  for n in range(40):
    road = roads.update(turning(n))
  for s in (4.0, 9.0, 15.0, 19.0):
    assert np.hypot(*(ahead(road, s) - (8.0 * math.sin(s / 8.0), -8.0 * (1.0 - math.cos(s / 8.0))))) < 0.25
  assert road.length == pytest.approx(20.0, abs=0.3) and np.isfinite(road.path).all()


def test_a_path_that_jumps_for_a_frame_or_two_is_not_followed():
  """Turning at a crossing, the model now and then says "straight on" for a moment."""
  roads = AR.RoadFilter()
  for n in range(60):
    before = roads.way
    road = roads.update(turning(n, straight=n in (30, 31, 40)))
    if before is not None:
      assert np.hypot(*(ahead(road, 10.0) - (8.0 * math.sin(1.25), -8.0 * (1.0 - math.cos(1.25))))) < 0.4
  for n in range(60, 80):                           # and what stays is followed
    road = roads.update(replace(turning(n, straight=True), yaw_rate=0.0))
  assert abs(ahead(road, 10.0)[1]) < 0.1


def test_one_wrong_path_after_a_gap_is_not_followed():
  """The time without pictures before it does not make it last."""
  roads = AR.RoadFilter()
  for n in range(60):
    road = roads.update(turning(n))
  before = ahead(road, 10.0)
  road = roads.update(turning(62, straight=True))   # 150 ms later
  assert np.hypot(*(ahead(road, 10.0) - before)) < 0.3


def test_how_far_a_place_is_from_the_path():
  """Between two of its points as well as at one: the path ends at the car ahead in both."""
  way = np.stack([AR.S, 0.0 * AR.S], axis=1)
  for x in np.linspace(5.0, 40.0, 71):
    away, at = AR.nearest(way, x, 1.3)
    assert away == pytest.approx(1.3) and at == pytest.approx(x)


def test_a_car_that_stands_has_a_path_too():
  roads = AR.RoadFilter()
  for n in range(20):
    road = roads.update(replace(seen(n, speed=0.0), path=(0 * XS, 0 * XS, 0 * XS)))
  assert np.isfinite(road.way).all() and np.isfinite(road.path).all() and road.length == 0.0
  assert np.isfinite(roads.at(roads.last.t + 0.05).way).all()


def test_the_road_is_moved_to_the_time_of_the_picture():
  roads = AR.RoadFilter()
  for n in range(30):
    roads.update(seen(n, lead=(30.0, 0.0, -4.0), stop=None))
  now = roads.at(roads.last.t)
  later = roads.at(roads.last.t + 0.05)
  assert later.lead[0] == pytest.approx(now.lead[0] - 0.2, abs=0.03)
  assert roads.at(roads.last.t + 5.0) is None and roads.at(roads.last.t - 5.0) is None
  assert roads.lead.d == pytest.approx(now.lead[0])   # and the filter is as it was


def test_a_road_that_is_not_there_yet_or_no_more():
  assert AR.RoadFilter().at(100.0) is None


def test_on_an_older_picture_only_what_was_known_then():
  """The model goes on while the picture stands still or lags: a car it sees later is not in that picture."""
  roads = AR.RoadFilter()
  for n in range(20):
    roads.update(seen(n, lead=(15.0, 0.0, 0.0) if n > 9 else None))
  assert roads.at(100.0 + 19 * 0.05).lead_m == 15
  old = roads.at(100.0 + 9 * 0.05)
  assert old.lead is None and old.lead_alpha == 0.0
  between = roads.at(100.0 + 9.4 * 0.05)            # by the frame before, moved on
  assert between.lead is None
  assert roads.at(100.0) is None                    # longer ago than it is kept
  roads = AR.RoadFilter()
  roads.update(seen(0))
  road = roads.update(replace(seen(400), rpy=(0.0, 0.06, 0.0)))   # after 20 s it begins anew
  assert road.rpy[1] == pytest.approx(0.06)


# --- what it warns of ------------------------------------------------------------------------------------------------------
def test_coming_too_fast_at_the_car_ahead():
  def drive(distance, closing, frames=60):
    roads, flags = AR.RoadFilter(), []
    for n in range(frames):
      d = distance + closing * n * 0.05
      if d < 4.0:
        break
      flags.append(roads.update(seen(n, lead=(d, 0.0, closing))).close)
    return flags
  assert not any(drive(60.0, -5.0))                 # 0.2 m/s^2 are enough
  assert not any(drive(12.0, -1.0))                 # creeping up in a queue
  hot = drive(30.0, -14.0)
  assert any(hot) and not hot[0]
  roads = AR.RoadFilter()                           # a single wrong reading is not a warning
  flags = [roads.update(seen(n, lead=(30.0, 0.0, -14.0 if n == 30 else -1.0))).close for n in range(60)]
  assert not any(flags)


def test_the_middle_of_the_car_changes_its_mark_and_no_warning():
  """The model begins to see the car while we close in on it: its mark moves over, and the warning comes when it would have."""
  def drive(middle):
    roads, out = AR.RoadFilter(), []
    for n in range(60):
      d = 45.0 - 10.0 * n * 0.05
      new = replace(seen(n, speed=22.0, lead=(d, 1.0, -10.0)), lead_middle=middle if d < 30.0 else None)
      out.append(roads.update(new))
    return out
  plain, moved = drive(None), drive(1.0)
  assert [road.close for road in plain] == [road.close for road in moved] and any(road.close for road in plain)
  assert [road.lead_alpha for road in plain] == [road.lead_alpha for road in moved]
  assert plain[-1].lead[1] == pytest.approx(-1.0, abs=0.05) and moved[-1].lead[1] == pytest.approx(1.0, abs=0.15)


def test_the_stop_line_is_where_the_plan_stops():
  roads = AR.RoadFilter()
  for n in range(40):
    road = roads.update(seen(n, speed=10.0, stop=40.0 - n * 0.5, end=40.0 - n * 0.5))
  assert road.stop_alpha == 1.0 and road.stop == pytest.approx(20.5, abs=0.6)
  for n in range(40, 60):                           # a car stands before it: its own mark is the one that counts
    road = roads.update(seen(n, speed=5.0, stop=20.0, lead=(12.0, 0.0, -5.0)))
  assert road.stop_alpha == 0.0


@pytest.mark.parametrize("name, status, light", [
  ("fcw/permanent", 2, "red"), ("stockAeb/warning", 2, "red"), ("promptDriverDistracted/permanent", 1, "orange"),
  ("driverUnresponsive3/warning", 2, "orange"), ("steerSaturated/warning", 1, "orange"), ("controlsMismatch/immediateDisable", 2, "red"),
  ("laneChangeBlocked/warning", 1, None), ("", 0, None),
])
def test_the_light_of_an_alert(name, status, light):
  assert AR.alert_light(ClusterAlert("a", "b", 1, status, name)) == light


def test_no_alert_no_light():
  assert AR.alert_light(None) is None


# --- from openpilot's messages -----------------------------------------------------------------------------------------------
def messages(**changes):
  def line(y):
    return SimpleNamespace(x=list(XS), y=[y] * 33, z=[1.2] * 33)
  parts = {"model": SimpleNamespace(frameId=7, timestampEof=5_000_000_000, position=line(0.0), laneLines=[line(y) for y in (-5.0, -1.7, 1.7, 5.0)],
                                     laneLineProbs=[0.1, 0.9, 0.9, 0.1]),
               "radar": SimpleNamespace(leadOne=SimpleNamespace(status=True, dRel=20.0, yRel=0.4, vRel=-1.0)),
               "calibration": SimpleNamespace(rpyCalib=[0.0, 0.03, 0.01], height=[1.4]),
               "odometry": SimpleNamespace(trans=[15.0, 0.1, 0.0], rot=[0.0, 0.0, 0.02]), "plan": SimpleNamespace(trafficState=0), "speed": 15.0}
  return {**parts, **changes}


def test_what_is_read_from_the_messages():
  new = AR.read_input(**messages())
  assert (new.frame_id, new.t, new.lead, new.stop, new.yaw_rate, new.side_speed) == (7, 5.0, (20.0, 0.4, -1.0), None, 0.02, 0.1)
  assert AR.read_input(**messages(plan=SimpleNamespace(trafficState=1))).stop == pytest.approx(XS[31])
  alone = AR.read_input(**messages(radar=None, odometry=None, plan=None))
  assert alone.lead is None and alone.yaw_rate == 0.0


def test_the_car_ahead_is_where_the_model_sees_its_middle():
  """The radar tells the place of what reflects, often a corner of the car."""
  def middle(**lead):
    model = SimpleNamespace(**vars(messages()["model"]), leadsV3=[SimpleNamespace(**{"prob": 0.95, "x": [21.5], "y": [0.5], **lead})])
    new = AR.read_input(**messages(model=model))
    assert new.lead == (20.0, 0.4, -1.0)            # what the radar says stays as it is
    return new.lead_middle
  assert middle() == 0.5
  assert middle(prob=0.3) is middle(x=[30.0]) is middle(y=[3.0]) is middle(y=[math.nan]) is None   # not seen, or another car


def test_messages_that_say_nothing_usable():
  model = messages()["model"]
  bad = SimpleNamespace(**{**vars(model), "laneLineProbs": [0.1, math.nan, 0.9, 0.1]})
  empty = SimpleNamespace(**{**vars(model), "position": SimpleNamespace(x=[], y=[], z=[])})
  for changes in ({"calibration": None}, {"calibration": SimpleNamespace(rpyCalib=[], height=[])}, {"model": bad}, {"model": empty},
                  {"speed": math.nan}, {"radar": SimpleNamespace(leadOne=SimpleNamespace(status=True, dRel=math.inf, yRel=0.0, vRel=0.0))}):
    assert AR.read_input(**messages(**changes)) is None


# --- the mode ----------------------------------------------------------------------------------------------------------------
def test_mode_4_is_the_custom_cluster_with_the_camera_asked_for(monkeypatch):
  from cluster_config import cluster_display_layout
  assert cluster_display_layout(4) == cluster_display_layout(3) == 3
  pytest.importorskip("pyray")
  import main
  reader = main.ClusterDisplayLayoutParamReader()
  for mode, wanted in (("4", (3, True)), ("3", (3, False)), ("1", (1, False)), ("0", (0, False))):
    monkeypatch.setenv("CLUSTER_DISPLAY_MODE", mode)
    assert (reader.read(), reader.ar) == wanted


def test_only_a_jetson_has_the_pictures():
  """cluster_host puts the reader in; the panel on the comma has none and draws the mode as 3."""
  assert AR.open_video is None
  root = CARROT_DIR.parents[2]
  assert "cluster_ar.open_video = " in (root / "tools/jetlink/jetson_v3/cluster_host.py").read_text()
  for path in (CARROT_DIR / "cluster").glob("*.py"):
    assert "open_video =" not in path.read_text().replace("open_video = None", ""), path.name


def test_the_messages_are_read_only_in_that_mode(monkeypatch):
  from cluster_live import OpenpilotLiveSource
  live = object.__new__(OpenpilotLiveSource)
  parts = messages()
  live.sm = {"modelV2": parts["model"], "radarState": parts["radar"], "liveCalibration": parts["calibration"],
             "cameraOdometry": parts["odometry"], "longitudinalPlan": parts["plan"], "carState": SimpleNamespace(vEgo=15.0)}
  alive = dict.fromkeys(live.sm, True)
  live._service_alive = live._service_valid = alive.get
  state = base_state()
  assert live._with_ar(state).ar is None
  live.ar_mode = True
  assert live._with_ar(state).ar is None            # on the comma
  monkeypatch.setattr(AR, "open_video", lambda: None)
  assert live._with_ar(state).ar.frame_id == 7
  assert live._with_ar(state).ar is live._with_ar(state).ar   # read once per frame of the model
  alive["modelV2"] = False
  assert live._with_ar(state).ar is None


# --- drawn --------------------------------------------------------------------------------------------------------------------
class Video:
  def __init__(self):
    self.frame, self.closed, self.map, self.shift = None, False, MAP.RoadMap(), None

  def latest(self):
    return self.frame

  def close(self):
    self.closed = True

  def show(self, n, light=90.0, size=(1344, 760)):
    w, h = size
    luma = np.tile(np.linspace(40, 200, w, dtype=np.uint8), (h, 1))
    chroma = np.full((h // 2, w // 2), 128, np.uint8)
    self.frame = AR.Picture(n, 100.0 + n * 0.05, size, (luma, chroma, chroma), (w, w // 2, w // 2), 0.0, light, time.monotonic())


@pytest.fixture
def screen(renderer_class, monkeypatch):  # noqa: F811
  made, videos = [], []

  def make(video=True):
    monkeypatch.setattr(AR, "open_video", (lambda: videos.append(Video()) or videos[-1]) if video else None)
    renderer = renderer_class(1920, 480)
    renderer.set_display_layout(3)
    clock = [100.0]
    renderer._l2_now, renderer._l3_epoch = lambda: clock[0], lambda: 1766685600.0
    renderer.open(hidden=True)
    made.append(renderer)

    def draw(state, frames=1, show=None):
      for _ in range(frames):
        clock[0] += 0.05
        if show is not None:
          videos[-1].show(show)
        with renderer.render_to_rgba_buffer(state) as (buffer, w, h):
          picture = np.frombuffer(buffer, np.uint8, w * h * 4).reshape(h, w, 4)[..., :3].astype(int)
      return picture
    return renderer, draw, videos
  yield make
  for renderer in made:
    renderer.close()


@RENDER
def test_without_a_picture_the_mode_is_the_custom_cluster(screen):
  state = base_state(speed_kph=50.0, right_blindspot=True)
  renderer, draw, _ = screen(video=False)
  plain = draw(state, 30)
  renderer.set_ar_mode(True)                        # on the comma
  assert np.abs(draw(state, 30) - plain).max() <= 1
  assert "_ar" not in vars(renderer)


@RENDER
def test_the_picture_comes_and_goes(screen):
  state = base_state(speed_kph=50.0)
  renderer, draw, videos = screen()
  plain = draw(state, 30)
  renderer.set_ar_mode(True)
  assert np.abs(draw(state, 3) - plain).max() <= 1  # asked for, but none there yet
  withit = draw(replace(state, ar=seen(1)), 20, show=1)
  assert np.abs(withit - plain)[150:300, 700:1200].mean() > 20 and renderer._ar_amount() == 1.0
  videos[0].frame = replace(videos[0].frame, taken=time.monotonic() - 5.0)
  assert np.abs(draw(state, 20) - plain).max() <= 1  # no pictures any more: the drawn scene is back
  draw(replace(state, ar=seen(2)), 20, show=2)
  renderer.set_ar_mode(False)
  assert np.abs(draw(state, 20) - plain).max() <= 1 and videos[0].closed
  renderer.set_ar_mode(True)
  draw(state)
  assert len(videos) == 2


@RENDER
def test_the_pictures_colours(screen):
  """BT.601, limited range: 235/128/128 is white, 81/90/240 red."""
  renderer, draw, videos = screen()
  renderer.set_ar_mode(True)
  draw(base_state())
  for yuv, rgb in (((235, 128, 128), (240, 240, 240)), ((81, 90, 240), (240, 0, 0)), ((16, 128, 128), (0, 0, 0))):
    for _ in range(12):
      videos[-1].show(1)
      planes = tuple(np.full_like(plane, value) for plane, value in zip(videos[-1].frame.planes, yuv, strict=True))
      videos[-1].frame = replace(videos[-1].frame, frame_id=sum(yuv), planes=planes)
      picture = draw(base_state())
    assert np.abs(picture[215, 960] - rgb).max() <= 8, yuv


@RENDER
def test_the_warnings_are_seen(screen):
  renderer, draw, _ = screen()
  renderer.set_ar_mode(True)
  state = base_state(speed_kph=50.0, cruise_display_state="engaged", ar=seen(1, lead=(20.0, 0.0, -1.0)))
  draw(state)
  calm = draw(state, 25, show=1)
  blind = draw(replace(state, left_blindspot=True), 25, show=1)
  change = (blind - calm)[380:470, 420:640].mean(axis=(0, 1))
  assert change[0] > 15 > change[2]                 # orange, on that side only
  assert np.abs(blind - calm)[380:470, 1300:1500].mean() < 2
  crash = draw(replace(state, alert=ClusterAlert("BRAKE!", "Risk of Collision", 2, 2, "fcw/permanent")), 25, show=1)
  assert (crash - calm)[200:400, :60, 0].mean() > 60 and (crash - calm)[200:400, -60:, 0].mean() > 60
  look = draw(replace(state, alert=ClusterAlert("Pay Attention", "", 1, 1, "promptDriverDistracted/permanent")), 25, show=1)
  assert (look - calm)[200:400, :60, 0].mean() > 40


@RENDER
def test_every_state_draws_over_the_picture(screen):
  """Any of them with the other: nothing raises, whatever the model, the radar and the navigation say."""
  renderer, draw, _ = screen()
  renderer.set_ar_mode(True)
  turn = HudRouteGuidance(60, 2, "국제대로", 12466, 1127, "navdy", turn_type=13)
  draw(base_state())
  for n, changes in enumerate((
      {"ar": None}, {"ar": seen(1, probs=(0.0, 0.0, 0.0, 0.0))}, {"ar": seen(2, end=0.5, stop=0.0, speed=0.0)},
      {"ar": seen(3, stop=25.0)}, {"ar": seen(4, lead=(0.0, 0.0, 0.0))}, {"ar": seen(5, lead=(150.0, 9.0, -30.0))},
      {"ar": seen(6), "route_guidance": turn}, {"ar": seen(7, lead=(15.0, 0.0, 0.0)), "route_guidance": replace(turn, turn_info=1, turn_distance_m=1)},
      {"ar": seen(8, curve=0.03), "left_signal": True, "right_signal": True, "left_blindspot": True, "right_blindspot": True},
      {"ar": replace(seen(9), rpy=(0.1, 0.3, -0.3))}, {"ar": seen(10), "gear_text": "R"}, {"ar": seen(11), "lane_change": "left"})):
    draw(base_state(speed_kph=40.0, **changes), 4, show=n + 1)


@RENDER
def test_a_picture_of_a_camera_it_does_not_know_is_not_drawn(screen):
  renderer, draw, videos = screen()
  renderer.set_ar_mode(True)
  draw(base_state())
  videos[-1].show(1, size=(640, 480))
  draw(base_state(ar=seen(1)), 15)
  assert renderer._ar_amount() == 0.0


# --- the map ---------------------------------------------------------------------------------------------------------------
PLACE, LATITUDE = np.array([27941.5, 12689.5]), 37.5
METRE = 1.0 / MAP.metres_per_tile(LATITUDE)


def road(points, kind="", detail="primary", tunnel=False):
  return SimpleNamespace(points=np.array(points, float), extent=4096, kind=kind, detail=detail, tunnel=tunnel)


def crossing():
  """A road north through the middle of the tile and one east."""
  return [road([(2048, 0), (2048, 4096)]), road([(0, 1600), (4096, 1600)], detail="residential"), road([(0, 0), (4096, 4096)], detail="service")]


GUIDING = HudRouteGuidance(900, 2, "국제대로", 12466, 1127, "navdy")


def put_map(road_map, route=True):
  road_map.tile((27941, 12689), b"x", crossing())
  road_map.here(100.0, tuple(PLACE), LATITUDE, 0.0, 10.0, time.monotonic())
  if route:
    road_map.way(PLACE + np.array([(0, 60), (0, -106), (400, -106)]) * METRE, time.monotonic())


def test_the_car_goes_steadily_over_the_map():
  """Fixes come once a second, late and a few metres off; between them the car drives on."""
  noise, car, track = np.random.default_rng(3), MAP.CarOnMap(), []
  here = None
  for n in range(1200):
    t = n * 0.05
    if n % 20 == 0:
      true = PLACE + np.array([0.0, -15.0 * (t - 0.4)]) * METRE
      here = MAP.Here(t - 0.4, tuple(true + noise.normal(0.0, 1.5, 2) * METRE), LATITUDE, 360.0 * (n % 40 == 0) + noise.normal(0.0, 1.0), 15.0, t)
    assert car.update(here, t, t, 15.0, 0.0)
    track.append((car.place - PLACE - np.array([0.0, -15.0 * t]) * METRE) / METRE)
  track = np.array(track)[200:]
  assert np.abs(track).max() < 4.0 and np.abs(np.diff(track, axis=0)).max() < 0.4   # m, and per picture (half a pixel)
  assert abs((car.heading + math.pi) % (2.0 * math.pi) - math.pi) < math.radians(2.0)


def test_without_a_position_it_goes_on_for_a_while():
  car, here = MAP.CarOnMap(), MAP.Here(0.0, tuple(PLACE), LATITUDE, 90.0, 20.0, 0.0)
  for n in range(500):                              # a tunnel that bends to the right by 45 degrees
    assert car.update(here, n * 0.05, n * 0.05, 20.0, math.radians(45.0) / 25.0)
  assert (car.place - PLACE)[0] / METRE > 300.0 and math.degrees(car.heading) == pytest.approx(135.0, abs=3.0)
  assert not car.update(here, 61.0, 61.0, 20.0, 0.0)
  assert car.update(replace(here, t=40.0, arrived=40.0), 40.0, 40.0, 20.0, 0.0) and np.allclose(car.place, PLACE)


def test_without_its_turning_nobody_knows_where_it_heads():
  car, here = MAP.CarOnMap(), MAP.Here(0.0, tuple(PLACE), LATITUDE, 90.0, 20.0, 0.0)
  went = [car.update(here, n * 0.05, n * 0.05, 10.0, None if 20 < n < 48 else 0.0) for n in range(60)]
  assert all(went)                                             # for a moment it is taken to go straight on
  went = [car.update(here, n * 0.05, n * 0.05, 10.0, None if n < 145 else 0.0) for n in range(60, 200)]
  assert all(went[:39]) and not any(went[41:])                 # the turn that it missed is not made good
  assert not car.update(replace(here, t=10.0, speed=1.0, arrived=10.0), 10.0, 10.0, 1.0, 0.0)
  assert car.update(replace(here, t=10.1, bearing=0.0, arrived=10.1), 10.1, 10.1, 10.0, 0.0) and car.heading == pytest.approx(0.0, abs=0.01)
  for n in range(400):                                         # with a position every second it is there all the time, in a bend too
    t = 10.15 + n * 0.05
    bearing = 10.0 * max(0, int(t - 0.7) - 10)
    assert car.update(replace(here, t=max(10.1, float(int(t - 0.7))), bearing=bearing, arrived=t), t, t, 10.0, None)
    assert abs(math.remainder(math.degrees(car.heading) - bearing, 360.0)) < 12.0
  here = replace(here, t=t, arrived=t)
  assert all(car.update(here, t + n * 0.05, t + n * 0.05, 0.0, None) for n in range(400))      # it stands


def test_the_map_begins_where_the_car_is_by_now():
  """At 90 km/h, with positions every second and 0.7 s late: it stood 18 m back from the second one on."""
  car, track, here = MAP.CarOnMap(), [], None
  for n in range(150):
    t = n / 30.0
    if n % 30 == 0:
      here = MAP.Here(t - 0.7, tuple(PLACE + np.array([25.0 * (t - 0.7), 0.0]) * METRE), LATITUDE, 90.0, 25.0, t)
    assert car.update(here, t, t, 25.0, 0.0)
    track.append((car.place - PLACE)[0] / METRE - 25.0 * t)
  assert np.abs(track).max() < 0.5


def test_a_late_position_does_not_shorten_the_time_without_its_turning():
  car, here, shown = MAP.CarOnMap(), MAP.Here(0.0, tuple(PLACE), LATITUDE, 90.0, 10.0, 0.0), []
  for n in range(120):
    t = n * 0.05
    if n == 44:
      here = replace(here, t=1.5, arrived=t)
    shown.append(car.update(here, t, t, 10.0, None if 1.0 < t < 3.95 else 0.0))
  assert all(shown[:60]) and not any(shown[80:])


def test_a_position_from_before_its_turning_was_missed_does_not_tell_where_it_heads():
  car, here = MAP.CarOnMap(), MAP.Here(0.0, tuple(PLACE), LATITUDE, 90.0, 10.0, 0.0)
  for n in range(120):
    t = n * 0.05
    if t == 3.0:
      here = replace(here, t=1.9, arrived=t)
    shown = car.update(here, t, t, 10.0, None if 2.0 < t < 4.1 else 0.0)
  assert not shown


def test_a_message_without_the_turning_says_so():
  view = [SimpleNamespace(x=XS, y=0 * XS, z=0 * XS) for _ in range(4)]
  model = SimpleNamespace(position=view[0], laneLines=view, laneLineProbs=[1.0] * 4, frameId=1, timestampEof=10**9)
  calibration, odometry = SimpleNamespace(rpyCalib=[0.0] * 3, height=[1.3]), SimpleNamespace(trans=[10.0, 0.0, 0.0], rot=[0.0, 0.0, 0.1])
  told, not_told = (AR.read_input(model, None, calibration, one, None, 10.0) for one in (odometry, None))
  assert (told.yaw_rate, told.yaw_known) == (0.1, True) and (not_told.yaw_rate, not_told.yaw_known) == (0.0, False)


def test_after_a_gap_without_a_position_it_does_not_go_back_to_the_last():
  car, here = MAP.CarOnMap(), MAP.Here(0.0, tuple(PLACE), LATITUDE, 90.0, 20.0, 0.0)
  for n in range(200):
    assert car.update(here, n * 0.05, n * 0.05, 20.0, 0.0)
  assert car.update(here, 12.0, 12.0, 20.0, 0.0) and (car.place - PLACE)[0] / METRE == pytest.approx(240.0, abs=8.0)   # held up for 2 s
  assert not car.update(here, 16.0, 16.0, 20.0, 0.0) and not car.update(here, 16.05, 16.05, 20.0, 0.0)
  assert car.update(replace(here, t=16.1, arrived=16.1001), 16.1, 16.1, 20.0, 0.0)   # it came while this frame was made


def test_a_reader_that_has_ended_is_made_anew(monkeypatch):
  import cluster_ar_draw as D
  made, now = [], [500.0]
  monkeypatch.setattr(AR, "open_video", lambda: made.append(Video()) or made[-1])
  monkeypatch.setattr(D.time, "monotonic", lambda: now[0])
  view, state = D.ArView(), base_state()
  view.update(state, 1.0, True)
  made[0].failed = True
  for n in range(210):
    now[0] += 0.05
    view.update(state, 1.0 + n * 0.05, True)
    assert made[0].closed and (len(made) == 1 or now[0] > 509.9)
  assert len(made) == 2 and view.video is made[1] and not made[1].closed


def test_the_way_ahead_begins_at_the_car():
  car = MAP.CarOnMap()
  car.update(MAP.Here(0.0, tuple(PLACE), LATITUDE, 0.0, 0.0, 0.0), 0.0, 0.0, 0.0, 0.0)
  line = MAP.route_ahead(car, PLACE + np.array([(3, 200), (3, -100), (300, -100)]) * METRE)
  assert np.hypot(*line[0]) < 3.0 and line[:, 0].max() == pytest.approx(100.0, abs=1.0) and line[-1][1] > 250.0
  assert MAP.route_ahead(car, PLACE + np.array([(90, 200), (90, -100)]) * METRE) is None      # another road
  assert MAP.route_ahead(car, np.empty((0, 2))) is None


def test_the_roads_of_a_tile():
  road_map = MAP.RoadMap()
  road_map.tile((27941, 12689), b"x", [*crossing(), road([(5, 5), (5, 5)]), road([(9, 9), (9, 900)], detail="trunk_link", tunnel=True)])
  roads = road_map.roads
  assert set(roads.widths) == {7.0, 2.6, 8.0} and roads.widths[roads.first[0]] == 2.6   # not the service road; thin ones below
  assert (np.hypot(*(roads.places[roads.first + 1] - roads.places[roads.first]).T) < 30.0 * METRE).all()
  assert road_map.has((27941, 12689), b"x") and not road_map.has((27941, 12689), b"y")


def test_the_tiles_around_the_car_stay_wherever_it_was_last_told_to_be():
  road_map = MAP.RoadMap()
  road_map.here(0.0, (100.5, 100.5), LATITUDE, 0.0, 0.0, 0.0)        # and then none comes for a while
  for x in range(200, 300):
    around = [(x + dx, y) for dx in (-1, 0, 1) for y in (99, 100, 101)]
    for place in around:
      if not road_map.known(place):
        road_map.tile(place, b"z", [])
    assert all(map(road_map.known, around)) and len(road_map.tiles) <= MAP.MAX_TILES


@RENDER
def test_the_map_leaves_the_row_over_it_clear(screen):
  state = base_state(speed_kph=50.0, ar=seen(1), route_guidance=GUIDING)
  renderer, draw, videos = screen()
  renderer.set_ar_mode(True)
  draw(state)
  plain = draw(state, 60, show=1)
  put_map(videos[0].map)
  withit = draw(state, 20, show=1)
  assert renderer._ar_map_amount() == 1.0
  assert np.abs(withit - plain)[180:340, 1560:1740].mean() > 5                    # the car, its way and the roads
  text = plain[36:76, 1470:1840].min(axis=2)
  bright = text > 200
  assert bright.sum() > 300 and withit[36:76, 1470:1840].min(axis=2)[bright].min() > 185       # the edges of the letters lie over a road
  assert np.abs(withit - plain)[:, :1200].max() <= 1                              # nothing else moves
  videos[0].map.at = replace(videos[0].map.at, arrived=time.monotonic() - MAP.HOLD_S)
  renderer.__dict__["_ar"].there -= 10.0
  assert np.abs(draw(state, 20, show=1) - plain).max() <= 1


@RENDER
def test_a_picture_that_stands_still_or_lags_is_not_shown_as_if_it_were_now(screen):
  state = base_state(speed_kph=50.0)
  renderer, draw, videos = screen()
  plain = draw(state, 30)
  renderer.set_ar_mode(True)
  draw(state)
  for n in range(20):
    draw(replace(state, ar=seen(n, lead=(30.0, 0.0, 0.0))), show=n)
  ar = renderer._ar
  assert renderer._ar_amount() == 1.0 and ar.on_road == 1.0
  for n in range(20, 23):                           # 0.15 s without a new one, while the car ahead brakes hard
    draw(replace(state, ar=seen(n, lead=(12.0, 0.0, 0.0))))
    assert ar.on_road == 1.0 and ar.road.lead_m == 30
  videos[0].frame = replace(videos[0].frame, taken=time.monotonic() - 0.32)
  draw(replace(state, ar=seen(23, lead=(12.0, 0.0, 0.0))))
  assert renderer._ar_amount() == 1.0 and ar.on_road == 0.0 and not ar.marks           # at once
  videos[0].frame = replace(videos[0].frame, taken=time.monotonic() - 0.48)
  assert np.abs(draw(state, 10) - plain).max() <= 1
  for n in range(30, 60):                           # they come 0.4 s late: the road behind the panel, nothing drawn on it
    videos[0].show(n - 8)
    draw(replace(state, ar=seen(n, lead=(12.0, 0.0, 0.0))))
  assert renderer._ar_amount() == 1.0 and ar.on_road == 0.0 and not ar.marks
  for n in range(60, 90):                           # they come, but 1.75 s late
    videos[0].show(n - 35)
    draw(replace(state, ar=seen(n)))
  assert renderer._ar_amount() == 0.0


@RENDER
def test_a_car_beside_us_is_shown_without_the_model_too(screen):
  renderer, draw, _ = screen()
  renderer.set_ar_mode(True)
  state = base_state(speed_kph=50.0)
  draw(state)
  free = draw(state, 30, show=1)
  beside = draw(replace(state, left_blindspot=True), 30, show=1)
  assert (beside - free)[200:280, 5:60, 0].mean() > 15 and np.abs(beside - free)[200:280, 1800:].max() <= 1
  hit = draw(replace(state, left_blindspot=True, left_signal=True), 30, show=1)
  assert (hit - free)[0:5, 200:900, 0].mean() > 40


@RENDER
def test_another_layout_ends_the_camera(screen):
  renderer, draw, videos = screen()
  renderer.set_ar_mode(True)
  state = base_state(speed_kph=50.0, ar=seen(1))
  draw(state)
  draw(state, 15, show=1)
  renderer.set_display_layout(2)
  draw(state)
  assert videos[0].closed and "_ar" not in vars(renderer)
  renderer.set_display_layout(3)
  draw(state)
  draw(state, 15, show=1)
  assert len(videos) == 2 and renderer._ar_amount() == 1.0


@RENDER
def test_a_graphics_card_that_cannot_draw_it_keeps_the_drawn_road(screen, monkeypatch):
  import cluster_ar_draw as D
  state = base_state(speed_kph=50.0, ar=seen(1))
  renderer, draw, videos = screen()
  plain = draw(state, 30)
  renderer.set_ar_mode(True)
  draw(state)
  draw(state, 15, show=1)
  assert renderer._ar_amount() == 1.0
  renderer._ar.picture.close()
  monkeypatch.setattr(D, "PICTURE_FRAGMENT", D.PICTURE_FRAGMENT.replace("night", "other"))
  assert np.abs(draw(state, 5, show=2) - plain).max() <= 1
  monkeypatch.undo()
  renderer._ar.broken = 0.0
  draw(state, 15, show=3)
  assert renderer._ar_amount() == 1.0


@RENDER
def test_more_than_one_buffer_of_triangles_is_drawn_to_the_last(screen):
  import cluster_ar_draw as D
  import pyray as rl
  renderer, draw, _ = screen(video=False)
  draw(base_state())
  canvas = D.Canvas()

  def scene(state, view):
    y = np.linspace(0.0, 100.0, 2 * D.MAX_VERTICES // 6 + 2)
    canvas.grid(np.stack(np.meshgrid([0.0, 100.0], y), axis=2), np.full((len(y), 2, 4), (9.0, 9.0, 9.0, 255.0)))
    canvas.grid(np.array([[[300.0, 200.0], [400.0, 200.0]], [[300.0, 300.0], [400.0, 300.0]]]), np.full((2, 2, 4), (255.0, 0.0, 0.0, 255.0)))
    canvas.draw()
  renderer._l3_alert = scene
  assert tuple(draw(base_state())[250, 350]) == (255, 0, 0)
  canvas.close()
  del renderer._l3_alert
  draw(base_state())
  assert rl.is_window_ready()


def map_view():
  import cluster_ar_draw as D
  view = D.ArView()
  view.video = SimpleNamespace(map=MAP.RoadMap(), shift=0.0)
  return view, view.video.map


def driving(guiding=True, guidance=GUIDING, **more):
  return base_state(speed_kph=36.0, ar=seen(1, speed=10.0), guiding=guiding, route_guidance=guidance, **more)


def test_an_old_way_is_not_shown():
  view, road_map = map_view()
  put_map(road_map)
  now = time.monotonic()
  road_map.here(now, tuple(PLACE), LATITUDE, 0.0, 10.0, now)
  view._map(driving(), True, now, 0.05)
  assert len(view.route) == 3
  road_map.here(now + 8.0, tuple(PLACE), LATITUDE, 0.0, 10.0, now + 8.0)
  view._map(driving(), True, now + 8.0, 0.05)
  assert not len(view.route) and view.map_shown > 0.0


def test_the_map_is_there_while_navigation_guides_and_only_then():
  view, road_map = map_view()
  put_map(road_map)
  now = time.monotonic()

  def drive(seconds, guiding, guidance=None, wanted=True):
    nonlocal now
    least = view.map_shown
    for _ in range(round(seconds * 20)):
      now += 0.05
      road_map.here(now, tuple(PLACE), LATITUDE, 0.0, 10.0, now)
      view._map(driving(guiding, guidance), wanted, now, 0.05)
      least = min(least, view.map_shown)
    return least, view.map_shown
  assert drive(3.0, False) == (0.0, 0.0)
  assert drive(1.0, True, GUIDING)[1] == 1.0
  assert drive(1.3, True) == (1.0, 1.0)            # in the middle of a turn
  assert drive(2.5, False) == (1.0, 1.0)           # the app says nothing for a moment
  assert drive(1.2, False)[1] == 0.0
  assert drive(1.0, True)[1] == 1.0
  assert drive(0.6, True, wanted=False)[1] == 0.0  # another mode


def test_the_map_stays_without_pictures_and_without_a_position():
  """The friend's drive of 2026-12-26: it went and came back whenever the camera's pictures were held up."""
  view, road_map = map_view()
  put_map(road_map)
  now = time.monotonic()
  road_map.here(now, tuple(PLACE), LATITUDE, 0.0, 10.0, now)
  for n in range(600):                    # 30 s and 300 m, no picture at all, positions for the first 5 s only
    if n < 100 and n % 20 == 0:
      road_map.here(now, tuple(PLACE + np.array([0.0, -0.5 * n]) * METRE), LATITUDE, 0.0, 10.0, now)
    road_map.route_at = now
    view._map(driving(), True, now, 0.05)
    now += 0.05
    assert n < 12 or view.map_shown == 1.0
  assert view.frame is None and (PLACE - view.car.place)[1] / METRE == pytest.approx(300.0, abs=15.0)
  road = view.ground
  view.video = SimpleNamespace(map=MAP.RoadMap(), shift=0.0, latest=lambda: None, close=lambda: None, failed=True)   # its reader ends
  view.video.map = road
  view.last = 0.0
  view.update(driving(), 0.05, True)
  assert view.video is None and view.map_shown == 1.0 and view.ground is road


# --- the car on the map ----------------------------------------------------------------------------------------------------------
def drive_on_map(turns, speed, bearing_late=1.0, every=1.0, late=0.7, noise=0.0, route=None, start_bearing=None):
  """A car over (seconds, degrees per second) with positions as a phone gives them: once a second, late, the bearing older still.
  Returns for every picture the error of the heading, the slip sideways as an angle, and how far it is from where it is."""
  rng, dt = np.random.default_rng(1), 1.0 / 30.0
  rates = np.concatenate([np.full(round(s / dt), math.radians(r)) for s, r in turns])
  speeds = np.asarray([speed(n * dt) for n in range(len(rates))])
  headings = np.cumsum(rates) * dt
  places = np.cumsum(np.stack([np.sin(headings), -np.cos(headings)], axis=1) * speeds[:, None] * dt, axis=0) * METRE + PLACE
  car, here, out, last = MAP.CarOnMap(), None, [], None
  back = lambda n, s: max(0, n - round(s / dt))  # noqa: E731
  for n in range(len(rates)):
    t = n * dt
    if n % round(every / dt) == 0:
      at = back(n, late)
      bearing = math.degrees(headings[back(at, bearing_late)]) if start_bearing is None or speeds[at] > 1.0 else start_bearing
      here = MAP.Here(at * dt, tuple(places[at] + rng.normal(0.0, noise, 2) * METRE), LATITUDE, bearing % 360.0, float(speeds[at]), t)
    assert car.update(here, t, t, float(speeds[n]), float(rates[n]), route)
    slip = 0.0
    if last is not None and speeds[n] > 1.0:
      went = (car.place - last) / METRE
      ahead, right = went @ (math.sin(car.heading), -math.cos(car.heading)), went @ (math.cos(car.heading), math.sin(car.heading))
      slip = math.degrees(math.atan2(abs(right), max(1e-6, abs(ahead))))
    last = car.place
    out.append((math.degrees(abs((car.heading - headings[n] + math.pi) % (2.0 * math.pi) - math.pi)), slip,
                float(np.hypot(*(car.place - places[n]))) / METRE))
  return np.array(out)


def test_the_map_turns_with_the_car_and_does_not_slide():
  """A crossing at 25 km/h with a phone's position. Going by its bearing, the map lagged 60 degrees behind and slid sideways."""
  error, slip, away = drive_on_map([(20, 0), (5, 18), (15, 0), (5, -18), (15, 0)], lambda t: 7.0, noise=2.0)[90:].T
  assert error.max() < 6.0 and slip.max() < 12.0 and away.max() < 8.0


def test_the_map_stands_while_the_car_stands():
  noisy = drive_on_map([(20, 0), (20, 0)], lambda t: 10.0 if t < 10.0 else 0.0, noise=4.0)
  car, here = MAP.CarOnMap(), MAP.Here(0.0, tuple(PLACE), LATITUDE, 30.0, 0.0, 0.0)
  assert noisy[-600:, 2].max() < 8.0 and np.ptp(noisy[-540:, 2]) < 0.01
  car.update(here, 0.0, 0.0, 0.0, 0.0)
  for n in range(1, 200):                 # its bearing goes round while it stands
    car.update(replace(here, t=n * 0.1, bearing=(30.0 + 47.0 * n) % 360.0, arrived=n * 0.1), n * 0.1, n * 0.1, 0.0, 0.0)
  assert math.degrees(car.heading) == pytest.approx(30.0, abs=0.1)


def test_a_wrong_bearing_at_the_start_is_gone_once_it_drives():
  error = drive_on_map([(30, 0)], lambda t: min(8.0, max(0.0, t - 5.0) * 1.5), start_bearing=170.0)[:, 0]
  assert error[:30].min() > 160.0 and error[round(9.5 * 30):].max() < 3.0


def test_before_it_drives_the_map_lies_along_the_route():
  way = PLACE + np.array([(0, 100), (0, -300)]) * METRE
  error = drive_on_map([(10, 0)], lambda t: 0.0, start_bearing=170.0, route=way)[:, 0]
  assert error[-1] < 1.0


def test_the_car_is_on_its_route_and_not_beside_it():
  way = PLACE + np.array([(0, 100), (0, -900)]) * METRE
  car = MAP.CarOnMap()
  for n in range(1200):                   # 9 m beside it all the time
    t = n * 0.05
    here = MAP.Here(t, tuple(PLACE + np.array([9.0, -15.0 * t]) * METRE), LATITUDE, 0.0, 15.0, t)
    car.update(here, t, t, 15.0, 0.0, way)
  assert abs((car.place - PLACE)[0] / METRE) < 1.0
  car = MAP.CarOnMap()
  for n in range(400):                    # and another road that crosses it is not its route
    t = n * 0.05
    here = MAP.Here(t, tuple(PLACE + np.array([15.0 * (t - 10.0), -200.0]) * METRE), LATITUDE, 90.0, 15.0, t)
    car.update(here, t, t, 15.0, 0.0, way)
    assert abs((car.place - PLACE)[1] / METRE + 200.0) < 0.5


def test_far_off_for_a_while_it_goes_there_at_once():
  car = MAP.CarOnMap()
  for n in range(600):
    t = n * 0.05
    away = 300.0 if t >= 15.0 else 60.0 if 9.95 < t < 10.4 else 0.0      # half a second of nonsense, then really elsewhere
    here = MAP.Here(t, tuple(PLACE + np.array([away, -15.0 * t]) * METRE), LATITUDE, 0.0, 15.0, t)
    assert car.update(here, t, t, 15.0, 0.0)
    right = (car.place - PLACE)[0] / METRE
    if t < 15.0:
      assert right < 2.0
    elif t > 16.5:
      assert right == pytest.approx(300.0, abs=2.0)


def test_a_route_is_told_by_its_length():
  """An app that only warns of speed cameras is active too (2026-12)."""
  from cluster_layout2 import route_guiding
  man = SimpleNamespace(externalNavigationActive=True, activeCarrot=3, nGoPosDist=0, xDistToTurn=0)
  assert not route_guiding(man) and not route_guiding(None)
  man.nGoPosDist = 5809
  assert route_guiding(man)


@RENDER
def test_the_map_through_the_other_screens(screen):
  """Reversing, no route, no song, another place: nothing raises, and without the camera there is no map."""
  renderer, draw, videos = screen()
  renderer.set_ar_mode(True)
  state = base_state(speed_kph=30.0, ar=seen(1), route_guidance=GUIDING)
  draw(state)
  put_map(videos[0].map, route=False)
  draw(state, 20, show=1)
  assert renderer._ar_map_amount() == 1.0
  for changes in ({"gear_text": "R"}, {"phone_media": None}, {"ar": None}, {"route_guidance": None}, {}):
    draw(replace(state, **changes), 25, show=1)
  renderer.__dict__["_ar"].car.reset()
  renderer.__dict__["_ar"].there -= 10.0
  videos[0].map.here(100.0, (100.5, 100.5), LATITUDE, 0.0, 10.0, time.monotonic())   # no tile of it yet
  draw(state, 20, show=1)
  assert renderer._ar_map_amount() == 0.0
  renderer.set_ar_mode(False)
  draw(state, 20)
  assert renderer._ar_map_amount() == 0.0 and videos[0].closed
