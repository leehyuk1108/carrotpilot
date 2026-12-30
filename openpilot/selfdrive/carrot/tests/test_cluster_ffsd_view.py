"""ClusterHudDisplayMode 5: into R and back in one move, the room for who comes before us, and the light that the navigation tells of."""
import math
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CARROT_DIR / "cluster"), str(CARROT_DIR / "cluster/tests"), str(Path(__file__).resolve().parent)]

import cluster_ffsd_camera as C
import cluster_ffsd_cars as T
import cluster_ffsd_draw as F
import cluster_ffsd_signal as S
import cluster_lanes as N
import cluster_layout3 as L3
import cluster_reverse as RV
import cluster_road as R
from cluster_models import CameraObject, DetectedVehicle, HudRouteGuidance, HudTrafficSignal
from test_cluster_layout3 import renderer_class  # noqa: F401  (the fixture)
from test_cluster_road import RENDER, crossing, road, screen  # noqa: F401

FIELD = slice(round(R.SIGHT_LEFT) + 2, round(R.SIGHT_RIGHT) - 2)
SPEED = slice(0, round(R.SIGHT_LEFT) - 60)                       # what is to the left of the road


# --- the light, when and where ---------------------------------------------------------------------------------------
def shine(light, now, seconds, signal, lanes=False, hidden=False, dt=0.05):
  out = []
  for _ in range(round(seconds / dt)):
    now += dt
    light.update(signal(now) if callable(signal) else signal, now, lanes, hidden)
    out.append((light.alpha, light.x, light.seconds))
  return now, out


def test_the_light_comes_counts_down_and_goes_softly():
  light = S.NavLight()
  now, seen = shine(light, 100.0, 1.0, lambda t: HudTrafficSignal("red", 12, 100.0))
  alphas = [a for a, _x, _s in seen]
  assert alphas == sorted(alphas) and 0.0 <= alphas[0] < 0.3 and alphas[-1] == 1.0 and light.x == S.CENTER_X
  assert light.lamp == "red" and seen[-2][2] == 12 and shine(light, now, 0.5, lambda t: HudTrafficSignal("red", 12, 100.0))[1][-1][2] == 11
  _now, seen = shine(light, now, 1.0, None)
  alphas = [a for a, _x, _s in seen]
  assert alphas == sorted(alphas, reverse=True) and alphas[0] > 0.7 and alphas[-1] == 0.0
  assert light.lamp == "red" and seen[2][2] is not None                   # what fades is what was there


def test_it_does_not_blink_between_two_words_of_it_but_does_not_stay_at_0_either():
  light, start = S.NavLight(), 100.0
  def one_second(now):                                                     # 1 s left, and the next light is told 0.8 s after it is over
    return HudTrafficSignal("red", 1, start) if now < start + 1.8 else HudTrafficSignal("green", 30, start + 1.8)
  _now, seen = shine(light, start, 3.0, one_second)
  assert min(a for a, _x, _s in seen[10:]) == 1.0 and light.lamp == "green" and {s for _a, _x, s in seen} >= {1, 0, 30}
  light = S.NavLight()
  _now, seen = shine(light, start, 3.0, HudTrafficSignal("red", 1, start))
  assert seen[int(1.9 / 0.05)][0] == 1.0 and seen[-1][0] == 0.0


def test_a_lamp_without_seconds_and_one_that_is_too_old():
  light = S.NavLight()
  shine(light, 100.0, 1.0, lambda t: HudTrafficSignal("left", 0, t))
  assert light.alpha == 1.0 and light.seconds is None
  for signal in (None, HudTrafficSignal("red", 90, 97.0), HudTrafficSignal("red", 90, 0.0), HudTrafficSignal("yellow", 3, 100.0)):
    light = S.NavLight()
    shine(light, 100.0, 0.5, signal)
    assert light.alpha == 0.0 and light.over_road == 0.0
  light = S.NavLight()
  shine(light, 100.0, 0.5, HudTrafficSignal("red", 30, 100.0), hidden=True)
  assert light.alpha == 0.0


def test_it_moves_aside_for_the_lanes_without_a_jump():
  light, red = S.NavLight(), lambda t: HudTrafficSignal("red", 30, t)
  now, _seen = shine(light, 100.0, 1.0, red)
  assert light.over_road == 1.0
  now, seen = shine(light, now, 1.5, red, lanes=True)
  places = [x for _a, x, _s in seen]
  assert places == sorted(places) and places[-1] == pytest.approx(S.ASIDE_X, abs=1.0) and np.diff(places).max() < 60.0 and light.over_road < 0.01
  now, seen = shine(light, now, 1.5, red)
  assert seen[-1][1] == pytest.approx(S.CENTER_X, abs=1.0)
  light = S.NavLight()                                                     # one that comes when the lanes are there comes beside them at once
  shine(light, now, 0.05, red, lanes=True)
  assert light.x == S.ASIDE_X


def test_beside_the_lanes_it_covers_nothing():
  half = L3.SIGNAL_W * 0.5
  assert S.ASIDE_X - half > S.CENTER_X + L3.ARROW_DX_TURN + 28.0            # the turn signal's arrow there
  assert S.ASIDE_X + half < L3.TURN_X - 10.0 and S.BOTTOM < 90.0      # the turn, and what is below: the window on that side
  assert S.CENTER_X - half > R.SIGHT_LEFT + 200.0                                # the speed and its badges are to the left of the road


# --- the room for who comes before us --------------------------------------------------------------------------------
def test_the_least_room():
  for need in (0.05, 0.3, 0.77):
    assert need <= C.least(lambda much, need=need: much - need) <= need + 1.5 / 2 ** C.ROOM_STEPS
  assert C.least(lambda much: 1.0) == 0.0 and C.least(lambda much: -1.0) == 1.0


def rooms(room, wants, dt=0.05):
  targets = []
  for want in wants:
    room.step(want, dt)
    targets.append(room.to)
  return targets, sum(a != b for a, b in zip([0.0, *targets], targets, strict=False))


def test_it_makes_room_once_and_stays_there():
  room = C.Room()
  targets, moves = rooms(room, [0.4] * 60)
  assert moves == 1 and targets[-1] == pytest.approx(0.4 + C.ROOM_SPARE) and room.at.value == pytest.approx(targets[-1], abs=0.02)
  noise = 0.4 + 0.1 * np.sin(np.arange(400) * 0.7)                         # he comes a little nearer and goes a little further
  for want in noise:
    room.step(want, 0.05)
    assert room.to == targets[-1]
  assert rooms(C.Room(), ([0.5] + [0.0] * 30) * 20)[1] == 0                # an echo of a moment
  assert rooms(C.Room(), [C.ROOM_MORE * 0.9] * 100)[1] == 0


def test_it_goes_back_only_after_a_while_and_slowly():
  room = C.Room()
  rooms(room, [0.5] * 100)
  assert rooms(room, [0.0] * round((C.ROOM_STAY_S - 0.2) / 0.05))[0][-1] > 0.5
  assert rooms(room, [0.0] * 10)[0][-1] == 0.0
  values = []
  for _ in range(100):
    room.step(0.0, 0.05)
    values.append(room.at.value)
  assert values == sorted(values, reverse=True) and values[0] > 0.45 and values[-1] < 0.02 and -np.diff(values).min() < 0.03


def test_what_starts_or_stops_takes_the_room_along():
  view, now = C.AutoView(), 100.0
  for kph, need in ((50.0, 0.0), (0.0, 0.6), (50.0, 0.0)):
    for _ in range(100):
      now += 0.05
      stopped = view.stopped
      view.update(now, kph, room=lambda need=need: need)
      if stopped is not None and view.stopped != stopped:
        assert view.room.to == (pytest.approx(need + C.ROOM_SPARE) if need else 0.0)      # one move, not two
  view.update(now + 0.05, 0.0, back=True, room=lambda: 1 / 0)              # in R nobody is asked


@pytest.mark.parametrize("over,nav", [(F.OVER, 0), (F.OVER_NAV, 1)])
@pytest.mark.parametrize("kind,most", [("car", 30.0), ("truck", 12.0)])
def test_whoever_stands_before_us_is_seen_whole(over, nav, kind, most):
  """Below the lanes and the light too."""
  bumper, base = F.BUMPER_Y[nav], C.Pose(0.0, R.pitch_for(F.BUMPER_Y[nav], F.HORIZON_Y[nav]), 0.0)
  for x in np.arange(5.0, most, 1.0):
    view, now = C.AutoView(), 100.0
    places = F.corners(T.Seen(1, x, 0.2, 0.0, 1.0, ((kind, 1.0),), 1.0, 0.0, True, 0.0), R.FFSD)
    def spare(pose, places=places):
      return R.spare(pose, bumper, places, F.WHOLE_TOP_LANES_Y, F.WHOLE_SIDE)
    for _ in range(80):
      now += 0.05
      view.update(now, 0.0, room=lambda spare=spare, view=view: C.least(lambda much: spare(view.pose(base, over, room=much))))
    assert spare(view.pose(base, over)) > -2.0, (kind, x)


def test_the_box_around_him():
  ahead = F.corners(T.Seen(1, 10.0, 1.0, 0.0, 1.0, (("car", 1.0),), 1.0, 0.0, True, 0.0), R.FFSD)
  toward = F.corners(T.Seen(1, 10.0, 1.0, 0.0, -1.0, (("car", 1.0),), 1.0, 0.0, True, 0.0), R.FFSD)
  for box in (ahead, toward):                                              # x is where his nearer end is
    assert box.shape == (8, 3) and box[:, 0].min() == pytest.approx(10.0) and 13.0 < box[:, 0].max() < 15.0
    assert box[:, 1].mean() == pytest.approx(1.0) and 1.4 < np.ptp(box[:, 1]) < 2.0 and box[:, 2].min() == 0.0 and 1.1 < box[:, 2].max() < 1.7


# --- who comes before us ---------------------------------------------------------------------------------------------
GROUND = SimpleNamespace(route=SimpleNamespace(beside=lambda x: 0.0))


def seen(uid, x, y, ahead=1.0, kind="car", alpha=1.0):
  return T.Seen(uid, x, y, math.sqrt(1.0 - ahead * ahead), ahead, ((kind, 1.0),), alpha, 0.0, False, 0.0)


def come(way, seconds=2.0, dt=0.05):
  """way(t) -> the cars. -> the uids that are to be seen whole, frame by frame"""
  before, out = T.Before(), []
  for k in range(round(seconds / dt)):
    out.append([car.uid for car in before.update(way(k * dt), GROUND, 100.0 + k * dt, dt)])
  return out


def test_who_drives_before_us_and_who_only_drives_beside_us():
  assert come(lambda t: [seen(1, 12.0, 0.2), seen(2, 12.0, 3.4), seen(3, 25.0, 0.0)])[-1] == [1]
  assert come(lambda t: [seen(1, T.WHOLE_M + 1.0, 0.0)])[-1] == []
  noise = lambda t: [seen(2, 12.0, 3.4 + 0.12 * math.sin(9.0 * t))]        # noqa: E731
  assert not any(come(noise, 20.0))


@pytest.mark.parametrize("side", [-1.0, 1.0])
def test_who_comes_over_is_one_before_he_is_in_our_lane(side):
  def over(t):
    return [seen(1, 25.0, 0.0), seen(2, 8.0 + t, side * max(0.0, 3.4 - 1.1 * max(0.0, t - 0.5)))]
  frames = come(over, 5.0)
  first = next(k for k, uids in enumerate(frames) if 2 in uids) * 0.05
  assert 0.7 < first < 1.7 and all(2 in uids for uids in frames[round(first / 0.05):])       # then he is the one before us
  assert not any(2 in uids for uids in come(lambda t: over(t)[:1] + [seen(2, 8.0, side * (1.6 + 1.1 * t))]))      # who leaves is none


def test_who_does_not_count():
  across = lambda t: 3.4 - 1.2 * t                                         # noqa: E731
  assert not any(come(lambda t: [seen(1, 8.0, across(t), ahead=0.2)], 1.5))         # he crosses the road
  assert not any(come(lambda t: [seen(1, 8.0, across(t), kind="ped")], 1.5))
  assert not any(come(lambda t: [seen(1, -9.0, across(t))], 1.5))                   # behind us
  for ahead in (0.1, 1.0):                                                  # who goes across before us, also when nobody knows that he looks there
    assert not any(come(lambda t, ahead=ahead: [seen(1, 25.0, 8.0 * t - 6.0, ahead=ahead)], 1.5))
  over = [seen(1, 12.0, 0.2), seen(2, 8.0, 2.0)]
  for speed, turn, counts in ((3.0, 0.2, False), (3.0, -0.2, False), (0.0, 0.0, True), (25.0, 0.1, True)):        # we turn off, or the road bends
    assert bool(T.Before().update(over, GROUND, 100.0, 0.05, speed, turn)) is counts
  before = T.Before()
  for k in range(200):                                                     # nothing is kept of those who are gone
    before.update([seen(k, 8.0, 3.0)], GROUND, 100.0 + k, 1.0)
  assert len(before.known) == 1


# --- drawn -----------------------------------------------------------------------------------------------------------
def gear(letter, **changes):
  still = {"gear_text": letter, "speed_kph": 0.0, "display_speed_kph": 0.0, "steering_angle_deg": 120.0} | changes
  return lambda now: crossing(now, **still)


@RENDER
def test_into_r_and_back_in_one_move(screen):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  stayed = draw(gear("D"), 200)
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  before = drive = draw(gear("D"), 80)
  for letter in ("R", "D"):
    changes, backs = [], []
    for _ in range(60):
      picture = draw(gear(letter), 1)
      changes.append(np.abs(picture - before)[:, FIELD].mean())
      backs.append(renderer._ffsd_view.back.value)
      before = picture
    assert backs == (sorted(backs) if letter == "R" else sorted(backs, reverse=True)), letter
    assert max(changes) < 0.4 * sum(changes) and changes[-1] < 0.05, letter        # bit by bit, and then it stands
    if letter == "R":
      reverse = picture
      assert renderer._rv_view.progress == 1.0 and backs[-1] > 0.99
  assert np.abs(reverse - drive)[:, FIELD].mean() > 2.0
  assert np.abs(before - stayed).max(axis=2).mean() < 0.05                 # as if it had never been


@RENDER
def test_in_r_our_car_is_where_layout_3_has_it(screen):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  eyes, look = [], renderer._ffsd_eye
  renderer._ffsd_eye = lambda *a: eyes.append(look(*a)) or eyes[-1]
  draw(gear("R"), 80)
  x, y = eyes[-1].project(np.array([R.REAR_M, R.REAR_M + R.EGO_LENGTH_M]), np.zeros(2)).T
  assert x == pytest.approx([RV.CAR_CX] * 2, abs=1.0) and y[0] == pytest.approx(RV.BUMPER_Y, abs=2.0) and 180.0 < y[0] - y[1] < 260.0


@RENDER
def test_in_r_there_is_nothing_of_the_road_and_who_is_on_it(screen):  # noqa: F811
  cars = tuple(CameraObject(i, x, y, 1.9, "car") for i, (x, y) in enumerate(((5.0, 0.0), (6.0, -3.4), (3.0, 3.4))))
  still = {"gear_text": "R", "speed_kph": 0.0, "display_speed_kph": 0.0}
  pictures = {}
  for name, state in {"bare": lambda now: road(**still), "full": lambda now: crossing(now, camera_objects=cars, **still)}.items():
    renderer, draw = screen()
    renderer.set_ffsd_mode(True)
    before = draw(lambda now, state=state: replace(state(now), gear_text="D"), 240)
    pictures[name] = before, draw(state, 80)
    if name == "full":
      assert len(renderer._ffsd_held.cars) == len(cars)
      again = draw(lambda now, state=state: replace(state(now), gear_text="D"), 240)
  assert np.abs(pictures["full"][0] - pictures["bare"][0])[:, FIELD].mean() > 1.0
  assert np.array_equal(pictures["full"][1][:, FIELD], pictures["bare"][1][:, FIELD])
  assert np.abs(again - pictures["full"][0])[:, FIELD].mean() < 0.3


def red(seconds=30, lamp="red"):
  return lambda now, **changes: crossing(now, nav_signal=HudTrafficSignal(lamp, seconds, now - 0.02, 40.0, now - 0.02), **changes)


@RENDER
def test_the_light_hangs_over_the_road_and_leaves_the_speed_alone(screen):  # noqa: F811
  """The deceleration badge is above the speed, where the other modes have the light."""
  slow = {"speed_kph": 50.0, "display_speed_kph": 50.0, "cruise_kph": 60, "cruise_deceleration": (38, "CAM")}
  pictures = []
  for state in (crossing, red()):
    renderer, draw = screen()
    renderer.set_ffsd_mode(True)
    pictures.append(draw(lambda now, state=state: state(now, **slow), 60))
  bare, lit = pictures
  assert np.array_equal(bare[:, SPEED], lit[:, SPEED])
  lamp = lit[round(F.LIGHT_CY), round(S.CENTER_X - L3.SIGNAL_W * 0.5 + L3.SIGNAL_H * 0.5)]
  assert lamp[0] > 200 and lamp[1] < 100
  assert np.abs(lit - bare)[:, FIELD].max() > 100


@RENDER
def test_what_the_driving_model_takes_for_a_light_is_not_shown(screen):  # noqa: F811
  pictures = []
  for told in ((0, 0), (1, 1), (2, 2)):
    renderer, draw = screen()
    renderer.set_ffsd_mode(True)
    pictures.append(draw(lambda now, told=told: replace(crossing(now), road_signal=told), 40))
  assert np.array_equal(pictures[0], pictures[1]) and np.array_equal(pictures[0], pictures[2])


@RENDER
def test_no_light_in_r_and_beside_the_lanes_before_a_junction(screen):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  draw(lambda now: red()(now, gear_text="R", speed_kph=0.0, display_speed_kph=0.0), 60)
  assert renderer._ffsd_light.alpha == 0.0
  lanes = N.NaviLanes((N.Lane(1), N.Lane(1), N.Lane(4, 4, True)))
  turn = HudRouteGuidance(130, 2, "국제대로", 38900, 2820, "navdy", turn_type=13)
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  draw(lambda now: red()(now, route_guidance=turn, navi_lanes=lanes), 60)
  assert renderer._ffsd_light.alpha == 1.0 and renderer._ffsd_light.x == pytest.approx(S.ASIDE_X, abs=1.0)


@RENDER
def test_the_camera_steps_back_for_a_car_that_would_be_cut_off(screen):  # noqa: F811
  def lead(now):
    return crossing(now, speed_kph=0.0, display_speed_kph=0.0,
                    detected_vehicles=(DetectedVehicle("L1", 20.0, 0.0, "radarState", relative_speed_mps=0.0),))
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  draw(lead, 100)
  scene, room = renderer._ffsd_held, renderer._ffsd_view.room
  assert [car.x for car in scene.before] == pytest.approx([20.0], abs=3.0) and 0.1 < room.to < 1.0 and room.at.value == pytest.approx(room.to, abs=0.03)
