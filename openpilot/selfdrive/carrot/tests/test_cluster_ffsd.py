"""ClusterHudDisplayMode 5, the FFSD cluster: layout 3 with a road in its middle that a camera sees which moves by itself."""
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
import cluster_ffsd_draw as F
import cluster_ffsd_ego as EGO
import cluster_ffsd_scene as SC
import cluster_layout3 as L3
import cluster_road as R
import cluster_roadmarks as M
from cluster_ffsd_cars import Seen
from cluster_models import HudLaunchInput, HudRouteGuidance, HudTrafficSignal, HudVehicleInfo, PhoneMediaInfo
from test_cluster_layout3 import renderer_class  # noqa: F401  (the fixture)
from test_cluster_road import CROSS, RENDER, ROAD, box, crossing, mark, middle, road, screen, straight, told  # noqa: F401

BASE = C.Pose(0.0, R.pitch_for(F.BUMPER_Y[0], F.HORIZON_Y[0]), 0.0)


def drive(view, kph, seconds, now=0.0, width=None, bend=0.0, dt=0.05):
  """The frames until then; kph and width: numbers, or what they are after so many seconds. -> (time, share seen from above)"""
  tops = []
  for i in range(round(seconds / dt)):
    now += dt
    view.update(now, kph(i * dt) if callable(kph) else kph, width(i * dt) if callable(width) else width, bend)
    tops.append(view.top.value)
  return now, np.array(tops)


# --- where the camera stands -----------------------------------------------------------------------------------------
def test_a_stop_is_seen_from_above_after_a_while_and_the_way_from_behind():
  view = C.AutoView()
  now, tops = drive(view, 50.0, 3.0)
  assert not view.stopped and tops.max() == 0.0
  now, tops = drive(view, 0.0, 1.4, now)
  assert tops.max() == 0.0                                                   # not yet
  now, tops = drive(view, 0.0, 2.3, now)
  assert view.stopped and tops[-1] == pytest.approx(0.96, abs=0.02) and np.all(np.diff(tops) >= 0.0)
  now, _ = drive(view, 0.0, 3.0, now)
  now, tops = drive(view, 5.0, 0.3, now)
  assert view.stopped
  now, tops = drive(view, 5.0, 2.0, now)
  assert not view.stopped and tops[-1] < 0.06 and np.all(np.diff(tops) <= 0.0) and tops.min() >= 0.0
  assert np.abs(np.diff(tops)).max() < 0.08                                  # and never in one jump


def test_creeping_along_in_a_jam_changes_nothing():
  view = C.AutoView()
  now, _ = drive(view, 20.0, 5.0)
  now, tops = drive(view, lambda t: 0.0 if t % 2.4 < 1.2 else 6.0, 30.0, now)
  assert tops.max() == 0.0
  now, tops = drive(view, 0.0, 1.6, now)
  assert view.stopped
  now, _ = drive(view, 6.0, 1.0, now)
  assert view.stopped                                                        # it has only just been changed
  now, _ = drive(view, 9.0, 0.5, now)
  assert not view.stopped                                                    # but we are clearly off


def test_the_first_speed_decides_at_once():
  view = C.AutoView()
  view.update(10.0, 0.0)
  assert view.stopped and view.top.value == 1.0
  view.update(12.5, 60.0)                                                    # it was not on the screen for a while
  assert not view.stopped and view.top.value == 0.0


def test_faster_and_on_a_wider_road_it_is_further_away():
  assert np.all(np.diff([C.drive_zoom(v, 10.5) for v in (0, 30, 55, 80, 110)]) > 0.0)
  assert np.all(np.diff([C.drive_zoom(55, w) for w in (3.5, 7, 10.5, 14, 17.5)]) > 0.0)
  assert C.drive_zoom(200, 40) == C.ZOOM_MAX and C.drive_zoom(0, 2) == C.ZOOM_MIN
  view = C.AutoView()
  now, _ = drive(view, 30.0, 10.0, width=7.0)
  near = view.pose(BASE, F.OVER)
  now, _ = drive(view, 100.0, 0.05, now, 7.0)
  assert 0.0 < view.pose(BASE, F.OVER).ln - near.ln < 0.02                    # slowly
  now, _ = drive(view, 100.0, 20.0, now, 7.0)
  far = view.pose(BASE, F.OVER)
  assert far.ln > near.ln + 0.2 and far.pitch < near.pitch


def test_a_number_of_lanes_that_jumps_does_not_move_it():
  view = C.AutoView()
  now, _ = drive(view, 50.0, 10.0, width=10.5)
  before = view.pose(BASE, F.OVER)
  now, _ = drive(view, 50.0, 12.0, now, lambda t: 10.5 if t % 2.0 < 1.0 else 14.0)
  assert view.width == 10.5 and view.pose(BASE, F.OVER).ln == pytest.approx(before.ln, abs=1e-3)
  now, _ = drive(view, 50.0, 12.0, now)                                       # and none is no other
  assert view.width == 10.5
  drive(view, 50.0, 15.0, now, 14.0)
  assert view.width == 14.0 and view.pose(BASE, F.OVER).ln > before.ln + 0.05


def test_without_a_speed_all_stays_as_it_is():
  view = C.AutoView()
  now, _ = drive(view, 80.0, 10.0)
  before = view.pose(BASE, F.OVER)
  now, tops = drive(view, None, 10.0, now)
  assert tops.max() == 0.0 and view.pose(BASE, F.OVER).ln == pytest.approx(before.ln, abs=0.02)
  now, _ = drive(view, math.nan, 1.0, now)
  assert view.pose(BASE, F.OVER).ln == pytest.approx(before.ln, abs=0.02)
  drive(view, 80.0, 1.0, now)
  assert view.pose(BASE, F.OVER).ln == pytest.approx(before.ln, abs=0.02)


def test_it_turns_a_little_to_where_we_go():
  view = C.AutoView()
  drive(view, 40.0, 15.0, bend=5.0)
  assert view.pose(BASE, F.OVER).yaw == pytest.approx(math.radians(C.YAW_DEG), rel=0.02)
  assert view.pose(BASE, F.OVER, (0.5, 0.6)).pitch == pytest.approx(max(0.5, min(0.6, BASE.pitch)), abs=0.06)


def test_a_turn_signal_that_flashes_does_not_rock_it():
  yaws = {}
  for told in ("on", "flashes"):
    view, yaws[told] = C.AutoView(), []
    for k in range(400):
      view.update(100.0 + k * 0.05, 50.0, bend=-0.2, signal=int(told == "on" or k * 0.05 % 0.8 < 0.4))
      yaws[told].append(view.pose(BASE, F.OVER).yaw)
  assert yaws["on"] == yaws["flashes"] and np.diff(yaws["on"]).min() >= 0.0 and yaws["on"][-1] > math.radians(0.9 * C.YAW_DEG)
  for k in range(400, 800):                                            # off: back to where our way goes, and there it stays
    view.update(100.0 + k * 0.05, 50.0, bend=-0.2)
    yaws["on"].append(view.pose(BASE, F.OVER).yaw)
  assert yaws["on"][-1] == pytest.approx(math.radians(-0.2 * C.YAW_DEG), abs=2e-3)


def arc(radius):
  """A way that bends to the right with that radius, to the left with a negative one."""
  return lambda s: (radius * math.sin(s / radius), radius * (1.0 - math.cos(s / radius)))


def bent(view, way, mps, seconds, now=0.0, reach=60.0, dt=0.05):
  """-> (time, degrees that the camera is turned to the right at each frame)"""
  out = []
  for _ in range(round(seconds / dt)):
    now += dt
    view.update(now, mps * 3.6, turn=C.bend_turn(way, reach, mps))
    out.append(math.degrees(view.pose(BASE, F.OVER).yaw))
  return now, np.array(out)


@pytest.mark.parametrize("side", [1, -1])
def test_in_a_bend_the_camera_stands_on_the_outside(side):
  view = C.AutoView()
  now, straight_on = bent(view, lambda s: (s, 0.0), 8.0, 3.0)
  assert np.all(straight_on == 0.0)
  now, turned = bent(view, arc(side * 12.0), 6.0, 4.0, now)
  assert 25.0 < side * turned[-1] <= C.BEND_MOST_DEG and np.all(np.diff(side * turned) >= 0.0)
  assert np.abs(np.diff(turned)).max() < 3.0                                  # never in one jump
  eye = R.Sight(view.pose(BASE, F.OVER), F.BUMPER_Y[0])
  assert -side * eye.eye[1] > 3.0                                            # to the other side than the bend goes
  spot = eye.project(np.array([R.REAR_M]), np.array([0.0]))[0]
  assert spot[0] == pytest.approx(R.CENTER_X, abs=0.5) and spot[1] == pytest.approx(F.BUMPER_Y[0], abs=0.5)
  now, back = bent(view, lambda s: (s, 0.0), 8.0, 4.0, now)
  assert abs(back[-1]) < 0.3 and np.all(np.diff(side * back) <= 0.0)


def test_a_road_that_hardly_bends_leaves_the_camera_as_it_is():
  assert C.bend_turn(arc(400.0), 60.0, 22.0) == 0.0 and abs(C.bend_turn(arc(60.0), 60.0, 10.0)) > 0.0
  assert C.bend_turn(arc(12.0), 3.0, 6.0) == 0.0                              # a way that is hardly told


def test_when_we_crawl_into_a_bend_the_camera_goes_no_further_round():
  view = C.AutoView()
  now, turns = 0.0, []
  for n in range(240):                       # 5 m/s, down to 2 in a second, and on like that
    t, now = n / 20.0 - 6.0, now + 0.05
    mps = min(5.0, max(2.0, 5.0 - 3.0 * t))
    view.update(now, mps * 3.6, turn=C.bend_turn(arc(10.0), 30.0, mps) if mps < 2.9 else 0.0)
    turns.append((mps, view.bend.value))
  slow = [turn for mps, turn in turns if mps <= C.BEND_MPS[0]]
  assert len(slow) > 40 and max(slow) - slow[0] < math.radians(0.5)


def test_a_lane_change_turns_the_camera_no_more_than_the_road_does():
  for mps, seconds in ((8.0, 3.5), (12.0, 4.0), (5.0, 4.0)):
    for t in np.arange(-0.5, seconds, 0.1):
      def way(s, t=t, mps=mps, seconds=seconds):
        at = np.clip((t + s / mps) / seconds, 0.0, 1.0), min(1.0, max(0.0, t / seconds))
        a, b = (3.4 * v * v * (3.0 - 2.0 * v) for v in at)
        lean = 3.4 * 6.0 * at[1] * (1.0 - at[1]) / seconds / mps
        return s * math.cos(lean) + (a - b) * math.sin(lean), (a - b) * math.cos(lean) - s * math.sin(lean)
      assert C.bend_turn(way, 60.0, mps, changing=True) == 0.0
  assert C.bend_turn(arc(12.0), 30.0, 6.0, changing=True) == C.bend_turn(arc(12.0), 30.0, 6.0) != 0.0       # a turn into another road is one


def test_when_it_waits_in_a_bend_it_keeps_its_turn_a_moment_and_a_way_that_flickers_does_not_shake_it():
  view = C.AutoView()
  now, turned = bent(view, arc(12.0), 6.0, 5.0)
  now, slow = bent(view, arc(-12.0), 1.5, 3.0, now)                           # it creeps, and the way that it is told means little
  assert np.ptp(slow) < 1.0 and slow[-1] == pytest.approx(turned[-1], abs=1.0)
  now, still = bent(view, arc(12.0), 0.0, 1.0, now)
  assert still[10] == pytest.approx(slow[-1], abs=1.0) and still[-1] < still[10]
  bent(view, arc(12.0), 0.0, 6.0, now)
  assert view.top.value > 0.99 and view.pose(BASE, F.OVER).yaw == pytest.approx(F.OVER.yaw, abs=1e-3)


def test_the_turn_is_the_same_however_many_frames_there_are():
  ends = [bent(C.AutoView(), arc(12.0), 3.0, 1.2, dt=dt)[1][-1] for dt in (0.01, 0.04, 0.1)]
  assert max(ends) - min(ends) < 1.5 and ends[0] > 5.0


def test_it_is_at_the_same_place_however_many_frames_there_are():
  ends = []
  for dt in (0.01, 0.05, 0.1):
    view = C.AutoView()
    now, _ = drive(view, 60.0, 4.0, dt=dt)
    now, _ = drive(view, 0.0, 2.5, now, dt=dt)
    ends.append(view.top.value)
  assert max(ends) - min(ends) < 0.06 and 0.3 < ends[0] < 0.8


# --- what it sees ----------------------------------------------------------------------------------------------------
POSES = [BASE, C.Pose(0.24, BASE.pitch - 0.05, 0.07), C.Pose(-0.2, BASE.pitch + 0.05, -0.07), F.OVER, F.OVER_NAV, C.Pose(0.6, F.OVER.pitch, 0.0),
         C.mix(BASE, F.OVER, 0.5)]


@pytest.mark.parametrize("pose", POSES)
def test_our_rear_bumper_is_always_on_its_row(pose):
  eye = R.Sight(pose, 400.0)
  assert eye.project(R.REAR_M, 0.0) == pytest.approx([R.CENTER_X, 400.0], abs=1e-6)
  assert eye.project(eye.near, 0.0)[1] > R.PANEL_H and np.all(np.diff(eye.grid) > 0.0)
  x = np.array([0.0, 5.0, 50.0])
  assert np.allclose(eye.ahead(eye.deep(x)), x)
  # the models are projected as the ground is, and the depth buffer has what is nearer in front
  m = np.array(eye.matrix(12.0, 3.0, 0.6, 0.8, 0.9)).reshape(4, 4)
  out = m @ np.array([1.0, 1.5, 2.0, 1.0])                                   # right, up, ahead of a car that points to the right
  place = 12.0 + 0.9 * (2.0 * 0.8 - 1.0 * 0.6), 3.0 + 0.9 * (2.0 * 0.6 + 1.0 * 0.8), 0.9 * 1.5
  assert out[:2] / out[3] == pytest.approx(eye.project(*place), abs=1e-6)
  back = m @ np.array([1.0, 1.5, 4.0, 1.0])
  assert back[2] / back[3] < out[2] / out[3] <= 0.0


def test_from_behind_the_horizon_is_where_it_should_be_and_the_axis_as_far_down_as_an_fsd_screens():
  for bumper, horizon in ((F.BUMPER_Y[0], F.HORIZON_Y[0]), (F.BUMPER_Y[1], F.HORIZON_Y[1])):
    eye = R.Sight(C.Pose(0.0, R.pitch_for(bumper, horizon), 0.0), bumper)
    assert eye.project(1e7, 0.0)[1] == pytest.approx(horizon, abs=0.01)
    assert math.degrees(math.asin(-eye.axis[2])) == pytest.approx(23.0)
  assert 30.0 < math.degrees(BASE.pitch) < 35.0


def car_box(eye):
  """Our car's (left, right, top, bottom) on the panel."""
  points = np.concatenate([part.points for part in EGO.read(EGO.MESHES["traverse"]).parts]) * R.EGO_SCALE
  p = eye.project(R.EGO_MIDDLE_M + points[:, 2], points[:, 0], points[:, 1])
  return p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max()


def test_our_car_is_large_enough():
  left, right, *_ = car_box(R.Sight(BASE, F.BUMPER_Y[0]))
  assert 115.0 < right - left < 150.0
  left, right, *_ = car_box(R.Sight(replace(BASE, ln=math.log(C.ZOOM_MAX)), F.BUMPER_Y[0]))
  assert right - left > 85.0
  _left, _right, top, bottom = car_box(R.Sight(F.OVER, F.BUMPER_Y[0]))
  assert 165.0 < bottom - top < 210.0 and bottom < R.PANEL_H


def test_a_junction_ahead_of_us_at_a_stop_is_seen_from_further_away():
  for over, bumper in ((F.OVER, F.BUMPER_Y[0]), (F.OVER_NAV, F.BUMPER_Y[1])):
    ln = R.to_see(over, bumper, 25.0, 100.0)
    assert R.Sight(replace(over, ln=ln), bumper).project(25.0, 0.0)[1] == pytest.approx(100.0, abs=1e-6)
  ends = []
  for see in (-math.inf, 0.2, 5.0):
    view = C.AutoView()
    for i in range(400):
      view.update(i * 0.05, 0.0, see_ln=see)
    ends.append(view.pose(BASE, F.OVER).ln - F.OVER.ln)
    now = 20.0
    for i in range(400):
      view.update(now + i * 0.05, 50.0, see_ln=see)
    assert view.pose(BASE, F.OVER).ln == pytest.approx(math.log(C.drive_zoom(50.0, C.ROAD_WIDTH_M)), abs=0.01)     # only then
  assert ends == pytest.approx([0.0, 0.2, -math.log(0.62)], abs=0.01)


def test_the_width_is_the_messages_or_the_models():
  from types import SimpleNamespace as NS
  x = np.linspace(-10.0, 60.0, 29)
  sides = np.stack([np.full(29, -6.0), np.full(29, 5.0)])
  seen = dict(known=1.0, kerb_told=[True, True], q=np.stack([x, np.zeros(29)], axis=1), beside_now=lambda: sides)
  marks = told(lines=ROAD, count=4, index=2)
  assert F.road_width(NS(message=marks, amount=1.0, **seen)) == 14.0
  assert F.road_width(NS(message=marks, amount=0.0, **seen)) == F.road_width(NS(message=None, amount=0.0, **seen)) == 11.0
  assert F.road_width(NS(message=None, amount=0.0, **seen | {"kerb_told": [False, True]})) is None


# each car's length, its width with the mirrors, its height with the aerial (m) and the lamps that light up
CARS = {"traverse": (5.23, 2.25, 1.85, {0, 1, 2, EGO.HEAD}), "bolt": (4.31, 2.0, 1.66, {0, 1, 2, 3, 4, EGO.HEAD}),
        "elantra": (4.57, 2.05, 1.46, {0, 1, 2, 3, 4, 5, 6, EGO.HEAD})}


@pytest.mark.parametrize("name", CARS)
def test_our_car_file_is_read_and_lit(name):
  model = EGO.read(EGO.MESHES[name])
  points = np.concatenate([part.points for part in model.parts])
  length, width, height, lamps = CARS[name]
  assert np.ptp(points, axis=0) == pytest.approx([width, height, length], abs=0.12)
  assert model.parts[0].lamp is None and {part.lamp for part in model.parts[1:]} - {None} == lamps
  assert model.skin.name == f"ego_{name}_skin.jpg"
  for part in model.parts:                        # left is left, and all but the headlamps are at its back
    if part.lamp in (5, 6):                       # but amber turn signals: at both ends, and on the mirror
      side, ahead = part.points[np.unique(part.faces)][:, [0, 2]].T
      assert np.all(side < -0.4 if part.lamp == 5 else side > 0.4) and ahead.min() < -1.8 and ahead.max() > 1.8 and np.any(np.abs(ahead) < 1.0)
    elif part.lamp is not None:
      middle = part.points[np.unique(part.faces)].mean(axis=0)
      assert (middle[2] > 1.5) == (part.lamp == EGO.HEAD) and {0: middle[0] < -0.4, 2: middle[0] > 0.4}.get(part.lamp, abs(middle[0]) < 0.15)
  assert (model.skin is None) == (model.glow is None) == (model.parts[0].places is None)
  for part in model.parts:
    if model.skin is not None:
      assert model.skin.is_file() and model.glow.is_file()
      assert part.places.shape == (len(part.points), 2) and 0.0 <= part.places.min() <= part.places.max() <= 1.0
      continue
    paint = EGO.shade(part, np.array([0.0, 4.0, -8.0]))
    assert paint.dtype == np.uint8 and paint.shape == (len(part.points), 4)


def mesh(path, pictures):
  """A car of one triangle with a brake lamp, as an older file (a colour for each part) or as one with pictures."""
  import json
  corners = np.array([[1000, 900, 0, 0], [1000, -900, 0, 0], [-1000, 0, 1500, 0]], "<i2")            # ahead, left, up, mm
  arrays = {"pos": corners.tobytes(), "nrm": np.array([[0, 0, 127, 0]] * 3, np.int8).tobytes(), "idx": np.array([0, 1, 2], "<u2").tobytes() + b"\0\0",
            "light": b"\xff\xff\xff\0", "uv": np.array([[0, 0], [65535, 0], [0, 65535]], "<u2").tobytes(), "shine": b"\0\x80\xff\0"}
  at, data = {}, b""
  for name, held in arrays.items():
    at[name], data = len(data), data + held
  part = dict(vertices=3, triangles=1, color=[1.0, 0.5, 0.0], gloss=0.5, **at)
  head = dict(unit=0.001, parts=[part | {"lamp": None}, part | {"lamp": "brake"}, *([part | {"lamp": "head"}] if pictures else [])])
  if pictures:
    head |= {"skin": "a/../skin.png", "glow": "glow.png"}
  head = json.dumps(head).encode()
  path.write_bytes(b"HLM1" + np.array(len(head), "<u4").tobytes() + head + data)
  return EGO.read(path)


def test_a_file_with_pictures_and_an_older_one(tmp_path):
  old = mesh(tmp_path / "old.bin", False)
  assert old.skin is None is old.glow and [part.lamp for part in old.parts] == [None, 1] and old.parts[0].places is None
  assert np.allclose(old.parts[0].points, [[-0.9, 0.0, 1.0], [0.9, 0.0, 1.0], [0.0, 1.5, -1.0]])      # right, up, ahead
  dark, lit = (EGO.shade(old.parts[1], np.array([0.0, 4.0, -8.0]), level) for level in (0.0, 1.0))
  assert np.all(lit[:, 0] >= dark[:, 0]) and lit[:, 0].min() == 255 and np.all(dark[:, 3] == 255)
  new = mesh(tmp_path / "new.bin", True)
  assert (new.skin, new.glow) == (tmp_path / "skin.png", tmp_path / "glow.png")                    # beside it, wherever it says they are
  assert [part.lamp for part in new.parts] == [None, 1, EGO.HEAD] and new.parts[0].places.tolist() == [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]
  assert new.parts[0].gloss.tolist() == pytest.approx([0.0, 128 / 255, 1.0])
  (tmp_path / "bad.bin").write_bytes(b"nothing of the kind")
  with pytest.raises(ValueError):
    EGO.read(tmp_path / "bad.bin")


@pytest.mark.parametrize("name", CARS)
def test_the_wheels_turn_as_far_as_we_drive(name):
  model = EGO.read(EGO.MESHES[name])
  wheels = [part for part in model.parts if part.hub is not None]
  assert [part.steers for part in wheels] == [True, True, False] and all(part.lamp is None for part in wheels) and len(model.quick) == 3
  rolling, front = EGO.Rolling(), wheels[0]
  top = front.hub + [0.0, front.radius, 0.0]
  at = lambda part, point, steering=0.0: (rolling.matrix(part, steering) @ [*point, 1.0])[:3]       # noqa: E731
  assert at(front, top) == pytest.approx(top)
  rolling.step(2.0, 0.05, front.radius)                              # 10 cm
  assert rolling.angle * front.radius == pytest.approx(0.1) and rolling.blur == 0.0
  assert at(front, top)[2] > top[2] + 0.09 and at(front, front.hub) == pytest.approx(front.hub)      # its top goes ahead
  rolling.step(-2.0, 0.05, front.radius)
  assert rolling.angle == pytest.approx(0.0, abs=1e-9)
  # the wheel turned to the left takes only the front wheels there, no further than they can
  nose = front.hub + [0.0, 0.0, front.radius]
  assert at(front, nose, 160.0)[0] < nose[0] - 0.05 and at(front, nose, 5000.0) == pytest.approx(at(front, nose, 700.0))
  assert at(wheels[2], nose, 160.0) == pytest.approx(nose)
  # fast they are a blur, and never seem to turn back
  for speed in (3.0, 5.0, 30.0):
    before = rolling.angle
    rolling.step(speed, 0.05, front.radius)
    assert 0.0 < (rolling.angle - before) % (2.0 * math.pi) < EGO.ROLL_MOST + 1e-9
  assert rolling.blur == 1.0


# --- how it looks ----------------------------------------------------------------------------------------------------
def test_a_picture_that_cannot_be_loaded_leaves_none_behind(monkeypatch):
  held = []
  def picture(path):
    if path == "glow":
      raise RuntimeError("no texture")
    held.append(path)
    return path
  monkeypatch.setattr(F, "picture", picture)
  monkeypatch.setattr(F.rl, "unload_texture", held.remove)
  with pytest.raises(RuntimeError):
    F.SkinnedEgo(SimpleNamespace(parts=(), skin="skin", glow="glow", quick=None))
  assert held == []


def test_mode_3_keeps_its_own_look():
  assert R.PANEL.look is R.CUSTOM is not R.Sight.look
  look = R.CUSTOM
  assert (look.line_m, look.dash_line_m, look.dash_m, look.dash_period_m, look.path_half_m) == (0.11, 0.11, 3.0, 8.0, 0.86)
  assert look.paint is R.PAINT and look.thin == 1.0 and look.aside is None is look.band_px


def test_lines_are_as_wide_to_our_car_as_on_an_fsd_screen():
  look, wide = R.FFSD, 2.0 * R.EGO_SCALE
  assert look.line_m / wide == pytest.approx(0.06, abs=0.006) and look.dash_line_m / wide == pytest.approx(0.10, abs=0.006)
  eye, x = R.Sight(BASE, F.BUMPER_Y[0]), np.linspace(0.0, 4.0, 9)
  for width in (look.line_m, look.dash_line_m):
    row = strand(eye, x, np.zeros(9), width)
    assert (row[1] - row[0]) / float(eye.metre(2.0)) == pytest.approx(width, rel=0.12)
  soft = strand(eye, x, np.zeros(9), look.line_m, blur=0.4)                    # moving sideways it gets soft, and stays where it is
  assert soft[1] - soft[0] > 2.0 * (row[1] - row[0]) and soft.mean() == pytest.approx(R.CENTER_X, abs=0.1)


def strand(eye, x, y, width, blur=0.0):
  """Where a line is half as bright as in its middle, to the left and to the right, px."""
  p = np.stack([x, y], axis=1)
  rows = SC.Rows([len(x)])
  points, colors = SC.strands(eye, rows, p, rows.across(p), width, np.array([214, 202, 186]), np.ones(len(x)), blur, 0.6)
  row, seen = points[4, :, 0], colors[4, :, 3]
  half = seen.max() / 2.0
  return np.array([np.interp(half, seen[:2], row[:2]), np.interp(-half, -seen[2:], row[2:])])


@pytest.mark.parametrize("kph", [0.0, 60.0, 100.0])
def test_dashes_swell_and_go_as_on_a_film(kph):
  """However fast we go there is as much paint on the road, and it is where the dashes are."""
  look = R.FFSD
  s = np.linspace(0.0, 10.0 * look.dash_period_m, 6401)
  blur = np.full(len(s), float(SC.dash_blur(kph / 3.6, 0.0)))
  share = SC.dash_share(s, blur, look.dash_m, look.dash_period_m)
  assert share.min() >= 0.0 and share.max() == pytest.approx(1.0) and share[:-1].mean() == pytest.approx(look.dash_m / look.dash_period_m, abs=0.002)
  assert share[(s % look.dash_period_m) == look.dash_m * 0.5].min() == pytest.approx(1.0)
  assert np.interp([look.dash_period_m, look.dash_period_m + look.dash_m], s, share) == pytest.approx([0.5, 0.5], abs=0.01)
  assert np.abs(np.diff(share)).max() / (s[1] - s[0]) == pytest.approx(2.0 / blur[0], rel=0.02)
  assert SC.STILL_M <= blur[0] <= SC.BLUR_MAX_M and SC.dash_blur(-20.0, 0.0) == SC.dash_blur(20.0, 0.0)
  far = SC.dash_share(s, np.full(len(s), 40.0), look.dash_m, look.dash_period_m)      # no longer dashes but a faint line
  assert np.ptp(far) < 0.1 and far.mean() == pytest.approx(look.dash_m / look.dash_period_m, abs=0.01)


def test_lines_get_dark_far_ahead_and_far_beside():
  eye = R.Sight(BASE, F.BUMPER_Y[0])
  assert np.all(eye.far_fade([-5.0, 10.0, 40.0]) == 1.0) and eye.far_fade(80.0) < 0.6 and eye.far_fade(R.FAR_M) == 0.0
  assert R.aside(eye, np.array([0.0, -9.0, 13.5, 18.0, -30.0])).tolist() == pytest.approx([1.0, 1.0, 0.75, 0.5, 0.5])


def test_the_roads_end_is_a_thin_line_with_little_beside_it():
  eye = R.Sight(BASE, F.BUMPER_Y[0])
  middle = R.Middle(np.array([[float(x), 0.0] for x in range(-10, 101, 5)]))
  (points, band), (_line, paint) = R.kerbs(eye, middle, eye.grid[None], np.full((1, R.ROWS), 4.0), np.array([1.0]), np.ones((1, R.ROWS)))
  before = R.kerbs(R.PANEL, middle, R.GRID[None], np.full((1, R.ROWS), 4.0), np.array([1.0]), np.ones((1, R.ROWS)))[0][1]
  assert band[..., 3].max() <= 0.41 * before[..., 3].max() and max(R.FFSD.band_across) <= 0.9
  assert 100.0 < paint[..., 3].max() and np.all(paint[..., :3] < 80.0)
  far = eye.grid > 60.0
  assert band[0][far][..., 3].max() < 0.2 * band[..., 3].max()                  # the band is gone before the line


# --- drawn -----------------------------------------------------------------------------------------------------------
NAV = HudRouteGuidance(130, 2, "국제대로", 38900, 2820, "navdy", turn_type=13)
SONG = PhoneMediaInfo(title="아주 길어서 흘러가는 노래 제목 하나", artist="가수", is_playing=False, position_ms=61000, duration_ms=213000,
                      received_at_ms=1)
SIDES = slice(0, int(R.SIGHT_LEFT - F.FIELD_EDGE)), slice(int(R.SIGHT_RIGHT + F.FIELD_EDGE), 1920)


@RENDER
@pytest.mark.parametrize("changes", [
  dict(speed_kph=50.0, display_speed_kph=50.0), dict(speed_kph=0.0, display_speed_kph=0.0), dict(speed_kph=100.0, display_speed_kph=100.0, route_guidance=NAV),
  dict(speed_kph=0.0, display_speed_kph=0.0, route_guidance=NAV, phone_media=SONG),
  dict(speed_kph=30.0, phone_media=SONG, left_blindspot=True, left_signal=True),
  dict(speed_kph=30.0, safety_sign_type=1, safety_sign_distance_m=300, safety_sign_limit_kph=50)], ids=["drive", "stop", "nav", "all", "bsm", "sign"])
def test_beside_the_middle_field_it_is_layout_3(screen, changes):  # noqa: F811
  pictures = []
  for ffsd in (False, True):
    renderer, draw = screen()
    renderer.set_ffsd_mode(ffsd)
    pictures.append(draw(lambda now: crossing(now, **changes), 60))
  for field in SIDES:
    assert np.array_equal(pictures[0][:, field], pictures[1][:, field])
  assert np.abs(pictures[0] - pictures[1])[:, 700:1220].max() > 100                      # and in it another picture


@RENDER
def test_the_sport_screen_is_layout_3s(screen):  # noqa: F811
  """It takes the driving layout's place, road and all."""
  def launch(now):
    state = crossing(now, gear_text="D", speed_kph=0.0, display_speed_kph=0.0, vehicle_info=HudVehicleInfo(engine_rpm=2000.0))
    return replace(state, launch=HudLaunchInput(now, 0.0, True, True, True, 1.0))
  pictures = []
  for ffsd in (False, True):
    renderer, draw = screen()
    renderer.set_ffsd_mode(ffsd)
    pictures.append(draw(launch, 60))
  assert np.array_equal(*pictures)


@RENDER
def test_from_one_mode_to_another_while_the_panel_runs(screen):  # noqa: F811
  """Each of them draws its own road at once, and in the end the same as one that was there from the beginning."""
  modes = {3: (3, False, False), 5: (3, False, True), 2: (2, False, False), 4: (3, True, False)}
  def change(renderer, mode):
    layout, camera, ffsd = modes[mode]                                                    # in the order that main has
    if layout != renderer.display_layout:
      renderer.set_display_layout(layout)
    if camera != renderer.ar_mode:
      renderer.set_ar_mode(camera)
    renderer.set_ffsd_mode(ffsd)
  own = {}
  for mode in (3, 5):
    renderer, draw = screen()
    change(renderer, mode)
    own[mode] = draw(crossing, 80)
  for order in ((5, 3, 5, 3), (3, 5, 3, 5), (5, 4, 3, 2, 5, 3)):
    renderer, draw = screen()
    for mode in order:
      change(renderer, mode)
      draw(crossing, 2)                                                                   # draw says when a road could not be drawn
      got = draw(crossing, 78)
      if mode in own:
        assert np.abs(got - own[mode]).max() <= 2, (order, mode)


@RENDER
def test_the_light_stays_as_it_is_from_one_mode_to_another(screen):  # noqa: F811
  """While we stand the camera goes on seeing green, and the navigation told of a red one after that: it is still red when layout 3's road
  comes back. The other modes have no light on their road."""
  for order in ((3, 5, 3), (3, 4, 3)):
    renderer, draw = screen()
    shown, light = [], renderer._road_light
    renderer._road_light = lambda *a, light=light, shown=shown: shown.append(next(one for one in a if isinstance(one, M.SignalView))) or light(*a)
    start = [None]
    def crossing_red(now, start=start):
      start[0] = start[0] or now
      told_at = start[0] + 0.9
      red = HudTrafficSignal("red", 15, told_at + int(now - told_at)) if now >= told_at else None
      return road(speed_kph=0.0, road_signal=(2, 2), nav_signal=red and replace(red, seconds=15 - int(now - told_at)))
    for k, mode in enumerate(order):
      renderer.set_ar_mode(mode == 4)
      renderer.set_ffsd_mode(mode == 5)
      if mode != 4:
        draw(crossing_red, 30 if k == 0 else 10)                          # 1.5 s, 0.5 s
      if mode == 3:
        assert shown[-1].lamps == (1.0, 0.0, 0.0) and shown[-1].seconds in (13, 14, 15), (order, k)


@RENDER
def test_a_road_that_failed_in_one_mode_is_tried_at_once_in_the_other(screen, capsys):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  draw(crossing, 3)
  renderer._ffsd_things = lambda *_a: 1 / 0
  with pytest.raises(AssertionError):
    draw(crossing)
  assert "Custom cluster road failed" in capsys.readouterr().out
  renderer.set_ffsd_mode(False)
  draw(crossing, 3)


@RENDER
def test_a_stop_and_an_arrow_under_our_car(screen):  # noqa: F811
  """From above with our car on it an arrow of our lane goes before we drive over it; layout 3 keeps it."""
  def arrow(now):
    eof = math.floor(now * 10.0) / 10.0
    return road(speed_kph=0.0, road_marks=told(eof, marks=[mark(1, "arrow", box(2.5, 7.0, -0.3, 0.3)), mark(2, "arrow", box(2.5, 7.0, 3.2, 3.8))],
                                               lines=ROAD), cruise_display_state="engaged", model_path=())
  left = {}
  for ffsd in (False, True):
    renderer, draw = screen()
    renderer.set_ffsd_mode(ffsd)
    draw(arrow, 60)
    left[ffsd] = renderer._ffsd_held.ground.paint.left.tolist() if ffsd else renderer._road_marks.paint.shown.tolist()
  assert left[False] == pytest.approx([1.0, 1.0]) and left[True] == pytest.approx([0.0, 1.0])


@RENDER
def test_the_ground_is_as_dark_as_beside_the_road_and_the_lamps_shine_only_when_on(screen):  # noqa: F811
  from cluster_layout3 import BG
  bare = dict(lanes=(), left_road_edge_points=(), right_road_edge_points=(), speed_kph=50.0)
  pictures = {}
  for lamps in (0, 2, 3):
    renderer, draw = screen()
    renderer.set_ffsd_mode(True)
    renderer._l2_exterior_lamps = lambda state, lamps=lamps: lamps
    pictures[lamps] = draw(road(**bare), 30)
  eye = renderer._ffsd_eye(road(**bare), renderer._road_l3_view, renderer._ffsd_now())
  px, py = eye.project(9.0, 3.5)
  assert np.abs(pictures[0][int(py), int(px)] - np.array(BG[:3])).max() <= 3
  seen = lambda lamps, x, y: int(pictures[lamps][tuple(int(v) for v in eye.project(x, y))[::-1]].min())     # noqa: E731
  assert seen(0, 8.0, -2.4) < 12 and seen(2, 8.0, -2.4) > 25 and seen(3, 8.0, -2.4) > seen(2, 8.0, -2.4) + 15      # on the road beside our way
  assert seen(3, 18.0, -4.0) > seen(2, 18.0, -4.0) + 20 and seen(2, 30.0, -4.0) < 20       # the high beam goes further


@RENDER
@pytest.mark.parametrize("car", ["traverse", "bolt", "elantra"])
def test_our_lamps_light_up_as_they_are_and_nothing_glows_around_them(car, screen):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  near = slice(700, 1220)                         # further to the side there are the next lanes' dashes, which go by
  shown = lambda lamps, brake: draw(road(speed_kph=50.0, model_path=(), ego_model=car, exterior_lamps=lamps,  # noqa: E731
                                         brake_lights=brake), 20)[:, near].astype(int)
  dark, tail, stop = shown(0, False), shown(1, False), shown(1, True)
  red = lambda picture: np.argwhere((picture[..., 0] - dark[..., 0]) > 60)     # noqa: E731
  redness = lambda picture: np.clip(picture[..., 0] - picture[..., 1:].max(axis=-1), 0, None).sum()     # noqa: E731
  driving, braking = red(tail), red(stop)
  assert len(driving) > 60 and len(braking) > len(driving) and redness(stop) > redness(tail) + 2000
  eye = renderer._ffsd_eye(road(speed_kph=50.0), renderer._road_l3_view, renderer._ffsd_now())
  under = slice(int(eye.bumper) + 12, None)       # the road behind it stays as it is
  assert np.abs(stop[under] - dark[under]).max() <= 2


def test_the_glow_of_the_headlamps_tells_the_running_lights_from_the_beams():
  image = pytest.importorskip("PIL.Image")
  for path in EGO.MESHES.values():
    model = EGO.read(path)
    glow = np.asarray(image.open(model.glow).convert("RGB")).astype(float) / 255.0
    high, wide = glow.shape[:2]
    within = np.array([(i, j, 6 - i - j) for i in range(7) for j in range(7 - i)]) / 6.0       # all over each of its faces
    x, y = np.concatenate([(within @ part.places[part.faces.reshape(-1, 3)]).reshape(-1, 2) for part in model.parts if part.lamp == EGO.HEAD]).T
    on = glow[(y * (high - 1)).astype(int), (x * (wide - 1)).astype(int)]
    day, low, beam = on.T
    assert min(day.max(), low.max(), beam.max()) > 0.6 and (low > day + 0.2).any() and (day > low + 0.5).any() and (beam > low + 0.2).any()
  assert [sum(light) for light in F.FRONT_LIGHT] == sorted(sum(light) for light in F.FRONT_LIGHT) and not any(F.FRONT_LIGHT[0])


@RENDER
def test_our_white_car_is_white_without_blotches(screen):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  got = draw(road(speed_kph=50.0, model_path=(), ego_model="traverse"), 30)
  eye = renderer._ffsd_eye(road(speed_kph=50.0), renderer._road_l3_view, renderer._ffsd_now())
  left, right, top, bottom = (int(v) for v in car_box(eye))
  car = got[top:bottom, left:right]
  white = car[(car.min(axis=2) > 110) & (np.ptp(car, axis=2) < 22)]
  assert len(white) > 0.35 * car.shape[0] * car.shape[1] and 160 < np.median(white) < 240 and np.percentile(white, 95) > 185


@RENDER
def test_another_car_and_a_missing_file_are_clay(screen, monkeypatch, capsys):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  clay = draw(lambda now: crossing(now, ego_model="another"), 20)
  assert vars(renderer)["_ffsd_car"] is None and not capsys.readouterr().out.count("unavailable")
  monkeypatch.setitem(EGO.MESHES, "traverse", Path("/nowhere/at/all.bin"))
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  got = draw(lambda now: crossing(now, ego_model="traverse"), 20)
  assert np.abs(got - clay).max() <= 1 and capsys.readouterr().out.count("our car's model is unavailable") == 1


@RENDER
def test_a_bolt_is_a_bolt_with_its_own_lamps(screen):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  still = dict(speed_kph=50.0, model_path=())
  traverse = draw(road(**still, ego_model="traverse"), 20)
  first = renderer._ffsd_car
  dark = draw(road(**still, ego_model="bolt", exterior_lamps=0, brake_lights=False), 20)
  assert renderer._ffsd_car is not first and np.abs(dark.astype(int) - traverse).max() > 60      # as soon as it is known which car it is
  held = renderer._ffsd_car
  red = lambda state: np.argwhere((draw(state, 20)[..., 0].astype(int) - dark[..., 0]) > 60)     # noqa: E731
  tail, stop = red(road(**still, ego_model="bolt", exterior_lamps=1, brake_lights=False)), red(road(**still, ego_model="bolt", exterior_lamps=0, brake_lights=True))
  assert renderer._ffsd_car is held and len(tail) > 20 and len(stop) > 10
  low = stop[stop[:, 0] > tail[:, 0].max()]       # it brakes with the lamps below those it drives with, and the one above its window
  assert len(low) > 6 and np.ptp(low[:, 1]) > 80 and (stop[:, 0] < tail[:, 0].min()).any()


@RENDER
def test_an_elantra_turns_in_amber_and_goes_on_braking(screen):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  still = {"speed_kph": 50.0, "model_path": (), "ego_model": "elantra", "exterior_lamps": 1}

  def lit(**lamps):
    """How much amber and red there is at its left and right lamps while its turn signal is on. The eye moves with the signal: not at the same place."""
    draw(road(**still, **lamps), 20)
    near = max((draw(road(**still, **lamps), 1)[250:, 820:1100].astype(int) for _ in range(20)), key=lambda picture: int(picture[..., 1].sum()))
    r, g, b = near[..., 0], near[..., 1], near[..., 2]
    amber, red = (r > 220) & (g > 120) & (g - b > 60), (r > 220) & (g < 160) & (g - b < 60) & (r - g > 90)
    return [int(on[:, side].sum()) for on in (amber, red) for side in (slice(0, 120), slice(160, None))]
  driving, braking = lit(brake_lights=False), lit(brake_lights=True)
  left = lit(brake_lights=True, left_signal=True, right_signal=False)
  right = lit(brake_lights=True, left_signal=False, right_signal=True)
  both = lit(brake_lights=True, hazard_lights=True)
  assert driving[:2] == braking[:2] == [0, 0] and min(braking[2:]) > 20
  assert left[0] > 10 and left[1] == 0 and right[1] > 10 and right[0] == 0 and min(both[:2]) > 10
  for lamps in (left, right, both):
    assert min(lamps[2:]) > 0.75 * min(braking[2:])


@RENDER
def test_without_a_jetson_it_is_the_models_road(screen):  # noqa: F811
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  got = draw(road(speed_kph=50.0, cruise_display_state="engaged"), 30)
  eye = renderer._ffsd_eye(road(speed_kph=50.0), renderer._road_l3_view, renderer._ffsd_now())
  px, py = eye.project(6.0, -1.75)
  assert got[int(py), int(px) - 3:int(px) + 4].max() > 150


@RENDER
def test_a_junction_before_us_is_seen_whole(screen):  # noqa: F811
  def stop(now, **more):
    eof = math.floor(now * 10.0) / 10.0
    return road(speed_kph=0.0, road_marks=told(eof, center=middle(), lines=ROAD, **more))
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  draw(stop, 80)
  near = renderer._ffsd_eye(stop(0.0), renderer._road_l3_view, renderer._ffsd_now())
  draw(lambda now: stop(now, **CROSS), 200)
  far = renderer._ffsd_eye(stop(0.0), renderer._road_l3_view, renderer._ffsd_now())
  assert near.project(31.0, 0.0)[1] < -20.0 < 0.0 < far.project(31.0, 0.0)[1]
  assert float(far.metre(R.REAR_M)) == pytest.approx(0.62 * float(near.metre(R.REAR_M)), rel=0.03)


@RENDER
def test_nothing_on_the_road_is_cut_off_at_the_sides_of_the_field(screen):  # noqa: F811
  """Cars that are half beside it, on both sides of us."""
  renderer, draw = screen()
  renderer.set_ffsd_mode(True)
  state = road(speed_kph=54.0, display_speed_kph=54.0, route_guidance=NAV)
  draw(lambda now: replace(state), 30)
  cars = [Seen(i, 0.0, y, 0.0, 1.0, (("car", 1.0),), 1.0, 0.0, False, 0.0) for i, y in enumerate((7.4, -7.4))]
  renderer._ffsd_held.traffic.update = lambda *_words: cars
  picture = draw(lambda now: replace(state), 2)
  bright = np.abs(picture[90:400] - np.array(L3.BG[:3])).max(axis=(0, 2))
  for edge, inwards in ((int(R.SIGHT_LEFT), 1), (int(R.SIGHT_RIGHT) - 1, -1)):
    assert bright[edge] <= 2 and bright[edge + 20 * inwards] <= 20 and bright[edge + 150 * inwards:edge + 220 * inwards:inwards].max() > 100
    assert R.SIGHT_LEFT > L3.LEFT_X + L3.LEFT_W + 10.0 and R.SIGHT_RIGHT < L3.TURN_X - 10.0        # and it leaves alone what is beside it
