"""The FFSD cluster's road (ClusterHudDisplayMode 5) frame by frame: what the comma's messages do to it, sound ones and others."""
import math
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CARROT_DIR / "cluster"), str(CARROT_DIR / "cluster/tests"), str(Path(__file__).resolve().parent)]

import cluster_ffsd_cars as CARS
import cluster_ffsd_camera as C
import cluster_ffsd_draw as F
import cluster_ffsd_road as RD
import cluster_ffsd_scene as SC
import cluster_ffsd_world as W
import cluster_layout2 as L2
import cluster_road as R
import cluster_roadmarks as M
from cluster_models import CameraObject, DetectedVehicle, HudTrafficSignal, ModelPathPoint, RadarPoint
from test_cluster_road import WIDTH, box, mark, message, pocket, road, steady_pocket
from test_cluster_road import line as said_line

BLANK = road(lanes=(), model_path=())
EYE = R.Sight(C.Pose(0.0, R.pitch_for(F.BUMPER_Y[0], F.HORIZON_Y[0]), 0.0), F.BUMPER_Y[0])
X = np.linspace(0.0, 150.0, 33)
NAN = float("nan")


def line(y=0.0, x=X, bend=0.0):
  return NS(x=x.tolist(), y=(y + bend * x * x).tolist())


def model(lead=None, bend=0.0, probs=(0.0, 0.95, 0.95, 0.0), sides=(-6.0, 6.0), stds=(0.2, 0.2), offs=(-5.1, -1.7, 1.7, 5.1), **changes):
  leads = [NS(prob=lead[1], x=[lead[0]] * 6, y=[0.0] * 6, v=[lead[2]] * 6)] if lead else []
  return NS(**dict(position=line(bend=bend), laneLines=[line(y, bend=bend) for y in offs], laneLineProbs=list(probs),
                   roadEdges=[line(y, bend=bend) for y in sides], roadEdgeStds=list(stds), leadsV3=leads) | changes)


class Drive:
  """A comma that sends its messages, and the picture. what: the services that send nothing are left out."""

  def __init__(self, speed=10.0, turn=0.0, clock=0.0):
    self.now, self.eof, self.speed, self.turn, self.clock = 100.0, 0.0, speed, turn, clock
    self.reader, self.scene = W.Reader(), SC.Scene()
    self.data, self.stamps, self.marks, self.sent = {}, {}, None, {}
    self.frame = 0
    self.x = 0.0                                                     # how far we have driven

  def send(self, name, data, t=None):
    self.data[name], self.stamps[name] = data, round((self.now + self.clock if t is None else t) * 1e9)

  def run(self, seconds, fps=20, state=None, **messages):
    """messages: a service and what it says, called with the time, or None for one that is silent. -> the frames' scenes' values"""
    out = []
    say = {"carState": lambda t: NS(vEgo=self.speed, aEgo=0.0, gearShifter="drive"),
           "livePose": lambda t: NS(angularVelocityDevice=NS(valid=True, z=-self.turn)), "modelV2": lambda t: model(), "marks": None} | messages
    every = {"carState": 2, "livePose": 1, "cameraOdometry": 1, "modelV2": 1, "marks": 2, "radarState": 1, "liveTracks": 1}
    for _ in range(round(seconds * fps)):
      self.now += 1.0 / fps
      self.x += self.speed / fps
      self.frame += 1
      at = self.now + self.clock
      for name, words in say.items():
        if words is None or self.frame % every[name]:
          continue
        if name == "marks":
          self.marks = M.read_message(words(at) | {"timestampEof": round((at - 0.1) * 1e9)}, self.now, 0.1, self.now)
          continue
        data = words(at)
        if name == "modelV2":
          data.timestampEof = round((at - 0.06) * 1e9)
        self.send(name, data)
      dead = {name for name in self.stamps if at - self.stamps[name] * 1e-9 > 1.0}
      told = self.reader.read(lambda name, dead=dead: None if name in dead else self.data.get(name), lambda name: self.stamps.get(name, 0), self.now)
      shown = replace(BLANK, ffsd=told, road_marks=self.marks, **(state(at) if callable(state) else state or {}))
      self.scene.update(shown, self.now)
      surfaces = [*SC.road_lines(self.scene, EYE), SC.marks(self.scene, EYE), SC.route(self.scene, EYE, 1.0)]
      for surface in surfaces:
        if surface is not None:
          assert np.isfinite(surface[0]).all() and np.isfinite(surface[1]).all()
      out.append((self.scene.motion.speed, self.scene.motion.pose, [(car.x, car.y, car.alpha) for car in self.scene.cars]))
    return out


def sound(thing, seen=None, depth=0):
  """Whether there is no nan and nothing endless anywhere in it but where it means that something has never been."""
  seen = set() if seen is None else seen
  if id(thing) in seen or depth > 12:
    return True
  seen.add(id(thing))
  if isinstance(thing, float):
    return not math.isnan(thing)
  if isinstance(thing, np.ndarray):
    return thing.dtype.kind != "f" or bool(np.isfinite(thing).all())
  if isinstance(thing, dict):
    return all(sound(v, seen, depth + 1) for v in thing.values())
  if isinstance(thing, (list, tuple, set)):
    return all(sound(v, seen, depth + 1) for v in thing)
  names = [*getattr(thing, "__dict__", {}), *(n for c in type(thing).__mro__ for n in getattr(c, "__slots__", ()))]
  return all(sound(getattr(thing, n, None), seen, depth + 1) for n in names) if type(thing).__module__.startswith("cluster_") else True


# --- one bad word ----------------------------------------------------------------------------------------------------
def bad_line(change):
  def make(_t):
    told = model()
    change(told)
    return told
  return make


STEEP = np.array([0.0, 0.0, 0.0, 1.0, 5.0, 20.0, 35.0])


@pytest.mark.parametrize("bad", [
  dict(carState=lambda t: NS(vEgo=NAN, aEgo=0.0, gearShifter="drive")),
  dict(carState=lambda t: NS(vEgo=10.0, aEgo=NAN, gearShifter="drive")),
  dict(carState=lambda t: NS(vEgo=1e30, aEgo=-math.inf, gearShifter="drive")),
  dict(livePose=lambda t: NS(angularVelocityDevice=NS(valid=True, z=NAN))),
  dict(livePose=lambda t: NS(angularVelocityDevice=NS(valid=True, z=1e20))),
  dict(modelV2=lambda t: model(probs=(NAN, NAN, 0.9, NAN))),
  dict(modelV2=lambda t: model(stds=(NAN, 0.2))),
  dict(modelV2=lambda t: model(lead=(NAN, 0.98, 10.0))),
  dict(modelV2=bad_line(lambda m: m.position.y.__setitem__(4, NAN))),
  dict(modelV2=bad_line(lambda m: m.laneLines[1].y.__setitem__(4, NAN))),
  dict(modelV2=bad_line(lambda m: m.roadEdges[0].y.__setitem__(4, math.inf))),
  dict(modelV2=bad_line(lambda m: m.laneLines[2].y.__setitem__(4, 1e17))),
  dict(modelV2=bad_line(lambda m: m.laneLines[1].x.__setitem__(0, -1e12))),
  dict(modelV2=bad_line(lambda m: m.position.x.__setitem__(-1, 1e17))),
  dict(modelV2=bad_line(lambda m: setattr(m.position, "x", [0.0] * 33))),
  dict(modelV2=lambda t: model(laneLines=[line(y, np.linspace(0.0, 1e-6, 33)) for y in (-5.1, -1.7, 1.7, 5.1)])),
  dict(modelV2=lambda t: model(laneLines=[NS(x=np.arange(0.0, 35.0, 5.0).tolist(), y=(STEEP + y).tolist()) for y in (-5.1, -1.7, 1.7, 5.1)])),
  dict(marks=lambda t: message(center=[1.0, 0.0, 2.0, 1e17])),
  dict(marks=lambda t: message(center=[1.0, 0.0, 1.0 + 2.0 ** -20, 1.0, 50.0, 0.0])),
  dict(marks=lambda t: message(center=[0.0, -299.0, 0.06, 299.0, 50.0, -299.0])),
  dict(marks=lambda t: message(center=[-10.0, 0.0, 0.0, 0.0, 50.0, 0.0, 100.0, 0.0], leftEdge=[5.0, 5.0, NAN, 5.0], leftEdgeAlpha=[1.0] * 4)),
  dict(marks=lambda t: message(center=[-10.0, 0.0, 0.0, 0.0, 50.0, NAN, 100.0, 0.0])),
  dict(marks=lambda t: message(center=[-10.0, 0.0, 0.0, 0.0, 50.0, 0.0], gaps=[NAN, 20.0], roadEnd=NAN)),
  dict(marks=lambda t: message(speed=NAN)),
  dict(marks=lambda t: message(marks=[mark(1, "stopLine", box(9.0, 9.4, -1.7, NAN))])),
  dict(state=dict(radar_points=(RadarPoint("T1", 20.0, NAN, "liveTracks", relative_speed_mps=0.0),))),
  dict(state=dict(radar_points=(RadarPoint("T1", 20.0, 0.0, "liveTracks", relative_speed_mps=NAN),))),
  dict(state=dict(detected_vehicles=(DetectedVehicle("L1", 20.0, NAN, "radarState", relative_speed_mps=0.0),))),
], ids=str)
def test_one_bad_word_stops_nothing_and_does_not_stay(bad):
  """The whole panel hangs on this road: nothing in it may go on for ever, and what was wrong is gone with the next good word."""
  drive, good = Drive(), Drive()
  both = dict(liveTracks=lambda t: NS(), radarState=lambda t: NS())
  for one in (drive, good):
    one.run(1.5, **both)
  drive.run(0.1, **both | bad)
  good.run(0.1, **both)
  assert sound(drive.scene)
  drive.run(4.0, **both)
  good.run(4.0, **both)
  assert sound(drive.scene) and drive.scene.motion.speed == pytest.approx(10.0, abs=0.01)
  assert drive.scene.motion.pose.travel == pytest.approx(good.scene.motion.pose.travel, abs=0.6)
  a, b = drive.scene.ground, good.scene.ground
  assert a.known == b.known == 1.0 and [line.place for line in a.lines] == [line.place for line in b.lines]
  assert np.abs(np.interp([5.0, 20.0, 60.0], a.q[:, 0], a.q[:, 1])).max() < 0.05


def test_the_same_word_and_the_same_time_twice():
  drive = Drive()
  drive.run(1.0)
  twice = W.Rate()
  for t, v in ((1.0, 5.0), (1.0, 9.0), (1.0 + 1e-12, 7.0), (0.5, 3.0), (1.1, 6.0)):
    twice.hear(1.0, t, v)
  assert all(math.isfinite(twice.at(t)) for t in np.linspace(0.0, 3.0, 301)) and abs(twice.told[-1][2]) < 60.0
  many = len(drive.scene.motion.times)
  for _ in range(50):                                                # the panel asks for the same moment again
    drive.scene.motion.step(drive.now, drive.reader.read(drive.data.get, lambda name: drive.stamps.get(name, 0), drive.now))
  assert sound(drive.scene) and len(drive.scene.motion.times) <= many + 1


# --- messages that come late, or no more -----------------------------------------------------------------------------
def test_one_late_or_early_message_does_not_move_the_clock():
  for name, wrong in (("carState", -5.0), ("carState", 0.9), ("carState", 1e4), ("livePose", 1e4), ("modelV2", 1e4), ("modelV2", -5.0),
                      ("radarState", 1e4), ("liveTracks", 1e4)):
    drive, good = Drive(), Drive()
    seen = dict(liveTracks=lambda t: NS(), radarState=lambda t: NS(),
                state=lambda t: dict(radar_points=(RadarPoint("T1", 30.0, 0.2, "liveTracks", relative_speed_mps=0.0),)))
    for one in (drive, good):
      one.run(2.0, **seen)
    before = drive.stamps[name], drive.data[name]
    late = model() if name == "modelV2" else before[1]
    if name == "modelV2":
      late.timestampEof = round((drive.now + wrong) * 1e9)
    drive.send(name, late, drive.now + wrong)
    drive.run(0.05, **seen | {name: None})
    good.run(0.05, **seen)
    drive.run(2.0, **seen)
    good.run(2.0, **seen)
    a, b = drive.scene, good.scene
    assert a.motion.t == pytest.approx(b.motion.t, abs=0.002) and a.motion.pose.travel == pytest.approx(b.motion.pose.travel, abs=0.05), name
    assert len(a.cars) == 1 and a.cars[0].alpha == 1.0 and a.cars[0].x == pytest.approx(b.cars[0].x, abs=0.05), name
    before = a.ground.model_t
    drive.run(0.5, **seen)
    assert a.ground.known == 1.0 and a.ground.model_t > before + 0.3, name


def test_another_comma_is_believed_after_some_words():
  drive = Drive()
  drive.run(1.0)
  drive.clock = -50.0                                                 # it began anew
  drive.run(3.0)
  assert drive.scene.motion.speed == pytest.approx(10.0, abs=0.01) and drive.scene.ground.known == 1.0
  assert drive.scene.motion.t == pytest.approx(drive.now - 50.0 - W.DELAY_S, abs=0.06)


def test_a_clock_that_is_set_back_a_little_is_believed_soon_and_a_stall_is_not():
  for back in (0.3, 0.6, 0.9, 0.99):
    drive = Drive()
    drive.run(2.0)
    drive.clock = -back                                               # every word of the comma from now on
    drive.run(2.0)
    scene = drive.scene
    assert scene.motion.t == pytest.approx(drive.now - back - W.DELAY_S, abs=0.25), back
    assert scene.motion.t - scene.ground.model_t < 0.4, back
    drive.run(1.0)
    assert scene.ground.known == scene.way == 1.0, back
  drive, good = Drive(), Drive()
  for one in (drive, good):
    one.run(2.0)
  drive.clock = -0.4                                                  # some words come late, and then they are on time again
  drive.run(0.5)
  good.run(0.5)
  assert drive.scene.motion.t == pytest.approx(good.scene.motion.t, abs=0.002)
  drive.clock = 0.0
  drive.run(1.0)
  good.run(1.0)
  assert drive.scene.motion.t == pytest.approx(good.scene.motion.t, abs=0.002)
  assert drive.scene.motion.pose.travel == pytest.approx(good.scene.motion.pose.travel, abs=0.05)


@pytest.mark.parametrize("fps", [20, 60])
@pytest.mark.parametrize("late, stall", [(0.2, 1.5), (0.4, 1.5), (0.4, 6.0), (0.55, 1.5)])
def test_the_ground_goes_by_evenly_while_the_words_are_held_up(fps, late, stall):
  """Nothing for a while, then every word so much late, then all is on time again. The comma's clock goes on as it did."""
  drive = Drive(speed=15.0)
  drive.run(2.0, fps=fps)
  start, ways = drive.now, []
  for k in range(1, round((late + stall + 4.0) * fps) + 1):
    drive.now = start + k / fps
    after = drive.now - start
    made = drive.now if after > late + stall else drive.now - late if after > late else None
    if made is not None and k % (fps // 10) == 0:
      told = model()
      told.timestampEof = round((made - 0.06) * 1e9)
      drive.send("carState", NS(vEgo=15.0, aEgo=0.0, gearShifter="drive"), made)
      drive.send("livePose", NS(angularVelocityDevice=NS(valid=True, z=0.0)), made)
      drive.send("modelV2", told, made)
    before = drive.scene.motion.pose.travel
    drive.scene.update(replace(BLANK, ffsd=drive.reader.read(drive.data.get, lambda name: drive.stamps.get(name, 0), drive.now)), drive.now)
    ways.append((drive.scene.motion.pose.travel - before) * fps)
    assert drive.scene.ground.known == drive.scene.way == 1.0
  assert 15.0 * 0.95 < min(ways) and max(ways) < 15.0 * 1.05
  assert drive.scene.motion.t == pytest.approx(drive.now - W.DELAY_S, abs=0.03)


def test_a_late_picture_of_the_road_shows_nothing_that_is_past():
  """A stop line that we passed does not come back when an old message arrives after the newer ones."""
  drive = Drive()
  drive.run(2.0, marks=lambda t: message(speed=10.0, center=[-10.0, 0.0, 40.0, 0.0, 100.0, 0.0]))
  drive.marks = M.read_message(message(eof=drive.now - 5.2, speed=10.0, marks=[mark(7, "stopLine", box(25, 25.4, -1.7, 1.7))]), drive.now, 0.2, drive.now - 5.0)
  drive.run(0.3)
  assert "stopLine" not in drive.scene.ground.paint.kinds
  drive.run(1.0, marks=lambda t: message(speed=10.0, center=[-10.0, 0.0, 40.0, 0.0, 100.0, 0.0]))
  assert drive.scene.ground.amount == 1.0


def test_the_ground_comes_to_a_stand_when_the_car_says_nothing():
  drive = Drive()
  drive.run(2.0)
  before = drive.scene.motion.pose.travel
  drive.run(10.0, carState=None)
  assert drive.scene.motion.speed == 0.0 and 8.0 < drive.scene.motion.pose.travel - before < 16.0
  out = drive.run(1.0, fps=60)
  assert max(b[0] - a[0] for a, b in zip(out, out[1:], strict=False)) < 4.0          # and it goes on without a jerk
  assert drive.scene.motion.speed == pytest.approx(10.0, abs=0.01)


def test_backwards_only_by_the_lever_and_only_after_it_stood():
  for sign in (1.0, -1.0):                                            # some cars tell the wheels' way, others do not
    drive = Drive(speed=2.0)
    reverse = dict(carState=lambda t, sign=sign: NS(vEgo=2.0 * sign, aEgo=0.0, gearShifter="reverse"))
    lines = dict(marks=lambda t: message(speed=-2.0, center=[-10.0, 0.0, 40.0, 0.0, 100.0, 0.0]))
    drive.run(1.0, **reverse, **lines)
    before = drive.scene.motion.pose
    drive.run(2.0, **reverse, **lines)
    assert drive.scene.motion.speed == pytest.approx(-2.0, abs=0.01)
    assert before.place(10.0, 0.0)[0] - drive.scene.motion.pose.place(10.0, 0.0)[0] == pytest.approx(4.0, abs=0.05)      # what stands goes away from us
  drive = Drive(speed=3.0)
  drive.run(1.0)
  drive.run(0.3, carState=lambda t: NS(vEgo=3.0, aEgo=0.0, gearShifter="reverse"))
  assert drive.scene.motion.speed == pytest.approx(3.0, abs=0.01)
  drive.run(0.5, carState=lambda t: NS(vEgo=0.0, aEgo=0.0, gearShifter="reverse"))
  drive.run(1.0, carState=lambda t: NS(vEgo=1.0, aEgo=0.0, gearShifter="reverse"))
  assert drive.scene.motion.speed == pytest.approx(-1.0, abs=0.01)
  drive.run(0.5, carState=lambda t: NS(vEgo=0.0, aEgo=0.0, gearShifter="reverse"))
  drive.run(1.0, carState=lambda t: NS(vEgo=1.0, aEgo=0.0, gearShifter="drive"))
  assert drive.scene.motion.speed == pytest.approx(1.0, abs=0.01)


def test_wheels_that_tell_their_way_are_believed():
  """A GM's speed is less than 0 when it rolls back, whatever the lever says; and more when it goes ahead."""
  def rolls(speed, gear, more=0.0):
    return dict(carState=lambda t: NS(vEgo=speed, aEgo=more, gearShifter=gear))
  drive = Drive(speed=0.0)
  drive.run(1.0)
  drive.run(1.0, **rolls(-1.25, "drive"))
  assert drive.scene.motion.speed == pytest.approx(-1.25, abs=0.01)
  drive.run(1.0, **rolls(1.25, "reverse"))
  assert drive.scene.motion.speed == pytest.approx(1.25, abs=0.01)
  drive.run(0.1, **rolls(-2.0, "reverse", -1.0))                     # and faster and faster back
  assert drive.reader.car[1:] == (-2.0, -1.0)
  drive = Drive(speed=0.0)                                            # what shakes about 0 tells nothing of the wheels
  drive.run(1.0, **rolls(-0.05, "drive"))
  drive.run(1.0, **rolls(1.0, "reverse"))
  assert drive.scene.motion.speed == pytest.approx(-1.0, abs=0.01)


def test_it_stops_and_turns_back_without_a_jerk():
  """A GM's speed goes a little below 0 when it stops."""
  def stop(t):
    return 3.0 - 2.0 * t if t < 1.5 else -0.05 * math.sin(min(math.pi, (t - 1.5) * 8.0))
  for gear, way in (("drive", stop), ("reverse", lambda t: -stop(t)), ("drive", lambda t: 1.2 * math.cos(1.5 * t))):
    drive = Drive(speed=way(0.0))
    drive.run(1.0, fps=60, carState=lambda t, gear=gear, way=way: NS(vEgo=way(0.0), aEgo=0.0, gearShifter=gear))
    start = drive.now
    out = drive.run(4.0, fps=60, carState=lambda t, gear=gear, way=way, start=start: NS(
      vEgo=way(t - start), aEgo=(way(t - start + 1e-3) - way(t - start - 1e-3)) * 500.0, gearShifter=gear))
    speeds = np.array([frame[0] for frame in out])
    assert np.abs(np.diff(speeds)).max() * 60.0 < 2.6 and speeds[-1] == pytest.approx(way(4.0 - W.DELAY_S), abs=0.05)


def test_after_a_silence_the_lever_is_asked_again():
  for sign in (1.0, -1.0):
    drive = Drive(speed=0.0)
    drive.run(1.0)
    drive.run(1.0, carState=lambda t, sign=sign: NS(vEgo=2.0 * sign, aEgo=0.0, gearShifter="reverse"))
    assert drive.scene.motion.speed == pytest.approx(-2.0, abs=0.01)
    drive.run(3.0, carState=None)                                     # it stopped, and the lever went to D
    drive.run(1.0, carState=lambda t: NS(vEgo=3.0, aEgo=0.0, gearShifter="drive"))
    assert drive.scene.motion.speed == pytest.approx(3.0, abs=0.01)


@pytest.mark.parametrize("word", [dict(vEgo=-0.6), dict(vEgo=0.0), dict(vEgo=1.25), dict(vEgo=-3.0, gearShifter="reverse")], ids=str)
def test_what_is_not_valid_does_not_tell_the_way(word):
  """The wheels of this car do not tell which way they turn: its lever does. One broken word changes nothing of that."""
  for lever, sign in (("drive", 1.0), ("reverse", -1.0)):
    live, state = panel(100.0)
    scene, clock = SC.Scene(), [100.0]
    def drive(seconds, valid=True, scene=scene, live=live, state=state, clock=clock, **says):
      for _ in range(round(seconds * 20)):
        clock[0] += 0.05
        live.sm["carState"] = NS(**dict(vEgo=0.0, aEgo=0.0, gearShifter="park") | says)
        live.sm.valid["carState"], live.sm.logMonoTime["carState"] = valid, round(clock[0] * 1e9)
        scene.update(live._with_ffsd(state), clock[0])
    with pytest.MonkeyPatch.context() as patch:
      patch.setattr("time.monotonic", lambda clock=clock: clock[0])
      drive(0.5)
      drive(1.5, vEgo=1.25, gearShifter=lever)
      assert scene.motion.speed == pytest.approx(1.25 * sign, abs=0.01)
      drive(0.05, valid=False, **word)
      drive(1.0, vEgo=1.25, gearShifter=lever)                        # while it drives,
      assert scene.motion.speed == pytest.approx(1.25 * sign, abs=0.01)
      drive(1.0)
      drive(0.05, valid=False, **word)
      drive(1.0, gearShifter=lever)
      drive(1.5, vEgo=1.25, gearShifter=lever)                        # and after it stood
      assert scene.motion.speed == pytest.approx(1.25 * sign, abs=0.01)


# --- how it turns ----------------------------------------------------------------------------------------------------
def test_the_pictures_tell_of_a_turn_when_the_pose_does_not():
  turns = dict(cameraOdometry=lambda t: NS(timestampEof=round((t - 0.05) * 1e9), rot=[0.0, 0.0, -0.25]))
  for pose in (None, lambda t: NS(angularVelocityDevice=NS(valid=False, z=0.0)), lambda t: NS(angularVelocityDevice=NS(valid=True, z=1e20)),
               lambda t: NS(angularVelocityDevice=NS(valid=True, z=NAN))):
    drive = Drive()
    drive.run(1.0, **turns, livePose=pose)
    assert drive.scene.motion.turn == pytest.approx(0.25, abs=0.01)
  drive = Drive(turn=0.1)                                             # but a pose that has it knows it better
  drive.run(1.0, **turns)
  assert drive.scene.motion.turn == pytest.approx(0.1, abs=0.005)


# --- who is ahead of us ----------------------------------------------------------------------------------------------
LEAD = DetectedVehicle("L1", 28.0, 0.0, "radarState", relative_speed_mps=0.0, absolute_speed_kph=36.0)


def shown(out):
  return [car for car in out[-1][2] if car[2] > 0.0]


def test_a_lead_that_is_only_kept_is_no_news():
  drive, kept = Drive(), dict(detected_vehicles=(LEAD,))
  assert len(shown(drive.run(2.0, radarState=lambda t: NS(), state=kept))) == 1
  assert not shown(drive.run(5.0, state=kept))                        # radarState is silent, the state still has its last word
  assert not shown(drive.run(2.0, radarState=lambda t: NS()))         # and then says that there is nobody


def test_the_models_lead_when_there_is_no_radar():
  seen = dict(detected_vehicles=(replace(LEAD, label="M1", source="modelV2.leadsV3", probability=0.98),))
  drive = Drive()
  cars = shown(drive.run(4.0, state=seen))
  assert len(cars) == 1 and cars[0][0] == pytest.approx(30.0, abs=0.3) and cars[0][2] == 1.0
  lead = CARS.ahead_of_us(drive.scene.cars, drive.scene.ground)
  assert lead is not None and lead.lead and drive.scene.end.value == pytest.approx(30.0 - RD.BUMPER_M, abs=0.8)
  assert not shown(Drive().run(4.0, radarState=lambda t: NS(), state=seen))          # the planner looked, and says that there is nobody


def test_an_echo_that_was_trusted_once_does_not_become_a_car():
  """Standing: the radar tells once of one that drives, then on and on of something at the same place that stands."""
  drive = Drive(speed=0.0)
  drive.run(1.0)
  def echo(speed):
    return dict(liveTracks=lambda t: NS(), state=dict(radar_points=(RadarPoint("T7", 20.0, 0.0, "liveTracks", relative_speed_mps=speed),)))
  drive.run(0.05, **echo(5.0))
  assert not any(car[2] > 0.0 for frame in drive.run(7.0, **echo(0.0)) for car in frame[2])
  assert len(shown(drive.run(2.0, **echo(5.0)))) == 1                 # one that drives is one
  assert not shown(drive.run(3.0, **echo(0.0)))


def test_one_car_that_two_sensors_begin_apart_is_one_car():
  """After a silence the camera's first word and the radar's can start two of them: one is drawn, and soon it is one again."""
  drive = Drive()
  drive.run(1.0)
  def frames(seconds, camera=True, radar=True, speed=0.0):
    out = []
    for _ in range(round(seconds * 20)):
      drive.now += 0.05
      drive.send("carState", NS(vEgo=10.0, aEgo=0.0, gearShifter="drive"))
      if radar:
        drive.send("liveTracks", NS())
      points = (RadarPoint("T5", 30.0, 0.0, "liveTracks", relative_speed_mps=speed),)
      told = drive.reader.read(drive.data.get, lambda name: drive.stamps.get(name, 0), drive.now,
                               ((0x461, drive.now - 0.02, CameraObject(9, 28.5, 0.1, 1.8, "truck")),) if camera else ())
      drive.scene.update(replace(BLANK, ffsd=told, radar_points=points), drive.now)
      out.append([car for car in drive.scene.cars if car.alpha > 0.5])
    return out
  frames(1.0, radar=False)
  drive.scene.traffic.tracks[0].vx = 0.0                              # its first guess of a speed was far off
  drive.scene.traffic.tracks[0].along = CARS.Axis(1.0, 0.0, 0.5)
  assert max(len(cars) for cars in frames(3.0)[8:]) == 1
  assert len(drive.scene.traffic.tracks) == 1 and set(drive.scene.traffic.keys) == {("r", "T5"), ("c", 9)}
  assert drive.scene.cars[0].kinds == (("truck", 1.0),)


def told_by(drive, seconds, radar=(), camera=(), seen=(), speed=10.0):
  """Whom the sensors tell of: radar (label, x, y, his speed), camera (id, x, y, his speed, kind), seen as in looks(). -> who is drawn, picture by picture"""
  out, begin, words = [], drive.now, looks(*seen, speed=speed) if seen else None
  for i in range(round(seconds * 20)):
    drive.now += 0.05
    gone = drive.now - begin
    drive.send("carState", NS(vEgo=speed, aEgo=0.0, gearShifter="drive"))
    drive.send("liveTracks", NS())
    if words is not None and i % 3 == 0:
      drive.marks = M.read_message(words(drive.now) | {"timestampEof": round((drive.now - 0.1) * 1e9)}, drive.now, 0.1, drive.now)
    points = tuple(RadarPoint(label, x + (v - speed) * gone, y, "liveTracks", relative_speed_mps=v - speed) for label, x, y, v in radar)
    frames = tuple((0x461 + k, drive.now - 0.02, CameraObject(n, x + (v - speed) * gone, y, 1.8, kind)) for k, (n, x, y, v, kind) in enumerate(camera))
    told = drive.reader.read(drive.data.get, lambda name: drive.stamps.get(name, 0), drive.now, frames)
    drive.scene.update(replace(BLANK, ffsd=told, road_marks=drive.marks, radar_points=points), drive.now)
    out.append([car for car in drive.scene.cars if car.alpha > 0.05])
  return out


@pytest.mark.parametrize("radar, camera, seen, speed, kind", [
  (("T5", 31.0, 8.2, 10.0), (9, 38.0, 10.0, 10.0, "moto"), (), 10.0, "moto"),
  (("T5", 32.0, -2.4, 9.0), (9, 43.0, -3.2, 9.0, "truck"), (), 10.0, "truck"),
  (("T5", 42.0, -6.1, 8.0), (9, 34.0, -5.0, 8.0, "car"), ((1, "car", 42.0, -6.1, 8.0),), 10.0, "car"),
  (("T5", 48.0, 0.0, 10.0), (9, 49.0, 0.1, 10.0, "car"), ((1, "car", 34.5, 0.0, 10.0),), 10.0, "car"),
])
def test_one_whom_two_sensors_know_at_two_places_is_one(radar, camera, seen, speed, kind):
  """The radar measures how far he is, a camera guesses it. Drives of a Traverse: each of these was drawn twice, a motorcycle also as a car."""
  drive = Drive(speed=speed)
  drive.run(1.0)
  out = told_by(drive, 6.0, [radar], [camera], seen, speed)
  assert all(len(cars) == 1 for cars in out[40:])                    # and it does not become two again
  car = out[-1][0]
  assert max(car.kinds, key=lambda k: k[1])[0] == kind
  assert car.x == pytest.approx(radar[1] + (radar[3] - speed) * 6.0 + CARS.BUMPER_M, abs=1.0)


def test_a_new_name_of_the_cameras_is_no_second_person():
  """It loses who walks there and finds him anew a little farther on, while the radar still tells of him under his old one."""
  drive = Drive(speed=2.0)
  drive.run(1.0)
  told_by(drive, 2.0, [("T5", 24.0, 1.8, 1.0)], [(9, 24.0, 1.8, 1.0, "ped")], speed=2.0)
  out = told_by(drive, 4.0, [("T5", 22.0, 1.8, 1.0)], [(10, 19.0, 1.7, 1.0, "ped")], speed=2.0)
  assert all(len(cars) == 1 for cars in out[40:])


@pytest.mark.parametrize("radar, camera, seen, speed", [
  ((("T5", 40.0, 0.0, 10.0), ("T6", 47.5, 0.0, 10.0)), ((9, 40.5, 0.0, 10.0, "car"),), (), 10.0),                  # the lead and who drives before him
  ((), ((9, 14.0, -1.6, 0.0, "ped"), (10, 14.5, -2.2, 0.0, "ped")), (), 0.0),                                      # two who walk together
  ((), (), ((1, "car", 24.0, 6.4, 0.0), (2, "car", 29.0, 6.4, 0.0)), 0.0),                                         # two that are parked
  ((), ((9, 39.0, 7.6, 0.0, "ped"),), ((1, "car", 43.0, 8.4, 0.0),), 0.0),                                         # a person before a car
  ((), ((9, 24.0, 7.0, 0.0, "moto"), (10, 24.0, 6.6, 0.0, "ped")), (), 0.0),                                       # and beside his motorcycle
  ((("T5", 34.0, -8.9, 0.5), ("T6", 34.0, -7.2, 0.5)), ((9, 34.0, -8.9, 0.5, "car"), (10, 34.0, -6.8, 0.5, "car")), (), 5.0),
])
def test_two_that_one_sensor_tells_of_at_once_stay_two(radar, camera, seen, speed):
  drive = Drive(speed=speed)
  drive.run(1.0)
  out = told_by(drive, 5.0, radar, camera, seen, speed)
  assert all(len(cars) == 2 for cars in out[40:])


def test_who_rides_a_motorcycle_is_no_person_beside_it():
  """The stock camera tells of both, the Jetson of the rider or of a part of it as of a car; a car farther aside is one."""
  drive = Drive()
  drive.run(1.0)
  out = told_by(drive, 4.0, [], [(9, 20.0, -0.8, 11.0, "moto"), (10, 19.0, -0.6, 11.0, "ped")], ((1, "ped", 18.0, -0.7, 11.0),))
  assert all(len(cars) == 1 for cars in out[40:]) and max(out[-1][0].kinds, key=lambda k: k[1])[0] == "moto"
  drive = Drive()
  drive.run(1.0)
  out = told_by(drive, 4.0, [("T5", 21.0, -0.8, 10.0)], [(9, 21.0, -0.8, 10.0, "moto")], ((1, "car", 33.0, -1.2, 10.0), (2, "car", 33.0, 3.2, 10.0)))
  assert all(sorted(round(car.y / 3.2) for car in cars) == [0, 1] for cars in out[40:])


def test_a_car_that_only_the_jetson_knew_goes_when_it_is_seen_as_a_part_of_a_motorcycle():
  """Another one farther on, whom the radar measures, stays."""
  drive = Drive()
  drive.run(1.0)
  told_by(drive, 1.5, seen=((1, "car", 36.0, -1.2, 10.0),))
  bike, before = (9, 24.0, -0.8, 10.0, "moto"), ("T6", 42.0, -1.5, 10.0)
  out = told_by(drive, 5.0, [("T5", 24.0, -0.8, 10.0), before], [bike], ((1, "car", 34.0, -1.2, 10.0), (2, "car", 43.0, -1.5, 10.0)))
  assert all(len(cars) == 2 for cars in out[50:])
  assert sorted(round(car.x - CARS.BUMPER_M) for car in out[-1]) == [pytest.approx(24, abs=1), pytest.approx(42, abs=1)]


def test_who_turns_out_to_be_one_does_not_leap():
  drive = Drive()
  drive.run(1.0)
  told_by(drive, 2.0, [], [(9, 38.0, -4.0, 10.0, "car")])
  out = told_by(drive, 3.0, [("T5", 31.0, -3.3, 10.0)], [(9, 38.0, -4.0, 10.0, "car")])
  last = {}
  for cars in out:
    now = {car.uid: car for car in cars}
    for uid in now.keys() & last.keys():
      assert abs(now[uid].x - last[uid].x) < 1.5 and abs(now[uid].alpha - last[uid].alpha) < 0.25
    last = now
  assert len(last) == 1


def test_a_car_that_the_camera_loses_stays_while_the_radar_tells_of_him():
  """Also when he is seen for less long than a car needs that only the radar has ever told of."""
  drive, alphas = Drive(), []
  drive.run(1.0)
  for k in range(60):
    drive.now += 0.05
    drive.send("carState", NS(vEgo=10.0, aEgo=0.0, gearShifter="drive"))
    drive.send("liveTracks", NS())
    seen = ((0x461, drive.now - 0.02, CameraObject(9, 30.0, 0.1, 1.8, "car")),) if k < 3 else ()
    told = drive.reader.read(drive.data.get, lambda name: drive.stamps.get(name, 0), drive.now, seen)
    drive.scene.update(replace(BLANK, ffsd=told, radar_points=(RadarPoint("T5", 30.0, 0.0, "liveTracks", relative_speed_mps=0.0),)), drive.now)
    alphas.append(max((car.alpha for car in drive.scene.cars), default=0.0))
  first = next(i for i, alpha in enumerate(alphas) if alpha > 0.0)
  assert first < 12 and all(b >= a for a, b in zip(alphas[first:], alphas[first + 1:], strict=False)) and alphas[-1] == 1.0


def zone(now, closing=0.0, **changes):
  return dict(left_blindspot=True, left_blindspot_state="approaching" if closing else "beside", left_blindspot_kph=closing * 3.6) | changes


def test_a_lamp_of_a_blind_spot_that_goes_out_for_a_moment_is_the_same_car():
  for gap in (1, 5):
    drive, most = Drive(speed=15.0), 0
    drive.run(2.5, fps=30, state=lambda t: zone(t, 6.0))
    drive.run(gap / 30, fps=30)
    for frame in drive.run(3.0, fps=30, state=lambda t: zone(t, 6.0)):
      most = max(most, len(frame[2]))
    assert most == 1 and len(drive.scene.traffic.tracks) == 1, gap


@pytest.mark.parametrize("kph", [10.0, 21.6, 36.0])
@pytest.mark.parametrize("lit", [0.4, 1.0, 47 / 30, 2.4])
def test_who_comes_from_behind_is_one_car_when_his_lamp_goes_out_for_a_moment(kph, lit):
  drive = Drive(speed=15.0)
  drive.run(1.0, fps=30)
  drive.run(lit, fps=30, state=lambda t: zone(t, kph / 3.6))
  out = drive.run(0.4, fps=30) + drive.run(3.0, fps=30, state=lambda t: zone(t, kph / 3.6))
  assert max(len(frame[2]) for frame in out) == 1
  xs = [frame[2][0][0] for frame in out]
  assert np.abs(np.diff(xs)).max() < 1.0                              # and he does not jump


@pytest.mark.parametrize("kph", [0.0, 3.6, 10.8, -14.4])
def test_who_is_beside_us_when_the_picture_begins_stands_there_soon(kph):
  """Our own speed is not known yet then, so his is a wrong guess and he falls back: he must not be held on to."""
  said = "approaching" if kph > 0.0 else "receding" if kph < 0.0 else "beside"
  shown = Drive(speed=15.0).run(1.7, fps=30, state=lambda t: {"left_blindspot": True, "left_blindspot_state": said, "left_blindspot_kph": kph})
  assert [car for car in shown[-1][2] if car[2] > 0.5 and -9.0 < car[0] < 1.0]


def test_who_falls_back_into_our_blind_spot_stays_there():
  """The radar has lost him beside our bumper, and our left lamp comes on: he does not go on to the end of the picture."""
  drive, x = Drive(speed=15.0), iter(np.arange(8.0, 0.0, -1.4 / 30))
  drive.run(3.0, fps=30, liveTracks=lambda t: NS(),
            state=lambda t: dict(radar_points=(RadarPoint("T1", float(next(x)), -3.4, "liveTracks", relative_speed_mps=-1.4),)))
  drive.run(1.5, fps=30)
  out = drive.run(3.0, fps=30, state=lambda t: zone(t))
  places = [car[0] for frame in out for car in frame[2]]
  assert max(len(frame[2]) for frame in out) == 1 and min(places) > -3.8 and places[-1] < -1.5


def test_a_car_does_not_collect_names():
  drive, names = Drive(speed=15.0), []
  for k in range(40):                                                 # his lamp goes out now and then, for a moment or for longer
    drive.run(0.8, fps=30, state=lambda t: zone(t))
    drive.run(1 / 30 if k % 2 else 0.6, fps=30)
    names.append(len(drive.scene.traffic.keys))
  assert max(names) <= 5
  drive, turns = Drive(speed=15.0), [0]
  def renamed(t):                                                     # and a radar that loses him every second and calls him by another name then
    turns[0] += 1
    return dict(radar_points=(RadarPoint(f"T{turns[0] // 20}", 30.0, 0.0, "liveTracks", relative_speed_mps=0.0),) if turns[0] % 20 > 3 else ())
  drive.run(20.5, state=renamed, liveTracks=lambda t: NS())
  assert len(drive.scene.traffic.tracks) == 1 and len(drive.scene.traffic.keys) <= 5


# --- the lines without the marks -------------------------------------------------------------------------------------
def test_the_marks_look_does_not_stay_without_them():
  from cluster_models import LaneMarking
  from test_cluster_road import line as mark_line, middle, straight
  lanes = tuple(LaneMarking(0.0, style=style, model_points=straight(y)) for y, style in ((-1.7, "dashed"), (1.7, "solid")))
  yellow = dict(marks=lambda t: message(speed=15.0, center=middle(), lines=[mark_line(0, "doubleSolid", "yellow"), mark_line(1, "dashed")], count=2, index=1))
  drive = Drive(speed=15.0)
  drive.run(2.0, **yellow, state=dict(lanes=lanes))
  looks = {line.place: (max(line.styles, key=line.styles.get), max(line.colors, key=line.colors.get)) for line in drive.scene.ground.lines}
  assert looks[0] == ("doubleSolid", "yellow") and looks[1] == ("dashed", "white")
  drive.run(1.5, state=dict(lanes=lanes))                             # a short silence changes nothing
  assert {line.place: set(line.styles) for line in drive.scene.ground.lines} == {0: {"doubleSolid"}, 1: {"dashed"}}
  drive.run(3.0, state=dict(lanes=lanes))                             # then they look like the car's own camera says
  assert {line.place: (set(line.styles), set(line.colors)) for line in drive.scene.ground.lines} == {0: ({"dashed"}, {"white"}), 1: ({"solid"}, {"white"})}


def test_nothing_grows_with_messages_that_change_all_the_time():
  from test_cluster_road import line as mark_line, middle
  styles, turns = ("solid", "dashed", "doubleSolid", "doubleDashed"), [0]
  def changing(t):
    turns[0] += 1
    k = turns[0]
    return message(speed=10.0, center=middle(), lines=[mark_line(0, styles[k % 4], ("white", "yellow", "blue")[k % 3]), mark_line(1, styles[k % 2])],
                   count=2, index=1, marks=[mark(k, "stopLine", box(30.0, 30.4, -1.7, 1.7))])
  def echoes(t):
    k = round(t * 20)
    return dict(radar_points=(RadarPoint(f"T{k}", 30.0, 4.0 * (-1) ** k, "liveTracks", relative_speed_mps=0.0),))
  points = dict(liveTracks=lambda t: NS(), state=echoes)
  drive, sizes = Drive(), []
  for _ in range(10):
    drive.run(2.0, marks=changing, **points)
    scene = drive.scene
    ground, motion = scene.ground, scene.motion
    sizes.append((sum(len(surface[0]) for surface in SC.road_lines(scene, EYE)), len(ground.paint.kinds), len(scene.traffic.tracks), len(motion.times),
                  len(motion.speeds.told), len(motion.turns.told), max(len(line.styles) + len(line.colors) for line in ground.lines)))
  assert all(max(later) <= 1.2 * max(first) for first, later in zip(zip(*sizes[:4], strict=True), zip(*sizes[4:], strict=True), strict=True)), sizes
  assert sizes[-1][6] <= 7 and sizes[-1][3] < 60


# --- the traffic light -----------------------------------------------------------------------------------------------
class Lamp:
  """The light of layout 3's road, frame by frame, while we stand."""
  def __init__(self):
    self.view, self.now = M.RoadMarksView(), 100.0

  def run(self, seconds, state=None):
    out = []
    for _ in range(round(seconds * 20)):
      self.now += 0.05
      shown = road(speed_kph=0.0, **((state(self.now) if callable(state) else state) or {}))
      self.view.update(shown, self.now)
      out.append(self.view.light(shown, shown.model_path, self.now, 0.05))
    return out


def lamps(drive, seconds, plan, signal=None):
  out = drive.run(seconds, state=lambda t: dict(road_signal=plan, nav_signal=signal(t) if callable(signal) else signal))
  return [light and tuple(round(v) for v in light.lamps) for light in out]


def test_no_green_light_that_nobody_saw():
  drive = Lamp()
  lamps(drive, 1.0, (2, 0))
  red = HudTrafficSignal("red", 60, drive.now)                        # the navigation says red once and then nothing; the plan is to drive on
  assert not any(seen and seen[2] for seen in lamps(drive, 6.0, (2, 0), red))
  assert lamps(drive, 1.0, (1, 1))[-1] == (1, 0, 0)
  assert not any(seen and seen[2] for seen in lamps(drive, 0.5, (-1, 0)))            # the plan is no longer one to go by
  assert not any(seen and seen[2] for seen in lamps(drive, 3.0, (2, 0)))
  assert lamps(drive, 1.0, (1, 1))[-1] == (1, 0, 0)
  assert lamps(drive, 0.8, (2, 0))[-1] == (0, 0, 1)                   # right after red it is green


def test_no_green_light_when_a_red_one_was_seen_later():
  def told(lamp, seconds, at):
    return lambda t: HudTrafficSignal(lamp, seconds, at)
  # the plan means to drive on, and the navigation says anew that it is red
  drive = Lamp()
  assert lamps(drive, 1.0, (1, 1))[-1] == (1, 0, 0)
  start = drive.now
  assert not any(seen and seen[2] for seen in lamps(drive, 3.0, (2, 0), lambda t: HudTrafficSignal("red", 9 - int(t - start), start + int(t - start) + 0.02)))
  # an older green one is not believed again when the plan is lost
  drive = Lamp()
  drive.run(0.2)
  green = told("green", 20, drive.now)
  drive.run(0.1, state=dict(road_signal=(1, 1)))
  assert lamps(drive, 0.8, (1, 1), green)[-1] == (1, 0, 0)
  out = drive.run(1.4, state=lambda t: dict(road_signal=(-1, 0), nav_signal=green(t)))
  assert not any(light and (round(light.lamps[2]) or light.seconds) for light in out)
  out = drive.run(0.8, state=dict(road_signal=(-1, 0), nav_signal=HudTrafficSignal("green", 18, drive.now)))      # and a newer one is
  assert out[-1].lamps == (0.0, 0.0, 1.0) and out[-1].seconds in (17, 18)


# --- the panel's state -----------------------------------------------------------------------------------------------
def panel(now):
  """The panel's source in this mode, with a comma that says that it drives."""
  from cluster_live import OpenpilotLiveSource
  live = object.__new__(OpenpilotLiveSource)

  class Sub(dict):
    pass
  live.sm = Sub(carState=NS(vEgo=10.0, aEgo=0.0, gearShifter="drive"), selfdriveState=NS(), carControl=NS(),
                longitudinalPlan=NS(trafficState=1, signalObservationColor=0))
  live.services = tuple(live.sm)
  live.sm.logMonoTime = dict.fromkeys(live.sm, round(now * 1e9))
  live.sm.alive, live.sm.valid = dict.fromkeys(live.sm, True), dict.fromkeys(live.sm, True)
  live.parser = NS(gm_camera=NS(trail=None), car_brand="gm")
  live.road_marks_mode = live.ffsd_mode = True
  return live, replace(BLANK, cruise_display_state="engaged", lfa_active=True)


def test_what_nobody_says_any_more_is_not_shown_as_on():
  live, state = panel(100.0)
  got = live._with_ffsd(state)
  assert L2.status_chip(got)[1] and got.ffsd.car[1] == 10.0
  live.sm.valid["carState"] = False                                   # the panel's speed goes on by it, and so does the road
  live.sm.logMonoTime["carState"] += 10 ** 8
  live.sm["carState"].vEgo = 9.0
  assert live._with_ffsd(state).ffsd.car[1] == 9.0
  live.sm.alive["carControl"] = False
  assert L2.status_chip(live._with_ffsd(state)) == ("차간 유지", True)
  live.sm.alive["selfdriveState"] = False
  assert L2.status_chip(live._with_ffsd(state)) == ("수동 운전", False)
  live.ffsd_mode = False                                              # the other modes are as they were
  assert live._with_ffsd(state) is state


def test_who_is_not_valid_does_not_steer(monkeypatch):
  clock = [100.0]
  monkeypatch.setattr("time.monotonic", lambda: clock[0])
  live, state = panel(100.0)
  def chip(seconds, **valid):
    out = set()
    live.sm.valid.update(valid)
    for _ in range(max(1, round(seconds / 0.02))):
      clock[0] += 0.02
      out.add(L2.status_chip(live._with_ffsd(state)))
    return out
  assert chip(0.5) == {("자동 조향 · 차간 유지", True)}
  for _ in range(5):                                                  # one message or two change nothing
    assert chip(0.04, carControl=False, selfdriveState=False) == {("자동 조향 · 차간 유지", True)}
    assert chip(0.1, carControl=True, selfdriveState=True) == {("자동 조향 · 차간 유지", True)}
  chip(0.6, carControl=False)
  assert chip(1.0) == {("차간 유지", True)}
  chip(0.6, selfdriveState=False)
  assert chip(1.0) == {("수동 운전", False)}
  live.ffsd_mode = False
  assert live._with_ffsd(state) is state
  live, state = panel(100.0)                                          # never valid: at once
  assert chip(0.02, carControl=False, selfdriveState=False) == {("수동 운전", False)}


def test_what_an_invalid_message_says_is_not_shown(monkeypatch):
  """Until it is known whether more of them come it is as the last valid one had it."""
  clock = [100.0]
  monkeypatch.setattr("time.monotonic", lambda: clock[0])
  on = dict(cruise_display_state="engaged", lfa_active=True, long_actuator="gas", long_actuator_level=0.5)
  off = dict(cruise_display_state="off", lfa_active=False, long_actuator="none", long_actuator_level=0.0)
  for before, wrong, chip in ((off, on, "수동 운전"), (on, off, "자동 조향 · 차간 유지")):
    live, state = panel(100.0)
    live.sm.valid.update(carControl=True, selfdriveState=True)
    for _ in range(10):
      clock[0] += 0.02
      live._with_ffsd(replace(state, **before))
    live.sm.valid.update(carControl=False, selfdriveState=False)
    since = clock[0]
    while clock[0] - since < 0.28:
      clock[0] += 0.02
      got = live._with_ffsd(replace(state, **wrong))
      assert L2.status_chip(got)[0] == chip and got.long_actuator == before["long_actuator"] and got.long_actuator_level == before["long_actuator_level"]
    clock[0] += 0.1
    got = live._with_ffsd(replace(state, **wrong))
    assert L2.status_chip(got) == ("수동 운전", False) and got.long_actuator == "none" and got.long_actuator_level == 0.0


def test_an_invalid_brake_is_not_kept_as_the_last_valid_one(monkeypatch):
  clock = [100.0]
  monkeypatch.setattr("time.monotonic", lambda: clock[0])
  live, state = panel(100.0)
  live.services += ("carOutput",)
  live.sm.alive["carOutput"] = True

  def pedal(kind, level, **valid):
    clock[0] += 0.05
    live.sm.valid.update(dict(selfdriveState=True, carControl=True, carOutput=True) | valid)
    got = live._with_ffsd(replace(state, cruise_display_state="engaged", long_actuator=kind, long_actuator_level=level))
    return got.long_actuator, got.long_actuator_level
  assert pedal("accelerator", 0.4) == ("accelerator", 0.4)
  assert pedal("brake", 1.0, carOutput=False) == ("accelerator", 0.4)
  for _ in range(4):
    assert pedal("accelerator", 0.4, carControl=False) == ("accelerator", 0.4)


@pytest.mark.parametrize("gone", ["all", "position", "a line"])
def test_a_model_without_a_way_does_not_tell_the_last_one_anew(monkeypatch, gone):
  clock = [100.0]
  monkeypatch.setattr("time.monotonic", lambda: clock[0])
  live, state = panel(100.0)
  state = replace(state, model_path=tuple(ModelPathPoint(float(x), 0.0) for x in range(41)))          # the panel's state keeps the last one
  live.sm.alive["modelV2"] = live.sm.valid["modelV2"] = True
  scene = SC.Scene()
  def drive(seconds, make):
    for _ in range(round(seconds * 20)):
      clock[0] += 0.05
      told = make()
      told.timestampEof = round((clock[0] - 0.06) * 1e9)
      live.sm["modelV2"] = told
      live.sm.logMonoTime["modelV2"] = live.sm.logMonoTime["carState"] = round(clock[0] * 1e9)
      scene.update(live._with_ffsd(state), clock[0])
  def broken():
    told = model()
    if gone == "all":
      return NS()
    if gone == "position":
      del told.position
    else:
      del told.laneLines[1].x
    return told
  drive(1.0, model)
  assert scene.way == 1.0 and scene.motion.speed == pytest.approx(10.0) and scene.ground.known == 1.0
  drive(1.5, broken)
  assert scene.way == 0.0 and SC.route(scene, EYE, 1.0) is None and scene.ground.known == 0.0
  assert scene.motion.speed == pytest.approx(10.0)                    # the others are heard
  drive(1.0, model)
  assert scene.way == scene.ground.known == 1.0


def test_a_model_that_cannot_be_read_does_not_bring_back_who_steers(capsys):
  live, state = panel(100.0)
  live.sm["modelV2"] = model(position=NS(x=[0.0, 1.0], y=[0.0]))
  live.sm.logMonoTime["modelV2"], live.sm.alive["modelV2"], live.sm.valid["modelV2"] = round(100e9), True, True
  live.sm.alive["carControl"] = live.sm.alive["selfdriveState"] = False
  got = live._with_ffsd(state)
  assert L2.status_chip(got) == ("수동 운전", False) and got.ffsd is not None and got.ffsd.model is None
  live.sm["modelV2"] = NS()                                           # of another version
  live.sm.logMonoTime["modelV2"] += 1
  got = live._with_ffsd(state)
  assert L2.status_chip(got) == ("수동 운전", False) and "the messages cannot be read" in capsys.readouterr().out


def test_a_plan_that_is_not_valid_says_nothing_of_the_light():
  live, state = panel(100.0)
  assert live._with_road_marks(state).road_signal == (1, 0)
  live.sm.valid["longitudinalPlan"] = False
  live.sm["longitudinalPlan"].trafficState = 2
  assert live._with_road_marks(state).road_signal == (-1, 0)


def test_the_cameras_frames_that_come_again_are_heard_once():
  reader, car = W.Reader(), CameraObject(5, 20.0, 0.0, 1.8, "car")
  told = [reader.read(lambda name: None, lambda name: 0, 0.0, ((0x461, t, car),)).objects for t in (10.0, 10.0, 10.1, 10.05, 10.1, 3.0)]
  assert [len(one) for one in told] == [1, 0, 1, 0, 0, 1]             # the last one: another comma's clock


# --- how it goes from one word to the next ---------------------------------------------------------------------------
def test_a_speed_changes_without_a_jump():
  rate, seen = W.Rate(), []
  for k in range(600):                                                # 100 frames a second, a word every 0.1 s that comes 0.12 s late
    now = k * 0.01
    if k % 10 == 0:
      rate.hear(now - 0.12, now, 10.0 + 3.0 * math.sin(now) + 0.1 * (-1) ** (k // 10))
    seen.append(rate.step(now - 0.12, 0.01))
  assert np.abs(np.diff(seen[30:])).max() < 0.055                     # the words themselves change by 0.05 in that time


def test_the_way_over_is_the_same_whatever_the_frames_are():
  ends = []
  for fps in (20, 60, 240):
    off, speed = 1.0, 2.0
    for _ in range(fps):
      off, speed = W.settle(off, speed, 3.0, 1.0 / fps)
    ends.append((off, speed))
  assert ends[0] == pytest.approx(ends[1], rel=1e-6) and ends[0] == pytest.approx(ends[2], rel=1e-6)


def test_a_far_road_that_bends_a_little_otherwise_does_not_go():
  """At 60 m two metres are what half a metre is before us: it goes over. What is elsewhere before us goes, and comes again there."""
  for bend, goes in ((2.0 / 60.0 ** 2, False), (1.2 / 14.0 ** 2, True)):
    drive = Drive(speed=0.0)
    drive.run(2.0)
    least = 1.0
    for _ in range(40):
      drive.run(0.05, modelV2=lambda t, bend=bend: model(bend=bend))
      least = min(least, float(drive.scene.ground.clear.min()), drive.scene.ground.known)
    assert (least < 0.2) == goes and drive.scene.ground.clear.min() == drive.scene.ground.known == 1.0


def test_a_kerb_that_is_less_sure_for_a_moment_stays():
  drive = Drive()
  drive.run(3.0)
  assert drive.scene.ground.kerb_now(0).max() > 0.9
  least = 1.0
  for _ in range(6):
    drive.run(0.05, modelV2=lambda t: model(stds=(1.9, 0.2)))
    least = min(least, float(drive.scene.ground.kerb_now(0)[30:60].max()))
  assert least > 0.6
  drive.run(2.0, modelV2=lambda t: model(stds=(1.9, 0.2)))
  assert drive.scene.ground.kerb_now(0)[30:60].max() < 0.05


def test_lines_of_different_lengths_are_one_road():
  short = np.linspace(0.0, 60.0, 17)
  drive = Drive()
  drive.run(1.5, modelV2=lambda t: model(laneLines=[line(-5.1), line(-1.7, short), line(1.7), line(5.1, short)], roadEdges=[line(-6.0, short), line(6.0)]))
  assert drive.scene.ground.known == 1.0 and {one.place for one in drive.scene.ground.lines} >= {0, 1}


@pytest.mark.parametrize("x", [[0.0, 7.0, 14.0, 21.0, 28.0], [0.0, 133.0, 140.0, 150.0, 180.0], [0.0, 5.0, 10.0, 10.0, 20.0, 35.0, 45.0, 60.0],
                               [0.0, 30.0, 131.0, 132.0, 133.0], [131.0, 140.0, 150.0, 160.0, 170.0], [9.0, 8.0, 7.0, 6.0, 5.0], [0.0] * 5,
                               [0.0, 40.0, 40.0, 40.0, 40.0, 80.0]], ids=str)
@pytest.mark.parametrize("sees", [(0.0, 0.0, 0.0, 0.0), (0.9, 0.9, 0.9, 0.9), (0.0, 0.9, 0.0, 0.0)], ids=str)
def test_short_and_doubled_lines_make_no_broken_road(x, sees):
  x = np.array(x)
  bent = 0.002 * x * x
  parts = dict(position=NS(x=x.tolist(), y=bent.tolist()), laneLines=[NS(x=x.tolist(), y=(bent + y).tolist()) for y in (-5.1, -1.7, 1.7, 5.1)],
               roadEdges=[NS(x=x.tolist(), y=(bent + y).tolist()) for y in (-6.0, 6.0)])
  for one in (("position",), ("laneLines",), ("roadEdges",), tuple(parts)):
    drive = Drive()
    with np.errstate(divide="raise", invalid="raise", over="raise"):
      drive.run(1.0, modelV2=lambda t, one=one: model(probs=sees, **{name: parts[name] for name in one}))
      drive.run(0.5, modelV2=lambda t: model())
    assert sound(drive.scene)


def test_the_camera_guesses_a_distance_anew_and_he_is_the_same():
  drive = Drive()
  at = [35.0]
  def frames(seconds):
    out = []
    for _ in range(round(seconds * 20)):
      drive.now += 0.05
      drive.frame += 1
      drive.send("carState", NS(vEgo=10.0, aEgo=0.0, gearShifter="drive"))
      drive.send("modelV2", model())
      drive.data["modelV2"].timestampEof = round((drive.now - 0.06) * 1e9)
      objects = (0x461, drive.now - 0.02, CameraObject(9, at[0], 0.1, 1.8, "car")),
      told = drive.reader.read(drive.data.get, lambda name: drive.stamps.get(name, 0), drive.now, objects)
      drive.scene.update(replace(BLANK, ffsd=told), drive.now)
      out.append([(car.uid, car.x) for car in drive.scene.cars])
    return out
  frames(2.0)
  before = drive.scene.cars[0]
  at[0] = 46.0
  out = frames(3.0)
  assert {uid for frame in out for uid, _x in frame} == {before.uid}
  xs = [frame[0][1] for frame in out]
  assert xs[-1] == pytest.approx(48.0, abs=0.6) and max(b - a for a, b in zip(xs, xs[1:], strict=False)) < 1.5


def test_a_car_does_not_jump_when_the_road_is_not_known_any_more():
  """It is drawn nearer to the middle of its lane; where nobody knows the lanes it goes to its own place, on the ground, also in a turn."""
  drive = Drive(turn=0.1)
  seen = dict(liveTracks=lambda t: NS(), state=dict(radar_points=(RadarPoint("T1", 15.0, 1.1, "liveTracks", relative_speed_mps=0.0),)))
  drive.run(3.0, **seen)
  out = drive.run(3.0, fps=60, **seen, modelV2=None)
  assert drive.scene.ground.known == 0.0
  ys = [frame[2][0][1] for frame in out]
  assert np.abs(np.diff(ys, n=2)).max() < 0.02


def test_a_car_ahead_that_turns_as_we_do_stays_where_it_is_seen():
  drive = Drive(speed=8.0, turn=0.3)
  seen = dict(liveTracks=lambda t: NS(), state=dict(radar_points=(RadarPoint("T1", 12.0, -1.5, "liveTracks", relative_speed_mps=0.0),)))
  drive.run(2.0, **seen, modelV2=None)
  assert max(abs(frame[2][0][1] + 1.5) for frame in drive.run(3.0, **seen, modelV2=None)) < 0.9          # 3 m before it was let turn


def test_a_corner_and_the_gap_in_the_kerb_go_by_together():
  from test_cluster_road import CROSS, middle
  drive = Drive()
  marks = dict(marks=lambda t: message(speed=10.0, center=middle(), leftEdge=[8.0] * 23, rightEdge=[8.0] * 23, **moved(CROSS, (t - 102.1) * 10.0)))
  drive.run(2.6, **marks)
  ground = drive.scene.ground
  for right in (0, 1):
    a, b, opened, _least = max(ground.mouths_now(right), key=lambda span: span[2] * (span[1] - span[0]))
    near, far, _inner = next(side for name, side in ground.roads.items() if name % 2 != right).seen(ground.now)
    assert opened == 1.0 and a - ground.at == pytest.approx(near[0, 0], abs=0.15) and b - ground.at == pytest.approx(far[0, 0], abs=0.15)


def moved(cross, way):
  """The same junction, so much nearer."""
  def nearer(flat):
    return [v - way if i % 2 == 0 else v for i, v in enumerate(flat)]
  return dict(sides=[one | dict(near=nearer(one["near"]), far=nearer(one["far"]), inner=nearer(one["inner"])) for one in cross["sides"]],
              leftOpen=[v - way for v in cross["leftOpen"]], rightOpen=[v - way for v in cross["rightOpen"]])


def test_the_other_modes_road_is_not_worked_out_here_and_comes_back():
  smoother, state = L2.Layout2Smoother(), road(cruise_display_state="engaged")
  for k in range(20):
    full = smoother.update(state, 1.0 + k * 0.05)
  for k in range(20):
    none = smoother.update(state, 2.0 + k * 0.05, False)
  for k in range(20):
    again = smoother.update(state, 3.0 + k * 0.05)
  assert len(full.lanes) == len(again.lanes) == 4 and all(alpha < 0.1 for _points, _style, alpha in none.lanes)
  assert none.path_opacity == full.path_opacity == again.path_opacity == 1.0


def test_a_way_that_comes_back_a_little_is_a_way():
  """Where we stand or turn off sharply the model's way goes back by some decimetres at its end: most of its words at a stop do."""
  way = NS(x=[0.0, 0.1, 0.2, *np.linspace(0.3, 6.0, 20), *np.linspace(5.9, 4.0, 10)], y=[0.0, 0.0, 0.0, *np.linspace(0.0, 4.0, 20), *np.linspace(4.2, 9.0, 10)])
  drive = Drive(speed=3.0)
  drive.run(1.0, modelV2=lambda t: model(position=way))
  assert drive.scene.ground.route.told is not None and drive.scene.ground.known == 1.0


# --- our way ---------------------------------------------------------------------------------------------------------
def test_our_way_stops_where_the_models_jumps_aside_at_the_end_of_a_stop():
  """And keeps every turn that a car can make (the web's test of steadyPath in traverse_pretty.test.mjs)."""
  stop = np.array([[0, 0], [1.2, 0], [4.6, 0.01], [9.8, 0.01], [15.9, 0.02], [21.9, 0.02], [26.2, -0.03], [27.1, 0.1], [27.6, 0.5], [28, 1.29], [28.5, 5.21]])
  assert len(R.steady(stop)) == 8
  a = np.pi / 2 * (np.arange(33) / 32) ** 2
  turn = np.stack([6 * np.sin(a), 6 - 6 * np.cos(a)], axis=1)
  assert len(R.steady(turn)) == 33 and len(R.steady(np.array([[0, 0], [0.1, 0], [0.1, 0.3]]))) in (2, 3) and len(R.steady(np.zeros((0, 2)))) == 0
  # and as the camera goes in it, 1.7 m before the rear axle: right from the start to the side
  for side in (1, -1):
    camera = np.stack([6 * np.sin(a) - 1.7 * (1 - np.cos(a)), side * (6 - 6 * np.cos(a) + 1.7 * np.sin(a))], axis=1)
    assert len(R.steady(camera)) == 33
  assert len(R.steady(np.array([[0, 0], [0.2, 0], [0.4, 0.8], [0.5, 2.0]]))) == 2      # no way of a car that stands
  way = NS(x=stop[:, 0], y=stop[:, 1])
  drive = Drive(speed=8.0)
  drive.run(1.5, modelV2=lambda t: model(position=way))
  route = drive.scene.ground.route
  assert abs(route.at(np.linspace(0.0, 60.0, 30))[:, 1]).max() < 1.0 and route.length < 28.0


def way_seen(scene, ahead):
  """How much of our way is seen so far ahead of the camera, 0..1."""
  points, colors, _first = SC.route(scene, EYE, 1.0)
  x = scene.ground.route.at(SC.PATH_STEPS ** 1.35 * max(2.0, scene.end.value))[:, 0]
  assert len(x) == len(points)
  return float(np.interp(ahead, x, colors[..., 3].max(axis=1), right=0.0)) / 255.0


def test_our_way_ends_at_the_car_ahead_as_he_is_drawn_whatever_speed_he_is_told_to_have():
  drive = Drive()
  drive.run(1.0)
  scene = drive.scene
  scene.cars = [CARS.Seen(5, 30.0, 0.0, 0.0, 1.0, (("car", 1.0),), 1.0, 0.0, True, -22.8)]
  for _ in range(80):
    scene._route_end(0.05)
  assert scene.end.value == pytest.approx(30.0 - RD.BUMPER_M + 0.4, abs=0.1)
  for k in range(40):                         # and goes with him at once
    scene.cars = [replace(scene.cars[0], x=30.0 - 0.3 * k)]
    scene._route_end(0.05)
    assert scene.end.value == pytest.approx(scene.cars[0].x - RD.BUMPER_M + 0.4, abs=0.1)


def test_the_roads_end_hides_our_way_beyond_it_but_not_when_we_go_over_it():
  for end, hidden in ((40.0, True), (2.0, False)):
    drive = Drive(speed=0.0)
    drive.run(3.0, marks=lambda t, end=end: message(center=[-10.0, 0.0, 0.0, 0.0, 100.0, 0.0], roadEnd=end))
    assert drive.scene.ground.end_now()[1] == 1.0
    assert (way_seen(drive.scene, 55.0) < 0.05) == hidden and way_seen(drive.scene, 25.0) > 0.6


def test_without_the_marks_nothing_of_a_junction_stays():
  from test_cluster_road import line as mark_line, middle, side
  junction = dict(marks=lambda t: message(center=middle(), lines=[mark_line(0), mark_line(1)], count=1, index=1, gaps=(17.0, 22.0), roadEnd=42.0,
                                          marks=[mark(1, "stopLine", box(13.0, 13.45, -1.7, 1.7))], sides=[side(1, 17.0, 22.0, -1.8, left=True, r=1.0)]))
  for speed in (0.0, 3.0):
    drive, plain = Drive(speed=speed), Drive(speed=speed)
    drive.run(1.5, **junction)
    assert drive.scene.ground.end_now()[1] == 1.0 and drive.scene.ground.roads
    plain.run(1.5)
    amounts = []
    for _ in range(12):
      drive.run(0.1)
      ground = drive.scene.ground
      amounts.append((ground.amount, max((gap[2] for gap in ground.open_now()), default=0.0), (ground.end_now() or (0.0, 0.0))[1]))
    assert any(0.0 < end < 1.0 for _amount, _gap, end in amounts)       # it goes bit by bit, with all that was painted
    drive.run(3.0)
    plain.run(4.2)
    ground = drive.scene.ground
    assert ground.amount == 0.0 and ground.known == 1.0
    assert not any(gap[2] for gap in ground.open_now()) and ground.end_now() is None
    assert not any(b - a > 0.01 for right in (0, 1) for a, b, _opened, _soft in ground.mouths_now(right))
    assert [way_seen(drive.scene, x) for x in (35.0, 45.0, 55.0)] == pytest.approx([way_seen(plain.scene, x) for x in (35.0, 45.0, 55.0)], abs=0.02)


def test_our_way_goes_when_the_model_does_not_tell_it_any_more():
  for gone in (None, lambda t: model(position=NS(x=[], y=[]))):
    drive = Drive(speed=5.0)
    drive.run(1.5, modelV2=lambda t: model(bend=0.004))
    assert drive.scene.way == 1.0 and way_seen(drive.scene, 20.0) > 0.6
    drive.run(0.4, modelV2=gone)                                       # some words that are lost change nothing
    assert drive.scene.way == 1.0
    ways = []
    for _ in range(40):
      drive.run(0.05, modelV2=gone)
      ways.append(drive.scene.way)
    assert ways[-1] == 0.0 and all(a - b < 0.2 for a, b in zip(ways, ways[1:], strict=False))       # softly
    assert drive.scene.ground.route.told is None and SC.route(drive.scene, EYE, 1.0) is None
    drive.run(1.0)                                                     # and comes again where it is
    assert drive.scene.way == 1.0 and abs(drive.scene.ground.route.at(40.0)[1]) < 0.1


def test_both_sides_of_the_field_go_over_into_the_dark():
  xs = sorted((x, w, one.a, other.a) for x, _y, w, _h, one, other in F.FIELD_SIDES)
  left, right = [v for v in xs if v[0] < R.CENTER_X], [v for v in xs if v[0] > R.CENTER_X]
  assert left[0][0] == R.SIGHT_LEFT - F.FIELD_EDGE and right[-1][0] + right[-1][1] == R.SIGHT_RIGHT + F.FIELD_EDGE
  for side in (left, right):
    assert all(a[0] + a[1] == b[0] and a[3] == b[2] for a, b in zip(side, side[1:], strict=False))        # no gap and no step
  assert left[0][2] == right[-1][3] == 255 and left[-1][3] == right[0][2] == 0
  assert left[-1][0] + left[-1][1] - R.SIGHT_LEFT == F.FIELD_FADE >= 150


def changing(to, told="model", back=False, seconds=4.0, speed=15.0, cars=None, **says):
  """Over to the next lane (to: 1 right) with the model alone. It is not sure of the lines in the midst of it, and has them then where they are
  for a car in the middle of a lane. -> at each frame: how far to the right we are, the lines (their number, lateral 5 m ahead, how much is seen)"""
  width, drive, out = 3.4, Drive(speed), []

  def side(t):
    s = min(1.0, max(0.0, t / seconds))
    return to * width * (0.45 * math.sin(math.pi * s) ** 2 if back else s * s * (3.0 - 2.0 * s))
  start = drive.now + 3.0
  state = {"left_signal": told == "driver" and to < 0, "right_signal": told == "driver" and to > 0} | says

  def lean(t):
    return math.atan2(side(t + 0.05) - side(t - 0.05), 0.1 * speed)

  def sees(at):
    t = at - 0.06 - start
    y, slope, on = side(t), math.tan(lean(t)), 0.0 < t < seconds
    off = y - width * round(y / width)
    sure = abs(off) < 0.3 * width
    offs = [(k - 1.5) * width - (off if sure else 0.0) for k in range(4)]
    lines = [NS(x=X.tolist(), y=(v - (0.4 if on else 1.0) * slope * X).tolist()) for v in offs]
    meta = NS(laneChangeState="laneChangeStarting" if on and told == "model" else "off", laneChangeDirection={1: "right", -1: "left"}[to])
    return model(probs=(0.1, 0.9, 0.9, 0.1) if sure else (0.03,) * 4, stds=(2.0, 2.0), laneLines=lines, meta=meta)
  for _ in range(round((seconds + 6.0) * 20)):
    t = drive.now + 0.05 - start
    drive.turn = -(lean(t + 0.025) - lean(t - 0.025)) / 0.05
    drive.run(0.05, state=state, modelV2=sees)
    ground = drive.scene.ground
    if t < -1.0:
      continue
    drawn, at = ground.want + ground.off, drive.scene.motion.t - start
    lines = {line.uid: (float(np.interp(5.0, np.maximum.accumulate(ground.q[:, 0]), ground.q[:, 1] + drawn[line.row])), line.seen) for line in ground.lines}
    out.append((t, side(at), lean(at), lines, ground.shifted))
    if cars is not None:
      cars.append([(car.x, car.y, car.alpha) for car in drive.scene.cars])
  return out


@pytest.mark.parametrize("told", ["model", "driver", "nobody"])
@pytest.mark.parametrize("to", [1, -1])
def test_the_lines_go_by_to_the_other_side_while_we_change_lanes(to, told):
  frames = changing(to, told)
  assert frames[-1][4] == -to and all(b[4] in (a[4], a[4] - to) for a, b in zip(frames, frames[1:], strict=False))
  crossed = min(frames[0][3], key=lambda uid: abs(frames[0][3][uid][0] - to * 1.7))      # the line that we go over
  for _t, y, slope, lines, _shifted in frames:
    assert crossed in lines and lines[crossed][1] > 0.9
    assert abs(lines[crossed][0] - (to * 1.7 - y - 5.0 * math.tan(slope))) < (1.4 if told == "nobody" else 0.9)
  assert sum(abs(at - side) < 0.3 for side in (-1.7, 1.7) for at, seen in frames[-1][3].values() if seen > 0.9) == 2
  steps = [abs(b[3][crossed][0] - a[3][crossed][0]) for a, b in zip(frames, frames[1:], strict=False)]
  assert max(steps) < 0.12                          # 2.4 m/s


@pytest.mark.parametrize("told, speed", [("model", 5.0), ("model", 6.0), ("model", 15.0), ("model", 25.0), ("driver", 8.0), ("driver", 15.0), ("driver", 25.0)])
@pytest.mark.parametrize("to", [1, -1])
def test_a_lane_change_that_is_given_up_leaves_the_road_where_it_was(to, told, speed):
  frames = changing(to, told, back=True, speed=speed)
  assert not any(frame[4] for frame in frames) and set(frames[-1][3]) >= {uid for uid, (_at, seen) in frames[0][3].items() if seen > 0.9}


@pytest.mark.parametrize("lamp", [1, -1])
@pytest.mark.parametrize("to", [1, -1])
def test_who_is_in_the_blind_spot_is_one_car_beside_ours_while_we_change_lanes(to, lamp):
  cars = []
  changing(to, cars=cars, **{f"{'left' if lamp < 0 else 'right'}_blindspot": True})
  beside = [[lamp * y for x, y, alpha in frame if alpha > 0.05 and x < 5.0] for frame in cars]
  assert sum(map(len, beside)) > 100 and max(map(len, beside)) == 1
  assert min(y for frame in beside for y in frame) > 2.5
  at = [frame[0] for frame in beside if frame]
  assert max(abs(b - a) for a, b in zip(at, at[1:], strict=False)) < 0.35 and at[-1] == pytest.approx(3.4, abs=0.15)


def bend(radius, speed, to=0, sure=0.95, told=False, signal=0, stds=(2.0, 2.0), seconds=8.0):
  """Straight, and from 2 s on round a bend (radius: m, to the right). to: into the next lane from 3 s on, in 4 s. The signal burns from 0.5 s on.
  -> at each frame: s, lanes that we are over, the middle of our lane 20 m ahead and where it is, the lines that are seen, the kerbs' alpha"""
  width, drive, out = 3.4, Drive(speed), []
  grid = 192.0 * (np.arange(33) / 32.0) ** 2           # the model's own places
  start = drive.now + 1.5

  def course(at):
    turn = np.maximum(0.0, at) / radius
    return np.stack([np.minimum(at, 0.0) + radius * np.sin(turn), radius * (1.0 - np.cos(turn))], axis=-1), turn

  def side(t):
    s = min(1.0, max(0.0, (t - 3.0) / 4.0))
    return to * width * s * s * (3.0 - 2.0 * s)

  def pose(t):
    at = speed * (t - 2.0)
    (x, y), turn = course(np.float64(at))
    off, lean = side(t), math.atan2(side(t + 0.05) - side(t - 0.05), 0.1 * speed)
    return np.array([x - math.sin(turn) * off, y + math.cos(turn) * off]), float(turn) + lean

  def ahead(t, off):
    here, turn = pose(t)
    points, turns = course(speed * (t - 2.0) + np.linspace(-20.0, 170.0, 191))
    points = points + off * np.stack([-np.sin(turns), np.cos(turns)], axis=-1) - here
    c, n = math.cos(turn), math.sin(turn)
    seen = points @ np.array([[c, -n], [n, c]])
    keep = np.concatenate([[True], np.diff(np.maximum.accumulate(seen[:, 0])) > 0.01])
    return np.interp(grid, seen[keep, 0], seen[keep, 1])

  def sees(at):
    t = at - 0.06 - start
    lane = round(side(t) / width)
    lines = [NS(x=grid.tolist(), y=ahead(t, (k - 1.5 + lane) * width).tolist()) for k in range(4)]
    off = abs(side(t) - lane * width)
    meta = NS(laneChangeState="laneChangeStarting" if told and 3.0 < t < 7.0 else "off", laneChangeDirection="right" if to > 0 else "left")
    return model(probs=(0.0, sure, sure, 0.0) if off < 0.3 * width else (0.03,) * 4, laneLines=lines, meta=meta, stds=stds)
  for _ in range(round((seconds + 1.5) * 20)):
    t = drive.now + 0.05 - start
    drive.turn = -(pose(t + 0.025)[1] - pose(t - 0.025)[1]) / 0.05
    drive.run(0.05, state={"left_signal": signal < 0 and t > 0.5, "right_signal": signal > 0 and t > 0.5}, modelV2=sees)
    ground = drive.scene.ground
    at = drive.scene.motion.t - start
    drawn = float(np.interp(20.0, np.maximum.accumulate(ground.q[:, 0]), ground.q[:, 1]))
    real = float(np.interp(20.0, grid, ahead(at, round(side(at) / width) * width)))
    out.append((t, ground.shifted, drawn, real, sum(line.seen > 0.5 for line in ground.lines), tuple(ground.kerb)))
  return out


@pytest.mark.parametrize("radius, speed", [(400.0, 25.0), (-400.0, 25.0), (60.0, 9.0), (-60.0, 9.0), (35.0, 6.0)])
@pytest.mark.parametrize("signal", [1, -1])
def test_with_the_signal_on_round_a_bend_we_stay_in_our_lane(signal, radius, speed):
  for t, lanes, drawn, there, lines, _kerb in bend(radius, speed, signal=signal):
    assert t < 0.0 or lanes == 0 and lines == 2 and abs(drawn - there) < 0.6, f"{t:.2f} s: {lanes} lanes, {lines} lines, {drawn:.2f} m for {there:.2f} m"


@pytest.mark.parametrize("told", [True, False])
@pytest.mark.parametrize("radius, speed", [(400.0, 25.0), (-400.0, 25.0), (120.0, 14.0), (-120.0, 14.0)])
@pytest.mark.parametrize("to", [1, -1])
def test_a_lane_change_in_a_bend_is_one_lane(to, radius, speed, told):
  frames = bend(radius, speed, to=to, signal=to, told=told, seconds=11.0)
  assert {lanes for _t, lanes, *_rest in frames} == {0, -to}
  for t, _lanes, drawn, there, _lines, _kerb in frames:
    off = drawn - there
    assert min(abs(off - k * 3.4) for k in (-1, 0, 1)) < 1.3, f"{t:.2f} s: {drawn:.2f} m for {there:.2f} m"
    assert t < 8.5 or abs(off) < 0.4, f"{t:.2f} s: {drawn:.2f} m for {there:.2f} m"


@pytest.mark.parametrize("to", [0, 1])
def test_the_kerbs_stay_while_the_signal_is_on(to):
  frames = bend(1e6, 15.0, to=to, signal=1, told=bool(to), stds=(0.2, 0.2))
  assert min(min(kerb) for t, *_rest, kerb in frames if t > 0.5) > 0.9


def test_lines_that_are_seen_only_when_the_signal_is_on_already_are_drawn():
  drive = Drive(15.0)
  drive.run(2.0, modelV2=lambda t: model(probs=(0.0,) * 4, stds=(2.0, 2.0)))
  drive.run(1.5, state={"right_signal": True}, modelV2=lambda t: model(stds=(2.0, 2.0)))
  assert sum(line.seen > 0.9 for line in drive.scene.ground.lines) == 2


def test_what_is_seen_only_when_the_signal_is_on_already_joins_what_was():
  drive, offs = Drive(15.0), (-5.6, -2.2, 1.2, 4.6)                  # the middle of our lane is 0.5 m to the left of us: that is no quiet road
  drive.run(2.0, modelV2=lambda t: model(probs=(0.0, 0.95, 0.0, 0.0), stds=(2.0, 2.0), offs=offs))
  ground = drive.scene.ground
  assert sum(line.seen > 0.9 for line in ground.lines) == 1 and not any(ground.kerb_told)
  drive.run(3.0, state={"right_signal": True}, modelV2=lambda t: model(stds=(0.1, 0.1), offs=offs))
  drawn = sorted(float((ground.want + ground.off)[line.row, 12]) for line in ground.lines if line.seen > 0.9)
  assert ground.changing.left > 0.0 and drawn == pytest.approx([-1.7, 1.7], abs=0.1) and min(ground.kerb) > 0.9 and ground.shifted == 0
  at = drive.scene.motion.pose.seen(ground.point)
  i = int(np.argmin(np.abs(at[:, 0] - 5.0)))
  assert float(at[i, 1] + ground.want[0, i]) == pytest.approx(-6.0, abs=0.3) and float(at[i, 1] + ground.want[1, i]) == pytest.approx(6.0, abs=0.3)


@pytest.mark.parametrize("prob, std", [(0.125, 1.875), (0.15, 1.8), (0.25, 1.3)])
def test_what_was_hardly_seen_at_first_is_seen_as_well_as_the_model_does_later(prob, std):
  drive, offs = Drive(15.0), (-5.6, -2.2, 1.2, 4.6)
  drive.run(2.0, modelV2=lambda t: model(probs=(0.0, 0.95, 0.0, 0.0), stds=(2.0, 2.0), offs=offs))
  drive.run(0.05, state={"right_signal": True}, modelV2=lambda t: model(probs=(0.0, 0.95, prob, 0.0), stds=(std, std), offs=offs))
  drive.run(3.0, state={"right_signal": True}, modelV2=lambda t: model(probs=(0.0, 0.95, 0.95, 0.0), stds=(0.1, 0.1), offs=offs))
  ground = drive.scene.ground
  assert ground.changing.left > 0.0 and ground.shifted == 0
  assert [line.alpha > 0.95 for line in ground.lines if line.seen > 0.9] == [True, True]
  assert min(float(ground.kerb_now(i).max()) for i in (0, 1)) > 0.9


@pytest.mark.parametrize("every", [0.05, 0.5, 0.7])
def test_lines_that_nobody_sees_any_more_go_also_when_the_pictures_come_seldom(every):
  """The signal burns, and the model has lost the lines for good."""
  drive = Drive(8.0)
  drive.run(2.0, modelV2=lambda t: model(stds=(2.0, 2.0), offs=(-5.6, -2.2, 1.2, 4.6)))
  for _ in range(round(9.0 / every)):
    drive.run(0.05, state={"right_signal": True}, modelV2=lambda t: model(probs=(0.03,) * 4, stds=(2.0, 2.0), offs=(-5.6, -2.2, 1.2, 4.6)))
    if every > 0.05:
      drive.run(every - 0.05, state={"right_signal": True}, modelV2=None)
  assert not any(line.seen > 0.1 for line in drive.scene.ground.lines)


def test_a_road_that_is_all_behind_us_is_not_kept():
  drive = Drive(5.0)
  drive.run(2.0)
  drive.turn = 2.0
  drive.run(0.8, modelV2=None)
  drive.turn = 0.0
  drive.run(1.0, state={"right_signal": True})
  assert drive.scene.ground.known > 0.5 and sound(drive.scene.ground)


def test_with_the_signal_left_on_the_lane_still_gets_its_width():
  drive = Drive(12.0)
  drive.run(2.0, modelV2=lambda t: model(stds=(2.0, 2.0)))
  assert drive.scene.ground.width == pytest.approx(3.4, abs=0.05)
  narrow = dict(offs=(-4.2, -1.4, 1.4, 4.2), stds=(2.0, 2.0))
  drive.run(6.0, state={"right_signal": True}, modelV2=lambda t: model(**narrow))
  ground = drive.scene.ground
  assert ground.changing.left > 0.0 and ground.width == pytest.approx(2.8, abs=0.08)
  drawn = sorted(float((ground.want + ground.off)[line.row, 12]) for line in ground.lines if line.seen > 0.9)
  assert drawn[-1] - drawn[0] == pytest.approx(2.8, abs=0.1)


# --- whom only the Jetson sees ---------------------------------------------------------------------------------------
def looks(*who, speed=10.0):
  """roadMarks with others: (id, kind, x at first, y, his speed), seen by a Jetson six times a second"""
  begin = []

  def words(at):
    begin.append(at) if not begin else None
    t = begin[0] + math.floor((at - begin[0]) / 0.15) * 0.15
    ahead = [dict(id=n, kind=kind, x=x + (v - speed) * (t - begin[0]), y=y, speed=v, across=0.0) for n, kind, x, y, v in who]
    return message() | {"others": [one for one in ahead if one["x"] > 0.5], "othersEof": round((t - 0.12) * 1e9)}
  return words


def test_a_car_without_sensors_shows_whom_the_jetson_sees():
  drive = Drive()
  drive.run(1.0)
  out = drive.run(4.0, marks=looks((1, "car", 30.0, 3.4, 12.0), (2, "truck", 50.0, -3.4, 10.0), (3, "ped", 45.0, 6.0, 0.0)))
  who = sorted((max(car.kinds, key=lambda k: k[1])[0], round(car.y / 3)) for car in drive.scene.cars if car.alpha > 0.9)
  assert who == [("car", 1), ("ped", 2), ("truck", -1)]
  car = min((car for car in drive.scene.cars if car.y > 0 and car.speed > 0), key=lambda car: abs(car.x - 38.0))
  assert car.x == pytest.approx(30.0 + 2.0 * 4.0, abs=1.5) and car.speed == pytest.approx(2.0, abs=1.0)
  rows = [[c for c in frame[2] if c[1] > 2.0 and c[1] < 4.5] for frame in out[-40:]]
  steps = [b[0][0] - a[0][0] for a, b in zip(rows, rows[1:], strict=False)]
  assert all(0.0 < step < 0.25 for step in steps)                      # 2 m/s at 20 pictures a second: 0.1 m
  assert not shown(drive.run(3.0))                                     # nobody looks any more


def test_whom_a_sensor_knows_is_drawn_once_and_where_the_sensor_says():
  """The Jetson is a tenth off, and to the side of him is another one that only it sees."""
  drive = Drive()
  radar = dict(liveTracks=lambda t: NS(), state=dict(radar_points=(RadarPoint("T7", 40.0, 0.0, "liveTracks", relative_speed_mps=0.0),)))
  drive.run(2.0, **radar)
  out = drive.run(4.0, marks=looks((1, "car", 46.0, 0.2, 10.0), (2, "car", 41.0, 3.5, 10.0)), **radar)
  assert all(sum(car[2] > 0.0 for car in frame[2]) <= 2 for frame in out)
  one, other = sorted(shown(out), key=lambda car: abs(car[1]))
  assert one[0] == pytest.approx(40.0 + CARS.BUMPER_M, abs=1.0) and other[1] == pytest.approx(3.4, abs=0.6)
  # the radar loses him: he goes on, and is still one
  out = drive.run(3.0, marks=looks((1, "car", 46.0, 0.2, 10.0), (2, "car", 41.0, 3.5, 10.0)), liveTracks=lambda t: NS())
  assert all(sum(car[2] > 0.5 for car in frame[2]) == 2 for frame in out)


def facing(told, who, seconds=5.0, speed=10.0, **say):
  """How each is drawn picture by picture: degrees to the right of our way, for those that have come. told(t, i): what more is said of who i"""
  drive, base, out = Drive(speed=speed), looks(*who, speed=speed), []

  def words(at):
    said = base(at)
    return said | {"others": [one | told(at, one["id"]) for one in said["others"]]}
  for _ in range(round(seconds / 0.05)):
    drive.run(0.05, marks=words, **say)
    out.append({car.x: math.degrees(math.atan2(car.right, car.ahead)) for car in drive.scene.cars if car.alpha > 0.3})
  return [list(frame.values()) for frame in out if frame]


@pytest.mark.parametrize("faces, x, y, own", [(1, 30.0, 3.4, 12.0), (1, 25.0, 3.4, 0.0), (-1, 70.0, -3.6, -4.0), (-1, 40.0, -3.6, 9.0)])
def test_who_faces_us_or_our_way_does_not_turn_round(faces, x, y, own):
  """whatever his speed is said to be: that is not known well"""
  shake = np.random.default_rng(3).normal(0.0, 2.5, 400)
  drawn = facing(lambda t, i: dict(faces=faces, speed=own + shake[int(t * 6.0) % 400], across=0.4 * shake[int(t * 6.0 + 200) % 400]), [(1, "car", x, y, own)])
  off = np.abs(np.array([d for frame in drawn for d in frame]))
  assert len(off) > 40 and ((off < 25.0).all() if faces > 0 else (off > 155.0).all())


def test_who_is_taken_for_one_of_ours_at_first_does_not_spin():
  """Then he is told the other way round, and that is right: he is drawn so at once, and does not swing round across the road."""
  begin = []

  def told(t, _i):
    begin.append(t) if not begin else None
    return dict(faces=1 if t - begin[0] < 1.5 else -1)
  drawn = np.array([frame[0] for frame in facing(told, [(1, "car", 75.0, -3.6, -4.0)])])
  assert abs(drawn[0]) < 25.0 and abs(drawn[-1]) > 155.0 and not ((np.abs(drawn) > 25.0) & (np.abs(drawn) < 155.0)).any()
  assert (np.abs(np.diff(np.abs(drawn))) > 90.0).sum() == 1


@pytest.mark.parametrize("across", [6.0, -6.0])
def test_who_crosses_is_seen_from_the_side(across):
  drive, looked = Drive(speed=0.0), []

  def words(at):
    looked.append(at) if not looked else None
    t = at - looked[0]
    return message() | {"others": [dict(id=1, kind="car", x=25.0, y=across * (t - 2.0), speed=0.0, across=across, faces=0)],
                        "othersEof": round((at - 0.12) * 1e9)}
  drive.run(2.0, marks=words, carState=lambda t: NS(vEgo=0.0, aEgo=0.0, gearShifter="drive"))
  car, = (car for car in drive.scene.cars if car.alpha > 0.9)
  assert math.degrees(math.atan2(car.right, car.ahead)) == pytest.approx(math.copysign(90.0, across), abs=20.0)


@pytest.mark.parametrize("own", [0.0, 8.0])
@pytest.mark.parametrize("faces, his, ahead", [(-1, 0.0, -1.0), (1, 0.0, 1.0), (0, 0.0, 1.0), (-1, 6.0, 1.0), (1, -6.0, -1.0)])
def test_who_stands_faces_as_the_jetson_sees_him_also_where_the_radar_knows_him(own, faces, his, ahead):
  drive, base = Drive(speed=own), looks((1, "car", 41.5, -3.4, his), speed=own)
  begin = drive.now

  def words(at):
    said = base(at)
    return said | {"others": [one | dict(faces=faces) for one in said["others"]]}
  drive.run(3.2, marks=words, liveTracks=lambda t: NS(), state=lambda t: dict(radar_points=(      # his looks alone turn him round after 2 s
    RadarPoint("T7", 40.0 + (his - own) * (t - begin), -3.4, "liveTracks", relative_speed_mps=his - own),)))
  car, = (car for car in drive.scene.cars if car.alpha > 0.9)
  assert car.ahead == pytest.approx(ahead, abs=0.05)


def yellow(place, **changes):
  return lambda at: message(lines=[dict(place=place, style="solid", color="yellow", edge=False, alpha=1.0, seen=True)], **changes)


@pytest.mark.parametrize("y, ahead", [(-3.4, -1.0), (3.4, 1.0)])
def test_who_stands_on_the_other_side_of_the_center_line_looks_the_other_way(y, ahead):
  """When the Jetson is not sure which way he looks, and says now this and now that: he does not turn round and round."""
  drive, base = Drive(speed=5.0), looks((1, "car", 45.0, y, 0.0), speed=5.0)
  words = yellow(0)

  def told(at):
    said = base(at)
    return words(at) | {k: said[k] for k in ("othersEof",)} | {"others": [one | dict(faces=1 if int(at * 1.25) % 2 else -1) for one in said["others"]]}
  drive.run(1.0, marks=words)
  heads = []
  for _ in range(50):
    drive.run(0.1, marks=told)
    heads += [car.ahead for car in drive.scene.cars if car.alpha > 0.5]
  assert len(heads) > 30 and np.allclose(heads, ahead, atol=0.1)


@pytest.mark.parametrize("sure, others, cars", [(0.98, (), 1), (0.6, (), 0), (0.6, ((1, "car", 30.0, 0.0, 10.0),), 1)])
def test_a_lead_that_the_model_guesses_is_nobody_unless_the_jetson_sees_him(sure, others, cars):
  drive = Drive()
  said = dict(detected_vehicles=(replace(LEAD, label="M1", source="modelV2.leadsV3", probability=sure),))
  drive.run(1.0, marks=looks(*others))
  assert len(shown(drive.run(3.0, marks=looks(*others), state=said))) == cars


def test_one_who_stops_before_us_stays_while_only_the_radar_tells_of_him():
  """what stands is told by the radar of any post as well: but he was somebody. After a while he is no better than those"""
  drive = Drive(speed=0.0)
  drive.run(1.0)
  def point(speed):
    return dict(liveTracks=lambda t: NS(), state=dict(radar_points=(RadarPoint("T7", 8.0, 0.0, "liveTracks", relative_speed_mps=speed),)))
  assert len(shown(drive.run(2.0, marks=looks((1, "car", 9.0, 0.0, 0.0), speed=0.0), **point(0.0)))) == 1
  out = drive.run(4.5, **point(0.0))
  assert all(sum(car[2] > 0.9 for car in frame[2]) == 1 for frame in out)
  assert not shown(drive.run(5.0, **point(0.0)))


@pytest.mark.parametrize("y", [1.5, -1.5])
def test_who_is_beside_us_is_not_in_our_car(y):
  """Where nothing is known of lanes nobody else puts him into his"""
  drive, bare = Drive(), dict(modelV2=lambda t: model(probs=(0.0, 0.0, 0.0, 0.0), stds=(2.0, 2.0)))
  drive.run(1.0, **bare)
  say = looks((1, "car", 9.0, y, 7.6))
  drive.run(4.0, marks=lambda at: say(at) | dict(lines=[], center=[], laneCount=0, laneIndex=0), **bare)
  car, = (car for car in drive.scene.cars if car.alpha > 0.5)
  assert -4.0 < car.x < 3.0 and abs(car.y) > 2.0 and car.y * y > 0
  ahead = Drive()
  out = ahead.run(3.0, liveTracks=lambda t: NS(), state=dict(radar_points=(RadarPoint("T7", 3.0, 0.4, "liveTracks", relative_speed_mps=0.0),)))
  assert abs(shown(out)[0][1]) < 0.7                                   # one right before us stays there


def test_a_parked_car_that_the_radar_knows_does_not_stand_across_the_road():
  """obliquely beside the way he fills as wide a box as one that crosses: faces 0"""
  drive, base = Drive(speed=3.0), looks((1, "car", 26.0, 2.6, 0.0), speed=3.0)
  begin = drive.now

  def words(at):
    said = base(at)
    return said | {"others": [one | dict(faces=0) for one in said["others"]]}
  drive.run(4.0, marks=words, liveTracks=lambda t: NS(), state=lambda t: dict(radar_points=(
    RadarPoint("T7", 25.0 - 3.0 * (t - begin), 2.6, "liveTracks", relative_speed_mps=-3.0),)))
  car, = (car for car in drive.scene.cars if car.alpha > 0.9)
  assert abs(car.ahead) > 0.9

def crossing(speed, slant=90.0, x=20.0, y=-6.0):
  """Our car stands, and another one crosses our way at so many degrees, only the Jetson sees him. speed: his, of the seconds. -> how he is
  drawn picture by picture, degrees to the right"""
  drive, begun, out = Drive(speed=0.0), [], []
  c, s = math.cos(math.radians(slant)), math.sin(math.radians(slant))

  def words(at):
    begun.append(at) if not begun else None
    t = at - 0.12 - begun[0]
    way, v = sum(speed(0.01 * i) for i in range(int(t * 100.0))) * 0.01, speed(max(0.0, t))
    he = dict(id=1, kind="car", x=x + way * c, y=y + way * s, speed=v * c, across=v * s, faces=0)
    return message() | {"others": [he], "othersEof": round((at - 0.12) * 1e9)}
  for _ in range(100):
    drive.run(0.05, marks=words, carState=lambda t: NS(vEgo=0.0, aEgo=0.0, gearShifter="drive"))
    out += [math.degrees(math.atan2(car.right, car.ahead)) for car in drive.scene.cars if car.alpha > 0.3 and abs(car.y) < 12.0]
  return np.array(out)


@pytest.mark.parametrize("slow", [0.6, 1.9, 2.1, 3.0, 5.0])
@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_who_crosses_is_seen_from_the_side_however_fast(slow, sign):
  drawn = crossing(lambda t: slow, slant=90.0 * sign, y=-6.0 * sign)
  assert len(drawn) > 30 and np.abs(drawn - 90.0 * sign).max() < 10.0


def test_who_crosses_and_drives_off_does_not_look_along_the_road():
  drawn = crossing(lambda t: 0.5 + 1.5 * t, y=-8.0)
  assert len(drawn) > 50 and np.abs(drawn - 90.0).max() < 10.0


def test_who_crosses_at_a_slant_goes_over_to_his_way_from_straight_across():
  drawn = crossing(lambda t: 0.5 + 1.5 * t, slant=60.0, y=-8.0)
  assert drawn[0] > 80.0 and drawn[-1] == pytest.approx(60.0, abs=5.0) and 55.0 < drawn.min() and drawn.max() < 95.0


def test_one_whom_a_sensor_knows_and_the_jetson_tells_twice_is_one():
  drive = Drive()
  radar = dict(liveTracks=lambda t: NS(), state=dict(radar_points=(RadarPoint("T7", 30.0, 3.4, "liveTracks", relative_speed_mps=0.0),)))
  drive.run(1.0, **radar)
  out = drive.run(4.0, marks=looks((1, "car", 30.5, 3.4, 10.0), (2, "car", 32.0, 3.0, 10.0)), **radar)
  assert all(sum(car[2] > 0.0 for car in frame[2]) <= 1 for frame in out) and len(shown(out)) == 1


def test_the_lead_is_not_drawn_a_second_time():
  drive = Drive()
  state = dict(detected_vehicles=(LEAD,))
  out = drive.run(4.0, radarState=lambda t: NS(), state=state, marks=looks((1, "car", 34.0, 0.0, 10.0)))
  assert all(sum(car[2] > 0.0 for car in frame[2]) <= 1 for frame in out) and len(shown(out)) == 1


@pytest.mark.parametrize("bad", [dict(x=NAN), dict(y=float("inf")), dict(speed=400.0), dict(across=NAN), dict(kind="ufo"), dict(x=-3.0)])
def test_one_whom_the_jetson_tells_badly_does_not_stop_the_others(bad):
  sound_one, words = looks((1, "car", 30.0, 3.4, 10.0)), None

  def words(at):
    said = sound_one(at)
    return said | {"others": [said["others"][0] | {"id": 9} | bad, *said["others"]]}
  drive = Drive()
  assert len(shown(drive.run(3.0, marks=words))) == 1 and sound(drive.scene)


def test_the_custom_cluster_shows_whom_the_jetson_sees_and_nobody_twice(monkeypatch):
  """ClusterHudDisplayMode 3"""
  monkeypatch.setattr(L2, "time", NS(monotonic=lambda: 50.0))
  say = message() | {"timestampEof": round(49.9e9), "othersEof": round(49.8e9), "others": [
    dict(id=1, kind="car", x=33.0, y=0.1, speed=10.0, across=0.0), dict(id=2, kind="truck", x=30.0, y=3.5, speed=10.0, across=0.0),
    dict(id=3, kind="car", x=25.0, y=-3.5, speed=-12.0, across=0.0), dict(id=4, kind="ped", x=12.0, y=5.0, speed=0.0, across=0.0)]}
  state = replace(BLANK, speed_kph=36.0, detected_vehicles=(), radar_points=(RadarPoint("T7", 30.0, 0.0, "liveTracks", absolute_speed_kph=36.0),),
                  road_marks=M.read_message(say, 50.0, 0.1, 50.0))
  cars = {car.key: car for car in L2.car_candidates(state)}
  assert set(cars) == {"T7", "v2", "v3", "v4"}                          # the first one is the radar's
  assert cars["v2"].kind == "truck" and cars["v4"].kind == "ped" and cars["v3"].forward_m == pytest.approx(25.0 - 1.52 - 22.0 * 0.2, abs=0.3)
  monkeypatch.setattr(L2, "time", NS(monotonic=lambda: 51.0))
  assert {car.key for car in L2.car_candidates(state)} == {"T7"}     # a second later it is no news any more


@pytest.mark.parametrize("speed, faces, oncoming", [(0.0, -1, True), (0.4, -1, True), (0.0, 1, False), (0.0, 0, False), (8.0, -1, False), (-8.0, 1, True)])
def test_the_custom_cluster_shows_who_stands_as_the_jetson_sees_him_also_with_a_radar_point(monkeypatch, speed, faces, oncoming):
  """How fast a sensor says that he goes tells which way he faces; where that is nothing, the Jetson does."""
  clock, view = NS(now=50.0), L2.Layout2Smoother()
  monkeypatch.setattr(L2, "time", NS(monotonic=lambda: clock.now))
  for i in range(60):
    clock.now = 50.0 + i / 30.0
    say = message() | {"timestampEof": round((clock.now - 0.1) * 1e9), "othersEof": round((clock.now - 0.1) * 1e9), "others": [
      dict(id=1, kind="car", x=20.0 + L2.SEEN_BUMPER_M, y=-3.4, speed=0.0, across=0.0, faces=faces)]}
    state = replace(BLANK, speed_kph=0.0, detected_vehicles=(), radar_points=(RadarPoint("T7", 20.0, -3.4, "liveTracks", absolute_speed_kph=speed * 3.6),),
                    road_marks=M.read_message(say, clock.now, 0.1, clock.now))
    view.update(state, clock.now)
  car, = view.cars.values()
  assert car.vis == 1.0 and car.oncoming is oncoming
  assert [one.oncoming for one in L2.scene_cars(state)] == [oncoming]


# --- a lane that begins, and one that ends ---------------------------------------------------------------------------
PLAIN = {"modelV2": lambda t: model(offs=(-1.5 * WIDTH, -0.5 * WIDTH, 0.5 * WIDTH, 1.5 * WIDTH))}


def painted(scene):
  """[(whether dashed, whether yellow, x, y, alpha)] of all lines that are drawn, as bright as they are in the middle of the road."""
  drawn = SC.Drawn()
  SC.lines(scene, EYE, SC.solid_rows(scene, EYE), drawn)
  return [(dashes, color[2] < 0.5 * color[0], p[:, 0], p[:, 1], alpha / R.aside(EYE, p[:, 1]))
          for dashes, lines in ((False, drawn.solid), (True, drawn.dashed)) for p, alpha, color, _most in lines]


def past_a_pocket(drive, start, seconds, frame, fps=50, words=pocket, **more):
  """Up to where a lane opens, start m ahead at first, and past it. frame(how far it is still away) is called at each picture."""
  begun = drive.now
  say = PLAIN | {"marks": lambda at: message(speed=drive.speed, lines=words(start - drive.speed * (at - 0.1 - begun)))} | more
  for _ in range(round(seconds * fps)):
    drive.run(1.0 / fps, fps=fps, **say)
    frame(start - drive.speed * (drive.scene.motion.t - begun))


@pytest.mark.parametrize("off", [0.0, 0.5])
def test_a_lane_that_opens_stays_on_the_ground_and_comes_and_goes_softly(off):
  drive, frames, told, wrong = Drive(20.0), [], [], np.random.default_rng(3)
  drive.run(2.0, **PLAIN, marks=lambda _t: message(speed=20.0, lines=pocket(99.0)))

  def frame(z):
    if any(line.course is not None and line.course.bends for line in drive.scene.ground.lines):
      told.append(drive.now)
    frames.append((z, drive.now - told[0] - 0.05 if told else -1.0, painted(drive.scene)))
  past_a_pocket(drive, 60.0, 6.0, frame, words=lambda z: pocket(z, lambda: wrong.uniform(-off, off)))
  steady_pocket([one for one in frames if one[0] > -40.0], 1.0, 0.02, off)
  ground = drive.scene.ground
  assert sorted(line.place for line in ground.lines) == [-1, 0, 1] and not ground.courses()
  assert all(line.styles == {"dashed" if line.place == 0 else "solid": 1.0} for line in ground.lines)


def test_the_dashes_of_a_line_that_begins_are_level_with_the_others():
  drive = Drive(20.0)

  def begins(t):
    return 20.0 - 20.0 * (t - 102.9)
  drive.run(3.0, **PLAIN, marks=lambda t: message(speed=20.0, lines=[said_line(0, "dashed", begin=begins(t - 0.1), end=1000.0), said_line(1, "dashed")]))
  one, other = ([line for line in painted(drive.scene) if line[0] and np.median(line[3]) * side > 0.0] for side in (-1.0, 1.0))
  assert len(one) == len(other) == 1 and np.abs(one[0][2] - other[0][2]).max() < 1e-9
  x, a, b, at = one[0][2], one[0][4], other[0][4], begins(drive.scene.motion.t)
  assert (a[x < at - 1.0] == 0.0).all() and np.allclose(a[x > at + 1.0], b[x > at + 1.0]) and b[x < at - 1.0].max() > 0.9


def test_a_lane_is_there_only_where_its_lines_are():
  """In the pocket's lane nobody is pulled into its middle before it is there, and in the one that ends not behind its end."""
  drive = Drive(0.0)
  lines = [said_line(-1, "solid", "yellow", bends=[20.0, 40.0, WIDTH, 0.0]), said_line(0, "dashed", begin=36.0, end=1000.0),
           said_line(1, "dashed", begin=-1000.0, end=50.0), said_line(2, edge=True, bends=[30.0, 60.0, 0.0, -WIDTH])]
  drive.run(3.0, **PLAIN, marks=lambda _t: message(lines=lines))
  has = drive.scene.ground.has_lane
  assert [has(-1, x) for x in (5.0, 25.0, 45.0)] == [False, False, True]
  assert [has(1, x) for x in (5.0, 25.0, 45.0, 70.0)] == [True, True, True, False] and all(has(0, x) for x in (5.0, 45.0)) and not has(3, 5.0)


def test_the_models_line_is_not_drawn_beside_one_that_is_told_there():
  drive = Drive(20.0)
  drive.run(1.0, **PLAIN, marks=lambda _t: message(speed=20.0, lines=pocket(99.0)))
  seen = []
  past_a_pocket(drive, 44.0, 2.0, lambda z: seen.append([line for line in drive.scene.ground.lines if line.seen > 0.01]), words=lambda z: pocket(z)[::2])
  assert all(len(lines) <= 3 for lines in seen) and {line.place for line in seen[60]} == {-1, 1}


def test_without_the_marks_a_shape_goes_softly_and_nothing_slides():
  """The Jetson is silent in the middle of it: the model's lines take over."""
  drive, seen = Drive(10.0), []
  drive.run(1.0, **PLAIN, marks=lambda _t: message(speed=10.0, lines=pocket(99.0)))
  past_a_pocket(drive, 30.0, 1.0, lambda z: None)
  drive.marks = None
  for _ in range(150):
    drive.run(0.02, fps=50, **PLAIN)
    near = [(float(np.interp(4.0, x, y)), float(np.interp(4.0, x, alpha))) for dashed, _yellow, x, y, alpha in painted(drive.scene) if not dashed]
    seen.append(sum(alpha for y, alpha in near if abs(y + 0.5 * WIDTH) < 0.15))
    assert all(min(abs(abs(y) - 0.5 * WIDTH), abs(abs(y) - 1.5 * WIDTH)) < 0.2 for y, alpha in near if alpha > 0.05)
  assert seen[-1] > 0.9 and min(seen) > 0.5 and np.abs(np.diff(seen)).max() < 0.12 and not drive.scene.ground.courses()


@pytest.mark.parametrize("to", [1, -1])
def test_we_change_lanes_beside_a_lane_that_opens(to):
  """From the middle of the line on the message counts from the next lane: what bends goes on to do so where it is on the ground."""
  drive, seen, speed = Drive(10.0), [], 10.0
  drive.run(1.5, **PLAIN, marks=lambda _t: message(speed=speed, lines=pocket(40.0)))
  begun = drive.now

  def side(t):
    s = min(1.0, max(0.0, t - 0.5) / 3.0)
    return to * WIDTH * s * s * (3.0 - 2.0 * s)

  def words(at):
    y, z = side(at - 0.1 - begun), 40.0 - speed * (at - 0.1 - begun)
    over = round(y / WIDTH)
    lines = [{**one, "place": one["place"] - over} for one in pocket(z)]
    return message(speed=speed, lines=lines, center=[v for x in range(-10, 101, 5) for v in (float(x), WIDTH * over - y)])
  for _ in range(250):
    drive.run(0.02, fps=50, marks=words, modelV2=lambda _t: model(probs=(0.1,) * 4), state={"left_signal": to < 0, "right_signal": to > 0})
    ground = drive.scene.ground
    seen.append([line.uid for line in ground.lines if line.course is not None and line.course.bends])
  assert all(len(uids) == 1 for uids in seen) and len({uid for uids in seen for uid in uids}) == 1      # the same line all the while
  assert not any(line.past for line in ground.lines)
  assert [line.place for line in ground.lines if line.course is not None and line.course.bends] == [-1 - to]


def test_hatches_are_fainter_than_other_paint_and_stay_sharp():
  most = {}
  for speed in (0.0, 20.0):
    for kind in ("hatch", "symbol"):
      drive = Drive(speed)

      def words(t, kind=kind, speed=speed):
        x = 10.0 + speed * (102.0 - (t - 0.1))
        return message(speed=speed, lines=pocket(99.0), marks=[mark(7, kind, box(x, x + 0.45, -4.0, -2.0), "yellow")])
      drive.run(2.0, **PLAIN, marks=words)
      most[speed, kind] = SC.marks(drive.scene, EYE)[1][..., 3].max() / 255.0
  assert most[0.0, "hatch"] == pytest.approx(M.FAINT["hatch"] * most[0.0, "symbol"], abs=0.01) and 0.6 < most[0.0, "hatch"] < 0.75
  assert most[20.0, "hatch"] > 0.95 * most[0.0, "hatch"] and most[20.0, "symbol"] < 0.8 * most[0.0, "symbol"]


def hatched(x0, x1, z, off, aside, along):
  """Stripes and the rim of hatched ground left of our left line, whose places lie still on the ground: z m ahead of us. The road's middle is told off m
  to the right, how far the ground reaches aside m wrong, and all of it along m too far ahead."""
  near, far = off - 0.5 * WIDTH - 0.05, off - 0.5 * WIDTH - 2.2 + aside
  out = [mark(int(x), "hatch", [v + z + along if i % 2 == 0 else v for i, v in enumerate((x, near, x + 0.4, near, x - 1.8, far + 0.07, x - 2.2, far + 0.07))],
              "yellow") for x in np.arange(x0, x1, 2.5)]
  return out + [mark(1000 + int(x), "hatch", box(x + z + along, x + 5.0 + z + along, far - 0.08, far + 0.08), "yellow") for x in np.arange(x0, x1, 5.0)]


def test_hatches_begin_at_their_line_and_their_rim_is_one_whatever_is_told():
  """Every message puts the road, how wide the ground is and where its stripes are a little elsewhere."""
  drive, rng, start = Drive(12.0), np.random.default_rng(3), None
  worst, step, seen, before = 0.0, 0.0, 0, {}

  def words(t):
    off, aside, along = rng.uniform(-0.3, 0.3), rng.uniform(-0.2, 0.2), rng.uniform(-0.3, 0.3)
    center = [v for x in range(-10, 101, 5) for v in (float(x), off)]
    return message(speed=12.0, lines=[said_line(0, "solid", "yellow"), said_line(1, "dashed")], center=center,
                   marks=hatched(0.0, 80.0, 20.0 - 12.0 * (t - 0.1 - start), off, aside, along))
  start = drive.now
  for i in range(200):
    drive.run(0.02, fps=50, **PLAIN, marks=words)
    ground, paint = drive.scene.ground, drive.scene.ground.paint
    if i < 30:
      continue
    yellow = next(line for line in ground.lines if line.place == 0)
    s = np.arange(ground.first + 1, ground.first + 40, 0.05) * RD.STEP_M
    at = ground.sample(s)
    line = at.p + at.n * at.along(ground.beside_now()[yellow.row])[:, None]
    for k, name, corners in zip(paint.hatch.tolist(), [paint.names[k] for k in paint.hatch], paint.corners, strict=True):
      p = ground.now.seen(corners)
      if not -8.0 < p[:, 0].min() < p[:, 0].max() < 45.0 or not isinstance(name, int):
        continue
      if name < 1000:
        away = np.hypot(*(line - p[0]).T).min()
        worst, seen = max(worst, abs(away - 0.05)), seen + 1
      elif paint.beside[k, 1] >= 0:
        after = ground.now.seen(paint.corners[paint.hatch.tolist().index(paint.beside[k, 1])])
        assert np.abs(p[[1, 2]] - after[[0, 3]]).max() < 0.02          # its pieces touch
      if name in before:
        step = max(step, float(np.abs(corners - before[name]).max()))
      before[name] = corners
  assert seen > 1000 and worst < 0.03
  assert step < 0.06                                                  # a frame, on the ground: what was told moves nothing at once


def test_a_line_that_goes_leaves_its_hatches_where_they_are():
  drive = Drive(0.0)
  said = [said_line(0, "solid", "yellow"), said_line(1, "dashed")]
  drive.run(1.5, **PLAIN, marks=lambda _t: message(lines=said, marks=hatched(0.0, 40.0, 0.0, 0.0, 0.0, 0.0)))
  was = drive.scene.ground.paint.corners.copy()
  drive.run(0.6, modelV2=lambda _t: model(probs=(0.0,) * 4), marks=lambda _t: message(lines=said[1:], center=[-10.0, 0.0, 100.0, 0.0]))
  drive.run(0.04, **PLAIN, marks=lambda _t: message(lines=said[1:], marks=hatched(0.0, 40.0, 0.0, 0.0, 0.0, 0.0)))
  assert len(drive.scene.ground.paint.corners) and np.abs(drive.scene.ground.paint.corners[:3] - was[:3]).max() < 0.05


@pytest.mark.parametrize("center", [[], [v for x in range(-10, 101, 5) for v in (float(x), 0.007 * max(0.0, x) ** 2)]], ids=["no way", "another road"])
def test_hatches_that_go_one_by_one_while_the_road_is_lost(center):
  """The finder begins anew: it tells no way any more, or one that runs elsewhere, and its hatches fade by and by. Then the road is there again."""
  drive, whole, before, step, counts = Drive(0.0), hatched(0.0, 40.0, 0.0, 0.0, 0.0, 0.0), {}, 0.0, []
  there = dict(lines=[said_line(0, "solid", "yellow"), said_line(1, "dashed")])
  arrow = [mark(5000, "arrow", [12.0, -0.1, 14.0, -0.1, 14.0, -0.4, 16.0, 0.0, 14.0, 0.4, 14.0, 0.1, 12.0, 0.1])]      # it stays
  whole = whole + arrow
  aside = hatched(0.0, 40.0, 0.0, 0.0, 0.2, 0.0)                          # and tells them a little elsewhere
  drive.run(1.5, **PLAIN, marks=lambda _t: message(**there, marks=whole))
  lost = [aside[1:], aside[3:], aside[3:18], aside[4:14], aside[4:14], aside[6:9], aside[7:9], *[[]] * 10]
  for words in [*(there | dict(center=center) | dict(marks=marks + arrow) for marks in lost), *(there | dict(marks=whole) for _ in range(20))]:
    for _ in range(5):
      drive.run(0.02, fps=50, **PLAIN, marks=lambda _t, words=words: message(**words))
      paint = drive.scene.ground.paint
      assert len(paint.corners) == len(paint.hatch) and sound(drive.scene)
      now = {paint.uids[k]: corners for k, corners in zip(paint.hatch.tolist(), paint.corners, strict=True)}
      step = max([step, *(float(np.abs(corners - before[k]).max()) for k, corners in now.items() if k in before)])
      before = now
      counts.append(len(now))
  assert min(counts) < 6 and counts[-1] == len(whole) - 1
  told = {mark["id"]: np.array(mark["xy"]).reshape(-1, 2) for mark in whole}
  assert max(np.abs(drive.scene.ground.now.seen(paint.corners[j]) - told[paint.names[k]]).max() for j, k in enumerate(paint.hatch.tolist())) < 0.05
  assert step < 0.06                                                       # a frame, on the ground


@pytest.mark.parametrize("bad", [dict(bends=[20.0, 10.0, 3.5, 0.0]), dict(bends=[10.0, NAN, 3.5, 0.0]), dict(begin=NAN), dict(end=math.inf),
                                 dict(begin=1e300, end=1e301), dict(bends=[1e30, 1e31, 3.5, 0.0])], ids=str)
def test_a_line_told_badly_does_not_stop_the_road(bad):
  drive = Drive()
  drive.run(1.0, **PLAIN, marks=lambda _t: message(lines=[said_line(0, **bad), said_line(1)]))
  assert sound(drive.scene) and [line.course is None for line in drive.scene.ground.lines if line.place in (0, 1)][:2] == [True, True]


# --- who is right beside us, seen through our windows ----------------------------------------------------------------
def through_the_window(left=False, right=False):
  return lambda at: message() | {"besideEof": round((at - 0.2) * 1e9), "leftBeside": left, "rightBeside": right}


def test_who_is_seen_through_our_window_drives_beside_us_without_the_lamps_glow():
  drive = Drive(speed=15.0)
  drive.run(1.0)
  drive.run(2.0, marks=through_the_window(left=True))
  car, = (car for car in drive.scene.cars if car.alpha > 0.9)
  assert -5.0 < car.x < -1.0 and car.y == pytest.approx(-3.4, abs=0.5) and car.glow == 0.0
  drive.run(1.0, marks=through_the_window(left=True), state=dict(left_blindspot=True, left_blindspot_state="beside"))
  again, = (car for car in drive.scene.cars if car.alpha > 0.9)
  assert again.uid == car.uid and again.glow > 0.9                     # the lamp tells of the same one
  assert not shown(drive.run(2.0, marks=through_the_window()))
  assert not shown(drive.run(2.0, marks=lambda at: through_the_window(right=True)(at) | {"besideEof": round((at - 1.5) * 1e9)}))       # long ago
  late = {"timestampEof": round(49.5e9), "besideEof": round(49.1e9), "leftBeside": False, "rightBeside": True}
  assert M.read_message(message() | late, 50.0, 0.5, 50.0).beside_at == pytest.approx(49.1)      # by when he was seen, not by the road's picture


def test_a_car_that_a_sensor_knows_is_not_drawn_again_for_our_window():
  drive = Drive(speed=15.0)
  drive.run(3.0, liveTracks=lambda t: NS(), marks=through_the_window(right=True),
            state=dict(radar_points=(RadarPoint("T7", 3.0, 3.4, "liveTracks", relative_speed_mps=0.0),)))
  assert len([car for car in drive.scene.cars if car.alpha > 0.5]) == 1


def test_who_is_beside_us_and_another_ahead_of_him_are_two():
  """the lamp does not tell where he is, our window does"""
  drive, ahead = Drive(speed=15.0), dict(radar_points=(RadarPoint("T7", 10.0, 3.4, "liveTracks", relative_speed_mps=0.0),))
  drive.run(3.0, liveTracks=lambda t: NS(), marks=through_the_window(right=True), state=ahead)
  cars = sorted(car.x for car in drive.scene.cars if car.alpha > 0.5)
  assert len(cars) == 2 and cars[0] < -1.0 and cars[1] > 6.0
  for forward in (6.5, 8.0, 10.0):                                                # he comes later: neither takes the other's place
    drive = Drive(speed=15.0)
    drive.run(2.0, marks=through_the_window(right=True))
    behind, = (car.uid for car in drive.scene.cars if car.alpha > 0.9)
    state = dict(radar_points=(RadarPoint("T7", forward, 3.4, "liveTracks", relative_speed_mps=0.0),))
    drive.run(1.5, liveTracks=lambda t: NS(), marks=through_the_window(right=True), state=state)
    for _ in range(20):
      drive.run(0.05, liveTracks=lambda t: NS(), marks=through_the_window(right=True), state=state)
      seen = {car.uid: car.x for car in drive.scene.cars if car.alpha > 0.9}
      assert len(seen) == 2 and seen[behind] < -1.0, (forward, seen)
  drive = Drive(speed=15.0)
  drive.run(3.0, liveTracks=lambda t: NS(), state=ahead | dict(right_blindspot=True, right_blindspot_state="beside"))
  assert len([car for car in drive.scene.cars if car.alpha > 0.5]) == 1


def test_the_custom_cluster_shows_who_is_beside_us(monkeypatch):
  """ClusterHudDisplayMode 3"""
  monkeypatch.setattr(L2, "time", NS(monotonic=lambda: 50.0))
  say = message() | {"timestampEof": round(49.9e9), "besideEof": round(49.8e9), "leftBeside": False, "rightBeside": True}
  state = replace(BLANK, speed_kph=60.0, lane_width_m=3.4, detected_vehicles=(), radar_points=(), road_marks=M.read_message(say, 50.0, 0.1, 50.0))
  smoother = L2.Layout2Smoother()
  for i in range(20):
    view = smoother.update(state, 100.0 + i * 0.05)
  car, = view.cars
  assert car.lateral_m > 2.0 and abs(car.forward_m - L2.BSM_BESIDE_M) < 1.0 and not car.blindspot
  for forward, many in ((10.0, 2), (3.0, 1)):                                      # another ahead of him, and himself
    near, both = replace(state, radar_points=(RadarPoint("T7", forward, 3.4, "liveTracks", relative_speed_mps=0.0),)), L2.Layout2Smoother()
    for i in range(20):
      view = both.update(near, 100.0 + i * 0.05)
    assert len(view.cars) == many, view.cars
  for forward in (6.5, 8.0, 10.0):                                                # he comes later: neither takes the other's place
    near, both = replace(state, radar_points=(RadarPoint("T7", forward, 3.4, "liveTracks", relative_speed_mps=0.0),)), L2.Layout2Smoother()
    for i in range(120):
      view = both.update(state if i < 30 else near, 100.0 + i / 30)
      if i > 30 + 30 * (L2.RADAR_HOLD_S + L2.CAR_FADE_IN_S) + 1:
        assert sorted(round(car.opacity, 1) for car in view.cars) == [1.0, 1.0], (forward, i, view.cars)
  stands = replace(state, radar_points=(RadarPoint("T7", 3.0, 3.4, "liveTracks", relative_speed_mps=-60.0 / 3.6),))      # a post: it is not
  both = L2.Layout2Smoother()                                                      # drawn, and hides nobody (Codex, 2026-12-28)
  for i in range(30):
    view = both.update(stands, 100.0 + i * 0.05)
  assert len(view.cars) == 1 and abs(view.cars[0].forward_m - L2.BSM_BESIDE_M) < 1.0
  for lamp in (False, True):                                                       # with the lamp as well, and what was a post drives off with us
    both = L2.Layout2Smoother()
    for i in range(90):
      point = RadarPoint("T7", 1.0, 3.4, "liveTracks", relative_speed_mps=(-60.0 if i < 40 else 0.0) / 3.6)
      view = both.update(replace(state, radar_points=(point,), right_blindspot=lamp, right_blindspot_state="beside" if lamp else "none"), 100.0 + i / 30)
      seen = [car for car in view.cars if car.opacity > 0.1]
      assert len(seen) == 1 if i > 10 else len(seen) < 2, (lamp, i, view.cars)
  first = L2.Layout2Smoother()                                                     # the radar has only begun to tell of him: he does not go meanwhile
  for i in range(90):
    new = RadarPoint("T8", 1.0, 3.4, "liveTracks", relative_speed_mps=0.0)
    view = first.update(replace(state, radar_points=(new,) if i > 30 else ()), 100.0 + i / 30)
    assert i < 20 or [car.opacity for car in view.cars if car.opacity > 0.1] == [1.0], (i, view.cars)
  # and nobody comes and goes again and again, wherever the radar has him and however late a picture is
  for lateral, forward, rate in ((5.5, 3.0, 30.0), (5.7, 3.0, 30.0), (5.7, 1.0, 8.0), (3.4, 4.0, 8.0), (4.4, -2.0, 30.0)):
    wide, shown, keys, at = L2.Layout2Smoother(), [], set(), 100.0
    for i in range(round(12 * rate)):
      point = RadarPoint("T9", forward, lateral, "liveTracks", relative_speed_mps=0.0)
      at += 1.0 / rate + (0.12 if i % 7 == 0 else 0.0)
      view = wide.update(replace(state, radar_points=(point,) if i > rate else ()), at)
      shown.append(sum(car.opacity for car in view.cars))
      keys |= {car.key for car in view.cars}
    assert len(keys) <= 2 and len(wide.alias) <= 1 and len(wide.cars) == 1, (lateral, forward, rate, keys, wide.alias)
    assert min(shown[round(1.2 * rate):]) > 0.5 and max(shown) < 1.7, (lateral, forward, rate, min(shown[round(1.2 * rate):]), max(shown))
  assert not M.read_message(say | {"besideEof": round(49.0e9)}, 50.0, 0.1, 50.0).beside[1]
  old = replace(state, road_marks=M.read_message(say | {"timestampEof": round(49.5e9), "besideEof": round(49.1e9)}, 50.0, 0.5, 50.0))
  assert old.road_marks.beside[1] and L2.beside_us(old) == (False, False)          # 0.9 s ago, though the road's picture is newer
  before = {key: value for key, value in say.items() if not key.endswith(("Beside", "besideEof"))}
  assert M.read_message(before, 50.0, 0.1, 50.0).beside == (False, False)          # a recording of before
  monkeypatch.setattr(L2, "time", NS(monotonic=lambda: 51.0))
  assert L2.beside_us(state) == (False, False)
