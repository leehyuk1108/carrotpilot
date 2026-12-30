"""What is painted on the HLV cluster's road (roadMarks): how the message is read, and that it changes nothing else on the panel."""
import json
import math
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CARROT_DIR / "cluster"), str(CARROT_DIR / "cluster/tests"), str(Path(__file__).resolve().parent)]

import cluster_road as R
import cluster_roadmarks as M
from cluster_models import HudRouteGuidance, LaneMarking, ModelPathPoint
from roadmarks_recording import Recording
from test_cluster_layout3 import base_state, renderer_class  # noqa: F401  (the fixture)

RENDER = pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
SIDES = (-5.25, -1.75, 1.75, 5.25)
WIDTH = 3.5


def box(x0, x1, y0, y1):
  return [x0, y0, x1, y0, x1, y1, x0, y1]


def mark(name, kind, xy, color="white", alpha=1.0):
  return dict(id=name, kind=kind, color=color, alpha=alpha, xy=xy)


def line(place, style="solid", color="white", alpha=1.0, edge=False, **more):
  return dict(place=place, style=style, color=color, alpha=alpha, edge=edge, **more)


# the second of four lanes, the center line left of the first, one oncoming lane
ROAD = (line(-2, edge=True), line(-1, "doubleSolid", "yellow"), line(0, "dashed"), line(1, "dashed"), line(2, "solid", "blue"), line(3, edge=True))


def middle(offset=0.0, curve=0.0):
  return [v for x in range(-10, 101, 5) for v in (float(x), offset + curve * x * x)]


def message(eof=100.0, speed=0.0, yaw=0.0, marks=(), lines=(), count=0, index=0, posts=(), valid=True, center=None, gaps=(), **more):
  """more: fields that a Jetson of before does not send."""
  return dict(frameId=1, timestampEof=int(eof * 1e9), valid=valid, speed=speed, yawRate=yaw, marks=list(marks), lines=list(lines),
              laneCount=count, laneIndex=index, posts=list(posts), laneWidth=WIDTH, center=center if center is not None else middle() if lines else [],
              open=list(gaps), **more)


OPENS_M = 20.0


def pocket(z, off=lambda: 0.0):
  """Left of us a lane begins, which opens from z m ahead on: our yellow line goes on to the left of it, and a dashed one begins between
  it and ours. It is told of from 45 m before it on until it is behind us. off: how wrong a place of it is told."""
  if z > 45.0:
    return [line(0, "solid", "yellow"), line(1, edge=True)]
  if z < -45.0:
    return [line(-1, "solid", "yellow"), line(0, "dashed"), line(1, edge=True)]
  a = z + off()
  return [line(-1, "solid", "yellow", bends=[a, a + OPENS_M + off(), WIDTH, 0.0]), line(0, "dashed", begin=z + 16.0 + off(), end=1000.0), line(1, edge=True)]


def pocket_line(z, x):
  """Where the yellow one is, x m ahead."""
  return -0.5 * WIDTH - WIDTH * np.clip((x - z) / OPENS_M, 0.0, 1.0)


def steady_pocket(frames, full, dt, off=0.0):
  """frames: (z, since when the lane is told of, s, [(whether dashed, whether yellow, x, y, alpha) of each line]) every dt. The lines stay where they
  are on the ground; one look of a line goes as the other one comes, and where both are the same nothing is seen of that."""
  ahead, before, on_ground = np.array([6.0, 10.0, 16.0, 24.0, 34.0]), None, {}
  for z, since, lines in frames:
    yellow = [(np.interp(ahead, x, y), np.interp(ahead, x, alpha) / full) for dashed, is_yellow, x, y, alpha in lines if is_yellow and not dashed]
    old, new = np.full(len(ahead), -0.5 * WIDTH if z > -20.0 else -1.5 * WIDTH), pocket_line(z, ahead)
    seen = sum(alpha for _y, alpha in yellow)
    same = (np.abs(old - new) < 0.02) & (np.abs(ahead - z) > 3.0) & (np.abs(ahead - z - OPENS_M) > 3.0)
    assert (seen[same] > 0.97).all() and (seen < 1.03).all() and (seen > 0.7).all(), (z, seen)
    for y, alpha in yellow:                                                # nothing is on its way from one place to the other
      assert (np.minimum(np.abs(y - old), np.abs(y - new)) < 0.16 + 0.3 * off)[alpha > 0.05].all(), (z, y)
    if since > 0.6:
      y, alpha = max(yellow, key=lambda one: one[1].min())
      assert (alpha > 0.97).all() and (np.abs(y - new) < 0.16 + 0.3 * off).all(), (z, y, new)
    if before is not None:
      assert np.abs(seen - before).max() < 0.35 * dt / 0.1                # it does not flash
    before = seen
    for dashed, is_yellow, x, y, alpha in lines:                           # at one place on the ground all along
      if is_yellow and not dashed and since > 0.0 and min(alpha) >= 0.0 and np.ptp(y) > 0.5:
        now = np.interp(ahead - z, x - z, y)
        last = on_ground.get("yellow")
        if last is not None:
          here = np.interp(last[0], x - z, y)
          use = (last[0] > x.min() - z + 1.0) & (last[0] < 60.0 - z)
          assert np.abs(here - last[1])[use].max(initial=0.0) < 0.012 + 0.05 * off, z
        on_ground["yellow"] = ahead - z, now
    dash = [(x, alpha) for dashed, is_yellow, x, y, alpha in lines if dashed and not is_yellow and np.abs(np.median(y) + 0.5 * WIDTH) < 0.1]
    for x, alpha in dash:
      if -45.0 < z < 45.0 and since > 0.0:
        assert (alpha[x < z + 16.0 - 1.6 - 2.5 * off] <= 1e-3 * full).all(), z            # none where it has not begun


def told(eof=100.0, lag=0.0, **parts):
  return M.read_message(message(eof, **parts), eof + lag, lag)


def straight(y, far=100):
  return tuple(ModelPathPoint(float(x), y) for x in range(0, far + 1, 5))


def road(**changes):
  lanes = tuple(LaneMarking(0.0, style="solid", model_points=straight(y)) for y in SIDES)
  return base_state(**{"lanes": lanes, "model_path": straight(0.0), **changes})


# --- the message -----------------------------------------------------------------------------------------------------
def test_the_message_is_read_the_same_from_capnp_and_from_a_dict():
  from openpilot.cereal import log
  data = message(speed=12.5, yaw=0.01, marks=[mark(7, "crosswalk", box(10, 14, -1, -0.5)), mark(8, "arrow", box(5, 9, 0, 1), "yellow", 0.5)],
                 lines=ROAD, center=middle(0.2), gaps=(9.6, 14.4), count=4, index=2, posts=[dict(id=3, x=9.0, y=-5.0, height=0.75, alpha=1.0, striped=True)])
  sent = log.Event.new_message(roadMarks=data).to_bytes()
  with log.Event.from_bytes(sent) as event:
    a = M.read_message(event.roadMarks, 5.0, 0.08, 4.9)
  b = M.read_message(json.loads(json.dumps(data)), 5.0, 0.08, 4.9)
  for got in (a, b):
    assert (got.lane_count, got.lane_index, got.received, got.at) == (4, 2, 5.0, pytest.approx(4.82))
    assert [(m.id, m.kind, m.color, m.alpha) for m in got.marks] == [(7, "crosswalk", "white", 1.0), (8, "arrow", "yellow", 0.5)]
    assert [(v.place, v.style, v.color, v.edge) for v in got.lines][:2] == [(-2, "solid", "white", True), (-1, "doubleSolid", "yellow", False)]
    assert got.lane_width == WIDTH and got.center[[0, -1], 0].tolist() == [-10.0, 100.0] and np.allclose(got.center[:, 1], 0.2)
    assert got.open == (pytest.approx((9.6, 14.4)),)
    assert got.posts[0].striped and got.posts[0].height == 0.75
  assert np.allclose(a.marks[0].xy, b.marks[0].xy) and (b.marks[0].cx, b.marks[0].cy) == (12.0, -0.75)


def test_what_is_not_sound_is_left_out():
  assert told(valid=False) is None and told(speed=math.nan) is None
  got = told(marks=[mark(1, "crosswalk", [1.0, 2.0, 3.0]), mark(2, "arrow", box(1, math.nan, 0, 1)), mark(3, "arrow", box(1, 2, 0, 1), alpha=0.0),
                    mark(4, "unheardOf", box(1, 2, 0, 1)), mark(5, "arrow", box(1, 2, 0, 1))], count=4, index=5)
  assert [m.id for m in got.marks] == [5]
  assert (got.lane_count, got.lane_index) == (0, 0)            # no number rather than a wrong one
  assert told(lines=[line(0, "unheardOf"), line(1), line(1, "dashed"), line(2, alpha=0.0)]).lines == (M.LineTold(1, "solid", "white", 1.0, False),)
  for center in ([], [0.0, 0.0, 5.0, math.nan], [0.0, 0.0, 3.0, 0.0]):       # no way to put the lines beside
    assert told(lines=ROAD, center=center).lines == ()


def test_a_mark_with_too_many_points_is_not_even_read():
  class Endless:
    """Reading it would be a mistake."""
    def __init__(self, n):
      self.n = n

    def __len__(self):
      return self.n

    def __iter__(self):
      raise AssertionError("read")
  got = told(marks=[mark(1, "arrow", Endless(20000)), mark(2, "arrow", Endless(2 * M.MAX_MARK_POINTS + 2)), mark(3, "arrow", box(1, 2, 0, 1)),
                    mark(4, "stopLine", box(1, 2, -40, 40))])
  assert [m.id for m in got.marks] == [3]                                  # and nothing painted is 80 m wide
  ring = [v for a in np.linspace(0, 2 * np.pi, M.MAX_MARK_POINTS, endpoint=False) for v in (10 + 2 * np.cos(a), 2 * np.sin(a))]
  got = told(marks=[mark(i, "symbol", ring) for i in range(150)])
  assert len(got.marks) == M.MAX_POINTS // M.MAX_MARK_POINTS              # all of them together are looked at before each is added
  assert told(lines=ROAD, center=Endless(100000)).center is None


def test_the_middle_of_the_lane_is_made_smooth():
  got = told(lines=ROAD, center=middle(curve=0.004)).center
  assert np.abs(got[:, 1] - 0.004 * got[:, 0] ** 2)[4:-4].max() < 0.02 and np.diff(got[:, 0]).max() < 2.6


def test_a_line_may_begin_end_and_bend():
  from openpilot.cereal import log
  data = message(lines=[line(-1, "solid", "yellow", bends=[20.0, 40.0, 3.5, 0.0, 60.0, 80.0, 0.0, -3.5]), line(0, "dashed", begin=36.0, end=1000.0),
                        line(1, begin=-1000.0, end=70.0), line(2)])
  with log.Event.from_bytes(log.Event.new_message(roadMarks=data).to_bytes()) as event:
    a = M.read_message(event.roadMarks, 5.0, 0.08)
  for got in (a, M.read_message(json.loads(json.dumps(data)), 5.0, 0.08)):
    one, two, three, four = got.lines
    assert one.bends == ((20.0, 40.0, 3.5, 0.0), (60.0, 80.0, 0.0, -3.5)) and (one.begin, one.end) == (-1000.0, 1000.0)
    assert [one.aside(x) for x in (0.0, 30.0, 50.0, 70.0, 99.0)] == pytest.approx([3.5, 1.75, 0.0, -1.75, -3.5])
    assert (two.begin, two.end) == (36.0, 1000.0) and two.aside(30.0) is None and two.aside(40.0) == 0.0
    assert (three.begin, three.end) == (-1000.0, 70.0) and three.shaped and not four.shaped
  assert told(lines=ROAD).lines == told(lines=[line(**one, begin=0.0, end=0.0, bends=[]) for one in ROAD]).lines        # an older Jetson's


# --- the road's kerbs ------------------------------------------------------------------------------------------------
STATIONS = len(middle()) // 2


def kerbs(left=9.0, right=7.0, alpha=1.0):
  def row(v):
    return [float(v)] * STATIONS if np.ndim(v) == 0 else [float(w) for w in v]
  return dict(leftEdge=row(left), leftEdgeAlpha=row(alpha), rightEdge=row(right), rightEdgeAlpha=row(alpha))


def test_kerbs_are_read_only_when_there_is_one_number_for_each_point():
  got = told(lines=ROAD, **kerbs()).kerbs
  assert all(np.allclose(kerb, (off, 1.0)) for kerb, off in zip(got, (9.0, 7.0), strict=True))
  assert told(lines=ROAD).kerbs == (None, None)
  for bad in ([9.0] * (STATIONS - 1), [-1.0] * STATIONS, [math.nan] * STATIONS, [M.MAX_KERB_M + 1.0] * STATIONS):
    left, right = told(lines=ROAD, **{**kerbs(), "leftEdge": bad}).kerbs
    assert left is None and right is not None                                           # and the other one stays
  assert told(lines=ROAD, center=[], **kerbs()).kerbs == (None, None)


# --- where roads meet --------------------------------------------------------------------------------------------------
def side(name, x0, x1, y0, left=False, alpha=1.0, line=True, reach=30.0, r=5.0):
  """A road that goes off at y0, straight across ours, between x0 and x1 where its kerbs leave ours."""
  a = np.linspace(0.0, np.pi / 2, 7)
  out = np.concatenate([r * (1.0 - np.cos(a)), [r + reach / 2, r + reach]])
  along = np.concatenate([r * np.sin(a), [r, r]])
  y = y0 - out if left else y0 + out
  near, far = np.stack([x0 + along, y], axis=1), np.stack([x1 - along, y], axis=1)
  return dict(id=name, alpha=alpha, near=near.reshape(-1).tolist(), far=far.reshape(-1).tolist(), centerLine=line, inner=[x0, 0.0, x1, 0.0])


CROSS = dict(sides=[side(1, 20, 42, 7.0), side(2, 20, 42, -9.0, True)], leftOpen=[20.0, 42.0], rightOpen=[20.0, 42.0])


def test_side_roads_are_read_and_only_the_sound_ones():
  got = told(center=middle(), **CROSS, roadEnd=42.0)
  assert [s.id for s in got.sides] == [1, 2] and got.mouths == (((20.0, 42.0),), ((20.0, 42.0),)) and got.end == 42.0
  one = got.sides[0]
  n = 8 * M.SIDE_STEPS + 1
  assert one.near.shape == one.far.shape == (n, 2) and one.fade[-1] == 0.0 and one.fade[-1 - M.SIDE_STEPS] == 1.0
  assert one.line_from == 6 * M.SIDE_STEPS
  # the corner is round, and what follows it straight
  assert np.abs(np.hypot(one.near[:25, 0] - 20.0, one.near[:25, 1] - 12.0) - 5.0).max() < 0.03 and np.ptp(one.near[24:, 0]) < 0.05
  good = side(5, 20, 42, 7.0)
  bad = [{**good, "near": good["near"][:-2]}, {**good, "near": good["near"][:-1]}, {**good, "far": [math.nan] * 18}, {**good, "alpha": 0.0},
         {**good, "near": [0.0] * 50, "far": [0.0] * 50}, {**good, "near": [], "far": []}, {**good, "near": [1e3] * 18}]
  assert [s.id for s in told(sides=[*bad, good]).sides] == [5]
  assert len(told(sides=[side(i, 20, 42, 7.0) for i in range(20)]).sides) == M.MAX_SIDES
  assert told(sides=[good], center=[]).sides and told(sides=[good]).center is None       # also while the car turns
  old = told(lines=ROAD)
  assert old.sides == () and old.mouths == ((), ()) and old.end is None
  assert told(lines=ROAD, leftOpen=[30.0, 1000.0], roadEnd=math.nan).mouths[0] == ((30.0, 1000.0),) and told(roadEnd=math.nan).end is None


# --- live and from the comma -----------------------------------------------------------------------------------------
def live_source(data, **plan):
  from cluster_live import OpenpilotLiveSource
  live = object.__new__(OpenpilotLiveSource)

  class Sub(dict):
    pass
  live.sm = Sub(roadMarks=SimpleNamespace(**data) if data else None, longitudinalPlan=SimpleNamespace(**plan))
  live.sm.logMonoTime = {"roadMarks": int(100.08e9)}
  live.sm.recv_time = {"roadMarks": 100.09}
  live.sm.alive, live.sm.valid = dict.fromkeys(live.sm, True), dict.fromkeys(live.sm, True)
  return live


def as_objects(data):
  return {**data, "marks": [SimpleNamespace(**m) for m in data["marks"]], "lines": [SimpleNamespace(**v) for v in data["lines"]],
          "posts": [SimpleNamespace(**v) for v in data["posts"]]}


def test_the_messages_are_read_only_in_that_mode():
  live = live_source(as_objects(message(marks=[mark(1, "arrow", box(1, 2, 0, 1))], speed=5.0)), trafficState=1, signalObservationColor=2)
  state = base_state()
  assert live._with_road_marks(state) is state
  live.road_marks_mode = True
  got = live._with_road_marks(state)
  assert got.road_signal == (1, 2) and got.road_marks.received == 100.09 and got.road_marks.at == pytest.approx(100.0)
  assert live._with_road_marks(state).road_marks is got.road_marks                 # read once
  live.sm.logMonoTime["roadMarks"] = int(100.18e9)
  assert live._with_road_marks(state).road_marks is not got.road_marks
  live.sm.alive["roadMarks"] = False
  assert live._with_road_marks(state).road_marks is None and live._with_road_marks(state).road_signal == (1, 2)


def test_a_message_that_cannot_be_read_leaves_the_road(capsys):
  live = live_source({"valid": True, "timestampEof": int(100e9)}, trafficState=0)
  live.road_marks_mode = True
  for _ in range(3):
    assert live._with_road_marks(base_state()).road_marks is None
  live.sm.logMonoTime["roadMarks"] += 1
  live._with_road_marks(base_state())
  assert capsys.readouterr().out.count("roadMarks cannot be read") == 1


class BrokenSub(dict):
  """As a Jetson's (tools/jetlink/hud.py): the Event is only looked into when the service is asked for."""
  def __getitem__(self, name):
    from openpilot.cereal import log
    held = dict.__getitem__(self, name)
    if isinstance(held, bytes):
      with log.Event.from_bytes(held) as event:
        return getattr(event.as_builder(), name)
    return held


@pytest.mark.parametrize("raw", ["another", "cut"])
def test_a_broken_message_stops_nothing_else(raw, monkeypatch, capsys):
  from openpilot.cereal import log
  live = live_source(None, trafficState=1, signalObservationColor=0)
  whole = log.Event.new_message(carState={"vEgo": 3.0}).to_bytes()
  live.sm = BrokenSub({**live.sm, "roadMarks": whole if raw == "another" else whole[:20]})
  live.sm.logMonoTime = {"roadMarks": int(100.08e9), "longitudinalPlan": 1}
  live.sm.recv_time = {"roadMarks": 100.09, "longitudinalPlan": 100.0}
  live.sm.alive, live.sm.valid, live.sm.updated = (dict.fromkeys(live.sm, True) for _ in range(3))
  live.sm.update = lambda timeout=0: None
  live.services, live.timeout_ms, live.profile_enabled, live.road_marks_mode = ["roadMarks", "longitudinalPlan"], 0, False, True
  applied = []
  monkeypatch.setattr(type(live), "_apply_service_update", lambda self, name, _t: applied.append((name, self.sm[name])))
  monkeypatch.setattr(type(live), "_update_current_speed", lambda self: None)
  monkeypatch.setattr(type(live), "onroad_state", lambda self: None)

  class Went(Exception):
    pass

  def alive(self, name):
    if name == "carState":
      raise Went
    return True
  monkeypatch.setattr(type(live), "_service_alive", alive)
  with pytest.raises(Went):                                                # it got past the messages
    live.update()
  assert [name for name, _data in applied] == ["longitudinalPlan"]
  got = live._with_road_marks(base_state())
  assert got.road_marks is None and got.road_signal == (1, 0) and "roadMarks cannot be read" in capsys.readouterr().out


def test_an_event_that_is_not_valid_is_as_good_as_none():
  live = live_source(as_objects(message(marks=[mark(1, "arrow", box(1, 2, 0, 1))])), trafficState=0)
  live.road_marks_mode = True
  assert live._with_road_marks(base_state()).road_marks is not None
  live.sm.valid["roadMarks"] = False
  assert live._with_road_marks(base_state()).road_marks is None


def test_the_live_source_subscribes():
  import cluster_live
  assert "roadMarks" in cluster_live.LIVE_SERVICES_BASE


def test_on_a_jetson_the_picture_has_its_time_by_the_jetsons_clock():
  """There generations has the comma's stamp and logMonoTime the same moment by the Jetson's own clock."""
  live = live_source(as_objects(message(eof=5000.0, speed=5.0)), trafficState=0)
  live.road_marks_mode = True
  live.sm.generations = {"roadMarks": int(5000.3e9)}              # 0.3 s after the picture
  live.sm.logMonoTime, live.sm.recv_time = {"roadMarks": int(100.3e9)}, {"roadMarks": 100.31}
  got = live._with_road_marks(base_state()).road_marks
  assert got.eof == 5000.0 and got.at == pytest.approx(100.0) and got.received == 100.31
  assert live._with_road_marks(base_state()).road_marks is got
  live.sm.generations["roadMarks"] += 1
  assert live._with_road_marks(base_state()).road_marks is not got


# --- drawn -----------------------------------------------------------------------------------------------------------
@pytest.fixture
def screen(renderer_class):  # noqa: F811
  made = []

  def make(layout=3, theme="dark"):
    while made:                         # one window at a time
      made.pop().close()
    renderer = renderer_class(1920, 480, theme_mode=theme)
    renderer.set_display_layout(layout)
    clock = [100.0]
    renderer._l2_now, renderer._l3_epoch = lambda: clock[0], lambda: 1766685600.0
    renderer.open(hidden=True)
    made.append(renderer)

    def draw(state, frames=1, dt=0.05):
      for _ in range(frames):
        clock[0] += dt
        with renderer.render_to_rgba_buffer(state(clock[0]) if callable(state) else state) as (buffer, w, h):
          picture = np.frombuffer(buffer, np.uint8, w * h * 4).reshape(h, w, 4)[..., :3].astype(int)
      assert renderer._ambient_step_errors_logged == set() and "_road_off_until" not in vars(renderer)
      return picture
    return renderer, draw
  yield make
  for renderer in made:
    renderer.close()


def crossing(now, more=None, **changes):
  """A new message ten times a second, of a standing car before a crosswalk."""
  eof = math.floor(now * 10.0) / 10.0
  walk = [mark(10 + i, "crosswalk", box(16, 20, -5 + 0.9 * i, -4.55 + 0.9 * i)) for i in range(12)]
  parts = told(eof, marks=[*walk, mark(1, "stopLine", box(13, 13.45, -5, 5))],
               lines=ROAD, gaps=(15.6, 20.4),
               count=4, index=2, posts=[dict(id=100 + i, x=3.0 * i + 4, y=-5.25, height=0.75, alpha=1.0, striped=True) for i in range(10)], **(more or {}))
  return road(road_marks=parts, road_signal=(1, 1), cruise_display_state="engaged", left_road_edge_points=straight(-9.0), right_road_edge_points=straight(9.0),
              **changes)


@RENDER
def test_the_other_parts_of_the_panel_stay(screen):
  """Nothing outside of the middle field changes with it."""
  from cluster_ffsd_draw import FIELD_EDGE
  _renderer, draw = screen()
  nav = HudRouteGuidance(130, 2, "국제대로", 38900, 2820, "navdy", turn_type=13)
  plain = draw(road(cruise_display_state="engaged", route_guidance=nav), 30)
  got = draw(lambda now: crossing(now, route_guidance=nav), 30)
  other = np.abs(got - plain).max(axis=2)
  other[:, int(R.SIGHT_LEFT - FIELD_EDGE):int(R.SIGHT_RIGHT + FIELD_EDGE) + 1] = 0
  assert other.max() <= 1 and np.abs(got - plain).max() > 100


@RENDER
def test_a_message_without_junctions_is_drawn_as_before_there_were_any(screen):
  pictures = []
  for more in ({}, dict(sides=[], leftOpen=[], rightOpen=[], roadEnd=0.0)):
    _renderer, draw = screen()
    pictures.append(draw(lambda now, more=more: crossing(now, more={**kerbs(), **more}), 12))
  assert np.array_equal(*pictures)


@RENDER
def test_the_road_is_the_same_dark_one_by_day(screen):
  """All else of this cluster is always dark."""
  pictures = []
  for theme in ("dark", "light"):
    _renderer, draw = screen(theme=theme)
    pictures.append(draw(lambda now: crossing(now, exterior_lamps=2), 20))
  assert np.abs(pictures[0] - pictures[1])[120:462, 604:1316].max() <= 1


def test_recordings_can_be_played(tmp_path):
  path = tmp_path / "marks.json"
  path.write_text(json.dumps([{"t": 0.2 * i, "msg": message(50.0 + 0.2 * i, marks=[mark(i, "arrow", box(1, 2, 0, 1))])} for i in range(5)]))
  recording = Recording(path)
  assert recording.at(0.0) is None and recording.at(0.5).marks[0].id == 2 and recording.at(100.5, start=100.0).received == pytest.approx(100.48)
