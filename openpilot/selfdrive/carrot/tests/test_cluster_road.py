"""ClusterHudDisplayMode 3's own road: what is painted on it (roadMarks), the traffic light, the lanes and the posts."""
import json
import math
import os
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CARROT_DIR / "cluster"), str(CARROT_DIR / "cluster/tests"), str(Path(__file__).resolve().parent)]

import cluster_ffsd_scene as SC
import cluster_layout3 as L3
import cluster_road as R
import cluster_roadmarks as M
from cluster_models import HudRouteGuidance, HudTrafficSignal, LaneMarking, ModelPathPoint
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


def run(view, state, start, seconds, dt=0.02):
  """The frames until then."""
  now = start
  for _ in range(round(seconds / dt)):
    now += dt
    view.update(state, now)
  return now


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


def comb(teeth, high):
  """An outline that has to be cut into ever more pieces."""
  x = np.linspace(0.0, 30.0, 2 * teeth)
  top = np.stack([x, np.where(np.arange(2 * teeth) % 2, high, 0.2)], axis=1)
  return np.concatenate([top, [(30.0, -0.2), (0.0, -0.2)]])


def test_cutting_up_a_wild_outline_has_a_limit(monkeypatch):
  bar = np.array(box(10, 20, 0, 2)).reshape(-1, 2)
  assert M.cut(comb(190, 25.0), 100) is None and M.cells(comb(190, 25.0)) < 400 * 420
  sizes, cut = [], M.cut
  monkeypatch.setattr(M, "cut", lambda ring, most: sizes.append(M.cells(ring)) or cut(ring, most))
  shapes = M.Shapes([comb(199, 25.0) + (0, i) for i in range(30)] + [bar])
  assert sum(sizes) <= M.MAX_CELLS and len(shapes.points) < 4 * M.MAX_PIECES + 31 * 4000
  shapes = M.Shapes([comb(199, 25.0), bar])
  assert 1 in shapes.owner                                                 # the sound ones stay
  before = len(M.Shapes([bar]).points)
  assert (shapes.owner == 1).sum() == before


def test_the_middle_of_the_lane_is_made_smooth():
  got = told(lines=ROAD, center=middle(curve=0.004)).center
  assert np.abs(got[:, 1] - 0.004 * got[:, 0] ** 2)[4:-4].max() < 0.02 and np.diff(got[:, 0]).max() < 2.6


# --- it moves with the car, and it goes ------------------------------------------------------------------------------
def test_between_two_messages_the_marks_come_nearer_by_the_speed():
  view = M.RoadMarksView()
  state = road(road_marks=told(speed=10.0, marks=[mark(1, "crosswalk", box(30, 34, -1, 1))]))
  assert view.update(state, 100.0)
  assert view.now.seen(view.paint.shapes.points)[:, 0].min() == pytest.approx(30.0)
  run(view, state, 100.0, 0.1)
  seen = view.now.seen(view.paint.shapes.points)
  assert seen[:, 0].min() == pytest.approx(29.0, abs=0.01) and np.abs(seen[:, 1]).max() == pytest.approx(1.0, abs=0.01)


def test_in_a_left_turn_they_go_to_the_right():
  view = M.RoadMarksView()
  state = road(road_marks=told(speed=10.0, yaw=0.5, marks=[mark(1, "stopLine", box(20, 20.5, -1, 1))]))
  view.update(state, 100.0)
  run(view, state, 100.0, 0.2)
  assert view.now.seen(view.paint.shapes.points)[:, 1].mean() > 1.5


def test_the_next_message_does_not_make_them_jump():
  """Told 0.6 m from where it was drawn, it glides there."""
  view = M.RoadMarksView()
  view.update(road(road_marks=told(speed=10.0, marks=[mark(1, "crosswalk", box(30, 34, -1, 1))])), 100.0)
  run(view, road(road_marks=told(speed=10.0, marks=[mark(1, "crosswalk", box(30, 34, -1, 1))])), 100.0, 0.1)

  def nearest():
    layer = view.paint
    return float(view.now.seen(layer.shapes.points + layer.off[layer.shapes.owner])[:, 0].min())
  was = nearest()
  state = road(road_marks=told(100.1, speed=10.0, marks=[mark(1, "crosswalk", box(29.6, 33.6, -1, 1))]))
  places = [was]
  for i in range(40):
    view.update(state, 100.1 + 0.01 * (i + 1))
    places.append(nearest())
  steps = -np.diff(places)
  assert np.abs(steps - 0.1).max() < 0.07 and places[-1] == pytest.approx(29.6 - 4.0, abs=0.1)


def test_without_new_messages_all_of_it_goes():
  view = M.RoadMarksView()
  state = road(road_marks=told(marks=[mark(1, "crosswalk", box(30, 34, -1, 1))], lines=ROAD, count=3, index=1))
  now = run(view, state, 100.0, 0.45)
  assert view.amount == view.road == 1.0 and len(view.lines) == 6
  now = run(view, state, now, 0.15)
  assert 0.0 < view.amount < 1.0                              # softly
  run(view, state, now, 0.5)
  assert view.amount == 0.0 and view.paint is None and not view.update(state, 101.2)
  assert not M.RoadMarksView().update(road(), 100.0)      # and there was nothing without one


def test_a_picture_that_is_sent_again_does_not_stay():
  """The same timestampEof with new times of sending: nothing new, for as long as it goes on."""
  view, marks = M.RoadMarksView(), [mark(1, "crosswalk", box(30, 34, -1, 1))]
  seen = []
  for i in range(150):
    now = 100.0 + 0.02 * i
    sent = 100.0 + 0.1 * (i // 5)
    view.update(road(road_marks=M.read_message(message(100.0, marks=marks, lines=ROAD), sent)), now)
    seen.append(view.amount)
  assert seen[20] == 1.0 and seen[int(0.9 / 0.02)] == 0.0 and max(seen[45:]) == 0.0


def test_an_old_picture_is_not_believed_and_a_late_one_is_moved_by_its_real_age():
  assert told(lag=0.71) is None and told(lag=-0.05) is None
  got = told(lag=0.65, speed=20.0, marks=[mark(1, "crosswalk", box(40, 44, -1, 1))])
  assert got.at == pytest.approx(100.0) and got.received == pytest.approx(100.65)
  view = M.RoadMarksView()
  view.update(road(road_marks=got), 100.65)
  assert view.now.seen(view.paint.shapes.points)[:, 0].min() == pytest.approx(40.0 - 0.65 * 20.0, abs=0.01)
  run(view, road(road_marks=got), 100.65, 0.3)
  assert view.amount < 0.5                                                 # it was nearly too old when it came
  late = M.RoadMarksView()
  assert not late.update(road(road_marks=got), 100.8)


# --- the lines -------------------------------------------------------------------------------------------------------
def strands(view, travel=0.0):
  """What cluster_road_draw paints beside the middle: ({off: (dashed, colour, alpha)}, solid runs, dashed runs)."""
  from cluster_road_draw import RoadDrawMixin
  got = []
  keep = R.road_lines
  R.road_lines = lambda _eye, _middle, given, _solid, _dashed: got.extend(given) or []
  try:
    RoadDrawMixin._road_told_lines(None, None, R.PANEL, None, view, None, None, view.road)
  finally:
    R.road_lines = keep
  runs = [[(a, b, seen) for a, b, seen in M.without(whole, view.open_now())] for whole in ([(R.NEAR_M, R.FAR_M, 1.0)], R.dash_runs(travel))]
  return {round(off, 3): (dashed, tuple(round(v) for v in color), round(alpha, 3)) for off, dashed, color, alpha in got}, *runs


def after(seconds=0.4, **parts):
  view = M.RoadMarksView()
  run(view, road(road_marks=told(**parts)), 100.0 - 0.02, seconds + 0.02)
  return view


def test_the_lines_stand_a_lane_apart_in_their_colours():
  got, _solid, _dashed = strands(after(lines=ROAD))
  half = 0.5 * R.DOUBLE_M
  assert sorted(got) == pytest.approx([-8.75, -5.25 - half, -5.25 + half, -1.75, 1.75, 5.25, 8.75], abs=1e-3)
  assert got[-1.75] == (True, R.PAINT["white"], R.LINE_ALPHA) and got[5.25] == (False, R.PAINT["blue"], R.LINE_ALPHA)
  assert got[round(-5.25 - half, 3)][:2] == got[round(-5.25 + half, 3)][:2] == (False, R.PAINT["yellow"])


def test_a_style_has_its_strands_from_left_to_right():
  got, *_ = strands(after(lines=[line(0, "solidDashed"), line(1, "dashedSolid")]))
  assert [got[off][0] for off in sorted(got)] == [False, True, True, False]


def test_all_dashes_are_alike_and_level_and_only_follow_the_way_driven():
  for travel in (0.0, 3.7, 1234.5):
    runs = R.dash_runs(travel)
    assert np.allclose([b - a for a, b, _seen in runs], 3.0) and np.allclose(np.diff([a for a, _b, _seen in runs]), 8.0)
    assert runs[0][0] < R.NEAR_M and runs[-1][1] > R.FAR_M - 8.0 and ((runs[0][0] + travel) / 8.0) % 1.0 == pytest.approx(0.0, abs=1e-6)
  curve = R.Middle(np.array(middle(curve=0.004)).reshape(-1, 2))
  s = np.array([5.0, 30.0, 60.0])
  left, right = curve.beside(s, np.float64(-1.75)), curve.beside(s, np.float64(1.75))
  assert np.allclose(np.hypot(right[0] - left[0], right[1] - left[1]), WIDTH)          # truly parallel in a bend
  own = curve.beside(s, np.float64(0.0))
  assert np.allclose((left[0] + right[0]) * 0.5, own[0]) and np.allclose(own[1], 0.004 * own[0] ** 2, atol=0.03)


def test_no_line_runs_where_the_road_is_open():
  _got, solid, dashed = strands(after(lines=ROAD, gaps=(19.6, 24.4)))
  assert solid == [(R.NEAR_M, pytest.approx(19.6), 1.0), (pytest.approx(24.4), R.FAR_M, 1.0)]
  assert all(b <= 19.61 or a >= 24.39 for a, b, _seen in dashed) and len(dashed) > 14
  view = after(0.1, lines=ROAD, gaps=(19.6, 24.4))
  assert any(0.3 < seen < 0.9 for _a, _b, seen in strands(view)[1])                    # they go softly
  view = after(lines=ROAD, speed=10.0, gaps=(19.6, 24.4))
  assert strands(view)[1][0][1] == pytest.approx(15.6, abs=0.05)                       # and it comes nearer


def test_another_style_or_colour_takes_over_softly():
  view = after(lines=ROAD)
  other = [*ROAD[:2], line(0, "solid", "yellow"), *ROAD[3:5]]
  view.update(road(road_marks=told(100.4, lines=other)), 100.41)
  run(view, road(road_marks=told(100.4, lines=other)), 100.41, 0.14)
  _strands, *_ = strands(view)
  assert set(view.lines[0].styles) == {"solid", "dashed"} and 0.3 < view.lines[0].styles["solid"] < 0.7
  assert R.PAINT["blue"][2] > 0 and 0.0 < view.lines[3].seen < 1.0                     # one that is gone
  run(view, road(road_marks=told(100.4, lines=other)), 100.55, 0.3)
  assert view.lines[0].styles == {"solid": 1.0} and view.lines[0].colors == {"yellow": 1.0} and 3 not in view.lines


def places(view):
  """{colour or edge: metres to the right} 10 m ahead."""
  own = R.Middle(view.middle())
  return {(line.told.color if line.told else None, place): float(own.beside(np.array([10.0]), np.float64((place - 0.5) * view.width))[1][0])
          for place, line in view.lines.items()}


def test_over_into_the_next_lane_the_lines_stay_where_they_are():
  """The car drifts right; from the middle of the line on the message counts from the next lane."""
  view = M.RoadMarksView()
  now, seen = 100.0, []
  for i in range(30):
    side = 0.14 * i                                       # m to the right of the first lane's middle
    over = side > WIDTH * 0.5
    lines = [{**v, "place": v["place"] - over} for v in ROAD]
    state = road(road_marks=told(100.0 + 0.1 * i, speed=10.0, lines=lines, center=middle(WIDTH * over - side)))
    for _ in range(5):
      now += 0.02
      view.update(state, now)
      blue = [y for (color, _place), y in places(view).items() if color == "blue"]
      seen.append((blue[0], len(view.lines), min(line.seen for line in view.lines.values())))
  y = np.array([v[0] for v in seen])
  assert np.abs(np.diff(y)).max() < 0.06 and y[0] == pytest.approx(5.25, abs=0.01) and y[-1] == pytest.approx(5.25 - 4.06, abs=0.25)
  assert {v[1] for v in seen} == {6} and min(v[2] for v in seen) == 1.0                 # and none of them went or came
  assert 1 in view.lines and view.lines[1].told.color == "blue" and view.sides == pytest.approx([-3.0, 2.0], abs=0.01)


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


@pytest.mark.parametrize("bad", [dict(begin=math.nan), dict(end=math.inf), dict(begin=30.0, end=20.0), dict(begin=30.0), dict(bends=[1.0, 2.0, 3.0]),
                                 dict(bends=[20.0, 10.0, 3.5, 0.0]), dict(bends=[10.0, 20.0, 3.5, math.nan]), dict(bends=[10.0, 1e9, 3.5, 0.0]),
                                 dict(bends=[10.0, 20.0, 1e6, 0.0]), dict(bends=[10.0, 20.0, 3.5, 0.0, 15.0, 30.0, 0.0, 1.0]),
                                 dict(bends=[1.0, 2.0, 0.0, 0.0] * 400), dict(begin=5.0, end=50.0, bends=[math.inf, 20.0, 3.5, 0.0])], ids=str)
def test_a_line_whose_shape_is_not_sound_runs_in_its_place_all_along(bad):
  got = told(lines=[line(0, **bad), line(1, end=40.0)]).lines
  assert got == (M.LineTold(0, "solid", "white", 1.0, False), M.LineTold(1, "solid", "white", 1.0, False, -1000.0 if got[1].begin < 0.0 else 0.0, 40.0))
  view = after(lines=[line(0, **bad), line(1)])
  assert strands(view)[0] == strands(after(lines=[line(0), line(1)]))[0]


def drawn(view, monkeypatch):
  """[(whether dashed, whether yellow, x, y, alpha)] of all lines that are drawn."""
  from cluster_road_draw import RoadDrawMixin
  got = []
  with monkeypatch.context() as patch:
    patch.setattr(R, "ribbon", lambda _eye, x, y, color, alpha: got.extend(zip(x, y, color, alpha, strict=True)) or ([], []))
    middle_ = R.Middle(view.middle())
    solid, dashed = (R.cut_up(R.PANEL, runs) for runs in ([(R.NEAR_M, R.FAR_M, 1.0)], R.dash_runs(view.now.travel)))
    out = []
    for dashes, runs in ((False, (solid, [])), (True, ([], dashed))):
      got.clear()
      RoadDrawMixin._road_told_lines(None, SimpleNamespace(grid=lambda *_a: None), R.PANEL, middle_, view, *runs, view.road)
      out += [(dashes, color[2] < 0.5 * color[0], x, y, alpha) for x, y, color, alpha in got]
  return out


@pytest.mark.parametrize("off", [0.0, 0.5])
def test_a_lane_that_opens_stays_on_the_ground_and_comes_and_goes_softly(monkeypatch, off):
  speed, view, frames, wrong = 20.0, M.RoadMarksView(), [], np.random.default_rng(3)
  for i in range(round(6.5 / 0.02)):
    t = 0.02 * i
    at = math.floor(t * 10.0 + 1e-6) / 10.0
    if i % 5 == 0:
      words = told(100.0 + at, speed=speed, lines=pocket(60.0 - speed * at, lambda: wrong.uniform(-off, off)))
    assert view.update(road(road_marks=words), 100.0 + t)
    if t > 0.4:                                                           # the road itself has come
      frames.append((60.0 - speed * t, t - 0.8, drawn(view, monkeypatch)))
  steady_pocket([frame for frame in frames if frame[0] > -40.0], R.LINE_ALPHA, 0.02, off)
  assert set(view.lines) == {-1, 0, 1} and not view.courses()              # and all is as it was
  assert strands(view)[0] == strands(after(lines=pocket(-99.0)))[0]


def test_with_a_lane_that_opens_we_change_lanes_as_ever(monkeypatch):
  """Over into it: from the middle of the line on the message counts from there."""
  view, seen = M.RoadMarksView(), []
  for i in range(150):
    t = 0.02 * i
    side = -min(WIDTH, max(0.0, t - 0.5) * 1.75)
    over = int(side < -0.5 * WIDTH)
    if i % 5 == 0:
      z = 30.0 - 10.0 * t
      lines = [{**one, "place": one["place"] + over} for one in pocket(z)]
      words = told(100.0 + t, speed=10.0, lines=lines, center=middle(-WIDTH * over - side))
    view.update(road(road_marks=words), 100.0 + t)
    if t > 0.4:
      seen.append([(np.interp(30.0, x, y), np.interp(30.0, x, alpha)) for dashed, yellow, x, y, alpha in drawn(view, monkeypatch) if yellow and not dashed])
  assert all(len(one) == 1 and one[0][1] > 0.97 * R.LINE_ALPHA for one in seen)               # one yellow line all the while
  y = np.array([one[0][0] for one in seen])
  assert np.abs(np.diff(y)).max() < 0.12


def test_the_pieces_of_a_hatch_stay_together_while_they_go_over():
  """Each message tells the ground a little elsewhere, and with its far side leaning a little otherwise."""
  view, rng, before, worst, step = M.RoadMarksView(), np.random.default_rng(1), None, 0.0, 0.0
  for i in range(120):
    if i % 5 == 0:
      side, lean = rng.uniform(-0.3, 0.3), rng.uniform(-0.01, 0.01)

      def far(x, side=side, lean=lean):
        return -4.0 + side + lean * x
      rims = [mark(k, "hatch", [x, far(x) - 0.08, x + 5.0, far(x + 5.0) - 0.08, x + 5.0, far(x + 5.0) + 0.08, x, far(x) + 0.08], "yellow")
              for k, x in enumerate((5.0, 10.0, 15.0, 20.0))]
      words = told(100.0 + i * 0.02, marks=rims)
    view.update(road(road_marks=words), 100.0 + i * 0.02)
    if view.paint is None:
      continue
    layer = view.paint
    place = view.now.seen(layer.shapes.points + layer.off[layer.shapes.owner] + layer.gap * layer.left)
    ends = []
    for k, held in enumerate(layer.marks):
      p = place[layer.shapes.owner == k]
      ends.append([p[np.abs(p[:, 0] - x) < 0.5][:, 1].mean() for x in (held.xy[:, 0].min(), held.xy[:, 0].max())])
    ends = np.array(ends)
    worst = max(worst, float(np.abs(ends[1:, 0] - ends[:-1, 1]).max()))
    if before is not None and len(before) == len(ends):
      step = max(step, float(np.abs(ends - before).max()))
    before = ends
  assert before is not None and worst < 0.01
  assert 0.005 < step < 0.12


@pytest.mark.parametrize("off, lean, gap", [(0.37, 0.012, 0.1), (-0.37, -0.012, 0.1), (0.6, 0.02, 0.1), (0.3, 0.03, 0.06)])
def test_the_pieces_of_a_hatch_stay_together_also_where_one_is_told_far_off(off, lean, gap):
  """The ground goes over faster than it is drawn: for some of its corners that is more than another place of the same mark may be away."""
  view, worst, over = M.RoadMarksView(), 0.0, False
  for i in range(80):
    n = min(8, int(i * 0.02 / gap)) if i * 0.02 >= gap else 0

    def far(x, n=n):
      return -4.0 + min(n, 4) * (off + lean * x)
    rims = [mark(k, "hatch", [x, far(x) - 0.08, x + 5.0, far(x + 5.0) - 0.08, x + 5.0, far(x + 5.0) + 0.08, x, far(x) + 0.08], "yellow")
            for k, x in enumerate((5.0, 10.0, 15.0, 20.0))]
    view.update(road(road_marks=told(100.0 + int(i * 0.02 / gap) * gap, marks=rims)), 100.0 + i * 0.02)
    if view.paint is None:
      continue
    held = view.paint.marks
    ends = np.array([(one.pose.world(one.xy) + one.gap * view.paint.left)[:, 1] for one in held])
    worst = max(worst, float(np.abs(ends[1:, [0, 3]] - ends[:-1, [1, 2]]).max()))
    layer = view.paint
    place = view.now.seen(layer.shapes.points + layer.gap * layer.left)
    drawn = np.array([[place[layer.shapes.owner == k][:, 1][np.abs(place[layer.shapes.owner == k][:, 0] - x) < 0.5].mean()
                       for x in (one.xy[:, 0].min(), one.xy[:, 0].max())] for k, one in enumerate(held)])
    worst = max(worst, float(np.abs(drawn[1:, 0] - drawn[:-1, 1]).max()))
    over = over or n >= 2
  assert over and worst < 0.01
  assert np.abs(ends[:, 0] - [far(x) - 0.08 for x in (5.0, 10.0, 15.0, 20.0)]).max() < 0.02


@pytest.mark.parametrize("far, alike", [(2.0, True), (30.0, False)])
def test_hatched_ground_comes_with_that_beside_it_only(far, alike):
  """What is told already of one zone may be going over to its new place: another one far off has nothing to do with that."""
  view = M.RoadMarksView()

  def piece(name, x, off=0.0):
    return mark(name, "hatch", [x, -4.08 + off, x + 5.0, -4.08 + off, x + 5.0, -3.92 + off, x, -3.92 + off], "yellow")
  view.update(road(road_marks=told(100.0, marks=[piece(1, 5.0)])), 100.0)
  for i in range(1, 5):
    view.update(road(road_marks=told(100.0, marks=[piece(1, 5.0)])), 100.0 + i * 0.02)
  view.update(road(road_marks=told(100.1, marks=[piece(1, 5.0, 0.6), piece(2, 10.0 + far, 0.6)])), 100.1)
  old, new = (np.abs(view.marks[name].gap).max() for name in (1, 2))
  assert old > 0.3 and bool(new > 0.3) == alike


def test_a_hatch_is_a_mark_and_fainter_than_the_others():
  from cluster_road_draw import paint_color
  got = told(marks=[mark(1, "hatch", box(10, 10.4, -3, -1), "yellow"), mark(2, "symbol", box(10, 10.4, 1, 3), "yellow")]).marks
  assert [one.kind for one in got] == ["hatch", "symbol"]
  hatch, other = (paint_color(one, R.PAINT) for one in got)
  assert hatch[:3] == other[:3] and hatch[3] == pytest.approx(0.7, abs=0.03) and hatch[3] < 0.8 * other[3]


def test_the_road_ends_no_further_in_than_the_last_line_that_is_there():
  """Without a kerb: the lane to the right of us goes 30 m ahead."""
  view = after(lines=[line(0), line(1, "dashed", end=30.0), line(2, edge=True, bends=[20.0, 40.0, 0.0, -WIDTH])])
  at = view.rim(True, np.array([5.0, 10.0, 25.0, 30.0, 35.0, 60.0]))
  assert at == pytest.approx([1.5 * WIDTH, 1.5 * WIDTH, 1.25 * WIDTH, 1.0 * WIDTH, 0.75 * WIDTH, 0.5 * WIDTH], abs=0.15)
  assert view.rim(False, np.array([5.0, 60.0])) == pytest.approx(-0.5 * WIDTH)


def test_the_road_comes_nearer_and_turns_with_the_car():
  view = after(0.3, lines=ROAD, speed=10.0, yaw=0.2)
  y = R.Middle(view.middle()).beside(np.array([30.0]), np.float64(0.0))[1][0]
  assert y == pytest.approx(30.0 * math.tan(0.06), abs=0.3)                             # to the left: the lane goes off to the right


def test_without_a_lane_the_models_own_lines_come_back():
  view = after(lines=ROAD)
  state = road(road_marks=told(100.4, marks=[mark(1, "crosswalk", box(10, 14, 0, 1))]))
  now = run(view, state, 100.4, 0.14)
  assert 0.3 < view.road < 0.7 and view.amount == 1.0
  now = run(view, state, now, 0.3)
  assert view.road == 0.0 and view.paint is not None
  assert run(view, road(road_marks=told(now, lines=ROAD[2:4], center=middle(1.0))), now, 0.1) and 0.0 < view.road < 1.0
  assert set(view.lines) == {0, 1} and places(view)["white", 0] == pytest.approx(1.0 - 1.75, abs=0.02)      # afresh, from nowhere


def test_the_road_stays_without_a_single_line():
  """In front of a crosswalk none may be seen: the middle of the lane is still known."""
  view = after(lines=ROAD)
  state = road(road_marks=told(100.4, center=middle(), marks=[mark(1, "crosswalk", box(4, 8, 0, 1))]))
  run(view, state, 100.4, 0.4)
  assert view.road == 1.0 and view.lines == {} and view.sides == pytest.approx([-2.0, 3.0])
  alone = after(center=middle(), count=3, index=2)                                     # and from the beginning
  assert alone.road == 1.0 and alone.sides == [-1.0, 2.0]


def test_our_lanes_lines_that_the_picture_does_not_show_are_the_models():
  from cluster_road_draw import unseen_lines
  lanes = [(straight(y), "solid", 0.8) for y in SIDES]

  def missing(view, lanes=lanes):
    return [(points[0].lateral_m, style, round(opacity, 2)) for points, style, opacity in unseen_lines(lanes, R.Middle(view.middle()), view)]
  assert missing(after(lines=ROAD)) == []
  assert missing(after(lines=[v for v in ROAD if v["place"] != 1])) == [(1.75, "solid", 0.8)]
  assert missing(after(center=middle())) == [(-1.75, "solid", 0.8), (1.75, "solid", 0.8)]
  assert missing(after(center=middle(1.5))) == []                                       # none of them is where ours would be
  assert missing(after(center=middle()), []) == []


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


def test_a_kerb_comes_goes_and_moves_softly():
  view = after(lines=ROAD)
  state = road(road_marks=told(100.4, lines=ROAD, **kerbs()))
  now = run(view, state, 100.4, 0.14)
  assert 0.3 < view.kerbs[0].shown < 0.7
  now = run(view, state, now, 0.3)
  assert view.kerbs[0].shown == 1.0 and np.allclose(view.kerbs[1].off, 7.0)
  state = road(road_marks=told(now, lines=ROAD, **kerbs(right=7.5)))
  now = run(view, state, now, 0.1)
  assert ((view.kerbs[1].off > 7.05) & (view.kerbs[1].off < 7.45)).all()
  run(view, road(road_marks=told(now, lines=ROAD)), now, 0.4)
  assert view.kerbs == [None, None]


def test_a_kerb_that_is_far_elsewhere_does_not_sweep_across_the_road():
  view = after(lines=ROAD, **kerbs())
  now, state = 100.4, road(road_marks=told(100.4, lines=ROAD, **kerbs(right=12.0)))
  for _ in range(40):
    now = run(view, state, now, 0.02)
    between = (view.kerbs[1].off > 7.1) & (view.kerbs[1].off < 11.9)
    assert (view.kerbs[1].seen[between] < 0.06).all()
  assert np.allclose(view.kerbs[1].off, 12.0, atol=0.05) and view.kerbs[1].seen.min() > 0.9


def test_kerbs_stay_where_they_are_when_the_lane_changes():
  view = after(lines=ROAD, center=middle(1.7), **kerbs())
  over = [{**v, "place": v["place"] - 1} for v in ROAD]                                 # we are in the lane to the right now
  run(view, road(road_marks=told(100.4, lines=over, center=middle(5.2), **kerbs(12.5, 3.5))), 100.4, 0.02)
  assert np.allclose(view.kerbs[0].off, 12.5) and np.allclose(view.kerbs[1].off, 3.5)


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


def test_side_roads_stay_on_the_ground_while_the_car_turns():
  view = M.RoadMarksView()
  state = road(road_marks=told(sides=CROSS["sides"], speed=5.0, yaw=-0.4))
  run(view, state, 100.0 - 0.02, 0.42)
  near, far, _inner = view.roads[1].seen(view.now)
  c, s = math.cos(0.16), math.sin(0.16)                                                 # 0.4 s to the right
  way = 5.0 / 0.4 * np.array([s, 1.0 - c])
  want = np.array([20.0, 7.0]) - way
  assert near[0] == pytest.approx([want[0] * c + want[1] * s, want[1] * c - want[0] * s], abs=0.05)
  assert np.hypot(*(far[0] - near[0])) == pytest.approx(22.0, abs=1e-6) and view.road == 0.0


def test_side_roads_glide_to_where_a_new_message_has_them():
  def ahead(view):
    return float(view.roads[1].seen(view.now)[0][0, 0])
  view = after(center=middle(), sides=[side(1, 20, 42, 7.0)])
  assert view.roads[1].shown > 0.9
  state = road(road_marks=told(100.4, center=middle(), sides=[side(1, 22, 44, 7.0)]))
  now, seen = 100.4, [ahead(view)]
  for _ in range(40):
    now = run(view, state, now, 0.02)
    seen.append(ahead(view))
  assert np.all(np.diff(seen) >= 0.0) and np.diff(seen).max() < 0.3 and seen[10] == pytest.approx(22.0 - 2.0 * math.exp(-1.0), abs=0.15) and seen[-1] > 21.95
  gone = road(road_marks=told(now, center=middle()))
  now = run(view, gone, now, 0.1)
  assert 0.2 < view.roads[1].shown < 0.6 and view.crossing() is None
  run(view, gone, now, 0.7)
  assert view.roads == {}
  other = side(1, 25, 47, 7.0)
  other = {**other, "near": other["near"][2:], "far": other["far"][2:]}
  view = after(center=middle(), sides=[side(1, 20, 42, 7.0)])
  run(view, road(road_marks=told(100.4, center=middle(), sides=[other])), 100.4, 0.02)
  assert ahead(view) == pytest.approx(other["near"][0])                               # another shape: there at once


def test_kerbs_have_gaps_where_roads_go_off_and_our_road_an_end():
  view = after(lines=ROAD, **kerbs(), **CROSS, speed=10.0)
  assert view.open_now(view.mouths[0]) == [(pytest.approx(16.0, abs=0.05), pytest.approx(38.0, abs=0.05), 1.0)] and view.open_now() == []
  assert view.end_now() is None and view.crossing() == pytest.approx(27.0, abs=0.05)
  view = after(0.12, lines=ROAD, **kerbs(), leftOpen=[20.0, 1000.0], rightOpen=[20.0, 1000.0], roadEnd=42.0)
  end, seen = view.end_now()
  assert end == pytest.approx(42.0) and 0.1 < seen < 0.7
  assert view.open_now()[-1][0] == pytest.approx(42.0)                                  # nor is there any line behind it
  turning = road(road_marks=told(100.2, sides=CROSS["sides"], roadEnd=30.0))
  run(view, turning, 100.2, 0.4)
  assert view.end_now() is None and view.joined == 1.0 and view.road == 0.0             # the way that we go does not end then


# --- the traffic light -----------------------------------------------------------------------------------------------
def word(lamp, seconds, at):
  return M.Told(lamp, seconds, M.Said(at))


def test_green_is_shown_only_when_it_is_known_to_be_one():
  """trafficState 2 only says that the model means to drive on, on an open road nearly always."""
  rule = M.SignalRule()
  assert all(rule.lamp(2, 0, None, t * 0.1) is None for t in range(100))
  assert rule.lamp(1, 0, None, 10.0) == M.RED                             # at once
  assert rule.lamp(2, 0, None, 10.1) == M.GREEN and rule.lamp(2, 0, None, 12.0) == M.GREEN       # just after red, for 2 s
  assert rule.lamp(2, 0, None, 12.2) is None
  assert rule.lamp(2, 2, None, 13.0) == M.GREEN                           # the camera sees it
  assert rule.lamp(0, 0, word("green", 9, 14.0), 14.0) == M.GREEN         # the navigation says so
  assert rule.lamp(0, 0, word("red", 9, 19.0), 19.0) is None and rule.lamp(0, 1, None, 19.1) is None
  assert rule.lamp(2, 0, None, 20.0) is None


def test_no_green_while_the_camera_sees_red():
  rule = M.SignalRule()
  assert rule.lamp(1, 1, None, 0.0) == M.RED
  assert rule.lamp(2, 1, None, 0.1) is None and rule.lamp(2, 1, None, 1.0) is None       # the model means to go: the light is still red
  assert rule.lamp(2, 0, None, 1.2) is None                               # nor is it another one when nobody sees it any more
  assert rule.lamp(0, 1, word("green", 9, 2.9), 3.0) is None and rule.lamp(2, 1, word("green", 9, 2.9), 3.1) is None    # nor by the navigation
  assert rule.lamp(2, 0, word("green", 9, 2.9), 3.2) is None and rule.lamp(2, 0, word("green", 8, 3.9), 4.0) == M.GREEN   # but what it says after that is


def test_a_red_one_that_the_navigation_tells_of_later_wins_over_the_cameras_green():
  """The web has the same rule and the same test (traverse_pretty_marks.test.mjs)."""
  rule = M.SignalRule()
  old = word("red", 9, 9.5)
  assert rule.lamp(2, 2, old, 10.0) == M.GREEN and rule.lamp(2, 2, old, 10.4) == M.GREEN     # told before the camera began to see green: over
  assert rule.seconds(M.GREEN, old) == rule.seconds(M.RED, old) == 0
  for k in range(100):                                                    # and then anew every second, while the camera goes on seeing green
    now = 10.5 + 0.05 * k
    told_now = word("red", 8 - int(k / 20), 10.5 + int(k / 20))
    assert rule.lamp(2, 2 if k % 30 else 0, told_now, now) == M.RED and rule.seconds(M.RED, told_now) == told_now.seconds
  assert rule.lamp(2, 1, told_now, now + 0.1) == M.RED and rule.lamp(2, 0, told_now, now + 0.2) == M.RED
  assert rule.lamp(2, 2, None, now + 1.0) == M.GREEN                      # it is over
  rule = M.SignalRule()
  assert rule.lamp(2, 2, None, 20.0) == M.GREEN and rule.lamp(2, 0, None, 21.0) is None and rule.lamp(2, 2, None, 22.0) == M.GREEN
  assert rule.lamp(2, 2, word("red", 5, 21.5), 22.1) == M.RED             # what it lost sight of for a moment is the same green one
  rule = M.SignalRule()
  assert rule.lamp(1, 0, old, 10.0) == M.RED and rule.seconds(M.RED, old) == 9


def lit(view, state, now, seconds):
  light = None
  for _ in range(round(seconds / 0.02)):
    now += 0.02
    view.update(state, now)
    light = view.light(state, state.model_path, now, 0.02)
  return light, now


def test_the_light_fades_and_stands_over_the_stop_line():
  view = M.RoadMarksView()
  state = road(road_marks=told(marks=[mark(1, "stopLine", box(24, 24.5, -5, 5))]), road_signal=(1, 0))
  light, now = lit(view, state, 100.0, 0.1)
  assert 0.1 < light.alpha < 0.6
  light, now = lit(view, state, now, 0.3)
  assert light.alpha == 1.0 and light.lamps == (1.0, 0.0, 0.0) and light.forward == pytest.approx(24.25, abs=0.1)
  light, now = lit(view, replace(state, road_signal=(0, 0)), now, 0.4)
  assert light is None


def test_the_light_needs_no_road_marks():
  state = road(road_signal=(1, 0), model_path=straight(0.0, 40), speed_kph=0.0)
  light, _now = lit(M.RoadMarksView(), state, 100.0, 0.5)
  assert light.alpha == 1.0 and 38.0 < light.forward < 45.0               # where the model means to stop


def test_the_seconds_left_are_the_navigations():
  state = road(road_signal=(1, 1), nav_signal=HudTrafficSignal("red", 12, 100.0))
  light, _now = lit(M.RoadMarksView(), state, 100.0, 0.4)
  assert light.seconds == 12
  light, _now = lit(M.RoadMarksView(), replace(state, nav_signal=HudTrafficSignal("green", 12, 100.0)), 100.0, 0.4)
  assert light.lamps[0] == 1.0 and light.seconds == 0                     # not the seconds of another lamp


def test_a_red_one_far_away_is_not_the_light_ahead():
  def seen(plan, metres):
    view, now, light = M.RoadMarksView(), 100.0, None
    for k in range(3):                                                    # the navigation counts down
      state = replace(road(), road_signal=plan, nav_signal=HudTrafficSignal("red", 30 - k, now + 0.01, metres))
      light, now = lit(view, state, now, 1.0)
    return light
  for metres in (None, 80):
    assert seen((2, 2), metres).lamps == (1.0, 0.0, 0.0) and seen((2, 2), metres).seconds > 0
  assert seen((2, 2), 400).lamps == (0.0, 0.0, 1.0) and seen((2, 2), 400).seconds == 0       # the camera sees a green one before that
  assert seen((1, 0), 80).seconds > 0 and seen((1, 0), 400).lamps == (1.0, 0.0, 0.0) and seen((1, 0), 400).seconds == 0      # whose seconds?


def test_an_older_green_is_not_believed_after_a_red():
  view, state = M.RoadMarksView(), road()
  light, now = lit(view, replace(state, road_signal=(1, 1)), 100.0, 1.0)
  assert light.lamps == (1.0, 0.0, 0.0)
  for k in range(3):                                                      # the plan means to drive on, the navigation says anew that it is red
    light, now = lit(view, replace(state, road_signal=(2, 0), nav_signal=HudTrafficSignal("red", 9 - k, now)), now, 1.0)
    assert light is None or light.lamps[2] == 0.0
  view, green = M.RoadMarksView(), HudTrafficSignal("green", 20, 100.0)
  _light, now = lit(view, replace(state, road_signal=(1, 1), nav_signal=green), 100.1, 0.8)
  light, now = lit(view, replace(state, road_signal=(-1, 0), nav_signal=green), now, 0.8)
  assert light is None
  light, now = lit(view, replace(state, road_signal=(2, 2), nav_signal=green), now, 0.4)      # the camera sees it: green, but whose seconds?
  assert light.lamps[2] > 0.9 and light.seconds == 0
  light, now = lit(view, replace(state, road_signal=(2, 2), nav_signal=replace(green, received_at=now)), now, 0.4)
  assert light.seconds == 20


# --- who told of it last ----------------------------------------------------------------------------------------------
class Comma:
  """What the panel reads of a light, message by message, each with the time that the comma made it, and both roads that show it.
  ahead: this computer's clock less the comma's, on a Jetson."""

  def __init__(self, source="network", ahead=None):
    from cluster_live import OpenpilotLiveSource
    self.live, self.ahead, self.source = object.__new__(OpenpilotLiveSource), ahead or 0.0, source
    self.live.sm = sm = type("Sub", (dict,), {})()
    sm.recv_time, sm.logMonoTime, sm.alive, sm.valid = {}, {}, {}, {}
    if ahead is not None:
      sm.generations, sm.ahead = {}, ahead
    self.live._nav_signal, self.live._nav_signal_source, self.live._next_signal_read, self.live.params_memory = None, "", 0.0, {}
    self.live.road_marks_mode = True
    self.navi_live, self.roads = None, (M.RoadMarksView(), SC.Scene())

  def say(self, name, data, t):
    """t: by this computer's clock"""
    sm = self.live.sm
    sm[name], sm.recv_time[name], sm.logMonoTime[name], sm.alive[name], sm.valid[name] = data, t, round(t * 1e9), True, True
    if hasattr(sm, "generations"):
      sm.generations[name] = round((t - self.ahead) * 1e9)

  def plan(self, t, traffic, seen):
    self.say("longitudinalPlan", SimpleNamespace(trafficState=traffic, signalObservationColor=seen), t)

  def tell(self, t, lamp, seconds, metres, sent=None):
    """The navigation tells of a light: sent, when the comma sends it (once more)."""
    if self.source == "network":
      item = SimpleNamespace(visible=True, meta=SimpleNamespace(present=True, receivedMonoTimeNanos=round((t - self.ahead) * 1e9)), distanceM=metres,
                             **{lamp + "Valid": True, lamp + "On": True, lamp + "RemainSec": seconds})
      self.say("carrotNavi", SimpleNamespace(schemaVersion=1, connected=True, trafficSignal=item), sent or t)
    else:
      record = {"lamp": lamp, "remain": seconds, "distance": metres, "ts": sent or t} | ({"source": "navdy"} if self.source == "navdy" else {})
      self.live.params_memory["TrafficLight"] = json.dumps(record)

  def see(self, now, dt=0.05):
    """What both roads show then: (the lamp, the seconds left) or None"""
    source = "navdy" if self.source == "navdy" else "network"
    self.live.sm["carrotMan"] = SimpleNamespace(externalNavigationSource=source, externalNavigationActive=True)
    self.live.sm.recv_time["carrotMan"], self.live.sm.alive["carrotMan"] = now, True
    navi = self.live.sm.get("carrotNavi")
    signal = self.live._navigation_signal(self.live.sm["carrotMan"], navi, navi is not None, now)
    state = self.live._with_road_marks(replace(road(), nav_signal=signal, navi_live=self.navi_live))
    self.roads[0].update(state, now)
    self.roads[1].update(state, now)
    lights = self.roads[0].light(state, state.model_path, now, dt), self.roads[1].light
    return [light and (("red", None, "green")[light.lamps.index(max(light.lamps))], light.seconds) for light in lights]

  def go(self, start, end, plan=None):
    """Frames, 20 a second, and before each of them a plan, if there is one."""
    for k in range(1, round((end - start) * 20) + 1):
      if plan is not None:
        self.plan(start + k * 0.05, *plan)
      shown = self.see(start + k * 0.05)
    return shown


BOTH = pytest.mark.parametrize("ahead", [None, 10.0, -10.0, 3500.0], ids=["comma", "+10", "-10", "+3500"])


@BOTH
@pytest.mark.parametrize("seen_before", [False, True])
def test_who_told_of_it_last_does_not_depend_on_when_it_is_drawn(ahead, seen_before):
  comma = Comma(ahead=ahead)
  now = 5000.0
  comma.go(now, now + 0.45, (1, 1))
  comma.plan(now + 0.49, 2, 2)                                            # the camera sees a green one,
  if seen_before:
    comma.see(now + 0.5)
  comma.tell(now + 0.53, "red", 15, 50)                                   # and then the navigation tells of a red one, before the next frame
  comma.see(now + 0.55)
  assert comma.go(now + 0.55, now + 1.2, (2, 2)) == [("red", 15)] * 2


@BOTH
def test_a_plan_that_is_drawn_again_does_not_tell_of_a_red_one_again(ahead):
  comma = Comma(ahead=ahead)
  now = 5000.0
  comma.plan(now, 1, 1)
  comma.go(now, now + 0.25)
  comma.tell(now + 0.25, "green", 15, 50)
  assert comma.go(now + 0.25, now + 0.45)[0][0] == "red"                  # as long as the plan stops for it
  comma.live.sm.alive["longitudinalPlan"] = False
  assert comma.go(now + 0.45, now + 1.2) == [("green", 15)] * 2


@pytest.mark.parametrize("source", ["network", "navdy", "legacy"])
def test_the_colour_and_the_distance_are_those_of_one_light(source):
  def shown(plan, metres, others, lamp="red"):
    comma, now = Comma(source), 5000.0
    comma.navi_live = SimpleNamespace(traffic_light=SimpleNamespace(distance_m=others)) if others is not None else None
    comma.go(now, now + 1.0, plan)
    comma.tell(now + 1.0, lamp, 16, metres)
    return comma.go(now + 1.0, now + 1.8, plan)
  for others in (None, 50, 400):
    assert shown((2, 2), 400, others) == [("green", 0)] * 2               # so far away it is not the light before us, whatever else is told
    assert shown((2, 2), 50, others) == [("red", 16)] * 2
    assert shown((1, 1), 150, others) == [("red", 16)] * 2 and shown((1, 1), 151, others) == [("red", 0)] * 2
    assert shown((2, 0), 400, others, "green") == [None] * 2 and shown((2, 0), 50, others, "green") == [("green", 16)] * 2


def test_one_far_away_does_not_make_the_next_one_old():
  """The same colour and seconds, but of another light, or one that stood still in between: it holds and counts from when it was told."""
  for source in ("network", "navdy", "legacy"):
    comma, now, green = Comma(source), 5000.0, (2, 2)
    comma.go(now, now + 0.5, (1, 1))
    comma.tell(now + 1.0, "red", 15, 155)
    comma.go(now + 0.5, now + 3.0, green)
    comma.tell(now + 3.0, "red", 15, 135)
    assert comma.go(now + 3.0, now + 3.4, green) == [("red", 15)] * 2
    assert comma.go(now + 3.4, now + 3.95, green) == [("red", 15)] * 2
    comma.tell(now + 3.95, "red", 14, 125)
    assert comma.go(now + 3.95, now + 4.75, green) == [("red", 14)] * 2
    # told again within the same second it does not start to count anew
    comma.tell(now + 4.75, "red", 14, 117)
    assert comma.go(now + 4.75, now + 5.2, green) == [("red", 13)] * 2


def test_seconds_that_do_not_go_by_do_not_begin_anew():
  for source in ("network", "navdy", "legacy"):
    comma, now, green = Comma(source), 5000.0, (2, 2)
    comma.go(now, now + 0.5, (1, 1))
    left = []
    for k in range(4):                                                     # the car comes nearer, but it always says 15
      comma.tell(now + 0.5 + k * 0.85, "red", 15, 145 - 10 * k)
      for j in range(17):
        left.append(comma.go(now + 0.5 + k * 0.85 + j * 0.05, now + 0.55 + k * 0.85 + j * 0.05, green)[0][1])
    left = left[left.index(15):]                                           # (it is read ten times a second)
    assert left == sorted(left, reverse=True) and left[-1] == 12


def test_what_the_comma_says_again_is_no_newer():
  for source in ("network", "navdy", "legacy"):
    comma, now = Comma(source), 5000.0
    comma.go(now, now + 0.5, (1, 1))
    comma.tell(now + 0.5, "red", 15, 50)
    comma.go(now + 0.5, now + 1.0, (1, 1))
    comma.go(now + 1.0, now + 1.2, (2, 2))
    comma.tell(now + 0.5, "red", 15, 50, sent=now + 1.2)
    assert comma.go(now + 1.2, now + 2.0, (2, 2)) == [("green", 0)] * 2


@BOTH
def test_a_colour_without_its_seconds_is_one_too(ahead):
  comma, now = Comma(ahead=ahead), 5000.0
  comma.go(now, now + 1.0, (2, 2))
  for k in range(6):                                                      # for as long as it is told, not only for the first word's 2.5 s
    comma.tell(now + 1.0 + k, "red", 0, 50)
    assert comma.go(now + 1.0 + k, now + 2.0 + k, (2, 2)) == [("red", 0)] * 2
  assert comma.go(now + 7.0, now + 9.0, (2, 2)) == [("green", 0)] * 2


# --- which lane ------------------------------------------------------------------------------------------------------
def test_which_lane_is_ours_is_known_while_it_is_told():
  view = M.RoadMarksView()
  assert view.lane == (0, 0)
  for i in range(12):
    view.update(replace(base_state(), road_marks=told(0.05 * i, center=middle(), lines=[line(-1, "solid"), line(0, "dashed"), line(1, "solid")], count=2, index=2)), 0.05 * i)
  assert view.lane == (2, 2)


# --- posts, and the way it is projected ------------------------------------------------------------------------------
def test_the_posts_move_and_go_like_the_marks():
  def post(name, x):
    return dict(id=name, x=x, y=-5.0, height=0.75, alpha=1.0, striped=True)
  view = M.RoadMarksView()
  state = road(road_marks=told(speed=10.0, posts=[post(1, 12.0), post(2, 15.0)]))
  run(view, state, 100.0 - 0.02, 0.32)
  place, alpha = R.post_order(R.PANEL, view)
  assert place[:, 0].tolist() == pytest.approx([9.0, 12.0], abs=0.05) and alpha.min() > 0.9
  state = road(road_marks=told(100.3, speed=10.0, posts=[post(2, 12.0)]))
  run(view, state, 100.3, 0.4)
  place, alpha = R.post_order(R.PANEL, view)
  assert view.posts.ids[0] == 2 and alpha[0] > 0.95 and (len(alpha) == 1 or alpha[1] < 0.2)


def test_the_road_is_seen_from_high_behind_with_our_car_small():
  x, y = R.project(np.array([R.REAR_M, 60.0, 1e6]), np.array([0.0, 0.0, 0.0]))[..., 0], R.project(np.array([R.REAR_M, 60.0, 1e6]), np.zeros(3))[..., 1]
  assert np.allclose(x, 960.0) and y[0] == pytest.approx(R.EGO_Y) and 0.2 < y[2] / 462.0 < 0.3 and y[2] < y[1] < y[0]


def test_every_outline_is_covered_once():
  arrow = np.array([(0, -.08), (3.0, -.08), (3.0, -.38), (5.0, 0), (3.0, .38), (3.0, .08), (0, .08)])
  rings = [np.array(box(10, 14, 0, 0.45)).reshape(-1, 2), arrow + (20, 1), arrow[::-1] + (30, 1), np.array(box(0, 30, -8, -5)).reshape(-1, 2),
           np.array([(0, 0), (8, 0), (8, 3), (5, 3), (5, 1), (3, 1), (3, 3), (0, 3)], float) + (40, 0)]
  shapes = M.Shapes(rings)

  def area(ring):
    after = np.roll(ring, -1, axis=0)
    return abs(np.sum(ring[:, 0] * after[:, 1] - ring[:, 1] * after[:, 0])) * 0.5
  surface = shapes.index[(shapes.index < len(shapes.points)).reshape(-1, 3).all(axis=1).repeat(3)].reshape(-1, 3)
  corners = shapes.points[surface]
  a, b = corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
  sizes = np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) * 0.5
  for i, ring in enumerate(rings):
    assert sizes[shapes.owner[surface[:, 0]] == i].sum() == pytest.approx(area(ring), rel=0.04), i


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
def test_all_of_it_is_on_the_screen_and_goes_again(screen):
  _renderer, draw = screen()
  plain = draw(road(cruise_display_state="engaged", left_road_edge_points=straight(-9.0), right_road_edge_points=straight(9.0)), 30)
  got = draw(crossing, 30)

  def pixel(picture, x, y, up=0.0):
    px, py = R.project(x, y, up)
    return picture[int(round(float(py))), int(round(float(px)))]
  r, g, b = pixel(got, 18.0, -5 + 0.9 * 9 + 0.22)
  assert min(r, g, b) > 180 and pixel(plain, 18.0, -5 + 0.9 * 9 + 0.22).max() < 60        # a bar of the crosswalk
  assert pixel(got, 18.0, -5 + 0.9 * 9 + 0.67).max() < 60                                 # and between two of them
  blue = pixel(got, 4.0, 5.25)
  assert blue[2] > 1.7 * blue[0] and blue[2] > 150
  assert pixel(got, 12.0, 8.75).min() > 100 and pixel(got, 18.0, 8.75).max() < 60          # no line level with the crosswalk
  beam = pixel(got, 8.0, 8.75 + R.EDGE_OUT_M + 0.45)
  assert beam[0] > 40 and beam[0] > beam[2] + 5
  for post in (4.0, 7.0):
    around = [pixel(got, post, -5.25, up) for up in np.linspace(0.05, 0.7, 14)]
    assert any(c[0] > 150 and c[0] > 2 * c[2] for c in around) and any(c.min() > 140 for c in around)     # red and white
  again = draw(replace(crossing(0.0), road_marks=None, road_signal=(0, 0)), 40)
  assert np.abs(again - plain).max() <= 1


@RENDER
def test_the_other_parts_of_the_panel_stay(screen):
  """Nothing outside of the middle field changes with it."""
  _renderer, draw = screen()
  nav = HudRouteGuidance(130, 2, "국제대로", 38900, 2820, "navdy", turn_type=13)
  plain = draw(road(cruise_display_state="engaged", route_guidance=nav), 30)
  got = draw(lambda now: crossing(now, route_guidance=nav), 30)
  other = np.abs(got - plain).max(axis=2)
  other[:, int(R.LEFT) - 1:int(R.RIGHT) + 2] = 0
  assert other.max() <= 1
  assert np.abs(got - plain)[20:110, 790:1130].max() <= 1                                   # the turn


@RENDER
@pytest.mark.parametrize("ffsd", [False, True])
def test_a_message_without_junctions_is_drawn_as_before_there_were_any(screen, ffsd):
  pictures = []
  for more in ({}, dict(sides=[], leftOpen=[], rightOpen=[], roadEnd=0.0)):
    renderer, draw = screen()
    renderer.set_ffsd_mode(ffsd)
    pictures.append(draw(lambda now, more=more: crossing(now, more={**kerbs(), **more}), 12))
  assert np.array_equal(*pictures)


@RENDER
def test_where_roads_meet_there_is_one_ground_and_one_kerb(screen):
  _renderer, draw = screen()

  def scene(now, **more):
    eof = math.floor(now * 10.0) / 10.0
    return road(road_marks=told(eof, lines=[line(0, "dashed"), line(1, "solid")], gaps=(18.0, 44.0), **kerbs(5.0, 5.0), **more), model_path=())
  roads = [side(1, 20, 42, 5.0, line=False), side(2, 20, 42, -5.0, True, line=False)]
  plain = draw(scene, 30)
  got = draw(lambda now: scene(now, sides=roads, leftOpen=[20.0, 42.0], rightOpen=[20.0, 42.0]), 30)

  def pixel(picture, x, y):
    px, py = R.project(x, y)
    return picture[int(round(float(py))), int(round(float(px)))]
  row = np.array([pixel(got, 31.0, y) for y in np.linspace(3.5, 7.5, 60)])               # out of our road into the other
  assert np.ptp(row, axis=0).max() <= 1 and row.min() > pixel(plain, 31.0, 11.0).min()
  assert np.array([pixel(plain, 31.0, y) for y in np.linspace(4.7, 5.3, 20)]).max() > row.max() + 15             # our kerb was there
  assert max(pixel(got, x, 5.0).max() for x in np.linspace(12.0, 14.0, 9)) > row.max() + 15                        # and still is before it
  assert pixel(got, 26.0, 20.0)[0] > pixel(plain, 26.0, 20.0)[0]
  far = draw(lambda now: scene(now, sides=roads, leftOpen=[20.0, 1000.0], rightOpen=[20.0, 1000.0], roadEnd=42.0), 30)
  at = R.project(42.0, 0.0)
  across = far[int(at[1]) - 2:int(at[1]) + 3, 940:980].max(axis=0)
  assert across.min() > 25                                                               # the kerb of the road that ours meets
  assert (far[int(R.project(60.0, 0.0)[1]), 940:980] == L3.BG[:3]).all()                    # and nothing of ours behind it


@RENDER
@pytest.mark.parametrize("layout,camera", [(2, False), (3, True)])
def test_layout_2_and_the_camera_mode_know_nothing_of_it(screen, layout, camera):
  renderer, draw = screen(layout)
  renderer.set_ar_mode(camera)
  # they read neither the messages nor the new road
  plain = draw(lambda now: replace(crossing(now), road_marks=None, road_signal=(0, 0)), 20)
  got = draw(crossing, 20)
  assert np.abs(got - plain).max() <= 1 and "_road_canvas" not in vars(renderer)


@RENDER
def test_the_road_is_the_same_dark_one_by_day(screen):
  """All else of this cluster is always dark."""
  pictures = []
  for theme in ("dark", "light"):
    _renderer, draw = screen(theme=theme)
    pictures.append(draw(lambda now: crossing(now, exterior_lamps=2), 20))
  assert np.abs(pictures[0] - pictures[1])[120:462, 604:1316].max() <= 1


@RENDER
def test_a_road_that_cannot_be_drawn_is_layout_2s(screen, capsys):
  renderer, draw = screen()
  draw(crossing, 3)
  renderer._road_things = lambda *_a: 1 / 0
  with pytest.raises(AssertionError):
    draw(crossing)                                            # the panel goes on, with the road off for a while
  assert renderer._ambient_step_errors_logged == set() and "_road_off_until" in vars(renderer)
  assert "Custom cluster road failed" in capsys.readouterr().out


def test_recordings_can_be_played(tmp_path):
  path = tmp_path / "marks.json"
  path.write_text(json.dumps([{"t": 0.2 * i, "msg": message(50.0 + 0.2 * i, marks=[mark(i, "arrow", box(1, 2, 0, 1))])} for i in range(5)]))
  recording = Recording(path)
  assert recording.at(0.0) is None and recording.at(0.5).marks[0].id == 2 and recording.at(100.5, start=100.0).received == pytest.approx(100.48)
