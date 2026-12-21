"""Curve speed from the Navdy route preview (TMAP / Naver, 2026-11-15, review fixes 2026-11-16)."""
import math
from types import SimpleNamespace as NS

import pytest

from collections import defaultdict, deque

from openpilot.selfdrive.carrot.curve_speed import (
  APPROACH_DECEL, NO_LIMIT_KPH, RELEASE_HOLD, RELEASE_RATE_KPH, RESPONSE_TIME,
)
from openpilot.selfdrive.carrot import route_preview_speed
from openpilot.selfdrive.carrot.route_preview_speed import (
  HOLD_MARGIN_KPH, LAG_MARGIN_S, ROUTE_RESPONSE_TIME, FrozenPreviewGuard, RoutePreviewCurveSpeed, RouteSpeedMap, corners,
  preview_curve_speed,
)
from openpilot.selfdrive.navdy.navigation import FeedbackTracker, RoutePreview, preview_points


def split(vertices, gap=39.0):
  """Map vertices no more than `gap` m apart, as the producers require (straights get intermediate vertices)."""
  out = [vertices[0]]
  for a, b in zip(vertices, vertices[1:]):
    n = max(1, math.ceil(math.dist(a, b) / gap))
    out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
  return out

BUDGET = 1.9 / 0.8   # AutoCurveSpeedFactor 80 %, the user's setting


def kph(radius, budget=1.9):
  return math.sqrt(budget * radius) * 3.6


def route(straight_m=200.0, radius=100.0, left=True, total=400.0, step=5.0, heading=0.0):
  """Points every `step` m exactly on the road: `straight_m` along `heading` (rad from north), then a constant-radius
  arc (a densely drawn map)."""
  points, x, y, h = [(0.0, 0.0)], 0.0, 0.0, heading
  travelled = 0.0
  while travelled + step <= total + 1e-9:
    if travelled >= straight_m and radius:
      h += (-1 if left else 1) * step / radius   # heading measured clockwise from north
    x += step * math.sin(h)
    y += step * math.cos(h)
    travelled += step
    points.append((round(x, 2), round(y, 2)))
  return tuple(points)


def resample(vertices, start=0.0, step=5.0, window=400.0):
  """What the phone sends (TMAP RouteWindow / Naver): the map polyline linearly interpolated every 5 m from the
  matched point `start` m along it, rounded to 1 cm."""
  segments, along = [], 0.0
  for a, b in zip(vertices, vertices[1:]):
    length = math.dist(a, b)
    if length > 0:
      segments.append((a, b, along, length))
      along += length

  def at(s):
    for a, b, s0, length in segments:
      if s <= s0 + length + 1e-9:
        t = (s - s0) / length
        return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
    return None

  origin, out, s = at(start), [(0.0, 0.0)], step
  while s <= window and (p := at(start + s)) is not None:
    out.append((round(p[0] - origin[0], 2), round(p[1] - origin[1], 2)))
    s += step
  return tuple(out)


def polygon_curve(radius, spacing, straight=150.0, turn_deg=90.0, phase=0.0, left=False):
  """A map drawing of a curve: straight north, vertices on the circle `spacing` m of chord apart, then straight."""
  sign = -1 if left else 1
  vertices = [(0.0, -straight - phase), (0.0, 0.0)]
  step, angle = 2 * math.asin(spacing / (2 * radius)), 0.0
  while angle + step <= math.radians(turn_deg) + 1e-9:
    angle += step
    vertices.append((sign * radius * (1 - math.cos(angle)), radius * math.sin(angle)))
  last = vertices[-1]
  vertices.append((last[0] + sign * 400 * math.sin(angle), last[1] + 400 * math.cos(angle)))
  return vertices


def test_straight_route_has_no_limit():
  result = preview_curve_speed(route(radius=0), 0.0, 20.0)
  assert result.approach_kph == NO_LIMIT_KPH and result.curve_kph == NO_LIMIT_KPH


@pytest.mark.parametrize('left', [True, False])
@pytest.mark.parametrize('heading', [0.0, 1.0, -2.5])
def test_curve_target_is_the_vision_physics_whatever_the_heading(left, heading):
  result = preview_curve_speed(route(straight_m=0, left=left, heading=heading), 0.0, 20.0, response_time=RESPONSE_TIME)
  assert result.curve_kph == pytest.approx(kph(100), rel=0.02)
  assert result.direction == (1.0 if left else -1.0)
  # in the curve already: the binding corner is within the response distance (about 32 m at 20 m/s)
  assert result.distance <= 32.5 and result.approach_kph == pytest.approx(result.curve_kph)


@pytest.mark.parametrize('radius', [30, 86, 150, 300, 600])
def test_densely_drawn_arcs(radius):
  points = resample(polygon_curve(radius, 5, straight=100, turn_deg=60))
  assert preview_curve_speed(points, 0.0, 20.0, 0.8, 30).curve_kph == pytest.approx(max(30.0, kph(radius, BUDGET)), rel=0.02)


@pytest.mark.parametrize('spacing', [5, 10, 20, 25, 30, 35, 39])
@pytest.mark.parametrize('phase', [0.0, 1.7, 3.3])
def test_map_vertex_spacing_does_not_change_the_curve(spacing, phase):
  """Review R1: an 86 m radius drawn with vertices up to 40 m apart (the producer's limit) and resampled every 5 m is
  still an 86 m radius (51 km/h at the user's 80 %), not a sharp kink at each vertex."""
  points = resample(polygon_curve(86, spacing, phase=phase))
  result = preview_curve_speed(points, 0.0, 20.0, 0.8, 30)
  assert 0.92 * kph(86, BUDGET) <= result.curve_kph <= 1.05 * kph(86, BUDGET)


@pytest.mark.parametrize('start', [0, 2, 4, 8, 12])
def test_starting_inside_a_coarsely_drawn_curve(start):
  points = resample(polygon_curve(86, 39, straight=0), start=start)
  assert preview_curve_speed(points, 0.0, 20.0, 0.8, 30).curve_kph == pytest.approx(kph(86, BUDGET), rel=0.05)


def test_sharp_corners_and_reversals_slow_to_the_floor():
  def speed(vertices):
    return round(preview_curve_speed(resample(vertices), 0.0, 20.0, 0.8, 30).curve_kph, 6)
  assert speed([(0, -100), (0, 100), (300, 100)]) == 30.0                    # a 90 degree junction
  assert speed([(0, -100), (0, 100), (3.54, 103.54), (300, 103.54)]) == 30.0  # two 45 degree vertices 5 m apart
  a, p, split = 0.0, (0.0, 100.0), [(0.0, -100.0), (0.0, 100.0)]
  for _ in range(2):
    a += math.radians(30)
    p = (p[0] + 5 * math.sin(a), p[1] + 5 * math.cos(a))
    split.append(p)
  a += math.radians(30)
  split.append((p[0] + 300 * math.sin(a), p[1] + 300 * math.cos(a)))
  assert speed(split) == 30.0                                                # three 30 degree vertices 5 m apart
  # Review R6: a U-turn drawn back along the same centreline is not a straight road.
  assert speed([(0, 0), (0, 100), (0, -300)]) == 30.0


def test_a_long_hairpin_keeps_its_radius():
  points = resample(polygon_curve(86, 20, straight=50, turn_deg=180))
  assert preview_curve_speed(points, 0.0, 20.0, 0.8, 30).curve_kph == pytest.approx(kph(86, BUDGET), rel=0.03)


def test_curves_beyond_a_straight_are_separate():
  """Review 2 N1: a gentle bend, 200 m of straight, then a junction turn the same way. The turn's limit starts at
  the turn, not at the bend."""
  h = math.radians(20)
  p1, p2 = (0.0, 50.0), (200 * math.sin(h), 50 + 200 * math.cos(h))
  p3 = (p2[0] + 300 * math.sin(h + math.pi / 2), p2[1] + 300 * math.cos(h + math.pi / 2))
  points = resample(split([(0, -50), (0, 0), p1, p2, p3]))
  turn = [c for c in corners(points) if abs(c.turn) > math.radians(80)][0]
  assert turn.start_m > 280 and turn.curve_start_m > 280
  # (the vision envelope: which corner limits, not when)
  assert preview_curve_speed(points, 0.0, 20.0, 0.8, 30, response_time=RESPONSE_TIME).approach_kph > 72.0


def test_the_straight_between_two_curves_changes_the_limit_smoothly():
  """Review 3 T5: a 45-80 m straight drawn with map segments under 40 m keeps the two curves apart; the turn's
  approach limit grows with the straight, without a jump to the floor."""
  limits = []
  for straight in (45, 50, 55, 60, 65, 80):
    h = math.radians(20)
    p1, p2 = (0.0, 50.0), (straight * math.sin(h), 50 + straight * math.cos(h))
    p3 = (p2[0] + 300 * math.sin(h + math.pi / 2), p2[1] + 300 * math.cos(h + math.pi / 2))
    limits.append(preview_curve_speed(resample(split([(0, -50), (0, 0), p1, p2, p3])), 0.0, 20.0, 0.8, 30,
                                      response_time=RESPONSE_TIME).approach_kph)
  assert all(b >= a for a, b in zip(limits, limits[1:])) and limits[0] > 50.0


def test_a_metre_more_of_straight_does_not_jump_the_limit():
  """Review 4 U6: 39 m against 40 m of straight between a bend and a junction turn the same way."""
  limits = []
  for straight in (39, 40):
    h = math.radians(20)
    p1, p2 = (0.0, 100.0), (straight * math.sin(h), 100 + straight * math.cos(h))
    p3 = (p2[0] + 300 * math.sin(h + math.pi / 2), p2[1] + 300 * math.cos(h + math.pi / 2))
    points = resample(split([(0, -50), (0, 0), p1, p2, p3]), start=65)
    limits.append(preview_curve_speed(points, 0.0, 14.3, 0.8, 30).approach_kph)
  assert abs(limits[0] - limits[1]) < 3.0


@pytest.mark.parametrize('radius,spacing,turn', [(86, 5, 33.32), (40, 30, 44.05), (86, 20, 40), (60, 15, 50)])
def test_short_arcs_between_straights_keep_their_radius(radius, spacing, turn):
  """Review 2 N7: a short arc drawn with a few vertices between straights."""
  points = resample(polygon_curve(radius, spacing, turn_deg=turn))
  assert preview_curve_speed(points, 0.0, 20.0, 0.8, 5).curve_kph == pytest.approx(kph(radius, BUDGET), rel=0.03)


def test_small_map_zigzags_and_kinks_are_not_curves():
  points = list(route(radius=0))
  points[40], points[41] = (points[40][0] + 1.0, points[40][1]), (points[41][0] + 1.0, points[41][1])
  assert preview_curve_speed(tuple(points), 0.0, 20.0).approach_kph == NO_LIMIT_KPH   # review R1 artefact
  kink = [(0, -100), (0, 150), (300 * math.sin(math.radians(5)), 150 + 300 * math.cos(math.radians(5)))]
  assert preview_curve_speed(resample(kink, start=100), 0.0, 20.0, 0.8, 30).approach_kph == NO_LIMIT_KPH


# Windows the comma would have had on 2026-12-20, from Naver captures of the route at four junctions: the map's
# vertices behind the 5 m points (0.1 m), the car's speed, and in the comment the radius the car drove (GPS heading).
LINK_JOINS = {
  'jinju_jc': ([(0.0, 0.0), (-293.8, 99.0), (-328.2, 105.0), (-380.3, 122.5)], 26.6),   # straight, R 2400 m
  'honam': ([(0.0, 0.0), (-18.9, 57.0), (-64.9, 251.6), (-68.1, 271.3), (-65.9, 306.2), (-75.8, 390.6)], 28.7),   # R 1200 m
  'yeongdong_far': ([(0.0, 0.0), (-3.8, 94.9), (-45.6, 290.5), (-62.0, 315.6), (-86.7, 386.3)], 25.3),   # R 660 m
  'yeongdong_near': ([(0.0, 0.0), (-28.0, 127.0), (-44.2, 152.1), (-61.4, 204.3), (-93.4, 283.0), (-140.0, 371.5)], 21.2),
}


def no_join(monkeypatch):
  """Without telling steps from curves (as at 7c505148)."""
  monkeypatch.setattr(route_preview_speed, '_steps', lambda points, along, verts, tolerance: [])
  monkeypatch.setattr(route_preview_speed, '_unseen', lambda points, along, verts, tolerance: None)


@pytest.mark.parametrize('name', sorted(LINK_JOINS))
def test_a_step_to_the_side_where_the_route_changes_link_is_not_a_curve(monkeypatch, name):
  """2026-12-20: at four junctions the route's polyline stepped 6-9 m to the side between two links while the car drove
  straight on; as vertices on a circle that was a 60-90 km/h curve at 100 km/h."""
  vertices, v = LINK_JOINS[name]
  points = resample(vertices)
  assert preview_curve_speed(points, 0.0, v, 0.6, 30).curve_kph >= 150.0
  no_join(monkeypatch)
  assert preview_curve_speed(points, 0.0, v, 0.6, 30).curve_kph < 115.0


@pytest.mark.parametrize('step', [6.0, 9.0, 12.0])
def test_a_step_on_a_straight_is_not_a_curve(step):
  points = resample([(0.0, 0.0), (0.0, 200.0), (step, 230.0), (step, 600.0)])
  assert preview_curve_speed(points, 0.0, 28.0, 0.6, 30).approach_kph == NO_LIMIT_KPH


# A ramp curve drawn with a step at its start (12/20 14:20, GPS radius 157 m), a loop ramp with one (19:23, 111 m),
# an S that moves 15 m sideways in 30 m, and a sharp S over a short chord.
CURVES_WITH_A_STEP = [
  [(0.0, 0.0), (-18.8, -82.9), (-28.1, -100.5), (-44.5, -147.7), (-61.0, -172.8), (-103.0, -215.5), (-229.2, -305.3)],
  [(0.0, 0.0), (33.6, -49.6), (45.5, -82.4), (42.9, -102.2), (45.6, -152.0), (44.0, -166.9), (35.5, -190.4),
   (23.1, -212.1), (8.1, -232.1), (-19.4, -253.4), (-56.1, -269.3), (-75.6, -273.7), (-125.5, -277.1)],
  [(0.0, 0.0), (0.0, 200.0), (15.0, 230.0), (15.0, 600.0)],
  [(0.0, 0.0), (0.0, 200.0), (11.0, 217.0), (11.0, 600.0)],
]


@pytest.mark.parametrize('index', range(len(CURVES_WITH_A_STEP)))
def test_a_curve_drawn_with_a_step_and_a_real_s_keep_their_speed(monkeypatch, index):
  points = resample(CURVES_WITH_A_STEP[index])
  joined = preview_curve_speed(points, 0.0, 20.0, 0.6, 30)
  assert joined.curve_kph < 100.0
  no_join(monkeypatch)
  assert joined == preview_curve_speed(points, 0.0, 20.0, 0.6, 30)


def legs(lengths, turns):
  """A polyline from north: straight legs, turning by `turns` degrees (right positive) between them."""
  x = y = h = 0.0
  path = [(x, y)]
  for length, turn in zip(lengths, [0] + turns, strict=True):
    h += math.radians(turn)
    x, y = x + length * math.sin(h), y + length * math.cos(h)
    path.append((x, y))
  return split(path)


def s_road():
  """450 m north, an 80 m radius S (23 degrees right, then left, drawn every 7th of the arc), 500 m north."""
  x = y = h = 0.0
  path = [(0.0, -450.0), (x, y)]
  for sign in (1, -1):
    for _ in range(7):
      nh = h + math.radians(sign * 23) / 7
      x += sign * 80 * (math.cos(h) - math.cos(nh))
      y += sign * 80 * (math.sin(nh) - math.sin(h))
      h = nh
      path.append((x, y))
  return split(path + [(x, y + 500)])


def ramp(straight):
  """A 9 m step to the right over 25 m, 60 m of straight, then a 55 m radius ramp curve of 35 degrees drawn as one
  chord."""
  h = math.radians(35)
  x, y = 9 + 55 * (1 - math.cos(h)), 55 * math.sin(h)
  return split([(0, -straight), (0, -85), (9, -60), (9, 0), (x, y), (x + 500 * math.sin(h), y + 500 * math.cos(h))])


def ramp_1420_moved():
  """The 14:20 ramp of CURVES_WITH_A_STEP with its second vertex 2 m away: the step and the ramp curve's next vertex
  turn almost alike."""
  vertices = list(CURVES_WITH_A_STEP[0])
  vertices[1] = (-16.8, -83.4)
  return vertices


# Review 2026-12-21 (Codex): road a step check could take for a step, each as one window (start m, car m/s).
REVIEW_WINDOWS = {
  's_road': (s_road(), 261.0, 30.0),
  'step_before_a_ramp': (ramp(150), 0.0, 25.0),
  'ramp_1420_moved': (ramp_1420_moved(), 0.0, 25.0),
  'zigzag': (legs([80, 25, 15, 25, 255], [16, -18, 14, -23]), 0.0, 25.0),
  'long_zigzag': (legs([100, 35, 25, 35, 35, 170], [10, -13, 16, -16, 11]), 0.0, 25.0),
  'loop_from_inside': (CURVES_WITH_A_STEP[1], 83.0, 25.0),
}


@pytest.mark.parametrize('name', sorted(REVIEW_WINDOWS))
def test_an_s_a_zigzag_and_curves_next_to_a_step_keep_their_speed(monkeypatch, name):
  """Review 2026-12-21 P1-1..P1-4, P2-1: a real S's vertices next to the pair turn too much for straight road, a
  ramp curve after a step keeps its own corner, and so do zigzags and a loop seen from inside."""
  vertices, start, v = REVIEW_WINDOWS[name]
  points = resample(vertices, start=start)
  joined = preview_curve_speed(points, 0.0, v, 0.6, 30)
  no_join(monkeypatch)
  assert joined == preview_curve_speed(points, 0.0, v, 0.6, 30)


@pytest.mark.parametrize('step', [6.0, 9.0])
def test_driving_past_a_step_on_a_straight_never_slows(monkeypatch, step):
  """From coming into view at the window's end (its other side not yet seen: no vote) to the car passing it (the
  window's start cuts it: a partial view, which the road map's straight votes outvote)."""
  vertices = split([(0.0, 0.0), (0.0, 700.0), (step, 730.0), (step, 1500.0)])
  assert all(applied == NO_LIMIT_KPH for _, applied, _, _ in drive(vertices, 760, v=30.0, sensitivity=0.6))
  no_join(monkeypatch)
  assert min(applied for _, applied, _, _ in drive(vertices, 760, v=30.0, sensitivity=0.6)) < 90.0


@pytest.mark.parametrize('name,until,v', [('s_road', 450, 30.0), ('curve_after_a_step', 1320, 30.0), ('arc', 800, 30.0)])
def test_the_car_enters_curves_next_to_steps_as_fast_as_before(monkeypatch, name, until, v):
  """Review 2026-12-21: through the views of a curve coming into view, the step check moves the speed the car enters
  it with (the planner's measured response, sensitivity 60 %, floor 30) by less than 1 km/h. curve_after_a_step: a
  25 degree vertex 50 m after a step, out of view while the step comes into it (P2-1). A ramp right after a step: the
  step's corners no longer slow the car before it, so it is held to the same ramp without the step (below)."""
  vertices = {'s_road': s_road(),
              'curve_after_a_step': legs([1320, 30, 50, 200], [18, -18, 25]),
              'arc': polygon_curve(150, 20, straight=800, turn_deg=60)}[name]

  def entry():
    runs = drive_car(vertices, until + 2, v0=v, set_kph=v * 3.6, sensitivity=0.6, floor_kph=30)
    return next(speed for odometer, speed, _, _ in runs if odometer >= until) * 3.6

  joined = entry()
  no_join(monkeypatch)
  assert abs(joined - entry()) < 1.0


def s_of_two_arcs(radius, turn_deg=23):
  """450 m north, then two arcs of `radius` turning turn_deg right and back, each drawn with 7 vertices, 500 m on."""
  x = y = h = 0.0
  path = [(0.0, -450.0), (x, y)]
  for sign in (1, -1):
    for _ in range(7):
      nh = h + math.radians(sign * turn_deg) / 7
      x += sign * radius * (math.cos(h) - math.cos(nh))
      y += sign * radius * (math.sin(nh) - math.sin(h))
      h = nh
      path.append((x, y))
  return split(path + [(x, y + 500)])


def short_curve_one_vertex_off():
  """A 157 m radius curve of 11 degrees drawn with 7 m chords after 450 m straight, its first inner vertex 3 m out."""
  path = polygon_curve(157, 7, straight=450, turn_deg=11)
  a = 2 * math.asin(7 / 314)
  path[2] = (path[2][0] - 3 * math.cos(a), path[2][1] + 3 * math.sin(a))
  return split(path)


def entry_kph(vertices, at, v, sensitivity=0.6):
  runs = drive_car(vertices, at + 5, v0=v, set_kph=v * 3.6, sensitivity=sensitivity, floor_kph=30)
  return next(speed for odometer, speed, _, _ in runs if odometer >= at) * 3.6


# Review 2026-12-21, second round: real curves a step check could miss (path, where the curve starts, car m/s).
REVIEW2_CURVES = {
  's_40m': (s_of_two_arcs(40), 450.0, 30.0),
  's_50m': (s_of_two_arcs(50), 450.0, 30.0),
  's_60m': (s_of_two_arcs(60), 450.0, 30.0),
  's_50m_at_90': (s_of_two_arcs(50), 450.0, 25.0),
  'short_curve_one_vertex_off': (short_curve_one_vertex_off(), 450.0, 30.0),
}


@pytest.mark.parametrize('name', sorted(REVIEW2_CURVES))
def test_an_s_simplified_to_two_vertices_and_a_short_curve_are_entered_as_before(monkeypatch, name):
  """Review 2026-12-21 P1-1, P1-2: an S of two 23 degree arcs simplified to two opposite vertices has samples turning
  past the chords (JOG_OVERSHOOT), also while its far side is out of view; a short curve with one vertex off turns 10
  degrees on (JOG_MAX_NET). Both slow the car as without the step check."""
  vertices, at, v = REVIEW2_CURVES[name]
  checked = entry_kph(vertices, at, v)
  no_join(monkeypatch)
  assert checked == pytest.approx(entry_kph(vertices, at, v), abs=0.01)


def test_a_ramp_after_a_step_is_entered_as_without_the_step_check(monkeypatch):
  """Review 2026-12-21 P1-3: 100 km/h to a ramp curve 60 m after a link join's step that comes into view at the window's
  end: the view that waits for the step's far side does not keep the car from slowing for the ramp (66 instead of
  52 km/h then; the step's corners, kept, slow the car a little before the ramp too)."""
  vertices, at = ramp(845), 845 + math.hypot(25, 9) - 25
  checked = entry_kph(vertices, at, 28.0)
  no_join(monkeypatch)
  assert checked < entry_kph(vertices, at, 28.0) + 2.5


def test_a_ramp_after_a_step_is_entered_as_the_same_ramp_without_it():
  """Whether the window starts the step's samples just before or after its corner, the ramp after it keeps its radius:
  the lines it is tangent to are the samples', not the corner vertex's (a vertex can be half a sample off the corner)."""
  h = math.radians(35)
  x, y = 9 + 55 * (1 - math.cos(h)), 55 * math.sin(h)
  diffs = []
  for straight in (425, 440, 455, 470):
    with_step = entry_kph(ramp(straight), straight + math.hypot(25, 9) - 25, 28.0)
    without = entry_kph(split([(9, -straight), (9, 0), (x, y), (x + 500 * math.sin(h), y + 500 * math.cos(h))]), straight, 28.0)
    diffs.append(with_step - without)
  assert sum(diffs) / len(diffs) < 2.0 and max(diffs) < 5.0


def test_a_ramp_after_a_corner_keeps_its_radius_in_every_view():
  """The ramp curve (55 m radius, 35 degrees drawn with two vertices) 60 m after a step's corner: every view from 300 m
  to NEAR_M before it has it under 100 m (as one corner of 148 m, at 69 instead of 49 km/h, in two of three views
  before). Not counted: a window starting on the step itself, off the straight the ramp comes from."""
  vertices = ramp(845)
  ramp_start = 845 + math.hypot(25, 9) - 25
  for odometer in [*range(545, 760, 7), *range(787, 806, 3)]:
    radii = [c.radius for c in corners(resample(vertices, start=odometer)) if c.vertex_m > ramp_start - odometer - 5]
    assert radii and min(radii) < 100.0, (odometer, radii)


def test_a_curve_after_a_short_straight_keeps_its_merged_radius():
  """Review 2026-12-21, third round P1-1: a 54 m radius curve drawn as one chord 20 m after another curve, no step
  near: in the views where the corners' vertices show the straight between, they merge into its circle as before,
  though the 20 m chord has too few samples clear of both corners for a line of its own."""
  vertices = legs([395, 35, 20, 30, 500], [-10, -10, 16, 16])
  merged = 0   # 13 of these 22 views before
  for odometer in range(270, 336, 3):
    radii = [c.radius for c in corners(resample(vertices, start=odometer)) if c.turn < 0]
    merged += min(radii) < 60.0
    assert min(radii) < 60.0 or min(radii) > 85.0, (odometer, radii)
  assert merged >= 13


def test_the_last_turn_before_the_route_ends_is_not_waited_for(monkeypatch):
  """Review 2026-12-21 risk 1: a window shorter than the preview ends where the route does, so its last vertex near
  the end is a turn, not a step whose far side is out of view."""
  vertices = legs([450, 30], [24])
  checked = entry_kph(vertices, 450.0, 28.0)
  no_join(monkeypatch)
  assert checked < entry_kph(vertices, 450.0, 28.0) + 1.5


def test_a_frozen_window_with_a_step_is_still_rejected():
  """Review 2026-12-21 P2-2: the frozen-window check sees a step's corners (they move with the car like any feature)."""
  guard, t = FrozenPreviewGuard(), 0.0
  points = resample(legs([100, 30, 45, 25, 25, 175], [16, -16, 9, 9, 9]))
  accepted = []
  for k in range(4):
    for _ in range(20):
      t += 0.05
      repeated = tuple(tuple(point) for point in points)   # the phone sends the same coordinates anew each second
      accepted.append((k, guard.update(RoutePreview(repeated, 0.1, ('s', k)), 25.0, t) is not None))
  assert all(ok for k, ok in accepted if k == 0) and not any(ok for k, ok in accepted if k >= 1)


def test_distance_relaxes_approach_reaching_the_curve_speed_the_route_response_time_before_it():
  """The vision curve's approach deceleration and jerk, but at the curve's speed ROUTE_RESPONSE_TIME (not 1 s) before
  it: the planner closes a lower target slowly (2026-12-09 drive, 2026-12-10 fix)."""
  v = 15.0
  result = preview_curve_speed(route(straight_m=200), 0.0, v, lag=0.0)
  assert result.curve_kph == pytest.approx(kph(100), rel=0.02)
  assert 175.0 <= result.distance <= 200.0
  response = v * (ROUTE_RESPONSE_TIME + APPROACH_DECEL / (2 * 0.8))   # 84 m
  expected = math.sqrt((result.curve_kph / 3.6) ** 2 + 2 * APPROACH_DECEL * (result.distance - response)) * 3.6
  assert result.approach_kph == pytest.approx(expected)
  assert result.approach_kph > v * 3.6   # 54 km/h, about 190 m before a 100 m radius curve: no slowing needed yet
  near = preview_curve_speed(route(straight_m=80), 0.0, v)   # 80 m before it, within the response distance
  assert near.approach_kph == pytest.approx(near.curve_kph) and near.approach_kph < v * 3.6
  # 1 s, as for vision, would not slow there yet.
  assert preview_curve_speed(route(straight_m=80), 0.0, v, response_time=RESPONSE_TIME).approach_kph > v * 3.6


def test_age_and_lag_count_the_distance_already_driven():
  fresh = preview_curve_speed(route(straight_m=200), 0.0, 20.0, lag=0.0)
  aged = preview_curve_speed(route(straight_m=200), 1.0, 20.0, lag=0.0)
  assert aged.distance == pytest.approx(fresh.distance - 20.0)
  assert aged.approach_kph < fresh.approach_kph and aged.curve_kph == fresh.curve_kph
  lagged = preview_curve_speed(route(straight_m=200), 0.0, 20.0)
  assert lagged.distance == pytest.approx(fresh.distance - 20.0 * LAG_MARGIN_S)   # approaching: assume further along


def test_a_passed_curve_no_longer_limits_but_lag_keeps_it_a_little_longer():
  short = resample([(0, 0), (0, 50), (300, 50)])   # a 90 degree corner 50 m ahead
  end = max(c.end_m for c in corners(short))
  v = 20.0
  assert preview_curve_speed(short, (end + 5) / v, v, lag=0.0).approach_kph == NO_LIMIT_KPH
  assert preview_curve_speed(short, (end + 5) / v, v).approach_kph == pytest.approx(30.0)   # 20 m of lag: may not have passed
  assert preview_curve_speed(short, (end + 25) / v, v).approach_kph == NO_LIMIT_KPH
  # Review 2 N5: passing is judged by the clock-free lower bound (time since arrival), never by a wall-clock age that
  # a fast comma clock inflates.
  assert preview_curve_speed(short, (end + 25) / v, v, min_age=0.1).approach_kph == pytest.approx(30.0)


def test_sensitivity_and_floor_follow_the_curve_settings():
  tight = route(straight_m=0, radius=20)
  assert preview_curve_speed(tight, 0.0, 10.0, lower_limit_kph=30).curve_kph == pytest.approx(30.0)
  wide = route(straight_m=0, radius=150)
  base = preview_curve_speed(wide, 0.0, 20.0, sensitivity=1.0).curve_kph
  assert preview_curve_speed(wide, 0.0, 20.0, sensitivity=0.8).curve_kph == pytest.approx(base * math.sqrt(1 / 0.8))
  assert preview_curve_speed(wide, 0.0, 20.0, sensitivity=1.2).curve_kph == pytest.approx(base * math.sqrt(1 / 1.2))


@pytest.mark.parametrize('args', [
  (route(), math.nan, 20.0), (route(), -1.0, 20.0), (route(), 0.0, -1.0), (route(), 0.0, math.inf), (None, 0.0, 20.0),
  (route()[:6], 0.0, 20.0),
])
def test_invalid_input_gives_no_result(args):
  assert preview_curve_speed(*args) is None


def test_release_is_rate_limited_and_missing_preview_holds():
  limiter = RoutePreviewCurveSpeed()
  result = preview_curve_speed(route(straight_m=0), 0.0, 20.0)
  assert limiter.update(result, 0.0) == pytest.approx(result.approach_kph)
  straight = preview_curve_speed(route(radius=0), 0.0, 20.0)
  assert limiter.update(straight, 0.1) == pytest.approx(result.approach_kph + RELEASE_RATE_KPH * 0.1)
  held = limiter.speed
  assert limiter.update(None, 0.2) == pytest.approx(held)
  assert limiter.update(None, 0.2 + RELEASE_HOLD - 0.01) == pytest.approx(held)
  assert limiter.update(None, 0.2 + RELEASE_HOLD + 0.1) > held
  assert limiter.update(result, 0.7) == pytest.approx(result.approach_kph)   # tightens at once


def test_a_frozen_window_with_a_corner_is_rejected_until_it_changes():
  """Review R4 / review 2 N2: new observations with the same cornered window although the car drove on are a
  stalled phone position; the same observation re-read every cycle (normal between 1 Hz updates) is not."""
  guard = FrozenPreviewGuard()
  t = 0.0

  def run(preview, seconds, v=20.0):
    nonlocal t
    out = []
    for _ in range(int(round(seconds / 0.05))):
      t += 0.05
      out.append(guard.update(preview, v, t))
    return out

  # Normal 1 Hz at 72 km/h: every observation is used for its whole second.
  for k in range(4):
    preview = RoutePreview(route(straight_m=150 - 20 * k), 0.1, ('s', k))
    assert all(p is preview for p in run(preview, 1.0))
  # The phone repeats the last window as new observations while the car drives on: rejected.
  for k in range(4, 6):
    stale = RoutePreview(route(straight_m=150 - 20 * 3), 0.1, ('s', k))
    assert all(p is None for p in run(stale, 1.0))
  # ... also with a few centimetres of noise.
  noisy = RoutePreview(tuple((x + 0.06, y) if i == 30 else (x, y) for i, (x, y) in
                             enumerate(route(straight_m=150 - 20 * 3))), 0.1, ('s', 6))
  assert all(p is None for p in run(noisy, 1.0))
  moved = RoutePreview(route(straight_m=60), 0.1, ('s', 7))
  assert all(p is moved for p in run(moved, 1.0))
  # A straight window, or a stopped car, repeats legitimately.
  for k in range(8, 11):
    straight = RoutePreview(route(radius=0), 0.1, ('s', k))
    assert all(p is straight for p in run(straight, 1.0))
  stopped = FrozenPreviewGuard()
  for k in range(3):
    preview = RoutePreview(route(straight_m=100), 0.1, ('t', k))
    assert stopped.update(preview, 0.0, float(k)) is preview
  # Review 3 T3: at 30 km/h (8.3 m per 1 Hz observation) the repeats add up across observations.
  slow, results = FrozenPreviewGuard(), []
  for k in range(5):
    preview = RoutePreview(route(straight_m=20), 0.1, ('u', k))
    for i in range(20):
      results.append((k, slow.update(preview, 30 / 3.6, k + 0.05 * (i + 1))))
  assert all(p is not None for k, p in results if k <= 1) and all(p is None for k, p in results if k >= 2)


def drive(vertices, until, v=14.3, start=0.0, switch=None, delay=0.3, sensitivity=0.8):
  """Drive along the route at v: a new observation each second (observed 0.3 s before), the map and the limiter
  every 50 ms, as carrot_man runs them. switch=(odometer, vertices): a new route from there.
  Returns [(odometer, applied km/h, map result, curve number)]."""
  speed_map, limiter = RouteSpeedMap(), RoutePreviewCurveSpeed()
  odometer, t, out, k, observation = start, 0.0, [], 0, None
  while odometer < until:
    if abs(t - round(t)) < 1e-9:
      current, route_id = (switch[1], ('r', 2)) if switch and odometer >= switch[0] else (vertices, ('r', 1))
      points = resample(current, start=odometer - v * delay)
      k += 1
      observation = (points, route_id, t, k) if len(points) >= 7 else None
    preview = None
    if observation is not None:
      since = t - observation[2]
      if delay + since <= 2.5:
        preview = RoutePreview(observation[0], delay + since, ('s', observation[3]), since, observation[1])
    result = speed_map.update(preview, t, odometer, v, 0.0, sensitivity, 5, 1.0)
    out.append((odometer, abs(limiter.update(result, t)), result, speed_map.number))
    odometer += v * 0.05
    t = round(t + 0.05, 2)
  return out


@pytest.mark.parametrize('cold', [0.0, 120.0])
@pytest.mark.parametrize('radius,spacing,turn,phase', [(86, 5, 33.32, 3.3), (86, 20, 60, 0), (86, 39, 90, 1.7),
                                                       (50, 10, 90, 0), (40, 30, 44.05, 0)])
def test_driving_up_to_and_through_a_curve_keeps_its_speed(radius, spacing, turn, phase, cold):
  """Review 3 T1 / review 4 U3, U7: one curve seen from moving windows, from far away or first seen 30 m before it.
  In it the applied speed stays near the physics, it is not released before the end, and soon after."""
  start = 150 + phase
  end = start + radius * math.radians(turn)
  runs = drive(polygon_curve(radius, spacing, turn_deg=turn, phase=phase), end + 120, start=cold)
  physics = kph(radius, BUDGET)
  inside = [applied for odometer, applied, _, _ in runs if start - 5 <= odometer <= end]
  assert inside and all(0.8 * physics <= applied <= 1.15 * physics for applied in inside)
  free = [odometer for odometer, _, result, _ in runs if result is not None and result.approach_kph >= NO_LIMIT_KPH
          and odometer > start]
  assert free and end < free[0] <= end + 60
  assert {number for *_, number in runs} == {1}


def test_a_u_turn_is_kept_on_the_road_map():
  """Review 5 V1: a U-turn's zero-length corner between 5 m samples, on a diagonal line."""
  h = math.radians(45)
  vertices = split([(0.0, 0.0), (200 * math.sin(h), 200 * math.cos(h)), (-200 * math.sin(h), -200 * math.cos(h))])
  runs = drive(vertices, 190, v=20.0)
  near = [applied for odometer, applied, _, _ in runs if 140 <= odometer <= 185]
  assert near and max(near) <= 31.0


def test_a_nearer_tighter_estimate_is_taken_and_never_loosened():
  """Review 5 V2 (shape per review 6 W3): R30 drawn with four 5 m chords (38.24 degrees, 20 m) between straights.
  Far windows estimate it gently; the map keeps the tight speed through the curve (it had kept 47.5)."""
  vertices = polygon_curve(30, 5, turn_deg=40)
  assert len(vertices) == 2 + 4 + 1   # straight, four chords on the circle, straight
  runs = drive(vertices, 175)
  inside = [applied for odometer, applied, _, _ in runs if 150 <= odometer <= 170]
  assert inside and max(inside) <= 1.1 * kph(30, BUDGET)


@pytest.mark.parametrize('radius,spacing,turn,phase,v', [(150, 34, 135, 3.5, 20.0), (150, 39, 60, 3.3, 14.3)])
def test_one_odd_tight_estimate_does_not_hold_a_gentle_curve_down(radius, spacing, turn, phase, v):
  """Review 6 W1: a constant-radius arc; one window's estimate came out too tight and the map kept it."""
  start = 150 + phase
  end = start + radius * math.radians(turn)
  runs = drive(polygon_curve(radius, spacing, turn_deg=turn, phase=phase), end, v=v)
  inside = [applied for odometer, applied, _, _ in runs if start + 20 <= odometer <= end - 20]
  assert inside and min(inside) >= 0.88 * kph(radius, BUDGET)


@pytest.mark.parametrize('second', [(40, 90), (30, 40)])
@pytest.mark.parametrize('straight', [50, 80, 150])
def test_a_tighter_curve_the_same_way_after_a_straight_is_another_curve(straight, second):
  """Reviews 7 X1, 8: R86 right 60 degrees, a straight, then a tighter right curve (R40 90 degrees, or R30 drawn
  with four 5 m chords, first estimated gently): the accelerator floor taken in the first must not hide the second."""
  def arc(start, heading, radius, turn):
    points, (x, y), h = [], start, heading
    for _ in range(int(round(radius * math.radians(turn) / 5))):
      h += 5 / radius
      x, y = x + 5 * math.sin(h), y + 5 * math.cos(h)
      points.append((x, y))
    return points, h
  first, h = arc((0.0, 0.0), 0.0, 86, 60)
  end = first[-1]
  begin = (end[0] + straight * math.sin(h), end[1] + straight * math.cos(h))
  second, h = arc(begin, h, *second)
  vertices = split([(0.0, -150.0), (0.0, 0.0)] + first + [begin] + second +
                   [(second[-1][0] + 400 * math.sin(h), second[-1][1] + 400 * math.cos(h))])
  second_start = 150 + 86 * math.radians(60) + straight
  runs = drive(vertices, second_start + 25, v=20.0)
  # The number is the curve that limits the speed (from ROUTE_RESPONSE_TIME before it, earlier at 72 km/h than the
  # first curve's end): 1 while the first does, another once the second does and is clearly tighter.
  first = {number for odometer, _, result, number in runs
           if result is not None and result.curve_start + odometer < 160 and number}
  second = {number for odometer, _, result, number in runs if result is not None and
            result.curve_start + odometer > second_start - 20 and result.curve_kph < 0.85 * kph(86, BUDGET)}
  later = {number for odometer, _, result, number in runs if odometer > second_start and number}
  assert first == {1} and second and min(second) >= 2 and later and min(later) >= 2


def test_one_long_gentle_curve_keeps_one_number():
  """Review 6 W2: a 180 degree R250 arc drawn every 5 m; the binding moves between parts the simplification draws as
  separate curves, but it is one curve for the accelerator floor."""
  runs = drive(polygon_curve(250, 5, turn_deg=180), 150 + 250 * math.pi, v=28.0)
  numbers = {number for odometer, applied, result, number in runs if number}
  assert numbers == {1}


@pytest.mark.parametrize('delay', [0.3, 1.0, 2.4])
def test_a_passed_curve_is_released_soon_even_with_delayed_previews(delay):
  """Review 5 V5: previews arriving up to 2.4 s after their observation (the age is still under 2.5 s)."""
  start, end = 153.3, 153.3 + 86 * math.radians(33.32)
  runs = drive(polygon_curve(86, 5, turn_deg=33.32, phase=3.3), end + 120, delay=delay)
  free = [odometer for odometer, _, result, _ in runs if result is not None and result.approach_kph >= NO_LIMIT_KPH
          and odometer > start]
  assert free and free[0] <= end + 60


def test_a_tighter_part_of_one_curve_gets_its_own_speed():
  """Review 4 U1: R86 for 60 degrees then R40 for 90 degrees, the same way."""
  def arc(start, heading, radius, turn, left):
    points, (x, y), h = [], start, heading
    for _ in range(int(radius * math.radians(turn) / 5)):
      h += (-1 if left else 1) * 5 / radius
      x, y = x + 5 * math.sin(h), y + 5 * math.cos(h)
      points.append((x, y))
    return points, h
  vertices = [(0.0, -150.0), (0.0, 0.0)]
  first, h = arc((0.0, 0.0), 0.0, 86, 60, False)
  second, h = arc(first[-1], h, 40, 90, False)
  vertices += first + second + [(second[-1][0] + 400 * math.sin(h), second[-1][1] + 400 * math.cos(h))]
  split_at = 150 + 86 * math.radians(60)
  end = split_at + 40 * math.radians(90)
  runs = drive(vertices, end)
  tight = [applied for odometer, applied, _, _ in runs if split_at + 5 <= odometer <= end - 5]
  assert tight and max(tight) <= 1.05 * kph(40, BUDGET)


def test_a_curve_the_other_way_is_another_curve():
  """Review 3 T2: right then left with no straight between: two curves (an accelerator floor does not carry)."""
  def arc(start, heading, radius, turn, left):
    points, (x, y), h = [], start, heading
    for _ in range(int(radius * math.radians(turn) / 5)):
      h += (-1 if left else 1) * 5 / radius
      x, y = x + 5 * math.sin(h), y + 5 * math.cos(h)
      points.append((x, y))
    return points, h
  vertices = [(0.0, -150.0), (0.0, 0.0)]
  right, h = arc((0.0, 0.0), 0.0, 86, 60, False)
  left, h = arc(right[-1], h, 50, 90, True)
  vertices += right + left + [(left[-1][0] + 400 * math.sin(h), left[-1][1] + 400 * math.cos(h))]
  directions = defaultdict(set)
  for _, _, result, number in drive(vertices, 300):
    if result is not None and result.approach_kph < NO_LIMIT_KPH:
      directions[number].add(result.direction)
  # The limiting curve can already be the tighter left one while the right one still binds the number (its envelope
  # reaches further ahead): the number changes with the direction all the same.
  assert set(directions) == {1, 2} and -1.0 in directions[1] and directions[2] == {1.0}


def test_a_new_straight_route_does_not_keep_the_old_turn():
  """Review 4 U2: a turn 150 m ahead, then after 40 m the phone reroutes onto a straight road."""
  runs = drive([(0, -100), (0, 150), (300, 150)], 120, v=20.0, switch=(40.0, [(0, -100), (0, 600)]))
  before = [applied for odometer, applied, _, _ in runs if odometer < 40][-1]
  assert all(applied >= before - 1e-6 for odometer, applied, _, _ in runs if odometer >= 40)


def test_a_missing_preview_gives_no_result_at_once_and_is_dropped_after_a_second():
  """Review 5 V3: the limiter must see a missing preview at once (hold, then release); the cells wait a second."""
  speed_map = RouteSpeedMap()
  preview = RoutePreview(route(straight_m=100), 0.3, ('s', 1), 0.0, ('r', 1))
  t = 0.0
  assert speed_map.update(preview, t, 0.0, 20.0).approach_kph < NO_LIMIT_KPH
  for _ in range(9):
    t += 0.1
    assert speed_map.update(None, t, 2.0 * t * 10, 20.0) is None and speed_map.cells   # kept for a return
  for _ in range(3):
    t += 0.1
    speed_map.update(None, t, 2.0 * t * 10, 20.0)
  assert not speed_map.cells


def test_a_gap_in_updates_starts_the_map_again():
  """Review 5 V4: without updates (car state lost) the odometer cannot follow; old cells must not stay."""
  speed_map = RouteSpeedMap()
  preview = RoutePreview(route(straight_m=100), 0.3, ('s', 1), 0.0, ('r', 1))
  assert speed_map.update(preview, 0.0, 0.0, 20.0).approach_kph < NO_LIMIT_KPH
  later = RoutePreview(route(radius=0), 0.3, ('s', 2), 0.0, ('r', 1))
  assert speed_map.update(later, 4.0, 5.0, 20.0).approach_kph == NO_LIMIT_KPH   # the old turn is not kept


# --- no speeding up toward a slower curve, and the planner's response (2026-12-10) -----------------------------------

def arc_points(start, heading, radius, turn_deg, right=True):
  points, (x, y), h = [], start, heading
  for _ in range(int(round(radius * math.radians(turn_deg) / 5))):
    h += (1 if right else -1) * 5 / radius
    x, y = x + 5 * math.sin(h), y + 5 * math.cos(h)
    points.append((x, y))
  return points, h


def drive_car(vertices, until, speed_at=None, v0=0.0, set_kph=NO_LIMIT_KPH, delay=0.3, sensitivity=0.8, floor_kph=5):
  """drive() with the car's speed changing: speed_at(odometer) in m/s, or, without it, the longitudinal planner's
  response to the applied speed as measured on the 2026-12-09 drive (000002ce segments 9-11, fitted within 0.3 m/s):
  0.2/s times the error to the target as acceleration, reached with a 1.5 s lag, between -1.2 and +0.6 m/s2.
  Returns [(odometer, v m/s, applied km/h, map result)]."""
  speed_map, limiter = RouteSpeedMap(), RoutePreviewCurveSpeed()
  odometer, t, out, k, observation, v, a = 0.0, 0.0, [], 0, None, v0, 0.0
  while odometer < until:
    if speed_at is not None:
      v = speed_at(odometer)
    if abs(t - round(t)) < 1e-9:
      points = resample(vertices, start=odometer - v * delay)
      k += 1
      observation = (points, t, k) if len(points) >= 7 else None
    preview = None
    if observation is not None and delay + t - observation[1] <= 2.5:
      preview = RoutePreview(observation[0], delay + t - observation[1], ('s', observation[2]), t - observation[1],
                             ('r', 1))
    result = speed_map.update(preview, t, odometer, v, a, sensitivity, floor_kph, 1.0)
    applied = abs(limiter.update(result, t))
    out.append((odometer, v, applied, result))
    if speed_at is None:
      wanted = min(0.6, max(-1.2, 0.2 * (min(applied, set_kph) / 3.6 - v)))
      a += (wanted - a) * 0.05 / 1.5
      v = max(0.0, v + a * 0.05)
    odometer += v * 0.05
    t = round(t + 0.05, 2)
  return out


def test_a_slower_curve_ahead_does_not_let_the_car_speed_up():
  """2026-12-09 01:50 (000002ce--11): leaving a curve at 64 km/h with a 69 km/h curve 300 m ahead, the approach
  envelope let the car speed up to 82 km/h, and it then slowed mostly inside the curve."""
  vertices = polygon_curve(155, 5, straight=300, turn_deg=60)
  curve = kph(155, BUDGET)   # 69 km/h
  for v in (22.0, 19.0):     # 79 and 68 km/h: above the curve's speed
    before = [applied for odometer, _, applied, result in drive_car(vertices, 280, lambda _, v=v: v)
              if result is not None and result.approach_kph < NO_LIMIT_KPH]
    assert before and max(before) <= v * 3.6 + HOLD_MARGIN_KPH + 1e-6 and min(before) >= curve - 0.5
  # The envelope alone, 300 m before it at 79 km/h, would allow 90 km/h or more.
  assert preview_curve_speed(resample(vertices), 0.0, 22.0, 0.8, 5).approach_kph > 90.0


def test_below_a_curves_speed_the_car_may_still_speed_up_to_it():
  vertices = polygon_curve(155, 5, straight=300, turn_deg=60)
  curve = kph(155, BUDGET)
  before = [applied for odometer, _, applied, result in drive_car(vertices, 250, lambda _: 10.0)
            if result is not None and result.approach_kph < NO_LIMIT_KPH]
  assert before and all(curve - 0.5 <= applied <= curve + 0.5 for applied in before)


def test_after_a_slow_curve_the_car_may_speed_up_only_to_the_next_curves_speed():
  """A 35 km/h curve, then 250 m on a 55 km/h curve already in view: leaving the first at 35 km/h the car may speed
  up to 55, not further, though the envelope allows more there."""
  first, h = arc_points((0.0, 0.0), 0.0, 40, 90)
  begin = (first[-1][0] + 250 * math.sin(h), first[-1][1] + 250 * math.cos(h))
  second, h = arc_points(begin, h, 100, 60)
  vertices = split([(0.0, -50.0), (0.0, 0.0)] + first + [begin] + second +
                   [(second[-1][0] + 400 * math.sin(h), second[-1][1] + 400 * math.cos(h))])
  first_end = 50 + 40 * math.pi / 2
  runs = drive_car(vertices, first_end + 100, lambda _: 9.7)
  after = [result for odometer, _, _, result in runs if first_end + 25 <= odometer and result is not None]
  assert after and all(result.approach_kph == pytest.approx(kph(100, BUDGET), abs=0.5) for result in after)


def test_a_hold_from_a_slow_curve_does_not_pull_the_car_down_for_a_later_one():
  """A winding road: a 35 km/h curve, at once a long 88 km/h one (R250, 180 degrees) the car speeds up to 79 km/h
  in, then a 55 km/h one. When that one limits it does so from 79 km/h (the envelope still allows more), not from the
  first curve's 37 km/h."""
  first, h = arc_points((0.0, 0.0), 0.0, 40, 90)
  long_one, h = arc_points(first[-1], h, 250, 180, right=False)
  last, h = arc_points(long_one[-1], h, 100, 60)
  vertices = split([(0.0, -50.0), (0.0, 0.0)] + first + long_one + last +
                   [(last[-1][0] + 400 * math.sin(h), last[-1][1] + 400 * math.cos(h))])
  first_end = 50 + 40 * math.pi / 2
  last_start = first_end + 250 * math.pi
  runs = drive_car(vertices, last_start - 100, lambda odometer: 9.7 if odometer < first_end + 15 else 22.0)
  limits = [result.approach_kph for odometer, _, _, result in runs
            if odometer > first_end + 100 and result is not None and result.curve_kph < 60.0]
  assert limits and limits[0] >= 22.0 * 3.6 + HOLD_MARGIN_KPH - 1e-6
  # then down the envelope (about 0.2 km/h per 50 ms at 79 km/h), never a jump to the curve's speed
  assert max(a - b for a, b in zip(limits, limits[1:], strict=False)) < 1.0


def test_a_much_slower_curve_next_to_the_held_one_starts_the_hold_again(monkeypatch):
  """The same when the stretches touch (a curve first seen late, right after the one limiting): 35 km/h, then 88
  km/h the car speeds up to 79 in, then a 55 km/h one: its speed (not its stretch) starts the hold again."""
  speed_map = RouteSpeedMap()
  monkeypatch.setattr(speed_map, 'observe', lambda *args, **kwargs: None)

  def lay(start, end, speed_ms):
    for index in range(start // 5, end // 5):
      cell = route_preview_speed._Cell()
      cell.good.append(speed_ms)
      cell.curve = (float(start), float(end))
      speed_map.cells[index] = cell

  preview = object()
  lay(0, 100, kph(40, BUDGET) / 3.6)
  lay(100, 400, kph(250, BUDGET) / 3.6)
  assert speed_map.update(preview, 0.0, 0.0, 9.7, 0.0, 0.8, 5).curve_kph == pytest.approx(kph(40, BUDGET))
  assert speed_map.update(preview, 0.05, 110.0, 22.0, 0.0, 0.8, 5).curve_kph == pytest.approx(kph(250, BUDGET))
  lay(400, 500, kph(100, BUDGET) / 3.6)
  result = speed_map.update(preview, 0.1, 150.0, 22.0, 0.0, 0.8, 5)
  assert result.curve_kph == pytest.approx(kph(100, BUDGET))
  # The envelope 250 m before it (76 km/h, under the 81 km/h hold), not 55 km/h at once.
  assert result.approach_kph > result.curve_kph + 15.0 and result.extra_kph2 > 0.0


def s_curve(first_radius, second_radius, straight=0.0):
  """A right curve (60 degrees), a straight, then a left curve (60 degrees), from 150 m."""
  first, h = arc_points((0.0, 0.0), 0.0, first_radius, 60)
  begin = (first[-1][0] + straight * math.sin(h), first[-1][1] + straight * math.cos(h))
  second, h = arc_points(begin, h, second_radius, 60, right=False)
  return split([(0.0, -150.0), (0.0, 0.0)] + first + ([begin] if straight else []) + second +
               [(second[-1][0] + 400 * math.sin(h), second[-1][1] + 400 * math.cos(h))])


def test_the_number_changes_when_the_curve_limiting_the_speed_does():
  """2026-12-10 review 1: R263 then R137 the other way, at 95 km/h. The accelerator floor resets on a new number;
  judged on the 1 s envelope while the limit came from the 5 s one, a floor taken in the first curve hid the
  approach to the second for 4 s, then the limit fell 95 -> 73 km/h at once."""
  runs = drive(s_curve(263, 137), 150 + 263 * math.pi / 3 + 50, v=95 / 3.6)
  limited = [(result.direction, number) for _, _, result, number in runs
             if result is not None and result.approach_kph < NO_LIMIT_KPH]
  assert {direction for direction, _ in limited} == {1.0, -1.0}
  for (direction, number), (next_direction, next_number) in zip(limited, limited[1:], strict=False):
    assert (next_number != number) == (next_direction != direction)


@pytest.mark.parametrize('radius,spacing,turn,v', [(280, 5, 120, 100.8 / 3.6), (400, 30, 120, 100.8 / 3.6),
                                                    (250, 5, 180, 28.0), (600, 20, 90, 33.0)])
def test_one_curve_keeps_one_number_when_its_far_parts_bind(radius, spacing, turn, v):
  """2026-12-10 review 2: with the 5 s envelope the binding moves far ahead, past parts of the same arc (and cells
  between them a view saw straight). R280 at 101 km/h went 1 -> 2 mid-curve, dropping an accelerator floor."""
  end = 150 + radius * math.radians(turn)
  runs = drive(polygon_curve(radius, spacing, turn_deg=turn), end, v=v)
  assert {number for _, _, _, number in runs if number} == {1}


def test_a_curve_beyond_a_long_straight_is_another_curve():
  """The same way and speed, but 150 m of straight between: another curve (a floor resets, the hold starts again)."""
  first, h = arc_points((0.0, 0.0), 0.0, 150, 45)
  begin = (first[-1][0] + 150 * math.sin(h), first[-1][1] + 150 * math.cos(h))
  second, h = arc_points(begin, h, 150, 45)
  vertices = split([(0.0, -150.0), (0.0, 0.0)] + first + [begin] + second +
                   [(second[-1][0] + 400 * math.sin(h), second[-1][1] + 400 * math.cos(h))])
  second_start = 150 + 150 * math.pi / 4 + 150
  runs = drive(vertices, second_start + 30, v=20.0)
  numbers = [number for _, _, result, number in runs if result is not None and result.approach_kph < NO_LIMIT_KPH]
  assert numbers[0] == 1 and numbers[-1] == 2 and sorted(set(numbers)) == [1, 2]


def same_way_pair(first_radius=263.0, first_turn=50, second_radius=220.0, second_turn=55, straight=55.0):
  """Two curves the same way with a straight between, from 150 m (2026-12-10 reviews 3, 4)."""
  first, h = arc_points((0.0, 0.0), 0.0, first_radius, first_turn)
  begin = (first[-1][0] + straight * math.sin(h), first[-1][1] + straight * math.cos(h))
  second, h = arc_points(begin, h, second_radius, second_turn)
  vertices = split([(0.0, -150.0), (0.0, 0.0)] + first + [begin] + second +
                   [(second[-1][0] + 400 * math.sin(h), second[-1][1] + 400 * math.cos(h))])
  return vertices, 150 + first_radius * math.radians(first_turn) + straight


PAIRS = [(263, 50, 220, 55, 40.0, 100.8), (263, 50, 220, 55, 55.0, 100.8), (263, 50, 220, 55, 95.0, 100.8),
         (280, 90, 263.2, 55, 75.0, 100.8), (263, 50, 247.22, 55, 65.0, 120.0)]


@pytest.mark.parametrize('r1,t1,r2,t2,straight,kph_', PAIRS)
def test_curves_the_same_way_and_alike_are_told_apart_as_before(monkeypatch, r1, t1, r2, t2, straight, kph_):
  """2026-12-10 reviews 2-4: whether a far part the same way and of a similar speed is the same curve, the map cannot
  tell (parts of one arc a view cuts apart, or two curves a short straight apart); each rule tried kept a floor too
  long on one or dropped it mid-curve on the other. So the number changes where the vision envelope's binding said
  so before ROUTE_RESPONSE_TIME (only the other direction or clearly tighter is numbered earlier)."""
  vertices, second_start = same_way_pair(r1, t1, r2, t2, straight)
  changes = [odometer for (odometer, _, _, number), (_, _, _, before) in
             zip(drive(vertices, second_start + 60, v=kph_ / 3.6)[1:], drive(vertices, second_start + 60, v=kph_ / 3.6),
                 strict=False) if number != before]
  monkeypatch.setattr(route_preview_speed, 'ROUTE_RESPONSE_TIME', RESPONSE_TIME)
  vision = [odometer for (odometer, _, _, number), (_, _, _, before) in
            zip(drive(vertices, second_start + 60, v=kph_ / 3.6)[1:], drive(vertices, second_start + 60, v=kph_ / 3.6),
                strict=False) if number != before]
  assert changes == vision


@pytest.mark.parametrize('r1,t1,r2,t2,straight,kph_', PAIRS[:2] + [(263, 50, 241.96, 55, 75.0, 100.0)])
def test_without_the_accelerator_the_limit_never_steps_below_the_car_between_two_curves_the_same_way(
    r1, t1, r2, t2, straight, kph_):
  """2026-12-10 reviews 3, 4: from 70 km/h set to 100, the hold from the first curve carried into the second and the
  limit fell 89.94 -> 82.34 km/h in one frame at 87.19 km/h (89.91 -> 86.34 at 88.50)."""
  vertices, second_start = same_way_pair(r1, t1, r2, t2, straight)
  runs = drive_car(vertices, second_start + 50, v0=70 / 3.6, set_kph=kph_)
  held = 0
  for (_, _, _, before), (_, v, _, after) in zip(runs, runs[1:], strict=False):
    if before is None or after is None:
      continue
    envelope = math.sqrt(after.curve_kph ** 2 + after.extra_kph2)
    if after.approach_kph < envelope - 0.01:   # the hold sets it (the envelope's own steps, as views move a curve,
      held += 1                                # are not the hold's)
      if after.approach_kph < before.approach_kph - 1.0:
        assert after.approach_kph >= v * 3.6 - 1e-6
  assert held


def road_of(curves):
  """[(radius, turn degrees, right, straight before it)] from 150 m -> vertices, end of the last curve."""
  points, heading, end = [(0.0, -150.0), (0.0, 0.0)], 0.0, 150.0
  for radius, turn, right, straight in curves:
    if straight:
      points.append((points[-1][0] + straight * math.sin(heading), points[-1][1] + straight * math.cos(heading)))
    arc, heading = arc_points(points[-1], heading, radius, turn, right=right)
    points += arc[1:] if arc[0] == points[-1] else arc
    end += straight + radius * math.radians(turn)
  points.append((points[-1][0] + 400 * math.sin(heading), points[-1][1] + 400 * math.cos(heading)))
  return split(points), end


@pytest.mark.parametrize('first_straight,second_straight', [(0, 35), (0, 40), (30, 35), (30, 40)])
def test_three_curves_the_other_way_in_turn_take_one_number_each(first_straight, second_straight):
  """2026-12-10 review 5, R180 45 degrees, R130 30 and R95 55, each the other way, at 110 km/h: the binding got to
  the second the frame the third began to limit, and the third went unnumbered (109 km/h held where the limit was
  62.91); or the third was numbered ahead, and the binding getting to the second dropped its floor (109 -> 60)."""
  vertices, end = road_of([(180, 45, True, 0.0), (130, 30, False, first_straight), (95, 55, True, second_straight)])
  frames = [(number, (odometer + result.curve_start, odometer + result.curve_end, result.direction, result.curve_kph))
            for odometer, _, result, number in drive(vertices, end, v=110 / 3.6, sensitivity=1.0)
            if result.approach_kph < NO_LIMIT_KPH]
  shown = []
  for (before, a), (after, b) in zip(frames, frames[1:], strict=False):
    if b[2] != a[2]:
      assert after != before   # another curve the other way limits: a floor does not carry into it
    elif b[0] <= a[1] + 10 and b[1] >= a[0] - 10 and b[3] >= a[3] * 0.85:
      assert after == before   # the same curve keeps limiting: its floor stays
    if after != before:
      assert after not in shown   # never back to a curve's number once another took over
      shown.append(before)


@pytest.mark.parametrize('sensitivity', [0.8, 1.0])
@pytest.mark.parametrize('kph_', [80.0, 95.0, 110.0])
@pytest.mark.parametrize('first_right,last_right', [(True, True), (True, False), (False, False)])
def test_a_curve_numbered_ahead_that_comes_out_clearly_tighter_takes_another_number(first_right, last_right, kph_,
                                                                                     sensitivity):
  """2026-12-10 review 6: past R263, R100 20 degrees the other way and R35 55 degrees right after it. Numbered ahead
  at 46.41 km/h, the curve came out at 33.08 the frame the binding got there; the binding took the old number and
  a floor from the accelerator stayed (95 posted where the limit was 32.77). Under one number the limit never comes
  out clearly (15 %) tighter than the lowest it had (the rule for the binding, as before)."""
  vertices, end = road_of([(263, 55, first_right, 0.0), (100, 20, not first_right, 0), (35, 55, last_right, 0)])
  lowest = {}
  for _, _, result, number in drive(vertices, end, v=kph_ / 3.6, sensitivity=sensitivity):
    if result.approach_kph < NO_LIMIT_KPH:
      assert number not in lowest or result.curve_kph >= lowest[number] * 0.85 - 0.01
      lowest[number] = min(lowest.get(number, math.inf), result.curve_kph)


def test_a_curve_clearly_tighter_than_the_binding_takes_another_number_whatever_was_numbered_ahead(monkeypatch):
  """2026-12-10 review 7: the second curve numbered ahead at 65 km/h, 80 when the binding got there; a floor taken
  then held through a third 85 m on at 65 km/h (the early 65 had gone into the binding), where f0a6f5de reset it."""
  speed_map, preview = RouteSpeedMap(), object()
  monkeypatch.setattr(speed_map, 'observe', lambda *args, **kwargs: None)
  lay(speed_map, 50, 150, 95.0, -1.0)
  lay(speed_map, 300, 400, 65.0)
  speed_map.update(preview, 0.0, 0.0, 25.0, 0.0, 0.8, 5)
  lay(speed_map, 300, 400, 80.0)
  speed_map.update(preview, 0.05, 200.0, 25.0, 0.0, 0.8, 5)
  assert speed_map.binding[3] * 3.6 == pytest.approx(80.0)   # the binding's own speed, not the early 65
  pressed = speed_map.number
  lay(speed_map, 485, 560, 65.0)
  result = speed_map.update(preview, 0.1, 380.0, 25.0, 0.0, 0.8, 5)
  assert result.curve_kph == pytest.approx(65.0) and speed_map.number != pressed


def test_an_early_estimate_since_relaxed_does_not_lend_its_number_to_the_next_curve():
  """2026-12-10 (with the fix for review 7): R100 numbered ahead at 50 km/h, 61 when the binding got there; that
  early number stayed, and R180 40 m on took it for a frame as it began to limit (3 -> 2 -> 3: two floors reset).
  (Before R100, its envelope level with R220's speed, the limit goes from one to the other and back: f0a6f5de's
  vision binding did the same between curves now and then.)"""
  vertices, end = road_of([(220, 35, True, 0.0), (100, 20, True, 160), (180, 90, True, 40), (80, 30, True, 95)])
  changes = []
  for odometer, _, _, number in drive(vertices, end, v=100 / 3.6, sensitivity=1.0):
    if odometer > 300 and (not changes or number != changes[-1][1]):
      changes.append((odometer, number))
  numbers = [number for _, number in changes]
  assert len(numbers) == len(set(numbers)), changes   # never back to a number once another took over


@pytest.mark.parametrize('curves,kph_,sensitivity,delay', [
  ([(180, 35, False, 0.0), (75, 35, True, 10), (35, 25, False, 155)], 75.0, 1.0, 0.3),
  ([(180, 65, False, 0.0), (263, 45, True, 10), (100, 25, True, 35), (350, 25, False, 65)], 115.0, 1.0, 0.3),
  ([(35, 45, True, 0.0), (75, 50, True, 85), (50, 60, True, 55)], 115.0, 1.0, 0.3),
  ([(35, 45, True, 0.0), (75, 50, True, 85), (50, 60, True, 55)], 105.0, 0.8, 0.7)])
def test_an_early_number_goes_to_the_binding_with_the_estimate_it_has_now(curves, kph_, sensitivity, delay):
  """2026-12-10 review 8: numbered ahead at 39.80 km/h, the curve came out at 57.55 and a floor was taken then; the
  binding getting there with 57.55 did not take the number (against the early 39.80), and the floor reset while the
  limit stayed 57.55 on the same stretch (75 gas -> 57 route; 115 -> 61 on the other road). Review 9: the binding
  merging the second of three curves took its early number while the third limited with the binding's (115 gas
  -> 35 route, the limit 35.07 on the same stretch)."""
  vertices, end = road_of(curves)
  frames = [(number, (odometer + result.curve_start, odometer + result.curve_end, result.direction, result.curve_kph))
            for odometer, _, result, number in drive(vertices, end, v=kph_ / 3.6, sensitivity=sensitivity, delay=delay)
            if result.approach_kph < NO_LIMIT_KPH]
  for (before, a), (after, b) in zip(frames, frames[1:], strict=False):
    if b[2] == a[2] and abs(b[0] - a[0]) < 1.0 and abs(b[1] - a[1]) < 1.0 and abs(b[3] - a[3]) < 0.1:
      assert after == before   # the same stretch, the same limit: its floor stays


def test_a_limit_with_no_vision_binding_left_keeps_the_map_going(monkeypatch):
  """2026-12-10 review 5: after a curve that bound, a far gentle bend within the limit's reach (5 s) but with every
  vision envelope (1 s) at 250 km/h or more raised a TypeError, and carrot_man skipped its update for 1 s."""
  speed_map, preview = RouteSpeedMap(), object()
  monkeypatch.setattr(speed_map, 'observe', lambda *args, **kwargs: None)
  lay(speed_map, 50, 100, 60.0)
  speed_map.update(preview, 0.0, 0.0, 20.0, 0.0, 0.8, 5)
  assert speed_map.number == 1
  lay(speed_map, 885, 895, 216.0)   # 680 m on at 20 m/s: 248 km/h at 5 s, over 250 at 1 s
  numbers = set()
  for i in range(5):
    result = speed_map.update(preview, 0.05 * (i + 1), 200.0 + i, 20.0, 0.0, 0.8, 5)
    assert result.approach_kph < NO_LIMIT_KPH and result.curve_kph == pytest.approx(216.0)
    numbers.add(speed_map.number)
  assert len(numbers) == 1 and numbers != {1}   # another curve, one number (not one more every frame)


def test_with_no_vision_binding_yet_the_curve_limiting_keeps_one_number(monkeypatch):
  """2026-12-10 review 5: with nothing bound yet, the curve limiting got one more number every frame."""
  speed_map, preview = RouteSpeedMap(), object()
  monkeypatch.setattr(speed_map, 'observe', lambda *args, **kwargs: None)
  lay(speed_map, 685, 695, 216.0)
  numbers = {(speed_map.update(preview, 0.05 * i, float(i), 20.0, 0.0, 0.8, 5), speed_map.number)[1] for i in range(5)}
  assert len(numbers) == 1 and numbers != {0}


def test_a_gentle_arc_drawn_every_40_m_keeps_one_number():
  """2026-12-10 review 4: R400, 180 degrees, vertices every 40 m, sensitivity 100 %, at 115 km/h: the number changed
  mid-curve (posting 95 where an accelerator had held 115) while the limit moved 0.05 km/h."""
  runs = drive(polygon_curve(400, 40, turn_deg=180), 150 + 400 * math.pi, v=115 / 3.6, sensitivity=1.0)
  assert {number for _, _, _, number in runs if number} == {1}


def lay(speed_map, start, end, speed_kph, direction=1.0, stretch=None):
  for index in range(int(start // 5), int(end // 5)):
    cell = route_preview_speed._Cell()
    cell.good.append(speed_kph / 3.6)
    cell.curve, cell.direction = stretch or (float(start), float(end)), direction
    speed_map.cells[index] = cell


def test_parts_of_one_arc_with_a_short_straight_view_between_stay_one_curve(monkeypatch):
  """2026-12-10 review 2, as Codex saw it: R280 at 101 km/h, the binding moved from a part at about 211-241 m to
  one at 361-391 m, and three cells between (245-255 m) had been seen straight: the number went 1 -> 2 mid-curve."""
  speed_map, preview = RouteSpeedMap(), object()
  monkeypatch.setattr(speed_map, 'observe', lambda *args, **kwargs: None)
  lay(speed_map, 150, 245, 92.8, stretch=(150.0, 241.0))
  for index in (49, 50, 51):   # 245-255 m
    cell = speed_map.cells[index] = route_preview_speed._Cell()
    cell.good.append(math.inf)
  lay(speed_map, 260, 360, 93.0, stretch=(256.0, 356.0))
  lay(speed_map, 360, 395, 92.5, stretch=(361.0, 391.0))
  assert speed_map.update(preview, 0.0, 150.0, 28.0, 0.0, 0.8, 5).curve_start == pytest.approx(0.0)
  assert speed_map.number == 1
  result = speed_map.update(preview, 0.05, 180.0, 28.0, 0.0, 0.8, 5)
  assert result.curve_start + 180.0 == pytest.approx(361.0) and speed_map.number == 1


def test_a_lower_estimate_of_the_same_curve_holds_from_the_lowest_speed_since(monkeypatch):
  """2026-12-10 review 3: first limiting at 64 km/h below its 77.6 km/h, the car went up to 71.3; then the same
  curve came out at 69. The limit is now as if it had been 69 from the start (64 + 2 < 69): 69, not 73.3."""
  speed_map, preview = RouteSpeedMap(), object()
  monkeypatch.setattr(speed_map, 'observe', lambda *args, **kwargs: None)
  lay(speed_map, 300, 400, 77.6)
  assert speed_map.update(preview, 0.0, 0.0, 64 / 3.6, 0.0, 0.8, 5).approach_kph == pytest.approx(77.6)
  assert speed_map.update(preview, 0.05, 1.0, 71.3 / 3.6, 0.0, 0.8, 5).approach_kph == pytest.approx(77.6)
  lay(speed_map, 300, 400, 69.0)
  result = speed_map.update(preview, 0.1, 2.0, 71.3 / 3.6, 0.0, 0.8, 5)
  assert result.approach_kph == pytest.approx(69.0) and speed_map.number == 1


def test_a_curve_the_other_way_next_to_the_held_one_starts_the_hold_again(monkeypatch):
  """2026-12-10 review 4: an S-bend whose stretches touch. Held at 67 km/h in the first (65 km/h), the car is at
  82 km/h (the accelerator) when the second, the other way, binds: from 82 km/h, not from the first's 67."""
  speed_map, preview = RouteSpeedMap(), object()
  monkeypatch.setattr(speed_map, 'observe', lambda *args, **kwargs: None)
  lay(speed_map, 0, 100, 65.0)
  lay(speed_map, 105, 300, 85.0, -1.0, (105.0, 370.0))
  lay(speed_map, 300, 370, 70.0, -1.0, (105.0, 370.0))   # its tighter part
  assert speed_map.update(preview, 0.0, 0.0, 65 / 3.6, 0.0, 0.8, 5).direction == 1.0
  result = speed_map.update(preview, 0.05, 106.0, 82 / 3.6, 0.0, 0.8, 5)   # the first passed
  assert result.direction == -1.0 and result.curve_kph == pytest.approx(70.0) and speed_map.number > 1
  assert result.extra_kph2 > 0.0 and result.approach_kph > 75.0   # the envelope (77 km/h), not 70


def test_the_hold_follows_the_cluster_ratio_as_it_is_now(monkeypatch):
  """2026-12-10 review 7: the car at 84 km/h, the cluster ratio 0.96 -> 1.00 -> 0.96. The limit comes back to where
  it was (the hold is kept as the car's speed, not as a cluster speed under the old ratio)."""
  speed_map, preview = RouteSpeedMap(), object()
  monkeypatch.setattr(speed_map, 'observe', lambda *args, **kwargs: None)
  lay(speed_map, 350, 450, 60.0)   # far enough for the envelope to allow more
  limits = [speed_map.update(preview, 0.05 * k, 0.1 * k, 84 / 3.6, 0.0, 0.8, 5, ratio).approach_kph
            for k, ratio in enumerate((0.96, 1.0, 0.96))]
  assert limits[0] == pytest.approx(84 / 0.96 + HOLD_MARGIN_KPH) and limits[2] == pytest.approx(limits[0])
  assert limits[1] == pytest.approx(84 + HOLD_MARGIN_KPH)


CASES = [(64, 110, 300), (107, 110, 600), (90, 110, 600), (80, 80, 200)]   # (km/h, set km/h, m to a 69 km/h curve)


@pytest.mark.parametrize('v0,set_kph,straight', CASES)
def test_with_the_planners_response_the_car_enters_near_the_curve_speed(v0, set_kph, straight):
  """With the planner's measured response (drive_car) the car is within 3 km/h of the curve's speed at the curve,
  and once the curve limits it does not speed up past the speed it had then."""
  vertices = polygon_curve(155, 5, straight=straight, turn_deg=60)
  curve = kph(155, BUDGET)
  runs = drive_car(vertices, straight + 1, v0=v0 / 3.6, set_kph=set_kph)
  assert curve - 3.0 <= runs[-1][1] * 3.6 <= curve + 3.0
  limited = [v * 3.6 for _, v, _, result in runs if result is not None and result.approach_kph < NO_LIMIT_KPH]
  assert limited and max(limited) <= max(limited[0], curve) + 1.0


@pytest.mark.parametrize('v0,set_kph,straight', CASES)
def test_before_the_fix_the_car_entered_well_above_the_curve_speed(monkeypatch, v0, set_kph, straight):
  """The same with the vision curve's 1 s and no hold: 6-11 km/h above, and from 64 km/h it sped up to 80 first
  (the 2026-12-09 drive: 64 -> 82, entered at 79). Keeps the closed loop above honest."""
  monkeypatch.setattr(route_preview_speed, 'ROUTE_RESPONSE_TIME', RESPONSE_TIME)
  monkeypatch.setattr(route_preview_speed, 'HOLD_MARGIN_KPH', math.inf)
  runs = drive_car(polygon_curve(155, 5, straight=straight, turn_deg=60), straight + 1, v0=v0 / 3.6, set_kph=set_kph)
  assert runs[-1][1] * 3.6 >= kph(155, BUDGET) + 5.0


# --- tracker ---------------------------------------------------------------------------------------------------------

WALL = 1_800_000_000.0


def tracker():
  out = FeedbackTracker()
  out.clock_synced = lambda: True
  return out


def packet(observed=WALL - 0.3, guidance_active=True, session='12345678-1234-1234-1234-123456789012', sequence=7,
           with_guidance=True, **overrides):
  value = {'version': 1, 'session': session, 'sequence': sequence, 'ageMs': 300,
           'observedAtMs': int(observed * 1000), 'routeId': 3, 'guidance': True, 'reason': 'ok', 'roadLimitKph': 60,
           'bumpDistanceM': 0, 'points': [list(p) for p in route()][:81]}
  value.update(overrides)
  out = {'roadPreview': value}
  if with_guidance:
    out['navigationFeedback'] = {'version': 1, 'session': 'hud', 'sequence': sequence, 'ageMs': 0, 'validForMs': 2500,
                                 'guidance': {'active': guidance_active}}
  return out


def test_tracker_returns_a_fresh_guided_preview():
  t = tracker()
  assert t.accept(packet(), 100.0, 100.0, WALL)
  preview = t.route_preview(100.5)
  assert preview is not None and len(preview.points) == 81
  assert preview.age == pytest.approx(0.8) and preview.min_age == pytest.approx(0.5) and preview.key[1] == 7
  assert t.route_preview(102.3) is None   # observed 2.6 s ago


def test_tracker_age_is_fixed_on_arrival_by_the_comma_clock():
  """Review R2/R3, review 2 N5/N6: the HUD clock was 1.3 s behind the phone (2026-11-16), clamps the age at 0, and
  its age left out the USB leg; the comma's clock against observedAtMs covers the whole way, once, on arrival."""
  t = tracker()
  assert t.accept(packet(observed=WALL - 1.2, ageMs=0), 100.0, 100.0, WALL)   # the HUD says 0 ms
  assert t.route_preview(100.0).age == pytest.approx(1.2)
  assert t.route_preview(100.5).age == pytest.approx(1.7)   # monotonic from there: a later wall-clock step is moot
  t = tracker()
  assert t.accept(packet(observed=WALL - 0.1, ageMs=3900), 100.0, 100.0, WALL)   # a HUD clock far ahead
  assert t.route_preview(101.9).age == pytest.approx(2.0)
  t = tracker()
  assert t.accept(packet(observed=WALL + 0.4, ageMs=0), 100.0, 100.0, WALL)   # comma a little behind: age 0
  assert t.route_preview(100.2).age == pytest.approx(0.2)
  t = tracker()
  assert t.accept(packet(observed=WALL + 0.8, ageMs=0), 100.0, 100.0, WALL)   # too far behind
  assert t.route_preview(100.1) is None


def test_tracker_needs_an_ntp_synced_comma_clock():
  t = tracker()
  t.clock_synced = lambda: False
  assert t.accept(packet(), 100.0, 100.0, WALL)
  assert t.route_preview(100.1) is None


@pytest.mark.parametrize('kwargs', [{'guidance_active': False}, {'with_guidance': False}])
def test_tracker_needs_active_guidance(kwargs):
  """Review R5: a preview left over after guidance stopped does not limit."""
  t = tracker()
  assert t.accept(packet(**kwargs), 100.0, 100.0, WALL)
  assert t.route_preview(100.1) is None


def test_late_packets_never_bring_back_an_old_route_but_a_returning_app_does():
  """Review R5 / review 2 N4: A10, B20, late A9, C30, late B19: C stays. A coming back with A11 is accepted."""
  a, b, c = ('12345678-1234-1234-1234-12345678900' + x for x in 'abc')
  t = tracker()
  received = 100.0
  for session, sequence, expected in ((a, 10, (a, 10)), (b, 20, (b, 20)), (a, 9, (b, 20)), (c, 30, (c, 30)),
                                      (b, 19, (c, 30)), (a, 11, (a, 11))):
    received += 0.1
    assert t.accept(packet(session=session, sequence=sequence), received, received, WALL)
    assert t.route_preview(received).key == expected


def test_an_older_observation_of_another_producer_does_not_replace_a_newer_one():
  """Review 3 T4: A10 observed at 0, B20 at 1.0, then a late A11 observed at 0.2: B stays."""
  a, b = ('12345678-1234-1234-1234-12345678900' + x for x in 'ab')
  t = tracker()
  assert t.accept(packet(session=a, sequence=10, observed=WALL - 1.0), 100.0, 100.0, WALL)
  assert t.accept(packet(session=b, sequence=20, observed=WALL), 100.1, 100.1, WALL + 0.1)
  assert t.accept(packet(session=a, sequence=11, observed=WALL - 0.8), 100.2, 100.2, WALL + 0.2)
  assert t.route_preview(100.2).key == (b, 20)


def test_an_unusable_late_packet_does_not_clear_the_current_window():
  t = tracker()
  assert t.accept(packet(sequence=20), 100.0, 100.0, WALL)
  assert t.accept(packet(session='12345678-1234-1234-1234-12345678900c', sequence=11, observed=WALL - 5.0),
                  100.1, 100.1, WALL + 0.1)
  assert t.route_preview(100.1).key[1] == 20


def test_stopped_guidance_needs_a_new_window_to_resume():
  """Review 3 T4: A1, guidance off with no preview, guidance on with no preview: A1 does not come back."""
  t = tracker()
  assert t.accept(packet(sequence=1), 100.0, 100.0, WALL)
  stopped = packet(sequence=2, guidance_active=False)
  stopped['roadPreview'] = None
  assert t.accept(stopped, 100.1, 100.1, WALL + 0.1)
  resumed = packet(sequence=3)
  resumed['roadPreview'] = None
  assert t.accept(resumed, 100.2, 100.2, WALL + 0.2)
  assert t.route_preview(100.2) is None
  assert t.accept(packet(sequence=4, observed=WALL + 0.2), 100.3, 100.3, WALL + 0.3)
  assert t.route_preview(100.3).key[1] == 4


def test_an_age_fixed_before_the_clock_was_synced_is_not_used():
  """Review 3 T6."""
  t = tracker()
  synced = [False]
  t.clock_synced = lambda: synced[0]
  assert t.accept(packet(), 100.0, 100.0, WALL)
  synced[0] = True
  t.clock_checked = (-math.inf, False)
  assert t.route_preview(100.1) is None
  assert t.accept(packet(sequence=8, observed=WALL + 0.1), 100.2, 100.2, WALL + 0.2)
  assert t.route_preview(100.2).key[1] == 8


def test_a_future_timestamp_does_not_block_later_observations():
  """Review 4 U4: a phone clock an hour ahead for one packet, then right again."""
  t = tracker()
  assert t.accept(packet(sequence=1), 100.0, 100.0, WALL)
  assert t.accept(packet(sequence=2, observed=WALL + 3600), 100.1, 100.1, WALL + 0.1)
  assert t.route_preview(100.1).key[1] == 1
  assert t.accept(packet(sequence=3, observed=WALL + 1.9), 102.0, 102.0, WALL + 2.0)
  assert t.route_preview(102.0).key[1] == 3


def test_a_late_inactive_guidance_packet_does_not_clear_the_window():
  """Review 4 U5: guidance 20 active with a window, then a late guidance 19 inactive."""
  t = tracker()
  assert t.accept(packet(sequence=20), 100.0, 100.0, WALL)
  late = packet(sequence=19, guidance_active=False)
  late['roadPreview']['sequence'] = 20   # the same window again
  assert t.accept(late, 100.1, 100.1, WALL + 0.1)
  assert t.route_preview(100.1).key[1] == 20


def test_the_newest_observation_without_a_window_clears_it():
  t = tracker()
  assert t.accept(packet(sequence=7), 100.0, 100.0, WALL)
  assert t.accept(packet(sequence=8, reason='off_route_or_heading', points=[]), 100.1, 100.1, WALL)
  assert t.route_preview(100.1) is None


@pytest.mark.parametrize('overrides', [
  {'guidance': False}, {'reason': 'off_route_or_heading'}, {'points': []}, {'points': [[0, 0]] * 81},
  {'points': [[0, 0], [5, 0], [10, 0], [15, 0], [20, 0], [25, 0]]}, {'points': [[2, 0]] + [[2 + 5 * i, 0] for i in range(1, 20)]},
  {'points': [[0, 0]] + [[5 * i, 0] for i in range(1, 10)] + [[60, 0]]}, {'points': [[0, 0], [5, 0], ['x', 0]] + [[5 * i, 0] for i in range(3, 10)]},
  {'points': [[0, 0]] + [[5 * i, 0] for i in range(1, 90)]}, {'points': [[0, 0]] + [[0, 600]] * 9},
  {'observedAtMs': None}, {'observedAtMs': 'x'},
])
def test_tracker_rejects_unusable_previews(overrides):
  t = tracker()
  assert t.accept(packet(**overrides), 100.0, 100.0, WALL)
  assert t.route_preview(100.1) is None


def test_points_round_trip_and_bounds():
  assert preview_points([[0, 0]] + [[5 * i, 0] for i in range(1, 7)]) == tuple((5.0 * i, 0.0) for i in range(7))
  assert preview_points([[0, 0]] + [[5 * i, True] for i in range(1, 7)]) is None


# --- carrot integration --------------------------------------------------------------------------------------------

def test_serv_offers_the_preview_as_route_in_route_modes_only(monkeypatch):
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv, publish
  for mode, expected in ((0, False), (1, False), (2, True), (3, True), (4, True)):
    serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=mode, MapTurnSpeedFactor=50)
    msg = publish(serv, sm, pm, sent, route_preview_speed=61.0, route_preview_target=45.0)
    if expected:
      assert msg.desiredSource == 'route' and msg.desiredSpeed == 61   # not scaled by MapTurnSpeedFactor (50 %)
      route_items = [c for c in msg.to_dict()['decelerationCandidates'] if c['source'] == 'route']
      assert route_items and route_items[0]['targetKph'] == 45.0
    else:
      assert msg.desiredSource != 'route'


def test_serv_ignores_no_limit_and_floors_at_the_curve_minimum(monkeypatch):
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv, publish
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  assert publish(serv, sm, pm, sent, route_preview_speed=250.0).desiredSource != 'route'
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  msg = publish(serv, sm, pm, sent, route_preview_speed=-12.0)
  assert msg.desiredSource == 'route' and msg.desiredSpeed == 30
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2)
  assert publish(serv, sm, pm, sent, route_preview_speed=math.nan).desiredSource != 'route'


def test_an_accelerator_floor_does_not_carry_into_the_next_corner(monkeypatch):
  """Review: pressing the accelerator through one previewed corner keeps that speed for that corner only."""
  from openpilot.cereal import car
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv, publish
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  sm['carState'] = car.CarState.new_message(vEgo=20., vCruise=120., gasPressed=False)
  assert publish(serv, sm, pm, sent, route_preview_speed=50.0, route_preview_curve=1).desiredSpeed == 50
  sm['carState'] = car.CarState.new_message(vEgo=20., vCruise=120., gasPressed=True)
  publish(serv, sm, pm, sent, route_preview_speed=50.0, route_preview_curve=1)
  sm['carState'] = car.CarState.new_message(vEgo=20., vCruise=120., gasPressed=False)
  msg = publish(serv, sm, pm, sent, route_preview_speed=40.0, route_preview_curve=1)
  assert msg.desiredSource == 'gas' and msg.desiredSpeed == 72   # same corner: the driver's floor holds
  msg = publish(serv, sm, pm, sent, route_preview_speed=30.0, route_preview_curve=2)
  assert msg.desiredSource == 'route' and msg.desiredSpeed == 30  # next corner: it does not


def test_carrot_man_runs_only_in_navdy_route_modes_and_forgets_when_off(monkeypatch):
  from openpilot.selfdrive.carrot import carrot_man
  man = object.__new__(carrot_man.CarrotMan)
  man.route_preview_curve_speed = RoutePreviewCurveSpeed()
  man.route_preview_guard = FrozenPreviewGuard()
  man.route_preview_display_target = 0.0
  man.route_preview_logged = 0.0
  man.route_preview_map = RouteSpeedMap()
  man.route_preview_points_logged = deque(maxlen=8)
  man.autoCurveSpeedFactor = 1.0
  events = []
  monkeypatch.setattr(carrot_man.cloudlog, 'event', lambda name, **kw: events.append((name, kw)))
  preview = RoutePreview(route(straight_m=0), 0.2, ('s', 1))
  reader = NS(route_preview=lambda now: preview)
  sm = {'carState': NS(vEgo=20.0, aEgo=0.0, vCluRatio=1.0)}
  sm = type('SM', (dict,), {'alive': {'carState': True}, 'valid': {'carState': True}})(sm)

  def run(navdy, mode):
    man.carrot_serv = NS(accepts_navigation=lambda source: navdy, turnSpeedControlMode=mode, navdy_navigation=reader,
                         autoCurveSpeedLowerLimit=30)
    return man.carrot_route_preview_speed(sm)

  assert abs(run(True, 2)) == pytest.approx(kph(100), rel=0.02) and man.route_preview_display_target > 0
  assert man.route_preview_map.number == 1
  assert abs(run(True, 3)) == pytest.approx(kph(100), rel=0.02) and man.route_preview_map.number == 1   # same curve
  for navdy, mode in ((True, 1), (False, 2), (True, 0)):
    assert abs(run(navdy, mode)) == NO_LIMIT_KPH and man.route_preview_display_target == 0.0
  # Switched back on with no preview: the old cap does not come back (review: mode 2 -> 0 -> 2).
  reader.route_preview = lambda now: None
  assert abs(run(True, 2)) == NO_LIMIT_KPH
  summary = [kw for name, kw in events if name == 'navdy_route_preview']   # (the curve's points are logged too)
  assert summary and summary[0]['points'] == 81



def _man(monkeypatch, v, preview):
  from openpilot.selfdrive.carrot import carrot_man
  man = object.__new__(carrot_man.CarrotMan)
  man.route_preview_curve_speed = RoutePreviewCurveSpeed()
  man.route_preview_guard = FrozenPreviewGuard()
  man.route_preview_display_target = 0.0
  man.route_preview_logged = 0.0
  man.route_preview_map = RouteSpeedMap()
  man.route_preview_points_logged = deque(maxlen=8)
  man.autoCurveSpeedFactor = 1.0
  reader = NS(route_preview=lambda now: preview)
  man.carrot_serv = NS(accepts_navigation=lambda source: True, turnSpeedControlMode=2, navdy_navigation=reader,
                       autoCurveSpeedLowerLimit=30)
  events = []
  monkeypatch.setattr(carrot_man.cloudlog, 'event', lambda name, **kw: events.append((name, kw)))
  sm = type('SM', (dict,), {'alive': {'carState': True}, 'valid': {'carState': True}})(
    {'carState': NS(vEgo=v, aEgo=0.0, vCluRatio=1.0)})
  return man, sm, events, reader


def _points(events):
  return [kw for name, kw in events if name == 'navdy_route_preview_points']


def test_carrot_man_logs_the_points_once_when_a_curve_first_slows_the_car(monkeypatch):
  preview = RoutePreview(route(straight_m=0), 0.2, ('s', 1))
  man, sm, events, _ = _man(monkeypatch, 25.0, preview)   # 90 km/h at a 100 m radius curve (about 50 km/h)
  speed = man.carrot_route_preview_speed(sm)
  assert abs(speed) == pytest.approx(kph(100), rel=0.02)   # the preview's own limit, as before
  logged = _points(events)
  assert len(logged) == 1 and logged[0]['corner'] == 1 and len(logged[0]['points']) == 81
  assert logged[0]['points'][1] == [round(p, 1) for p in preview.points[1]]
  assert logged[0]['applied'] == pytest.approx(abs(speed), abs=0.1) and logged[0]['v_kph'] == 90.0
  sm['carState'] = NS(vEgo=20.0, aEgo=0.0, vCluRatio=1.0)
  man.carrot_route_preview_speed(sm)
  assert len(_points(events)) == 1   # same curve: once


def test_carrot_man_logs_no_points_while_the_preview_does_not_slow_the_car(monkeypatch):
  man, sm, events, _ = _man(monkeypatch, 13.0, RoutePreview(route(straight_m=0), 0.2, ('s', 1)))
  man.carrot_route_preview_speed(sm)   # 47 km/h, the curve allows about 50
  assert not _points(events)


def test_carrot_man_does_not_log_two_curves_taking_turns_again(monkeypatch):
  """Review: numbers 1 -> 2 -> 1 -> 2 logged each curve again."""
  man, sm, events, _ = _man(monkeypatch, 25.0, RoutePreview(route(straight_m=0), 0.2, ('s', 1)))
  real = man.route_preview_map

  class Numbered:   # the real map, its curve number set from here
    number = 0
    update = staticmethod(real.update)
    clear = staticmethod(real.clear)
  man.route_preview_map = Numbered()
  for number in (1, 2, 1, 2, 3, 1):
    man.route_preview_map.number = number
    man.carrot_route_preview_speed(sm)
  assert [kw['corner'] for kw in _points(events)] == [1, 2, 3]


def _step(serv, sm, pm, sent, gas, route_kph, vturn, curve=1, **extra):
  from openpilot.cereal import car
  sm['carState'] = car.CarState.new_message(vEgo=20., vCruise=120., gasPressed=gas)
  serv.update_navi('', sm, pm, vturn, [], [], 300., 'gpsLocationExternal', route_preview_speed=route_kph,
                   route_preview_curve=curve, **extra)
  return sent['carrotMan'].carrotMan


def test_an_accelerator_floor_does_not_lift_the_vision_curve_speed(monkeypatch):
  """2026-12-20 16:01: a floor taken against the map's curve held 54 km/h into a ramp the camera saw at 45."""
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  assert _step(serv, sm, pm, sent, False, 45.0, 250.).desiredSource == 'route'
  _step(serv, sm, pm, sent, True, 45.0, 250.)
  msg = _step(serv, sm, pm, sent, False, 44.0, 250.)
  assert msg.desiredSource == 'gas' and msg.desiredSpeed == 72         # the driver's floor over the map's curve
  msg = _step(serv, sm, pm, sent, False, 43.0, 55.)
  assert msg.desiredSource == 'vturn' and msg.desiredSpeed == 55       # the camera's curve is not lifted
  msg = _step(serv, sm, pm, sent, False, 43.0, 90.)
  assert msg.desiredSource == 'gas' and msg.desiredSpeed == 72         # the floor is still there for the map

  # A floor a new press took against the vision speed itself keeps lifting it, as before.
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  assert _step(serv, sm, pm, sent, False, 250.0, 50.).desiredSource == 'vturn'
  _step(serv, sm, pm, sent, True, 250.0, 50.)
  msg = _step(serv, sm, pm, sent, False, 250.0, 45.)
  assert msg.desiredSource == 'gas' and msg.desiredSpeed == 72


def test_a_press_held_from_a_map_curve_into_the_vision_curve_does_not_lift_it(monkeypatch):
  """Review: pressed against the map's 60, held while the vision speed fell under it; the floor taken again then
  (one cycle after the source changed) must not count as a press against the vision speed."""
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  assert _step(serv, sm, pm, sent, False, 60.0, 95.).desiredSource == 'route'
  assert _step(serv, sm, pm, sent, True, 60.0, 95.).desiredSource == 'gas'
  out = [_step(serv, sm, pm, sent, True, 60.0, v) for v in (62., 59., 58., 58.)]
  out += [_step(serv, sm, pm, sent, False, 60.0, v) for v in (56., 55.)]
  assert [(m.desiredSource, m.desiredSpeed) for m in out] == [('vturn', 62), ('vturn', 59), ('vturn', 58), ('vturn', 58),
                                                             ('vturn', 56), ('vturn', 55)]


@pytest.mark.parametrize('kind,source', [(1, 'cam'), (4, 'section'), (100, 'police')])
def test_an_enforcement_limit_does_not_release_a_lower_vision_curve(monkeypatch, kind, source):
  """Review: route 60 < vision 62 < camera 65 < floor 72 published the camera's 65."""
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import external_event, make_serv
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  _step(serv, sm, pm, sent, False, 60.0, 95.)
  _step(serv, sm, pm, sent, True, 60.0, 95.)
  assert _step(serv, sm, pm, sent, False, 60.0, 62.).desiredSpeed == 62
  external_event(serv, kind, 65., 5.)
  msg = _step(serv, sm, pm, sent, False, 60.0, 62.)
  assert source in [c.source for c in msg.decelerationCandidates]
  assert (msg.desiredSource, msg.desiredSpeed) == ('vturn', 62)


def test_a_new_press_after_a_press_held_into_the_vision_curve_takes_the_floor_from_then(monkeypatch):
  """Review 2 #3: held from the map's 60 into the vision curve, released, pressed again at 55: the floor starts from
  the speed then (not the 72 left from the first press), and lifts the vision speed."""
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  _step(serv, sm, pm, sent, False, 60.0, 95.)
  _step(serv, sm, pm, sent, True, 60.0, 95.)
  for vturn in (59., 58.):
    _step(serv, sm, pm, sent, True, 60.0, vturn)
  assert _step(serv, sm, pm, sent, False, 60.0, 56.).desiredSpeed == 56
  sm_v = 66 / 3.6

  def at(gas, vturn):
    from openpilot.cereal import car
    sm['carState'] = car.CarState.new_message(vEgo=sm_v, vCruise=120., gasPressed=gas)
    serv.update_navi('', sm, pm, vturn, [], [], 300., 'gpsLocationExternal', route_preview_speed=60.0,
                     route_preview_curve=1)
    return sent['carrotMan'].carrotMan
  msg = at(True, 55.)
  assert (msg.desiredSource, msg.desiredSpeed) == ('gas', 66)
  msg = at(False, 55.)
  assert (msg.desiredSource, msg.desiredSpeed) == ('gas', 66)


def test_a_press_on_the_cycle_the_source_turns_to_the_vision_curve_counts(monkeypatch):
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  assert _step(serv, sm, pm, sent, False, 60.0, 95.).desiredSource == 'route'
  assert _step(serv, sm, pm, sent, True, 60.0, 55.).desiredSource == 'gas'
  msg = _step(serv, sm, pm, sent, False, 60.0, 50.)
  assert (msg.desiredSource, msg.desiredSpeed) == ('gas', 72)


def test_a_press_for_a_turn_does_not_lift_a_later_vision_curve(monkeypatch):
  """Review 2 #4: pressed while the vision speed (50) was above the car (36): it was not holding the car."""
  from openpilot.cereal import car
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)

  def at(gas, vturn):
    sm['carState'] = car.CarState.new_message(vEgo=36 / 3.6, vCruise=40., gasPressed=gas)
    serv.update_navi('', sm, pm, vturn, [], [], 300., 'gpsLocationExternal', route_preview_speed=250.0,
                     route_preview_curve=0)
    return sent['carrotMan'].carrotMan
  at(False, 50.)
  at(True, 50.)
  at(False, 50.)
  assert not serv.gas_floor_vision
  msg = at(False, 30.)
  assert (msg.desiredSource, msg.desiredSpeed) == ('vturn', 30)


def test_a_cycle_without_the_car_state_forgets_the_vision_floor(monkeypatch):
  """Review 2 #5."""
  from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30)
  _step(serv, sm, pm, sent, False, 250.0, 56.)
  _step(serv, sm, pm, sent, True, 250.0, 56.)
  assert _step(serv, sm, pm, sent, False, 250.0, 50.).desiredSource == 'gas'
  assert serv.gas_floor_vision
  alive = sm.alive
  sm.alive = {**alive, 'selfdriveState': False}
  _step(serv, sm, pm, sent, False, 60.0, 250.)
  sm.alive = alive
  assert not serv.gas_floor_vision
