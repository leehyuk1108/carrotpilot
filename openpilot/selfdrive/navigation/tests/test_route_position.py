import numpy as np
import pytest

from openpilot.selfdrive.navigation.route import RouteTracker


def test_rejected_gps_cannot_poison_progress_and_block_recovery():
  route = np.array([[127., 37.], [127., 37.01]])
  tracker = RouteTracker(route)
  expected = tracker.update_pose(127., 37.001)
  progress = tracker.progress
  # A distant fix must not become the progress floor for later correct fixes.
  assert tracker.update_pose(127.01, 37.008) is None
  assert tracker.progress == progress
  assert tracker.update_pose(127., 37.001) == expected


def test_invalid_first_position_does_not_seed_route_progress():
  tracker = RouteTracker(np.array([[127., 37.], [127., 37.01]]))
  assert tracker.update_pose(128., 38.) is None
  assert tracker.progress == -np.inf
  assert tracker.update_pose(127., 37.001) is not None


def test_valid_positions_preserve_original_projection_and_extrapolation():
  route = np.array([[127., 37.], [127., 37.01]])
  original, guarded = RouteTracker(route), RouteTracker(route)
  for lat in np.linspace(37., 37.005, 50):
    expected = original.pose(original.project(127., lat) + 3.)
    assert guarded.update_pose(127., lat, 3.) == pytest.approx(expected)
    assert guarded.progress == original.progress


def test_extrapolation_rejection_also_retains_previous_progress():
  tracker = RouteTracker(np.array([[127., 37.], [127., 37.01]]))
  tracker.update_pose(127., 37.001)
  progress = tracker.progress
  assert tracker.update_pose(127., 37.002, 100.) is None
  assert tracker.progress == progress


def straight(meters, points=60):
  return np.array([[127., 37. + meters * i / (points - 1) / 110540.] for i in range(points)])


def north(meters):
  return 37. + meters / 110540.


def east(meters):
  return 127. + meters / (111320. * np.cos(np.radians(37.)))


def there_and_back(length, apart, step=10):
  """Up the road, `apart` meters across, and down again. Distances along it are a little longer than along a meridian here."""
  up = [(127., north(m)) for m in range(0, length + 1, step)]
  return np.array(up + [(east(apart), lat) for _, lat in reversed(up)])


def scale(route_meters):
  return route_meters * 1.00594  # north() to the haversine the tracker measures with


def drive(tracker, meters, step=2.):
  for _ in range(round(meters / step)):
    tracker.travel(step)


def test_the_route_is_found_again_after_a_tunnel():
  """2026-12-26 18:50: 28 s without GPS, more than 100 m driven, and no map until the phone sent a new route."""
  tracker = RouteTracker(straight(3000.))
  assert tracker.update_pose(127., north(500.)) is not None
  assert tracker.update_pose(127., north(1000.)) is None  # nothing driven: a jump of the GPS
  drive(tracker, 480.)  # the wheels said 20 m less
  assert tracker.update_pose(127., north(1000.))[1] == pytest.approx(north(1000.), abs=1e-7)
  assert tracker.progress == pytest.approx(scale(1000.), abs=2.) and tracker.travelled == 0.
  assert tracker.update_pose(127., north(1500.)) is None  # the window is the narrow one again


def test_a_wrong_fix_keeps_the_way_driven():
  tracker = RouteTracker(straight(3000.))
  tracker.update_pose(127., north(500.))
  drive(tracker, 600.)
  assert tracker.update_pose(east(900.), north(1100.)) is None and tracker.travelled == 600. and tracker.progress < 510.
  drive(tracker, 20.)
  assert tracker.update_pose(127., north(1120.)) is not None


@pytest.mark.parametrize('stale', [1, 5])
def test_the_position_from_before_the_gap_is_not_the_place(stale):
  """Codex 2026-12-26: the first message after 30 s repeated the old position, and the route was lost for good."""
  tracker = RouteTracker(straight(6000., 601))
  tracker.update_pose(127., north(500.))
  drive(tracker, 600.)
  at = 1100.
  for _ in range(stale):
    assert tracker.update_pose(127., north(500.)) is None
    drive(tracker, 20.)
    at += 20.
  out = []
  for _ in range(4):
    out.append(tracker.update_pose(127., north(at)))
    drive(tracker, 20.)
    at += 20.
  assert out[-1] is not None and tracker.progress == pytest.approx(scale(at - 20.), abs=3.)


def test_positions_that_stand_still_in_a_tunnel_do_not_lose_the_route():
  tracker = RouteTracker(straight(6000., 601))
  tracker.update_pose(127., north(500.))
  out = []
  for _ in range(30):
    drive(tracker, 20.)
    out.append(tracker.update_pose(127., north(500.)) is not None)
  assert out == [True] * 4 + [False] * 26  # on the map no longer than the window could hold the car
  assert tracker.update_pose(127., north(1100.)) is not None or [drive(tracker, 20.), tracker.update_pose(127., north(1120.))][1] is not None
  assert tracker.progress > scale(1095.)


@pytest.mark.parametrize('apart, start, way, wheels, shift', [
  (20, 400, 550, 1.0, 20.),  # the first position lies on the way back (Codex 2026-12-26)
  (8, 200, 770, 1.05, 0.), (8, 200, 770, .95, 8.), (0, 300, 500, 1.0, 0.), (30, 400, 300, 1.02, 15.)])
def test_after_a_gap_the_car_stays_on_its_side_of_the_road(apart, start, way, wheels, shift):
  tracker = RouteTracker(there_and_back(1000, apart))
  assert tracker.update_pose(127., north(start)) is not None
  drive(tracker, way * wheels)
  at, bearings = start + way, []
  for i in range(5):
    if at >= 1000:
      break
    pose = tracker.update_pose(east(shift if i == 0 else 0.), north(at))
    if pose is not None and at < 940:  # nearer to the turn the heading is that of the turn
      bearings.append(pose[2])
      assert tracker.progress == pytest.approx(scale(at), abs=12.)
    drive(tracker, 10. * wheels)
    at += 10
  assert all(bearing < 20. or bearing > 340. for bearing in bearings) and tracker.progress < scale(1000.)


def test_positions_a_few_meters_apart_tell_the_side_too():
  """Over 2 m both sides seem to move with the car: they are compared over GAP_CONFIRM."""
  tracker = RouteTracker(there_and_back(1000, 8))
  tracker.update_pose(127., north(300.))
  drive(tracker, 650.)
  out = []
  for i in range(13):
    out.append(tracker.update_pose(127., north(950. + 2 * i)))
    drive(tracker, 2.)
  assert out[:8] == [None] * 8 and out[-1] is not None and tracker.progress == pytest.approx(scale(974.), abs=5.)


def test_a_road_that_turns_back_on_itself():
  """Codex 2026-12-26: at the same distance from both legs the way there was dropped, and the map turned around."""
  tracker = RouteTracker(np.array([(127., north(m)) for m in (0, 200, 940, 1000, 940, 200, 0)]))
  tracker.update_pose(127., north(200.))
  drive(tracker, 750.)
  out = []
  for at in range(950, 990, 10):
    out.append(tracker.update_pose(127., north(at), fix=float(at)))
    drive(tracker, 10.)
  assert out[0] is None and out[-1] is not None and all(pose is None or pose[2] < 1. or pose[2] > 359. for pose in out)
  assert tracker.progress == pytest.approx(scale(980.), abs=3.)


@pytest.mark.parametrize('single', [False, True])
def test_a_road_that_turns_back_at_an_angle(single):
  """Codex 2026-12-26: 6e-14 m from one leg and 0 m from the other, and that was the one place. Also as the messages have it."""
  def p(i):
    return tuple(float(np.float32(x)) if single else x for x in (127 + i * 2**-17, 37 + i * 2**-18))
  tracker = RouteTracker(np.array([(127 + i * 2**-17, 37 + i * 2**-18) for i in (0, 250, 1184, 1251, 1184, 250, 0)]))
  tracker.update_pose(*p(250))
  out = []
  for n, i in enumerate((1193, 1206, 1219, 1232)):
    tracker.travel(753.76883754 if n == 0 else 10.39)
    out.append(tracker.update_pose(*p(i), fix=100. + n))
  assert out[0] is None and out[-1][2] == pytest.approx(57.95, abs=.1) and tracker.progress == pytest.approx(984.78, abs=2.)
  assert all(pose is None or pose[2] == pytest.approx(57.95, abs=.1) for pose in out)


def test_the_way_back_beside_the_way_there():
  """Codex 2026-12-26: the two legs that meet in the turn, 8 m apart: the nearer one hid the other."""
  tracker = RouteTracker(np.array([(east(x), north(y)) for x, y in ((0, 0), (0, 200), (0, 940), (0, 1000), (8, 940), (8, 200), (8, 0))]))
  tracker.update_pose(127., north(200.))
  drive(tracker, 750.)
  out = []
  for n, (x, y) in enumerate(((5., 950.), (0., 960.), (0., 970.), (0., 980.))):
    out.append(tracker.update_pose(east(x), north(y), fix=float(n)))
    drive(tracker, 10.)
  assert out[0] is None and out[-1] is not None and tracker.progress == pytest.approx(scale(980.), abs=3.)


@pytest.mark.parametrize('on', [0., 5., 9., 13.])
@pytest.mark.parametrize('late', [6., 3., 0., -3., -6.])
@pytest.mark.parametrize('aside', [2., 0., -4.])
def test_the_end_of_the_road_is_no_way_to_the_way_back(on, late, aside):
  """Codex 2026-12-26: 15 to 2 m before the turn. From its 8 m across the way back is 27 m on, but backwards: that was taken."""
  tracker = RouteTracker(there_and_back(1000, 8).astype(np.float32))
  tracker.update_pose(127., north(860. + on))
  out = []
  for n, (way, at, error) in enumerate(((105., 965., late), (10., 975., 0.), (10., 985., -late))):
    drive(tracker, way)
    out.append(tracker.update_pose(east(aside), north(at + on + error), fix=100. + n))
  for n in range(5):  # it stands there
    out.append(tracker.update_pose(127., north(985. + on), fix=110. + n))
  assert all(pose is None or pose[2] < 70. for pose in out) and tracker.progress < scale(1000.) + 3.  # its corner at most
  assert abs(late) == 6. or on > 5. or out[2] is not None


def round_the_turn(across):
  r = across / 2
  arc = [(r - r * np.cos(np.pi * k / 6), 1000 + r * np.sin(np.pi * k / 6)) for k in range(1, 6)]
  way = [(0, y) for y in range(0, 1001, 10)] + arc + [(across, y) for y in range(1000, -1, -10)]
  return np.array([(east(x), north(y)) for x, y in way]).astype(np.float32)


@pytest.mark.parametrize('across', [12, 14, 16])
@pytest.mark.parametrize('late, swing', [(5., (-6., -1., 4.)), (5., (-6., 1., 4.)), (3., (-6., -1., 0.)), (6., (-4., 0., 4.)), (0., (-6., -1., 4.))])
def test_the_mouth_of_a_turn_is_not_the_middle_of_it(across, late, swing):
  """Codex 2026-12-26: 0.4 m made the difference, and the map of the car that stood at the mouth was that of 15 m further on."""
  tracker = RouteTracker(round_the_turn(across))
  tracker.update_pose(127., north(880.))
  out = []
  for n, (way, at, error) in enumerate(((100., 980., late), (10., 990., 2.), (10., 1000., 4. - late))):
    drive(tracker, way)
    out.append(tracker.update_pose(east(swing[n]), north(at + error), fix=100. + n))
  for n in range(5):
    out.append(tracker.update_pose(127., north(1000.), fix=110. + n))
  assert all(pose is None or pose[2] < 75. for pose in out) and (late >= 5. or out[2] is not None)
  for n in range(5):  # and it goes on, around and back
    drive(tracker, 10.)
    pose = tracker.update_pose(*tracker.pose(scale(1010. + 10. * n))[:2], fix=120. + n)
  assert pose is not None and tracker.progress == pytest.approx(scale(1050.), abs=4.)


def test_the_corner_of_a_street_is_one_place():
  """Both legs fit as well there and look nearly the same way: the one behind is taken, and it goes on around the corner."""
  way = [(0, y) for y in range(0, 1001, 10)] + [(x, 1000) for x in range(10, 1001, 10)]
  for into in (-2., 0., 2.):
    tracker = RouteTracker(np.array([(east(x), north(y)) for x, y in way]).astype(np.float32))
    tracker.update_pose(127., north(500.))
    for n, way_driven in enumerate((480. + into, 10., 10.)):
      drive(tracker, way_driven)
      pose = tracker.update_pose(*tracker.pose(scale(980. + into + 10. * n))[:2], fix=float(n))
    assert pose is not None and tracker.progress == pytest.approx(scale(1000. + into), abs=6.)


def test_the_way_back_with_positions_near_the_middle_of_the_road():
  """Codex 2026-12-26: 6 m to the side out of the turn, the leg across fits 3 m worse than the way back, and the map stayed on it."""
  tracker = RouteTracker(there_and_back(1000, 11))
  tracker.update_pose(127., north(893.))
  seen = [(0, 993), (0, 996), (1, 998), (3, 998), (5, 998), (7, 997), (8, 995), (5, 992)] + [(5, 992)] * 30 + [(5, 992 - n) for n in range(1, 41)]
  for n, (x, y) in enumerate(seen):
    tracker.travel(100. if n == 0 else 3.2 if n < 7 else 1.8 if n == 7 else 0. if n < 38 else 1.)
    pose = tracker.update_pose(east(x), north(y), fix=float(n))
    assert pose is None or pose[2] > 140.
  assert pose is not None


@pytest.mark.parametrize('across', [12, 16, 20])
@pytest.mark.parametrize('into', [4., 8., 12., 16.])
def test_a_car_in_the_middle_of_a_turn(across, into):
  tracker = RouteTracker(round_the_turn(across))
  tracker.update_pose(127., north(880.))
  out = []
  for n, way in enumerate((100. + into, 10., 10.)):
    drive(tracker, way)
    out.append(tracker.update_pose(*tracker.pose(scale(980. + into + 10. * n))[:2], fix=float(n)))
  assert out[-1] is not None and tracker.progress == pytest.approx(scale(1000. + into), abs=3.)


def test_positions_that_swing_from_side_to_side():
  """Codex 2026-12-26: 18 m across within 20 m on, and the car that stood there had no map."""
  tracker = RouteTracker(there_and_back(1000, 20))
  tracker.update_pose(127., north(850.))
  for way, x, y in ((100., 9., 950.), (10., 0., 960.), (10., -9., 970.)):
    drive(tracker, way)
    pose = tracker.update_pose(east(x), north(y), fix=y)
  assert pose is not None and pose[2] < 20. and tracker.progress == pytest.approx(scale(970.), abs=1.)


@pytest.mark.parametrize('twice', [1, 2])
def test_a_point_given_twice_is_no_second_place(twice):
  """Codex 2026-12-26: a straight road with one such point, and a car standing 40 m past it had no map for good."""
  points = [(127., north(y)) for y in range(0, 1600, 10)]
  tracker = RouteTracker(np.array(points[:46] + [points[45]] * twice + points[46:]))
  tracker.update_pose(127., north(400.))
  drive(tracker, 90.)
  for n in range(5):
    assert tracker.update_pose(127., north(490.), fix=float(n)) is not None
  assert tracker.progress == pytest.approx(scale(490.), abs=1.)


def test_the_end_of_the_route_after_a_gap():
  tracker = RouteTracker(straight(1000., 101))
  tracker.update_pose(127., north(500.))
  drive(tracker, 530.)
  assert tracker.update_pose(127., north(1030.)) is not None and tracker.progress == pytest.approx(tracker.distance[-1])


def test_a_fix_that_was_not_clear_is_not_clear_later():
  """Codex 2026-12-26: 30 m beside the road and the wrong way: a second later it was too far from one side, so it was the other."""
  tracker = RouteTracker(there_and_back(1000, 40))
  tracker.update_pose(127., north(400.))
  drive(tracker, 570.)
  assert tracker.update_pose(east(30.), north(970.), fix=100.) is None
  drive(tracker, 22.)
  assert tracker.update_pose(east(52.), north(970.), fix=100.) is None and tracker.travelled == pytest.approx(592.)
  tracker.update_pose(127., north(992.), fix=101.)
  drive(tracker, 22.)
  assert tracker.update_pose(east(14.), north(1000.), fix=102.)[2] < 90. and tracker.progress == pytest.approx(scale(1000.) + 14., abs=3.)
  tracker = RouteTracker(there_and_back(1000, 40))  # nor is the second of two within GAP_CONFIRM
  tracker.update_pose(127., north(400.))
  drive(tracker, 550.)
  assert tracker.update_pose(east(20.), north(950.), fix=100.) is None
  drive(tracker, 10.)
  assert tracker.update_pose(east(30.), north(960.), fix=101.) is None
  drive(tracker, 22.)
  assert tracker.update_pose(east(52.), north(960.), fix=101.) is None


def test_one_fix_carried_on_is_no_second_one():
  """Codex 2026-12-26: the old place again after a gap, and a second later the same fix 22 m further along."""
  block = [(0, 0), (0, 600), (150, 600), (150, 500), (0, 500), (0, 580), (-500, 580)]
  route = np.array([(east(x), north(y)) for (x0, y0), (x1, y1) in zip(block, block[1:], strict=False)
                    for x, y in zip(np.linspace(x0, x1, 11), np.linspace(y0, y1, 11), strict=True)])
  tracker = RouteTracker(route)
  tracker.update_pose(127., north(500.), fix=1.)
  drive(tracker, 600.)
  assert tracker.update_pose(127., north(500.), fix=100.) is None
  drive(tracker, 22.)
  assert tracker.update_pose(127., north(522.), fix=100.) is None and tracker.progress < scale(505.)
  for i in range(4):
    drive(tracker, 22.)
    pose = tracker.update_pose(east(-42. - 22. * i), north(580.), fix=101. + i)
  assert pose is not None and pose[2] == pytest.approx(270., abs=1.)


def test_the_way_back_is_found_too():
  tracker = RouteTracker(there_and_back(1000, 20))
  tracker.update_pose(127., north(900.))
  drive(tracker, 420.)  # 100 up, 20 across, 300 down
  out = []
  for i in range(3):
    out.append(tracker.update_pose(east(20.), north(700. - 20. * i)))
    drive(tracker, 20.)
  assert out[-1] is not None and out[-1][2] == pytest.approx(180., abs=1.)
  assert tracker.progress == pytest.approx(scale(1000.) + 20. + scale(340.), abs=5.)


def test_the_age_of_a_position_counts():
  """The same position asked again and again: the car has moved on, the position has not."""
  tracker = RouteTracker(there_and_back(1000, 20))
  tracker.update_pose(127., north(500.))
  drive(tracker, 450.)
  for i in range(30):
    assert tracker.update_pose(east(20.), north(950.), 2. * i, 200.) is None
    drive(tracker, 2.)


@pytest.mark.parametrize('wheels', [.95, 1.01, 1.06])
@pytest.mark.parametrize('every', [1, 10])
def test_ordinary_driving_is_as_before(wheels, every):
  """Wheels and route never agree exactly, and a position a second is good for ten frames: over 8 km that is no gap."""
  route = straight(9000., 91)
  original, driven = RouteTracker(route), RouteTracker(route)
  for i in range(4000):
    driven.travel(2. * wheels)
    age = 2. * (i % every)
    position = 127., north(2. * i - age), age
    assert driven.update_pose(*position) == original.update_pose(*position)
    assert driven.travelled < 30.


def test_a_second_gap_before_the_first_was_settled():
  tracker = RouteTracker(there_and_back(550, 20))
  tracker.update_pose(127., north(200.))
  drive(tracker, 300.)
  assert tracker.update_pose(east(12.), north(500.)) is None  # either side
  drive(tracker, 300.)
  assert tracker.update_pose(east(10.), north(320.))[2] == pytest.approx(180., abs=1.)  # 50 up, 20 across, 230 down
  assert tracker.progress == pytest.approx(scale(780.) + 20., abs=2.) and tracker.travelled == 0. and tracker.doubt is None


def test_a_bad_speed_adds_no_way():
  tracker = RouteTracker(straight(3000.))
  for value in (float('nan'), float('inf'), -5., 0.):
    tracker.travel(value)
  assert tracker.travelled == 0.


def test_a_position_that_is_old_already_is_no_gap():
  tracker, original = RouteTracker(straight(3000.)), RouteTracker(straight(3000.))
  for each in (tracker, original):
    each.update_pose(127., north(500.))
  drive(tracker, 110.)
  assert tracker.update_pose(127., north(540.), 70., 100.) == original.update_pose(127., north(540.), 70., 100.) is not None


def test_what_the_car_drove_since_the_position_was_measured_stays_counted():
  tracker = RouteTracker(straight(3000.))
  tracker.update_pose(127., north(500.))
  drive(tracker, 400.)
  assert tracker.update_pose(127., north(890.), 10.) is not None and tracker.travelled == 10.


def test_the_old_position_and_then_two_sides_of_the_road():
  tracker = RouteTracker(there_and_back(900, 20))
  tracker.update_pose(127., north(400.))
  drive(tracker, 420.)
  out = [tracker.update_pose(127., north(400.))]
  for at in (840., 860.):
    drive(tracker, 20.)
    out.append(tracker.update_pose(east(8.), north(at)) is not None)
  assert out == [None, False, True] and tracker.progress == pytest.approx(scale(860.), abs=3.)


@pytest.mark.parametrize('apart', [55, 90])
def test_a_road_too_far_away_leaves_no_doubt(apart):
  tracker = RouteTracker(there_and_back(610, apart))
  tracker.update_pose(127., north(300.))
  drive(tracker, 300.)
  assert tracker.update_pose(127., north(600.)) is not None and tracker.progress == pytest.approx(scale(600.), abs=2.)


def test_the_inside_of_a_corner_is_one_place():
  corner = np.array([(127., north(m)) for m in range(0, 1001, 5)] + [(east(m), north(1000)) for m in range(5, 1001, 5)])
  tracker = RouteTracker(corner)
  tracker.update_pose(127., north(500.))
  drive(tracker, 500.)
  assert tracker.update_pose(east(8.), north(992.)) is not None  # 8 m from either leg
  assert tracker.progress == pytest.approx(scale(1000.), abs=12.)


def test_round_the_block_again_the_way_driven_decides():
  corners = [(0, 0), (0, 150), (150, 150), (150, 0)]
  lap = [(x0 + (x1 - x0) * i / 15, y0 + (y1 - y0) * i / 15) for (x0, y0), (x1, y1) in zip(corners, corners[1:] + corners[:1], strict=True)
         for i in range(15)]
  tracker = RouteTracker(np.array([(east(x), north(y)) for x, y in lap * 3]))
  tracker.update_pose(127., north(50.))
  drive(tracker, 1200.)  # two laps
  assert tracker.update_pose(127., north(50.)) is None  # the same place three times
  drive(tracker, 30.)
  assert tracker.update_pose(127., north(80.)) is not None and tracker.progress == pytest.approx(scale(1280.), abs=6.)


def test_before_the_turn_the_way_back_is_not_the_same_place():
  """Codex 2026-12-26: 28 m further along the route, and the map was that of the other direction."""
  tracker = RouteTracker(there_and_back(1000, 8))
  tracker.update_pose(127., north(400.))
  drive(tracker, 590.)
  assert tracker.update_pose(east(5.), north(990.)) is None  # 5 m from one side, 3 m from the other
  drive(tracker, 20.)  # 10 up, 8 across, 2 down
  assert tracker.update_pose(east(8.), north(998.)) is None  # from the 8 m across it would be the way there again, nearly
  drive(tracker, 20.)
  assert tracker.update_pose(east(8.), north(978.))[2] == pytest.approx(180., abs=30.) and tracker.progress == pytest.approx(scale(1022.) + 8., abs=3.)


def loop_on_the_way():
  """1 km north, once around 30 x 20 m, and on to the north."""
  way = [(0, m) for m in range(0, 1001, 10)] + [(0, 1010), (0, 1020), (0, 1030), (10, 1030), (20, 1030), (20, 1020), (20, 1010), (20, 1000),
                                                 (10, 1000)] + [(0, m) for m in range(1000, 2001, 10)]
  return np.array([(east(x), north(y)) for x, y in way])


@pytest.mark.parametrize('wheels', [-52., 0., 52.])
@pytest.mark.parametrize('lap', [0, 1])
def test_two_laps_the_car_may_both_be_on_are_none(wheels, lap):
  """Codex 2026-12-26: both moved as far as the car, and the wrong lap was taken 100 m too far on."""
  tracker = RouteTracker(loop_on_the_way())
  tracker.update_pose(127., north(10.))
  drive(tracker, 992. + 100. * lap + wheels)
  # (place, meters along the way), after the first or after the second time up the road
  way = ([((0, 1002), 1102.), ((0, 1023), 1123.), ((0, 1130), 1230.), ((0, 1155), 1255.)] if lap else
         [((0, 1002), 1002.), ((0, 1023), 1023.), ((17, 1030), 1047.), ((20, 1013), 1067.)])
  out, before = [], way[0][1]
  for (x, y), along in way:
    drive(tracker, along - before)
    before = along
    out.append(tracker.update_pose(east(x), north(y)) is not None)
    if out[-1]:
      assert tracker.progress == pytest.approx(scale(along), abs=8.)
  assert not out[0] and out[-1]


@pytest.mark.parametrize('moves', [(0., 22.), (0., 22., 44.), (0., 0., 0.)])
def test_one_old_position_that_is_extrapolated_is_no_second_one(moves):
  """Codex 2026-12-26: a new message with the place from before the gap, carried on by the speed, and the route was lost."""
  tracker = RouteTracker(straight(6000., 601))
  tracker.update_pose(127., north(500.))
  drive(tracker, 600.)
  for move in moves:
    assert tracker.update_pose(127., north(500. + move)) is None
    drive(tracker, 22.)
  at = 1100. + 22. * len(moves)
  assert tracker.update_pose(127., north(at)) is not None and tracker.progress == pytest.approx(scale(at), abs=2.)


def test_a_way_the_wheels_did_not_see_is_found_after_a_longer_look():
  tracker = RouteTracker(straight(6000., 601))
  tracker.update_pose(127., north(500.))
  drive(tracker, 300.)
  out = []
  for i in range(7):  # 120 m further than they say
    out.append(tracker.update_pose(127., north(920. + 20. * i)) is not None)
    drive(tracker, 20.)
  assert out == [False] * 5 + [True] * 2 and tracker.progress == pytest.approx(scale(1040.), abs=2.)
