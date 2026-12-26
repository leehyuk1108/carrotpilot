"""lowSpeedLaneDeparture (user request 2026-12-16): below the minimum steering speed openpilot does not steer; hands off
the wheel and close to a lane line, selfdrived warns with sound. Alert only."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived import low_speed_lane_alert as m
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Priority
from openpilot.selfdrive.selfdrived.low_speed_lane_alert import LowSpeedLaneAlert, gaps_ahead, line_gaps, wheel_curvature

EventName = log.OnroadEvent.EventName
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert
TRAVERSE_MIN = 10 / 3.6
NEAR = (-0.05, 0.4)     # the left line 5 cm inside the threshold
FAR = (0.4, 0.4)
TRAVERSE = SimpleNamespace(steerRatio=17.9, wheelbase=3.07)


def frame(**kw):
  args = {'lat_expected': True, 'lat_active': False, 'v_ego': 7 / 3.6, 'min_steer_speed': TRAVERSE_MIN,
          'standstill': False, 'drive': True, 'blinker': False, 'lane_change': False, 'steering_pressed': False,
          'model_ok': True, 'model_age': 0.02, 'gaps': NEAR, 'a_ego': 0.0}
  args.update(kw)
  args.setdefault('ahead', lambda distances: tuple(None if gap is None else gap - 0.2 * np.ones(len(distances)) for gap in args['gaps']))  # drifting
  return args


def run(alert, t0, t1, dt=0.01, **kw):
  """Frames from t0 to t1 (exclusive); the times the alert was raised."""
  out = []
  n = round((t1 - t0) / dt)
  for i in range(n):
    t = t0 + i * dt
    if alert.update(t, **frame(**kw)):
      out.append(round(t, 3))
  return out


def warm(alert, t=100.0, **kw):
  """Hands off and no blinker for long enough before t, the line far."""
  run(alert, t - 6.0, t, dt=0.1, **{**kw, 'gaps': FAR})
  return alert


def at(t):
  return pytest.approx(t, abs=0.015)   # frames are 10 ms apart, and float sums land just either side


def test_warns_after_the_line_has_been_near_for_a_moment_and_stays_while_it_holds():
  a = warm(LowSpeedLaneAlert())
  on = run(a, 100.0, 103.0)
  assert on[0] == at(100.3)
  assert on[-1] == at(102.99)


@pytest.mark.parametrize('kw', [
  {'lat_expected': False},                     # openpilot would not steer anyway (not engaged, no Always Lateral)
  {'lat_active': True},                        # openpilot steers (after its first second, below)
  {'v_ego': TRAVERSE_MIN + 1.01},              # above the minimum steering speed and its margin
  {'v_ego': 2 / 3.6},                          # a walk: parking
  {'standstill': True},
  {'drive': False},
  {'lane_change': True},
  {'model_ok': False},
  {'gaps': (None, None)},                      # no line seen
  {'gaps': (0.01, 0.01)},                      # both lines just outside the threshold
])
def test_no_warning_when_a_condition_is_missing(kw):
  a = warm(LowSpeedLaneAlert(), **kw)
  assert run(a, 100.0, 102.0, **kw) == []


def test_a_recent_blinker_or_wheel_touch_holds_it_off():
  a = warm(LowSpeedLaneAlert())
  a.update(99.0, **frame(blinker=True, gaps=FAR))
  assert run(a, 100.0, 103.9) == []                    # 5 s after the blinker
  assert run(a, 103.9, 104.5)[0] == at(104.3)
  a = warm(LowSpeedLaneAlert())
  a.update(99.5, **frame(steering_pressed=True, gaps=FAR))
  assert run(a, 100.0, 101.0)[0] == at(100.8)   # 1 s of hands off, then 0.3 s near


def test_steering_that_just_turned_on_still_counts_as_off():
  # the Traverse EPS torque takes about 0.5 s to build after latActive turns on (log check 2026-12-16)
  a = warm(LowSpeedLaneAlert())
  a.update(99.95, **frame(lat_active=True, v_ego=TRAVERSE_MIN + 0.1, gaps=FAR))
  on = run(a, 100.0, 101.5, lat_active=True, v_ego=TRAVERSE_MIN + 0.1)
  assert on[0] == at(100.3) and on[-1] == at(100.94)   # ends when latActive is 1 s old,
  assert on[-1] - on[0] < m.MIN_ON_S                                          # inside the minimum on time too


def test_minimum_on_time_unless_the_driver_steers():
  a = warm(LowSpeedLaneAlert())
  assert len(run(a, 100.0, 100.32)) == 1
  on = run(a, 100.32, 102.5, gaps=FAR)          # the line moved away at once: still shown to 1.5 s
  assert on[-1] == at(101.8)
  for kw in ({'steering_pressed': True}, {'standstill': True}):     # the driver steers, or the car stands: at once
    a = warm(LowSpeedLaneAlert())
    run(a, 100.0, 100.32)
    assert a.update(100.4, **frame(**kw)) is False


def test_a_one_frame_dropout_of_the_near_line_does_not_re_arm():
  # Codex review 2026-12-16 round 3 B-1: the near line's probability dipped for one 20 Hz frame, the far line stayed
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 100.32)
  a.update(100.35, **frame(steering_pressed=True))      # the driver steered: it ends
  run(a, 100.36, 101.0)
  run(a, 101.0, 101.05, gaps=(None, 0.4))               # the left line missed for one model frame
  assert run(a, 101.05, 108.0) == []                    # never moved away: no second warning
  run(a, 108.0, 111.1, gaps=(None, 0.4))                # not seen for over 3 s while the model is current: re-armed
  assert run(a, 111.1, 112.0)[0] == at(111.4)


def test_the_other_side_still_warns_after_one_side_did():
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 100.32)
  a.update(100.35, **frame(steering_pressed=True))
  assert run(a, 106.0, 107.0, gaps=(0.3, -0.05))[0] == at(106.3)   # the right line, armed all along


def test_a_stale_model_sample_never_counts_as_near():
  # Codex review 2026-12-16 round 3 B-2: one near sample, then modelV2 stalls for 0.4 s
  a = warm(LowSpeedLaneAlert())
  out = []
  for i in range(60):
    t = 100.0 + i * 0.01
    out += [t] if a.update(t, **frame(model_age=round(t - 100.0, 3))) else []
  assert out == []
  assert run(a, 100.6, 101.0, model_age=0.2) == []      # over the 0.15 s limit throughout
  assert run(a, 101.0, 101.5, model_age=0.05)[0] == at(101.3)


def test_nothing_is_assumed_from_before_the_first_frame():
  # Codex review 2026-12-16 round 3 B-4: the wheel and blinker holds count from the first frame (a restart, say)
  a = LowSpeedLaneAlert()
  on = run(a, 0.0, 6.0)
  assert on and on[0] == at(5.3)                        # the 5 s blinker hold, then 0.3 s near


def test_disengaging_or_steering_ends_it_inside_the_minimum_time():
  # documented: the driver steering, openpilot steering for 1 s, or openpilot no longer meant to steer end it at once
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 100.32)
  assert a.update(100.5, **frame(lat_expected=False, gaps=FAR)) is False


def test_once_per_approach_then_again_after_moving_away_and_the_cooldown():
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 101.0)
  a.update(101.0, **frame(steering_pressed=True))      # the driver took the wheel
  assert run(a, 102.1, 110.0) == []                    # still near: not again
  run(a, 110.0, 110.5, gaps=(0.1, 0.4))                # a little away, not enough to re-arm
  assert run(a, 110.5, 112.0) == []
  run(a, 112.0, 112.5, gaps=FAR)                       # well away: re-armed
  assert run(a, 112.5, 113.0)[0] == at(112.8)


def test_cooldown_after_an_alert_that_ended():
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 102.0)
  run(a, 102.0, 102.1, gaps=FAR)                       # ended at 102.0, re-armed
  assert run(a, 102.1, 106.0) == []                    # near again within 5 s
  assert run(a, 106.0, 107.5)[0] == at(107.0)


def lines(left_y, right_y, left_p=0.9, right_p=0.9):
  ll = [SimpleNamespace(y=[0.0]) for _ in range(4)]
  ll[1].y, ll[2].y = [left_y], [right_y]
  return ll, [0.1, left_p, right_p, 0.1]


def test_line_gaps_from_the_car_s_centre_with_the_stock_ldw_camera_offset():
  left, right = line_gaps(*lines(-1.17, 1.12))
  assert left == pytest.approx(-0.02) and right == pytest.approx(0.01)   # 1.15 m from the centre, 4 cm off the camera
  assert line_gaps(*lines(-1.17, 1.12, left_p=0.4)) == (None, pytest.approx(0.01))
  assert line_gaps([], []) == (None, None)


class Drive:
  """A straight 3 m lane, and the car in it with the wheel held: what the model would see and what the alert makes of it."""
  def __init__(self, y, heading_deg, kph, a=0.0, angle=0.0, std=0.1, width=3.0):
    # y: right of the lane's centre, heading_deg: to the right
    self.y, self.heading, self.v, self.a = y, math.radians(heading_deg), kph / 3.6, a
    self.angle, self.std, self.width = angle, std, width
    self.curvature = wheel_curvature(TRAVERSE, SimpleNamespace(steeringAngleDeg=angle), self.sm(0.0))

  @staticmethod
  def sm(offset, valid=True):
    return type('SM', (dict,), {'valid': {'liveParameters': valid}})(liveParameters=SimpleNamespace(angleOffsetDeg=offset))

  def model(self):
    x = [192 * (i / 32) ** 2 for i in range(33)]
    ll = [SimpleNamespace(x=x, y=[side * self.width / 2 - self.y - math.tan(self.heading) * d for d in x]) for side in (-3, -1, 1, 3)]
    for line in ll:
      line.y = [y - m.CAMERA_OFFSET for y in line.y]   # the camera sits 4 cm right of the car's centre
    return ll

  def drive(self, seconds, alert=None, steer_kph=10.0):
    """(first warning, body over the line's inner edge), in seconds, None for never."""
    alert, warned, touched, gaps, ll = warm(alert or LowSpeedLaneAlert()), None, None, None, None
    for i in range(round(seconds * 100)):
      if i % 5 == 0:
        ll = self.model()
        gaps = line_gaps(ll, [0.9] * 4)
      on = alert.update(100.0 + i / 100, **frame(
        v_ego=self.v, a_ego=self.a, standstill=self.v == 0, lat_active=self.v * 3.6 >= steer_kph, gaps=gaps,
        ahead=lambda distances, ll=ll: gaps_ahead(ll, [self.std] * 4, distances, self.curvature)))
      warned = i / 100 if on and warned is None else warned
      touched = i / 100 if touched is None and abs(self.y) + 1.0 > self.width / 2 - 0.075 else touched
      self.heading -= self.curvature * self.v / 100
      self.y += math.sin(self.heading) * self.v / 100
      self.v = max(0.0, self.v + self.a / 100)
    return warned, touched


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('kph', [4, 6, 9])
@pytest.mark.parametrize('heading', [0.7, 1.5, 3.0])
def test_a_car_that_drifts_over_a_line_is_warned_before_it_gets_there(side, kph, heading):
  warned, touched = Drive(side * 0.1, side * heading, kph).drive(40)
  assert touched is not None and warned is not None and warned < touched


@pytest.mark.parametrize('side', [-1, 1])
def test_a_wheel_left_turned_is_warned_about_as_well(side):
  warned, touched = Drive(side * 0.1, 0.0, 6, angle=-side * 12).drive(20)
  assert warned is not None and warned < touched
  assert Drive(side * 0.38, 0.0, 6, angle=side * 12).drive(5)[0] is None   # turned away from the line next to it


@pytest.mark.parametrize('y', [-0.4, -0.37, 0.37, 0.4])
@pytest.mark.parametrize('heading', [-0.2, 0.0, 0.2])
@pytest.mark.parametrize('kph,a', [(13, -2.6), (13, -1.0), (13, -0.5), (3, 1.0), (3, 0.5), (0, 0.3)])
def test_a_car_beside_a_line_that_stops_or_pulls_away_is_not_warned(y, heading, kph, a):
  # user report 2026-12-26: it rang while stopping and on pulling away with no line coming closer
  assert Drive(y, heading, kph, a).drive(8)[0] is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('y,heading,kph,a,angle', [
  (0.375, 2.2, 9, 0.0, 36),        # over the line and back again with the wheel turned the other way
  (0.418, 0.60, 4, 0.0, 0),        # at a crawl, 7 mm beside it
  (0.400, 1.8, 6, -1.2, 0),        # 0.3 s before it is too slow for a warning (Codex review 6)
  (0.390, 3.0, 6, -1.45, 0),       # in the last metre before it stops
])
def test_a_touch_on_the_way_a_slow_one_and_one_while_stopping_are_warned_about(side, y, heading, kph, a, angle):
  # Codex review 2026-12-26 L1, L2
  warned, touched = Drive(side * y, side * heading, kph, a=a, angle=side * angle).drive(5)
  assert touched is not None and warned == at(0.31) and warned < touched


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('y,heading,kph', [(0.405, 0.45, 4), (0.410, 0.45, 4), (0.415, 0.35, 3.2), (0.365, 0.40, 4), (0.1, 0.35, 3.2), (0.395, 0.45, 9)])
def test_a_touch_at_a_small_angle_is_warned_about_after_a_longer_look(side, y, heading, kph):
  """As much as the lines waver by (Codex review 3, 7; 4, A2; 5)."""
  warned, touched = Drive(side * y, side * heading, kph).drive(80)
  assert touched is not None and m.UNSURE_S - 0.011 <= warned <= touched - 0.7 and touched - warned <= m.AHEAD_S


def wavering(drive, headings):
  """The model's lines turned by the next of headings (degrees) in every sample, or None: no line seen."""
  straight = drive.model

  def model():
    odd, heading = next(headings), drive.heading
    if odd is None:
      return [SimpleNamespace(x=[], y=[])] * 4
    drive.heading += math.radians(odd)
    lines, drive.heading = straight(), heading
    return lines
  drive.model = model
  return drive


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('odd', [-0.12, None])
def test_a_sample_that_looks_along_the_line_does_not_start_the_longer_look_over(side, odd):
  """Heading for the line by 0.40 degrees, 0.28 in one sample every 0.75 s, or the line not seen in it (Codex review 7)."""
  steady, touched = Drive(side * 0.365, side * 0.40, 9).drive(6)
  drive = wavering(Drive(side * 0.365, side * 0.40, 9), (odd and side * odd if i in (12, 24, 39, 54) else 0.0 for i in range(1000)))
  warned, touch = drive.drive(6)
  assert touch == touched and steady <= warned <= steady + 0.25 and touched - warned > 1.9


def test_the_way_to_a_line_is_seen_through_the_noise_of_the_model_but_noise_alone_does_not_ring():
  rng = np.random.default_rng(1226)
  for _ in range(12):
    warned, touched = wavering(Drive(0.365, 0.40, 9), iter(rng.normal(0, 0.1, 1000))).drive(4)
    assert warned is not None and warned < touched
    assert wavering(Drive(-0.39, 0.0, 5), iter(rng.normal(0, 0.3, 1000))).drive(6)[0] is None


@pytest.mark.parametrize('lapse,also,expected', [
  (2, {}, m.UNSURE_S + 0.2), (6, {}, m.UNSURE_S + 0.6), (10, {}, m.UNSURE_S + 1.0), (30, {}, m.UNSURE_S + 2.0),
  (1, {'steering_pressed': True}, 0.55 + m.HANDS_OFF_S + m.UNSURE_S), (1, {'lat_expected': False}, 0.55 + m.UNSURE_S),
  (1, {'standstill': True}, 0.55 + m.UNSURE_S)])
def test_a_lapse_counts_as_much_against_it_and_a_hand_on_the_wheel_starts_it_over(lapse, also, expected):
  """0.45 degrees over the line but for so many samples after 0.5 s."""
  alert, rang = warm(LowSpeedLaneAlert()), None
  for i in range(320):
    gone = 50 <= i < 50 + lapse * 5
    slope = math.radians(0.0 if gone else 0.45)
    if alert.update(100.0 + i / 100, **frame(gaps=(None, -0.04), ahead=lambda distances, slope=slope: (None, -0.04 - slope * distances),
                                             **(also if gone else {}))):
      rang = rang or i / 100
  assert rang == pytest.approx(expected, abs=0.03)


@pytest.mark.parametrize('y,heading,kph,a', [(0.36, 0.64, 9, -0.5), (0.36, 0.76, 13, -0.4)])
def test_it_looks_no_further_than_3_s_or_until_openpilot_steers_when_braking(y, heading, kph, a):
  # Codex review 2026-12-26 L3
  warned, touched = Drive(y, heading, kph, a).drive(5)
  assert touched is not None and (warned is None or touched - warned <= m.AHEAD_S)
  assert kph < 10 or warned >= (13 - 10) / 3.6 / 0.4   # openpilot steers until it is too slow for that again


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('frame', [60, 84, 94, 108, 132, 156, 220])
@pytest.mark.parametrize('nearer', [0.0, 0.0215])
def test_lines_that_waver_for_a_moment_while_it_pulls_away_do_not_ring(side, frame, nearer):
  """2 cm beside the line and along it, the model's line turned by 0.35 degrees for 8 frames, and nearer in all but the
  first of them (Codex review 4, A2; 5; 6)."""
  drive, frames = Drive(side * 0.405, 0.0, 0, 0.2), iter(range(1000))
  straight = drive.model

  def wavering():
    n, y = next(frames) - frame, drive.y
    drive.heading, drive.y = math.radians(side * 0.35) if 0 <= n < 8 else 0.0, y + (side * nearer if 1 <= n < 8 else 0.0)
    lines, drive.heading, drive.y = straight(), 0.0, y
    return lines
  drive.model = wavering
  assert drive.drive(15) == (None, None)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('kph,braking,at_the_latest', [(5, -0.27, 1.0), (4, 0.0, 1.0)])
def test_a_line_that_the_model_puts_too_near_at_first_does_not_hide_that_the_car_nears_it(side, kph, braking, at_the_latest):
  """3 cm too near for 0.5 s, and right 0.3 s later. It touches after 1.9 s (Codex review 8)."""
  drive = Drive(side * 0.408, side * 0.45, kph, braking)
  straight, frames = drive.model, iter(range(1000))

  def model():
    y = drive.y
    drive.y += side * 0.03 * min(1.0, max(0.0, (16 - next(frames)) / 6))
    lines, drive.y = straight(), y
    return lines
  drive.model = model
  warned, touched = drive.drive(4)
  assert touched == pytest.approx(1.93, abs=0.04) and warned is not None and warned <= at_the_latest


@pytest.mark.parametrize('side', [-1, 1])
def test_a_touch_after_openpilot_steers_again_is_not_warned_about(side):
  """Gently gaining speed: steering is back after 0.93 s, with its ramp after 1.93 s, the touch 2.23 s (Codex review 3, 8)."""
  assert Drive(side * 0.365, side * 0.55, 9.5, 0.15).drive(5)[0] is None


def test_how_far_it_goes_without_steering():
  a, steer = LowSpeedLaneAlert(), TRAVERSE_MIN
  assert a.reach(0.0, 2.0, 0.0, steer) == pytest.approx(6.0)
  assert a.reach(0.0, 2.0, -1.0, steer) == pytest.approx(2.0)           # stops after 2 s
  assert a.reach(0.0, 2.0, -0.5, steer) == pytest.approx(3.75)          # still rolling after 3 s
  assert a.reach(0.0, steer - 1.0, 1.0, steer) == pytest.approx((steer - 1.0) * 2 + 2.0)   # steers after 1 s and the ramp
  a.lat_on_at = -0.4
  assert a.reach(0.0, steer + 0.5, 0.0, steer) == pytest.approx((steer + 0.5) * 0.6)
  assert a.reach(0.0, steer + 0.5, -1.0, steer) == pytest.approx((steer + 0.5) * 3 - 4.5)  # too slow again before the ramp is over


@pytest.mark.parametrize('x,y', [([], [1.5] * 3), ([0.0], [1.5] * 3), ([], []), ([0.0], [1.5])])
def test_a_line_without_usable_points_is_left_out(x, y):
  # Codex review 2026-12-26 L4: an exception here would end selfdrived's frame
  good = SimpleNamespace(x=[0.0, 10.0], y=[-1.2, -1.2])
  left, right = gaps_ahead([good, good, SimpleNamespace(x=x, y=y), good], [0.1] * 4, np.array([1.0, 2.0]), 0.0)
  assert right is None and left == pytest.approx([1.2 - 1.15 - m.CAMERA_OFFSET] * 2)
  assert gaps_ahead([good] * 4, [0.1, float('nan'), 0.1, 0.1], np.array([1.0]), 0.0)[0] is None
  assert wheel_curvature(SimpleNamespace(steerRatio=0.0, wheelbase=3.0), SimpleNamespace(steeringAngleDeg=9.0), Drive.sm(0.0)) == 0.0


def test_the_stop_of_12_25_that_rang():
  """00000353 segment 67: 13 to 3 km/h at -2.6 m/s2 left in the lane, the line 1.05-1.10 m away and no closer ahead."""
  x = [0, 3, 12, 27, 48]
  for kph, left in ((11.5, (-1.07, -1.08, -1.09, -1.09, -1.10)), (9.5, (-1.06, -1.06, -1.08, -1.11, -1.20)),
                    (7.4, (-1.08, -1.08, -1.11, -1.17, -1.28)), (5.6, (-1.09, -1.09, -1.11, -1.19, -1.36))):
    ll = [SimpleNamespace(x=x, y=left)] * 2 + [SimpleNamespace(x=x, y=[1.78] * 5)] * 2
    a = warm(LowSpeedLaneAlert())
    curvature = wheel_curvature(TRAVERSE, SimpleNamespace(steeringAngleDeg=-2.0), Drive.sm(0.0))
    assert line_gaps(ll, [0.8] * 4)[0] < 0
    assert run(a, 100.0, 101.0, v_ego=kph / 3.6, a_ego=-2.6, gaps=line_gaps(ll, [0.8] * 4),
               ahead=lambda distances, ll=ll, k=curvature: gaps_ahead(ll, [0.12] * 4, distances, k)) == []


def test_a_line_the_model_is_not_sure_of_does_not_count():
  assert Drive(0.1, 1.5, 6, std=0.31).drive(20)[0] is None
  assert gaps_ahead([], [], np.array([3.0]), 0.0) == (None, None)


def test_wheel_curvature_is_left_positive_and_without_the_learned_offset():
  cs = SimpleNamespace(steeringAngleDeg=10.0)
  assert wheel_curvature(TRAVERSE, cs, Drive.sm(0.0)) == pytest.approx(math.radians(10) / (17.9 * 3.07))
  assert wheel_curvature(TRAVERSE, cs, Drive.sm(10.0)) == 0.0
  assert wheel_curvature(TRAVERSE, cs, Drive.sm(10.0, valid=False)) > 0.0


def test_event_is_a_permanent_take_the_wheel_warning_with_sound():
  assert set(EVENTS[EventName.lowSpeedLaneDeparture]) == {ET.PERMANENT}
  alert = EVENTS[EventName.lowSpeedLaneDeparture][ET.PERMANENT]
  assert alert.audible_alert == AudibleAlert.warningSoft and alert.visual_alert == VisualAlert.steerRequired
  assert alert.priority == Priority.MID > EVENTS[EventName.belowSteerSpeed][ET.WARNING](
    car.CarParams(minSteerSpeed=TRAVERSE_MIN), car.CarState(), None, True, 0, None).priority
  assert alert.alert_text_1 == "핸들을 잡으세요"


def test_selfdrived_feeds_it_from_carcontrol_and_the_model():
  from pathlib import Path
  src = Path(m.__file__).with_name('selfdrived.py').read_text()
  block = src[src.index('self.low_speed_lane.update('):src.index('self.events.add(EventName.lowSpeedLaneDeparture)')]
  for part in ("(self.active or CS.alwaysLateral) and CS.latEnabled", "self.sm['carControl'].latActive",
               "self.CP.minSteerSpeed", "CS.steeringPressed", "line_gaps(md.laneLines, md.laneLineProbs)",
               "self.sm.valid['modelV2'] and self.sm.alive['modelV2']", "model_age=now - self.sm.logMonoTime['modelV2']",
               "a_ego=float(CS.aEgo)", "gaps_ahead(md.laneLines, md.laneLineStds, distances, wheel_curvature(self.CP, CS, self.sm))"):
    assert part in block, part
