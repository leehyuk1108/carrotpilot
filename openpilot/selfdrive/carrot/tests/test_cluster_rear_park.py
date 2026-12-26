"""The rear parking sensors on the HUD while reversing: b1_remote writes what the board hears, cluster_rear_park reads it."""
import asyncio
import math
import os
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))

import cluster_live
import cluster_reverse as RV
from cluster_live import OpenpilotLiveSource
from cluster_models import HudRearPark, SimulatorInput
from cluster_rear_park import REAR_PARK_MAX_AGE_S, REAR_PARK_PATH, REAR_PARK_READ_S, RearParkReader, decode_rear_park
from cluster_simulator import ClusterSimulator
from openpilot.selfdrive.carrot import b1_remote as b1

WRITES = b1.REAR   # the real path: conftest.py moves it aside during a test
OFF, NOTHING, NEAR = "0fff0000", "1fff0000", "101c2100"   # 2026-12-23 12:40, reversing: before R, in R, 28 cm


def frame(data, ms, ident=0x103A80BB):
  return NS(address=ident, data=bytes.fromhex(data), extended=True, remote=False, seq=0, board_ms=ms)


OTHER = frame("0000", 0, 0x1072C0B9)


class Clock:
  mono = 50.0

  def __call__(self):
    return self.mono


@pytest.fixture
def link(tmp_path):
  c = Clock()
  path = str(tmp_path / "b1-rear.json")
  writer, reader = b1.RearPark(path, c), RearParkReader(path, c)

  def step(frames, snapshot=False, after=0.1):
    c.mono += after
    writer.take(frames, snapshot)
    if os.path.exists(path):
      st = os.stat(path)
      os.utime(path, ns=(st.st_atime_ns, int(c.mono * 1e9)))   # a new mtime even within one tick
    return reader.read()
  return NS(clock=c, writer=writer, reader=reader, step=step)


def test_both_sides_use_the_same_file():
  assert REAR_PARK_PATH == WRITES


@pytest.mark.parametrize("data, want", [
  ("109c4000", HudRearPark(1.56, (0, 4, 0, 0))), ("10633004", HudRearPark(0.99, (0, 3, 4, 0))),
  (NEAR, HudRearPark(0.28, (1, 2, 0, 0))), (NOTHING, HudRearPark(None, (0, 0, 0, 0))), (OFF, None), ("10", None), ("", None)])
def test_the_values_of_the_drive(data, want):
  assert decode_rear_park(bytes.fromhex(data)) == want


def test_a_still_distance_stays_only_while_the_board_keeps_talking(link):
  assert link.step([frame(NEAR, 1000)]).distance_m == 0.28
  for _ in range(40):
    assert link.step([OTHER]).distance_m == 0.28   # the sensors only send changes
  link.clock.mono += REAR_PARK_MAX_AGE_S + 0.4
  assert link.reader.read() is None                # board gone: no frozen number


def test_what_the_board_remembered_fills_in_but_never_goes_back(link):
  assert link.step([frame(NOTHING, 900)], snapshot=True) == HudRearPark(None, (0, 0, 0, 0))
  assert link.step([frame("109c4000", 5000)]).distance_m == 1.56
  assert link.step([frame(NOTHING, 5050)], snapshot=True).distance_m == 1.56   # read before the live one arrived
  assert link.step([frame(NEAR, 7000)], snapshot=True).distance_m == 0.28      # a frame lost on the way


def test_a_new_link_starts_empty(link):
  link.step([frame(NEAR, 9000)])
  link.writer.clear()
  assert link.step([OTHER]) is None
  assert link.step([frame(NOTHING, 40)], snapshot=True).distance_m is None     # the board started again: its clock too


def test_broken_file_is_no_reading(tmp_path):
  p = tmp_path / "f"
  c = Clock()
  r = RearParkReader(str(p), c)
  for text in ("", "[]", "{}", '{"mono": 50, "data": "zz"}', '{"mono": null, "data": "101c2100"}'):
    p.write_text(text)
    c.mono += REAR_PARK_READ_S
    r.mtime_ns = None
    assert r.read() is None


# --- b1_remote: the live stream only in R ---------------------------------------------------------------------------
class Board:
  state = "connected"

  def __init__(self):
    self.sent = []

  async def send(self, op, body=b""):
    self.sent.append((op, body[0] if body else None))


def remote(tmp_path, phone=True):
  r = b1.Remote(lambda s: None, NS(post=lambda *a: 200), lambda: None, tmp_path, phone=lambda: phone)
  r.attach(Board())
  r.status(NS(uptime=100, rate=100))
  r.set_onroad(True)
  return r


async def watch(r, turns):
  n = [0]

  async def sleep(s):
    n[0] += 1
    if n[0] > turns:
      raise asyncio.CancelledError
  r.sleep = sleep
  with pytest.raises(asyncio.CancelledError):
    await r.watch()


@pytest.mark.parametrize("phone", [True, False])
def test_the_stream_runs_in_reverse_and_stops_after(tmp_path, monkeypatch, phone):
  monkeypatch.setattr(b1, "lamps_state", lambda: None)
  r = remote(tmp_path, phone)

  async def drive():
    await watch(r, 2)
    r.board.sent.clear()
    for _ in range(5):
      await r.follow_reverse(True)
    await watch(r, 3)
    streams = [b for op, b in r.board.sent if op == b1.STREAM]
    assert streams == [1] and r.streaming is True
    r.frames([frame(NEAR, 1000)], False)
    assert os.path.exists(r.rear.path)
    await r.follow_reverse(False)
    assert not os.path.exists(r.rear.path)
    await watch(r, 2)
    assert [b for op, b in r.board.sent if op == b1.STREAM] == [1, 0]
  asyncio.run(drive())


def test_the_log_tells_which_zones_the_car_sent(tmp_path):
  r, said = remote(tmp_path), []
  r.log = said.append

  async def drive():
    await r.follow_reverse(True)
    r.frames([frame(d, 1000 + 100 * i) for i, d in enumerate(("1fff0000", "10c00004", "109c4004", "10633003", "1fff0000"))], False)
    await r.follow_reverse(False)
    assert said == ["b1_remote: 후방 센서 2번=2회·단계3 3번=3회·단계3"]
    await r.follow_reverse(True)
    r.frames([frame(NOTHING, 9000)], False)
    await r.follow_reverse(False)
    assert len(said) == 1, "nothing near, nothing to tell"
  asyncio.run(drive())


def test_a_lost_link_drops_the_distance_and_asks_again(tmp_path):
  r = remote(tmp_path)

  async def drive():
    await r.follow_reverse(True)
    r.frames([frame(NEAR, 1000)], False)
    r.lost()
    assert not os.path.exists(r.rear.path)
    r.frames([OTHER], False)
    assert not os.path.exists(r.rear.path)
    await r.follow_reverse(True)
    assert r.board.sent == [(b1.STREAM, 1), (b1.STREAM, 1)]
  asyncio.run(drive())


def test_nothing_is_written_out_of_reverse(tmp_path):
  r = remote(tmp_path)
  r.frames([frame(NEAR, 1000)], False)
  assert not os.path.exists(r.rear.path)


# --- the HUD ---------------------------------------------------------------------------------------------------------
def state(**changes):
  from dataclasses import replace
  return replace(ClusterSimulator().update(SimulatorInput(), 0.05), **changes)


@pytest.mark.parametrize("brand", ["gm", "", "hyundai"])   # "": not known yet, as on 2026-12-23 18:36
@pytest.mark.parametrize("gear, shown", [("reverse", True), ("park", False), ("drive", False)])
def test_what_the_board_hears_is_shown_in_reverse_whatever_the_brand(brand, gear, shown):
  rear = HudRearPark(0.28, (1, 2, 0, 0))
  source = object.__new__(OpenpilotLiveSource)
  source.parser, source.sm = NS(car_brand=brand), {"carState": NS(gearShifter=gear, doorOpen=True, parkingBrake=True)}
  source.__dict__["_rear_park_reader"] = NS(read=lambda: rear)
  got = source._with_reversing(state())
  assert (got.rear_park is rear) is shown
  assert got.door_open is got.parking_brake is (gear == "reverse"), "on any car, but only in R"
  assert source._with_reversing(state(rear_park=rear)).rear_park is (rear if shown else None)


def test_no_board_no_sensors(tmp_path):
  source = object.__new__(OpenpilotLiveSource)
  source.parser, source.sm = NS(car_brand="gm"), {"carState": NS(gearShifter="reverse", doorOpen=False, parkingBrake=False)}
  source.__dict__["_rear_park_reader"] = RearParkReader(str(tmp_path / "none.json"))
  assert source._with_reversing(state()).rear_park is None


class LateCar:
  """A HUD that was up before the car was started and busy while card sent its one carParams (2026-12-23 18:36)."""

  def __init__(self, monkeypatch):
    self.now, self.reads, self.saved = 100.0, [], None
    monkeypatch.setattr(cluster_live.time, "monotonic", lambda: self.now)
    source = self.source = object.__new__(OpenpilotLiveSource)
    source.params = NS(get=self.get)
    source.messaging = NS(log_from_bytes=lambda data, _kind: NS(brand="gm", carFingerprint="CHEVROLET_TRAVERSE", maxLateralAccel=2.0))
    source.parser = cluster_live.live_route_parser()
    source._next_car_params_read_t, source._energy_gauge_label, source._max_lateral_accel = 0.0, "fuel", 3.0

  def get(self, key):
    self.reads.append((self.now, key))
    return self.saved if key == "CarParams" else None

  def pass_time(self, seconds):
    for _ in range(round(seconds * 20)):
      self.now += 0.05
      self.source._recover_car_params()
    return self.source.parser.car_brand


def test_the_car_is_known_when_the_hud_was_up_before_it(monkeypatch):
  car = LateCar(monkeypatch)
  assert car.pass_time(1.0) == "", "card has not written the car yet"
  assert len({at for at, _key in car.reads}) <= 3, "not read on every frame"
  car.saved = b"car"
  assert car.pass_time(0.6) == "gm"
  assert car.source._max_lateral_accel == 2.0
  before = len(car.reads)
  car.pass_time(5.0)
  assert len(car.reads) == before, "known, never read again"


def test_update_recovers_the_car_before_it_builds_the_frame(monkeypatch):
  car, order = LateCar(monkeypatch), []
  source = car.source
  source.services, source.timeout_ms, source.profile_enabled, source.frames = [], 0, False, 0
  source.sm = NS(update=lambda _ms: None, alive={"carState": True}, updated={})
  source._update_current_speed = lambda: None
  source._recover_car_params = lambda: order.append("car")

  def camera():
    order.append("frame")
    raise StopIteration
  source._read_gm_camera_objects = camera
  with pytest.raises(StopIteration):
    source.update()
  assert order == ["car", "frame"]


REAR = HudRearPark(0.5, (3, 2, 0, 0))


def run(anim, seconds, at=0.0, **changes):
  now = state(gear_text="R", **changes) if changes.get("gear_text") is None else state(**changes)
  for i in range(round(seconds / 0.05) + 1):
    view = anim.update(now, at + i * 0.05)
  return view


def test_the_screen_follows_the_gear_and_swaps_without_both_at_full():
  anim = RV.ReverseAnimator()
  v = run(anim, 1.0, gear_text="D")
  assert (v.progress, v.driving, v.alpha) == (0.0, 1.0, 0.0)
  seen = [anim.update(state(gear_text="R"), 1.0 + i * 0.05) for i in range(1, 16)]
  assert (seen[-1].progress, seen[-1].driving, seen[-1].alpha) == (1.0, 0.0, 1.0)
  assert all(v.driving + v.alpha <= 1.0 for v in seen), "never one over the other at strength"
  assert run(anim, 1.0, at=2.0, gear_text="D").progress == 0.0
  assert RV.reversing(state(gear_text="D", rear_park=REAR)), "a reading only comes in R, before the gear's letter"


def test_passing_through_r_changes_nothing():
  anim = RV.ReverseAnimator()
  run(anim, 0.5, gear_text="P")
  assert run(anim, 0.15, at=0.55, gear_text="R").progress == 0.0 == run(anim, 0.5, at=0.75, gear_text="D").progress


def test_a_late_frame_does_not_count_as_time_in_r():
  anim = RV.ReverseAnimator()
  run(anim, 0.5, gear_text="P")
  assert anim.update(state(gear_text="R"), 1.5).progress == 0.0
  assert anim.update(state(gear_text="R"), 1.7).progress == 0.0 < anim.update(state(gear_text="R"), 1.8).progress


def test_a_late_frame_changes_the_screen_only_by_the_time_after_the_wait():
  anim = RV.ReverseAnimator()
  run(anim, 0.5, gear_text="P")
  anim.update(state(gear_text="R"), 1.0)
  anim.update(state(gear_text="R"), 1.05)
  late = anim.update(state(gear_text="R"), 1.0 + RV.REVERSE_AFTER_S + 0.04).progress
  assert late == pytest.approx(0.04 / RV.REVERSE_S)


@pytest.mark.parametrize("text, slot", [("R", "R"), ("P", "P"), ("N", "N"), ("D", "D"), ("L", "D"), ("M3", "D"), ("1", "D"), ("U", ""), (None, "")])
def test_the_gear_shown_is_the_cars(text, slot):
  assert RV.gear_slot(state(gear_text=text)) == slot


def test_the_line_fades_in_and_out_and_keeps_the_last_reading_meanwhile():
  anim = RV.ReverseAnimator()
  assert run(anim, 0.0).rear is None
  v = run(anim, 0.6, at=0.05, rear_park=REAR)
  assert v.rear is REAR and v.rear_alpha == 1.0 and v.zones == RV.zone_reach(REAR)
  v = anim.update(state(gear_text="R"), 0.75)
  assert v.rear is REAR and 0.0 < v.rear_alpha < 1.0
  v = anim.update(state(gear_text="R"), 1.0)
  assert v.rear is None and v.rear_alpha == 0.0


def test_the_line_slides_to_a_new_reading():
  anim = RV.ReverseAnimator()
  start = run(anim, 1.0, rear_park=HudRearPark(1.5, (4, 4, 4, 4))).zones
  near = HudRearPark(0.2, (1, 1, 1, 1))
  mid = anim.update(state(gear_text="R", rear_park=near), 1.05).zones
  assert all(n < m < s for n, m, s in zip(RV.zone_reach(near), mid, start, strict=True))
  assert run(anim, 1.0, at=1.1, rear_park=near).zones == RV.zone_reach(near), "and arrives"


def test_zones_1_and_2_bend_the_right_and_the_centre():
  # 2026-12-23 13:03 the car sent this while its own cluster showed the centre and the right
  rear = decode_rear_park(bytes.fromhex("101b1100"))
  zones = RV.zone_reach(rear)
  assert zones == (1.0, RV.reach(27.0), RV.reach(27.0))
  points, _normals, _away, colors = RV.sensor_line(zones)
  assert [p[0] for p in points] == sorted(p[0] for p in points), "left to right on the screen"
  quarter = len(points) // 6
  assert colors[quarter][:3] == (255, 255, 255) and colors[-quarter][:3] == RV.L3.DANGER[:3]
  gap = [math.hypot(x - RV.CAR_CX, y - RV.LINE_CY) for x, y in points]
  assert gap[-quarter] < gap[quarter] - 60.0


def side(points, colors, level_cm):
  """Where on the screen the line has the colour of this distance, against the car's middle."""
  xs = [x - RV.CAR_CX for (x, _y), c in zip(points, colors, strict=True) if c[:3] == RV.line_color(RV.reach(level_cm))[:3]]
  return min(xs), max(xs)


def test_zone_3_is_the_left_and_as_far_out_as_zone_1():
  # 2026-12-23 19:25 (zone 3 alone, 192 cm), 22:57 (zone 1 alone, 186 cm), 19:25 (all three, 42 cm), near ones made up
  def line(zones, cm):
    points, _normals, _away, colors = RV.sensor_line(RV.zone_reach(HudRearPark(cm / 100.0, zones)))
    return points, colors
  left, right, centre = side(*line((0, 0, 1, 0), 28), 28), side(*line((1, 0, 0, 0), 28), 28), side(*line((0, 1, 0, 0), 28), 28)
  assert left[1] < -20.0 and left[0] < -80.0, "beside the left corner, not next to the centre"
  assert right == pytest.approx((-left[1], -left[0])), "the right is its mirror"
  assert centre[0] < 0.0 < centre[1] and centre[0] == pytest.approx(-centre[1])
  wall = RV.zone_reach(decode_rear_park(bytes.fromhex("102a2202")))
  assert wall == (RV.reach(42.0),) * 3, "a wall: one even line, no empty end on the left"


def test_a_fourth_zone_counts_as_the_left():
  assert RV.zone_reach(HudRearPark(0.28, (0, 0, 0, 1))) == RV.zone_reach(HudRearPark(0.28, (0, 0, 1, 0)))
  assert RV.zone_reach(HudRearPark(0.28, (0, 0, 3, 1))) == (RV.reach(28.0), 1.0, 1.0)


@pytest.mark.parametrize("cm, level", [(28, 1), (45, 2), (80, 3)])
@pytest.mark.parametrize("zone", range(4))
def test_one_near_zone_alone_has_the_numbers_colour(zone, cm, level):
  rear = HudRearPark(cm / 100.0, tuple(level if i == zone else 0 for i in range(4)))
  colors = RV.sensor_line(RV.zone_reach(rear))[-1]
  assert (*RV.distance_color(rear)[:3], 255) in colors


def test_the_distance_is_drawn_for_the_nearest_zones_only():
  assert RV.zone_reach(HudRearPark(0.33, (2, 4, 2, 0))) == (RV.reach(33.0), RV.reach(130.0), RV.reach(33.0))
  assert RV.zone_reach(HudRearPark(0.33, (2, 4, 0, 0))) == (1.0, RV.reach(130.0), RV.reach(33.0))
  assert RV.zone_reach(HudRearPark(None, (0, 0, 0, 0))) == RV.zone_reach(None) == RV.CLEAR


@pytest.mark.parametrize("rear", [None, HudRearPark(1.77, (0, 4, 0, 0)), HudRearPark(0.19, (0, 1, 0, 1)),
                                  HudRearPark(0.0, (1, 1, 1, 1)), HudRearPark(0.2, (1, 0, 0, 1))])
def test_it_is_one_smooth_line_clear_of_the_car_and_the_number(rear):
  points, _normals, away, colors = RV.sensor_line(RV.zone_reach(rear))
  steps = [math.dist(a, b) for a, b in zip(points, points[1:], strict=False)]
  assert max(steps) < 20.0
  turns = [math.degrees(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0]))
           for a, b, c in zip(points, points[1:], points[2:], strict=False)]
  assert max(abs(t) for t in turns) < 23.0, "no corner"
  assert colors[0][3] == colors[-1][3] == 0, "open ends fade out"
  assert min(y for (x, y), c in zip(points, colors, strict=True) if abs(x - RV.CAR_CX) < 40.0) > RV.BUMPER_Y
  assert max(y for _x, y in points) + RV.LINE_W < RV.VALUE_CY - RV.VALUE_SIZE * 0.36
  assert all(math.isclose(math.hypot(*n), 1.0) for n in away)


def test_colours_go_from_white_to_red_and_match_the_number():
  assert RV.line_color(RV.reach(20.0)) == RV.L3.DANGER and RV.line_color(RV.reach(45.0)) == RV.L3.SHIFT_ORANGE
  assert RV.line_color(RV.reach(80.0)) == RV.L3.CAUTION_FILL and RV.line_color(1.0)[3] < 100, "faint with nothing there"
  for cm in (20, 45, 80, 130):
    assert RV.distance_color(HudRearPark(cm / 100.0))[:3] == RV.line_color(RV.reach(cm))[:3]
  assert RV.distance_color(HudRearPark(1.95)) == RV.L3.WHITE


def test_the_number():
  assert RV.distance_text(HudRearPark(1.56)) == ("156", "cm") and RV.distance_text(HudRearPark(0.28)) == ("28", "cm")
  assert RV.distance_text(HudRearPark(0.254), False) == ("10", "in") and RV.distance_text(HudRearPark()) is None


def test_the_rear_goes_where_the_wheel_points():
  for car in (RV.TRAVERSE, RV.CAR):
    left, right = RV.guide_lines(0.0, car)
    assert all(math.isclose(x, left[0][0]) for x, _y in left) and math.isclose(left[0][0] + right[0][0], 2 * RV.CAR_CX)
    assert math.isclose(left[0][1], RV.BUMPER_Y) and left[-1][1] > RV.BUMPER_Y + 100.0
    turned_left, turned_right = RV.guide_lines(400.0, car), RV.guide_lines(-400.0, car)
    assert turned_left[0][-1][0] < left[-1][0] - 20.0 and turned_right[1][-1][0] > right[-1][0] + 20.0
    for a, b in zip(turned_left[0], turned_right[1], strict=True):
      assert math.isclose(a[0] - RV.CAR_CX, RV.CAR_CX - b[0]) and math.isclose(a[1], b[1])


def test_the_path_is_the_circle_the_car_drives():
  car, scale = RV.TRAVERSE, RV.CAR_LEN / RV.TRAVERSE.length_m
  radius = car.wheelbase_m / math.tan(math.radians(400.0 / car.steer_ratio))
  centre = (RV.CAR_CX - radius * scale, RV.BUMPER_Y - car.rear_overhang_m * scale)
  for line in RV.guide_lines(400.0, car):
    away = [math.dist(p, centre) for p in line]
    assert max(away) - min(away) < 1e-6


def test_the_steering_readout():
  assert RV.steering_text(2.0) == ("핸들 똑바로", "") == RV.steering_text(-4.0)
  assert RV.steering_text(120.4) == ("왼쪽", "120°") and RV.steering_text(-430.0) == ("오른쪽", "430°")
  assert run(RV.ReverseAnimator(), 0.1, steering_angle_deg=float("nan")).steer_deg is None
  assert run(RV.ReverseAnimator(), 1.0, steering_angle_deg=9000.0).steer_deg == RV.STEER_MAX_DEG


def test_warnings_only_when_on_and_their_glyphs_are_ready():
  assert RV.warnings(state()) == []
  assert RV.warnings(state(door_open=True, parking_brake=True)) == ["문 열림", "주차 브레이크"]
  assert set(map(ord, "핸들 똑바로왼쪽오른쪽문 열림주차 브레이크°")) <= RV.CODEPOINTS


def test_the_car_in_the_picture():
  assert RV.top_car(state(ego_model="traverse")) is RV.TRAVERSE and RV.top_car(state(ego_model="generic")) is RV.CAR
  images = CARROT_DIR / "cluster" / "assets" / "images"
  assert all((images / name).is_file() for name in (RV.TRAVERSE.picture, RV.CAR.picture, "steeringwheel.png"))


@pytest.mark.parametrize("left, right", [(1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (0.0, 0.0)])
def test_a_blind_spot_is_lit_beside_the_car_on_its_own_side(left, right):
  pytest.importorskip("pyray")
  import cluster_reverse_draw as RD
  lit = []

  class Draw(RD.ReverseDrawMixin):
    def _l3_radial(self, cx, cy, rx, ry, stops, start, end, alpha, *_):
      if stops is RV.SIDE_STOPS:
        lit.append(cx + rx * math.cos(math.radians((start + end) / 2)) - RV.CAR_CX)

    def __getattr__(self, name):
      return lambda *a, **k: None

  Draw()._draw_reverse(state(), RV.ReverseView(1.0, zones=RV.CLEAR), NS(bsd_left=left, bsd_right=right))
  assert [x < 0 for x in lit] == [True] * int(left) + [False] * int(right) and all(abs(x) > 150.0 for x in lit)
