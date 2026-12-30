"""HUD layout 2 (ClusterHudDisplayMode 2): geometry, which vehicles are drawn, card contents and live inputs."""
import itertools
import math
import sys
import types
from dataclasses import replace
from pathlib import Path

import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))

import cluster_layout2 as L2
from cluster_models import (ClusterAlert, DetectedVehicle, HudRouteGuidance, HudVehicleInfo, LaneMarking, ModelPathPoint,
                            RadarPoint, SimulatorInput, TripReportState)
from cluster_simulator import ClusterSimulator


def base_state(**changes):
  return replace(ClusterSimulator().update(SimulatorInput(), 0.05), **changes)


def track(label, forward, lateral, speed_kph):
  return RadarPoint(label, forward, lateral, "liveTracks", absolute_speed_kph=speed_kph)


def straight(lateral, far=95.0):
  return tuple(ModelPathPoint(float(x), lateral) for x in range(0, int(far) + 1, 5))


def test_projection_matches_the_design_scene():
  x, y = L2.project(0.0, 0.0)
  assert x == pytest.approx(960.0)
  assert y == pytest.approx(L2.HORIZON_Y + L2.FOCAL * L2.CAMERA_HEIGHT_M / L2.Z_NEAR)
  near, far = L2.project(1.5, 10.0), L2.project(1.5, 60.0)
  assert near[1] > far[1] > L2.HORIZON_Y, "farther is higher on screen, never above the horizon"
  assert near[0] > far[0] > 960.0, "a right-positive lateral is right of centre and converges with distance"
  assert L2.side_fade(L2.SCENE_LEFT) == 0.0 == L2.side_fade(L2.SCENE_LEFT + L2.SCENE_WIDTH)
  assert L2.side_fade(960.0) == 1.0


def test_lead_box_lands_where_the_design_draws_it():
  # Traverse snapshot: lead 23.8 m, yRel -0.94 (right of centre).
  box = L2.car_box(0.94, L2.scene_depth(23.8))
  assert (box.center_x, box.ground_y) == pytest.approx((996.6, 226.0), abs=0.1)
  assert box.width == pytest.approx(L2.CAR_WIDTH_M * L2.FOCAL / L2.scene_depth(23.8) * L2.VEHICLE_SCALE)


def test_scene_draws_moving_tracks_and_the_lead_once():
  lead = DetectedVehicle("L1", 23.8, 0.94, source="radarState", primary=True, absolute_speed_kph=33.6, radar_track_id=39)
  state = base_state(
    speed_kph=21.7, detected_vehicles=(lead,),
    radar_points=(
      track("T39", 24.1, 0.95, 34.3),      # the lead's own track
      track("T26", 15.1, 3.98, 28.9),      # same direction, right lane
      track("T49", 49.8, -1.41, -41.3),    # oncoming
      track("T50", 30.0, -4.0, 3.0),       # stationary (|v| < 2 m/s)
      track("T60", 95.0, 0.0, 50.0),       # beyond the scene
    ),
  )
  cars = L2.scene_cars(state)
  assert [round(c.forward_m, 1) for c in cars] == [49.8, 23.8, 15.1], "far to near, stationary/out of range dropped"
  assert [c.lead for c in cars] == [False, True, False]
  assert [c.oncoming for c in cars] == [True, False, False]
  lead_car = cars[1]
  assert (lead_car.forward_m, lead_car.lateral_m) == (23.8, 0.94), "the lead keeps the lead's position"


def test_vision_only_lead_is_still_drawn_and_named_as_camera():
  lead = DetectedVehicle("L1", 40.0, 0.0, source="radarState", primary=True, absolute_speed_kph=50.0, radar_track_id=-1)
  state = base_state(detected_vehicles=(lead,), radar_points=())
  cars = L2.scene_cars(state)
  assert len(cars) == 1 and cars[0].lead
  assert not L2.lead_is_radar(lead)
  assert L2.lead_one(base_state(detected_vehicles=(replace(lead, label="L2"),))) is None


def test_blindspot_marks_only_close_side_cars():
  state = base_state(speed_kph=80.0, left_blindspot=True,
                     radar_points=(track("A", 5.0, -3.5, 82.0), track("B", 5.0, 3.5, 82.0), track("C", 20.0, -3.5, 82.0)))
  flags = sorted((c.forward_m, c.lateral_m, c.blindspot) for c in L2.scene_cars(state))
  assert flags == [(5.0, -3.5, True), (5.0, 3.5, False), (20.0, -3.5, False)], "left side, within 8 m only"


def test_road_lane_and_path_geometry():
  left, right = straight(-5.7), straight(6.4)
  surface = L2.road_surface(left, right, ())
  assert surface[0].forward_m == L2.ROAD_NEAR_M and surface[-1].forward_m == L2.SCENE_FAR_M
  assert all(s.left[0] < s.right[0] for s in surface)
  fallback = L2.road_surface((), (), ())
  assert fallback and all(s.right[0] - s.left[0] > 0 for s in fallback), "no road edges: a band around the path"
  near = L2.road_surface(straight(-9.0), straight(9.0), ())[0]
  assert near.left[0] < L2.SCENE_LEFT and near.right[0] > L2.SCENE_LEFT + L2.SCENE_WIDTH, "wider than the scene"
  row = [column[0] for column in L2.side_fade_columns([near])]
  assert [p[0] for p in row] == sorted(p[0] for p in row) and len({p[1] for p in row}) == 1
  assert max(L2.side_fade(p[0]) for p in row) > 0.999, "solid across the middle, not transparent"
  for a, b in itertools.pairwise(row):  # side_fade is straight between neighbours: the drawn colour is exact
    assert abs(L2.side_fade((a[0] + b[0]) / 2) - (L2.side_fade(a[0]) + L2.side_fade(b[0])) / 2) < 1e-9
  dashed = L2.lane_segments(straight(-1.5), "dashed")
  solid = L2.lane_segments(straight(-1.5), "solid")
  assert len(dashed) in (8, 9), "a 4 m dash every 12 m from the near plane to 92 m"
  assert len(solid) == 1 and solid[0].samples[0].forward_m == L2.ROAD_NEAR_M and solid[0].samples[-1].forward_m == L2.SCENE_FAR_M
  assert len(L2.road_edge_segments(straight(-5.7))) == 1 and L2.road_edge_segments(()) == []
  assert L2.lane_segments((), "solid") == []
  path = L2.path_ribbon(straight(0.0, 140.0))
  assert path[0].forward_m == pytest.approx(L2.PATH_NEAR_M) and path[-1].forward_m <= L2.PATH_FAR_M
  assert L2.path_alpha(L2.PATH_NEAR_M) == pytest.approx(0.55) and L2.path_alpha(L2.PATH_FAR_M) == pytest.approx(0.0)
  # the road and its lines stay solid well ahead and fade out only over the far end
  assert L2.road_alpha(L2.ROAD_NEAR_M) == 1.0 and L2.road_alpha(L2.FAR_FADE_FROM_M) == 1.0
  assert 0.0 < L2.road_alpha(70.0) < 1.0 and L2.road_alpha(L2.SCENE_FAR_M) == pytest.approx(0.0)
  assert L2.distance_fade(L2.FAR_FADE_FROM_M) == 1.0 and L2.distance_fade(L2.LINE_FADE_M) == pytest.approx(0.0)


@pytest.mark.parametrize("meters, metric, expected", [
  (1013, True, ("1.0", "km")), (350, True, ("350", "m")), (996, True, ("1.0", "km")), (994, True, ("990", "m")),
  (3218, False, ("2.0", "mi")), (100, False, ("330", "ft")),
])
def test_turn_distance_text(meters, metric, expected):
  assert L2.format_turn_distance(meters, metric) == expected


def test_turn_icons_and_labels_follow_carrot_turn_info():
  assert [L2.turn_icon(i) for i in (1, 2, 3, 4, 5, 7, 8, 0, -1)] == \
    ["left", "right", "left", "right", "straight", "uturn", "straight", "straight", "straight"]
  assert [L2.turn_label(i) for i in (1, 2, 7, 8, -1)] == ["좌회전", "우회전", "유턴", "도착", "직진"]


def test_tmap_turn_codes_pick_their_own_icon_and_words():
  # carrotMan sends the TMAP code with the coarse turn made from it: its own icon
  assert [L2.tbt_icon(code, info) for code, info in ((12, 1), (16, 1), (101, 4), (105, 3), (133, 5), (153, 6),
                                                     (14, 7), (201, 8), (124, 4))] == \
    [12, 16, 101, 105, 133, 153, 14, 201, 124]
  assert [L2.turn_label(info, code) for code, info in ((16, 1), (101, 4), (133, 5), (153, 6), (124, 4))] == \
    ["8시 방향 좌회전", "오른쪽 고속도로 입구", "회전교차로 3시 방향", "요금소", "고가도로 옆길"]
  # codes carrot does not turn into a coarse turn come with -1
  assert (L2.tbt_icon(18, -1), L2.turn_label(-1, 18)) == (18, "2시 방향 우회전")
  assert (L2.tbt_icon(187, -1), L2.turn_label(-1, 187)) == (187, "경유지 3")
  # a code that does not match the coarse turn sent with it came from elsewhere: the coarse turn decides
  assert (L2.tbt_icon(13, 1), L2.turn_label(1, 13)) == (12, "좌회전")
  assert [L2.tbt_icon(-1, info) for info in (1, 2, 3, 4, 5, 6, 7, 8, 0, -1)] == [12, 13, 17, 18, 142, 153, 14, 201, 51, 51]
  assert L2.tbt_icon(999, -1) == 51 and L2.turn_label(-1, 999) == "직진"
  assert set(L2.TBT_LABELS) <= L2.TBT_CODES


def test_the_turn_after_shows_like_the_navdy_then():
  g = HudRouteGuidance(420, 1, "국제여객터미널", turn_type=12, next_turn_type=13, next_gap_m=150)
  assert L2.next_turn(g) == (13, 150)
  assert L2.next_turn(replace(g, next_turn_type=133, next_gap_m=1200)) == (133, 1200)
  # nothing after it, only "keep straight on", a code without an icon, or no distance: no "then"
  for after in ((-1, 150), (51, 3200), (11, 300), (999, 150), (13, 0)):
    assert L2.next_turn(replace(g, next_turn_type=after[0], next_gap_m=after[1])) is None
  assert L2.next_turn(None) is None


def test_tmap_coarse_table_matches_carrot_serv():
  """TBT_COARSE is carrot_serv's turn_type_mapping (read from its source: it needs the comma's messaging)."""
  import re
  source = (CARROT_DIR / "carrot_serv.py").read_text()
  block = source[source.index("turn_type_mapping = {"):]
  block = block[:block.index("}")]
  serv = {int(code): int(info) for code, info in re.findall(r"(\d+): \([^)]*?, (-?\d+)\)", block)}
  assert serv and serv == L2.TBT_COARSE


def test_every_turn_icon_is_in_the_assets():
  from PIL import Image
  for theme in ("dark", "light"):
    for code in L2.TBT_CODES | set(L2.COARSE_ICONS.values()):
      image = Image.open(L2.TBT_DIR / theme / f"{code}.png")
      assert image.size == (160, 160) and image.mode == "RGBA", (theme, code)
      assert image.getchannel("A").getbbox() is not None, (theme, code)
    assert {int(p.stem) for p in (L2.TBT_DIR / theme).glob("*.png")} == L2.TBT_CODES
    # the turn after it: TMAP's small set
    for code in L2.TBT_CODES:
      image = Image.open(L2.TBT_NEXT_DIR / theme / f"{code}.png")
      assert image.size == (64, 64) and image.mode == "RGBA", ("next", theme, code)
      assert image.getchannel("A").getbbox() is not None, ("next", theme, code)
    assert {int(p.stem) for p in (L2.TBT_NEXT_DIR / theme).glob("*.png")} == L2.TBT_CODES
  # both sets sit bare on the card: the left turn's arrow is the palette's fg on nothing, light in the dark theme and
  # dark in the light one
  for (theme, pal), folder in itertools.product((("dark", L2.DARK), ("light", L2.LIGHT)), (L2.TBT_DIR, L2.TBT_NEXT_DIR)):
    image = Image.open(folder / theme / "12.png").convert("RGBA")
    solid = [px for y in range(image.height) for x in range(image.width) if (px := image.getpixel((x, y)))[3] == 255]
    assert solid and all(sum(abs(a - b) for a, b in zip(px[:3], pal.fg[:3], strict=True)) < 30 for px in solid), \
      (theme, folder.name)


def test_the_arrival_row_reads_arrival_with_the_time_left_then_distance():
  g = HudRouteGuidance(420, 1, "국제여객터미널", 19921, 1777, "navdy")
  arrival, distance = L2.route_strip_parts(g, True, now_epoch_s=0.0)
  assert arrival == [("도착", "label"), (L2.arrival_text(1777, 0.0), "value"), ("(30분)", "unit")]
  assert distance == [("19.9", "value"), ("km", "unit")]
  assert L2.route_strip_parts(g, False, 0.0)[1] == [("12.4", "value"), ("mi", "unit")]
  assert L2.route_strip_parts(replace(g, goal_time_s=3900), True, 0.0)[0][2] == ("(1시간 5분)", "unit")
  assert L2.route_strip_parts(replace(g, goal_distance_m=0, goal_time_s=0), True, 0.0) == \
    [[("도착", "label"), ("--", "value")], [("--", "value")]]


def test_the_road_pill_shows_the_road_then_the_destination_in_turn():
  cm = ns(routeRoadName=" 인천대교 고속도로 ", routeDestinationName="인천국제공항  제1여객터미널")
  assert L2.road_labels_from_carrot_man(cm) == (("", "인천대교 고속도로"), ("목적지", "인천국제공항 제1여객터미널"))
  assert L2.road_labels_from_carrot_man(replace_ns(cm, routeRoadName="")) == (("목적지", "인천국제공항 제1여객터미널"),)
  assert L2.road_labels_from_carrot_man(replace_ns(cm, routeDestinationName="")) == (("", "인천대교 고속도로"),)
  assert L2.road_labels_from_carrot_man(ns()) == () and L2.road_labels_from_carrot_man(None) == ()
  # each name for ROAD_LABEL_PERIOD_S, fading out and back in around the switch; one name stays put
  period, fade = L2.ROAD_LABEL_PERIOD_S, L2.ROAD_LABEL_FADE_S
  assert L2.road_label_at(2, period * 0.5) == (0, 1.0)
  assert L2.road_label_at(2, period * 1.5) == (1, 1.0)
  assert L2.road_label_at(2, period * 2.5) == (0, 1.0)
  index, alpha = L2.road_label_at(2, period - fade / 2)
  assert index == 0 and alpha == pytest.approx(0.5)
  assert L2.road_label_at(1, period - 0.01) == (0, 1.0)
  assert L2.road_label_at(0, 3.0) == (-1, 0.0)


def test_the_traffic_bar_puts_the_car_where_the_remaining_distance_says():
  g = HudRouteGuidance(420, 1, "국제여객터미널", 19921, 1777, "navdy", traffic_total_m=25000,
                       traffic=((6000, "G"), (9000, "O"), (25000, "R")))
  passed, sections = L2.traffic_bar(g)
  assert passed == pytest.approx((25000 - 19921) / 25000)
  assert sections == [(0.0, 0.24, "G"), (0.24, 0.36, "O"), (0.36, 1.0, "R")]
  # a bar of the rest of the route only: the car at its start; no remaining distance known: the start too
  assert L2.traffic_bar(replace(g, traffic_total_m=19921, traffic=((19921, "G"),)))[0] == 0.0
  assert L2.traffic_bar(replace(g, goal_distance_m=0))[0] == 0.0
  assert L2.traffic_bar(replace(g, goal_distance_m=40000))[0] == 0.0
  assert L2.traffic_bar(replace(g, traffic_total_m=0)) is None and L2.traffic_bar(replace(g, traffic=())) is None


def test_a_stretch_without_traffic_information_does_not_take_the_bar_away():
  g = HudRouteGuidance(420, 1, "국제여객터미널", 1000, 1777, "navdy", traffic_total_m=1000,
                       traffic=((200, "U"), (600, "R"), (1000, "U")))
  assert L2.traffic_bar(g) == (0.0, [(0.0, 0.2, "U"), (0.2, 0.6, "R"), (0.6, 1.0, "U")])
  # nothing known at all: no bar, rather than a grey one
  assert L2.traffic_bar(replace(g, traffic=((1000, "U"),))) is None
  # grey on both backgrounds, unlike free, slow and jammed, and to be told from the bar's own background
  for pal in (L2.DARK, L2.LIGHT):
    assert len({pal.traffic_free, pal.traffic_slow, pal.traffic_jam, pal.traffic_unknown, pal.line}) == 5
    assert pal.traffic_unknown[3] >= 2 * pal.line[3]


def test_times_round_like_the_car_and_use_the_cluster_clock_form():
  assert L2.display_speed(60.5, True) == 61 and L2.display_speed(100.0, False) == 62
  assert L2.remaining_minutes_text(1777) == "30분" and L2.remaining_minutes_text(3900) == "1시간 5분"
  # 2026-11-21 09:03:51 KST plus 1777 s -> 9:33; 13:09 KST shows as 1:09 like kst_clock_text_12h.
  assert L2.arrival_text(1777, 1795219431.9) == "9:33"
  assert L2.kst_clock_12h(1795925391.6) == "1:09"


def test_status_chip():
  assert L2.status_chip(base_state(cruise_display_state="engaged", lfa_active=True)) == ("자동 조향 · 차간 유지", True)
  assert L2.status_chip(base_state(cruise_display_state="paused", lfa_active=True)) == ("자동 조향", True)
  assert L2.status_chip(base_state(cruise_display_state="engaged", lfa_active=False)) == ("차간 유지", True)
  assert L2.status_chip(base_state(cruise_display_state="off", lfa_active=False)) == ("수동 운전", False)


def test_trip_card_numbers():
  trip = TripReportState(duration_s=228.0, moving_time_s=227.9, distance_m=3420.6, average_speed_kph=54.0,
                         max_speed_kph=67.3, auto_ratio_percent=29.47, hard_accel_count=0, hard_brake_count=1)
  assert L2.trip_headline(trip) == [("주행 거리", "3.4", "km"), ("주행 시간", "3", "분"), ("평균 속도", "54", "km/h")]
  assert L2.trip_headline(replace(trip, duration_s=3900.0))[1] == ("주행 시간", "1:05", "")
  assert L2.trip_headline(None)[0] == ("주행 거리", "--", "km")
  assert L2.trip_auto_ratio(trip) == pytest.approx(29.47) and L2.trip_auto_ratio(TripReportState()) is None
  assert L2.trip_extras(trip) == [("최고 속도", "67", "km/h", None), ("급가속", "0", "회", None), ("급제동", "1", "회", None)]


def test_vehicle_readings_show_only_what_the_car_reports_with_gauges():
  # battery and the engine readings first; fuel (also in the status line) and oil life after them
  traverse = HudVehicleInfo(outside_temp_c=4.5, fuel_percent=34.5, oil_life_percent=84.7, battery_voltage=13.9)
  rows = L2.vehicle_readings(traverse)
  assert [(k, v, u) for k, v, u, _g in rows] == [("배터리", "13.9", "V"), ("연료", "35", "%"), ("오일 수명", "85", "%")]
  assert rows[1][3] == pytest.approx(0.345) and 0.0 < rows[0][3] < 1.0
  # a Traverse now reporting its coolant, intake air and generator load too fills the card with those
  full = replace(traverse, coolant_temp_c=82.0, intake_temp_c=23.0, generator_load_percent=52.0)
  assert [k for k, _v, _u, _g in L2.vehicle_readings(full)] == ["배터리", "냉각수", "흡기", "발전기"]
  assert L2.vehicle_readings(None) == [] and L2.vehicle_readings(HudVehicleInfo(outside_temp_c=5.0)) == []


def test_malibu_readings_fill_four_columns():
  malibu = HudVehicleInfo(battery_voltage=13.625, coolant_temp_c=95.0, intake_temp_c=21.0, generator_load_percent=63.0)
  rows = L2.vehicle_readings(malibu)
  assert [(k, v, u) for k, v, u, _g in rows] == [("배터리", "13.6", "V"), ("냉각수", "95", "°C"), ("흡기", "21", "°C"),
                                                ("발전기", "63", "%")]
  assert rows[1][3] is None and rows[2][3] is None and rows[3][3] == pytest.approx(0.63)



# --- ClusterHudVehicleSlot1..4 ---------------------------------------------------------------------------------------
import cluster_config as CFG

MALIBU = HudVehicleInfo(outside_temp_c=4.5, battery_voltage=13.625, coolant_temp_c=95.0, intake_temp_c=21.0,
                        generator_load_percent=63.0, engine_rpm=1400.0)
TRAVERSE = HudVehicleInfo(outside_temp_c=4.5, fuel_percent=34.5, oil_life_percent=84.7, battery_voltage=13.9)
TRIP = TripReportState(max_speed_kph=67.4, hard_accel_count=2, hard_brake_count=1)


def cells(info, slots, trip=TRIP):
  title, rows = L2.vehicle_card_cells(info, trip, slots)
  return title, [(k, v, u) for k, v, u, _g in rows]


def test_all_auto_slots_keep_the_card_as_the_car_reports_it():
  for info in (MALIBU, TRAVERSE, HudVehicleInfo(), None):
    readings = L2.vehicle_readings(info)
    title, rows = L2.vehicle_card_cells(info, TRIP, CFG.VEHICLE_SLOTS_AUTO)
    assert (title, rows) == (("차량", readings) if readings else ("이번 주행 기록", L2.trip_extras(TRIP)))
  assert L2.vehicle_card_cells(None, None, (0, 0, 0, 0)) == ("이번 주행 기록", [])


def test_picked_slots_show_their_value_in_order():
  S = CFG
  assert cells(MALIBU, (S.VEHICLE_SLOT_RPM, S.VEHICLE_SLOT_OUTSIDE, S.VEHICLE_SLOT_COOLANT, S.VEHICLE_SLOT_TOP_SPEED)) == \
    ("차량", [("엔진 회전", "1,400", "rpm"), ("바깥", "5", "°C"), ("냉각수", "95", "°C"), ("최고 속도", "67", "km/h")])
  assert cells(TRAVERSE, (S.VEHICLE_SLOT_HARD_ACCEL, S.VEHICLE_SLOT_HARD_BRAKE, S.VEHICLE_SLOT_EMPTY, S.VEHICLE_SLOT_EMPTY)) \
    == ("이번 주행 기록", [("급가속", "2", "회"), ("급제동", "1", "회")])


def test_a_value_the_car_does_not_send_shows_dashes_with_no_gauge():
  title, rows = L2.vehicle_card_cells(TRAVERSE, TRIP, (CFG.VEHICLE_SLOT_COOLANT, CFG.VEHICLE_SLOT_GENERATOR, 1, 1))
  assert title == "차량" and rows == [("냉각수", "--", "°C", None), ("발전기", "--", "%", None)]
  _title, rows = L2.vehicle_card_cells(MALIBU, None, (CFG.VEHICLE_SLOT_TOP_SPEED, 1, 1, 1))
  assert rows == [("최고 속도", "--", "km/h", None)], "no drive yet"


def test_auto_cells_fill_with_reported_values_no_other_cell_picked():
  S = CFG
  # the Malibu reports battery, coolant, intake, generator and rpm: Auto skips the picked coolant and battery
  assert cells(MALIBU, (S.VEHICLE_SLOT_COOLANT, S.VEHICLE_SLOT_AUTO, S.VEHICLE_SLOT_BATTERY, S.VEHICLE_SLOT_AUTO)) == \
    ("차량", [("냉각수", "95", "°C"), ("흡기", "21", "°C"), ("배터리", "13.6", "V"), ("발전기", "63", "%")])
  # nothing left to fill: the Auto cell is left out instead of showing dashes
  assert cells(TRAVERSE, (S.VEHICLE_SLOT_AUTO,) * 3 + (S.VEHICLE_SLOT_OUTSIDE,)) == \
    ("차량", [("배터리", "13.9", "V"), ("연료", "35", "%"), ("오일 수명", "85", "%"), ("바깥", "5", "°C")])
  assert cells(HudVehicleInfo(), (S.VEHICLE_SLOT_AUTO, S.VEHICLE_SLOT_TOP_SPEED, S.VEHICLE_SLOT_AUTO, 1)) == \
    ("이번 주행 기록", [("최고 속도", "67", "km/h")])


def test_gauges_stay_on_their_readings():
  _title, rows = L2.vehicle_card_cells(MALIBU, TRIP, (CFG.VEHICLE_SLOT_GENERATOR, CFG.VEHICLE_SLOT_BATTERY, 1, 1))
  assert rows[0][3] == pytest.approx(0.63) and 0.0 < rows[1][3] < 1.0
  high = HudVehicleInfo(battery_voltage=16.0)
  assert L2.vehicle_card_cells(high, None, (CFG.VEHICLE_SLOT_BATTERY, 1, 1, 1))[1][0][3] == 1.0, "clamped"


@pytest.mark.parametrize("slots, expected", [
  ((), (0, 0, 0, 0)), (None, (0, 0, 0, 0)), ((3,), (3, 0, 0, 0)), ((1, 2, 3, 4, 5), (1, 2, 3, 4)),
  ((b"9", "12", " 5 ", 13), (9, 12, 5, 0)), ((-1, None, "x", True), (0, 0, 0, 0)),
])
def test_slot_values_are_normalised_to_four_known_items(slots, expected):
  assert L2.normalize_vehicle_slots(slots) == expected
  assert L2.vehicle_card_cells(MALIBU, TRIP, slots) == L2.vehicle_card_cells(MALIBU, TRIP, expected)


def test_every_slot_item_has_a_cell():
  for item in range(CFG.VEHICLE_SLOT_BATTERY, CFG.VEHICLE_SLOT_MAX + 1):
    _title, rows = L2.vehicle_card_cells(HudVehicleInfo(), TRIP, (item, 1, 1, 1))
    assert len(rows) == 1 and rows[0][0], item

def test_turn_progress_fills_as_the_maneuver_gets_closer():
  sm = L2.Layout2Smoother()
  guide = lambda d, text="국제여객터미널": HudRouteGuidance(d, 1, text, 19921, 1777, "navdy")  # noqa: E731
  assert sm.update(base_state(route_guidance=guide(1000)), 0.0).turn_progress == 0.0
  view = frames(sm, [base_state(route_guidance=guide(500))] * 40, start=0.05)
  assert view.turn_progress == pytest.approx(0.5, abs=0.01)
  assert sm.update(base_state(route_guidance=guide(800, "다른 길")), 2.1).turn_progress == 0.0, "a new maneuver starts over"
  assert sm.update(base_state(route_guidance=None), 2.15).turn_progress is None


def test_accel_bar_and_gear():
  assert L2.accel_bar(0.97) == pytest.approx((0.0, 95.06))
  assert L2.accel_bar(-5.0) == pytest.approx((-196.0, 196.0))
  assert L2.accel_bar(float("nan")) == (0.0, 0.0)
  assert [L2.gear_letter(g) for g in ("drive", "D", " p ", None, "S")] == ["D", "D", "P", "", "S"]


def ns(**fields):
  return types.SimpleNamespace(**fields)


def test_vehicle_info_from_car_state_uses_only_valid_groups():
  car_state = ns(outsideAirTemp=ns(valid=True, celsius=4.5),
                 vehicleCare=ns(fuelLevelValid=True, fuelLevel=0.345, engineValid=True, oilLifePercent=84.7,
                                batteryValid=False, batteryVoltage=99.0),
                 fuelGauge=0.0, engineRpm=0.0)
  info = L2.vehicle_info_from_car_state(car_state)
  assert info == HudVehicleInfo(outside_temp_c=4.5, fuel_percent=pytest.approx(34.5), oil_life_percent=84.7)
  malibu = ns(outsideAirTemp=ns(valid=False, celsius=0.0),
              vehicleCare=ns(fuelLevelValid=False, fuelLevel=0.0, engineValid=False, oilLifePercent=0.0,
                             batteryValid=False, batteryVoltage=0.0), fuelGauge=0.0, engineRpm=0.0)
  assert L2.vehicle_info_from_car_state(malibu) is None, "nothing reported, no card values"
  assert L2.vehicle_info_from_car_state(replace_ns(malibu, fuelGauge=0.5, engineRpm=1400.0)) == \
    HudVehicleInfo(fuel_percent=50.0, engine_rpm=1400.0)
  assert L2.vehicle_info_from_car_state(None) is None
  reporting = replace_ns(malibu, vehicleCare=replace_ns(malibu.vehicleCare, engineTempValid=True, coolantTempC=95.0,
                                                         intakeAirTempC=21.0, systemVoltageValid=True, systemVoltage=13.625,
                                                         generatorLoadValid=True, generatorLoadPercent=63.0))
  assert L2.vehicle_info_from_car_state(reporting) == HudVehicleInfo(battery_voltage=13.625, coolant_temp_c=95.0,
                                                                     intake_temp_c=21.0, generator_load_percent=63.0)
  invalid = replace_ns(malibu, vehicleCare=replace_ns(reporting.vehicleCare, engineTempValid=False, generatorLoadValid=False))
  assert L2.vehicle_info_from_car_state(invalid) == HudVehicleInfo(battery_voltage=13.625)


def replace_ns(obj, **fields):
  return types.SimpleNamespace(**{**vars(obj), **fields})


def test_route_guidance_only_while_a_route_runs():
  navdy = ns(externalNavigationActive=True, activeCarrot=2, xDistToTurn=1013, xTurnInfo=1, szTBTMainText=" 국제여객터미널 ",
             nGoPosDist=19921, nGoPosTime=1777, externalNavigationSource="navdy")
  assert L2.route_guidance_from_carrot_man(navdy) == HudRouteGuidance(1013, 1, "국제여객터미널", 19921, 1777, "navdy")
  # the TMAP codes ride along when carrotMan has them (older messages: none)
  coded = L2.route_guidance_from_carrot_man(replace_ns(navdy, nTBTTurnType=12, nTBTTurnTypeNext=13, nTBTDistNext=150))
  assert (coded.turn_type, coded.next_turn_type, coded.next_gap_m) == (12, 13, 150)
  old = L2.route_guidance_from_carrot_man(navdy)
  assert (old.turn_type, old.next_turn_type, old.next_gap_m) == (-1, -1, 0)
  # the route's traffic bar rides along; one that does not hold together is left out whole
  seg = lambda end, status: ns(endM=end, status=status)  # noqa: E731
  jam = L2.route_guidance_from_carrot_man(replace_ns(navdy, routeTrafficTotalMeters=25000,
                                                     routeTrafficSegments=[seg(6000, "G"), seg(9000, "R"), seg(25000, "O")]))
  assert (jam.traffic_total_m, jam.traffic) == (25000, ((6000, "G"), (9000, "R"), (25000, "O")))
  small_road = L2.route_guidance_from_carrot_man(replace_ns(navdy, routeTrafficTotalMeters=25000,
                                                            routeTrafficSegments=[seg(6000, "G"), seg(25000, "U")]))
  assert (small_road.traffic_total_m, small_road.traffic) == (25000, ((6000, "G"), (25000, "U")))
  assert (old.traffic_total_m, old.traffic) == (0, ())
  for bad in ([seg(6000, "G"), seg(6000, "R")], [seg(6000, "X")], [seg(26000, "G")], []):
    broken = L2.route_guidance_from_carrot_man(replace_ns(navdy, routeTrafficTotalMeters=25000, routeTrafficSegments=bad))
    assert (broken.traffic_total_m, broken.traffic) == (0, ()), bad
  assert L2.route_guidance_from_carrot_man(replace_ns(navdy, externalNavigationActive=False, activeCarrot=0)) is None
  assert L2.route_guidance_from_carrot_man(replace_ns(navdy, xDistToTurn=-3378)) is None
  assert L2.route_guidance_from_carrot_man(None) is None
  assert L2.guidance_visible(HudRouteGuidance(1, 1)) and not L2.guidance_visible(None)


def test_route_guidance_for_a_code_carrot_serv_gives_no_distance():
  # 12/14 19:13-19:17: the phone sent code 18 (2시 방향 우회전) 4.7 km ahead; carrot_serv maps it to no turn
  # (xTurnInfo -1) and left xDistToTurn counting down below 0, so the card was gone for four minutes
  navdy = ns(externalNavigationActive=True, activeCarrot=2, xDistToTurn=-2549, xTurnInfo=-1, nTBTTurnType=18,
             szTBTMainText="목포, 성산대교", nGoPosDist=9366, nGoPosTime=729, externalNavigationSource="navdy")
  assert L2.route_guidance_from_carrot_man(navdy) is None, "no phone distance: nothing to show"
  g = L2.route_guidance_from_carrot_man(navdy, 4726)
  assert (g.turn_distance_m, g.turn_info, g.turn_type) == (4726, -1, 18)
  assert L2.turn_label(g.turn_info, g.turn_type) == "2시 방향 우회전" and L2.tbt_icon(g.turn_type, g.turn_info) == 18
  # a notice (xTurnInfo 0) left a stale distance from the turn before: the phone's own one is shown
  notice = replace_ns(navdy, xDistToTurn=310, xTurnInfo=0, nTBTTurnType=51)
  assert L2.route_guidance_from_carrot_man(notice, 1800).turn_distance_m == 1800
  # a turn carrot_serv maps keeps carrot_serv's distance; no code at all keeps the old rule
  turn = replace_ns(navdy, xDistToTurn=420, xTurnInfo=2, nTBTTurnType=13)
  assert L2.route_guidance_from_carrot_man(turn, 999).turn_distance_m == 420
  assert L2.route_guidance_from_carrot_man(replace_ns(navdy, nTBTTurnType=-1), 4726) is None
  assert L2.route_guidance_from_carrot_man(replace_ns(navdy, externalNavigationActive=False, activeCarrot=0), 4726) is None


def test_phone_maneuver_distance_counts_down_between_updates():
  d = L2.PhoneManeuverDistance()
  assert d.update(None, 20.0, 0.0) == 0
  assert d.update(4726.0, 20.0, 0.05) == 4726       # the driving before it arrived does not count
  assert d.update(4726.0, 20.0, 0.55) == 4716       # 0.5 s at 20 m/s
  assert d.update(4726.0, 20.0, 3.55) == 4706       # a 3 s stall counts as 0.5 s, not 60 m
  assert d.update(4530.0, 20.0, 3.65) == 4530       # a new phone distance replaces the count
  assert d.update(4530.0, None, 3.75) == 4530       # no speed: holds
  assert d.update(4530.0, 0.0, 9.0) == 4530         # stopped at a light: the same distance for long is fine
  assert d.update(30.0, 20.0, 9.05) == 30
  for t in range(1, 6):
    last = d.update(30.0, 20.0, 9.05 + 0.5 * t)
  assert last == 0                                   # passed it: 0, never below
  assert d.update(0.0, 20.0, 12.0) == 0 and d.update(float("nan"), 20.0, 12.1) == 0
  assert d.update(800.0, 20.0, 12.2) == 800


def test_fixed_glyphs_cover_every_fixed_label():
  needed = {ord(ch) for text in ("자동 조향 · 차간 유지", "남은 시간", "현재 제한속도", "평균 속도", "°C", *L2.TURN_LABELS.values(),
                                 *L2.TBT_LABELS.values())
            for ch in text if ord(ch) >= 0x80}
  assert needed <= L2.fixed_codepoints()


# --- renderer wiring ---------------------------------------------------------------------------------------------
import os

from cluster_config import (CLUSTER_SCREEN_MODE_DEBUG, CLUSTER_SCREEN_MODE_DEFAULT,
                            CLUSTER_SCREEN_MODE_FULLSCREEN_3D)


@pytest.fixture
def renderer_class():
  pytest.importorskip("pyray")
  try:
    from cluster_renderer import ClusterUiRenderer
  except Exception as exc:  # the renderer needs openpilot's transformations and native helpers
    pytest.skip(f"renderer import unavailable: {exc}")
  return ClusterUiRenderer


@pytest.mark.parametrize("screen_mode, expect_layout2", [
  (CLUSTER_SCREEN_MODE_DEFAULT, True), (CLUSTER_SCREEN_MODE_FULLSCREEN_3D, True), (CLUSTER_SCREEN_MODE_DEBUG, False),
])
def test_render_uses_layout2_except_on_debug_screens(renderer_class, screen_mode, expect_layout2):
  renderer = object.__new__(renderer_class)
  renderer.screen_mode = screen_mode
  renderer.set_display_layout(2)
  calls = []
  renderer._turn_signal_lights = lambda state: (False, False)
  renderer._profile_start = lambda: 0.0
  renderer._profile_add = lambda *args: None
  renderer._draw_layout2 = lambda state: calls.append("layout2")
  renderer._draw_alert_overlay = lambda alert, **kw: calls.append("alert")
  renderer._clear_ambient_dashboard = lambda: calls.append("ambient")
  renderer._draw_ambient_dashboard = lambda state: calls.append("ambient")
  renderer._render_world = lambda state, lights: calls.append("world")
  renderer._draw_hud = lambda state, lights: calls.append("hud")
  renderer.render(base_state())
  if expect_layout2:
    assert calls == ["layout2"], "layout 2 draws its own alert banner"
  else:
    assert "layout2" not in calls
  renderer.set_display_layout(1)
  calls.clear()
  renderer.render(base_state())
  assert "layout2" not in calls


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_layout2_draws_every_section_in_both_themes(renderer_class):
  """Real raylib frames (Mac/Linux desktop): no section fails, and the speed, lead, road and card show up."""
  from PIL import Image
  import io
  lead = DetectedVehicle("L1", 23.8, 0.94, source="radarState", primary=True, absolute_speed_kph=33.6, radar_track_id=39)
  navi = base_state(
    speed_kph=21.7, display_speed_kph=21.7, cruise_kph=47, cruise_display_state="engaged", lfa_active=True, cruise_gap=2,
    speed_limit_kph=40, gear_text="D", detected_vehicles=(lead,), radar_points=(track("T39", 24.1, 0.95, 34.3),),
    left_road_edge_points=straight(-5.7), right_road_edge_points=straight(6.4), model_path=straight(0.0, 140.0),
    vehicle_info=HudVehicleInfo(outside_temp_c=4.5, fuel_percent=34.5), center_clock_text="9:03",
    route_guidance=HudRouteGuidance(1013, 1, "국제여객터미널", 19921, 1777, "navdy", turn_type=12, next_turn_type=13,
                                    next_gap_m=150, traffic_total_m=25000,
                                    traffic=((6000, "G"), (9000, "O"), (11000, "R"), (25000, "G"))), alert=None,
    road_labels=(("", "인천대교고속도로"), ("목적지", "인천국제공항 제1여객터미널")),
  )
  card = replace(navi, route_guidance=None, trip_report=TripReportState(duration_s=228.0))
  renderer = renderer_class()
  renderer.set_display_layout(2)
  clock = iter(range(0, 10_000, 2))
  # 2 s apart: every frame starts fresh, no easing between cases; half a second off the road pill's switches (fades)
  renderer._l2_now = lambda: float(next(clock)) + 0.5
  try:
    renderer.open(hidden=True)
    for theme in ("dark", "light"):
      renderer.set_theme_mode(theme)
      for state in (navi, card):
        renderer.render_to_png_bytes(state)
        image = Image.open(io.BytesIO(renderer.render_to_png_bytes(state))).convert("RGB")
        assert renderer._ambient_step_errors_logged == set()
        bg = image.getpixel((10, 10))

        def ink(box, image=image, bg=bg):
          x0, y0, x1, y1 = box
          return sum(1 for y in range(y0, y1, 2) for x in range(x0, x1, 2)
                     if sum(abs(a - b) for a, b in zip(image.getpixel((x, y)), bg, strict=True)) > 120)
        assert ink((180, 120, 390, 270)) > 300, "speed digits"
        assert ink((1462, 112, 1850, 300)) > 300, "card contents"
        if state is navi:
          assert ink((1450, 214, 1560, 250)) > 60, "the turn after it, in the tab under the turn card"
          r, g_, b = image.getpixel((1616, 451))[:3]
          assert r > 180 and g_ < 110 and b < 110, ("the jammed stretch of the traffic bar", (r, g_, b))
          named = ink((880, 440, 1040, 462))
          renderer.render_to_png_bytes(replace(state, road_labels=()))
          bare = Image.open(io.BytesIO(renderer.render_to_png_bytes(replace(state, road_labels=())))).convert("RGB")
          # the pill sits on the road (solid to the bottom edge): count what changes when the name goes
          changed = sum(1 for y in range(440, 462, 2) for x in range(880, 1040, 2)
                        if sum(abs(a - b) for a, b in zip(image.getpixel((x, y)), bare.getpixel((x, y)), strict=True)) > 120)
          assert named > 30 and changed > 30, ("the road name in the bottom pill, none without", named, changed)
        box = L2.car_box(0.94, L2.scene_depth(23.8))
        blue = sum(1 for y in range(int(box.ground_y - box.height), int(box.ground_y))
                   for x in range(int(box.center_x - box.width / 2), int(box.center_x + box.width / 2))
                   if (lambda p: p[2] > p[0] + 60)(image.getpixel((x, y))))
        assert blue > box.width * box.height * 0.15, "the lead is drawn blue where the road scene puts it"
        assert image.getpixel((960, 470)) != bg, "road surface reaches the bottom"
    # a live map: the map card is left out for now (L2_MAP_CARD), the card draws the guidance or the vehicle
    from cluster_models import NaviDashboardState, NaviMediaFrame

    def no_map(*_args):
      raise AssertionError("map card drawn")
    renderer._l2_map_card = no_map
    renderer.set_display_layout(CFG.CLUSTER_DISPLAY_MODE_LAYOUT2)
    map_frame = NaviMediaFrame(key="render:map_main", sequence=3, present=True, mime="image/rgba", width=2, height=2,
                               data=bytes(16))
    renderer.render_to_png_bytes(replace(navi, navi_dashboard=NaviDashboardState(connected=True, endpoint="test",
                                                                                 media=(map_frame,))))
    assert renderer._ambient_step_errors_logged == set()
    renderer.set_display_layout(2)
    # picked cells: a dashed cell, a trip value and an Auto fill draw without a failing section
    renderer.set_vehicle_slots((CFG.VEHICLE_SLOT_COOLANT, CFG.VEHICLE_SLOT_TOP_SPEED, CFG.VEHICLE_SLOT_EMPTY,
                                CFG.VEHICLE_SLOT_AUTO))
    renderer.render_to_png_bytes(card)
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()


def test_the_renderer_keeps_normalised_vehicle_slots(renderer_class):
  renderer = object.__new__(renderer_class)
  assert renderer.vehicle_slots == CFG.VEHICLE_SLOTS_AUTO
  renderer.set_vehicle_slots(("3", 99, CFG.VEHICLE_SLOT_EMPTY))
  assert renderer.vehicle_slots == (3, 0, 1, 0)


# --- smoothing over time -----------------------------------------------------------------------------------------
def lane(lateral, style="dashed", visible=True):
  return LaneMarking(offset=0.0, style=style, visible=visible, model_points=straight(lateral))


def frames(smoother, states, start=100.0, dt=0.05):
  view = None
  for i, state in enumerate(states):
    view = smoother.update(state, start + i * dt)
  return view


def lane_lat(view, near=10.0):
  return sorted(round(L2.lateral_at(points, near), 3) for points, _style, _opacity in view.lanes)


def test_lines_ease_toward_the_model_instead_of_jumping():
  sm = L2.Layout2Smoother()
  a, b = base_state(lanes=(lane(-1.5),)), base_state(lanes=(lane(-1.2),))
  assert lane_lat(sm.update(a, 0.0)) == [-1.5], "the first frame shows the model as is"
  moved = lane_lat(sm.update(b, 0.05))[0]
  assert -1.5 < moved < -1.3, "one 50 ms frame moves only part of the way"
  assert lane_lat(frames(sm, [b] * 40, start=0.1)) == [-1.2], "and it settles on the model line"


def test_lane_lines_fade_in_and_out_instead_of_blinking():
  sm = L2.Layout2Smoother()
  sm.update(base_state(lanes=()), 0.0)
  view = sm.update(base_state(lanes=(lane(1.8),)), 0.05)
  assert [round(o, 3) for _p, _s, o in view.lanes] == [round(L2.ease(0.05, L2.LINE_FADE_TAU_S), 3)], "a new line fades in"
  view = frames(sm, [base_state(lanes=(lane(1.8),))] * 60, start=0.1)
  assert view.lanes[0][2] > 0.99
  view = sm.update(base_state(lanes=(lane(1.8, visible=False),)), 3.1)
  assert 0.0 < view.lanes[0][2] < 1.0, "a line the model drops fades out where it was"
  view = frames(sm, [base_state(lanes=())] * 40, start=3.15)
  assert view.lanes == () and "R1" not in sm.lines


def test_a_lane_change_restarts_the_line_instead_of_sweeping_it_across():
  sm = L2.Layout2Smoother()
  frames(sm, [base_state(lanes=(lane(-0.3),))] * 5)
  view = sm.update(base_state(lanes=(lane(-3.6),)), 100.3)
  assert lane_lat(view) == [-3.6]


def test_cars_fade_in_ease_and_fade_out_at_their_last_place():
  sm = L2.Layout2Smoother()
  empty = base_state(speed_kph=60.0)
  sm.update(empty, 0.0)
  seen = (cam(1, "car", 30.5, 3.5),)   # the camera confirms it: drawn at once (radar alone waits RADAR_HOLD_S)
  near = base_state(speed_kph=60.0, radar_points=(track("T7", 30.0, 3.5, 70.0),), camera_objects=seen)
  view = sm.update(near, 0.05)
  v = 0.05 / L2.CAR_FADE_IN_S
  assert [round(c.opacity, 3) for c in view.cars] == [round(v * v * (3 - 2 * v), 3)], "smoothstep fade-in"
  moved = base_state(speed_kph=60.0, radar_points=(track("T7", 31.0, 3.5, 70.0),), camera_objects=seen)
  view = sm.update(moved, 0.1)
  assert 30.0 < view.cars[0].forward_m < 31.0
  view = frames(sm, [moved] * 20, start=0.15)
  assert view.cars[0].forward_m == pytest.approx(31.0, abs=0.01) and view.cars[0].opacity == 1.0
  view = sm.update(empty, 1.2)
  assert view.cars and view.cars[0].forward_m == pytest.approx(31.0, abs=0.01) and view.cars[0].opacity < 1.0
  assert frames(sm, [empty] * 20, start=1.25).cars == ()


def test_stationary_hysteresis_stops_slow_cars_from_flickering():
  sm = L2.Layout2Smoother()
  slow = lambda kph: base_state(speed_kph=30.0, radar_points=(track("T1", 20.0, 0.0, kph),),  # noqa: E731
                                camera_objects=(cam(1, "car", 20.5, 0.0),))
  assert sm.update(slow(7.2), 0.0).cars == (), "2.0 m/s is not enough to appear"
  frames(sm, [slow(20.0)] * 10, start=0.05)
  view = frames(sm, [slow(5.4)] * 10, start=0.6)
  assert view.cars and view.cars[0].opacity == 1.0, "1.5 m/s keeps a car that is already shown"
  assert frames(sm, [slow(2.0)] * 20, start=1.1).cars == (), "below 1.2 m/s it fades away"


def test_lead_is_eased_and_keeps_its_source():
  sm = L2.Layout2Smoother()
  lead = DetectedVehicle("L1", 23.8, 0.94, source="radarState", primary=True, absolute_speed_kph=33.6, radar_track_id=39)
  view = sm.update(base_state(detected_vehicles=(lead,)), 0.0)
  assert view.lead == L2.LeadView(23.8, 0.94, pytest.approx(33.6), True, 1.0)
  view = sm.update(base_state(detected_vehicles=(replace(lead, longitudinal_m=24.8),)), 0.05)
  assert 23.8 < view.lead.forward_m < 24.8


def test_long_gaps_reset_instead_of_easing_from_stale_state():
  sm = L2.Layout2Smoother()
  sm.update(base_state(lanes=(lane(-1.5),)), 0.0)
  assert lane_lat(sm.update(base_state(lanes=(lane(-1.0),)), 5.0)) == [-1.0]


def test_alert_banner_fades_in_and_out_with_its_last_text():
  sm = L2.Layout2Smoother()
  sm.update(base_state(alert=None), 0.0)
  alert = ClusterAlert("정지합니다", "전방 신호 감지됨", size=2, status=1)
  view = sm.update(base_state(alert=alert), 0.06)
  assert view.alert == alert and view.alert_opacity == pytest.approx(0.06 / L2.ALERT_FADE_IN_S)
  view = frames(sm, [base_state(alert=alert)] * 5, start=0.1)
  assert view.alert_opacity == 1.0
  view = sm.update(base_state(alert=None), 0.4)
  assert view.alert == alert and 0.0 < view.alert_opacity < 1.0, "the text stays while it fades out"
  assert frames(sm, [base_state(alert=None)] * 10, start=0.45).alert is None


def test_accel_bar_is_eased():
  sm = L2.Layout2Smoother()
  sm.update(base_state(accel_mps2=0.0), 0.0)
  assert 0.0 < sm.update(base_state(accel_mps2=2.0), 0.05).accel_mps2 < 1.0


def test_a_very_close_lead_is_placed_just_ahead_of_the_ego_not_inside_it():
  ego = L2.car_box(0.0, L2.EGO_DEPTH, scale=L2.EGO_SPRITE_SCALE)
  close = L2.car_box(0.3, L2.car_depth(3.7, 0.3))
  assert close.ground_y < ego.ground_y - ego.height * 0.6, "most of the lead stays visible above the ego roof"
  assert L2.car_depth(3.7, 3.5) == L2.scene_depth(3.7), "a car beside us keeps its own place"
  assert L2.car_depth(30.0, 0.0) == L2.scene_depth(30.0)


def test_font_reload_draws_queued_text_before_freeing_the_old_glyphs(monkeypatch, renderer_class):
  import cluster_layout2_draw as D
  calls = []

  class Font:
    def __init__(self, n):
      self.texture = types.SimpleNamespace(id=n)

  fake = types.SimpleNamespace(
    ffi=types.SimpleNamespace(new=lambda kind, values: list(values), cast=lambda kind, buf: buf),
    load_font_ex=lambda path, size, cps, n: (calls.append(("load", n)), Font(len(calls)))[1],
    unload_font=lambda font: calls.append(("unload", font.texture.id)),
    rl_draw_render_batch_active=lambda: calls.append(("flush",)),
    set_texture_filter=lambda *a: None, TextureFilter=types.SimpleNamespace(TEXTURE_FILTER_BILINEAR=1),
  )
  monkeypatch.setattr(D, "rl", fake)
  renderer = object.__new__(renderer_class)
  renderer._text_measure_cache = {}
  renderer._ambient_fonts = {}
  renderer._l2_font("semibold", "자동 조향")
  renderer._l2_font("semibold", "자동 조향")  # every glyph already there: no reload
  assert [c[0] for c in calls] == ["load"]
  renderer._l2_font("semibold", "즉시 핸들을 잡으세요")
  assert [c[0] for c in calls] == ["load", "load", "flush", "unload"], "flush the batch, then free the old atlas"


# --- lane flow and 3D vehicles -----------------------------------------------------------------------------------
def dash_starts(travel):
  return [round(seg.samples[0].forward_m, 2) for seg in L2.lane_segments(straight(-1.5), "dashed", travel_m=travel)]


def test_dashes_are_fixed_to_the_road_and_flow_toward_the_car():
  base, moved = dash_starts(0.0), dash_starts(3.0)
  assert base[:2] == [0.0, 12.0] and moved[:2] == [-3.0, 9.0], "3 m driven moves each dash 3 m closer"
  assert dash_starts(L2.LANE_DASH_PERIOD_M) == base, "one period later the pattern is the same"
  assert dash_starts(7.0)[0] == pytest.approx(L2.ROAD_NEAR_M), "a dash leaving at the bottom is clipped, not dropped"


def test_the_smoother_integrates_the_distance_driven():
  sm = L2.Layout2Smoother()
  view = frames(sm, [base_state(speed_kph=36.0)] * 21, start=0.0)
  assert view.travel_m == pytest.approx(10.0)


def test_vehicle_sprites_are_the_navdy_car_at_this_scenes_angles():
  frames = L2.load_sprite_meta()
  assert len(frames) == 4 * 17
  for frame in frames.values():
    for suffix in ("", "_lamp"):
      assert (L2.SPRITE_DIR / f"{frame.name}{suffix}.png").is_file()
  # the ego (straight ahead, close) is seen from high up and from behind; a car on the left shows its right side
  ego = L2.nearest_frame(frames, 0.0, L2.EGO_DEPTH)
  assert ego.yaw_deg == 0 and ego.elev_deg == max(f.elev_deg for f in frames.values())
  left_far = L2.nearest_frame(frames, -3.5, L2.scene_depth(40.0))
  assert left_far.yaw_deg < 0 and left_far.elev_deg < ego.elev_deg
  # a car in the next lane beside us is in reach of a frame, not clamped to a shallower angle
  beside = L2.sprite_angles(-3.5, L2.scene_depth(0.5))[1]
  assert min(f.yaw_deg for f in frames.values()) <= beside


def test_a_car_off_to_one_side_is_seen_from_the_side_with_its_rear_level():
  """The scene's camera looks straight ahead, so a car in the next lane is not turned: its rear (both tail lamps)
  stays level however far to the side it is, and only its side shows."""
  import numpy as np
  from PIL import Image
  for frame in L2.load_sprite_meta().values():
    lamp = np.asarray(Image.open(L2.SPRITE_DIR / f"{frame.name}_lamp.png").convert("RGBA"))[..., 3] > 128
    ys, xs = np.nonzero(lamp)
    mid = (xs.min() + xs.max()) / 2.0
    left, right = ys[xs < mid].mean(), ys[xs >= mid].mean()
    assert abs(left - right) < 1.0, (frame.name, left, right)


def test_a_sprite_stands_on_the_cars_ground_point_at_the_scene_scale():
  frame = L2.nearest_frame(L2.load_sprite_meta(), 0.94, L2.scene_depth(23.8))
  x, y, w, h = L2.sprite_rect(frame, 0.94, L2.scene_depth(23.8))
  gx, gy = L2.project_depth(0.94, L2.scene_depth(23.8))
  scale = L2.FOCAL / L2.scene_depth(23.8) / frame.px_per_m
  assert (x + frame.anchor_x * scale, y + frame.anchor_y * scale) == pytest.approx((gx, gy))
  assert w == pytest.approx(frame.width * scale) and h == pytest.approx(frame.height * scale)
  # about a car's width (with mirrors), drawn at VEHICLE_SCALE
  k = L2.FOCAL / L2.scene_depth(23.8) * L2.VEHICLE_SCALE
  assert 1.7 * k < w < 2.6 * k, "about a car's width"
  assert L2.VEHICLE_SCALE == L2.EGO_SPRITE_SCALE, "every road user at the ego's scale"


def test_a_sedan_beside_us_is_lower_than_our_suv_and_a_little_narrower():
  ego = L2.load_ego_meta()[(0, 0)]
  _, _, ew, eh = L2.sprite_rect(ego, 0.0, L2.EGO_DEPTH)
  car = L2.nearest_frame(L2.load_sprite_meta(), 0.0, L2.EGO_DEPTH)
  _, _, w, h = L2.sprite_rect(car, 0.0, L2.EGO_DEPTH)
  assert 0.85 < w / ew < 0.97 and 0.70 < h / eh < 0.85, (w / ew, h / eh)


def test_a_fading_car_coasts_at_its_own_speed_and_never_sideways():
  sm = L2.Layout2Smoother()
  closing = [base_state(speed_kph=60.0, radar_points=(track("T3", 40.0 - 0.5 * i, 3.5, 50.0),)) for i in range(20)]
  seen = frames(sm, closing, start=0.0).cars[0]  # 10 m/s closer every second, 0.5 m per 50 ms frame
  car = sm.update(base_state(speed_kph=60.0), 1.0).cars[0]
  assert car.forward_m == pytest.approx(seen.forward_m - 0.5, abs=0.05), "keeps closing in at 10 m/s"
  assert car.lateral_m == pytest.approx(seen.lateral_m), "never sideways"


def test_a_new_sensor_id_takes_over_the_nearby_track_instead_of_blinking():
  sm = L2.Layout2Smoother()
  frames(sm, [base_state(speed_kph=60.0, radar_points=(track("T3", 30.0, 3.5, 70.0),))] * 40, start=0.0)
  view = sm.update(base_state(speed_kph=60.0, radar_points=(track("T9", 30.3, 3.4, 70.0),)), 2.0)
  assert len(view.cars) == 1 and view.cars[0].opacity == 1.0, "same car, new id: no fade-out/fade-in"


def test_sprite_frames_cross_fade_between_angles():
  frames_ = L2.load_sprite_meta()
  blend = L2.sprite_blend(frames_, 1.0, L2.scene_depth(20.0))
  assert 1 < len(blend) <= 4 and sum(w for _, w in blend) == pytest.approx(1.0)
  assert blend == sorted(blend, key=lambda fw: -fw[1])
  straight = L2.sprite_blend(frames_, 0.0, L2.EGO_DEPTH)
  assert straight[0][0].yaw_deg == 0


def test_layout2_card_takes_the_live_carrot_navi_map_and_nothing_else():
  from cluster_layout2_draw import Layout2DrawMixin
  from cluster_models import NaviDashboardState, NaviMediaFrame
  pick = lambda dash: Layout2DrawMixin._l2_map_frame(types.SimpleNamespace(navi_dashboard=dash))
  map_frame = NaviMediaFrame(key="render:map_main", sequence=3, present=True, mime="image/rgba", width=2, height=2, data=bytes(16))
  other = NaviMediaFrame(key="image:tbt_current_full", sequence=3, present=True)
  live = NaviDashboardState(connected=True, endpoint="test", media=(other, map_frame))
  assert pick(None) is None
  assert pick(live) is map_frame
  assert pick(replace(live, map_stream_stalled=True)) is None, "a stalled stream shows the plain turn card"
  assert pick(replace(live, media=(other, replace(map_frame, present=False)))) is None


# --- what each object is (GM front camera classes) ----------------------------------------------------------------
def camera_frame(object_id, obj_type, range_m, azimuth_deg, width_m, oncoming=False):
  """One F_Vision_Obj_Track frame as the carrot web's state.js reads it."""
  az, rng = round(azimuth_deg * 10) & 0x3FF, round(range_m * 10)
  return bytes([object_id << 2, (0 if oncoming else 0x80) | (obj_type << 3) | (az >> 7), ((az & 0x7F) << 1) | (rng >> 11),
                (rng >> 3) & 0xFF, (rng & 7) << 5, 0, 0, round(width_m / 0.25) & 0x3F])


def test_gm_camera_objects_decode_like_the_web():
  import cluster_gm_camera as G
  person = G.decode_gm_camera_object(0x422, camera_frame(5, 4, 18.0, 8.0, 0.5, oncoming=True))
  assert person.kind == "ped" and person.oncoming and person.object_id == 5
  assert person.lateral_m == pytest.approx(-18.0 * __import__("math").sin(__import__("math").radians(8.0)), abs=0.01)
  assert person.forward_m == pytest.approx(18.0 * __import__("math").cos(__import__("math").radians(8.0)) - 1.52, abs=0.01)
  assert G.decode_gm_camera_object(0x423, camera_frame(6, 3, 30.0, -6.0, 0.75)).kind == "moto"
  assert G.decode_gm_camera_object(0x441, camera_frame(7, 2, 45.0, 0.0, 2.5)).kind == "truck"
  assert G.decode_gm_camera_object(0x441, camera_frame(7, 2, 45.0, 0.0, 1.75)).kind == "car"   # a pickup
  assert G.decode_gm_camera_object(0x421, camera_frame(0, 1, 20.0, 0.0, 1.8)) is None          # empty slot
  assert G.decode_gm_camera_object(0x460, camera_frame(3, 1, 20.0, 0.0, 1.8)) is None          # not an object frame
  store = G.GmCameraObjects()
  store.feed(0x422, camera_frame(5, 4, 18.0, 8.0, 0.5), 10.0)
  assert len(store.at(10.2)) == 1 and store.at(10.3) == (), "a slot not refreshed for 0.25 s is empty"


def cam(object_id, kind, forward, lateral, oncoming=False):
  from cluster_models import CameraObject
  return CameraObject(object_id, forward, lateral, 1.8, kind, oncoming)


def test_radar_tracks_take_the_camera_class_and_camera_only_people_are_added():
  lead = DetectedVehicle("L1", 30.0, 0.2, source="radarState", primary=True, absolute_speed_kph=60.0, radar_track_id=4)
  state = base_state(
    speed_kph=60.0, detected_vehicles=(lead,),
    radar_points=(track("T4", 30.2, 0.2, 60.0), track("T8", 20.0, 3.6, 62.0), track("T9", 40.0, -3.5, 65.0)),
    camera_objects=(cam(1, "truck", 31.0, 0.0), cam(2, "moto", 21.5, 3.2), cam(3, "ped", 15.0, 6.5, oncoming=True)),
  )
  by_key = {c.key: c for c in L2.car_candidates(state)}
  assert by_key["L1"].kind == "truck", "the lead is the truck the camera sees there"
  assert by_key["T8"].kind == "moto" and by_key["T9"].kind == "car"
  assert by_key["c3"].kind == "ped" and by_key["c3"].speed_mps > 0, "a person is never drawn as oncoming"
  assert "c1" not in by_key and "c2" not in by_key, "a camera object a radar track matched is not drawn twice"
  assert {c.kind for c in L2.scene_cars(state)} == {"truck", "moto", "car", "ped"}
  # a person beside us is never marked as a car in the blind spot
  near = base_state(speed_kph=60.0, right_blindspot=True, camera_objects=(cam(4, "ped", 4.0, 3.0),))
  assert not L2.car_candidates(near)[0].blindspot


def test_a_drawn_object_changes_kind_only_once_the_camera_keeps_the_new_class():
  sm = L2.Layout2Smoother()
  def at(t, kind):
    return sm.update(base_state(speed_kph=60.0, radar_points=(track("T3", 25.0, 3.5, 70.0),),
                                camera_objects=(cam(1, kind, 25.5, 3.4),)), t).cars[0].kind
  assert at(0.0, "car") == "car"
  assert at(0.05, "truck") == "car" and at(0.5, "truck") == "car"
  assert at(0.7, "truck") == "truck"
  # the truck drops out and a person shows up at the same place under a new id: a new object, not the truck
  sm.update(base_state(speed_kph=60.0), 0.75)
  view = sm.update(base_state(speed_kph=60.0, camera_objects=(cam(9, "ped", 25.5, 3.6),)), 0.8)
  assert sorted(c.kind for c in view.cars) == ["ped", "truck"]


def test_every_kind_has_sprites_at_the_same_angles():
  for kind in L2.SPRITE_KINDS:
    frames = L2.load_sprite_meta(kind=kind)
    # the fronts (oncoming cars, on our left): -32..+12 only
    assert len(frames) == 4 * (12 if kind.endswith(L2.FRONT_SUFFIX) else 17), kind
    for frame in frames.values():
      assert frame.name.startswith(f"{kind}_")
      for suffix in ("", "_lamp"):
        assert (L2.SPRITE_DIR / f"{frame.name}{suffix}.png").is_file()
  depth = L2.scene_depth(20.0)
  height = {kind: L2.sprite_rect(L2.nearest_frame(L2.load_sprite_meta(kind=kind), 0.0, depth), 0.0, depth)[3]
            for kind in L2.SPRITE_KINDS}
  assert height["truck"] > 1.6 * height["car"] and height["ped"] > height["car"], "a truck and a person stand taller"
  # its front about as tall as its rear (the fronts have fewer pixels per metre): a little taller, its roof (the box
  # truck: its box) running away from us behind the bonnet or cab
  for kind, rel in (("car", 0.05), ("truck", 0.1)):
    assert height[kind + L2.FRONT_SUFFIX] == pytest.approx(height[kind], rel=rel), kind
  assert L2.car_box(0.0, depth, "ped").width < 0.4 * L2.car_box(0.0, depth).width


def test_the_ego_is_the_traverse_standing_on_its_ground_point():
  from PIL import Image
  frame = L2.load_ego_meta()[(0, 0)]
  image = Image.open(L2.SPRITE_DIR / f"{L2.EGO_SPRITE_NAME}.png")
  assert image.mode == "RGBA" and image.size == (frame.width, frame.height)
  # the anchor is the bottom centre (the tyres on the ground), the width the real car's mirror to mirror
  assert frame.anchor_x == frame.width * 0.5 and frame.height - 12 <= frame.anchor_y <= frame.height
  # the true width is the meta's px per metre; it is drawn at EGO_SPRITE_SCALE of it, a little smaller
  true_ppm = frame.px_per_m * L2.EGO_SPRITE_SCALE
  assert 2.0 <= frame.width / true_ppm <= 2.4 and 0.8 <= L2.EGO_SPRITE_SCALE < 1.0
  assert frame.elev_deg == pytest.approx(L2.sprite_angles(0.0, L2.EGO_DEPTH)[0])
  # transparent around the car, opaque at its middle
  assert image.getpixel((0, 0))[3] == 0 and image.getpixel((frame.width - 1, 0))[3] == 0
  assert image.getpixel((frame.width // 2, frame.height // 2))[3] == 255
  # placed by the ego's ground point at the scene's scale (~85 px/m at the ego), times EGO_SPRITE_SCALE
  x, y, w, h = L2.sprite_rect(frame, 0.0, L2.EGO_DEPTH)
  gx, gy = L2.project_depth(0.0, L2.EGO_DEPTH)
  assert x + w * 0.5 == pytest.approx(gx) and y + frame.anchor_y * h / frame.height == pytest.approx(gy)
  assert w == pytest.approx(frame.width / true_ppm * L2.FOCAL / L2.EGO_DEPTH * L2.EGO_SPRITE_SCALE)


def test_the_ego_is_lit_for_the_night_scene_with_its_two_tail_lamps_as_a_glowing_mask():
  import numpy as np
  from PIL import Image
  frame = L2.load_ego_meta()[(0, 0)]
  body = np.asarray(Image.open(L2.SPRITE_DIR / f"{L2.EGO_SPRITE_NAME}.png").convert("RGBA")).astype(float)
  lamp = np.asarray(Image.open(L2.SPRITE_DIR / f"{L2.EGO_SPRITE_NAME}_lamp.png").convert("RGBA")).astype(int)
  assert lamp.shape == body.shape == (frame.height, frame.width, 4)
  # lit from above: the roof is brighter than the shaded lower rear face, which is not lit like a studio picture
  h = frame.height

  def paint_lum(y0, y1):      # of the paint: there is a sunroof in the roof
    rows = body[int(h * y0):int(h * y1), frame.width // 4:frame.width * 3 // 4]
    solid = rows[..., 3] == 255
    return np.percentile(rows[..., :3][solid].mean(axis=1), 80)
  assert paint_lum(0.04, 0.2) > paint_lum(0.6, 0.78) * 1.2
  # the mask is white: the two tail lamps left and right in the middle band (not at the bumper), and the high stop
  # lamp in the middle above them, at the top of the rear window (the scene splits the mask at EGO_LAMP_SPLIT)
  import cluster_layout2_draw as D
  lit = lamp[..., 3] > 128
  assert (lamp[..., :3][lamp[..., 3] > 0] == 255).all()
  ys, xs = np.nonzero(lit)
  lo, hi = (frame.width * f for f in D.EGO_LAMP_SPLIT)
  side = (xs < lo) | (xs > hi)
  assert (xs < frame.width * 0.3).sum() > 100 and (xs > frame.width * 0.7).sum() > 100
  assert frame.height * 0.35 < ys[side].min() and ys[side].max() < frame.height * 0.7
  assert 20 < (~side).sum() < 300 and ys[~side].max() < ys[side].min()
  # the lenses are off in the body (the scene lights them as the car does): a dark smoked red, not a lit lamp
  lens = body[..., :3][lit & ((np.arange(frame.width) < lo) | (np.arange(frame.width) > hi))[None, :]]
  assert lens.mean() < 90 and lens[:, 0].mean() > lens[:, 1].mean() + 10
  # with a soft bloom around them: a faint glow just outside the lit pixels
  glow = (lamp[..., 3] > 8) & (lamp[..., 3] < 100)
  assert glow.sum() > lit.sum() * 0.3


def test_the_ego_lamps_are_added_on_in_the_tail_light_red():
  import cluster_layout2_draw as D
  calls = []

  class Tex:
    id = 1

  hud = types.SimpleNamespace()
  # body and lamp are places in the kind's atlas texture: every source rectangle starts there
  body, lamp = D.SpriteImage(Tex(), 40.0, 16.0), D.SpriteImage(Tex(), 400.0, 24.0)
  hud._l2_sprites_now = ({L2.EGO_SPRITE_KIND: L2.load_ego_meta()},
                         {L2.EGO_SPRITE_NAME: (body, lamp, (10.0, 20.0, 30.0, 8.0))})
  frame = L2.load_ego_meta()[(0, 0)]
  fake = types.SimpleNamespace(Rectangle=lambda *a: a, Vector2=lambda *a: a, Color=lambda *a: a,
                               BlendMode=types.SimpleNamespace(BLEND_ADDITIVE="add"),
                               begin_blend_mode=lambda mode: calls.append(("blend", mode)),
                               end_blend_mode=lambda: calls.append(("blend", None)),
                               draw_texture_pro=lambda tex, src, dst, origin, rot, color: calls.append((src, color)))
  real = D.rl
  D.rl = fake
  try:
    assert D.Layout2DrawMixin._l2_sprite(hud, 0.0, L2.EGO_DEPTH, D.EGO_PAINT, 1.0, lamps=True,
                                         kind=L2.EGO_SPRITE_KIND)
    assert calls[0] == ((40.0, 16.0, float(frame.width), float(frame.height)), (255, 255, 255, 255))
    assert calls[1:] == [("blend", "add"), ((400.0, 24.0, 30.0, 8.0), (*D.TAIL_LIGHT[:3], 217)), ("blend", None)]
    # each lamp as bright as the car lights it: a mask across the width is cut at EGO_LAMP_SPLIT; a dark lamp is skipped
    calls.clear()
    width = L2.load_ego_meta()[(0, 0)].width
    lo, hi = (width * f for f in D.EGO_LAMP_SPLIT)
    hud._l2_sprites_now[1][L2.EGO_SPRITE_NAME] = (body, lamp, (100.0, 20.0, 160.0, 8.0))
    D.Layout2DrawMixin._l2_sprite(hud, 0.0, L2.EGO_DEPTH, D.EGO_PAINT, 1.0, lamps=True, kind=L2.EGO_SPRITE_KIND,
                                  levels=(1.0, 0.0, 0.38))
  finally:
    D.rl = real
  lamps = [c for c in calls[1:] if c[0] != "blend"]
  assert [c[0] for c in lamps] == [(400.0, 24.0, pytest.approx(lo - 100.0), 8.0),
                                   (pytest.approx(400.0 + hi - 100.0), 24.0, pytest.approx(260.0 - hi), 8.0)]
  assert [c[1][3] for c in lamps] == [217, round(255 * 0.85 * 0.38)]


def _sprite_sizes():
  """{kind: [(width, height)]} of every body and lamp picture as the atlas gets them (lamps cut to their lit box)."""
  import numpy as np
  from PIL import Image
  sizes = {}
  for kind in (*L2.SPRITE_KINDS, L2.EGO_SPRITE_KIND):
    names = [L2.EGO_SPRITE_NAME] if kind == L2.EGO_SPRITE_KIND else [f.name for f in L2.load_sprite_meta(kind=kind).values()]
    out = []
    for name in names:
      out.append(Image.open(L2.SPRITE_DIR / f"{name}.png").size)
      alpha = np.asarray(Image.open(L2.SPRITE_DIR / f"{name}_lamp.png").convert("RGBA"))[..., 3]
      ys, xs = np.nonzero(alpha)
      if len(xs):
        out.append((int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)))
    sizes[kind] = out
  return sizes


@pytest.mark.parametrize("case", ["real", "mixed"])
def test_the_sprite_atlas_gives_every_picture_an_aligned_cell_with_a_clear_margin(case):
  """Mip levels up to log2(align) of a picture must never take in its neighbour: each starts on a multiple of align
  with align px clear to its right and below, and the atlas itself is a multiple of align."""
  import random
  import cluster_layout2_draw as D
  align = D.SPRITE_ATLAS_ALIGN
  if case == "real":
    groups = list(_sprite_sizes().values())
  else:
    rng = random.Random(7)
    groups = [[(rng.randint(1, 300), rng.randint(1, 300)) for _ in range(rng.randint(1, 140))] for _ in range(12)]
  for sizes in groups:
    width, height, places = D.sprite_atlas_layout(sizes)
    assert width % align == 0 and height % align == 0 and max(width, height) <= D.SPRITE_ATLAS_MAX_SIDE
    boxes = []
    for (w, h), (x, y) in zip(sizes, places, strict=True):
      assert x % align == 0 and y % align == 0
      assert x + w + align <= width and y + h + align <= height
      boxes.append((x, y, x + w + align, y + h + align))
    for i, a in enumerate(boxes):
      for b in boxes[i + 1:]:
        assert a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1], (a, b)
  # and it is tight: the real pictures fill most of each atlas (one texture per kind instead of 546 is the point)
  if case == "real":
    for sizes in groups:
      width, height, _ = D.sprite_atlas_layout(sizes)
      assert sum(w * h for w, h in sizes) / (width * height) > 0.6


def test_a_sprite_atlas_too_big_for_one_texture_says_so():
  import cluster_layout2_draw as D
  with pytest.raises(RuntimeError, match="do not fit"):
    D.sprite_atlas_layout([(3000, 3000)] * 4, max_side=4096)


def test_grey_atlas_preserves_colours_on_promotion():
  import numpy as np
  import cluster_layout2_draw as draw
  atlas = np.zeros((4, 8, 2), dtype=np.uint8)
  grey = np.array([[[11, 11, 11, 0], [80, 80, 80, 161]]], dtype=np.uint8)
  assert draw._atlas_copy(atlas, grey, 1, 2) is atlas
  np.testing.assert_array_equal(atlas[2, 1:3], [[11, 0], [80, 161]])
  colour = np.array([[[40, 50, 60, 0], [44, 55, 66, 255]]], dtype=np.uint8)
  promoted = draw._atlas_copy(atlas, colour, 2, 1)
  assert promoted.shape == (4, 8, 4)
  np.testing.assert_array_equal(promoted[1:2, 2:4], colour)
  np.testing.assert_array_equal(promoted[2:3, 1:3], grey)
  assert not promoted[0].any()


def test_cluster_glyphs_leave_default_alone_and_release_owned_pixels_once(monkeypatch):
  import cluster_layout2_draw as draw
  ns = types.SimpleNamespace
  released = []
  font = ns(texture=ns(id=1), glyphCount=2, glyphs=[ns(image=ns(data=i, width=7, height=9)) for i in (123, None)])
  monkeypatch.setattr(draw, "rl", ns(ffi=ns(NULL=None), unload_image=lambda img: released.append(img.data),
                                     get_font_default=lambda: ns(texture=ns(id=1))))
  draw.release_cluster_glyphs(font)
  assert not released
  font.texture.id = 2
  draw.release_cluster_glyphs(font)
  draw.release_cluster_glyphs(font)
  assert released == [123]
  assert font.glyphs[0].image.data is None and font.glyphs[0].image.width == 0


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_an_alert_in_the_first_layout_is_there_for_as_long_as_it_lasts(renderer_class):
  """From 12-15 it was there for one frame: its cached texture was drawn from glyph pictures already given back."""
  import io
  import numpy as np
  from PIL import Image
  from cluster_models import ClusterAlert
  renderer = renderer_class()
  state = base_state(speed_kph=60.0)

  def frame(alert):
    return np.asarray(Image.open(io.BytesIO(renderer.render_to_png_bytes(replace(state, alert=alert)))).convert("RGB")).astype(int)

  try:
    renderer.open(hidden=True)
    for _ in range(3):
      bare = frame(None)
    for title in ("차로 변경 중", "Lane change", "앞차가 출발했습니다"):     # the last one loads the Korean font anew
      alert = ClusterAlert(title, "주위를 확인하세요", size=2, status=1)
      ink = [int((np.abs(frame(alert) - bare).max(axis=2) > 60).sum()) for _ in range(4)]
      assert min(ink) > 0.8 * max(ink) > 1000, (title, ink)
  finally:
    renderer.close()


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_ego_switch_replaces_only_its_own_texture_and_bolt_lights(renderer_class):
  renderer = renderer_class()
  renderer.set_display_layout(2)
  renderer.set_theme_mode("dark")
  try:
    renderer.open(hidden=True)
    kinds, textures = renderer._l2_vehicle_sprites("traverse")
    n = len(renderer._l2_sprite_atlases)
    traffic = {name: body.texture.id for name, (body, _, _) in textures.items() if name != "ego_traverse"}
    for layout in (2, 3):
      renderer.set_display_layout(layout)
      state = base_state(ego_model="bolt", exterior_lamps=2, brake_lights=True, gear_text="R")
      renderer.render_to_png_bytes(state)
      assert not renderer._ambient_step_errors_logged
      assert kinds[L2.EGO_SPRITE_KIND][(0, 0)].name == "ego_bolt" and "ego_traverse" not in textures
      assert renderer._l2_ego_lamp_levels(state, L2.Layout2View(ego_lamps=(0., 1., 1.))) == (0., 1., 1., 0.72, 1.)
      assert len(renderer._l2_sprite_atlases) == n
    renderer._l2_vehicle_sprites("generic")
    assert L2.EGO_SPRITE_KIND not in kinds and len(renderer._l2_sprite_atlases) == n - 1
    assert {name: body.texture.id for name, (body, _, _) in textures.items()} == traffic
  finally:
    renderer.close()


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_vehicle_sprites_are_one_atlas_per_kind_holding_every_picture_byte_for_byte(renderer_class):
  """The atlas copies each picture exactly (the colour under transparent pixels too, which bilinear filtering at a
  silhouette's edge reads) and leaves its margin clear; and the render targets carry no depth buffer."""
  import numpy as np
  import pyray as rl
  def pixels(image):
    if image.format != rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8:
      rl.image_format(rl.ffi.addressof(image), rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)
    data = np.frombuffer(rl.ffi.buffer(image.data, image.width * image.height * 4), np.uint8)
    out = data.reshape(image.height, image.width, 4).copy()
    rl.unload_image(image)
    return out
  def png(path):
    image = rl.load_image(str(path))
    rl.image_format(rl.ffi.addressof(image), rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)
    return image
  import cluster_layout2_draw as D
  renderer = renderer_class()
  try:
    renderer.open(hidden=True)
    kinds, textures = renderer._l2_vehicle_sprites()
    assert set(kinds) == {*L2.SPRITE_KINDS, L2.EGO_SPRITE_KIND}
    atlases = {}
    for body, lamp, _box in textures.values():
      assert isinstance(body, D.SpriteImage)
      atlases.setdefault(body.texture.id, body.texture)
      if lamp is not None:
        assert lamp.texture.id == body.texture.id
    assert len(atlases) == len(kinds)
    read = {tid: pixels(rl.load_image_from_texture(tex)) for tid, tex in atlases.items()}
    align = D.SPRITE_ATLAS_ALIGN
    for name, (body, lamp, box) in textures.items():
      atlas = read[body.texture.id]
      want = pixels(png(L2.SPRITE_DIR / f"{name}.png"))
      x, y = int(body.x), int(body.y)
      h, w = want.shape[:2]
      assert np.array_equal(atlas[y:y + h, x:x + w], want), name
      assert not atlas[y:y + h + align, x + w:x + w + align].any() and not atlas[y + h:y + h + align, x:x + w].any()
      lamp_want = pixels(png(L2.SPRITE_DIR / f"{name}_lamp.png"))
      if lamp is None:
        assert not lamp_want[..., 3].any() and box == (0.0, 0.0, 0.0, 0.0), name
        continue
      lx, ly, lw, lh = (int(v) for v in box)
      cut = lamp_want[ly:ly + lh, lx:lx + lw]
      assert cut[..., 3].any() and cut[..., 3].sum() == lamp_want[..., 3].sum(), name  # the box holds all its light
      assert np.array_equal(atlas[int(lamp.y):int(lamp.y) + lh, int(lamp.x):int(lamp.x) + lw], cut), name
    for target in (renderer._get_supersample_target(2), renderer._get_capture_target(),
                   renderer._get_portrait_upload_target()):
      assert target.id > 0 and target.texture.id > 0 and target.depth.id == 0
  finally:
    renderer.close()


def test_the_ego_stands_on_a_lit_patch_of_road_with_its_shadow_and_at_night_its_lamps_red():
  import cluster_layout2_draw as D
  frames = L2.load_ego_meta()
  gx, gy = L2.project_depth(0.0, L2.EGO_DEPTH)
  w = L2.sprite_rect(frames[(0, 0)], 0.0, L2.EGO_DEPTH)[2]
  ellipses = []
  for dark in (True, False):
    ellipses.clear()
    hud = types.SimpleNamespace(_layout2_is_dark=lambda dark=dark: dark,
                                _l2_ellipse_gradient=lambda cx, cy, rx, ry, inner, outer, seg: ellipses.append(
                                  (cx, cy, rx, ry, inner, outer)))
    D.Layout2DrawMixin._l2_ego_pool(hud, frames)
    pool = list(ellipses)
    # the pool: lighter road grey, centred on us and wider than the car, fading to nothing
    assert len(pool) == 2 and all(e[0] == gx and e[2] > w * 0.9 and e[5][3] == 0 for e in pool)
    assert all(e[4][:3] == D.EGO_POOL[:3] and e[4][3] > 100 for e in pool)
    ellipses.clear()
    D.Layout2DrawMixin._l2_ego_ground(hud, frames)
    shadow, *spill = ellipses
    assert shadow[4][:3] == (0, 0, 0) and abs(shadow[1] - gy) < 4 and shadow[2] == pytest.approx(w * 0.52)
    assert [e[4][:3] for e in spill] == ([D.TAIL_LIGHT[:3]] if dark else [])
    # the red on the road follows the lamps: fainter with the tail lamps alone, none with every lamp off
    for lamps, alpha in (((0.38, 0.0, 0.38), round(255 * D.EGO_LAMP_SPILL * 0.38)), ((0.0, 0.0, 0.0), None)):
      ellipses.clear()
      D.Layout2DrawMixin._l2_ego_ground(hud, frames, lamps)
      assert [e[4][3] for e in ellipses[1:]] == ([alpha] if dark and alpha else [])


def ego_lamps_over(states, start=100.0, dt=0.05):
  sm = L2.Layout2Smoother()
  return [sm.update(state, start + i * dt).ego_lamps for i, state in enumerate(states)]


def test_the_ego_brake_lamps_follow_the_cars_own_lamp_or_else_the_pedal():
  quiet = {"detected_vehicles": (), "radar_points": (), "camera_objects": ()}
  lit = ego_lamps_over([base_state(brake_lights=True, brake=0.0, **quiet)] * 3)[-1]
  assert lit == (1.0, 1.0, 1.0), "brake lamp lit (the pedal or openpilot braking): both lamps and the high stop lamp"
  dark = ego_lamps_over([base_state(brake_lights=False, brake=0.4, **quiet)] * 3)[-1]
  assert dark == (0.0, 0.0, 0.0), "the car's own lamp wins over the pedal"
  pedal = ego_lamps_over([base_state(brake_lights=None, brake=0.4, **quiet)] * 3)[-1]
  assert pedal == (1.0, 1.0, 1.0), "a car that does not report its lamp: the pedal"
  assert ego_lamps_over([base_state(brake_lights=None, brake=0.0, **quiet)] * 3)[-1] == (0.0, 0.0, 0.0)


def test_the_ego_turn_signal_flashes_its_red_lamp_whatever_the_brake_does():
  quiet = {"detected_vehicles": (), "radar_points": (), "camera_objects": ()}
  period, dt = L2.FLASH_ON_S + L2.FLASH_OFF_S, 0.0625  # 12 frames a flash period, exact in binary
  n = int(round(2 * period / dt)) + 1
  left = ego_lamps_over([base_state(brake_lights=True, left_signal=True, right_signal=False, **quiet)] * n, dt=dt)
  # the signalling side flashes from its first frame (lit FLASH_ON_S, dark FLASH_OFF_S, the Traverse's flasher); the
  # other lamp and the high stop lamp stay brake-lit
  assert left[0] == (1.0, 1.0, 1.0)
  assert [lamps[0] for lamps in left] == [1.0 if (i * dt) % period < L2.FLASH_ON_S else 0.0 for i in range(n)]
  assert all(lamps[1:] == (1.0, 1.0) for lamps in left)
  hazard = ego_lamps_over([base_state(brake_lights=False, hazard_lights=True, left_signal=False, right_signal=False,
                                      **quiet)] * n, dt=dt)
  assert all(lamps[0] == lamps[2] and lamps[1] == 0.0 for lamps in hazard), "hazards: both sides flash together"
  assert {lamps[0] for lamps in hazard} == {0.0, 1.0}


def test_an_elantras_turn_signals_are_apart_where_it_has_a_model():
  import cluster_layout2_draw as D
  smoother = L2.Layout2Smoother()
  for i in range(3):
    view = smoother.update(base_state(brake_lights=True, hazard_lights=False, left_signal=True, right_signal=False), 100.0 + i * 0.05)
  assert view.ego_turns == (1.0, 0.0) and view.ego_lamps == (1.0, 1.0, 1.0)
  hud = types.SimpleNamespace(_l2_exterior_lamps=lambda state: state.exterior_lamps)
  levels = lambda model, view, level=None, gear="D": D.Layout2DrawMixin._l2_ego_lamp_levels(     # noqa: E731
    hud, types.SimpleNamespace(exterior_lamps=1, ego_model=model, gear_text=gear), view, *([level] if level else []))
  dark = L2.Layout2View(ego_lamps=(0.0, 1.0, 1.0))                                  # between two flashes
  assert levels("elantra", dark, 0.5) == (1.0, 1.0, 1.0, 0.5, 0.0, 0.0, 0.0)
  assert levels("elantra", view, 0.5, "R") == (1.0, 1.0, 1.0, 0.5, 1.0, 1.0, 0.0)
  assert levels("elantra", dark) == levels("generic", dark), "in the other layouts it is any other car"


def test_the_ego_lamp_levels_add_the_tail_lamps_and_headlamps_light_the_road_at_night():
  import cluster_layout2_draw as D
  view = L2.Layout2View(ego_lamps=(1.0, 0.0, 0.0))
  for lamps, dark_theme, expected in ((None, True, 2), (None, False, 0), (0, True, 0), (1, False, 1), (3, False, 3)):
    hud = types.SimpleNamespace(_current_theme=lambda dark=dark_theme: types.SimpleNamespace(is_dark=dark))
    state = types.SimpleNamespace(exterior_lamps=lamps)
    assert D.Layout2DrawMixin._l2_exterior_lamps(hud, state) == expected
    hud._l2_exterior_lamps = lambda state, hud=hud: D.Layout2DrawMixin._l2_exterior_lamps(hud, state)
    levels = D.Layout2DrawMixin._l2_ego_lamp_levels(hud, state, view)
    tail = D.EGO_TAIL_LEVEL if expected >= 1 else 0.0
    assert levels == (1.0, 0.0, tail), "a flashing or brake-lit lamp over the tail lamps; the stop lamp has no tail"

  strips = []
  hud = types.SimpleNamespace(_l2_strip=lambda lefts, rights, cl, cr: strips.append((lefts, rights, cl, cr)))
  reach = {}
  for lamps in (0, 1, 2, 3):
    strips.clear()
    D.Layout2DrawMixin._l2_ego_beams(hud, lamps)
    if lamps < 2:
      assert strips == [], "no beams without the headlamps"
      continue
    lit = [(p, c) for lefts, rights, cl, cr in strips for p, c in zip(lefts + rights, cl + cr, strict=True) if c[3] > 0]
    assert lit and max(c[3] for _p, c in lit) <= round(255 * D.HEADLIGHT_BEAMS[lamps][2])
    reach[lamps] = min(p[1] for p, _c in lit)
  assert reach[3] < reach[2], "high beam reaches farther (higher up the screen)"
  # kept on the road: nothing lit outside the road's edges
  strips.clear()
  view = L2.Layout2View(left_edge=straight(-2.0), right_edge=straight(2.0))
  D.Layout2DrawMixin._l2_ego_beams(hud, 3, view)
  for lefts, rights, cl, cr in strips:
    for p, c in zip(lefts + rights, cl + cr, strict=True):
      if c[3] > 0:
        depth = L2.FOCAL * L2.CAMERA_HEIGHT_M / (p[1] - L2.HORIZON_Y)
        assert abs((p[0] - L2.SCENE_CENTER_X) * depth / L2.FOCAL) < 2.0


def test_the_live_hud_reads_camera_objects_from_the_raw_can_socket_only_on_a_gm():
  import cluster_gm_camera as G
  from cluster_route_replay import RouteLogParser
  parser = RouteLogParser(recompute_cutins=False)
  # a route log's `can` events feed the same store (the in-car HUD has no `can` subscription; see below)
  msg = types.SimpleNamespace(address=0x422, src=1, dat=camera_frame(5, 4, 18.0, 8.0, 0.5))
  parser._update_can_detections([msg], 5.0)
  assert parser.gm_camera.at(5.0) == (), "only on a GM"
  parser.car_brand = "gm"
  parser._update_can_detections([msg], 5.0)
  assert [o.kind for o in parser.gm_camera.at(5.0)] == ["ped"]

  drained = []
  messaging = types.SimpleNamespace(sub_sock=lambda name, conflate: ("sock", name, conflate),
                                    drain_sock_raw=lambda sock: drained.append(sock) or [b"raw"])
  store = G.GmCameraObjects()
  picked = [(1, 0x423, 6_960_000_000, camera_frame(6, 3, 30.0, -6.0, 0.75))]
  reader = G.GmCameraCanReader(messaging, None, store, picker=types.SimpleNamespace(pick=lambda raws, log: picked))
  clock = iter([100.0, 100.05, 100.2])
  assert reader.poll(clock=lambda: next(clock))
  assert drained == [("sock", "can", False)]
  assert [o.kind for o in store.at(7.0)] == ["moto"] and store.slots[0x423][0] == pytest.approx(6.96), "at its own time"
  assert not reader.poll(clock=lambda: next(clock)), "every 100 ms, not every frame"
  assert reader.poll(clock=lambda: next(clock))


def test_the_raw_can_picker_reads_capnp_bytes_like_pycapnp():
  log = pytest.importorskip("openpilot.cereal").log
  from cluster_raw_can import RawCanPicker

  def can_event(mono, frames):
    msg = log.Event.new_message(logMonoTime=mono, valid=True)
    msg.init("can", len(frames))
    for i, (addr, src, dat) in enumerate(frames):
      msg.can[i].address = addr
      msg.can[i].src = src
      msg.can[i].dat = dat
    return msg.to_bytes()
  picker = RawCanPicker({1: range(0x421, 0x427)})
  raws = [can_event(10, [(0x421, 1, b"\x01" * 8), (0x421, 0, b"\x02" * 8), (0x184, 1, b"\x03" * 8)]),
          can_event(20, []),
          can_event(30, [(0x426, 1, b"\x04" * 8), (0x427, 1, b"\x05" * 8), (0x422, 1, b"\x06" * 3)])]
  fast = picker.pick_fast(raws)
  assert fast == picker.pick_capnp(raws, log)
  assert fast == [(1, 0x421, 10, b"\x01" * 8), (1, 0x426, 30, b"\x04" * 8), (1, 0x422, 30, b"\x06" * 3)]
  assert picker.pick_fast([raws[0][:-8]]) is None, "a truncated message falls back to pycapnp"


def test_a_radar_track_the_camera_does_not_confirm_waits_before_it_is_drawn():
  """Barrier and tunnel-wall returns last 0.1-0.5 s: never drawn. A track the radar keeps is drawn after 0.8 s."""
  sm = L2.Layout2Smoother()
  sm.update(base_state(speed_kph=100.0), 0.0)
  barrier = base_state(speed_kph=100.0, radar_points=(track("T5", 18.0, -2.8, 12.0),))
  assert all(not view.cars for view in (sm.update(barrier, 0.05 * i) for i in range(1, 8)))
  sm.update(base_state(speed_kph=100.0), 0.4)
  assert not sm.cars, "a flash leaves nothing behind"
  car = base_state(speed_kph=100.0, radar_points=(track("T6", 45.0, 0.3, 95.0),))
  assert not frames(sm, [car] * 15, start=0.45).cars, "0.7 s: still waiting"
  view = frames(sm, [car] * 10, start=1.2)
  assert view.cars and 0.0 < view.cars[0].opacity < 1.0, "then it fades in"
  # the camera or the lead is drawn at once
  sm2 = L2.Layout2Smoother()
  sm2.update(base_state(speed_kph=100.0), 0.0)
  seen = base_state(speed_kph=100.0, radar_points=(track("T6", 45.0, 0.3, 95.0),), camera_objects=(cam(2, "car", 45.5, 0.3),))
  assert sm2.update(seen, 0.05).cars[0].opacity > 0.0


def test_gm_radar_speed_is_corrected_from_the_line_of_sight():
  from cluster_route_replay import live_track_to_radar_point
  barrier = types.SimpleNamespace(trackId=4, dRel=5.0, yRel=2.6, vRel=-28.7 * 5.0 / (5.0 ** 2 + 2.6 ** 2) ** 0.5,
                                  vLead=float("nan"), yvRel=0.0, aRel=float("nan"), measured=True)
  plain = live_track_to_radar_point(barrier, 0, 28.7 * 3.6)
  gm = live_track_to_radar_point(barrier, 0, 28.7 * 3.6, radial_range_rate=True)
  assert abs(plain.absolute_speed_kph) > 2.5 * 3.6, "read as a car moving at ~3.2 m/s"
  assert abs(gm.absolute_speed_kph) < 0.1, "a stationary barrier stands still"
  car = types.SimpleNamespace(trackId=5, dRel=40.0, yRel=0.3, vRel=-3.0, vLead=float("nan"), yvRel=0.0,
                              aRel=float("nan"), measured=True)
  assert live_track_to_radar_point(car, 0, 100.0, radial_range_rate=True).absolute_speed_kph == pytest.approx(89.2, abs=0.1)


def side_car(view, side):
  return [c for c in view.cars if (c.lateral_m < -1.6 if side == "left" else c.lateral_m > 1.6)]


BSM_QUIET = {"detected_vehicles": (), "radar_points": (), "lanes": (), "left_road_edge_points": (),
             "right_road_edge_points": ()}


def test_a_lit_blind_spot_with_no_car_in_view_shows_one_beside_us_in_the_next_lane():
  sm = L2.Layout2Smoother()
  state = base_state(speed_kph=60.0, left_blindspot=True, left_blindspot_state="beside", camera_objects=(), **BSM_QUIET)
  view = frames(sm, [state] * 20)
  cars = side_car(view, "left")
  assert len(cars) == 1 and cars[0].blindspot and cars[0].opacity > 0.9
  # one lane width over (the lane lines' when seen, else the reported lane width), right beside us
  assert cars[0].lateral_m == pytest.approx(-state.lane_width_m) and abs(cars[0].forward_m - L2.BSM_BESIDE_M) < 1.0
  sm = L2.Layout2Smoother()
  view = frames(sm, [replace(state, lanes=(lane(-1.7), lane(1.9)))] * 20)
  assert side_car(view, "left")[0].lateral_m == pytest.approx(-1.7 - 3.6 / 2, abs=0.05)
  assert side_car(view, "right") == []
  # a car the camera already has in that lane is the zone's car: no second one
  sm = L2.Layout2Smoother()
  view = frames(sm, [base_state(speed_kph=60.0, right_blindspot=True, right_blindspot_state="beside",
                                camera_objects=(cam(4, "car", 3.0, 3.5),), **BSM_QUIET)] * 20)
  assert len(side_car(view, "right")) == 1


def test_a_car_coming_up_from_behind_enters_from_behind_and_the_camera_takes_it_on():
  sm = L2.Layout2Smoother()
  behind = base_state(speed_kph=60.0, right_blindspot=True, right_blindspot_state="approaching",
                      right_blindspot_kph=18.0, camera_objects=(), **BSM_QUIET)
  first = frames(sm, [behind] * 2)
  start = side_car(first, "right")[0]
  assert start.forward_m < 0.0 and start.key.startswith("zR")
  view = frames(sm, [behind] * 20, start=100.1)
  moved = side_car(view, "right")[0]
  assert moved.key == start.key and moved.forward_m > start.forward_m + 3.0, "it moves up at the closing speed"
  # it overtakes: the camera sees it ahead on that side; the same car goes on, no second one pops up
  ahead = replace(behind, right_blindspot=False, right_blindspot_state="none", right_blindspot_kph=0.0)
  for i, forward in enumerate((4.0, 5.0, 6.0, 7.0, 8.0, 9.0)):
    view = sm.update(replace(ahead, camera_objects=(cam(7, "car", forward, 3.4),)), 101.1 + i * 0.05)
    cars = side_car(view, "right")
    assert [c.key for c in cars] == [start.key] and cars[0].opacity > 0.9
  assert cars[0].forward_m > 5.0


def test_a_car_we_pass_is_carried_into_the_blind_spot_and_falls_behind():
  sm = L2.Layout2Smoother()
  base = base_state(speed_kph=80.0, **BSM_QUIET)
  t = 100.0
  for i in range(40):  # we pass it at 15 km/h: 0.2 m a frame
    view = sm.update(replace(base, camera_objects=(cam(3, "car", 9.0 - 0.2 * i, -3.5),)), t)
    t += 0.05
  key = side_car(view, "left")[0].key
  # the camera loses it beside us and the zone lights: it stays where it was, glowing, and falls back
  passing = replace(base, camera_objects=(), left_blindspot=True, left_blindspot_state="receding", left_blindspot_kph=-15.0)
  last = side_car(view, "left")[0].forward_m
  assert 1.0 < last < 2.0
  for _ in range(20):
    view = sm.update(passing, t)
    t += 0.05
    cars = side_car(view, "left")
    assert [c.key for c in cars] == [key] and cars[0].opacity > 0.9
    assert cars[0].forward_m <= last + 0.05
    last = cars[0].forward_m
  assert cars[0].glow > 0.9 and last < -1.5
  # the zone goes dark: it fades out going the way it went
  dark = replace(passing, left_blindspot=False, left_blindspot_state="none", left_blindspot_kph=0.0)
  for _ in range(30):
    view = sm.update(dark, t)
    t += 0.05
  assert side_car(view, "left") == []


def test_the_live_parser_reads_the_lamps_and_blind_spot_detail_from_car_state():
  car = pytest.importorskip("openpilot.cereal").car
  import cluster_route_replay as RR
  cs = car.CarState.new_message()
  assert RR.car_lamps_and_blindspots(cs.as_reader()) == {
    "brake_lights": None, "hazard_lights": False, "exterior_lamps": None, "left_blindspot_state": "none",
    "left_blindspot_kph": 0.0, "right_blindspot_state": "none", "right_blindspot_kph": 0.0}
  cs.brakeLightsValid, cs.brakeLights, cs.hazardLights = True, True, True
  cs.exteriorLamps.valid, cs.exteriorLamps.parkingLights, cs.exteriorLamps.lowBeam = True, True, True
  cs.blindspotApproach.valid = True
  cs.blindspotApproach.right.state, cs.blindspotApproach.right.approachKph = "approaching", 12.5
  out = RR.car_lamps_and_blindspots(cs.as_reader())
  assert out["brake_lights"] is True and out["hazard_lights"] is True and out["exterior_lamps"] == 2
  assert (out["right_blindspot_state"], out["right_blindspot_kph"]) == ("approaching", 12.5)
  cs.exteriorLamps.highBeam = True
  assert RR.car_lamps_and_blindspots(cs.as_reader())["exterior_lamps"] == 3


def test_one_flasher_lights_a_signal_at_once_in_the_traverse_rhythm():
  f = L2.TurnFlasher()
  on = base_state(left_signal=True, right_signal=False)
  assert f.update(base_state(left_signal=False, right_signal=False), 10.0) == (False, False)
  lit = [f.update(on, 10.0 + i * 0.05)[0] for i in range(31)]
  assert lit[0] and lit[7] and not lit[8] and not lit[14] and lit[15]   # 0.40 s lit, 0.35 s dark, again at 0.75 s
  assert f.update(base_state(left_signal=False, right_signal=False), 12.0) == (False, False)
  assert f.update(on, 12.37) == (True, False), "a new signal starts lit"


def test_the_hazards_flash_both_sides_together():
  f = L2.TurnFlasher()
  states = [f.update(base_state(left_signal=False, right_signal=False, hazard_lights=True), i * 0.05) for i in range(20)]
  assert all(left == right for left, right in states) and {left for left, _ in states} == {True, False}


def test_a_side_the_obd_dongle_flashes_is_lit_when_the_dongle_has_it_lit():
  f = L2.TurnFlasher()
  dark = base_state(left_signal=True, right_signal=False, obd_turn="left", obd_turn_lit=False)
  lit = base_state(left_signal=True, right_signal=False, obd_turn="left", obd_turn_lit=True)
  assert f.update(dark, 0.0) == (False, False), "its own clock would light it here"
  assert f.update(lit, 0.6) == (True, False), "and leave it dark here"
  both = base_state(left_signal=True, right_signal=False, hazard_lights=True, obd_turn="left", obd_turn_lit=False)
  assert f.update(both, 0.05) == (False, True)   # the other side keeps the clock


def test_longitudinal_actuator_is_navdys():
  on = ns(longActive=True)
  out = lambda accel: ns(actuatorsOutput=ns(accel=accel))  # noqa: E731
  assert L2.longitudinal_actuator(True, on, out(0.4)) == ("accelerator", 0.4)
  assert L2.longitudinal_actuator(True, on, out(2.5)) == ("accelerator", 1.0)
  assert L2.longitudinal_actuator(True, on, out(-0.21)) == ("brake", pytest.approx(0.21))
  assert L2.longitudinal_actuator(True, on, out(-3.0)) == ("brake", 1.0)
  assert L2.longitudinal_actuator(True, on, out(0.05)) == ("coast", 0.0)
  assert L2.longitudinal_actuator(True, on, out(-0.05)) == ("coast", 0.0)
  assert L2.longitudinal_actuator(False, on, out(-1.0)) == ("none", 0.0)
  assert L2.longitudinal_actuator(True, ns(longActive=False), out(-1.0)) == ("none", 0.0)
  assert L2.longitudinal_actuator(True, on, None) == ("none", 0.0)
  assert L2.longitudinal_actuator(True, on, out(float("nan"))) == ("none", 0.0)
  assert L2.longitudinal_actuator(True, None, out(-1.0)) == ("none", 0.0)


# --- road users at their own angle, oncoming ones facing us (2026-12-15) -------------------------------------------
def curve(lateral, k, far=95.0):
  """A lane line bending right (k > 0): lateral + k x^2."""
  return tuple(ModelPathPoint(float(x), lateral + k * x * x) for x in range(0, int(far) + 1, 5))


def test_road_heading_follows_the_road_and_the_lane_change():
  assert L2.road_heading_deg(0.0, 0.0, 20.0, False) == pytest.approx(0.0)
  right_bend = L2.road_heading_deg(0.05, 0.0, 20.0, False)
  assert right_bend == pytest.approx(-math.degrees(math.atan(0.05 / L2.Z_SCALE)))  # nose right, as the lines bend
  assert L2.road_heading_deg(-0.05, 0.0, 20.0, False) == pytest.approx(-right_bend)
  # moving right across the lanes turns its nose right; below the deadband or near standstill it does not
  assert L2.road_heading_deg(0.0, 1.0, 20.0, False) < -5.0
  assert L2.road_heading_deg(0.0, 0.1, 20.0, False) == 0.0
  assert L2.road_heading_deg(0.0, 1.0, 2.0, False) == 0.0
  # an oncoming car on that bend comes down it toward us: turned the same way (its body), measured from facing us
  assert L2.road_heading_deg(0.05, 0.0, -20.0, True) == pytest.approx(right_bend)
  assert L2.road_heading_deg(0.0, 1.0, -20.0, True) > 5.0
  assert abs(L2.road_heading_deg(5.0, 0.0, 20.0, False)) == L2.HEADING_MAX_DEG


def test_sprite_quad_is_the_box_unturned_and_tilts_its_far_side_up_turned():
  frame = L2.load_sprite_meta()[(1, 8)]
  depth = L2.scene_depth(20.0)
  (x0, y0), (x1, y1), (x2, y2), (x3, y3) = L2.sprite_quad(frame, 0.0, depth, 0.0)
  x, y, w, h = L2.sprite_rect(frame, 0.0, depth)
  assert (x0, y0, x2 - x0, y2 - y0) == pytest.approx((x, y, w, h)) and x1 == x0 and y3 == y0
  # nose left: its rear's right end is further away, so higher on the screen; a little narrower
  tl, bl, br, tr = L2.sprite_quad(frame, 0.0, depth, 15.0)
  assert tr[1] < tl[1] and br[1] < bl[1] and br[0] - bl[0] < w
  tl2, _, _, tr2 = L2.sprite_quad(frame, 0.0, depth, -15.0)
  assert tr2[1] > tl2[1]
  # the ground point under its rear stays where the car is
  gx, gy = L2.project_depth(0.0, depth)
  box = (frame.anchor_x, frame.anchor_y, 0.0, 0.0)
  assert L2.sprite_quad(frame, 0.0, depth, 15.0, box)[0] == pytest.approx((gx, gy))


def test_sprite_blend_sees_a_turned_car_from_further_round():
  frames_ = L2.load_sprite_meta()
  depth = L2.scene_depth(30.0)
  straight_on = L2.sprite_blend(frames_, 0.0, depth)[0][0]
  turned = L2.sprite_blend(frames_, 0.0, depth, 8.0)[0][0]
  assert straight_on.yaw_deg == 0.0 and turned.yaw_deg == 8.0


def test_cars_on_a_bend_turn_with_it_and_oncoming_ones_face_us():
  sm = L2.Layout2Smoother()
  lanes = (LaneMarking(offset=0.0, style="dashed", visible=True, model_points=curve(-1.8, 0.0015)),
           LaneMarking(offset=0.0, style="dashed", visible=True, model_points=curve(1.8, 0.0015)))
  ahead = (cam(1, "car", 40.0, 0.0 + 0.0015 * 1600), cam(2, "car", 40.0, -3.6 + 0.0015 * 1600, oncoming=True))
  view = frames(sm, [base_state(speed_kph=60.0, lanes=lanes, camera_objects=ahead)] * 30)
  by_key = {c.key: c for c in view.cars}
  slope = 2 * 0.0015 * 40.0
  expect = -math.degrees(math.atan(slope / L2.Z_SCALE))
  assert by_key["c1"].heading_deg == pytest.approx(expect, abs=0.5) and not by_key["c1"].oncoming
  assert by_key["c2"].oncoming and by_key["c2"].heading_deg == pytest.approx(expect, abs=0.5)
  # on a straight road they stay square to us
  straight_lanes = (lane(-1.8), lane(1.8))
  view = frames(L2.Layout2Smoother(), [base_state(speed_kph=60.0, lanes=straight_lanes, camera_objects=ahead)] * 30)
  assert all(abs(c.heading_deg) < 0.01 for c in view.cars)


def test_a_car_changing_lanes_turns_toward_where_it_goes():
  sm = L2.Layout2Smoother()
  straight_lanes = (lane(-1.8), lane(1.8))
  states = [base_state(speed_kph=60.0, lanes=straight_lanes,
                       camera_objects=(cam(1, "car", 30.0, 3.6 - 1.0 * i * 0.05),)) for i in range(40)]
  view = frames(sm, states)
  car = next(c for c in view.cars if c.key == "c1")
  assert car.heading_deg > 5.0, "moving left at 1 m/s at 60 km/h: its nose turns left"


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
@pytest.mark.parametrize("layout", [2, 3])
def test_turned_and_oncoming_cars_draw_and_leave_the_ego_drawn(renderer_class, layout):
  """Real raylib frames: a bend with a car ahead (turned with it), one changing lanes and an oncoming car and truck
  (fronts): no section fails, and the ego is still drawn under them (2026-12-15: a draw-loop variable once took the
  ego's lamp levels and its picture went missing whenever a car showed)."""
  from PIL import Image
  import io
  bend = tuple(LaneMarking(offset=0.0, style="dashed", visible=True, model_points=curve(lat, 0.0012))
               for lat in (-1.8, 1.8))
  objs = (cam(1, "car", 25.0, 0.75), cam(2, "car", 35.0, -3.6 + 1.47, oncoming=True),
          cam(3, "truck", 60.0, -3.6 + 4.32, oncoming=True), cam(4, "car", 18.0, 2.4))
  state = base_state(speed_kph=70.0, cruise_display_state="engaged", cruise_kph=90, lfa_active=True, lanes=bend,
                     camera_objects=objs, radar_points=(), detected_vehicles=())
  renderer = renderer_class()
  renderer.set_display_layout(layout)
  clock = iter(range(10_000))
  renderer._l2_now = lambda: float(next(clock)) * 0.05
  try:
    renderer.open(hidden=True)
    for _ in range(20):
      png = renderer.render_to_png_bytes(state)
    assert renderer._ambient_step_errors_logged == set()
    view = renderer._l2_view
    assert any(c.oncoming for c in view.cars) and any(abs(c.heading_deg) > 3.0 for c in view.cars)
    image = Image.open(io.BytesIO(png)).convert("RGB")
    ego = L2.car_box(0.0, L2.EGO_DEPTH, scale=L2.EGO_SPRITE_SCALE)
    light = sum(1 for y in range(int(ego.ground_y - ego.height), int(ego.ground_y), 2)
                for x in range(int(ego.center_x - ego.width / 2), int(ego.center_x + ego.width / 2), 2)
                if sum(image.getpixel((x, y))) > 450)
    assert light > 40, "the white ego is drawn"
  finally:
    renderer.close()
