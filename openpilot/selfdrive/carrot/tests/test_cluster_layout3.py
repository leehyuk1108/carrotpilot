"""HUD layout 3 (ClusterHudDisplayMode 3): the custom cluster v13.2 design."""
import math
import os
import sys
import types
from dataclasses import replace
from pathlib import Path

import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))

import cluster_layout2 as L2
import cluster_layout3 as L3
from cluster_config import CLUSTER_DISPLAY_MODE_LAYOUT3, cluster_display_layout
from cluster_models import (ClusterAlert, DetectedVehicle, HudAutoHold, HudRouteGuidance, HudVehicleInfo, ModelPathPoint, PhoneMediaInfo,
                            SimulatorInput)
from cluster_navi import safety_sign_ahead
from cluster_simulator import ClusterSimulator


def base_state(**changes):
  """A quiet frame: openpilot off, no signals, blind spots, camera or music unless the test sets them."""
  quiet = {"alert": None, "cruise_display_state": "off", "lfa_active": False, "left_signal": False,
           "right_signal": False, "left_blindspot": False, "right_blindspot": False, "lane_change": None,
           "safety_sign_type": None, "safety_sign_distance_m": None, "safety_sign_limit_kph": None,
           "phone_media": None}
  quiet.update(changes)
  return replace(ClusterSimulator().update(SimulatorInput(), 0.05), **quiet)


def test_display_mode_3_is_layout_3():
  assert CLUSTER_DISPLAY_MODE_LAYOUT3 == 3
  assert cluster_display_layout(3) == CLUSTER_DISPLAY_MODE_LAYOUT3


def test_a_speed_nobody_knows_is_not_zero():
  state = base_state(speed_kph=0., display_speed_kph=None)
  assert L3.speed_text(state) == "0"
  assert L3.speed_text(replace(state, speed_known=False)) == "--"


def sign_state(kind, distance=445, limit=None, **changes):
  return base_state(safety_sign_type=kind, safety_sign_distance_m=distance, safety_sign_limit_kph=limit, **changes)


def test_a_speed_camera_shows_its_limit():
  assert L3.safety_sign(base_state(speed_limit_kph=60)) is None, "a road limit alone draws no sign (as the design)"
  state = sign_state(1, 445, 80, speed_kph=87, display_speed_kph=87)
  assert L3.safety_sign(state) == L3.SafetySign(1, "limit", 445, 80, caption="과속단속")
  assert L3.overspeed(state)
  assert not L3.overspeed(replace(state, display_speed_kph=80.4, speed_kph=80.4))
  assert L3.safety_sign(replace(state, safety_sign_distance_m=0)) is None
  assert L3.safety_sign(state, is_metric=False).limit == 50
  # a camera kind without its limit: the camera alone, and nothing to be over
  bare = sign_state(7, 300, None, speed_kph=87, display_speed_kph=87)
  assert L3.safety_sign(bare) == L3.SafetySign(7, "enforce", 300, icon="camera", caption="이동식 단속")
  assert not L3.overspeed(bare)


def test_each_kind_gets_its_own_sign_like_the_navdy():
  section = L3.safety_sign(sign_state(4, 3240, 100))
  assert (section.style, section.limit, section.distance_m, section.caption) == ("limit", 100, 3240, "구간단속 중")
  assert L3.safety_sign(sign_state(0, 200, 60)).caption == "신호·과속"
  bus = L3.safety_sign(sign_state(9, 210))
  assert (bus.style, bus.label, bus.icon, bus.caption, bus.limit) == ("enforce", "BUS", "camera", "버스전용차로", None)
  assert L3.safety_sign(sign_state(6, 150)).icon == "signal"
  bump = L3.safety_sign(sign_state(22, 85, 35))
  assert (bump.style, bump.icon, bump.caption, bump.limit) == ("caution", "bump", "과속방지턱", None), \
    "a bump's set speed is not a limit"
  assert L3.safety_sign(sign_state(20, 300)).style == "caution"
  assert L3.safety_sign(sign_state(24, 900)).style == "info"
  assert L3.safety_sign(sign_state(14, 120)).style == "info"
  for kind in (21, 55, 56, 58, 62, 999):
    assert L3.safety_sign(sign_state(kind, 300)) is None, kind
  assert not L3.overspeed(sign_state(9, 210, speed_kph=120, display_speed_kph=120))


def test_every_listed_sign_is_well_formed():
  assert not set(L3.LIMIT_SIGNS) & set(L3.SIGNS)
  for kind, (style, label, icon, caption) in L3.SIGNS.items():
    assert style in ("enforce", "info", "caution"), kind
    assert icon in ("", "camera", "signal", "signal_v", "bump", "!"), kind
    assert label or icon, ("a sign needs a label or a pictogram", kind)
    assert len(label) <= 4 and len(caption) <= 9, kind


def test_warning_triangle_geometry():
  pts = L3.triangle_points(562.0, 175.0)
  assert pts == ((562.0, 103.0), (638.0, 235.0), (486.0, 235.0))
  inner = L3.triangle_points(562.0, 175.0, 11.0)
  assert inner[0][1] > 103.0 and inner[1][0] < 638.0 and inner[1][1] == pytest.approx(224.0)
  assert L3.triangle_width_at(562.0, 175.0, 90.0, 0.0) == 0.0
  assert L3.triangle_width_at(562.0, 175.0, 235.0, 0.0) == pytest.approx(152.0)


def test_camera_distance_and_sign_text_follow_the_design():
  assert L3.distance_text(445) == ("445", "m")
  assert L3.distance_text(999) == ("999", "m")
  assert L3.distance_text(1234) == ("1.2", "km")
  assert L3.distance_text(2400) == ("2.4", "km")
  assert L3.distance_text(100, is_metric=False) == ("328", "ft")
  assert L3.distance_text(1609, is_metric=False) == ("1.0", "mi")
  assert L3.limit_font_size("100") == 50.0 and L3.limit_font_size("80") == 58.0


def test_safety_sign_ahead_reads_carrot_man():
  def man(limit, dist, kind, **sign):
    return types.SimpleNamespace(xSpdLimit=limit, xSpdDist=dist, xSpdType=kind, **sign)
  # the HUD's own fields win: any kind, the posted limit as published
  assert safety_sign_ahead(man(0, 0, -1, sdiType=9, sdiDist=210, sdiSpeedLimit=0)) == (9, 210, None)
  assert safety_sign_ahead(man(84, 445, 1, sdiType=1, sdiDist=445, sdiSpeedLimit=80), 1.05) == (1, 445, 80)
  assert safety_sign_ahead(man(30, 96, 22, sdiType=22, sdiDist=96, sdiSpeedLimit=0)) == (22, 96, None)
  assert safety_sign_ahead(man(0, 0, -1, sdiType=-1, sdiDist=0, sdiSpeedLimit=0)) == (None, None, None)
  # a carrot_serv without them (sdiType -1, or no field at all): the camera xSpd* slows for
  # xSpdLimit is the target (posted limit x AutoNaviSpeedSafetyFactor): the sign shows the posted limit
  assert safety_sign_ahead(man(84, 445, 1), 1.05) == (1, 445, 80)
  assert safety_sign_ahead(man(80, 445, 1, sdiType=-1, sdiDist=0)) == (1, 445, 80)
  assert safety_sign_ahead(man(30, 120, 22)) == (None, None, None), "a bump's set speed is not a limit"
  assert safety_sign_ahead(man(0, 0, -1)) == (None, None, None)
  assert safety_sign_ahead(man(100, 2400, 4)) == (4, 2400, 100), "section enforcement: the distance left"
  assert safety_sign_ahead(None) == (None, None, None)
  assert safety_sign_ahead(man(80, 445, 1), 7.0) == (1, 445, 80), "a nonsense factor is ignored"


def test_gauge_and_gap_pills():
  assert L3.gauge_fraction(100) == 0.5 and L3.gauge_fraction(260) == 1.0 and L3.gauge_fraction(None) == 0.0
  on = base_state(cruise_display_state="engaged", cruise_kph=100, cruise_gap=3)
  assert L3.gap_pills(on) == (True, True, True, False)
  assert L3.gap_pills(replace(on, cruise_display_state="off")) == (False, False, False, False)
  rects = L3.pill_rects()
  assert rects[0][0] == L3.LEFT_X and abs(rects[-1][0] + rects[-1][2] - (L3.LEFT_X + L3.LEFT_W)) < 1e-6


def test_layout_matches_the_design_rhythm():
  # left group: top 96, rows 140 / 10+54 / 18+6 / 6+16 / 14+13 (design px), centred on the stage's middle
  assert L3.SPEED_CY == 166.0 and L3.CRUISE_CY == 273.0 and L3.BAR_Y == 318.0 and L3.PILL_Y == 360.0
  assert L3.CONTENT_Y == 9.0, "the 462 px design sits in the middle of the 480 px panel"
  above = L3.COVER_Y - (L3.CLOCK_CY + L3.STATUS_SIZE * 0.5)
  below = L3.DESIGN_H - (L3.COVER_Y + L3.MUSIC_H)
  assert abs(above - below) < 1e-6, "music block centred in the space under the clock"


def test_clock_is_12_hour_kst_without_am_pm():
  assert L3.clock_text(0.0) == "9:00"           # 1970-01-01 09:00 KST
  assert L3.clock_text(3 * 3600 + 61) == "12:01"
  assert L3.clock_text(4 * 3600) == "1:00"


def test_outside_temperature_reads_like_layout_2s_status_row():
  assert L3.outside_temp_text(base_state(vehicle_info=None)) is None
  assert L3.outside_temp_text(base_state(vehicle_info=HudVehicleInfo(fuel_percent=50.0))) is None
  assert L3.outside_temp_text(base_state(vehicle_info=HudVehicleInfo(outside_temp_c=float("nan")))) is None
  assert L3.outside_temp_text(base_state(vehicle_info=HudVehicleInfo(outside_temp_c=3.46))) == "3.5°C"
  assert L3.outside_temp_text(base_state(vehicle_info=HudVehicleInfo(outside_temp_c=-12.0))) == "-12.0°C"
  assert L3.outside_temp_text(base_state(vehicle_info=HudVehicleInfo(outside_temp_c=-0.04))) == "0.0°C", "no minus zero"


def test_fuel_reads_like_layout_2_and_colours_like_the_navdy_gauge():
  assert L3.fuel_percent(base_state(vehicle_info=None, fuel_gauge=None)) is None
  assert L3.fuel_percent(base_state(vehicle_info=HudVehicleInfo(fuel_percent=55.0), fuel_gauge=0.1)) == 55.0
  assert L3.fuel_percent(base_state(vehicle_info=None, fuel_gauge=0.42)) == pytest.approx(42.0), "fuelGauge fallback"
  assert L3.fuel_percent(base_state(vehicle_info=HudVehicleInfo(fuel_percent=float("nan")), fuel_gauge=None)) is None
  assert L3.fuel_percent(base_state(vehicle_info=HudVehicleInfo(fuel_percent=104.0))) == 100.0
  assert L3.fuel_ring_color(55.0) == L3.WHITE
  assert L3.fuel_ring_color(20.0) == L3.CAUTION_FILL, "yellow at 20 % and under"
  assert L3.fuel_ring_color(10.0) == L3.CAUTION_FILL
  assert L3.fuel_ring_color(9.9) == L3.DANGER, "red under 10 %"
  assert L3.fuel_text(54.5) == "55%" and L3.fuel_text(100.0) == "100%"


def test_fuel_pump_asset_is_the_symbols_pump_on_a_square():
  from PIL import Image
  path = Path(L3.__file__).resolve().parent / "assets" / "images" / "fuelpump_circle_pump.png"
  image = Image.open(path)
  assert image.mode == "RGBA" and image.width == image.height
  left, top, right, bottom = image.getbbox()
  inner = image.width * 0.5 * (1.0 - 0.163)
  assert left > image.width * 0.5 - inner and right < image.width * 0.5 + inner, "the pump only, no ring"


def test_arrival_card_sits_below_the_car_on_a_full_height_road():
  assert L3.ROUTE_CX == L3.DESIGN_W * 0.5
  assert L3.ROUTE_W <= 420.0, "compact: the traffic bar only as long as the arrival line needs"
  assert L3.ROUTE_Y + L3.ROUTE_H <= L3.DESIGN_H - 4.0
  assert L3.TBT_Y + L3.TBT_H + 150.0 <= L3.ROUTE_Y, "the scene between the turn pill and the arrival card"
  assert L3.ROUTE_CX + L3.ROUTE_W * 0.5 < L3.MUSIC_CX - L3.MUSIC_W * 0.5, "clear of the music column"
  assert L3.TRAFFIC_Y + L3.TRAFFIC_H <= L3.ROUTE_Y + L3.ROUTE_H - 8.0
  tyre_y = L3.SCENE_Y + L3.SCENE_SCALE * L2.project_depth(0.0, L2.EGO_DEPTH)[1]
  assert tyre_y + 12.0 < L3.ROUTE_Y + L3.CONTENT_Y
  near_y = L3.SCENE_Y + L3.SCENE_SCALE * L2.project(0.0, L2.ROAD_NEAR_M)[1]
  assert near_y >= L3.PANEL_H, "the road and markings must reach the bottom even behind the card"


def test_turn_pill_sits_at_the_top_centre():
  # centred over the road scene (which stays centred on the panel), no wider than it
  assert L2.SCENE_CENTER_X == L3.DESIGN_W * 0.5
  assert L3.TBT_MAX_W <= L2.SCENE_WIDTH * L3.SCENE_SCALE
  left, right = L3.DESIGN_W * 0.5 - L3.TBT_MAX_W * 0.5, L3.DESIGN_W * 0.5 + L3.TBT_MAX_W * 0.5
  # clear of the speed-camera column, the status row and the music
  assert L3.CAM_CX + 76.0 <= left
  assert right + 100.0 <= L3.MUSIC_CX - L3.MUSIC_W * 0.5
  assert L3.TBT_Y >= 8.0
  assert L3.CARD_FILL[3] == 255 and L3.CARD_FOOT_FILL[3] == 255
  # the next turn hangs under the pill's middle (user, 2026-12-12), clear of its rounded corners, in a darker tab
  assert L3.NEXT_TAB_W + 2 * L3.TBT_R <= L3.TBT_MIN_W
  assert L3.TBT_MIN_W < L3.TBT_MAX_W and L3.TBT_TEXT_MIN_W < L3.TBT_TEXT_MAX_W
  assert sum(L3.CARD_FOOT_FILL[:3]) < sum(L3.CARD_FILL[:3]), "the next-turn tab darker than the pill"
  # the alert banner (placed in panel px) moves to 10 px under the pill (design px, CONTENT_Y lower on the panel),
  # or under the tab, while navigating
  assert L3.ALERT_Y + L3.alert_nav_shift(False) == L3.TBT_Y + L3.TBT_H + L3.CONTENT_Y + 10.0
  assert L3.ALERT_Y + L3.alert_nav_shift(True) == L3.TBT_Y + L3.TBT_H + L3.NEXT_TAB_H + L3.CONTENT_Y + 10.0


def test_a_maneuver_only_main_text_is_not_a_road():
  """TMAP sends a turn with no road name as the maneuver alone: it showed twice, "우회전 / 우회전" (user, 2026-12-12)."""
  near = HudRouteGuidance(20, 2, "우회전", 1466, 327, "navdy", turn_type=13)
  assert L2.turn_road_and_label(near) == ("", "우회전")
  assert L2.turn_road_and_label(replace(near, main_text=" 우 회전 ")) == ("", "우회전")
  assert L2.turn_road_and_label(replace(near, main_text="")) == ("", "우회전")
  assert L2.turn_road_and_label(replace(near, main_text="  국제대로 ")) == ("국제대로", "우회전")
  ten = HudRouteGuidance(300, 1, "10시 방향 좌회전", turn_type=17)
  assert L2.turn_road_and_label(ten) == ("", L2.turn_label(1, 17)), "any maneuver wording is no road"


def test_shift_light_follows_our_navdys_stages():
  """Our Navdy's RpmShiftRenderer (2026-09): outer blocks orange from 4000, four from 4500, the middle red from 5000,
  all red blinking from 5500 (user, 2026-12-12)."""
  O, R = L3.SHIFT_ORANGE, L3.SHIFT_RED
  dark = (None,) * 5
  for rpm in (None, float("nan"), 0.0, 700.0, 3999.0):
    assert L3.shift_stage(rpm) == 0 and L3.shift_light(rpm, 0.0) == dark, rpm
  assert L3.shift_light(4000.0, 0.0) == L3.shift_light(4499.0, 0.0) == (O, None, None, None, O)
  assert L3.shift_light(4500.0, 0.0) == L3.shift_light(4999.0, 0.0) == (O, O, None, O, O)
  assert L3.shift_light(5000.0, 0.0) == L3.shift_light(5499.0, 0.0) == (O, O, R, O, O)
  assert L3.shift_light(5500.0, 0.05) == (R,) * 5
  assert L3.shift_light(5500.0, 0.25) == dark, "blinks"
  assert L3.shift_light(6800.0, 0.45) == (R,) * 5
  # at the HUD's 10 frames a second the blink is two frames on, two off
  frames = [L3.shift_light(6000.0, 100.0 + k * 0.1 + 0.01)[0] is not None for k in range(8)]
  assert frames == [True, True, False, False] * 2, frames


def test_shift_light_steps_down_only_well_under_a_threshold():
  """An rpm sitting on a threshold must not flicker the light: a stage drops 150 rpm under its threshold."""
  assert L3.shift_stage(4600.0, 0) == 2
  assert L3.shift_stage(4400.0, 2) == 2 and L3.shift_stage(4349.0, 2) == 1
  assert L3.shift_stage(3900.0, 1) == 1 and L3.shift_stage(3849.0, 1) == 0
  assert L3.shift_stage(5600.0, 1) == 4, "rising is immediate"
  assert L3.shift_stage(3000.0, 4) == 0, "an upshift drops straight to dark"
  assert L3.shift_stage(None, 3) == 0


def test_shift_light_comes_on_earlier_for_a_diesel():
  D = L3.SHIFT_RPMS_DIESEL
  assert [L3.shift_stage(rpm, 0, D) for rpm in (2999.0, 3000.0, 3400.0, 3800.0, 4200.0)] == [0, 1, 2, 3, 4]
  assert L3.shift_stage(2900.0, 1, D) == 1 and L3.shift_stage(2849.0, 1, D) == 0
  for diesel, stage in ((True, 2), (False, 0)):
    info = HudVehicleInfo(engine_rpm=3500.0, diesel=diesel)
    view = L3.Layout3Animator().update(base_state(vehicle_info=info), 10.0)
    assert view.shift == stage


def test_shift_light_holds_then_fades_after_an_upshift():
  anim = L3.Layout3Animator()

  def view(rpm, now):
    return anim.update(base_state(vehicle_info=HudVehicleInfo(engine_rpm=rpm)), now)
  assert view(700.0, 0.0).shift == 0
  v = view(5200.0, 0.1)
  assert v.shift == 3 and v.shift_alpha == 1.0
  for now in (0.2, 0.3, 0.38):  # the rpm fell to 3000 at 0.2: the last lit stage holds 0.3 s from its last frame
    v = view(3000.0, now)
    assert v.shift == 3 and v.shift_alpha == 1.0, now
  v = view(3000.0, 0.55)
  assert v.shift == 3 and 0.0 < v.shift_alpha < 1.0
  v = view(3000.0, 0.8)
  assert v.shift == 0 and v.shift_alpha == 0.0


def test_shift_light_sits_at_the_top_centre_and_under_the_turn_pill():
  blocks = L3.shift_blocks()
  assert len(blocks) == 5
  left, right = blocks[0][0], blocks[-1][0] + blocks[-1][2]
  assert math.isclose(left + right, L3.DESIGN_W) and math.isclose(right - left, L3.SHIFT_W)
  for (x, _y, w, h), (nx, *_rest) in zip(blocks, blocks[1:], strict=False):
    assert math.isclose(nx - (x + w), L3.SHIFT_GAP) and h == L3.SHIFT_H
  assert all(math.isclose(y + h * 0.5, L3.CLOCK_CY) for _, y, _, h in blocks), "on the clock's row"
  assert L3.shift_cy(0.0, False) + L3.SHIFT_H * 0.5 + L3.CONTENT_Y + 10.0 <= L3.ALERT_Y, "clear of the alert banner"
  for has_next in (False, True):
    top = L3.shift_cy(1.0, has_next) - L3.SHIFT_H * 0.5
    assert math.isclose(top, L3.TBT_Y + L3.TBT_H + (L3.NEXT_TAB_H if has_next else 0.0) + L3.SHIFT_NAV_GAP)
    # an alert banner takes the same spot (the light hides while it shows)
    assert math.isclose(L3.ALERT_Y + L3.alert_nav_shift(has_next), top + L3.CONTENT_Y)


def test_navigation_cards_fade_in_and_out():
  anim = L3.Layout3Animator()
  g = HudRouteGuidance(420, 1, "국제여객터미널", 19921, 1777, "navdy")
  idle = base_state()
  guiding = replace(idle, route_guidance=g)
  t = 0.0
  view = anim.update(idle, t)
  assert view.nav == 0.0 and view.guidance is None
  for _ in range(int(L3.NAV_FADE_S / 0.05) + 1):
    t += 0.05
    view = anim.update(guiding, t)
  assert view.nav == 1.0 and view.guidance is g
  # guidance ends: the last turn stays drawn while the card fades out
  t += 0.05
  view = anim.update(idle, t)
  assert 0.0 < view.nav < 1.0 and view.guidance is g
  for _ in range(int(L3.NAV_FADE_S / 0.05) + 1):
    t += 0.05
    view = anim.update(idle, t)
  assert view.nav == 0.0 and view.guidance is None


def test_clock_sits_in_the_top_right_corner_over_the_music_column():
  assert L3.CLOCK_RIGHT == L3.MUSIC_CX + L3.MUSIC_W * 0.5 == L3.DESIGN_W - 90.0
  clock_bottom = L3.CLOCK_CY + L3.STATUS_SIZE * 0.5
  assert L3.COVER_Y - clock_bottom >= 20.0, "room between the clock and the album cover under it"


def test_ambient_curtain_grows_holds_and_fades():
  assert L3.ambient_span(0.0) == (0.0, 1.0)
  grow, _ = L3.ambient_span(0.29)
  assert 700.0 < grow < 960.0, "ease-out: most of the way at half the growth time"
  assert L3.ambient_span(0.6) == (960.0, 1.0)
  assert L3.ambient_span(0.86)[1] == pytest.approx(0.5)
  assert L3.ambient_span(0.999)[1] < 0.01
  assert L3.LANE_CHANGE == (255, 255, 255, 255), "the turn-signal curtain is white"


def test_marquee_rests_then_scrolls_one_text_width_plus_gap():
  assert L3.marquee(300.0, 360.0, 5.0) is None, "a line that fits stays centred"
  width = 500.0
  duration = max(6.5, (width + 64.0) / 56.0)
  assert L3.marquee(width, 360.0, 0.1 * duration) == 0.0
  assert L3.marquee(width, 360.0, 0.57 * duration) == pytest.approx(-(width + 64.0) * 0.5, rel=1e-3)
  assert L3.marquee(width, 360.0, duration * 1.0001) == 0.0, "loops"


def test_collision_pulse_range_and_period():
  values = [L3.pulse_alpha(t / 100.0) for t in range(130)]
  assert min(values) == pytest.approx(0.22, abs=1e-3) and max(values) == pytest.approx(1.0, abs=1e-3)
  assert L3.pulse_alpha(0.3) == pytest.approx(L3.pulse_alpha(1.6))


def test_animator_holds_the_signal_side_through_a_blink_gap():
  anim = L3.Layout3Animator()
  on = base_state(left_signal=True)
  off = base_state(left_signal=False)
  t = 0.0
  for _ in range(10):
    t += 0.05
    view = anim.update(on, t)
  assert view.lane_side == "left" and view.lane_phase > 0.3
  phase = view.lane_phase
  t += 0.4
  view = anim.update(off, t)
  assert view.lane_side == "left" and view.lane_phase > phase, "the curtain keeps running through the dark half"
  t += 1.0
  view = anim.update(off, t)
  assert view.lane_side is None and view.lane_phase == 0.0
  view = anim.update(base_state(left_signal=True, right_signal=True), t + 0.05)
  assert view.lane_side is None, "hazards run no curtain"
  view = anim.update(base_state(lane_change="right"), t + 0.1)
  assert view.lane_side == "right"


def test_the_curtain_goes_when_the_driver_puts_the_signal_off():
  # 12/14-15, every lane change: lever off, the lane change still running and the dongle flashing the lamps for it
  # (obd_turn, folded into left_signal) kept the curtain on 2-5 s more while the car's own arrow had stopped
  anim = L3.Layout3Animator()
  t = 0.0
  for _ in range(20):
    t += 0.05
    view = anim.update(base_state(left_signal=True, lane_change="left"), t)
  assert view.lane_side == "left"
  held = base_state(left_signal=True, obd_turn="left", obd_turn_lit=True, lane_change="left")
  t += 0.5
  assert anim.update(held, t).lane_side == "left", "a gap in the lever is bridged"
  t += 0.3
  view = anim.update(held, t)
  assert view.lane_side is None and view.lane_phase == 0.0, "off 0.7 s after the lever"
  assert view.arrows == (True, False), "the arrow still shows the lamp the dongle lights"
  for _ in range(40):
    t += 0.05
    assert anim.update(held, t).lane_side is None
  assert anim.update(base_state(lane_change="left"), t + 0.05).lane_side is None, "the same change finishing"
  t += 0.1
  anim.update(base_state(), t)
  # a change the driver never signalled for (navigation's own) still runs the curtain, its hold too
  assert anim.update(base_state(lane_change="right"), t + 0.05).lane_side == "right"
  assert anim.update(base_state(right_signal=True, obd_turn="right", obd_turn_lit=False), t + 1.5).lane_side == "right"
  # the driver signalling again during a held change brings it back at once
  assert anim.update(base_state(right_signal=True, lane_change="right"), t + 1.55).lane_side == "right"


def test_lever_side_leaves_out_the_dongles_hold():
  assert L3.lever_side(base_state(left_signal=True)) == "left"
  assert L3.lever_side(base_state(left_signal=True, obd_turn="left")) is None
  assert L3.lever_side(base_state(left_signal=True, right_signal=True, obd_turn="right")) == "left"
  assert L3.lever_side(base_state(left_signal=True, right_signal=True)) is None
  assert L3.lever_side(base_state(lane_change="left")) is None


def test_animator_fades_bsd_and_engage_and_pulses_a_collision():
  anim = L3.Layout3Animator()
  t = 0.0
  view = anim.update(base_state(right_blindspot=True), t)
  for _ in range(3):
    t += 0.05
    view = anim.update(base_state(right_blindspot=True), t)
  assert 0.5 < view.bsd_right < 1.0 and view.bsd_left == 0.0, "0.24 s fade in"
  for _ in range(3):
    t += 0.05
    view = anim.update(base_state(right_blindspot=True), t)
  assert view.bsd_right == 1.0 and not view.collision
  t += 0.05
  view = anim.update(base_state(right_blindspot=True, right_signal=True), t)
  assert view.collision and view.bsd_right == pytest.approx(L3.pulse_alpha(t))
  t += 0.05
  view = anim.update(base_state(right_blindspot=True, left_signal=True), t)
  assert not view.collision, "signalling away from the occupied side"


def test_the_steering_wheel_is_green_while_openpilot_steers_white_while_it_could_and_grey_else():
  assert L3.wheel_color(base_state()) == L3.WHEEL_OFF
  assert L3.wheel_color(base_state(steer_assist="ready")) == L3.WHITE
  assert L3.wheel_color(base_state(steer_assist="on")) == L3.wheel_color(base_state(lfa_active=True)) == L3.ARROW_GREEN
  anim = L3.Layout3Animator()
  assert anim.update(base_state(), 0.0).wheel == L3.WHEEL_OFF
  between = anim.update(base_state(steer_assist="on"), 0.05).wheel
  assert L3.WHEEL_OFF[0] > between[0] > L3.ARROW_GREEN[0]
  for i in range(20):
    last = anim.update(base_state(steer_assist="on"), 0.1 + 0.05 * i).wheel
  assert last == L3.ARROW_GREEN


def test_our_way_has_the_color_of_who_drives():
  assert L3.way_kind(base_state(cruise_display_state="engaged", lfa_active=True)) == "engaged"
  assert L3.way_kind(base_state(lfa_active=True)) == L3.way_kind(base_state(steer_assist="on")) == "lateral"
  assert L3.way_kind(base_state(steer_assist="ready")) == "manual"
  assert [L3.way_by_hand(base_state(gear_text=gear)) for gear in ("D", "L", "P", "R", "N", None)] == [True, True, False, False, False, False]


def test_animator_fades_the_sign_out_with_its_last_value():
  anim = L3.Layout3Animator()
  cam = sign_state(1, 120, 80)
  shown = L3.SafetySign(1, "limit", 120, 80, caption="과속단속")
  t = 0.0
  for _ in range(6):
    t += 0.05
    view = anim.update(cam, t)
  assert view.sign == shown and view.sign_alpha == 1.0
  t += 0.05
  view = anim.update(base_state(), t)
  assert view.sign == shown and 0.0 < view.sign_alpha < 1.0
  for _ in range(4):
    t += 0.05
    view = anim.update(base_state(), t)
  assert view.sign is None and view.sign_alpha == 0.0


def test_animations_keep_real_time_at_the_hud_frame_rate():
  """At the default 10 FPS (0.1 s frames) the fades and the curtain run at the design's speed; a stall is bounded."""
  anim = L3.Layout3Animator()
  anim.update(base_state(), 0.0)
  view = anim.update(sign_state(1, 300, 80), 0.1)
  assert view.sign_alpha == pytest.approx(0.5)
  view = anim.update(sign_state(1, 300, 80, left_signal=True), 0.2)
  assert view.sign_alpha == 1.0
  assert anim.update(sign_state(1, 300, 80, left_signal=True), 0.3).lane_phase == pytest.approx(0.164)
  assert anim.update(sign_state(1, 300, 80, left_signal=True), 5.3).lane_phase == pytest.approx(0.164 + 0.82 * 0.25)


def test_the_sign_fades_over_the_background_opaque():
  assert L3.over_bg(L3.WHITE, 1.0) == L3.WHITE
  assert L3.over_bg(L3.SIGN_RING, 0.0) == L3.BG
  half = L3.over_bg(L3.WHITE, 0.5)
  assert half[3] == 255 and half[:3] == tuple(round((b + 255) / 2) for b in L3.BG[:3])
  assert L3.over_bg(L3.TEXT_MUTED, 1.0)[3] == 255 and L3.over_bg(L3.TEXT_MUTED, 1.0)[0] < 255


def test_music_needs_a_title_or_artist():
  assert L3.music(base_state(phone_media=None)) is None
  assert L3.music(base_state(phone_media=PhoneMediaInfo(title=" ", artist=""))) is None
  assert L3.music(base_state(phone_media=PhoneMediaInfo(title="CRASH", artist="ALLDAY PROJECT"))) == \
    ("CRASH", "ALLDAY PROJECT")


def test_gradient_stops():
  stops = ((0.0, (0, 0, 0, 0)), (0.5, (100, 100, 100, 100)), (1.0, (200, 200, 200, 200)))
  assert L3.stop_color(stops, -1.0) == (0, 0, 0, 0)
  assert L3.stop_color(stops, 0.25) == (50, 50, 50, 50)
  assert L3.stop_color(stops, 0.75) == (150, 150, 150, 150)
  assert L3.stop_color(stops, 2.0) == (200, 200, 200, 200)


@pytest.fixture
def renderer_class():
  pytest.importorskip("pyray")
  try:
    from cluster_renderer import ClusterUiRenderer
  except Exception as exc:  # the renderer needs openpilot's transformations and native helpers
    pytest.skip(f"renderer import unavailable: {exc}")
  return ClusterUiRenderer


def test_layout3_font_files_exist():
  import cluster_layout3_draw as D3
  for name, _full in D3.L3_FONT_FILES.values():
    assert (D3.WANTED_DIR / name).is_file(), name


def test_render_uses_layout3_for_display_mode_3(renderer_class):
  from cluster_config import CLUSTER_SCREEN_MODE_DEBUG, CLUSTER_SCREEN_MODE_DEFAULT
  renderer = object.__new__(renderer_class)
  renderer.screen_mode = CLUSTER_SCREEN_MODE_DEFAULT
  renderer.set_display_layout(3)
  calls = []
  renderer._turn_signal_lights = lambda state: (False, False)
  renderer._profile_start = lambda: 0.0
  renderer._profile_add = lambda *args: None
  renderer._draw_layout2 = lambda state: calls.append("layout2")
  renderer._draw_layout3 = lambda state: calls.append("layout3")
  renderer._draw_alert_overlay = lambda alert, **kw: calls.append("alert")
  renderer._clear_ambient_dashboard = lambda: calls.append("ambient")
  renderer._draw_ambient_dashboard = lambda state: calls.append("ambient")
  renderer._render_world = lambda state, lights: calls.append("world")
  renderer._draw_hud = lambda state, lights: calls.append("hud")
  renderer.render(base_state())
  assert calls == ["layout3"], "layout 3 draws its own alert banner"
  calls.clear()
  renderer.screen_mode = CLUSTER_SCREEN_MODE_DEBUG
  renderer.render(base_state())
  assert "layout3" not in calls, "the debug screens stay reachable"


def test_soft_shape_contours_lie_evenly_apart_and_run_clockwise():
  inner = L3.rounded_rect_contour(100.0, 50.0, 300.0, 80.0, 24.0, -1.0)
  outer = L3.rounded_rect_contour(100.0, 50.0, 300.0, 80.0, 24.0, 2.0)
  assert len(inner) == len(outer) == 4 * (L3.SOFT_SEGMENTS + 1)
  assert all(abs(math.dist(a, b) - 3.0) < 1e-9 for a, b in zip(inner, outer, strict=True)), "3 px apart everywhere"
  edge = L3.rounded_rect_contour(100.0, 50.0, 300.0, 80.0, 24.0)
  assert min(p[0] for p in edge) == 100.0 and max(p[1] for p in edge) == 130.0
  area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(edge, edge[1:] + edge[:1], strict=True))
  assert area > 0.0, "clockwise on screen (y down)"
  assert all(abs(math.dist(p, (0.0, 0.0)) - 5.0) < 1e-9 for p in L3.circle_contour(0.0, 0.0, 5.0))


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_layout3_alert_banner_is_large_and_soft_edged(renderer_class):
  """The user found layout 2's banner small and its outline jagged on the panel (2026-12-12). It is mode 4's."""
  import io
  from PIL import Image
  state = base_state(alert=ClusterAlert("핸들을 잡아 주세요", "운전자 주시가 필요합니다", size=1, status=1))
  renderer = renderer_class()
  renderer.set_display_layout(3)
  renderer.set_ar_mode(True)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]
  try:
    renderer.open(hidden=True)
    for _ in range(20):
      clock[0] += 0.05
      png = renderer.render_to_png_bytes(state)
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()
  image = Image.open(io.BytesIO(png)).convert("RGB")

  def amber(p):
    return p[0] > 180 and 120 < p[1] < 200 and p[2] < 110
  rows = [y for y in range(40, 260) if any(amber(image.getpixel((x, y))) for x in range(600, 1320, 2))]
  top, bottom = min(rows), max(rows)
  assert bottom - top >= L3.ALERT_H[(False, True)] - 4, ("a tall banner for the larger text", top, bottom)
  left = min(x for x in range(600, 960) if amber(image.getpixel((x, (top + bottom) // 2))))
  corner = {image.getpixel((x, y)) for x in range(left, left + 20) for y in range(top, top + 20)}
  assert len(corner) > 20, ("a soft corner blends the outline into the background and the fill", len(corner))


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_layout3_frames_are_supersampled_for_smooth_edges(renderer_class, monkeypatch):
  """User, 2026-12-12: anti-alias the whole screen. Layouts 2 and 3 draw at twice the panel's size and resolve down,
  so the speed sign's ring (an aliased raylib circle) gets blended edge pixels, and nothing moves or changes size."""
  import io
  import cluster_renderer as CR
  import numpy as np
  from PIL import Image
  state = sign_state(1, 300, 60)

  def frame(factor):
    monkeypatch.setattr(CR, "CLUSTER_LAYOUT2_SUPERSAMPLE", factor)
    renderer = renderer_class()
    renderer.set_display_layout(3)
    clock = [0.0]
    renderer._l2_now = lambda: clock[0]
    try:
      renderer.open(hidden=True)
      assert renderer._frame_supersample() == factor
      for _ in range(10):
        clock[0] += 0.05
        png = renderer.render_to_png_bytes(state)
      assert renderer._render_scale == 1.0, "the scale goes back after the frame"
    finally:
      renderer.close()
    return np.asarray(Image.open(io.BytesIO(png)).convert("RGB"), dtype=np.int16)

  plain, smooth = frame(1), frame(2)
  assert plain.shape == smooth.shape == (480, 1920, 3)
  assert np.abs(plain - smooth).mean() < 2.0, "the same picture, only the edges differ"

  def ring_edge(img):
    """Pixels part way between the ring's red and the dark background, left of the scene."""
    r, g, b = img[:, :700, 0], img[:, :700, 1], img[:, :700, 2]
    return int(((r > 40) & (r < 180) & (g < 50) & (b < 90) & (r > 2 * g)).sum())
  assert ring_edge(smooth) > 2 * ring_edge(plain) + 20, (ring_edge(plain), ring_edge(smooth))


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
@pytest.mark.parametrize("layout", [2, 3])
@pytest.mark.parametrize("factor", [1, 2])
def test_layouts_2_and_3_reach_the_panel_as_drawn_in_the_day_theme(renderer_class, monkeypatch, layout, factor):
  """User, 2026-12-12 noon drive: grey haze behind the album art and around the ego car and road. The frame's alpha
  was left under 255 where translucent glows and shadows were drawn, and the portrait upload (the frame the encoder
  gets) draws it over the theme's background, the day theme's white. The frame must be opaque, so the panel shows
  the picture exactly as drawn."""
  import io
  import cluster_renderer as CR
  import numpy as np
  from PIL import Image
  monkeypatch.setattr(CR, "CLUSTER_LAYOUT2_SUPERSAMPLE", factor)
  guide = HudRouteGuidance(130, 2, "국제대로", 38900, 2820, "navdy", turn_type=13)
  renderer = renderer_class(theme_mode="light")
  renderer.set_display_layout(layout)
  assert not renderer._current_theme().is_dark
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]
  try:
    renderer.open(hidden=True)
    state = None
    for _ in range(15):
      clock[0] += 0.1
      state = base_state(route_guidance=guide)
      renderer.render_to_png_bytes(state)
    image = renderer._render_to_image(state)
    try:
      alpha = np.frombuffer(CR.rl.ffi.buffer(image.data, image.width * image.height * 4), np.uint8)[3::4].copy()
    finally:
      CR.rl.unload_image(image)
    plain = np.asarray(Image.open(io.BytesIO(renderer.render_to_png_bytes(state))).convert("RGB"), dtype=np.int16)
    panel = Image.open(io.BytesIO(renderer.render_to_png_bytes(state, portrait_upload=True))).convert("RGB")
  finally:
    renderer.close()
  assert alpha.min() == 255, f"{(alpha < 255).mean() * 100:.1f} % of the frame is not opaque"
  # the portrait frame turned back to landscape, either way round
  turned = [np.asarray(panel.rotate(angle, expand=True), dtype=np.int16) for angle in (90, -90)]
  diff = min(np.abs(t - plain).sum(-1).max() for t in turned)
  assert diff <= 6, f"the panel's frame differs from the drawn one by up to {diff}"


def test_only_layouts_2_and_3_are_supersampled(renderer_class):
  renderer = renderer_class()
  for layout, factor in ((1, 1), (2, 2), (3, 2)):
    renderer.set_display_layout(layout)
    assert renderer._frame_supersample() == factor, layout


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_layout3_draws_the_lead_without_its_distance(renderer_class):
  """The user does not want the lead's distance over it on this layout (2026-12-12); layout 2 keeps it."""
  lead = DetectedVehicle("L1", 23.8, 0.94, source="radarState", primary=True, absolute_speed_kph=33.6, radar_track_id=39)
  state = base_state(speed_kph=40, display_speed_kph=40, detected_vehicles=(lead,))
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]
  texts = []
  draw_text = renderer._l3_text
  renderer._l3_text = lambda text, *args, **kwargs: (texts.append(text), draw_text(text, *args, **kwargs))[1]
  try:
    renderer.open(hidden=True)
    for _ in range(20):
      clock[0] += 0.05
      texts.clear()
      renderer.render_to_png_bytes(state)
    assert renderer._ambient_step_errors_logged == set()
    assert renderer._l2_view.lead is not None and any(car.lead for car in renderer._l2_view.cars), "the lead is drawn"
    assert texts and not any(str(t).endswith(" m") and "23" in str(t) for t in texts), texts
  finally:
    renderer.close()


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_layout3_turn_pill_fits_its_text_and_scrolls_a_long_road(renderer_class):
  """The pill was the scene's full width, mostly empty (user, 2026-12-12): it fits what it says, a maneuver with no road
  shows once, and a road too long for the column scrolls inside the pill like the song title."""
  import io
  from PIL import Image
  near = HudRouteGuidance(20, 2, "우회전", 1466, 327, "navdy", turn_type=13)
  road = replace(near, turn_distance_m=130, main_text="국제대로")
  mid = replace(road, main_text="청라커낼로329번길")
  long_road = replace(road, main_text="서울외곽순환고속도로 판교 방향 일산 방면 연결로")
  renderer = renderer_class()
  renderer.set_display_layout(3)
  renderer.set_ar_mode(True)                # the pill is mode 4's: beside a drawn road the turn stands bare
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]
  texts = []
  draw_text = renderer._l3_text
  renderer._l3_text = lambda text, *args, **kwargs: (texts.append(text), draw_text(text, *args, **kwargs))[1]

  def show(guidance, seconds):
    image = None
    for _ in range(int(round(seconds / 0.05))):
      clock[0] += 0.05
      texts.clear()
      image = Image.open(io.BytesIO(renderer.render_to_png_bytes(base_state(route_guidance=guidance)))).convert("RGB")
    return image

  try:
    renderer.open(hidden=True)
    w_near, w_road, w_mid, w_long = (renderer._l3_turn_target_w(g) for g in (near, road, mid, long_road))
    assert L3.TBT_MIN_W <= w_near <= w_road < w_mid < w_long <= L3.TBT_MAX_W, (w_near, w_road, w_mid, w_long)
    assert w_road <= L3.TBT_MAX_W - 150.0, "a short road makes a much narrower pill than the scene"
    assert {renderer._l3_turn_target_w(replace(road, turn_distance_m=d)) for d in (990, 500, 130, 90, 10)} == {w_road}, \
      "counting down never resizes the pill"

    show(near, 1.0)
    assert texts.count("우회전") == 1, texts
    assert renderer.__dict__["_l3_turn_width"][0] == w_near
    show(road, 1.0)
    assert texts.count("국제대로") == 1 and texts.count("우회전") == 1, texts
    assert renderer.__dict__["_l3_turn_width"][0] == w_road, "the width eases to the new road within a second"

    bg = L3.BG[:3]
    cy = int(L3.TBT_Y + L3.CONTENT_Y + L3.TBT_H * 0.5 - 14.0)
    x1 = int(L3.DESIGN_W * 0.5 + w_long * 0.5)
    column = (int(x1 - L3.TBT_PAD - L3.TBT_TEXT_MAX_W), cy - 14, int(x1 - L3.TBT_PAD), cy + 14)
    first = show(long_road, 2.5)
    assert texts.count(long_road.main_text) == 2, "scrolling: the line and its follow-on copy"
    second = show(long_road, 1.0)
    moved = sum(1 for y in range(column[1], column[3]) for x in range(column[0], column[2])
                if sum(abs(a - b) for a, b in zip(first.getpixel((x, y)), second.getpixel((x, y)), strict=True)) > 90)
    assert moved > 200, ("the long road scrolls", moved)

    def ink(image, box):
      return sum(1 for y in range(box[1], box[3]) for x in range(box[0], box[2])
                 if sum(abs(a - b) for a, b in zip(image.getpixel((x, y)), bg, strict=True)) > 60)
    assert ink(second, (x1 + 3, cy - 16, x1 + 120, cy + 16)) == 0, "nothing of it spills out of the pill"
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_layout3_draws_the_shift_light_from_the_engine_rpm(renderer_class):
  import io
  from PIL import Image
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]

  def frame(rpm, frames=3):
    image = None
    for _ in range(frames):
      clock[0] += 0.05
      state = base_state(speed_kph=62, display_speed_kph=62, vehicle_info=HudVehicleInfo(engine_rpm=rpm))
      image = Image.open(io.BytesIO(renderer.render_to_png_bytes(state))).convert("RGB")
    return image

  def colour_at(image, block):
    x, y, w, h = L3.shift_blocks()[block]
    return image.getpixel((int(x + w * 0.5), int(y + h * 0.5 + L3.CONTENT_Y)))

  def near(pixel, colour):
    return sum(abs(a - b) for a, b in zip(pixel, colour[:3], strict=True)) < 40

  bg = L3.BG[:3]
  try:
    renderer.open(hidden=True)
    idle = frame(700.0)
    assert all(near(colour_at(idle, i), bg) for i in range(5)), "dark at idle, not even the slots"
    low = frame(4200.0)
    assert near(colour_at(low, 0), L3.SHIFT_ORANGE) and near(colour_at(low, 4), L3.SHIFT_ORANGE)
    slot = colour_at(low, 2)
    assert not near(slot, L3.SHIFT_ORANGE) and 8 < sum(slot) - sum(bg) < 120, ("a faint slot", slot)
    high = frame(5200.0)
    assert near(colour_at(high, 1), L3.SHIFT_ORANGE) and near(colour_at(high, 2), L3.SHIFT_RED)
    after = frame(3000.0, frames=4)  # 0.2 s after the drop: still held
    assert near(colour_at(after, 2), L3.SHIFT_RED)
    gone = frame(3000.0, frames=12)
    assert all(near(colour_at(gone, i), bg) for i in range(5)), "faded out"
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_an_alert_over_a_drawn_road_stands_under_our_car_without_a_box(renderer_class):
  """In the arrival card's place, with nothing of the road ahead, the lanes and the shift light hidden (user, 2026-12-29); in R
  over the car, for the distance behind it is down there."""
  import io
  import numpy as np
  from PIL import Image
  guide = HudRouteGuidance(130, 2, "국제대로", 38900, 2820, "navdy", turn_type=13)
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]

  def frame(status=None, guidance=guide, detail="운전자 주시가 필요합니다", frames=25, **changes):
    alert = None if status is None else ClusterAlert("핸들을 잡아 주세요", detail, size=1, status=status)
    for _ in range(frames):
      clock[0] += 0.05
      state = base_state(route_guidance=guidance, alert=alert, vehicle_info=HudVehicleInfo(engine_rpm=5200.0), **changes)
      png = renderer.render_to_png_bytes(state)
    return np.asarray(Image.open(io.BytesIO(png)).convert("RGB")).astype(int)

  def rows(image, test, x0=700, x1=1220):
    return np.flatnonzero(test(image[:, x0:x1]).any(axis=1))

  def white(pixels):
    return pixels.min(axis=-1) > 225

  try:
    renderer.open(hidden=True)
    plain, shown, bare = frame(), frame(0), frame(0, guidance=None)
    alone, critical, reverse = frame(0, detail=""), frame(2), frame(2, guidance=None, gear_text="R")
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()
  assert np.abs(shown - plain)[:345].max() <= 2, "the road, the lanes, our car and the shift light stay as they are"
  green = (plain[395:465, 760:1160, 1] > 180) & (plain[395:465, 760:1160, 0] < 90)
  assert green.sum() + white(plain[395:465, 760:1160]).sum() > 100, "the arrival"
  bar = int(L3.TRAFFIC_Y + L3.TRAFFIC_H * 0.5 + L3.CONTENT_Y)
  assert np.abs(shown[bar, 765:800] - L3.BG[:3]).max() < 12, "no card and no bar while the alert is there"
  title = L3.alert_low_cy(1.0, False)
  words = rows(shown[380:], white) + 380
  assert title - 22 < words.min() < title - 8 and words.max() < L3.PANEL_H - 8
  assert (rows(bare[380:], white) + 380).min() > words.min() + 8, "lower while our car is"
  middle = rows(alone[380:], white) + 380
  assert (middle.min() + middle.max()) * 0.5 == pytest.approx(L3.alert_low_cy(1.0, True), abs=5.0)
  red = critical[int(title), 700:1220]
  assert ((red[:, 0] > 220) & (red[:, 1] < 110)).sum() > 10 and critical[460, 560, 0] > shown[460, 560, 0] + 10, "red around it"
  top = rows(reverse[:330], white, 830, 1100)
  assert top.min() > 80 and np.abs(top - L3.ALERT_REVERSE_CY).min() < 10
  assert not white(reverse[400:, 700:1220]).any()


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_layout3_draws_every_section(renderer_class):
  """Real raylib frames (Mac/Linux desktop): no section fails; speed, sign, music, curtain and washes show up."""
  import io
  from PIL import Image
  music = PhoneMediaInfo(title="밤하늘을 가로지르는 아주 긴 노래 제목입니다", artist="아이유 (IU)", is_playing=True)
  state = base_state(speed_kph=87, display_speed_kph=87, cruise_kph=100, cruise_display_state="engaged", lfa_active=True,
                     cruise_gap=3, safety_sign_type=1, safety_sign_distance_m=445, safety_sign_limit_kph=80,
                     phone_media=music, vehicle_info=HudVehicleInfo(outside_temp_c=-3.5),
                     left_signal=True, right_blindspot=True)
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]
  try:
    renderer.open(hidden=True)
    for _ in range(30):
      clock[0] += 0.05
      renderer.render_to_png_bytes(state)
    image = Image.open(io.BytesIO(renderer.render_to_png_bytes(state))).convert("RGB")
    assert renderer._ambient_step_errors_logged == set()
    bg = L3.BG[:3]

    def ink(box):
      x0, y0, x1, y1 = box
      return sum(1 for y in range(y0, y1, 2) for x in range(x0, x1, 2)
                 if sum(abs(a - b) for a, b in zip(image.getpixel((x, y)), bg, strict=True)) > 120)
    assert ink((180, 110, 370, 240)) > 300, "speed digits"
    red = sum(1 for y in range(110, 240, 2) for x in range(180, 370, 2)
              if (lambda p: p[0] > 200 and p[1] < 140 and p[2] < 150)(image.getpixel((x, y))))
    assert red > 300, "overspeed: the speed is red above the camera's limit"
    assert ink((500, 110, 625, 240)) > 300, "camera sign"
    assert ink((1470, 320, 1830, 395)) > 200, "music title and artist"
    assert image.getpixel((600, 2))[0] > 160, "the white curtain along the top of the left half"
    assert image.getpixel((1400, 2))[0] < 60, "no curtain on the right half"
    r, g, b = image.getpixel((1915, 240))
    assert r > 120 and b < 60, ("the orange blind-spot wash on the right", (r, g, b))
    assert max(image.getpixel((300, 476))) < 40, "nothing along the bottom while engaged"
    green = lambda p: p[1] > 150 and p[0] < 110 and p[2] < 140
    assert sum(green(image.getpixel((x, y))) for y in range(260, 305) for x in range(225, 320)) > 150, "the set speed is green while engaged"
    assert sum(green(image.getpixel((x, y))) for y in range(255, 310) for x in range(368, 422)) > 300, "the steering wheel, too"

    # a quiet frame (no blind-spot wash on the right): the clock in the top right corner, the temperature beside it
    quiet = base_state(phone_media=music, vehicle_info=HudVehicleInfo(outside_temp_c=-3.5, fuel_percent=55.0))
    for _ in range(30):
      clock[0] += 0.05
      renderer.render_to_png_bytes(quiet)
    image = Image.open(io.BytesIO(renderer.render_to_png_bytes(quiet))).convert("RGB")
    assert ink((1720, 30, 1832, 75)) > 80, "the clock in the top right corner"
    assert ink((1570, 35, 1712, 78)) > 60, "the outside temperature left of the clock"
    assert ink((1836, 0, 1920, 120)) == 0, "nothing right of the music column's edge"
    assert ink((700, 20, 1300, 80)) == 0, "the top centre is empty now"
    assert ink((1400, 30, 1565, 82)) > 60, "the fuel ring and level left of the temperature"

    def coloured(box, test):
      x0, y0, x1, y1 = box
      return sum(1 for y in range(y0, y1) for x in range(x0, x1) if test(image.getpixel((x, y))))
    ring_box = (1400, 30, 1565, 82)
    assert coloured(ring_box, lambda p: p[0] > 200 and p[1] > 150 and p[2] < 90) == 0, "no yellow at 55 %"
    for fuel, test, what in ((15.0, lambda p: p[0] > 200 and p[1] > 150 and p[2] < 90, "yellow at 15 %"),
                             (6.0, lambda p: p[0] > 200 and p[1] < 110 and p[2] < 110, "red at 6 %")):
      low = replace(quiet, vehicle_info=HudVehicleInfo(outside_temp_c=-3.5, fuel_percent=fuel))
      image = Image.open(io.BytesIO(renderer.render_to_png_bytes(low))).convert("RGB")
      assert coloured(ring_box, test) > 5, what
    renderer.render_to_png_bytes(replace(state, alert=ClusterAlert(text1="핸들을 잡아주세요", status=2, size=1)))
    assert renderer._ambient_step_errors_logged == set()

    # the middle: layout 2's road scene with the ego car at the bottom, centred on the panel
    assert ink((890, 330, 1030, 430)) > 300, "the ego car in the middle"
    assert abs(ink((850, 330, 960, 430)) - ink((960, 330, 1070, 430))) < 80, "the ego car centred on x 960"
    pill = (int(L3.DESIGN_W * 0.5 - L3.TBT_MAX_W * 0.5), int(L3.TBT_Y + L3.CONTENT_Y),
            int(L3.DESIGN_W * 0.5 + L3.TBT_MAX_W * 0.5), int(L3.TBT_Y + L3.TBT_H + L3.CONTENT_Y))
    assert ink(pill) < 100, "no turn pill without guidance"
    # The same car must stay anchored throughout the fade. Exclude the moving dashed lines at its sides.
    car_box = (905, 250, 1015, 377)
    car_pixels = image.crop(car_box).tobytes()
    guide = HudRouteGuidance(420, 1, "국제여객터미널", 19921, 1777, "navdy", turn_type=12, next_turn_type=13,
                             next_gap_m=150, traffic_total_m=25000,
                             traffic=((5000, "G"), (9000, "O"), (12500, "R"), (25000, "G")))
    for _ in range(20):
      clock[0] += 0.05
      png = renderer.render_to_png_bytes(replace(quiet, route_guidance=guide))
      assert Image.open(io.BytesIO(png)).convert("RGB").crop(car_box).tobytes() == car_pixels
    image = Image.open(io.BytesIO(renderer.render_to_png_bytes(replace(quiet, route_guidance=guide)))).convert("RGB")
    assert renderer._ambient_step_errors_logged == set()
    x, cy, text = int(L3.TURN_X), int(L3.TURN_ICON_CY), int(L3.TURN_TEXT_X)
    assert ink((x, cy - 32, x + int(L3.TURN_ICON), cy + 32)) > 100, "the turn icon under the status row"
    assert ink((text, int(L3.TURN_CY) - 22, text + 110, int(L3.TURN_CY) + 22)) > 120, "the distance"
    under, after = int(L3.TURN_ROAD_CY), int(L3.TURN_NEXT_CY)
    assert ink((text, under - 12, text + 100, under + 14)) > 60, "the road under it"
    assert ink((int(L3.TURN_RIGHT) - 90, after - 12, int(L3.TURN_RIGHT), after + 14)) > 40, "and the turn after it"
    assert image.getpixel((x + 40, cy + 42)) == bg, "no card under them"
    assert ink((1180, 0, 1390, 90)) == 0, "nothing left of the status row"
    assert ink((1500, int(L3.TURN_BOTTOM) + 2, 1800, int(L3.MUSIC_TURN_Y) - 2)) == 0, "the music is clear of it"
    # the arrival card at the bottom centre: its text, and the traffic bar with green, orange and red sections
    route_x0 = int(L3.ROUTE_CX - L3.ROUTE_W * 0.5)
    text_cy = int(L3.ROUTE_TEXT_CY + L3.CONTENT_Y)
    assert ink((route_x0 + 30, text_cy - 12, route_x0 + int(L3.ROUTE_W) - 30, text_cy + 12)) > 80, "the arrival line"
    bar_y = int(L3.TRAFFIC_Y + L3.TRAFFIC_H * 0.5 + L3.CONTENT_Y)
    row = [image.getpixel((x, bar_y)) for x in range(route_x0 + 24, route_x0 + int(L3.ROUTE_W) - 24)]
    assert any(p[1] > 150 and p[0] < 120 for p in row), "a free (green) stretch"
    assert any(p[0] > 200 and p[1] < 110 for p in row), "a jammed (red) stretch"
    assert any(p[0] > 200 and 120 < p[1] < 200 and p[2] < 100 for p in row), "a slow (orange) stretch"
    assert ink(car_box) > 300, "the ego car stays above the arrival card"
    assert ink((1575, 200, 1725, 340)) > 300, "the music cover stays, under the turn"

    def frame(kind, limit=None):
      sign = replace(state, safety_sign_type=kind, safety_sign_distance_m=300, safety_sign_limit_kph=limit,
                     left_signal=False, right_blindspot=False)
      for _ in range(8):
        clock[0] += 0.05
        renderer.render_to_png_bytes(sign)
      return Image.open(io.BytesIO(renderer.render_to_png_bytes(sign))).convert("RGB")

    def count(img, test, box=(486, 95, 640, 245)):
      return sum(1 for y in range(box[1], box[3], 2) for x in range(box[0], box[2], 2) if test(img.getpixel((x, y))))
    yellow = count(frame(22), lambda p: p[0] > 220 and p[1] > 160 and p[2] < 60)
    assert yellow > 400, ("a bump is a yellow warning triangle", yellow)
    blue = count(frame(24), lambda p: p[2] > 200 and p[0] < 80)
    assert blue > 150, ("a tunnel is a blue sign", blue)
    bus = frame(9)
    assert count(bus, lambda p: p[0] > 200 and p[1] < 60) > 150, "a bus lane camera has the red ring"
    assert count(bus, lambda p: sum(p) < 90, (520, 150, 605, 200)) > 40, "and a dark label inside"
    assert count(bus, lambda p: sum(p) > 300, (470, 315, 655, 345)) > 30, "the caption under the distance"
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()


@pytest.mark.parametrize("width", [0.0, L3.TBT_MIN_W, 407.5, 532.0, L3.TBT_MAX_W])
def test_turn_arrows_stay_at_the_turn_pill_midline(width):
  assert (L3.ARROW_W, L3.ARROW_H) == (56, 48)
  tips = []
  for side in ("left", "right"):
    cx, cy = L3.arrow_cx(side, width), L3.ARROW_CY
    assert cy == L3.TBT_Y + L3.TBT_H / 2 == 57
    if width <= 407.5:
      assert cx == (690 if side == "left" else 1230)
    head, (x, y, w, h) = L3.arrow_shape(side, width)
    xs = [p[0] for p in head] + [x, x + w]
    ys = [p[1] for p in head] + [y, y + h]
    assert max(xs) - min(xs) == pytest.approx(L3.ARROW_W) and max(ys) - min(ys) == pytest.approx(L3.ARROW_H)
    assert min(abs(px - L3.DESIGN_W / 2) for px in xs) >= width / 2 + 34.0
    assert min(abs(px - L3.DESIGN_W / 2) for px in xs) > max(L3.NEXT_TAB_W, L3.SHIFT_W) / 2
    assert min(xs) > L3.LEFT_X + L3.LEFT_W + 40 and max(xs) < L3.MUSIC_CX - L3.MUSIC_W * 0.5 - 40
    assert min(ys) >= 0 and (min(ys) + max(ys)) / 2 == pytest.approx(cy)
    tip = head[0][0]
    assert (tip < x) if side == "left" else (tip > x + w), "pointing out"
    tips.append(tip)
  assert sum(tips) == pytest.approx(L3.DESIGN_W), "mirror images"


def test_alerts_clear_the_lamp_row_even_during_entry_and_navigation_fades():
  assert L3.alert_top(L3.ALERT_MIN_W, 0.0, False) == L3.ALERT_Y
  for has_next in (False, True):
    for nav in (0.0, 0.25, 0.5, 0.75, 1.0):
      top = L3.alert_top(665.0, nav, has_next)
      assert top - 10.0 - L3.ALERT_LINE_W_CRITICAL > L3.ARROW_CY + L3.CONTENT_Y + L3.ARROW_H / 2
    assert L3.alert_top(665.0, 1.0, has_next) == L3.ALERT_Y + L3.alert_nav_shift(has_next)


def test_turn_arrows_flash_with_the_signal():
  a = L3.Layout3Animator()
  quiet = a.update(base_state(), 0.0)
  assert quiet.arrows == (False, False)
  views = [a.update(base_state(right_signal=True), 0.05 + i * 0.05) for i in range(16)]
  assert views[0].arrows == (False, True) and not any(v.arrows[0] for v in views)
  assert {v.arrows[1] for v in views} == {True, False}
  obd = a.update(base_state(left_signal=True, obd_turn="left", obd_turn_lit=True), 2.0)
  assert obd.arrows == (True, False)


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
@pytest.mark.parametrize("missing_symbol", [False, True])
def test_layout3_draws_a_lit_turn_arrow_in_green_and_nothing_while_dark(renderer_class, monkeypatch, tmp_path, missing_symbol):
  import io
  import numpy as np
  from PIL import Image
  import cluster_layout3_draw as D3
  if missing_symbol:
    monkeypatch.setattr(D3, "ICON_DIR", tmp_path)
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]

  def green(img, side, beside=0.0):
    cx, cy = L3.arrow_cx(side, 0.0, beside), L3.arrow_cy(beside)
    x = int(cx - L3.ARROW_W / 2)
    y = int(L3.CONTENT_Y + cy - L3.ARROW_H / 2)
    box = img[y:y + int(L3.ARROW_H), x:x + int(L3.ARROW_W)]
    return (box[..., 1] > 160) & (box[..., 0] < 120) & (box[..., 2] < 140)

  def frame(t, **changes):
    clock[0] = t
    png = renderer.render_to_png_bytes(base_state(**changes))
    return np.asarray(Image.open(io.BytesIO(png)).convert("RGB"))

  try:
    renderer.open(hidden=True)
    lit = frame(0.05, left_signal=True)
    symbol = renderer._l3_icons["arrowshape_right_fill.png"]
    assert (symbol is None) == missing_symbol
    dark = frame(0.50, left_signal=True)
    frame(0.60)
    both = frame(0.65, hazard_lights=True)
    warning = ClusterAlert("전방을 주시하고 운전대를 잡으세요", "주변 교통 상황을 확인하세요", status=2, size=2)
    frame(0.70, alert=warning)
    wide = frame(0.95, alert=warning, hazard_lights=True)
    for side in ("left", "right"):
      assert green(wide, side).mean() > 0.40
    guide = HudRouteGuidance(420, 1, "서울외곽순환고속도로 판교 방향 일산 방면 연결로", 19921, 1777, "navdy")
    for i in range(12):
      frame(1.0 + i * 0.05, route_guidance=guide)
    guided = frame(1.65, route_guidance=guide, hazard_lights=True)
    for side in ("left", "right"):
      assert green(guided, side, 1.0).mean() > 0.40
    assert renderer._l3_icons["arrowshape_right_fill.png"] is symbol
  finally:
    renderer.close()
  assert green(lit, "left").mean() > 0.40 and not green(lit, "right").any()
  assert not green(dark, "left").any(), "dark between flashes (0.45 s in)"
  left, right = green(both, "left"), green(both, "right")
  assert left.mean() > 0.40 and left[:, :5].sum() < left[:, -5:].sum(), "tip faces left"
  assert (left != right[:, ::-1]).mean() < 0.03, "hazards mirror the same shape"


def test_deceleration_badge_shows_only_a_visible_reduction():
  state = base_state(cruise_display_state="engaged", cruise_kph=100, cruise_deceleration=(83, "VTURN"))
  assert L3.deceleration_badge(state) == (83, "VTURN")
  assert L3.deceleration_badge(state, False) == (52, "VTURN")
  assert L3.deceleration_badge(replace(state, cruise_deceleration=(99, "CAM")), False) is None  # both 62 mph
  for mode in ("off", "paused"):
    assert L3.deceleration_badge(replace(state, cruise_display_state=mode)) is None
  for target in (None, (100, "ROAD"), (105, "ROAD"), (0, "TURN"), (float("nan"), "CAM"), (80, "")):
    assert L3.deceleration_badge(replace(state, cruise_deceleration=target)) is None


@pytest.mark.parametrize("fps", (20, 30, 60))
def test_deceleration_fades_only_on_presence_and_reverses_without_resetting(fps):
  anim = L3.Layout3Animator()
  off = base_state(cruise_display_state="engaged", cruise_kph=120)
  on = replace(off, cruise_deceleration=(98, "VTURN"))
  assert anim.update(off, 0.0).target is None
  n = math.ceil(fps * L3.TARGET_IN_S)
  entering = [anim.update(on, i / fps).target_progress for i in range(1, n + 1)]
  assert 0 < entering[0] < 1 and entering == sorted(entering) and entering[-1] == pytest.approx(1)
  switched = anim.update(replace(on, cruise_deceleration=(85, "CAM")), (n + 1) / fps)
  assert switched.target == (85, "CAM") and switched.target_progress == 1
  leaving = anim.update(off, (n + 2) / fps)
  assert leaving.target == switched.target and 0 < leaving.target_progress < 1
  back = anim.update(on, (n + 3) / fps)
  assert back.target == (98, "VTURN") and back.target_progress > leaving.target_progress
  end = anim.update(off, (n + 3) / fps + L3.TARGET_OUT_S + 0.005)
  assert end.target is None and end.target_progress == 0


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_deceleration_draws_white_speed_and_orange_reason_above_the_speed(renderer_class):
  import io
  import numpy as np
  from PIL import Image
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]
  state = base_state(cruise_display_state="engaged", cruise_kph=120)

  def frame(t, target):
    clock[0] = t
    png = renderer.render_to_png_bytes(replace(state, cruise_deceleration=target))
    return np.asarray(Image.open(io.BytesIO(png)).convert("RGB"))

  try:
    renderer.open(hidden=True)
    bare = frame(0.0, None)
    entering = frame(0.15, (110, "SECTION"))
    shown = frame(0.30, (110, "SECTION"))
    leaving = frame(0.42, None)
    cleared = frame(0.56, None)
    assert not renderer._ambient_step_errors_logged
  finally:
    renderer.close()
  y, x = int(L3.TARGET_CY + L3.CONTENT_Y), int(L3.LEFT_CX)
  box = shown[y - 16:y + 13, x - 110:x + 110]
  assert (box.min(axis=2) > 220).sum() > 200
  assert ((box[..., 0] > 220) & (box[..., 2] < 70)).sum() > 650

  def white(img):
    return int(img[y - 16:y + 13, x - 110:x + 110, 2].max())

  assert white(bare) < white(entering) < white(shown) and white(shown) > white(leaving) > white(cleared)
  for img in (entering, shown, leaving, cleared):
    assert np.array_equal(img[y + 18:450, 90:450], bare[y + 18:450, 90:450]), "the speed under it and all below stay as they are"
  assert np.array_equal(cleared[:450, 90:450], bare[:450, 90:450])


def test_pedals_stay_together_left_of_the_centred_set_speed():
  assert L3.PEDAL_CY == L3.CRUISE_CY
  for speed in (88, 120, 188):
    brake, accel = L3.pedals(base_state(cruise_display_state="engaged", cruise_kph=speed))
    assert (brake.name, accel.name) == ("brake", "accelerator")
    assert brake.cx - L3.PEDAL_R == L3.LEFT_X
    assert accel.cx - brake.cx - 2 * L3.PEDAL_R == 6
    assert accel.cx + L3.PEDAL_R <= L3.LEFT_CX - 60, "reserve 120 px for the centred digits"


def test_pedals_show_what_openpilot_does_as_navdy_does():
  engaged = {"cruise_display_state": "engaged", "cruise_kph": 100}
  assert L3.pedals(base_state(long_actuator="brake", long_actuator_level=0.5)) == (), "only while openpilot drives"
  brake, accel = L3.pedals(base_state(**engaged, long_actuator="brake", long_actuator_level=0.21, brake_lights=False))
  # Navdy v193: 0xFF8A00 at 175 + 55 x 0.21 while the lamps are dark, 0xFF3B30 while lit or not reported
  assert brake.disc == (255, 138, 0, 175 + 12) and brake.icon_alpha == 1.0
  assert accel.disc is None and accel.icon_alpha == pytest.approx(180 / 255)
  for lamps in (True, None):
    lit, _ = L3.pedals(base_state(**engaged, long_actuator="brake", long_actuator_level=0.8, brake_lights=lamps))
    assert lit.disc == (255, 59, 48, 175 + 44)
  _, gas = L3.pedals(base_state(**engaged, long_actuator="accelerator", long_actuator_level=3.0))
  assert gas.disc == (47, 140, 255, 230), "full strength at 1 m/s² and over"
  coast = L3.pedals(base_state(**engaged, long_actuator="coast"))
  assert all(p.disc is None and p.icon_alpha < 1.0 for p in coast)


def test_navdy_pedal_icons_exist():
  import cluster_layout3_draw as D3
  for name in ("brake", "accelerator"):
    assert (D3.ICON_DIR / f"navdy_{name}_pedal.png").is_file()


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_timed_navigation_signal_stays_above_speed_and_expires_on_a_reused_frame(renderer_class):
  import io
  import numpy as np
  from PIL import Image
  from cluster_models import HudTrafficSignal

  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [10.0]
  renderer._l2_now = lambda: clock[0]
  state = base_state(display_speed_kph=128, cruise_kph=130, cruise_display_state="engaged", hazard_lights=True)

  def frame(signal):
    png = renderer.render_to_png_bytes(replace(state, nav_signal=signal))
    return np.asarray(Image.open(io.BytesIO(png)).convert("RGB"))

  try:
    renderer.open(hidden=True)
    frame(None)
    original = frame(None)
    for lamp in ("red", "green", "left", "right", "uturn"):
      signal = HudTrafficSignal(lamp, 115, 10.0)
      image = frame(signal)
      y, x = np.where(np.any(image != original, axis=-1))
      assert min(x) >= L3.LEFT_X and max(x) < L3.LEFT_X + L3.LEFT_W
      assert min(y) > 6 and max(y) < L3.CONTENT_Y + 96, "clear of the speed and the top warning strip"
      r, g, b = image[30:80, 155:300].transpose(2, 0, 1)
      colors = (r > 200) & (g < 100) if lamp == "red" else (g > 175) & (r < 120)
      assert colors.sum() > 160
      assert abs(np.where(colors)[1].mean() + 155 - {"red": 181, "green": 275}.get(lamp, 228)) < 6
      assert (image[30:82, 310:390, 0] > 190).sum() > 80
    clock[0] = 12.5
    assert np.array_equal(frame(signal)[:100, :440], frame(None)[:100, :440])
    assert not renderer._ambient_step_errors_logged
  finally:
    renderer.close()


def test_auto_hold_reads_the_cars_hold_session():
  from types import SimpleNamespace as NS
  def cs(**session):
    return NS(autoHoldSession=NS(**{"valid": True, "active": False, "elapsedS": 0.0, "epbTransferred": False, **session}))
  assert L2.auto_hold_from_car_state(cs(active=True, elapsedS=23.5)) == HudAutoHold(23.5)
  assert L2.auto_hold_from_car_state(cs(epbTransferred=True, elapsedS=121.0)) == HudAutoHold(121.0, True)
  assert L2.auto_hold_from_car_state(cs()) is None                                   # nothing held
  assert L2.auto_hold_from_car_state(cs(valid=False, active=True, elapsedS=5.0)) is None   # car does not report it
  assert L2.auto_hold_from_car_state(cs(active=True, elapsedS=math.nan)) is None
  assert L2.auto_hold_from_car_state(NS()) is None and L2.auto_hold_from_car_state(None) is None


def test_hold_lamp_counts_down_to_the_two_minute_parking_brake_hand_off():
  assert L3.hold_lamp(base_state()) is None
  def lamp(elapsed, epb=False):
    return L3.hold_lamp(base_state(auto_hold=HudAutoHold(elapsed, epb)))
  start = lamp(0.1)
  assert (start.text, start.warn, start.parked) == ("2:00", False, False) and start.fraction == pytest.approx(1, abs=1e-3)
  assert lamp(23.0).text == "1:37" and lamp(23.0).fraction == pytest.approx(97 / 120)
  assert (lamp(104.9).text, lamp(104.9).warn) == ("0:16", False)
  assert (lamp(105.0).text, lamp(105.0).warn) == ("0:15", True)
  late = lamp(130.0)
  assert (late.text, late.fraction, late.warn) == ("0:00", 0.0, True)
  assert lamp(120.0, epb=True) == L3.HoldLamp(True)


def test_hold_fades_in_and_keeps_the_last_lamp_while_fading_out():
  anim = L3.Layout3Animator()
  held = base_state(auto_hold=HudAutoHold(10.0))
  free = base_state()
  assert anim.update(free, 0.0).hold is None
  half = anim.update(held, L3.HOLD_FADE_S * 0.5)
  assert half.hold.text == "1:50" and 0 < half.hold_alpha < 1
  full = anim.update(held, L3.HOLD_FADE_S * 1.5)
  assert full.hold_alpha == 1
  leaving = anim.update(free, L3.HOLD_FADE_S * 2.0)
  assert leaving.hold == full.hold and 0 < leaving.hold_alpha < 1
  gone = anim.update(free, L3.HOLD_FADE_S * 3.0)
  assert gone.hold is None and gone.hold_alpha == 0


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_hold_lamp_stands_where_the_speeds_zero_is(renderer_class):
  import io
  import numpy as np
  from PIL import Image
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]
  state = base_state(speed_kph=0.0, cruise_kph=60, gear_text="D")

  def frame(t, hold, kph=0.0):
    clock[0] = t
    png = renderer.render_to_png_bytes(replace(state, auto_hold=hold, speed_kph=kph))
    return np.asarray(Image.open(io.BytesIO(png)).convert("RGB")).astype(int)

  try:
    renderer.open(hidden=True)
    bare = frame(0.0, None)
    held = frame(1.0, HudAutoHold(23.0))
    later = frame(2.0, HudAutoHold(60.0))
    warn = frame(3.0, HudAutoHold(111.0))
    parked = frame(4.0, HudAutoHold(120.0, True))
    moving = frame(5.0, HudAutoHold(5.0), 3.0)
    three = frame(7.0, None, 3.0)
    assert not renderer._ambient_step_errors_logged
  finally:
    renderer.close()
  middle = int(L3.LEFT_CX)
  lamp_w = int(156.0 * L3.HOLD_H * L3.HOLD_ASPECT * 0.5) + 6
  left = (slice(100, 250), slice(100, 486))                                 # the speed and what is beside it, above the set speed
  lamp = (slice(100, 250), slice(middle - lamp_w, middle + lamp_w))
  time = (slice(100, 250), slice(middle + lamp_w, 520))

  def ink(img, where):
    ys, xs = np.where(np.abs(img[where] - bare[5, 5]).max(axis=2) > 60)
    return xs.min() + where[1].start, xs.max() + where[1].start, ys.min() + 100, ys.max() + 100

  zero = ink(bare, left)
  for img in (held, parked):
    x0, x1, y0, y1 = ink(img, lamp)
    assert abs((x0 + x1) - (zero[0] + zero[1])) <= 6 and abs((y0 + y1) - (zero[2] + zero[3])) <= 6, "centred on the 0"
    assert x0 < zero[0] and x1 > zero[1] and 0.9 < (y1 - y0) / (zero[3] - zero[2]) < 1.15, "as tall as the 0"
  for img in (held, later, warn):
    x0, x1, y0, y1 = ink(img, time)
    assert x1 < 486 and abs((y0 + y1) - (zero[2] + zero[3])) <= 6, "the time is level with it, short of the sign module"
  assert (np.abs(parked[time] - bare[time]) <= 2).all(), "no time once the parking brake holds"
  lit = held[left][held[left].max(axis=2) > 150]
  assert len(lit) > 1000 and (lit.max(axis=1) - lit.min(axis=1)).max() < 30, "grey, no green"
  ring = [int((img[lamp].max(axis=2) > 150).sum()) for img in (held, later, warn)]
  assert ring[0] > ring[1] + 500 > ring[2] + 1000, f"the ring empties: {ring}"
  amber = (warn[left][..., 0] > 200) & (warn[left][..., 1] > 120) & (warn[left][..., 2] < 60)
  assert amber.sum() > 1000, "the last 15 s are amber"
  red = (parked[left][..., 0] > 200) & (parked[left][..., 1] < 90) & (parked[left][..., 2] < 90)
  assert red.sum() > 1000, "the parking-brake lamp is red"
  assert (np.abs(moving[left] - three[left]) <= 2).all(), "a moving car shows its speed, whatever the hold says"


def test_the_driving_layout_is_drawn_once_under_a_settled_welcome(monkeypatch):
  """Its first frame loads ~740 vehicle sprites and fonts (1.2 s on the comma 4). Drawn once under a settled welcome,
  before the drawing of the welcome that covers it, so the dissolve into it when the car starts does not stop."""
  import cluster_layout3_draw as D3
  import cluster_screens as S
  for name in ("rl_push_matrix", "rl_pop_matrix", "rl_scalef", "clear_background"):
    monkeypatch.setattr(D3.rl, name, lambda *a, **k: None)
  calls = []

  class Draw(D3.Layout3DrawMixin):
    width, height = 1920, 480

    def _l2_now(self):
      return 0.0

    def _draw_ambient_step(self, name, fn):
      fn()

    def _draw_cluster_screen(self, state, screen, view):
      calls.append("screen")

    def _sp_warm(self):
      calls.append("sport screen's fonts")

    def _ar_begin(self, state):
      pass

  r = Draw()
  r.__dict__["_l3_anim"] = types.SimpleNamespace(update=lambda *a: None)
  r.__dict__["_l2_smoother"] = types.SimpleNamespace(update=lambda *a: None)
  for step in D3.L3_STEPS:
    setattr(r, f"_l3_{step}", lambda state, view, step=step: calls.append(step))

  def frame(screen):
    calls.clear()
    r.__dict__["cluster_screen"] = screen
    r._draw_layout3(base_state())
    return list(calls)

  rising = S.Screen(S.WELCOME, 1.0, None, t=S.LAYOUT_WARM_AFTER_S - 0.5)
  settled = S.Screen(S.WELCOME, 1.0, None, t=S.LAYOUT_WARM_AFTER_S + 0.5)
  assert frame(rising) == ["screen"], "nothing drawn under the welcome while it rises in"
  first = frame(settled)
  assert first[-1] == "screen" and first[:2] == ["bsd", "scene"] and len(first) == len(D3.L3_STEPS) + 2, "the layout, then the welcome"
  assert first[-2] == "sport screen's fonts"
  assert frame(settled) == ["screen"], "once"
  r2 = Draw()
  r2.__dict__.update({k: r.__dict__[k] for k in ("_l3_anim", "_l2_smoother")})
  for step in D3.L3_STEPS:
    setattr(r2, f"_l3_{step}", lambda state, view: None)
  r2.__dict__["cluster_screen"] = None
  r2._draw_layout3(base_state())
  assert r2.__dict__.get("_l3_warm"), "a layout already drawn needs no early drawing"



def test_a_bare_turn_leaves_room_for_the_lanes_the_lamps_and_the_music():
  lamp = L3.arrow_cx("right", 0.0, 1.0)
  assert L3.arrow_cy(1.0) + L3.CONTENT_Y == L3.LANES_CY and L3.arrow_cy() == L3.ARROW_CY
  for count in range(1, 15):
    x0, pitch, size = L3.lanes_place(count)
    last = x0 + pitch * (count - 1)
    assert (x0 + last) * 0.5 == pytest.approx(L3.DESIGN_W * 0.5), "always in the middle"
    assert last + pitch * 0.5 < lamp - L3.ARROW_W * 0.5 and size < pitch, "up to the lamps, apart from each other"
  for beside in (0.0, 1.0):
    top, k = L3.music_place(beside)
    assert top + L3.MUSIC_H * k < L3.PANEL_H - 10.0
  assert L3.music_place()[0] == L3.CONTENT_Y + L3.COVER_Y and L3.music_place(1.0)[0] > L3.TURN_BOTTOM
  row = L3.CONTENT_Y + L3.CLOCK_CY + L3.STATUS_SIZE * 0.5
  assert L3.TURN_CY - L3.TURN_VALUE_SIZE * 0.5 - row > 40.0, "well under the status row (user, 2026-12-29)"


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_the_status_row_steps_back_over_a_bare_turn(renderer_class):
  """Close together and both white, the two read as one (user, 2026-12-29). A low tank keeps its color, and the row all of its
  light when nothing stands under it."""
  import io
  import numpy as np
  from PIL import Image
  guide = HudRouteGuidance(130, 2, "국제대로", 38900, 2820, "navdy", turn_type=13)
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]

  def row(fuel=60.0, ar=False, **changes):
    renderer.set_ar_mode(ar)
    for _ in range(30):
      clock[0] += 0.05
      png = renderer.render_to_png_bytes(base_state(vehicle_info=HudVehicleInfo(outside_temp_c=2.0, fuel_percent=fuel), **changes))
    return np.asarray(Image.open(io.BytesIO(png)).convert("RGB")).astype(int)[36:76, 1450:1840]

  try:
    renderer.open(hidden=True)
    alone, under, low = row(), row(route_guidance=guide), row(8.0, route_guidance=guide)
    reverse, pill = row(route_guidance=guide, gear_text="R"), row(route_guidance=guide, ar=True)
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()
  assert alone.min(axis=2).max() > 245
  ring = int(np.flatnonzero((alone.min(axis=2) > 100).any(axis=0))[0]) + int(L3.FUEL_D) + 2      # its level lies on its track
  assert under[:, ring:].min(axis=2).max() == pytest.approx(255 * L3.TURN_STATUS, abs=8)
  assert under.min(axis=2).max() < 200
  assert ((low[..., 0] > 230) & (low[..., 1] < 110)).sum() > 100, "a low tank stays red"
  assert reverse.min(axis=2).max() > 245 and pill.min(axis=2).max() > 245, "no turn under it there"


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_layout3_draws_the_lanes_to_be_in_and_our_way_driven_by_hand(renderer_class):
  import io
  import numpy as np
  from PIL import Image
  import cluster_lanes as N
  known = N.NaviLanes((N.Lane(N.FORWARD), N.Lane(N.FORWARD), N.Lane(N.RIGHT, N.RIGHT, True)), 300, "pink")
  guide = HudRouteGuidance(420, 1, "국제대로", 19921, 1777, "navdy", turn_type=13)
  ahead = tuple(ModelPathPoint(float(x), 0.0) for x in range(0, 101, 5))
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [0.0]
  renderer._l2_now = lambda: clock[0]

  def frame(**changes):
    for _ in range(24):
      clock[0] += 0.05
      png = renderer.render_to_png_bytes(base_state(gear_text="D", model_path=ahead, **changes))
    return np.asarray(Image.open(io.BytesIO(png)).convert("RGB")).astype(int)

  try:
    renderer.open(hidden=True)
    lanes = frame(route_guidance=guide, navi_lanes=known)
    bare = frame(route_guidance=guide)
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.close()
  x0, pitch, _size = L3.lanes_place(3)
  boxes = [lanes[int(L3.LANES_BOTTOM) - 4, int(x0 + pitch * i)] for i in range(3)]
  assert boxes[2][0] > 200 and boxes[2][1] < 110 and max(boxes[0]) < 60 and max(boxes[1]) < 60
  top = slice(int(L3.LANES_CY - 24), int(L3.LANES_CY + 22)), slice(int(x0 - 20), int(x0 + pitch * 2 + 26))
  assert (lanes[top].min(axis=-1) > 200).sum() > 60 and bare[top].max() < 60
  way = bare[230:290, 950:970].reshape(-1, 3)
  assert way.min() > 120 and np.ptp(way, axis=1).max() < 40, "white while the driver drives"


@pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
def test_the_turn_stays_over_the_right_window_and_is_at_the_top_centre_of_the_sport_screen(renderer_class):
  """(user, 2026-12-29)"""
  import io
  import numpy as np
  from PIL import Image
  from types import SimpleNamespace
  import cluster_window as W
  import cluster_window_draw as D
  from cluster_models import HudLaunchInput
  size = (1344, 760)
  corners = W.DEFAULT_AREA[size]["right"]
  crop = W.crop(corners, size)
  w, h = crop[2:]
  bright = SimpleNamespace(side="right", corners=corners, crop=crop, whole=size, light=200.0, size=(w, h), strides=(w, w // 2, w // 2),
                           planes=tuple(memoryview(bytes([v]) * n) for v, n in ((200, w * h), (128, w * h // 4), (128, w * h // 4))), taken=0.0)
  window = SimpleNamespace(view=W.WindowView(side="right"), picture=D.WindowPicture(), frame=bright, update=lambda *_: None, close=lambda: None)
  guide = HudRouteGuidance(420, 1, "국제대로", 19921, 1777, "navdy", turn_type=12, next_turn_type=13, next_gap_m=150)
  renderer = renderer_class()
  renderer.set_display_layout(3)
  clock = [10.0]
  renderer._l2_now = lambda: clock[0]

  def frame(guidance, frames=30, shown=None, gas=None, speed=0.0, **changes):
    renderer.__dict__["_window_shown"] = window
    window.view.shown = shown or 0.0
    window.picture.prepare(bright)
    for _ in range(frames):
      clock[0] += 0.05
      state = base_state(route_guidance=guidance, cruise_display_state="off", lfa_active=False, onroad=True, gear_text="D", **changes)
      if gas is not None:
        state = replace(state, launch=HudLaunchInput(clock[0], speed, speed == 0.0, gas > 0.0, gas <= 0.0, gas))
      png = renderer.render_to_png_bytes(state)
    return np.asarray(Image.open(io.BytesIO(png)).convert("RGB")).astype(int)

  def white(image, x0, y0, x1, y1):
    return np.argwhere(image[int(y0):int(y1), int(x0):int(x1)].min(axis=2) > 235)[:, ::-1] + (int(x0), int(y0))

  column = (L3.TURN_X, L3.TURN_CY - 26, L3.TURN_RIGHT, L3.TURN_CY + 26)
  try:
    renderer.open(hidden=True)
    alone, over, plain = frame(guide), frame(guide, shown=1.0), frame(None, shown=1.0)
    frame(guide, 30, gas=0.0)
    frame(guide, 4, gas=90.0)
    for speed in range(1, 20):
      sport = frame(guide, 2, gas=90.0, speed=float(speed))
    lamps = max((frame(guide, 1, gas=90.0, speed=20.0, left_signal=True, right_signal=True) for _ in range(20)), key=lambda i: (i[..., 1] - i[..., 0]).clip(0).sum())
    assert renderer._ambient_step_errors_logged == set()
  finally:
    renderer.__dict__.pop("_window_shown", None)
    window.picture.close()
    renderer.close()
  at, there = white(alone, *column), white(over, *column)
  assert len(at) > 400 and len(there) > 0.9 * len(at) and np.abs(there.mean(axis=0) - at.mean(axis=0)).max() < 6.0, "where it was"
  under = (slice(int(L3.TURN_ROAD_CY) + 18, int(L3.TURN_ROAD_CY) + 24), slice(1600, 1700))
  assert over[under].mean() < 0.6 * plain[under].mean(), "a shade under it"
  low = (slice(int(L3.TURN_ROAD_CY) + 90, 440), slice(1300, 1850))
  assert np.abs(over[low] - plain[low]).max() <= 2, "and the rest of the picture as it is"
  assert not len(white(over, 1180, 0, 1400, 88)), "nothing left of the status row"
  top = white(sport, 700, 14, 1220, 72)
  assert len(top) > 400 and abs((top[:, 0].min() + top[:, 0].max()) * 0.5 - L3.DESIGN_W * 0.5) < 14.0, "in the middle"
  assert not len(white(sport, 700, 104, 1220, 140)), "clear of the speed"
  assert not len(white(sport, 1180, 0, 1400, 88)) and sport[40:72, 1700:1840].min(axis=2).max() > 235, "the status row in full light"
  green = np.argwhere((lamps[20:80, 500:1420, 1] > 180) & (lamps[20:80, 500:1420, 0] < 90))[:, 1] + 500
  assert len(green) > 400 and green[green < 960].max() < top[:, 0].min() - 10 and green[green > 960].min() > top[:, 0].max() + 10, "the lamps beside it"
