"""Layout 3's welcome, drive summary and park screens (cluster/cluster_screens.py): when each comes and goes, how it
moves, and the output gate that keeps the panel on for them offroad."""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

import cluster_screens as S


def trip(km=12.0, minutes=20.0):
  return SimpleNamespace(distance_m=km * 1000.0, duration_s=minutes * 60.0, auto_ratio_percent=80.0,
                         average_speed_kph=36.0, max_speed_kph=90.0, hard_brake_count=1, hard_corner_count=0)


class Clock:
  def __init__(self):
    self.now, self.epoch = 100.0, 1_765_850_000.0

  def frame(self, dt=0.1, **kw):
    self.now += dt
    self.epoch += dt
    return S.Frame(now=self.now, epoch_s=self.epoch, **kw)


def director(tmp_path):
  return S.ScreenDirector(snapshot=S.Snapshot(), save=lambda snap: None, hold_path=str(tmp_path / "hold.json"))


def run(d, clock, seconds, dt=0.1, **kw):
  out = None
  for _ in range(int(round(seconds / dt))):
    out = d.update(clock.frame(dt, **kw))
  return out


def test_motion_rises_into_place_and_drifts_away():
  assert S.item_motion(0.0, 0.0, 0.0) == pytest.approx((0.0, S.ITEM_RISE))
  a, dy = S.item_motion(0.3, 0.0, 0.0)
  assert 0.0 < a < 1.0 and 0.0 < dy < S.ITEM_RISE
  assert S.item_motion(5.0, 0.0, 0.2) == pytest.approx((1.0, 0.0))
  late = S.item_motion(0.3, 0.0, 0.3)
  assert late[0] < a, "a later group is still behind"
  gone = S.item_motion(5.0, 1.0, 0.0)
  assert gone[0] == pytest.approx(0.0) and gone[1] == pytest.approx(-S.ITEM_LEAVE_DRIFT)
  assert S.screen_alpha(0.0, 0.0) == 0.0 and S.screen_alpha(S.SCREEN_BG_IN_S, 0.0) == pytest.approx(1.0)
  assert S.screen_alpha(9.0, 1.0) == pytest.approx(0.0)


def test_no_park_screen_in_the_first_3_minutes_after_starting(tmp_path):
  d, c = director(tmp_path), Clock()
  assert run(d, c, S.PARK_AFTER_START_S - 1.0, dt=0.5, onroad=True, park=True) is None, "just started, still in P"
  first = run(d, c, 1.5, dt=0.5, onroad=True, park=True)
  assert first is not None and first.kind == S.PARK
  d2, c2 = director(tmp_path), Clock()
  assert d2.update(c2.frame(0.1, onroad=True, park=True, preview=3)).kind == S.PARK, "the preview still shows at once"


def test_park_comes_over_the_driving_layout_after_3s_in_p_and_leaves_to_it(tmp_path):
  d, c = director(tmp_path), Clock()
  assert run(d, c, S.PARK_AFTER_START_S, dt=0.5, onroad=True, park=False, speed_mps=10.0) is None
  assert run(d, c, 2.8, onroad=True, park=True) is None, "a pass through P does not bring it"
  first = run(d, c, 0.4, onroad=True, park=True)
  while first is None:
    first = d.update(c.frame(0.1, onroad=True, park=True))
  assert first.kind == S.PARK and first.under == S.LAYOUT and first.t < 0.25 and first.alpha < 0.2
  settled = run(d, c, 1.0, onroad=True, park=True)
  assert settled.alpha == pytest.approx(1.0) and settled.leave == 0.0
  leaving = d.update(c.frame(0.1, onroad=True, park=False))
  assert leaving.kind == S.PARK and leaving.under == S.LAYOUT and 0.0 <= leaving.leave < 1.0
  assert run(d, c, S.LEAVE_S, onroad=True, park=False) is None


def test_summary_after_a_drive_then_black_until_the_output_turns_off(tmp_path):
  d, c = director(tmp_path), Clock()
  run(d, c, 1.0, onroad=True, speed_mps=12.0, trip=trip())
  first = d.update(c.frame(0.1, onroad=False))
  assert first.kind == S.SUMMARY and first.under == S.LAYOUT, "it comes over the last driving frame"
  assert first.data.distance_km == pytest.approx(12.0) and first.data.op_percent == 80
  assert S.read_hold(str(tmp_path / "hold.json"), c.epoch)[0] == S.SUMMARY
  shown = run(d, c, S.SUMMARY_S - 1.0, onroad=False)
  assert shown.kind == S.SUMMARY and shown.alpha == pytest.approx(1.0)
  leaving = run(d, c, 1.2, onroad=False)
  assert leaving.kind == S.SUMMARY and leaving.under == S.BLACK and leaving.leave > 0.0
  blank = run(d, c, S.LEAVE_S, onroad=False)
  assert blank.kind == S.BLANK, "offroad it stays black, not the driving layout, until the output turns off"
  assert run(d, c, S.BLANK_S + 0.2, onroad=False) is None


def test_a_short_drive_gets_no_summary(tmp_path):
  d, c = director(tmp_path), Clock()
  run(d, c, 1.0, onroad=True, trip=trip(km=0.1, minutes=0.5))
  assert d.update(c.frame(0.1, onroad=False)) is None


def test_welcome_comes_out_of_black(tmp_path):
  d, c = director(tmp_path), Clock()
  hold = (S.WELCOME, c.epoch + 45.0)
  first = d.update(c.frame(0.1, onroad=False, hold=hold, door_open=True))
  assert first.kind == S.WELCOME and first.under == S.BLACK
  assert first.data.door_open


def test_preview_shows_offroad_and_in_p_never_while_driving(tmp_path):
  d, c = director(tmp_path), Clock()
  assert d.update(c.frame(0.1, onroad=False, preview=2)).kind == S.SUMMARY
  assert d.update(c.frame(0.1, onroad=False, preview=2)).data is not None, "sample values without a drive"
  d2, c2 = director(tmp_path), Clock()
  assert run(d2, c2, 1.0, onroad=True, park=False, preview=3) is None
  assert d2.update(c2.frame(0.1, onroad=True, park=True, preview=3)).kind == S.PARK


def test_switching_screens_lets_the_old_one_leave_first(tmp_path):
  d, c = director(tmp_path), Clock()
  run(d, c, 1.0, onroad=False, preview=1)
  d.update(c.frame(0.1, onroad=False, preview=2))
  out = d.update(c.frame(0.1, onroad=False, preview=2))
  assert out.kind == S.WELCOME and out.leave > 0.0, "the welcome leaves before the summary comes"
  after = run(d, c, S.LEAVE_S + 0.1, onroad=False, preview=2)
  assert after.kind == S.SUMMARY and after.under == S.BLACK


def test_music_mix_keeps_a_short_pause_and_eases_to_the_clock():
  m = S.MusicMix()
  assert m.update(True, True, 0.0) == 1.0
  assert m.update(True, False, S.PAUSE_GRACE_S - 0.5) == 1.0, "a short pause keeps the song"
  t = S.PAUSE_GRACE_S + 0.1
  values = []
  while t < S.PAUSE_GRACE_S + S.MIX_S + 0.6:
    values.append(m.update(True, False, t))
    t += 0.1
  assert values[-1] == 0.0 and values == sorted(values, reverse=True) and 0.0 < values[3] < 1.0
  assert S.MusicMix().update(False, False, 0.0) == 0.0, "no song: the clock at once"


def test_gate_welcome_on_a_door_opening_offroad_and_grace_for_leaving(tmp_path):
  door, hold, quiet, preview = (tmp_path / n for n in ("door", "hold.json", "quiet", "preview"))
  door.write_bytes(b"0")
  gate = S.ScreenGate(str(hold), str(door), str(preview), str(quiet))
  assert not gate.allowed(None, 3, False, now=1000.0)
  door.write_bytes(b"1")
  assert not gate.allowed(None, 2, False, now=1001.0), "only layout 3 has the screens"
  door.write_bytes(b"0")
  gate.allowed(None, 3, False, now=1002.0)
  door.write_bytes(b"1")
  assert gate.allowed(None, 3, False, now=1003.0)
  assert S.read_hold(str(hold), 1003.0)[0] == S.WELCOME
  assert gate.allowed(None, 3, False, now=1003.0 + S.WELCOME_S - 0.05)
  assert gate.allowed(None, 3, False, now=1003.0 + S.WELCOME_S + S.EXIT_GRACE_S - 0.1), "kept on while it leaves"
  assert not gate.allowed(None, 3, False, now=1003.0 + S.WELCOME_S + S.EXIT_GRACE_S + 0.1)


def test_no_welcome_for_getting_out_after_a_drive(tmp_path):
  door, hold, quiet, preview = (tmp_path / n for n in ("door", "hold.json", "quiet", "preview"))
  door.write_bytes(b"0")
  gate = S.ScreenGate(str(hold), str(door), str(preview), str(quiet))
  S.write_quiet(2000.0 + S.WELCOME_QUIET_S, str(quiet))
  door.write_bytes(b"1")
  assert not gate.allowed(None, 3, False, now=2001.0)
  door.write_bytes(b"0")
  gate.allowed(None, 3, False, now=2000.0 + S.WELCOME_QUIET_S + 1.0)
  door.write_bytes(b"1")
  assert gate.allowed(None, 3, False, now=2000.0 + S.WELCOME_QUIET_S + 2.0), "coming back later is arriving"


def test_a_door_open_when_the_gate_starts_is_not_an_opening(tmp_path):
  door, hold = tmp_path / "door", tmp_path / "hold.json"
  door.write_bytes(b"1")
  gate = S.ScreenGate(str(hold), str(door), str(tmp_path / "preview"), str(tmp_path / "quiet"))
  assert not gate.allowed(None, 3, False, now=10.0)


def test_preview_lapses_offroad_after_ten_minutes(tmp_path):
  path = tmp_path / "ClusterScreenPreview"
  path.write_bytes(b"3")
  mtime = path.stat().st_mtime
  assert S.read_preview(None, str(path), mtime + 60.0) == 3
  assert S.read_preview(None, str(path), mtime + S.PREVIEW_OFFROAD_S + 1.0) == 0
  assert S.read_preview(None, str(path), mtime + S.PREVIEW_OFFROAD_S + 1.0, onroad=True) == 3
  path.write_bytes(b"7")
  assert S.read_preview(None, str(path), mtime) == 0


def test_idle_fuel_in_p_and_the_rate(tmp_path):
  d, c = director(tmp_path), Clock()
  counter = 1000
  run(d, c, S.PARK_AFTER_START_S, dt=0.5, onroad=True, park=False, fuel_counter=counter)
  out = None
  for _ in range(200):   # 20 s in P burning 1 count a frame: 0.0336 mL x 10/s
    counter = (counter + 1) % S.FUEL_COUNTER_WRAP
    out = d.update(c.frame(0.1, onroad=True, park=True, fuel_counter=counter))
  assert out.kind == S.PARK
  assert out.data.idle_l == pytest.approx(200 * S.FUEL_ML_PER_COUNT / 1000.0, rel=0.02)
  assert out.data.idle_lph == pytest.approx(10 * S.FUEL_ML_PER_COUNT * 3.6, rel=0.05)


def test_range_and_used_fuel_follow_the_cars_own_tank(tmp_path):
  d, c = director(tmp_path), Clock()
  d.snapshot = S.Snapshot(history=[(100.0, 5.0)])
  run(d, c, 5.0, onroad=True, fuel_percent=40.0, tank_l=50.0)
  assert d.snapshot.tank_l == 50.0
  assert S.Snapshot.from_json(d.snapshot.to_json()).tank_l == 50.0
  assert d.update(c.frame(0.1, onroad=False, hold=(S.WELCOME, c.epoch + 45.0))) is not None
  out = run(d, c, 1.0, onroad=False, hold=(S.WELCOME, c.epoch + 45.0))
  assert out.data.cards[1].value == "400", "40 % of 50 L at 20 km/L"
  assert S.used_card(5.0, 40.0, 50.0).used == pytest.approx((0.4, 0.5))
  assert S.Snapshot.from_json({"fuelPercent": 40.0}).tank_l == S.TANK_L, "a file from before"
  run(d, c, 1.0, onroad=True, fuel_percent=40.0)
  assert d.snapshot.tank_l == S.TANK_L, "a car that does not say: the Traverse"


def test_fuel_counter_wraps():
  f = S.FuelCounter()
  f.update(S.FUEL_COUNTER_WRAP - 10)
  assert f.update(20) == pytest.approx(30 * S.FUEL_ML_PER_COUNT / 1000.0)


def test_marquee_rests_then_scrolls_only_when_too_wide():
  assert S.marquee(500.0, 760.0, 88.0, 80.0, 10.0) is None
  rest = S.marquee(1200.0, 760.0, 88.0, 80.0, 0.5)
  assert rest is not None and rest[0] == 0.0
  moving = S.marquee(1200.0, 760.0, 88.0, 80.0, S.MARQUEE_REST_S + 1.0)
  assert moving[0] < 0.0 and moving[1] > 0.0


def test_texts():
  assert S.parked_parts(12 * 60 + 5) == [("12", True), ("분", False)]
  assert S.parked_parts(65 * 60) == [("1", True), ("시간", False), (" 5", True), ("분", False)]
  assert S.mmss(134_062) == "2:14"
  assert S.ampm(1_765_850_000.0) in ("오전", "오후")


def _traverse_frames():
  # the frames a Traverse sent with the ignition off and a door open (2026-12-16 01:08)
  return [(0x3FC, bytes.fromhex("0812157471207471"), 0), (0x4D1, bytes.fromhex("004f0002917c0000"), 0),
          (0x3F9, bytes.fromhex("000000006900a724"), 0), (0x4EF, bytes.fromhex("00e1feb8"), 0),
          (0x3F3, bytes.fromhex("c01fd8803138"), 0), (0x3FC, bytes.fromhex("0000000000000000"), 1)]


def test_offroad_readings_decode_the_traverse_with_the_ignition_off():
  r = S.OffroadReadings(S.TRAVERSE)
  first = r.update([(1_000_000_000, _traverse_frames())], 1_100_000_000)
  assert "oil_percent" not in first and first["fuel_percent"] > 0, "oil waits for the woken ECM to settle"
  out = r.update([(2_000_000_000, _traverse_frames())], 2_150_000_000)
  assert out["outside_c"] == pytest.approx(16.5)
  assert out["fuel_percent"] == pytest.approx(124 / 255 * 100)
  assert out["oil_percent"] == pytest.approx(167 / 255 * 100)
  assert out["soc_percent"] == pytest.approx(225 / 255 * 100)
  assert out["battery_v"] == pytest.approx(12.6)
  assert r.update([], 9_000_000_000) == {}, "a car gone to sleep reads nothing"
  assert not S.OffroadReadings("HYUNDAI_IONIQ_5").supported


def test_welcome_offroad_prefers_the_awake_car_to_the_last_drive(tmp_path):
  d, c = director(tmp_path), Clock()
  d.snapshot = S.Snapshot(16.5, 48.0, 65.0, 89.0, [])
  hold = (S.WELCOME, c.epoch + 45.0)
  live = d.update(c.frame(0.1, onroad=False, hold=hold, outside_c=-2.0, fuel_percent=47.0))
  assert live.data.outside_c == -2.0 and live.data.cards[0].value == "47"
  d2, c2 = director(tmp_path), Clock()
  d2.snapshot = S.Snapshot(16.5, 48.0, 65.0, 89.0, [])
  asleep = d2.update(c2.frame(0.1, onroad=False, hold=(S.WELCOME, c2.epoch + 45.0)))
  assert asleep.data.outside_c == 16.5 and asleep.data.cards[0].value == "48"


def test_panel_fades_in_after_waking_offroad_and_out_after_the_screen():
  p = S.PanelFade(wake=True)
  assert p.update(0.0, True) == 0.0
  assert p.update(S.WAKE_DARK_S - 0.05, True) == 0.0, "dark while the first frames reach the panel"
  t, factors = S.WAKE_DARK_S, []
  while t < S.WAKE_DARK_S + S.WAKE_FADE_S + 0.3:
    t += 0.1
    factors.append(p.update(t, True))
  assert factors == sorted(factors) and factors[0] < 0.05 and factors[-1] == 1.0 and p.settled
  assert 0.0 < factors[len(factors) // 2] < 0.7, "eased, not a jump"
  down = [p.update(t + 0.1 * k, False) for k in range(1, 10)]
  assert down == sorted(down, reverse=True) and down[-1] == 0.0
  assert S.PanelFade(wake=False).update(0.0, True) == 1.0, "a HUD started onroad is not faded in"


def test_panel_is_lit_except_over_blank_and_before_a_woken_screen():
  blank = S.Screen(S.BLANK, 1.0, None)
  welcome = S.Screen(S.WELCOME, 0.5, None)
  assert not S.panel_lit(blank, False, False)
  assert S.panel_lit(welcome, False, True)
  assert not S.panel_lit(None, False, True), "woken for a screen: dark without one"
  assert S.panel_lit(None, False, False), "the debug mode offroad keeps the driving layout lit"
  assert S.panel_lit(None, True, True)


def test_starting_the_car_eases_the_welcome_into_the_driving_layout(tmp_path):
  d, c = director(tmp_path), Clock()
  hold = (S.WELCOME, c.epoch + 45.0)
  run(d, c, 2.0, onroad=False, hold=hold, door_open=True)
  first = d.update(c.frame(0.1, onroad=True, park=True, hold=hold))
  assert first.kind == S.WELCOME and first.under == S.LAYOUT
  mid = run(d, c, S.LEAVE_SLOW_S * 0.5, onroad=True, park=True, hold=hold)
  assert mid is not None and mid.kind == S.WELCOME and 0.0 < mid.alpha < 1.0, "still dissolving"
  assert S.item_motion(5.0, mid.leave, 0.0)[0] == 0.0, "the text went first"
  assert run(d, c, S.LEAVE_SLOW_S * 0.5 + 0.1, onroad=True, park=True, hold=hold) is None


def test_park_screen_gear_row_lights_the_cars_gear():
  lit = lambda gear: [slot for slot, on in S.gear_row(gear) if on]  # noqa: E731
  assert [slot for slot, _on in S.gear_row("P")] == ["P", "R", "N", "D"]
  assert lit("P") == ["P"] and lit("park") == ["P"]
  assert lit("R") == ["R"] and lit("D") == ["D"]
  assert S.gear_row("L")[3] == ("L", True)        # another forward gear takes D's place
  assert lit(None) == ["P"] and lit("") == ["P"]  # the screen only shows in P


def test_welcome_text_moves_as_one_onto_the_cards_centre_line():
  for icy, left_bottom in ((True, S.PILL_TOP + S.PILL_H), (False, S.BIG_BASELINE)):
    dy = S.welcome_dy(icy)
    top = min(S.BIG_TOP, S.HELLO_D_CY - S.line_h(S.HELLO_SMALL) * 0.5)
    bottom = max(left_bottom, S.HELLO_S_CY + S.line_h(S.HELLO_SMALL) * 0.5)
    assert (top + bottom) / 2 + dy == pytest.approx(S.CARDS_CY)
    assert dy > 0.0   # the mock's spot rode high


def test_idle_clock_lines_up_with_the_figures_and_keeps_the_song_name_clear_of_them():
  """The no-song clock sits on the figures' rows (date on their label row, baseline on the lower figure's) and the
  paused song's name stops before the figures' hairline."""
  assert S.IDLE_CLOCK_SIZE > S.FIG_VALUE
  assert S.LEFT_X < S.IDLE_NAME_RIGHT < S.FIGS_RIGHT - S.FIGS_W


def test_starting_the_car_keeps_the_welcome_until_the_driving_layout_has_its_data(tmp_path):
  """carState 1.6 s and modelV2 6.1 s after the ignition (Traverse, 2026-12-18): the welcome stays as it was (its last
  offroad data, fully shown) until both are there, then eases into the layout as before."""
  d, c = director(tmp_path), Clock()
  hold = (S.WELCOME, c.epoch + 45.0)
  run(d, c, 3.0, onroad=False, hold=hold, door_open=True, outside_c=-2.0, fuel_percent=60.0)
  before = d.update(c.frame(0.1, onroad=False, hold=hold, door_open=True, outside_c=-2.0, fuel_percent=60.0))
  for _ in range(60):   # 6 s with the car on and the layout not ready: no fuel or temperature yet onroad
    held = d.update(c.frame(0.1, onroad=True, park=True, hold=hold, layout_ready=False))
    assert held.kind == S.WELCOME and held.leave == 0.0 and held.alpha == pytest.approx(1.0)
    assert held.data == before.data
  first = run(d, c, 0.2, onroad=True, park=True, hold=hold, layout_ready=True)
  assert first.kind == S.WELCOME and first.under == S.LAYOUT and 0.0 < first.leave < 0.2
  assert run(d, c, S.LEAVE_SLOW_S, onroad=True, park=True, hold=hold, layout_ready=True) is None


def test_reversing_right_after_starting_does_not_wait_for_the_welcome(tmp_path):
  d, c = director(tmp_path), Clock()
  hold = (S.WELCOME, c.epoch + 45.0)
  run(d, c, 3.0, onroad=False, hold=hold, door_open=True)
  run(d, c, 1.0, onroad=True, park=True, hold=hold, layout_ready=False)
  passing = run(d, c, 0.2, onroad=True, reverse=True, hold=hold, layout_ready=False)
  assert passing.leave == 0.0, "from P to D the lever only passes through R"
  held = run(d, c, 1.0, onroad=True, hold=hold, layout_ready=False)
  assert held.kind == S.WELCOME and held.leave == 0.0
  going = run(d, c, S.REVERSE_AFTER_S + 0.35, onroad=True, reverse=True, hold=hold, layout_ready=False)
  assert going.under == S.LAYOUT and going.leave > 0.0
  assert run(d, c, S.LEAVE_S + 0.1, onroad=True, reverse=True, hold=hold, layout_ready=False) is None


def test_reversing_hurries_a_welcome_that_is_already_leaving(tmp_path):
  d, c = director(tmp_path), Clock()
  hold = (S.WELCOME, c.epoch + 45.0)
  run(d, c, 3.0, onroad=False, hold=hold, door_open=True)
  before = run(d, c, 0.3, onroad=True, park=True, hold=hold)
  leaves = [d.update(c.frame(0.05, onroad=True, reverse=True, hold=hold)) for _ in range(20)]
  leaves = [s.leave for s in leaves if s is not None]
  assert 0.0 < before.leave < leaves[0] and leaves == sorted(leaves), "it never comes back"
  assert max(b - a for a, b in zip(leaves, leaves[1:], strict=False)) < 0.11, "and never jumps"
  assert len(leaves) < 16


def test_the_wait_for_the_driving_layout_has_a_ceiling(tmp_path):
  d, c = director(tmp_path), Clock()
  hold = (S.WELCOME, c.epoch + 45.0)
  run(d, c, 3.0, onroad=False, hold=hold, door_open=True)
  held = run(d, c, S.LAYOUT_WAIT_MAX_S - 0.2, onroad=True, hold=hold, layout_ready=False)
  assert held.kind == S.WELCOME and held.leave == 0.0
  going = run(d, c, 0.5, onroad=True, hold=hold, layout_ready=False)
  assert going.kind == S.WELCOME and going.leave > 0.0
  assert run(d, c, S.LEAVE_SLOW_S, onroad=True, hold=hold, layout_ready=False) is None


def test_the_summary_also_waits_and_nothing_is_brought_back(tmp_path):
  d, c = director(tmp_path), Clock()
  run(d, c, 1.0, onroad=True)
  d._trip = trip()
  run(d, c, 2.0, onroad=False)          # the drive ends: the summary
  assert run(d, c, 0.1, onroad=True, layout_ready=False).kind == S.SUMMARY      # restarted within its minute
  assert run(d, c, 0.2, onroad=True, layout_ready=True).leave > 0.0
  # a HUD that starts onroad shows the layout from the start, ready or not
  d2, c2 = director(tmp_path), Clock()
  assert run(d2, c2, 3.0, onroad=True, layout_ready=False) is None
  # a screen already leaving offroad is not held back onto the panel
  d3, c3 = director(tmp_path), Clock()
  hold = (S.WELCOME, c3.epoch + 45.0)
  run(d3, c3, 3.0, onroad=False, hold=hold)
  run(d3, c3, 0.2, onroad=False, hold=None)
  going = run(d3, c3, 0.1, onroad=True, layout_ready=False)
  assert going.kind == S.WELCOME and going.leave > 0.0


def test_the_driving_layout_is_drawn_ahead_only_under_a_settled_covering_screen():
  """The layout's first frame loads its pictures (1.2 s on the comma 4): drawn early only under a welcome or summary
  that covers it and stands still, never under black, a park screen, a rising or a leaving screen."""
  due = S.layout_warm_due
  settled = S.LAYOUT_WARM_AFTER_S
  assert due(S.Screen(S.WELCOME, 1.0, None, t=settled))
  assert due(S.Screen(S.SUMMARY, 1.0, None, t=99.0))
  assert not due(None)
  assert not due(S.Screen(S.WELCOME, 1.0, None, t=settled - 0.1))      # still rising in, the panel still waking
  assert not due(S.Screen(S.WELCOME, 0.9, None, t=99.0))               # the layout would show through
  assert not due(S.Screen(S.WELCOME, 1.0, None, t=99.0, leave=0.1))    # going: a long frame would stop it halfway
  assert not due(S.Screen(S.BLANK, 1.0, None, t=99.0))                 # black draws nothing over the layout
  assert not due(S.Screen(S.PARK, 1.0, None, t=99.0))                  # comes over a layout already drawn
  assert settled >= S.WAKE_DARK_S + S.WAKE_FADE_S and settled >= S.SCREEN_BG_IN_S and settled >= S.ITEM_IN_S + 0.3



def test_a_restarted_hud_shows_the_rest_of_the_summary(tmp_path):
  # 2026-12-21 13:21: the encoder hung as the car parked, every encoder session died and the HUD restarted 7 s later
  # with an empty memory, so the panel stayed dark for the rest of the summary hold.
  hold_path = str(tmp_path / "hold.json")
  d, c = director(tmp_path), Clock()
  run(d, c, 1.0, onroad=True, speed_mps=12.0, trip=trip())
  assert d.update(c.frame(0.1, onroad=False)).kind == S.SUMMARY
  before = run(d, c, 7.0, onroad=False).data
  hold = S.read_hold(hold_path, c.epoch)
  assert hold[0] == S.SUMMARY

  restarted = director(tmp_path)
  shown = restarted.update(c.frame(0.1, onroad=False, hold=hold))
  assert shown.kind == S.SUMMARY and shown.under == S.BLACK
  assert shown.data == before, "the same numbers and cards"
  assert run(restarted, c, hold[1] - c.epoch - 0.3, onroad=False, hold=hold).kind == S.SUMMARY
  assert run(restarted, c, 0.5, onroad=False, hold=None).leave > 0.0, "it leaves when the original summary would have"


def test_no_summary_without_a_valid_summary_hold(tmp_path):
  hold_path = str(tmp_path / "hold.json")
  S.write_hold("drive", 2_000_000_000.0, hold_path)
  assert S.read_hold_summary(hold_path, 1_000.0) is None
  d, c = director(tmp_path), Clock()
  run(d, c, 1.0, onroad=True, speed_mps=12.0, trip=trip())
  d.update(c.frame(0.1, onroad=False))
  assert S.read_hold_summary(hold_path, c.epoch) is not None
  assert S.read_hold_summary(hold_path, c.epoch + S.SUMMARY_S + 1.0) is None
  # a run started with a welcome hold, or none, does not bring the summary back
  assert director(tmp_path).update(c.frame(0.1, onroad=False, hold=(S.WELCOME, c.epoch + 30.0))).kind == S.WELCOME
  assert director(tmp_path).update(c.frame(0.1, onroad=False)) is None


# --- a drive's start, over stops with the ignition off and HUD restarts (2026-12-24) ---------------------------------
def leg(km, minutes, auto=100.0, top=90.0, brakes=1, moving=None):
  moving = minutes * 60.0 if moving is None else moving
  return SimpleNamespace(distance_m=km * 1000.0, duration_s=minutes * 60.0, moving_time_s=moving, auto_ratio_percent=auto,
                         average_speed_kph=km / moving * 3600.0, max_speed_kph=top, hard_brake_count=brakes,
                         hard_corner_count=0)


def saving_director(tmp_path):
  return S.ScreenDirector(snapshot=S.Snapshot(), save=lambda snap: None, hold_path=str(tmp_path / "hold.json"),
                          drive_paths=(str(tmp_path / "live.json"), str(tmp_path / "kept.json")))


def drive(d, c, seconds, legged, ignition, counter=None, **kw):
  """`seconds` of driving in 1 s frames; the fuel counter goes up 500 a frame (17 mL)."""
  out = None
  for i in range(int(seconds)):
    out = d.update(c.frame(1.0, onroad=True, ignition_s=ignition, trip=legged, speed_mps=12.0,
                           fuel_counter=None if counter is None else (counter + i * 500) % S.FUEL_COUNTER_WRAP, **kw))
  return out


def summary_of(d, c):
  d.update(c.frame(0.1, onroad=False))
  return d._summary


def test_a_long_stop_with_the_ignition_on_keeps_the_start(tmp_path):
  d, c = saving_director(tmp_path), Clock()
  start = c.epoch
  drive(d, c, 60, leg(5.0, 10.0), c.now)
  run(d, c, 3600.0, dt=2.0, onroad=True, park=True, ignition_s=100.0, trip=leg(5.0, 70.0))
  assert summary_of(d, c).started_s == pytest.approx(start)


def test_a_stop_with_the_ignition_off_goes_on_with_the_drive_for_30_minutes(tmp_path):
  d, c = saving_director(tmp_path), Clock()
  start = c.epoch
  drive(d, c, 60, leg(30.0, 30.0, auto=100.0, top=110.0), c.now, counter=1000)
  first = summary_of(d, c)
  assert first.distance_km == 30.0 and first.avg_kph == pytest.approx(60.0)
  run(d, c, 1500.0, dt=5.0, onroad=False)
  drive(d, c, 60, leg(10.0, 30.0, auto=20.0, top=70.0, brakes=2), c.now, counter=50)   # the counter restarted too
  both = summary_of(d, c)
  assert both.started_s == pytest.approx(start) and both.ended_s == pytest.approx(c.epoch)
  assert both.distance_km == pytest.approx(40.0) and both.op_percent == 80
  assert both.duration_s == pytest.approx(3600.0, abs=2.0), "the ignition-off stop is not driving time"
  assert both.avg_kph == pytest.approx(40.0) and both.max_kph == 110.0
  assert both.cards[3].value == "3 · 0"
  litres = 2 * 59 * 500 * S.FUEL_ML_PER_COUNT / 1000.0
  assert both.cards[0].value == S.litres_text(litres)
  assert [km for km, _ in d.snapshot.history] == [30.0, 10.0], "each part once in the range's economy"


def test_a_longer_stop_or_an_earlier_start_that_went_nowhere_begins_a_new_drive(tmp_path):
  d, c = saving_director(tmp_path), Clock()
  drive(d, c, 60, leg(30.0, 30.0), c.now)
  run(d, c, S.DRIVE_JOIN_S + 60.0, dt=5.0, onroad=False)
  start = c.epoch
  drive(d, c, 60, leg(10.0, 10.0), c.now)
  later = summary_of(d, c)
  assert later.started_s == pytest.approx(start) and later.distance_km == 10.0

  d, c = saving_director(tmp_path), Clock()
  c.epoch += 100_000.0
  drive(d, c, 60, leg(0.0, 5.0), c.now)   # warmed up in the garage
  run(d, c, 600.0, dt=5.0, onroad=False)
  start = c.epoch
  drive(d, c, 60, leg(10.0, 10.0), c.now)
  assert summary_of(d, c).started_s == pytest.approx(start)


def test_a_hud_that_restarts_on_the_way_goes_on_with_the_drive(tmp_path):
  d, c = saving_director(tmp_path), Clock()
  start, ignition = c.epoch, c.now
  drive(d, c, 600, leg(20.0, 10.0), ignition)
  c.now, c.epoch = c.now + 8.0, c.epoch + 8.0
  restarted = saving_director(tmp_path)
  drive(restarted, c, 600, leg(5.0, 10.0), ignition)
  s = summary_of(restarted, c)
  assert s.started_s == pytest.approx(start) and s.distance_km == pytest.approx(25.0)
  assert s.duration_s == pytest.approx(1208.0, abs=4.0)


def test_a_hud_turned_on_late_shows_the_ignitions_start(tmp_path):
  # 00000094: ignition at 23:32:17, the HUD setting turned on at 23:35:31
  d, c = saving_director(tmp_path), Clock()
  ignition, start = c.now, c.epoch
  c.now, c.epoch = c.now + 194.0, c.epoch + 194.0
  drive(d, c, 600, leg(5.0, 10.0), ignition)
  s = summary_of(d, c)
  assert s.started_s == pytest.approx(start) and s.duration_s == pytest.approx(194.0 + 600.0, abs=2.0)


def test_the_start_follows_a_clock_set_right_on_the_way(tmp_path):
  d, c = saving_director(tmp_path), Clock()
  ignition = c.now
  drive(d, c, 60, leg(5.0, 10.0), ignition)
  c.epoch += 86_400.0
  drive(d, c, 60, leg(6.0, 11.0), ignition)
  s = summary_of(d, c)
  assert s.ended_s - s.started_s == pytest.approx(120.1, abs=1.0)


def test_a_saved_drive_survives_a_reboot_and_bad_files_do_not_matter(tmp_path):
  d, c = saving_director(tmp_path), Clock()
  start = c.epoch
  drive(d, c, 60, leg(30.0, 30.0), c.now)
  summary_of(d, c)
  (tmp_path / "live.json").unlink()   # /dev/shm is gone
  c.now, c.epoch = 40.0, c.epoch + 300.0
  rebooted = saving_director(tmp_path)
  drive(rebooted, c, 60, leg(10.0, 10.0), 35.0)
  assert summary_of(rebooted, c).started_s == pytest.approx(start)
  for text in ("", "[]", '{"started_s": 1}', '{"saved_s": "x"}'):
    (tmp_path / "live.json").write_text(text)
    (tmp_path / "kept.json").write_text(text)
    assert S.read_drive(rebooted._drive_paths, c.epoch) is None


def test_only_the_real_hud_saves_its_drive(tmp_path):
  assert S.ScreenDirector(snapshot=S.Snapshot())._drive_paths == (S.DRIVE_LIVE_PATH, S.DRIVE_PATH)
  assert director(tmp_path)._drive_paths == ()
