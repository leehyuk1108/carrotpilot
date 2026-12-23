"""Layout 3's three full-panel screens for when the car is not being driven, pure logic (no raylib).

- welcome: offroad, a door opens. The outside temperature (big, with an icy-road pill at 3 °C or under), the date and a
  greeting, and four cards: fuel, tyres (or the range when the car sends no tyre pressures), battery, engine oil.
- summary: right after the car goes from onroad to offroad. The distance (big, with openpilot's share), the start and
  end times and "수고하셨어요", the speeds, and four cards: fuel used, economy, range left, harsh braking and cornering.
- park: onroad in P. The phone's song over its own blurred album art (title and artist scroll slowly when too long),
  and on the right behind one hairline, how long the car has been in P and the fuel it has burned idling.

The designs are the 2026-12-15 picks (docs/cluster_screens_20261215/mock: welcome_b, summary_s1, park_r3 with the
album art itself blurred as the background). Sizes below are the mocks' CSS px on the 1920x462 design stage.
A Carrot Web setting (ClusterScreenPreview) forces one of them onto the panel to try it.
"""
from __future__ import annotations

import json
import math
import os
import time
from dataclasses import asdict, dataclass, field, fields, replace

try:
  from cluster_config import kst_time_tuple
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_config import kst_time_tuple

Color = tuple[int, int, int, int]

WELCOME, SUMMARY, PARK = "welcome", "summary", "park"
PREVIEW_SCREENS = {1: WELCOME, 2: SUMMARY, 3: PARK}

# --- when -----------------------------------------------------------------------------------------------------------
PARK_DELAY_S = 3.0          # P this long before the park screen takes over (a pass through P while shifting does not)
PARK_AFTER_START_S = 180.0  # nor in the first 3 minutes after the ignition goes on: a car just started sits in P
SUMMARY_S = 60.0            # the summary after the drive ends
SUMMARY_MIN_DISTANCE_M = 300.0
SUMMARY_MIN_DURATION_S = 60.0
DRIVE_JOIN_S = 1800.0       # back on this soon after the ignition went off, the summary goes on with the same drive
WELCOME_S = 45.0            # the welcome after a door opens offroad
# transitions (2026-12-16, "자연스럽고 고급스럽게"): the backdrop eases in first, then each group of the screen rises a
# little into place one after another; leaving, the content goes first and the backdrop follows. Times, not frames: the
# panel runs at 10 FPS (5 with the eGPU on), so the motion stays small and slow enough to read as smooth there.
SCREEN_BG_IN_S = 0.7        # the backdrop (over the driving layout, or out of black)
ITEM_IN_S = 0.9             # each group's own rise and fade
ITEM_RISE = 14.0            # px a group rises into place
LEAVE_S = 0.55
LEAVE_SLOW_S = 1.4          # the welcome going to the driving layout as the car starts (still in P, nothing to rush)
LEAVE_ITEMS = 0.4           # of a leave: the groups go in its first part, the backdrop from LEAVE_BG_FROM to its end
LEAVE_BG_FROM = 0.4
ITEM_LEAVE_DRIFT = 8.0      # px a group drifts up while it goes
MIX_S = 1.4                 # the park screen between the song and the clock (each half: one goes, one comes)
TRACK_XF_S = 0.8            # one song's cover and backdrop into the next
PAUSE_GRACE_S = 4.0         # a song paused this long gives its place to the clock
EXIT_GRACE_S = 1.6          # the gates keep the output on this long after a screen's reason ends, for its leave
BLANK_S = 3.0               # offroad, black after a screen has gone, until the output turns off
WAKE_DARK_S = 0.4           # a HUD woken offroad for a screen keeps its panel dark this long while its first frames go
WAKE_FADE_S = 1.6           # then brings the backlight up over this long, as the screen comes in
SLEEP_FADE_S = 0.8          # and takes it down over this long once the screen has gone (BLANK), before turning off
WELCOME_QUIET_S = 180.0     # no welcome for a door opened this soon after a drive (getting out is not arriving)
# Starting the car, the welcome (or summary) stays, as it was, until the driving layout has the car's and the road's
# data, and only then eases into it. It used to leave at once: on the Traverse (2026-12-18) carState came 1.6 s and
# modelV2 6.1 s after deviceState.started, so the welcome dissolved into an empty, dark layout that sat there for ~5 s
# before the drive view filled in ("어두워지다가 멈췄다가 좀 있다가"). The wait has a ceiling for a car or model
# that never comes up.
LAYOUT_WAIT_MAX_S = 12.0
REVERSE_AFTER_S = 0.25      # in R this long (cluster_reverse), a screen waits for nothing and leaves in LEAVE_S
# The driving layout's first frame loads its pictures and fonts (1.2 s on the comma 4, cluster_layout3_draw): it is
# drawn once under a welcome or summary that has settled (its rise in and the panel's wake fade done) and covers it.
LAYOUT_WARM_AFTER_S = 3.0
LAYOUT, BLACK = "layout", "black"   # what a screen fades over
BLANK = "blank"

# --- fuel ------------------------------------------------------------------------------------------------------------
TANK_L = 82.0               # Traverse; another car says its own (vehicleCare.fuelTankLiters, Snapshot.tank_l)
FUEL_ML_PER_COUNT = 0.0336  # 0x3F9 bytes 1-2 (vehicleCare.fuelUsedCounter)
FUEL_COUNTER_WRAP = 65536
FUEL_MAX_STEP = 2000        # a bigger jump between frames is a reset, not fuel
ECONOMY_BAR_KML = 15.0      # the economy bar is full at this km/L
ECONOMY_MIN_FUEL_L = 0.05
RANGE_HISTORY = 10          # drives kept for the range's average economy
RANGE_MIN_DRIVE_KM = 3.0    # shorter drives (or under RANGE_MIN_DRIVE_L) do not count
RANGE_MIN_DRIVE_L = 0.2
IDLE_RATE_WINDOW_S = 60.0   # "시간당 x L": the last minute in P

ICE_C = 3.0                 # the icy-road pill at or under this outside temperature
OIL_SETTLE_S = 1.0          # 0x3F9 reads a stale oil life for ~0.3 s after the ECM wakes (77 % then 65.9 % on 12/15)

# --- colours ---------------------------------------------------------------------------------------------------------
BG: Color = (6, 9, 15, 255)
WHITE: Color = (255, 255, 255, 255)
MUTED: Color = (255, 255, 255, 166)        # .65
FAINT: Color = (255, 255, 255, 115)        # .45
TRACK: Color = (255, 255, 255, 36)         # .14
CARD: Color = (17, 20, 27, 255)            # #11141b
CARD_LINE: Color = (255, 255, 255, 15)     # inset 1px .06
BAR_FILL: Color = (255, 255, 255, 191)     # .75
GREEN: Color = (116, 255, 108, 255)
AMBER: Color = (255, 165, 37, 255)
AMBER_DOT: Color = (255, 165, 37, 255)
PILL_GREEN_BG: Color = (116, 255, 108, 31)
PILL_GREEN_INK: Color = (157, 255, 149, 255)   # #9dff95
PILL_ICE_BG: Color = (120, 190, 255, 31)
PILL_ICE_INK: Color = (159, 210, 255, 255)     # #9fd2ff
PARK_LABEL: Color = (255, 255, 255, 179)       # .7
PARK_ARTIST: Color = (255, 255, 255, 191)      # .75
PARK_SMALL: Color = (255, 255, 255, 153)       # .6
PARK_TRACK: Color = (255, 255, 255, 56)        # .22
PARK_HAIRLINE: Color = (255, 255, 255, 46)     # .18
PARK_COVER_LINE: Color = (255, 255, 255, 41)   # .16

# the bottom glows: (centre colour, 55 % colour), and the 2 px line's 35 % and 50 % colours
GLOW_WARM = ((255, 196, 140, 43), (255, 170, 110, 13), (255, 205, 160, 140), (255, 215, 175, 179))
GLOW_GREEN = ((116, 255, 108, 33), (116, 255, 108, 10), (140, 255, 130, 128), (160, 255, 150, 179))
GLOW_H = 200.0              # panel px from the bottom edge
GLOW_RX = 0.6 * 1920.0
GLOW_LINE_INSET = 0.22      # of the panel's width, each side

# --- welcome / summary layout (design px) --------------------------------------------------------------------------
NORMAL_LH = (1950 + 494) / 2048   # Wanted Sans "normal" line height, em
ASCENT = 1950 / 2048


def line_h(size: float) -> float:
  return size * NORMAL_LH


def baseline(top: float, size: float, line_height: float | None = None) -> float:
  """The baseline of a CSS line box at top whose font is size px (line-height in px, normal if None)."""
  lh = line_h(size) if line_height is None else line_height
  return top + (lh - line_h(size)) * 0.5 + ASCENT * size


LEFT_X = 90.0
BIG_TOP = 92.0
BIG_LABEL_SIZE = 24.0
BIG_SIZE = 150.0
BIG_SPACING = -0.05
BIG_VALUE_TOP = BIG_TOP + line_h(BIG_LABEL_SIZE) + 6.0
BIG_BASELINE = baseline(BIG_VALUE_TOP, BIG_SIZE, BIG_SIZE)
DEGREE_SIZE, DEGREE_RAISE = 64.0, 62.0
UNIT_SIZE = 50.0
PILL_TOP = BIG_VALUE_TOP + BIG_SIZE + 18.0
PILL_SIZE = 22.0
PILL_H = 8.0 + line_h(PILL_SIZE) + 8.0
PILL_PAD_L, PILL_PAD_R, PILL_GAP = 12.0, 16.0, 10.0
PILL_DOT = 10.0
ICE_ICON = 22.0

CENTER_X = 960.0
CENTER_W = 760.0
HELLO_TOP = 118.0
HELLO_SMALL = 26.0
HELLO_H1 = 76.0
HELLO_H1_SPACING = -0.04
HELLO_D_CY = HELLO_TOP + line_h(HELLO_SMALL) * 0.5
HELLO_H1_TOP = HELLO_TOP + line_h(HELLO_SMALL) + 12.0
HELLO_H1_CY = HELLO_H1_TOP + HELLO_H1 * 1.1 * 0.5
HELLO_S_TOP = HELLO_H1_TOP + HELLO_H1 * 1.1 + 26.0
HELLO_S_CY = HELLO_S_TOP + line_h(HELLO_SMALL) * 0.5
DOOR_DOT, DOOR_GAP = 12.0, 12.0

CARDS_RIGHT = 1920.0 - 90.0
CARDS_W = 360.0
CARDS_TOP = 96.0
CARD_GAP = 12.0
CARD_W = (CARDS_W - CARD_GAP) * 0.5
CARD_R = 22.0
CARD_PAD_X, CARD_PAD_TOP, CARD_PAD_BOTTOM = 20.0, 18.0, 16.0
CARD_LABEL = 21.0
CARD_VALUE, CARD_UNIT = 40.0, 21.0
CARD_BAR_H = 5.0
CARD_VALUE_TOP = CARD_PAD_TOP + line_h(CARD_LABEL) + 10.0
CARD_BAR_TOP = CARD_VALUE_TOP + CARD_VALUE + 12.0
CARD_H = CARD_BAR_TOP + CARD_BAR_H + CARD_PAD_BOTTOM
CARDS_CY = CARDS_TOP + (2.0 * CARD_H + CARD_GAP) * 0.5   # the cards' centre line


def welcome_dy(icy: bool) -> float:
  """How far the welcome's text moves down from the mock's spot: the temperature group (label, big value and, at ICE_C
  or under, the icy-road pill) and the date, greeting and door line all together, so the big value stays level with
  the greeting as the mock drew it and the two groups' span sits on the cards' centre line. At the mock's spot the
  text rode high, and centring the temperature alone left it lower than the greeting (user, 2026-12-16). The door
  line counts even when the door is shut, so closing it does not move the text."""
  left_bottom = PILL_TOP + PILL_H if icy else BIG_BASELINE
  top = min(BIG_TOP, HELLO_D_CY - line_h(HELLO_SMALL) * 0.5)
  bottom = max(left_bottom, HELLO_S_CY + line_h(HELLO_SMALL) * 0.5)
  return CARDS_CY - (top + bottom) * 0.5

# --- park layout (design px) ---------------------------------------------------------------------------------------
COVER_X, COVER_Y, COVER = 90.0, 50.0, 360.0
COVER_R = 28.0
META_X, META_TOP, META_W = 510.0, 120.0, 760.0
META_LABEL = 24.0
META_TITLE, META_TITLE_SPACING = 88.0, -0.04   # 88 as the picked mock drew a real title (12-16)
META_ARTIST = 36.0
META_BAR_W, META_BAR_H = 620.0, 6.0
META_TIME = 20.0
META_LABEL_CY = META_TOP + line_h(META_LABEL) * 0.5
META_TITLE_TOP = META_TOP + line_h(META_LABEL) + 8.0
META_TITLE_CY = META_TITLE_TOP + META_TITLE * 1.05 * 0.5
META_ARTIST_TOP = META_TITLE_TOP + META_TITLE * 1.05 + 8.0
META_ARTIST_CY = META_ARTIST_TOP + line_h(META_ARTIST) * 0.5
META_BAR_TOP = META_ARTIST_TOP + line_h(META_ARTIST) + 34.0
META_TIME_CY = META_BAR_TOP + META_BAR_H + 10.0 + line_h(META_TIME) * 0.5

FIGS_RIGHT, FIGS_W, FIGS_PAD = 1920.0 - 90.0, 400.0, 40.0
FIGS_X = FIGS_RIGHT - FIGS_W + FIGS_PAD
FIGS_TOP = 120.0
FIG_LABEL, FIG_VALUE, FIG_UNIT, FIG_NOTE = 24.0, 72.0, 30.0, 24.0
FIG_VALUE_LH = FIG_VALUE * 1.05
FIG1_LABEL_CY = FIGS_TOP + line_h(FIG_LABEL) * 0.5
FIG1_VALUE_TOP = FIGS_TOP + line_h(FIG_LABEL) + 4.0
FIG1_BASELINE = baseline(FIG1_VALUE_TOP, FIG_VALUE, FIG_VALUE_LH)
FIG2_TOP = FIG1_VALUE_TOP + FIG_VALUE_LH + 26.0
FIG2_LABEL_CY = FIG2_TOP + line_h(FIG_LABEL) * 0.5
FIG2_VALUE_TOP = FIG2_TOP + line_h(FIG_LABEL) + 4.0
FIG2_BASELINE = baseline(FIG2_VALUE_TOP, FIG_VALUE, FIG_VALUE_LH)
FIGS_BOTTOM = FIG2_VALUE_TOP + FIG_VALUE_LH

# the album art behind it all: its middle third (the mock's image is 2160 px wide behind a 720 px tall view), blurred
# (CSS blur 70 px of 2160), brightened 1.9x and saturated 1.7x, under a left-to-right darkening
# the park screen without a song (or with it paused), over slow drifting light: a large clock on the left as tall as the
# figures on the right, the date on their label row and the clock's baseline on their last one (picked 12-16 over the
# clock centred in the song's place, which rode high and left the figures alone on the right)
IDLE_CLOCK_SIZE, IDLE_CLOCK_SPACING = 250.0, -0.05
IDLE_CLOCK_NUDGE = -6.0      # the big digits' side bearing, so their ink lines up with the date above
IDLE_AMPM = 44.0
IDLE_AMPM_GAP = 16.0
IDLE_PAUSE_GAP = 22.0        # date to the paused song's pause mark
IDLE_NAME_GAP = 10.0         # pause mark to the song's name
IDLE_NAME_RIGHT = FIGS_RIGHT - FIGS_W - 60.0   # the name stops short of the figures' hairline
PAUSE_BAR_W, PAUSE_BAR_H, PAUSE_GAP = 5.0, 16.0, 5.0
# (colour, alpha, rx, ry, x, x swing, x period s, y, y swing, y period s, phase): soft light drifting behind it
AMBIENT_BLOBS = (
  ((255, 168, 96), 0.22, 760.0, 420.0, 640.0, 170.0, 47.0, 430.0, 50.0, 31.0, 0.0),
  ((86, 132, 255), 0.16, 820.0, 440.0, 1180.0, 210.0, 59.0, 60.0, 60.0, 37.0, 1.7),
  ((164, 112, 255), 0.10, 620.0, 320.0, 900.0, 320.0, 71.0, 260.0, 40.0, 43.0, 3.1),
)


def ambient_centre(blob, t: float) -> tuple[float, float]:
  _c, _a, _rx, _ry, x, ax, px, y, ay, py, phase = blob
  return (x + ax * math.sin(2.0 * math.pi * t / px + phase), y + ay * math.sin(2.0 * math.pi * t / py + phase * 0.7))


def ampm(epoch_s: float | None) -> str:
  return "오전" if kst_time_tuple(epoch_s).tm_hour < 12 else "오후"


ART_BG_W, ART_BG_H = 240, 60
ART_BLUR_SIGMA = 70.0 / 2160.0 * ART_BG_W * 1.0
ART_BRIGHTNESS, ART_SATURATION = 1.9, 1.7
ART_DIM = ((0.0, 0.35), (0.6, 0.70), (1.0, 0.85))   # BG at these alphas across the panel

# the title and the artist scroll slowly when wider than the 760 px column: rest 2 s at the start, then slide left by
# one text width plus a gap of 1.2 em with a second copy following; both ends fade over 1 em (the left end only once
# the line moves, so a resting line starts crisp)
MARQUEE_REST_S = 2.0
MARQUEE_TITLE_PX_S = 80.0
MARQUEE_ARTIST_PX_S = 50.0
MARQUEE_GAP_EM = 1.2
MARQUEE_FADE_MIN = 40.0
MARQUEE_FADE_STOPS = ((0.0, 0.0), (0.35, 0.2), (0.7, 0.6), (1.0, 1.0))   # (position across the fade, opacity)


def marquee(text_w: float, box_w: float, size: float, speed: float, t: float) -> tuple[float, float, float] | None:
  """(offset <= 0, left fade px, right fade px) for a line wider than its box, else None (it stays put)."""
  if text_w <= box_w + 2.0:
    return None
  gap = round(size * MARQUEE_GAP_EM)
  shift = text_w + gap
  loop = MARQUEE_REST_S + shift / speed
  moved = max(0.0, ((t % loop) - MARQUEE_REST_S) * speed)
  fade = max(MARQUEE_FADE_MIN, round(size))
  return -moved, min(fade, moved, shift - moved), fade


def marquee_gap(size: float) -> float:
  return float(round(size * MARQUEE_GAP_EM))


# --- text ------------------------------------------------------------------------------------------------------------
WEEKDAYS = ("월요일", "화요일", "수요일", "목요일", "금요일", "토요일", "일요일")


def date_text(epoch_s: float | None = None) -> str:
  t = kst_time_tuple(epoch_s)
  return f"{t.tm_mon}월 {t.tm_mday}일 {WEEKDAYS[t.tm_wday]}"


def greeting(epoch_s: float | None = None) -> str:
  hour = kst_time_tuple(epoch_s).tm_hour
  if 5 <= hour < 11:
    return "좋은 아침이에요"
  if 11 <= hour < 17:
    return "좋은 오후예요"
  if 17 <= hour < 23:
    return "좋은 저녁이에요"
  return "편안한 밤 되세요"


def clock12(epoch_s: float | None) -> str:
  t = kst_time_tuple(epoch_s)
  return f"{t.tm_hour % 12 or 12}:{t.tm_min:02d}"


def minutes_text(seconds: float) -> str:
  """"52분", "1시간 5분" """
  minutes = max(0, int(seconds // 60))
  if minutes < 60:
    return f"{minutes}분"
  return f"{minutes // 60}시간 {minutes % 60}분" if minutes % 60 else f"{minutes // 60}시간"


def temp_text(celsius: float) -> str:
  """"-3", "9.5": whole degrees without a decimal"""
  value = round(celsius, 1)
  if value == 0:
    value = 0.0
  return f"{int(value)}" if value == int(value) else f"{value:.1f}"


def distance_text(km: float) -> str:
  return f"{km:.1f}" if km < 100 else f"{km:.0f}"


def litres_text(litres: float) -> str:
  return f"{litres:.2f}" if litres < 10 else f"{litres:.1f}"


# --- data ------------------------------------------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class Card:
  label: str
  value: str
  unit: str = ""
  bar: float = 0.0                 # 0..1
  bar_color: Color = BAR_FILL
  used: tuple[float, float] | None = None   # summary fuel: the hatched (from, to) part of the bar
  hit: bool = False                # value in amber
  empty: bool = False              # no reading: a faint dash


@dataclass(frozen=True, slots=True)
class WelcomeData:
  outside_c: float | None
  cards: tuple[Card, Card, Card, Card]
  epoch_s: float | None = None
  door_open: bool = True


@dataclass(frozen=True, slots=True)
class SummaryData:
  distance_km: float
  op_percent: int
  started_s: float | None
  ended_s: float | None
  duration_s: float
  avg_kph: float
  max_kph: float
  stopped_s: float
  idle_s: float
  idle_l: float
  cards: tuple[Card, Card, Card, Card]


@dataclass(frozen=True, slots=True)
class ParkData:
  since_s: float | None            # epoch when P began
  parked_s: float
  idle_l: float | None
  idle_lph: float | None


def fuel_card(percent: float | None) -> Card:
  if percent is None:
    return Card("연료", "—", empty=True)
  return Card("연료", f"{int(math.floor(percent + 0.5))}", "%", percent / 100.0)


def range_card(percent: float | None, kml: float | None, label: str = "남은 연료로", tank_l: float = TANK_L) -> Card:
  if percent is None or kml is None or kml <= 0:
    return Card(label, "—", empty=True)
  km = percent / 100.0 * tank_l * kml
  return Card(label, f"{km:.0f}", "km", percent / 100.0)


def tyre_card(tpms, fuel_percent: float | None, kml: float | None, tank_l: float = TANK_L) -> Card:
  """The lowest tyre in psi when the car sends pressures; the Traverse does not (carState.tpms stays 0), so it shows
  how far the fuel goes instead."""
  values = [getattr(tpms, k, None) for k in ("fl", "fr", "rl", "rr")] if tpms is not None else []
  values = [v for v in values if v is not None and math.isfinite(v) and v > 5.0]
  if len(values) == 4:
    low = min(values)
    return Card("타이어", f"{low:.0f}", "psi", min(1.0, low / 36.0), GREEN if low >= 30.0 else AMBER, hit=low < 30.0)
  return range_card(fuel_percent, kml, "주행 가능", tank_l)


def battery_card(volts: float | None, soc: float | None) -> Card:
  if volts is not None and 9.0 < volts < 16.5:
    # 11.8 V flat .. 12.7 V full at rest; a running engine charges at 13.5-14.7 V (full bar)
    return Card("배터리", f"{volts:.1f}", "V", max(0.0, min(1.0, (volts - 11.8) / 0.9)))
  if soc is not None and 0.0 <= soc <= 100.0:
    return Card("배터리", f"{soc:.0f}", "%", soc / 100.0)
  return Card("배터리", "—", empty=True)


def oil_card(percent: float | None) -> Card:
  if percent is None:
    return Card("엔진 오일", "—", empty=True)
  return Card("엔진 오일", f"{percent:.0f}", "%", percent / 100.0, hit=percent < 15.0)


def economy_card(kml: float | None) -> Card:
  if kml is None:
    return Card("연비", "—", empty=True)
  return Card("연비", f"{kml:.1f}", "km/L", min(1.0, kml / ECONOMY_BAR_KML), GREEN)


def used_card(litres: float | None, fuel_after: float | None, tank_l: float = TANK_L) -> Card:
  if litres is None:
    return Card("쓴 연료", "—", empty=True)
  after = (fuel_after or 0.0) / 100.0
  used = min(1.0 - after, litres / tank_l)
  return Card("쓴 연료", litres_text(litres), "L", after, used=(after, after + used) if fuel_after is not None else None)


def harsh_card(brakes: int, corners: int) -> Card:
  total = brakes + corners
  return Card("급제동 · 급커브", f"{brakes} · {corners}", bar=min(1.0, total * 0.1), bar_color=AMBER, hit=total > 0)


def welcome_cards(fuel: float | None, tpms, volts: float | None, soc: float | None, oil: float | None,
                  kml: float | None, tank_l: float = TANK_L) -> tuple[Card, Card, Card, Card]:
  return (fuel_card(fuel), tyre_card(tpms, fuel, kml, tank_l), battery_card(volts, soc), oil_card(oil))


def sample_welcome(epoch_s: float | None = None) -> WelcomeData:
  return WelcomeData(-3.0, welcome_cards(62.0, None, 12.6, None, 78.0, 9.1), epoch_s)


def sample_summary(epoch_s: float | None = None) -> SummaryData:
  now = time.time() if epoch_s is None else epoch_s
  return SummaryData(38.4, 87, now - 52 * 60, now, 52 * 60, 44.0, 112.0, 8 * 60, 0.0, 0.0,
                     (used_card(4.2, 57.0), economy_card(9.1), range_card(57.0, 9.1), harsh_card(1, 2)))


def sample_park(epoch_s: float | None = None) -> ParkData:
  now = time.time() if epoch_s is None else epoch_s
  return ParkData(now - 12 * 60, 12 * 60, 0.31, 1.6)


# --- fuel and drive bookkeeping --------------------------------------------------------------------------------------
class FuelCounter:
  """Litres from vehicleCare.fuelUsedCounter, across its 16-bit wrap; a jump over FUEL_MAX_STEP is a reset."""

  def __init__(self) -> None:
    self._last: int | None = None
    self.litres = 0.0

  def update(self, counter: int | None) -> float:
    if counter is None:
      return self.litres
    if self._last is not None:
      step = (counter - self._last) % FUEL_COUNTER_WRAP
      if step <= FUEL_MAX_STEP:
        self.litres += step * FUEL_ML_PER_COUNT / 1000.0
    self._last = counter
    return self.litres


@dataclass
class Snapshot:
  """What the car said last, kept so the offroad welcome has values (offroad the car sends no carState)."""
  outside_c: float | None = None
  fuel_percent: float | None = None
  oil_percent: float | None = None
  soc_percent: float | None = None
  history: list[tuple[float, float]] = field(default_factory=list)   # (km, litres) of recent drives
  tank_l: float = TANK_L

  def economy(self) -> float | None:
    km = sum(d for d, _ in self.history)
    litres = sum(f for _, f in self.history)
    return km / litres if litres > 0.0 else None

  def to_json(self) -> dict:
    return {"outsideC": self.outside_c, "fuelPercent": self.fuel_percent, "oilPercent": self.oil_percent,
            "socPercent": self.soc_percent, "history": [[round(d, 3), round(f, 4)] for d, f in self.history],
            "tankL": self.tank_l}

  @classmethod
  def from_json(cls, data) -> Snapshot:
    if not isinstance(data, dict):
      return cls()

    def num(key):
      value = data.get(key)
      return float(value) if isinstance(value, (int, float)) and math.isfinite(value) else None

    history = []
    for item in data.get("history") or []:
      if isinstance(item, (list, tuple)) and len(item) == 2 and all(isinstance(v, (int, float)) for v in item):
        history.append((float(item[0]), float(item[1])))
    return cls(num("outsideC"), num("fuelPercent"), num("oilPercent"), num("socPercent"), history[-RANGE_HISTORY:],
               num("tankL") or TANK_L)


@dataclass
class DriveTotals:
  """A drive so far. Kept in a file, so that a stop with the ignition off for under DRIVE_JOIN_S, or a HUD that
  restarted on the way, goes on with the drive instead of starting it over (its start time was the last ignition's, or
  the restart's)."""
  started_s: float = 0.0        # epoch
  saved_s: float = 0.0          # epoch of its last moment
  distance_m: float = 0.0
  auto_m: float = 0.0
  duration_s: float = 0.0       # with the ignition on
  moving_s: float = 0.0
  max_kph: float = 0.0
  hard_brakes: float = 0.0
  hard_corners: float = 0.0
  litres: float = 0.0
  stopped_s: float = 0.0
  idle_s: float = 0.0
  idle_l: float = 0.0

  def after(self, earlier: DriveTotals | None) -> DriveTotals:
    """This part of a drive with the parts before it."""
    if earlier is None:
      return self
    total = {f.name: getattr(self, f.name) + getattr(earlier, f.name) for f in fields(self)}
    total.update(started_s=earlier.started_s, saved_s=self.saved_s, max_kph=max(self.max_kph, earlier.max_kph))
    return DriveTotals(**total)


DRIVE_LIVE_PATH = "/dev/shm/cluster_drive.json"   # renewed with the drive hold
DRIVE_PATH = "/data/media/0/carrotlink_sidecar/cluster_drive.json"   # as the drive ends; survives a reboot


def write_drive(totals: DriveTotals, path: str) -> None:
  try:
    tmp = f"{path}.tmp"
    with open(tmp, "w", encoding="utf-8") as f:
      f.write(json.dumps({key: round(value, 3) for key, value in asdict(totals).items()}))
    os.replace(tmp, path)
  except Exception as exc:
    print(f"cluster screens: drive write failed: {exc}")


def read_drive(paths: tuple[str, ...], now: float) -> DriveTotals | None:
  """The newest saved drive this one goes on with: it moved, and ended (or was last saved) under DRIVE_JOIN_S ago."""
  found = []
  for path in paths:
    try:
      with open(path, encoding="utf-8") as f:
        data = json.load(f)
      totals = DriveTotals(**{item.name: float(data[item.name]) for item in fields(DriveTotals)})
      if all(math.isfinite(value) for value in asdict(totals).values()):
        found.append(totals)
    except Exception:
      continue
  last = max(found, key=lambda totals: totals.saved_s, default=None)
  if last is None or last.distance_m < SUMMARY_MIN_DISTANCE_M or not 0.0 <= now - last.saved_s <= DRIVE_JOIN_S:
    return None
  return last


SNAPSHOT_PATH = "/data/media/0/carrotlink_sidecar/cluster_screens.json"   # survives reboots; no secrets in it


def load_snapshot(path: str = SNAPSHOT_PATH) -> Snapshot:
  try:
    with open(path, encoding="utf-8") as f:
      return Snapshot.from_json(json.load(f))
  except Exception:
    return Snapshot()


def save_snapshot(snapshot: Snapshot, path: str = SNAPSHOT_PATH) -> None:
  try:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = f"{path}.tmp"
    with open(tmp, "w", encoding="utf-8") as f:
      f.write(json.dumps(snapshot.to_json()))
    os.replace(tmp, path)
  except Exception as exc:
    print(f"cluster screens: snapshot save failed: {exc}")


# --- keeping the panel on offroad --------------------------------------------------------------------------------------
# Offroad the HUD process exits and the panel is dimmed (cluster_autorun). The welcome and the summary need it on, so
# both output gates (cluster_autorun._hud_output_allowed and main.ClusterHudOutputGateParamReader) also let it run while
# a hold file says so, and while the preview setting is on. The hold expires by itself, so a crash cannot leave the
# panel lit: the director renews a short "drive" hold while driving (so the gate stays open across onroad -> offroad
# long enough to draw the summary), then writes the summary's; a door opening offroad writes the welcome's.
HOLD_PATH = "/dev/shm/cluster_screen_hold.json"
DOOR_PATH = "/dev/shm/params/d/OffroadDoorOpen"      # navdy_bridge: raw CAN offroad, carState.doorOpen onroad
PREVIEW_PARAM = "ClusterScreenPreview"
PREVIEW_PARAM_PATH = "/data/params/d/ClusterScreenPreview"
PREVIEW_OFFROAD_S = 600.0   # offroad, the preview lights the panel this long after it was turned on
DRIVE_HOLD_S = 8.0
DRIVE_HOLD_RENEW_S = 2.0
QUIET_PATH = "/dev/shm/cluster_screen_quiet"   # epoch until which a door opening is someone getting out
LAYOUT3 = 3


def read_quiet(path: str = QUIET_PATH, now: float | None = None) -> bool:
  try:
    with open(path, encoding="utf-8") as f:
      until = float(f.read(32).strip())
  except Exception:
    return False
  return until > (time.time() if now is None else now)


def write_quiet(until: float, path: str = QUIET_PATH) -> None:
  try:
    tmp = f"{path}.tmp"
    with open(tmp, "w", encoding="utf-8") as f:
      f.write(f"{until:.1f}")
    os.replace(tmp, path)
  except Exception as exc:
    print(f"cluster screens: quiet write failed: {exc}")


def read_hold(path: str = HOLD_PATH, now: float | None = None) -> tuple[str, float] | None:
  """(kind, until epoch) while a hold is valid."""
  try:
    with open(path, encoding="utf-8") as f:
      data = json.load(f)
    kind, until = str(data["kind"]), float(data["until"])
  except Exception:
    return None
  return (kind, until) if until > (time.time() if now is None else now) else None


def write_hold(kind: str, until: float, path: str = HOLD_PATH, summary: SummaryData | None = None) -> None:
  try:
    tmp = f"{path}.tmp"
    hold: dict[str, object] = {"kind": kind, "until": round(until, 1)}
    if summary is not None:
      hold["summary"] = asdict(summary)
    with open(tmp, "w", encoding="utf-8") as f:
      f.write(json.dumps(hold))
    os.replace(tmp, path)
  except Exception as exc:
    print(f"cluster screens: hold write failed: {exc}")


def read_hold_summary(path: str, now: float) -> tuple[SummaryData, float] | None:
  """The summary a summary hold carries, and the hold's end (epoch), while it is valid."""
  try:
    with open(path, encoding="utf-8") as f:
      data = json.load(f)
    until = float(data["until"])
    if data["kind"] != SUMMARY or until <= now:
      return None
    fields = dict(data["summary"])
    cards = tuple(Card(**{**card, "bar_color": tuple(card["bar_color"]),
                          "used": None if card.get("used") is None else tuple(card["used"])})
                  for card in fields.pop("cards"))
    if len(cards) != 4:
      return None
    return SummaryData(**fields, cards=cards), until
  except Exception:
    return None


def read_door(path: str = DOOR_PATH) -> bool | None:
  try:
    with open(path, "rb") as f:
      raw = f.read(8).strip()
  except OSError:
    return None
  return raw == b"1" if raw in (b"0", b"1") else None


def read_preview(params, path: str = PREVIEW_PARAM_PATH, now: float | None = None, onroad: bool = False) -> int:
  """The preview setting (0 off, 1 welcome, 2 summary, 3 park); offroad it lapses PREVIEW_OFFROAD_S after it was set."""
  value = 0
  try:
    if params is None:
      raise LookupError("no Params")
    value = int(params.get_int(PREVIEW_PARAM))
  except Exception:   # no Params here, or a build whose params_keys.h does not know the key yet: the file itself
    try:
      with open(path, "rb") as f:
        value = int(f.read(8).strip() or b"0")
    except Exception:
      value = 0
  if value not in PREVIEW_SCREENS:
    return 0
  if not onroad:
    try:
      if (time.time() if now is None else now) - os.path.getmtime(path) > PREVIEW_OFFROAD_S:
        return 0
    except OSError:
      pass
  return value


class ScreenGate:
  """The extra offroad reason to keep layout 3's output on; one per gate, each watching the door for new openings."""

  def __init__(self, hold_path: str = HOLD_PATH, door_path: str = DOOR_PATH, preview_path: str = PREVIEW_PARAM_PATH,
               quiet_path: str = QUIET_PATH):
    self.hold_path, self.door_path, self.preview_path, self.quiet_path = hold_path, door_path, preview_path, quiet_path
    self._door = read_door(door_path)   # an open door at start is a baseline, not an opening
    self._grace_until = -1e18

  def allowed(self, params, display_mode: int, onroad: bool, now: float | None = None) -> bool:
    now = time.time() if now is None else now
    door = read_door(self.door_path)
    opened = door is True and self._door is False
    if door is not None:
      self._door = door
    if display_mode != LAYOUT3:
      return False
    hold = read_hold(self.hold_path, now)
    if opened and not onroad and (hold is None or hold[0] == WELCOME) and not read_quiet(self.quiet_path, now):
      write_hold(WELCOME, now + WELCOME_S, self.hold_path)
      hold = (WELCOME, now + WELCOME_S)
    if hold is not None or read_preview(params, self.preview_path, now, onroad) != 0:
      self._grace_until = now + EXIT_GRACE_S
      return True
    return now < self._grace_until   # the screen is still leaving


@dataclass(frozen=True, slots=True)
class Frame:
  """One frame's inputs."""
  now: float                       # monotonic s
  epoch_s: float                   # wall clock
  onroad: bool
  ignition_s: float | None = None  # monotonic s this onroad began (deviceState.startedMonoTime)
  park: bool = False               # gear P
  reverse: bool = False            # gear R
  door_open: bool = False
  speed_mps: float = 0.0
  fuel_counter: int | None = None
  fuel_percent: float | None = None
  tank_l: float | None = None      # litres of a full tank, when the car says (carState vehicleCare)
  outside_c: float | None = None
  oil_percent: float | None = None
  soc_percent: float | None = None
  battery_v: float | None = None
  tpms: object = None
  trip: object = None              # cluster_models.TripReportState while onroad
  preview: int = 0
  hold: tuple[str, float] | None = None
  layout_ready: bool = True        # onroad: the driving layout has its data (carState and modelV2)


def _clamp01(x: float) -> float:
  return 0.0 if x <= 0.0 else (1.0 if x >= 1.0 else x)


def ease_out_cubic(p: float) -> float:
  p = _clamp01(p)
  return 1.0 - (1.0 - p) ** 3


def ease_in_out_sine(p: float) -> float:
  return 0.5 - 0.5 * math.cos(math.pi * _clamp01(p))


def ease_in_quad(p: float) -> float:
  p = _clamp01(p)
  return p * p


def screen_alpha(t: float, leave: float) -> float:
  """The backdrop's opacity t s after the screen came, leave (0..1) into its going."""
  return ease_in_out_sine(t / SCREEN_BG_IN_S) * (1.0 - ease_in_out_sine((leave - LEAVE_BG_FROM) / (1.0 - LEAVE_BG_FROM)))


def item_motion(t: float, leave: float, delay: float) -> tuple[float, float]:
  """A group's (opacity, y offset px): it rises ITEM_RISE px into place from delay s after the screen came, and drifts
  up and goes as the screen leaves."""
  p = (t - delay) / ITEM_IN_S
  going = leave / LEAVE_ITEMS
  alpha = ease_in_out_sine(p) * (1.0 - ease_in_out_sine(going))
  dy = ITEM_RISE * (1.0 - ease_out_cubic(p)) - ITEM_LEAVE_DRIFT * ease_in_quad(_clamp01(going))
  return alpha, dy


class MusicMix:
  """How much of the park screen is the song (1) or the clock (0): the song while it plays (and PAUSE_GRACE_S after it
  pauses, so a short pause does not swap the screen), eased over MIX_S either way."""

  def __init__(self) -> None:
    self._p: float | None = None
    self._last: float | None = None
    self._playing_at: float | None = None

  def update(self, has_song: bool, playing: bool, now: float) -> float:
    if has_song and playing:
      self._playing_at = now
    music = has_song and self._playing_at is not None and now - self._playing_at < PAUSE_GRACE_S
    target = 1.0 if music else 0.0
    if self._p is None:
      self._p = target
    else:
      step = max(0.0, min(0.5, now - (self._last if self._last is not None else now))) / MIX_S
      self._p = min(target, self._p + step) if target > self._p else max(target, self._p - step)
    self._last = now
    return ease_in_out_sine(self._p)


@dataclass(frozen=True, slots=True)
class Screen:
  kind: str
  alpha: float                     # the backdrop's opacity (1: the screen alone)
  data: object
  preview: bool = False
  t: float = 99.0                  # s since it came (99: long settled)
  leave: float = 0.0               # 0..1 into its going
  under: str = LAYOUT              # what it fades over: the driving layout, or black


def layout_warm_due(screen: Screen | None) -> bool:
  """Whether `screen` hides the driving layout fully and stands still, so a long frame drawing it underneath shows."""
  return (screen is not None and screen.kind in (WELCOME, SUMMARY) and screen.alpha >= 1.0 and screen.leave == 0.0
          and screen.t >= LAYOUT_WARM_AFTER_S)


class ScreenDirector:
  """Which screen to show, and its data, frame by frame."""

  def __init__(self, snapshot: Snapshot | None = None, save=save_snapshot, hold_path: str | None = HOLD_PATH,
               drive_paths: tuple[str, ...] | None = None) -> None:
    self.snapshot = snapshot if snapshot is not None else load_snapshot()
    self._save = save
    self._hold_path = hold_path
    self._onroad: bool | None = None
    self._fuel = FuelCounter()
    self._trip = None
    self._drive_paths = drive_paths if drive_paths is not None else (
      (DRIVE_LIVE_PATH, DRIVE_PATH) if hold_path == HOLD_PATH else ())   # the first while driving, all at its end
    self._earlier: DriveTotals | None = None     # the parts of this drive before the last ignition, or HUD restart
    self._ignition_s = 0.0                       # monotonic
    self._unseen_s = 0.0                         # of this ignition, before the HUD ran
    self._drive_now0 = 0.0
    self._stopped_s = 0.0
    self._idle_s = 0.0
    self._idle_l0: float | None = None
    self._idle_total_l = 0.0
    self._park_since: float | None = None       # monotonic
    self._park_epoch: float | None = None
    self._park_l0 = 0.0
    self._park_rate: list[tuple[float, float]] = []   # (now, litres) over the last minute
    self._oil_seen: float | None = None
    self._last_now: float | None = None
    self._next_hold = 0.0
    self._summary: SummaryData | None = None
    self._summary_until = -1e9                  # monotonic
    self._shown: str | None = None
    self._data: object = None
    self._preview = False
    self._enter_at = 0.0
    self._under = LAYOUT
    self._leave_at: float | None = None
    self._leave_under = LAYOUT
    self._leave_s = LEAVE_S
    self._reverse_since: float | None = None    # monotonic
    self._layout_at: float | None = None        # the last frame the driving layout was drawn
    self._blank_until = -1e9
    self._quiet_path = QUIET_PATH if hold_path == HOLD_PATH else None

  def _hold(self, kind: str, until_epoch: float, summary: SummaryData | None = None) -> None:
    if self._hold_path:
      write_hold(kind, until_epoch, self._hold_path, summary)

  def _resume_summary(self, f: Frame) -> None:
    # A run that starts offroad inside a summary hold replaces one that stopped while showing the summary, which only
    # that run's memory held. 2026-12-21 13:21, route 0000032c: the video encoder hung as the car parked and took down
    # every encoder session, the HUD's too; the HUD restarted 7 s later and the panel stayed dark until the hold ended.
    if not self._hold_path or f.hold is None or f.hold[0] != SUMMARY:
      return
    resumed = read_hold_summary(self._hold_path, f.epoch_s)
    if resumed is not None:
      self._summary, until = resumed
      self._summary_until = f.now + (until - f.epoch_s)

  # -- the drive ------------------------------------------------------------------------------------------------------
  def _start_drive(self, f: Frame) -> None:
    self._drive_now0 = f.now
    known = f.ignition_s is not None and 0.0 < f.ignition_s <= f.now
    self._ignition_s = f.ignition_s if known else f.now
    self._earlier = read_drive(self._drive_paths, f.epoch_s)
    seen_until = f.epoch_s - (f.now - self._ignition_s)
    if self._earlier is not None:   # a HUD that restarted: what came before it is in there
      seen_until = max(seen_until, self._earlier.saved_s)
    self._unseen_s = max(0.0, f.epoch_s - seen_until)
    self._fuel = FuelCounter()
    self._fuel.update(f.fuel_counter)
    self._trip = None
    self._stopped_s = self._idle_s = self._idle_total_l = 0.0
    self._idle_l0 = None
    self._park_since = self._park_epoch = None
    self._oil_seen = f.now
    self._summary_until = -1e9
    self._next_hold = 0.0

  def _totals(self, f: Frame) -> DriveTotals:
    trip = self._trip

    def num(name: str) -> float:
      return float(getattr(trip, name, 0.0) or 0.0)

    idle_l = self._idle_total_l
    if self._idle_l0 is not None:
      idle_l += max(0.0, self._fuel.litres - self._idle_l0)
    distance = num("distance_m")
    part = DriveTotals(
      # from the ignition, by the clock as it is now: it may have been set right on the way
      started_s=f.epoch_s - (f.now - self._ignition_s), saved_s=f.epoch_s, distance_m=distance,
      auto_m=distance * num("auto_ratio_percent") / 100.0, duration_s=num("duration_s") + self._unseen_s,
      moving_s=num("moving_time_s"), max_kph=num("max_speed_kph"), hard_brakes=num("hard_brake_count"),
      hard_corners=num("hard_corner_count"), litres=self._fuel.litres, stopped_s=self._stopped_s, idle_s=self._idle_s,
      idle_l=idle_l)
    return part.after(self._earlier)

  def _qualifies(self) -> bool:
    trip = self._trip
    return (float(getattr(trip, "distance_m", 0.0) or 0.0) >= SUMMARY_MIN_DISTANCE_M
            or float(getattr(trip, "duration_s", 0.0) or 0.0) >= SUMMARY_MIN_DURATION_S)

  def _end_drive(self, f: Frame) -> None:
    trip = self._trip
    total = self._totals(f)
    self._idle_l0 = None
    self._park_since = self._park_epoch = None
    if trip is not None:
      for path in self._drive_paths:
        write_drive(total, path)
    litres = self._fuel.litres if self._fuel.litres > 0.0 else None
    km = float(getattr(trip, "distance_m", 0.0) or 0.0) / 1000.0
    if km >= RANGE_MIN_DRIVE_KM and (litres or 0.0) >= RANGE_MIN_DRIVE_L:
      self.snapshot.history = (self.snapshot.history + [(km, litres or 0.0)])[-RANGE_HISTORY:]
    self._save(self.snapshot)
    if self._quiet_path:
      write_quiet(f.epoch_s + WELCOME_QUIET_S, self._quiet_path)
    if trip is None or not self._qualifies():
      self._summary = None
      return
    avg_kph = float(getattr(trip, "average_speed_kph", 0.0) or 0.0)
    if self._earlier is not None and total.moving_s > 0.0:
      avg_kph = total.distance_m / total.moving_s * 3.6
    km = total.distance_m / 1000.0
    litres = total.litres if total.litres > 0.0 else None
    kml = km / litres if litres is not None and litres >= ECONOMY_MIN_FUEL_L and km > 0.1 else None
    fuel_after = self.snapshot.fuel_percent
    self._summary = SummaryData(
      distance_km=km, op_percent=int(round(total.auto_m / total.distance_m * 100.0)) if total.distance_m > 0.0 else 0,
      started_s=total.started_s, ended_s=f.epoch_s, duration_s=total.duration_s, avg_kph=avg_kph, max_kph=total.max_kph,
      stopped_s=total.stopped_s, idle_s=total.idle_s, idle_l=total.idle_l,
      cards=(used_card(litres, fuel_after, self.snapshot.tank_l), economy_card(kml),
             range_card(fuel_after, self.snapshot.economy() or kml, tank_l=self.snapshot.tank_l),
             harsh_card(int(total.hard_brakes), int(total.hard_corners))))
    self._summary_until = f.now + SUMMARY_S
    self._hold(SUMMARY, f.epoch_s + SUMMARY_S, self._summary)

  def _track_onroad(self, f: Frame, dt: float) -> None:
    litres = self._fuel.update(f.fuel_counter)
    if f.trip is not None:
      self._trip = f.trip
    s = self.snapshot
    if f.fuel_percent is not None:
      s.fuel_percent = f.fuel_percent
      s.tank_l = f.tank_l or TANK_L
    if f.outside_c is not None:
      s.outside_c = f.outside_c
    if f.soc_percent is not None:
      s.soc_percent = f.soc_percent
    if f.oil_percent is not None and self._oil_seen is not None and f.now - self._oil_seen >= OIL_SETTLE_S:
      s.oil_percent = f.oil_percent
    if f.park:
      if self._park_since is None:
        self._park_since, self._park_epoch, self._park_l0 = f.now, f.epoch_s, litres
        self._park_rate = []
        self._idle_l0 = litres
      self._idle_s += dt
      self._park_rate.append((f.now, litres))
      while len(self._park_rate) > 2 and f.now - self._park_rate[0][0] > IDLE_RATE_WINDOW_S:
        self._park_rate.pop(0)
    else:
      if self._idle_l0 is not None:
        self._idle_total_l += max(0.0, litres - self._idle_l0)
      self._park_since = self._park_epoch = None
      self._idle_l0 = None
      if f.speed_mps < 0.3:
        self._stopped_s += dt
    if f.now >= self._next_hold:
      self._next_hold = f.now + DRIVE_HOLD_RENEW_S
      if self._quiet_path:
        write_quiet(f.epoch_s + WELCOME_QUIET_S, self._quiet_path)
      if self._trip is not None:
        for path in self._drive_paths[:1]:
          write_drive(self._totals(f), path)
      if self._qualifies():
        self._hold("drive", f.epoch_s + DRIVE_HOLD_S)

  def _park_data(self, f: Frame) -> ParkData | None:
    if self._park_since is None:
      return None
    litres = self._fuel.litres - self._park_l0 if f.fuel_counter is not None else None
    rate = None
    if len(self._park_rate) >= 2:
      (t0, l0), (t1, l1) = self._park_rate[0], self._park_rate[-1]
      if t1 - t0 >= 10.0:
        rate = max(0.0, (l1 - l0) / (t1 - t0) * 3600.0)
    return ParkData(self._park_epoch, f.now - self._park_since, litres, rate)

  # -- the screen -----------------------------------------------------------------------------------------------------
  def update(self, f: Frame) -> Screen | None:
    dt = 0.0 if self._last_now is None else max(0.0, min(0.5, f.now - self._last_now))
    self._last_now = f.now
    if self._onroad is None:
      if f.onroad:
        self._start_drive(f)
      else:
        self._resume_summary(f)
    elif f.onroad and not self._onroad:
      self._start_drive(f)
    elif not f.onroad and self._onroad:
      self._end_drive(f)
    self._onroad = f.onroad
    if f.onroad:
      self._track_onroad(f, dt)

    if not (f.onroad and f.reverse):
      self._reverse_since = None
    elif self._reverse_since is None:
      self._reverse_since = f.now
    reversing = self._reverse_since is not None and f.now - self._reverse_since >= REVERSE_AFTER_S

    kind, data = None, None
    # the preview never covers the driving layout: offroad, or in P
    preview = f.preview in PREVIEW_SCREENS and (not f.onroad or f.park)
    if preview:
      kind = PREVIEW_SCREENS[f.preview]
    elif f.onroad:
      if (self._park_since is not None and f.now - self._park_since >= PARK_DELAY_S
          and f.now - self._drive_now0 >= PARK_AFTER_START_S):
        kind = PARK
    elif f.now < self._summary_until and self._summary is not None:
      kind = SUMMARY
    elif f.hold is not None and f.hold[0] == WELCOME:
      kind = WELCOME
    if kind == WELCOME:
      data = self._welcome_data(f, preview)
    elif kind == SUMMARY:
      data = self._summary or sample_summary(f.epoch_s)
    elif kind == PARK:
      data = self._park_data(f) or sample_park(f.epoch_s)

    # starting the car: an offroad screen stays, with its last data, until the driving layout can show something; the
    # reversing screen can without the road
    if (kind is None and f.onroad and not (f.layout_ready or reversing) and self._shown in (WELCOME, SUMMARY)
        and self._leave_at is None and f.now - self._drive_now0 < LAYOUT_WAIT_MAX_S):
      kind, data, preview = self._shown, self._data, self._preview

    # a screen comes over what was on the panel (the driving layout, or black when the output just turned on for it),
    # stays while it is wanted, and when another or none is wanted it leaves (to the layout onroad, to black offroad,
    # where the output turns off after it), the next one coming after
    if self._shown is not None:
      if self._leave_at is None and kind != self._shown:
        self._leave_at = f.now
        self._leave_under = LAYOUT if f.onroad else BLACK
        self._leave_s = LEAVE_SLOW_S if self._shown == WELCOME and f.onroad and not reversing else LEAVE_S
      if self._leave_at is not None and reversing and self._leave_s > LEAVE_S:   # already leaving: the rest quickly
        self._leave_at = f.now - (f.now - self._leave_at) / self._leave_s * LEAVE_S
        self._leave_s = LEAVE_S
      if self._leave_at is None:
        self._data, self._preview = data, preview
        t = f.now - self._enter_at
        return Screen(self._shown, screen_alpha(t, 0.0), self._data, self._preview, t, 0.0, self._under)
      leave = (f.now - self._leave_at) / self._leave_s
      if leave < 1.0:
        t = f.now - self._enter_at
        return Screen(self._shown, screen_alpha(t, leave), self._data, self._preview, t, leave, self._leave_under)
      self._shown, self._leave_at = None, None
      if not f.onroad:
        self._blank_until = f.now + BLANK_S
    if kind is not None:
      self._shown, self._data, self._preview = kind, data, preview
      self._enter_at, self._leave_at = f.now, None
      seen = self._layout_at is not None and f.now - self._layout_at < 1.0
      self._under = LAYOUT if seen and self._blank_until < f.now else BLACK
      return Screen(kind, 0.0, data, preview, 0.0, 0.0, self._under)
    if not f.onroad and f.now < self._blank_until:
      return Screen(BLANK, 1.0, None, False, 99.0, 0.0, BLACK)
    self._layout_at = f.now
    return None

  def _welcome_data(self, f: Frame, preview: bool) -> WelcomeData:
    s = self.snapshot
    if f.onroad:   # a preview in P: what the car says now
      fuel, outside, soc = f.fuel_percent, f.outside_c, f.soc_percent
      oil = s.oil_percent if s.oil_percent is not None else f.oil_percent
    else:   # the car's own values when it is awake (raw CAN, OffroadReadings), else the last drive's
      fuel = f.fuel_percent if f.fuel_percent is not None else s.fuel_percent
      outside = f.outside_c if f.outside_c is not None else s.outside_c
      oil = f.oil_percent if f.oil_percent is not None else s.oil_percent
      soc = f.soc_percent if f.soc_percent is not None else s.soc_percent
    if preview and fuel is None and outside is None and oil is None:
      return sample_welcome(f.epoch_s)
    return WelcomeData(outside, welcome_cards(fuel, f.tpms, f.battery_v, soc, oil, s.economy(), s.tank_l), f.epoch_s,
                       f.door_open)


# --- the panel's backlight around a screen ----------------------------------------------------------------------------
class PanelFade:
  """A 0..1 factor on the panel's brightness. A HUD woken offroad for a screen (a door opening, a preview) starts dark,
  stays dark WAKE_DARK_S while its first frames reach the panel, then comes up over WAKE_FADE_S with the screen's own
  fade; once a screen has gone offroad (BLANK) the backlight goes down over SLEEP_FADE_S before the output turns off,
  so the panel neither switches on nor off at full brightness. Eased and squared: the backlight's low end is where a
  linear ramp looks abrupt."""

  def __init__(self, wake: bool) -> None:
    self.wake = wake
    self.level = 0.0 if wake else 1.0
    self._start: float | None = None
    self._last: float | None = None

  def update(self, now: float, lit: bool) -> float:
    if self._start is None:
      self._start = self._last = now
    dt = max(0.0, now - self._last)
    self._last = now
    if self.wake and now - self._start < WAKE_DARK_S:
      lit = False
    if lit:
      self.level = min(1.0, self.level + dt / WAKE_FADE_S)
    else:
      self.level = max(0.0, self.level - dt / SLEEP_FADE_S)
    return self.factor

  @property
  def factor(self) -> float:
    return ease_in_out_sine(self.level) ** 2

  @property
  def settled(self) -> bool:
    return self.level >= 1.0


def panel_lit(screen, onroad: bool, wake: bool) -> bool:
  """Whether the panel should be up: not over a BLANK, and for a HUD woken for a screen only while one shows (or the
  car is on)."""
  if screen is not None and screen.kind == BLANK:
    return False
  return onroad or screen is not None or not wake


# --- the car's readings with the ignition off --------------------------------------------------------------------------
TRAVERSE, MALIBU = "CHEVROLET_TRAVERSE", "CHEVROLET_MALIBU_ASCM"


class OffroadReadings:
  """Outside temperature, fuel, oil life and the 12 V battery from raw CAN while the ignition is off. card, which fills
  vehicleCare onroad, does not run then, but the ECM and the battery sensor keep sending on bus0 while the car is awake,
  as it is once a door opens (2026-12-16, Traverse with the ignition off: 0x3FC, 0x4D1, 0x3F9, 0x4EF and 0x3F3 all at
  their usual rates). The same decoders as card; a value older than its decoder's limit is dropped, so a car that
  falls asleep goes back to the last drive's values."""

  def __init__(self, fingerprint: str | None) -> None:
    from openpilot.selfdrive.car.outside_air_temp import TraverseOutsideAirTemp
    from openpilot.selfdrive.car.vehicle_care import MalibuVehicleCare, TraverseVehicleCare
    self.care = TraverseVehicleCare() if fingerprint == TRAVERSE else MalibuVehicleCare() if fingerprint == MALIBU else None
    self.oat = TraverseOutsideAirTemp() if fingerprint in (TRAVERSE, MALIBU) else None
    self._engine_since_ns: int | None = None

  @property
  def supported(self) -> bool:
    return self.care is not None or self.oat is not None

  def update(self, can_list, now_ns: int) -> dict:
    out = {}
    if self.oat is not None:
      celsius = self.oat.update(can_list, now_ns)
      if celsius is not None:
        out["outside_c"] = celsius
    if self.care is not None:
      values = self.care.update(can_list, now_ns)
      if values.get("fuel_level") is not None:
        out["fuel_percent"] = values["fuel_level"] * 100.0
      if values.get("engine") is None:
        self._engine_since_ns = None
      else:   # a just-woken ECM reads a stale oil life for a moment (OIL_SETTLE_S)
        if self._engine_since_ns is None:
          self._engine_since_ns = now_ns
        if now_ns - self._engine_since_ns >= OIL_SETTLE_S * 1e9:
          out["oil_percent"] = values["engine"][1]
      if values.get("battery") is not None:
        out["battery_v"] = values["battery"][0]
      if values.get("battery_soc") is not None:
        out["soc_percent"] = values["battery_soc"]
    return out


def read_fingerprint(params) -> str | None:
  """carFingerprint of the last car seen (CarParamsPersistent), or None."""
  try:
    raw = params.get("CarParamsPersistent") if params is not None else None
    if not raw:
      return None
    from openpilot.cereal import car
    with car.CarParams.from_bytes(raw) as cp:
      return str(cp.carFingerprint) or None
  except Exception:
    return None


# --- the park screen's background --------------------------------------------------------------------------------------
def _box_blur(a, radius: int, axis: int):
  import numpy as np
  if radius <= 0:
    return a
  pad = [(0, 0)] * a.ndim
  pad[axis] = (radius + 1, radius)
  p = np.pad(a, pad, mode="edge")
  c = np.cumsum(p, axis=axis, dtype=np.float32)
  n = a.shape[axis]
  hi = np.take(c, np.arange(2 * radius + 1, 2 * radius + 1 + n), axis=axis)
  lo = np.take(c, np.arange(0, n), axis=axis)
  return (hi - lo) / float(2 * radius + 1)


def art_background(rgb, out_w: int = ART_BG_W, out_h: int = ART_BG_H):
  """The park screen's backdrop from the album art (H x W x 3 floats 0..1, square): blurred, brightened, saturated,
  darkened left to right, as the panel's view of it (the mock's 2160 px image behind the 1920x480 panel, its middle
  third). Returns out_h x out_w x 4 uint8 RGBA, drawn stretched over the whole panel."""
  import numpy as np
  img = np.asarray(rgb, dtype=np.float32)
  size = img.shape[0]
  sigma = 70.0 / 2160.0 * size
  radius = max(1, int(round(math.sqrt(12.0 * sigma * sigma / 3.0 + 1.0) * 0.5)))
  for _ in range(3):   # three box blurs ~ a gaussian
    img = _box_blur(_box_blur(img, radius, 0), radius, 1)
  img = np.clip(img * ART_BRIGHTNESS, 0.0, 1.0)
  s = ART_SATURATION
  m = np.array([[0.213 + 0.787 * s, 0.715 - 0.715 * s, 0.072 - 0.072 * s],
                [0.213 - 0.213 * s, 0.715 + 0.285 * s, 0.072 - 0.072 * s],
                [0.213 - 0.213 * s, 0.715 - 0.715 * s, 0.072 + 0.928 * s]], dtype=np.float32)
  img = np.clip(img @ m.T, 0.0, 1.0)
  # the panel shows x 120..2040 and y 840..1320 of the 2160 px image
  x0, x1 = 120.0 / 2160.0 * size, 2040.0 / 2160.0 * size
  y0, y1 = 840.0 / 2160.0 * size, 1320.0 / 2160.0 * size
  xs = x0 + (np.arange(out_w, dtype=np.float32) + 0.5) / out_w * (x1 - x0) - 0.5
  ys = y0 + (np.arange(out_h, dtype=np.float32) + 0.5) / out_h * (y1 - y0) - 0.5
  xi = np.clip(np.floor(xs).astype(int), 0, size - 2)
  yi = np.clip(np.floor(ys).astype(int), 0, size - 2)
  fx = np.clip(xs - xi, 0.0, 1.0)[None, :, None]
  fy = np.clip(ys - yi, 0.0, 1.0)[:, None, None]
  a, b = img[yi][:, xi], img[yi][:, xi + 1]
  c, d = img[yi + 1][:, xi], img[yi + 1][:, xi + 1]
  out = (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy
  fr = (np.arange(out_w, dtype=np.float32) + 0.5) / out_w
  dim = np.interp(fr, [p for p, _ in ART_DIM], [v for _, v in ART_DIM]).astype(np.float32)[None, :, None]
  bg = np.array(BG[:3], dtype=np.float32)[None, None, :] / 255.0
  out = out * (1.0 - dim) + bg * dim
  rgba = np.empty((out_h, out_w, 4), dtype=np.uint8)
  rgba[..., :3] = np.clip(out * 255.0 + 0.5, 0, 255).astype(np.uint8)
  rgba[..., 3] = 255
  return rgba


def mask_opacity(p: float) -> float:
  """The marquee's edge mask (0 at the very edge, 1 a fade's width in) at p across the fade."""
  stops = MARQUEE_FADE_STOPS
  p = max(0.0, min(1.0, p))
  for (p0, v0), (p1, v1) in zip(stops, stops[1:]):
    if p <= p1:
      return v0 + (v1 - v0) * (0.0 if p1 <= p0 else (p - p0) / (p1 - p0))
  return 1.0


def media_position_ms(media, now_ms: float) -> tuple[int, int] | None:
  """(position, duration) ms, run on from the phone's last report while it plays."""
  duration = getattr(media, "duration_ms", None)
  position = getattr(media, "position_ms", None)
  if not duration or duration <= 0 or position is None:
    return None
  if getattr(media, "is_playing", False):
    updated = getattr(media, "updated_at_ms", None) or getattr(media, "received_at_ms", None)
    if updated:
      position += max(0.0, now_ms - updated)
  return int(max(0, min(duration, position))), int(duration)


def mmss(ms: int) -> str:
  s = int(ms // 1000)
  return f"{s // 60}:{s % 60:02d}"


PARK_GEAR_SIZE, PARK_GEAR_GAP = 30.0, 16.0      # P R N D before the park screen's status row (picked 12-16)
PARK_GEAR_OFF: Color = (255, 255, 255, 64)       # .25, the gears not engaged


def gear_row(gear_text: str | None) -> tuple[tuple[str, bool], ...]:
  """The park screen's P R N D, each with whether it is lit: the car's gear, a forward gear other than D (L, M, S)
  taking D's place as on layout 2, and P while the gear is unknown, since the screen only comes up in P."""
  gear = (gear_text or "").strip().upper()[:1] or "P"
  return tuple((slot, slot == gear) for slot in ("P", "R", "N", gear if gear not in "PRN" else "D"))


def parked_parts(seconds: float) -> list[tuple[str, bool]]:
  """The parked time as (text, big) runs: "12" "분", or "1" "시간" "5" "분"."""
  minutes = max(0, int(seconds // 60))
  if minutes < 60:
    return [(str(minutes), True), ("분", False)]
  parts = [(str(minutes // 60), True), ("시간", False)]
  if minutes % 60:
    parts += [(f" {minutes % 60}", True), ("분", False)]
  return parts
