"""HUD layout 3 (ClusterHudDisplayMode 5 and 4): the "1920x462 Openpilot Custom Cluster v13.2" design, pure logic.

Left: the speed, the set speed, a 0-200 speed bar (set-speed headroom, set-speed marker, speed-camera notch) and four
follow-distance pills. Next to it, while a safety sign is ahead, that sign drawn for its kind (as the Navdy HUD did):
a speed camera or section enforcement as its limit, a bus lane, signal camera or parking camera as a red-ringed
enforcement sign, a speed bump, school zone or accident spot as a yellow warning triangle, a tunnel or rest area
as a blue sign; the distance to it under it and what it is under that. The speed turns red above a sign's limit.
Above the speed, the navigation signal and seconds left, only while timed data is fresh.
In the middle, layout 2's road scene: the lanes, the path and the cars around (radar and camera), the ego at the
bottom. At the top centre, only at a high engine rpm, our Navdy's shift light (five blocks, orange then red).
Top right, one status row: fuel ring, outside temperature, 12-hour clock. Under it on the right, the
phone's music (cover, title, artist). While navigating, a dark pill with the coming turn (TMAP's icon, distance, road,
maneuver, progress; the turn after it on its right) fades in at the top centre, another card with the arrival and the
route's traffic bar at the bottom centre. The road and vehicles stay in place as the cards fade. The pill is that of
mode 4, over the camera's picture; with a drawn road the turn stands bare on the right under the status row (TURN_X), so that
nothing covers the road, and the music under it makes room (or the map of mode 5 does).
While openpilot steers, the steering wheel beside the set speed is green, white while it could and grey while not; the set
speed is green while engaged. A blind spot lights an orange "horizon" wash on its side, and the
turn signal (or a lane change) an "ambient" curtain along the top half on its side, white. Signalling into an
occupied blind spot turns both red and pulses them every 1.3 s. Green turn arrows above the road flash with the
turn lamps (lever, hazards or OBD dongle). In R another screen takes this one's place (cluster_reverse.py).

The design is 1920x462; the panel is 1920x480. The washes run the full panel height and the curtain hugs the top edge,
the content keeps the design's own positions shifted down by CONTENT_Y so its 231 px centre line sits at the panel's.
Fonts are Wanted Sans (the design asks for weights 200-700; Wanted Sans starts at 400, so 200/300 use Regular).
Everything here is free of raylib so it can be tested on a Mac; cluster_layout3_draw.py does the drawing.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

try:
  import cluster_layout2 as L2
  from cluster_config import kst_clock_text_12h
  from cluster_models import ClusterUiState
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster.cluster_config import kst_clock_text_12h
  from openpilot.selfdrive.carrot.cluster.cluster_models import ClusterUiState

Color = tuple[int, int, int, int]

DESIGN_W = 1920.0
PANEL_H = 480.0
DESIGN_H = 462.0
CONTENT_Y = (PANEL_H - DESIGN_H) * 0.5

BG: Color = (6, 9, 15, 255)
WHITE: Color = (255, 255, 255, 255)
ACCENT: Color = WHITE                      # theme "white"
LANE_CHANGE: Color = WHITE                 # the turn-signal curtain: white (asked for, not the theme colour)
TEXT_MUTED: Color = (255, 255, 255, 166)   # rgba(255,255,255,0.65)
OVERSPEED: Color = (255, 92, 108, 255)     # #FF5C6C
DANGER: Color = (239, 68, 68, 255)         # #EF4444
SIGN_RING: Color = (225, 29, 72, 255)      # #E11D48
SIGN_TEXT: Color = (17, 24, 39, 255)       # #111827
TRACK: Color = (255, 255, 255, 36)         # rgba(255,255,255,0.14)
TICK_TEXT: Color = (255, 255, 255, 115)    # rgba(255,255,255,0.45)
CRUISE_OFF: Color = (255, 255, 255, 56)    # rgba(255,255,255,0.22)
COVER_LINE: Color = (255, 255, 255, 36)

# left driving group (design px): left 90, top 96, width 360
LEFT_X, LEFT_W = 90.0, 360.0
LEFT_CX = LEFT_X + LEFT_W * 0.5
SPEED_CY = 96.0 + 70.0                     # row 1: 140 px
CRUISE_CY = 96.0 + 140.0 + 10.0 + 27.0     # row 2: 54 px after a 10 px gap
TARGET_CY = 78.0                           # applied speed and the English C4 reason, in a row above the speed
TARGET_SIZE, TARGET_TAG_H, TARGET_GAP = 38.0, 22.0, 9.0
TARGET_SIGNAL_UP = 19.0                    # the navigation's signal makes room for it
TARGET_BADGE: Color = (255, 165, 37, 255)
TARGET_INK: Color = (20, 14, 6, 255)
TARGET_IN_S, TARGET_OUT_S = 0.26, 0.24
# the steering wheel (an SF Symbol) turns as the car's own does, as far to the right of the set speed as the pedals are to its left
WHEEL_CX, WHEEL_D = LEFT_X + LEFT_W - 55.0, 50.0
WHEEL_OFF: Color = (118, 122, 130, 255)
WHEEL_FADE_S = 0.25
BAR_Y = 96.0 + 140.0 + 10.0 + 54.0 + 18.0  # row 3: 6 px bar after an 18 px gap
BAR_H = 6.0
TICK_Y = BAR_Y + BAR_H + 6.0               # tick labels: 16 px row, 6 px below the bar
PILL_Y = TICK_Y + 16.0 + 14.0              # row 4: 13 px pills after a 14 px gap
PILL_H, PILL_GAP = 13.0, 10.0
GAUGE_MAX = 200.0

# speed-camera module: left 486, width 152, the same two rows
CAM_CX = 486.0 + 76.0
SIGN_R, SIGN_RING_W = 61.0, 11.0
INFO_RING: Color = (37, 99, 235, 255)      # #2563EB, a facility or traffic-information sign
CAUTION_FILL: Color = (255, 196, 0, 255)   # the warning triangle's yellow
SIGN_INK: Color = (10, 10, 12, 255)        # pictograms
SIGNAL_LAMPS: tuple[Color, Color, Color] = ((239, 48, 84, 255), (250, 204, 21, 255), (34, 197, 94, 255))
TRI_HALF_W, TRI_TOP, TRI_BOTTOM = 76.0, -72.0, 60.0   # the warning triangle around the sign's centre
CAPTION_CY = 96.0 + 140.0 + 10.0 + 54.0 + 21.0         # under the distance, on the speed bar's row
CAPTION_SIZE = 22.0

# A traffic head and timer above the speed. The middle lens is reserved for directional lamps.
SIGNAL_CY, SIGNAL_W, SIGNAL_H = 47.0, 244.0, 66.0
SIGNAL_X = LEFT_CX - SIGNAL_W * 0.5
SIGNAL_R, SIGNAL_STEP = 18.5, 47.0
SIGNAL_LAMPS_W = SIGNAL_H + 2.0 * SIGNAL_STEP    # without the seconds
SIGNAL_RED: Color = (255, 65, 73, 255)
SIGNAL_GREEN: Color = (51, 227, 131, 255)
SIGNAL_UNLIT: Color = (44, 49, 59, 255)
SIGNAL_SLOT = {"red": 0, "left": 1, "right": 1, "uturn": 1, "green": 2}

CLOCK_CY = 26.0 + 21.0

# the shift light, as on our Navdy (RpmShiftRenderer, 2026-09): five blocks at the top centre, dark under 4000 rpm;
# from 4000 the two outer blocks orange, from 4500 the four outer, from 5000 all five with the middle red, from 5500
# all red and blinking. It is seldom lit, so it takes the top centre (user, 2026-12-12): on the clock's row, or under
# the turn pill (and its next-turn tab) while navigating. An alert banner wins that spot: the light fades out while
# one shows (it read as part of the banner, and pushing the banner down hid the ego: user). While lit the dark
# blocks show as faint slots, so the stage reads as a count. A stage drops only SHIFT_HYSTERESIS_RPM under its
# threshold, so an rpm sitting on one does not flicker it, and once the rpm falls under 4000 (an upshift) the last
# stage holds SHIFT_HOLD_S and fades over SHIFT_FADE_S. The Navdy blinked every 0.16 s; the HUD draws 10 frames a
# second, so 0.2 s keeps the on and off frames even.
SHIFT_RPMS = (4000.0, 4500.0, 5000.0, 5500.0)
SHIFT_RPMS_DIESEL = (3000.0, 3400.0, 3800.0, 4200.0)   # power peaks at 4000 on the Elantra's 1.6 diesel
SHIFT_HYSTERESIS_RPM = 150.0
SHIFT_HOLD_S, SHIFT_FADE_S = 0.3, 0.25
SHIFT_ORANGE: Color = (255, 159, 10, 255)  # #FF9F0A, the Navdy's
SHIFT_RED: Color = (255, 59, 48, 255)      # #FF3B30
SHIFT_SLOT: Color = (255, 255, 255, 28)    # a dark block while the light is lit
SHIFT_BLOCKS = 5
SHIFT_W = 360.0                            # the speed column's width
SHIFT_H, SHIFT_GAP, SHIFT_R = 13.0, 10.0, 3.0   # the follow-gap pills' height and gap (22 px read too heavy: user)
SHIFT_CY = CLOCK_CY
SHIFT_NAV_GAP = 10.0                       # under the turn pill or its tab
SHIFT_BLINK_S = 0.2
# the top-right status row, one style for all three: fuel | outside temperature | clock, right-aligned to the music
# column's edge (90 from the panel edge, as the speed column sits 90 from the left). Same text size and colour, the
# same icon height and tint (both SF Symbols), thin dividers between them.
CLOCK_RIGHT = DESIGN_W - 90.0
STATUS_SIZE = 32.0                         # every text in the row
STATUS_ICON_H = 26.0                       # the thermometer's height, the fuel ring's diameter
STATUS_ICON_GAP = 8.0                      # icon to its value
STATUS_GAP = 18.0                          # either side of a divider
STATUS_DIVIDER_W, STATUS_DIVIDER_H = 2.0, 22.0
STATUS_DIVIDER: Color = (255, 255, 255, 46)
STATUS_ICON: Color = TEXT_MUTED
# fuel: SF Symbol fuelpump.circle whose ring fills clockwise from 12 o'clock with the level, over a dim track, as the
# Navdy HUD's fuel gauge does; the ring (and the percentage) turn yellow at 20 % and red under 10 %
FUEL_D = STATUS_ICON_H
FUEL_RING_W = FUEL_D * 0.5 * 0.163         # the symbol's own ring stroke (tools/split_fuelpump_circle.py measures it)
FUEL_TRACK: Color = (255, 255, 255, 82)    # 32 % white
FUEL_LOW_PERCENT = 20.0                    # at or under: yellow
FUEL_VERY_LOW_PERCENT = 10.0               # under: red

# Keep layout 2's scene at the same height with or without directions. Leave room below the tyres for the
# arrival card. The ground extends past the bottom edge even when the card is hidden.
SCENE_SCALE = 0.8
SCENE_Y = PANEL_H * (1.0 - SCENE_SCALE) - 42.0
NAV_FADE_S = 0.5

# the coming turn while navigating: a dark pill at the top centre, over the road scene, so the turn, the scene and the
# arrival card under it make one centred column between the speed and the music: TMAP's icon, the distance, a
# hairline, the road over the maneuver, the progress to the turn along the bottom. The turn after it, when there is
# one, hangs under the pill's middle in a small darker tab. The alert banner moves under them while they show.
# The pill is as wide as what it says (it was the scene's full width, mostly empty: user, 2026-12-12): the distance
# gets a fixed slot (the widest "888 m" or "88.8 km") so the pill does not twitch as it counts down, the road column
# fits the longer of the road and the maneuver, and a road longer than TBT_TEXT_MAX_W scrolls like the song title.
TBT_MAX_W = 640.0   # never wider than the road scene (880 x SCENE_SCALE, rounded down)
TBT_MIN_W = 300.0
TBT_TEXT_MIN_W, TBT_TEXT_MAX_W = 90.0, 300.0
TBT_RESIZE_S = 0.25  # a new road or m <-> km eases the width over about this long
TBT_H = 90.0
TBT_Y = 12.0
TBT_R = 24.0
TBT_PAD = 18.0
CARD_FILL: Color = (17, 20, 27, 255)
CARD_FOOT_FILL: Color = (11, 13, 19, 255)
CARD_LINE: Color = (255, 255, 255, 30)
TBT_ICON = 62.0
TBT_VALUE_SIZE, TBT_UNIT_SIZE = 46.0, 21.0
TBT_ROAD_SIZE, TBT_LABEL_SIZE = 25.0, 19.0
TBT_BAR_H = 3.0
# about 1.3x the first cut, which read too small on the panel (user, 2026-12-12)
NEXT_TAB_W, NEXT_TAB_H, NEXT_TAB_R = 214.0, 50.0, 16.0   # the part showing under the pill
NEXT_TURN_ICON = 34.0
NEXT_TURN_LABEL_SIZE, NEXT_TURN_SIZE, NEXT_TURN_UNIT_SIZE = 20.0, 30.0, 19.0

# Over a drawn road (modes 3 and 5) the same without a card (user, 2026-12-29: every card looked put on top of the screen), in the
# column on the right, between the status row and the map or the music: the icon, beside it the distance and the turn after it,
# under those the road, or the maneuver where it has no name (panel px). Well under the row, which steps back while the turn is
# there: close together and both white they read as one (user, 2026-12-29).
TURN_X, TURN_RIGHT = 1470.0, DESIGN_W - 90.0
TURN_ICON, TURN_ICON_CY, TURN_TEXT_X = 70.0, 157.0, TURN_X + 82.0
TURN_CY, TURN_ROAD_CY = 144.0, 187.0
TURN_VALUE_SIZE, TURN_UNIT_SIZE, TURN_ROAD_SIZE = 56.0, 24.0, 26.0
TURN_ROAD: Color = (255, 255, 255, 215)
TURN_NEXT_ICON, TURN_NEXT_LABEL_SIZE, TURN_NEXT_SIZE, TURN_NEXT_UNIT_SIZE = 26.0, 19.0, 26.0, 17.0
TURN_NEXT_CY, TURN_NEXT_GAP = 149.0, 12.0
TURN_BOTTOM = 202.0
TURN_STATUS = 0.58           # the row's strength over it, but for a low tank's color
# It stays there over the right window camera's picture, on a shade that lets it be read. The sport screen has its time there: that turn
# stands at the top centre, over the speed (user, 2026-12-29), as wide as it is.
TURN_SHADE_RX, TURN_SHADE_RY = 290.0, 92.0
TURN_SHADE = ((0.0, (*BG[:3], 214)), (0.55, (*BG[:3], 176)), (1.0, (*BG[:3], 0)))
TURN_TOP_DY, TURN_TOP_ROAD_W, TURN_TOP_NEXT_GAP = -98.0, 400.0, 28.0

# The lanes at the next lane guidance point, in the middle over the road's far end between the turn arrows: the arrows painted on
# each, those to be in white on a box of their color (panel px)
LANES_CY, LANES_SIZE = 48.0, 46.0
LANES_PITCH, LANES_PITCH_MIN = 60.0, 20.0
LANES_SIDE = 148.0                          # they reach so far to each side, up to the lamps; very many of them farther
LANES_BOX_W, LANES_BOX_H, LANES_BOX_R = 0.92, 1.32, 0.26   # the box: of the pitch, and of the arrow's size
LANES_BOTTOM = LANES_CY + LANES_SIZE * LANES_BOX_H * 0.5
LANES_ATLAS, LANES_CELL = Path(__file__).resolve().parent / "assets" / "lane_arrows.png", 72.0 / 64.0      # its cells have a margin
LANES_OTHER, LANES_LEADS = 84, 150          # alpha: arrows the route does not take, and those it could but not best


# The alert banner (an openpilot event), layout 3's own: larger than layout 2's (its 24 px title was hard to read on
# the 9.2-inch panel) and drawn with soft edges, since the panel's frames have no multisampling and a 1.5 px rounded
# outline and the icon's circle came out jagged (user, 2026-12-12). Its text is the layout's Wanted Sans.
ALERT_Y = 82.0
ALERT_AR_Y = 18.0           # over the camera's picture (cluster_ar_draw)
ALERT_TITLE_SIZE, ALERT_TITLE_SIZE_BIG, ALERT_TITLE_MIN = 36.0, 40.0, 28.0
ALERT_DETAIL_SIZE = 25.0
ALERT_ICON, ALERT_ICON_BIG = 48.0, 54.0
ALERT_H = {(False, False): 74.0, (True, False): 80.0, (False, True): 106.0, (True, True): 114.0}  # (big, detail)
ALERT_R = 24.0             # as round as the turn pill
ALERT_PAD_L, ALERT_GAP, ALERT_PAD_R = 22.0, 18.0, 32.0
ALERT_MIN_W = 360.0
ALERT_MAX_TEXT_W = 760.0
ALERT_LINE_W, ALERT_LINE_W_CRITICAL = 2.5, 3.0
# That banner is mode 4's. Over a drawn road (modes 3 and 5) the alert stands without a box under our car, in the arrival card's
# place, so that it hides nothing of the road ahead (user, 2026-12-29); in R, where the distance behind us is there, over the car.
ALERT_LOW_CY, ALERT_LOW_NAV_CY, ALERT_LOW_ALONE_DY = 424.0, 411.0, 15.0   # the title, panel px: the car is higher while navigating
ALERT_REVERSE_CY = 120.0
ALERT_LOW_SIZE, ALERT_LOW_SIZE_CRITICAL, ALERT_LOW_DETAIL_SIZE = 36.0, 42.0, 24.0
ALERT_LOW_DETAIL_GAP = 17.0                                             # from the title's lower edge to the detail's middle
ALERT_LOW_ICON, ALERT_LOW_ICON_GAP = 0.94, 14.0                         # its diameter, of the title's size
ALERT_LOW_DETAIL: Color = (255, 255, 255, 184)
ALERT_LOW_INK: Color = (8, 10, 16, 255)
# what is under it, without an edge, for it to be read on the road's lines: (how far beyond the text, how high, its colors)
ALERT_SHADE = 150.0, 84.0, ((0.0, (*BG[:3], 247)), (0.6, (*BG[:3], 224)), (1.0, (*BG[:3], 0)))
ALERT_SHADE_CRITICAL = 340.0, 136.0, ((0.0, (40, 8, 13, 242)), (0.32, (50, 10, 15, 218)), (0.55, (66, 12, 18, 138)), (0.78, (84, 15, 21, 46)),
                                      (1.0, (96, 16, 23, 0)))
ALERT_SHADE_WINDOW = 120.0       # as far beyond the text at most beside a window camera's picture, which it would tint
ALERT_TONES: tuple[Color, ...] = ((64, 200, 224, 255), (255, 178, 46, 255), (255, 82, 82, 255))   # by the alert's status
AA_PX = 1.0                # a soft edge: alpha ramps over this many pixels across it
SOFT_SEGMENTS = 12         # per quarter circle


def alert_nav_shift(has_next: bool) -> float:
  """How far the alert banner (top ALERT_Y) moves down while navigating: to 10 px under the pill, or under the
  next-turn tab when there is one. The banner is placed in panel px (ALERT_Y is its top on the panel) while the pill
  is in design px shifted down by CONTENT_Y, so the pill's bottom is CONTENT_Y lower on the panel than its design y."""
  return TBT_Y + TBT_H + (NEXT_TAB_H if has_next else 0.0) + CONTENT_Y + 10.0 - ALERT_Y


@lru_cache(maxsize=256)      # most of them stay where they are from frame to frame
def rounded_rect_contour(x: float, y: float, w: float, h: float, r: float, offset: float = 0.0,
                         segments: int = SOFT_SEGMENTS) -> tuple[tuple[float, float], ...]:
  """Points around a rounded rectangle, clockwise on screen from its left side, pushed out by offset (negative: in).
  The corner arcs keep their centres, so contours at different offsets lie evenly apart and match point for point."""
  r = max(0.0, min(r, w * 0.5, h * 0.5))
  rr = max(0.0, r + offset)
  out = []
  for cx, cy, start in ((x + r, y + r, 180.0), (x + w - r, y + r, 270.0), (x + w - r, y + h - r, 0.0),
                        (x + r, y + h - r, 90.0)):
    for i in range(segments + 1):
      angle = math.radians(start + 90.0 * i / segments)
      out.append((cx + rr * math.cos(angle), cy + rr * math.sin(angle)))
  return tuple(out)


def circle_contour(cx: float, cy: float, r: float, segments: int = 4 * SOFT_SEGMENTS) -> list[tuple[float, float]]:
  return [(cx + r * math.cos(2.0 * math.pi * i / segments), cy + r * math.sin(2.0 * math.pi * i / segments))
          for i in range(segments)]

# the arrival card at the bottom centre while navigating: "도착 5:47 (30분) | 19.9 km" and, when the navigation sends
# one, the route's traffic bar under it (the Navdy HUD's: free green, slow orange, jammed red, the stretch behind
# faded, the car as a dot)
ROUTE_W = 400.0
ROUTE_H = 64.0
ROUTE_R = 18.0
ROUTE_CX = DESIGN_W * 0.5
ROUTE_Y = DESIGN_H - 8.0 - ROUTE_H
ROUTE_LABEL_SIZE, ROUTE_VALUE_SIZE, ROUTE_UNIT_SIZE = 19.0, 25.0, 19.0
ROUTE_TEXT_CY = ROUTE_Y + 23.0       # with the bar; centred without it
TRAFFIC_X_PAD, TRAFFIC_H = 22.0, 6.0
TRAFFIC_Y = ROUTE_Y + ROUTE_H - 19.0

# music: right 90, width 360, centred in the space under the top-right clock (equal room above and below)
MUSIC_CX = DESIGN_W - 90.0 - 180.0
MUSIC_W = 360.0
COVER = 180.0   # the design's 214 left the cover's top ~10 px under the top-right clock; 180 leaves ~30
TITLE_SIZE, ARTIST_SIZE = 40.0, 28.0
MUSIC_H = COVER + 14.0 + TITLE_SIZE * 1.15 + 6.0 + ARTIST_SIZE * 1.15
MUSIC_CY = (CLOCK_CY + STATUS_SIZE * 0.5 + DESIGN_H) * 0.5
COVER_Y = MUSIC_CY - MUSIC_H * 0.5
TITLE_CY = COVER_Y + COVER + 14.0 + TITLE_SIZE * 1.15 * 0.5
ARTIST_CY = COVER_Y + COVER + 14.0 + TITLE_SIZE * 1.15 + 6.0 + ARTIST_SIZE * 1.15 * 0.5
MUSIC_TURN_Y, MUSIC_TURN_SCALE = 222.0, 0.82     # under a turn that stands bare: the cover's top on the panel, and how large it all is


def music_place(beside: float = 0.0) -> tuple[float, float]:
  """(the cover's top on the panel, how large the cover and the texts are)"""
  k = smoothstep(beside)
  return CONTENT_Y + COVER_Y + (MUSIC_TURN_Y - CONTENT_Y - COVER_Y) * k, 1.0 + (MUSIC_TURN_SCALE - 1.0) * k

BSD_W = 320.0
CURTAIN_H = 80.0
PULSE_S = 1.3
BSD_FADE_S = 0.24
SIGN_FADE_S = 0.2
# auto hold (carState.autoHoldSession, Traverse): its lamp in grey where the speed's 0 is, as in a Tesla (asked for 12-29; since 12-16
# it was a green lamp beside the 0). The lamp's own ring empties, back to 12 o'clock, over the 2 minutes GM usually holds before it hands over to
# the parking brake, with the time left beside it; amber for the last 15 s. For the 4 s after the hand-off, the parking-brake lamp in red
HOLD_LIMIT_S = 120.0       # auto_hold_session.AUTO_HOLD_EPB_EXPECTED_SECONDS
HOLD_WARN_S = 15.0
HOLD_FADE_S = 0.2
HOLD_H = 0.74              # of the speed's size: a little over its digits' height, as a round letter is
HOLD_ASPECT = 287 / 196
HOLD_RING_R, HOLD_RING_W = 95.5 / 196, 16.3 / 196      # of the lamp's height: the symbol's ring, which hold_brakesignal_letter.png leaves out
HOLD_GAP, HOLD_TEXT = 0.14, 0.27                       # of the speed's size: from the lamp to the time, and the time
HOLD_TEXT_MIN = 30.0
HOLD_GREY: Color = (190, 194, 202, 255)
HOLD_TRACK: Color = (190, 194, 202, 56)
HOLD_AMBER: Color = SHIFT_ORANGE
HOLD_PARK_RED: Color = SHIFT_RED         # the parking-brake lamp's red
MAX_DT_S = 0.25          # use elapsed frame time, bounded across a stall
SIGNAL_HOLD_S = 0.7      # bridges the gaps of a flashing turn-signal input
MARQUEE_GAP = 64.0
MARQUEE_FADES = 5         # steps its ends fade in over a picture
MARQUEE_SPEED = 56.0     # px/s
MARQUEE_MIN_S = 6.5
MARQUEE_HOLD = 0.14      # fraction of the loop the text rests at its start


def round_half_up(value: float) -> int:
  return int(math.floor(value + 0.5))


def display_speed(state: ClusterUiState, is_metric: bool = True) -> int:
  kph = state.display_speed_kph if state.display_speed_kph is not None else state.speed_kph
  kph = max(0.0, float(kph or 0.0))
  return round_half_up(kph if is_metric else kph / 1.609344)


def speed_text(state: ClusterUiState, is_metric: bool = True) -> str:
  return str(display_speed(state, is_metric)) if state.speed_known else "--"


def to_display(kph: float | int | None, is_metric: bool = True) -> int | None:
  if kph is None or kph <= 0:
    return None
  return round_half_up(kph if is_metric else kph / 1.609344)


def steer_assist(state: ClusterUiState) -> str:
  """"on" while openpilot steers, "ready" while it could, else "off"."""
  return "on" if state.lfa_active else state.steer_assist


def way_kind(state: ClusterUiState) -> str:
  """Who drives the way that the road shows: "engaged", "lateral" (Always Lateral: only the steering) or "manual"."""
  if state.cruise_display_state == "engaged":
    return "engaged"
  return "lateral" if steer_assist(state) == "on" else "manual"


def way_by_hand(state: ClusterUiState) -> bool:
  """Whether our way is drawn while the driver drives: in a gear that goes ahead."""
  return L2.gear_letter(state.gear_text) not in ("", "P", "R", "N")


def wheel_color(state: ClusterUiState) -> Color:
  return {"on": ARROW_GREEN, "ready": WHITE}.get(steer_assist(state), WHEEL_OFF)


def cruise_on(state: ClusterUiState) -> bool:
  return state.cruise_display_state == "engaged" and bool(state.cruise_kph and state.cruise_kph > 0)


def deceleration_badge(state: ClusterUiState, is_metric: bool = True) -> tuple[int, str] | None:
  """Show only a reduction the driver can see in the selected speed unit."""
  if state.cruise_deceleration is None or not cruise_on(state):
    return None
  kph, label = state.cruise_deceleration
  if not label or not math.isfinite(kph):
    return None
  target = to_display(kph, is_metric)
  setting = to_display(state.cruise_kph, is_metric)
  if not target or not setting or target >= setting:
    return None
  return target, label


# Navdy's pedals (HUD OpenpilotActuatorView, v129 and v193) together left of the centred set speed. Brake first,
# then accelerator. White icons (full while that pedal is in use, 180/255 otherwise) over a coloured disc while openpilot
# uses it, more opaque the harder (175 + 55 x strength of 255). Only while openpilot drives the speed, as on Navdy.
PEDAL_BRAKE: Color = (255, 59, 48, 255)          # 0xFFFF3B30: braking with the brake lamps lit
PEDAL_BRAKE_DARK: Color = (255, 138, 0, 255)     # 0xFFFF8A00: slowing with them dark (engine braking, coasting, a
                                                 # brake too light to light them; Navdy v193)
PEDAL_ACCEL: Color = (47, 140, 255, 255)         # 0xFF2F8CFF
PEDAL_ICON_DIM = 180.0 / 255.0
PEDAL_R = 26.0            # Navdy's 16 px disc around an 18 px icon, at the set speed's scale
PEDAL_ICON = 29.0
PEDAL_GAP = 6.0           # gap between the discs, aligned to the start of the speed bar
PEDAL_CENTERS = (("brake", LEFT_X + PEDAL_R), ("accelerator", LEFT_X + 3 * PEDAL_R + PEDAL_GAP))
PEDAL_CY = CRUISE_CY


@dataclass(frozen=True, slots=True)
class Pedal:
  name: str           # "brake" or "accelerator": the icon (assets/images/navdy_<name>_pedal.png)
  cx: float
  icon_alpha: float
  disc: Color | None  # the disc to draw under it (alpha included), None for none


def pedals(state: ClusterUiState) -> tuple[Pedal, ...]:
  """The two pedals to draw, none unless openpilot drives the speed. The brake disc is orange while the car reports
  its brake lamps dark (brake_lights False), red while lit or unknown (as Navdy, whose key is absent then)."""
  if state.cruise_display_state != "engaged":
    return ()
  kind = getattr(state, "long_actuator", "none")
  level = max(0.0, min(1.0, float(getattr(state, "long_actuator_level", 0.0) or 0.0)))
  out = []
  for name, cx in PEDAL_CENTERS:
    on = kind == name
    disc = None
    if on and level > 0.0:
      base = PEDAL_ACCEL if name == "accelerator" else (
        PEDAL_BRAKE_DARK if getattr(state, "brake_lights", None) is False else PEDAL_BRAKE)
      disc = (*base[:3], 175 + round(55 * level))
    out.append(Pedal(name, cx, 1.0 if on else PEDAL_ICON_DIM, disc))
  return tuple(out)


@dataclass(frozen=True, slots=True)
class SafetySign:
  """What the sign module draws. style: "limit" (red ring around the limit), "enforce" (red ring, a pictogram or a
  camera over a label), "info" (the same, blue) or "caution" (a yellow triangle, a pictogram or "!" over a label).
  icon: "camera", "signal" (a horizontal traffic light), "signal_v" (a vertical one), "bump", "!" or ""."""
  kind: int
  style: str
  distance_m: int
  limit: int | None = None
  label: str = ""
  icon: str = ""
  caption: str = ""


# Carrot/TMAP SDI codes (carrot_serv's sdi map) -> (caption under the limit sign). The cameras and section enforcement.
LIMIT_SIGNS: dict[int, str] = {
  0: "신호·과속", 1: "과속단속", 2: "구간단속 시작", 3: "구간단속 끝", 4: "구간단속 중", 7: "이동식 단속",
  8: "박스형 단속", 75: "후면 단속", 76: "후면 신호·과속",
}
_ACCIDENT = ("caution", "사고다발", "!", "")
# the other kinds, as the Navdy HUD drew them: (style, label, icon, caption). Kinds not here have no sign.
SIGNS: dict[int, tuple[str, str, str, str]] = {
  5: ("enforce", "꼬리물기", "camera", ""),
  6: ("enforce", "", "signal", "신호단속"),
  9: ("enforce", "BUS", "camera", "버스전용차로"),
  10: ("enforce", "가변차로", "camera", ""),
  11: ("enforce", "갓길", "camera", "갓길단속"),
  12: ("enforce", "끼어들기", "camera", ""),
  13: ("info", "교통수집", "camera", ""),
  14: ("info", "", "camera", "방범 CCTV"),
  15: ("enforce", "과적", "camera", "과적단속"),
  16: ("enforce", "적재불량", "camera", ""),
  17: ("enforce", "P", "", "주차단속"),
  18: ("caution", "일방통행", "!", ""),
  19: ("caution", "철길", "!", "철길건널목"),
  20: ("caution", "어린이", "!", "어린이보호구역"),
  22: ("caution", "", "bump", "과속방지턱"),
  23: ("info", "LPG", "", "LPG 충전소"),
  24: ("info", "터널", "", ""),
  25: ("info", "휴게소", "", ""),
  26: ("info", "톨게이트", "", ""),
  27: ("caution", "안개", "!", "안개주의"),
  28: ("caution", "유해물질", "!", ""),
  29: _ACCIDENT,
  30: ("caution", "급커브", "!", ""),
  31: ("caution", "급커브", "!", ""),
  32: ("caution", "급경사", "!", ""),
  33: ("caution", "야생동물", "!", ""),
  34: ("caution", "시야불량", "!", ""),
  35: ("caution", "시야불량", "!", ""),
  36: ("caution", "시야불량", "!", ""),
  37: ("caution", "", "signal_v", "신호위반다발"),
  38: ("caution", "과속다발", "!", ""),
  39: ("caution", "교통혼잡", "!", ""),
  40: ("caution", "차로선택", "!", "방향별 차로"),
  41: ("caution", "무단횡단", "!", ""),
  **dict.fromkeys((42, 43, 44, 45, 46, 47, 59, 60, 61, 84), _ACCIDENT),
  48: ("caution", "낙석", "!", "낙석주의"),
  49: ("caution", "결빙", "!", "결빙주의"),
  57: ("info", "LPG", "", "휴게소 LPG"),
  63: ("info", "졸음쉼터", "", ""),
  64: ("enforce", "노후경유", "camera", "노후경유차 단속"),
  65: ("enforce", "터널차로", "camera", "터널 차로변경"),
  66: ("caution", "교통약자", "!", "보호구역"),
  68: ("caution", "교통약자", "!", "보호구역"),
  70: ("caution", "교통약자", "!", "보호구역"),
  77: ("caution", "홍수주의", "!", ""),
  78: ("caution", "댐방류", "!", "댐 방류 주의"),
  79: ("caution", "보행자", "!", "보행자 주의"),
  81: ("caution", "홍수", "!", "홍수 심각"),
  82: ("caution", "산사태", "!", "산사태 위험"),
  83: ("caution", "침수주의", "!", ""),
}


def safety_sign(state: ClusterUiState, is_metric: bool = True) -> SafetySign | None:
  """The sign ahead (carrotMan's sdiType/sdiDist/sdiSpeedLimit) drawn for its kind; None without one, for a kind
  with no sign (an IC, a bridge, a school zone's end), or for a camera kind without its limit. The design shows no
  sign for a plain road limit."""
  kind, distance = state.safety_sign_type, state.safety_sign_distance_m
  if kind is None or kind < 0 or distance is None or distance <= 0:
    return None
  distance = int(distance)
  if kind in LIMIT_SIGNS:
    limit = to_display(state.safety_sign_limit_kph, is_metric)
    if limit is None:
      return SafetySign(kind, "enforce", distance, icon="camera", caption=LIMIT_SIGNS[kind])
    return SafetySign(kind, "limit", distance, limit, caption=LIMIT_SIGNS[kind])
  spec = SIGNS.get(kind)
  if spec is None:
    return None
  style, label, icon, caption = spec
  return SafetySign(kind, style, distance, label=label, icon=icon, caption=caption)


def overspeed(state: ClusterUiState, is_metric: bool = True) -> bool:
  sign = safety_sign(state, is_metric)
  return sign is not None and sign.limit is not None and display_speed(state, is_metric) > sign.limit


def triangle_points(cx: float, cy: float, inset: float = 0.0) -> tuple[tuple[float, float], ...]:
  """The warning triangle (apex up) around (cx, cy), shrunk by inset towards its incentre on every side."""
  top, bottom, half = cy + TRI_TOP, cy + TRI_BOTTOM, TRI_HALF_W
  pts = ((cx, top), (cx + half, bottom), (cx - half, bottom))
  side = math.hypot(half, bottom - top)
  r_in = (2.0 * half * (bottom - top) * 0.5) / ((2.0 * half + 2.0 * side) * 0.5)   # area / semiperimeter
  ix = cx
  iy = bottom - r_in
  k = max(0.0, (r_in - inset) / r_in)
  return tuple((ix + (x - ix) * k, iy + (y - iy) * k) for x, y in pts)


def triangle_width_at(cx: float, cy: float, y: float, inset: float) -> float:
  """The inner triangle's width at height y (0 above its apex)."""
  (ax, ay), (bx, by), _ = triangle_points(cx, cy, inset)
  if y <= ay:
    return 0.0
  return 2.0 * (bx - ax) * min(1.0, (y - ay) / (by - ay))


def distance_text(distance_m: int, is_metric: bool = True) -> tuple[str, str]:
  """445 -> ("445", "m"); 1234 -> ("1.2", "km"); imperial: feet below 0.1 mi."""
  if is_metric:
    if distance_m >= 1000:
      return f"{distance_m / 1000.0:.1f}", "km"
    return str(int(round(distance_m))), "m"
  miles = distance_m / 1609.344
  if miles >= 0.1:
    return f"{miles:.1f}", "mi"
  return str(int(round(distance_m * 3.28084))), "ft"


def limit_font_size(text: str) -> float:
  return 50.0 if len(text) >= 3 else 58.0


def shift_stage(rpm: float | None, held: int = 0, limits: tuple[float, ...] = SHIFT_RPMS) -> int:
  """0 (dark) to 4 (blinking): how many of the limits (SHIFT_RPMS, or a diesel's) the rpm has reached. A stage held from the
  last frame stays until the rpm is SHIFT_HYSTERESIS_RPM under its threshold."""
  if rpm is None or not math.isfinite(rpm):
    return 0
  reached = sum(rpm >= limit for limit in limits)
  stage = max(0, min(int(held), len(limits)))
  while stage > reached and rpm < limits[stage - 1] - SHIFT_HYSTERESIS_RPM:
    stage -= 1
  return max(stage, reached)


def shift_colors(stage: int, t: float) -> tuple[Color | None, ...]:
  """The five block colours, left to right (None: a dark block)."""
  O, R = SHIFT_ORANGE, SHIFT_RED
  if stage >= 4:
    return (R,) * SHIFT_BLOCKS if int(t / SHIFT_BLINK_S) % 2 == 0 else (None,) * SHIFT_BLOCKS
  return ((None,) * SHIFT_BLOCKS, (O, None, None, None, O), (O, O, None, O, O), (O, O, R, O, O))[max(0, stage)]


def shift_light(rpm: float | None, t: float) -> tuple[Color | None, ...]:
  """The colours for an rpm on its own, without the held stage (shift_stage from dark)."""
  return shift_colors(shift_stage(rpm), t)


# Both lamps stay on the turn pill's centre line, even with navigation off. Keep the usual horizontal
# spacing unless the animated pill needs more room.
ARROW_GREEN: Color = (48, 209, 88, 255)     # #30D158
ARROW_DX = 270.0
ARROW_DX_TURN = 190.0                       # beside the row of lanes
ARROW_CY = TBT_Y + TBT_H * 0.5
ARROW_GAP = 34.0
ARROW_W, ARROW_H = 56.0, 48.0
ARROW_HEAD_W = 27.0
ARROW_SHAFT_H, ARROW_SHAFT_R = 19.0, 4.0


def arrow_cx(side: str, turn_width: float = 0.0, beside: float = 0.0) -> float:
  dx = max(ARROW_DX + (ARROW_DX_TURN - ARROW_DX) * smoothstep(beside), (turn_width + ARROW_W) * 0.5 + ARROW_GAP)
  return DESIGN_W * 0.5 + (-dx if side == "left" else dx)


def arrow_cy(beside: float = 0.0) -> float:
  """Design y; in line with the row of lanes while the turn stands bare."""
  return ARROW_CY + (LANES_CY - CONTENT_Y - ARROW_CY) * smoothstep(beside)


def lanes_place(count: int) -> tuple[float, float, float]:
  """(x of the first lane's middle, from one to the next, how large an arrow is)"""
  pitch = max(LANES_PITCH_MIN, min(LANES_PITCH, 2.0 * LANES_SIDE / count))
  return DESIGN_W * 0.5 - pitch * (count - 1) * 0.5, pitch, min(LANES_SIZE, pitch * 0.95)


def alert_top(width: float, nav: float, has_next: bool) -> float:
  """Reserve the lamp row for wide banners throughout their 10 px entrance, including between flashes. nav: how much of the
  turn pill shows."""
  top = ALERT_Y + alert_nav_shift(has_next) * smoothstep(nav)
  if width * 0.5 + 12.0 > ARROW_DX - ARROW_W * 0.5:
    top = max(top, CONTENT_Y + ARROW_CY + ARROW_H * 0.5 + 18.0)
  return top


def alert_low_cy(nav: float, alone: bool) -> float:
  """The middle of the title under our car; lower without a detail under it."""
  return ALERT_LOW_CY + (ALERT_LOW_NAV_CY - ALERT_LOW_CY) * smoothstep(nav) + (ALERT_LOW_ALONE_DY if alone else 0.0)


def arrow_shape(side: str, turn_width: float = 0.0, beside: float = 0.0) -> tuple[list[tuple[float, float]], tuple[float, float, float, float]]:
  """Fallback when the symbol is unavailable. The shaft overlaps the head to avoid a seam."""
  sign = -1.0 if side == "left" else 1.0
  cx, cy = arrow_cx(side, turn_width, beside), arrow_cy(beside)
  tip = cx + sign * ARROW_W * 0.5
  back = tip - sign * ARROW_HEAD_W
  head = [(tip, cy), (back, cy - ARROW_H * 0.5), (back, cy + ARROW_H * 0.5)]
  tail = cx - sign * ARROW_W * 0.5
  x0, x1 = sorted((tail, back + sign * 2.0))
  return head, (x0, cy - ARROW_SHAFT_H * 0.5, x1 - x0, ARROW_SHAFT_H)


def shift_cy(nav: float, has_next: bool, beside: float = 0.0) -> float:
  """The light's centre line, design px: the clock's row, sliding under the turn pill (or its tab) with nav, and under the
  row of lanes with a turn that stands bare."""
  under = TBT_Y + TBT_H + (NEXT_TAB_H if has_next else 0.0) + SHIFT_NAV_GAP + SHIFT_H * 0.5
  lanes = LANES_BOTTOM - CONTENT_Y + SHIFT_NAV_GAP + SHIFT_H * 0.5
  return SHIFT_CY + (under - SHIFT_CY) * smoothstep(nav) + (lanes - SHIFT_CY) * smoothstep(beside)


def shift_blocks(cy: float = SHIFT_CY) -> list[tuple[float, float, float, float]]:
  """The five blocks (x, y, w, h) centred on the panel, design px."""
  width = (SHIFT_W - (SHIFT_BLOCKS - 1) * SHIFT_GAP) / SHIFT_BLOCKS
  x0 = DESIGN_W * 0.5 - SHIFT_W * 0.5
  return [(x0 + i * (width + SHIFT_GAP), cy - SHIFT_H * 0.5, width, SHIFT_H) for i in range(SHIFT_BLOCKS)]


def gauge_fraction(value: float | int | None) -> float:
  if value is None:
    return 0.0
  return min(1.0, max(0.0, float(value) / GAUGE_MAX))


def gap_pills(state: ClusterUiState) -> tuple[bool, bool, bool, bool]:
  gap = int(state.cruise_gap or 0) if cruise_on(state) else 0
  return tuple(level <= gap for level in (1, 2, 3, 4))  # type: ignore[return-value]


def pill_rects() -> list[tuple[float, float, float, float]]:
  width = (LEFT_W - 3 * PILL_GAP) / 4
  return [(LEFT_X + i * (width + PILL_GAP), PILL_Y, width, PILL_H) for i in range(4)]


def clock_text(epoch_s: float | None = None) -> str:
  """12-hour, no AM/PM, Korea time: the cluster's own clock (now, or at epoch_s)."""
  return kst_clock_text_12h(now=epoch_s)


def outside_temp_text(state: ClusterUiState) -> str | None:
  """The car's outside temperature as layout 2's status row shows it ("3.5°C"); None when the car does not report it."""
  info = state.vehicle_info
  temp = None if info is None else info.outside_temp_c
  if temp is None or not math.isfinite(temp):
    return None
  value = round(temp, 1)
  return f"{0.0 if value == 0 else value:.1f}°C"


def fuel_percent(state: ClusterUiState) -> float | None:
  """The fuel level 0-100 (layout 2's status row source: carState vehicleCare, else fuelGauge); None when unknown."""
  info = state.vehicle_info
  fuel = None if info is None else info.fuel_percent
  if fuel is None and state.fuel_gauge is not None:
    fuel = state.fuel_gauge * 100.0
  if fuel is None or not math.isfinite(fuel):
    return None
  return max(0.0, min(100.0, fuel))


def fuel_text(percent: float) -> str:
  return f"{int(math.floor(percent + 0.5))}%"


def fuel_ring_color(percent: float) -> Color:
  if percent < FUEL_VERY_LOW_PERCENT:
    return DANGER
  if percent <= FUEL_LOW_PERCENT:
    return CAUTION_FILL
  return WHITE


def smoothstep(progress: float) -> float:
  t = max(0.0, min(1.0, progress))
  return t * t * (3.0 - 2.0 * t)


def music(state: ClusterUiState) -> tuple[str, str] | None:
  media = state.phone_media
  if media is None:
    return None
  title, artist = (media.title or "").strip(), (media.artist or "").strip()
  if not title and not artist:
    return None
  return title, artist


def marquee(text_w: float, box_w: float, t: float) -> float | None:
  """Scroll offset (px, <= 0) of a line wider than its box, or None when it fits and stays centred.

  The design's CSS loop: rest at the start for 14% of the loop, then slide one text width plus a 64 px gap to the
  left at 56 px/s (at least 6.5 s a loop); a second copy follows so the loop has no jump."""
  if text_w <= box_w + 2.0:
    return None
  shift = text_w + MARQUEE_GAP
  duration = max(MARQUEE_MIN_S, shift / MARQUEE_SPEED)
  p = (t % duration) / duration
  if p <= MARQUEE_HOLD:
    return 0.0
  return -shift * (p - MARQUEE_HOLD) / (1.0 - MARQUEE_HOLD)


def pulse_alpha(t: float) -> float:
  """The collision pulse, 0.22 .. 1.0 every 1.3 s."""
  return 0.22 + 0.78 * (0.5 + 0.5 * math.sin(t / PULSE_S * 2.0 * math.pi))


def ambient_span(phase: float) -> tuple[float, float]:
  """(length px from the centre, alpha) of the ambient curtain at a loop phase 0..1: grows to 960 px with an
  ease-out, holds, then fades as a whole."""
  if phase < 0.58:
    t = phase / 0.58
    return 960.0 * (1.0 - (1.0 - t) ** 2.1), 1.0
  if phase < 0.72:
    return 960.0, 1.0
  return 960.0, 1.0 - (phase - 0.72) / 0.28


def lever_side(state: ClusterUiState) -> str | None:
  """The side of the driver's own turn signal (the lever, or a one-touch flash), without the dongle's hold
  (state.obd_turn, folded into left_signal / right_signal) and without the lane change; hazards: none."""
  obd = getattr(state, "obd_turn", None)
  left = bool(state.left_signal) and obd != "left"
  right = bool(state.right_signal) and obd != "right"
  if left and not right:
    return "left"
  if right and not left:
    return "right"
  return None


def signal_side(state: ClusterUiState) -> str | None:
  """The side the driver is moving to: a lane change in progress, otherwise a single turn signal (hazards: none)."""
  if state.lane_change in ("left", "right"):
    return state.lane_change
  if state.left_signal and not state.right_signal:
    return "left"
  if state.right_signal and not state.left_signal:
    return "right"
  return None


@dataclass(frozen=True, slots=True)
class HoldLamp:
  parked: bool               # the parking brake has just taken the hold over (4 s)
  text: str = ""             # the time left to the 2-minute hand-off, m:ss
  fraction: float = 0.0      # of the 2 minutes left, 0..1
  warn: bool = False         # the last 15 s


def hold_lamp(state: ClusterUiState) -> HoldLamp | None:
  """The lamp that stands for the speed's 0 (state.auto_hold), or None when nothing is held."""
  hold = getattr(state, "auto_hold", None)
  if hold is None:
    return None
  if hold.epb_transferred:
    return HoldLamp(True)
  left = max(0.0, HOLD_LIMIT_S - max(0.0, hold.elapsed_s))
  seconds = int(math.ceil(left))
  return HoldLamp(False, f"{seconds // 60}:{seconds % 60:02d}", left / HOLD_LIMIT_S, left <= HOLD_WARN_S)


@dataclass(frozen=True, slots=True)
class Layout3View:
  t: float                         # monotonic seconds, for the marquee and the pulse
  lane_side: str | None            # where the curtain runs
  lane_phase: float
  collision: bool                  # signalling into an occupied blind spot
  pulse: float
  bsd_left: float                  # wash opacities 0..1
  bsd_right: float
  sign: SafetySign | None          # the sign to draw: the current one, or the last one while it fades out
  sign_alpha: float
  guidance: object = None          # the turn to draw (HudRouteGuidance): the current one, or the last while it fades out
  nav: float = 0.0                 # 0..1: opacity of the turn and arrival cards
  shift: int = 0                   # the shift light's stage to draw (shift_stage), held while it fades out
  shift_alpha: float = 0.0
  arrows: tuple[bool, bool] = (False, False)   # the left / right turn arrow lit this frame
  target: tuple[int, str] | None = None       # last visible reduction, retained only during fade-out
  target_progress: float = 0.0
  hold: HoldLamp | None = None                 # hold_lamp, the last one while it fades out
  hold_alpha: float = 0.0
  wheel: Color = WHEEL_OFF                     # the steering wheel's color, on its way from one to the next


class Layout3Animator:
  """Frame-to-frame state: the curtain loop, the held signal side and the CSS-style fades."""

  def __init__(self) -> None:
    self._last: float | None = None
    self._side: str | None = None
    self._side_seen = -1e9
    self._lever: str | None = None   # the side the driver's lever was last on for, until that change is over
    self._lever_seen = -1e9
    self._phase = 0.0
    self._bsd = [0.0, 0.0]
    self._wheel: tuple[float, ...] | None = None
    self._sign: SafetySign | None = None
    self._sign_alpha = 0.0
    self._guidance = None
    self._nav = 0.0
    self._shift_stage = 0
    self._shift_shown = 0
    self._shift_seen = -1e9
    self._shift_alpha = 0.0
    self._flasher = L2.TurnFlasher()
    self._target: tuple[int, str] | None = None
    self._target_progress = 0.0
    self._hold: HoldLamp | None = None
    self._hold_alpha = 0.0

  @staticmethod
  def _fade(value: float, target: float, dt: float, seconds: float) -> float:
    step = dt / seconds if seconds > 0 else 1.0
    return min(target, value + step) if target > value else max(target, value - step)

  def update(self, state: ClusterUiState, now: float, is_metric: bool = True) -> Layout3View:
    dt = 0.0 if self._last is None else min(MAX_DT_S, max(0.0, now - self._last))
    self._last = now

    side = signal_side(state)
    lever = lever_side(state)
    if lever is not None:
      self._lever, self._lever_seen = lever, now
    elif self._lever is not None and side != self._lever:
      self._lever = None   # the change it was on for is over (or another way): a change without the lever shows again
    if lever is None and side is not None and side == self._lever and now - self._lever_seen > SIGNAL_HOLD_S:
      # The driver put the signal off (or a one-touch flash ended): the curtain goes with it, like the car's own arrow.
      # The lane change still running and the dongle still flashing the lamps for it (obd_turn; the arrows keep
      # showing that) kept it on 2-5 s more after every one of the 44 lane changes on 12/14-15.
      side = None
      self._side_seen = -1e9
    if side is not None:
      if side != self._side:
        self._phase = 0.0
      self._side = side
      self._side_seen = now
    elif self._side is not None and now - self._side_seen > SIGNAL_HOLD_S:
      self._side = None
      self._phase = 0.0
    if self._side is not None:
      self._phase = (self._phase + dt * 0.82) % 1.0

    left_col = self._side == "left" and bool(state.left_blindspot)
    right_col = self._side == "right" and bool(state.right_blindspot)
    pulse = pulse_alpha(now)
    for i, (active, col) in enumerate(((state.left_blindspot, left_col), (state.right_blindspot, right_col))):
      self._bsd[i] = pulse if col else self._fade(self._bsd[i], 1.0 if active else 0.0, dt, BSD_FADE_S)
    color, k = wheel_color(state), min(1.0, dt / (WHEEL_FADE_S * 0.4))
    self._wheel = color if self._wheel is None else tuple(a + (b - a) * k for a, b in zip(self._wheel, color, strict=True))
    # Animate presence, not each change in the planner's speed. Reverse in place on a brief interruption.
    target = deceleration_badge(state, is_metric)
    if target is not None:
      self._target = target
      self._target_progress = self._fade(self._target_progress, 1.0, dt, TARGET_IN_S)
    else:
      self._target_progress = self._fade(self._target_progress, 0.0, dt, TARGET_OUT_S)
      if self._target_progress <= 0.0:
        self._target = None
    sign = safety_sign(state, is_metric)
    if sign is not None:
      self._sign = sign
    self._sign_alpha = self._fade(self._sign_alpha, 1.0 if sign is not None else 0.0, dt, SIGN_FADE_S)
    if self._sign_alpha <= 0.0:
      self._sign = None
    guiding = L2.guidance_visible(state.route_guidance)
    if guiding:
      self._guidance = state.route_guidance
    self._nav = self._fade(self._nav, 1.0 if guiding else 0.0, dt, NAV_FADE_S)
    if self._nav <= 0.0:
      self._guidance = None
    hold = hold_lamp(state)
    if hold is not None:
      self._hold = hold
    self._hold_alpha = self._fade(self._hold_alpha, 1.0 if hold is not None else 0.0, dt, HOLD_FADE_S)
    if self._hold_alpha <= 0.0:
      self._hold = None
    info = state.vehicle_info
    self._shift_stage = shift_stage(getattr(info, "engine_rpm", None), self._shift_stage,
                                    SHIFT_RPMS_DIESEL if getattr(info, "diesel", False) else SHIFT_RPMS)
    if self._shift_stage > 0:
      self._shift_shown, self._shift_seen, self._shift_alpha = self._shift_stage, now, 1.0
    elif now - self._shift_seen > SHIFT_HOLD_S:
      self._shift_alpha = self._fade(self._shift_alpha, 0.0, dt, SHIFT_FADE_S)
      if self._shift_alpha <= 0.0:
        self._shift_shown = 0
    return Layout3View(now, self._side, self._phase, left_col or right_col, pulse,
                       self._bsd[0], self._bsd[1], self._sign, self._sign_alpha, self._guidance, self._nav,
                       self._shift_shown, self._shift_alpha, self._flasher.update(state, now),
                       self._target, self._target_progress, self._hold, self._hold_alpha,
                       tuple(round(v) for v in self._wheel))


def over_bg(color: Color, alpha: float) -> Color:
  """color at alpha (times its own alpha) over BG, opaque. The sign module fades this way so its stacked layers (a
  ring under a face, a triangle's rounded corners) never show through each other; only BG is ever behind it."""
  a = max(0.0, min(1.0, alpha)) * color[3] / 255.0
  return (round(BG[0] + (color[0] - BG[0]) * a), round(BG[1] + (color[1] - BG[1]) * a),
          round(BG[2] + (color[2] - BG[2]) * a), 255)


def with_alpha(color: Color, alpha: float) -> Color:
  return color[0], color[1], color[2], max(0, min(255, int(round(color[3] * alpha))))


def rgba(r: int, g: int, b: int, a: float) -> Color:
  return r, g, b, max(0, min(255, int(round(a * 255))))


# Gradient stops (fraction, colour) of the washes, as the design's CSS backgrounds.
BSD_HORIZON_RADIAL = ((0.0, rgba(255, 152, 0, 0.62)), (0.48, rgba(255, 110, 0, 0.24)), (1.0, rgba(255, 110, 0, 0.0)))
BSD_HORIZON_LINEAR = ((0.0, rgba(255, 138, 0, 0.36)), (0.86, rgba(255, 138, 0, 0.0)))
BSD_HORIZON_RADII = (280.0, 220.0)
COLLISION_LINEAR = ((0.0, rgba(239, 68, 68, 0.92)), (0.36, rgba(239, 68, 68, 0.46)), (0.72, rgba(239, 68, 68, 0.12)),
                    (1.0, rgba(239, 68, 68, 0.0)))
COLLISION_RADIAL = ((0.0, rgba(239, 68, 68, 0.74)), (1.0, rgba(239, 68, 68, 0.0)))
COLLISION_RADII = (300.0, 360.0)


def curtain_stops(color: Color, alpha: float):
  """The ambient curtain's top-down gradient and its 4 px luminous top edge."""
  r, g, b, _ = color
  body = ((0.0, rgba(r, g, b, 0.58 * alpha)), (0.26, rgba(r, g, b, 0.28 * alpha)), (0.62, rgba(r, g, b, 0.08 * alpha)),
          (1.0, rgba(r, g, b, 0.0)))
  edge = ((0.0, rgba(r, g, b, 0.92 * alpha)), (1.0, rgba(r, g, b, 0.25 * alpha)))
  return body, edge


def collision_bar_stops(pulse: float):
  body = ((0.0, rgba(239, 68, 68, 0.82 * pulse)), (0.28, rgba(239, 68, 68, 0.34 * pulse)), (1.0, rgba(239, 68, 68, 0.0)))
  return body, rgba(239, 68, 68, pulse)


def stop_color(stops, f: float) -> Color:
  """Colour at fraction f along gradient stops (clamped at both ends)."""
  if f <= stops[0][0]:
    return stops[0][1]
  for (f0, c0), (f1, c1) in zip(stops, stops[1:], strict=False):
    if f <= f1:
      t = 0.0 if f1 <= f0 else (f - f0) / (f1 - f0)
      return tuple(int(round(c0[i] + (c1[i] - c0[i]) * t)) for i in range(4))  # type: ignore[return-value]
  return stops[-1][1]


def fixed_codepoints() -> frozenset[int]:
  return frozenset(ord(c) for c in "0123456789:.-mkft ")
