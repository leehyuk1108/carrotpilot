"""HUD layout 3 (ClusterHudDisplayMode 3): the "1920x462 Openpilot Custom Cluster v13.2" design, pure logic.

Left: the speed, the set speed, a 0-200 speed bar (set-speed headroom, set-speed marker, speed-camera notch) and four
follow-distance pills. Next to it, while a speed camera (or section enforcement) is ahead, its limit sign and the
distance to it; the speed turns red above that limit. A 12-hour clock at the top, the phone's music (cover, title,
artist) on the right. Openpilot engaged lights a green wash along the bottom, a blind
spot an orange "horizon" wash on its side, and the turn signal (or a lane change) an "ambient" curtain along the top
half on its side, white. Signalling into an occupied blind spot turns both red and pulses them every 1.3 s.

The design is 1920x462; the panel is 1920x480. The washes run the full panel height and the curtain hugs the top edge,
the content keeps the design's own positions shifted down by CONTENT_Y so its 231 px centre line sits at the panel's.
Fonts are Wanted Sans (the design asks for weights 200-700; Wanted Sans starts at 400, so 200/300 use Regular).
Everything here is free of raylib so it can be tested on a Mac; cluster_layout3_draw.py does the drawing.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

try:
  from cluster_config import kst_clock_text_12h
  from cluster_models import ClusterUiState
except ModuleNotFoundError:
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
BAR_Y = 96.0 + 140.0 + 10.0 + 54.0 + 18.0  # row 3: 6 px bar after an 18 px gap
BAR_H = 6.0
TICK_Y = BAR_Y + BAR_H + 6.0               # tick labels: 16 px row, 6 px below the bar
PILL_Y = TICK_Y + 16.0 + 14.0              # row 4: 13 px pills after a 14 px gap
PILL_H, PILL_GAP = 13.0, 10.0
GAUGE_MAX = 200.0

# speed-camera module: left 486, width 152, the same two rows
CAM_CX = 486.0 + 76.0
SIGN_R, SIGN_RING_W = 61.0, 11.0

CLOCK_CY = 26.0 + 21.0

# music: right 90, width 360, centred on the stage's middle
MUSIC_CX = DESIGN_W - 90.0 - 180.0
MUSIC_W = 360.0
COVER = 214.0
TITLE_SIZE, ARTIST_SIZE = 40.0, 28.0
MUSIC_H = COVER + 14.0 + TITLE_SIZE * 1.15 + 6.0 + ARTIST_SIZE * 1.15
COVER_Y = DESIGN_H * 0.5 - MUSIC_H * 0.5
TITLE_CY = COVER_Y + COVER + 14.0 + TITLE_SIZE * 1.15 * 0.5
ARTIST_CY = COVER_Y + COVER + 14.0 + TITLE_SIZE * 1.15 + 6.0 + ARTIST_SIZE * 1.15 * 0.5

ALERT_SHIFT_Y = PANEL_H * 0.5 - 82.0 - 27.0   # layout 2's banner (top 82, ~54 tall) centred on the panel
BSD_W = 320.0
ENGAGE_H = 76.0
CURTAIN_H = 80.0
PULSE_S = 1.3
BSD_FADE_S = 0.24
ENGAGE_FADE_S = 0.32
CAMERA_FADE_S = 0.2
SIGNAL_HOLD_S = 0.7      # bridges the gaps of a flashing turn-signal input
MARQUEE_GAP = 64.0
MARQUEE_SPEED = 56.0     # px/s
MARQUEE_MIN_S = 6.5
MARQUEE_HOLD = 0.14      # fraction of the loop the text rests at its start


def round_half_up(value: float) -> int:
  return int(math.floor(value + 0.5))


def display_speed(state: ClusterUiState, is_metric: bool = True) -> int:
  kph = state.display_speed_kph if state.display_speed_kph is not None else state.speed_kph
  kph = max(0.0, float(kph or 0.0))
  return round_half_up(kph if is_metric else kph / 1.609344)


def to_display(kph: float | int | None, is_metric: bool = True) -> int | None:
  if kph is None or kph <= 0:
    return None
  return round_half_up(kph if is_metric else kph / 1.609344)


def engaged(state: ClusterUiState) -> bool:
  """Openpilot in control: longitudinal (cruise engaged) or lateral (LFA)."""
  return state.cruise_display_state == "engaged" or bool(state.lfa_active)


def cruise_on(state: ClusterUiState) -> bool:
  return state.cruise_display_state == "engaged" and bool(state.cruise_kph and state.cruise_kph > 0)


@dataclass(frozen=True, slots=True)
class SpeedCamera:
  limit: int
  distance_m: int


def speed_camera(state: ClusterUiState, is_metric: bool = True) -> SpeedCamera | None:
  """The speed camera ahead (its posted limit and distance), as carrotMan slows for it; None without one. The design
  shows no sign for a plain road limit."""
  limit = to_display(state.speed_camera_kph, is_metric)
  distance = state.speed_camera_distance_m
  if limit is None or distance is None or distance <= 0:
    return None
  return SpeedCamera(limit, int(distance))


def overspeed(state: ClusterUiState, is_metric: bool = True) -> bool:
  camera = speed_camera(state, is_metric)
  return camera is not None and display_speed(state, is_metric) > camera.limit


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
class Layout3View:
  t: float                         # monotonic seconds, for the marquee and the pulse
  lane_side: str | None            # where the curtain runs
  lane_phase: float
  collision: bool                  # signalling into an occupied blind spot
  pulse: float
  bsd_left: float                  # wash opacities 0..1
  bsd_right: float
  engage: float
  camera: SpeedCamera | None       # the sign to draw: the current camera, or the last one while it fades out
  camera_alpha: float


class Layout3Animator:
  """Frame-to-frame state: the curtain loop, the held signal side and the CSS-style fades."""

  def __init__(self) -> None:
    self._last: float | None = None
    self._side: str | None = None
    self._side_seen = -1e9
    self._phase = 0.0
    self._bsd = [0.0, 0.0]
    self._engage = 0.0
    self._camera: SpeedCamera | None = None
    self._camera_alpha = 0.0

  @staticmethod
  def _fade(value: float, target: float, dt: float, seconds: float) -> float:
    step = dt / seconds if seconds > 0 else 1.0
    return min(target, value + step) if target > value else max(target, value - step)

  def update(self, state: ClusterUiState, now: float, is_metric: bool = True) -> Layout3View:
    dt = 0.0 if self._last is None else min(0.05, max(0.0, now - self._last))
    self._last = now

    side = signal_side(state)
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
    self._engage = self._fade(self._engage, 1.0 if engaged(state) else 0.0, dt, ENGAGE_FADE_S)
    camera = speed_camera(state, is_metric)
    if camera is not None:
      self._camera = camera
    self._camera_alpha = self._fade(self._camera_alpha, 1.0 if camera is not None else 0.0, dt, CAMERA_FADE_S)
    if self._camera_alpha <= 0.0:
      self._camera = None
    return Layout3View(now, self._side, self._phase, left_col or right_col, pulse,
                       self._bsd[0], self._bsd[1], self._engage, self._camera, self._camera_alpha)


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
ENGAGE_RADIAL = ((0.0, rgba(116, 255, 108, 0.24)), (0.48, rgba(124, 255, 107, 0.10)), (1.0, rgba(116, 255, 108, 0.0)))
ENGAGE_RADII = (DESIGN_W * 0.9, 72.0)
ENGAGE_LINEAR = ((0.0, rgba(116, 255, 108, 0.16)), (0.52, rgba(124, 255, 107, 0.04)), (1.0, rgba(124, 255, 107, 0.0)))
ENGAGE_LINE = ((0.04, rgba(116, 255, 108, 0.0)), (0.30, rgba(116, 255, 108, 0.85)), (0.50, rgba(124, 255, 107, 0.95)),
               (0.70, rgba(116, 255, 108, 0.85)), (0.96, rgba(116, 255, 108, 0.0)))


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
