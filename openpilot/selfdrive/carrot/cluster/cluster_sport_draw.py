"""Raylib drawing for the sport screen (cluster_sport.py), mixed into ClusterUiRenderer next to layout 3.

The needle, the lights and the g meter's plate are small textures made once and tinted: as gradients of triangles they took most of a
frame's time on a Jetson's budget. They and the two faces are loaded with the driving layout (_sp_warm), so the first
press of the pedal waits for nothing."""
from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pyray as rl

try:
  import cluster_layout3 as L3
  import cluster_sport as SP
  from cluster_layout2_draw import _upload_atlas, release_cluster_glyphs
  from cluster_models import ClusterUiState
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_sport as SP
  from openpilot.selfdrive.carrot.cluster.cluster_layout2_draw import _upload_atlas, release_cluster_glyphs
  from openpilot.selfdrive.carrot.cluster.cluster_models import ClusterUiState

FONT_DIR = Path(__file__).resolve().parents[2] / "assets" / "fonts"
# face -> (file, characters, the size it is rasterised at). The Jetson's raylib 5.5 leaves out, unsaid, what does not fit
# in the atlas it sized (test_every_figure_fits_the_atlas).
FACES = {
  "speed": ("Inter-SemiBold.ttf", "0123456789-", 440),
  "bold": ("Inter-SemiBold.ttf", "0123456789.", 240),
  "lever": ("Inter-Medium.ttf", "ABCDEFGHIJKLMNOPQRSTUVWXYZ", 200),
}
ASCENT, EM_TO_RAYLIB = 0.96875, 0.96875 + 0.2412   # Inter's; raylib sizes a font so ascent + descent fill it
SPIN_ICON = "car_rear_and_tire_marks.png"        # SF Symbol car.rear.and.tire.marks (tools/crop_sf_symbol.py)
SLANT, WIDEN = 0.20, 1.08
SPEED_TRACK, TRACK = -0.045, -0.03

COOL = (196, 212, 255)               # the light's own tint around its white
PLATE = (58, 72, 98)
ZONE, FLASH = (150, 8, 14), (236, 22, 24)
FLASH_GLOW = ((620.0, 0.0), (300.0, 0.10), (110.0, 0.32), (0.0, 0.62))   # before the zone: how far from it, how much
FLASH_REACHED = 0.35                             # under the time in green
START, END = -80.0, L3.DESIGN_W + 80.0           # past both edges, slanted as it is
TACH_LIGHT = (0.0, 60.0, 130.0, 220.0, 340.0, 500.0, 720.0, 1050.0, 1500.0)   # behind the needle
MARK_H, NEEDLE_ROWS = 22.0, 24
NEEDLE = ((0.0, 1.0), (3.6, 1.0), (4.6, 0.40), (10.0, 0.23), (20.0, 0.10), (34.0, 0.03), (56.0, 0.0))   # out from its middle
NEEDLE_CLEAR, NEEDLE_LOW = 46.0, 0.24


def _needle_pixels():
  """Across the needle: its core, and the glow at both sides (NEEDLE)."""
  import numpy as np
  half = NEEDLE[-1][0]
  out = np.abs((np.arange(256) + 0.5) / 256.0 * 2.0 - 1.0) * half
  pixels = np.full((4, 256, 4), 255, np.uint8)
  pixels[:, :, 3] = np.round(np.interp(out, *zip(*NEEDLE, strict=True)) * 255.0)
  return pixels


def _glow_pixels():
  """A round glow: 1 in the middle, 0.38 at 0.4 of the way out, 0 at the rim."""
  import numpy as np
  at = (np.arange(128) - 63.5) / 63.0
  r = np.hypot(*np.meshgrid(at, at))
  pixels = np.full((128, 128, 4), 255, np.uint8)
  pixels[:, :, 3] = np.round(np.interp(r, (0.0, 0.4, 1.0), (1.0, 0.38, 0.0)) * 255.0)
  return pixels


PLATE_PAD, PLATE_SCALE = 3.0, 2


def _plate_pixels():
  """The g meter's plate at PLATE_SCALE: a rim, half way a fainter ring, four marks and a cross."""
  import numpy as np
  n = round((SP.G_R + PLATE_PAD) * 2 * PLATE_SCALE)
  at = (np.arange(n) + 0.5) / PLATE_SCALE - SP.G_R - PLATE_PAD
  x, y = np.meshgrid(at, at)
  r = np.hypot(x, y)
  ax, ay = np.abs(x), np.abs(y)
  far, near = np.maximum(ax, ay), np.minimum(ax, ay)
  plate = np.interp(r / SP.G_R, (0.0, 0.55, 1.0), (0.0, 18.0, 88.0)) / 255.0 * np.clip(SP.G_R - r + 0.5, 0.0, 1.0)
  lines = (0.42 * np.clip(1.0 - np.abs(r - SP.G_R) / 1.6, 0.0, 1.0), 0.16 * np.clip(1.0 - np.abs(r - SP.G_R * 0.5) / 1.2, 0.0, 1.0),
           0.70 * np.clip(1.9 - near, 0.0, 1.0) * ((far > SP.G_R - 9.0) & (far < SP.G_R)),
           0.35 * np.clip(1.4 - near, 0.0, 1.0) * (far < 5.0))
  white = 1.0 - np.prod([1.0 - line for line in lines], axis=0)
  alpha = white + plate * (1.0 - white)
  pixels = np.empty((n, n, 4), np.uint8)
  for i, base in enumerate(PLATE):
    pixels[:, :, i] = np.round((255.0 * white + base * plate * (1.0 - white)) / np.maximum(alpha, 1e-6))
  pixels[:, :, 3] = np.round(alpha * 255.0)
  return pixels


def _mix(a, b, share: float) -> tuple[int, int, int]:
  return tuple(round(p + (q - p) * share) for p, q in zip(a[:3], b[:3], strict=True))


def _rgba(color, alpha: float) -> tuple[int, int, int, int]:
  return (*color[:3], round(255 * max(0.0, min(1.0, alpha))))


def _lean(y: float) -> float:
  return (SP.MID_CY - y) * SLANT


def _between(places, at: float):
  for (x0, color, alpha0), (x1, _color, alpha1) in zip(places, places[1:], strict=False):
    if x0 <= at <= x1:
      return at, color, alpha0 + (alpha1 - alpha0) * (at - x0) / max(1e-6, x1 - x0)
  return places[-1]


def _aside(x: float, layout) -> float:
  """What is left of the tachometer's colours here, under the glow of a car beside ours."""
  edge, inner = L3.BSD_W * 0.6, L3.BSD_W * 1.5
  left, right = (max(0.0, min(1.0, (inner - out) / (inner - edge))) for out in (x, L3.DESIGN_W - x))
  return 1.0 - 0.92 * max(left * layout.bsd_left, right * layout.bsd_right)


def _clear(x: float, y: float, figures) -> float:
  """How much of the needle shows at a point: little behind the figures' places (left, top, right, bottom)."""
  out = min((math.hypot(max(left - x, 0.0, x - right), max(top - y, 0.0, y - bottom)) for left, top, right, bottom in figures),
            default=NEEDLE_CLEAR)
  share = min(1.0, out / NEEDLE_CLEAR)
  return NEEDLE_LOW + (1.0 - NEEDLE_LOW) * share * share * (3.0 - 2.0 * share)


class SportDrawMixin:
  # --- faces and pictures --------------------------------------------------------------------------------------------
  sport_gas = SP.GAS_PERCENT

  def set_sport_gas(self, percent: int) -> None:
    self.sport_gas = SP.gas_percent(percent)

  def _sp_warm(self) -> dict:
    """Everything this screen needs beyond the driving layout's, loaded once."""
    kit = self.__dict__.get("_sp_kit")
    if kit is not None:
      return kit
    kit = self.__dict__["_sp_kit"] = {"faces": {}, "textures": {}, "borrowed": set()}
    self._text_measure_cache.clear()   # it knows a font by its address
    for name, (file_name, characters, base) in FACES.items():
      codepoints = rl.ffi.new("int[]", [ord(ch) for ch in characters])
      font = rl.load_font_ex(str(FONT_DIR / file_name), base, rl.ffi.cast("int *", codepoints), len(characters))
      if font.texture.id > 0:
        release_cluster_glyphs(font)
        rl.set_texture_filter(font.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
      else:   # the layout's own, upright: better than no speed
        font = self._l3_font("semibold", characters, True)
        kit["borrowed"].add(name)
      advances = {ch: self._measure_text_with_font(font, ch, 1000.0, 0.0)[0] * EM_TO_RAYLIB / 1000.0 for ch in characters}
      kit["faces"][name] = (font, advances)
    for name, pixels in (("needle", _needle_pixels()), ("glow", _glow_pixels()), ("plate", _plate_pixels())):
      texture = kit["textures"][name] = _upload_atlas(pixels)
      rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
      rl.set_texture_wrap(texture, rl.TextureWrap.TEXTURE_WRAP_CLAMP)
    self._l3_icon_texture(SPIN_ICON)
    return kit

  def _sp_close(self) -> None:
    kit = self.__dict__.pop("_sp_kit", None)
    if kit is None:
      return
    for name, (font, _advances) in kit["faces"].items():
      if name not in kit["borrowed"]:
        rl.unload_font(font)
    for texture in kit["textures"].values():
      rl.unload_texture(texture)

  def _sp_figures(self, text: str, x: float, cy: float, size: float, color, face: str = "bold", anchor: str = "left",
                  track: float = TRACK, own_first: bool = False) -> float:
    """Slanted figures whose digits are cy in the middle; their width. Each digit has the widest one's place, so a change
    moves nothing (own_first: but the first one, a hundred's 1)."""
    font, advances = self._sp_warm()["faces"][face]
    digit = max((advances[ch] for ch in "0123456789" if ch in advances), default=0.0)
    places = [advances[ch] if not ch.isdigit() or (own_first and i == 0) else digit for i, ch in enumerate(text)]
    width = (sum(places) + track * (len(text) - 1)) * size * WIDEN
    if color[3] <= 0:
      return width
    x -= width * {"left": 0.0, "center": 0.5, "right": 1.0}[anchor]
    matrix = rl.ffi.new("float[16]", (WIDEN, 0, 0, 0, -SLANT, 1, 0, 0, 0, 0, 1, 0, x, cy, 0, 1))
    top, draw_size, tint, at = (SP.CAP * 0.5 - ASCENT) * size, size * EM_TO_RAYLIB, rl.Color(*color), 0.0
    rl.rl_push_matrix()
    try:
      rl.rl_mult_matrixf(rl.ffi.cast("float *", matrix))
      for ch, place in zip(text, places, strict=True):
        rl.draw_text_ex(font, ch, rl.Vector2(at + (place - advances[ch]) * size * 0.5, top), draw_size, 0.0, tint)
        at += (place + track) * size
    finally:
      rl.rl_pop_matrix()
    return width

  def _sp_picture(self, name: str, x: float, y: float, w: float, h: float, color) -> None:
    texture = self._sp_warm()["textures"][name]
    rl.draw_texture_pro(texture, rl.Rectangle(0.0, 0.0, float(texture.width), float(texture.height)),
                        rl.Rectangle(x, y, w, h), rl.Vector2(0.0, 0.0), 0.0, rl.Color(*color))

  def _sp_glow(self, cx: float, cy: float, rx: float, ry: float, color, alpha: float) -> None:
    self._sp_picture("glow", cx - rx, cy - ry, rx * 2.0, ry * 2.0, _rgba(color, alpha))

  # --- the screen ----------------------------------------------------------------------------------------------------
  def _draw_sport(self, state: ClusterUiState, view: SP.SportView, layout: L3.Layout3View) -> None:
    a = view.alpha
    if a <= 0.0:
      self._l3_bsd(state, layout)
      return
    if layout.collision:           # nothing else blinks while the side says not to change lanes
      self.__dict__["_sp_hushed"] = view.flash_n
    if self.__dict__.get("_sp_hushed") == view.flash_n:   # nor does the flash it cut short come back after it
      view = replace(view, flash=0.0, pulse=1.0)
    metric = bool(getattr(self, "is_metric", True))
    scene = self._l2_view
    alert, alert_h, low = scene.alert, 0.0, self._l3_alert_low()
    if alert is not None:
      title, detail = self._cluster_alert_text(alert)
      alert_h = L3.ALERT_H[(int(getattr(alert, "size", 1) or 1) >= 2, bool(title and detail))]
    pill, has_next, bare = self._l3_turn_room(layout)
    cy, k = SP.speed_place(pill, has_next, scene.alert_opacity if alert is not None and not low else 0.0, alert_h)
    white, muted = L3.with_alpha(L3.WHITE, a), L3.with_alpha(L3.TEXT_MUTED, a)
    speed = L3.speed_text(state, metric)
    wide = 0.5 * self._sp_figures(speed, SP.SPEED_CX, cy, SP.SPEED_SIZE * k, (0, 0, 0, 0), "speed", "center", SPEED_TRACK,
                                  len(speed) > 2)
    if view.tach is None:
      self._sp_no_tach(view, a)
    else:
      tall = SP.SPEED_SIZE * k * SP.CAP * 0.5
      self._sp_tach(view, a, layout, (
        (SP.SPEED_CX - wide, cy - tall, SP.SPEED_CX + wide, cy + tall),
        (SP.SPEED_CX + wide, cy + SP.UNIT_DY * k - 14.0, SP.SPEED_CX + wide + 80.0, cy + SP.UNIT_DY * k + 14.0),
        (SP.SPEED_CX + wide, cy + SP.GEAR_DY * k - 24.0, SP.SPEED_CX + wide + (200.0 if view.shift > 0.0 else 105.0),
         cy + SP.GEAR_DY * k + 24.0),
        (SP.G_CX - SP.G_R, SP.MID_CY - SP.G_R, SP.G_X + 190.0, SP.MID_CY + SP.G_R),
        (SP.TIME_RIGHT - 230.0, SP.GOAL_CY - 12.0, SP.TIME_RIGHT, SP.TIME_CY + 36.0),
        *([(SP.TIME_RIGHT - 200.0, SP.FIRST_CY - 12.0, SP.TIME_RIGHT, SP.FIRST_CY + SP.LINE_H + 12.0)] if view.best else []),
        *([(SP.SPIN_CX - 32.0, cy + SP.GEAR_DY * k - 32.0, SP.SPIN_CX + 32.0, cy + SP.GEAR_DY * k + 32.0)] if view.spin > 0.0 else []),
        (SP.TIME_RIGHT - 80.0, L3.CLOCK_CY - 14.0, SP.TIME_RIGHT, L3.CLOCK_CY + 14.0),
        *([(SP.SPEED_CX - 100.0, 0.0, SP.SPEED_CX + 110.0, 104.0)] if pill or bare else [])))
    self._l3_bsd(state, layout)
    side = SP.SPEED_CX + SP.SIDE_GAP + 0.5 * self._sp_figures(speed, SP.SPEED_CX, cy, SP.SPEED_SIZE * k, white, "speed", "center",
                                                              SPEED_TRACK, len(speed) > 2)
    self._l3_text("km/h" if metric else "mph", side + SP.UNIT_DX, cy + SP.UNIT_DY * k, SP.UNIT_SIZE, muted, "regular",
                  anchor="left")
    if view.phase == SP.READY:
      hint = SP.hint_place(cy, k)
      if hint is not None:
        self._l3_text(SP.HINT, SP.SPEED_CX, hint, SP.HINT_SIZE, L3.with_alpha((255, 255, 255, 225), a * (1.0 - low)), "regular")
    else:
      self._sp_gear(view, side, cy + SP.GEAR_DY * k, a)
      self._sp_spin(view, SP.SPIN_CX, cy + SP.GEAR_DY * k, a)
    self._sp_g_meter(view, a, white, muted)

    self._l3_text(view.goal, SP.TIME_RIGHT, SP.GOAL_CY, SP.GOAL_SIZE, muted, "regular", anchor="right")
    tone = SP.REACHED if view.reached else SP.WAITING if view.phase in (SP.READY, SP.STOPPED) else L3.WHITE
    self._sp_figures(view.time, SP.TIME_RIGHT - 4.0, SP.TIME_CY, SP.TIME_SIZE, L3.with_alpha(tone, a), anchor="right")
    best = view.best, L3.with_alpha(SP.REACHED, a) if view.best_new else muted
    lines = [line for line in (((view.first, muted), best) if view.best_last else (best, (view.first, muted))) if line[0]]
    for i, (text, color) in enumerate(lines):
      self._l3_text(text, SP.TIME_RIGHT, SP.FIRST_CY + i * SP.LINE_H, SP.FIRST_SIZE, color, "regular", anchor="right")

  def _sp_spin(self, view: SP.SportView, cx: float, cy: float, a: float) -> None:
    """The lamp of a car whose wheels spin, an SF Symbol as the pedals' and the pump's are."""
    icon = self._l3_icon_texture(SPIN_ICON) if view.spin > 0.0 else None
    if icon is None:
      return
    h, w = SP.SPIN_SIZE, SP.SPIN_SIZE * icon.width / icon.height
    rl.draw_texture_pro(icon, rl.Rectangle(0.0, 0.0, float(icon.width), float(icon.height)),
                        rl.Rectangle(cx - w * 0.5, cy - h * 0.5, w, h), rl.Vector2(0.0, 0.0), 0.0,
                        rl.Color(*L3.with_alpha(SP.SPIN_AMBER, a * view.spin)))

  def _sp_gear(self, view: SP.SportView, x: float, cy: float, a: float) -> None:
    """The lever, and the transmission's gear; when it is time, a red mark and the gear to change up to."""
    if not view.lever:
      return
    x += self._sp_figures(view.lever, x, cy, SP.GEAR_SIZE, L3.with_alpha(SP.WAITING, a), "lever") + 5.0
    if not view.gear:
      return
    come = 1.0 - (1.0 - view.gear_in) ** 3
    x += self._sp_figures(view.gear, x, cy + 12.0 * (1.0 - come), SP.GEAR_SIZE, L3.with_alpha(L3.WHITE, a * come)) + 20.0
    if view.shift > 0.0 and view.next_gear:
      red = L3.with_alpha(L3.SHIFT_RED if view.tach is None else L3.WHITE, a * view.shift * (1.0 if view.pulse >= 1.0 else 0.5))
      back, tip, w = x - 3.0, x + 8.0, 4.0
      self._l2_strip([(back - w, cy - 12.0), (tip - w, cy), (back - w, cy + 12.0)],
                     [(back + w * 0.6, cy - 12.0), (tip + w * 0.6, cy), (back + w * 0.6, cy + 12.0)], [red] * 3, [red] * 3)
      self._sp_figures(view.next_gear, x + 24.0, cy, SP.GEAR_SIZE, red)

  def _sp_g_meter(self, view: SP.SportView, a: float, white, muted) -> None:
    half = SP.G_R + PLATE_PAD
    self._sp_picture("plate", SP.G_CX - half, SP.MID_CY - half, half * 2.0, half * 2.0, L3.with_alpha(L3.WHITE, a))
    reach = SP.G_R - 11.0
    trail = [(SP.G_CX + x * reach, SP.MID_CY + y * reach, 1.0 - age) for x, y, age in view.trail]
    lefts, rights, colors = [], [], []
    for i, (x, y, fresh) in enumerate(trail):
      (x0, y0, _), (x1, y1, _) = trail[max(0, i - 1)], trail[min(len(trail) - 1, i + 1)]
      long = math.hypot(x1 - x0, y1 - y0)
      if long < 0.4:
        continue
      nx, ny, w = (y0 - y1) / long, (x1 - x0) / long, 3.4 * fresh + 0.6
      lefts.append((x + nx * w, y + ny * w))
      rights.append((x - nx * w, y - ny * w))
      colors.append(L3.with_alpha(L3.WHITE, a * 0.7 * fresh * fresh))
    self._l2_strip(lefts, rights, colors, colors)
    x, y = SP.G_CX + view.g[0] * reach, SP.MID_CY + view.g[1] * reach
    self._sp_glow(x, y, 34.0, 34.0, COOL, 0.30 * a)
    self._l3_soft_circle(x, y, 8.5, white)
    w = self._sp_figures(view.g_text, SP.G_X, SP.G_CY, SP.G_SIZE, white)
    self._l3_text("G", SP.G_X + w + 10.0, SP.G_UNIT_CY, SP.G_UNIT_SIZE, muted, "regular", anchor="left")
    self._l3_text(view.g_peak, SP.G_X, SP.G_PEAK_CY, SP.G_PEAK_SIZE, muted, "regular", anchor="left")

  # --- the engine ----------------------------------------------------------------------------------------------------
  def _sp_tach(self, view: SP.SportView, a: float, layout: L3.Layout3View, figures) -> None:
    """The panel as a tachometer (SP.TACH_X): the red zone, the light the needle has run over, the marks of each 1000 rpm
    and the needle, which goes behind the figures (their places). In the zone that flashes, with some light just
    before it. All of it makes room for a warning from the side."""
    x, zone = (SP.TACH_X + SP.TACH_W * at for at in (view.tach, SP.TACH_ZONE))
    near = view.tach / SP.TACH_ZONE
    fill, hot = SP.tach_tone(SP.TACH_FILLS, view.tach), max(0.0, min(1.0, (near - 0.80) / 0.185))
    def band(places):
      """Places (x, colour, alpha), thinner on a side where a car is."""
      edge, inner = L3.BSD_W * 0.6, L3.BSD_W * 1.5
      cuts = [(lo, hi) for on, lo, hi in ((layout.bsd_left, edge, inner), (layout.bsd_right, L3.DESIGN_W - inner, L3.DESIGN_W - edge))
              if on > 0.0]
      places = sorted((*places, *(_between(places, at) for cut in cuts for at in cut if places[0][0] < at < places[-1][0])))
      self._sp_slant([(at, _rgba(color, a * alpha * _aside(at, layout))) for at, color, alpha in places])

    band([(zone, ZONE, 0.34), (END, ZONE, 0.44 + 0.12 * hot)])
    self._sp_slant([(zone - 1.0, _rgba(L3.SHIFT_RED, 0.62 * a)), (zone + 1.5, _rgba(L3.SHIFT_RED, 0.62 * a))])
    band([(x - back, fill, 0.05 + 0.05 * hot + (0.23 + 0.27 * hot) * math.exp(-back / 520.0))
          for back in (x - START, *(b for b in reversed(TACH_LIGHT) if x - b > START))])
    fallen = SP.TACH_X + SP.TACH_W * view.tach_trail
    if fallen > x + 2.0:
      tone = SP.tach_tone(SP.TACH_FILLS, view.tach_trail)
      self._sp_slant([(x, _rgba(tone, 0.34 * a)), (fallen, _rgba(tone, 0.0))])
    if view.flash > 0.0:
      lit = view.flash * (FLASH_REACHED if view.reached else 1.0)
      band([(zone, FLASH, 0.95 * lit), (END, FLASH, 0.95 * lit)])
      band([(zone - out, FLASH, share * lit) for out, share in FLASH_GLOW])
    step = SP.TACH_W * SP.TACH_ZONE * 1000.0 / view.limit
    for k in range(1, math.ceil(SP.TACH_W / step)):
      mark = SP.TACH_X + k * step
      tone = _rgba(L3.WHITE, a * (0.24 + 0.60 * max(0.0, min(1.0, (x - mark) / 24.0))))
      for top, bottom in ((0.0, MARK_H), (L3.PANEL_H - MARK_H, L3.PANEL_H)):
        self._sp_slant([(mark - 1.5, tone), (mark + 1.5, tone)], top, bottom)
    tone = _mix(SP.tach_tone(SP.TACH_TONES, view.tach), L3.WHITE, 1.0 if view.rev_full else 0.0)
    rows = [L3.PANEL_H * i / NEEDLE_ROWS for i in range(NEEDLE_ROWS + 1)]
    seen = [(y, _clear(x + _lean(y), y, figures)) for y in rows]
    seen = [row for i, row in enumerate(seen) if i in (0, NEEDLE_ROWS) or not seen[i - 1][1] == row[1] == seen[i + 1][1]]
    self._sp_needle(x, NEEDLE[-1][0], [(y, _rgba(tone, a * share)) for y, share in seen])
    if view.ready > 0.0:   # it breathes while it waits with the driver
      self._sp_needle(x, NEEDLE[-1][0] * 2.2, [(y, _rgba(COOL, a * share * 0.55 * view.ready)) for y, share in seen])

  def _sp_needle(self, x: float, half: float, rows) -> None:
    """The needle's picture between rows (height, colour), as slanted as the figures."""
    rl.rl_check_render_batch_limit(4 * len(rows))
    rl.rl_set_texture(self._sp_warm()["textures"]["needle"].id)
    rl.rl_begin(rl.RL_QUADS)
    rl.rl_normal3f(0.0, 0.0, 1.0)
    for upper, lower in zip(rows, rows[1:], strict=False):
      for (y, color), side, u in ((upper, -half, 0.0), (lower, -half, 0.0), (lower, half, 1.0), (upper, half, 1.0)):
        rl.rl_color4ub(*color)
        rl.rl_tex_coord2f(u, 0.5)
        rl.rl_vertex2f(x + _lean(y) + side, y)
    rl.rl_end()
    rl.rl_set_texture(0)

  def _sp_slant(self, places, top: float = 0.0, bottom: float = L3.PANEL_H) -> None:
    """A band as slanted as the figures, between two heights: places (x on their middle line, colour) along it."""
    up, down = _lean(top), _lean(bottom)
    colors = [color for _x, color in places]
    self._l2_strip([(x + down, bottom) for x, _color in places], [(x + up, top) for x, _color in places], colors, colors)

  def _sp_no_tach(self, view: SP.SportView, a: float) -> None:
    """A car that tells no engine speed: waiting, both ends of the bottom edge glow; a change up sends a light outwards."""
    mid, bottom = L3.DESIGN_W * 0.5, L3.PANEL_H
    if view.ready > 0.0:
      for x in (0.0, L3.DESIGN_W):
        self._sp_glow(x, bottom, 300.0, 70.0, COOL, 0.34 * a * view.ready)
    if view.burst < 1.0:
      left = (1.0 - view.burst) ** 1.5 * a
      out = mid * (1.0 - (1.0 - view.burst) ** 2.2)
      self._sp_glow(mid, bottom, 420.0, 90.0 * (1.0 - view.burst) + 20.0, COOL, 0.20 * left)
      for side in (-1.0, 1.0):
        self._sp_glow(mid + side * out, bottom, 230.0, 58.0, _mix(L3.WHITE, COOL, view.burst), 0.7 * left)
        xs = [mid + side * x for x in (max(0.0, out - 260.0), out, out + 60.0)]
        colors = [_rgba(L3.WHITE, 0.0), _rgba(L3.WHITE, left), _rgba(L3.WHITE, 0.0)]
        self._l2_strip([(x, bottom) for x in xs], [(x, bottom - 6.0) for x in xs], colors, colors)
