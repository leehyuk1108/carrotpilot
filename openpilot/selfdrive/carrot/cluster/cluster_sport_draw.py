"""Raylib drawing for the sport screen (cluster_sport.py), mixed into ClusterUiRenderer next to layout 3.

The lights and the g meter's plate are small textures made once and tinted: as gradients of triangles they took most of a
frame's time on a Jetson's budget. They and the two faces are loaded with the driving layout (_sp_warm), so the first
press of the pedal waits for nothing."""
from __future__ import annotations

import math
from pathlib import Path

import pyray as rl

try:
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  import cluster_sport as SP
  from cluster_layout2_draw import _upload_atlas, release_cluster_glyphs
  from cluster_models import ClusterUiState
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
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
SLANT, WIDEN = 0.20, 1.08
SPEED_TRACK, TRACK = -0.045, -0.03

COOL = (196, 212, 255)               # the light's own tint around its white
PLATE = (58, 72, 98)
LIGHT_H = 104.0                      # the light's reach at size 1
CORE_H = 5.5
TIP = (0.0, 1.0 / 16.0, 0.12, 0.2, 1.0 / 3.0)   # behind its head, in shares of its length: it thins out over the first third


def _light_pixels():
  """The light over the panel's edge, top to bottom: bright on it, and a long faint reach."""
  import numpy as np
  h = np.linspace(LIGHT_H, 0.0, 128)
  alpha = 0.62 * np.exp(-h / 17.0) * np.clip((LIGHT_H - h) / 30.0, 0.0, 1.0) + 0.15 * (1.0 - h / LIGHT_H) ** 2
  pixels = np.full((128, 4, 4), 255, np.uint8)
  pixels[:, :, 3] = np.round(alpha * 255.0)[:, None]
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


def _light_red(at: float) -> float:
  return max(0.0, min(1.0, (at - SP.REV_RED) / SP.REV_RED_W))


class SportDrawMixin:
  # --- faces and pictures --------------------------------------------------------------------------------------------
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
    for name, pixels in (("light", _light_pixels()), ("glow", _glow_pixels()), ("plate", _plate_pixels())):
      texture = kit["textures"][name] = _upload_atlas(pixels)
      rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
      rl.set_texture_wrap(texture, rl.TextureWrap.TEXTURE_WRAP_CLAMP)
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
    self._l3_bsd(state, layout)
    a = view.alpha
    if a <= 0.0:
      return
    self._sp_engine_light(view, a)
    metric = bool(getattr(self, "is_metric", True))
    scene = self._l2_view
    alert, alert_h = scene.alert, 0.0
    if alert is not None:
      title, detail = self._cluster_alert_text(alert)
      alert_h = L3.ALERT_H[(int(getattr(alert, "size", 1) or 1) >= 2, bool(title and detail))]
    has_next = layout.guidance is not None and L2.next_turn(layout.guidance) is not None
    cy, k = SP.speed_place(layout.nav if layout.guidance is not None else 0.0, has_next,
                           scene.alert_opacity if alert is not None else 0.0, alert_h)
    white, muted = L3.with_alpha(L3.WHITE, a), L3.with_alpha(L3.TEXT_MUTED, a)
    speed = L3.speed_text(state, metric)
    side = SP.SPEED_CX + SP.SIDE_GAP + 0.5 * self._sp_figures(speed, SP.SPEED_CX, cy, SP.SPEED_SIZE * k, white, "speed", "center",
                                                              SPEED_TRACK, len(speed) > 2)
    self._l3_text("km/h" if metric else "mph", side + SP.UNIT_DX, cy + SP.UNIT_DY * k, SP.UNIT_SIZE, muted, "regular",
                  anchor="left")
    if view.phase == SP.READY:
      hint = SP.hint_place(cy, k)
      if hint is not None:
        self._l3_text(SP.HINT, SP.SPEED_CX, hint, SP.HINT_SIZE, L3.with_alpha((255, 255, 255, 225), a), "regular")
    else:
      self._sp_gear(view, side, cy + SP.GEAR_DY * k, a)
    self._sp_g_meter(view, a, white, muted)

    self._l3_text(view.goal, SP.TIME_RIGHT, SP.GOAL_CY, SP.GOAL_SIZE, muted, "regular", anchor="right")
    tone = SP.REACHED if view.reached else SP.WAITING if view.phase in (SP.READY, SP.STOPPED) else L3.WHITE
    self._sp_figures(view.time, SP.TIME_RIGHT - 4.0, SP.TIME_CY, SP.TIME_SIZE, L3.with_alpha(tone, a), anchor="right")
    self._l3_text(view.first, SP.TIME_RIGHT, SP.FIRST_CY, SP.FIRST_SIZE, muted, "regular", anchor="right")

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
      red = L3.with_alpha(L3.SHIFT_RED, a * view.shift * (1.0 if view.pulse >= 1.0 else 0.5))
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

  # --- the engine's light --------------------------------------------------------------------------------------------
  def _sp_engine_light(self, view: SP.SportView, a: float) -> None:
    """Along the bottom edge: run in from both ends as far as the engine's speed, higher and brighter with it, red near
    the end and blinking red all along at it. A change up sends a light outwards; waiting, both ends glow."""
    mid, bottom = L3.DESIGN_W * 0.5, L3.PANEL_H
    if view.ready > 0.0:
      for x in (0.0, L3.DESIGN_W):
        self._sp_glow(x, bottom, 300.0, 70.0, COOL, 0.34 * a * view.ready)
    at, up = view.rev, a * view.rev_alpha * view.pulse
    if at > 0.01 and up > 0.02:
      full = view.rev_full
      h = LIGHT_H * (0.62 + 0.75 * at + (0.35 if full else 0.0))
      bright = up * min(1.0, 0.7 + 0.45 * at)
      places = sorted({0.0, at, *(p for p in (SP.REV_RED, SP.REV_RED + SP.REV_RED_W) if p < at),
                       *(() if full else (at * (1.0 - back) for back in TIP))})
      light, core = [], []
      for p in places:
        tone = L3.SHIFT_RED if full else _mix(L3.WHITE, L3.SHIFT_RED, _light_red(p))
        back = 1.0 if full else (at - p) / at
        light.append((p, _rgba(tone if full else _mix(COOL, tone, 0.4), bright * min(1.0, back * 3.0) ** 1.2)))
        core.append((p, _rgba(tone, up * min(1.0, back * 16.0))))
      for side in (-1.0, 1.0):
        self._sp_band("light", [(mid + side * mid * (1.0 - p), c) for p, c in light], bottom - h, bottom)
        self._l2_strip([(mid + side * mid * (1.0 - p), bottom) for p, _c in core],
                       [(mid + side * mid * (1.0 - p), bottom - CORE_H) for p, _c in core],
                       [c for _p, c in core], [c for _p, c in core])
        if not full:
          x, tone = mid + side * mid * (1.0 - at), _mix(L3.WHITE, L3.SHIFT_RED, _light_red(at))
          self._sp_glow(x + side * 46.0, bottom, 120.0, 30.0, _mix(tone, COOL, 0.45 * (1.0 - _light_red(at))), 0.42 * up)
          self._sp_glow(x + side * 24.0, bottom - 2.0, 48.0, 9.0, tone, 0.95 * up)
    if view.burst < 1.0:
      left = (1.0 - view.burst) ** 1.5 * a
      out = mid * (1.0 - (1.0 - view.burst) ** 2.2)
      self._sp_glow(mid, bottom, 420.0, 90.0 * (1.0 - view.burst) + 20.0, COOL, 0.20 * left)
      for side in (-1.0, 1.0):
        self._sp_glow(mid + side * out, bottom, 230.0, 58.0, _mix(L3.WHITE, COOL, view.burst), 0.7 * left)
        xs = [mid + side * x for x in (max(0.0, out - 260.0), out, out + 60.0)]
        colors = [_rgba(L3.WHITE, 0.0), _rgba(L3.WHITE, left), _rgba(L3.WHITE, 0.0)]
        self._l2_strip([(x, bottom) for x in xs], [(x, bottom - 6.0) for x in xs], colors, colors)

  def _sp_band(self, name: str, places, top: float, bottom: float) -> None:
    """A texture's column drawn along places (x, colour), blending from one colour to the next."""
    texture = self._sp_warm()["textures"][name]
    rl.rl_check_render_batch_limit(4 * len(places))
    rl.rl_set_texture(texture.id)
    rl.rl_begin(rl.RL_QUADS)
    rl.rl_normal3f(0.0, 0.0, 1.0)
    for one, two in zip(places, places[1:], strict=False):
      left, right = sorted((one, two))
      for (x, color), y, v in ((left, top, 0.0), (left, bottom, 1.0), (right, bottom, 1.0), (right, top, 0.0)):
        rl.rl_color4ub(*color)
        rl.rl_tex_coord2f(0.5, v)
        rl.rl_vertex2f(x, y)
    rl.rl_end()
    rl.rl_set_texture(0)
