"""Raylib drawing for HUD layout 2 (ClusterHudDisplayMode 2), mixed into ClusterUiRenderer.

Geometry, colours and text choices live in cluster_layout2.py; this file only turns them into raylib calls.
Filled shapes go through rlgl triangles that are always wound the way raylib draws its own 2D shapes (negative
screen-space cross product), so back-face culling on the comma GPU cannot drop them after a batch flush.
"""
from __future__ import annotations

import math
import sys
import time
from dataclasses import replace
from pathlib import Path
from typing import NamedTuple

import numpy as np
import pyray as rl

try:
  import cluster_layout2 as L2
  import cluster_rust
  from cluster_models import ClusterUiState
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2, cluster_rust
  from openpilot.selfdrive.carrot.cluster.cluster_models import ClusterUiState

FONT_DIR = Path(__file__).resolve().parents[2] / "assets" / "fonts"
L2_FONT_FILES = {
  "extralight": "Pretendard-ExtraLight.ttf", "light": "Pretendard-Light.ttf", "regular": "Pretendard-Regular.ttf",
  "medium": "Pretendard-Medium.ttf", "semibold": "Pretendard-SemiBold.ttf", "bold": "Pretendard-Bold.ttf",
}
L2_FONT_BASE_SIZE = 72
L2_DIGIT_FONT_BASE_SIZE = 220
L2_FONT_MAX_CODEPOINTS = 1200
# raylib sizes a font so ascent+descent fills the size; CSS (the design) sizes the em. Pretendard: (1950+494)/2048.
L2_EM_TO_RAYLIB = (1950 + 494) / 2048
ASCII_CODEPOINTS = frozenset(range(0x20, 0x7F))
TAIL_LIGHT = (255, 59, 59, 255)
EGO_TAIL_LIGHT = (255, 90, 90, 255)
EGO_PAINT = (255, 255, 255, 255)   # the ego sprite is lit for the scene already: drawn untinted
EGO_LAMP_SPILL = 0.16              # how much red the ego's brake-lit lamps throw on the road at night
EGO_TAIL_LEVEL = 0.38              # the tail lamps alone (lights on, no brake), of the brake-lit glow
EGO_LAMP_SPLIT = (0.35, 0.65)      # the ego picture's lamp mask: left lamp | high stop lamp | right lamp, of its width
HEADLIGHT = (255, 246, 226, 255)
# The beams on the road ahead at night: (reach m, half width m at the far end, peak alpha) for low and high beam. The
# ego's roof hides the road out to ~18 m in this scene's squeezed depth, so the beams reach well past it.
HEADLIGHT_BEAMS = {2: (52.0, 4.6, 0.12), 3: (92.0, 6.5, 0.15)}
HEADLIGHT_ACROSS = 13  # samples across a beam: full in its middle third, a cosine to nothing at its sides
HEADLIGHT_EDGE_M = 0.8  # and it dims out over this much inside the road's edges (it lights the road, not the dark)
EGO_POOL = (70, 80, 96, 255)       # the lit road around the ego at night (see _l2_ego_pool)
EGO_POOL_RINGS = ((1.6, 0.6, 0.55), (1.0, 0.38, 0.65))  # (x radius, y radius) in car widths, centre alpha
HEAD_LIGHT = (244, 247, 251, 255)
WHEEL = (11, 14, 18, 255)
GLASS_BOTTOM = (5, 7, 10)
LIMIT_TEXT = (17, 17, 17, 255)
WHITE4 = (255, 255, 255, 255)
SPRITE_ATLAS_ALIGN = 8       # each picture's place and clear margin in its kind's atlas (see sprite_atlas_layout)
SPRITE_ATLAS_MAX_SIDE = 4096

# The raw cffi rlgl calls: pyray's Python wrappers cost ~1 us per call, and a frame emits ~5k vertices.
_RL_RAW = getattr(rl, "rl", None)
_COLOR4UB = getattr(_RL_RAW, "rlColor4ub", None) or rl.rl_color4ub
_VERTEX2F = getattr(_RL_RAW, "rlVertex2f", None) or rl.rl_vertex2f


def release_cluster_glyphs(font):
  """Keep metrics and the uploaded atlas. The cluster uses texture-based text drawing."""
  if not getattr(font, "glyphCount", 0) or font.texture.id == rl.get_font_default().texture.id:
    return
  for i in range(font.glyphCount):
    image = font.glyphs[i].image
    if image.data != rl.ffi.NULL:
      rl.unload_image(image)
      image.data = rl.ffi.NULL
      image.width = image.height = 0


def _trim_atlas_heap():
  """Return temporary PNG and packing buffers once, outside the steady-state frame loop."""
  if sys.platform == "linux":
    import ctypes
    try:
      ctypes.CDLL(None).malloc_trim(0)
    except (OSError, AttributeError):
      pass


def _draw_quad(texture, src, corners, color) -> None:
  """A texture's src box (x, y, width, height in its pixels) over four screen corners (top-left, bottom-left,
  bottom-right, top-right), as DrawTexturePro draws its rectangle: the same corner order, so the same winding, and
  the same texture filtering. A turned road user (cluster_layout2.sprite_quad) is drawn so."""
  tw, th = float(texture.width), float(texture.height)
  sx, sy, sw, sh = src
  uv = ((sx / tw, sy / th), (sx / tw, (sy + sh) / th), ((sx + sw) / tw, (sy + sh) / th), ((sx + sw) / tw, sy / th))
  rl.rl_check_render_batch_limit(4)
  rl.rl_set_texture(texture.id)
  rl.rl_begin(rl.RL_QUADS)
  rl.rl_color4ub(int(color[0]), int(color[1]), int(color[2]), int(color[3]))
  rl.rl_normal3f(0.0, 0.0, 1.0)
  for (x, y), (u, v) in zip(corners, uv, strict=True):
    rl.rl_tex_coord2f(u, v)
    rl.rl_vertex2f(x, y)
  rl.rl_end()
  rl.rl_set_texture(0)


def _emit_tri(p1, p2, p3, c1, c2, c3) -> None:
  """One filled triangle, wound like raylib's own 2D shapes (negative cross product in y-down screen space) so
  back-face culling never drops it; degenerate triangles are skipped."""
  cross = (p2[0] - p1[0]) * (p3[1] - p1[1]) - (p2[1] - p1[1]) * (p3[0] - p1[0])
  if cross > 0.0:
    p2, p3, c2, c3 = p3, p2, c3, c2
  elif cross == 0.0:
    return
  _COLOR4UB(c1[0], c1[1], c1[2], c1[3])
  _VERTEX2F(p1[0], p1[1])
  _COLOR4UB(c2[0], c2[1], c2[2], c2[3])
  _VERTEX2F(p2[0], p2[1])
  _COLOR4UB(c3[0], c3[1], c3[2], c3[3])
  _VERTEX2F(p3[0], p3[1])


_UNIT_CIRCLES: dict[int, tuple[tuple[float, float], ...]] = {}


def _unit_circle(segments: int) -> tuple[tuple[float, float], ...]:
  pts = _UNIT_CIRCLES.get(segments)
  if pts is None:
    pts = tuple((math.cos(2 * math.pi * i / segments), math.sin(2 * math.pi * i / segments)) for i in range(segments))
    _UNIT_CIRCLES[segments] = pts
  return pts


def _with_alpha(color, alpha: float):
  return color[0], color[1], color[2], max(0, min(255, int(round(color[3] * alpha))))


def _mix(a, b, t: float):
  return tuple(int(round(a[i] + (b[i] - a[i]) * t)) for i in range(4))


def _arc(cx: float, cy: float, r: float, a0: float, a1: float, steps: int = 10):
  """Points on a circle from angle a0 to a1 (degrees, y-down: 90 is straight down), both ends included."""
  return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / steps)),
           cy + r * math.sin(math.radians(a0 + (a1 - a0) * i / steps))) for i in range(steps + 1)]


def _cubic(p0, p1, p2, p3, steps: int):
  out = []
  for i in range(1, steps + 1):
    t = i / steps
    u = 1.0 - t
    out.append((u * u * u * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t * t * t * p3[0],
                u * u * u * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t * t * t * p3[1]))
  return out


def _unit_roof(fx0, fy0, cx1, cy1, cx2, cy2, top_y):
  """Roof/glass outline in car units: x as a fraction of the width, y as a fraction of the height above ground."""
  def up(cy):
    return 1.0 - cy
  pts = [(fx0, fy0)]
  pts += _cubic((fx0, fy0), (cx1, up(cy1)), (cx2, up(cy2)), (0.5, up(top_y)), 8)
  pts += _cubic((0.5, up(top_y)), (1 - cx2, up(cy2)), (1 - cx1, up(cy1)), (1 - fx0, fy0), 8)
  return pts


def _unit_shape(points):
  """(points, gradient position 0 at the top .. 1 at the bottom, centre) of an outline in car units."""
  top, bottom = max(p[1] for p in points), min(p[1] for p in points)
  span = max(1e-6, top - bottom)
  cx = sum(p[0] for p in points) / len(points)
  cy = sum(p[1] for p in points) / len(points)
  return tuple(points), tuple((top - p[1]) / span for p in points), (cx, cy), (top - cy) / span


# The mock's car outlines, sampled once.
CAR_BODY = _unit_shape([(0.03, 0.11), *_cubic((0.03, 0.11), (-0.01, 0.30), (0.01, 0.46), (0.08, 0.56), 8),
                        (0.92, 0.56), *_cubic((0.92, 0.56), (0.99, 0.46), (1.01, 0.30), (0.97, 0.11), 8)])
CAR_ROOF = _unit_shape(_unit_roof(0.11, 0.55, 0.17, 0.20, 0.22, 0.03, 0.0))
CAR_GLASS = _unit_shape(_unit_roof(0.19, 0.58, 0.23, 0.24, 0.28, 0.10, 0.08))

FRAME_TIME_MOST_S = 0.25       # an older one is of a frame long gone: nobody draws by a beat now


class Layout2DrawMixin:
  display_layout = 1
  # ClusterHudVehicleSlot1..4 (cluster_config.VEHICLE_SLOT_*): what each cell of the vehicle card shows.
  vehicle_slots = L2.VEHICLE_SLOTS_AUTO

  def set_vehicle_slots(self, slots) -> None:
    self.vehicle_slots = L2.normalize_vehicle_slots(slots)

  # --- fonts -------------------------------------------------------------------------------------------------------
  def _l2_font(self, weight: str, text: str):
    """Pretendard of a weight that holds every glyph of text; reloaded with a wider glyph set when new ones appear."""
    codepoints = {ord(ch) for ch in text}
    fonts = self.__dict__.setdefault("_l2_fonts", {})
    entry = fonts.get(weight)
    if entry is not None and codepoints <= entry[0]:
      return entry[1]
    ready = getattr(self, "_ambient_font_ready", None)  # loads the Pretendard weight on first use
    if codepoints <= ASCII_CODEPOINTS and weight != "extralight" and (
        ready(weight) if ready is not None else weight in getattr(self, "_ambient_fonts", {})):
      return self._ambient_font(weight)
    path = FONT_DIR / L2_FONT_FILES.get(weight, L2_FONT_FILES["medium"])
    if not path.exists():
      return self._ambient_font(weight)
    wanted = set(ASCII_CODEPOINTS) | codepoints
    if weight != "extralight":
      wanted |= L2.fixed_codepoints()
    if entry is not None and len(entry[0]) + len(wanted) <= L2_FONT_MAX_CODEPOINTS:
      wanted |= entry[0]
    ordered = sorted(cp for cp in wanted if cp >= 0x20)
    try:
      buffer = rl.ffi.new("int[]", ordered)
      base = L2_DIGIT_FONT_BASE_SIZE if weight == "extralight" else L2_FONT_BASE_SIZE
      font = rl.load_font_ex(str(path), base, rl.ffi.cast("int *", buffer), len(ordered))
      if font.texture.id <= 0:
        rl.unload_font(font)
        return self._ambient_font(weight)
      release_cluster_glyphs(font)
      rl.set_texture_filter(font.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    except Exception as exc:
      print(f"Layout 2 font load failed for {path.name}: {exc}")
      return self._ambient_font(weight)
    if entry is not None:
      # Text already queued this frame still points at the old glyph texture: draw it before freeing the texture,
      # or those glyphs come out garbled (or from whatever texture reuses the id).
      flush = getattr(rl, "rl_draw_render_batch_active", None)
      if flush is not None:
        flush()
      rl.unload_font(entry[1])
    fonts[weight] = (frozenset(ordered), font)
    self._text_measure_cache.clear()
    return font

  def _close_layout2_fonts(self) -> None:
    fonts = self.__dict__.get("_l2_fonts") or {}
    for _codepoints, font in fonts.values():
      try:
        rl.unload_font(font)
      except Exception:
        pass
    fonts.clear()

  def _l2_measure(self, text: str, size: float, weight: str, spacing: float = 0.0) -> float:
    if not text:
      return 0.0
    return self._measure_text_with_font(self._l2_font(weight, text), text, size * L2_EM_TO_RAYLIB, spacing)[0]

  def _l2_text(self, text: str, x: float, y: float, size: float, color, weight: str = "medium",
               anchor: str = "left", spacing: float = 0.0) -> float:
    """Draw text vertically centred on y; returns its width."""
    if not text:
      return 0.0
    font = self._l2_font(weight, text)
    size *= L2_EM_TO_RAYLIB
    width, height = self._measure_text_with_font(font, text, size, spacing)
    draw_x = x - width * 0.5 if anchor == "center" else (x - width if anchor == "right" else x)
    rl.draw_text_ex(font, text, rl.Vector2(draw_x, y - height * 0.5), size, spacing, rl.Color(*color))
    return width

  def _l2_runs(self, runs, x: float, y: float, anchor: str = "left", gap: float = 0.0) -> float:
    """Draw (text, size, color, weight) runs on one line; returns the total width."""
    widths = [self._l2_measure(text, size, weight) for text, size, _color, weight in runs]
    total = sum(widths) + gap * max(0, len(runs) - 1)
    cursor = x - total * 0.5 if anchor == "center" else (x - total if anchor == "right" else x)
    for (text, size, color, weight), width in zip(runs, widths, strict=True):
      self._l2_text(text, cursor, y, size, color, weight)
      cursor += width + gap
    return total

  # --- filled shapes -----------------------------------------------------------------------------------------------
  @staticmethod
  def _l2_tri(p1, p2, p3, c1, c2, c3) -> None:
    _emit_tri(p1, p2, p3, c1, c2, c3)

  def _l2_begin(self, triangles: int) -> None:
    rl.rl_check_render_batch_limit(triangles * 3)
    rl.rl_begin(rl.RL_TRIANGLES)

  def _l2_strip(self, lefts, rights, colors_l, colors_r) -> None:
    """Quads between two point lists (a projected ribbon) with per-vertex colours."""
    count = min(len(lefts), len(rights))
    if count < 2:
      return
    self._l2_begin((count - 1) * 2)
    for i in range(count - 1):
      _emit_tri(lefts[i], rights[i], rights[i + 1], colors_l[i], colors_r[i], colors_r[i + 1])
      _emit_tri(lefts[i], rights[i + 1], lefts[i + 1], colors_l[i], colors_r[i + 1], colors_l[i + 1])
    rl.rl_end()

  def _l2_fan(self, center, points, center_color, edge_colors) -> None:
    """A convex (or star-shaped around center) polygon as a triangle fan."""
    n = len(points)
    if n < 2:
      return
    self._l2_begin(n)
    for i in range(n):
      j = (i + 1) % n
      _emit_tri(center, points[i], points[j], center_color, edge_colors[i], edge_colors[j])
    rl.rl_end()

  def _l2_polygon_vertical_gradient(self, points, top_color, bottom_color) -> None:
    ys = [p[1] for p in points]
    top, bottom = min(ys), max(ys)
    span = max(1e-3, bottom - top)
    cx = sum(p[0] for p in points) / len(points)
    cy = sum(ys) / len(points)
    colors = [_mix(top_color, bottom_color, (p[1] - top) / span) for p in points]
    self._l2_fan((cx, cy), points, _mix(top_color, bottom_color, (cy - top) / span), colors)

  def _l2_ellipse_gradient(self, cx, cy, rx, ry, inner, outer, segments: int = 40) -> None:
    """A radial gradient, inner at the centre to outer at the rim: the same triangles _l2_fan sends, with the
    trigonometry cached and each triangle's winding known from rx * ry (every one turns the same way around an
    ellipse), so a rim colour is set once for its two vertices. Six of these a frame cost the comma 4 HUD ~1.4 ms."""
    if segments < 2:
      return
    turn = rx * ry
    if turn == 0.0:
      return   # every triangle is degenerate; _emit_tri skips them all
    unit = _unit_circle(segments)
    pts = [(cx + rx * c, cy + ry * s) for c, s in unit]
    color, vertex = _COLOR4UB, _VERTEX2F
    ir, ig, ib, ia = inner
    orr, og, ob, oa = outer
    self._l2_begin(segments)
    for i in range(segments):
      a = pts[i]
      b = pts[i + 1] if i + 1 < segments else pts[0]
      if turn > 0.0:
        a, b = b, a   # wound like raylib's own shapes, as _emit_tri does
      color(ir, ig, ib, ia)
      vertex(cx, cy)
      color(orr, og, ob, oa)
      vertex(a[0], a[1])
      vertex(b[0], b[1])
    rl.rl_end()

  def _l2_rect(self, x, y, w, h, color) -> None:
    self._l2_strip([(x, y), (x, y + h)], [(x + w, y), (x + w, y + h)], [color, color], [color, color])

  def _l2_pill(self, x, y, w, h, fill=None, line=None, line_width: float = 1.0) -> None:
    r = h * 0.5
    left, right = rl.Vector2(x + r, y + r), rl.Vector2(x + w - r, y + r)
    if fill is not None:
      c = rl.Color(*fill)
      rl.draw_circle_sector(left, r, 90.0, 270.0, 32, c)
      rl.draw_circle_sector(right, r, -90.0, 90.0, 32, c)
      rl.draw_rectangle_rec(rl.Rectangle(x + r, y, max(0.0, w - 2 * r), h), c)
    if line is not None:
      c = rl.Color(*line)
      rl.draw_ring(left, r - line_width, r, 90.0, 270.0, 32, c)
      rl.draw_ring(right, r - line_width, r, -90.0, 90.0, 32, c)
      rl.draw_rectangle_rec(rl.Rectangle(x + r, y, max(0.0, w - 2 * r), line_width), c)
      rl.draw_rectangle_rec(rl.Rectangle(x + r, y + h - line_width, max(0.0, w - 2 * r), line_width), c)

  def _l2_rounded(self, x, y, w, h, radius, fill=None, line=None, line_width: float = 1.0) -> None:
    rect = rl.Rectangle(x, y, w, h)
    roundness = min(1.0, 2.0 * radius / max(1.0, min(w, h)))
    if fill is not None:
      self._draw_rounded_rect_safe(rect, roundness, 24, rl.Color(*fill))
    if line is not None:
      self._draw_rounded_rect_lines_safe(rect, roundness, 24, line_width, rl.Color(*line))

  # --- frame -------------------------------------------------------------------------------------------------------
  def _layout2_is_dark(self) -> bool:
    # layout 3 is always dark and draws layout 2's road scene and turn icons
    return bool(self.__dict__.get("_l3_drawing")) or bool(self._current_theme().is_dark)

  def _l2_design_scale(self) -> tuple[float, float]:
    """Design px to target px: the panel's size over the design's, times the supersampling factor while a frame is
    drawn supersampled (cluster_renderer CLUSTER_LAYOUT2_SUPERSAMPLE)."""
    k = float(getattr(self, "_render_scale", 1.0) or 1.0)
    return self.width * k / L2_DESIGN_WIDTH, self.height * k / L2_DESIGN_HEIGHT

  def _l2_now(self) -> float:
    """The moment that is drawn: main.py's even beat, so that what moves goes as far from each frame to the next."""
    now, beat = time.monotonic(), self.__dict__.get("frame_time")
    return beat if beat is not None and 0.0 <= now - beat < FRAME_TIME_MOST_S else now

  def _draw_layout2(self, state: ClusterUiState) -> None:
    smoother = self.__dict__.get("_l2_smoother")
    if smoother is None:
      smoother = self.__dict__["_l2_smoother"] = L2.Layout2Smoother()
    self._l2_view = smoother.update(state, self._l2_now())
    pal = L2.layout2_palette(self._layout2_is_dark())
    sx, sy = self._l2_design_scale()
    rl.clear_background(rl.Color(*pal.bg0))
    self._l2_sprites_now = self._l2_vehicle_sprites(state.ego_model)
    rl.rl_push_matrix()
    rl.rl_scalef(sx, sy, 1.0)
    try:
      for name, fn in (("l2.background", self._l2_background), ("l2.scene", self._l2_scene),
                       ("l2.lead_label", self._l2_lead_label), ("l2.left", self._l2_left), ("l2.card", self._l2_card), ("l2.window", self._l2_window),
                       ("l2.chip", self._l2_chip), ("l2.road_info", self._l2_road_info), ("l2.status", self._l2_status),
                       ("l2.alert", self._l2_alert)):
        self._draw_ambient_step(name, lambda fn=fn: fn(state, pal))
    finally:
      rl.rl_pop_matrix()

  def _l2_background(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    # radial-gradient(1200x520 at 50% 115%, bg1, bg0 70%)
    self._l2_ellipse_gradient(960.0, 552.0, 840.0, 364.0, pal.bg1, pal.bg0, 64)

  # --- left: speed -------------------------------------------------------------------------------------------------
  def _l2_speed(self, state: ClusterUiState) -> str:
    speed_kph = state.display_speed_kph if state.display_speed_kph is not None else state.speed_kph
    return str(L2.display_speed(speed_kph, self.is_metric)) if state.speed_known else "--"

  def _l2_left(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    self._l2_text(self._l2_speed(state), 395.0, 194.0, 196.0, pal.fg, "extralight", anchor="right", spacing=-5.0)
    self._l2_text(L2.speed_unit(self.is_metric), 384.0, 317.0, 22.0, pal.fg2, "medium", anchor="right", spacing=1.0)
    limit = state.speed_limit_kph
    if limit is not None and limit > 0:
      self._l2_limit_sign(458.0, 162.0, 40.0, 9.0, str(L2.display_speed(limit, self.is_metric)), 31.0, pal.red)

    gear = L2.gear_letter(state.gear_text)
    letters = ["P", "R", "N", gear if gear and gear not in "PRN" else "D"]
    x = 102.0
    for letter in letters:
      on = letter == gear
      width = self._l2_text(letter, x, 400.0, 26.0, pal.fg if on else pal.fg3, "semibold")
      x += width + 18.0

    self._l2_set_speed_pill(state, pal)

    # acceleration bar around its centre tick
    self._l2_rounded(102.0, 446.0, 396.0, 4.0, 2.0, fill=pal.line)
    start, width = L2.accel_bar(self._l2_view.accel_mps2)
    if width >= 1.0:
      left = 300.0 + start
      if start >= 0.0:
        self._l2_strip([(left, 446.0), (left, 450.0)], [(left + width, 446.0), (left + width, 450.0)],
                       [pal.accent, pal.accent], [pal.accent_soft, pal.accent_soft])
      else:
        self._l2_strip([(left, 446.0), (left, 450.0)], [(left + width, 446.0), (left + width, 450.0)],
                       [_a(0xFFB547), _a(0xFFB547)], [pal.warn, pal.warn])
    self._l2_rect(299.0, 442.0, 2.0, 12.0, pal.fg3)

  def _l2_limit_sign(self, cx: float, cy: float, radius: float, ring: float, text: str, size: float, red) -> None:
    rl.draw_circle_v(rl.Vector2(cx, cy), radius, rl.Color(*red))
    rl.draw_circle_v(rl.Vector2(cx, cy), radius - ring, rl.Color(*WHITE4))
    self._l2_text(text, cx, cy, size, LIMIT_TEXT, "bold", anchor="center", spacing=-1.0)

  def _l2_set_speed_pill(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    visible = state.cruise_kph is not None and state.cruise_display_state != "off"
    alpha = 1.0 if visible else 0.45
    accent = _with_alpha(pal.accent, alpha)
    set_text = str(L2.display_speed(state.cruise_kph, self.is_metric)) if state.cruise_kph is not None else "--"
    unit = L2.speed_unit(self.is_metric)
    value_w = self._l2_measure(set_text, 24.0, "semibold")
    unit_w = self._l2_measure(unit, 15.0, "medium")
    bars_w = 4 * 7.0 + 3 * 4.0
    x0, y0, h = 272.0, 378.0, 44.0
    width = 14.0 + 22.0 + 10.0 + value_w + 10.0 + unit_w + 10.0 + 6.0 + bars_w + 18.0
    self._l2_pill(x0, y0, width, h, line=accent, line_width=1.6)
    cy = y0 + h * 0.5
    self._l2_cruise_icon(x0 + 14.0 + 11.0, cy, accent)
    x = x0 + 14.0 + 22.0 + 10.0
    self._l2_text(set_text, x, cy, 24.0, accent, "semibold")
    x += value_w + 10.0
    self._l2_text(unit, x, cy + 1.0, 15.0, _with_alpha(accent, 0.8), "medium")
    x += unit_w + 10.0 + 6.0
    gap = state.cruise_gap or 0
    for i in range(1, 5):
      bx = x + (i - 1) * 11.0
      if i <= gap:
        self._l2_rounded(bx, cy - 8.0, 7.0, 16.0, 2.0, fill=accent)
      else:
        self._l2_rounded(bx, cy - 8.0, 7.0, 16.0, 2.0, line=_with_alpha(accent, 0.5), line_width=1.5)

  def _l2_cruise_icon(self, cx: float, cy: float, color) -> None:
    # gauge arc with a needle (the mock's 24px icon, scaled to 22px)
    rl.draw_ring(rl.Vector2(cx, cy + 2.0), 6.8, 9.0, 180.0, 360.0, 24, rl.Color(*color))
    rl.draw_line_ex(rl.Vector2(cx - 0.5, cy + 2.0), rl.Vector2(cx + 4.0, cy - 3.0), 1.8, rl.Color(*color))
    rl.draw_circle(int(round(cx)), int(round(cy + 2.0)), 1.6, rl.Color(*color))

  # --- centre: chip, scene, road info ------------------------------------------------------------------------------
  def _l2_chip(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    text, engaged = L2.status_chip(state)
    runs = [(text, 18.0, pal.fg, "semibold")]
    gap_text = None
    if engaged and state.cruise_gap and state.cruise_display_state == "engaged":
      gap_text = f"{state.cruise_gap}단계"
    main_w = self._l2_measure(text, 18.0, "semibold")
    extra_w = 0.0
    if gap_text:
      extra_w = 12.0 + 1.0 + 12.0 + self._l2_measure("차간", 18.0, "medium") + 12.0 + self._l2_measure(gap_text, 18.0, "semibold")
    width = 18.0 + 10.0 + 12.0 + main_w + extra_w + 18.0
    x0 = 960.0 - width * 0.5
    self._l2_pill(x0, 26.0, width, 40.0, fill=pal.card, line=pal.card_line)
    cy = 46.0
    dot = pal.accent if engaged else pal.fg3
    if engaged:
      self._l2_ellipse_gradient(x0 + 23.0, cy, 12.0, 12.0, _with_alpha(dot, 0.45), _with_alpha(dot, 0.0), 24)
    rl.draw_circle(int(round(x0 + 23.0)), int(round(cy)), 5.0, rl.Color(*dot))
    x = x0 + 18.0 + 10.0 + 12.0
    self._l2_runs(runs, x, cy)
    if gap_text:
      x += main_w + 12.0
      self._l2_rect(x, cy - 9.0, 1.0, 18.0, pal.card_line)
      x += 1.0 + 12.0
      self._l2_runs([("차간", 18.0, pal.fg2, "medium"), (gap_text, 18.0, pal.fg, "semibold")], x, cy, gap=12.0)

  def _l2_road_info(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    """The road the car is on and the destination, in turn, in the pill at the bottom centre (nothing without them).
    The pill keeps the width of the longer one so it does not jump when they switch."""
    labels = state.road_labels
    index, alpha = L2.road_label_at(len(labels), self._l2_now())
    if index < 0:
      return

    def runs_of(label, name):
      name = self._l2_ellipsize(name, 18.0, "semibold", L2_ROAD_PILL_MAX_TEXT_W - (
        self._l2_measure(label, 16.0, "medium") + 10.0 if label else 0.0))
      return ([(label, 16.0, _with_alpha(pal.fg2, alpha), "medium")] if label else []) + \
        [(name, 18.0, _with_alpha(pal.fg, alpha), "semibold")]

    def width_of(runs):
      return sum(self._l2_measure(t, size, w) for t, size, _c, w in runs) + 10.0 * (len(runs) - 1)

    width = max(width_of(runs_of(*item)) for item in labels) + 40.0
    runs = runs_of(*labels[index])
    x0, y0 = 960.0 - width * 0.5, 434.0
    self._l2_pill(x0, y0, width, 34.0, fill=pal.pill, line=pal.card_line)
    self._l2_runs(runs, 960.0 - width_of(runs) * 0.5, y0 + 17.0, gap=10.0)

  def _l2_scene(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    view = self._l2_view
    mesh = cluster_rust.prepare(rl, view, state, pal)
    if mesh is None:
      self._l2_road_surface(view, state, pal)
    else:
      mesh[0].draw(mesh[2])
    sprites = self.__dict__.get("_l2_sprites_now")
    ego_frames = sprites[0].get(L2.EGO_SPRITE_KIND) if sprites else None
    lamps = self._l2_ego_lamp_levels(state, view)
    if ego_frames and self._layout2_is_dark():
      self._l2_ego_pool(ego_frames)
      self._l2_ego_beams(self._l2_exterior_lamps(state), view)

    if mesh is None:
      self._l2_road_lines(view, pal)
    else:
      mesh[1].draw(mesh[2])

    for car in view.cars:
      box = L2.car_box(car.lateral_m, car.depth, car.kind)
      fade = L2.side_fade(box.center_x) * car.opacity
      if fade <= 0.0:
        continue
      body = pal.lead if car.lead else pal.car
      ring = pal.lead if car.lead else (pal.bsm if car.glow > 0.0 else None)
      ring_alpha = 1.0 if car.lead else car.glow
      opacity = (0.55 if car.oncoming else 1.0) * fade
      self._l2_car_decals(box, pal, ring=ring, ring_alpha=ring_alpha, glow=car.glow, opacity=opacity)
      paint = pal.lead if car.lead else L2.body_tone(car.key, self._layout2_is_dark())
      # an oncoming car comes at us, its front showing (its headlamps on at night); the rest from behind, tail lamps
      car_kind = car.kind + L2.FRONT_SUFFIX if car.oncoming else car.kind
      car_lamps = self._layout2_is_dark() if car.oncoming else True
      if not self._l2_sprite(car.lateral_m, car.depth, paint, opacity, lamps=car_lamps, kind=car_kind,
                             heading_deg=car.heading_deg):
        self._l2_car(box, body, pal.car_top, pal, oncoming=car.oncoming, opacity=opacity)
    ego = L2.car_box(0.0, L2.EGO_DEPTH, scale=L2.EGO_SPRITE_SCALE)
    self._l2_car_decals(ego, pal)
    if ego_frames:
      self._l2_ego_ground(ego_frames, lamps)
      self._l2_sprite(0.0, L2.EGO_DEPTH, EGO_PAINT, 1.0, lamps=True, kind=L2.EGO_SPRITE_KIND, levels=lamps)
    elif not self._l2_sprite(0.0, L2.EGO_DEPTH, pal.ego, 1.0, lamps=True):
      self._l2_car(ego, pal.ego, pal.ego_top, pal, lights=EGO_TAIL_LIGHT)

  def _l2_road_surface(self, view, state, pal):
    surface = L2.road_surface(view.left_edge, view.right_edge, view.path or state.model_path)
    if surface:
      columns = L2.side_fade_columns(surface)
      colors = [[_with_alpha(pal.road, L2.road_alpha(s.forward_m) * L2.side_fade(p[0])) for p, s in zip(column, surface,
                                                                                                         strict=True)]
                for column in columns]
      for j in range(len(columns) - 1):
        if any(b[0] - a[0] > 0.01 for a, b in zip(columns[j], columns[j + 1], strict=True)):
          self._l2_strip(columns[j], columns[j + 1], colors[j], colors[j + 1])

  def _l2_road_lines(self, view, pal):
    def draw_segments(segments, base_color, opacity):
      for seg in segments:
        lefts = [s.left for s in seg.samples]
        rights = [s.right for s in seg.samples]
        fades = [opacity * seg.alpha * L2.distance_fade(s.forward_m) for s in seg.samples]
        cl = [_with_alpha(base_color, f * L2.side_fade(p[0])) for p, f in zip(lefts, fades, strict=True)]
        cr = [_with_alpha(base_color, f * L2.side_fade(p[0])) for p, f in zip(rights, fades, strict=True)]
        self._l2_strip(lefts, rights, cl, cr)

    for points, style, opacity in view.lanes:
      draw_segments(L2.lane_segments(points, style, travel_m=view.travel_m), pal.lane, opacity)
    for points, opacity in view.edges:
      draw_segments(L2.road_edge_segments(points), pal.lane, opacity)

    if view.path_opacity > 0.0:
      path = L2.path_ribbon(view.path)
      if path:
        def path_color(p, fwd):
          return _with_alpha(pal.accent, view.path_opacity * L2.path_alpha(fwd) * L2.side_fade(p[0]))
        self._l2_strip([s.left for s in path], [s.right for s in path],
                       [path_color(s.left, s.forward_m) for s in path], [path_color(s.right, s.forward_m) for s in path])

  def _l2_ego_pool(self, frames) -> None:
    """At night a lit car picture floats on a near black road, where no shadow shows: the road is a dark asphalt grey
    (DARK.road, raised from ~7 % for this) and the road around the ego is lit a little more, a soft pool under the
    lanes fading out over about a car width around it, as a car render in a cluster stands on its own patch of road."""
    w = L2.sprite_rect(frames[(0, 0)], 0.0, L2.EGO_DEPTH)[2]
    gx, gy = L2.project_depth(0.0, L2.EGO_DEPTH)
    for rx, ry, a in EGO_POOL_RINGS:
      self._l2_ellipse_gradient(gx, gy - w * 0.12, w * rx, w * ry, _with_alpha(EGO_POOL, a), _with_alpha(EGO_POOL, 0.0),
                                48)

  def _l2_exterior_lamps(self, state: ClusterUiState) -> int:
    """0 off, 1 tail lamps, 2 low beam, 3 high beam: as the car reports them, else low beam when the theme is dark
    (automatic headlamps; layout 3's always-dark scene does not count)."""
    lamps = getattr(state, "exterior_lamps", None)
    if lamps is not None:
      return int(lamps)
    # A dark UI does not tell us whether the Bolt's lights are on.
    if getattr(state, "ego_model", None) == "bolt":
      return 0
    return 2 if bool(self._current_theme().is_dark) else 0

  def _l2_ego_lamp_levels(self, state: ClusterUiState, view, tail_level: float | None = None) -> tuple[float, ...]:
    """The ego's left lamp, high stop lamp and right lamp, 0..1 of the brake-lit glow: the smoother's brake and
    turn-signal levels (the red North American signal flashes the brake section), never below the tail lamps (tail_level, else as on these pictures)."""
    tail = (tail_level or EGO_TAIL_LEVEL) if self._l2_exterior_lamps(state) >= 1 else 0.0
    left, stop, right = getattr(view, "ego_lamps", (0.0, 0.0, 0.0))
    if getattr(state, "ego_model", None) == "bolt":
      # The hatch strips are running lights only. Stop/turn share the two lower red lamps.
      return left, stop, right, ((tail_level or 0.72) if tail else 0.0), float(state.gear_text == "R")
    if getattr(state, "ego_model", None) == "elantra" and tail_level:
      # HLV mode's model (without it, it is any other car): it turns with amber lamps of their own and brakes beside them.
      return stop, stop, stop, tail, float(state.gear_text == "R"), *getattr(view, "ego_turns", (0.0, 0.0))
    return max(tail, left), stop, max(tail, right)

  def _l2_ego_beams(self, lamps: int, view=None) -> None:
    """The headlamps' light on the road ahead at night: low beam a soft fan, high beam longer and wider. The beams
    point where the car points (straight ahead in the scene), soft at their sides, fading out at their reach and
    kept on the road between its edges when they are seen."""
    beam = HEADLIGHT_BEAMS.get(min(int(lamps), 3))
    if beam is None:
      return
    left_edge = view.left_edge if view is not None else ()
    right_edge = view.right_edge if view is not None else ()
    native = cluster_rust.prepare_beams(rl, left_edge, right_edge, beam, HEADLIGHT)
    if native is not None:
      native[0].draw(native[1])
      return
    reach, spread, peak = beam
    start = 1.5
    fs = [start + (reach - start) * (i / 17.0) ** 1.3 for i in range(18)]

    def alpha(f):
      # brightest just past the ego's roof, out to nothing at the beam's reach, and never past the road's far fade
      u = max(0.0, min(1.0, (f - start) / (0.32 * reach - start)))
      t = max(0.0, min(1.0, (f - 0.32 * reach) / (0.68 * reach)))
      return peak * u * u * (3.0 - 2.0 * u) * (1.0 - t) ** 1.3 * L2.road_alpha(f)

    road = []  # the road's edges at each distance, None where they are not seen
    for f in fs:
      left, right = L2.lateral_at(left_edge, max(0.0, f)), L2.lateral_at(right_edge, max(0.0, f))
      road.append((left, right) if left is not None and right is not None and right - left >= 2.0 else None)
    peaks = [alpha(f) for f in fs]
    depths = [L2.scene_depth(f) for f in fs]
    widths = [1.0 + (spread - 1.0) * (f - start) / (reach - start) for f in fs]
    rows, colors = [], []
    for i in range(HEADLIGHT_ACROSS):
      frac = -1.0 + 2.0 * i / (HEADLIGHT_ACROSS - 1)
      across = 1.0 if abs(frac) <= 0.33 else 0.5 + 0.5 * math.cos(math.pi * (abs(frac) - 0.33) / 0.67)
      row, cols = [], []
      for k in range(len(fs)):
        lat = frac * widths[k]
        inside = 1.0
        if road[k] is not None:
          inside = max(0.0, min(1.0, min(lat - road[k][0], road[k][1] - lat) / HEADLIGHT_EDGE_M))
        row.append(L2.project_depth(lat, depths[k]))
        cols.append(_with_alpha(HEADLIGHT, peaks[k] * across * inside))
      rows.append(row)
      colors.append(cols)
    for i in range(HEADLIGHT_ACROSS - 1):
      self._l2_strip(rows[i], rows[i + 1], colors[i], colors[i + 1])

  def _l2_ego_ground(self, frames, lamps=(1.0, 1.0, 1.0)) -> None:
    """Where the ego picture stands on the road: a dark contact shadow under its tyres and, at night, the red its
    lit lamps throw on the road behind it (as bright as the brighter of the two)."""
    frame = frames[(0, 0)]
    w = L2.sprite_rect(frame, 0.0, L2.EGO_DEPTH)[2]
    gx, gy = L2.project_depth(0.0, L2.EGO_DEPTH)
    shadow = (0, 0, 0, 255)
    self._l2_ellipse_gradient(gx, gy - 2.0, w * 0.52, max(6.0, w * 0.07), _with_alpha(shadow, 0.8),
                              _with_alpha(shadow, 0.0), 40)
    spill = EGO_LAMP_SPILL * max(lamps[0], lamps[2])
    if self._layout2_is_dark() and spill > 0.0:
      self._l2_ellipse_gradient(gx, gy + w * 0.05, w * 0.62, w * 0.11, _with_alpha(TAIL_LIGHT, spill),
                                _with_alpha(TAIL_LIGHT, 0.0), 40)

  def _l2_lead_label(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    view = self._l2_view
    for car in view.cars:
      if not car.lead or view.lead is None:
        continue
      x, ground = L2.project_depth(car.lateral_m, car.depth)
      fade = L2.side_fade(x) * car.opacity
      if fade <= 0.0:
        return
      sprites = self._l2_sprites_now
      if sprites:
        frame = L2.nearest_frame(sprites[0].get(car.kind) or sprites[0]["car"], car.lateral_m, car.depth)
        top = L2.sprite_rect(frame, car.lateral_m, car.depth)[1] + 4.0
      else:
        top = ground - L2.car_box(car.lateral_m, car.depth, car.kind).height
      if abs(x - 960.0) < 260.0:
        top = max(top, 103.0)  # a tall truck close ahead: the label stays below the status chip (26..66)
      self._l2_text(f"{view.lead.forward_m:.1f} m", x, top - 21.0, 24.0, _with_alpha(pal.fg, fade), "semibold",
                    anchor="center")
      return

  def _l2_car_decals(self, box: L2.CarBox, pal: L2.Layout2Palette, *, ring=None, ring_alpha: float = 1.0,
                     glow: float = 0.0, opacity: float = 1.0) -> None:
    """What a car leaves on the road: soft shadow, blind-spot glow and the lead's underline."""
    w, h, gy = box.width, box.height, box.ground_y
    left = box.center_x - w * 0.5
    segments = max(12, min(40, int(w / 4.0)))

    def A(color, a=1.0):
      return _with_alpha(color, a * opacity)

    if glow > 0.0:
      self._l2_ellipse_gradient(box.center_x, gy - h * 0.2, w * 0.95, h * 0.75, A(pal.bsm, 0.55 * glow), A(pal.bsm, 0.0),
                                segments)
    shadow = (0, 0, 0, 255)
    self._l2_ellipse_gradient(box.center_x, gy + 1.0, w * 0.6 + 6.0, max(3.0, w * 0.08) + 5.0,
                              A(shadow, pal.shadow_alpha), A(shadow, 0.0), segments)
    if ring is not None:
      y = gy + max(5.0, box.scale * 0.1)
      thick = max(2.5, box.scale * 0.06)
      ring_color = rl.Color(*A(ring, 0.95 * ring_alpha))
      rl.draw_line_ex(rl.Vector2(left + w * 0.04, y), rl.Vector2(left + w * 0.96, y), thick, ring_color)
      for x in (left + w * 0.04, left + w * 0.96):
        rl.draw_circle_v(rl.Vector2(x, y), thick * 0.5, ring_color)

  def _l2_car(self, box: L2.CarBox, body, top, pal: L2.Layout2Palette, *, oncoming: bool = False,
              opacity: float = 1.0, lights=TAIL_LIGHT) -> None:
    """The flat 2D car of the design mock: only used when the 3D models cannot be loaded."""
    w, h, gy = box.width, box.height, box.ground_y
    left = box.center_x - w * 0.5

    def A(color, a=1.0):
      return _with_alpha(color, a * opacity)

    for fx in (0.07, 0.77):
      self._l2_rounded(left + w * fx, gy - h * 0.12, w * 0.16, h * 0.14, h * 0.03, fill=A(WHEEL))

    def shape(unit, top_color, bottom_color):
      points, ts, (ux, uy), tc = unit
      pts = [(left + w * fx, gy - h * fy) for fx, fy in points]
      if top_color == bottom_color:
        colors = [top_color] * len(pts)
        center_color = top_color
      else:
        colors = [_mix(top_color, bottom_color, t_) for t_ in ts]
        center_color = _mix(top_color, bottom_color, tc)
      self._l2_fan((left + w * ux, gy - h * uy), pts, center_color, colors)

    shape(CAR_BODY, A(body), A(body, pal.body_bottom_alpha))
    shape(CAR_ROOF, A(body, 0.9), A(body, 0.9))
    shape(CAR_GLASS, A(top, 0.95), A((*GLASS_BOTTOM, 255), pal.glass_bottom_alpha))
    if oncoming:
      for fx in (0.06, 0.72):
        self._l2_rounded(left + w * fx, gy - h * 0.48, w * 0.22, max(2.0, h * 0.08), h * 0.03, fill=A(HEAD_LIGHT))
    else:
      self._l2_rounded(left + w * 0.05, gy - h * 0.49, w * 0.9, max(1.2, h * 0.045), h * 0.02, fill=A(lights, 0.9))
      for fx in (0.05, 0.75):
        self._l2_rounded(left + w * fx, gy - h * 0.5, w * 0.2, max(2.0, h * 0.08), h * 0.03, fill=A(lights))

  # --- vehicle sprites (the Navdy HUD's car) ---------------------------------------------------------------------
  def _l2_vehicle_sprites(self, ego_model="traverse"):
    """({kind: frames}, {name: (body, lamp or None, lamp box in the frame)}); None when the car's cannot be loaded
    (the flat 2D car is drawn). Body and lamp are SpriteImage places in one atlas texture per kind (_l2_sprite_atlas).
    A truck, motorcycle or pedestrian that fails to load is drawn as the car. Lamp masks are cut to their lit box:
    most of a frame has no lamp (and a person none at all)."""
    sprites = self.__dict__.get("_l2_sprites")
    if sprites is not None:
      if ego_model != self.__dict__.get("_l2_ego_model"):
        self._l2_load_ego(ego_model, *sprites)
      return sprites
    if self.__dict__.get("_l2_sprites_failed"):
      return sprites
    atlases = self.__dict__.setdefault("_l2_sprite_atlases", [])
    textures, kinds = {}, {}
    for kind in L2.SPRITE_KINDS:
      try:
        frames = L2.load_sprite_meta(kind=kind)
        loaded, atlas = _l2_sprite_atlas(frames.values())
      except Exception as exc:
        if kind == "car":
          print(f"Layout 2 vehicle sprites unavailable, drawing flat cars: {exc}")
          self._close_layout2_sprites()
          self.__dict__["_l2_sprites_failed"] = True
          return None
        print(f"Layout 2 {kind} sprites unavailable, drawing it as a car: {exc}")
        continue
      atlases.append(atlas)
      textures.update(loaded)
      kinds[kind] = frames
    self._l2_load_ego(ego_model, kinds, textures)
    self.__dict__["_l2_sprites"] = (kinds, textures)
    _trim_atlas_heap()
    return self.__dict__["_l2_sprites"]

  def _l2_load_ego(self, model, kinds, textures):
    # Change only the ego texture when CarParams arrives. Never reload the traffic atlases.
    self._l2_ego_model = model
    old = kinds.pop(L2.EGO_SPRITE_KIND, None)
    if old:
      texture = textures.pop(old[(0, 0)].name)[0].texture
      self._l2_sprite_atlases.remove(texture)
      rl.unload_texture(texture)
    try:
      frames = L2.load_ego_meta(model=model)
      if not frames:
        return
      loaded, atlas = _l2_sprite_atlas(frames.values(), lamps_required=False)
    except Exception as exc:
      print(f"Layout 2 ego sprite unavailable, drawing the ego as a car: {exc}")
    else:
      self._l2_sprite_atlases.append(atlas)
      textures.update(loaded)
      kinds[L2.EGO_SPRITE_KIND] = frames

  def _close_layout2_sprites(self) -> None:
    for texture in self.__dict__.pop("_l2_sprite_atlases", None) or ():
      try:
        rl.unload_texture(texture)
      except Exception:
        pass
    self.__dict__["_l2_sprites"] = None
    self.__dict__["_l2_sprites_failed"] = False

  def _close_layout2_resources(self) -> None:
    self._close_layout2_fonts()
    self._close_layout2_sprites()
    self._close_layout2_tbt()

  def _l2_sprite(self, lateral_m: float, depth: float, paint, opacity: float, *, lamps: bool, kind: str = "car",
                 levels: tuple[float, ...] | None = None, heading_deg: float = 0.0) -> bool:
    sprites = self.__dict__.get("_l2_sprites_now")
    if not sprites or opacity <= 0.0:
      return bool(sprites)
    kinds, textures = sprites
    frames = kinds.get(kind)
    if frames is None and kind.endswith(L2.FRONT_SUFFIX):
      # no front pictures: the old way, the car seen from behind, its lamps off
      kind, lamps = kind.removesuffix(L2.FRONT_SUFFIX), False
      frames = kinds.get(kind)
    frames = frames or kinds["car"]
    turned = abs(heading_deg) > 0.05
    # Cross-fade the frames around the viewing angle: frame k is drawn over the ones before it with alpha
    # w_k / (w_1 + .. + w_k), which composes to the weighted mix where they overlap.
    layers = []
    cumulative = 0.0
    for frame, weight in L2.sprite_blend(frames, lateral_m, depth, heading_deg):
      cumulative += weight
      layers.append((frame, weight / cumulative))
    r, g, b, _ = HEAD_LIGHT if kind.endswith(L2.FRONT_SUFFIX) else TAIL_LIGHT
    for draw_lamps in (False, True):
      if draw_lamps and not lamps:
        break
      for frame, mix in layers:
        body, lamp, (lx, ly, lw, lh) = textures[frame.name]
        x, y, w, h = L2.sprite_rect(frame, lateral_m, depth)
        a = int(round(255 * opacity * mix))
        if draw_lamps:
          if lamp is None:
            continue
          sx, sy = w / frame.width, h / frame.height
          if kind != L2.EGO_SPRITE_KIND:
            tint = (r, g, b, int(round(a * 0.85)))
            if turned:
              _draw_quad(lamp.texture, (lamp.x, lamp.y, lw, lh),
                         L2.sprite_quad(frame, lateral_m, depth, heading_deg, (lx, ly, lw, lh)), tint)
              continue
            rl.draw_texture_pro(lamp.texture, rl.Rectangle(lamp.x, lamp.y, lw, lh),
                                rl.Rectangle(x + lx * sx, y + ly * sy, lw * sx, lh * sy),
                                rl.Vector2(0.0, 0.0), 0.0, rl.Color(*tint))
            continue
          if frame.name == L2.BOLT_SPRITE_NAME:
            rl.begin_blend_mode(rl.BlendMode.BLEND_ADDITIVE)
            try:
              for x0, y0, x1, y1, level, rgb in bolt_lamp_regions(levels):
                u, v = max(lx, x0), max(ly, y0)
                dw, dh = min(lx + lw, x1) - u, min(ly + lh, y1) - v
                if level > 0 and dw > 0 and dh > 0:
                  rl.draw_texture_pro(lamp.texture, rl.Rectangle(lamp.x + u - lx, lamp.y + v - ly, dw, dh),
                                      rl.Rectangle(x + u * sx, y + v * sy, dw * sx, dh * sy),
                                      rl.Vector2(0.0, 0.0), 0.0, rl.Color(*rgb, round(a * level)))
            finally:
              rl.end_blend_mode()
            continue
          # The ego picture's lamps glow: added on, bloom and all, each as bright as the car lights it (left lamp,
          # high stop lamp, right lamp across the mask)
          rl.begin_blend_mode(rl.BlendMode.BLEND_ADDITIVE)
          cuts = (0.0, EGO_LAMP_SPLIT[0] * frame.width, EGO_LAMP_SPLIT[1] * frame.width, float(frame.width))
          for i, level in enumerate(levels if levels is not None else (1.0, 1.0, 1.0)):
            u0, u1 = max(lx, cuts[i]) - lx, min(lx + lw, cuts[i + 1]) - lx
            alpha = int(round(a * 0.85 * max(0.0, min(1.0, level))))
            if u1 <= u0 or alpha <= 0:
              continue
            rl.draw_texture_pro(lamp.texture, rl.Rectangle(lamp.x + u0, lamp.y, u1 - u0, lh),
                                rl.Rectangle(x + (lx + u0) * sx, y + ly * sy, (u1 - u0) * sx, lh * sy),
                                rl.Vector2(0.0, 0.0), 0.0, rl.Color(r, g, b, alpha))
          rl.end_blend_mode()
        elif turned:
          _draw_quad(body.texture, (body.x, body.y, float(frame.width), float(frame.height)),
                     L2.sprite_quad(frame, lateral_m, depth, heading_deg), (paint[0], paint[1], paint[2], a))
        else:
          src = rl.Rectangle(body.x, body.y, float(frame.width), float(frame.height))
          rl.draw_texture_pro(body.texture, src, rl.Rectangle(x, y, w, h), rl.Vector2(0.0, 0.0), 0.0,
                              rl.Color(paint[0], paint[1], paint[2], a))
    return True

  # --- right: status row and card ----------------------------------------------------------------------------------
  def _l2_status(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    info = state.vehicle_info
    items = []
    if info is not None and info.outside_temp_c is not None:
      items.append(("thermo", f"{info.outside_temp_c:.1f}°C"))
    fuel = info.fuel_percent if info is not None else None
    if fuel is None and state.fuel_gauge is not None:
      fuel = state.fuel_gauge * 100.0
    if fuel is not None:
      items.append(("fuel", f"연료 {L2.round_half_up(fuel):d}%"))
    x = 1876.0
    cy = 44.0
    if state.center_clock_text:
      x -= self._l2_text(state.center_clock_text, x, cy, 30.0, pal.fg, "regular", anchor="right", spacing=0.5) + 22.0
    for icon, text in reversed(items):
      x -= self._l2_text(text, x, cy, 20.0, pal.fg2, "medium", anchor="right")
      x -= 6.0 + 20.0
      if icon == "thermo":
        self._l2_thermo_icon(x + 10.0, cy, pal.fg2)
      else:
        self._l2_fuel_icon(x + 10.0, cy, pal.fg2)
      x -= 22.0

  def _l2_stroke(self, points, width: float, color) -> None:
    """A polyline with round joins and caps."""
    c = rl.Color(*color)
    for a, b in zip(points, points[1:], strict=False):
      rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), width, c)
    for p in points:
      rl.draw_circle_v(rl.Vector2(*p), width * 0.5, c)

  def _l2_thermo_icon(self, cx: float, cy: float, color) -> None:
    # outlined stem with a filled bulb (the mock's 18x20 thermometer)
    w, top, bulb_y, r = 1.6, cy - 9.0, cy + 4.6, 4.2
    self._l2_stroke([(cx - 2.0, bulb_y - 2.6), (cx - 2.0, top + 2.0)], w, color)
    self._l2_stroke([(cx + 2.0, bulb_y - 2.6), (cx + 2.0, top + 2.0)], w, color)
    rl.draw_ring(rl.Vector2(cx, top + 2.0), 2.0 - w * 0.5, 2.0 + w * 0.5, 180.0, 360.0, 16, rl.Color(*color))
    rl.draw_ring(rl.Vector2(cx, bulb_y), r - w, r, -55.0, 235.0, 24, rl.Color(*color))
    rl.draw_circle_v(rl.Vector2(cx, bulb_y), 2.1, rl.Color(*color))
    self._l2_rect(cx - 0.8, top + 4.5, 1.6, bulb_y - top - 5.0, color)

  def _l2_fuel_icon(self, cx: float, cy: float, color) -> None:
    # pump body with a window and a hose to the nozzle (the mock's 20x20 fuel icon)
    w = 1.6
    x0, x1, y0, y1 = cx - 8.0, cx + 2.0, cy - 8.0, cy + 8.0
    self._l2_stroke([(x0, y1), (x0, y0 + 1.5), (x0 + 1.5, y0), (x1 - 1.5, y0), (x1, y0 + 1.5), (x1, y1)], w, color)
    self._l2_stroke([(x0 - 1.5, y1), (x1 + 1.5, y1)], w, color)
    self._l2_rounded(x0 + 2.2, y0 + 2.4, x1 - x0 - 4.4, 4.2, 1.0, fill=color)
    self._l2_stroke([(x1, cy - 3.0), (cx + 4.5, cy - 3.0), (cx + 5.5, cy - 2.0), (cx + 5.5, cy + 4.0),
                     (cx + 7.0, cy + 5.5), (cx + 8.5, cy + 4.0), (cx + 8.5, cy - 4.5), (cx + 6.0, cy - 7.0)], w, color)

  def _l2_card(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    """The right column: the car's card; while navigating, a small turn card (as the Navdy HUD kept the turn apart)
    over the arrival / remaining card."""
    covered = self._window_there("right")
    if covered >= 1.0:
      return
    if covered > 0.0:                        # its edge looks out behind the window: it goes as that comes
      pal = replace(pal, **{name: (*color[:3], round(color[3] * (1.0 - covered))) for name, color in (("card", pal.card), ("card_line", pal.card_line))})
    x0, y0, w, h = 1432.0, 84.0, 448.0, 352.0
    if not L2.guidance_visible(state.route_guidance):
      self._l2_card_frame(x0, y0, w, h, pal)
      self._l2_vehicle_card(state, pal, x0, y0, w, h)
      return
    # the Carrot Navi map in the card: left out for now (L2_MAP_CARD); display mode 3 became layout 3 (2026-12-11)
    map_frame = self._l2_map_frame(state) if L2_MAP_CARD else None
    if map_frame is not None:
      self._l2_card_frame(x0, y0, w, h, pal)
      self._l2_map_card(state, pal, x0, y0, w, h, map_frame)
      return
    after = L2.next_turn(state.route_guidance)
    if after is None:
      self._l2_card_frame(x0, y0, w, L2_TBT_CARD_H, pal, 26.0)
    else:
      self._l2_joined_frame(x0, y0, w, L2_TBT_CARD_H, L2_TBT_TAB_W, L2_TBT_TAB_H, pal, 26.0)
      self._l2_next_turn(after, x0, y0 + L2_TBT_CARD_H, L2_TBT_TAB_W, L2_TBT_TAB_H, pal)
    self._l2_tbt_card(state, pal, x0, y0, w, L2_TBT_CARD_H)
    # the car's readings in the middle; arrival, distance and time small at the very bottom (level with the road
    # info pill's), over the route's traffic bar
    y1 = y0 + L2_TBT_CARD_H + L2_TBT_TAB_H + L2_CARD_GAP
    strip_y = L2_ROUTE_CARD_BOTTOM - L2_ROUTE_CARD_H
    self._l2_card_frame(x0, y1, w, strip_y - L2_CARD_GAP - y1, pal, 24.0)
    self._l2_navi_car_card(state, pal, x0, y1, w, strip_y - L2_CARD_GAP - y1)
    self._l2_card_frame(x0, strip_y, w, L2_ROUTE_CARD_H, pal, 22.0)
    self._l2_route_strip(state, pal, x0, strip_y, w, L2_ROUTE_CARD_H)

  def _l2_card_frame(self, x0, y0, w, h, pal: L2.Layout2Palette, radius: float = 30.0) -> None:
    if not self._layout2_is_dark():
      for grow, alpha in ((18.0, 3), (10.0, 4), (4.0, 5)):
        self._l2_rounded(x0 - grow, y0 + 10.0 - grow * 0.4, w + grow * 2, h + grow * 0.8, radius + grow,
                         fill=(20, 30, 45, alpha))
    self._l2_rounded(x0, y0, w, h, radius, fill=pal.card, line=pal.card_line)

  def _l2_joined_frame(self, x0, y0, w, h, tab_w, tab_h, pal: L2.Layout2Palette, radius: float) -> None:
    """The turn card with the turn-after tab joined under its left end, as TMAP and the Navdy HUD join their two turn
    panels: one card in the shape of an L, the inside corner rounded. Filled as one fan, so the see-through fill never
    overlaps itself."""
    tab_r, fillet = min(radius * 0.6, tab_h / 2), 14.0
    if not self._layout2_is_dark():   # the card's soft shadow; the tab sits on it
      for grow, alpha in ((18.0, 3), (10.0, 4), (4.0, 5)):
        self._l2_rounded(x0 - grow, y0 + 10.0 - grow * 0.4, w + grow * 2, h + grow * 0.8, radius + grow,
                         fill=(20, 30, 45, alpha))
    outline = (_arc(x0 + radius, y0 + radius, radius, 180.0, 270.0)
               + _arc(x0 + w - radius, y0 + radius, radius, 270.0, 360.0)
               + _arc(x0 + w - radius, y0 + h - radius, radius, 0.0, 90.0)
               + _arc(x0 + tab_w + fillet, y0 + h + fillet, fillet, 270.0, 180.0)
               + _arc(x0 + tab_w - tab_r, y0 + h + tab_h - tab_r, tab_r, 0.0, 90.0)
               + _arc(x0 + tab_r, y0 + h + tab_h - tab_r, tab_r, 90.0, 180.0))
    # every point of the L is in sight of its inside corner, so one fan from just inside it covers it exactly
    self._l2_fan((x0 + tab_w - 2.0, y0 + h - 2.0), outline, pal.card, [pal.card] * len(outline))
    line = rl.Color(*pal.card_line)
    for a, b in zip(outline, outline[1:] + outline[:1], strict=True):
      rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 1.0, line)

  @staticmethod
  def _l2_map_frame(state: ClusterUiState):
    """The Carrot Navi map picture (CarrotNavi app, or TMAP Bridge relaying Naver / TMAP) while it is live."""
    dashboard = state.navi_dashboard
    if dashboard is None or dashboard.map_stream_stalled:
      return None
    for frame in dashboard.media:
      if frame.key == "render:map_main" and frame.present:
        return frame
    return None

  def _l2_map_card(self, state: ClusterUiState, pal: L2.Layout2Palette, x0, y0, w, h, frame) -> None:
    """The map filling the card, the next turn on a band of the card colour above it and the trip remainder below
    (the carrot web pretty mode draws the same card). The map covers the part between the two, cropped low: the
    navigation app draws our position near the bottom of its picture."""
    g = state.route_guidance
    box = min(84.0, h * 0.24)
    head_bottom = 16.0 + box + 10.0
    fade = h * 0.14
    value = max(16.0, min(26.0, h * 0.075))
    stats_top = y0 + h - value - 34.0 - 12.0
    map_top = y0 + head_bottom * 0.7
    rect = rl.Rectangle(x0, map_top, w, stats_top - map_top)
    sx, sy = self._l2_design_scale()
    rl.begin_scissor_mode(int(round(x0 * sx)), int(round(map_top * sy)), int(round(w * sx)), int(round(rect.height * sy)))
    try:
      self._draw_navi_media(frame, rect, cover=True, align_x=0.5, align_y=0.85)
    finally:
      rl.end_scissor_mode()

    def band(color, alpha):
      return (color[0], color[1], color[2], int(round(255 * alpha)))

    # the turn: solid behind the text, fading into the map
    top_end = y0 + head_bottom + fade
    self._l2_polygon_vertical_gradient([(x0, map_top), (x0 + w, map_top), (x0 + w, y0 + head_bottom), (x0, y0 + head_bottom)],
                                       band(pal.bg0, 0.94), band(pal.bg0, 0.86))
    self._l2_polygon_vertical_gradient([(x0, y0 + head_bottom), (x0 + w, y0 + head_bottom), (x0 + w, top_end), (x0, top_end)],
                                       band(pal.bg0, 0.86), band(pal.bg0, 0.0))
    cx0, cy0 = x0 + 18.0, y0 + 16.0
    self._l2_turn_icon(g, cx0 + box / 2, cy0 + box / 2, box, pal)
    distance, unit = L2.format_turn_distance(g.turn_distance_m, self.is_metric)
    tx = cx0 + box + 18.0
    vw = self._l2_text(distance, tx, cy0 + box * 0.3, box * 0.56, pal.fg, "semibold", spacing=-1.0)
    self._l2_text(unit, tx + vw + 4.0, cy0 + box * 0.3 + box * 0.56 * 0.18, box * 0.56 * 0.45, pal.fg2, "medium")
    road = " · ".join(part for part in L2.turn_road_and_label(g) if part)
    road_size = max(13.0, box * 0.22)
    self._l2_text(self._l2_ellipsize(road, road_size, "medium", x0 + w - 18.0 - tx), tx, cy0 + box * 0.84, road_size, pal.fg2, "medium")

    # the remainder: fading in from the map, solid behind the numbers
    bottom_start = stats_top - fade
    self._l2_polygon_vertical_gradient([(x0, bottom_start), (x0 + w, bottom_start), (x0 + w, stats_top), (x0, stats_top)],
                                       band(pal.bg0, 0.0), band(pal.bg0, 0.86))
    self._l2_polygon_vertical_gradient([(x0, stats_top), (x0 + w, stats_top), (x0 + w, y0 + h - 30.0), (x0, y0 + h - 30.0)],
                                       band(pal.bg0, 0.86), band(pal.bg0, 0.94))
    remaining = L2.remaining_minutes_text(g.goal_time_s)
    minutes = remaining[:-1] if remaining.endswith("분") and "시간" not in remaining else remaining
    cells = [("도착", L2.arrival_text(g.goal_time_s) if g.goal_time_s > 0 else "--", ""),
             ("남은 거리", L2.format_goal_distance(g.goal_distance_m, self.is_metric).split(" ")[0] if g.goal_distance_m > 0 else "--",
              "km" if self.is_metric else "mi"),
             ("남은 시간", minutes if g.goal_time_s > 0 else "--", "분" if remaining.endswith("분") and "시간" not in remaining else "")]
    self._l2_stat_row(cells, x0 + 18.0, y0 + h - value - 34.0, w - 36.0, pal, value)
    # the card's own edge over the map
    self._l2_rounded(x0, y0, w, h, 30.0, line=pal.card_line)

  def _l2_bar(self, x, y, w, h, fraction, track, fill) -> None:
    self._l2_rounded(x, y, w, h, h * 0.5, fill=track)
    if fraction is not None and fraction > 0.0:
      self._l2_rounded(x, y, max(h, w * min(1.0, fraction)), h, h * 0.5, fill=fill)

  def _l2_stat_row(self, cells, x, y, w, pal, value_size: float, columns: int = 3) -> None:
    """Label over value + unit, in equal columns."""
    col_w = w / columns
    for i, cell in enumerate(cells[:columns]):
      label, value, unit = cell[:3]
      cx = x + i * col_w
      self._l2_text(label, cx, y, 15.0, pal.fg2, "regular")
      vw = self._l2_text(value, cx, y + value_size * 0.5 + 17.0, value_size, pal.fg, "semibold", spacing=-0.5)
      if unit:
        self._l2_text(unit, cx + vw + 3.0, y + value_size * 0.5 + 17.0 + value_size * 0.18, 15.0, pal.fg2, "medium")

  def _l2_tbt_card(self, state: ClusterUiState, pal: L2.Layout2Palette, x0, y0, w, h) -> None:
    """The coming turn: its icon bare on the card (as TMAP and the Navdy show it), the distance, the road and how far
    along to the turn."""
    g = state.route_guidance
    side = h - 24.0
    self._l2_turn_icon(g, x0 + 14.0 + side / 2, y0 + h / 2, side, pal)
    value, unit = L2.format_turn_distance(g.turn_distance_m, self.is_metric)
    tx, cy0 = x0 + 14.0 + side + 14.0, y0 + 18.0
    vw = self._l2_text(value, tx, cy0 + 20.0, 50.0, pal.fg, "semibold", spacing=-1.0)
    self._l2_text(unit, tx + vw + 4.0, cy0 + 28.0, 22.0, pal.fg2, "medium")
    road = " · ".join(part for part in L2.turn_road_and_label(g) if part)
    self._l2_text(self._l2_ellipsize(road, 21.0, "medium", x0 + w - 22.0 - tx), tx, cy0 + 60.0, 21.0, pal.fg2, "medium")
    self._l2_bar(tx, cy0 + 79.0, x0 + w - 22.0 - tx, 5.0, self._l2_view.turn_progress, pal.line, pal.accent)

  def _l2_navi_car_card(self, state: ClusterUiState, pal: L2.Layout2Palette, x0, y0, w, h) -> None:
    """While navigating: the car's own readings (ClusterHudVehicleSlot1..4) when it reports any or the driver picked
    cells, otherwise the limit here and where the guidance comes from."""
    cx0, inner = x0 + 30.0, w - 60.0
    title, rows = L2.vehicle_card_cells(state.vehicle_info, state.trip_report, self.vehicle_slots, self.is_metric)
    picked = L2.normalize_vehicle_slots(self.vehicle_slots) != L2.VEHICLE_SLOTS_AUTO
    if rows and (title == "차량" or picked):
      columns = 4 if len(rows) >= 4 else 3
      top = y0 + (h - 58.0) / 2 + 2.0
      self._l2_stat_row(rows, cx0, top, inner, pal, 24.0, columns)
      col_w = inner / columns
      for i, (_label, _value, _unit, gauge) in enumerate(rows[:columns]):
        if gauge is not None:
          self._l2_bar(cx0 + i * col_w, top + 54.0, col_w - 22.0, 4.0, gauge, pal.line, pal.fg2)
      return
    fy = y0 + h / 2
    limit = state.speed_limit_kph
    if limit is not None and limit > 0:
      self._l2_limit_sign(cx0 + 17.0, fy, 17.0, 4.0, str(L2.display_speed(limit, self.is_metric)), 13.0, pal.red)
      self._l2_text("현재 제한속도", cx0 + 34.0 + 10.0, fy, 19.0, pal.fg2, "regular")
    source = L2.SOURCE_LABELS.get(state.route_guidance.source)
    if source:
      self._l2_text(source, x0 + w - 30.0, fy, 17.0, pal.fg2, "regular", anchor="right")

  def _l2_route_strip(self, state: ClusterUiState, pal: L2.Layout2Palette, x0, y0, w, h) -> None:
    """"도착 5:47 (30분)" and the remaining distance, small, together in the middle with a thin rule between; under
    them the route's traffic bar (the Navdy HUD's bar) when the navigation sends one."""
    sizes = {"label": (15.0, "medium", pal.fg2), "value": (20.0, "semibold", pal.fg), "unit": (15.0, "medium", pal.fg2)}
    gaps = {("label", "value"): 6.0, ("value", "unit"): 3.0}
    bar = L2.traffic_bar(state.route_guidance)
    cy = y0 + 23.0 if bar is not None else y0 + h / 2
    if bar is not None:
      self._l2_traffic_bar(bar, x0 + 24.0, y0 + h - 20.0, w - 48.0, 6.0, pal)
    parts = []
    for run in L2.route_strip_parts(state.route_guidance, self.is_metric):
      widths = [self._l2_measure(text, sizes[kind][0], sizes[kind][1]) for text, kind in run]
      steps = [gaps.get((a[1], b[1]), 4.0) for a, b in zip(run, run[1:], strict=False)] + [0.0]
      parts.append((run, widths, steps, sum(widths) + sum(steps)))
    between = 36.0
    x = x0 + (w - sum(p[3] for p in parts) - between * (len(parts) - 1)) / 2
    for i, (run, widths, steps, _total) in enumerate(parts):
      if i:
        self._l2_rect(x - between / 2, cy - 9.0, 1.0, 18.0, pal.card_line)
      for (text, kind), tw, step in zip(run, widths, steps, strict=True):
        size, weight, color = sizes[kind]
        # small type sits on the value's baseline
        self._l2_text(text, x, cy + (2.0 if kind != "value" else 0.0), size, color, weight)
        x += tw + step
      x += between

  def _l2_traffic_bar(self, bar, x, y, w, h, pal: L2.Layout2Palette, alpha: float = 1.0, ring=None) -> None:
    """The route's traffic sections along a thin bar (free green, slow orange, jammed red, not known grey), what is
    behind the car faded, and the car as a dot where it is (the Navdy HUD's traffic bar). ring: the colour around the dot (the
    background behind the bar)."""
    passed, sections = bar
    colours = {k: _with_alpha(c, alpha) for k, c in
               (("G", pal.traffic_free), ("O", pal.traffic_slow), ("R", pal.traffic_jam), ("U", pal.traffic_unknown))}
    r, cy = h / 2, y + h / 2
    car_x = x + passed * w
    self._l2_pill(x, y, w, h, fill=_with_alpha(pal.line, alpha))   # stretches the bar does not cover

    def piece(a, b, colour):
      a, b = max(a, x), min(b, x + w)
      if b - a <= 0.0:
        return
      left, right = max(a, x + r), min(b, x + w - r)
      if right > left:
        self._l2_rect(left, y, right - left, h, colour)
      if a <= x + r:
        rl.draw_circle_sector(rl.Vector2(x + r, cy), r, 90.0, 270.0, 12, rl.Color(*colour))
      if b >= x + w - r:
        rl.draw_circle_sector(rl.Vector2(x + w - r, cy), r, -90.0, 90.0, 12, rl.Color(*colour))

    for start, end, status in sections:
      a, b, colour = x + start * w, x + end * w, colours[status]
      piece(a, min(b, car_x), _with_alpha(colour, 0.3))
      piece(max(a, car_x), b, colour)
    rl.draw_circle_v(rl.Vector2(car_x, cy), h * 0.5 + 3.5, rl.Color(*(ring or pal.bg0)[:3], int(round(255 * alpha))))
    rl.draw_circle_v(rl.Vector2(car_x, cy), h * 0.5 + 1.5, rl.Color(*_with_alpha(pal.fg, alpha)))

  def _l2_vehicle_card(self, state: ClusterUiState, pal: L2.Layout2Palette, x0, y0, w, h) -> None:
    cx0, cy0, inner = x0 + 30.0, y0 + 28.0, w - 60.0
    trip = state.trip_report
    self._l2_text("이번 주행", cx0, cy0 + 11.0, 18.0, pal.fg2, "semibold", spacing=0.5)
    self._l2_stat_row(L2.trip_headline(trip, self.is_metric), cx0, cy0 + 46.0, inner, pal, 34.0)
    ratio = L2.trip_auto_ratio(trip)
    ry = cy0 + 128.0
    self._l2_text("자동 주행", cx0, ry, 15.0, pal.fg2, "regular")
    self._l2_text("--" if ratio is None else f"{L2.round_half_up(ratio)}%", x0 + w - 30.0, ry, 17.0, pal.fg, "semibold",
                  anchor="right")
    self._l2_bar(cx0, ry + 16.0, inner, 6.0, None if ratio is None else ratio / 100.0, pal.line, pal.accent)
    # ClusterHudVehicleSlot1..4; all Auto shows what the car reports (fuel, oil life, battery; Malibu: battery,
    # coolant, intake, generator), or this drive's extremes when it reports nothing. Four cells get four columns.
    title, rows = L2.vehicle_card_cells(state.vehicle_info, trip, self.vehicle_slots, self.is_metric)
    columns = 4 if len(rows) >= 4 else 3
    div_y = ry + 44.0
    self._l2_rect(cx0, div_y, inner, 1.0, pal.card_line)
    self._l2_text(title, cx0, div_y + 22.0, 15.0, pal.fg3, "semibold")
    self._l2_stat_row(rows, cx0, div_y + 50.0, inner, pal, 26.0, columns)
    col_w = inner / columns
    for i, (_label, _value, _unit, gauge) in enumerate(rows[:columns]):
      if gauge is not None:
        self._l2_bar(cx0 + i * col_w, div_y + 108.0, col_w - 22.0, 4.0, gauge, pal.line, pal.fg2)

  # --- alert banner: a card under the status chip, in the layout's own type and colours -----------------------------
  def _l2_alert(self, state: ClusterUiState, pal: L2.Layout2Palette) -> None:
    view = self._l2_view
    alert, a = view.alert, view.alert_opacity
    if alert is None or a <= 0.0:
      return
    title, detail = self._cluster_alert_text(alert)
    if not title and detail:
      title, detail = detail, ""
    status = int(getattr(alert, "status", 0) or 0)
    tone = pal.red if status >= 2 else (pal.warn if status == 1 else pal.accent)
    big = int(getattr(alert, "size", 1) or 1) >= 2
    title_size, detail_size = (28.0, 19.0) if big else (24.0, 18.0)
    max_text = L2.ALERT_MAX_TEXT_W
    while title_size > 20.0 and self._l2_measure(title, title_size, "semibold") > max_text:
      title_size -= 1.0
    title = self._l2_ellipsize(title, title_size, "semibold", max_text)
    detail = self._l2_ellipsize(detail, detail_size, "regular", max_text) if detail else ""
    text_w = max(self._l2_measure(title, title_size, "semibold"), self._l2_measure(detail, detail_size, "regular"))
    icon = 38.0 if big else 32.0
    w = max(L2.ALERT_MIN_W, 22.0 + icon + 16.0 + text_w + 28.0)
    h = (84.0 if big else 76.0) if detail else (62.0 if big else 56.0)
    x0 = 960.0 - w * 0.5
    y0 = L2.ALERT_TOP_Y - 10.0 * (1.0 - a)  # settles down into place as it fades in
    if status >= 2:
      self._l2_ellipse_gradient(960.0, y0 + h * 0.5, w * 0.62, h * 1.1, _with_alpha(tone, 0.28 * a), _with_alpha(tone, 0.0), 48)
    self._l2_rounded(x0, y0, w, h, 22.0, fill=_with_alpha(pal.alert_bg, a))
    self._l2_rounded(x0, y0, w, h, 22.0, line=_with_alpha(tone, (0.75 if status >= 1 else 0.45) * a),
                     line_width=2.0 if status >= 2 else 1.5)
    cx, cy = x0 + 22.0 + icon * 0.5, y0 + h * 0.5
    rl.draw_circle_v(rl.Vector2(cx, cy), icon * 0.5, rl.Color(*_with_alpha(tone, a)))
    self._l2_text("!" if status >= 1 else "i", cx, cy, icon * 0.66, _with_alpha(pal.alert_icon_text, a), "bold", anchor="center")
    tx = x0 + 22.0 + icon + 16.0
    if detail:
      self._l2_text(title, tx, cy - h * 0.18, title_size, _with_alpha(pal.fg, a), "semibold")
      self._l2_text(detail, tx, cy + h * 0.22, detail_size, _with_alpha(pal.fg2, a), "regular")
    else:
      self._l2_text(title, tx, cy, title_size, _with_alpha(pal.fg, a), "semibold")

  def _l2_ellipsize(self, text: str, size: float, weight: str, max_width: float) -> str:
    if self._l2_measure(text, size, weight) <= max_width:
      return text
    low, high = 0, len(text)
    while low < high:
      mid = (low + high + 1) // 2
      if self._l2_measure(text[:mid] + "…", size, weight) <= max_width:
        low = mid
      else:
        high = mid - 1
    return text[:low] + "…"

  # --- maneuver icons -----------------------------------------------------------------------------------------------
  def _l2_tbt_texture(self, theme: str, code: int, small: bool = False):
    """A turn icon's texture (assets/tbt/<theme>/<code>.png, the turn-after ones in assets/tbt_next), loaded once;
    None when it cannot be (the drawn arrow stands in)."""
    cache = self.__dict__.setdefault("_l2_tbt_textures", {})
    key = (theme, code, small)
    if key not in cache:
      path = (L2.TBT_NEXT_DIR if small else L2.TBT_DIR) / theme / f"{code}.png"
      try:
        cache[key] = _l2_sprite_texture(rl.load_texture(str(path)), path.name) if path.is_file() else None
      except Exception as exc:
        print(f"Layout 2 turn icon {theme}/{code} unavailable: {exc}")
        cache[key] = None
    return cache[key]

  def _close_layout2_tbt(self) -> None:
    for texture in (self.__dict__.get("_l2_tbt_textures") or {}).values():
      if texture is not None:
        try:
          rl.unload_texture(texture)
        except Exception:
          pass
    self.__dict__["_l2_tbt_textures"] = {}

  def _l2_tbt(self, code: int, cx: float, cy: float, side: float, pal: L2.Layout2Palette, small: bool = False,
              alpha: float = 1.0) -> bool:
    """TMAP code's icon, `side` square centred on (cx, cy), bare on the card; False when it cannot be loaded. The
    icons carry their own colours, made for each theme: the way to take in its text colour. Small: the turn-after
    set."""
    theme = "dark" if sum(pal.bg0[:3]) < sum(pal.fg[:3]) else "light"
    texture = self._l2_tbt_texture(theme, code, small)
    if texture is None:
      return False
    rl.draw_texture_pro(texture, rl.Rectangle(0.0, 0.0, float(texture.width), float(texture.height)),
                        rl.Rectangle(cx - side / 2, cy - side / 2, side, side), rl.Vector2(0.0, 0.0), 0.0,
                        rl.Color(255, 255, 255, max(0, min(255, int(round(255 * alpha))))))
    return True

  def _l2_turn_icon(self, guidance, cx: float, cy: float, side: float, pal: L2.Layout2Palette,
                    alpha: float = 1.0) -> None:
    """The coming maneuver; the drawn arrows when its icon cannot be loaded."""
    if not self._l2_tbt(L2.tbt_icon(guidance.turn_type, guidance.turn_info), cx, cy, side, pal, alpha=alpha):
      fg = (*pal.fg[:3], max(0, min(255, int(round(pal.fg[3] * alpha)))))
      self._l2_turn_arrow(L2.turn_icon(guidance.turn_info), cx, cy, 0.74 * side / 98.0, fg)

  def _l2_next_turn(self, after: tuple[int, int], x: float, y: float, w: float, h: float,
                    pal: L2.Layout2Palette) -> None:
    """The turn after the coming one in its tab: TMAP's small icon and how far after the coming one."""
    code, gap = after
    side, cy = h * 0.72, y + h / 2
    ix = x + 18.0 + side / 2
    if not self._l2_tbt(code, ix, cy, side, pal, small=True):
      self._l2_turn_arrow(L2.turn_icon(L2.TBT_COARSE.get(code, 0)), ix, cy, 0.74 * side / 98.0, pal.fg)
    value, unit = L2.format_turn_distance(gap, self.is_metric)
    tx = x + 18.0 + side + 12.0
    vw = self._l2_text(value, tx, cy, 34.0, pal.fg, "semibold", spacing=-0.5)
    self._l2_text(unit, tx + vw + 4.0, cy + 5.0, 20.0, pal.fg2, "medium")
  def _l2_turn_arrow(self, kind: str, cx: float, cy: float, scale: float, color) -> None:
    def T(p):
      x, y = p
      if kind == "left":
        x = 100.0 - x
      return cx + (x - 50.0) * scale, cy + (y - 50.0) * scale

    if kind in ("left", "right"):
      outer = [(34.0, 94.0), (34.0, 50.0)] + _cubic((34.0, 50.0), (34.0, 35.0), (44.0, 26.0), (59.0, 26.0), 10) + [(68.0, 26.0)]
      inner = [(51.0, 94.0), (51.0, 52.0)] + _cubic((51.0, 52.0), (51.0, 47.0), (54.0, 44.0), (59.0, 44.0), 10) + [(68.0, 44.0)]
      self._l2_strip([T(p) for p in outer], [T(p) for p in inner], [color] * len(outer), [color] * len(inner))
      self._l2_begin(1)
      self._l2_tri(T((68.0, 10.0)), T((94.0, 36.0)), T((68.0, 62.0)), color, color, color)
      rl.rl_end()
    elif kind == "uturn":
      arc_o = [(74.0 - 24.0 + 24.0 * math.cos(math.pi * i / 16), 42.0 - 24.0 * math.sin(math.pi * i / 16)) for i in range(17)]
      arc_i = [(74.0 - 24.0 + 8.0 * math.cos(math.pi * i / 16), 42.0 - 8.0 * math.sin(math.pi * i / 16)) for i in range(17)]
      outer = [(74.0, 94.0)] + arc_o + [(26.0, 60.0)]
      inner = [(58.0, 94.0)] + arc_i + [(42.0, 60.0)]
      self._l2_strip([T(p) for p in outer], [T(p) for p in inner], [color] * len(outer), [color] * len(inner))
      self._l2_begin(1)
      self._l2_tri(T((14.0, 58.0)), T((54.0, 58.0)), T((34.0, 86.0)), color, color, color)
      rl.rl_end()
    else:
      self._l2_strip([T((42.0, 94.0)), T((42.0, 40.0))], [T((58.0, 94.0)), T((58.0, 40.0))], [color] * 2, [color] * 2)
      self._l2_begin(1)
      self._l2_tri(T((22.0, 44.0)), T((50.0, 8.0)), T((78.0, 44.0)), color, color, color)
      rl.rl_end()


L2_DESIGN_WIDTH = 1920.0
L2_DESIGN_HEIGHT = 480.0
L2_MAP_CARD = False       # the Carrot Navi map in the card: left out for now (2026-12-09)
L2_TBT_CARD_H = 120.0     # the turn card over the route card while navigating
L2_TBT_TAB_W = 212.0      # the turn-after tab joined under its left end (kept clear when there is none);
L2_TBT_TAB_H = 56.0       # about half the turn card, as TMAP's second panel is half its first
L2_CARD_GAP = 12.0
L2_ROAD_PILL_MAX_TEXT_W = 560.0   # the bottom-centre road pill's text, at most (longer names are cut with …)
L2_ROUTE_CARD_H = 64.0    # the small arrival / distance / time card at the bottom while navigating, with the traffic
L2_ROUTE_CARD_BOTTOM = 468.0   # bar; its bottom level with the road info pill's


def _a(rgb: int, alpha: float = 1.0):
  return L2._a(rgb, alpha)


def _l2_sprite_texture(texture, name: str):
  """A loaded sprite texture with mipmaps and trilinear filtering (bilinear where mipmaps fail)."""
  if texture.id <= 0:
    raise RuntimeError(f"{name} did not load")
  try:
    rl.gen_texture_mipmaps(rl.ffi.addressof(texture))
    rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_TRILINEAR)
  except Exception:
    rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
  return texture


class SpriteImage(NamedTuple):
  """Where a picture starts in its kind's atlas texture."""
  texture: object
  x: float
  y: float


def sprite_atlas_layout(sizes, align: int = SPRITE_ATLAS_ALIGN, max_side: int = SPRITE_ATLAS_MAX_SIDE):
  """(width, height, [(x, y)] in the order of sizes) packing pictures of these (width, height) on shelves, tallest
  first. Every picture starts on a multiple of align with at least align clear to its right and below: the box filter
  of mip level k averages 2^k x 2^k aligned blocks, so levels up to log2(align) never mix a neighbour in, and the
  bilinear taps at a picture's edge stay in its own clear margin. The narrowest area within max_side wins."""
  native = cluster_rust.pack_atlas(sizes, align, max_side)
  if native is not None:
    return native

  def up(v) -> int:
    return -(-int(math.ceil(v)) // align) * align
  cells = [(up(w) + align, up(h) + align) for w, h in sizes]
  order = sorted(range(len(cells)), key=lambda i: (-cells[i][1], -cells[i][0]))
  best = None
  for width in range(max(cw for cw, _ in cells), max_side + 1, align):
    x = y = shelf = 0
    places = [(0, 0)] * len(cells)
    for i in order:
      cw, ch = cells[i]
      if x + cw > width:
        y, x, shelf = y + shelf, 0, 0
      places[i] = (x, y)
      x, shelf = x + cw, max(shelf, ch)
    height = y + shelf
    if height <= max_side and (best is None or width * height < best[0] * best[1]):
      best = (width, height, places)
  if best is None:
    raise RuntimeError(f"{len(sizes)} pictures do not fit a {max_side} px atlas")
  return best


def _l2_rgba_image(path: Path):
  image = rl.load_image(str(path))
  if image.width <= 0 or image.height <= 0 or image.data == rl.ffi.NULL:
    raise RuntimeError(f"{path.name} did not load")
  if image.format != rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8:
    rl.image_format(rl.ffi.addressof(image), rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)
  return image


def _l2_pixels(image) -> np.ndarray:
  return np.frombuffer(rl.ffi.buffer(image.data, image.width * image.height * 4), np.uint8).reshape(
    image.height, image.width, 4)


def _atlas_copy(atlas, pixels, x, y):
  """Store grey and alpha losslessly. Promote the whole atlas if any pixel carries colour."""
  h, w = pixels.shape[:2]
  if atlas.shape[2] == 2:
    grey = pixels[:, :, 0]
    if np.array_equal(grey, pixels[:, :, 1]) and np.array_equal(grey, pixels[:, :, 2]):
      atlas[y:y+h, x:x+w] = pixels[:, :, ::3]
      return atlas
    rgba = np.empty((*atlas.shape[:2], 4), dtype=np.uint8)
    rgba[:, :, :3] = atlas[:, :, :1]
    rgba[:, :, 3] = atlas[:, :, 1]
    atlas = rgba
  atlas[y:y+h, x:x+w] = pixels
  return atlas


def bolt_lamp_regions(levels):
  """Non-overlapping regions in the 324 x 316 Bolt mask, before the atlas removes transparent margins."""
  left, stop, right, tail, reverse = levels or (0.,) * 5
  red = TAIL_LIGHT[:3]
  return ((0, 0, 324, 119, stop, red), (0, 119, 324, 206, tail, red),
          (0, 206, 162, 270, left, red), (162, 206, 324, 270, right, red),
          (0, 270, 324, 316, reverse, (218, 236, 255)))


def _upload_atlas(pixels):
  height, width, channels = pixels.shape
  fmt = (rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_GRAY_ALPHA if channels == 2 else
         rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)
  # NumPy owns this buffer. Raylib copies it synchronously into the texture.
  data = rl.ffi.from_buffer(pixels)
  image = rl.Image(rl.ffi.cast("void *", data), width, height, 1, fmt)
  return rl.load_texture_from_image(image)


def _l2_sprite_atlas(frames, *, lamps_required: bool = True):
  """({name: (body, lamp or None, (x, y, w, h) of the lit box in the frame)}, texture): the named frames and their
  lamp masks (cut to their lit pixels) in one mipmapped texture, laid out by sprite_atlas_layout and copied in byte
  for byte (the colour under transparent pixels too, which bilinear filtering at a silhouette's edge reads).
  Each vehicle kind shares one mipmapped texture."""
  # Body dimensions are already known. Decode only one body at a time while
  # filling the atlas, instead of retaining a second complete set of pixels.
  names = []
  images, boxes, sizes = {}, {}, {}
  try:
    for frame in frames:
      name = frame.name
      names.append(name)
      sizes[(name, False)] = (frame.width, frame.height)
      boxes[name] = (0.0, 0.0, 0.0, 0.0)
      try:
        lamp = _l2_rgba_image(L2.SPRITE_DIR / f"{name}_lamp.png")
      except Exception as exc:
        if lamps_required:
          raise
        print(f"Layout 2 {name} lamps unavailable, drawing it without them: {exc}")
        continue
      images[(name, True)] = lamp
      box = rl.get_image_alpha_border(lamp, 0.0)
      if box.width < 1.0 or box.height < 1.0:
        rl.unload_image(images.pop((name, True)))
        continue
      rl.image_crop(rl.ffi.addressof(lamp), box)
      boxes[name] = (float(box.x), float(box.y), float(box.width), float(box.height))
      sizes[(name, True)] = (lamp.width, lamp.height)
    keys = list(sizes)
    width, height, places = sprite_atlas_layout(list(sizes.values()))
    pixels = np.zeros((height, width, 4 if names[0] in (L2.EGO_SPRITE_NAME, L2.BOLT_SPRITE_NAME) else 2), dtype=np.uint8)
    for key, (x, y) in zip(keys, places, strict=True):
      name, is_lamp = key
      image = images.pop(key) if is_lamp else _l2_rgba_image(L2.SPRITE_DIR / f"{name}.png")
      try:
        if (image.width, image.height) != sizes[key]:
          raise RuntimeError(f"{name} dimensions disagree with sprite metadata")
        pixels = _atlas_copy(pixels, _l2_pixels(image), x, y)
      finally:
        rl.unload_image(image)
    texture = _upload_atlas(pixels)
  finally:
    for image in images.values():
      rl.unload_image(image)
  texture = _l2_sprite_texture(texture, f"{names[0]} atlas")
  where = {key: SpriteImage(texture, float(x), float(y)) for key, (x, y) in zip(keys, places, strict=True)}
  return {name: (where[(name, False)], where.get((name, True)), boxes[name]) for name in names}, texture
