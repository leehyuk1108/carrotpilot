"""Raylib drawing for HUD layout 3 (ClusterHudDisplayMode 3), mixed into ClusterUiRenderer next to layout 2.

What to show and where lives in cluster_layout3.py; this file turns it into raylib calls. Gradients are quads with
per-vertex colours on a grid of the design's gradient stops, emitted through layout 2's culling-safe triangles.
"""
from __future__ import annotations

import math
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import pyray as rl

try:
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  import cluster_lanes as N
  import cluster_reverse as RV
  import cluster_sport as SP
  import cluster_screens as S
  from cluster_layout2_draw import _emit_tri, release_cluster_glyphs
  from cluster_models import ClusterUiState
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_lanes as N
  from openpilot.selfdrive.carrot.cluster import cluster_reverse as RV
  from openpilot.selfdrive.carrot.cluster import cluster_sport as SP
  from openpilot.selfdrive.carrot.cluster import cluster_screens as S
  from openpilot.selfdrive.carrot.cluster.cluster_layout2_draw import _emit_tri, release_cluster_glyphs
  from openpilot.selfdrive.carrot.cluster.cluster_models import ClusterUiState

WANTED_DIR = Path(__file__).resolve().parents[2] / "assets" / "fonts" / "wanted"
ICON_DIR = Path(__file__).resolve().parent / "assets" / "images"
# weight -> (file, has Hangul). SemiBold is the main UI's full font; the others are static cuts of Carrot Web's
# variable font (fonts/wanted/make_static_cuts.py), the Latin-only ones with tabular digits.
L3_FONT_FILES = {
  "regular": ("WantedSans-Regular.ttf", True),
  "medium": ("WantedSans-Medium.ttf", False),
  "semibold": ("WantedSans-SemiBold.ttf", True),
  "semibold_num": ("WantedSans-SemiBold-Tnum.ttf", False),
  "bold": ("WantedSans-Bold.ttf", False),
}
L3_FONT_BASE = 80
L3_FONT_BASE_BIG = 200    # the 156 px speed
L3_BIG_SIZE = 90.0
L3_FONT_MAX_CODEPOINTS = 1200
# raylib sizes a font so ascent+descent fills the size; CSS sizes the em. Wanted Sans: (1950+494)/2048.
L3_EM_TO_RAYLIB = (1950 + 494) / 2048
L3_ASCENT = 1950 / (1950 + 494)
L3_DIGIT_H = 0.71   # em
LATIN = frozenset(range(0x20, 0x7F))
# engage: only what the camera's picture has at the bottom (mode 4)
# the window on the side of the turn signal lies over the speed or the music; the speed is then small above it
L3_STEPS = ("bsd", "scene", "engage", "left", "pedals", "wheel", "music", "window", "sign", "clock", "turn", "route", "curtain",
            "small_speed", "lanes", "shift", "arrows", "nav_signal", "alert")
# on the reversing (cluster_reverse) and the sport screen (cluster_sport) these stay and the rest gives way: the blind spots
# are lit beside the car in R
L3_SHARED_STEPS = {"reverse": ("clock", "curtain", "arrows", "alert"),
                   "sport": ("clock", "turn", "curtain", "arrows", "alert")}


def _oy(y: float) -> float:
  """Design y (462 px stage) to panel y (480 px)."""
  return y + L3.CONTENT_Y


@lru_cache(maxsize=512)
def _codepoints(text: str) -> frozenset:
  return frozenset(ord(ch) for ch in text if ord(ch) >= 0x20)


class Layout3DrawMixin:
  # --- fonts -------------------------------------------------------------------------------------------------------
  def _l3_font(self, weight: str, text: str, big: bool = False):
    codepoints = _codepoints(text)
    file_name, full = L3_FONT_FILES.get(weight, L3_FONT_FILES["regular"])
    if not full and not codepoints <= LATIN:
      weight = "semibold" if weight in ("semibold_num", "bold") else "regular"
      file_name, full = L3_FONT_FILES[weight]
    fonts = self.__dict__.setdefault("_l3_fonts", {})
    key = (weight, big)
    entry = fonts.get(key)
    if entry is not None and codepoints <= entry[0]:
      return entry[1]
    path = WANTED_DIR / file_name
    if not path.exists():
      return self._l2_font("medium", text)
    wanted = set(LATIN) | codepoints | set(L3.fixed_codepoints())
    if full:
      wanted |= RV.CODEPOINTS | SP.CODEPOINTS
    if entry is not None and len(entry[0]) + len(wanted) <= L3_FONT_MAX_CODEPOINTS:
      wanted |= entry[0]
    ordered = sorted(wanted)
    try:
      buffer = rl.ffi.new("int[]", ordered)
      font = rl.load_font_ex(str(path), L3_FONT_BASE_BIG if big else L3_FONT_BASE,
                             rl.ffi.cast("int *", buffer), len(ordered))
      if font.texture.id <= 0:
        rl.unload_font(font)
        return self._l2_font("medium", text)
      release_cluster_glyphs(font)
      rl.set_texture_filter(font.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    except Exception as exc:
      print(f"Layout 3 font load failed for {file_name}: {exc}")
      return self._l2_font("medium", text)
    if entry is not None:
      # Text already queued this frame still points at the old glyph texture: draw it before freeing that texture.
      flush = getattr(rl, "rl_draw_render_batch_active", None)
      if flush is not None:
        flush()
      rl.unload_font(entry[1])
    fonts[key] = (frozenset(ordered), font)
    self._text_measure_cache.clear()
    return font

  def _close_layout3_resources(self) -> None:
    fonts = self.__dict__.get("_l3_fonts") or {}
    for _codepoints, font in fonts.values():
      try:
        rl.unload_font(font)
      except Exception:
        pass
    fonts.clear()
    cover = self.__dict__.pop("_l3_cover", None)
    if cover is not None and cover[1] is not None:
      try:
        rl.unload_texture(cover[1])
      except Exception:
        pass
    for texture in (self.__dict__.pop("_l3_icons", None) or {}).values():
      if texture is not None:
        try:
          rl.unload_texture(texture)
        except Exception:
          pass
    self._sp_close()
    self._close_road()
    for key in ("_l3_anim", "_l3_turn_width", "_l3_road_scroll", "_l3_lane_row", "_l3_lanes_at", "_rv_anim", "_rv_view", "_rv_pictures",
                "_sp_anim", "_sp_view", "_l3_warm"):
      self.__dict__.pop(key, None)
    self._close_screen_resources()

  def _l3_measure(self, text: str, size: float, weight: str, spacing_em: float = 0.0) -> tuple[float, float]:
    if not text:
      return 0.0, 0.0
    big = size >= L3_BIG_SIZE
    font = self._l3_font(weight, text, big)
    return self._measure_text_with_font(font, text, size * L3_EM_TO_RAYLIB, spacing_em * size)

  def _l3_text(self, text: str, x: float, cy: float, size: float, color, weight: str = "regular",
               anchor: str = "center", spacing_em: float = 0.0) -> float:
    """Text whose CSS line box is centred on cy (the raylib box is the content area, centred the same way)."""
    if not text or color[3] <= 0:
      return 0.0
    big = size >= L3_BIG_SIZE
    font = self._l3_font(weight, text, big)
    draw_size = size * L3_EM_TO_RAYLIB
    spacing = spacing_em * size
    width, height = self._measure_text_with_font(font, text, draw_size, spacing)
    draw_x = x - width * 0.5 if anchor == "center" else (x - width if anchor == "right" else x)
    rl.draw_text_ex(font, text, rl.Vector2(draw_x, cy - height * 0.5), draw_size, spacing, rl.Color(*color))
    return width

  def _l3_text_baseline(self, text: str, x: float, baseline: float, size: float, color, weight: str,
                        spacing_em: float = 0.0) -> float:
    if not text:
      return 0.0
    draw_size = size * L3_EM_TO_RAYLIB
    font = self._l3_font(weight, text, size >= L3_BIG_SIZE)
    spacing = spacing_em * size
    width, _ = self._measure_text_with_font(font, text, draw_size, spacing)
    rl.draw_text_ex(font, text, rl.Vector2(x, baseline - draw_size * L3_ASCENT), draw_size, spacing, rl.Color(*color))
    return width

  # --- gradients ---------------------------------------------------------------------------------------------------
  def _l3_grid(self, xs, ys, color_at) -> None:
    """Quads over a grid of x and y positions, each corner coloured by color_at(x, y)."""
    if len(xs) < 2 or len(ys) < 2:
      return
    colors = [[color_at(x, y) for x in xs] for y in ys]
    if all(c[3] <= 0 for row in colors for c in row):
      return
    rl.rl_check_render_batch_limit((len(xs) - 1) * (len(ys) - 1) * 6)
    rl.rl_begin(rl.RL_TRIANGLES)
    for j in range(len(ys) - 1):
      for i in range(len(xs) - 1):
        p00, p10 = (xs[i], ys[j]), (xs[i + 1], ys[j])
        p01, p11 = (xs[i], ys[j + 1]), (xs[i + 1], ys[j + 1])
        c00, c10, c01, c11 = colors[j][i], colors[j][i + 1], colors[j + 1][i], colors[j + 1][i + 1]
        _emit_tri(p00, p10, p11, c00, c10, c11)
        _emit_tri(p00, p11, p01, c00, c11, c01)
    rl.rl_end()

  def _l3_linear(self, x, y, w, h, stops, horizontal: bool, reverse: bool = False, alpha: float = 1.0) -> None:
    """A CSS linear-gradient over a box: horizontal runs left to right (right to left when reversed), vertical
    top to bottom (bottom to top when reversed)."""
    fracs = sorted({0.0, 1.0, *(f for f, _ in stops)})

    def color(px, py):
      f = (px - x) / w if horizontal else (py - y) / h
      return L3.with_alpha(L3.stop_color(stops, 1.0 - f if reverse else f), alpha)

    if horizontal:
      xs = [x + (1.0 - f if reverse else f) * w for f in fracs]
      self._l3_grid(sorted(xs), [y, y + h], color)
    else:
      ys = [y + (1.0 - f if reverse else f) * h for f in fracs]
      self._l3_grid([x, x + w], sorted(ys), color)

  def _l3_radial(self, cx, cy, rx, ry, stops, a0: float, a1: float, alpha: float = 1.0, segments: int = 40) -> None:
    """A CSS radial-gradient ellipse (stops along the radius) over the angles a0..a1 (degrees, y down)."""
    if self._ar_glow(cx, cy, rx, ry, stops, alpha, a0, a1, segments):
      return
    fracs = sorted({0.0, 1.0, *(f for f, _ in stops)})
    angles = [math.radians(a0 + (a1 - a0) * i / segments) for i in range(segments + 1)]
    rings = [[(cx + rx * f * math.cos(a), cy + ry * f * math.sin(a)) for a in angles] for f in fracs]
    colors = [L3.with_alpha(L3.stop_color(stops, f), alpha) for f in fracs]
    if all(c[3] <= 0 for c in colors):
      return
    rl.rl_check_render_batch_limit(len(fracs) * segments * 6)
    rl.rl_begin(rl.RL_TRIANGLES)
    for k in range(len(fracs) - 1):
      inner, outer, ci, co = rings[k], rings[k + 1], colors[k], colors[k + 1]
      for i in range(segments):
        if fracs[k] == 0.0:
          _emit_tri((cx, cy), outer[i], outer[i + 1], ci, co, co)
        else:
          _emit_tri(inner[i], outer[i], outer[i + 1], ci, co, co)
          _emit_tri(inner[i], outer[i + 1], inner[i + 1], ci, co, ci)
    rl.rl_end()

  # --- frame -------------------------------------------------------------------------------------------------------
  def _ffsd_drives(self, now: float) -> bool:
    """Whether another road than layout 2's is drawn (cluster_ffsd_draw), which then needs not be worked out."""
    return False

  def _ffsd_light_above(self) -> float:
    """How much of a traffic light hangs at the top centre there."""
    return 0.0

  def _draw_layout3(self, state: ClusterUiState) -> None:
    anim = self.__dict__.get("_l3_anim")
    if anim is None:
      anim = self.__dict__["_l3_anim"] = L3.Layout3Animator()
    now = self._l2_now()
    view = anim.update(state, now, bool(getattr(self, "is_metric", True)))
    reverse = self.__dict__.get("_rv_anim")
    if reverse is None:
      reverse = self.__dict__["_rv_anim"] = RV.ReverseAnimator()
    self._rv_view = reverse.update(state, now, RV.MOVE_S if self._ffsd_drives(now) else RV.REVERSE_S)
    sport = self.__dict__.get("_sp_anim")
    if sport is None:
      sport = self.__dict__["_sp_anim"] = SP.SportAnimator(SP.Bests(SP.bests_path()))
    sport.timer.need(getattr(self, "sport_gas", SP.GAS_PERCENT))
    self._sp_view = sport.update(state, now, bool(getattr(self, "is_metric", True)))
    # layout 2's smoother fades the alert banner in and out; layout 3 shows the same banner
    smoother = self.__dict__.get("_l2_smoother")
    if smoother is None:
      smoother = self.__dict__["_l2_smoother"] = L2.Layout2Smoother()
    # layout 2's road, which mode 4 and a road that failed fall back to, has no color of its own for a way driven by hand
    own_road = not getattr(self, "ar_mode", False) and now >= self.__dict__.get("_road_off_until", -math.inf)
    self._l2_view = smoother.update(state, now, not self._ffsd_drives(now), own_road and L3.way_by_hand(state))
    rl.clear_background(rl.Color(*L3.BG))
    k = float(getattr(self, "_render_scale", 1.0) or 1.0)   # supersampled frames: the target is k times the panel
    self._l3_scale = (self.width * k / L3.DESIGN_W, self.height * k / L3.PANEL_H)
    self.__dict__["_l3_drawing"] = True
    rl.rl_push_matrix()
    rl.rl_scalef(self._l3_scale[0], self._l3_scale[1], 1.0)
    # the welcome, drive summary and park screens (cluster_screens), set by main's ScreenDirector each frame; fully
    # shown, they replace the driving layout, fading they lie over it
    screen = self.__dict__.get("cluster_screen")
    if screen is not None and (screen.alpha >= 1.0 or screen.under == "black"):
      try:
        if not self.__dict__.get("_l3_warm") and S.layout_warm_due(screen):
          # the driving layout's first frame loads its pictures (~740 vehicle sprite PNGs) and fonts, 1.2 s on the
          # comma 4: draw it once now, under the settled welcome or summary that covers it, so the screen does not
          # stop halfway through dissolving into the layout when the car starts
          self._l3_layout_steps(state, view)
        self._draw_ambient_step("l3.screen", lambda: self._draw_cluster_screen(state, screen, view))
      finally:
        rl.rl_pop_matrix()
        self.__dict__["_l3_drawing"] = False
      return
    try:
      self._l3_layout_steps(state, view)
      if screen is not None and screen.alpha > 0.0:
        self._draw_ambient_step("l3.screen", lambda: self._draw_cluster_screen(state, screen, view))
    finally:
      rl.rl_pop_matrix()
      self.__dict__["_l3_drawing"] = False

  def _l3_layout_steps(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    self._draw_ambient_step("l3.ar", lambda: self._ar_begin(state))
    for name, key in (("reverse", "_rv_view"), ("sport", "_sp_view")):   # reversing goes first
      screen = self.__dict__.get(key)
      if screen is not None and screen.progress > 0.0:
        if name == "reverse" and self._ffsd_drives(self._l2_now()):
          self._ffsd_reverse_steps(state, view, screen)
          return
        self._l3_screen_steps(state, view, name, screen)
        return
    self._l3_steps(L3_STEPS, state, view)
    if not self.__dict__.get("_l3_warm"):
      self._draw_ambient_step("l3.sport_warm", self._sp_warm)   # the first press of the pedal must not wait for it
    self.__dict__["_l3_warm"] = True

  def _l3_steps(self, names, state: ClusterUiState, view: L3.Layout3View) -> None:
    for name in names:
      self._draw_ambient_step(f"l3.{name}", lambda name=name: getattr(self, f"_l3_{name}")(state, view))

  def _l3_screen_steps(self, state: ClusterUiState, view: L3.Layout3View, name: str, screen) -> None:
    """The driving layout darkens out, then the reversing or the sport screen comes in; what both show stays throughout."""
    shared = L3_SHARED_STEPS[name]
    if "turn" not in shared:
      view = replace(view, nav=view.nav * screen.driving)   # the alert banner goes back up where the turn pill was
    if screen.driving > 0.0:
      self._l3_steps(tuple(step for step in L3_STEPS if step not in shared), state, view)
      self._l2_rect(0.0, 0.0, L3.DESIGN_W, L3.PANEL_H, L3.with_alpha(L3.BG, 1.0 - screen.driving))
    self._ar_leave(screen.driving)
    self._draw_ambient_step(f"l3.{name}", lambda: getattr(self, f"_draw_{name}")(state, screen, view))
    self._l3_steps(shared, state, view)

  def _l3_alert(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """The alert: without a box under our car, or as mode 4's banner over the far road, centred on the panel, under the turn
    while navigating."""
    scene = self._l2_view
    alert, a = scene.alert, scene.alert_opacity
    if alert is None or a <= 0.0:
      return
    if not getattr(self, "ar_mode", False):
      reverse = self.__dict__.get("_rv_view")
      up = 1.0 - reverse.driving if reverse is not None and reverse.progress > 0.0 else 0.0
      for share, cy in ((1.0 - up, None), (up, L3.ALERT_REVERSE_CY)):
        if share > 0.0:
          self._l3_alert_bare(alert, cy, view.nav, a * share)
      return
    pal = L2.layout2_palette(True)
    status = int(getattr(alert, "status", 0) or 0)
    tone = pal.red if status >= 2 else (pal.warn if status == 1 else pal.accent)
    big = int(getattr(alert, "size", 1) or 1) >= 2
    title, title_size, detail = self._l3_alert_lines(alert, L3.ALERT_TITLE_SIZE_BIG if big else L3.ALERT_TITLE_SIZE, L3.ALERT_DETAIL_SIZE)
    text_w = max(self._l3_measure(title, title_size, "semibold")[0],
                 self._l3_measure(detail, L3.ALERT_DETAIL_SIZE, "regular")[0])
    icon = L3.ALERT_ICON_BIG if big else L3.ALERT_ICON
    w = max(L3.ALERT_MIN_W, L3.ALERT_PAD_L + icon + L3.ALERT_GAP + text_w + L3.ALERT_PAD_R)
    h = L3.ALERT_H[(big, bool(detail))]
    x0 = L3.DESIGN_W * 0.5 - w * 0.5
    y0 = L3.alert_top(w, *self._l3_turn_room(view)[:2]) - 10.0 * (1.0 - a)
    y0 -= (y0 - L3.ALERT_AR_Y) * self._ar_amount() * (1.0 - view.nav)   # off the car ahead in the camera's picture
    if status >= 2:
      self._l2_ellipse_gradient(L3.DESIGN_W * 0.5, y0 + h * 0.5, w * 0.62, h * 1.1, L3.with_alpha(tone, 0.28 * a),
                                L3.with_alpha(tone, 0.0), 48)
    line_w = L3.ALERT_LINE_W_CRITICAL if status >= 2 else L3.ALERT_LINE_W
    self._l3_soft_rounded(x0, y0, w, h, L3.ALERT_R, fill=L3.with_alpha(pal.alert_bg, a),
                          line=L3.with_alpha(tone, (0.85 if status >= 1 else 0.6) * a), line_w=line_w)
    cx, cy = x0 + L3.ALERT_PAD_L + icon * 0.5, y0 + h * 0.5
    self._l3_soft_circle(cx, cy, icon * 0.5, L3.with_alpha(tone, a))
    self._l3_text("!" if status >= 1 else "i", cx, cy, icon * 0.62, L3.with_alpha(pal.alert_icon_text, a), "bold")
    tx = x0 + L3.ALERT_PAD_L + icon + L3.ALERT_GAP
    if detail:
      self._l3_text(title, tx, y0 + h * 0.36, title_size, L3.with_alpha(pal.fg, a), "semibold", anchor="left")
      self._l3_text(detail, tx, y0 + h * 0.72, L3.ALERT_DETAIL_SIZE, L3.with_alpha(pal.fg2, a), "regular",
                    anchor="left")
    else:
      self._l3_text(title, tx, cy, title_size, L3.with_alpha(pal.fg, a), "semibold", anchor="left")

  def _l3_alert_lines(self, alert, title_size: float, detail_size: float) -> tuple[str, float, str]:
    """(title, its size, detail), made to fit"""
    title, detail = self._cluster_alert_text(alert)
    if not title and detail:
      title, detail = detail, ""
    while title_size > L3.ALERT_TITLE_MIN and self._l3_measure(title, title_size, "semibold")[0] > L3.ALERT_MAX_TEXT_W:
      title_size -= 1.0
    return (self._l3_fit(title, title_size, "semibold", L3.ALERT_MAX_TEXT_W), title_size,
            self._l3_fit(detail, detail_size, "regular", L3.ALERT_MAX_TEXT_W) if detail else "")

  def _l3_alert_bare(self, alert, cy: float | None, nav: float, a: float) -> None:
    """cy: the title's middle, None: under our car"""
    status = min(2, max(0, int(getattr(alert, "status", 0) or 0)))
    critical, tone, cx = status >= 2, L3.ALERT_TONES[status], L3.DESIGN_W * 0.5
    title, size, detail = self._l3_alert_lines(alert, L3.ALERT_LOW_SIZE_CRITICAL if critical else L3.ALERT_LOW_SIZE, L3.ALERT_LOW_DETAIL_SIZE)
    cy = (L3.alert_low_cy(nav, not detail) if cy is None else cy) + 10.0 * (1.0 - a)
    icon = size * L3.ALERT_LOW_ICON
    left = icon + L3.ALERT_LOW_ICON_GAP
    width = left + self._l3_measure(title, size, "semibold")[0]
    detail_w = self._l3_measure(detail, L3.ALERT_LOW_DETAIL_SIZE, "regular")[0] if detail else 0.0
    under = cy + size * 0.5 + L3.ALERT_LOW_DETAIL_GAP
    middle, wide = (cy + under) * 0.5 + 8.0 if detail else cy, max(width, detail_w) * 0.5
    beyond, high, shade = L3.ALERT_SHADE_CRITICAL if critical else L3.ALERT_SHADE
    window = max(self._window_there("left"), self._window_there("right"))
    beyond += (min(beyond, L3.ALERT_SHADE_WINDOW) - beyond) * window
    self._l3_radial(cx, middle, wide + beyond, high, shade, 0.0, 360.0, a)
    x = cx - width * 0.5
    self._l3_soft_circle(x + icon * 0.5, cy, icon * 0.5, L3.with_alpha(tone, a))
    self._l3_text("!" if status else "i", x + icon * 0.5, cy, icon * 0.65, L3.with_alpha(L3.ALERT_LOW_INK, a), "bold")
    self._l3_text(title, x + left, cy, size, L3.with_alpha(L3.WHITE, a), "semibold", anchor="left")
    if detail:
      self._l3_text(detail, cx, under, L3.ALERT_LOW_DETAIL_SIZE, L3.with_alpha(L3.ALERT_LOW_DETAIL, a), "regular")

  def _l3_alert_low(self) -> float:
    """How much of an alert without a box there is, which the arrival card gives way to."""
    scene = self._l2_view
    return scene.alert_opacity if scene.alert is not None and not getattr(self, "ar_mode", False) else 0.0

  def _l3_fit(self, text: str, size: float, weight: str, max_width: float) -> str:
    """text, cut with … to fit max_width."""
    if self._l3_measure(text, size, weight)[0] <= max_width:
      return text
    low, high = 0, len(text)
    while low < high:
      mid = (low + high + 1) // 2
      if self._l3_measure(text[:mid] + "…", size, weight)[0] <= max_width:
        low = mid
      else:
        high = mid - 1
    return text[:low] + "…"

  # --- soft-edged shapes (the panel's frames have no multisampling) -------------------------------------------------
  def _l3_band(self, inner, outer, inner_color, outer_color) -> None:
    """The ring between two closed contours of the same point count, coloured from inner to outer."""
    n = min(len(inner), len(outer))
    if n < 3:
      return
    self._l2_strip(list(inner[:n]) + [inner[0]], list(outer[:n]) + [outer[0]], [inner_color] * (n + 1),
                   [outer_color] * (n + 1))

  def _l3_soft_shape(self, contour, centre, fill=None, line=None, line_w: float = 0.0) -> None:
    """A convex shape given by contour(offset) (points pushed out by offset px), its edges ramped over L3.AA_PX: the
    fill to its edge, the line inside the edge line_w wide."""
    half = L3.AA_PX * 0.5
    if fill is not None and fill[3] > 0:
      inside = contour(-half)
      self._l2_fan(centre, inside, fill, [fill] * len(inside))
      self._l3_band(inside, contour(half), fill, L3.with_alpha(fill, 0.0))
    if line is not None and line[3] > 0 and line_w > 0.0:
      clear = L3.with_alpha(line, 0.0)
      if line_w > L3.AA_PX:
        self._l3_band(contour(-line_w - half), contour(-line_w + half), clear, line)
        self._l3_band(contour(-line_w + half), contour(-half), line, line)
        self._l3_band(contour(-half), contour(half), line, clear)
      else:
        self._l3_band(contour(-line_w - half), contour(-line_w * 0.5), clear, line)
        self._l3_band(contour(-line_w * 0.5), contour(half), line, clear)

  def _l3_soft_rounded(self, x, y, w, h, r, fill=None, line=None, line_w: float = 0.0) -> None:
    self._l3_soft_shape(lambda d: L3.rounded_rect_contour(x, y, w, h, r, d), (x + w * 0.5, y + h * 0.5), fill, line,
                        line_w)

  def _l3_soft_circle(self, cx, cy, r, fill) -> None:
    self._l3_soft_shape(lambda d: L3.circle_contour(cx, cy, max(0.0, r + d)), (cx, cy), fill)

  def _l3_scene(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """Keep the road and all vehicles fixed while navigation cards fade in and out."""
    camera = self._ar_amount()
    own_road = not getattr(self, "ar_mode", False) and camera <= 0.0       # mode 4 keeps layout 2's under the camera's picture
    if camera < 1.0 and not (own_road and self._road_scene_safe(state, view)):
      self._l3_drawn_scene(state)
    if camera > 0.0:
      self._ar_scene(state, view, camera)
    else:
      self._ar_map_alone()

  def _l3_drawn_scene(self, state: ClusterUiState) -> None:
    pal = L2.layout2_palette(True)
    scale = L3.SCENE_SCALE
    rl.rl_push_matrix()
    rl.rl_translatef(L3.DESIGN_W * 0.5 - L2.SCENE_CENTER_X * scale, L3.SCENE_Y, 0.0)
    rl.rl_scalef(scale, scale, 1.0)
    try:
      self._l2_sprites_now = self._l2_vehicle_sprites(state.ego_model)
      self._l2_scene(state, pal)
    finally:
      rl.rl_pop_matrix()

  def _l3_card(self, x0, y0, w, main_h, foot_h, r, a) -> None:
    """A dark card: the footer's darker fill under it all, the top part over it (its rounded bottom hidden under a
    square strip of the footer's fill), a hairline between, the outline over everything. foot_h 0: one fill."""
    h = main_h + foot_h
    if foot_h <= 0.0:
      self._l2_rounded(x0, y0, w, h, r, fill=L3.with_alpha(L3.CARD_FILL, a), line=L3.with_alpha(L3.CARD_LINE, a),
                       line_width=1.5)
      return
    foot = L3.with_alpha(L3.CARD_FOOT_FILL, a)
    self._l2_rounded(x0, y0, w, h, r, fill=foot)
    self._l2_rounded(x0, y0, w, main_h + r, r, fill=L3.with_alpha(L3.CARD_FILL, a))
    self._l2_rect(x0, y0 + main_h, w, r, foot)
    self._l2_rect(x0 + 1.0, y0 + main_h, w - 2.0, 1.0, L3.with_alpha(L3.CARD_LINE, a))
    self._l2_rounded(x0, y0, w, h, r, line=L3.with_alpha(L3.CARD_LINE, a), line_width=1.5)

  def _l3_turn_room(self, view: L3.Layout3View) -> tuple[float, bool, float]:
    """(how much of the turn pill hangs at the top centre, whether with the next turn's tab, how much of the turn stands bare
    with the lanes in the middle): what else is up there makes room for it."""
    if view.guidance is None:
      return 0.0, False, 0.0
    if not getattr(self, "ar_mode", False):
      return 0.0, False, view.nav
    return view.nav, L2.next_turn(view.guidance) is not None, 0.0

  def _l3_turn_bare(self, view: L3.Layout3View) -> None:
    """The coming turn without a card, in its column over the map, the music or the right window; on the sport screen at the top centre."""
    top, guidance = self._l3_turn_on_top(), view.guidance
    road, label = L2.turn_road_and_label(guidance)
    road = road or label
    scroll = self.__dict__.get("_l3_road_scroll")
    if scroll is None or scroll[0] != road:
      scroll = self.__dict__["_l3_road_scroll"] = (road, view.t)
    t, a = view.t - scroll[1], view.nav * (1.0 - top)
    if a > 0.0:
      shade = a * self._window_there("right")
      if shade > 0.0:
        self._l3_radial((L3.TURN_X + L3.TURN_RIGHT) * 0.5, (L3.TURN_CY + L3.TURN_ROAD_CY) * 0.5, L3.TURN_SHADE_RX, L3.TURN_SHADE_RY, L3.TURN_SHADE,
                        0.0, 360.0, shade)
      after = L2.next_turn(guidance)
      room = L3.TURN_RIGHT - L3.TURN_TEXT_X - self._l3_turn_far_w(guidance) - L3.TURN_NEXT_GAP
      named = after is not None and self._l3_next_turn_w(after) <= room
      if after is not None and not named and self._l3_next_turn_w(after, False) > room:
        after = None
      next_x = L3.TURN_RIGHT - self._l3_next_turn_w(after, named) if after is not None else 0.0
      self._l3_turn_lines(guidance, road, t, a, L3.TURN_X, 0.0, L3.TURN_RIGHT - L3.TURN_TEXT_X - 2.0, after, next_x, named,
                          None if shade > 0.0 else L3.BG)
    before = self.__dict__.pop("_l3_turn_top_w", None)
    if top > 0.0:
      after, far = L2.next_turn(guidance), self._l3_turn_far_w(guidance)
      line = far + (L3.TURN_TOP_NEXT_GAP + self._l3_next_turn_w(after) if after is not None else 0.0)
      wide = L3.TURN_TEXT_X - L3.TURN_X + max(line, 2.0 + min(L3.TURN_TOP_ROAD_W, self._l3_measure(road, L3.TURN_ROAD_SIZE, "medium")[0]))
      if before is not None:
        wide += (before[0] - wide) * math.exp(-max(0.0, view.t - before[1]) * 3.0 / L3.TBT_RESIZE_S)
      self.__dict__["_l3_turn_top_w"], self.__dict__["_l3_turn_width"] = (wide, view.t), (wide * top, view.t)      # the lamps beside it
      x = L3.DESIGN_W * 0.5 - wide * 0.5
      next_x = x + L3.TURN_TEXT_X - L3.TURN_X + far + L3.TURN_TOP_NEXT_GAP
      self._l3_turn_lines(guidance, road, t, view.nav * top, x, L3.TURN_TOP_DY, L3.TURN_TOP_ROAD_W, after, next_x, True)

  def _l3_turn_on_top(self) -> float:
    """How much of a bare turn is not in its column but at the top centre."""
    sport = self.__dict__.get("_sp_view")
    return 1.0 - sport.driving if sport is not None and sport.progress > 0.0 else 0.0

  def _l3_turn_far(self, guidance, x: float, cy: float, size: float, unit_size: float, a: float) -> float:
    """The distance to the turn; where it ends."""
    value, unit = L2.format_turn_distance(guidance.turn_distance_m, self.is_metric)
    x += self._l3_text(value, x, cy, size, L3.with_alpha(L3.WHITE, a), "semibold", anchor="left", spacing_em=-0.01) + 4.0
    return x + self._l3_text(unit, x, cy + size * 0.17, unit_size, L3.with_alpha(L3.TEXT_MUTED, a), "regular", anchor="left")

  def _l3_turn_far_w(self, guidance) -> float:
    value, unit = L2.format_turn_distance(guidance.turn_distance_m, self.is_metric)
    return self._l3_measure(value, L3.TURN_VALUE_SIZE, "semibold", -0.01)[0] + 4.0 + self._l3_measure(unit, L3.TURN_UNIT_SIZE, "regular")[0]

  def _l3_turn_lines(self, guidance, road: str, t: float, a: float, x: float, dy: float, road_w: float, after, next_x: float, named: bool,
                     bg: L3.Color | None = L3.BG) -> None:
    """The icon, the distance and the turn after it (at next_x), under those the road; x: its left, dy: from the column's height,
    bg: None over a picture."""
    self._l2_turn_icon(guidance, x + L3.TURN_ICON * 0.5, L3.TURN_ICON_CY + dy, L3.TURN_ICON, L2.layout2_palette(True), alpha=a)
    x += L3.TURN_TEXT_X - L3.TURN_X
    self._l3_turn_far(guidance, x, L3.TURN_CY + dy, L3.TURN_VALUE_SIZE, L3.TURN_UNIT_SIZE, a)
    if after is not None:
      self._l3_next_turn(after, next_x, L3.TURN_NEXT_CY + dy, a, named)
    self._l3_marquee(road, x + 2.0, L3.TURN_ROAD_CY + dy, L3.TURN_ROAD_SIZE, L3.with_alpha(L3.TURN_ROAD, a), "medium", t, box_w=road_w, fade_color=bg,
                     align="left")

  def _l3_lanes(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """The arrows on the lanes at the navigation's next lane guidance point, in the middle over the drawn road's far end: those
    of the lanes to be in bright on a box of their color."""
    row, before = self.__dict__.setdefault("_l3_lane_row", N.LaneRow()), self.__dict__.get("_l3_lanes_at")
    self.__dict__["_l3_lanes_at"] = view.t
    known = getattr(state, "navi_lanes", None) if view.guidance is not None and not getattr(self, "ar_mode", False) else None
    if not row.update(known, 0.0 if before is None else min(0.25, max(0.0, view.t - before))):
      return
    a, lanes, take, tint = L3.smoothstep(row.alpha), row.known.lanes, row.known.take, row.known.tint
    x0, pitch, size = L3.lanes_place(len(lanes))
    wide, high = pitch * L3.LANES_BOX_W, size * L3.LANES_BOX_H
    for i, (lane, to_be_in) in enumerate(zip(lanes, take, strict=True)):
      x = x0 + pitch * i
      go = lane.go or (lane.arrows if to_be_in else 0)
      if to_be_in:
        self._l2_rounded(x - wide * 0.5, L3.LANES_CY - high * 0.5, wide, high, size * L3.LANES_BOX_R, fill=(*tint, round(255 * a)))
      self._l3_lane_arrows(lane.arrows & ~go, lane.arrows, x, size, L3.LANES_OTHER * a)
      self._l3_lane_arrows(go, lane.arrows, x, size, (255 if to_be_in else L3.LANES_LEADS) * a)

  def _l3_lane_arrows(self, arrows: int, all_of_them: int, cx: float, size: float, alpha: float) -> None:
    texture = self._l3_lane_atlas() if arrows and alpha >= 1.0 else None
    if texture is None:
      return
    # one that only turns has its shaft on the other side: it looks to be in the middle of its lane then
    cx += size * N.LEANS.get(all_of_them, 0.0)
    row, side = float(bool(all_of_them & N.FORWARD)), texture.height * 0.5
    wide = size * L3.LANES_CELL
    for i in range(8):
      if arrows >> i & 1:
        rl.draw_texture_pro(texture, rl.Rectangle(i * side, row * side, side, side), rl.Rectangle(cx - wide * 0.5, L3.LANES_CY - wide * 0.5, wide, wide),
                            rl.Vector2(0.0, 0.0), 0.0, rl.Color(255, 255, 255, round(alpha)))

  def _l3_lane_atlas(self):
    icons = self.__dict__.setdefault("_l3_icons", {})
    if "lanes" not in icons:
      try:
        texture = rl.load_texture(str(L3.LANES_ATLAS))
        if not rl.is_texture_valid(texture):
          raise RuntimeError("no texture")
        held = rl.ffi.new("Texture2D *", texture)
        rl.gen_texture_mipmaps(held)
        rl.set_texture_filter(held[0], rl.TextureFilter.TEXTURE_FILTER_TRILINEAR)
        icons["lanes"] = held[0]
      except Exception as exc:
        print(f"Layout 3 lane arrows unavailable: {exc}")
        icons["lanes"] = None
    return icons["lanes"]

  def _l3_next_turn_w(self, after: tuple[int, int], named: bool = True) -> float:
    value, unit = L2.format_turn_distance(after[1], self.is_metric)
    return ((self._l3_measure("다음", L3.TURN_NEXT_LABEL_SIZE, "regular")[0] + 8.0 if named else 0.0) + L3.TURN_NEXT_ICON + 6.0
            + self._l3_measure(value, L3.TURN_NEXT_SIZE, "semibold")[0] + 3.0 + self._l3_measure(unit, L3.TURN_NEXT_UNIT_SIZE, "regular")[0])

  def _l3_next_turn(self, after: tuple[int, int], x: float, cy: float, a: float, named: bool = True) -> None:
    pal, side = L2.layout2_palette(True), L3.TURN_NEXT_ICON
    white, muted = L3.with_alpha(L3.WHITE, a), L3.with_alpha(L3.TEXT_MUTED, a)
    if named:
      x += self._l3_text("다음", x, cy, L3.TURN_NEXT_LABEL_SIZE, muted, "regular", anchor="left") + 8.0
    if not self._l2_tbt(after[0], x + side * 0.5, cy, side, pal, small=True, alpha=a):
      self._l2_turn_arrow(L2.turn_icon(L2.TBT_COARSE.get(after[0], 0)), x + side * 0.5, cy, 0.74 * side / 98.0, L3.with_alpha(pal.fg, a))
    x += side + 6.0
    value, unit = L2.format_turn_distance(after[1], self.is_metric)
    x += self._l3_text(value, x, cy, L3.TURN_NEXT_SIZE, white, "semibold", anchor="left") + 3.0
    self._l3_text(unit, x, cy + 3.0, L3.TURN_NEXT_UNIT_SIZE, muted, "regular", anchor="left")

  def _l3_turn_distance_slot(self, unit: str) -> float:
    """The distance's fixed width in the pill: the widest value in that unit, so counting down never resizes it."""
    widest = {"m": "888", "km": "88.8", "ft": "880", "mi": "88.8"}.get(unit, "888")
    return (self._l3_measure(widest, L3.TBT_VALUE_SIZE, "semibold")[0] + 4.0
            + self._l3_measure(unit, L3.TBT_UNIT_SIZE, "regular")[0])

  def _l3_turn_target_w(self, guidance) -> float:
    """The pill's width for this turn: icon, distance slot, hairline and the road column, padded (L3.TBT_MAX_W)."""
    road, label = L2.turn_road_and_label(guidance)
    _, unit = L2.format_turn_distance(guidance.turn_distance_m, self.is_metric)
    if road:
      text = max(self._l3_measure(road, L3.TBT_ROAD_SIZE, "medium")[0],
                 self._l3_measure(label, L3.TBT_LABEL_SIZE, "regular")[0])
    else:
      text = self._l3_measure(label, L3.TBT_ROAD_SIZE, "medium")[0]
    column = max(L3.TBT_TEXT_MIN_W, min(L3.TBT_TEXT_MAX_W, text))
    w = 2 * L3.TBT_PAD + L3.TBT_ICON + 12.0 + self._l3_turn_distance_slot(unit) + 18.0 + 1.0 + 18.0 + column
    return max(L3.TBT_MIN_W, min(L3.TBT_MAX_W, w))

  def _l3_turn_w(self, guidance, t: float) -> float:
    """The pill's width now: the target, eased over L3.TBT_RESIZE_S when the road or the unit changes."""
    target = self._l3_turn_target_w(guidance)
    prev = self.__dict__.get("_l3_turn_width")
    w = target
    if prev is not None:
      k = 1.0 - math.exp(-max(0.0, t - prev[1]) * 3.0 / L3.TBT_RESIZE_S)
      w = prev[0] + (target - prev[0]) * k
      if abs(target - w) < 0.5:
        w = target
    self.__dict__["_l3_turn_width"] = (w, t)
    return w

  def _l3_turn(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """The coming turn while navigating, fading with view.nav: bare on the right, or in its dark pill at the top centre
    over the camera's picture."""
    guidance, a = view.guidance, view.nav
    if guidance is None or a <= 0.0:
      self.__dict__.pop("_l3_turn_width", None)
      self.__dict__.pop("_l3_road_scroll", None)
      return
    if not getattr(self, "ar_mode", False):
      self.__dict__.pop("_l3_turn_width", None)
      self._l3_turn_bare(view)
      return
    pal = L2.layout2_palette(True)
    after = L2.next_turn(guidance)
    w, h, r = self._l3_turn_w(guidance, view.t), L3.TBT_H, L3.TBT_R
    x0, y0 = L3.DESIGN_W * 0.5 - w * 0.5, _oy(L3.TBT_Y)
    main_w = w
    fill, line = L3.with_alpha(L3.CARD_FILL, a), L3.with_alpha(L3.CARD_LINE, a)
    if after is not None:
      # the next-turn tab first, its top tucked under the pill so only its rounded bottom shows below it
      tx, ty = L3.DESIGN_W * 0.5 - L3.NEXT_TAB_W * 0.5, y0 + h - L3.NEXT_TAB_R  # under the pill's middle
      th = L3.NEXT_TAB_H + L3.NEXT_TAB_R
      self._l2_rounded(tx, ty, L3.NEXT_TAB_W, th, L3.NEXT_TAB_R, fill=L3.with_alpha(L3.CARD_FOOT_FILL, a), line=line,
                       line_width=1.5)
    self._l2_rounded(x0, y0, w, h, r, fill=fill, line=line, line_width=1.5)

    cy = y0 + h * 0.5
    white, muted = L3.with_alpha(L3.WHITE, a), L3.with_alpha(L3.TEXT_MUTED, a)
    x = x0 + L3.TBT_PAD
    self._l2_turn_icon(guidance, x + L3.TBT_ICON * 0.5, cy - 2.0, L3.TBT_ICON, pal, alpha=a)
    x += L3.TBT_ICON + 12.0
    value, unit = L2.format_turn_distance(guidance.turn_distance_m, self.is_metric)
    slot_end = x + self._l3_turn_distance_slot(unit)
    x += self._l3_text(value, x, cy - 2.0, L3.TBT_VALUE_SIZE, white, "semibold", anchor="left", spacing_em=-0.01) + 4.0
    self._l3_text(unit, x, cy + 6.0, L3.TBT_UNIT_SIZE, muted, "regular", anchor="left")
    x = slot_end + 18.0
    self._l2_rect(x, cy - 22.0, 1.0, 40.0, line)
    x += 19.0
    box = max(1.0, x0 + main_w - L3.TBT_PAD - x)
    road, label = L2.turn_road_and_label(guidance)
    if road:
      # a road too long for its column scrolls like the song title, from its start each time the road changes
      scroll = self.__dict__.get("_l3_road_scroll")
      if scroll is None or scroll[0] != road:
        scroll = self.__dict__["_l3_road_scroll"] = (road, view.t)
      self._l3_marquee(road, x, cy - 14.0, L3.TBT_ROAD_SIZE, white, "medium", view.t - scroll[1], box_w=box,
                       fade_color=fill, align="left")
      self._l3_text(self._l3_ellipsize(label, L3.TBT_LABEL_SIZE, "regular", box), x, cy + 16.0,
                    L3.TBT_LABEL_SIZE, muted, "regular", anchor="left")
    else:
      self.__dict__.pop("_l3_road_scroll", None)
      self._l3_text(self._l3_ellipsize(label, L3.TBT_ROAD_SIZE, "medium", box), x, cy - 2.0,
                    L3.TBT_ROAD_SIZE, white, "medium", anchor="left")
    progress = self._l2_view.turn_progress
    if progress is not None:
      bx, bw, by = x0 + r, main_w - 2 * r, y0 + h - 9.0
      self._l2_rounded(bx, by, bw, L3.TBT_BAR_H, L3.TBT_BAR_H * 0.5, fill=L3.with_alpha(L3.TRACK, a))
      done = bw * max(0.0, min(1.0, progress))
      if done >= L3.TBT_BAR_H:
        self._l2_rounded(bx, by, done, L3.TBT_BAR_H, L3.TBT_BAR_H * 0.5, fill=white)
    if after is None:
      return
    code, gap = after
    ncy = y0 + h + L3.NEXT_TAB_H * 0.5
    value, unit = L2.format_turn_distance(gap, self.is_metric)
    side = L3.NEXT_TURN_ICON
    lw = self._l3_measure("다음", L3.NEXT_TURN_LABEL_SIZE, "regular")[0]
    vw = self._l3_measure(value, L3.NEXT_TURN_SIZE, "semibold")[0]
    uw = self._l3_measure(unit, L3.NEXT_TURN_UNIT_SIZE, "regular")[0]
    x = L3.DESIGN_W * 0.5 - (lw + 10.0 + side + 6.0 + vw + 3.0 + uw) * 0.5
    x += self._l3_text("다음", x, ncy, L3.NEXT_TURN_LABEL_SIZE, muted, "regular", anchor="left") + 10.0
    if not self._l2_tbt(code, x + side * 0.5, ncy, side, pal, small=True, alpha=a):
      self._l2_turn_arrow(L2.turn_icon(L2.TBT_COARSE.get(code, 0)), x + side * 0.5, ncy, 0.74 * side / 98.0,
                          L3.with_alpha(pal.fg, a))
    x += side + 6.0
    x += self._l3_text(value, x, ncy, L3.NEXT_TURN_SIZE, white, "semibold", anchor="left") + 3.0
    self._l3_text(unit, x, ncy + 4.0, L3.NEXT_TURN_UNIT_SIZE, muted, "regular", anchor="left")

  def _l3_route(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """The arrival card at the bottom centre while navigating: "도착 5:47 (30분) | 19.9 km" over the route's traffic
    bar, fading with view.nav; an alert takes its place."""
    guidance, a = view.guidance, view.nav * (1.0 - self._l3_alert_low())
    if guidance is None or a <= 0.0:
      return
    x0, y0, w, h = L3.ROUTE_CX - L3.ROUTE_W * 0.5, _oy(L3.ROUTE_Y), L3.ROUTE_W, L3.ROUTE_H
    camera = self._ar_amount()
    self._l3_card(x0, y0, w, h, 0.0, L3.ROUTE_R, a * (1.0 - camera))
    if camera > 0.0:   # no card over the camera's road, only a shade that lets the text be read on a white marking
      self._l3_radial(L3.ROUTE_CX, y0 + h * 0.5, w * 0.62, h * 1.05,
                      [(0.0, L3.with_alpha(L3.BG, 0.66 * a * camera)), (0.6, L3.with_alpha(L3.BG, 0.45 * a * camera)),
                       (1.0, L3.with_alpha(L3.BG, 0.0))], 0.0, 360.0)
    bar = L2.traffic_bar(guidance)
    cy = _oy(L3.ROUTE_TEXT_CY) if bar is not None else y0 + h * 0.5
    if bar is not None:
      self._l2_traffic_bar(bar, x0 + L3.TRAFFIC_X_PAD, _oy(L3.TRAFFIC_Y), w - 2 * L3.TRAFFIC_X_PAD, L3.TRAFFIC_H,
                           L2.layout2_palette(True), alpha=a, ring=L3.CARD_FILL)
    styles = {"label": (L3.ROUTE_LABEL_SIZE, "regular", L3.with_alpha(L3.TEXT_MUTED, a)),
              "value": (L3.ROUTE_VALUE_SIZE, "semibold", L3.with_alpha(L3.WHITE, a)),
              "unit": (L3.ROUTE_UNIT_SIZE, "regular", L3.with_alpha(L3.TEXT_MUTED, a))}
    gaps = {("label", "value"): 7.0, ("value", "unit"): 4.0}
    runs = []
    for run in L2.route_strip_parts(guidance, self.is_metric):
      widths = [self._l3_measure(text, styles[kind][0], styles[kind][1])[0] for text, kind in run]
      steps = [gaps.get((p[1], q[1]), 5.0) for p, q in zip(run, run[1:], strict=False)] + [0.0]
      runs.append((run, widths, steps, sum(widths) + sum(steps)))
    between = 40.0
    x = L3.ROUTE_CX - (sum(r[3] for r in runs) + between * (len(runs) - 1)) * 0.5
    for i, (run, widths, steps, _total) in enumerate(runs):
      if i:
        self._l2_rect(x - between * 0.5, cy - 10.0, 1.0, 20.0, L3.with_alpha(L3.CARD_LINE, a * 2.0))
      for (text, kind), tw, step in zip(run, widths, steps, strict=True):
        size, weight, color = styles[kind]
        self._l3_text(text, x, cy + (1.5 if kind != "value" else 0.0), size, color, weight, anchor="left")
        x += tw + step
      x += between

  def _l3_ellipsize(self, text: str, size: float, weight: str, max_width: float) -> str:
    if not text or self._l3_measure(text, size, weight)[0] <= max_width:
      return text
    low, high = 0, len(text)
    while low < high:
      mid = (low + high + 1) // 2
      if self._l3_measure(text[:mid] + "…", size, weight)[0] <= max_width:
        low = mid
      else:
        high = mid - 1
    return text[:low] + "…"

  def _l3_engage(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    camera = self._ar_amount()
    if camera > 0.0:
      self._ar_engage(state, view, camera)

  def _l3_bsd(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    for side, opacity in (("left", view.bsd_left), ("right", view.bsd_right)):
      if opacity <= 0.0:
        continue
      left = side == "left"
      x = 0.0 if left else L3.DESIGN_W - L3.BSD_W
      edge = 0.0 if left else L3.DESIGN_W
      angles = (-90.0, 90.0) if left else (90.0, 270.0)
      cy = L3.PANEL_H * 0.5
      if view.collision and view.lane_side == side:
        self._l3_radial(edge, cy, *L3.COLLISION_RADII, L3.COLLISION_RADIAL, *angles, opacity)
        self._l3_linear(x, 0.0, L3.BSD_W, L3.PANEL_H, L3.COLLISION_LINEAR, horizontal=True, reverse=not left,
                        alpha=opacity)
      else:
        self._l3_linear(x, 0.0, L3.BSD_W, L3.PANEL_H, L3.BSD_HORIZON_LINEAR, horizontal=True, reverse=not left,
                        alpha=opacity)
        self._l3_radial(edge, cy, *L3.BSD_HORIZON_RADII, L3.BSD_HORIZON_RADIAL, *angles, opacity)

  def _l3_shift(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """The shift light at the top centre (lower while navigating), over the curtain: lit blocks in their
    colour, the dark ones as faint slots (L3.shift_colors), fading out after the rpm drops. Mode 4's alert banner takes
    its place: the light fades as the banner fades in."""
    scene = self._l2_view
    alpha = view.shift_alpha * (1.0 - (scene.alert_opacity if scene.alert is not None and getattr(self, "ar_mode", False) else 0.0))
    if view.shift <= 0 or alpha <= 0.0:
      return
    turn, tab, beside = self._l3_turn_room(view)
    blocks = L3.shift_blocks(L3.shift_cy(turn, tab, max(beside, self._ffsd_light_above())))
    for color, (x, y, w, h) in zip(L3.shift_colors(view.shift, view.t), blocks, strict=True):
      self._l2_rounded(x, _oy(y), w, h, L3.SHIFT_R, fill=L3.with_alpha(color or L3.SHIFT_SLOT, alpha))

  def _l3_arrows(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """Draw the lit lamps over the curtain, sharing one cached SF Symbol for both sides."""
    if not any(view.arrows):
      return
    icon = self._l3_icon_texture("arrowshape_right_fill.png")
    pill = self.__dict__.get("_l3_turn_width")
    turn_width, beside = pill[0] if pill else 0.0, self._l3_turn_room(view)[2]
    for side, lit in zip(("left", "right"), view.arrows, strict=True):
      if not lit:
        continue
      if icon is not None:
        # A negative source width flips the symbol horizontally in raylib.
        src = rl.Rectangle(0, 0, -icon.width if side == "left" else icon.width, icon.height)
        dst = rl.Rectangle(L3.arrow_cx(side, turn_width, beside) - L3.ARROW_W * 0.5, _oy(L3.arrow_cy(beside)) - L3.ARROW_H * 0.5,
                           L3.ARROW_W, L3.ARROW_H)
        rl.draw_texture_pro(icon, src, dst, rl.Vector2(0, 0), 0.0, rl.Color(*L3.ARROW_GREEN))
        continue
      head, (x, y, w, h) = L3.arrow_shape(side, turn_width, beside)
      self._l3_polygon([(px, _oy(py)) for px, py in head], L3.ARROW_GREEN)
      self._l2_rounded(x, _oy(y), w, h, L3.ARROW_SHAFT_R, fill=L3.ARROW_GREEN)

  def _l3_nav_signal(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """Timed navigation signal. Recheck the deadline on draw, even if the last input frame is reused."""
    if self._ffsd_drives(view.t):
      self._ffsd_nav_light(state, view)
      return
    signal = state.nav_signal
    if signal is None:
      return
    seconds = signal.remaining(view.t)
    if not seconds or signal.lamp not in L3.SIGNAL_SLOT:
      return
    self._l3_signal_pill(signal.lamp, seconds, L3.SIGNAL_X, _oy(L3.SIGNAL_CY) - L3.TARGET_SIGNAL_UP * L3.smoothstep(view.target_progress) *
                         (1.0 - self._window_there("left")))

  def _l3_signal_pill(self, lamp: str, seconds: int | None, x: float, cy: float, a: float = 1.0) -> None:
    """x: its left; seconds: None, when nobody knows them: it is only as long as its lamps then."""
    slot, h = L3.SIGNAL_SLOT[lamp], L3.SIGNAL_H
    self._l2_pill(x, cy - h * 0.5, L3.SIGNAL_W if seconds is not None else L3.SIGNAL_LAMPS_W, h, fill=L3.with_alpha(L3.CARD_FILL, a),
                  line=L3.with_alpha(L3.CARD_LINE, a), line_width=1.5)
    color = L3.with_alpha(L3.SIGNAL_RED if slot == 0 else L3.SIGNAL_GREEN, a)
    for i in range(3):
      cx = x + h * 0.5 + i * L3.SIGNAL_STEP
      if i != slot:
        rl.draw_circle_v(rl.Vector2(cx, cy), L3.SIGNAL_R, rl.Color(*L3.with_alpha(L3.SIGNAL_UNLIT, a)))
        continue
      self._l2_ellipse_gradient(cx, cy, 32.0, 32.0, L3.with_alpha(color, 0.55), L3.with_alpha(color, 0.0), 24)
      if slot == 1:
        # The turn pictograms have asymmetric bounds inside their 100 px view box.
        offset = 5.0 if lamp == "left" else -5.0 if lamp == "right" else 2.0
        self._l2_turn_arrow(lamp, cx + offset, cy - 1.5, 0.43, color)
      else:
        rl.draw_circle_v(rl.Vector2(cx, cy), L3.SIGNAL_R, rl.Color(*color))

    if seconds is None:
      return
    self._l2_rect(x + 158.0, cy - 16.0, 1.5, 32.0, L3.with_alpha(L3.STATUS_DIVIDER, a))
    # Keep the timer centred as a group. Reserve space for a third digit without resizing the housing.
    value = str(seconds)
    size = 39.0 if seconds < 100 else 30.0
    width = self._l3_measure(value, size, "semibold_num")[0]
    tx = x + 198.0 - (width + 14.0) * 0.5
    baseline = cy + size * 0.35
    self._l3_text_baseline(value, tx, baseline, size, L3.with_alpha(L3.WHITE, a), "semibold_num")
    self._l3_text_baseline("s", tx + width + 3.0, baseline, 21.0, L3.with_alpha(L3.TEXT_MUTED, a), "medium")

  def _l3_speed(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    self._l3_speed_at(state, view, L3.LEFT_CX, _oy(L3.SPEED_CY), 156.0, 1.0)

  def _l3_speed_at(self, state: ClusterUiState, view: L3.Layout3View, cx: float, cy: float, size: float, alpha: float) -> None:
    """The speed, or the auto hold's lamp where its 0 is. Only a 0 gives way: the speed is there from the first km/h, held or not."""
    metric = bool(getattr(self, "is_metric", True))
    text = L3.speed_text(state, metric)
    held = view.hold_alpha if view.hold is not None and text == "0" else 0.0
    color = L3.OVERSPEED if L3.overspeed(state, metric) else L3.WHITE
    self._l3_text(text, cx, cy, size, L3.with_alpha(color, alpha * (1.0 - held)), "regular", spacing_em=-0.04)
    if held * alpha > 0.0:
      middle = cy + size * (L3_EM_TO_RAYLIB * (L3_ASCENT - 0.5) - L3_DIGIT_H * 0.5)   # of the digits
      self._l3_hold(view.hold, cx, middle, size, alpha * held)

  def _l3_hold(self, hold: L3.HoldLamp, cx: float, cy: float, size: float, alpha: float) -> None:
    """The auto hold's lamp centred at (cx, cy) for a speed of that size, its ring the 2 minutes left, and the time beside it."""
    h = size * L3.HOLD_H
    w = h * L3.HOLD_ASPECT
    tint = L3.HOLD_PARK_RED if hold.parked else L3.HOLD_AMBER if hold.warn else L3.HOLD_GREY
    icon = self._rv_picture("parkingsign_brakesignal.png" if hold.parked else "hold_brakesignal_letter.png")
    if icon is not None:
      rl.draw_texture_pro(icon, rl.Rectangle(0.0, 0.0, float(icon.width), float(icon.height)),
                          rl.Rectangle(cx - w * 0.5, cy - h * 0.5, w, h), rl.Vector2(0.0, 0.0), 0.0, rl.Color(*L3.with_alpha(tint, alpha)))
    if hold.parked:
      return
    self._l3_ring_gauge(cx, cy, h * L3.HOLD_RING_R, h * L3.HOLD_RING_W, hold.fraction, L3.with_alpha(L3.HOLD_TRACK, alpha), L3.with_alpha(tint, alpha))
    self._l3_text(hold.text, cx + w * 0.5 + size * L3.HOLD_GAP, cy, max(L3.HOLD_TEXT_MIN, size * L3.HOLD_TEXT), L3.with_alpha(tint, alpha),
                  "medium", anchor="left")

  def _l3_left(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    self._l3_speed(state, view)
    self._l3_cruise(state, view)

  def _l3_cruise(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """All that is around the speed."""
    metric = bool(getattr(self, "is_metric", True))
    speed = L3.display_speed(state, metric)
    sign = L3.safety_sign(state, metric)
    over = L3.overspeed(state, metric)
    on = L3.cruise_on(state)
    cruise = L3.to_display(state.cruise_kph, metric)
    self._l3_text(str(cruise) if cruise is not None else "--", L3.LEFT_CX, _oy(L3.CRUISE_CY), 52.0,
                  L3.ARROW_GREEN if on else L3.CRUISE_OFF, "medium", spacing_em=-0.02)
    if view.target is not None and view.target_progress > 0.0:
      self._l3_deceleration(*view.target, view.target_progress)

    # 0..200 bar: track, set-speed headroom, speed fill, camera notch, set-speed marker
    x0, w, y, h = L3.LEFT_X, L3.LEFT_W, _oy(L3.BAR_Y), L3.BAR_H
    r = h * 0.5
    self._l2_pill(x0, y, w, h, fill=L3.TRACK)
    spd_x = x0 + w * L3.gauge_fraction(speed)
    set_x = x0 + w * L3.gauge_fraction(cruise)
    if on and cruise is not None and speed < cruise and set_x - spd_x > 0.5:
      head = L3.with_alpha(L3.ACCENT, 0.30)
      body_w = max(0.0, set_x - spd_x - r)
      if body_w > 0.0:
        rl.draw_rectangle_rec(rl.Rectangle(spd_x, y, body_w, h), rl.Color(*head))
      rl.draw_circle_sector(rl.Vector2(spd_x + body_w, y + r), r, -90.0, 90.0, 16, rl.Color(*head))
    if spd_x - x0 > 0.5:
      self._l2_pill(x0, y, max(h, spd_x - x0), h, fill=L3.OVERSPEED if over else L3.ACCENT)
    if sign is not None and sign.limit is not None:
      lim_x = x0 + w * L3.gauge_fraction(sign.limit)
      rl.draw_rectangle_rec(rl.Rectangle(lim_x - 1.75, y + r - 7.0, 3.5, 14.0), rl.Color(*L3.DANGER))
    if cruise is not None:
      marker = L3.WHITE if on else L3.with_alpha(L3.WHITE, 0.24)
      self._l2_rounded(set_x - 2.0, y + r - 7.0, 4.0, 14.0, 1.0, fill=marker)

    ty = _oy(L3.TICK_Y) + 6.0
    for value, fx, anchor in ((0, 0.0, "left"), (50, 0.25, "center"), (100, 0.5, "center"), (150, 0.75, "center"),
                              (200, 1.0, "right")):
      self._l3_text(str(value), x0 + w * fx, ty, 12.0, L3.TICK_TEXT, "medium", anchor=anchor)

    for (px, py, pw, ph), active in zip(L3.pill_rects(), L3.gap_pills(state), strict=True):
      self._l2_pill(px, _oy(py), pw, ph, fill=L3.ACCENT if active else L3.TRACK)

  def _l3_deceleration(self, speed: int, label: str, progress: float) -> None:
    """The adjusted speed and its C4 label above the speed; they fade together and leave the driver's setting as it is."""
    alpha = L3.smoothstep(progress) * (1.0 - self._window_there("left"))   # that window hides the speed under it
    if alpha <= 0.0:
      return
    text, cy = str(speed), _oy(L3.TARGET_CY)
    text_w = self._l3_measure(text, L3.TARGET_SIZE, "medium", -0.02)[0]
    tag_w = self._l3_measure(label, 16.0, "semibold")[0] + 16.0
    x = L3.LEFT_CX - (text_w + L3.TARGET_GAP + tag_w) * 0.5
    self._l3_text(text, x, cy, L3.TARGET_SIZE, L3.with_alpha(L3.WHITE, alpha), "medium", spacing_em=-0.02, anchor="left")
    x += text_w + L3.TARGET_GAP
    self._l2_rounded(x, cy - L3.TARGET_TAG_H * 0.5, tag_w, L3.TARGET_TAG_H, 7.0, fill=L3.with_alpha(L3.TARGET_BADGE, alpha))
    self._l3_text(label, x + tag_w * 0.5, cy, 16.0, L3.over_bg(L3.TARGET_INK, alpha), "semibold")

  def _l3_wheel(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """The steering wheel beside the set speed, turned as the car's own is."""
    icon = self._rv_picture("steeringwheel.png")
    if icon is None:
      return
    d, angle = L3.WHEEL_D, state.steering_angle_deg
    rl.draw_texture_pro(icon, rl.Rectangle(0.0, 0.0, float(icon.width), float(icon.height)),
                        rl.Rectangle(L3.WHEEL_CX, _oy(L3.CRUISE_CY), d, d), rl.Vector2(d * 0.5, d * 0.5),
                        -float(angle) if angle is not None and math.isfinite(angle) else 0.0, rl.Color(*view.wheel))

  def _l3_pedals(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """Draw the brake and accelerator together to the left of the set speed (L3.pedals)."""
    cy = _oy(L3.PEDAL_CY)
    for pedal in L3.pedals(state):
      if pedal.disc is not None:
        self._l3_soft_circle(pedal.cx, cy, L3.PEDAL_R, pedal.disc)
      icon = self._l3_icon_texture(f"navdy_{pedal.name}_pedal.png")
      if icon is None:
        continue
      s = L3.PEDAL_ICON   # Navdy draws both into a square
      rl.draw_texture_pro(icon, rl.Rectangle(0.0, 0.0, float(icon.width), float(icon.height)),
                          rl.Rectangle(pedal.cx - s * 0.5, cy - s * 0.5, s, s), rl.Vector2(0.0, 0.0), 0.0,
                          rl.Color(255, 255, 255, round(255 * pedal.icon_alpha)))

  def _l3_sign(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    metric = bool(getattr(self, "is_metric", True))
    sign, a = view.sign, view.sign_alpha
    if sign is None or a <= 0.0:
      return
    cx, cy = L3.CAM_CX, _oy(L3.SPEED_CY)
    value, unit = L3.distance_text(sign.distance_m, metric)
    big_w, _ = self._l3_measure(value, 48.0, "semibold_num", -0.025)
    unit_w, _ = self._l3_measure(unit, 34.0, "medium")
    gap = 2.0
    under = self._l3_measure(sign.caption, L3.CAPTION_SIZE, "semibold")[0] if sign.caption else 0.0
    bottom = _oy(L3.CAPTION_CY) + 11.0 if sign.caption else _oy(L3.CRUISE_CY) + 20.0
    self._l3_sign_card(cx, cy + (L3.TRI_TOP if sign.style == "caution" else -L3.SIGN_R), bottom,
                       max(2.0 * L3.SIGN_R, 2.0 * L3.TRI_HALF_W if sign.style == "caution" else 0.0, big_w + gap + unit_w, under), a)
    if sign.style == "caution":
      self._l3_caution(sign, cx, cy, a)
    else:
      self._l3_round_sign(sign, cx, cy, a)
    x = cx - (big_w + gap + unit_w) * 0.5
    baseline = _oy(L3.CRUISE_CY) + (L3_ASCENT - 0.5) * 48.0 * L3_EM_TO_RAYLIB
    white = L3.over_bg(L3.WHITE, a)
    x += self._l3_text_baseline(value, x, baseline, 48.0, white, "semibold_num", -0.025) + gap
    self._l3_text_baseline(unit, x, baseline, 34.0, white, "medium")
    if sign.caption:
      self._l3_text(sign.caption, cx, _oy(L3.CAPTION_CY), L3.CAPTION_SIZE, L3.over_bg(L3.TEXT_MUTED, a), "semibold")

  @staticmethod
  def _l3_weight(text: str) -> str:
    return "bold" if all(ord(ch) < 0x80 for ch in text) else "semibold"

  def _l3_fit_text(self, text: str, cx: float, cy: float, size: float, max_w: float, color) -> None:
    """A label shrunk until it fits max_w."""
    weight = self._l3_weight(text)
    width, _ = self._l3_measure(text, size, weight, -0.02)
    if width > max_w > 0.0:
      size *= max_w / width
    self._l3_text(text, cx, cy, size, color, weight, spacing_em=-0.02)

  def _l3_round_sign(self, sign: L3.SafetySign, cx: float, cy: float, a: float) -> None:
    ring = L3.INFO_RING if sign.style == "info" else L3.SIGN_RING
    rl.draw_circle_v(rl.Vector2(cx, cy), L3.SIGN_R, rl.Color(*L3.over_bg(ring, a)))
    inner = L3.SIGN_R - L3.SIGN_RING_W
    rl.draw_circle_v(rl.Vector2(cx, cy), inner, rl.Color(*L3.over_bg(L3.WHITE, a)))
    ink = L3.over_bg(L3.SIGN_TEXT, a)
    if sign.style == "limit":
      text = str(sign.limit)
      self._l3_text(text, cx, cy, L3.limit_font_size(text), ink, "bold", spacing_em=-0.05)
      return
    if not sign.label:   # a pictogram alone, large
      if sign.icon == "signal":
        self._l3_signal_icon(cx, cy, 0.92, a)
      elif sign.icon == "camera":
        self._l3_camera_icon(cx, cy, 1.9, a)
      return
    if sign.icon:        # a small pictogram over the label, as TMAP's enforcement signs
      if sign.icon == "camera":
        self._l3_camera_icon(cx, cy - 21.0, 1.0, a)
      else:
        self._l3_signal_icon(cx, cy - 21.0, 0.55, a)
      size = 34.0 if len(sign.label) <= 3 and self._l3_weight(sign.label) == "bold" else 26.0
      self._l3_fit_text(sign.label, cx, cy + 14.0, size, 2.0 * math.sqrt(inner ** 2 - 26.0 ** 2) - 8.0, ink)
    else:                # a label alone ("P", "LPG", "터널")
      size = 64.0 if len(sign.label) == 1 else 36.0 if len(sign.label) <= 3 else 28.0
      self._l3_fit_text(sign.label, cx, cy, size, 2.0 * inner - 16.0, ink)

  def _l3_polygon(self, points, color) -> None:
    n = len(points)
    center = (sum(p[0] for p in points) / n, sum(p[1] for p in points) / n)
    self._l2_fan(center, list(points), color, [color] * n)

  def _l3_round_triangle(self, cx: float, cy: float, inset: float, radius: float, color) -> None:
    """The warning triangle shrunk by inset, its corners rounded by radius (the inner triangle grown by radius)."""
    pts = L3.triangle_points(cx, cy, inset + radius)
    self._l3_polygon(pts, color)
    self._l2_begin(6)
    for i in range(3):
      (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % 3]
      length = math.hypot(x2 - x1, y2 - y1) or 1.0
      nx, ny = (y2 - y1) / length, -(x2 - x1) / length   # outward for this winding (apex, right, left)
      q1, q2 = (x1 + nx * radius, y1 + ny * radius), (x2 + nx * radius, y2 + ny * radius)
      _emit_tri((x1, y1), (x2, y2), q2, color, color, color)
      _emit_tri((x1, y1), q2, q1, color, color, color)
    rl.rl_end()
    for x, y in pts:
      rl.draw_circle_v(rl.Vector2(x, y), radius, rl.Color(*color))

  def _l3_caution(self, sign: L3.SafetySign, cx: float, cy: float, a: float) -> None:
    self._l3_round_triangle(cx, cy, 0.0, 9.0, L3.over_bg(L3.SIGN_RING, a))
    inset = 11.0
    self._l3_round_triangle(cx, cy, inset, 4.0, L3.over_bg(L3.CAUTION_FILL, a))
    ink = L3.over_bg(L3.SIGN_INK, a)
    if sign.icon == "bump":
      self._l3_bump_icon(cx, cy + 22.0, a)
    elif sign.icon == "signal_v":
      self._l3_signal_icon(cx, cy + 12.0, 0.62, a, vertical=True)
    elif sign.icon == "!":
      top = cy - 22.0 if sign.label else cy - 14.0
      self._l2_rounded(cx - 4.0, top - 16.0, 8.0, 26.0, 4.0, fill=ink)
      rl.draw_circle_v(rl.Vector2(cx, top + 18.0), 4.5, rl.Color(*ink))
    if sign.label:
      y = cy + 30.0
      self._l3_fit_text(sign.label, cx, y, 22.0, L3.triangle_width_at(cx, cy, y - 9.0, inset + 4.0) - 6.0, ink)

  def _l3_camera_icon(self, cx: float, cy: float, scale: float, a: float) -> None:
    """A video camera, as TMAP's enforcement signs: a body with two lenses and a lens hood to the right."""
    bw, bh = 26.0 * scale, 17.0 * scale
    x = cx - (bw + 8.0 * scale) * 0.5
    self._l2_rounded(x, cy - bh * 0.5, bw, bh, 3.0 * scale, fill=L3.over_bg(L3.SIGN_INK, a))
    hood = x + bw - 1.0
    self._l3_polygon(((hood, cy - 2.5 * scale), (hood + 9.0 * scale, cy - 8.0 * scale),
                      (hood + 9.0 * scale, cy + 8.0 * scale), (hood, cy + 2.5 * scale)), L3.over_bg(L3.SIGN_INK, a))
    white = rl.Color(*L3.over_bg(L3.WHITE, a))
    for fx in (0.32, 0.68):
      rl.draw_circle_v(rl.Vector2(x + bw * fx, cy), 3.4 * scale, white)

  def _l3_signal_icon(self, cx: float, cy: float, scale: float, a: float, vertical: bool = False) -> None:
    """A traffic light: red, amber and green lamps in a dark housing."""
    long_, short = 84.0 * scale, 34.0 * scale
    w, h = (short, long_) if vertical else (long_, short)
    self._l2_rounded(cx - w * 0.5, cy - h * 0.5, w, h, short * 0.5, fill=L3.over_bg(L3.SIGN_INK, a))
    for i, lamp in enumerate(L3.SIGNAL_LAMPS):
      offset = (i - 1) * long_ * 0.3
      pos = rl.Vector2(cx, cy + offset) if vertical else rl.Vector2(cx + offset, cy)
      rl.draw_circle_v(pos, short * 0.31, rl.Color(*L3.over_bg(lamp, a)))

  def _l3_bump_icon(self, cx: float, base: float, a: float) -> None:
    """A speed bump: a hump on the road line."""
    ink = L3.over_bg(L3.SIGN_INK, a)
    rx, ry, n = 30.0, 22.0, 20
    arc = [(cx + rx * math.cos(math.pi * i / n), base - ry * math.sin(math.pi * i / n)) for i in range(n + 1)]
    self._l2_fan((cx, base), arc, ink, [ink] * len(arc))
    rl.draw_rectangle_rec(rl.Rectangle(cx - 44.0, base, 88.0, 5.0), rl.Color(*ink))

  def _l3_clock(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    """The top-right status row, right to left: the clock, the outside temperature, the fuel, dividers between. It steps back
    while a turn stands under it."""
    cy = _oy(L3.CLOCK_CY)
    x = L3.CLOCK_RIGHT
    reverse = self.__dict__.get("_rv_view")
    under = self._l3_turn_room(view)[2] * (1.0 - self._l3_turn_on_top()) * (reverse.driving if reverse is not None and reverse.progress > 0.0 else 1.0)
    a = 1.0 - (1.0 - L3.TURN_STATUS) * under
    white = L3.with_alpha(L3.WHITE, a)
    x -= self._l3_status_text(L3.clock_text(self._l3_epoch()), x, cy, white)
    temp = L3.outside_temp_text(state)
    if temp is not None:
      x = self._l3_status_divider(x, cy, a)
      x -= self._l3_status_text(temp, x, cy, white) + L3.STATUS_ICON_GAP
      thermo = self._l3_icon_texture("thermometer_medium.png")
      if thermo is not None:
        w = L3.STATUS_ICON_H * thermo.width / thermo.height
        rl.draw_texture_pro(thermo, rl.Rectangle(0.0, 0.0, float(thermo.width), float(thermo.height)),
                            rl.Rectangle(x - w, cy - L3.STATUS_ICON_H * 0.5, w, L3.STATUS_ICON_H), rl.Vector2(0.0, 0.0),
                            0.0, rl.Color(*L3.with_alpha(L3.STATUS_ICON, a)))
        x -= w
    fuel = L3.fuel_percent(state)
    if fuel is not None:
      x = self._l3_status_divider(x, cy, a)
      level = L3.fuel_ring_color(fuel)
      level = white if level == L3.WHITE else level
      x -= self._l3_status_text(L3.fuel_text(fuel), x, cy, level) + L3.STATUS_ICON_GAP
      self._l3_fuel(x - L3.FUEL_D * 0.5, cy, fuel, level, a)

  def _l3_status_text(self, text: str, right: float, cy: float, color) -> float:
    return self._l3_text(text, right, cy, L3.STATUS_SIZE, color, "regular", anchor="right", spacing_em=0.03)

  def _l3_status_divider(self, x: float, cy: float, a: float = 1.0) -> float:
    """A thin vertical line STATUS_GAP left of x; returns the x STATUS_GAP left of it."""
    x -= L3.STATUS_GAP + L3.STATUS_DIVIDER_W
    rl.draw_rectangle_rec(rl.Rectangle(x, cy - L3.STATUS_DIVIDER_H * 0.5, L3.STATUS_DIVIDER_W, L3.STATUS_DIVIDER_H),
                          rl.Color(*L3.with_alpha(L3.STATUS_DIVIDER, a)))
    return x - L3.STATUS_GAP

  def _l3_fuel(self, cx: float, cy: float, percent: float, level, a: float) -> None:
    """fuelpump.circle with its ring as a progress bar: a dim full track, the level clockwise from 12 o'clock."""
    outer = L3.FUEL_D * 0.5
    self._l3_ring_gauge(cx, cy, outer, L3.FUEL_RING_W, percent / 100.0, L3.with_alpha(L3.FUEL_TRACK, a), level)
    pump = self._l3_icon_texture("fuelpump_circle_pump.png")
    if pump is not None:
      rl.draw_texture_pro(pump, rl.Rectangle(0.0, 0.0, float(pump.width), float(pump.height)),
                          rl.Rectangle(cx - outer, cy - outer, L3.FUEL_D, L3.FUEL_D), rl.Vector2(0.0, 0.0), 0.0,
                          rl.Color(*L3.with_alpha(L3.STATUS_ICON, a)))

  def _l3_ring_gauge(self, cx: float, cy: float, outer: float, width: float, fraction: float, track, color) -> None:
    """A symbol's ring as a progress bar: a dim full track, the level clockwise from 12 o'clock."""
    inner, centre, colour = outer - width, rl.Vector2(cx, cy), rl.Color(*color)
    whole = max(48, int(outer * 2.0))
    rl.draw_ring(centre, inner, outer, 0.0, 360.0, whole, rl.Color(*track))
    sweep = 360.0 * fraction
    if sweep <= 0.0:
      return
    rl.draw_ring(centre, inner, outer, -90.0, -90.0 + sweep, max(2, int(math.ceil(sweep / 360.0 * max(60, whole)))), colour)
    if sweep < 360.0 and color[3] == 255:   # round ends, as the Navdy gauge's arc; not while it fades, where they would lie over it
      mid = (inner + outer) * 0.5
      for angle in (-90.0, -90.0 + sweep):
        a = math.radians(angle)
        rl.draw_circle_v(rl.Vector2(cx + mid * math.cos(a), cy + mid * math.sin(a)), width * 0.5, colour)

  def _l3_icon_texture(self, name: str):
    """An SF Symbol PNG from assets/images, loaded once; None (drawn without it) if it cannot be loaded."""
    icons = self.__dict__.setdefault("_l3_icons", {})
    if name in icons:
      return icons[name]
    texture = None
    path = ICON_DIR / name
    try:
      if path.exists():
        texture = rl.load_texture(str(path))
        if texture.id <= 0:
          texture = None
        else:
          rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    except Exception as exc:
      print(f"layout 3 icon {name} load failed: {exc}")
      texture = None
    icons[name] = texture
    return texture

  def _l3_epoch(self) -> float | None:
    return None   # now (tests pin a time)

  def _l3_music(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    song = L3.music(state)
    if song is None:
      return
    top, k = L3.music_place(self._l3_turn_room(view)[2])
    if (small := self._ar_map_amount()) > 0.0:   # the map of cluster_ar_draw has its place
      self._ar_music(state, view, song, small, top, k)
      return
    title, artist = song
    cx, size = L3.MUSIC_CX, L3.COVER * k
    x, y = cx - size * 0.5, top
    for i, spread in enumerate((18.0, 12.0, 7.0, 3.0)):  # box-shadow: 0 14px 36px rgba(0,0,0,0.55)
      self._l2_rounded(x - spread, y + 14.0 - spread, size + 2 * spread, size + 2 * spread, 16.0 + spread,
                       fill=(0, 0, 0, 22 + 10 * i))
    texture = self._l3_cover_texture(state.phone_media)
    if texture is not None:
      rl.draw_texture_pro(texture, rl.Rectangle(0, 0, texture.width, texture.height), rl.Rectangle(x, y, size, size),
                          rl.Vector2(0, 0), 0.0, rl.WHITE)
    else:
      self._l3_placeholder_cover(x, y, size)
    self._l2_rounded(x, y, size, size, 16.0, line=L3.COVER_LINE, line_width=1.0)
    self._l3_marquee(title, cx, top + (L3.TITLE_CY - L3.COVER_Y) * k, L3.TITLE_SIZE * k, L3.WHITE, "semibold", view.t)
    self._l3_marquee(artist, cx, top + (L3.ARTIST_CY - L3.COVER_Y) * k, L3.ARTIST_SIZE * k, L3.TEXT_MUTED, "regular", view.t)

  def _l3_placeholder_cover(self, x, y, size) -> None:
    top, bottom = (51, 65, 85, 255), (15, 23, 42, 255)   # #334155 -> #0F172A
    self._l2_rounded(x, y, size, size, 16.0, fill=bottom)
    self._l3_linear(x + 6.0, y + 6.0, size - 12.0, size - 12.0, ((0.0, top), (1.0, bottom)), horizontal=False)
    self._l2_rounded(x + 16.0, y + 16.0, size - 32.0, size - 32.0, 18.0, line=(226, 232, 240, 56), line_width=2.2)
    # a note: head and stem
    rl.draw_circle_v(rl.Vector2(x + size * 0.44, y + size * 0.66), size * 0.07, rl.Color(226, 232, 240, 230))
    rl.draw_rectangle_rec(rl.Rectangle(x + size * 0.44 + size * 0.055, y + size * 0.30, size * 0.03, size * 0.37),
                          rl.Color(226, 232, 240, 230))
    rl.draw_rectangle_rec(rl.Rectangle(x + size * 0.44 + size * 0.055, y + size * 0.30, size * 0.12, size * 0.04),
                          rl.Color(226, 232, 240, 230))

  def _l3_marquee(self, text: str, x: float, cy: float, size: float, color, weight: str, t: float, *,
                  box_w: float = L3.MUSIC_W, fade_color=L3.BG, align: str = "center") -> None:
    """A line in a box box_w wide, centred on x (align "center") or starting at x ("left"); wider than the box it
    scrolls (L3.marquee), clipped to the box with fade_color fading its ends; None: over a picture, where only the text may fade."""
    if not text:
      return
    width, _ = self._l3_measure(text, size, weight)
    offset = L3.marquee(width, box_w, t)
    left = x - box_w * 0.5 if align == "center" else x
    if offset is None:
      self._l3_text(text, x, cy, size, color, weight, anchor="center" if align == "center" else "left")
      return
    sx, sy = self._l3_scale
    mx, my = self.__dict__.get("_l3_moved", (0.0, 0.0))
    line_h, fade = size * 1.3, box_w * 0.07             # the design's 7% fade at both ends of a scrolling line
    if fade_color is None:
      ends = [fade * i / L3.MARQUEE_FADES for i in range(L3.MARQUEE_FADES + 1)]
      cuts = [round((left + mx + d) * sx) for d in (*ends, *(box_w - d for d in reversed(ends)))]
      for i, (x0, x1) in enumerate(zip(cuts, cuts[1:], strict=False)):
        if x1 <= x0:
          continue
        strong = min(1.0, (min(i, len(cuts) - 2 - i) + 0.5) / L3.MARQUEE_FADES)
        rl.begin_scissor_mode(x0, int(round((cy + my - line_h * 0.5) * sy)), x1 - x0, int(round(line_h * sy)))
        try:
          for start in (left + offset, left + offset + width + L3.MARQUEE_GAP):
            self._l3_text(text, start, cy, size, L3.with_alpha(color, strong), weight, anchor="left")
        finally:
          rl.end_scissor_mode()
      return
    rl.begin_scissor_mode(int(round((left + mx) * sx)), int(round((cy + my - line_h * 0.5) * sy)),
                          int(round(box_w * sx)), int(round(line_h * sy)))
    try:
      self._l3_text(text, left + offset, cy, size, color, weight, anchor="left")
      self._l3_text(text, left + offset + width + L3.MARQUEE_GAP, cy, size, color, weight, anchor="left")
      bg = fade_color
      self._l3_linear(left, cy - line_h * 0.5, fade, line_h, ((0.0, bg), (1.0, L3.with_alpha(bg, 0.0))), True)
      self._l3_linear(left + box_w - fade, cy - line_h * 0.5, fade, line_h,
                      ((0.0, L3.with_alpha(bg, 0.0)), (1.0, bg)), True)
    finally:
      rl.end_scissor_mode()

  def _l3_cover_texture(self, media):
    """The phone's album art at the cover's size with its 16 px corners, kept until the art changes."""
    art = media.art_base64 if media is not None else ""
    if not art:
      return None
    art_hash = media.art_hash or str(hash(art))
    cached = self.__dict__.get("_l3_cover")
    if cached is not None and cached[0] == art_hash:
      return cached[1]
    if cached is not None and cached[1] is not None:
      flush = getattr(rl, "rl_draw_render_batch_active", None)
      if flush is not None:
        flush()
      rl.unload_texture(cached[1])
    texture = None
    try:
      from cluster_renderer import decode_phone_media_art_base64
    except ModuleNotFoundError:
      from openpilot.selfdrive.carrot.cluster.cluster_renderer import decode_phone_media_art_base64
    image = None
    try:
      image, _error = self._load_phone_media_art_image(decode_phone_media_art_base64(art), media.art_mime)
      if self._is_image_valid(image):
        side = int(L3.COVER)
        if image.width != side or image.height != side:
          rl.image_resize(image, side, side)
        self._apply_rounded_image_alpha(image, 16)
        texture = rl.load_texture_from_image(image)
        if not self._is_texture_valid(texture):
          rl.unload_texture(texture)
          texture = None
        else:
          rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    except Exception as exc:
      print(f"Layout 3 cover failed: {exc}")
      texture = None
    finally:
      if image is not None and self._is_image_valid(image):
        rl.unload_image(image)
    self.__dict__["_l3_cover"] = (art_hash, texture)
    return texture

  def _l3_curtain(self, state: ClusterUiState, view: L3.Layout3View) -> None:
    side = view.lane_side
    if side is None or not self._ar_curtain(view.collision):
      return
    left = side == "left"
    if view.collision:
      x0 = 0.0 if left else L3.DESIGN_W * 0.5
      body, bar = L3.collision_bar_stops(view.pulse)
      self._l3_linear(x0, 0.0, L3.DESIGN_W * 0.5, 76.0, body, horizontal=False)
      rl.draw_rectangle_rec(rl.Rectangle(x0, 0.0, L3.DESIGN_W * 0.5, 6.0), rl.Color(*bar))
      return
    length, alpha = L3.ambient_span(view.lane_phase)
    if length < 2.0 or alpha <= 0.005:
      return
    mid = L3.DESIGN_W * 0.5
    x0 = mid - length if left else mid
    body, edge = L3.curtain_stops(L3.LANE_CHANGE, alpha)
    # while it grows, its leading tip feathers in over min(35%, 90 px); the centre end stays solid
    feather = length * min(0.35, 90.0 / length) if length < 956.0 else 0.0
    tip = x0 if left else x0 + length

    def ramp(px: float) -> float:
      if feather <= 0.0:
        return 1.0
      return max(0.0, min(1.0, abs(px - tip) / feather))

    xs = sorted({x0, x0 + length, *([tip + feather if not left else tip + feather] if left else [tip - feather])})
    xs = [px for px in xs if x0 - 1e-6 <= px <= x0 + length + 1e-6]
    ys_body = sorted({0.0, *(f * L3.CURTAIN_H for f, _ in body)})
    self._l3_grid(xs, ys_body, lambda px, py: L3.with_alpha(L3.stop_color(body, py / L3.CURTAIN_H), ramp(px)))
    self._l3_grid(xs, [0.0, 4.0], lambda px, py: L3.with_alpha(L3.stop_color(edge, py / 4.0), ramp(px)))
