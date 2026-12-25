"""Raylib drawing for the sport screen (cluster_sport.py), mixed into ClusterUiRenderer next to layout 3."""
from __future__ import annotations

import pyray as rl

try:
  import cluster_layout3 as L3
  import cluster_sport as SP
  from cluster_models import ClusterUiState
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_sport as SP
  from openpilot.selfdrive.carrot.cluster.cluster_models import ClusterUiState


class SportDrawMixin:
  # Only faces and pictures the driving layout has on screen anyway: the first press must not wait for a font.
  def _draw_sport(self, state: ClusterUiState, view: SP.SportView, layout: L3.Layout3View) -> None:
    self._l3_bsd(state, layout)
    self._l3_speed(state)
    a = view.alpha
    if a <= 0.0 or view.gauge is None:
      return
    tone = SP.GLOW[view.phase]
    self._l3_radial(SP.RING_CX, SP.RING_CY, SP.GLOW_RX, SP.GLOW_RY,
                    ((0.0, (*tone, SP.GLOW_ALPHA)), (0.45, (*tone, SP.GLOW_ALPHA // 3)), (1.0, (*tone, 0))), 0.0, 360.0,
                    a * view.glow, 40)
    self._sp_ring(view.gauge, a)
    muted, white = L3.with_alpha(L3.TEXT_MUTED, a), L3.with_alpha(L3.WHITE, a)
    self._l3_text(view.label, SP.RING_CX, SP.LABEL_CY, SP.LABEL_SIZE, muted, "regular")
    self._sp_digits(view.time, SP.RING_CX, SP.TIME_CY, SP.TIME_SIZE, white)
    self._l3_text(view.note, SP.RING_CX, SP.NOTE_CY, SP.NOTE_SIZE, L3.with_alpha((*SP.NOTE_COLORS[view.phase], 255), a),
                  "regular")
    self._sp_pedal("accelerator", SP.GAS_CY, view.gas, L3.PEDAL_ACCEL, a)
    self._sp_pedal("brake", SP.BRAKE_CY, float(view.brake), L3.PEDAL_BRAKE, a)
    rl.draw_rectangle_rec(rl.Rectangle(SP.LINE_X, SP.LINE_TOP, 1.5, SP.LINE_BOTTOM - SP.LINE_TOP),
                          rl.Color(*L3.with_alpha(L3.TRACK, a)))
    for i, row in enumerate(view.rows):
      self._sp_row(row, SP.ROW_CY + i * SP.ROW_STEP, a, a * (SP.DIM if view.dim else 1.0))
    self._l3_text(view.basis, SP.ROW_X, SP.BASIS_CY, SP.BASIS_SIZE, muted, "regular",
                  anchor="left")

  def _sp_ring(self, gauge: SP.Gauge, a: float) -> None:
    for strip in SP.ring_strips(0.0, 1.0, lambda _at: SP.RING_TRACK, a):
      self._l2_strip(*strip)
    if gauge.fraction > 0.002:
      for strip in SP.ring_strips(0.0, gauge.fraction, lambda at: SP.ring_color(at, gauge), a):
        self._l2_strip(*strip)
    last = len(gauge.labels) - 1
    for i, text in enumerate(gauge.labels):
      outer = SP.ring_point(i / last, SP.RING_R - SP.RING_W - SP.TICK_IN)
      inner = SP.ring_point(i / last, SP.RING_R - SP.RING_W - SP.TICK_IN - SP.TICK_LEN)
      hot = L3.with_alpha(L3.SHIFT_RED if i / last >= gauge.hot else SP.TICK, a)
      rl.draw_line_ex(rl.Vector2(*inner), rl.Vector2(*outer), SP.TICK_W, rl.Color(*hot))
      self._l3_text(text, *SP.ring_point(i / last, SP.RING_R - SP.RING_W - SP.TICK_LABEL_IN), SP.TICK_LABEL, hot, "medium")
    self._l3_text(gauge.unit, SP.RING_CX, SP.UNIT_CY, SP.UNIT_SIZE, L3.with_alpha(SP.TICK, a), "regular")

  def _sp_digits(self, text: str, cx: float, cy: float, size: float, color) -> None:
    """A running clock: every digit keeps its place."""
    digit = self._l3_measure("0", size, "regular")[0]
    widths = [digit if ch.isdigit() else self._l3_measure(ch, size, "regular")[0] for ch in text]
    x = cx - sum(widths) * 0.5
    for ch, w in zip(text, widths, strict=True):
      self._l3_text(ch, x + w * 0.5, cy, size, color, "regular")
      x += w

  def _sp_pedal(self, name: str, cy: float, level: float, color, a: float) -> None:
    icon, s = self._l3_icon_texture(f"navdy_{name}_pedal.png"), SP.PEDAL_ICON
    if icon is not None:
      shade = 1.0 if level > 0.02 else L3.PEDAL_ICON_DIM
      rl.draw_texture_pro(icon, rl.Rectangle(0.0, 0.0, float(icon.width), float(icon.height)),
                          rl.Rectangle(SP.PEDAL_X, cy - s * 0.5, s, s), rl.Vector2(0.0, 0.0), 0.0,
                          rl.Color(255, 255, 255, round(255 * shade * a)))
    h = SP.PEDAL_BAR_H
    self._l2_pill(SP.PEDAL_BAR_X, cy - h * 0.5, SP.PEDAL_BAR_W, h, fill=L3.with_alpha(L3.TRACK, a))
    if level > 0.0:
      self._l2_pill(SP.PEDAL_BAR_X, cy - h * 0.5, max(h, SP.PEDAL_BAR_W * level), h, fill=L3.with_alpha(color, a))

  def _sp_row(self, row: SP.Row, cy: float, a: float, value_a: float) -> None:
    self._l3_text(row.label, SP.ROW_X, cy, SP.ROW_LABEL, L3.with_alpha(L3.TEXT_MUTED, a), "regular", anchor="left")
    x, base = SP.ROW_RIGHT, cy + SP.ROW_VALUE * 0.36
    if row.unit:
      x -= SP.ROW_UNIT_W
      self._l3_text_baseline(row.unit, x + SP.ROW_UNIT_GAP, base, SP.ROW_UNIT, L3.with_alpha(L3.TEXT_MUTED, value_a), "regular")
    empty = row.value == SP.NONE
    color = L3.with_alpha(L3.CRUISE_OFF if empty else L3.WHITE, value_a)
    weight = "regular" if empty else "medium"
    w = self._l3_measure(row.value, SP.ROW_VALUE, weight)[0]
    self._l3_text_baseline(row.value, x - w, base, SP.ROW_VALUE, color, weight)
