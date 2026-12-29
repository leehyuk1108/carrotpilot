"""Raylib drawing for the reversing screen (cluster_reverse.py), mixed into ClusterUiRenderer next to layout 3."""
from __future__ import annotations

import pyray as rl

try:
  import cluster_layout3 as L3
  import cluster_reverse as RV
  from cluster_models import ClusterUiState
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_reverse as RV
  from openpilot.selfdrive.carrot.cluster.cluster_models import ClusterUiState


def half_degrees(deg: float) -> float:
  """What the sensor trembles is no new picture."""
  return round(2.0 * deg) * 0.5


class ReverseDrawMixin:
  def _draw_reverse(self, state: ClusterUiState, view: RV.ReverseView, layout: L3.Layout3View) -> None:
    self._l3_speed(state, layout)
    a = view.alpha
    if a <= 0.0:
      return
    car = RV.top_car(state)
    self._l3_radial(RV.CAR_CX, RV.GROUND_CY, RV.GROUND_RX, RV.GROUND_RY, RV.GROUND_STOPS, 0.0, 360.0, a, 56)
    if view.steer_deg is not None:
      for strip in RV.guide_strips(half_degrees(view.steer_deg), car, a):
        self._l2_strip(*strip)
    self._rv_sides(layout, a)
    self._rv_car(car, a)
    if view.rear is not None:
      for strip in RV.sensor_strips(view.zones, a * view.rear_alpha):
        self._l2_strip(*strip)
    self._rv_words(state, view)

  def _rv_words(self, state: ClusterUiState, view: RV.ReverseView, x: float = 0.0, y: float = 0.0) -> None:
    """What stands around the car; the steering wheel so far to the right of its place, the gear and the warnings so far below theirs."""
    a = view.alpha
    if view.rear is not None:
      self._rv_distance(view.rear, a * view.rear_alpha)
    if view.steer_deg is not None:
      self._rv_moved(x, 0.0, lambda: self._rv_wheel(view.steer_deg, a))
    self._rv_moved(0.0, y, lambda: self._rv_left(state, a))

  def _rv_left(self, state: ClusterUiState, a: float) -> None:
    self._rv_gear(RV.gear_slot(state), a)
    for i, text in enumerate(RV.warnings(state)):
      self._rv_warning(text, RV.WARN_CY + i * RV.WARN_STEP, a)

  def _rv_moved(self, x: float, y: float, draw) -> None:
    """Draws it this much to the right and down; _l3_marquee, which cuts its text off itself, has to know of it."""
    if x == 0.0 == y:
      draw()
      return
    self.__dict__["_l3_moved"] = x, y
    rl.rl_push_matrix()
    rl.rl_translatef(x, y, 0.0)
    try:
      draw()
    finally:
      rl.rl_pop_matrix()
      self.__dict__["_l3_moved"] = 0.0, 0.0

  def _rv_sides(self, layout: L3.Layout3View, a: float) -> None:
    for x, start, on in ((-RV.SIDE_X, 90.0, layout.bsd_left), (RV.SIDE_X, -90.0, layout.bsd_right)):
      if on > 0.0:   # the half circle away from the car
        self._l3_radial(RV.CAR_CX + x, RV.SIDE_CY, RV.SIDE_RX, RV.SIDE_RY, RV.SIDE_STOPS, start, start + 180.0, a * on, 24)

  def _rv_picture(self, name: str):
    """A picture drawn at half its size or less: with mipmaps, so its fine lines do not sparkle."""
    pictures = self.__dict__.setdefault("_rv_pictures", set())
    texture = self._l3_icon_texture(name)
    if texture is not None and name not in pictures:
      pictures.add(name)
      rl.gen_texture_mipmaps(texture)
      rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_TRILINEAR)
    return texture

  def _rv_car(self, car: RV.TopCar, a: float) -> None:
    texture = self._rv_picture(car.picture)
    if texture is None:
      w = 2.0 * car.half_width_m * RV.CAR_LEN / car.length_m
      self._l3_soft_rounded(RV.CAR_CX - w * 0.5, RV.CAR_TOP, w, RV.CAR_LEN, w * 0.3, fill=L3.with_alpha(RV.CAR_TINT, a))
      return
    w = texture.width * RV.CAR_LEN / texture.height
    rl.draw_texture_pro(texture, rl.Rectangle(0.0, 0.0, float(texture.width), float(texture.height)),
                        rl.Rectangle(RV.CAR_CX - w * 0.5, RV.CAR_TOP, w, RV.CAR_LEN), rl.Vector2(0.0, 0.0), 0.0,
                        rl.Color(*L3.with_alpha(RV.CAR_TINT, a)))

  def _rv_distance(self, rear, a: float) -> None:
    text = RV.distance_text(rear, bool(getattr(self, "is_metric", True)))
    if text is None:
      return
    color = L3.with_alpha(RV.distance_color(rear), a)
    value_w = self._l3_measure(text[0], RV.VALUE_SIZE, "semibold_num", -0.02)[0]
    unit_w = self._l3_measure(text[1], RV.UNIT_SIZE, "medium")[0]
    x = RV.CAR_CX - (value_w + RV.UNIT_GAP + unit_w) * 0.5
    base = RV.VALUE_CY + RV.VALUE_SIZE * 0.36
    self._l3_text_baseline(text[0], x, base, RV.VALUE_SIZE, color, "semibold_num", spacing_em=-0.02)
    self._l3_text_baseline(text[1], x + value_w + RV.UNIT_GAP, base, RV.UNIT_SIZE, color, "medium")

  def _rv_wheel(self, steer_deg: float, a: float) -> None:
    side, degrees = RV.steering_text(steer_deg)
    straight = not degrees
    texture = self._rv_picture("steeringwheel.png")
    if texture is not None:
      d = RV.WHEEL_D
      rl.draw_texture_pro(texture, rl.Rectangle(0.0, 0.0, float(texture.width), float(texture.height)),
                          rl.Rectangle(RV.WHEEL_CX, RV.WHEEL_CY, d, d), rl.Vector2(d * 0.5, d * 0.5), -steer_deg,
                          rl.Color(*L3.with_alpha(L3.WHITE, a * (0.55 if straight else 0.92))))
    muted, white = L3.with_alpha(L3.TEXT_MUTED, a), L3.with_alpha(L3.WHITE, a)
    if straight:
      self._l3_text(side, RV.WHEEL_CX, RV.WHEEL_TEXT_CY, RV.WHEEL_SIDE_SIZE, muted, "regular")
      return
    side_w = self._l3_measure(side, RV.WHEEL_SIDE_SIZE, "regular")[0]
    deg_w = self._l3_measure(degrees, RV.WHEEL_DEG_SIZE, "semibold")[0]
    x = RV.WHEEL_CX - (side_w + RV.WHEEL_TEXT_GAP + deg_w) * 0.5
    base = RV.WHEEL_TEXT_CY + RV.WHEEL_DEG_SIZE * 0.36
    self._l3_text_baseline(side, x, base, RV.WHEEL_SIDE_SIZE, muted, "regular")
    self._l3_text_baseline(degrees, x + side_w + RV.WHEEL_TEXT_GAP, base, RV.WHEEL_DEG_SIZE, white, "semibold")

  def _rv_gear(self, current: str, a: float) -> None:
    for i, gear in enumerate(RV.GEARS):
      x = L3.LEFT_CX + (i - (len(RV.GEARS) - 1) * 0.5) * RV.GEAR_STEP
      on = gear == current
      if on:
        self._l3_soft_rounded(x - RV.GEAR_PILL_W * 0.5, RV.GEAR_CY - RV.GEAR_PILL_H * 0.5, RV.GEAR_PILL_W, RV.GEAR_PILL_H,
                              RV.GEAR_PILL_R, fill=L3.with_alpha(L3.WHITE, a))
      self._l3_text(gear, x, RV.GEAR_CY, RV.GEAR_SIZE, L3.with_alpha(RV.GEAR_INK if on else L3.CRUISE_OFF, a), "semibold")

  def _rv_warning(self, text: str, cy: float, a: float) -> None:
    text_w = self._l3_measure(text, RV.WARN_SIZE, "semibold")[0]
    w = RV.WARN_PAD * 2.0 + RV.WARN_DOT + 10.0 + text_w
    x, red = L3.LEFT_CX - w * 0.5, L3.with_alpha(L3.DANGER, a)
    self._l3_soft_rounded(x, cy - RV.WARN_H * 0.5, w, RV.WARN_H, RV.WARN_H * 0.5, fill=L3.with_alpha(L3.DANGER, 0.2 * a),
                          line=L3.with_alpha(L3.DANGER, 0.7 * a), line_w=1.5)
    self._l3_soft_circle(x + RV.WARN_PAD + RV.WARN_DOT * 0.5, cy, RV.WARN_DOT * 0.5, red)
    self._l3_text(text, x + RV.WARN_PAD + RV.WARN_DOT + 10.0, cy, RV.WARN_SIZE, L3.with_alpha(L3.WHITE, a), "semibold",
                  anchor="left")
