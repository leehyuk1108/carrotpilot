"""Small ccNC-style card for the current vehicle maneuver on the comma 4."""
import pyray as rl

from openpilot.selfdrive.ui.can_vnavi import Guidance
from openpilot.system.ui.lib.text_measure import measure_text_cached

_LABELS = {1: '좌회전', 2: '우회전', 3: '왼쪽 분기', 4: '오른쪽 분기', 7: '유턴'}


def _arrow(turn, x, y, scale):
  mint = rl.Color(42, 244, 204, 255)
  left = turn in (1, 3)

  def point(u, v):
    return rl.Vector2(x + (54 - u if left else u) * scale, y + v * scale)

  def head(a, b, c):
    # Raylib only draws counterclockwise triangles. Mirroring reverses winding.
    if left:
      b, c = c, b
    rl.draw_triangle(a, b, c, mint)

  if turn == 7:
    rl.draw_line_ex(point(40, 51), point(40, 19), 10 * scale, mint)
    rl.draw_ring(point(27, 19), 8 * scale, 18 * scale, 180, 360, 18, mint)
    rl.draw_line_ex(point(14, 19), point(14, 34), 10 * scale, mint)
    head(point(0, 31), point(14, 51), point(28, 31))
  elif turn in (3, 4):
    rl.draw_line_ex(point(13, 51), point(13, 41), 12 * scale, mint)
    rl.draw_ring(point(26, 41), 7 * scale, 19 * scale, 315 if left else 180, 360 if left else 225, 8, mint)
    rl.draw_line_ex(point(16.8, 31.8), point(37, 11.6), 12 * scale, mint)
    head(point(23, 4), point(49, 30), point(49, 4))
  else:
    rl.draw_line_ex(point(11, 51), point(11, 26), 12 * scale, mint)
    rl.draw_ring(point(20, 26), 3 * scale, 15 * scale, 270 if left else 180, 360 if left else 270, 10, mint)
    rl.draw_line_ex(point(20, 17), point(30, 17), 12 * scale, mint)
    head(point(28, 2), point(28, 32), point(51, 17))


def draw_guidance(rect, font, guide: Guidance, compact: bool):
  # The traffic-light timer ends near x=340. JetLink/eGPU ends at y=50
  # and the right blind-spot icon starts at y=100.
  scale = min(.70 if compact else 1., (rect.width - 350) / 181)
  if scale < .65:
    return
  x, y = round(rect.x + rect.width - 10 - 181 * scale), int(rect.y + (54 if compact else 10))
  w, h = round(181 * scale), round(62 * scale)
  box = rl.Rectangle(x, y, w, h)
  rl.draw_rectangle_rounded(box, .13, 4, rl.Color(71, 81, 96, 250))
  rl.draw_rectangle_gradient_v(x + 2, y + 1, w - 4, h - 2, rl.Color(86, 99, 116, 255), rl.Color(57, 67, 82, 255))
  rl.draw_rectangle_rounded_lines_ex(box, .13, 4, 1, rl.Color(199, 217, 241, 48))
  _arrow(guide.turn, x + 10 * scale, y + 9 * scale, .8 * scale)

  meters = max(1, round(guide.distance))
  number, unit = (str(meters), 'm') if meters < 1000 else (f'{meters / 1000:.1f}', 'km')
  size = 33 * scale
  unit_width = measure_text_cached(font, unit, 18 * scale).x
  width = measure_text_cached(font, number, size).x
  size *= min(1., (105 * scale - unit_width) / max(1, width))
  width = measure_text_cached(font, number, size).x
  text_x = x + 64 * scale
  rl.draw_text_ex(font, number, rl.Vector2(text_x, y + 19 * scale - size * .58), size, 0, rl.WHITE)
  rl.draw_text_ex(font, unit, rl.Vector2(text_x + width + 4 * scale, y + 14 * scale), 18 * scale, 0, rl.WHITE)
  rl.draw_text_ex(font, _LABELS[guide.turn], rl.Vector2(text_x, y + 36 * scale), 16 * scale, 0, rl.WHITE)
