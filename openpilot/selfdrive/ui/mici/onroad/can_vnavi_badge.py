"""High-visibility top-center ccNC card for the current vehicle maneuver on the comma 4."""
import pyray as rl

from openpilot.selfdrive.ui.can_vnavi import Guidance
from openpilot.system.ui.lib.text_measure import measure_text_cached

_LABELS = {1: '좌회전', 2: '우회전', 3: '왼쪽 분기', 4: '오른쪽 분기', 7: '유턴'}
_CARD_W, _CARD_H = 228, 74
_IMMINENT_M = 150


def _arrow(turn, x, y, scale, accent):
  left = turn in (1, 3)

  def point(u, v):
    return rl.Vector2(x + (54 - u if left else u) * scale, y + v * scale)

  def head(a, b, c):
    # Raylib는 반시계 방향 삼각형만 그리므로 좌측 반전 시 정점 순서를 뒤집는다.
    if left:
      b, c = c, b
    rl.draw_triangle(a, b, c, accent)

  if turn == 7:
    rl.draw_line_ex(point(40, 51), point(40, 19), 10.5 * scale, accent)
    rl.draw_ring(point(27, 19), 8 * scale, 18.5 * scale, 180, 360, 18, accent)
    rl.draw_line_ex(point(14, 19), point(14, 34), 10.5 * scale, accent)
    head(point(0, 31), point(14, 51), point(28, 31))
  elif turn in (3, 4):
    rl.draw_line_ex(point(13, 51), point(13, 41), 12.5 * scale, accent)
    rl.draw_ring(point(26, 41), 7 * scale, 19.5 * scale, 315 if left else 180, 360 if left else 225, 8, accent)
    rl.draw_line_ex(point(16.8, 31.8), point(37, 11.6), 12.5 * scale, accent)
    head(point(23, 4), point(49, 30), point(49, 4))
  else:
    rl.draw_line_ex(point(11, 51), point(11, 26), 12.5 * scale, accent)
    rl.draw_ring(point(20, 26), 3 * scale, 15.5 * scale, 270 if left else 180, 360 if left else 270, 10, accent)
    rl.draw_line_ex(point(20, 17), point(30, 17), 12.5 * scale, accent)
    head(point(28, 2), point(28, 32), point(51, 17))


def draw_guidance(rect, font, guide: Guidance, compact: bool = False):
  # 좌측 운전자 모니터링/MAX 표시와 우측 JETSON/eGPU 배지 사이의 상단 중앙 영역에 크게 배치한다.
  avail_w = rect.width - (264 if compact else 180)
  scale = min(1., avail_w / _CARD_W)
  if scale < .65:
    return
  w, h = round(_CARD_W * scale), round(_CARD_H * scale)
  x, y = round(rect.x + (rect.width - w) * .5), int(rect.y + 8)
  meters = max(1, round(guide.distance))
  imminent = meters <= _IMMINENT_M
  accent = rl.Color(255, 196, 46, 255) if imminent else rl.Color(48, 255, 208, 255)
  rim = rl.Color(255, 190, 40, 240) if imminent else rl.Color(56, 246, 206, 210)
  sub_color = rl.Color(255, 226, 138, 255) if imminent else rl.Color(156, 255, 232, 255)

  # 밝은 낮 하늘 배경에서도 묻히지 않도록 외곽 암부 테두리와 짙은 네이비 패널을 사용한다.
  halo = rl.Rectangle(x - 2, y - 2, w + 4, h + 4)
  box = rl.Rectangle(x, y, w, h)
  rl.draw_rectangle_rounded(halo, .18, 6, rl.Color(0, 0, 0, 165))
  rl.draw_rectangle_rounded(box, .16, 6, rl.Color(14, 22, 34, 248))
  rl.draw_rectangle_gradient_v(x + 2, y + 2, w - 4, h - 4, rl.Color(22, 33, 50, 252), rl.Color(10, 16, 26, 252))
  rl.draw_rectangle_rounded_lines_ex(box, .16, 6, 2, rim)
  _arrow(guide.turn, x + 12 * scale, y + 10 * scale, .98 * scale, accent)

  number, unit = (str(meters), 'm') if meters < 1000 else (f'{meters / 1000:.1f}', 'km')
  size = 42 * scale
  unit_size = 22 * scale
  unit_width = measure_text_cached(font, unit, unit_size).x
  width = measure_text_cached(font, number, size).x
  max_num_w = 136 * scale - unit_width
  size *= min(1., max_num_w / max(1, width))
  width = measure_text_cached(font, number, size).x
  text_x = round(x + 76 * scale)
  num_y = round(y + 24 * scale - size * .56)
  rl.draw_text_ex(font, number, rl.Vector2(text_x, num_y), size, 0, rl.WHITE)
  rl.draw_text_ex(font, unit, rl.Vector2(round(text_x + width + 4 * scale), round(y + 18 * scale)), unit_size, 0, rl.WHITE)
  rl.draw_text_ex(font, _LABELS[guide.turn], rl.Vector2(text_x, round(y + 45 * scale)), 21 * scale, 0, sub_color)
