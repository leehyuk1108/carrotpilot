"""The external computer's badge (Jetson, Mac, phone), as plain as the NOO badge: its name on the color of its state."""
from __future__ import annotations

import pyray as rl

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets.label import gui_label

COLORS = {
  'active': rl.Color(32, 216, 106, 255),
  'ready': rl.Color(255, 255, 255, 255),
  'loading': rl.Color(255, 149, 0, 255),
  'error': rl.Color(255, 86, 74, 255),
}
TEXT_COLOR = rl.Color(8, 24, 14, 255)


def draw_jetlink_badge(status: tuple[str, str] | None, bounds: rl.Rectangle, font_size: int,
                       *, min_width: int = 0, roundness: float = .35, shadow: int = 0, edge: int = 0) -> rl.Rectangle | None:
  """At the right end of `bounds`. Where the state's words do not fit, the name alone: the color tells it, the detail explains.
  `edge`: the width of a dark rim, without which the white badge is lost in a bright sky."""
  if status is None or not status[0] or status[1] not in COLORS:
    return None
  name, _, words = status[0].partition(' ')
  name = 'JETSON' if name.lower() == 'jetson' else name
  pad = round(font_size * .5)
  for text in (f'{name} {words}'.strip(), name):
    font = gui_app.font(FontWeight.SEMI_BOLD if text.isascii() else FontWeight.DISPLAY)
    size = measure_text_cached(font, text, font_size)
    if size.x + 2 * pad <= bounds.width and size.y <= bounds.height:
      break
  else:
    return None
  width = max(min_width, round(size.x + 2 * pad))
  rect = rl.Rectangle(round(bounds.x + bounds.width - width), bounds.y, width, bounds.height)
  if shadow:
    rl.draw_rectangle_rounded(rl.Rectangle(rect.x, rect.y + shadow, rect.width, rect.height), roundness, 8, rl.Color(0, 0, 0, 86))
  if edge:
    rl.draw_rectangle_rounded(rl.Rectangle(rect.x - edge, rect.y - edge, rect.width + 2 * edge, rect.height + 2 * edge),
                              roundness, 8, rl.Color(0, 0, 0, 120))
  rl.draw_rectangle_rounded(rect, roundness, 8, COLORS[status[1]])
  rl.draw_text_ex(font, text, rl.Vector2(round(rect.x + (rect.width - size.x) / 2), round(rect.y + (rect.height - size.y) / 2)), font_size, 0, TEXT_COLOR)
  return rect


def draw_jetlink_detail(text: str, bounds: rl.Rectangle, font_size: int, elapsed: float) -> None:
  if not text:
    return
  weight = FontWeight.MEDIUM if text.isascii() else FontWeight.DISPLAY
  font = gui_app.font(weight)
  padding = 5 if font_size <= 14 else 16
  line_height = measure_text_cached(font, 'Ag', font_size).y + (1 if font_size <= 14 else 2)
  rows = int((bounds.height - 2 * padding) // line_height)
  if rows < 1 or bounds.width <= 2 * padding:
    return
  lines = wrap_text(font, text, font_size, int(bounds.width - 2 * padding))
  if not lines:
    return
  if len(lines) <= rows:   # as tall as its text, and as wide on the big screen
    width = bounds.width if font_size <= 14 else min(bounds.width, max(measure_text_cached(font, line, font_size).x for line in lines) + 2 * padding + 4)
    bounds = rl.Rectangle(bounds.x + bounds.width - width, bounds.y, width, len(lines) * line_height + 2 * padding)
  pages = (len(lines) + rows - 1) // rows
  start = (int(max(0., elapsed) // 4) % pages) * rows
  rl.draw_rectangle_rounded(bounds, min(1., (18. if font_size <= 14 else 40.) / min(bounds.width, bounds.height)), 8, rl.Color(0, 0, 0, 200))
  for row, line in enumerate(lines[start:start + rows]):
    gui_label(rl.Rectangle(bounds.x + padding, bounds.y + padding + row * line_height,
                           bounds.width - 2 * padding, line_height), line, font_size, rl.WHITE, weight, elide_right=False)
