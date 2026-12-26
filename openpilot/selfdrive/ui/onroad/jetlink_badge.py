"""The external computer's badge (Jetson, Mac, phone), as plain as the NOO badge: its name on the color of its state."""
from __future__ import annotations

import pyray as rl

from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

COLORS = {
  'active': rl.Color(32, 216, 106, 255),
  'ready': rl.Color(255, 255, 255, 255),
  'loading': rl.Color(255, 149, 0, 255),
  'error': rl.Color(255, 86, 74, 255),
}
TEXT_COLOR = rl.Color(8, 24, 14, 255)


def draw_jetlink_badge(status: tuple[str, str] | None, bounds: rl.Rectangle, font_size: int,
                       *, min_width: int = 0, roundness: float = .35, shadow: int = 0, edge: int = 0) -> rl.Rectangle | None:
  """At the right end of `bounds`: the name alone, the color tells the state (the web settings have the words).
  `edge`: the width of a dark rim, without which the white badge is lost in a bright sky."""
  if status is None or not status[0] or status[1] not in COLORS:
    return None
  name = status[0].split()[0]
  text = 'JETSON' if name.lower() == 'jetson' else name
  font, pad = gui_app.font(FontWeight.SEMI_BOLD), round(font_size * .5)
  size = measure_text_cached(font, text, font_size)
  if size.x + 2 * pad > bounds.width or size.y > bounds.height:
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
