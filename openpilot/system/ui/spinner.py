#!/usr/bin/env python3
import math
import pyray as rl
import select
import sys

from openpilot.common.basedir import BASEDIR
from openpilot.common.network_info import start_ip_monitor, label_with_port
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.text import wrap_text
from openpilot.system.ui.widgets import Widget

# Constants
# HLPilot look (2026-12-21): the wordmark sits where AGNOS draws its boot logo (screen centre, 46.6 % of the width,
# like /usr/comma/bg.png scaled to the screen), with a thin line under it. The line flows while we wait and fills
# as the progress bar when the build reports progress, so there is no separate spinner ring any more.
WORDMARK = "img_hlpilot_wordmark.png"
WORDMARK_ASPECT = 1008 / 273  # width / height of the wordmark image
WORDMARK_WIDTH_RATIO = 0.466
FLOW_PERIOD_S = 1.6  # one sweep left and back
FLOW_SEGMENT_RATIO = 0.32
if gui_app.big_ui():
  LINE_HEIGHT_PX = 16  # 4 px on comma 4 scaled to this width, so it lines up with the boot logo's track
  LINE_GAP = 56
  WRAPPED_SPACING = 40
  MARGIN_H = 100
  FONT_SIZE = 96
  LINE_HEIGHT = 104
  IP_FONT_SIZE = 52
  IP_TOP_MARGIN = 36
  STATUS_FONT_SIZE = 48
  STATUS_LINE_MARGIN = 28
else:
  LINE_HEIGHT_PX = 4
  LINE_GAP = 14
  WRAPPED_SPACING = 10
  MARGIN_H = 20
  FONT_SIZE = 28
  LINE_HEIGHT = 32
  IP_FONT_SIZE = 24
  IP_TOP_MARGIN = 12
  STATUS_FONT_SIZE = 24
  STATUS_LINE_MARGIN = 8
RECOVERY_PORT = 6999
DARKGRAY = (55, 55, 55, 255)


def clamp(value, min_value, max_value):
  return max(min(value, max_value), min_value)


def fit_single_line(text: str, font: rl.Font, font_size: float, max_width: float) -> str:
  text = " ".join(text.split())
  if not text:
    return ""
  if rl.measure_text_ex(font, text, font_size, 0.0).x <= max_width:
    return text

  suffix = "..."
  lo, hi = 0, len(text)
  while lo < hi:
    mid = (lo + hi + 1) // 2
    candidate = text[:mid].rstrip() + suffix
    if rl.measure_text_ex(font, candidate, font_size, 0.0).x <= max_width:
      lo = mid
    else:
      hi = mid - 1
  return text[:lo].rstrip() + suffix


class Spinner(Widget):
  def __init__(self):
    super().__init__()
    self._word_w = round(gui_app.width * WORDMARK_WIDTH_RATIO)
    self._word_h = round(self._word_w / WORDMARK_ASPECT)
    self._wordmark = gui_app.texture(WORDMARK, self._word_w, self._word_h)
    self._t = 0.0
    self._progress: int | None = None
    self._status_line = ""
    self._wrapped_lines: list[str] = []
    start_ip_monitor()

  def set_text(self, text: str) -> None:
    text = text.strip()
    if text.isdigit():
      self._progress = clamp(int(text), 0, 100)
      self._wrapped_lines = []
    else:
      self._status_line = text
      if self._progress is None:
        self._wrapped_lines = wrap_text(text, FONT_SIZE, gui_app.width - MARGIN_H)

  def _render(self, rect: rl.Rectangle):
    # Recovery IP label at top-center, small and grey so the wordmark leads.
    ip_label = label_with_port(RECOVERY_PORT)
    ip_font = gui_app.font(FontWeight.PRETENDARD)
    ip_scaled_size = IP_FONT_SIZE * FONT_SCALE
    ip_size = rl.measure_text_ex(ip_font, ip_label, ip_scaled_size, 0.0)
    ip_x = rect.x + rect.width / 2.0 - ip_size.x / 2.0
    draw_text_ex = getattr(rl, "_orig_draw_text_ex", rl.draw_text_ex)
    draw_text_ex(ip_font, ip_label, rl.Vector2(round(ip_x), rect.y + IP_TOP_MARGIN),
                 ip_scaled_size, 0.0, rl.Color(150, 150, 150, 230))

    # The wordmark stays at the centre, where the boot logo was, unless wrapped text below would not fit.
    word_w, word_h = self._word_w, self._word_h
    center_x = rect.width / 2.0
    word_y = (rect.height - word_h) / 2.0
    line_y = word_y + word_h + LINE_GAP
    if self._wrapped_lines:
      below = LINE_GAP + LINE_HEIGHT_PX + WRAPPED_SPACING + len(self._wrapped_lines) * LINE_HEIGHT
      if word_y + word_h + below > rect.height - MARGIN_H / 2:
        word_y = max((rect.height - (word_h + below)) / 2.0, IP_TOP_MARGIN + ip_size.y)
        line_y = word_y + word_h + LINE_GAP

    rl.draw_texture_v(self._wordmark, rl.Vector2(round(center_x - word_w / 2.0), round(word_y)), rl.WHITE)

    line = rl.Rectangle(round(center_x - word_w / 2.0), round(line_y), word_w, LINE_HEIGHT_PX)
    rl.draw_rectangle_rounded(line, 1, 10, DARKGRAY)
    if self._progress is not None:
      # The same line is the progress bar.
      fill = rl.Rectangle(line.x, line.y, line.width * self._progress / 100.0, line.height)
      if fill.width > 0:
        rl.draw_rectangle_rounded(fill, 1, 10, rl.WHITE)
    else:
      self._t = (self._t + rl.get_frame_time()) % FLOW_PERIOD_S
      seg_w = line.width * FLOW_SEGMENT_RATIO
      phase = (1.0 - math.cos(2.0 * math.pi * self._t / FLOW_PERIOD_S)) / 2.0  # eases at both ends
      seg = rl.Rectangle(line.x + (line.width - seg_w) * phase, line.y, seg_w, line.height)
      rl.draw_rectangle_rounded(seg, 1, 10, rl.WHITE)

    text_y = line_y + LINE_HEIGHT_PX
    if self._progress is not None:
      if self._status_line:
        status_font = gui_app.font(FontWeight.PRETENDARD)
        status_scaled_size = STATUS_FONT_SIZE * FONT_SCALE
        status_line = fit_single_line(self._status_line, status_font, status_scaled_size, gui_app.width - MARGIN_H)
        status_size = rl.measure_text_ex(status_font, status_line, status_scaled_size, 0.0)
        draw_text_ex(status_font, status_line, rl.Vector2(round(center_x - status_size.x / 2), text_y + STATUS_LINE_MARGIN),
                     status_scaled_size, 0.0, rl.LIGHTGRAY)
    elif self._wrapped_lines:
      for i, text_line in enumerate(self._wrapped_lines):
        text_size = measure_text_cached(gui_app.font(), text_line, FONT_SIZE)
        rl.draw_text_ex(gui_app.font(), text_line,
                        rl.Vector2(center_x - text_size.x / 2, text_y + WRAPPED_SPACING + i * LINE_HEIGHT),
                        FONT_SIZE, 0.0, rl.WHITE)


def _read_stdin():
  """Non-blocking read of available lines from stdin."""
  lines = []
  while True:
    rlist, _, _ = select.select([sys.stdin], [], [], 0.0)
    if not rlist:
      break
    line = sys.stdin.readline().strip()
    if line == "":
      break
    lines.append(line)
  return lines


def main():
  # The source-build spinner starts before SCons has generated every font atlas.
  # Loading only these fonts avoids generating the large CJK atlases in parallel
  # with the build.
  gui_app.init_window("Spinner", font_weights=(FontWeight.NORMAL, FontWeight.PRETENDARD))
  spinner = Spinner()
  for _ in gui_app.render():
    text_list = _read_stdin()
    for text in text_list:
      spinner.set_text(text)

    spinner.render(rl.Rectangle(0, 0, gui_app.width, gui_app.height))


if __name__ == "__main__":
  main()
