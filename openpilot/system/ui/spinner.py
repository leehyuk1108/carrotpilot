#!/usr/bin/env python3
import math
import pyray as rl
import select
import sys

from openpilot.common.basedir import BASEDIR
from openpilot.common.swaglog import cloudlog
from openpilot.common.network_info import start_ip_monitor, label_with_port
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.loading.options import read_profile
from openpilot.system.ui.widgets import Widget

# Constants
# HLPilot look (2026-12-21): the wordmark sits where AGNOS draws its boot logo (screen centre, 46.6 % of the width,
# like /usr/comma/bg.png scaled to the screen), with a thin line under it. The line flows while we wait and fills
# as the progress bar when the build reports progress, so there is no separate spinner ring any more.
# The wordmark and the line never move (the boot logo has the same two at the same place); all text is one quiet
# style under the line, so nothing jumps between boot, start and build.
WORDMARK = "img_hlpilot_wordmark.png"
WORDMARK_ASPECT = 1008 / 273  # width / height of the wordmark image
WORDMARK_WIDTH_RATIO = 0.466
FLOW_PERIOD_S = 1.6  # one sweep left and back
FLOW_SEGMENT_RATIO = 0.32
if gui_app.big_ui():
  LINE_HEIGHT_PX = 16  # 4 px on comma 4 scaled to this width, so it lines up with the boot logo's track
  LINE_GAP = 56
  TEXT_SIZE = 44
  TEXT_GAP = 52  # line to first text line
  TEXT_LINE_STEP = 58
  TEXT_MAX_LINES = 3
  MARGIN_H = 100
  IP_FONT_SIZE = 40
  IP_TOP_MARGIN = 40
else:
  LINE_HEIGHT_PX = 4
  LINE_GAP = 14
  TEXT_SIZE = 18
  TEXT_GAP = 14
  TEXT_LINE_STEP = 22
  TEXT_MAX_LINES = 2
  MARGIN_H = 24
  IP_FONT_SIZE = 16
  IP_TOP_MARGIN = 12
RECOVERY_PORT = 6999
DARKGRAY = (55, 55, 55, 255)
TEXT_COLOR = rl.Color(175, 175, 175, 255)
IP_COLOR = rl.Color(120, 120, 120, 255)

# All spinner text is drawn from Pretendard (the wordmark's face) loaded with just the glyphs it needs. The
# generated .fnt atlases lack symbols like "·" (shown as "?") and may not exist yet before SCons, so they are not used.
TEXT_FONT = "fonts/Pretendard-SemiBold.ttf"
TEXT_FONT_LOAD_SIZE = round(max(TEXT_SIZE, IP_FONT_SIZE) * FONT_SCALE * 2)

# The build sends "eta:<seconds>" ("eta:?" while too early to tell); the screen shows only the time left, in Korean.
ETA_PREFIX = "eta:"
ETA_KO_ESTIMATING = "남은 시간 계산 중"
ETA_KO_UNDER_MINUTE = "1분 안에 끝남"
ETA_KO_MINUTES = "약 {}분 남음"
# glyphs taken from the strings themselves, so a new word cannot miss its letters
BASE_CODEPOINTS = (set(range(0x20, 0x7F)) | set(range(0xA0, 0x180)) | set(range(0x2010, 0x2028)) |
                   set(map(ord, "→←↑↓✓×")))
ETA_CODEPOINTS = sorted(set(map(ord, "시스템 시작 중")) | BASE_CODEPOINTS | set(map(ord, ETA_KO_ESTIMATING + ETA_KO_UNDER_MINUTE + ETA_KO_MINUTES)))


def clamp(value, min_value, max_value):
  return max(min(value, max_value), min_value)


def eta_text(value: str, korean: bool = True) -> str:
  try:
    seconds = float(value)
  except ValueError:
    return ETA_KO_ESTIMATING if korean else "Estimating time left"
  if seconds < 60:
    return ETA_KO_UNDER_MINUTE if korean else "Less than a minute left"
  minutes = max(1, round(seconds / 60))
  return ETA_KO_MINUTES.format(minutes) if korean else f"About {minutes} min left"


class TextFont:
  """Pretendard with only the glyphs the spinner has been asked to draw; reloads when a new character shows up."""

  def __init__(self):
    self._codepoints = set(ETA_CODEPOINTS)
    self.font = None  # rl.Font is a function in pyray, so no "rl.Font | None" annotation
    self._load()

  @property
  def ok(self) -> bool:
    return self.font is not None

  def _load(self) -> None:
    try:
      cps = sorted(self._codepoints)
      buf = rl.ffi.new("int[]", cps)
      font = rl.load_font_ex(f"{BASEDIR}/openpilot/selfdrive/assets/{TEXT_FONT}", TEXT_FONT_LOAD_SIZE,
                             rl.ffi.cast("int *", buf), len(cps))
      if int(font.texture.id) <= 0:
        raise RuntimeError("empty font texture")
      rl.gen_texture_mipmaps(font.texture)
      rl.set_texture_filter(font.texture, rl.TextureFilter.TEXTURE_FILTER_TRILINEAR)
      if self.font is not None:
        rl.unload_font(self.font)
      self.font = font
    except Exception:
      cloudlog.exception("spinner: text font failed to load")

  def cover(self, text: str) -> None:
    missing = {ord(ch) for ch in text if ch.isprintable() and ord(ch) not in self._codepoints}
    if missing and self.font is not None:
      self._codepoints |= missing
      self._load()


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


def wrap_lines(text: str, font: rl.Font, font_size: float, max_width: float, max_lines: int) -> list[str]:
  lines: list[str] = []
  for paragraph in text.split("\n"):
    current = ""
    for word in paragraph.split():
      candidate = f"{current} {word}" if current else word
      if current and rl.measure_text_ex(font, candidate, font_size, 0.0).x > max_width:
        lines.append(current)
        current = word
      else:
        current = candidate
    if current:
      lines.append(current)
  if len(lines) > max_lines:
    lines = lines[:max_lines - 1] + [" ".join(lines[max_lines - 1:])]
  return [fit_single_line(line, font, font_size, max_width) for line in lines]


class Spinner(Widget):
  def __init__(self):
    super().__init__()
    self.art = None
    self.showing_eta = False
    self._profile = read_profile()
    if self._profile.design != "stock" and (gui_app.width, gui_app.height) == (536, 240):
      try:
        from openpilot.system.ui.loading.art import LoadingArt
        self.art = LoadingArt(self._profile)
      except Exception:
        cloudlog.exception("Loading art unavailable; using stock loading screen")
    self._word_w = round(gui_app.width * WORDMARK_WIDTH_RATIO)
    self._word_h = round(self._word_w / WORDMARK_ASPECT)
    self._wordmark = None if self.art else gui_app.texture(WORDMARK, self._word_w, self._word_h)
    self._t = 0.0
    self._progress: int | None = None
    self._lines: list[str] = []
    self._text_font = TextFont()
    start_ip_monitor()

  def _font(self) -> rl.Font:
    return self._text_font.font if self._text_font.ok else gui_app.font(FontWeight.PRETENDARD)

  def set_text(self, text: str) -> None:
    text = text.strip()
    if text.isdigit():
      self._progress = clamp(int(text), 0, 100)
      return
    self.showing_eta = text.startswith(ETA_PREFIX)
    if self.showing_eta:
      text = eta_text(text[len(ETA_PREFIX):], korean=self._text_font.ok)
    self._text_font.cover(text)
    self._lines = wrap_lines(text, self._font(), TEXT_SIZE * FONT_SCALE, gui_app.width - 2 * MARGIN_H, TEXT_MAX_LINES)

  def _render(self, rect: rl.Rectangle):
    if self.art is not None:
      try:
        self.art.render(self, label_with_port(RECOVERY_PORT))
        return
      except Exception:
        rl.unload_texture(self.art.tex)
        self.art = None
        cloudlog.exception("Loading art render failed; falling back to stock")
        self._wordmark = gui_app.texture(WORDMARK, self._word_w, self._word_h)
    draw_text_ex = getattr(rl, "_orig_draw_text_ex", rl.draw_text_ex)

    # Recovery address at top-centre, small and grey so the wordmark leads.
    ip_label = label_with_port(RECOVERY_PORT)
    self._text_font.cover(ip_label)
    font = self._font()
    ip_size_px = IP_FONT_SIZE * FONT_SCALE
    ip_size = rl.measure_text_ex(font, ip_label, ip_size_px, 0.0)
    draw_text_ex(font, ip_label, rl.Vector2(round(rect.x + (rect.width - ip_size.x) / 2.0), rect.y + IP_TOP_MARGIN),
                 ip_size_px, 0.0, IP_COLOR)

    # Wordmark and line stay exactly where the boot logo has them.
    word_w, word_h = self._word_w, self._word_h
    center_x = rect.x + rect.width / 2.0
    word_y = rect.y + (rect.height - word_h) / 2.0
    line_y = word_y + word_h + LINE_GAP
    rl.draw_texture_v(self._wordmark, rl.Vector2(round(center_x - word_w / 2.0), round(word_y)), rl.WHITE)

    line = rl.Rectangle(round(center_x - word_w / 2.0), round(line_y), word_w, LINE_HEIGHT_PX)
    rl.draw_rectangle_rounded(line, 1, 10, DARKGRAY)
    if self._profile.progress and self._progress is not None:
      # The same line is the progress bar.
      fill = rl.Rectangle(line.x, line.y, line.width * self._progress / 100.0, line.height)
      if fill.width > 0:
        rl.draw_rectangle_rounded(fill, 1, 10, rl.WHITE)
    elif self._profile.progress:
      self._t = (self._t + rl.get_frame_time()) % FLOW_PERIOD_S
      seg_w = line.width * FLOW_SEGMENT_RATIO
      phase = (1.0 - math.cos(2.0 * math.pi * self._t / FLOW_PERIOD_S)) / 2.0  # eases at both ends
      seg = rl.Rectangle(line.x + (line.width - seg_w) * phase, line.y, seg_w, line.height)
      rl.draw_rectangle_rounded(seg, 1, 10, rl.WHITE)

    # Text: one quiet style, centred under the line.
    text_size_px = TEXT_SIZE * FONT_SCALE
    y = line.y + LINE_HEIGHT_PX + TEXT_GAP
    if not self._profile.progress and self.showing_eta:
      return
    for text_line in self._lines:
      size = rl.measure_text_ex(font, text_line, text_size_px, 0.0)
      draw_text_ex(font, text_line, rl.Vector2(round(center_x - size.x / 2.0), round(y)), text_size_px, 0.0, TEXT_COLOR)
      y += TEXT_LINE_STEP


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
  # Theme startup and ordinary, standalone build spinners have different lifetimes.
  if len(sys.argv) == 3 and sys.argv[1] == "--loading-boot":
    from openpilot.system.ui.loading.session import run
    run(sys.argv[2], Spinner)
    return
  gui_app.init_window("Spinner", font_weights=(FontWeight.NORMAL, FontWeight.PRETENDARD))
  spinner = Spinner()
  for _ in gui_app.render():
    for text in _read_stdin():
      spinner.set_text(text)
    spinner.render(rl.Rectangle(0, 0, gui_app.width, gui_app.height))


if __name__ == "__main__":
  main()
