"""Shared 536 x 240 renderer. No per-frame disk reads or image generation."""

from time import monotonic
from math import sin, pi
import pyray as rl

from openpilot.system.ui.loading.options import theme_for
from openpilot.system.ui.lib.application import FONT_SCALE
from openpilot.system.ui.lib.text_measure import measure_text_cached

W, H = 536, 240
SEQ_INTRO = 2.28
SEQ_GLYPHS = (
  (2, 48, -80.57, -15.20),
  (54, 42, -50.86, -9.60),
  (100, 48, -21.80, -3.65),
  (54, 42, 8.33, 2.02),
  (152, 40, 35.48, 7.15),
  (196, 20, 58.13, 11.15),
  (152, 40, 82.49, 15.50),
)


def smooth(x):
  x = min(1.0, max(0.0, x))
  return x * x * (3.0 - 2.0 * x)


def quint(x):
  x = min(1.0, max(0.0, x))
  return x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)


class LoadingArt:
  def __init__(self, opts):
    self.opts = opts
    theme = theme_for(opts.design)
    if not theme or theme.style == "stock":
      raise ValueError("no custom loading theme")
    self.style = theme.style
    intro_len = SEQ_INTRO if self.style == "sequence" else 1.72
    self.intro = intro_len / opts.rate if opts.welcome else 0.0
    self.tex = rl.load_texture(str(theme.preview))
    if not self.tex.id:
      raise RuntimeError("loading texture unavailable")
    if self.style == "sequence" and hasattr(self.tex, "mipmaps"):
      rl.set_texture_filter(self.tex, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    self.src = rl.Rectangle(0, 0, 0, 0)
    self.dst = rl.Rectangle(0, 0, 0, 0)
    self.zero = rl.Vector2(0, 0)
    self.tint = rl.Color(255, 255, 255, 255)
    self.pos = rl.Vector2(0, 0)
    self.start = monotonic()
    self.last = None

  def blit(self, sx, sy, w, h, x, y, opacity=1.0, flip=False, dw=None, dh=None):
    if w <= 0 or h <= 0 or opacity < 0.004:
      return
    self.src.x, self.src.y, self.src.width, self.src.height = sx, sy, (-w if flip else w), h
    self.dst.x, self.dst.y, self.dst.width, self.dst.height = x, y, (w if dw is None else dw), (h if dh is None else dh)
    self.tint.a = min(255, int(opacity * 255 + 0.5))
    rl.draw_texture_pro(self.tex, self.src, self.dst, self.zero, 0.0, self.tint)

  def lenses(self, x1, x2, a):
    if x2 > x1:
      self.blit(x1, 240, x2 - x1, 96, 268 + x1, 96, a)
      self.blit(x1, 240, x2 - x1, 96, 268 - x2, 96, a, True)

  def paint(self, progress=None, *, complete=False):
    t = max(0.0, monotonic() - self.start) * self.opts.rate
    if self.style == "fade":
      opacity = 1.0 if complete or not self.opts.welcome else smooth(t / 1.72)
      self.blit(0, 14, W, H, 0, 0, opacity)
      return t
    if self.style == "sequence":
      self._sequence(t, progress, complete)
      return t
    self._lights(t, progress, complete)
    return t

  def _sequence(self, t, progress, complete):
    if complete or not self.opts.welcome:
      self.blit(0, 0, 424, 88, 162.0, 63.0, 1.0, False, 212.0, 44.0)
      self.blit(228, 196, 208, 12, 164.0, 141.0, 0.16, False, 208.0, 6.0)
      self.blit(228, 196, 208, 12, 164.0, 141.0, 0.96, False, 208.0, 6.0)
      return
    full = smooth((t - 1.56) / 0.24)
    if full < 1.0:
      lock = smooth((t - 0.84) / 0.26)
      word_op = smooth(t / 0.38) * (1.0 - full) * (1.0 - lock)
      if word_op >= 0.004:
        c = quint((t - 0.14) / 0.94)
        sc = 0.4274 + (0.1460 - 0.4274) * c
        cy = 86.0 + (79.75 - 86.0) * c
        dh = 54.0 * sc
        for sx, sw, dx0, dx1 in SEQ_GLYPHS:
          dw = sw * sc
          cx = 268.0 + dx0 + (dx1 - dx0) * c
          self.blit(sx, 182, sw, 54, cx - dw * 0.5, cy - dh * 0.5, word_op, False, dw, dh)
      if lock >= 0.004:
        self.blit(228, 214, 76, 19, 249.0, 75.0, lock * (1.0 - full), False, 38.0, 9.5)
      if t > 0.94:
        wave = (t - 0.94) / 0.72
        wing_fade = 1.0 - full
        for i in range(22):
          v = i / 21.0
          op = smooth((wave * 1.45 - v * 0.65) / 0.55) * wing_fade
          if op >= 0.004:
            self.blit(0, 90 + i * 4, 424, 4, 162.0, 63.0 + i * 2.0, op, False, 212.0, 2.0)
    if full >= 0.004:
      self.blit(0, 0, 424, 88, 162.0, 63.0, full, False, 212.0, 44.0)
    bar_in = smooth((t - 1.46) / 0.34)
    if bar_in < 0.004:
      return
    self.blit(228, 196, 208, 12, 164.0, 141.0, 0.16 * bar_in, False, 208.0, 6.0)
    if progress is None or t < SEQ_INTRO:
      cycle = ((max(0.0, t - 1.50)) / 1.80) % 1.0
      if cycle < (0.78 / 1.80):
        head = quint(cycle / (0.78 / 1.80))
        tail = 0.0
      else:
        head = 1.0
        tail = quint((cycle - (0.78 / 1.80)) / (1.02 / 1.80))
      w = 208.0 * max(0.0, head - tail)
      if w >= 0.4:
        self.blit(228, 196, 208, 12, 164.0 + 208.0 * tail, 141.0, 0.96 * bar_in, False, w, 6.0)
      return
    p = max(0, min(progress, 100)) * 0.01
    if SEQ_INTRO <= t < SEQ_INTRO + 0.42:
      mix = smooth((t - SEQ_INTRO) / 0.42)
      self.blit(228, 196, 208, 12, 164.0, 141.0, 0.96 * (1.0 - mix), False, 208.0, 6.0)
      intensity = 0.96 * mix
    else:
      intensity = 0.96
    w = 208.0 * p
    if w >= 0.4:
      self.blit(228, 196, 208, 12, 164.0, 141.0, intensity, False, w, 6.0)

  def _lights(self, t, progress, complete):
    # Right half of the background and lamps, mirrored on the GPU.
    self.blit(0, 0, 268, 240, 0, 0, 1.0, True)
    self.blit(0, 0, 268, 240, 268, 0)
    self.blit(0, 369, 212, 50, 162, 63, 1.0)
    self.lenses(0, 196, 0.22)
    self.blit(196, 240, 72, 128, 24, 88, 0.22, True)
    self.blit(196, 240, 72, 128, 440, 88, 0.22)
    if complete or not self.opts.welcome:
      p, intensity, edge, length = 1.0, 0.96, 1.0, 1.0
    elif progress is None or t < 1.72:
      # Welcome lights then breathe gently while awaiting real data.
      p = smooth((t - 0.08) / 1.14)
      intensity = (0.87 + 0.11 * sin(2 * pi * (t - 1.0) / 3.4)) * smooth(t / 0.25)
      edge = smooth((t - 0.85) / 0.34)
      length = smooth((t - 1.0) / 0.54)
    else:
      p = max(0, min(progress, 100)) * 0.01
      intensity = 0.96
      edge = smooth((p - 0.86) / 0.115)
      length = smooth((p - 0.91) / 0.09)
    if self.opts.welcome and not complete and progress is not None and 1.72 <= t < 2.13:
      # Fade from full welcome lights into a known percentage, without a fake countdown.
      mix = smooth((t - 1.72) / 0.41)
      edge = 1.0 - mix * (1.0 - edge)
      length = 1.0 - mix * (1.0 - length)
      self.lenses(0, 196, 1.0 - mix)
      intensity *= mix
    n = round(196 * p)
    if n > 0:
      # Feather just the advancing edge, independent of the number of LEDs.
      end = n
      r = 0 if n == 196 else min(8, n)
      self.lenses(0, end - r, intensity)
      if r:
        self.lenses(end - r, end, 1.0)
        self.lenses(end, min(196, end + 3), 0.49 * intensity)
        self.lenses(end + 3, min(196, end + 7), 0.17 * intensity)
    if edge > 0:
      height = round(49 + 79 * length)
      self.blit(196, 240, 72, height, 24, 88, edge, True)
      self.blit(196, 240, 72, height, 440, 88, edge)

  def label(self, font, s, y, size, grey, opacity=1.0):
    if not s or opacity < 0.004:
      return
    x = round((W - measure_text_cached(font, s, size / FONT_SCALE).x) / 2)
    self.pos.x, self.pos.y = x, round(y - size * 0.5)
    self.tint.r = self.tint.g = self.tint.b = grey
    self.tint.a = min(255, int(255 * opacity + 0.5))
    draw = getattr(rl, "_orig_draw_text_ex", rl.draw_text_ex)
    draw(font, s, self.pos, size, 0.0, self.tint)
    self.tint.r = self.tint.g = self.tint.b = 255

  def render(self, ui, ip):
    progress = ui._progress if self.opts.progress else None
    t = self.paint(progress)
    lines = ui._lines
    if not self.opts.progress and (not lines or ui.showing_eta):
      self.label(ui._font(), ip, 23, 16, 148, smooth((t - 0.75) / 0.49))
      return
    k = smooth((t - 0.75) / 0.49)
    ui._text_font.cover(ip)
    if not lines or ui.showing_eta:
      key = (progress, tuple(lines), ui._text_font.ok)
      if key != self.last:
        start = "시스템 시작 중" if ui._text_font.ok else "Starting"
        self.note = lines[0] if lines else start
        if progress is not None:
          self.note = f"{progress}%  ·  {self.note}" if lines and progress < 100 else f"{progress}%"
        ui._text_font.cover(self.note)
        self.last = key
      self.label(ui._font(), self.note, 188, 19, 221, k)
    else:
      # Preserve the original USB model and other status lines.
      for i, line in enumerate(lines):
        self.label(ui._font(), line, 198 + 22 * i if len(lines) > 1 else 198, 18, 219)
    self.label(ui._font(), ip, 23, 16, 148, k)
