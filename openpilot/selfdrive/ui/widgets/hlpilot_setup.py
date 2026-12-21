"""First-install screen: a QR code to the web setup until the essential settings are done.

system/manager/hlpilot_setup.py decides on the first boot that the device must
be set up, and hardwared keeps it offroad meanwhile. This screen tells the
owner where to do that: scan the QR on the same Wi-Fi, finish the short setup
in the web (the Carrot Web server, port 7000), and the screen goes away by
itself (the intro's completion clears the flag).

Next to the QR only a title stays put; the instructions take turns, one short
two-line slide at a time, fading and rising into place (2026-12-21: the first
version packed them all in at once and read cramped).

Shared by the comma 4 and comma 3 layouts; drawn on the comma 4's 536x240 grid
and scaled, like CarrotWebDialog.

Without Wi-Fi the QR's place holds the SF Symbols `wifi` glyph (selfdrive/assets/
icons/sf_wifi.png, exported as is, 2026-12-21), breathing softly. A tap goes
straight to the Wi-Fi connection list. Holding the screen for 5 s lets the
device drive without the web setup: a way out when the web cannot be reached
at all, never shown as text.

User-facing text never says "당근" (2026-12-21): the product is HLPilot.
"""
import math
import time
from collections.abc import Callable

import pyray as rl

from openpilot.selfdrive.ui.carrot_web import CarrotWebAddressWatcher, fit_single_line_font_size
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.selfdrive.ui.widgets.qr_code import QRCodeTexture
from openpilot.system.manager.hlpilot_setup import SETUP_REQUIRED_PARAM, setup_required
from openpilot.system.ui.lib.application import FontWeight, MousePos, font_fallback, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label

POLL_S = 0.5            # how often the flag is read
SCREEN_TIMEOUT_S = 120  # long enough to find the phone and scan
ESCAPE_HOLD_S = 5.0
ESCAPE_HINT_S = 1.5     # a thin bar fills from here, so a deliberate hold can be seen

SLIDE_S = 3.6           # one instruction on screen, fades included
FADE_S = 0.5
SLIDE_RISE = 10         # grid px a slide rises while it fades in, and again while it fades out

TITLE = "HLPilot 첫 설정"
ADDRESS = object()      # stands for the device's own address in a slide
SLIDES_ONLINE = (
  ("휴대폰을 콤마와", "같은 와이파이에 연결해요"),
  ("QR을 찍어", "웹에서 설정하세요"),
  ("주소로 열어도 돼요", ADDRESS),
  ("설정을 마치면", "바로 주행할 수 있어요"),
)
SLIDES_OFFLINE = (
  ("먼저 콤마를", "와이파이에 연결해요"),
  ("와이파이 아이콘을 누르면", "연결 화면이 열려요"),
  ("설정을 마치면", "바로 주행할 수 있어요"),
)
WIFI_ICON = "icons/sf_wifi.png"   # SF Symbols "wifi", white on transparent, margins trimmed
WIFI_ICON_W = 136                 # grid px, centred where the QR would be (no box around it)
BREATH_S = 2.4

WHITE = rl.Color(255, 255, 255, 255)
SLIDE_COLOR = (215, 215, 215)
BODY_COLOR = rl.Color(175, 175, 175, 255)
DOT_ON = rl.Color(225, 225, 225, 255)
DOT_OFF = rl.Color(70, 70, 70, 255)
ICON_COLOR = (235, 235, 235)
HOLD_COLOR = rl.Color(90, 90, 90, 255)


def fit_size(texts, preferred: int, max_width: float, weight: FontWeight = FontWeight.NORMAL) -> int:
  """One size for all the texts that fits each in max_width (the comma 3's Korean face is wider)."""
  size = preferred
  for text in texts:
    font = font_fallback(gui_app.font(weight), text)
    size = min(size, fit_single_line_font_size(preferred, measure_text_cached(font, text, preferred).x, max_width))
  return max(1, size)


def _ease(k: float) -> float:
  k = min(1.0, max(0.0, k))
  return k * k * (3 - 2 * k)


def slide_at(elapsed: float, count: int) -> tuple[int, float, float]:
  """The slide shown `elapsed` s after the screen opened: (index, opacity 0..1, rise -1..1).
  Rise is +1 while still below its place (fading in) and -1 once above it (fading out)."""
  if count <= 0:
    return 0, 0.0, 0.0
  elapsed = max(0.0, elapsed)
  slot = int(elapsed // SLIDE_S)
  t = elapsed - slot * SLIDE_S
  index = slot % count
  if t < FADE_S:
    k = _ease(t / FADE_S)
    return index, k, 1.0 - k
  if count > 1 and t > SLIDE_S - FADE_S:
    k = _ease((SLIDE_S - t) / FADE_S)
    return index, k, -(1.0 - k)
  return index, 1.0, 0.0


def slide_lines(slide, address: str) -> tuple[str, str]:
  return tuple(address if line is ADDRESS else line for line in slide)


class SetupFlag:
  """The flag, read at most every POLL_S."""

  def __init__(self, params, interval: float = POLL_S):
    self._params = params
    self._interval = interval
    self._next = 0.0
    self._value = False

  def required(self, now: float, force: bool = False) -> bool:
    if force or now >= self._next:
      self._next = now + self._interval
      self._value = setup_required(self._params)
    return self._value


class HLPilotSetupWindow(Widget):
  def __init__(self, on_open_wifi: Callable[[], None] | None = None):
    super().__init__()
    self._on_open_wifi = on_open_wifi
    self._wifi_icon = None
    self._wifi_icon_w = 0
    self._address = CarrotWebAddressWatcher(ui_state.params_memory)
    self._qr = QRCodeTexture()
    self._flag = SetupFlag(ui_state.params)
    self._hold_started: float | None = None
    self._escaped = False
    self._slides_t0 = time.monotonic()
    self._slides_online: bool | None = None
    self.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))

  @property
  def url(self) -> str | None:
    return self._address.value.url

  def show_event(self):
    super().show_event()
    self._address.refresh(rl.get_time(), force=True)
    self._qr.set_data(self.url)
    self._flag.required(time.monotonic(), force=True)
    self._hold_started = None
    self._escaped = False
    self._slides_t0 = time.monotonic()
    self._slides_online = None
    device.set_override_interactive_timeout(SCREEN_TIMEOUT_S)

  def hide_event(self):
    super().hide_event()
    device.set_override_interactive_timeout(None)

  def _close(self):
    if gui_app.get_active_widget() is self:
      gui_app.pop_widget()

  def hold_progress(self, now: float) -> float:
    if self._hold_started is None:
      return 0.0
    return min(1.0, max(0.0, (now - self._hold_started - ESCAPE_HINT_S) / (ESCAPE_HOLD_S - ESCAPE_HINT_S)))

  def _update_state(self):
    now = time.monotonic()
    if self._address.refresh(rl.get_time()):
      self._qr.set_data(self.url)

    if self.is_pressed:
      if self._hold_started is None:
        self._hold_started = now
      elif not self._escaped and now - self._hold_started >= ESCAPE_HOLD_S:
        self._escaped = True
        ui_state.params.put_bool(SETUP_REQUIRED_PARAM, False)
        self._close()
        return
    else:
      self._hold_started = None

    if not self._flag.required(now):
      self._close()

  def _handle_mouse_release(self, mouse_pos: MousePos):
    held = self._hold_started is not None and time.monotonic() - self._hold_started >= ESCAPE_HINT_S
    self._hold_started = None
    if self._escaped or held:
      return
    if self._on_open_wifi is not None:
      self._on_open_wifi()

  def slides(self) -> tuple:
    return SLIDES_ONLINE if self.url is not None else SLIDES_OFFLINE

  def _render(self, rect: rl.Rectangle):
    rl.clear_background(rl.BLACK)
    now = time.monotonic()

    scale = min(rect.width / 536, rect.height / 240)
    x0 = rect.x + (rect.width - 536 * scale) / 2
    y0 = rect.y + (rect.height - 240 * scale) / 2

    def r(x, y, w, h):
      return rl.Rectangle(x0 + x * scale, y0 + y * scale, w * scale, h * scale)

    online = self.url is not None
    if online != self._slides_online:   # start the turns over when Wi-Fi comes or goes
      self._slides_online = online
      self._slides_t0 = now

    qr_rect = r(8, 8, 224, 224)
    if online:
      self._qr.render(qr_rect)
    else:
      # Centred in the whole space left of the text, so the gaps on both sides match.
      self._draw_wifi_icon(r(0, 8, 256, 224), scale, now)

    text_x, text_w = 258, 262
    max_w = text_w * scale
    gui_label(r(text_x, 42, text_w, 40), TITLE, fit_size([TITLE], int(30 * scale), max_w, FontWeight.BOLD), WHITE,
              font_weight=FontWeight.BOLD, elide_right=False)

    # One instruction at a time. A single size for every slide, so the turns do not jump in size.
    address = self.url.removeprefix("http://") if online else ""
    slides = self.slides()
    every_line = [line for slide in slides for line in slide_lines(slide, address)]
    size = fit_size(every_line, int(22 * scale), max_w)
    index, alpha, rise = slide_at(now - self._slides_t0, len(slides))
    color = rl.Color(*SLIDE_COLOR, int(255 * alpha))
    dy = rise * SLIDE_RISE
    for i, line in enumerate(slide_lines(slides[index], address)):
      gui_label(r(text_x, 104 + i * 32 + dy, text_w, 32), line, size, color, elide_right=False)

    # Where in the turns we are
    for i in range(len(slides)):
      center = rl.Vector2(x0 + (text_x + 3 + i * 14) * scale, y0 + 192 * scale)
      rl.draw_circle_v(center, 3 * scale, DOT_ON if i == index else DOT_OFF)

    progress = self.hold_progress(now)
    if progress > 0:
      bar = r(0, 236, 536, 4)
      rl.draw_rectangle_rec(rl.Rectangle(bar.x, bar.y, bar.width * progress, bar.height), HOLD_COLOR)

  def _draw_wifi_icon(self, box: rl.Rectangle, scale: float, now: float):
    width = round(WIFI_ICON_W * scale)
    if self._wifi_icon is None or self._wifi_icon_w != width:
      self._wifi_icon = gui_app.texture(WIFI_ICON, width, width)
      self._wifi_icon_w = width
    icon = self._wifi_icon
    # A slow breath, so the button reads as something to press. Never fully dim.
    k = 0.5 - 0.5 * math.cos(2 * math.pi * ((now - self._slides_t0) % BREATH_S) / BREATH_S)
    alpha = int(255 * (0.55 + 0.45 * k))
    pos = rl.Vector2(box.x + (box.width - icon.width) / 2, box.y + (box.height - icon.height) / 2)
    rl.draw_texture_v(icon, pos, rl.Color(*ICON_COLOR, alpha))

  def __del__(self):
    self._qr.destroy()


class HLPilotSetupGate:
  """Puts the setup window up whenever the device is waiting on its first setup
  and nothing else is on screen. The window takes itself down."""

  def __init__(self, window: HLPilotSetupWindow, host: Widget):
    self._window = window
    self._host = host
    self._flag = SetupFlag(ui_state.params)

  @property
  def window(self) -> HLPilotSetupWindow:
    return self._window

  def showing(self) -> bool:
    return gui_app.widget_in_stack(self._window)

  def update(self, blocked: bool = False) -> None:
    if blocked or ui_state.started or self.showing() or gui_app.get_active_widget() is not self._host:
      return
    if self._flag.required(time.monotonic()):
      gui_app.push_widget(self._window)
