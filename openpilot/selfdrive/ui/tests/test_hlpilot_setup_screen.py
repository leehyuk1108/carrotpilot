"""First-install QR screen: the instructions take turns, and the screen only goes up when nothing else is in the way."""
import sys
import types
from types import SimpleNamespace

import pytest

try:
  import openpilot.selfdrive.ui.widgets.hlpilot_setup as hs
except ModuleNotFoundError:
  # ui_state needs msgq, which a Mac does not build. The tests below patch what they use, so a stand-in is enough;
  # it is taken out again so no other test sees it.
  _UI_STATE = "openpilot.selfdrive.ui.ui_state"
  _stub = types.ModuleType(_UI_STATE)
  _stub.ui_state = SimpleNamespace()
  _stub.device = SimpleNamespace()
  sys.modules[_UI_STATE] = _stub
  try:
    import openpilot.selfdrive.ui.widgets.hlpilot_setup as hs
  finally:
    sys.modules.pop(_UI_STATE, None)


def test_slides_take_turns_and_fade():
  n = len(hs.SLIDES_ONLINE)
  # Fades in from below at the start, sits still, leaves upward before the next one.
  index, alpha, rise = hs.slide_at(0.0, n)
  assert (index, alpha, rise) == (0, 0.0, 1.0)
  assert hs.slide_at(hs.SLIDE_S / 2, n) == (0, 1.0, 0.0)
  index, alpha, rise = hs.slide_at(hs.SLIDE_S - 0.1, n)
  assert index == 0 and 0 < alpha < 1 and rise < 0
  assert hs.slide_at(hs.SLIDE_S + hs.SLIDE_S / 2, n)[0] == 1
  assert hs.slide_at(n * hs.SLIDE_S + 1.0, n)[0] == 0   # and around again
  assert hs.slide_at(5.0, 0) == (0, 0.0, 0.0)


def test_the_address_slide_shows_the_device_address():
  lines = [hs.slide_lines(slide, "192.168.0.10:7000") for slide in hs.SLIDES_ONLINE]
  assert ("주소로 열어도 돼요", "192.168.0.10:7000") in lines
  assert all(isinstance(line, str) for pair in lines for line in pair)


def test_no_carrot_wording_on_the_screen():
  # 2026-12-21: the product is HLPilot; the screen never says 당근.
  text = [hs.TITLE, hs.NO_WIFI] + [l for s in hs.SLIDES_ONLINE + hs.SLIDES_OFFLINE for l in s if isinstance(l, str)]
  assert not any("당근" in t for t in text)


class FakeApp:
  def __init__(self, host):
    self.stack = [host]

  def widget_in_stack(self, widget):
    return widget in self.stack

  def get_active_widget(self):
    return self.stack[-1]

  def push_widget(self, widget):
    self.stack.append(widget)


@pytest.fixture
def gate(monkeypatch):
  host, window = object(), object()
  app = FakeApp(host)
  params = SimpleNamespace(value=True)
  params.get_bool = lambda key: params.value
  ui = SimpleNamespace(params=params, started=False)
  monkeypatch.setattr(hs, "gui_app", app)
  monkeypatch.setattr(hs, "ui_state", ui)
  g = hs.HLPilotSetupGate(window, host)
  return SimpleNamespace(gate=g, app=app, ui=ui, params=params, window=window, host=host)


def test_the_screen_goes_up_while_the_device_waits(gate):
  gate.gate.update()
  assert gate.app.stack[-1] is gate.window
  gate.gate.update()                      # never twice
  assert gate.app.stack.count(gate.window) == 1


def test_the_screen_stays_down_otherwise(gate):
  gate.params.value = False
  gate.gate.update()
  assert gate.app.stack == [gate.host]

  gate.params.value = True
  gate.gate.update(blocked=True)          # the settings (Wi-Fi) are open
  gate.app.stack.append("terms")          # comma's terms page or another dialog is on top
  gate.gate.update()
  gate.app.stack.pop()
  gate.ui.started = True                  # never over the road view
  gate.gate.update()
  assert gate.window not in gate.app.stack
