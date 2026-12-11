"""The external HUD loads only the glyphs and Pretendard weights it draws (GPU memory on the comma)."""
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

CLUSTER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CLUSTER))
import cluster_renderer as renderer_module
from cluster_renderer import ClusterUiRenderer


@pytest.fixture
def fonts(monkeypatch):
  log = SimpleNamespace(loads=[], unloads=[], flushes=0, fail=False)

  def load(path, size, glyphs, count):
    if log.fail:
      return SimpleNamespace(texture=SimpleNamespace(id=0), path=path)
    codepoints = None if glyphs is None else frozenset(glyphs[i] for i in range(count))
    font = SimpleNamespace(texture=SimpleNamespace(id=len(log.loads) + 1), path=path, size=size, codepoints=codepoints)
    log.loads.append(font)
    return font

  def flush():
    log.flushes += 1

  monkeypatch.setattr(renderer_module.rl, 'load_font_ex', load)
  monkeypatch.setattr(renderer_module.rl, 'unload_font', log.unloads.append)
  monkeypatch.setattr(renderer_module.rl, 'set_texture_filter', lambda *args: None)
  monkeypatch.setattr(renderer_module.rl, 'rl_draw_render_batch_active', flush, raising=False)
  monkeypatch.setattr(renderer_module.rl, 'ffi', SimpleNamespace(new=lambda _t, values: list(values),
                                                                 cast=lambda _t, values: values), raising=False)
  renderer = ClusterUiRenderer()
  yield renderer, log
  renderer._window_open = False
  renderer._ambient_fonts.clear()
  renderer._owned_ambient_fonts.clear()
  renderer._korean_font, renderer._owns_korean_font = None, False
  renderer.close()


def test_base_navi_font_has_no_hangul_syllables():
  codepoints = ClusterUiRenderer._navi_font_codepoints()
  assert not any(0xAC00 <= cp <= 0xD7A3 for cp in codepoints)
  assert {ord('A'), ord('?'), 0x20A9, 0x3131} <= set(codepoints)
  assert len(codepoints) < 800


def test_hangul_is_added_when_it_first_appears(fonts):
  renderer, log = fonts
  base = renderer._load_korean_font()
  renderer._korean_font = base
  renderer._text_measure_cache[('x',)] = (1.0, 1.0)
  font = renderer._font_for_text('강남대로')
  assert font is log.loads[-1] and font is not base
  assert {ord(c) for c in '강남대로'} <= font.codepoints and set(renderer._navi_font_codepoints()) <= font.codepoints
  assert log.unloads == [base] and log.flushes == 1  # queued text drawn before the old atlas is freed
  assert renderer._text_measure_cache == {}
  count = len(log.loads)
  assert renderer._font_for_text('강남') is font and renderer._font_for_text('대로 2km') is font
  assert len(log.loads) == count  # nothing new: no reload
  renderer._font_for_text('테헤란로')
  assert {ord(c) for c in '강남대로테헤란로'} <= log.loads[-1].codepoints  # keeps what is already on screen


def test_ascii_text_keeps_the_main_font(fonts):
  renderer, log = fonts
  renderer._font = SimpleNamespace(texture=SimpleNamespace(id=99))
  renderer._korean_font = renderer._load_korean_font()
  count = len(log.loads)
  assert renderer._font_for_text('120 km/h') is renderer._font
  assert len(log.loads) == count


def test_past_the_cap_the_font_restarts_from_the_base_set(fonts, monkeypatch):
  renderer, log = fonts
  monkeypatch.setattr(renderer_module, 'NAVI_FONT_MAX_CODEPOINTS', len(renderer._navi_font_codepoints()) + 4)
  renderer._korean_font = renderer._load_korean_font()
  renderer._font_for_text('가나다')
  renderer._font_for_text('라마바')
  latest = log.loads[-1].codepoints
  assert {ord(c) for c in '라마바'} <= latest and ord('가') not in latest


def test_a_failed_reload_keeps_the_old_font_without_retrying(fonts):
  renderer, log = fonts
  base = renderer._load_korean_font()
  renderer._korean_font = base
  log.fail = True
  assert renderer._font_for_text('강남') is base
  assert renderer._owns_korean_font and log.unloads == []
  log.fail = False
  count = len(log.loads)
  assert renderer._font_for_text('강남') is base  # not retried every frame
  assert len(log.loads) == count


def test_pretendard_weights_load_on_first_use_only(fonts):
  renderer, log = fonts
  renderer._window_open = True
  assert renderer._ambient_fonts == {}
  bold = renderer._ambient_font('bold')
  assert [f.path for f in log.loads] == [str(renderer_module.PRETENDARD_BOLD_FONT_PATH)] and bold is log.loads[0]
  assert renderer._ambient_font('bold') is bold and len(log.loads) == 1
  renderer._ambient_font('regular')
  assert set(renderer._ambient_fonts) == {'bold', 'regular'} and renderer._owned_ambient_fonts == {'bold', 'regular'}


def test_pretendard_is_not_loaded_without_a_window_or_retried_after_failure(fonts):
  renderer, log = fonts
  renderer._font = 'main'
  assert renderer._ambient_font('bold') == 'main' and log.loads == []  # no GL context yet
  renderer._window_open = True
  log.fail = True
  assert renderer._ambient_font('medium') == 'main'
  log.fail = False
  assert renderer._ambient_font('medium') == 'main' and log.loads == []  # one attempt per open
  renderer._close_ambient_resources()
  assert renderer._ambient_font('medium') is log.loads[-1]  # a new open tries again


def test_layout2_ascii_text_uses_the_lazy_pretendard(fonts):
  renderer, log = fonts
  renderer._window_open = True
  font = renderer._l2_font('bold', '12:30')
  assert font is renderer._ambient_fonts['bold']
  assert [f.path for f in log.loads] == [str(renderer_module.PRETENDARD_BOLD_FONT_PATH)]
