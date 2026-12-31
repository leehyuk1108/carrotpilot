import ast
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

CLUSTER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CLUSTER))
import cluster_renderer as renderer_module
from cluster_config import cluster_theme_brightness_percent, normalize_cluster_brightness_scale
from cluster_live import OpenpilotLiveSource, standby_state
from cluster_models import PhoneMediaInfo
from cluster_renderer import ClusterUiRenderer


@pytest.mark.parametrize('mode', [0, 1, 2, 3, 4, -1, 5, 6])
def test_alert_is_drawn_after_ambient_or_latest_dashboard(mode):
    renderer = ClusterUiRenderer(screen_mode=mode)
    calls = []
    for method in ('_clear_ambient_dashboard', '_draw_ambient_dashboard', '_clear_world',
                   '_render_world', '_draw_hud', '_draw_alert_overlay'):
        setattr(renderer, method, lambda *args, name=method: calls.append(name))
    renderer.render(standby_state(), signal_lights=(False, False))
    assert calls[-1] == '_draw_alert_overlay'
    if 0 <= mode <= 4:
        assert calls[:-1] == ['_clear_ambient_dashboard', '_draw_ambient_dashboard']
    else:
        assert calls[-2] == '_draw_hud'
        assert '_draw_ambient_dashboard' not in calls
    renderer.close()


def test_added_resources_are_released_before_native_window(monkeypatch):
    renderer = ClusterUiRenderer()
    calls = []
    renderer._window_open = True
    for name in ('_phone_media_art_texture', '_ambient_reference_texture',
                 '_ambient_cruise_icon_texture', '_ambient_lane_assist_icon_texture'):
        setattr(renderer, name, name)
    renderer._phone_media_unicode_font = 'unicode'
    renderer._ambient_fonts = {'bold': 'bold', 'regular': 'regular'}
    renderer._owned_ambient_fonts = {'bold', 'regular'}
    monkeypatch.setattr(renderer_module.rl, 'unload_texture', lambda value: calls.append(value))
    monkeypatch.setattr(renderer_module.rl, 'unload_font', lambda value: calls.append(value))
    monkeypatch.setattr(renderer_module.rl, 'close_window', lambda: calls.append('native'))
    renderer.close()
    assert len(calls) == 8 and calls[-1] == 'native'
    assert not renderer._window_open and not renderer._ambient_fonts
    renderer.close()
    assert len(calls) == 8


def test_ambient_font_ownership_survives_filter_setup_failure(monkeypatch):
    renderer = ClusterUiRenderer()
    fonts = []
    def load(*args):
        font = SimpleNamespace(texture=SimpleNamespace(id=1))
        fonts.append(font)
        return font
    def fail(*args):
        raise RuntimeError('filter')
    monkeypatch.setattr(renderer_module.rl, 'load_font_ex', load)
    monkeypatch.setattr(renderer_module.rl, 'set_texture_filter', fail)
    renderer._load_ambient_fonts()
    assert len(fonts) == len(renderer._owned_ambient_fonts) == 5
    released = []
    monkeypatch.setattr(renderer_module.rl, 'unload_font', released.append)
    renderer._close_ambient_resources()
    assert len(released) == 5
    renderer.close()


def test_phone_hook_preserves_alerts_and_latest_navigation_state():
    source = object.__new__(OpenpilotLiveSource)
    phone = PhoneMediaInfo(title='Title')
    source._phone_media_reader = SimpleNamespace(read=lambda: phone)
    state = standby_state()
    result = source._with_phone_media(state)
    assert result == replace(state, phone_media=phone)
    assert source._with_phone_media(result) is result


def test_ambient_section_failure_does_not_skip_subsequent_sections(monkeypatch):
    renderer = ClusterUiRenderer()
    events = []
    renderer._append_ambient_diag = lambda message, exc: events.append(message)
    def fail():
        raise RuntimeError('broken cover')
    renderer._draw_ambient_step('phone_media', fail)
    renderer._draw_ambient_step('phone_media', fail)
    renderer._draw_ambient_step('bsm_edges', lambda: events.append('bsm_edges'))
    assert events == ['ambient section failed: phone_media', 'bsm_edges']
    renderer.close()


@pytest.mark.parametrize('scale', range(10, 301, 10))
def test_the_automatic_brightness_is_scaled(scale):
    resolve, make = _brightness_functions()
    for exposure in (.5, 1.5, 3., 12., 30., 50.):
        camera = make()
        automatic, now = _run(resolve, camera, 0, _camera(exposure), 'dark', 0., 10.)
        shown = resolve(0, _camera(exposure), auto_enabled=True, theme_mode='dark', camera=camera, now=now, scale=scale)
        assert 1 <= shown <= 100 and abs(shown - min(100, max(1, automatic * scale / 100))) <= .5
        assert scale != 100 or shown == automatic
        assert resolve(30, _camera(exposure), auto_enabled=True, camera=camera, now=now, scale=scale) == 30
    assert resolve(0, None, auto_enabled=True, theme_mode='dark', scale=scale) == scale // 5


@pytest.mark.parametrize('stored, scale', [(100, 100), (0, 100), (-5, 100), (5, 10), (150, 150), (999, 300), (None, 100), ('70', 70), ('x', 100)])
def test_the_scale_that_is_set(stored, scale):
        assert normalize_cluster_brightness_scale(stored) == scale


def _brightness_functions():
    from openpilot.selfdrive.navdy.ambient_direct import CameraBrightness
    tree = ast.parse((CLUSTER / 'main.py').read_text())
    names = {'resolved_usb_brightness', 'cluster_camera_brightness'}
    body = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
    body += [n for n in tree.body if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
             and n.targets[0].id.startswith('HUD_CAMERA_BRIGHTNESS_')]
    scope = {'OpenpilotLiveSource': OpenpilotLiveSource, 'CameraBrightness': CameraBrightness,
             'cluster_theme_brightness_percent': cluster_theme_brightness_percent, 'time': SimpleNamespace(
                 monotonic=lambda: pytest.fail('tests pass the time'))}
    exec(compile(ast.Module(body=body, type_ignores=[]), 'brightness', 'exec'), scope)
    return scope['resolved_usb_brightness'], scope['cluster_camera_brightness']


def _camera(exposure, frame=0):
    return SimpleNamespace(wide_camera_exposure=lambda: (exposure, frame))


def _run(resolve, camera, setting, live, theme, start, seconds, step=0.1):
    now, value = start, None
    while now < start + seconds - 1e-9:
        value = resolve(setting, live, auto_enabled=True, theme_mode=theme, camera=camera, now=now)
        now = round(now + step, 6)
    return value, now


@pytest.mark.parametrize('manual', [1, 5, 60, 100])
@pytest.mark.parametrize('theme', ['light', 'dark'])
def test_a_set_brightness_is_kept_whatever_the_camera_or_theme(manual, theme):
    resolve, camera_brightness = _brightness_functions()
    assert resolve(manual, None, auto_enabled=False, theme_mode=theme) == manual
    value, _ = _run(resolve, camera_brightness(), manual, _camera(30.0), theme, 0.0, 8.0)
    assert value == manual


@pytest.mark.parametrize('theme,theme_brightness', [('light', 60), ('dark', 20)])
def test_automatic_brightness_is_the_theme_until_the_camera_settles(theme, theme_brightness):
    resolve, camera_brightness = _brightness_functions()
    assert resolve(0, None, auto_enabled=True, theme_mode=theme) == theme_brightness
    assert resolve(0, _camera(None, None), auto_enabled=True, theme_mode=theme, camera=camera_brightness(),
                   now=0.0) == theme_brightness
    value, _ = _run(resolve, camera_brightness(), 0, _camera(1.0), theme, 0.0, 4.9)
    assert value == theme_brightness, 'camerad reads daylight for its first seconds even at night'


@pytest.mark.parametrize('exposure,expected', [(0.5, 100), (1.0, 90), (2.4, 40), (4.8, 20), (11.0, 8), (13.0, 7),
                                               (18.0, 5), (24.0, 4), (30.0, 3), (60.0, 2)])
def test_automatic_brightness_follows_the_road_camera_like_the_ambient_light(exposure, expected):
    resolve, camera_brightness = _brightness_functions()
    for theme in ('light', 'dark'):
        value, _ = _run(resolve, camera_brightness(), 0, _camera(exposure), theme, 0.0, 6.0)
        assert value == expected, (theme, exposure, value)


def test_automatic_brightness_is_ready_when_picked_and_falls_back_when_the_camera_stops():
    resolve, camera_brightness = _brightness_functions()
    camera = camera_brightness()
    _, now = _run(resolve, camera, 40, _camera(0.5), 'dark', 0.0, 6.0)   # set to 40 %, the camera still followed
    assert resolve(0, _camera(0.5), auto_enabled=True, theme_mode='dark', camera=camera, now=now) == 100
    value, now = _run(resolve, camera, 0, _camera(None, None), 'dark', now, 9.5)
    assert value == 100, 'a camera that stops keeps its last value for 10 s'
    value, _ = _run(resolve, camera, 0, _camera(None, None), 'dark', now, 1.0)
    assert value == 20


def test_live_source_reads_the_wide_camera_only_while_it_is_alive():
    state = SimpleNamespace(exposureValPercent=12.5, frameId=40)
    def source(alive=True, valid=True, camera=state):
        return SimpleNamespace(sm={'wideRoadCameraState': camera}, _service_alive=lambda name: alive,
                               _service_valid=lambda name: valid)
    read = OpenpilotLiveSource.wide_camera_exposure
    assert read(source()) == (12.5, 40)
    assert read(source(alive=False)) == (None, None)
    assert read(source(valid=False)) == (None, None)
    assert read(source(camera=SimpleNamespace(exposureValPercent=float('nan'), frameId=1))) == (None, None)


def test_native_cleanup_adapter_has_not_been_replaced():
    source = (CLUSTER / 'cluster_graphics_cleanup.py').read_text()
    assert 'gbm_surface_destroy' in (CLUSTER / 'gbm_cleanup.c').read_text()
    assert 'DRM_FD' in source
    assert 'os.execve' in source


def test_ambient_requested_geometry_palette_and_music_weight():
    assert renderer_module.AMBIENT_BSM_W == 210
    assert renderer_module.AMBIENT_BSM_FADE_SECONDS == .35
    assert renderer_module.AMBIENT_BSM_DARK_COLOR == (204, 88, 0)
    assert renderer_module.AMBIENT_BSM_LIGHT_COLOR == (255, 152, 88)
    assert renderer_module.AMBIENT_CLOCK_RIGHT_X == 1875
    assert renderer_module.PHONE_MEDIA_UNICODE_FONT_PATH.name == 'Pretendard-Bold.ttf'
