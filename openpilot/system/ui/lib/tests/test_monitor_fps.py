"""GuiApplication._monitor_fps 경고 임계값 및 콤마4 60Hz / 인게이지 20FPS 스마트 주사율 제어 단위 테스트."""
import ast
from pathlib import Path
from types import SimpleNamespace

UI_LIB_DIR = Path(__file__).resolve().parents[1]


def _load_app_methods(names: set[str], extra_scope: dict):
  path = UI_LIB_DIR / "application.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  app_cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "GuiApplication")
  methods = [n for n in app_cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
  consts = {}
  for node in tree.body:
    if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
      name = node.targets[0].id
      if name in {
        "FPS_LOG_INTERVAL",
        "FPS_DROP_THRESHOLD",
        "FPS_CRITICAL_THRESHOLD",
        "_MICI_DISPLAY_PACED_FPS_WARN",
        "_ENGAGED_CRUISE_FPS",
        "_TOUCH_BOOST_HOLD_S",
      }:
        consts[name] = ast.literal_eval(node.value)
  scope = {**consts, **extra_scope}
  exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), "exec"), scope)
  return scope


def _load_monitor_fps(*, is_mici: bool, fps_value: int, now: list[float], warnings: list[str], strict_mode: bool = False):
  scope = _load_app_methods(
    {"_monitor_fps"},
    {
      "_IS_MICI": is_mici,
      "STRICT_MODE": strict_mode,
      "rl": SimpleNamespace(get_fps=lambda: fps_value),
      "time": SimpleNamespace(monotonic=lambda: now[0]),
      "cloudlog": SimpleNamespace(warning=warnings.append, error=lambda msg: None),
    },
  )
  return scope["_monitor_fps"]


def test_mici_display_paced_uses_25_fps_threshold():
  warnings = []
  now = [100.0]
  app = SimpleNamespace(_target_fps=60, _runtime_fps=60, _display_paced=True, _last_fps_log_time=0.0)

  for fps in (60, 35, 25):
    monitor = _load_monitor_fps(is_mici=True, fps_value=fps, now=now, warnings=warnings)
    monitor(app)
  assert warnings == []

  monitor_24 = _load_monitor_fps(is_mici=True, fps_value=24, now=now, warnings=warnings)
  monitor_24(app)
  assert warnings == ["FPS dropped below 25: 24"]
  assert app._last_fps_log_time == 100.0

  now[0] = 104.9
  monitor_24(app)
  assert len(warnings) == 1

  now[0] = 105.0
  monitor_24(app)
  assert warnings == ["FPS dropped below 25: 24", "FPS dropped below 25: 24"]


def test_non_mici_and_non_display_paced_preserve_target_fps_threshold():
  for is_mici, display_paced, target_fps, low_fps, ok_fps in [
    (False, False, 20, 17, 18),
    (False, False, 60, 53, 54),
    (False, True, 60, 53, 54),
    (True, False, 20, 17, 18),
  ]:
    warnings = []
    now = [100.0]
    app = SimpleNamespace(_target_fps=target_fps, _runtime_fps=target_fps, _display_paced=display_paced, _last_fps_log_time=0.0)
    _load_monitor_fps(is_mici=is_mici, fps_value=ok_fps, now=now, warnings=warnings)(app)
    assert warnings == []
    _load_monitor_fps(is_mici=is_mici, fps_value=low_fps, now=now, warnings=warnings)(app)
    assert warnings == [f"FPS dropped below {target_fps}: {low_fps}"]


def test_mici_engaged_throttle_and_instant_60hz_boost():
  now = [10.0]
  fps_calls = []
  warnings = []
  current_fps = [60]
  scope = _load_app_methods(
    {"set_engaged_throttle", "_monitor_fps"},
    {
      "_IS_MICI": True,
      "OFFSCREEN": False,
      "RECORD": False,
      "STRICT_MODE": False,
      "rl": SimpleNamespace(set_target_fps=fps_calls.append, get_fps=lambda: current_fps[0]),
      "time": SimpleNamespace(monotonic=lambda: now[0]),
      "cloudlog": SimpleNamespace(warning=warnings.append, error=lambda msg: None),
    },
  )
  set_throttle = scope["set_engaged_throttle"]
  monitor = scope["_monitor_fps"]

  app = SimpleNamespace(
    _target_fps=60,
    _runtime_fps=60,
    _display_paced=True,
    _touch_boost_until=0.0,
    _last_fps_log_time=0.0,
    _mouse_events=[],
    _last_mouse_event=SimpleNamespace(left_down=False),
    _record_enabled=False,
  )

  # 1. 오프로드 및 비인게이지 상태에서는 60 Hz 디스플레이 동기화 유지 (불필요한 set_target_fps 호출 없음)
  set_throttle(app, engaged=False, urgent=False)
  assert app._runtime_fps == 60 and app._display_paced is True and fps_calls == []

  # 2. 평온한 인게이지 순항 시 20 FPS로 하향되며 거짓 FPS 저하 경고가 발생하지 않음
  set_throttle(app, engaged=True, urgent=False)
  assert app._runtime_fps == 20 and app._display_paced is False and fps_calls == [20]
  current_fps[0] = 20
  now[0] = 16.0
  monitor(app)
  assert warnings == []

  # 3. 인게이지 중 경고 또는 후측방(BSD) 감지 시 즉시 60 Hz로 복귀 (set_target_fps(0))
  set_throttle(app, engaged=True, urgent=True)
  assert app._runtime_fps == 60 and app._display_paced is True and fps_calls == [20, 0]

  # 4. 경고 해제 시 다시 20 FPS로 복귀
  set_throttle(app, engaged=True, urgent=False)
  assert app._runtime_fps == 20 and fps_calls == [20, 0, 20]

  # 5. 인게이지 중 화면 터치 시 즉시 60 Hz로 부스트되고 손을 뗀 뒤 1.5초간 유지됨
  app._mouse_events = [object()]
  set_throttle(app, engaged=True, urgent=False)
  assert app._runtime_fps == 60 and fps_calls == [20, 0, 20, 0]
  app._mouse_events = []
  now[0] += 1.0
  set_throttle(app, engaged=True, urgent=False)
  assert app._runtime_fps == 60  # 1.5초 유지 구간 내에서는 60 Hz 유지
  now[0] += 0.6
  set_throttle(app, engaged=True, urgent=False)
  assert app._runtime_fps == 20 and fps_calls == [20, 0, 20, 0, 20]

  # 6. 화면 녹화 활성 시 캡처 주기 유지를 위해 60 Hz 유지
  app._record_enabled = True
  set_throttle(app, engaged=True, urgent=False)
  assert app._runtime_fps == 60 and fps_calls[-1] == 0


def test_init_window_tracks_display_paced_and_keeps_target_fps():
  source = (UI_LIB_DIR / "application.py").read_text(encoding="utf-8")
  assert "self._display_paced: bool = False" in source
  assert "self._display_paced = _IS_MICI and fps == 60" in source
  assert "_DEFAULT_FPS = 60 if _IS_MICI else 20" in source
