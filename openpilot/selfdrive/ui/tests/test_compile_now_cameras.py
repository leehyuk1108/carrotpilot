"""Compile now stops the cameras (system/manager/parked.py): the screen lets go of their mapped frames, so the compile gets
the memory, and does not connect again until they are back."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

UI = Path(__file__).parents[1]
VIEWS = [UI / "onroad" / "cameraview.py", UI / "mici" / "onroad" / "cameraview.py"]


def methods(path, cls, names, ns):
  tree = ast.parse(path.read_text(encoding="utf-8"))
  body = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls).body
  found = [n for n in body if isinstance(n, ast.FunctionDef) and n.name in names]
  assert {n.name for n in found} == names
  exec(compile("from __future__ import annotations", str(path), "exec"), ns)
  exec(compile(ast.Module(body=found, type_ignores=[]), str(path), "exec", flags=annotations_flag()), ns)
  return ns


def annotations_flag():
  import __future__
  return __future__.annotations.compiler_flag


@pytest.mark.parametrize("path", VIEWS, ids=["tici", "mici"])
def test_the_view_drops_its_frames_and_stays_off(path):
  made, calls = [], []
  ui_state = SimpleNamespace(compile_now=True)
  ns = methods(path, "CameraView", {"_release_stream", "_render"},
               {"ui_state": ui_state, "VisionIpcClient": lambda *a, **k: made.append((a, k)) or "fresh"})
  view = SimpleNamespace(_name="camerad", _stream_type=1, client="connected", _target_client="next", _target_stream_type=2,
                         _switching=True, frame="mapped", available_streams=[1, 2], _clear_textures=lambda: calls.append("clear"),
                         _draw_placeholder=lambda rect: calls.append("placeholder"),
                         _ensure_connection=lambda: calls.append("connect"), _handle_switch=lambda: calls.append("switch"))
  ns["_release_stream"](view)
  assert (view.client, view.frame, view._target_client, view._switching, view.available_streams) == ("fresh", None, None, False, [])
  assert calls == ["clear"] and made == [(("camerad", 1), {"conflate": True})]
  ns["_render"](view, None)
  assert calls == ["clear", "placeholder"]
  ui_state.compile_now = False
  ns["_render"](view, None)
  assert calls == ["clear", "placeholder", "connect", "placeholder"]   # connects again once the cameras are allowed
  src = path.read_text(encoding="utf-8")
  assert "ui_state.add_compile_now_callback(self._release_stream)" in src   # also for a view that is not drawn


def test_ui_state_tells_the_views_once_and_only_onroad():
  now, state, told = [100.0], {"compile_now": True}, []
  ns = methods(UI / "ui_state.py", "UIState", {"_update_compile_now", "add_compile_now_callback"},
               {"time": SimpleNamespace(monotonic=lambda: now[0]), "read_parked_state": lambda: state, "Callable": None})
  ui = SimpleNamespace(started=False, compile_now=False, _compile_now_update_time=0.0, _compile_now_callbacks=[])
  ns["add_compile_now_callback"](ui, lambda: told.append(now[0]))

  def tick(dt=0.5):
    now[0] += dt
    ns["_update_compile_now"](ui)
    return ui.compile_now

  assert not tick() and not told
  ui.started = True
  assert tick() and tick() and told == [101.0]
  state = None                       # the manager's state went stale: not compiling
  ns["read_parked_state"] = lambda: None
  assert not tick()
  ns["read_parked_state"] = lambda: {"compile_now": True}
  assert not tick(0.1)               # twice a second is enough
  assert tick() and len(told) == 2
