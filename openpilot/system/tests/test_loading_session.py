"""Exercise loading handoff with a FIFO and fake time, without touching DRM."""

import itertools
import os
import sys
import tempfile
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.system.ui.loading import art, session, options
from openpilot.system.ui.loading.options import Options


pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="AGNOS uses a Linux FIFO")


def test_fast_and_slow_builds(monkeypatch):
  for settings in itertools.product((True, False), ("slow", "normal", "fast"), (0, 3, 5, 10), (True, False)):
    for tick in (0, 1, 25, 80):
      with monkeypatch.context() as mp:
        run_build(mp, Options("white", *settings), tick)


def test_display_takeover(monkeypatch):
  run_build(monkeypatch, Options("white"), 0, claimed=True)


def run_build(mp, opts, finish, claimed=False, check_ends=True):
  now = [0.0]
  draws, frames = [], []
  with ExitStack() as stack:
    directory = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="hl-boot-", dir="/tmp")))
    fifo = directory / "input"
    os.mkfifo(fifo, 0o600)
    fd = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)
    stack.callback(os.close, fd)
    # Keep the runner's real stdin intact.
    stream = SimpleNamespace(
      fstat=lambda _: os.fstat(fd),
      lstat=os.lstat,
      path=os.path,
      getppid=lambda: 42,
      set_blocking=lambda *_: None,
      read=lambda _, n: os.read(fd, n),
      unlink=os.unlink,
      rmdir=os.rmdir,
      _exit=sys.exit,
    )
    mp.setattr(session, "os", stream)
    mp.setattr(session, "time", SimpleNamespace(monotonic=lambda: now[0]))
    mp.setattr(art, "monotonic", lambda: now[0])
    mp.setattr(session, "_display_claimed", lambda: claimed)
    mp.setattr(session, "_wait_for_display", lambda _: None)
    mp.setattr(session.rl, "set_target_fps", lambda _: None)
    marker = directory.parent / (directory.name + "-test")
    stack.callback(marker.unlink, missing_ok=True)
    mp.setattr(session, "STILL", marker)
    mp.setattr(art.rl, "load_texture", lambda _: SimpleNamespace(id=1))
    light = art.LoadingArt(opts)
    light.blit = lambda *cmd: draws.append(cmd)

    def tick():
      for idx in range(200):
        now[0] = idx / 20
        if idx == finish:
          (directory / "finish").touch()
        if idx == 1:
          os.write(fd, b"90\n")
        draws.clear()
        yield True
        if draws:
          frames.append((now[0], list(draws)))

    app = SimpleNamespace(init_window=lambda *args, **kwargs: None, render=tick, width=536, height=240)
    mp.setattr(session, "gui_app", app)
    spinner = SimpleNamespace(art=light, progress=None)
    spinner.set_text = lambda s: setattr(spinner, "progress", int(s))
    spinner.render = lambda _: light.paint(spinner.progress if opts.progress else None)
    with pytest.raises(SystemExit) as done:
      session.run(str(directory), lambda: spinner)
    assert done.value.code == 0
    assert not fifo.exists()
    if claimed:
      assert not frames
      return
    when, last = frames[-1]
    assert when >= max(light.intro, finish / 20)
    assert when < max(light.intro, finish / 20) + 0.051
    if check_ends:
      assert (last[-1][3], last[-1][6]) == (128, 1.0)
    assert (frames[0][1] != last) == opts.welcome
    assert marker.exists() == bool(opts.minimum)
    if opts.minimum:
      assert float(marker.read_text()) == opts.minimum


def test_home_still_only_during_remaining_time(monkeypatch, tmp_path):
  from openpilot.selfdrive.ui.mici.layouts import welcome

  marker = tmp_path / "still"
  monkeypatch.setattr(options, "STILL", marker)
  monkeypatch.setattr(welcome, "time", SimpleNamespace(monotonic=lambda: now[0]))
  monkeypatch.setattr(art.rl, "load_texture", lambda _: SimpleNamespace(id=1))
  monkeypatch.setattr(art.rl, "unload_texture", lambda _: released.append(True))
  monkeypatch.setattr(art.LoadingArt, "paint", lambda self, *args, **kwargs: shown.append(kwargs["complete"]))
  for duration in (0, 3, 5, 10):
    monkeypatch.setattr(options, "read_profile", lambda d=duration: Options("white", True, "normal", d, True))
    for offset in (2.2, 4.5, 6.2, 11):
      marker.write_text(str(10 + duration))
      shown, released, now = [], [], [10 + offset]
      home = SimpleNamespace(_boot_checked=False, _boot_art=None, rect=SimpleNamespace(x=0))
      step = welcome.MiciWelcomeLayout._boot_still
      assert step(home) == (offset < duration)
      assert bool(shown) == (offset < duration)
      assert not marker.exists()
      now[0] = 22
      assert not step(home)
      assert home._boot_art is None
      assert len(released) == int(offset < duration)


def test_fade_frame(monkeypatch):
  theme = options.theme_for("white")
  monkeypatch.setattr(art, "theme_for", lambda _: theme._replace(style="fade", preview=theme.background))
  monkeypatch.setattr(art.rl, "load_texture", lambda _: SimpleNamespace(id=1))
  now = [0.0]
  monkeypatch.setattr(art, "monotonic", lambda: now[0])
  intro = art.LoadingArt(Options("example"))
  draws = []
  intro.blit = lambda *cmd: draws.append(cmd)
  for now[0] in (0.0, 0.86, 1.72):
    intro.paint()
  assert [frame[-1] for frame in draws] == [0.0, 0.5, 1.0]
  assert draws[-1][:6] == (0, 14, 536, 240, 0, 0)


def test_sequence_builds_and_takeover(monkeypatch):
  for settings in itertools.product((True, False), ("slow", "normal", "fast"), (0, 5), (True, False)):
    for tick in (0, 2, 60):
      with monkeypatch.context() as mp:
        run_build(mp, Options("genesis", *settings), tick, check_ends=False)
  run_build(monkeypatch, Options("genesis"), 0, claimed=True, check_ends=False)
