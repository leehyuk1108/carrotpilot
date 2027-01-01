"""Keep one loading window across Params, model preparation and SCons.

The launcher signals success without waiting for animation. Yield the display
immediately to a new UI or alert, even in the middle of a welcome sweep.
"""

import os
import re
import time
import stat
import pyray as rl

from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.loading.options import STILL, write_text


def _welcome_active(parent):
  # An unlinked private FIFO is the launcher's end-of-loading signal.
  try:
    return os.getppid() == parent and parent != 1 and os.fstat(0).st_nlink == 1
  except OSError:
    return False


def _next_display(lines):
  # AGNOS magic.py keeps its neutral background hidden while a display client is connected.
  # Count established clients only. The listening socket is also listed here.
  return sum(1 for line in lines if line.rstrip().endswith(b" /tmp/drmfd.sock") and line.split()[5:6] == [b"03"]) >= 2


def _wait_for_display(parent):
  deadline = time.monotonic() + 15.0
  while time.monotonic() < deadline and os.getppid() == parent:
    try:
      with open("/proc/net/unix", "rb") as clients:
        if _next_display(clients):
          return "next display"
    except OSError:
      return "unavailable"
    time.sleep(0.10)
  return "timeout or parent exit"


def _release_session(session):
  for path in ("finish", "input"):
    try:
      os.unlink(session + "/" + path)
    except OSError:
      pass
  try:
    os.rmdir(session)
  except OSError:
    pass


def _display_claimed():
  try:
    with open("/proc/net/unix", "rb") as clients:
      return _next_display(clients)
  except OSError:
    return True


def run(session, spinner_factory):
  parent = os.getppid()
  if not re.fullmatch(r"/tmp/hl-boot-[a-zA-Z0-9_]{8}", session):
    return
  try:
    fifo = os.fstat(0)
    if not stat.S_ISFIFO(fifo.st_mode) or not os.path.samestat(fifo, os.lstat(session + "/input")):
      return
  except OSError:
    return
  if not _welcome_active(parent):
    return
  gui_app.init_window("Spinner", font_weights=(FontWeight.NORMAL, FontWeight.PRETENDARD))
  spinner = spinner_factory()
  os.set_blocking(0, False)
  pending = b""
  final_frame = finishing = steady = False
  for drawing in gui_app.render():
    if final_frame:
      # EndDrawing has swapped the last frame. Keep it lit without more draws.
      _release_session(session)
      _wait_for_display(parent)
      os._exit(0)
    if not _welcome_active(parent):
      break
    try:
      packet = os.read(0, 65536)
    except BlockingIOError:
      packet = b""
    if packet:
      parts = (pending + packet).split(b"\n")
      pending = parts.pop()[:4096]
      for part in parts:
        if part:
          spinner.set_text(part.decode("utf-8", "replace"))

    art = spinner.art
    if art and not steady and time.monotonic() - art.start > max(2.4, art.intro):
      rl.set_target_fps(10)
      gui_app._target_fps = 10
      steady = True

    if finishing or os.path.exists(session + "/finish"):
      if not art or not drawing or _display_claimed():
        _release_session(session)
        os._exit(0)
      finishing = True
      if time.monotonic() - art.start < art.intro:
        art.paint()
      else:
        art.paint(100, complete=True)
        if art.opts.minimum:
          try:
            write_text(STILL, str(art.start + art.opts.minimum))
          except OSError:
            pass
        final_frame = True
      continue
    spinner.render(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
  _release_session(session)
