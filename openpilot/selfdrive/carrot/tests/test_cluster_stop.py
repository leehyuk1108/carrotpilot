import signal
import subprocess
import sys
from pathlib import Path

import pytest

CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

from cluster_stop import StopSignals, darken

needs_hangup = pytest.mark.skipif(not hasattr(signal, "SIGHUP"), reason="no SIGHUP here")

# A HUD in small: what run_demo does with the stop signals, with a cleanup slow enough for a second signal to land in it.
HUD = """
import os, sys, time
sys.path.insert(0, sys.argv[1])
from cluster_stop import StopSignals, darken
class Panel:
  def set_brightness(self, value): os.write(1, b"dark " if value == 0 else b"lit ")
stop = StopSignals()
stop.install()
os.write(1, b"ready ")
while not stop.requested:
  time.sleep(0.01)
darken(Panel())
stop.restore()
os.write(1, b"closed ")
stop.finish()
os.write(1, b"returned")
"""


def run_hud(*signals, before=()):
  proc = subprocess.Popen([*before, sys.executable, "-c", HUD, str(CLUSTER_DIR)], stdout=subprocess.PIPE)
  try:
    out = proc.stdout.read(6)
    assert out == b"ready "
    for signum in signals:
      proc.send_signal(signum)
    rest, _ = proc.communicate(timeout=20)
  finally:
    proc.kill()
  lines = [line for line in rest.decode().replace("\n", " ").split(" ") if line in ("dark", "lit", "closed", "returned")]
  return lines, proc.returncode


@needs_hangup
def test_a_hangup_darkens_the_panel_and_still_ends_the_process():
  # The end is the hangup's own: cluster_autorun must not go on to start the HUD again.
  assert run_hud(signal.SIGHUP) == (["dark", "closed"], -signal.SIGHUP)


@needs_hangup
def test_sigterm_darkens_the_panel_and_returns_as_before():
  assert run_hud(signal.SIGTERM) == (["dark", "closed", "returned"], 0)


@needs_hangup
def test_an_ignored_hangup_stays_ignored():
  previous = signal.signal(signal.SIGHUP, signal.SIG_IGN)
  try:
    stop = StopSignals()
    stop.install()
    assert signal.getsignal(signal.SIGHUP) is signal.SIG_IGN
    stop.restore()
    assert signal.getsignal(signal.SIGHUP) is signal.SIG_IGN
  finally:
    signal.signal(signal.SIGHUP, previous)


def test_a_dead_terminal_does_not_stop_the_cleanup(monkeypatch):
  def dead_terminal(*_args, **_kwargs):
    raise OSError(5, "Input/output error")
  stop = StopSignals()
  monkeypatch.setattr("builtins.print", dead_terminal)
  stop._request(signal.SIGTERM, None)
  assert stop.requested


def test_handlers_are_given_back():
  before = signal.getsignal(signal.SIGTERM)
  stop = StopSignals()
  stop.install()
  assert signal.getsignal(signal.SIGTERM) == stop._request
  stop.restore()
  assert signal.getsignal(signal.SIGTERM) == before
  stop.finish()   # nothing was asked: returns


def test_a_failing_panel_does_not_stop_the_cleanup():
  class Unplugged:
    def set_brightness(self, _value):
      raise RuntimeError("TURZX USB display disconnected")
  darken(Unplugged())
  darken(None)
