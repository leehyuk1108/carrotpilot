"""updated works only when a button asks for it, once per press: retrying by itself cost a full copy of the checkout and
the download again, every 5 minutes, for as long as anything failed."""
import ast
import datetime
import fcntl
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
from collections import defaultdict
from types import SimpleNamespace

import pytest

SOURCE = Path(__file__).parents[1] / "updated.py"
NAMES = {"UserRequest", "WaitTimeHelper", "Updater", "main", "staged_update_ready", "set_consistent_flag", "write_time_to_param"}


class Params(dict):
  def get_bool(self, key):
    return bool(self.get(key))

  def put(self, key, value):
    self[key] = value
    if key == "UpdaterState":
      self.states.append(value)

  put_bool = put


class Done(Exception):
  pass


@pytest.fixture
def updated(tmp_path):
  """The production functions with the overlay, the network and the clock replaced. calls records what they did."""
  tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
  body = [n for n in tree.body if getattr(n, "name", None) in NAMES]
  assert {n.name for n in body} == NAMES
  base, staging = tmp_path / "openpilot", tmp_path / "staging"
  (base / ".git").mkdir(parents=True)
  (staging / "finalized").mkdir(parents=True)
  params, calls = Params(InstallDate=1), []
  params.states = []

  def run(cmd, cwd=None):
    calls.append(" ".join(cmd[:3]))
    if cmd[1] == "ls-remote" and state.offline:
      raise subprocess.CalledProcessError(128, cmd, "could not resolve host")
    return subprocess.run(cmd, cwd=cwd, check=True, capture_output=True, text=True).stdout if cmd[0] == "find" else ""

  log = SimpleNamespace(**dict.fromkeys(("info", "warning", "event", "exception"), lambda *a, **k: None))
  state = SimpleNamespace(offline=False, clock=True, params=params, calls=calls, base=base, staging=staging)
  ns = {"os": os, "re": re, "fcntl": fcntl, "signal": signal, "threading": threading, "datetime": datetime, "subprocess": subprocess,
        "defaultdict": defaultdict, "Path": Path, "cloudlog": log, "Params": lambda: params, "run": run,
        "psutil": SimpleNamespace(Process=lambda: None, LINUX=False), "system_time_valid": lambda: state.clock,
        "BASEDIR": str(base), "STAGING_ROOT": str(staging), "FINALIZED": str(staging / "finalized"),
        "OVERLAY_INIT": base / ".overlay_init", "LOCK_FILE": str(tmp_path / "lock"), "HARDWARE": None, "OVERLAY_MERGED": "",
        "init_overlay": lambda: calls.append("overlay"), "dismount_overlay": lambda: None}
  handlers = {s: signal.getsignal(s) for s in (signal.SIGHUP, signal.SIGUSR1)}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(SOURCE), "exec"), ns)
  updater = ns["Updater"]
  updater.check_for_update = lambda self: calls.append("check")
  updater.fetch_update = lambda self: calls.append("fetch")
  updater.set_params = lambda self, ok, failed, error: params.update(ok=ok, failed=failed, error=error)

  def press(*requests):
    """Run main() until every button press was handled and it waits again."""
    todo = list(requests)
    wait = ns["WaitTimeHelper"].wait

    def waiting(helper):
      if not todo:
        assert not helper.ready_event.is_set()   # nothing left to do by itself
        raise Done
      os.kill(os.getpid(), {"check": signal.SIGUSR1, "fetch": signal.SIGHUP}[todo.pop(0)])
      return wait(helper)

    ns["WaitTimeHelper"].wait = waiting
    try:
      with pytest.raises(Done):
        ns["main"]()
    finally:
      ns["WaitTimeHelper"].wait = wait

  state.press, state.ns = press, ns
  yield state
  for number, handler in handlers.items():
    signal.signal(number, handler)


def test_starting_uses_no_network_and_copies_nothing(updated):
  updated.press()
  assert updated.calls == [] and updated.params["UpdaterState"] == "idle" and updated.params["failed"] == 0


def test_each_press_is_one_attempt(updated):
  updated.press("check")
  assert updated.calls == ["git ls-remote --heads", "overlay", "check"]
  updated.calls.clear()
  updated.press("fetch")
  assert updated.calls == ["git ls-remote --heads", "overlay", "check", "fetch"]
  assert "UpdaterLastFetchTime" in updated.params and updated.params["ok"] and updated.params["failed"] == 0


def test_offline_fails_once_and_leaves_the_overlay_alone(updated):
  updated.offline = True
  updated.press("fetch")
  assert updated.calls == ["git ls-remote --heads"]
  assert "could not resolve host" in updated.params["error"] and updated.params["failed"] == 1
  assert updated.params["UpdaterState"] == "idle"         # the button works again
  updated.calls.clear()
  updated.offline = False
  updated.press("fetch")
  assert updated.calls[-1] == "fetch" and updated.params["error"] is None


def test_a_clock_that_is_not_set_is_reported_without_any_network(updated):
  updated.clock = False
  updated.press("check")
  assert updated.calls == [] and "clock" in updated.params["error"]


def test_a_finished_download_survives_a_restart_until_git_changes(updated, monkeypatch):
  marker = updated.staging / "finalized" / ".overlay_consistent"
  init = updated.base / ".overlay_init"
  real_run = updated.ns["run"]
  heads = {str(updated.base): "old", str(updated.staging / "finalized"): "new"}
  updated.ns["run"] = lambda cmd, cwd=None: heads[cwd] if cmd[1] == "rev-parse" else real_run(cmd, cwd)
  init.touch()
  marker.touch()
  os.utime(updated.base / ".git", (1, 1))
  updated.press()
  assert marker.is_file()                                 # launch_chffrplus.sh installs it at the next boot
  heads[str(updated.staging / "finalized")] = "old"       # already installed
  updated.press()
  assert not marker.is_file()
  heads[str(updated.staging / "finalized")] = "new"
  marker.touch()
  os.utime(init, (1, 1))
  (updated.base / ".git" / "FETCH_HEAD").touch()          # .git moved on: launch would skip it
  updated.press()
  assert not marker.is_file()
