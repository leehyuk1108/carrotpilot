import asyncio
from contextlib import nullcontext
import fcntl
import os
from pathlib import Path
import subprocess
import sys
import types

import pytest

from openpilot.selfdrive.carrot.server.services import auto_update, git_state
from openpilot.selfdrive.carrot.server.services.auto_update import (
  AUTO_REBOOT_DISENGAGED,
  AUTO_REBOOT_OFF,
  AUTO_REBOOT_PARK,
  AutoRebootCondition,
)


def test_manager_must_be_live_after_any_length_build_and_restart():
  ready = auto_update.ManagerReady(delay=10)
  for now in range(600):
    assert not ready.update(now, False)
  for now in range(600, 610):
    assert not ready.update(now, True)
  assert ready.update(610, True)
  assert not ready.update(611, False)
  assert not ready.update(612, True)
  # A gap in observations cannot count as continuous healthy operation either.
  assert not ready.update(630, True)


def test_manager_monitor_retries_when_messaging_is_not_built_yet(monkeypatch):
  built = False
  clock = 0.0

  def submaster(services):
    if not built:
      raise ImportError("native messaging not built")
    return types.SimpleNamespace(valid={"managerState": True}, alive={"managerState": True}, update=lambda _: None)

  cereal = types.ModuleType("openpilot.cereal")
  cereal.messaging = types.SimpleNamespace(SubMaster=submaster)
  monkeypatch.setitem(sys.modules, "openpilot.cereal", cereal)
  monkeypatch.setattr(auto_update.time, "monotonic", lambda: clock)
  monitor = auto_update.ManagerMonitor()
  assert not monitor.ready()
  built = True
  for tick in range(11):
    clock = float(tick)
    ready = monitor.ready()
  assert ready


@pytest.mark.parametrize("phase", ["building", "restarting", "busy", "jetson", "ready"])
def test_update_waits_for_manager_and_checkout_lock(monkeypatch, phase):
  from openpilot.common.repo_update import RepoBusyError
  readiness = iter([False] if phase == "building" else [True, False] if phase == "restarting" else [True] * 5)
  monitor = type("Monitor", (), {"ready": lambda self: next(readiness)})()
  calls = []

  async def status():
    calls.append("status")
    return {"available": True, "state": "ok", "behind": 1, "target_head": "new", "head": "old", "branch": "carrot-wip"}

  def lock():
    if phase == "busy":
      raise RepoBusyError("another operation")
    return nullcontext()

  async def prepare(repo):
    calls.append("prepare")

  async def git(args, timeout):
    return 0, "carrot-wip" if args[0] == "branch" else "old"

  async def pull(target):
    calls.append("pull")
    return True, True, target

  monkeypatch.setattr(auto_update, "get_git_status", status)
  monkeypatch.setattr(auto_update, "repo_lock", lock)
  # It began while git was asked about the new version.
  monkeypatch.setattr(auto_update, "_jetson_update_running", lambda: phase == "jetson" and "status" in calls)
  monkeypatch.setattr(auto_update, "prepare_repo", prepare)
  monkeypatch.setattr(auto_update, "prepare_git_pull", lambda repo: (0, "verified", "new"))
  monkeypatch.setattr(auto_update, "_git", git)
  monkeypatch.setattr(auto_update, "_run_git_pull", pull)
  monkeypatch.setattr(auto_update, "_last_pull_at", float("-inf"))
  monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda *args, **kwargs: {})
  result = asyncio.run(auto_update._attempt_update(monitor))
  assert ("pull" in calls) == (phase == "ready")
  assert result[1] == (phase == "ready")
  if phase == "building":
    assert not calls


def test_manual_pull_clears_verified_lock_error_and_preserves_receipt(tmp_path, monkeypatch):
  monkeypatch.setattr(git_state, "CARROT_STATE_DIR", str(tmp_path))
  monkeypatch.setattr(git_state, "CARROT_GIT_STATE_PATH", str(tmp_path / "git.json"))
  alerts = []
  monkeypatch.setattr(auto_update, "_set_auto_update_alert", lambda show: alerts.append(show))
  monkeypatch.setattr(subprocess, "run", lambda *args, **kwargs: subprocess.CompletedProcess(args, 0))
  git_state.write_auto_update_event("error", error_code="reset_failed", error="index.lock: File exists", reboot_requested_head="receipt")
  auto_update.clear_recovered_git_ref_error()
  assert git_state.read_auto_update_state()["status"] == "idle"
  assert git_state.read_auto_update_state()["reboot_requested_head"] == "receipt"
  assert alerts == [False]


def test_manual_pull_keeps_lock_alert_when_checkout_verification_fails(monkeypatch):
  monkeypatch.setattr(auto_update, "read_auto_update_state", lambda: {
    "status": "error", "error_code": "reset_failed", "error": "index.lock: File exists",
  })
  monkeypatch.setattr(subprocess, "run", lambda *args, **kwargs: subprocess.CompletedProcess(args, 1))
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda *args, **kwargs: pytest.fail("must preserve alert"))
  auto_update.clear_recovered_git_ref_error()


def test_park_reboot_requires_valid_disengaged_park_state():
  condition = AutoRebootCondition(AUTO_REBOOT_PARK)

  assert not condition.update(now=0.0, selfdrive_valid=False, engaged=False, car_state_valid=True, gear_shifter="park")
  assert not condition.update(now=0.1, selfdrive_valid=True, engaged=True, car_state_valid=True, gear_shifter="park")
  assert not condition.update(now=0.2, selfdrive_valid=True, engaged=False, car_state_valid=True, gear_shifter="drive")
  assert condition.update(now=0.3, selfdrive_valid=True, engaged=False, car_state_valid=True, gear_shifter="park")


def test_disengaged_reboot_requires_one_continuous_second():
  condition = AutoRebootCondition(AUTO_REBOOT_DISENGAGED)

  assert not condition.update(now=10.0, selfdrive_valid=True, engaged=False)
  assert not condition.update(now=10.9, selfdrive_valid=True, engaged=False)
  assert condition.update(now=11.0, selfdrive_valid=True, engaged=False)


def test_disengaged_timer_resets_when_state_is_engaged_or_invalid():
  condition = AutoRebootCondition(AUTO_REBOOT_DISENGAGED)

  assert not condition.update(now=1.0, selfdrive_valid=True, engaged=False)
  assert not condition.update(now=1.8, selfdrive_valid=True, engaged=True)
  assert not condition.update(now=2.0, selfdrive_valid=True, engaged=False)
  assert not condition.update(now=2.8, selfdrive_valid=False, engaged=False)
  assert not condition.update(now=3.0, selfdrive_valid=True, engaged=False)
  assert condition.update(now=4.0, selfdrive_valid=True, engaged=False)


def test_offroad_reboot_requires_one_continuous_second_without_selfdrive_state():
  condition = AutoRebootCondition(AUTO_REBOOT_DISENGAGED)

  assert not condition.update(
    now=20.0,
    selfdrive_valid=False,
    engaged=False,
    device_state_valid=True,
    device_started=False,
  )
  assert not condition.update(
    now=20.9,
    selfdrive_valid=False,
    engaged=False,
    device_state_valid=True,
    device_started=False,
  )
  assert condition.update(
    now=21.0,
    selfdrive_valid=False,
    engaged=False,
    device_state_valid=True,
    device_started=False,
  )


def test_reboot_waits_until_a_jetson_ssd_is_made(monkeypatch, tmp_path):
  from openpilot.system.hardware import automatic_shutdown
  class SubMaster:
    def __init__(self, services):
      self.valid = self.alive = dict.fromkeys(services, True)
    def update(self, timeout):
      pass
    def __getitem__(self, service):
      return types.SimpleNamespace(enabled=False, gearShifter="park", started=False)

  messaging = types.SimpleNamespace(SubMaster=SubMaster)
  monkeypatch.setitem(sys.modules, "openpilot.cereal", types.SimpleNamespace(messaging=messaging))
  monkeypatch.setattr(auto_update, "_auto_reboot_mode", lambda: AUTO_REBOOT_PARK)
  monkeypatch.setattr(automatic_shutdown.restart_lock.__wrapped__, "__defaults__", (tmp_path,))

  def locked():
    fd = os.open(tmp_path, os.O_RDONLY)
    try:
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      return True
    finally:
      os.close(fd)
    return False

  events, answers = [], [True] * 4 + [False]
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda status, **_: events.append((status, locked())) or True)
  monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
  monkeypatch.setattr(auto_update, "AUTO_REBOOT_POLL_INTERVAL", 0)
  monkeypatch.setattr(auto_update, "_jetson_disk_running", lambda: locked() and answers.pop(0))
  monkeypatch.setattr(auto_update, "_request_reboot", lambda: events.append(("asked", locked())))
  asyncio.run(asyncio.wait_for(auto_update._wait_for_auto_reboot(AUTO_REBOOT_PARK, "a" * 40), 5))
  # Looked and asked in one piece. Nothing says "requested" before that: the next time would be taken for a second one.
  assert events == [("reboot_pending", False), ("reboot_requested", True), ("asked", True)] and not answers and not locked()


def test_onroad_without_valid_selfdrive_state_does_not_reboot():
  condition = AutoRebootCondition(AUTO_REBOOT_DISENGAGED)

  assert not condition.update(
    now=30.0,
    selfdrive_valid=False,
    engaged=False,
    device_state_valid=True,
    device_started=True,
  )
  assert not condition.update(
    now=32.0,
    selfdrive_valid=False,
    engaged=False,
    device_state_valid=True,
    device_started=True,
  )


def test_off_mode_never_requests_reboot():
  condition = AutoRebootCondition(AUTO_REBOOT_OFF)

  assert not condition.update(now=100.0, selfdrive_valid=True, engaged=False, car_state_valid=True, gear_shifter="park")


def test_failed_fetch_never_uses_stale_behind_count():
  assert auto_update._verified_update_target({
    "available": False,
    "state": "fetch_error",
    "behind": 3,
    "target_head": "stale-head",
  }) == (0, "")
  assert auto_update._verified_update_target({
    "available": True,
    "state": "ok",
    "behind": 3,
    "target_head": "verified-head",
  }) == (3, "verified-head")


def test_git_pull_reports_success_without_arming_reboot_when_nothing_changed(monkeypatch):
  responses = iter([
    (0, "old-head"),
    (0, "HEAD is now at old-head"),
    (0, "Already up to date."),
    (0, "old-head"),
    (0, "old-head"),
  ])
  errors = []

  async def fake_git(args, timeout):
    del args, timeout
    return next(responses)

  monkeypatch.setattr(auto_update, "_git", fake_git)
  monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda status, **fields: {"status": status, **fields})
  monkeypatch.setattr(auto_update, "_record_error", lambda code, detail, **fields: errors.append((code, detail, fields)))

  assert asyncio.run(auto_update._run_git_pull("old-head")) == (True, False, "old-head")
  assert errors[0][0] == "head_unchanged"


def test_git_pull_reports_actual_update_and_records_pull_time(monkeypatch):
  responses = iter([
    (0, "old-head"),
    (0, "HEAD is now at old-head"),
    (0, "Updating old-head..new-head\nFast-forward\n 2 files changed"),
    (0, "new-head"),
    (0, "new-head"),
  ])
  recorded = []
  commands = []

  async def fake_git(args, timeout):
    commands.append(args)
    return next(responses)

  async def fake_notify(old_head):
    recorded.append(("notify", old_head))

  monkeypatch.setattr(auto_update, "_git", fake_git)
  monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda status, **fields: {"status": status, **fields})
  monkeypatch.setattr(auto_update, "_set_auto_update_alert", lambda show, detail="": recorded.append(("alert", show)))
  monkeypatch.setattr(auto_update, "write_git_pull_time", lambda: recorded.append(("time", None)))
  monkeypatch.setattr(auto_update, "_notify_cwp", fake_notify)

  assert asyncio.run(auto_update._run_git_pull("new-head")) == (True, True, "new-head")
  assert recorded == [("alert", False), ("time", None), ("notify", "old-head")]
  assert ["merge", "--ff-only", "new-head"] in commands
  assert not any(args[0] == "pull" for args in commands)


def test_git_pull_failure_is_persisted_and_never_reports_update(monkeypatch):
  responses = iter([
    (0, "old-head"),
    (0, "HEAD is now at old-head"),
    (1, "fatal: unable to access remote"),
  ])
  errors = []

  async def fake_git(args, timeout):
    del args, timeout
    return next(responses)

  monkeypatch.setattr(auto_update, "_git", fake_git)
  monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda status, **fields: {"status": status, **fields})
  monkeypatch.setattr(auto_update, "_record_error", lambda code, detail, **fields: errors.append((code, detail, fields)))

  assert asyncio.run(auto_update._run_git_pull("new-head")) == (False, False, "")
  assert errors[0][0:2] == ("pull_failed", "fatal: unable to access remote")
  assert errors[0][2]["old_head"] == "old-head"
  assert errors[0][2]["target_head"] == "new-head"
  assert errors[0][2]["reset_rc"] == 0
  assert errors[0][2]["pull_rc"] == 1


def test_git_pull_does_not_modify_repo_when_attempt_cannot_be_persisted(monkeypatch):
  calls = []
  errors = []

  async def fake_git(args, timeout):
    del timeout
    calls.append(args)
    return 0, "old-head"

  monkeypatch.setattr(auto_update, "_git", fake_git)
  monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda status, **fields: {})
  monkeypatch.setattr(auto_update, "_record_error", lambda code, detail, **fields: errors.append((code, detail, fields)))

  assert asyncio.run(auto_update._run_git_pull("new-head")) == (False, False, "")
  assert calls == [["rev-parse", "HEAD"]]
  assert errors[0][0] == "state_write_failed"


def test_same_target_that_already_requested_reboot_is_blocked_before_git_pull(monkeypatch):
  errors = []

  async def fail_git(args, timeout):
    raise AssertionError(f"git should not run: {args} {timeout}")

  monkeypatch.setattr(auto_update, "_git", fail_git)
  monkeypatch.setattr(auto_update, "read_auto_update_state", lambda: {
    "status": "reboot_requested",
    "reboot_requested_head": "same-head",
  })
  monkeypatch.setattr(auto_update, "_record_error", lambda code, detail, **fields: errors.append((code, detail, fields)))

  assert asyncio.run(auto_update._run_git_pull("same-head")) == (False, False, "")
  assert errors[0][0] == "duplicate_reboot_blocked"
  assert errors[0][2]["blocked"] is True


def test_git_pull_requires_new_head_to_match_upstream(monkeypatch):
  responses = iter([
    (0, "old-head"),
    (0, "HEAD is now at old-head"),
    (0, "Updating old-head..unexpected-head\nFast-forward"),
    (0, "unexpected-head"),
    (0, "expected-head"),
  ])
  errors = []

  async def fake_git(args, timeout):
    del args, timeout
    return next(responses)

  monkeypatch.setattr(auto_update, "_git", fake_git)
  monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda status, **fields: {"status": status, **fields})
  monkeypatch.setattr(auto_update, "_record_error", lambda code, detail, **fields: errors.append((code, detail, fields)))

  assert asyncio.run(auto_update._run_git_pull("expected-head")) == (True, False, "unexpected-head")
  assert errors[0][0] == "head_mismatch"


def test_auto_update_state_survives_as_bounded_history(tmp_path, monkeypatch):
  state_path = tmp_path / "git.json"
  monkeypatch.setattr(git_state, "CARROT_STATE_DIR", str(tmp_path))
  monkeypatch.setattr(git_state, "CARROT_GIT_STATE_PATH", str(state_path))

  requested = git_state.write_auto_update_event(
    "reboot_requested",
    target_head="target-head",
    reboot_requested_head="target-head",
  )
  assert requested["reboot_requested_head"] == "target-head"

  for index in range(git_state.AUTO_UPDATE_HISTORY_LIMIT + 3):
    assert git_state.write_auto_update_event("error", error_code=f"error-{index}")

  data = git_state.read_git_state()
  assert data["auto_update"]["reboot_requested_head"] == "target-head"
  assert data["auto_update"]["error_code"] == f"error-{git_state.AUTO_UPDATE_HISTORY_LIMIT + 2}"
  assert len(data["auto_update_history"]) == git_state.AUTO_UPDATE_HISTORY_LIMIT


@pytest.mark.parametrize("error", [
  "fatal: couldn't find remote ref refs/heads/release-tizi-staging",
  "fatal: Cannot fast-forward to multiple branches.",
])
def test_manual_pull_recovery_clears_ref_error_but_preserves_reboot_receipt(tmp_path, monkeypatch, error):
  monkeypatch.setattr(git_state, "CARROT_STATE_DIR", str(tmp_path))
  monkeypatch.setattr(git_state, "CARROT_GIT_STATE_PATH", str(tmp_path / "git.json"))
  alerts = []
  monkeypatch.setattr(auto_update, "_set_auto_update_alert", lambda show: alerts.append(show))
  git_state.write_auto_update_event(
    "error", error_code="pull_failed", error=error,
    reboot_requested_head="already-requested",
  )

  auto_update.clear_recovered_git_ref_error()

  state = git_state.read_auto_update_state()
  assert state["status"] == "idle"
  assert state["error"] == ""
  assert state["reboot_requested_head"] == "already-requested"
  assert alerts == [False]
  assert git_state.read_git_state()["auto_update_history"][0]["error_code"] == "pull_failed"


def test_manual_pull_does_not_clear_unrelated_or_reboot_errors(monkeypatch):
  def unexpected(*args, **kwargs):
    raise AssertionError("unrelated failure must remain visible")

  monkeypatch.setattr(auto_update, "write_auto_update_event", unexpected)
  monkeypatch.setattr(auto_update, "_set_auto_update_alert", unexpected)
  for state in [
    {"status": "error", "error_code": "head_mismatch", "error": "incorrect HEAD"},
    {"status": "reboot_blocked", "error_code": "duplicate_reboot_blocked"},
    {"status": "error", "error_code": "pull_failed", "error": "connection failed"},
  ]:
    monkeypatch.setattr(auto_update, "read_auto_update_state", lambda state=state: state)
    auto_update.clear_recovered_git_ref_error()


@pytest.mark.parametrize("status,enabled,shown", [
  ("error", False, False),
  ("error", True, True),
  ("reboot_blocked", False, True),  # an update that is already here still waits for a reboot
  ("updated", False, True),
])
def test_web_does_not_repeat_an_old_failure_once_auto_update_is_off(monkeypatch, status, enabled, shown):
  state = {"status": status, "event_id": "1", "error_code": "pull_failed"}
  monkeypatch.setattr(auto_update, "read_auto_update_state", lambda: dict(state))
  monkeypatch.setattr(auto_update, "read_web_settings", lambda: {"auto_update_git_pull": enabled})
  assert auto_update.shown_auto_update_state() == (state if shown else {})


def test_git_status_route_uses_the_shown_state():
  # The route module needs the native Params, so read its source.
  source = (Path(auto_update.__file__).parents[1] / "features/tools/routes.py").read_text(encoding="utf-8")
  assert '"auto_update": shown_auto_update_state()' in source


@pytest.mark.parametrize("busy", [False, True])
def test_a_pull_by_hand_waits_for_the_jetson(monkeypatch, busy):
  from openpilot.common.repo_update import RepoBusyError
  monkeypatch.setattr(auto_update, "repo_lock", nullcontext)
  monkeypatch.setattr(auto_update, "_jetson_update_running", lambda: busy)
  with pytest.raises(RepoBusyError) if busy else nullcontext():
    with auto_update.checkout_lock():
      assert not busy
