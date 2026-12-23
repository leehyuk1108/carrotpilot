"""The background update check must not keep using data: rare checks, no download without news, no endless retries."""
import asyncio
from contextlib import nullcontext
import os
from pathlib import Path
import subprocess
import time

import pytest

from openpilot.selfdrive.carrot.server.services import auto_update, git_status


def git(cwd, *args):
  env = {**os.environ, "GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1"}
  ident = ["-c", "user.name=t", "-c", "user.email=t@example.com"]
  return subprocess.run(["git", *ident, *args], cwd=cwd, env=env, check=True, capture_output=True, text=True).stdout.strip()


@pytest.fixture
def repo(tmp_path, monkeypatch):
  source, device = tmp_path / "source", tmp_path / "device"
  source.mkdir()
  git(source, "init", "-q", "-b", "WIP-FR")
  git(source, "commit", "-q", "--allow-empty", "-m", "one")
  git(tmp_path, "clone", "-q", str(source), str(device))
  commands = []
  real_git = git_status._git

  async def recorded(args, timeout=git_status.GIT_TIMEOUT):  # noqa: ASYNC109 -- matches the production Git adapter
    commands.append(args)
    return await real_git(args, timeout)

  monkeypatch.setattr(git_status, "REPO_DIR", str(device))
  monkeypatch.setattr(git_status, "STAGED_UPDATE_MARKER", str(tmp_path / "finalized_marker"))
  monkeypatch.setattr(git_status, "repo_lock", nullcontext)
  monkeypatch.setattr(git_status, "_git", recorded)
  for name, value in (("_cache", None), ("_check", None), ("_failed_downloads", 0), ("_last_failed_download", float("-inf"))):
    monkeypatch.setattr(git_status, name, value)
  return source, device, commands


def network(commands):
  return [next(word for word in args if word in ("ls-remote", "fetch")) for args in commands if {"ls-remote", "fetch"} & set(args)]


def test_nothing_new_asks_once_and_leaves_git_directory_alone(repo):
  _, device, commands = repo
  before = {path: path.stat().st_mtime_ns for path in (device / ".git").rglob("*")}
  status = asyncio.run(git_status.get_git_status(force=True))
  assert (status["state"], status["behind"]) == ("ok", 0)
  assert network(commands) == ["ls-remote"]
  # A changed .git makes the launcher skip an update downloaded from the software menu.
  assert {path: path.stat().st_mtime_ns for path in (device / ".git").rglob("*")} == before


def test_new_commit_is_downloaded_once(repo):
  source, _, commands = repo
  git(source, "commit", "-q", "--allow-empty", "-m", "two")
  for _ in range(2):
    status = asyncio.run(git_status.get_git_status(force=True))
    assert (status["state"], status["behind"], status["target_head"]) == ("ok", 1, git(source, "rev-parse", "HEAD"))
  assert network(commands) == ["ls-remote", "fetch", "ls-remote"]


def test_missing_remote_branch_is_an_error_without_download(repo):
  source, _, commands = repo
  git(source, "branch", "-m", "other")
  status = asyncio.run(git_status.get_git_status(force=True))
  assert status["state"] == "fetch_error" and "remote ref" in status["error"]
  assert network(commands) == ["ls-remote"]


@pytest.mark.parametrize("changed", [False, True])
def test_finished_software_menu_download_is_not_disturbed(repo, tmp_path, changed):
  source, device, commands = repo
  git(source, "commit", "-q", "--allow-empty", "-m", "two")
  (tmp_path / "finalized_marker").touch()
  (device / ".overlay_init").touch()
  newest = max(path.stat().st_mtime for path in (device / ".git").rglob("*"))
  os.utime(device / ".overlay_init", (newest + (-10 if changed else 10),) * 2)
  status = asyncio.run(git_status.get_git_status(force=True))
  assert status["state"] == "ok"
  # Once .git has changed, the launcher would skip that install anyway: check as usual instead of never again.
  assert network(commands) == (["ls-remote", "fetch"] if changed else [])


def test_failed_downloads_back_off_across_targets_and_recover(repo, monkeypatch):
  source, _, commands = repo
  clock = [0.0]
  broken = [True]
  recorded = git_status._git

  async def flaky(args, timeout=git_status.GIT_TIMEOUT):  # noqa: ASYNC109 -- matches the production Git adapter
    if "fetch" in args and broken[0]:
      commands.append(args)
      return 124, "timeout"
    return await recorded(args, timeout)

  monkeypatch.setattr(git_status, "_git", flaky)
  monkeypatch.setattr(git_status.time, "monotonic", lambda: clock[0])
  days = []
  for _day in range(3):
    commands.clear()
    for _ in range(48):
      git(source, "commit", "-q", "--allow-empty", "-m", "newer")  # every check sees another new version
      # Not asyncio.run(get_git_status()): the event loop needs the real clock.
      code, _ = drive(git_status._refresh_upstream("origin", "WIP-FR", True))
      assert code
      clock[0] += git_status.GIT_STATUS_POLL_INTERVAL
    days.append(network(commands).count("fetch"))
  assert days[0] <= 6 and days[1:] == [1, 1]

  # The page may try sooner than the background, but not on every visit.
  commands.clear()
  git_status._last_failed_download = clock[0]
  drive(git_status._refresh_upstream("origin", "WIP-FR", False))
  assert network(commands) == ["ls-remote"]
  clock[0] += git_status.DOWNLOAD_PAGE_RETRY_DELAY
  broken[0] = False
  assert drive(git_status._refresh_upstream("origin", "WIP-FR", False)) == (0, "")
  assert git_status._failed_downloads == 0 and git_status._download_wait(True) == 0


def drive(coroutine):
  """Run on a loop whose clock is not the patched time.monotonic."""
  loop = asyncio.new_event_loop()
  loop.time = time.perf_counter
  try:
    return loop.run_until_complete(coroutine)
  finally:
    loop.close()


def test_visits_share_one_download_and_do_not_hang(repo, monkeypatch):
  runs = []

  async def slow(automatic=False):
    runs.append(automatic)
    await asyncio.sleep(0.2)
    return {"available": True, "state": "ok", "behind": 1, "checked_at": git_status._now()}

  monkeypatch.setattr(git_status, "_read_status", slow)
  monkeypatch.setattr(git_status, "STATUS_WAIT", 0.02)

  async def visits():
    waiting = await asyncio.gather(*(git_status.get_git_status(force=True) for _ in range(5)))
    background = await git_status.get_git_status(force=True, automatic=True)
    return waiting, background

  waiting, background = asyncio.run(visits())
  assert [status["state"] for status in waiting] == ["busy"] * 5
  assert background["state"] == "ok" and len(runs) == 1


def test_loop_is_rare_and_slows_down_while_offline(monkeypatch):
  delays = []
  states = iter(["busy", *["fetch_error"] * 8, "ok", "fetch_error", "ok"])

  async def status(force, automatic):
    assert force and automatic
    return {"state": next(states)}

  async def sleep(delay):
    delays.append(delay)
    if len(delays) == 12:
      raise asyncio.CancelledError

  monkeypatch.setattr(git_status, "get_git_status", status)
  monkeypatch.setattr(git_status.asyncio, "sleep", sleep)
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(git_status.git_status_loop(initial_delay=0))
  assert delays == [60, 60, 120, 240, 480, 960, 1800, 1800, 1800, 1800, 60, 1800]
  assert git_status.GIT_STATUS_TTL > git_status.GIT_STATUS_POLL_INTERVAL  # readers use the loop's result


def test_same_failing_pull_waits_longer_each_time(monkeypatch):
  clock = [0.0]
  attempts = []
  outcome = [False]
  target = ["diverged"]
  monitor = type("Monitor", (), {"ready": lambda self: True})()

  async def status():
    return {"available": True, "state": "ok", "behind": 1, "target_head": target[0], "head": "old", "branch": "WIP-FR"}

  async def fake_git(args, timeout):
    return 0, "WIP-FR" if args[0] == "branch" else "old"

  async def nothing(repo):
    pass

  async def pull(head):
    attempts.append(clock[0])
    return outcome[0], outcome[0], head

  # Every other attempt already fails while preparing, which had no waiting time at all.
  monkeypatch.setattr(auto_update, "prepare_git_pull", lambda repo: (0, "", target[0]) if len(attempts) % 2 else attempts.append(clock[0]) or (1, "x", ""))
  for name, value in (("get_git_status", status), ("repo_lock", nullcontext), ("prepare_repo", nothing), ("_git", fake_git), ("_run_git_pull", pull),
                      ("_record_error", lambda *a, **k: None), ("_last_pull_at", float("-inf")), ("_failed_target", ""), ("_failed_pulls", 0)):
    monkeypatch.setattr(auto_update, name, value)
  monkeypatch.setattr(auto_update.time, "monotonic", lambda: clock[0])

  for _ in range(24 * 60):
    drive(auto_update._attempt_update(monitor))
    clock[0] += 60
  gaps = [int(b - a) for a, b in zip(attempts, attempts[1:], strict=False)]
  assert gaps[:7] == [300, 600, 1200, 2400, 4800, 9600, 19200] and set(gaps[7:]) <= {21600}

  # A new version and a success both start over.
  target[0] = "fixed"
  assert auto_update._pull_cooldown("fixed") == auto_update.AUTO_UPDATE_COOLDOWN
  outcome[0] = True
  auto_update._record_pull_result("fixed", True)
  assert auto_update._failed_pulls == 0


def test_repo_paths_are_the_device_ones():
  assert Path(git_status.STAGED_UPDATE_MARKER) == Path("/data/safe_staging/finalized/.overlay_consistent")
