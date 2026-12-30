import asyncio
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import types

import pytest

from openpilot.common import repo_update
from openpilot.selfdrive.carrot.server.services.git_config import prepare_git_pull, repair_git_config


def git(repo, *args, check=True):
  proc = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, encoding="utf-8", errors="replace")
  if check:
    assert proc.returncode == 0, proc.stdout + proc.stderr
  return proc.stdout.strip() if check else proc


@pytest.fixture(autouse=True)
def isolated_git(monkeypatch):
  monkeypatch.setenv("GIT_CONFIG_GLOBAL", os.devnull)
  monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")
  monkeypatch.setenv("GIT_TERMINAL_PROMPT", "0")


def checkout(tmp_path, branch="carrot-wip"):
  seed, remote, device = (tmp_path / name for name in ("seed", "origin.git", "device"))
  seed.mkdir()
  git(seed, "init", "-b", branch)
  git(seed, "config", "user.name", "Git repair test")
  git(seed, "config", "user.email", "test@example.invalid")
  (seed / "version.txt").write_text("old\n")
  git(seed, "add", "version.txt")
  git(seed, "commit", "-qm", "initial")
  git(tmp_path, "clone", "--bare", str(seed), str(remote))
  git(tmp_path, "clone", "--depth=1", "--branch", branch, remote.as_uri(), str(device))
  (seed / "version.txt").write_text("new\n")
  git(seed, "commit", "-qam", "update")
  git(seed, "push", str(remote), branch)
  return seed, remote, device


@pytest.mark.parametrize("branch", ["carrot-wip", "carrot-cinque-terre", "carrot-bmr_v6"])
def test_migrated_fetch_and_upstream_repaired_without_switching_model(tmp_path, branch):
  _, remote, device = checkout(tmp_path, branch)
  old_spec = "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging"
  git(device, "config", "--replace-all", "remote.origin.fetch", old_spec)
  git(device, "config", f"branch.{branch}.merge", "refs/heads/release-tizi-staging")
  before = git(device, "rev-parse", "HEAD")
  failed = git(device, "pull", "--ff-only", check=False)
  assert failed.returncode != 0
  assert "couldn't find remote ref refs/heads/release-tizi-staging" in failed.stderr

  rc, output = repair_git_config(str(device))

  assert rc == 0, output
  assert "Removed obsolete fetch ref" in output
  assert f"Upstream repaired: {branch} -> origin/{branch}" in output
  assert git(device, "branch", "--show-current") == branch
  assert git(device, "rev-parse", "HEAD") == before
  assert git(device, "remote", "get-url", "origin") == remote.as_uri()
  git(device, "pull", "--ff-only")
  assert git(device, "rev-parse", "HEAD") == git(remote, "rev-parse", f"refs/heads/{branch}")


def test_removes_duplicate_stale_refs_but_preserves_custom_mappings_and_changes(tmp_path):
  _, _, device = checkout(tmp_path)
  old_spec = "+refs/heads/deleted:refs/remotes/origin/deleted"
  for spec in [old_spec, old_spec, "+refs/tags/*:refs/tags/*", "^refs/heads/private/*"]:
    git(device, "config", "--add", "remote.origin.fetch", spec)
  (device / "version.txt").write_text("local staged change\n")
  git(device, "add", "version.txt")
  (device / "untracked.txt").write_text("keep me\n")
  status = git(device, "status", "--porcelain")
  index = git(device, "write-tree")
  head = git(device, "rev-parse", "HEAD")

  rc, output = repair_git_config(str(device))

  assert rc == 0, output
  specs = git(device, "config", "--get-all", "remote.origin.fetch").splitlines()
  assert old_spec not in specs
  assert "+refs/tags/*:refs/tags/*" in specs
  assert "^refs/heads/private/*" in specs
  assert git(device, "status", "--porcelain") == status
  assert git(device, "write-tree") == index
  assert git(device, "rev-parse", "HEAD") == head


def test_valid_differently_named_upstream_and_non_origin_remote_are_preserved(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "remote", "rename", "origin", "my-fork")
  git(device, "branch", "-m", "my-local-branch")
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "my-fork/carrot-wip"
  assert git(device, "branch", "--show-current") == "my-local-branch"
  before = (device / ".git/config").read_bytes()
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert (device / ".git/config").read_bytes() == before


def test_missing_upstream_reconnected_by_exact_current_branch_name(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "--unset-upstream")
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "origin/carrot-wip"


def test_missing_remote_branch_does_not_guess_a_model_or_modify_config(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "-m", "carrot-missing-model")
  git(device, "config", "branch.carrot-missing-model.merge", "refs/heads/deleted")
  before = (device / ".git/config").read_bytes()
  rc, output = repair_git_config(str(device))
  assert rc != 0
  assert "No valid upstream or matching remote branch" in output
  assert (device / ".git/config").read_bytes() == before
  assert git(device, "branch", "--show-current") == "carrot-missing-model"


def test_unreachable_remote_preserves_config_and_worktree(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "remote", "set-url", "origin", str(tmp_path / "missing.git"))
  before = (device / ".git/config").read_bytes()
  (device / "version.txt").write_text("keep local change\n")
  rc, output = repair_git_config(str(device))
  assert rc != 0
  assert "Git configuration repair failed" in output
  assert (device / ".git/config").read_bytes() == before
  assert (device / "version.txt").read_text() == "keep local change\n"


def test_remote_change_can_repair_fetch_before_user_selects_a_new_branch(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "-m", "release-tizi-staging")
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  rc, output = repair_git_config(str(device), remote="origin", repair_upstream=False)
  assert rc == 0, output
  assert git(device, "branch", "--show-current") == "release-tizi-staging"
  git(device, "fetch", "origin")
  assert git(device, "rev-parse", "--verify", "refs/remotes/origin/carrot-wip")


def test_detached_head_remains_detached(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "checkout", "--detach")
  head = git(device, "rev-parse", "HEAD")
  rc, output = repair_git_config(str(device))
  assert rc == 0, output
  assert git(device, "branch", "--show-current") == ""
  assert git(device, "rev-parse", "HEAD") == head


def test_fetch_failure_does_not_reconnect_upstream(tmp_path, monkeypatch):
  _, _, device = checkout(tmp_path)
  git(device, "config", "branch.carrot-wip.merge", "refs/heads/deleted")
  real_run = subprocess.run

  def fail_fetch(argv, **kwargs):
    if argv[0] == "git" and "fetch" in argv:
      return subprocess.CompletedProcess(argv, 1, "", "fetch failed")
    return real_run(argv, **kwargs)

  monkeypatch.setattr(subprocess, "run", fail_fetch)
  rc, output = repair_git_config(str(device))
  assert rc != 0
  assert "fetch failed" in output
  assert git(device, "config", "branch.carrot-wip.merge") == "refs/heads/deleted"


@pytest.fixture
def web_dispatcher(tmp_path, monkeypatch):
  """Load the real tool dispatcher without starting vehicle-only feature imports."""
  from openpilot.common import repo_update
  monkeypatch.setattr(repo_update, "LOCK_PATH", str(tmp_path / "repo.lock"))
  _, _, device = checkout(tmp_path)
  server_dir = Path(__file__).parents[1]
  base = "openpilot.selfdrive.carrot.server.features"
  for name, directory in [(base, server_dir / "features"), (base + ".tools", server_dir / "features/tools")]:
    package = types.ModuleType(name)
    package.__path__ = [str(directory)]
    monkeypatch.setitem(sys.modules, name, package)
  hardware = types.ModuleType("openpilot.system.hardware")
  hardware.HARDWARE = types.SimpleNamespace(get_device_type=lambda: "tici")
  monkeypatch.setitem(sys.modules, hardware.__name__, hardware)
  shutdown = types.ModuleType("openpilot.system.hardware.automatic_shutdown")
  shutdown.jetson_update_running = lambda: False
  monkeypatch.setitem(sys.modules, shutdown.__name__, shutdown)
  loaded = {}
  for name in ("jobs", "actions", "dispatcher"):
    module_name = f"{base}.tools.{name}"
    spec = importlib.util.spec_from_file_location(module_name, server_dir / f"features/tools/{name}.py")
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, module_name, module)
    spec.loader.exec_module(module)
    loaded[name] = module
  dispatcher = loaded["dispatcher"]
  monkeypatch.setattr(dispatcher.jobs, "persist_changed", lambda: None)
  monkeypatch.setattr(dispatcher, "write_git_pull_time", lambda: None)
  monkeypatch.setattr(dispatcher, "clear_recovered_git_ref_error", lambda: None)
  real_run = subprocess.run
  commands = []

  def run(argv, **kwargs):
    if kwargs.get("cwd") == "/data/openpilot":
      kwargs["cwd"] = str(device)
      commands.append(argv)
    return real_run(argv, **kwargs)

  async def capture(argv, *, cwd, **kwargs):
    result = run(argv, cwd=cwd, timeout=kwargs["timeout"], capture_output=True, text=True)
    return result.returncode, result.stdout + result.stderr

  async def stream(job, argv, *, cwd, **kwargs):
    rc, out = await capture(argv, cwd=cwd, **kwargs)
    dispatcher.jobs.append(job, out)
    return rc

  monkeypatch.setattr(subprocess, "run", run)
  monkeypatch.setattr(dispatcher.jobs, "capture_exec", capture)
  monkeypatch.setattr(dispatcher.jobs, "stream_exec", stream)
  return dispatcher, device, commands


@pytest.mark.parametrize('api', ['job', 'sync'])
@pytest.mark.parametrize('action', ['reboot', 'reset_calib', 'rebuild_all'])
def test_web_reboots_use_chime_helper(web_dispatcher, monkeypatch, api, action):
  dispatcher, _, _ = web_dispatcher
  calls = []
  real_popen = subprocess.Popen

  def popen(argv, **kwargs):
    if argv[0] == 'bash':
      calls.append(('command', argv))
      return None
    return real_popen(argv, **kwargs)

  monkeypatch.setattr(dispatcher, 'spawn_reboot', lambda **kw: calls.append(('reboot', kw)))
  monkeypatch.setattr(dispatcher, 'request_full_rebuild', lambda: calls.append(('request', None)))
  monkeypatch.setattr(dispatcher.subprocess, 'Popen', popen)
  monkeypatch.setattr(dispatcher.os, 'remove', lambda path: None)

  async def no_sleep(delay):
    pass

  monkeypatch.setattr(dispatcher.asyncio, 'sleep', no_sleep)
  result = dispatch(dispatcher, api, action)
  assert result['ok']
  delay = {'delay': 1.0} if action in ('reset_calib', 'rebuild_all') and api == 'sync' else {}
  # Rebuild All never runs SCons from the web server; it leaves a request for
  # the launcher and reboots.
  assert calls == ([('request', None)] if action == 'rebuild_all' else []) + [('reboot', delay)]


@pytest.mark.parametrize('api', ['job', 'sync'])
def test_rebuild_all_does_not_reboot_without_request(web_dispatcher, monkeypatch, api):
  dispatcher, _, _ = web_dispatcher
  calls = []

  def fail():
    raise OSError('read-only file system')

  monkeypatch.setattr(dispatcher, 'spawn_reboot', lambda **kw: calls.append(('reboot', kw)))
  monkeypatch.setattr(dispatcher, 'request_full_rebuild', fail)
  result = dispatch(dispatcher, api, 'rebuild_all')
  assert not result['ok'] and 'read-only file system' in result['error']
  assert calls == []


def dispatch(dispatcher, api, action, **payload):
  if api == "job":
    job = {"id": "git-repair-test", "action": action, "payload": payload}
    asyncio.run(dispatcher.run_tool_job(job))
    return job["result"]
  response = asyncio.run(dispatcher.dispatch_sync(None, {"action": action, **payload}))
  return json.loads(response.text)


@pytest.mark.parametrize("api", ["job", "sync"])
def test_manual_pull_recovers_orphaned_index_lock(web_dispatcher, api, monkeypatch):
  from openpilot.common import repo_update
  dispatcher, device, _ = web_dispatcher
  lock = device / ".git/index.lock"
  lock.write_bytes(b"interrupted Git operation")
  monkeypatch.setattr(repo_update, "STALE_INDEX_SECONDS", -1)
  monkeypatch.setattr(repo_update, "git_process_running", lambda: False)
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert not lock.exists()


@pytest.mark.parametrize("api", ["job", "sync"])
def test_manual_git_waits_while_build_owns_checkout(web_dispatcher, api):
  from openpilot.common.repo_update import repo_lock
  dispatcher, _, commands = web_dispatcher
  with repo_lock():
    result = dispatch(dispatcher, api, "git_pull")
  assert not result["ok"]
  assert result["error_code"] == "GIT_BUSY"
  assert commands == []


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("mode", ["hard", "mixed", "soft"])
def test_web_reset_repairs_migration_before_requested_reset(web_dispatcher, api, mode):
  dispatcher, device, commands = web_dispatcher
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  git(device, "config", "branch.carrot-wip.merge", "refs/heads/release-tizi-staging")
  (device / "version.txt").write_text("user change\n")

  result = dispatch(dispatcher, api, "git_reset", mode=mode, target="HEAD")

  assert result["ok"], result
  assert git(device, "rev-parse", "--abbrev-ref", "@{upstream}") == "origin/carrot-wip"
  fetch = ["fetch", "--prune", "--no-recurse-submodules", "origin", "+refs/heads/carrot-wip:refs/remotes/origin/carrot-wip"]
  assert next(i for i, cmd in enumerate(commands) if cmd[-5:] == fetch) < commands.index(["git", "reset", f"--{mode}", "HEAD"])
  assert (device / "version.txt").read_text() == ("old\n" if mode == "hard" else "user change\n")


@pytest.mark.parametrize("api", ["job", "sync"])
def test_web_pull_repairs_config_and_updates_current_branch(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert (device / "version.txt").read_text() == "new\n"
  assert git(device, "branch", "--show-current") == "carrot-wip"


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("action", ["git_reset", "git_pull"])
def test_web_repair_failure_does_not_reset_or_pull(web_dispatcher, api, action):
  dispatcher, device, commands = web_dispatcher
  git(device, "remote", "set-url", "origin", str(device / "missing.git"))
  (device / "version.txt").write_text("keep my changes\n")
  result = dispatch(dispatcher, api, action, mode="hard", target="HEAD")
  assert not result["ok"], result
  assert not any(cmd[:2] in (["git", "reset"], ["git", "pull"]) for cmd in commands)
  assert (device / "version.txt").read_text() == "keep my changes\n"


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("action", ["git_remote_set", "git_remote_add"])
def test_web_remote_change_removes_inherited_fetch_ref(web_dispatcher, api, action):
  dispatcher, device, _ = web_dispatcher
  url = git(device, "remote", "get-url", "origin")
  git(device, "config", "--replace-all", "remote.origin.fetch",
      "+refs/heads/release-tizi-staging:refs/remotes/origin/release-tizi-staging")
  result = dispatch(dispatcher, api, action, name="origin", url=url)
  assert result["ok"], result
  git(device, "fetch", "origin")


def add_other_model(device):
  seed = device.parent / "seed"
  remote = device.parent / "origin.git"
  git(seed, "checkout", "-b", "carrot-other", "HEAD~1")
  (seed / "other-model.txt").write_text("other model only\n")
  git(seed, "add", "other-model.txt")
  git(seed, "commit", "-qm", "other model")
  git(seed, "push", str(remote), "carrot-other")
  git(device, "config", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*")
  return git(seed, "rev-parse", "carrot-wip")


@pytest.mark.parametrize("api", ["job", "sync"])
@pytest.mark.parametrize("duplicate_tracking", [False, True])
def test_pull_applies_only_selected_model_despite_multiple_fetch_heads(web_dispatcher, monkeypatch, api, duplicate_tracking):
  dispatcher, device, commands = web_dispatcher
  expected = add_other_model(device)
  if duplicate_tracking:
    git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
    failed = git(device, "pull", "--ff-only", check=False)
    assert failed.returncode != 0
    assert "Cannot fast-forward to multiple branches" in failed.stderr

  def prepare(repo):
    result = prepare_git_pull(repo)
    # Reproduce an unrelated fetch changing FETCH_HEAD after target selection.
    git(device, "fetch", "origin", "carrot-wip", "carrot-other")
    assert len((device / ".git/FETCH_HEAD").read_text().splitlines()) == 2
    return result

  monkeypatch.setattr(dispatcher, "prepare_git_pull", prepare)
  result = dispatch(dispatcher, api, "git_pull")
  assert result["ok"], result
  assert git(device, "rev-parse", "HEAD") == expected
  assert git(device, "branch", "--show-current") == "carrot-wip"
  assert git(device, "config", "--get-all", "branch.carrot-wip.merge") == "refs/heads/carrot-wip"
  assert not (device / "other-model.txt").exists()
  assert ["git", "merge", "--ff-only", expected] in commands


def test_ambiguous_tracking_without_exact_branch_does_not_guess_model(tmp_path):
  _, _, device = checkout(tmp_path)
  add_other_model(device)
  git(device, "branch", "-m", "unknown-model")
  git(device, "config", "--add", "branch.unknown-model.merge", "refs/heads/carrot-other")
  config = (device / ".git/config").read_bytes()
  before = git(device, "rev-parse", "HEAD")
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert (device / ".git/config").read_bytes() == config
  assert git(device, "rev-parse", "HEAD") == before


def test_auto_update_repairs_tracking_and_ignores_unrelated_fetch(web_dispatcher, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import auto_update, git_status

  _, device, commands = web_dispatcher
  expected = add_other_model(device)
  git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
  events = []

  async def run_git(args, timeout=10):  # noqa: ASYNC109 -- matches the production Git adapter
    proc = await asyncio.to_thread(subprocess.run, ["git", *args], cwd="/data/openpilot", capture_output=True, text=True, timeout=timeout)
    return proc.returncode, (proc.stdout + proc.stderr).strip()

  async def notify(head):
    pass

  def prepare(repo):
    result = prepare_git_pull(repo)
    git(device, "fetch", "origin", "carrot-wip", "carrot-other")
    return result

  monkeypatch.setattr(git_status, "_git", run_git)
  monkeypatch.setattr(auto_update, "_git", run_git)
  monkeypatch.setattr(auto_update, "get_git_status", git_status._read_status)
  monkeypatch.setattr(auto_update, "prepare_git_pull", prepare)
  monkeypatch.setattr(auto_update, "read_auto_update_state", dict)
  monkeypatch.setattr(auto_update, "write_auto_update_event", lambda status, **fields: events.append(status) or {"status": status})
  monkeypatch.setattr(auto_update, "_set_auto_update_alert", lambda *args: None)
  monkeypatch.setattr(auto_update, "write_git_pull_time", lambda: None)
  monkeypatch.setattr(auto_update, "_notify_cwp", notify)
  monkeypatch.setattr(auto_update, "_last_pull_at", float("-inf"))
  assert asyncio.run(auto_update._attempt_update(types.SimpleNamespace(ready=lambda: True))) == (True, True, expected)
  assert events == ["pulling", "updated"]
  assert git(device, "rev-parse", "HEAD") == expected
  assert not (device / "other-model.txt").exists()
  assert ["git", "merge", "--ff-only", expected] in commands


def test_recovery_pull_uses_same_selected_branch_repair(tmp_path, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import git_config
  _, _, device = checkout(tmp_path)
  expected = add_other_model(device)
  git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
  monkeypatch.chdir(device)
  assert git_config.main() == 0
  assert git(device, "rev-parse", "HEAD") == expected
  assert not (device / "other-model.txt").exists()


def test_duplicate_tracking_preserves_valid_renamed_branch_and_remote(tmp_path):
  _, _, device = checkout(tmp_path)
  git(device, "branch", "-m", "my-local-branch")
  git(device, "remote", "rename", "origin", "my-fork")
  git(device, "config", "--add", "branch.my-local-branch.merge", "refs/heads/carrot-wip")
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  assert target == git(device, "rev-parse", "refs/remotes/my-fork/carrot-wip")
  assert git(device, "config", "--get-all", "branch.my-local-branch.merge") == "refs/heads/carrot-wip"
  assert git(device, "branch", "--show-current") == "my-local-branch"


def test_duplicate_tracking_is_not_repaired_before_successful_fetch(tmp_path, monkeypatch):
  _, _, device = checkout(tmp_path)
  add_other_model(device)
  git(device, "config", "--add", "branch.carrot-wip.merge", "refs/heads/carrot-other")
  before = (device / ".git/config").read_bytes()
  original = subprocess.run

  def fail_fetch(args, **kwargs):
    if args[0] == "git" and "fetch" in args:
      return subprocess.CompletedProcess(args, 1, "", "offline")
    return original(args, **kwargs)

  monkeypatch.setattr(subprocess, "run", fail_fetch)
  rc, output, target = prepare_git_pull(str(device))
  assert rc != 0 and not target, output
  assert (device / ".git/config").read_bytes() == before


@pytest.mark.parametrize("api", ["job", "sync"])
def test_pull_refuses_divergence_without_merging_other_history(web_dispatcher, api):
  dispatcher, device, _ = web_dispatcher
  git(device, "config", "user.name", "Local change")
  git(device, "config", "user.email", "test@example.invalid")
  (device / "local.txt").write_text("local commit\n")
  git(device, "add", "local.txt")
  git(device, "commit", "-qm", "local commit")
  before = git(device, "rev-parse", "HEAD")
  result = dispatch(dispatcher, api, "git_pull")
  assert not result["ok"], result
  assert git(device, "rev-parse", "HEAD") == before


def dated_commit(seed, message, at, *command):
  env = {**os.environ, "GIT_COMMITTER_DATE": f"{at} +0000", "GIT_AUTHOR_DATE": f"{at} +0000"}
  subprocess.run(["git", "-C", str(seed), *(command or ("commit", "-q", "--allow-empty")), "-m", message], env=env, check=True, capture_output=True)


@pytest.mark.parametrize("last_side_commit", [-70, 5], ids=["side-older-than-install", "side-newer-than-install"])
def test_update_after_a_fresh_install_leaves_older_history_out(tmp_path, last_side_commit):
  """On 2026-12-24 a merge like this turned a 2 MB update into 469 MB for everyone who had just installed."""
  seed, remote, device = checkout(tmp_path, branch="WIP-FR")
  git(remote, "config", "uploadpack.allowFilter", "true")
  day, now = 86400, int(git(seed, "log", "-1", "--format=%ct"))
  git(seed, "checkout", "-q", "--orphan", "side")
  git(seed, "rm", "-rfq", "--ignore-unmatch", ".")
  for index in range(30):
    (seed / f"side-{index}.txt").write_text(f"{index}\n")
    git(seed, "add", ".")
    dated_commit(seed, f"side {index}", now + (last_side_commit - 3 * (29 - index)) * day, "commit", "-q")
  git(seed, "checkout", "-q", "WIP-FR")
  dated_commit(seed, "merge side", now + 6 * day, "merge", "-q", "--allow-unrelated-histories", "--no-ff", "side")
  git(seed, "push", str(remote), "WIP-FR")
  installed = git(device, "rev-parse", "HEAD")

  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  assert target == git(seed, "rev-parse", "HEAD")
  git(device, "merge", "--ff-only", target)
  assert (device / "side-29.txt").exists()
  history = git(device, "rev-list", "HEAD").split()
  assert installed in history                                        # the way back to the installed version stays
  newer_side_commits = 2 if last_side_commit > 0 else 0              # days 2 and 5; the update notes name such commits
  assert len(history) == 3 + newer_side_commits + 1                  # installed, update, merge, and where the side is cut
  assert is_intact(device)
  # The next update is an ordinary one, and nothing of the history is lost again.
  (seed / "version.txt").write_text("newer\n")
  dated_commit(seed, "next", now + 7 * day, "commit", "-qa")
  git(seed, "push", str(remote), "WIP-FR")
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  git(device, "merge", "--ff-only", target)
  assert (device / "version.txt").read_text() == "newer\n"
  assert git(device, "rev-list", "HEAD").split()[1:] == history


def merge_old_branch(seed, remote, name="side", big=False):
  """Merge a branch that was started long before the install, as on 2026-12-24. Returns a file only its history has."""
  branch = git(seed, "branch", "--show-current")
  git(seed, "checkout", "-q", "--orphan", name)
  git(seed, "rm", "-rfq", "--ignore-unmatch", ".")
  blob = ""
  if big:
    (seed / f"{name}.bin").write_bytes(os.urandom(1 << 20))
    git(seed, "add", ".")
    dated_commit(seed, f"{name} with a big file", 1500000000, "commit", "-q")
    blob = git(seed, "rev-parse", f"HEAD:{name}.bin")
    git(seed, "rm", "-q", f"{name}.bin")
  for index in range(3):
    dated_commit(seed, f"{name} {index}", 1500000001 + index)
  git(seed, "checkout", "-qf", branch)
  git(seed, "merge", "-q", "--allow-unrelated-histories", "--no-ff", "-X", "ours", name, "-m", f"merge {name}")
  git(remote, "config", "uploadpack.allowFilter", "true")
  git(seed, "push", str(remote), branch)
  return blob


def is_intact(device):
  result = git(device, "fsck", "--connectivity-only", check=False)     # names what is missing on stdout
  return result.returncode == 0 and "missing" not in result.stdout + result.stderr


def has_object(device, name):
  return subprocess.run(["git", "-C", str(device), "cat-file", "-e", name], capture_output=True).returncode == 0


@pytest.mark.parametrize("ending", ["connection-lost", "killed"])
def test_a_download_that_never_arrives_breaks_nothing_and_the_next_one_works(tmp_path, monkeypatch, ending):
  seed, remote, device = checkout(tmp_path, branch="WIP-FR")
  blob = merge_old_branch(seed, remote, big=True)
  history = git(device, "rev-list", "HEAD")
  real_run, tries = subprocess.run, []

  def fail_files(argv, **kwargs):
    if "fetch" in argv and "--filter=tree:0" not in argv:
      tries.append(argv)
      if ending == "killed":
        raise KeyboardInterrupt
      return subprocess.CompletedProcess(argv, 1, "", "connection lost")
    return real_run(argv, **kwargs)

  with monkeypatch.context() as patch:
    patch.setattr(subprocess, "run", fail_files)
    if ending == "killed":
      with pytest.raises(KeyboardInterrupt):
        prepare_git_pull(str(device))
    else:
      rc, output, target = prepare_git_pull(str(device))
      assert rc and not target and "connection lost" in output
  assert len(tries) == 1
  assert is_intact(device) and git(device, "rev-list", "HEAD") == history

  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  git(device, "merge", "--ff-only", target)
  assert is_intact(device) and not has_object(device, blob)


def test_a_download_that_arrived_but_could_not_save_a_tag_leaves_a_whole_history(tmp_path, monkeypatch):
  seed, remote, device = checkout(tmp_path, branch="WIP-FR")
  merge_old_branch(seed, remote)
  git(seed, "tag", "receipt")
  git(seed, "push", str(remote), "receipt")
  lock = device / ".git/refs/tags/receipt.lock"
  lock.parent.mkdir(parents=True, exist_ok=True)
  lock.write_text("")
  rc, _, target = prepare_git_pull(str(device))
  assert rc and not target
  assert is_intact(device)
  # The lock was another download's that the power cut off: once it is old enough it is cleared like the others.
  when = lock.stat().st_mtime - 600
  os.utime(lock, (when, when))
  monkeypatch.setattr(repo_update, "git_process_running", lambda: False)
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  assert is_intact(device) and target == git(seed, "rev-parse", "HEAD")


def test_every_update_leaves_out_what_is_older_than_the_install_not_only_the_first(tmp_path):
  seed, remote, device = checkout(tmp_path, branch="WIP-FR")
  installed = git(device, "rev-parse", "HEAD")
  for name in ("first", "second", "third"):
    blob = merge_old_branch(seed, remote, name, big=True)
    rc, output, target = prepare_git_pull(str(device))
    assert rc == 0, output
    git(device, "merge", "--ff-only", target)
    assert not has_object(device, blob), name
  assert installed in git(device, "rev-list", "HEAD").split()
  assert is_intact(device)


def test_no_big_download_after_the_small_request_failed(tmp_path, monkeypatch):
  seed, remote, device = checkout(tmp_path, branch="WIP-FR")
  merge_old_branch(seed, remote)
  real_run, fetches = subprocess.run, []

  def fail_graph(argv, **kwargs):
    if "fetch" in argv:
      fetches.append(argv)
      return subprocess.CompletedProcess(argv, 128, "", "RPC failed")
    return real_run(argv, **kwargs)

  monkeypatch.setattr(subprocess, "run", fail_graph)
  rc, output, _ = prepare_git_pull(str(device))
  assert rc and "RPC failed" in output
  assert len(fetches) == 1 and "--filter=tree:0" in fetches[0]


def test_no_big_download_when_the_history_cannot_be_worked_out(tmp_path, monkeypatch):
  seed, remote, device = checkout(tmp_path, branch="WIP-FR")
  blob = merge_old_branch(seed, remote, big=True)
  real_run = subprocess.run

  def fail_reading(argv, **kwargs):
    return real_run(["git", "rev-list", "--no-such-option"] if "--topo-order" in argv else argv, **kwargs)

  monkeypatch.setattr(subprocess, "run", fail_reading)
  rc, output, target = prepare_git_pull(str(device))
  assert rc and not target and "which history to leave out" in output
  assert not has_object(device, blob)


def test_history_that_grew_during_the_check_is_kept(tmp_path, monkeypatch):
  """Someone runs "git fetch --deepen" in a terminal just before the history is ended."""
  seed, remote, device = checkout(tmp_path, branch="WIP-FR")
  dated_commit(seed, "third", int(git(seed, "log", "-1", "--format=%ct")) + 60)
  git(seed, "push", str(remote), "WIP-FR")
  git(device, "fetch", "--depth=1", "origin", "WIP-FR")
  git(device, "reset", "-q", "--hard", "FETCH_HEAD")
  merge_old_branch(seed, remote)
  end_history = repo_update._end_history_at

  def deepen_first(*args):
    git(device, "fetch", "-q", "--deepen=1", "origin", "WIP-FR")
    end_history(*args)

  with monkeypatch.context() as patch:
    patch.setattr(repo_update, "_end_history_at", deepen_first)
    rc, output, target = prepare_git_pull(str(device))
  assert rc and not target and "retry later" in output
  before = git(device, "rev-list", "HEAD").split()
  assert len(before) >= 2
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  assert set(before) <= set(git(device, "rev-list", target).split())
  assert is_intact(device)


def test_history_a_pull_brought_during_the_check_is_kept(tmp_path, monkeypatch):
  """Someone runs a plain "git pull" in a terminal just before the history is ended: .git/shallow stays the same."""
  seed, remote, device = checkout(tmp_path, branch="WIP-FR")
  merge_old_branch(seed, remote)
  end_history = repo_update._end_history_at

  def pull_first(*args):
    git(device, "pull", "-q", "--ff-only", "origin", "WIP-FR")
    end_history(*args)

  with monkeypatch.context() as patch:
    patch.setattr(repo_update, "_end_history_at", pull_first)
    rc, output, target = prepare_git_pull(str(device))
  assert rc and not target and "retry later" in output
  before = git(device, "rev-list", "HEAD").split()
  assert len(before) == len(git(seed, "rev-list", "HEAD").split())
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  assert git(device, "rev-list", target).split() == before
  assert is_intact(device)


def test_history_another_git_command_is_changing_is_left_alone(tmp_path):
  seed, remote, device = checkout(tmp_path, branch="WIP-FR")
  merge_old_branch(seed, remote)
  before = (device / ".git/shallow").read_text()
  lock = device / ".git/shallow.lock"
  lock.write_text("another git")
  rc, output, target = prepare_git_pull(str(device))
  assert rc and not target and "retry later" in output
  assert (device / ".git/shallow").read_text() == before and lock.read_text() == "another git"
  lock.unlink()
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output


def test_branch_older_than_the_install_and_a_full_clone_still_update(tmp_path):
  seed, remote, device = checkout(tmp_path)
  git(seed, "checkout", "-q", "--orphan", "old-model")
  dated_commit(seed, "old model", 1500000000, "commit", "-qa")
  dated_commit(seed, "old model again", 1500000100)
  git(seed, "push", str(remote), "old-model")
  git(device, "checkout", "-qb", "old-model")
  rc, output, target = prepare_git_pull(str(device))
  assert rc == 0, output
  assert target == git(seed, "rev-parse", "old-model")

  full = tmp_path / "full"
  git(tmp_path, "clone", "-q", str(remote), str(full))
  assert not (full / ".git/shallow").exists()
  dated_commit(seed, "third", 1500000200)
  git(seed, "push", str(remote), "old-model")
  git(full, "checkout", "-q", "old-model")
  rc, output, target = prepare_git_pull(str(full))
  assert rc == 0, output
  assert git(full, "rev-list", "--count", target) == "3"
