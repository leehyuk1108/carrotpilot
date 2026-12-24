from __future__ import annotations

import asyncio
from pathlib import Path
import re
import time
from typing import Any

from openpilot.common.async_process import run_locked_thread, run_process
from openpilot.common.repo_update import (
  FETCH_TIMEOUT, RepoBusyError, fetch_branch, recover_interrupted_download, repo_lock,
)

from .update_notes import collect_update_notes


REPO_DIR = "/data/openpilot"
STAGED_UPDATE_MARKER = "/data/safe_staging/finalized/.overlay_consistent"

# Every check costs about 7 KB even when nothing changed, all day long while the device is on. Opening the web page
# checks at once (force), so the background check can be rare. The cache outlives it: the loop keeps it fresh.
GIT_STATUS_POLL_INTERVAL = 1800.0
GIT_STATUS_RETRY_DELAY = 60.0  # doubles up to the poll interval while the remote cannot be reached
GIT_STATUS_TTL = 2 * GIT_STATUS_POLL_INTERVAL
REMOTE_TIMEOUT = 25.0
GIT_TIMEOUT = 8.0

# A download that fails starts over from nothing (see FETCH_TIMEOUT), so wait longer after each one that failed.
DOWNLOAD_RETRY_DELAY = 1800.0
DOWNLOAD_RETRY_MAX_DELAY = 86400.0
DOWNLOAD_PAGE_RETRY_DELAY = 600.0  # opening the web page may retry sooner, but not on every visit
STATUS_WAIT = 25.0  # a page asking during a long download is told to wait instead of hanging

_cache: dict[str, Any] | None = None
_check: asyncio.Task | None = None
_failed_downloads = 0
_last_failed_download = float("-inf")


def _now() -> float:
  return time.time()


def _error_state(message: str, **extra: Any) -> dict[str, Any]:
  return {
    "available": False,
    "state": "error",
    "behind": 0,
    "ahead": 0,
    "branch": "",
    "upstream": "",
    "checked_at": int(_now()),
    "error": message,
    **extra,
  }


async def _git(args: list[str], timeout: float = GIT_TIMEOUT) -> tuple[int, str]:
  try:
    return await run_process(["git", *args], cwd=REPO_DIR, timeout=timeout)
  except asyncio.TimeoutError:
    return 124, "timeout"
  except Exception as exc:
    return 1, str(exc)


async def _git_text(args: list[str], timeout: float = GIT_TIMEOUT) -> str:
  rc, out = await _git(args, timeout=timeout)
  return out if rc == 0 else ""


async def _resolve_tracking(branch: str) -> dict[str, str]:
  remote = ""
  remote_branch = ""
  upstream = ""

  if branch:
    remote = await _git_text(["config", "--get", f"branch.{branch}.remote"])
    merge_refs = (await _git_text(["config", "--get-all", f"branch.{branch}.merge"])).splitlines()
    # The repair path reconnects duplicate entries to this selected branch.
    merge_ref = f"refs/heads/{branch}" if len(set(merge_refs)) > 1 else next(iter(merge_refs), "")
    if remote and merge_ref.startswith("refs/heads/"):
      remote_branch = merge_ref[len("refs/heads/"):]
      upstream = f"{remote}/{remote_branch}"

  if not upstream:
    upstream = await _git_text(["rev-parse", "--abbrev-ref", "--symbolic-full-name", "@{u}"])
    if upstream and "/" in upstream:
      remote, remote_branch = upstream.split("/", 1)

  if not remote:
    remotes = (await _git_text(["remote"])).split()
    remote = "origin" if "origin" in remotes else (remotes[0] if remotes else "")

  if remote and not remote_branch and branch:
    remote_branch = branch
    upstream = upstream or f"{remote}/{remote_branch}"

  return {
    "remote": remote,
    "remote_branch": remote_branch,
    "upstream": upstream,
  }


def _staged_overlay_init() -> Path | None:
  overlay_init = Path(REPO_DIR, ".overlay_init")
  return overlay_init if Path(STAGED_UPDATE_MARKER).is_file() and overlay_init.is_file() else None


async def _staged_update_waiting() -> bool:
  """The software menu's download is ready to install at the next boot.

  launch_chffrplus.sh skips that install when anything in .git is newer than .overlay_init (same test here), so a
  fetch now would throw the finished download away.
  """
  overlay_init = _staged_overlay_init()
  if overlay_init is None:
    return False
  try:
    rc, newer = await run_process(["find", f"{REPO_DIR}/.git", "-newer", str(overlay_init), "-print", "-quit"], timeout=GIT_TIMEOUT)
  except Exception:
    return False
  return rc == 0 and not newer


def _download_wait(automatic: bool) -> float:
  """Seconds until another download may start after failed ones."""
  if not _failed_downloads:
    return 0.0
  delay = min(DOWNLOAD_RETRY_DELAY * 2 ** min(_failed_downloads - 1, 10), DOWNLOAD_RETRY_MAX_DELAY) if automatic else DOWNLOAD_PAGE_RETRY_DELAY
  return max(0.0, _last_failed_download + delay - time.monotonic())


async def _refresh_upstream(remote: str, remote_branch: str, automatic: bool) -> tuple[int, str]:
  """Ask for the newest commit first and download only when it is not here yet."""
  global _failed_downloads, _last_failed_download
  ref = f"refs/heads/{remote_branch}"
  tracking_ref = f"refs/remotes/{remote}/{remote_branch}"
  rc, out = await _git(["ls-remote", remote, ref], timeout=REMOTE_TIMEOUT)
  if rc != 0:
    return rc, out
  match = re.search(rf"^([0-9a-f]{{40,64}})\t{re.escape(ref)}$", out, re.MULTILINE)
  if not match:
    return 1, f"couldn't find remote ref {ref}"
  if await _git_text(["rev-parse", "--verify", "--quiet", tracking_ref]) == match.group(1):
    return 0, ""

  wait = _download_wait(automatic)
  if wait > 0:
    return 1, f"A new version exists, but {_failed_downloads} download(s) did not finish; next try in {int(wait // 60) + 1} min"
  await run_locked_thread(recover_interrupted_download, REPO_DIR)
  steps = fetch_branch(REPO_DIR, remote, remote_branch, "--quiet")

  def advance(result=None):
    try:
      return steps.send(result), None
    except StopIteration as finished:
      return None, finished.value

  try:
    args, result = await run_locked_thread(advance)
    while args is not None:
      args, result = await run_locked_thread(advance, await _git(args, timeout=FETCH_TIMEOUT))
  finally:
    steps.close()
  rc, out = result
  if rc != 0:
    _failed_downloads += 1
    _last_failed_download = time.monotonic()
    print(f"[git_status] download failed ({_failed_downloads} in a row): {out[:200]}", flush=True)
  else:
    _failed_downloads = 0
  return rc, out


async def _read_status(automatic: bool = False) -> dict[str, Any]:
  rc, inside = await _git(["rev-parse", "--is-inside-work-tree"])
  if rc != 0 or inside.lower() != "true":
    return _error_state("not a git repository")

  head = await _git_text(["rev-parse", "HEAD"])
  branch = await _git_text(["branch", "--show-current"])
  if not branch:
    branch = await _git_text(["rev-parse", "--short", "HEAD"])

  tracking = await _resolve_tracking(branch)
  remote = tracking["remote"]
  remote_branch = tracking["remote_branch"]
  upstream = tracking["upstream"]

  fetch_rc = 0
  fetch_out = ""
  if remote and remote_branch and not await _staged_update_waiting():
    fetch_rc, fetch_out = await _refresh_upstream(remote, remote_branch, automatic)

  if not upstream:
    return {
      "available": False,
      "state": "no_upstream",
      "behind": 0,
      "ahead": 0,
      "branch": branch,
      "head": head,
      "target_head": "",
      "upstream": "",
      "remote": remote,
      "remote_branch": remote_branch,
      "checked_at": int(_now()),
      "error": "no upstream branch",
      "fetch_error": fetch_out if fetch_rc != 0 else "",
    }

  rc, counts = await _git(["rev-list", "--left-right", "--count", f"HEAD...{upstream}"])
  if rc != 0:
    return _error_state(counts or "failed to compare git refs", branch=branch, upstream=upstream)

  parts = counts.split()
  ahead = int(parts[0]) if len(parts) > 0 and parts[0].isdigit() else 0
  behind = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 0
  target_head = await _git_text(["rev-parse", upstream])
  notes = None
  if fetch_rc == 0 and behind > 0:
    try:
      notes = await collect_update_notes(_git, upstream, behind)
    except Exception as exc:  # the update row must not depend on the notes
      print(f"[git_status] update notes failed: {exc}")

  return {
    "available": fetch_rc == 0,
    "state": "ok" if fetch_rc == 0 else "fetch_error",
    "behind": behind,
    "ahead": ahead,
    "branch": branch,
    "head": head,
    "target_head": target_head,
    "upstream": upstream,
    "remote": remote,
    "remote_branch": remote_branch,
    "checked_at": int(_now()),
    "error": fetch_out if fetch_rc != 0 else "",
    "notes": notes,
  }


async def _run_check(automatic: bool) -> dict[str, Any]:
  global _cache
  try:
    with repo_lock():
      _cache = await _read_status(automatic)
  except RepoBusyError:
    return {**_error_state("Build or another Git operation is running"), "state": "busy"}
  return dict(_cache)


async def get_git_status(force: bool = False, automatic: bool = False) -> dict[str, Any]:
  """automatic: the background loop, which waits longer between downloads that failed."""
  global _check
  if _cache and not force and (_now() - float(_cache.get("checked_at", 0))) < GIT_STATUS_TTL:
    return dict(_cache)

  # Everyone asking at the same time shares one check, so page visits never stack downloads.
  if _check is None or _check.done():
    _check = asyncio.create_task(_run_check(automatic))
  check = _check
  done, _ = await asyncio.wait({check}, timeout=None if automatic else STATUS_WAIT)
  if not done:
    return {**_error_state("Downloading the new version"), "state": "busy"}
  return dict(check.result())


def clear_git_status_cache() -> None:
  global _cache
  _cache = None


async def git_status_loop(interval: float = GIT_STATUS_POLL_INTERVAL, initial_delay: float = 8.0) -> None:
  if initial_delay > 0:
    await asyncio.sleep(initial_delay)

  failures = 0
  while True:
    delay = interval
    try:
      status = await get_git_status(force=True, automatic=True)
      if status.get("state") == "busy":
        delay = min(GIT_STATUS_RETRY_DELAY, interval)
      elif status.get("state") == "fetch_error":
        delay = min(GIT_STATUS_RETRY_DELAY * 2 ** min(failures, 10), interval)
        failures += 1
      else:
        failures = 0
    except asyncio.CancelledError:
      raise
    except Exception as exc:
      print(f"[git_status] periodic check failed: {exc}")
    await asyncio.sleep(delay)
