"""Cooperative device checkout lock, conservative recovery after an interrupted Git command, and small downloads.

The launcher, web tools and updater share this lock. Never unlink the lock file:
flock ownership, unlike a sentinel file, is released when its owner exits.
"""
from __future__ import annotations

import argparse
from collections.abc import Callable
from contextlib import contextmanager
from contextvars import ContextVar
import os
from pathlib import Path
import stat
import subprocess
import tempfile
import time


LOCK_PATH = os.environ.get("CARROT_REPO_LOCK_PATH", "/tmp/carrot_repo_update.lock")
STALE_INDEX_SECONDS = 60.0
STALE_PACK_SECONDS = 3600.0
# Git cannot resume a download: whatever arrived before the timeout is thrown away and the next try starts over. So
# give one download time to finish and give up early only when it stalls.
FETCH_TIMEOUT = 300.0
FETCH_STALL_ARGS = ["-c", "http.lowSpeedLimit=1000", "-c", "http.lowSpeedTime=30"]
LEFT_OUT_NAME = "carrot-left-out"     # in the .git folder: the commits where fetch_branch ended the history
_lock_fd: ContextVar[int | None] = ContextVar("carrot_repo_lock_fd", default=None)


class RepoBusyError(RuntimeError):
  pass


def _flock(fd: int, *, unlock: bool = False) -> None:
  if os.name == "nt":
    import msvcrt
    os.lseek(fd, 0, os.SEEK_SET)
    msvcrt.locking(fd, msvcrt.LK_UNLCK if unlock else msvcrt.LK_NBLCK, 1)
  else:
    import fcntl
    fcntl.flock(fd, fcntl.LOCK_UN if unlock else fcntl.LOCK_EX | fcntl.LOCK_NB)


def child_lock_kwargs() -> dict:
  fd = _lock_fd.get()
  return {"pass_fds": (fd,)} if fd is not None and os.name != "nt" else {}


@contextmanager
def repo_lock():
  # Do not make this reentrant: separate asyncio tasks must also exclude each
  # other. Callers take one lock around the complete multi-command transaction.
  fd = os.open(LOCK_PATH, os.O_CREAT | os.O_RDWR, 0o600)
  try:
    try:
      _flock(fd)
    except OSError as exc:
      raise RepoBusyError("Build or another Git operation is running; retry when it finishes.") from exc
    token = _lock_fd.set(fd)
    try:
      yield
    finally:
      _lock_fd.reset(token)
      # close, rather than LOCK_UN, keeps children protected if the caller dies.
  finally:
    os.close(fd)


def release_boot_lock() -> None:
  """Manager releases the launcher's inherited lock only after initialization."""
  value = os.environ.pop("CARROT_BOOT_LOCK_FD", "")
  if not value:
    return
  fd = int(value)
  if not os.path.samestat(os.fstat(fd), os.stat(LOCK_PATH)):
    raise RuntimeError("Unexpected boot repository lock descriptor")
  _flock(fd, unlock=True)
  os.close(fd)


def git_process_running() -> bool:
  """Fail closed if we cannot inspect processes. Any Git process defers repair."""
  proc_root = Path("/proc")
  if not proc_root.is_dir():
    return True
  try:
    for entry in proc_root.iterdir():
      if not entry.name.isdigit():
        continue
      try:
        name = (entry / "comm").read_text().strip()
      except FileNotFoundError:
        continue  # process exited while scanning
      if name == "git" or name.startswith("git-"):
        return True
    return False
  except OSError:
    return True


def recover_stale_index_lock(repo_dir: str) -> bool:
  """Called under repo_lock, before starting any child Git command.

  Only index.lock is recoverable here; recover_interrupted_download handles what a
  download leaves behind. Local branch and config locks need explicit diagnosis.
  Age alone is never evidence that an index lock is abandoned.
  """
  result = subprocess.run(
    ["git", "rev-parse", "--path-format=absolute", "--git-path", "index.lock"], cwd=repo_dir,
    capture_output=True, text=True, timeout=10, **child_lock_kwargs(),
  )
  if result.returncode:
    raise RuntimeError(result.stderr.strip() or "Unable to locate Git index lock")
  path = Path(repo_dir) / result.stdout.strip()
  try:
    before = path.lstat()
  except FileNotFoundError:
    return False
  if not stat.S_ISREG(before.st_mode):
    raise RepoBusyError("Git index lock is not a regular file; manual inspection required.")
  if time.time() - before.st_mtime < STALE_INDEX_SECONDS or git_process_running():  # noqa: TID251 -- filesystem mtime is wall-clock time
    raise RepoBusyError("Git index is in use; waiting before retrying.")
  time.sleep(0.1)
  try:
    after = path.lstat()
  except FileNotFoundError:
    return False
  if (before.st_dev, before.st_ino, before.st_mtime_ns, before.st_size) != (
    after.st_dev, after.st_ino, after.st_mtime_ns, after.st_size
  ) or git_process_running():
    raise RepoBusyError("Git index lock changed or Git is running; retry later.")
  path.unlink()
  print("[repo_update] removed abandoned index.lock after checking Git processes", flush=True)
  return True


def recover_interrupted_download(repo_dir: str) -> int:
  """Called under repo_lock: clear what a download leaves behind when it is cut off (ignition off, a kill).

  A lock left on the remote-tracking ref (or on a tag that came with it) fails every later update with "Unable to create '...WIP-FR.lock': File
  exists", for good. The partial pack is never used again and grows with every further try. As above, age alone is
  not evidence: nothing is touched while any Git process runs.
  """
  result = subprocess.run(
    ["git", "rev-parse", "--absolute-git-dir"], cwd=repo_dir, capture_output=True, text=True, timeout=10, **child_lock_kwargs(),
  )
  if result.returncode:
    return 0
  git_dir = Path(result.stdout.strip())

  def identity(path: Path):
    try:
      info = path.lstat()
    except FileNotFoundError:
      return None
    return (info.st_dev, info.st_ino, info.st_mtime_ns, info.st_size) if stat.S_ISREG(info.st_mode) else None

  now = time.time()  # noqa: TID251 -- filesystem mtime is wall-clock time
  locks = [git_dir / "shallow.lock", git_dir / "packed-refs.lock"]
  for downloaded in ("refs/remotes", "refs/tags"):
    locks += (git_dir / downloaded).rglob("*.lock")
  packs = (git_dir / "objects/pack").glob("tmp_*")
  found = {}
  for path, stale_after in [*((path, STALE_INDEX_SECONDS) for path in locks), *((path, STALE_PACK_SECONDS) for path in packs)]:
    seen = identity(path)
    if seen and now - seen[2] / 1e9 >= stale_after:
      found[path] = seen
  if not found or git_process_running():
    return 0
  time.sleep(0.1)
  if git_process_running():
    return 0
  removed = 0
  for path, seen in found.items():
    if identity(path) == seen:
      path.unlink(missing_ok=True)
      removed += 1
      print(f"[repo_update] removed {path.relative_to(git_dir)} left by an interrupted download", flush=True)
  return removed


def fetch_branch(repo_dir: str, remote: str, branch: str, *options: str):
  """Download a branch without the old history that this checkout was installed without.

  A generator, for the threaded and the asyncio callers: it yields the arguments of each Git command to run, wants its
  (returncode, output) sent back, and returns the last pair. See run_fetch. Called under repo_lock.

  The installer clones with --depth=1, so history ends at the installed commit. Once a branch that was started before
  that commit is merged upstream, a plain fetch follows it back to its first commit: 469 MB instead of 2 MB on
  2026-12-24, which no car connection finishes in time. So ask for the commits alone first (no files, about 1 MB at
  worst), find where the unneeded history begins, and end this checkout's history there as well.
  """
  ref = f"refs/heads/{branch}"
  fetch = [*FETCH_STALL_ARGS, "fetch", *options, remote, f"+{ref}:refs/remotes/{remote}/{branch}"]

  def git(*args: str, cwd: str = repo_dir, stdin: str | None = None, check: bool = False) -> str:
    result = subprocess.run(["git", *args], cwd=cwd, input=stdin, check=check, capture_output=True, text=True, timeout=30, **child_lock_kwargs())
    return result.stdout.strip() if result.returncode == 0 else ""

  shallow = Path(git("rev-parse", "--path-format=absolute", "--git-path", "shallow") or os.devnull)
  url = git("remote", "get-url", remote)
  if not shallow.is_file() or not url:
    return (yield fetch)

  def here() -> tuple[str, list[str]]:
    return shallow.read_text(), git("for-each-ref", "--format=%(objectname)").splitlines() + [git("rev-parse", "--verify", "--quiet", "HEAD")]

  with tempfile.TemporaryDirectory(prefix="carrot_update_") as graph:
    git("init", "--quiet", "--bare", graph)
    (Path(graph) / "objects/info").mkdir(parents=True, exist_ok=True)
    (Path(graph) / "objects/info/alternates").write_text(git("rev-parse", "--path-format=absolute", "--git-path", "objects") + "\n")
    before = here()
    history, have = before
    (Path(graph) / "shallow").write_text(history)
    git("update-ref", "refs/heads/have", have[-1], cwd=graph)
    returncode, output = yield ["-C", graph, *FETCH_STALL_ARGS, "fetch", "--quiet", "--no-tags", "--filter=tree:0", url, f"+{ref}:refs/heads/new"]
    if returncode:  # the connection that failed this small request will not manage the files either
      return returncode, output
    try:  # without an answer here the next command would download everything
      _end_history_at(shallow, _history_to_leave_out(git, graph, have, _installed_at(git, shallow)), lambda: here() == before)
    except FileExistsError:
      return 1, "Another Git command is changing this checkout's history; retry later."
    except (OSError, subprocess.SubprocessError) as exc:
      return 1, f"Unable to work out which history to leave out: {exc}"
  return (yield fetch)


def _installed_at(git, shallow: Path) -> int:
  """When the commit this checkout was installed with was made: where its history was cut, other than by us."""
  try:
    left_out = shallow.with_name(LEFT_OUT_NAME).read_text().split()
  except OSError:
    left_out = []
  installed = {*shallow.read_text().split()} - {*left_out}
  ends = [line.split() for line in git("rev-list", "--max-parents=0", "--timestamp", "HEAD", check=True).splitlines()]
  return min((int(timestamp) for timestamp, commit in ends if commit in installed), default=0)


def _history_to_leave_out(git, graph: str, have: list[str], installed: int) -> list[str]:
  """The first commits of the new history that are neither newer than the install nor built on what is here."""
  wanted = "\n".join(["refs/heads/new", *(f"^{commit}" for commit in have if commit)])
  lines = git("rev-list", "--topo-order", "--reverse", "--parents", "--timestamp", "--ignore-missing", "--stdin",
              cwd=graph, stdin=wanted, check=True).splitlines()
  parents, related, keep = {}, set(), set()
  for line in lines:  # parents come before their children
    timestamp, commit, *above = line.split()
    if any(parent not in parents or parent in related for parent in above):
      related.add(commit)
    parents[commit] = above
    if commit in related or int(timestamp) >= installed:
      keep.add(commit)
  if parents:
    keep.add(commit)  # the newest one, whatever its date
  return sorted({parent for commit in keep for parent in parents[commit] if parent in parents and parent not in keep})


def _end_history_at(shallow: Path, commits: list[str], unchanged: Callable[[], bool]) -> None:
  """Add commits that are not here yet to .git/shallow, before the download that brings them.

  They stay there when the download fails or the power goes off: Git ignores the ones it does not have, while taking
  them out again would break the history of a download that did arrive. shallow.lock is Git's own lock for this file,
  so a user's "git fetch --deepen" in a terminal cannot be overwritten. The commits were chosen without a pull or fetch
  that finished meanwhile, and could cut off what it brought: then this try fails. What was cut off is noted first, so
  that the next update still knows the installed commit from these.
  """
  if not commits:
    return
  note = shallow.with_name(LEFT_OUT_NAME)
  lock = shallow.with_name("shallow.lock")
  fd = os.open(lock, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o644)
  try:
    with os.fdopen(fd, "w") as f:
      known = note.read_text().split() if note.is_file() else []
      _replace_durably(note, {*known, *commits})
      f.write("".join(f"{commit}\n" for commit in sorted({*shallow.read_text().split(), *commits})))
      f.flush()
      os.fsync(f.fileno())
    if not unchanged():  # last, because a plain fetch does not wait for this lock
      raise FileExistsError
    os.replace(lock, shallow)
  except BaseException:
    lock.unlink(missing_ok=True)
    raise
  _sync_folder(shallow.parent)


def _replace_durably(path: Path, lines: set[str]) -> None:
  unfinished = path.with_name(path.name + ".new")
  with open(unfinished, "w") as f:
    f.write("".join(f"{line}\n" for line in sorted(lines)))
    f.flush()
    os.fsync(f.fileno())
  os.replace(unfinished, path)


def _sync_folder(path: Path) -> None:
  if os.name == "nt":
    return
  fd = os.open(path, os.O_RDONLY)
  try:
    os.fsync(fd)
  finally:
    os.close(fd)


def run_fetch(steps, run) -> tuple[int, str]:
  """Drive fetch_branch with run(args) -> (returncode, output)."""
  try:
    args = next(steps)
    while True:
      args = steps.send(run(args))
  except StopIteration as finished:
    return finished.value
  finally:
    steps.close()


def main() -> int:
  parser = argparse.ArgumentParser()
  parser.add_argument("--repo", default="/data/openpilot")
  parser.add_argument("command", nargs=argparse.REMAINDER)
  args = parser.parse_args()
  try:
    with repo_lock():
      recover_stale_index_lock(args.repo)
      if args.command:
        return subprocess.call(args.command, cwd=args.repo, **child_lock_kwargs())
      return 0
  except RepoBusyError as exc:
    print(str(exc), flush=True)
    return 75


if __name__ == "__main__":
  raise SystemExit(main())
