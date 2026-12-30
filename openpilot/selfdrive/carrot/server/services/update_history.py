"""When this comma and its Jetson were updated, and what each update brought (2026-12-30).

The comma: git's own record of what was checked out (.git/logs/HEAD). It has every way an update gets here (the web page, auto
update, another branch, SSH), also those from before this list existed.
The Jetson: tools/jetlink/jetson_release.py writes down every update that a Jetson confirmed.
What an update brought is told with the notes for drivers (update_notes.py), as for a waiting update.
"""
from __future__ import annotations

import json
import os
import re
from pathlib import Path
from typing import Any

from .git_status import REPO_DIR, _git
from .update_notes import LOG_FORMAT, NOTES_PATH, build_notes, parse_log, parse_notes

JETSON_HISTORY = Path("/data/hl-jetson/update-history.json")
# What the owner sees of the Jetson: the screens and its own programs. The rest of its files are shared with the comma,
# and a note on the comma's steering in the Jetson's list would be wrong.
JETSON_PATHS = ("openpilot/selfdrive/carrot/cluster", "openpilot/selfdrive/carrot/road_marks", "openpilot/selfdrive/carrot/web/assets/pretty",
                "tools/jetlink", "third_party/jetlink")
SHOWN = 10
MOST = 1000  # commits of one update that are looked at
TAIL = 256 * 1024
SAME = 60  # s. Changing the branch takes several steps.
_LINE = re.compile(r"^([0-9a-f]{40}) ([0-9a-f]{40}) [^\t]*> (\d+) [+-]\d{4}(?:\t(.*))?$")
_HASH = re.compile(r"^[0-9a-f]{7,40}$")
_BRANCH = re.compile(r"^checkout: moving from \S+ to (\S+)$")

_told: dict[tuple, dict[str, Any] | None] = {}


def _reflog(repo_dir: str) -> str:
  with open(os.path.join(repo_dir, ".git", "logs", "HEAD"), "rb") as file:
    file.seek(0, os.SEEK_END)
    start = max(0, file.tell() - TAIL)
    file.seek(start)
    data = file.read()
  return (data.partition(b"\n")[2] if start else data).decode("utf-8", "replace")


def comma_updates(repo_dir: str = REPO_DIR) -> list[dict[str, Any]]:
  """Every change of the running version, the newest first."""
  try:
    lines = _reflog(repo_dir).splitlines()
  except OSError:
    return []
  updates: list[dict[str, Any]] = []
  for line in lines:
    match = _LINE.match(line)
    if not match or match[1] == match[2]:  # "reset: moving to HEAD" comes with every update.
      continue
    before, after, moment = match[1], match[2], int(match[3])
    branch = _BRANCH.match(match[4] or "")
    if updates and 0 <= moment - updates[-1]["time"] <= SAME:
      last = updates[-1]
      last.update(time=moment, to=after, branch=branch[1] if branch else last["branch"])
      if last["from"] == after:
        updates.pop()
      continue
    updates.append({"time": moment, "from": None if set(before) == {"0"} else before, "to": after, "branch": branch[1] if branch else None})
  return updates[::-1]


def last_comma_update(repo_dir: str = REPO_DIR) -> int | None:
  updates = comma_updates(repo_dir)
  return updates[0]["time"] if updates else None


def jetson_updates(board: str | None = None, path: Path = JETSON_HISTORY) -> list[dict[str, Any]]:
  """The newest first. board: the Jetson that was seen last. Another one may have its own updates."""
  try:
    value = json.loads(path.read_text())
    rows = [{"time": int(row["time"]), "from": row["from"], "to": row["to"], "board": row["board"], "branch": None} for row in value
            if _HASH.match(row["to"]) and (row["from"] is None or _HASH.match(row["from"]))]
  except (OSError, ValueError, KeyError, TypeError):
    return []
  return [row for row in rows if board is None or row["board"] == board][::-1]


async def _tell(update: dict[str, Any], notes: list[dict[str, Any]], paths: tuple[str, ...]) -> dict[str, Any] | None:
  """The notes for one update. None when this checkout does not know one of its versions, or it is a first installation."""
  if update["from"] is None:
    return None
  rc, log = await _git(["log", "--no-merges", f"-n{MOST + 1}", f"--format={LOG_FORMAT}", "--name-only", f"{update['from']}..{update['to']}", "--", *paths])
  if rc != 0:
    return None
  commits = parse_log(log)
  total, commits = len(commits), commits[:MOST]
  return {**build_notes(commits, notes, total), "commits": len(commits)}  # None at all: it went back, or nothing of the Jetson's own changed.


async def describe(updates: list[dict[str, Any]], paths: tuple[str, ...] = (), repo_dir: str = REPO_DIR) -> list[dict[str, Any]]:
  """The newest updates with what they brought. Asked for on every visit of the page, so the answers are kept."""
  file = Path(repo_dir) / NOTES_PATH
  try:
    written, notes = file.stat().st_mtime_ns, None
  except OSError:
    written, notes = 0, []
  shown = []
  for update in updates[:SHOWN]:
    key = (written, update["from"], update["to"], paths)
    if key not in _told:
      if notes is None:
        notes = parse_notes(file.read_text(encoding="utf-8"))
      if len(_told) > 4 * SHOWN:
        _told.clear()
      told = await _tell(update, notes, paths)
      if told is not None or update["from"] is None:
        _told[key] = told  # What git could not say is asked again: it may have been busy.
    shown.append({"time": update["time"], "from": (update["from"] or "")[:8] or None, "to": update["to"][:8], "branch": update["branch"],
                  "notes": _told.get(key)})
  return shown
