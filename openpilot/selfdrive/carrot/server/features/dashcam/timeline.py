"""What was shown and done during a whole drive (GET /api/dashcam/timeline/{route}), for the logs page.

The logs are read by a separate process at the lowest priority (selfdrive/carrot/drive_timeline.py), a few segments at
a time, only while the car is off or in P. What it wrote stays in the dashcam cache: an answer has the segments that are
ready and says how many are not, and the page asks again.
"""
from collections.abc import Callable
import json
import os
import subprocess
import sys
import threading
import time
from typing import Any

from openpilot.selfdrive.carrot import drive_timeline

from ...config import DASHCAM_CACHE_DIR, DASHCAM_ROOT
from .catalog import compute_segment_times
from .paths import cache_lock, cache_path, cache_token, segment_index
from .share import is_onroad

KIND = "timeline"
RUN_SEGMENTS = 20          # per process, so that a drive opened meanwhile gets its turn within seconds
PRUNE_LOOK_FILES = 16      # looked at between two looks at whether the car still stands
RETRY_S = 60.0             # after a run that failed
READ_AGAIN_S = 6 * 3600.0  # a log that did not read
VIDEO_CACHE_BYTES = 2 << 30     # the player's MP4 copies are made again when they are played
KEEP_S = 3600.0            # a file made or read just now stays: it may be playing, or a share may be about to read it
PRUNE_EVERY_S = 6 * 3600.0


def _read(segment: str) -> dict | None:
  try:
    with open(cache_path(KIND, segment, ".json"), encoding="utf-8") as f:
      made = os.fstat(f.fileno()).st_mtime
      data = json.load(f)
  except (OSError, ValueError):
    return None
  if not isinstance(data, dict) or data.get("v") != drive_timeline.VERSION:
    return None
  if data.get("error") and time.time() - made > READ_AGAIN_S:  # noqa: TID251 -- file times are wall-clock time
    return None
  return data


def _log_state(segment: str) -> str:
  """"ready" to read, "recording" still, or "none": the comma finished the segment without a qlog."""
  state = "none"
  try:
    with os.scandir(os.path.join(DASHCAM_ROOT, segment)) as entries:
      for entry in entries:
        if entry.name.endswith(".lock"):
          return "recording"
        if entry.name in drive_timeline.QLOG_NAMES and entry.stat(follow_symlinks=False).st_size > 0:
          state = "ready"
  except OSError:
    return "none"
  return state


class Reader:
  """The one reading process. A request for another drive while it runs is served by the next poll of the page."""
  def __init__(self):
    self.lock = threading.Lock()
    self.proc: subprocess.Popen | None = None
    self.failed_at: float | None = None

  def busy(self) -> bool:
    with self.lock:
      return self._running()

  def _running(self) -> bool:
    if self.proc is None:
      return False
    code = self.proc.poll()
    if code is None:
      return True
    self.proc = None
    self.failed_at = time.monotonic() if code not in (0, 3) else None     # 3: the car left P
    return False

  def start(self, segments: list[str]) -> bool:
    with self.lock:
      if self._running() or (self.failed_at is not None and time.monotonic() - self.failed_at < RETRY_S):
        return False
      # The run that has just ended may have made some of these after the caller looked.
      segments = [segment for segment in segments if _read(segment) is None][:RUN_SEGMENTS]
      if not segments:
        return False
      args: list[str] = []
      for segment in segments:
        args += [os.path.join(DASHCAM_ROOT, segment), cache_path(KIND, segment, ".json")]
      with open(os.path.join(DASHCAM_CACHE_DIR, f"{KIND}.log"), "wb") as log:
        self.proc = subprocess.Popen([sys.executable, "-m", "openpilot.selfdrive.carrot.drive_timeline", *args],
                                     stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)
      return True


reader = Reader()
_pruned_at: float | None = None
_prune_lock = threading.Lock()


def _drop(path: str) -> bool:
  """Looks again right before it deletes: whoever takes a file from the cache marks it under the same lock."""
  with cache_lock:
    try:
      stat = os.stat(path, follow_symlinks=False)
      if time.time() - max(stat.st_mtime, stat.st_atime) < KEEP_S:  # noqa: TID251 -- file times are wall-clock time
        return False
      os.unlink(path)
    except OSError:
      return False
  return True


def prune_cache(known: set[str]) -> None:
  """Drop what was made from segments that are gone, and the oldest video copies above VIDEO_CACHE_BYTES. Everything
  here can be made again. The names are hashes, so only the whole list of segments tells what is left. Ends when the
  car leaves P."""
  if sys.platform == "linux":
    try:
      os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)     # this thread only
    except OSError:
      pass
  keep = {cache_token(name) for name in (*known, "dashcam")}     # "dashcam": the picture for a segment without one
  videos: list[tuple[float, int, str]] = []
  for kind, ext in ((KIND, ".json"), ("thumb", ".jpg"), ("placeholder", ".svg"), ("preview", ".gif"), ("video", ".mp4")):
    try:
      entries = list(os.scandir(os.path.join(DASHCAM_CACHE_DIR, kind)))
    except OSError:
      continue
    for count, entry in enumerate(entries):
      if count % PRUNE_LOOK_FILES == 0 and is_onroad():
        return
      if not entry.name.endswith(ext):
        continue
      if entry.name[:-len(ext)] not in keep:
        if is_onroad():
          return
        if _drop(entry.path):
          continue
      if kind == "video":
        try:
          stat = entry.stat(follow_symlinks=False)
        except OSError:
          continue
        videos.append((max(stat.st_mtime, stat.st_atime), stat.st_size, entry.path))
  total = sum(size for _, size, _ in videos)
  for _, size, path in sorted(videos):
    if total <= VIDEO_CACHE_BYTES or is_onroad():
      break
    if _drop(path):
      total -= size


def prune_sometimes(list_segments: Callable[[], list[str]]) -> None:
  global _pruned_at
  now = time.monotonic()
  with _prune_lock:
    if (_pruned_at is not None and now - _pruned_at < PRUNE_EVERY_S) or is_onroad():
      return
    segments = list_segments()
    if not segments:
      return     # no segments at all: more likely a disk that is not there than a disk without drives
    _pruned_at = now
  threading.Thread(target=prune_cache, args=(set(segments),), name="dashcam_cache_prune", daemon=True).start()


def build_route_timeline(route: str, segments: list[str]) -> dict[str, Any]:
  times = compute_segment_times(segments)
  out, missing = [], []
  previous_end = 0
  for segment in segments:
    item: dict[str, Any] = {"segment": segment, "index": segment_index(segment)}
    at = times.get(segment) or {}
    start, end = at.get("startEpoch"), at.get("endEpoch") or 0
    data = _read(segment)
    if data is not None and data.get("error"):
      item["error"] = True
    elif data is not None:
      item.update(duration=data.get("duration") or 0, spans=data.get("spans") or [], events=data.get("events") or [])
      if start and start != previous_end and item["duration"]:
        start = end - item["duration"]     # nothing before it to start from: taken as a minute before its end until now
    else:
      state = _log_state(segment)
      if state == "ready":
        missing.append(segment)
        item["pending"] = True
      elif state == "none":
        item["error"] = True
    if start:
      item["startEpoch"] = round(start, 1)
    if end and "duration" not in item:
      item["endEpoch"] = round(end, 1)     # with the video's length, the real start of a short one
    previous_end = end
    out.append(item)
  payload: dict[str, Any] = {"ok": True, "route": route, "segments": out, "pending": len(missing)}
  if missing:
    if is_onroad():
      payload["waiting"] = "driving"
    else:
      reader.start(missing)
      if not reader.busy() and reader.failed_at is not None:
        payload["waiting"] = "failed"
  return payload
