"""What was shown and done during a whole drive (GET /api/dashcam/timeline/{route}), for the logs page.

The logs are read by a separate process at the lowest priority (selfdrive/carrot/drive_timeline.py), a few segments at
a time, only while the car is off or in P. What it wrote stays in the dashcam cache: an answer has the segments that are
ready and says how many are not, and the page asks again.
"""
import json
import os
import subprocess
import sys
import threading
import time
from typing import Any

from openpilot.selfdrive.carrot import drive_timeline

from ...config import DASHCAM_CACHE_DIR, DASHCAM_ROOT
from .catalog import compute_segment_times, segment_is_complete
from .paths import cache_path, segment_index
from .share import is_onroad

KIND = "timeline"
RUN_SEGMENTS = 20          # per process, so that a drive opened meanwhile gets its turn within seconds
RETRY_S = 60.0             # after a run that failed
VIDEO_CACHE_BYTES = 2 << 30     # the player's MP4 copies are made again when they are played
KEEP_S = 3600.0            # a file made or read just now stays: it may be playing, or a share may be about to read it
PRUNE_EVERY_S = 6 * 3600.0


def _read(segment: str) -> dict | None:
  try:
    with open(cache_path(KIND, segment, ".json"), encoding="utf-8") as f:
      data = json.load(f)
  except (OSError, ValueError):
    return None
  return data if isinstance(data, dict) and data.get("v") == drive_timeline.VERSION else None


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
      args: list[str] = []
      for segment in segments[:RUN_SEGMENTS]:
        args += [os.path.join(DASHCAM_ROOT, segment), cache_path(KIND, segment, ".json")]
      with open(os.path.join(DASHCAM_CACHE_DIR, f"{KIND}.log"), "wb") as log:
        self.proc = subprocess.Popen([sys.executable, "-m", "openpilot.selfdrive.carrot.drive_timeline", *args],
                                     stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)
      return True


reader = Reader()
_pruned_at: float | None = None


def prune_cache(known: set[str]) -> None:
  """Drop what was made from segments that are gone, and the oldest video copies above VIDEO_CACHE_BYTES. Everything
  here can be made again. The names are hashes, so only the whole list of segments tells what is left."""
  videos: list[tuple[float, int, str]] = []
  for kind, ext in ((KIND, ".json"), ("thumb", ".jpg"), ("preview", ".gif"), ("video", ".mp4")):
    keep = {os.path.basename(cache_path(kind, segment, ext)) for segment in known}
    try:
      entries = list(os.scandir(os.path.join(DASHCAM_CACHE_DIR, kind)))
    except OSError:
      continue
    for entry in entries:
      try:
        stat = entry.stat(follow_symlinks=False)
        used = max(stat.st_mtime, stat.st_atime)
        if not entry.name.endswith(ext) or time.time() - used < KEEP_S:  # noqa: TID251 -- file times are wall-clock time
          continue
        if entry.name not in keep:
          os.unlink(entry.path)
        elif kind == "video":
          videos.append((used, stat.st_size, entry.path))
      except OSError:
        continue
  total = sum(size for _, size, _ in videos)
  for _, size, path in sorted(videos):
    if total <= VIDEO_CACHE_BYTES:
      break
    try:
      os.unlink(path)
      total -= size
    except OSError:
      pass


def prune_sometimes(segments: list[str]) -> None:
  global _pruned_at
  now = time.monotonic()
  if not segments or (_pruned_at is not None and now - _pruned_at < PRUNE_EVERY_S):
    return     # no segments at all: more likely a disk that is not there than a disk without drives
  _pruned_at = now
  threading.Thread(target=prune_cache, args=(set(segments),), name="dashcam_cache_prune", daemon=True).start()


def build_route_timeline(route: str, segments: list[str]) -> dict[str, Any]:
  times = compute_segment_times(segments)
  out, missing = [], []
  for segment in segments:
    item: dict[str, Any] = {"segment": segment, "index": segment_index(segment)}
    start = (times.get(segment) or {}).get("startEpoch")
    if start:
      item["startEpoch"] = start
    data = _read(segment)
    if data is not None:
      item.update(duration=data.get("duration") or 0, spans=data.get("spans") or [], events=data.get("events") or [])
      if data.get("error"):
        item["error"] = True
    elif segment_is_complete(segment):
      missing.append(segment)
      item["pending"] = True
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
