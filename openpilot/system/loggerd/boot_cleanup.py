"""Release abandoned loggerd markers before the first recording of a boot."""
import os
import re
from pathlib import Path


SEGMENT = re.compile(r'(?:[0-9a-f]{8}--[0-9a-f]{10}|[0-9]{4}-[0-9]{2}-[0-9]{2}--[0-9]{2}-[0-9]{2}-[0-9]{2})--[0-9]+')
RECORDING_LOCKS = {'rlog.lock', 'fcamera.hevc.lock', 'ecamera.hevc.lock', 'dcamera.hevc.lock', 'qcamera.ts.lock'}


def clear_segment(path: str) -> int:
  with os.scandir(path) as files:
    locks = [entry.path for entry in files if entry.name in RECORDING_LOCKS and entry.is_file(follow_symlinks=False)]
  if not locks:
    return 0
  before = os.stat(path, follow_symlinks=False)
  try:
    for lock in locks:
      os.unlink(lock)
  finally:
    # wayon_cloud_uploader takes the segment folders with the newest times for the last drive and for where the car is.
    os.utime(path, ns=(before.st_atime_ns, before.st_mtime_ns))
  return len(locks)


def clear_recording_locks(root: str, shm: str) -> int:
  # /dev/shm survives manager restarts, but not a device reboot. Never infer
  # whether a writer is active from the wall clock or the last route number.
  try:
    (Path(shm) / '.carrot_recording_locks_checked').touch(exist_ok=False)
  except FileExistsError:
    return 0

  cleared = 0
  if not os.path.isdir(root) or os.path.islink(root):
    return 0
  with os.scandir(root) as segments:
    for segment in segments:
      try:
        if SEGMENT.fullmatch(segment.name) and segment.is_dir(follow_symlinks=False):
          cleared += clear_segment(segment.path)
      except OSError as exc:
        print(f"Could not clear recording locks in {segment.name}: {exc}")
  return cleared
