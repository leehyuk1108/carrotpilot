"""GET /api/dashcam/timeline: ready segments are answered at once, the others are read by one process, never while driving."""
import json
import os
import subprocess
import time
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot import drive_timeline
from openpilot.selfdrive.carrot.server.features.dashcam import catalog, paths, timeline

ROUTE = "0000023f--ff2039c594"


class Process:
  def __init__(self, args, **kwargs):
    self.args, self.code = args, None
    started.append(self)

  def poll(self):
    return self.code


started: list[Process] = []


@pytest.fixture(autouse=True)
def disk(tmp_path, monkeypatch):
  started.clear()
  root, cache = tmp_path / "realdata", tmp_path / "cache"
  root.mkdir()
  cache.mkdir()
  for module in (catalog, timeline):
    monkeypatch.setattr(module, "DASHCAM_ROOT", str(root))
  for module in (paths, timeline):
    monkeypatch.setattr(module, "DASHCAM_CACHE_DIR", str(cache))
  monkeypatch.setattr(timeline, "reader", timeline.Reader())
  monkeypatch.setattr(timeline, "is_onroad", lambda: False)
  monkeypatch.setattr(subprocess, "Popen", Process)
  catalog.invalidate_segment_time_cache()
  return root


def record(root, count, recording=()):
  names = [f"{ROUTE}--{i}" for i in range(count)]
  for i, name in enumerate(names):
    (root / name).mkdir()
    (root / name / "qlog.zst").write_bytes(b"x")
    if i in recording:
      (root / name / "rlog.lock").write_bytes(b"")
  return names


def ready(name, **data):
  drive_timeline.write_json(paths.cache_path("timeline", name, ".json"),
                            {"v": drive_timeline.VERSION, "duration": 60.0, "spans": [[0, 60, 2]], "events": [], **data})


def test_reads_only_what_is_missing_and_answers_what_is_ready(disk):
  names = record(disk, 3, recording=(2,))
  ready(names[0], events=[{"t": 3, "end": 4, "kind": "bookmark"}])
  payload = timeline.build_route_timeline(ROUTE, names)
  first, second, last = payload["segments"]
  assert payload["pending"] == 1 and "waiting" not in payload
  assert first["events"] == [{"t": 3, "end": 4, "kind": "bookmark"}] and first["duration"] == 60.0
  assert second == {"segment": names[1], "index": 1, "pending": True}
  assert last == {"segment": names[2], "index": 2}          # still being recorded: neither ready nor awaited
  assert started[0].args[3:] == [str(disk / names[1]), paths.cache_path("timeline", names[1], ".json")]
  timeline.build_route_timeline(ROUTE, names)
  assert len(started) == 1                                  # one at a time


def test_a_result_of_another_version_is_made_again(disk):
  names = record(disk, 1)
  ready(names[0], v=drive_timeline.VERSION - 1)
  assert timeline.build_route_timeline(ROUTE, names)["pending"] == 1


def test_never_reads_while_driving(disk, monkeypatch):
  monkeypatch.setattr(timeline, "is_onroad", lambda: True)
  payload = timeline.build_route_timeline(ROUTE, record(disk, 2))
  assert payload["waiting"] == "driving" and payload["pending"] == 2 and not started


def test_takes_turns_and_rests_after_a_failure(disk):
  names = record(disk, timeline.RUN_SEGMENTS + 5)
  timeline.build_route_timeline(ROUTE, names)
  assert len(started[0].args[3:]) == 2 * timeline.RUN_SEGMENTS
  started[0].code = 3                                       # the car left P: tried again when it is parked
  assert "waiting" not in timeline.build_route_timeline(ROUTE, names)
  assert len(started) == 2
  started[1].code = 1
  assert timeline.build_route_timeline(ROUTE, names)["waiting"] == "failed"
  assert len(started) == 2


def test_prune_drops_gone_segments_and_the_oldest_videos(disk, monkeypatch):
  monkeypatch.setattr(timeline, "VIDEO_CACHE_BYTES", 250)
  names = [f"{ROUTE}--{i}" for i in range(4)]
  now = time.time()  # noqa: TID251 -- file times are wall-clock time
  for i, name in enumerate(names):
    path = paths.cache_path("video", name, ".mp4")
    with open(path, "wb") as f:
      f.write(b"v" * 100)
    os.utime(path, (now - 90000 + i * 1000,) * 2)
  fresh = paths.cache_path("video", "0000--gone--1", ".mp4")
  with open(fresh, "wb") as f:
    f.write(b"v")                                           # played a moment ago
  ready("0000--gone--1")
  os.utime(paths.cache_path("timeline", "0000--gone--1", ".json"), (now - 90000,) * 2)
  recent = paths.cache_path("video", names[2], ".mp4")
  os.utime(recent, (now, os.stat(recent).st_mtime))         # an old copy that plays again
  placeholder = paths.cache_path("placeholder", "0000--gone--1", ".svg")
  with open(placeholder, "wb") as f:
    f.write(b"<svg/>")
  os.utime(placeholder, (now - 90000,) * 2)
  monkeypatch.setattr(timeline, "is_onroad", lambda: True)
  timeline.prune_cache(set(names[:3]))
  assert os.path.isfile(placeholder)                        # not while driving
  monkeypatch.setattr(timeline, "is_onroad", lambda: False)
  timeline.prune_cache(set(names[:3]))
  assert not os.path.isfile(placeholder)
  left = [os.path.isfile(paths.cache_path("video", name, ".mp4")) for name in names]
  assert left == [False, True, True, False]
  assert os.path.isfile(fresh)
  assert not os.path.isfile(paths.cache_path("timeline", "0000--gone--1", ".json"))


def test_a_copy_taken_while_the_cache_is_cleaned_stays(disk, monkeypatch):
  monkeypatch.setattr(timeline, "VIDEO_CACHE_BYTES", 0)
  name = f"{ROUTE}--0"
  path = paths.cache_path("video", name, ".mp4")
  with open(path, "wb") as f:
    f.write(b"v")
  old = time.time() - 90000  # noqa: TID251 -- file times are wall-clock time
  os.utime(path, (old, old))
  drop = timeline._drop

  def taken_first(candidate):                               # a request comes between the look and the deletion
    assert paths.take_from_cache(candidate)
    return drop(candidate)

  monkeypatch.setattr(timeline, "_drop", taken_first)
  timeline.prune_cache({name})
  assert os.path.isfile(path) and os.stat(path).st_mtime == pytest.approx(old, abs=0.01)     # players compare it


def test_cleaning_ends_when_the_car_starts(disk, monkeypatch):
  names = [f"{ROUTE}--{i}" for i in range(60)]
  for name in names:
    with open(paths.cache_path("video", name, ".mp4"), "wb") as f:
      f.write(b"v")
  looks = []
  monkeypatch.setattr(timeline, "VIDEO_CACHE_BYTES", 0)
  monkeypatch.setattr(timeline, "is_onroad", lambda: looks.append(1) or len(looks) > 1)
  monkeypatch.setattr(timeline, "_drop", lambda path: pytest.fail("deleted while driving"))
  timeline.prune_cache(set(names))
  assert len(looks) == 2


def test_a_recent_copy_of_a_segment_that_is_gone_counts_too(disk, monkeypatch):
  monkeypatch.setattr(timeline, "VIDEO_CACHE_BYTES", 250)
  now = time.time()  # noqa: TID251 -- file times are wall-clock time
  for name, size, age in ((f"{ROUTE}--0", 100, 9000), (f"{ROUTE}--1", 100, 8000), ("0000--gone--1", 100, 5)):
    with open(paths.cache_path("video", name, ".mp4"), "wb") as f:
      f.write(b"v" * size)
    os.utime(paths.cache_path("video", name, ".mp4"), (now - age,) * 2)
  timeline.prune_cache({f"{ROUTE}--0", f"{ROUTE}--1"})
  assert not os.path.isfile(paths.cache_path("video", f"{ROUTE}--0", ".mp4"))
  assert os.path.isfile(paths.cache_path("video", f"{ROUTE}--1", ".mp4"))
  assert os.path.isfile(paths.cache_path("video", "0000--gone--1", ".mp4"))


def test_a_segment_whose_rlog_is_gone_is_still_a_part_of_its_drive(disk, monkeypatch):
  from openpilot.selfdrive.carrot.server.features.dashcam import catalog, routes
  names = record(disk, 3)
  (disk / names[2] / "rlog.lock").write_bytes(b"")          # still recording
  monkeypatch.setattr(catalog, "DASHCAM_ROOT", str(disk))
  monkeypatch.setattr(routes, "cached_dashcam_routes", lambda: [{"route": ROUTE, "segmentFolders": names}])
  assert [r["segmentFolders"] for r in routes.visible_dashcam_routes()] == [names[:2]]


def test_pruning_waits_for_the_car_to_be_parked(disk, monkeypatch):
  threads = []
  monkeypatch.setattr(timeline, "_pruned_at", None)
  monkeypatch.setattr(timeline.threading, "Thread", lambda **kwargs: threads.append(kwargs) or SimpleNamespace(start=lambda: None))
  monkeypatch.setattr(timeline, "is_onroad", lambda: True)
  timeline.prune_sometimes(lambda: pytest.fail("looked through the disk while driving"))
  monkeypatch.setattr(timeline, "is_onroad", lambda: False)
  timeline.prune_sometimes(lambda: ["a--0"])
  timeline.prune_sometimes(lambda: ["a--0"])
  assert len(threads) == 1


def test_does_not_read_again_what_the_last_run_has_made(disk):
  names = record(disk, 2)
  timeline.build_route_timeline(ROUTE, names)
  for name in names:                                        # it ends between this request's look and its start
    ready(name)
  started[0].code = 0
  assert timeline.reader.start(names) is False and len(started) == 1


def test_a_log_that_does_not_read_is_no_quiet_minute(disk):
  names = record(disk, 3)
  (disk / names[1] / "qlog.zst").unlink()                   # finished without one
  ready(names[0], error="ValueError: nothing in the log", duration=0, spans=[])
  ready(names[2])
  payload = timeline.build_route_timeline(ROUTE, names)
  assert payload["pending"] == 0 and not started
  assert payload["segments"][:2] == [{"segment": n, "index": i, "error": True} for i, n in enumerate(names[:2])]
  old = time.time() - timeline.READ_AGAIN_S - 5  # noqa: TID251 -- file times are wall-clock time
  os.utime(paths.cache_path("timeline", names[0], ".json"), (old, old))
  assert timeline.build_route_timeline(ROUTE, names)["pending"] == 1


def test_a_short_first_segment_starts_its_own_length_before_its_end(disk):
  names = record(disk, 3)
  for i, name in enumerate(names):
    (disk / name / "qcamera.ts").write_bytes(b"v")
    os.utime(disk / name / "qcamera.ts", (1000 + i * 60,) * 2)
    ready(name, duration=12.0 if i == 0 else 60.0)
  starts = [s["startEpoch"] for s in timeline.build_route_timeline(ROUTE, names)["segments"]]
  assert starts == [988.0, 1000, 1060]


def test_a_copy_is_whole_before_it_is_served(disk, monkeypatch):
  from openpilot.selfdrive.carrot.server.features.dashcam import ffmpeg
  name = f"{ROUTE}--0"
  (disk / name).mkdir()
  (disk / name / "qcamera.ts").write_bytes(b"ts")
  monkeypatch.setattr(paths, "DASHCAM_ROOT", str(disk))
  final = paths.cache_path("video", name, ".mp4")

  def make(args, timeout):
    assert args[-1] != final and args[-1].endswith(".mp4")
    with open(args[-1], "wb") as f:
      f.write(b"half")
    assert not os.path.exists(final)
    return SimpleNamespace(returncode=0)

  monkeypatch.setattr(ffmpeg, "run_ffmpeg", make)
  assert ffmpeg.browser_video(name) == (final, "video/mp4")
  assert os.listdir(os.path.dirname(final)) == [os.path.basename(final)]


def test_the_command_and_the_server_agree_on_the_file(disk, monkeypatch):
  names = record(disk, 1)
  monkeypatch.setattr(drive_timeline, "may_run", lambda: True)
  monkeypatch.setattr(drive_timeline, "lowest_priority", lambda: None)
  timeline.build_route_timeline(ROUTE, names)
  assert drive_timeline.main(started[0].args[3:]) == 0
  payload = timeline.build_route_timeline(ROUTE, names)
  assert payload["pending"] == 0 and payload["segments"][0]["error"] is True
  assert json.dumps(payload)
