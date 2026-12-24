"""GET /api/dashcam/timeline: ready segments are answered at once, the others are read by one process, never while driving."""
import json
import os
import subprocess
import time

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
    (root / name / "rlog.zst").write_bytes(b"x")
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
  timeline.prune_cache(set(names[:3]))
  left = [os.path.isfile(paths.cache_path("video", name, ".mp4")) for name in names]
  assert left == [False, True, True, False]
  assert os.path.isfile(fresh)
  assert not os.path.isfile(paths.cache_path("timeline", "0000--gone--1", ".json"))


def test_the_command_and_the_server_agree_on_the_file(disk, monkeypatch):
  names = record(disk, 1)
  monkeypatch.setattr(drive_timeline, "may_run", lambda: True)
  monkeypatch.setattr(drive_timeline, "lowest_priority", lambda: None)
  timeline.build_route_timeline(ROUTE, names)
  assert drive_timeline.main(started[0].args[3:]) == 0
  payload = timeline.build_route_timeline(ROUTE, names)
  assert payload["pending"] == 0 and payload["segments"][0]["duration"] == 0
  assert json.dumps(payload)
