"""Moments bookmarked with three taps: what is remembered, what goes by itself, what the logs page asks about."""
import asyncio
import json
import os
import shutil
import stat
import threading
import time

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.selfdrive.carrot import bookmarks
from openpilot.selfdrive.carrot.server.features.dashcam import bookmark_upload, catalog, paths, upload_jobs
from openpilot.system.loggerd.boot_cleanup import clear_recording_locks

ROUTE = "00000360--5f03f24c4b"


class Comma:
  def __init__(self, tmp_path, monkeypatch):
    self.logs, self.dir = tmp_path / "realdata", tmp_path / "bookmarks"
    self.logs.mkdir()
    self.params = {"BookmarkUpload": 2}
    self.net, self.way = "wifi", ("wlan0", "1")
    self.device = None      # of the network that was asked about, when it is another one than the route's
    bookmark_upload._unwritten.clear()
    monkeypatch.setattr(bookmarks, "BOOKMARK_DIR", str(self.dir))
    for module in (bookmark_upload, catalog, paths):
      monkeypatch.setattr(module, "DASHCAM_ROOT", str(self.logs), raising=False)
    monkeypatch.setattr(bookmark_upload, "get_param_value", lambda name, default=None: self.params.get(name, default))
    monkeypatch.setattr(bookmark_upload.road_map, "route", lambda: None if self.net == "none" else self.way)
    monkeypatch.setattr(bookmark_upload.road_map, "connection", lambda: (self.device or self.way[0], self.net))
    self.uploader = bookmark_upload.Uploader()

  def drive(self, count, route=ROUTE, age=100.0, writing=False):
    for index in range(count):
      self.segment(f"{route}--{index}", age, locked=writing and index == count - 1)
    if writing:
      self.params |= {"IsOnroad": True, "CurrentRoute": route}
    else:
      self.params |= {"IsOnroad": False}

  def segment(self, name, age=100.0, locked=False):
    folder = self.logs / name
    folder.mkdir(exist_ok=True)
    then = time.time() - age
    for file in ("rlog.zst", "qcamera.ts", "qlog.zst", *(["rlog.lock"] if locked else [])):
      (folder / file).write_bytes(b"x" * 1000)
      os.utime(folder / file, (then, then))

  def finish(self, name):
    (self.logs / name / "rlog.lock").unlink()

  def tap(self, index, offset=20.0, route=ROUTE, **values):
    record = {"v": 1, "id": f"{route}--{index}-{int(offset * 10)}-a1", "segment": f"{route}--{index}", "offset": offset,
              "epoch": 1000.0 + 60 * index, "state": "waiting", "tries": 0, "sent": [], **values}
    bookmarks.write(record)
    return record["id"]

  def look(self):
    self.uploader.known = ("none", None, -1e9)
    found = self.uploader.look()
    if found is None:
      return None
    return [int(name.rsplit("--", 1)[1]) for name in bookmark_upload.choose(found[0]["id"]).segments]

  def offers(self):
    self.uploader.known = ("none", None, -1e9)
    return [(offer["id"], offer["why"], offer["minutes"]) for offer in bookmark_upload.offers(self.uploader)["bookmarks"]]


@pytest.fixture
def comma(tmp_path, monkeypatch):
  upload_jobs._jobs.clear()
  yield Comma(tmp_path, monkeypatch)
  upload_jobs._jobs.clear()


def state(bookmark):
  record = bookmarks.read(bookmark)
  return record["state"], [int(name.rsplit("--", 1)[1]) for name in record["sent"]], record["tries"]


# --- what is remembered

def test_a_tap_is_remembered_with_its_place_in_the_drive(comma):
  comma.drive(4, writing=True)
  lock = comma.logs / f"{ROUTE}--3" / "rlog.lock"
  os.utime(lock, (time.time() - 41.5,) * 2)
  record = bookmarks.add(str(comma.logs), ROUTE)
  assert record["segment"] == f"{ROUTE}--3" and record["offset"] == pytest.approx(41.5, abs=0.3)
  assert bookmarks.read(record["id"]) == record and bookmarks.read_all() == [record]
  assert not [name for name in os.listdir(comma.dir) if not name.endswith(".json")]
  assert bookmarks.add(str(comma.logs), ROUTE)["id"] != record["id"] and len(bookmarks.read_all()) == 2


def test_a_tap_just_before_the_next_minute_began_is_in_the_one_before(comma):
  comma.drive(4, writing=True)
  os.utime(comma.logs / f"{ROUTE}--3" / "rlog.lock", (time.time() - 0.2,) * 2)
  record = bookmarks.add(str(comma.logs), ROUTE, at=time.monotonic() - 0.6)
  assert record["segment"] == f"{ROUTE}--2" and record["offset"] == pytest.approx(59.6, abs=0.15)
  assert record["epoch"] == pytest.approx(time.time() - 0.6, abs=0.2)
  assert bookmarks.add(str(comma.logs), ROUTE, at=time.monotonic())["segment"] == f"{ROUTE}--3"


def test_the_newest_minute_is_the_highest_number_not_the_last_name(comma):
  comma.drive(12, writing=True)
  comma.segment("00000361--aaaaaaaaaa--40")
  assert bookmarks.newest_segment(str(comma.logs), ROUTE) == f"{ROUTE}--11"


@pytest.mark.parametrize("route", ["", "00000999--0000000000"])
def test_nothing_is_remembered_while_no_log_is_written(comma, route):
  comma.drive(2)
  assert bookmarks.add(str(comma.logs), route) is None and bookmarks.read_all() == []


def test_a_clock_set_during_the_minute_does_not_give_an_impossible_place(comma):
  comma.drive(1, writing=True, age=5000.0)
  assert bookmarks.add(str(comma.logs), ROUTE)["offset"] == 0.0


@pytest.mark.parametrize("bad", ["{", "[]", "null", '"x"', "[" * 100000, {"tries": 1e400}, {"offset": float("nan")}, {"epoch": "x"}, {"sent": 5},
                                 {"segment": "../../etc"}, {"segment": None}, {"state": 3}, {"id": "else"}])
def test_a_broken_file_does_not_hide_the_others(comma, bad):
  good = comma.tap(2)
  name = f"{ROUTE}--4-200-a1"
  if isinstance(bad, dict):
    bad = json.dumps({"id": name, "segment": f"{ROUTE}--4", "state": "waiting", "offset": 0, "epoch": 0} | bad).replace("Infinity", "1e400")
  (comma.dir / f"{name}.json").write_text(bad)
  (comma.dir / "other.json").write_text("{}")
  assert [record["id"] for record in bookmarks.read_all()] == [good]
  assert len(bookmarks.kept_segments()) == 4 and bookmarks.read("../bookmarks/" + good) is None


def many(comma, drives, each=7):
  """Drives with a bookmark in every minute."""
  out = []
  for number in range(drives):
    route = f"{0x400 + number:08x}--{number:010x}"
    comma.drive(each, route=route)
    out.append([comma.tap(index, route=route) for index in range(each)])
  return out


def test_with_too_many_the_drives_take_turns(comma, monkeypatch):
  monkeypatch.setattr(bookmarks, "READ_MAX", 20)
  drives = many(comma, 10)
  parts = [[bookmark for *_, bookmark in part] for part in bookmarks.portions(bookmarks.names())]
  assert parts == [sum(drives[7:], []), sum(drives[4:7], []), sum(drives[1:4], []), drives[0]]      # whole drives, the newest first
  assert len(bookmarks.read_all()) == 70 and bookmarks.portions([]) == [[]]
  first = [comma.uploader.look()[0]["id"] for _ in range(5)]
  assert first == [drives[7][0], drives[4][0], drives[1][0], drives[0][0], drives[7][0]]


@pytest.mark.parametrize("wanted", [0, 2])
def test_however_many_there_are_those_without_a_log_go(comma, monkeypatch, wanted):
  monkeypatch.setattr(bookmarks, "READ_MAX", 20)
  comma.params["BookmarkUpload"], comma.net = wanted, "none"
  drives = many(comma, 10)
  for name in os.listdir(comma.logs):
    if name.startswith(("00000400", "00000401")):
      shutil.rmtree(comma.logs / name)
  assert comma.look() is None and len(bookmarks.names()) == 56
  asked = [bookmark for bookmark, _, _ in comma.offers()]
  assert asked == [bookmark for drive in reversed(drives[7:]) for bookmark in reversed(drive)]
  for bookmark in asked:
    assert bookmark_upload.put_away(bookmark)
  assert [bookmark for bookmark, _, _ in comma.offers()] == [bookmark for drive in reversed(drives[4:7]) for bookmark in reversed(drive)]


def no_folder_sync(monkeypatch):
  sync = os.fsync

  def refuse(file):
    if stat.S_ISDIR(os.fstat(file).st_mode):
      raise OSError("input/output error")
    sync(file)
  monkeypatch.setattr(os, "fsync", refuse)


def test_a_new_one_whose_folder_cannot_be_synced_is_saved_all_the_same(comma, monkeypatch):
  comma.drive(4, writing=True)
  no_folder_sync(monkeypatch)
  record = bookmarks.add(str(comma.logs), ROUTE)
  assert record is not None and bookmarks.read(record["id"]) == record


def test_the_deleter_keeps_the_minutes_of_the_newest_unsent_bookmarks(comma):
  for index in range(10, 80, 10):
    comma.tap(index)
  comma.tap(90, state="sent")
  comma.tap(100, state="dismissed")
  comma.tap(110, state="held")
  kept = {int(name.rsplit("--", 1)[1]) for name in bookmarks.kept_segments()}
  assert kept == {i for middle in (40, 50, 60, 70, 110) for i in range(middle - 5, middle + 2)}


def test_a_drive_with_a_higher_number_is_newer_whatever_the_clock_said(comma):
  late = comma.tap(1, route="00000400--aaaaaaaaaa", epoch=5.0)
  early = comma.tap(9, epoch=9e9)
  assert [record["id"] for record in bookmarks.read_all()] == [early, late]


# --- what goes by itself

def test_it_goes_when_the_minute_after_is_finished(comma):
  comma.drive(11, writing=True)
  comma.tap(9)
  assert comma.look() is None
  comma.segment(f"{ROUTE}--11", locked=True)
  comma.finish(f"{ROUTE}--10")
  assert comma.look() == [4, 5, 6, 7, 8, 9, 10]


def test_it_goes_without_the_minute_after_when_the_drive_has_ended(comma):
  comma.drive(10, age=2.0)
  comma.tap(9)
  assert comma.look() is None        # loggerd may still be closing it
  comma.drive(10)
  assert comma.look() == [4, 5, 6, 7, 8, 9]


def test_the_start_of_a_drive_has_no_minutes_before(comma):
  comma.drive(4)
  comma.tap(0)
  assert comma.look() == [0, 1]


LATER = "00000361--aaaaaaaaaa"


@pytest.mark.parametrize("age", [100.0, 90000.0, -90000.0])       # whatever the clock was when it was written
@pytest.mark.parametrize("cut", [9, 10])                          # the bookmarked minute, and the one after
def test_a_locked_minute_is_waited_for_until_a_later_drive(comma, monkeypatch, cut, age):
  Sent(monkeypatch)
  comma.drive(cut)
  comma.segment(f"{ROUTE}--{cut}", age=age, locked=True)
  bookmark = comma.tap(9)
  for wanted in (0, 2):
    comma.params["BookmarkUpload"] = wanted
    assert comma.look() is None and comma.offers() == [] and state(bookmark) == ("waiting", [], 0)
  comma.segment("0000035f--ffffffffff--3")                        # one before it says nothing
  assert comma.look() is None
  comma.finish(f"{ROUTE}--{cut}")                                 # loggerd took its time
  comma.segment(f"{ROUTE}--{cut}")
  assert comma.look() == list(range(4, cut + 1))
  comma.segment(f"{ROUTE}--{cut}", age=age, locked=True)
  comma.segment(f"{LATER}--0", locked=True)
  comma.params |= {"IsOnroad": True, "CurrentRoute": LATER}
  assert comma.look() == list(range(4, cut))                      # the power was cut: the others go without it
  asyncio.run(send(comma))
  assert state(bookmark)[0] == ("dismissed" if cut == 9 else "sent") and bookmarks.kept_segments() == set()


def test_a_first_minute_cut_off_gives_its_place_free(comma):
  comma.params["BookmarkUpload"] = 0
  comma.segment(f"{ROUTE}--0", age=90000.0, locked=True)
  bookmark = comma.tap(0)
  assert comma.look() is None and state(bookmark)[0] == "waiting"
  comma.segment(f"{LATER}--0")
  comma.look()
  assert state(bookmark)[0] == "dismissed"


@pytest.mark.parametrize("left", [0, 500])                        # of the log of the bookmarked minute, after a power cut
def test_a_cut_off_minute_after_the_next_boot(comma, monkeypatch, left):
  Sent(monkeypatch)
  comma.drive(9)
  comma.segment(f"{ROUTE}--9", locked=True)
  (comma.logs / f"{ROUTE}--9" / "rlog.zst").write_bytes(b"x" * left)
  bookmark = comma.tap(9)
  assert comma.look() is None and state(bookmark)[0] == "waiting"
  shm = comma.logs.parent / "shm"
  shm.mkdir()
  assert clear_recording_locks(str(comma.logs), str(shm)) == 1
  then = time.time() - 100.  # noqa: TID251 -- file times are wall-clock time
  os.utime(comma.logs / f"{ROUTE}--9" / "rlog.zst", (then, then))
  assert comma.look() == [*range(4, 9), *([9] if left else [])]    # what the log holds up to the cut goes along
  asyncio.run(send(comma))
  assert state(bookmark)[0] == ("sent" if left else "dismissed") and bookmarks.kept_segments() == set()


def test_a_closed_minute_without_a_log_is_not_put_away(comma):
  comma.drive(1)
  (comma.logs / f"{ROUTE}--0" / "rlog.zst").unlink()
  comma.segment(f"{LATER}--0")
  bookmark = comma.tap(0)
  assert comma.look() is None and state(bookmark)[0] == "waiting"


@pytest.mark.parametrize("gone", ["empty", "away"])
def test_what_is_left_still_goes_after_the_log_disk_was_not_there(comma, gone):
  comma.drive(11)
  bookmark = comma.tap(9, sent=[f"{ROUTE}--{i}" for i in range(4, 10)])
  comma.logs.rename(comma.logs.with_name("away"))
  if gone == "empty":
    comma.logs.mkdir()
  assert comma.look() is None
  bookmark_upload.ended({"status": "done", "segments": [f"{ROUTE}--9"]})
  assert state(bookmark)[0] == "waiting"
  if gone == "empty":
    comma.logs.rmdir()
  comma.logs.with_name("away").rename(comma.logs)
  assert comma.look() == [10]


@pytest.mark.parametrize("closed", [9, 10])
def test_a_minute_that_cannot_be_read_now_is_looked_at_again(comma, monkeypatch, closed):
  Sent(monkeypatch)
  comma.drive(11)
  bookmark = comma.tap(9, sent=[f"{ROUTE}--{i}" for i in range(4, 10)])
  folder = comma.logs / f"{ROUTE}--{closed}"
  folder.chmod(0)
  try:
    assert comma.look() is None and comma.offers() == []
    bookmark_upload.ended({"status": "done", "segments": [f"{ROUTE}--9"]})
    (status, answer), = call(comma, monkeypatch, ("POST", "/send", {"id": bookmark}))
    assert status == 503 and answer["error_code"] == "BOOKMARK_LOG_UNREADABLE" and upload_jobs.running_job() is None
  finally:
    folder.chmod(0o755)
  assert state(bookmark)[0] == "waiting" and comma.look() == [10]


@pytest.mark.parametrize("missing", [9, 10])
def test_a_minute_that_is_there_but_not_in_the_list_is_not_done_with(comma, monkeypatch, missing):
  Sent(monkeypatch)
  comma.drive(11)
  bookmark = comma.tap(9, sent=[f"{ROUTE}--{i}" for i in range(4, 10)])
  listing = os.listdir
  with monkeypatch.context() as short:
    short.setattr(os, "listdir", lambda path: [name for name in listing(path) if name != f"{ROUTE}--{missing}"])
    assert comma.look() is None and comma.offers() == []
    bookmark_upload.ended({"status": "done", "segments": [f"{ROUTE}--9"]})
    assert call(comma, monkeypatch, ("POST", "/send", {"id": bookmark}))[0][0] == 503
  assert state(bookmark)[0] == "waiting" and comma.look() == [10]


def test_what_another_one_sent_is_kept_while_it_is_not_in_the_list(comma, monkeypatch):
  comma.drive(12)
  sent = comma.tap(8, state="sent", sent=[f"{ROUTE}--{i}" for i in range(3, 10)])
  comma.tap(9)
  listing = os.listdir
  with monkeypatch.context() as short:
    short.setattr(os, "listdir", lambda path: [name for name in listing(path) if name != f"{ROUTE}--9"])
    assert comma.look() is None
  assert state(sent)[0] == "sent" and comma.look() == [9, 10]


def test_a_log_that_is_only_not_listed_is_not_gone(comma, monkeypatch):
  comma.drive(3)
  there, gone = comma.tap(1), comma.tap(9)
  logs = bookmark_upload.Logs()
  logs.names.discard(f"{ROUTE}--1")
  bookmark_upload.forget(bookmarks.names(), logs)
  assert bookmarks.read(there) is not None and bookmarks.read(gone) is None
  again = comma.tap(9)

  def refuse(path):
    raise PermissionError(path)
  monkeypatch.setattr(os, "lstat", refuse)
  bookmark_upload.forget(bookmarks.names(), logs)
  monkeypatch.undo()
  assert (comma.dir / f"{again}.json").exists()


@pytest.mark.parametrize(("wanted", "net", "goes"), [
  (0, "wifi", False), (1, "wifi", True), (1, "guessed", True), (1, "metered", False), (1, "mobile", False), (1, "none", False),
  (2, "wifi", True), (2, "metered", True), (2, "mobile", True), (2, "none", False),
  ("x", "wifi", False), (9, "wifi", False), (-1, "wifi", False), (None, "wifi", False), ("2", "mobile", True)])
def test_the_setting_says_over_which_connection(comma, wanted, net, goes):
  comma.drive(4)
  comma.tap(1)
  comma.params["BookmarkUpload"], comma.net = wanted, net
  assert (comma.look() is not None) is goes


@pytest.mark.parametrize("wanted", [1, 2])
def test_the_kind_of_network_is_that_of_the_route(comma, monkeypatch, wanted):
  comma.drive(4)
  comma.tap(1)
  comma.params["BookmarkUpload"] = wanted
  comma.way, comma.device = ("ppp0", "00000000"), "wlan0"         # the Wi-Fi came up for a moment, just then
  assert comma.look() is None and comma.uploader.known[0] == "none"
  comma.device, comma.net = None, "mobile"
  assert (comma.look() is not None) is (wanted == 2)
  comma.net, comma.way = "wifi", ("wlan0", "1")
  ways = iter([("wlan0", "1"), ("wlan0", "2")])                   # another Wi-Fi while it was asked
  monkeypatch.setattr(bookmark_upload.road_map, "route", lambda: next(ways))
  assert comma.look() is None and comma.uploader.known[0] == "none"


def test_two_bookmarks_close_together_send_each_minute_once(comma):
  comma.drive(12)
  comma.tap(6, sent=[f"{ROUTE}--{i}" for i in range(1, 8)], state="sent")
  comma.tap(8)
  assert comma.look() == [8, 9]
  comma.tap(6, offset=40.0)
  assert comma.look() == [6]          # the bookmarked minute goes again: its own note goes with it


def test_a_bookmark_without_its_log_is_forgotten(comma):
  comma.drive(2)
  comma.tap(1)
  comma.tap(1, route="00000100--gone000000")
  comma.look()
  assert [record["segment"] for record in bookmarks.read_all()] == [f"{ROUTE}--1"]


def test_nothing_is_forgotten_while_the_log_disk_is_not_there(comma):
  comma.drive(2)
  bookmark = comma.tap(1)
  comma.logs.rename(comma.logs.with_name("away"))
  assert comma.look() is None and state(bookmark)[0] == "waiting"
  comma.logs.mkdir()
  assert comma.look() is None and state(bookmark)[0] == "waiting"


@pytest.mark.parametrize("wanted", [0, 2])
def test_done_ones_are_cleared_away_after_the_drive(comma, wanted):
  comma.params["BookmarkUpload"] = wanted
  comma.drive(12, writing=True)
  done = [comma.tap(3, state="sent"), comma.tap(4, state="dismissed")]
  comma.look()
  assert [bookmarks.read(bookmark) is not None for bookmark in done] == [True, True]      # one more bookmark may come
  comma.drive(12)
  waiting = comma.tap(6, state="held")
  comma.look()
  assert len(bookmarks.read_all()) == 3                                                  # it still needs to know what went
  bookmark_upload.change(waiting, state="dismissed")
  comma.look()
  assert bookmarks.read_all() == []


# --- sending

class Sent:
  """upload_jobs with a server that takes what it is told to."""
  def __init__(self, monkeypatch):
    self.jobs, self.notes, self.fail, self.cancel = [], [], set(), False
    monkeypatch.setattr(upload_jobs, "on_arrived", [bookmark_upload.arrived])
    monkeypatch.setattr(upload_jobs, "on_ended", [bookmark_upload.ended])

    async def run(segments, job=None, *, include_all_files=False, reason_meta=None):
      self.jobs.append(job)
      self.notes.append(await reason_meta() if callable(reason_meta) else reason_meta)
      failed = False
      for segment in segments:
        if self.cancel:
          upload_jobs.cancel_job(job["id"])
          raise upload_jobs.UploadCanceled
        if int(segment.rsplit("--", 1)[1]) in self.fail:
          failed = True
        else:
          await upload_jobs.tell(upload_jobs.on_arrived, segment)
      return {"ok": not failed, "results": []}
    monkeypatch.setattr(upload_jobs, "run_upload_segments", run)


def note(job):
  """As the request that is sent now would carry it."""
  return asyncio.run(job["reason_meta"]())


async def send(comma):
  comma.uploader.known = ("none", None, -1e9)
  await comma.uploader.send(*comma.uploader.look())


def test_all_minutes_arrive_and_the_bookmark_is_sent(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  bookmark = comma.tap(9)
  asyncio.run(send(comma))
  assert state(bookmark) == ("sent", [4, 5, 6, 7, 8, 9, 10], 0)
  assert comma.look() is None and comma.offers() == [] and bookmarks.kept_segments() == set()
  job, = server.jobs
  assert job["concurrency"] == 1 and "북마크" in note(job)["reason"]


def test_a_broken_connection_costs_only_what_did_not_arrive(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  bookmark = comma.tap(9)
  server.fail = {7, 8, 9, 10}
  asyncio.run(send(comma))
  assert state(bookmark) == ("waiting", [4, 5, 6], 1)
  assert comma.look() is None                      # not at once again
  assert comma.offers() == [(bookmark, "failed", 4)]
  comma.uploader.next_try.clear()
  server.fail = set()
  asyncio.run(send(comma))
  assert state(bookmark) == ("sent", [4, 5, 6, 7, 8, 9, 10], 1) and len(server.jobs[1]["segments"]) == 4


def test_it_asks_after_failing_again_and_again(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  bookmark = comma.tap(9)
  server.fail = set(range(12))
  for _ in range(bookmark_upload.TRIES):
    comma.uploader.next_try.clear()
    asyncio.run(send(comma))
  comma.uploader.next_try.clear()
  assert state(bookmark)[0] == "held" and comma.look() is None and comma.offers() == [(bookmark, "failed", 7)]


def test_stopped_by_hand_it_does_not_start_by_itself_again(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  bookmark = comma.tap(9)
  server.cancel = True
  asyncio.run(send(comma))
  assert state(bookmark)[0] == "held" and comma.look() is None and comma.offers() == [(bookmark, "stopped", 7)]


@pytest.mark.parametrize(("wanted", "net", "stops"), [
  (1, "mobile", True), (1, "metered", True), (1, "none", True), (0, "wifi", True), (2, "mobile", False), (1, "wifi", False)])
def test_it_stops_when_the_car_leaves_the_wifi_and_goes_on_later(comma, monkeypatch, wanted, net, stops):
  Sent(monkeypatch)
  monkeypatch.setattr(bookmark_upload, "WAIT_S", 0.01)
  comma.params["BookmarkUpload"] = 1
  comma.drive(12)
  bookmark = comma.tap(9)

  async def slowly(segments, job=None, **_):
    for number, segment in enumerate(segments):
      if number == 3:
        comma.params["BookmarkUpload"], comma.net = wanted, net
        comma.uploader.known = ("none", None, -1e9)
      for _ in range(5 if number >= 3 else 1):
        await asyncio.sleep(0.01)
        upload_jobs.ensure_not_canceled(job)
      await upload_jobs.tell(upload_jobs.on_arrived, segment)
    return {"ok": True, "results": []}
  monkeypatch.setattr(upload_jobs, "run_upload_segments", slowly)
  asyncio.run(send(comma))
  if not stops:
    assert state(bookmark)[0] == "sent"
    return
  now, sent, tries = state(bookmark)
  assert now == "waiting" and 3 <= len(sent) < 7 and tries == 0 and comma.look() is None
  comma.params["BookmarkUpload"], comma.net = 1, "wifi"
  assert comma.look() == [i for i in range(4, 11) if i not in sent]


@pytest.mark.parametrize(("wanted", "goes"), [(0, False), (1, False), (2, True)])
def test_the_setting_changed_just_before_it_starts(comma, monkeypatch, wanted, goes):
  server = Sent(monkeypatch)
  comma.drive(12)
  comma.tap(9)
  comma.net, comma.way = "mobile", ("ppp0", "00000000")

  async def run():
    found = comma.uploader.look()
    comma.params["BookmarkUpload"] = wanted
    await comma.uploader.send(*found)
  asyncio.run(run())
  assert bool(server.jobs) is goes


@pytest.mark.parametrize(("wanted", "net", "begun"), [
  (0, "wifi", [4, 5, 6]), (1, "mobile", [4, 5, 6]), (1, "wifi", [4, 5, 6, 7, 8, 9, 10]), (2, "mobile", [4, 5, 6, 7, 8, 9, 10])])
def test_the_setting_changed_while_it_goes_out(comma, monkeypatch, wanted, net, begun):
  comma.drive(12)
  comma.tap(9)
  comma.net, comma.way = net, ("x0", "1")
  went = []

  async def folder(path, *_, **__):
    went.append(int(path.rsplit("--", 1)[1]))
    if went[-1] == 6:
      comma.params["BookmarkUpload"] = wanted
    return True
  real_upload(comma, monkeypatch, folder)
  asyncio.run(send(comma))
  assert went == begun


@pytest.mark.parametrize("stays", [True, False])
def test_the_last_notice_stays_on_the_wifi_too_and_the_upload_is_done(comma, monkeypatch, stays):
  comma.params["BookmarkUpload"] = 1
  comma.drive(12)
  bookmark = comma.tap(9)
  told = []

  async def folder(*_, **__):
    return True

  async def complete(*_):
    if not stays:
      comma.net, comma.way = "mobile", ("ppp0", "00000000")
    return {"ok": True}

  async def notify(*_):
    told.append(comma.net)
    return {"ok": True}
  real_upload(comma, monkeypatch, folder)
  monkeypatch.setattr(upload_jobs, "send_web_upload_complete", complete)
  monkeypatch.setattr(bookmark_upload.upload, "send_discord_webhook", notify)
  asyncio.run(send(comma))
  assert told == (["wifi"] if stays else []) and state(bookmark)[0] == "sent"
  job, = upload_jobs.jobs().values()
  assert job["status"] == "done" and job["progress"] == 100 and job["result"]["webComplete"] == {"ok": True} and not job["cancel_requested"]


@pytest.mark.parametrize("arrived", [6, 7])
@pytest.mark.parametrize(("how", "held"), [("p", True), ("pn", True), ("np", True), ("n", False)])      # a person, the network
def test_canceled_while_it_reports_what_is_left_waits_for_a_person(comma, monkeypatch, how, held, arrived):
  comma.params["BookmarkUpload"] = 1
  comma.drive(12)
  bookmark = comma.tap(9)
  stop = {"p": lambda job: upload_jobs.cancel_job(job["id"]), "n": upload_jobs.pause_job}

  async def folder(path, *_, **__):
    if arrived == 6 and path.endswith("--10"):
      raise RuntimeError("upload HTTP 500")
    return True

  async def complete(*_):
    for who in how:
      stop[who](upload_jobs.running_job())
    return {"ok": True}
  real_upload(comma, monkeypatch, folder)
  monkeypatch.setattr(upload_jobs, "send_web_upload_complete", complete)
  asyncio.run(send(comma))
  job, = upload_jobs.jobs().values()
  comma.uploader.next_try.clear()
  if arrived == 7:
    assert job["status"] == "done" and state(bookmark)[0] == "sent"
  else:
    assert job["status"] == "canceled" and state(bookmark) == ("held" if held else "waiting", [4, 5, 6, 7, 8, 9], 0)
    assert comma.offers() == ([(bookmark, "stopped", 1)] if held else []) and comma.look() == (None if held else [10])


def test_canceled_before_a_request_that_fails_waits_for_a_person_too(comma, monkeypatch):
  comma.drive(12)
  bookmark = comma.tap(9)

  async def session(*_):
    upload_jobs.cancel_job(upload_jobs.running_job()["id"])
    raise RuntimeError("upload session HTTP 500")
  real_upload(comma, monkeypatch, None)
  monkeypatch.setattr(upload_jobs, "create_web_upload_session", session)
  monkeypatch.setattr(bookmark_upload.upload, "upload_target_settings", lambda: ("https://upload.example", ""))
  asyncio.run(send(comma))
  comma.uploader.next_try.clear()
  assert state(bookmark)[0] == "held" and comma.look() is None


def test_the_wifi_goes_away_before_the_first_request(comma, monkeypatch):
  comma.params["BookmarkUpload"] = 1
  comma.drive(12)
  bookmark = comma.tap(9)
  asked = []

  async def session(*args):
    asked.append(args)
    return "x"
  real_upload(comma, monkeypatch, lambda *_, **__: asked.append("file"))
  monkeypatch.setattr(upload_jobs, "create_web_upload_session", session)
  monkeypatch.setattr(bookmark_upload.upload, "upload_target_settings", lambda: ("https://upload.example", ""))

  def metadata(params):
    comma.net, comma.way = "mobile", ("ppp0", "00000000")
    return {"carName": "CAR", "dongleId": "0"}
  monkeypatch.setattr(bookmark_upload.upload, "upload_metadata", metadata)
  asyncio.run(send(comma))
  assert asked == [] and state(bookmark) == ("waiting", [], 0)


@pytest.mark.parametrize("answers", [[False, True], [False, False]])
def test_the_report_of_the_upload_is_sent_once_more(comma, monkeypatch, answers):
  comma.drive(12)
  bookmark = comma.tap(9)

  async def folder(*_, **__):
    return True
  real_upload(comma, monkeypatch, folder)
  given = iter(answers)

  async def complete(url, token, payload):
    return {"ok": next(given)}
  monkeypatch.setattr(upload_jobs, "send_web_upload_complete", complete)
  monkeypatch.setattr(upload_jobs, "COMPLETE_AGAIN_S", 0.0)
  asyncio.run(send(comma))
  assert list(given) == [] and state(bookmark)[0] == "sent"


def real_upload(comma, monkeypatch, folder):
  async def fine(*args, **kwargs):
    return {"ok": True}
  for name, value in (("HAS_PARAMS", False), ("DASHCAM_ROOT", str(comma.logs)), ("upload_folder_to_web", folder), ("send_web_upload_complete", fine),
                      ("on_arrived", [bookmark_upload.arrived]), ("on_ended", [bookmark_upload.ended])):
    monkeypatch.setattr(upload_jobs, name, value, raising=False)
  for name, value in (("upload_target_settings", lambda: ("https://upload.example", "x")), ("discord_webhook_url", lambda *a, **k: ""),
                      ("send_discord_webhook", fine), ("upload_metadata", lambda params: {"carName": "CAR", "dongleId": "0"})):
    monkeypatch.setattr(bookmark_upload.upload, name, value)


@pytest.mark.parametrize("during", [False, True])
@pytest.mark.parametrize("after", ["mobile", "none"])
def test_no_minute_begins_once_the_wifi_is_gone(comma, monkeypatch, after, during):
  comma.params["BookmarkUpload"] = 1
  comma.drive(12)
  bookmark = comma.tap(9)
  begun = []

  async def folder(path, device, remote, url, token, should_cancel, **_):
    begun.append(int(path.rsplit("--", 1)[1]))
    if begun[-1] == 6:
      comma.net, comma.way = after, ("wwan0", "2")
      if during and should_cancel():      # as upload_folder_to_web does before every megabyte and every new try
        raise RuntimeError("upload canceled")
    return True
  real_upload(comma, monkeypatch, folder)
  asyncio.run(send(comma))
  assert begun == [4, 5, 6]
  assert state(bookmark) == ("waiting", [4, 5] if during else [4, 5, 6], 0) and comma.look() is None
  comma.net, comma.way = "wifi", ("wlan0", "1")
  assert comma.look() == ([6, 7, 8, 9, 10] if during else [7, 8, 9, 10])


def test_every_minute_that_reaches_the_server_is_noted_by_the_real_upload(comma, monkeypatch):
  comma.drive(12)
  bookmark = comma.tap(9)
  busy = most = 0

  async def folder(*args, **kwargs):
    nonlocal busy, most
    busy += 1
    most = max(most, busy)
    await asyncio.sleep(0.01)
    busy -= 1
    if comma.net == "none" and args[0].endswith(("--9", "--10")):
      raise OSError("no route")
    return True

  real_upload(comma, monkeypatch, folder)

  async def twice():
    comma.uploader.known = ("none", None, -1e9)
    found = comma.uploader.look()
    comma.net = "none"
    await comma.uploader.send(*found)
  asyncio.run(twice())
  assert state(bookmark) == ("waiting", [4, 5, 6, 7, 8], 1) and most == 1
  comma.net = "wifi"
  comma.uploader.next_try.clear()
  asyncio.run(send(comma))
  assert state(bookmark)[0] == "sent"


@pytest.mark.parametrize("job", [True, False])
def test_sent_with_the_whole_drive_counts_too(comma, job):
  comma.params["BookmarkUpload"] = 0
  comma.drive(12)
  bookmark = comma.tap(9)
  for index in range(12):
    bookmark_upload.arrived(f"{ROUTE}--{index}")
  assert comma.offers() == []
  bookmark_upload.ended({"status": "done", "segments": [f"{ROUTE}--{i}" for i in range(12)]}) if job else comma.look()     # without a job: the next time round
  assert (bookmarks.read(bookmark) or {"state": "sent"})["state"] == "sent" and bookmarks.kept_segments() == set()


def test_a_full_disk_does_not_send_it_again_and_again(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  comma.tap(9)
  write = bookmarks.write

  def full(*_, **__):
    raise OSError("no space left")
  monkeypatch.setattr(bookmarks, "write", full)
  asyncio.run(send(comma))
  assert comma.look() is None and comma.offers() == [] and len(server.jobs) == 1
  monkeypatch.setattr(bookmarks, "write", write)
  assert comma.look() is None


def test_not_wanted_on_a_full_disk_is_said_and_written_later(comma, monkeypatch):
  comma.params["BookmarkUpload"], comma.net = 1, "mobile"
  comma.drive(12, writing=True)
  bookmark = comma.tap(9)
  monkeypatch.setattr(bookmark_upload, "OFF_WAIT_S", 0.01)
  monkeypatch.setattr(bookmark_upload, "WAIT_S", 0.01)
  write = bookmarks.write

  def full(*_, **__):
    raise OSError("no space left")
  monkeypatch.setattr(bookmarks, "write", full)
  (status, answer), (_, asked) = call(comma, monkeypatch, ("POST", "/dismiss", {"id": bookmark}), ("GET", "", None))
  assert status == 507 and answer["error_code"] == "BOOKMARK_NOT_SAVED"
  assert [(offer["id"], offer["why"]) for offer in asked["bookmarks"]] == [(bookmark, "unsaved")]
  comma.net = "wifi"
  assert comma.look() is None and state(bookmark)[0] == "waiting"      # holds, though it is not on the disk
  with monkeypatch.context() as other:                                  # also while the same minutes go out another way
    other.setattr(upload_jobs, "running_job", lambda: {"segments": [f"{ROUTE}--{i}" for i in range(12)]})
    assert comma.offers() == [(bookmark, "unsaved", 7)]
  assert comma.offers() == [(bookmark, "unsaved", 7)] and call(comma, monkeypatch, ("POST", "/send", {"id": bookmark}))[0][0] == 404
  assert call(comma, monkeypatch, ("POST", "/dismiss", {"id": bookmark}))[0][0] == 507     # once more, as long as it takes

  async def later():
    loop = asyncio.create_task(comma.uploader.run())
    await asyncio.sleep(0.1)
    assert state(bookmark)[0] == "waiting"
    monkeypatch.setattr(bookmarks, "write", write)                     # still driving
    for _ in range(200):
      if state(bookmark)[0] == "dismissed":
        break
      await asyncio.sleep(0.01)
    loop.cancel()
    await asyncio.gather(loop, return_exceptions=True)
  asyncio.run(later())
  assert state(bookmark)[0] == "dismissed" and not bookmark_upload._unwritten and comma.offers() == []


def test_not_wanted_whose_folder_cannot_be_synced_is_not_saved(comma, monkeypatch):
  comma.drive(12)
  bookmark = comma.tap(9)
  with monkeypatch.context() as broken:
    no_folder_sync(broken)
    assert call(comma, monkeypatch, ("POST", "/dismiss", {"id": bookmark}))[0][0] == 507      # a power cut may bring the old one back
    assert bookmark in bookmark_upload._unwritten and comma.offers() == [(bookmark, "unsaved", 7)]
    bookmark_upload.write_again()
    assert comma.look() is None and comma.offers() == [(bookmark, "unsaved", 7)] and (comma.dir / f"{bookmark}.json").exists()
  bookmark_upload.write_again()
  assert not bookmark_upload._unwritten and state(bookmark)[0] == "dismissed" and comma.offers() == []


def test_the_same_written_again_in_vain_is_not_a_change(comma, monkeypatch):
  comma.drive(12)
  comma.tap(9)
  route = "00000400--0000000000"
  comma.drive(12, route=route)
  refused = comma.tap(3, route=route)
  no_folder_sync(monkeypatch)
  assert bookmark_upload.put_away(refused) is False
  looks = []

  def look():
    looks.append(1)
    if len(looks) < 5:
      bookmark_upload.write_again()
    return bookmark_upload.choose(f"{ROUTE}--9-200-a1")
  assert len(asyncio.run(bookmark_upload.latest(look)).segments) == 7
  assert len(looks) == 1 and refused in bookmark_upload._unwritten


def test_not_wanted_written_at_last_reaches_who_read_the_old_file(comma, monkeypatch):
  comma.drive(12)
  bookmark = comma.tap(9)
  with monkeypatch.context() as full:
    full.setattr(bookmarks, "write", lambda *_, **__: (_ for _ in ()).throw(OSError("no space left")))
    assert bookmark_upload.put_away(bookmark) is False
  read, again = bookmarks.read, []

  def slow(name):
    record = read(name)
    if not again:
      again.append(1)
      assert bookmark_upload.put_away(bookmark) is True
    return record
  monkeypatch.setattr(bookmarks, "read", slow)
  assert asyncio.run(bookmark_upload.latest(bookmark_upload.find, bookmark)) is None and again


def test_not_wanted_pressed_again_when_there_is_room(comma, monkeypatch):
  comma.drive(12, writing=True)
  bookmark = comma.tap(9)
  with monkeypatch.context() as full:
    full.setattr(bookmarks, "write", lambda *_, **__: (_ for _ in ()).throw(OSError("no space left")))
    assert call(comma, monkeypatch, ("POST", "/dismiss", {"id": bookmark}))[0][0] == 507
  assert call(comma, monkeypatch, *(("POST", "/dismiss", {"id": bookmark}),) * 2)[0][0] == 200
  bookmark_upload._unwritten.clear()                                    # a restart
  assert state(bookmark)[0] == "dismissed" and comma.look() is None and comma.offers() == []


def test_a_full_disk_does_not_forget_how_often_it_failed(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  comma.tap(9)
  server.fail = set(range(12))
  monkeypatch.setattr(bookmarks, "write", lambda *_, **__: (_ for _ in ()).throw(OSError("no space left")))
  for _ in range(bookmark_upload.TRIES):
    comma.uploader.next_try.clear()
    asyncio.run(send(comma))
  comma.uploader.next_try.clear()
  assert comma.look() is None and [why for _, why, _ in comma.offers()] == ["failed"]


def test_another_bookmark_in_the_same_minutes_is_named_in_the_note(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  first, second = comma.tap(9, offset=20.0), comma.tap(9, offset=43.2)
  comma.tap(2)
  comma.uploader.next_try[f"{ROUTE}--2-200-a1"] = 1e12
  asyncio.run(send(comma))
  meta = server.notes[0]
  assert meta["reasonOffset"].startswith("20") and meta["reason"].endswith("(같이 북마크한 순간: 9번 43초)")
  assert state(first)[0] == state(second)[0] == "sent"


def test_the_rest_goes_with_the_moment_too(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  comma.tap(9, sent=[f"{ROUTE}--{i}" for i in range(4, 10)])
  asyncio.run(send(comma))
  job, = server.jobs
  assert job["segments"] == [f"{ROUTE}--10"] and server.notes[0]["reasonSegment"] == f"{ROUTE}--9" and server.notes[0]["reasonOffset"] == "20"


@pytest.mark.parametrize("video", ["gone", "empty", "there"])
def test_a_minute_without_video_goes_and_says_so(comma, monkeypatch, video):
  server = Sent(monkeypatch)
  comma.drive(12)
  bookmark = comma.tap(9)
  if video != "there":
    (comma.logs / f"{ROUTE}--9" / "qcamera.ts").unlink()
  if video == "empty":
    (comma.logs / f"{ROUTE}--9" / "qcamera.ts").touch()
    os.utime(comma.logs / f"{ROUTE}--9" / "qcamera.ts", (time.time() - 100.0,) * 2)
  asyncio.run(send(comma))
  assert ("영상 없음" in server.notes[0]["reason"]) is (video != "there") and state(bookmark)[0] == "sent"


def test_put_away_between_looking_and_sending(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  bookmark = comma.tap(9)
  found = comma.uploader.look()
  assert bookmark_upload.put_away(bookmark)
  asyncio.run(comma.uploader.send(*found))
  assert server.jobs == []


def test_another_one_put_away_just_before_it_starts_is_not_named(comma, monkeypatch):
  server = Sent(monkeypatch)
  comma.drive(12)
  comma.tap(9, offset=20.0)
  refused = comma.tap(9, offset=43.2)
  asked = threading.Event()
  goes_on = threading.Event()

  def connection():
    asked.set()
    assert goes_on.wait(5)
    return comma.way[0], comma.net
  monkeypatch.setattr(bookmark_upload.road_map, "connection", connection)

  async def run():
    look = asyncio.create_task(asyncio.to_thread(comma.uploader.look))
    await asyncio.to_thread(asked.wait, 5)
    assert bookmark_upload.put_away(refused)
    goes_on.set()
    await comma.uploader.send(*await look)
  asyncio.run(run())
  job, = server.jobs
  assert "43" not in server.notes[0]["reason"] and len(job["segments"]) == 7      # the minutes are the other one's too


@pytest.mark.parametrize("when", ["starting", "session", "folder", "complete", "never"])
def test_another_one_put_away_while_it_goes_out_is_not_named_any_more(comma, monkeypatch, when):
  comma.drive(12)
  bookmark, refused = comma.tap(9, offset=20.0), comma.tap(9, offset=43.2)
  told = []

  def put_away(now):
    if now == when:
      assert asyncio.run(dismiss(refused))[0] == 200

  async def folder(path, *_, **__):
    if path.endswith("--10"):
      await asyncio.to_thread(put_away, "folder")
    return True

  async def session(url, meta, purpose):
    told.append(meta["reason"])
    await asyncio.to_thread(put_away, "session")
    return "x"

  async def complete(url, token, payload):
    told.append(payload["meta"]["reason"])
    await asyncio.to_thread(put_away, "complete")
    return {"ok": len(told) == 3}
  real_upload(comma, monkeypatch, folder)
  monkeypatch.setattr(upload_jobs, "COMPLETE_AGAIN_S", 0.0)
  monkeypatch.setattr(upload_jobs, "reason_supported", lambda url: True)
  monkeypatch.setattr(upload_jobs, "create_web_upload_session", session)
  monkeypatch.setattr(upload_jobs, "send_web_upload_complete", complete)
  monkeypatch.setattr(bookmark_upload.upload, "upload_target_settings", lambda: ("https://upload.example", ""))

  def metadata(params):      # asks git: the job is there, nothing has been sent
    put_away("starting")
    return {"carName": "CAR", "dongleId": "0"}
  monkeypatch.setattr(bookmark_upload.upload, "upload_metadata", metadata)
  asyncio.run(send(comma))
  named = ["43초" in reason for reason in told]
  assert named == {"starting": [False] * 3, "session": [True, False, False], "folder": [True, False, False], "complete": [True, True, False],
                   "never": [True] * 3}[when]
  assert all("북마크한 순간" in reason for reason in told) and state(bookmark)[0] == "sent"


def test_a_minute_sent_while_driving_is_not_yet_the_whole(comma):
  comma.drive(10, writing=True)
  comma.finish(f"{ROUTE}--9")
  bookmark = comma.tap(9)
  for index in range(4, 10):
    bookmark_upload.arrived(f"{ROUTE}--{index}")
  bookmark_upload.ended({"status": "done", "segments": [f"{ROUTE}--{i}" for i in range(4, 10)]})
  assert state(bookmark)[0] == "waiting"


def test_minutes_arriving_together_are_all_noted(comma):
  comma.drive(12)
  bookmark = comma.tap(9)

  async def together():
    await asyncio.gather(*(asyncio.to_thread(bookmark_upload.arrived, f"{ROUTE}--{i}") for i in range(4, 11)))
  asyncio.run(together())
  assert sorted(state(bookmark)[1]) == [4, 5, 6, 7, 8, 9, 10]


def test_the_loop_waits_for_an_upload_that_is_running(comma, monkeypatch):
  server = Sent(monkeypatch)
  monkeypatch.setattr(bookmark_upload, "WAIT_S", 0.01)
  comma.drive(12)
  bookmark = comma.tap(9)

  async def run():
    other = upload_jobs.create_job([f"{ROUTE}--0"])
    loop = asyncio.create_task(comma.uploader.run())
    await asyncio.sleep(0.1)
    assert server.jobs == []
    other["status"] = "done"
    for _ in range(200):
      if state(bookmark)[0] == "sent":
        break
      await asyncio.sleep(0.01)
    loop.cancel()
    await asyncio.gather(loop, return_exceptions=True)
  asyncio.run(run())
  assert state(bookmark)[0] == "sent"


def test_the_loop_goes_on_after_the_setting_could_not_be_read(comma, monkeypatch):
  Sent(monkeypatch)
  monkeypatch.setattr(bookmark_upload, "WAIT_S", 0.01)
  monkeypatch.setattr(bookmark_upload, "OFF_WAIT_S", 0.01)
  comma.drive(12)
  bookmark = comma.tap(9)
  asked = []

  def unreadable(name, default=None):
    asked.append(name)
    raise RuntimeError("Params: no such file")

  async def run():
    with monkeypatch.context() as boot:
      boot.setattr(bookmark_upload, "get_param_value", unreadable)
      loop = asyncio.create_task(comma.uploader.run())
      await asyncio.sleep(0.1)
      assert len(asked) > 2 and not loop.done() and state(bookmark) == ("waiting", [], 0)
    for _ in range(200):
      if state(bookmark)[0] == "sent":
        break
      await asyncio.sleep(0.01)
    loop.cancel()
    await asyncio.gather(loop, return_exceptions=True)
  asyncio.run(run())
  assert state(bookmark)[0] == "sent"


def test_the_setting_that_cannot_be_read_sends_nothing(comma, monkeypatch):
  def unreadable(name, default=None):
    if name == "BookmarkUpload":
      raise RuntimeError("Params: no such file")
    return comma.params.get(name, default)
  monkeypatch.setattr(bookmark_upload, "get_param_value", unreadable)
  comma.drive(12)
  bookmark = comma.tap(9)
  assert comma.look() is None and comma.offers() == [(bookmark, "off", 7)]


# --- what the logs page asks

@pytest.mark.parametrize(("wanted", "net", "why"), [
  (0, "wifi", "off"), (1, "mobile", "wifi"), (1, "none", "offline"), (2, "none", "offline"), (2, "mobile", None)])
def test_the_page_asks_only_about_what_does_not_go_by_itself(comma, wanted, net, why):
  comma.drive(12)
  bookmark = comma.tap(9)
  comma.params["BookmarkUpload"], comma.net = wanted, net
  assert comma.offers() == ([(bookmark, why, 7)] if why else [])


def test_the_page_does_not_ask_before_the_minute_after_is_there(comma, monkeypatch):
  comma.params["BookmarkUpload"] = 0
  comma.drive(10, writing=True)
  bookmark = comma.tap(9)
  assert comma.offers() == []
  (status, answer), = call(comma, monkeypatch, ("POST", "/send", {"id": bookmark}))
  assert status == 409 and answer["error"] == "still recording" and upload_jobs.running_job() is None


def test_the_page_does_not_ask_about_what_goes_out_with_the_whole_drive(comma):
  comma.params["BookmarkUpload"] = 0
  comma.drive(12)
  bookmark = comma.tap(9)
  part = upload_jobs.create_job([f"{ROUTE}--{i}" for i in range(6)])
  assert comma.offers() == [(bookmark, "off", 7)]
  part["status"] = "done"
  upload_jobs.create_job([f"{ROUTE}--{i}" for i in range(12)])
  assert comma.offers() == []


def test_not_wanted_while_it_goes_out_stops_it(comma, monkeypatch):
  comma.params["BookmarkUpload"] = 0
  comma.drive(12)
  bookmark = comma.tap(9)

  async def forever(segments, job=None, **_):
    while True:
      upload_jobs.ensure_not_canceled(job)
      await asyncio.sleep(0.01)
  monkeypatch.setattr(upload_jobs, "run_upload_segments", forever)
  monkeypatch.setattr(upload_jobs, "on_ended", [bookmark_upload.ended])

  async def run():
    app = web.Application()
    app.router.add_post("/dismiss", bookmark_upload.api_bookmark_dismiss)
    async with TestClient(TestServer(app)) as client:
      job, task = bookmark_upload.start(bookmark_upload.choose(bookmark))
      other = upload_jobs.create_job([f"{ROUTE}--9"])      # however it came to a second one
      other["bookmark"] = bookmark
      theirs = upload_jobs.create_job([f"{ROUTE}--9"])
      tasks = [task, upload_jobs.start_job(other)]
      assert (await client.post("/dismiss", json={"id": bookmark})).status == 200
      await asyncio.wait_for(asyncio.gather(*tasks), 5)
      return job["status"], other["status"], theirs["cancel_requested"]
  assert asyncio.run(run()) == ("canceled", "canceled", False) and state(bookmark)[0] == "dismissed"


@pytest.mark.parametrize("then", ["dismiss", "arrive"])
def test_two_that_want_to_send_it_at_once_make_one_upload(comma, monkeypatch, then):
  comma.drive(12)
  bookmark = comma.tap(9)
  jobs, went = [], []
  meet, ready = threading.Barrier(2, timeout=5), bookmark_upload.ready

  def together(*args):
    out = ready(*args)
    if then == "dismiss" or not went:
      meet.wait()
    return out
  gate = asyncio.Event()

  async def run_segments(segments, job=None, **_):
    jobs.append(job)
    await gate.wait()
    for segment in segments:
      upload_jobs.ensure_not_canceled(job)
      went.append(segment)
      await upload_jobs.tell(upload_jobs.on_arrived, segment)
    return {"ok": True, "results": []}
  monkeypatch.setattr(upload_jobs, "run_upload_segments", run_segments)
  monkeypatch.setattr(upload_jobs, "on_arrived", [bookmark_upload.arrived])
  monkeypatch.setattr(upload_jobs, "on_ended", [bookmark_upload.ended])

  async def run():
    app = web.Application()
    app.router.add_post("/send", bookmark_upload.api_bookmark_send)
    app.router.add_post("/dismiss", bookmark_upload.api_bookmark_dismiss)
    async with TestClient(TestServer(app)) as client:
      with monkeypatch.context() as both:
        both.setattr(bookmark_upload, "ready", together)
        answers = await asyncio.gather(*(client.post("/send", json={"id": bookmark}) for _ in range(2)))
      assert sorted(answer.status for answer in answers) == [200, 409]
      assert len({(await answer.json())["job_id"] for answer in answers}) == 1
      if then == "dismiss":
        assert (await client.post("/dismiss", json={"id": bookmark})).status == 200
      gate.set()
      job, = jobs
      for _ in range(500):
        if job["status"] != "running":
          break
        await asyncio.sleep(0.01)
      await asyncio.sleep(0.05)
  asyncio.run(run())
  assert len(went) == (0 if then == "dismiss" else 7) and (bookmarks.read(bookmark) or {"state": "sent"})["state"] == \
    ("dismissed" if then == "dismiss" else "sent")


@pytest.mark.parametrize("by", ["button", "comma"])
def test_no_file_of_the_bookmarks_is_read_on_the_event_loop(comma, monkeypatch, by):
  Sent(monkeypatch)
  comma.drive(12)
  for offset in range(5, 55, 5):
    comma.tap(9, offset=float(offset))
  bookmark = comma.tap(9, offset=2.0)
  found, threads = comma.uploader.look(), []
  for module, name in ((bookmarks, "read"), (bookmarks, "names"), (os, "scandir"), (os, "lstat")):
    real = getattr(module, name)
    monkeypatch.setattr(module, name, lambda *args, real=real, name=name: threads.append((name, threading.get_ident())) or real(*args))

  async def run():
    app = web.Application()
    app.router.add_post("/send", bookmark_upload.api_bookmark_send)
    async with TestClient(TestServer(app)) as client:
      threads.clear()
      if by == "comma":
        await comma.uploader.send(*found)
      else:
        assert (await client.post("/send", json={"id": bookmark})).status == 200
        while upload_jobs.running_job() is not None:      # noqa: ASYNC110
          await asyncio.sleep(0.01)
      return threading.get_ident()
  loop = asyncio.run(run())
  assert {name for name, _ in threads} >= {"read", "names", "scandir"} and loop not in {thread for _, thread in threads}


@pytest.mark.parametrize("by", ["button", "comma"])
def test_refused_while_its_files_are_read_does_not_start(comma, monkeypatch, by):
  server = Sent(monkeypatch)
  comma.drive(12)
  bookmark = comma.tap(9)
  found, choose = comma.uploader.look(), bookmark_upload.choose

  def slowly(*args):
    out = choose(*args)
    bookmark_upload.put_away(bookmark)      # after the last file was read
    return out
  monkeypatch.setattr(bookmark_upload, "choose", slowly)
  if by == "comma":
    asyncio.run(comma.uploader.send(*found))
  else:
    assert call(comma, monkeypatch, ("POST", "/send", {"id": bookmark}))[0][0] == 404
  assert server.jobs == [] and state(bookmark)[0] == "dismissed"


def test_the_button_and_the_comma_itself_at_once_make_one_upload(comma, monkeypatch):
  comma.drive(12)
  bookmark = comma.tap(9)
  jobs = []

  async def forever(segments, job=None, **_):
    jobs.append(job)
    while True:
      upload_jobs.ensure_not_canceled(job)
      await asyncio.sleep(0.01)
  monkeypatch.setattr(upload_jobs, "run_upload_segments", forever)

  async def run():
    found = comma.uploader.look()                        # chosen by the comma, not started yet
    job, task = bookmark_upload.start(bookmark_upload.choose(bookmark))
    await asyncio.wait_for(comma.uploader.send(*found), 5)
    assert jobs == [job] or not jobs
    upload_jobs.cancel_job(job["id"])
    await asyncio.wait_for(task, 5)
  asyncio.run(run())
  assert len(jobs) == 1


@pytest.mark.parametrize(("net", "mobile"), [("mobile", True), ("metered", False), ("wifi", False), ("none", False)])
def test_the_page_knows_whether_the_button_uses_mobile_data(comma, net, mobile):
  comma.params["BookmarkUpload"], comma.net = 0, net
  comma.drive(12)
  comma.tap(9)
  offer, = bookmark_upload.offers(comma.uploader)["bookmarks"]
  assert offer["mobile"] is mobile


def test_the_newest_comes_first_with_its_size(comma):
  comma.params["BookmarkUpload"] = 0
  comma.drive(30)
  first, second = comma.tap(9), comma.tap(25)
  answer = bookmark_upload.offers(comma.uploader)["bookmarks"]
  assert [offer["id"] for offer in answer] == [second, first]
  assert answer[0]["bytes"] == 7 * 2000 and answer[0]["segments"] == [f"{ROUTE}--{i}" for i in range(20, 27)]


async def dismiss(bookmark):
  app = web.Application()
  app.router.add_post("/dismiss", bookmark_upload.api_bookmark_dismiss)
  async with TestClient(TestServer(app)) as client, client.post("/dismiss", json={"id": bookmark}) as answer:
    return answer.status, await answer.json()


def call(comma, monkeypatch, *requests):
  async def run():
    app = web.Application()
    app.router.add_get("/api/dashcam/bookmarks", bookmark_upload.api_bookmarks)
    app.router.add_post("/api/dashcam/bookmarks/send", bookmark_upload.api_bookmark_send)
    app.router.add_post("/api/dashcam/bookmarks/dismiss", bookmark_upload.api_bookmark_dismiss)
    monkeypatch.setattr(bookmark_upload, "UPLOADER", comma.uploader)
    out = []
    async with TestClient(TestServer(app)) as client:
      for method, path, body in requests:
        async with client.request(method, "/api/dashcam/bookmarks" + path, json=body) as answer:
          out.append((answer.status, await answer.json()))
        job = upload_jobs.running_job()
        for _ in range(100 if job and job["log"] != "stay" else 0):
          if job["status"] != "running":
            break
          await asyncio.sleep(0.01)
    return out
  return asyncio.run(run())


def test_the_button_sends_it_whatever_the_setting(comma, monkeypatch):
  Sent(monkeypatch)
  comma.params["BookmarkUpload"] = 0
  comma.drive(12)
  bookmark = comma.tap(9)
  asked, sent, after = call(comma, monkeypatch, ("GET", "", None), ("POST", "/send", {"id": bookmark}), ("GET", "", None))
  assert [offer["id"] for offer in asked[1]["bookmarks"]] == [bookmark]
  assert sent[0] == 200 and sent[1]["job_id"] and len(sent[1]["segments"]) == 7
  assert after[1]["bookmarks"] == [] and state(bookmark)[0] == "sent"


def test_the_button_joins_the_upload_that_runs(comma, monkeypatch):
  comma.drive(12)
  bookmark = comma.tap(9)
  job = upload_jobs.create_job([f"{ROUTE}--0"])
  job["log"] = "stay"
  (status, answer), = call(comma, monkeypatch, ("POST", "/send", {"id": bookmark}))
  assert status == 409 and answer["job_id"] == job["id"]


def test_not_wanted_it_is_not_asked_about_again(comma, monkeypatch):
  comma.params["BookmarkUpload"] = 0
  comma.drive(12)
  bookmark = comma.tap(9)
  first, second, asked = call(comma, monkeypatch, *(("POST", "/dismiss", {"id": bookmark}),) * 2, ("GET", "", None))
  assert first[0] == 200 and second[0] == 404 and asked[1]["bookmarks"] == [] and bookmarks.kept_segments() == set()


@pytest.mark.parametrize("body", [None, [], {}, {"id": 5}, {"id": "../x"}, {"id": "nothing"}])
def test_an_unknown_bookmark_is_refused(comma, monkeypatch, body):
  assert [status for status, _ in call(comma, monkeypatch, ("POST", "/send", body), ("POST", "/dismiss", body))] == [404, 404]
