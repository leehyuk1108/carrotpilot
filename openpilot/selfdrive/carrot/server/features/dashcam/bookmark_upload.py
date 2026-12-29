"""The minutes around the moments the driver bookmarked with three taps (selfdrive/carrot/bookmarks.py): sent by themselves
when the driver chose so (BookmarkUpload), else offered on the logs page.

One bookmark is five minutes before to one after, qcamera and rlog, about 80 MB. What arrived is written into its file, so a
connection that breaks or a comma that is switched off costs a minute of it, not all."""
from __future__ import annotations

import asyncio
from collections.abc import Callable
import logging
import os
import threading
import time
from typing import Any, NamedTuple

from aiohttp import web

from openpilot.selfdrive.carrot import bookmarks

from ...config import DASHCAM_ROOT
from ...services import road_map
from ...services.params import get_param_value
from . import upload, upload_jobs
from .catalog import QCAMERA_UPLOAD_NAMES, RLOG_SOURCE_NAMES, route_creation_key, segment_file_summary
from .paths import route_name, segment_dir, segment_index

LOG = logging.getLogger(__name__)

OPEN = (bookmarks.WAITING, bookmarks.HELD)
OFF, WIFI, ALWAYS = 0, 1, 2
WAIT_S = 5.0
OFF_WAIT_S = 30.0       # when nothing goes by itself
SETTLE_S = 15.0         # after the last file of a drive that has ended: loggerd closes it
NETWORK_S = 60.0        # the kind of network is asked again after this, or when the way to the Internet changes
RETRY_S = (30.0, 60.0, 300.0, 900.0, 1800.0)
TRIES = len(RETRY_S) + 1
_lock = threading.Lock()     # what is in a file is read and written back under it
_unwritten: dict[str, dict] = {}     # what a full disk did not take: true all the same, or it would be sent again and again
_changes = 0     # of what the bookmarks say, by save()


def mode() -> int:
  """Only what the menu offers. Anything else, or a setting that cannot be read now, must not send by itself."""
  try:
    value = int(get_param_value("BookmarkUpload", 0) or 0)
  except Exception:
    return OFF
  return value if value in (WIFI, ALWAYS) else OFF


def merged(bookmark: str) -> dict | None:
  record = bookmarks.read(bookmark)
  return record and {**record, **_unwritten.get(bookmark, {})}


def find(bookmark: str) -> dict | None:
  """One that is neither sent nor put away."""
  record = merged(bookmark)
  return record if record and record["state"] in OPEN else None


def every(found: list[tuple]) -> list[dict]:
  return [{**record, **_unwritten.get(record["id"], {})} for record in bookmarks.read_all(found=found)]


def of_drive(route: str) -> list[dict]:
  return every([item for item in bookmarks.names() if item[0] == route])


def save(record: dict) -> bool:
  """With _lock held. Whether it is on the disk."""
  global _changes
  changed = record != merged(record["id"])      # not when it is only written again
  try:
    bookmarks.write(record)
    if _unwritten.pop(record["id"], None):
      changed = True      # who read the old file a moment ago no longer finds here what it lacks
    return True
  except OSError as e:
    if record["id"] not in _unwritten:
      LOG.warning("bookmark %s could not be written: %s", record["id"], e)
    _unwritten[record["id"]] = {key: record[key] for key in ("state", "tries", "sent")}
    return False
  finally:
    _changes += changed


async def latest(read: Callable, *args: Any) -> Any:
  """What it reads off the event loop, read again when a bookmark was changed meanwhile. For what the loop does next without
  waiting it is as good as the files: it knows every "Don't send" that was answered."""
  while True:
    before = _changes
    out = await asyncio.to_thread(read, *args)
    if before == _changes:
      return out


def write_again() -> None:
  """The disk may have room again. After a restart only what is on it counts."""
  with _lock:
    for bookmark, values in list(_unwritten.items()):
      if (record := bookmarks.read(bookmark)) is not None:
        save({**record, **values})


def change(bookmark: str, **values: Any) -> bool | None:
  """Whether it is on the disk. None: it was sent or put away before."""
  with _lock:
    record = find(bookmark)
    return None if record is None else save({**record, **values})


def refused(record: dict) -> bool:
  """"Don't send" that is not on the disk: it holds until the next start only."""
  return record["state"] == bookmarks.DISMISSED and record["id"] in _unwritten


def put_away(bookmark: str) -> bool | None:
  """"Don't send", also once more when it could not be written. The answer is that of change()."""
  with _lock:
    record = merged(bookmark)
    if record is None or record["state"] not in OPEN and not refused(record):
      return None
    return save({**record, "state": bookmarks.DISMISSED})


def recording(route: str) -> bool:
  return bool(get_param_value("IsOnroad", False)) and str(get_param_value("CurrentRoute", "") or "") == route


class Logs:
  """The minutes on the comma now, each looked into once. OSError: they, or that one, cannot be read, or it is there but was not
  in the list. That says nothing about a bookmark: it stays as it is until the next look."""
  def __init__(self):
    self.names = {name for name in os.listdir(DASHCAM_ROOT) if bookmarks.SEGMENT.match(name)}
    if not self.names:
      raise FileNotFoundError("the disk with the logs is not there yet")
    self._files: dict[str, dict[str, os.stat_result]] = {}

  def files(self, segment: str) -> dict[str, os.stat_result]:
    if segment not in self._files:
      if segment not in self.names:
        self.gone(segment)
        self._files[segment] = {}
      else:
        with os.scandir(os.path.join(DASHCAM_ROOT, segment)) as entries:
          self._files[segment] = {entry.name: entry.stat() for entry in entries}
    return self._files[segment]

  def gone(self, segment: str) -> None:
    """Not only missing from the list, or OSError."""
    try:
      os.lstat(os.path.join(DASHCAM_ROOT, segment))
    except FileNotFoundError:
      return
    raise OSError(f"{segment} was not in the list")

  def has(self, segment: str, names: tuple[str, ...]) -> bool:
    files = self.files(segment)
    return any(name in files and files[name].st_size > 0 for name in names)

  def locked(self, segment: str) -> bool:
    """loggerd has not closed it: it still writes, or the power was cut in this boot (system/loggerd/boot_cleanup.py)."""
    return any(name.endswith(".lock") for name in self.files(segment))

  def lost(self, segment: str) -> bool:
    """A power cut left nothing in its log: loggerd writes to it as soon as it opens it."""
    files = self.files(segment)
    logs = [files[name] for name in RLOG_SOURCE_NAMES if name in files]
    return bool(logs) and not any(log.st_size for log in logs)

  def complete(self, segment: str) -> bool:
    return not self.locked(segment) and self.has(segment, RLOG_SOURCE_NAMES)


def ready(record: dict, logs: Logs) -> bool:
  """The minute after it is in the log, or the drive ended before that. One that is still locked is waited for until a later
  drive has begun: nothing writes it any more then. Not by the time of day: the clock may have been wrong."""
  segment = record["segment"]
  route, index = route_name(segment), segment_index(segment)
  if recording(route):
    return logs.complete(f"{route}--{index + bookmarks.AFTER}")
  last = [f"{route}--{i}" for i in range(index, index + bookmarks.AFTER + 1)]
  if any(logs.locked(name) for name in last) and \
     not any(route_creation_key(route_name(name)) > route_creation_key(route) for name in logs.names):
    return False
  newest = max((file.st_mtime for name in last for file in logs.files(name).values()), default=0.0)
  return not 0 <= time.time() - newest < SETTLE_S  # noqa: TID251 -- file times are wall-clock time


def unsent(record: dict, records: list[dict], logs: Logs) -> list[str]:
  """Those with a finished log: one cut off by a power loss is left out until the next boot, then it goes with what it has. Without
  what went before, also with another bookmark of the drive a little earlier; the bookmarked minute itself always goes."""
  gone = {segment for other in records if other["id"] != record["id"] for segment in other["sent"]} - {record["segment"]}
  return [segment for segment in bookmarks.around(record["segment"])
          if segment not in gone and segment not in record["sent"] and logs.complete(segment)]


class Choice(NamedTuple):
  record: dict
  segments: list[str]
  video: bool      # of the bookmarked minute, when that goes along


NOT_FOUND, RECORDING, NO_LOG = "bookmark not found", "still recording", "no finished log"


def choose(bookmark: str, states: tuple[str, ...] = OPEN) -> Choice | str:
  """What there is to send for it, or why there is nothing. Off the event loop."""
  record = find(bookmark)
  if record is None or record["state"] not in states:
    return NOT_FOUND
  logs = Logs()
  if not ready(record, logs):
    return RECORDING
  segments = unsent(record, of_drive(route_name(record["segment"])), logs)
  if not segments:
    return NO_LOG
  return Choice(record, segments, record["segment"] not in segments or logs.has(record["segment"], QCAMERA_UPLOAD_NAMES))


def reason(choice: Choice) -> dict[str, str]:
  """The note that goes with the log, as the bookmarks are now. It has one moment, also when its minute went before; others whose
  minute goes along are named in words. Off the event loop."""
  record, segments, video = choice
  also = [f"{segment_index(other['segment'])}번 {other['offset']:.0f}초" for other in of_drive(route_name(record["segment"]))
          if other["id"] != record["id"] and other["state"] in OPEN and other["segment"] in segments]
  text = "화면에서 북마크한 순간" + (f" (같이 북마크한 순간: {', '.join(also)})" if also else "")
  if not video:
    text += " (북마크한 구간에 영상 없음)"
  return upload.upload_reason_meta({"text": text, "at": {key: record[key] for key in ("segment", "offset", "epoch")}}, [record["segment"]])


def settle(records: list[dict], logs: Logs) -> None:
  """All of it has gone, whichever way it went. Without the bookmarked minute itself that is not so; one that a power loss cut
  off never will."""
  for record in records:
    try:
      if record["state"] not in OPEN or not ready(record, logs) or unsent(record, records, logs):
        continue
      if record["segment"] in record["sent"]:
        change(record["id"], state=bookmarks.SENT)
      elif logs.locked(record["segment"]) or logs.lost(record["segment"]):
        change(record["id"], state=bookmarks.DISMISSED)
    except OSError:
      continue


def drop(bookmark: str) -> None:
  with _lock:
    if bookmarks.remove(bookmark):
      _unwritten.pop(bookmark, None)


def forget(found: list[tuple], logs: Logs) -> None:
  """Those whose log is gone, by their names alone: however many there are."""
  for route, index, _, bookmark in found:
    if (segment := f"{route}--{index}") in logs.names:
      continue
    try:
      logs.gone(segment)
    except OSError:
      continue
    drop(bookmark)


def clear(records: list[dict]) -> None:
  """Those that are done with, once that is on the disk. One stays while what it sent may spare another one of the drive."""
  wanted = {route_name(record["segment"]) for record in records if record["state"] in OPEN}
  for record in records:
    route = route_name(record["segment"])
    if record["state"] not in OPEN and record["id"] not in _unwritten and route not in wanted and not recording(route):
      drop(record["id"])


class Uploader:
  def __init__(self):
    self.next_try: dict[str, float] = {}     # bookmark -> monotonic time
    self.known: tuple[str, Any, float] = ("none", None, -NETWORK_S)     # the kind of network, its route, when that was asked
    self.turn = -1       # which portion of the bookmarks is looked at

  def connection(self) -> tuple[str, Any]:
    """"wifi" (free), "metered" (a hotspot that says that it costs money), "mobile" (the SIM) or "none", and the route it is
    true of."""
    route, now = road_map.route(), time.monotonic()
    if route is None:
      return "none", None
    kind, known, asked = self.known
    if route != known or now - asked >= NETWORK_S:
      device, network = road_map.connection()
      if device != route[0] or road_map.route() != route:      # it changes right now: the kind may be that of another one
        return "none", None
      kind = "wifi" if network == "guessed" else network
      self.known = kind, route, now
    return kind, route

  def look(self) -> tuple[dict, tuple[str, Any]] | None:
    """The bookmark to send now, and the connection. Off the event loop."""
    found = bookmarks.names()
    if not found:
      return None
    try:
      logs = Logs()
    except OSError:
      return None
    forget(found, logs)
    parts = bookmarks.portions(found)
    self.turn += 1
    records = every(parts[self.turn % len(parts)])
    settle(records, logs)
    clear(records)
    wanted = mode()
    if wanted == OFF:
      return None
    for record in records:
      if record["state"] != bookmarks.WAITING or time.monotonic() < self.next_try.get(record["id"], 0.0) or record["segment"] not in logs.names:
        continue
      try:
        if not ready(record, logs) or not unsent(record, records, logs):      # sent, or no minute of it has a log
          continue
      except OSError:
        continue
      connection = self.connection()
      if connection[0] == "none" or wanted == WIFI and connection[0] != "wifi":
        return None
      return record, connection
    return None

  def may_go_on(self) -> bool:
    """While it is being sent: the setting, and the network behind the same route, may have changed."""
    wanted = mode()
    return wanted == ALWAYS or wanted == WIFI and self.connection()[0] == "wifi"

  async def run(self) -> None:
    while True:
      wait = WAIT_S
      try:
        await asyncio.to_thread(write_again)
        found = await asyncio.to_thread(self.look) if upload_jobs.running_job() is None else None
        if found is not None:
          await self.send(*found)
        if mode() == OFF:
          wait = OFF_WAIT_S
      except Exception:
        LOG.exception("bookmark upload")
      await asyncio.sleep(wait)

  async def send(self, record: dict, connection: tuple[str, Any]) -> None:
    kind, route = connection

    def stay() -> bool:
      # From Wi-Fi not on to mobile data when the car drives off, nor when the driver takes the setting back: looked at before
      # the first request, every file, every new try and every megabyte.
      wanted = mode()
      return wanted == ALWAYS or wanted == WIFI and kind == "wifi" and road_map.route() == route
    choice = await latest(choose, record["id"], (bookmarks.WAITING,))
    started = None if isinstance(choice, str) else start(choice, stay, concurrency=1)     # one minute at a time: the car may be driving
    if started is None:
      return
    job, task = started
    while not task.done():
      await asyncio.wait({task}, timeout=WAIT_S)
      await asyncio.to_thread(write_again)
      upload_jobs.expire_stale_jobs()
      if not task.done() and not job.get("paused") and not await asyncio.to_thread(self.may_go_on):
        upload_jobs.pause_job(job)
    if job["status"] == "failed":
      tries = record["tries"] + 1
      self.next_try[record["id"]] = time.monotonic() + RETRY_S[min(tries, len(RETRY_S)) - 1]
      await asyncio.to_thread(change, record["id"], tries=tries, **({"state": bookmarks.HELD} if tries >= TRIES else {}))


def start(choice: Choice, stay: Callable[[], bool] | None = None, **options: Any) -> tuple[dict, asyncio.Task] | None:
  """On the event loop, right after latest(choose): nothing is waited for in between, so another upload either runs already or
  finds this one, and "Don't send" either is in the choice or stops the job."""
  if upload_jobs.running_job() is not None or stay is not None and not stay():
    return None
  job = upload_jobs.create_job(choice.segments, reason_meta=lambda: latest(reason, choice), stay=stay, **options)
  job["bookmark"] = choice.record["id"]
  return job, upload_jobs.start_job(job)


def arrived(segment: str) -> None:
  """Another way to send the same minutes counts too: "Send this scene", or the whole drive."""
  with _lock:
    for record in every(bookmarks.near(segment, bookmarks.names())):
      if record["state"] in OPEN and segment not in record["sent"]:
        save({**record, "sent": [*record["sent"], segment]})


def ended(job: dict) -> None:
  try:
    logs = Logs()
    for route in {route_name(segment) for segment in job["segments"]}:
      settle(of_drive(route), logs)
  except OSError:
    pass      # the next look does it
  if job.get("bookmark") and job.get("cancel_requested") and not job.get("paused"):
    change(job["bookmark"], state=bookmarks.HELD)      # stopped by hand, however it ended: what is left does not go by itself


def offers(uploader: Uploader) -> dict:
  """For the logs page: what is bookmarked and not sent, with the reason. Not what is going out now or in a moment. The newest
  first; the older ones come up as those are dealt with."""
  out: list[dict] = []
  try:
    logs = Logs()
  except OSError:
    return {"ok": True, "bookmarks": out}
  wanted, running, connection = mode(), upload_jobs.running_job(), ""
  for part in bookmarks.portions(bookmarks.names()):
    if len(out) >= bookmarks.READ_MAX:
      break
    records = every(part)
    for record in reversed(records):
      if record["state"] not in OPEN and not refused(record) or record["segment"] not in logs.names:
        continue
      try:
        segments = unsent(record, records, logs) if ready(record, logs) else []
      except OSError:
        continue
      going = running is not None and (running.get("bookmark") == record["id"] or set(segments) <= set(running["segments"]))
      if not segments or going and not refused(record):
        continue
      connection = connection or uploader.connection()[0]
      if refused(record):
        why = "unsaved"
      elif record["state"] == bookmarks.HELD:
        why = "failed" if record["tries"] >= TRIES else "stopped"
      elif wanted == OFF:
        why = "off"
      elif connection == "none":
        why = "offline"
      elif wanted == WIFI and connection != "wifi":
        why = "wifi"
      elif record["tries"]:
        why = "failed"
      else:
        continue
      size = 0
      for segment in segments:
        try:
          size += sum(int(item.get("size") or 0) for item in segment_file_summary(segment_dir(segment)))
        except (OSError, web.HTTPException):
          continue
      out.append({"id": record["id"], "route": route_name(record["segment"]), "segment": record["segment"], "epoch": record["epoch"],
                  "segments": segments, "minutes": len(segments), "bytes": size, "why": why, "mobile": connection == "mobile"})
  return {"ok": True, "bookmarks": out}


UPLOADER = Uploader()


async def api_bookmarks(request: web.Request) -> web.Response:
  return web.json_response(await asyncio.to_thread(offers, UPLOADER))


async def _bookmark(request: web.Request) -> str:
  try:
    body = await request.json()
  except ValueError:
    body = None
  bookmark = body.get("id") if isinstance(body, dict) else None
  return bookmark if isinstance(bookmark, str) else ""


async def api_bookmark_send(request: web.Request) -> web.Response:
  """What the driver asks for goes over the connection there is, whatever the setting says."""
  bookmark = await _bookmark(request)
  try:
    choice = await latest(choose, bookmark)
  except OSError:
    return web.json_response({"ok": False, "error": "log cannot be read", "error_code": "BOOKMARK_LOG_UNREADABLE"}, status=503)
  if choice in (NOT_FOUND, RECORDING):
    return web.json_response({"ok": False, "error": choice}, status=404 if choice == NOT_FOUND else 409)
  running = upload_jobs.running_job()
  if running:
    return web.json_response({"ok": False, "error": "upload already running", "job_id": running["id"],
                              "job": upload_jobs.snapshot(running)}, status=409)
  started = None if isinstance(choice, str) else start(choice)
  if started is None:
    return web.json_response({"ok": False, "error": NO_LOG}, status=409)
  job, _ = started
  return web.json_response({"ok": True, "job_id": job["id"], "status": job["status"], "segments": job["segments"]})


async def api_bookmark_dismiss(request: web.Request) -> web.Response:
  bookmark = await _bookmark(request)
  written = await asyncio.to_thread(put_away, bookmark)
  if written is None:
    return web.json_response({"ok": False, "error": "bookmark not found"}, status=404)
  for job in list(upload_jobs.jobs().values()):
    if job["status"] == "running" and job.get("bookmark") == bookmark:
      upload_jobs.cancel_job(job["id"])
  if not written:
    return web.json_response({"ok": False, "error": "not written", "error_code": "BOOKMARK_NOT_SAVED"}, status=507)
  return web.json_response({"ok": True})


async def _running(app: web.Application):
  upload_jobs.on_arrived.append(arrived)
  upload_jobs.on_ended.append(ended)
  task = asyncio.create_task(UPLOADER.run())
  yield
  task.cancel()
  await asyncio.gather(task, return_exceptions=True)
  upload_jobs.on_arrived.remove(arrived)
  upload_jobs.on_ended.remove(ended)


def register(app: web.Application) -> None:
  app.cleanup_ctx.append(_running)
  app.router.add_get("/api/dashcam/bookmarks", api_bookmarks)
  app.router.add_post("/api/dashcam/bookmarks/send", api_bookmark_send)
  app.router.add_post("/api/dashcam/bookmarks/dismiss", api_bookmark_dismiss)
