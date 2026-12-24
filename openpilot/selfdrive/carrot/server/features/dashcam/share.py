"""Share a stretch of a drive as a link anyone can open (Carrot Web > dashcam player > 구간 공유).

The comma reads the rlog of the chosen range into frame-aligned driving data (share_bundle), then sends that
data and the video that holds those frames to the WIP-FR clip server on hyuklee-server: the original
fcamera.hevc when the device recorded it (RecordRoadCam), cut down to the GOPs the range needs, otherwise the
whole qcamera.ts. The server cuts exactly those frames into an MP4 and serves a viewer page at
https://clip.hyuklee.cc/<id>. The comma keeps a list of its own shares with the key that deletes each one.

Nothing runs while driving: a share needs the car off or stopped in P (system/manager/parked.py) and stops if that ends.
No GPS leaves the car (share_bundle carries none), and the device is named to the server only by a hash.
"""
from __future__ import annotations

import asyncio
import concurrent.futures
import dataclasses
import gzip
import hashlib
import io
import json
import math
import os
import queue
import re
import struct
import threading
import time
import uuid
from collections.abc import AsyncIterator, Callable, Iterable
from dataclasses import dataclass
from typing import Any

from aiohttp import ClientSession, ClientTimeout, web

from openpilot.system.manager.parked import web_allowed as _web_allowed

from ...config import CARROT_STATE_DIR, DASHCAM_ROOT
from ...services.params import HAS_PARAMS, Params
from . import share_bundle as sb
from .paths import cache_path, route_name, safe_segment, segment_index, take_from_cache

SHARE_SERVER_URL = "https://hyuklee-server.tail815b6e.ts.net/clip"
SHARES_PATH = os.path.join(CARROT_STATE_DIR, "clip_shares.json")
SHARES_LISTED = 100  # the page lists this many; every delete key is kept regardless
RLOG_NAMES = ("rlog.zst", "rlog", "rlog.bz2")
SOURCE_NAME = "qcamera.ts"
ORIGINAL_NAME = "fcamera.hevc"
VIDEO_LOW, VIDEO_ORIGINAL = "ts", "hevc"
ORIGINAL_MAX_BYTES = 150 * 1024 ** 2   # per segment piece; 61 s at 10 Mbps is about 77 MB
HEADER_MAX_BYTES = 64 * 1024           # the HEVC parameter sets loggerd writes before the first frame (88 bytes seen)
START_CODE = b"\x00\x00\x00\x01"
UPLOAD_CHUNK = 4 * 1024 ** 2
READ_CHUNK = 1024 ** 2   # rlog unpacking and bundle packing go this much at a time between car checks
DEV_ENV = "CARROT_CLIP_SHARE_DEV"   # a development machine without Params may share
TITLE_MAX = 80
NOTE_MAX = 200
JOB_STALE_SECONDS = 15 * 60
PROCESS_TIMEOUT_S = 6 * 60
POLL_INTERVAL_S = 2.0
ONROAD_POLL_S = 0.5
STOPPED_MESSAGE = "주행이 시작돼서 공유를 멈췄어요."
PLAYER_VIDEO_MESSAGE = "재생 중인 영상과 주행 기록을 맞추지 못했어요. 영상을 다시 열고 공유해 보세요."
ID_RE = re.compile(r"^[A-Za-z0-9]{10}$")

PHASE_BUILDING = "building"
PHASE_UPLOADING = "uploading"
PHASE_PROCESSING = "processing"
PHASE_READY = "ready"
PHASE_FAILED = "failed"

_job: dict[str, Any] | None = None
_shares_lock = threading.Lock()


class ShareError(Exception):
  """A failure with a message the driver can read (Korean).

  ``keep`` leaves the clip on the server and in the list (the server may still finish it).
  """

  def __init__(self, message: str, keep: bool = False):
    super().__init__(message)
    self.keep = keep


# --------------------------------------------------------------------------------------------- helpers
def share_server_url() -> str:
  return (os.environ.get("CARROT_CLIP_SHARE_URL", "").strip() or SHARE_SERVER_URL).rstrip("/")


def _params() -> Any | None:
  if not HAS_PARAMS:
    return None
  try:
    return Params()
  except Exception:
    return None


def is_onroad(params: Any | None = None) -> bool:
  """False only when the comma says for sure that the car is off: IsOffroad written "1" and IsOnroad written "0".

  The manager writes both on every change. Anything else, a missing, unreadable or malformed value, counts as on
  (``get_bool`` would read a missing or odd value as False), so a share never starts on a guess. Without Params at
  all (a development machine) sharing is allowed only when CARROT_CLIP_SHARE_DEV=1.
  """
  if params is None and not HAS_PARAMS:
    return os.environ.get(DEV_ENV) != "1"
  params = params if params is not None else _params()
  if params is None:
    return True
  try:
    # the car off, or in P with the ignition on (manager, system/manager/parked.py): a share may run; leaving P stops it
    offroad = _read_flag(params, "IsOffroad") is True and _read_flag(params, "IsOnroad") is False
    return not _web_allowed(offroad)
  except Exception:
    return True


def _read_flag(params: Any, key: str) -> bool | None:
  """A bool param exactly as written: True for "1", False for "0", None for anything else."""
  path_of = getattr(params, "get_param_path", None)
  if path_of is None:   # a stand-in without files: only real bools count
    value = params.get(key)
    return value if isinstance(value, bool) else None
  try:
    with open(path_of(key), "rb") as f:
      raw = f.read(4)
  except OSError:
    return None
  return {b"1": True, b"0": False}.get(raw)


def device_hash(params: Any | None = None) -> str:
  """The server only needs a stable name for rate limits, never the dongle id itself."""
  params = params if params is not None else _params()
  dongle = ""
  if params is not None:
    try:
      raw = params.get("DongleId")
      dongle = raw.decode() if isinstance(raw, bytes) else str(raw or "")
    except Exception:
      dongle = ""
  return hashlib.sha256(f"carrot-clip-share:{dongle or 'unknown'}".encode()).hexdigest()[:20]


def one_line(value: Any, limit: int) -> str:
  text = " ".join(str(value or "").split())
  return text[:limit]


def route_segments(segment: str, root: str = DASHCAM_ROOT) -> list[str]:
  """The route's segment folders on the device, in segment order."""
  route = route_name(segment)
  prefix = f"{route}--"
  try:
    names = [n for n in os.listdir(root) if n.startswith(prefix) and n[len(prefix):].isdigit()]
  except OSError:
    names = []
  return sorted(names, key=segment_index)


def rlog_path(segment_path: str) -> str:
  for name in RLOG_NAMES:
    path = os.path.join(segment_path, name)
    if os.path.isfile(path) and os.path.getsize(path) > 0:
      return path
  raise ShareError("이 구간의 주행 기록(rlog)이 기기에 없어요.")


def source_path(segment_path: str) -> str:
  path = os.path.join(segment_path, SOURCE_NAME)
  if not os.path.isfile(path) or os.path.getsize(path) <= 0:
    raise ShareError("이 구간의 영상(qcamera)이 기기에 없어요.")
  return path


@dataclass(frozen=True)
class SourcePiece:
  """What to send for one segment: byte ranges of one file, and which of its decoded frames are the clip.

  ``total`` is how many frames the bytes decode to, so the server can check the file against the log.
  """
  path: str
  ranges: tuple[tuple[int, int], ...]
  first: int
  last: int
  total: int
  file_size: int = 0          # the file as planned: a file that changed since is not sent
  file_id: tuple[int, int, int] = (0, 0, 0)   # device, inode and change time when planned
  fallback: SourcePiece | None = None   # the same span from the qcamera, if the original is refused later

  @property
  def size(self) -> int:
    return sum(end - start for start, end in self.ranges)


class NoOriginal(Exception):
  """The original video is missing or does not line up with the log; the qcamera goes instead."""


class OriginalFailed(ShareError):
  """The original could not be sent or the server refused it: the share is tried again with the qcamera."""


def _file_id(st: os.stat_result) -> tuple[int, int, int]:
  return st.st_dev, st.st_ino, st.st_mtime_ns


def low_piece(segment_path: str, frames: int, span: sb.SegmentSpan) -> SourcePiece:
  path = source_path(segment_path)
  st = os.stat(path)
  return SourcePiece(path, ((0, st.st_size),), span.first, span.last, frames, st.st_size, _file_id(st))


def _starts_with_code(f: Any, offset: int) -> bool:
  f.seek(offset)
  return f.read(len(START_CODE)) == START_CODE


def original_piece(segment_path: str, events: list[Any], span: sb.SegmentSpan) -> SourcePiece:
  """The span's frames from fcamera.hevc: the parameter sets plus the GOPs from the keyframe before the span.

  loggerd writes the file as the parameter sets followed by every packet it logs in roadEncodeIdx, in that
  order, so packet n starts at header + the lengths of packets 0..n-1. The frames are found by camera frame id,
  the same ids the qcamera frames of the span carry, so the data stays on the frames the driver picked.
  """
  path = os.path.join(segment_path, ORIGINAL_NAME)
  try:
    st = os.stat(path)
  except OSError as exc:
    raise NoOriginal("no fcamera") from exc
  size = st.st_size
  if os.path.exists(f"{path}.lock"):
    raise NoOriginal("still being written")   # loggerd removes the lock when it closes the file
  try:
    low = sb.encode_packets(events, "qRoadEncodeIdx")
    packets = sb.encode_packets(events, "roadEncodeIdx")
  except sb.ShareBundleError as exc:
    raise NoOriginal(str(exc)) from exc
  if not packets or span.last >= len(low):
    raise NoOriginal("no index")
  want = [p.frame_id for p in low[span.first:span.last + 1]]
  where = {p.frame_id: n for n, p in enumerate(packets)}
  first = where.get(want[0])
  if first is None:
    raise NoOriginal("frame not in the original")
  last = first + len(want) - 1
  if last >= len(packets) or [p.frame_id for p in packets[first:last + 1]] != want:
    raise NoOriginal("frames differ")
  header = size - sum(p.size for p in packets)
  if not 0 < header <= HEADER_MAX_BYTES:
    raise NoOriginal("the file does not match its log")
  key = next((n for n in range(first, -1, -1) if packets[n].key), None)
  if key is None:
    raise NoOriginal("no keyframe")
  offsets = [header]
  for p in packets[:-1]:
    offsets.append(offsets[-1] + p.size)
  start, end = offsets[key], offsets[last] + packets[last].size
  if end - start + header > ORIGINAL_MAX_BYTES:
    raise NoOriginal("too big")
  try:
    with open(path, "rb") as f:
      if not (_starts_with_code(f, 0) and _starts_with_code(f, header) and _starts_with_code(f, start)):
        raise NoOriginal("the file does not match its log")
  except OSError as exc:
    raise NoOriginal("cannot read fcamera") from exc
  return SourcePiece(path, ((0, header), (start, end)), first - key, last - key, last - key + 1, size, _file_id(st))


def _boxes(data: bytes) -> Iterable[tuple[bytes, bytes]]:
  """The boxes (type, body) one after another in ``data``; stops at the first one that does not fit."""
  pos = 0
  while pos + 8 <= len(data):
    size, kind = struct.unpack(">I4s", data[pos:pos + 8])
    head = 8
    if size == 1:
      size, head = struct.unpack(">Q", data[pos + 8:pos + 16])[0], 16
    elif size == 0:
      size = len(data) - pos
    if size < head or pos + size > len(data):
      return
    yield kind, data[pos + head:pos + size]
    pos += size


def _int(table: bytes, pos: int, signed: bool = False) -> int:
  return struct.unpack(">i" if signed else ">I", table[pos:pos + 4])[0]


MAX_TRACK_FRAMES = 3600   # a segment's video holds 1200; a table saying more is not a qcamera
MAX_PLAYER_S = 180        # the share sheet takes a player's length up to this (share_clip.js)


def _pairs(table: bytes, signed: bool = False) -> list[tuple[int, int]]:
  """(count, value) entries of an stts or ctts table, as they are stored."""
  count = _int(table, 4)
  if count > MAX_TRACK_FRAMES or 8 + 8 * count > len(table):
    raise ValueError("table does not fit")
  return [(_int(table, 8 + 8 * i), _int(table, 12 + 8 * i, signed)) for i in range(count)]


def _spelled_out(pairs: list[tuple[int, int]] | None, frames: int) -> list[int] | None:
  """One value per frame, only once the counts add up to the frames (a broken table never grows a list)."""
  if pairs is None:
    return None
  if sum(n for n, _ in pairs) != frames:
    raise ValueError("table does not match the frames")
  return [value for n, value in pairs for _ in range(n)]


def _handler(trak: bytes) -> bytes:
  for kind, body in _boxes(trak):
    if kind == b"mdia":
      for k, mdia in _boxes(body):
        if k == b"hdlr":
          return mdia[8:12]
  return b""


def _video_trak(trak: bytes) -> dict[str, Any]:
  found: dict[str, Any] = {"edits": None, "deltas": None, "offsets": None, "frames": -1, "scale": 0}
  for kind, body in _boxes(trak):
    if kind == b"edts":
      for k, elst in _boxes(body):
        if k != b"elst":
          continue
        version, count, pos, edits = elst[0], _int(elst, 4), 8, []
        if count > 64:
          raise ValueError("too many edits")
        for _ in range(count):
          if version == 1:
            duration, media_time, rate = struct.unpack(">QqI", elst[pos:pos + 20])
            pos += 20
          else:
            duration, media_time, rate = struct.unpack(">IiI", elst[pos:pos + 12])
            pos += 12
          edits.append((duration, media_time, rate))
        found["edits"] = edits
    elif kind == b"mdia":
      for k, mdia in _boxes(body):
        if k == b"mdhd":
          found["scale"] = _int(mdia, 12 if mdia[0] == 0 else 20)
        elif k == b"minf":
          for k2, minf in _boxes(mdia):
            for k3, table in (_boxes(minf) if k2 == b"stbl" else ()):
              if k3 == b"stts":
                found["deltas"] = _pairs(table)
              elif k3 == b"ctts":
                found["offsets"] = _pairs(table, signed=True)
              elif k3 in (b"stsz", b"stz2"):
                found["frames"] = _int(table, 8)
  frames = found["frames"]
  if not 0 < frames <= MAX_TRACK_FRAMES or found["deltas"] is None:
    raise ValueError("not a segment's video")
  found["deltas"] = _spelled_out(found["deltas"], frames)
  found["offsets"] = _spelled_out(found["offsets"], frames)
  return found


def mp4_frame_times(path: str) -> list[float] | None:
  """When each video frame of an MP4 shows in a player, in seconds, in the order the frames are stored (mp4_timeline)."""
  timeline = mp4_timeline(path)
  return timeline[0] if timeline else None


def mp4_timeline(path: str) -> tuple[list[float], float | None] | None:
  """When each video frame of an MP4 shows in a player, in seconds, in the order the frames are stored, and the
  player's length of it (the movie's duration, what the browser reports and the share sheet ends the segment at).

  From the first video track's sample times, composition offsets and edit list, the way a player places
  them: ffmpeg copying a qcamera.ts whose audio starts first (RecordAudio) gives the video an empty edit
  that long; a copy retimed shows its frames elsewhere. None when the file does not read as an MP4 whose
  frames all show, one after another: one plain edit at most, at rate 1, covering every frame (an edit that
  hides frames at either end would let a share hold frames the player never showed), no reordered frames.
  """
  try:
    with open(path, "rb") as f:
      end, pos, moov = os.fstat(f.fileno()).st_size, 0, None
      while pos + 8 <= end and moov is None:
        f.seek(pos)
        head = f.read(16)
        size, kind = struct.unpack(">I4s", head[:8])
        header = 8
        if size == 1:
          size, header = struct.unpack(">Q", head[8:16])[0], 16
        elif size == 0:
          size = end - pos
        if size < header or pos + size > end:
          return None
        if kind == b"moov":
          if size > 16 * 1024 ** 2:
            return None
          f.seek(pos + header)
          moov = f.read(size - header)
        pos += size
    if moov is None:
      return None
    movie_scale, movie_length, track = 0, 0, None
    for kind, body in _boxes(moov):
      if kind == b"mvhd":
        movie_scale = _int(body, 12 if body[0] == 0 else 20)
        movie_length = _int(body, 16) if body[0] == 0 else struct.unpack(">Q", body[24:32])[0]
      elif kind == b"trak" and track is None and _handler(body) == b"vide":
        track = _video_trak(body)   # only the video track's tables are read
  except (OSError, struct.error, IndexError, ValueError):
    return None
  if not movie_scale or track is None or not track["scale"]:
    return None
  scale, deltas, offsets = track["scale"], track["deltas"], track["offsets"]
  edits = list(track["edits"] or [])
  empty = 0
  while edits and edits[0][1] == -1:
    empty += edits.pop(0)[0]
  if len(edits) > 1 or any(rate != 1 << 16 for _, _, rate in edits):
    return None
  if track["edits"] is not None and not edits:
    return None   # an edit list that only waits shows no frame at all
  media_start, media_end = 0, None
  if edits:
    duration, media_start, _ = edits[0]
    if duration:
      media_end = media_start + duration * scale / movie_scale
  times, dts = [], 0
  for i, delta in enumerate(deltas):
    cts = dts + (offsets[i] if offsets else 0)
    if cts < media_start or (media_end is not None and cts >= media_end):
      return None   # the edit hides this frame
    times.append(empty / movie_scale + (cts - media_start) / scale)
    dts += delta
  if any(b <= a for a, b in zip(times, times[1:])):
    return None   # reordered frames: a qcamera never has them
  return times, (movie_length / movie_scale if movie_length else None)


def player_timeline(segment: str, root: str, eofs: list[int]) -> tuple[list[float], float | None]:
  """When the player shows each of the segment's frames, and its length: from the MP4 it plays (qcamera.mp4, or its
  copy of the TS). The length is where the share sheet ends the segment; a range past it goes on into the next one.

  Raises ShareError when that cannot be told for sure: no MP4 (the player makes its copy when the segment is
  opened), one that does not read, or one that does not hold the log's frames one for one (a copy cut at the
  front). The share would otherwise start on another scene than the one on screen.
  """
  # The player's order: catalog.source_video, then ffmpeg.browser_video's copy. Only the copy is marked as used: the
  # recording itself is never touched.
  path = None
  try:
    recording = os.path.join(root, segment, "qcamera.mp4")
    if os.path.isfile(recording) and os.path.getsize(recording) > 0:
      path = recording
    elif take_from_cache(copy := cache_path("video", segment, ".mp4")):
      path = copy
  except OSError:
    pass
  timeline = mp4_timeline(path) if path else None
  times, length = timeline or (None, None)
  if times is None or len(times) != len(eofs) or not 0 <= times[0] < 30 or (length or 0) > MAX_PLAYER_S:
    print(f"[clip-share] {segment}: cannot place the player's video ({path}: "
          f"{len(times) if times else None} frames, log {len(eofs)}, length {length})", flush=True)
    raise ShareError(PLAYER_VIDEO_MESSAGE)
  return times, length


def default_reader(path: str, should_stop: Callable[[], bool] = lambda: False) -> list[Any]:
  """The messages a clip needs from one rlog, sorted by time. Checks ``should_stop`` as it goes."""
  import bz2

  import capnp

  from openpilot.cereal import log as capnp_log
  from openpilot.tools.lib.logreader import CachedEventReader, zstd

  # Read and unpack a MiB at a time, so a car turning on stops it within one step, not after the whole file.
  chunks: list[bytes] = []
  with open(path, "rb") as f:
    head = f.read(4)
    f.seek(0)
    if head.startswith(b"BZh"):
      with bz2.open(f, "rb") as stream:   # by output size, and across joined streams
        while block := stream.read(READ_CHUNK):
          if should_stop():
            raise sb.ShareStopped()
          chunks.append(block)
    elif head == b"\x28\xB5\x2F\xFD":
      with zstd.ZstdDecompressor().stream_reader(f, read_across_frames=True) as stream:
        while block := stream.read(READ_CHUNK):
          if should_stop():
            raise sb.ShareStopped()
          chunks.append(block)
    else:
      while block := f.read(READ_CHUNK):
        if should_stop():
          raise sb.ShareStopped()
        chunks.append(block)
  dat = b"".join(chunks)
  del chunks
  if should_stop():
    raise sb.ShareStopped()
  out: list[Any] = []
  try:
    for n, ev in enumerate(capnp_log.Event.read_multiple_bytes(dat)):
      if n % sb.STOP_CHECK_EVERY == 0 and should_stop():
        raise sb.ShareStopped()
      try:
        which = ev.which()
      except capnp.KjException:
        continue
      if which in sb.READ_TYPES:
        out.append(CachedEventReader(ev, which))
  except capnp.KjException:
    pass  # a corrupted tail: keep what came before, as LogReader does
  out.sort(key=lambda e: e.logMonoTime)
  return out


def build_bundle(segment: str, start_s: float, end_s: float, *, root: str = DASHCAM_ROOT,
                 reader: Callable[..., Iterable[Any]] = default_reader,
                 should_stop: Callable[[], bool] = lambda: False,
                 original: bool = True,
                 sheet_end: float | None = None) -> tuple[bytes, dict[str, Any], list[sb.SegmentSpan], list[SourcePiece]]:
  """Driving data for the range (gzip JSON and its meta) plus the pieces of video that hold it.

  The range is on the player's clock for ``segment``: each of its frames where the player shows it (player_timeline),
  and the next segment from where the share sheet drew the end of this one (``sheet_end``, the player's length).
  Without ``sheet_end`` the sheet did not know that end, showed no next segment, and the range stays in this one.
  With ``original`` the same camera frames go from fcamera.hevc when every segment of the range has it and it
  lines up with the log.
  """
  logs: dict[str, tuple[list[Any], list[int]]] = {}

  def frame_times(name: str) -> list[float]:
    if name not in logs:
      if should_stop():
        raise sb.ShareStopped()
      folder = os.path.join(root, name)
      source_path(folder)
      events = list(reader(rlog_path(folder), should_stop))
      logs[name] = (events, sb.frame_eofs(events))
    if name == segment:
      return player_timeline(name, root, logs[name][1])[0]
    return sb.frame_times(logs[name][1])

  try:
    try:
      spans = sb.plan_spans(route_segments(segment, root), segment, start_s, end_s, frame_times,
                            start_length=lambda: sheet_end)
    except sb.ShareBundleError as exc:
      raise ShareError(_plan_message(str(exc))) from exc
    sources = [low_piece(os.path.join(root, s.name), len(logs[s.name][1]), s) for s in spans]
    video = VIDEO_LOW
    if original:
      try:
        sources = [dataclasses.replace(original_piece(os.path.join(root, s.name), logs[s.name][0], s), fallback=low)
                   for s, low in zip(spans, sources, strict=True)]
        video = VIDEO_ORIGINAL
      except NoOriginal as exc:
        print(f"[clip-share] sending the qcamera: {exc}", flush=True)
    builder = sb.ClipBuilder()
    for span in spans:
      events, eofs = logs[span.name]
      got = builder.add_segment(events, span, eofs, should_stop)
      if got != span.frames:
        raise ShareError("주행 기록에 이 구간의 일부 프레임이 없어요. 범위를 조금 옮겨 보세요.")
    logs.clear()
    try:
      bundle = builder.bundle(spans, route_name(segment))
    except sb.ShareBundleError as exc:
      raise ShareError("이 구간의 주행 기록을 읽지 못했어요.") from exc
    if should_stop():
      raise sb.ShareStopped()
    return encode_bundle(bundle, should_stop), bundle["meta"] | {"frames": bundle["frames"], "video": video}, spans, sources
  except sb.ShareStopped as exc:
    raise ShareError(STOPPED_MESSAGE) from exc


def _plan_message(code: str) -> str:
  return {
    "segment not found": "구간을 찾지 못했어요.",
    "bad range": "범위가 올바르지 않아요.",
    "clip too short": "1초보다 길게 골라 주세요.",
    "clip too long": "최대 60초까지 공유할 수 있어요.",
    "start is past the segment": "시작 위치가 구간 밖이에요.",
    "the range runs into a segment that is not on the device": "다음 구간이 기기에 없어서 그만큼 공유할 수 없어요.",
    "the segment's end is not known": "영상 길이를 확인하기 전이라 다음 구간까지 이어서 공유할 수 없어요. 영상을 조금 재생한 뒤 공유 창을 닫고 다시 열어 주세요.",
    "the log does not cover the range": "주행 기록에 이 구간의 일부 프레임이 없어요. 범위를 조금 옮겨 보세요.",
    "the video restarted inside the segment": "이 구간은 녹화가 중간에 다시 시작돼서 영상과 기록을 맞출 수 없어요. 다른 구간을 골라 주세요.",
  }.get(code, "범위를 확인해 주세요.")


def encode_bundle(bundle: dict[str, Any], should_stop: Callable[[], bool] = lambda: False) -> bytes:
  raw = json.dumps(bundle, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode()
  out = io.BytesIO()
  with gzip.GzipFile(fileobj=out, mode="wb", compresslevel=6, mtime=0) as gz:
    for pos in range(0, len(raw), READ_CHUNK // 4):
      if should_stop():
        raise sb.ShareStopped()
      gz.write(raw[pos:pos + READ_CHUNK // 4])
  return out.getvalue()


# --------------------------------------------------------------------------------------------- shares list
def load_shares(path: str = SHARES_PATH) -> list[dict[str, Any]]:
  try:
    with open(path, encoding="utf-8") as f:
      data = json.load(f)
  except (OSError, ValueError):
    return []
  return [s for s in data if isinstance(s, dict) and ID_RE.match(str(s.get("id") or ""))] if isinstance(data, list) else []


def save_shares(shares: list[dict[str, Any]], path: str = SHARES_PATH) -> None:
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = f"{path}.{os.getpid()}.tmp"
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  with os.fdopen(fd, "w", encoding="utf-8") as f:
    json.dump(shares, f, ensure_ascii=False)
  os.replace(tmp, path)


def add_share(entry: dict[str, Any], path: str = SHARES_PATH) -> None:
  with _shares_lock:
    shares = [s for s in load_shares(path) if s.get("id") != entry.get("id")]
    shares.append(entry)
    save_shares(shares, path)


def remove_share(share_id: str, path: str = SHARES_PATH) -> None:
  with _shares_lock:
    save_shares([s for s in load_shares(path) if s.get("id") != share_id], path)


def mark_share(share_id: str, path: str = SHARES_PATH, **fields: Any) -> None:
  with _shares_lock:
    shares = load_shares(path)
    for entry in shares:
      if entry.get("id") == share_id:
        entry.update(fields)
    save_shares(shares, path)


def public_share(entry: dict[str, Any]) -> dict[str, Any]:
  """What the page sees: everything but the delete key."""
  return {k: entry.get(k) for k in ("id", "url", "title", "note", "segment", "start", "end", "durationS", "created", "state",
                                    "video")}


def safe_link(value: Any) -> str:
  url = str(value or "")
  return url if re.match(r"^https://[A-Za-z0-9.-]+(?::\d+)?/[A-Za-z0-9/_-]*$", url) else ""


# --------------------------------------------------------------------------------------------- job
def job_snapshot(job: dict[str, Any] | None) -> dict[str, Any] | None:
  if not job:
    return None
  return {k: job.get(k) for k in ("id", "phase", "message", "percent", "url", "error", "segment", "start", "end",
                                  "title", "started", "updated", "original", "video")}


def current_job() -> dict[str, Any] | None:
  global _job
  if _job and _job.get("phase") not in (PHASE_READY, PHASE_FAILED) and time.time() - _job.get("updated", 0) > JOB_STALE_SECONDS:
    _job.update(phase=PHASE_FAILED, error="공유 작업이 너무 오래 걸려 멈췄어요.", updated=time.time())
  return _job


def _set(job: dict[str, Any], **fields: Any) -> None:
  job.update(fields)
  job["updated"] = time.time()


def _settle(future: asyncio.Future, result: Any, exc: BaseException | None) -> None:
  if future.done():
    return
  if exc is not None:
    future.set_exception(exc)
  else:
    future.set_result(result)


async def _run_in_thread(fn: Callable[[], Any]) -> Any:
  """Run CPU-heavy log parsing on its own low-priority thread so Carrot Web stays responsive."""
  loop = asyncio.get_running_loop()
  future: asyncio.Future = loop.create_future()

  def target() -> None:
    try:
      os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 15)
    except (AttributeError, OSError):
      pass
    try:
      result = fn()
    except BaseException as exc:  # noqa: BLE001 - handed to the awaiting coroutine
      # Bind the exception now: Python unbinds ``exc`` when this block ends, before the loop runs the callback.
      loop.call_soon_threadsafe(_settle, future, None, exc)
    else:
      loop.call_soon_threadsafe(_settle, future, result, None)

  threading.Thread(target=target, name="clip-share-build", daemon=True).start()
  return await future


async def _json(resp: Any) -> dict[str, Any]:
  try:
    body = await resp.json(content_type=None)
  except Exception:
    body = {}
  return body if isinstance(body, dict) else {}


async def _guard(awaitable: Any, onroad: Callable[[], bool]) -> Any:
  """Await ``awaitable`` but give up the moment the car turns on (checked every ``ONROAD_POLL_S``)."""
  task = asyncio.ensure_future(awaitable)
  try:
    while True:
      done, _ = await asyncio.wait({task}, timeout=ONROAD_POLL_S)
      if onroad():   # checked before taking a result: a step that just finished does not outrun the car
        task.cancel()
        await asyncio.wait({task})
        raise ShareError(STOPPED_MESSAGE)
      if done:
        return task.result()
  except asyncio.CancelledError:
    task.cancel()
    raise


class VideoReadError(Exception):
  """The video file changed or could not be read while it was being sent."""


def _open_piece(piece: SourcePiece) -> Any:
  f = open(piece.path, "rb")
  st = os.fstat(f.fileno())
  if piece.file_size and (st.st_size != piece.file_size or (any(piece.file_id) and _file_id(st) != piece.file_id)):
    f.close()
    raise VideoReadError("the file changed after it was planned")
  return f


def _low_priority() -> None:
  try:
    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 15)
  except (AttributeError, OSError):
    pass


def _read_at(f: Any, offset: int, size: int) -> bytes:
  f.seek(offset)
  data = f.read(size)
  if len(data) != size:
    raise VideoReadError("short read")
  return data


class _FileThread:
  """One low-priority daemon thread that runs calls in order: Carrot Web neither waits for it nor, on exit, joins it."""

  def __init__(self) -> None:
    self._calls: queue.SimpleQueue = queue.SimpleQueue()
    threading.Thread(target=self._run, name="clip-share-read", daemon=True).start()

  def _run(self) -> None:
    _low_priority()
    while (call := self._calls.get()) is not None:
      fn, args, future = call
      if future.set_running_or_notify_cancel():
        try:
          future.set_result(fn(*args))
        except BaseException as exc:  # noqa: BLE001  (handed to the caller)
          future.set_exception(exc)

  def call(self, fn: Callable[..., Any], *args: Any) -> asyncio.Future:
    future: concurrent.futures.Future = concurrent.futures.Future()
    self._calls.put((fn, args, future))
    return asyncio.wrap_future(future)

  def later(self, fn: Callable[..., Any], *args: Any) -> None:
    self._calls.put((fn, args, concurrent.futures.Future()))

  def stop(self) -> None:
    self._calls.put(None)


async def _piece_body(piece: SourcePiece, check: Callable[[], None], sent: Callable[[int], None]) -> AsyncIterator[bytes]:
  """The piece's bytes, a few MiB at a time from one open file, checking the car before and after each read.

  Opening, reading and closing all run on one low-priority daemon thread of the piece's own, in order: a close
  after a cancelled read waits there for the read, never on Carrot Web's event loop or its exit.
  """
  check()
  worker = _FileThread()
  try:
    try:
      f = await worker.call(_open_piece, piece)
    except OSError as exc:
      raise VideoReadError(str(exc)) from exc
    try:
      for start, end in piece.ranges:
        pos = start
        while pos < end:
          check()
          size = min(UPLOAD_CHUNK, end - pos)
          try:
            chunk = await worker.call(_read_at, f, pos, size)
          except OSError as exc:
            raise VideoReadError(str(exc)) from exc
          check()   # the car may have turned on during the read: this chunk does not go then
          pos += size
          sent(size)
          yield chunk
    finally:
      worker.later(f.close)
  finally:
    worker.stop()


async def run_share(job: dict[str, Any], *, root: str = DASHCAM_ROOT, server: str | None = None,
                    reader: Callable[..., Iterable[Any]] = default_reader,
                    onroad: Callable[[], bool] = is_onroad, shares_path: str = SHARES_PATH,
                    poll_interval: float = POLL_INTERVAL_S) -> None:
  server = (server or share_server_url()).rstrip("/")
  made: dict[str, str] = {}
  try:
    if onroad():
      raise ShareError(STOPPED_MESSAGE)
    _set(job, phase=PHASE_BUILDING, message="주행 기록을 읽는 중", percent=3)
    data, meta, spans, sources = await _guard(_run_in_thread(
      lambda: build_bundle(job["segment"], job["start"], job["end"], root=root, reader=reader, should_stop=onroad,
                           original=bool(job.get("original", True)), sheet_end=job.get("segmentLength"))), onroad)
    _set(job, video=meta.get("video") or VIDEO_LOW)
    try:
      await _guard(_upload(job, server, data, meta, spans, sources, made, shares_path, poll_interval, onroad), onroad)
    except OriginalFailed as exc:
      # The original went wrong where the comma could not tell beforehand (the server could not use it, or the
      # file changed): drop that clip and send the qcamera once, if the car is still off.
      print(f"[clip-share] the original was refused, sending the qcamera: {exc}", flush=True)
      await _discard(server, made, shares_path)   # if the server keeps it, the list keeps its delete key
      made.clear()
      if onroad():
        raise ShareError(STOPPED_MESSAGE) from exc
      sources = [p.fallback for p in sources if p.fallback is not None]
      if len(sources) != len(spans):
        raise ShareError("서버에서 원본 영상을 쓰지 못했어요. 저화질로 다시 시도해 주세요.") from exc
      meta = meta | {"video": VIDEO_LOW}
      _set(job, video=VIDEO_LOW, message="원본을 쓸 수 없어 저화질로 다시 올리는 중", percent=25)
      await _guard(_upload(job, server, data, meta, spans, sources, made, shares_path, poll_interval, onroad), onroad)
  except ShareError as exc:
    _set(job, phase=PHASE_FAILED, error=str(exc), message=str(exc))
    if exc.keep:
      if made.get("id"):
        mark_share(made["id"], shares_path, state="processing")
    else:
      await _discard(server, made, shares_path)
  except asyncio.CancelledError:
    _set(job, phase=PHASE_FAILED, error="공유를 취소했어요.", message="공유를 취소했어요.")
    await _discard(server, made, shares_path)
    raise
  except Exception as exc:  # noqa: BLE001 - shown to the driver, details in the log
    print(f"[clip-share] {type(exc).__name__}: {exc}", flush=True)
    _set(job, phase=PHASE_FAILED, error="공유 서버에 연결하지 못했어요. 인터넷 연결을 확인해 주세요.",
         message="공유 서버에 연결하지 못했어요.")
    await _discard(server, made, shares_path)


async def _upload(job: dict[str, Any], server: str, data: bytes, meta: dict[str, Any], spans: list[sb.SegmentSpan],
                  sources: list[SourcePiece], made: dict[str, str], shares_path: str, poll_interval: float,
                  onroad: Callable[[], bool] = lambda: False) -> None:
  stopped = False

  def check() -> None:
    """Between every step: the guard polls too, but a step that ends right as the car turns on must not go on."""
    nonlocal stopped
    if onroad():
      stopped = True
      raise ShareError(STOPPED_MESSAGE)

  video = meta.get("video") or VIDEO_LOW
  timeout = ClientTimeout(total=None, connect=20, sock_read=120)
  async with ClientSession(timeout=timeout) as session:
    check()
    _set(job, phase=PHASE_UPLOADING, message="서버에 올리는 중", percent=25)
    body = {
      "device": job.get("device") or device_hash(),
      "video": video,
      "sources": [{"first": p.first, "last": p.last, "total": p.total} for p in sources],
      "startWallMs": meta.get("startWallMs"),
      "title": job.get("title") or "",
      "note": job.get("note") or "",
      "car": meta.get("car") or "",
      "route": route_name(job["segment"]),
    }
    async with session.post(f"{server}/api/v1/clips", json=body) as resp:
      created = await _json(resp)
      if resp.status != 200 or not created.get("ok"):
        raise ShareError(_server_message(resp.status, created))
    clip_id, token = str(created.get("id") or ""), str(created.get("token") or "")
    url, delete_key = safe_link(created.get("url")), str(created.get("deleteKey") or "")
    if not ID_RE.match(clip_id) or not token or not url or not delete_key:
      raise ShareError("공유 서버의 답을 이해하지 못했어요.")
    # Keep the delete key as soon as the server made the clip, so a failure later can still be cleaned up.
    entry = {"id": clip_id, "url": url, "deleteKey": delete_key, "title": job.get("title") or "",
             "note": job.get("note") or "", "segment": job["segment"], "start": job["start"], "end": job["end"],
             "durationS": round(int(meta.get("frames") or 0) / sb.FPS, 1), "created": int(time.time()),
             "state": "uploading", "video": video}
    add_share(entry, shares_path)
    made.update(id=clip_id, deleteKey=delete_key)
    headers = {"Authorization": f"Bearer {token}"}

    total = len(data) + sum(p.size for p in sources)
    sent = len(data)
    check()
    async with session.put(f"{server}/api/v1/clips/{clip_id}/data", data=data,
                           headers={**headers, "Content-Type": "application/gzip"}) as resp:
      if resp.status != 200:
        raise ShareError(_server_message(resp.status, await _json(resp)))

    def progress(size: int) -> None:
      nonlocal sent
      sent += size
      _set(job, percent=25 + int(55 * sent / max(1, total)))

    original = video == VIDEO_ORIGINAL
    content_type = "video/hevc" if original else "video/mp2t"
    for index, piece in enumerate(sources):
      check()
      try:
        # Content-Length up front: the server takes no chunked uploads, and a short read fails the PUT
        async with session.put(f"{server}/api/v1/clips/{clip_id}/source/{index}", data=_piece_body(piece, check, progress),
                               headers={**headers, "Content-Type": content_type, "Content-Length": str(piece.size)}) as resp:
          if resp.status != 200:
            body = await _json(resp)
            if original and resp.status in (400, 413):   # the server's check of the file, not a limit or an outage
              raise OriginalFailed(f"source {index}: {resp.status} {body.get('error') or ''}")
            raise ShareError(_server_message(resp.status, body))
      except ShareError:
        raise
      except Exception as exc:
        if stopped:
          raise ShareError(STOPPED_MESSAGE) from None
        read_error = exc if isinstance(exc, VideoReadError) else exc.__cause__ or exc.__context__
        if isinstance(read_error, VideoReadError):
          if original:
            raise OriginalFailed(f"source {index}: {read_error}") from exc
          raise ShareError("영상 파일을 읽지 못했어요. 다시 시도해 주세요.") from exc
        raise

    check()
    _set(job, phase=PHASE_PROCESSING, message="서버에서 영상을 자르는 중", percent=82)
    async with session.post(f"{server}/api/v1/clips/{clip_id}/finish", headers=headers) as resp:
      if resp.status != 200:
        raise ShareError(_server_message(resp.status, await _json(resp)))
    deadline = time.monotonic() + PROCESS_TIMEOUT_S
    while True:
      await asyncio.sleep(poll_interval)
      check()
      async with session.get(f"{server}/api/v1/clips/{clip_id}/status", headers=headers) as resp:
        status = await _json(resp)
      state = status.get("state")
      if state == "ready":
        check()
        break
      if state == "failed":
        if original:
          raise OriginalFailed(f"server: {status.get('error') or 'failed'}")
        raise ShareError("서버에서 영상을 만들지 못했어요.")
      if time.monotonic() > deadline:
        raise ShareError("서버가 영상을 너무 오래 만들고 있어요. 잠시 뒤 목록에서 확인해 주세요.", keep=True)
      _set(job, percent=min(97, int(job.get("percent") or 82) + 2))
  mark_share(clip_id, shares_path, state="ready")
  _set(job, phase=PHASE_READY, message="링크가 준비됐어요", percent=100, url=url)


async def _discard(server: str, made: dict[str, str], shares_path: str) -> bool:
  """A share that failed after the server made it: ask the server to drop it, then forget it here.

  The local entry and its delete key go only once the server confirms (200, or 404 = already gone).
  Otherwise the entry stays in the list, marked failed, so it can be deleted later. True when it is gone.
  """
  if not made.get("id"):
    return True
  if await _server_delete(server, made["id"], made["deleteKey"]) is None:
    remove_share(made["id"], shares_path)
    return True
  mark_share(made["id"], shares_path, state="failed")
  return False


async def _server_delete(server: str, share_id: str, delete_key: str, timeout: float = 10) -> str | None:
  """Ask the clip server to delete a clip. None when it is surely gone, else why not (for the driver).

  Gone means the server answered for this clip id: {"deleted": id} or a 404 that says {"gone": true}. Any other
  answer (a proxy's 404, a server error, no answer) keeps the delete key so the clip can still be removed.
  """
  try:
    async with ClientSession(timeout=ClientTimeout(total=timeout)) as session:
      async with session.post(f"{server}/api/v1/clips/{share_id}/delete", headers={"X-Delete-Key": delete_key}) as resp:
        status, body = resp.status, await _json(resp)
  except Exception:
    return "공유 서버에 연결하지 못했어요. 인터넷 연결을 확인해 주세요."
  if (status == 200 and body.get("deleted") == share_id) or (status == 404 and body.get("gone") is True):
    return None
  return f"공유 서버가 지우지 않았어요 ({status})."


def _server_message(status: int, body: dict[str, Any]) -> str:
  if status == 403 and "banned" in str(body.get("error") or ""):
    return "관리자가 이 기기의 서버 사용을 막았어요. 관리자에게 문의해 주세요."
  if status == 429:
    return "지금은 공유가 너무 많아요. 잠시 뒤 다시 해 주세요."
  if status == 507:
    return "공유 서버의 저장 공간이 부족해요."
  if status == 413:
    return "영상이나 기록이 너무 커요."
  return f"공유 서버가 요청을 받지 않았어요 ({status})."


# --------------------------------------------------------------------------------------------- routes
def _same_origin_json(request: web.Request) -> None:
  """Share and delete act on the owner's behalf: only Carrot Web's own page may ask (no cross-site form posts)."""
  if request.content_type != "application/json":
    raise web.HTTPForbidden(text="json only")
  origin = request.headers.get("Origin")
  if origin is not None and origin not in (f"http://{request.host}", f"https://{request.host}"):
    raise web.HTTPForbidden(text="origin mismatch")
  if request.headers.get("Sec-Fetch-Site", "same-origin") not in ("same-origin", "none"):
    raise web.HTTPForbidden(text="cross-site request")


async def _body(request: web.Request) -> dict[str, Any]:
  _same_origin_json(request)
  try:
    body = await request.json()
  except Exception as exc:
    raise web.HTTPBadRequest(text="bad json") from exc
  if not isinstance(body, dict):
    raise web.HTTPBadRequest(text="bad json")
  return body


def _number(value: Any) -> float:
  try:
    out = float(value)
  except (TypeError, ValueError, OverflowError) as exc:
    raise web.HTTPBadRequest(text="bad range") from exc
  if out != out or out in (float("inf"), float("-inf")):
    raise web.HTTPBadRequest(text="bad range")
  return out


def _sheet_end(value: Any) -> float | None:
  """Where the share sheet drew the start segment's end (the player's length), when it says so sensibly."""
  if isinstance(value, bool):
    return None
  try:
    out = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return out if math.isfinite(out) and 0 < out <= MAX_PLAYER_S else None


async def api_share_start(request: web.Request) -> web.Response:
  global _job
  body = await _body(request)
  segment = safe_segment(str(body.get("segment") or ""))
  start, end = _number(body.get("start")), _number(body.get("end"))
  job = current_job()
  if job and job.get("phase") not in (PHASE_READY, PHASE_FAILED):
    return web.json_response({"ok": False, "error": "이미 공유를 만드는 중이에요.", "job": job_snapshot(job)}, status=409)
  if is_onroad():
    return web.json_response({"ok": False, "error": "주행 중에는 공유할 수 없어요. P에 세우거나 시동을 끈 뒤 해 주세요."}, status=409)
  _job = {
    "id": uuid.uuid4().hex[:12], "phase": PHASE_BUILDING, "message": "준비 중", "percent": 0, "url": "", "error": "",
    "segment": segment, "start": start, "end": end, "title": one_line(body.get("title"), TITLE_MAX),
    "note": one_line(body.get("note"), NOTE_MAX), "device": device_hash(), "started": time.time(), "updated": time.time(),
    "original": body.get("original", True) is not False, "video": "", "segmentLength": _sheet_end(body.get("segmentLength")),
  }
  task = asyncio.get_running_loop().create_task(run_share(_job))
  _job["_task"] = task
  return web.json_response({"ok": True, "job": job_snapshot(_job)})


async def api_share_job(request: web.Request) -> web.Response:
  return web.json_response({"ok": True, "job": job_snapshot(current_job())})


async def api_share_list(request: web.Request) -> web.Response:
  shares = [public_share(s) for s in reversed(load_shares())][:SHARES_LISTED]
  return web.json_response({"ok": True, "shares": shares})


async def api_share_delete(request: web.Request) -> web.Response:
  body = await _body(request)
  share_id = str(body.get("id") or "")
  if not ID_RE.match(share_id):
    raise web.HTTPBadRequest(text="bad id")
  entry = next((s for s in load_shares() if s.get("id") == share_id), None)
  if entry is None:
    return web.json_response({"ok": False, "error": "목록에 없는 공유예요."}, status=404)
  problem = await _server_delete(share_server_url(), share_id, str(entry.get("deleteKey") or ""), timeout=15)
  if problem:
    return web.json_response({"ok": False, "error": problem}, status=502)
  remove_share(share_id)
  return web.json_response({"ok": True})


def register(app: web.Application) -> None:
  app.router.add_post("/api/dashcam/share/start", api_share_start)
  app.router.add_get("/api/dashcam/share/job", api_share_job)
  app.router.add_get("/api/dashcam/share/list", api_share_list)
  app.router.add_post("/api/dashcam/share/delete", api_share_delete)
