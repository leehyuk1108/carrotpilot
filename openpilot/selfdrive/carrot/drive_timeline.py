"""What was shown and done during a drive, one small JSON per one-minute segment, for the logs page.

  python -m openpilot.selfdrive.carrot.drive_timeline <segment dir> <output json> [<segment dir> <output json> ...]

server/features/dashcam/timeline.py starts this at the lowest CPU and I/O priority while the car is off or in P, and
serves the results. It reads only the qlog: selfdriveState (10 Hz) has the alert text exactly as the screen showed it.

Every time is in seconds from the segment's first video frame, which is where the segment's video starts to play.
"""
from __future__ import annotations

import bz2
from collections.abc import Callable
import json
import os
import sys
import time

VERSION = 1            # results of another version are made again
QLOG_NAMES = ("qlog.zst", "qlog.bz2", "qlog")
FRAME_S = 0.05
MERGE_GAP_S = 2.0      # the same alert again within this is one alert
HARD_DECEL = -3.0      # m/s^2, the threshold of the drive report (server/features/dashcam/report.py)
HARD_DECEL_MIN_S = 0.2
SAMPLE_GAP_S = 0.25    # carState comes 10 times a second in a qlog: a longer gap is a break
CHECK_S = 0.5          # how often a running read makes sure that the car is still parked
CAUSE_BEFORE_S, CAUSE_AFTER_S = 1.0, 0.5   # what the driver did around the end of control is why it ended. After it
                       # too: the 10 Hz carState of a qlog shows the pedal a moment later than selfdriveState its effect
LEVELS = {"critical": "critical", "userPrompt": "warn"}
MANUAL, STEERING, ENGAGED = 0, 1, 2
DRIVE_GEARS = {"drive", "low", "sport", "eco", "manumatic", "brake"}


class Stopped(Exception):
  """The car left P."""


def decompress(data: bytes, watch: Callable[[], None] = lambda: None) -> bytes:
  """The log's bytes, of all streams in it; of a file cut off by a power loss, the part that can be read."""
  if data[:4] == b"\x28\xB5\x2F\xFD":
    import zstandard

    def new():
      return zstandard.ZstdDecompressor().decompressobj()
  elif data[:3] == b"BZh":
    new = bz2.BZ2Decompressor
  else:
    return data
  decoder, parts = new(), []
  for start in range(0, len(data), 1 << 16):
    watch()
    chunk = data[start:start + (1 << 16)]
    while chunk:
      try:
        if decoder.eof:
          decoder = new()
        parts.append(decoder.decompress(chunk))
        chunk = decoder.unused_data if decoder.eof else b""
      except Exception:
        return b"".join(parts)
  return b"".join(parts)


def read_events(path: str, watch: Callable[[], None] = lambda: None):
  from openpilot.cereal import log
  with open(path, "rb") as f:
    data = decompress(f.read(), watch)
  try:
    yield from log.Event.read_multiple_bytes(data)
  except Exception:
    return     # the last message of a cut-off log


class Timeline:
  """Collects one segment. Times come in as seconds on the log's clock and leave as seconds into the video."""
  def __init__(self):
    self.first_frame = self.last_frame = None
    self.first = self.last = None
    self.spans: list[list] = []
    self.events: list[dict] = []
    self.enabled: bool | None = None
    self.lat_active = False
    self.shown: dict | None = None
    self.braking: dict | None = None
    self.driver: dict[str, float] = {}     # what the driver did -> when last seen
    self.ended: dict | None = None         # the end of control whose cause is still open

  def add(self, msg) -> None:
    which, t = msg.which(), msg.logMonoTime * 1e-9
    self.first = t if self.first is None else self.first
    self.last = t
    if self.ended is not None and t - self.ended["t"] > CAUSE_AFTER_S:
      self._close_end()
    if which == "qRoadEncodeIdx":
      frame = msg.qRoadEncodeIdx.timestampEof * 1e-9
      if frame <= 0:
        frame = t
      self.first_frame = frame if self.first_frame is None else self.first_frame
      self.last_frame = frame
    elif which == "selfdriveState":
      self._state(t, msg.selfdriveState)
    elif which == "carControl":
      self.lat_active = bool(msg.carControl.latActive)
    elif which == "carState":
      self._car(t, msg.carState)
    elif which == "onroadEvents":
      if any(str(e.name) == "buttonCancel" for e in msg.onroadEvents):
        self.driver["button"] = t
    elif which == "bookmarkButton":
      self.events.append({"t": t, "end": t, "kind": "bookmark"})

  def _state(self, t: float, state) -> None:
    enabled = bool(state.enabled)
    if self.enabled is not None and enabled != self.enabled:
      event = {"t": t, "end": t, "kind": "engage" if enabled else "disengage"}
      self.events.append(event)
      self._close_end()
      if not enabled:
        self.ended = dict(event, event=event, critical=str(state.alertStatus) == "critical")
    self.enabled = enabled
    level = ENGAGED if enabled else STEERING if self.lat_active else MANUAL
    if self.spans and self.spans[-1][2] == level:
      self.spans[-1][1] = t
    else:
      if self.spans:
        self.spans[-1][1] = t
      self.spans.append([t, t, level])

    text = str(state.alertText1).strip()
    if not text or str(state.alertSize) == "none":     # none: selfdrived knows it, the screen does not show it
      self.shown = None
      return
    level_name = LEVELS.get(str(state.alertStatus), "info")
    kind = str(state.alertType).split("/")[0]
    key = (kind or text, level_name)
    if self.shown is None or self.shown["key"] != key:
      again = next((e for e in reversed(self.events) if e.get("key") == key and t - e["end"] <= MERGE_GAP_S), None)
      self.shown = again or {"key": key, "t": t, "kind": "alert", "level": level_name, "type": kind,
                             "text": text, "text2": str(state.alertText2).strip()}
      if again is None:
        self.events.append(self.shown)
    self.shown["end"] = t

  def _close_end(self) -> None:
    if self.ended is None:
      return
    recent = {name for name, at in self.driver.items() if at >= self.ended["t"] - CAUSE_BEFORE_S}
    cause = next((name for name in ("brake", "gear", "button", "gas") if name in recent), "")
    self.ended["event"]["cause"] = cause or ("alert" if self.ended["critical"] else "")
    self.ended = None

  def _car(self, t: float, car) -> None:
    if car.brakePressed:
      self.driver["brake"] = t
    if car.gasPressed:
      self.driver["gas"] = t
    if str(car.gearShifter) not in DRIVE_GEARS:
      self.driver["gear"] = t
    accel = float(car.aEgo)
    if accel <= HARD_DECEL:
      # Pieces of one braking belong together, but bumps of a single sample do not add up to one.
      gap = None if self.braking is None else t - self.braking["end"]
      goes_on = gap is not None and gap <= SAMPLE_GAP_S and self.braking["run"] is not None
      if not goes_on and (gap is None or gap > MERGE_GAP_S or not self.braking["held"]):
        self.braking = {"t": t, "end": t, "kind": "brake", "peak": accel, "driver": False, "run": t, "held": False}
        self.events.append(self.braking)
      elif not goes_on:
        self.braking["run"] = t
      self.braking["held"] = self.braking["held"] or t - self.braking["run"] >= HARD_DECEL_MIN_S - 1e-6
      self.braking["end"] = t
      self.braking["peak"] = min(self.braking["peak"], accel)
      self.braking["driver"] = self.braking["driver"] or bool(car.brakePressed)
    elif self.braking is not None:
      self.braking["run"] = None       # let go in between

  def result(self) -> dict:
    if self.first is None:
      return {"v": VERSION, "duration": 0, "spans": [], "events": []}
    self._close_end()
    zero = self.first if self.first_frame is None else self.first_frame
    end = self.last if self.last_frame is None else self.last_frame + FRAME_S
    duration = max(0.0, end - zero)

    def at(t: float) -> float:
      return round(min(max(t - zero, 0.0), duration), 1)

    spans = [[at(a), at(b), level] for a, b, level in self.spans]
    if spans:     # the state's first and last message are not the video's first and last frame
      spans[0][0], spans[-1][1] = 0.0, round(duration, 1)
    events = []
    for event in self.events:
      if event["kind"] == "brake" and not event["held"]:
        continue
      out = {k: v for k, v in event.items() if k not in ("key", "run", "held") and v not in ("", None)}
      out.update(t=at(event["t"]), end=at(event["end"]))
      if "peak" in out:
        out["peak"] = round(out["peak"], 1)
      events.append(out)
    events.sort(key=lambda e: e["t"])
    return {"v": VERSION, "duration": round(duration, 1), "spans": [s for s in spans if s[1] > s[0]], "events": events}


def segment_timeline(directory: str, watch: Callable[[], None] = lambda: None) -> dict:
  path = next((p for p in (os.path.join(directory, name) for name in QLOG_NAMES) if os.path.isfile(p)), None)
  if path is None:
    raise FileNotFoundError("no qlog")
  timeline = Timeline()
  for msg in read_events(path, watch):
    watch()
    timeline.add(msg)
  if timeline.first is None:
    raise ValueError("nothing in the log")     # not a minute in which nothing came up
  return timeline.result()


def write_json(path: str, data: dict) -> None:
  tmp = f"{path}.tmp{os.getpid()}"
  with open(tmp, "w", encoding="utf-8") as f:
    json.dump(data, f, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
  os.replace(tmp, path)


def lowest_priority() -> None:
  try:
    os.nice(19)
  except OSError:
    pass
  try:     # idle I/O class: ioprio_set(IOPRIO_WHO_PROCESS, this process, IOPRIO_CLASS_IDLE), syscall 30 on arm64
    import ctypes
    if sys.platform == "linux" and os.uname().machine == "aarch64":
      ctypes.CDLL(None, use_errno=True).syscall(30, 1, 0, 3 << 13)
  except Exception:
    pass


def may_run() -> bool:
  """Not while driving. The server asks the same (server/features/dashcam/share.py is_onroad) before it starts this
  process; this ends one that is already running. A flag that is missing or unreadable counts as driving."""
  from openpilot.common.params import Params
  from openpilot.system.manager.parked import web_allowed
  params = Params()

  def written(key: str, value: bytes) -> bool:
    try:
      with open(params.get_param_path(key), "rb") as f:
        return f.read(4) == value
    except OSError:
      return False

  return web_allowed(written("IsOffroad", b"1") and written("IsOnroad", b"0"))


def parked_watch() -> Callable[[], None]:
  checked = time.monotonic()

  def watch() -> None:
    nonlocal checked
    if time.monotonic() - checked >= CHECK_S:
      if not may_run():
        raise Stopped
      checked = time.monotonic()

  return watch


def main(argv: list[str]) -> int:
  lowest_priority()
  for directory, out in zip(argv[::2], argv[1::2], strict=True):
    if not may_run():
      return 3
    try:
      result = segment_timeline(directory, parked_watch())
    except Stopped:
      return 3
    except Exception as e:     # one unreadable log must not hide the rest of the drive, nor be read again every time
      result = {"v": VERSION, "duration": 0, "spans": [], "events": [], "error": f"{type(e).__name__}: {e}"[:200]}
    write_json(out, result)
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
