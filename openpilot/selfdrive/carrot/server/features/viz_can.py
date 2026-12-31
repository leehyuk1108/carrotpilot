"""Data streams for the phone live-view app. The phone renders everything; the comma only forwards data.

/ws/viz      one socket with everything the app needs, multiplexed like /ws/raw_multiplex:
             [len(name)][name utf-8][payload]
             - cereal services as raw Event capnp, read from conflated sockets once per 100 ms tick
               (carState/modelV2/radarState 10 Hz, carControl 5 Hz, selfdriveState 2.5 Hz, carrotMan 2 Hz,
               navInstructionCarrot 2 Hz, carrotNavi 1 Hz, roadMarks 10 Hz and longitudinalPlan 5 Hz only for the
               web's pretty mode, /ws/viz?navi=1; the app smooths lanes).
             - name "vizCan": the CAN batch below.
/ws/viz_can  the CAN batch alone.

CAN batch: the GM frames the live view needs that are not in any cereal service (front-camera object tracks and types,
lead brake/turn lamps, stock lane-marking types, raw radar targets, ACC gap, outside temperature), every 100 ms:

  b'VC' u8 version=2, u16 count (LE), then count x 14-byte records:
  u8 bus, u16 addr LE, u16 age_ms LE, u8 len, data[8] (zero padded; frames longer than 8 bytes are not sent)

CPU (measured on the comma with a stored drive log, 5,100 frames/s): touching every frame through pycapnp costs
3.2 % of one core at 50 ms batches. pack_raw() reads the drained `can` events' capnp bytes directly with a handful of
numpy calls per batch (bus/address of all frames at once, data only for wanted frames): 1.5 % at 50 ms, 0.9 % at the
100 ms used here. Any layout it does not expect falls back to pycapnp.

Wakeups dominate on the comma CPU: an asyncio task that only sleeps 50 ms costs 1.3 % of one core there. So all work
shares one 100 ms tick. After 2 s without any data (car off) the tick slows to 500 ms, CAN is not read at all and only
the latest carState is checked to notice the car starting. The shared raw hub, by
contrast, polls carState at 60 Hz and retries silent services every 10 ms (+3.2 % with the car off).
The clients of /ws/viz and /ws/viz_can are sent to one after the other, as ever. One of /ws/viz?navi=1 has a queue of its own with
the newest of each service: however slow it is, the phone does not wait for it. The time a CAN batch waits there counts as its frames' age.
The kernel alone holds up to 4 MB for a slow connection, half a minute of all this, and what is in there goes out in order: the page fell
behind more and more (measured on the comma: 6 s after 23 s at 100 KB/s, 13 s at 60). So the page says how many messages it has got
("got 123"), and only so much is on its way to it as gets there without waiting; what is newest goes next. For one that has to wait the
big messages are compressed: half as much to send, for 2 % of one core, and only then. A page opened through remote access has such a queue
too, with or without ?navi=1, and gets them compressed all the time: what it is sent goes over the comma's own LTE.
Everything runs only while a client is connected. Read-only: never publishes cereal messages and never sends CAN.
"""
from __future__ import annotations

import asyncio
import functools
import json
import struct
import time
from collections import deque
from pathlib import Path
from typing import Any, Iterable

import numpy as np
from aiohttp import WSMsgType, web

VERSION = 2
INTERVAL_S = 0.1                 # CAN batch period = tick; camera objects come at 25 Hz
TICK_S = 0.1
RETRY_S = 2.0                    # one of OPT_IN_SERVICES that cannot be read rests so long
IDLE_TICK_S = 0.5
IDLE_AFTER_S = 2.0
# Navigation for the web's pretty mode (next turn, distance, road speed limit, arrival):
#   carrotNavi  the Carrot Navi receiver (navigation apps without Navdy sending V2, TMAP Bridge relaying Android Auto).
#               Every message carries the whole route polyline (up to 4,096 points, ~64 KB), so once a second, and
#               only to clients that ask for it with /ws/viz?navi=1 (the pretty mode; not the 3D view or the phone app).
#   carrotMan and navInstructionCarrot are published together. The latter carries the phone's distance even
#   when the turn type has no xDistToTurn. Only the pretty view needs this extra message.
# What is painted on the road and the traffic light, also for the pretty mode only:
#   roadMarks         crosswalks, stop lines, arrows, the lines of the road beside the middle of our lane, which lane of how
#                     many we are in, posts (10 Hz; silent without a Jetson or when it is off). The whole event, as it is.
#                     While somebody looks at them and the car is on, MARKS_WANTED is touched every second: the Jetson works
#                     them out only while that file is fresh (its reader looks at its age).
#   longitudinalPlan  only trafficState and signalObservationColor are used. Sent as it is: the event is about 0.5 KB
#                     (2.6 KB/s here), less work than decoding it and packing the two values for every client.
SERVICE_INTERVALS = {'carState': 0.1, 'modelV2': 0.1, 'radarState': 0.1, 'carControl': 0.2, 'selfdriveState': 0.4,
                     'carrotMan': 0.5, 'navInstructionCarrot': 0.5, 'carrotNavi': 1.0, 'roadMarks': 0.1, 'longitudinalPlan': 0.2}
OPT_IN_SERVICES = frozenset({'carrotNavi', 'navInstructionCarrot', 'roadMarks', 'longitudinalPlan'})
VIZ_KINDS = ('viz', 'viz+navi')
CAN_NAME = 'vizCan'
MARKS_WANTED = Path('/dev/shm/road-marks-wanted')
MARKS_WANTED_S = 1.0
MAX_FRAMES = 4000
# How much may be on its way to a page that says what it has got, in bytes: more while it gets there as fast as ever, less when it has to wait
ROOM_LEAST, ROOM_FIRST, ROOM_MOST, ROOM_STEP = 6_000, 24_000, 60_000, 1_000
WAITS_S = 0.15                   # longer than the fastest way there and back: it waits somewhere
SLOW_S, BIG = 30., 1000          # so long after that, messages of so many bytes are compressed
SILENT_S = 15.                   # a page that says nothing for so long while something is on its way is let go of: it comes back if it can
NAVI, SAME_WAY = 'carrotNavi', 'carrotNavi='     # the second: without the points of the route, which are those of the one before
WANTED: dict[int, frozenset[int]] = {
  # bus 1 (object/camera): lane info 0x350-0x356, camera objects 0x420-0x42C / 0x440-0x44C, radar 0x460-0x47F, LHT 0x135
  1: frozenset(set(range(0x350, 0x357)) | set(range(0x420, 0x42D)) | set(range(0x440, 0x44D)) | set(range(0x460, 0x480)) | {0x135}),
  0: frozenset({0x140, 0x142, 0x3FC, 0x1F5}),   # high beam, lamps, outside air temperature, gear
  2: frozenset({0x510}),                         # ACC time gap / distance
}
ALL_ADDRS = frozenset().union(*WANTED.values())
REC = np.dtype([('bus', 'u1'), ('addr', '<u2'), ('age', '<u2'), ('len', 'u1'), ('dat', 'u1', (8,))])
_WANTED_KEYS = np.array(sorted((src << 32) | a for src, addrs in WANTED.items() for a in addrs), dtype=np.uint64)
_LANE8 = np.arange(8)


def _payload(rec: np.ndarray) -> bytes | None:
  if len(rec) == 0:
    return None
  rec = rec[:MAX_FRAMES]
  return b'VC' + bytes([VERSION]) + struct.pack('<H', len(rec)) + rec.tobytes()


# ---------- reference path (pycapnp) ----------
_FIELDS: tuple[Any, Any, Any] | None = None


def extract(raws: Iterable[bytes], log_module: Any) -> list[tuple[int, list[tuple[int, bytes, int]]]]:
  """Raw `can` events -> [(logMonoTime, [(address, dat, src), ...])] for wanted (bus, address) frames."""
  global _FIELDS
  out = []
  for raw in raws:
    with log_module.Event.from_bytes(raw) as event:
      frames = event.can
      sel = []
      if len(frames):
        if _FIELDS is None:
          fields = frames[0].schema.fields
          _FIELDS = (fields['address'], fields['dat'], fields['src'])
        addr_f, dat_f, src_f = _FIELDS
        for frame in frames:
          address = frame._get_by_field(addr_f)
          if address in ALL_ADDRS:
            src = frame._get_by_field(src_f)
            if address in WANTED.get(src, ()):
              sel.append((address, bytes(frame._get_by_field(dat_f)), src))
      out.append((event.logMonoTime, sel))
  return out


def pack_records(batches: Iterable[Any], now_ns: int) -> bytes | None:
  """[(logMonoTime_ns, [(address, dat, src), ...]), ...] -> wire payload (or None if nothing to send)."""
  rows = []
  for nanos, frames in batches:
    age = max(0, min(65535, (now_ns - int(nanos)) // 1_000_000))
    for address, dat, src in frames:
      if address in WANTED.get(src, ()) and len(dat) <= 8:
        rows.append((src, address, age, len(dat), tuple(bytes(dat).ljust(8, b'\0'))))
  return _payload(np.array(rows, dtype=REC)) if rows else None


# ---------- fast path (direct capnp reads) ----------
_LUT = np.zeros(4 * 2048, dtype=bool)                # (bus << 11 | 11-bit address) -> wanted
for _src, _addrs in WANTED.items():
  _LUT[[(_src << 11) | a for a in _addrs]] = True
_Q = struct.Struct('<Q')


def _s30(v: int) -> int:
  return v - (1 << 30) if v & (1 << 29) else v


def _can_list(raw: bytes) -> tuple[int, int, int] | None:
  """Single-segment `can` Event whose List(CanData) has 1 data + 1 pointer word per element
  -> (logMonoTime, first element word, count), else None."""
  if len(raw) < 24 or len(raw) % 8 or raw[0:4] != b'\0\0\0\0':
    return None
  nwords = (len(raw) - 8) // 8
  if int.from_bytes(raw[4:8], 'little') != nwords:
    return None
  root = _Q.unpack_from(raw, 8)[0]
  if root & 3 != 0:
    return None
  ev = 1 + _s30((root & 0xFFFFFFFF) >> 2)
  ev_dw = (root >> 32) & 0xFFFF
  pi = ev + ev_dw                                   # union payload (List(CanData)) is pointer slot 0
  if ev_dw < 1 or pi >= nwords:
    return None
  log_mono = _Q.unpack_from(raw, 8 + 8 * ev)[0]
  lp = _Q.unpack_from(raw, 8 + 8 * pi)[0]
  if lp == 0:
    return log_mono, 0, 0
  if lp & 3 != 1 or ((lp >> 32) & 7) != 7:          # list of inline composite structs
    return None
  tag_i = pi + 1 + _s30((lp & 0xFFFFFFFF) >> 2)
  if not 0 <= tag_i < nwords:
    return None
  tag = _Q.unpack_from(raw, 8 + 8 * tag_i)[0]
  count = _s30((tag & 0xFFFFFFFF) >> 2)
  if count < 0 or (tag >> 32) != 0x0001_0001 or tag_i + 1 + 2 * count > nwords:
    return None
  return log_mono, tag_i + 1, count


def pack_raw_fast(raws: list[bytes], now_ns: int) -> tuple[bool, bytes | None]:
  """-> (ok, payload). ok=False means an unexpected layout: use the pycapnp path for this batch."""
  starts, counts, ages = [], [], []
  base = 0
  for raw in raws:
    head = _can_list(raw)
    if head is None:
      return False, None
    log_mono, first, count = head
    if count:
      starts.append(base + 1 + first)               # +1: the segment-table word in front of each message
      counts.append(count)
      ages.append(max(0, min(65535, (now_ns - log_mono) // 1_000_000)))
    base += len(raw) // 8
  if not counts:
    return True, None
  joined = b''.join(raws)
  words = np.frombuffer(joined, dtype='<u8')
  blk = np.concatenate([words[st:st + 2 * c] for st, c in zip(starts, counts)])
  w16 = blk.view('<u2').reshape(-1, 8)              # per frame: addr lo/hi, busTime, src | dat pointer (4 x u16)
  addr, src = w16[:, 0], w16[:, 3] & 0xFF
  hit = (w16[:, 1] == 0) & (addr < 2048) & (src < 4)
  hit[hit] = _LUT[(src[hit] << 11) | addr[hit]]
  hits = np.flatnonzero(hit)
  if len(hits) == 0:
    return True, None
  cum = np.cumsum(counts)
  msg = np.searchsorted(cum, hits, side='right')
  local = hits - (cum - counts)[msg]
  dp_i = np.asarray(starts)[msg] + 2 * local + 1     # absolute word index of each hit's dat pointer
  dp = blk[2 * hits + 1]
  null = dp == 0
  if not np.all(null | (((dp & np.uint64(3)) == 1) & (((dp >> np.uint64(32)) & np.uint64(7)) == 2))):
    return False, None
  off = ((dp & np.uint64(0xFFFFFFFF)) >> np.uint64(2)).astype(np.int64)
  off -= (off >= (1 << 29)) * (1 << 30)
  n = np.where(null, 0, (dp >> np.uint64(35)).astype(np.int64))
  start = (dp_i + 1 + off) * 8
  if np.any(~null & ((start < 0) | (start + n > len(joined)))):
    return False, None
  keep = n <= 8
  if not keep.all():
    hits, start, n, msg = hits[keep], start[keep], n[keep], msg[keep]
  buf = np.frombuffer(joined, dtype=np.uint8)
  dat = buf[np.minimum(start[:, None] + _LANE8, len(buf) - 1)]
  dat[_LANE8[None, :] >= n[:, None]] = 0
  rec = np.empty(len(n), dtype=REC)
  rec['bus'] = src[hits]; rec['addr'] = addr[hits]; rec['len'] = n
  rec['age'] = np.asarray(ages)[msg]
  rec['dat'] = dat
  return True, _payload(rec)


def pack_raw(raws: list[bytes], log_module: Any, now_ns: int) -> bytes | None:
  ok, payload = pack_raw_fast(raws, now_ns)
  return payload if ok else pack_records(extract(raws, log_module), now_ns)


def _release(sock: Any) -> None:
  """msgq SubSocket has no close(); dropping the last reference frees it. Call close() only where it exists."""
  close = getattr(sock, 'close', None)
  if close is not None:
    try:
      close()
    except Exception:
      pass


def _want_marks() -> None:
  try:
    MARKS_WANTED.touch()
  except OSError:
    pass


def mux(name: str, payload: bytes) -> bytes:
  raw = name.encode()
  return bytes([len(raw)]) + raw + payload


_CAN_AT = len(mux(CAN_NAME, b'VC' + bytes([VERSION]))) + 2     # where the records of a multiplexed CAN batch begin


def _older(data: bytes, ms: int) -> bytes:
  """A multiplexed CAN batch that has waited so long: its frames are as much older."""
  if ms <= 0:
    return data
  out = bytearray(data)
  rec = np.frombuffer(out, dtype=REC, offset=_CAN_AT)
  rec['age'] = np.minimum(rec['age'].astype(np.int64) + ms, 65535)
  return bytes(out)


@functools.lru_cache(maxsize=2)
def _without_way(payload: bytes, log: Any) -> tuple[Any, bytes] | None:
  """Of a carrotNavi event: which route it has, and the event without the points of it. None: there are none, or few"""
  with log.Event.from_bytes(payload) as event:
    route = event.carrotNavi.route
    points, n = route.polyline, len(route.polyline)
    if n < 64 or not event.valid:
      return None
    some = tuple((points[i].latitude, points[i].longitude) for i in (j * (n - 1) // 63 for j in range(64)))
    lean = event.as_builder()
    lean.carrotNavi.route.init('polyline', 0)
    return (n, route.totalDistanceM, some), lean.as_reader().as_builder().to_bytes()      # copied once more: without the hole they leave


class _Outbox:
  """What waits for one web client. Its connection may be slow: then it gets the newest of each service, and nobody else waits for it."""

  def __init__(self, ws: Any, failed: Any, squeeze: int = 0, log: Any = None, sparing: bool = False) -> None:
    self.log, self.way = log, None                                # the route it has
    self.ws, self.failed, self.squeeze = ws, failed, squeeze      # squeeze: as deflate's window was agreed upon, 0: it cannot
    self.waiting: dict[str, tuple[bytes, float]] = {}      # and since when
    self.ready = asyncio.Event()
    # what is on its way: how manieth it is, when it was sent and its size. told: the page says what it has got (an older one does not)
    self.told, self.count, self.sent, self.away = False, 0, deque(), 0
    self.room, self.fastest, self.less = float(ROOM_FIRST), float('inf'), 0
    # sparing: compressed however fast it is, and never more on its way than there is room for, also before the page's first word
    self.sparing, self.slow = sparing, float('inf') if sparing else -SLOW_S
    self.free = asyncio.Event()
    self.task = asyncio.create_task(self._run())

  def got(self, count: int) -> None:
    """The page has got so many of them."""
    self.told, took, now, away = True, None, time.monotonic(), self.away
    while self.sent and self.sent[0][0] <= count:
      number, when, size = self.sent.popleft()
      self.away -= size
      took = now - when
    if took is not None:
      self.fastest = min(took, self.fastest * 1.002)         # it may get slower for good
      if took < self.fastest + WAITS_S:
        if away > self.room * .5:                            # as much as that is of use
          self.room = min(self.room + ROOM_STEP, ROOM_MOST)
      elif number > self.less:                               # once for all that is on its way now
        self.room, self.less, self.slow = max(self.room * .6, ROOM_LEAST), self.count, max(self.slow, now)
    self.free.set()

  def put(self, name: str, data: bytes) -> None:
    self.waiting[name] = data, time.monotonic()      # one that still waits keeps its place in the queue
    self.ready.set()

  def _lean(self, name: str, data: bytes) -> tuple[bytes, Any]:
    """What is sent for it: of a route it has already not the points again. And which route it has then"""
    if name != NAVI or not self.told or self.log is None:
      return data, self.way
    try:
      found = _without_way(data[1 + len(name):], self.log)
    except Exception:                                # one it cannot read goes as it is
      return data, self.way
    if found is None or found[0] != self.way:
      return data, found and found[0]
    return mux(SAME_WAY, found[1]), self.way

  async def _run(self) -> None:
    try:
      while True:
        await self.ready.wait()
        while self.waiting:
          name = next(iter(self.waiting))
          while (self.told or self.sparing) and self.away and self.away + len(self._lean(name, self.waiting[name][0])[0]) > self.room:
            self.free.clear()
            await asyncio.wait_for(self.free.wait(), SILENT_S)
          data, since = self.waiting.pop(name)
          if name == 'roadMarks' and not self.told:  # a page from before lanes began and ended would draw them all along: it has the model's
            continue
          data, self.way = self._lean(name, data)
          if name == CAN_NAME:                       # the other services carry the time they were made; here only the age tells it
            data = _older(data, int((time.monotonic() - since) * 1000))
          self.count += 1
          self.sent.append((self.count, time.monotonic(), len(data)))
          self.away += len(data)
          if not self.told and len(self.sent) > 1000:        # nobody counts them
            self.away -= self.sent.popleft()[2]
          if self.squeeze and len(data) >= BIG and time.monotonic() < self.slow + SLOW_S:
            await self.ws.send_bytes(data, self.squeeze)
          else:
            await self.ws.send_bytes(data)
        self.ready.clear()
    except TimeoutError:
      closing = asyncio.create_task(self.ws.close())
      _closing.add(closing)
      closing.add_done_callback(_closing.discard)
      self.failed(self.ws)
    except Exception:
      self.failed(self.ws)


_closing: set[asyncio.Task] = set()                  # held until they are done


class VizHub:
  """One poll loop shared by all live-view clients; it exists only while a client is connected."""

  def __init__(self, messaging: Any = None, log_module: Any = None) -> None:
    # ws -> 'viz' (services + CAN) | 'viz+navi' (also OPT_IN_SERVICES) | 'can' (CAN batch only)
    self.clients: dict[Any, str] = {}
    self.outboxes: dict[Any, _Outbox] = {}           # of the 'viz+navi' ones and those that come through remote access
    self.task: asyncio.Task | None = None
    self._messaging, self._log = messaging, log_module

  def _log_module(self) -> Any:
    if self._log is None:
      try:
        from openpilot.cereal import log
        self._log = log
      except Exception:                              # the loop says so
        return None
    return self._log

  async def register(self, ws: Any, kind: str, squeeze: int = 0, remote: bool = False) -> None:
    self.unregister(ws)
    self.clients[ws] = kind
    if kind == 'viz+navi' or remote:
      self.outboxes[ws] = _Outbox(ws, self.unregister, squeeze, self._log_module(), remote)
    if self.task is None or self.task.done():
      self.task = asyncio.create_task(self._loop())

  def unregister(self, ws: Any) -> None:
    self.clients.pop(ws, None)
    outbox = self.outboxes.pop(ws, None)
    if outbox is not None:
      outbox.task.cancel()

  def heard(self, ws: Any, text: str) -> None:
    """"got 123" from a page: so many messages have come there."""
    word, _, count = text[:32].partition(' ')
    if word == 'got' and count.isascii() and count.isdigit() and ws in self.outboxes:
      self.outboxes[ws].got(int(count))

  async def _send(self, kinds: tuple[str, ...], name: str, data: bytes) -> None:
    for ws, k in list(self.clients.items()):
      if k not in kinds:
        continue
      if ws.closed:
        self.unregister(ws)
        continue
      outbox = self.outboxes.get(ws)
      if outbox is not None:
        outbox.put(name, data)
        continue
      try:
        await ws.send_bytes(data)
      except Exception:
        self.unregister(ws)

  @staticmethod
  def _read(messaging: Any, socks: dict[str, Any], svc: str) -> bytes | None:
    sock = socks.get(svc)
    if sock is None:
      sock = socks[svc] = messaging.sub_sock(svc, conflate=True)
    return sock.receive(non_blocking=True)

  async def _loop(self) -> None:
    messaging, log = self._messaging, self._log
    if messaging is None:
      import openpilot.cereal.messaging as messaging
    if log is None:
      from openpilot.cereal import log
    socks: dict[str, Any] = {}
    next_read: dict[str, float] = {}
    failed: set[str] = set()
    can_sock = None
    last_data = time.monotonic()
    next_want = 0.0
    try:
      while self.clients:
        now = time.monotonic()
        idle = now - last_data > IDLE_AFTER_S
        got = False
        want_services = any(k in VIZ_KINDS for k in self.clients.values())
        want_navi = any(k == 'viz+navi' for k in self.clients.values())
        for svc, interval in SERVICE_INTERVALS.items():
          # car off: only the latest carState is checked (cheap, conflated) to notice the car starting
          if (not want_services and svc != 'carState') or (idle and svc != 'carState') or now < next_read.get(svc, 0.0):
            continue
          if svc in OPT_IN_SERVICES and not want_navi:
            continue
          next_read[svc] = now + interval - 0.02       # fixed cadence even when the service is silent
          try:
            payload = self._read(messaging, socks, svc)
          except Exception as error:
            if svc not in OPT_IN_SERVICES:
              raise
            if svc not in failed:
              failed.add(svc)
              print(f"[viz] {svc}: {error!r}, tried again every {RETRY_S:g} s")
            if svc in socks:
              _release(socks.pop(svc))                 # let go of it here: no other name may hold it on
            next_read[svc] = now + RETRY_S             # it rests a while; the phone's own services and CAN go on
            continue
          if payload:
            got = True
            if want_services:
              await self._send(('viz+navi',) if svc in OPT_IN_SERVICES else VIZ_KINDS, svc, mux(svc, payload))
        if idle and not got:
          if can_sock is not None:                     # stop reading CAN entirely while the car is off
            _release(can_sock); can_sock = None
        else:
          if can_sock is None:
            can_sock = messaging.sub_sock('can', conflate=False)
          raws = messaging.drain_sock_raw(can_sock)
          payload = pack_raw(raws, log, time.monotonic_ns()) if raws else None
          if payload:
            got = True
            await self._send(('can',), CAN_NAME, payload)
            await self._send(VIZ_KINDS, CAN_NAME, mux(CAN_NAME, payload))
        if got:
          last_data = now
          if want_navi and now >= next_want:           # somebody looks at the road marks, and the car is on
            next_want = now + MARKS_WANTED_S
            _want_marks()
        tick = IDLE_TICK_S if now - last_data > IDLE_AFTER_S else TICK_S
        await asyncio.sleep(max(0.005, tick - (time.monotonic() - now)))
    finally:
      for sock in [can_sock, *socks.values()]:
        if sock is not None:
          _release(sock)
      socks.clear(); can_sock = None


def _on_demand(ws: Any) -> int:
  """Of a connection that agreed to compress: from now on only what is asked for is. Returns with which window, 0 if it cannot."""
  writer = getattr(ws, '_writer', None)
  if not getattr(ws, 'compress', 0) or not getattr(writer, 'compress', 0):
    return 0
  window, writer.compress = writer.compress, 0
  return window


def _is_remote(request: web.Request) -> bool:
  return bool(request.get('carrot_remote'))          # remote_gate.py says so of every request that came through the tunnel


async def _serve(request: web.Request, kind: str, hello: dict) -> web.WebSocketResponse:
  hub: VizHub = request.app['viz_hub']
  remote = _is_remote(request)
  ws = web.WebSocketResponse(heartbeat=20, compress=kind == 'viz+navi' or remote)
  await ws.prepare(request)
  await ws.send_str(json.dumps(hello))
  await hub.register(ws, kind, _on_demand(ws), remote)
  try:
    async for msg in ws:
      if msg.type in (WSMsgType.CLOSE, WSMsgType.CLOSING, WSMsgType.ERROR):
        break
      if msg.type == WSMsgType.TEXT:
        hub.heard(ws, msg.data)
  finally:
    hub.unregister(ws)
  return ws


async def ws_viz(request: web.Request) -> web.WebSocketResponse:
  navi = request.query.get('navi') == '1'
  services = {k: v for k, v in SERVICE_INTERVALS.items() if navi or k not in OPT_IN_SERVICES}
  return await _serve(request, 'viz+navi' if navi else 'viz', {'type': 'hello', 'stream': 'viz', 'version': 1, 'services': services,
                                                              'got': navi or _is_remote(request), 'can': CAN_NAME, 'canVersion': VERSION,
                                                              'canIntervalMs': int(INTERVAL_S * 1000)})


async def ws_viz_can(request: web.Request) -> web.WebSocketResponse:
  return await _serve(request, 'can', {'type': 'hello', 'stream': 'viz_can', 'version': VERSION, 'intervalMs': int(INTERVAL_S * 1000)})


def register(app: web.Application) -> None:
  app['viz_hub'] = VizHub()
  app.router.add_get('/ws/viz', ws_viz)
  app.router.add_get('/ws/viz_can', ws_viz_can)
