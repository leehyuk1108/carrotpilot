"""Bounded local IPC; the USB owner never executes on modeld's realtime thread."""
import json
from concurrent.futures import Future, InvalidStateError
import os
from pathlib import Path
import select
import socket
import struct
import time
import threading

import numpy as np

from openpilot.selfdrive.modeld.jetlink import VENDOR  # noqa: F401
from openpilot.common.jetlink_status import badge  # noqa: F401
from openpilot.common import jetson_models
from jetlink.spec import ModelSpec
from openpilot.selfdrive.modeld.jetlink.contracts import DEFAULT_SPEC, contract_id, validate_model_spec
from openpilot.selfdrive.modeld.jetlink.inputs import finite

SPEC = DEFAULT_SPEC
SOCKET = '/dev/shm/carrot-jetlink.sock'
STATUS = Path('/dev/shm/carrot-jetlink.json')
FAULT = Path('/dev/shm/carrot-jetlink-fault')
FAULT_HOLD_SECONDS = 5.
REQUEST = struct.Struct('<IIQ')  # frame, flags, source sof
RESET, WANT_HIDDEN = 1, 2  # flags
# For a navigation model on a V3 Jetson, when jetlinkd says bytes_map: the 59 floats alone, and the road map only when it is another
# one (NEW_MAP), in bytes as the Jetson gets it. As floats it was 262 of the 655 KB of every frame, and jetlinkd checked it anew.
SPLIT_MAP, NEW_MAP = 4, 8
SCALARS, GUIDANCE, MAP_PIXELS = 12, 47, 256 * 256
VALUES = (SCALARS + GUIDANCE) * 4  # bytes
REPLY = struct.Struct('<I3I')
MAX_PACKET = 1 << 20


def read_exact(sock, size, deadline=None):
  result = bytearray(size)
  read_into(sock, memoryview(result), deadline)
  return result


def receive(sock, deadline=None):
  size, = struct.unpack('<I', read_exact(sock, 4, deadline))
  if not 0 < size <= MAX_PACKET:
    raise ValueError('invalid IPC packet size')
  try:
    return read_exact(sock, size, deadline)
  except TimeoutError:
    raise ConnectionError('IPC payload timed out') from None


def send_parts(sock, *parts, deadline=None):
  """Send one existing wire-format packet without concatenating image buffers."""
  views = [memoryview(part).cast('B') for part in parts]
  size = sum(part.nbytes for part in views)
  if not 0 < size <= MAX_PACKET:
    raise ValueError('invalid IPC packet size')
  views.insert(0, memoryview(struct.pack('<I', size)))
  while views:
    if deadline is not None:
      remaining = deadline - time.monotonic()
      if remaining <= 0:
        raise TimeoutError('IPC send deadline exceeded')
      sock.settimeout(remaining)
    if hasattr(sock, 'sendmsg'):
      sent = sock.sendmsg(views)
    else:
      sent = sock.send(views[0])
    if sent <= 0:
      raise ConnectionError('IPC disconnected during send')
    while views and sent >= views[0].nbytes:
      sent -= views.pop(0).nbytes
    if sent:
      views[0] = views[0][sent:]


def send(sock, data):
  send_parts(sock, data)


class PacketReader:
  """Reuse bounded receive storage; a returned view lasts until the next read."""
  def __init__(self, capacity):
    if not 0 < capacity <= MAX_PACKET:
      raise ValueError('invalid IPC receive capacity')
    self.header = bytearray(4)
    self.payload = bytearray(capacity)
    self.got = 0  # bytes of a packet that poll() has begun to read

  def poll(self, sock, wait=0.):
    """Read what comes within `wait` seconds. True once the packet is whole; a part of one is kept for the next call."""
    deadline = time.monotonic() + wait
    while True:
      if self.got < 4:
        part = memoryview(self.header)[self.got:]
      else:
        size, = struct.unpack('<I', self.header)
        if not 0 < size <= len(self.payload):
          raise ValueError('invalid IPC packet size')
        if self.got == 4 + size:
          return True
        part = memoryview(self.payload)[self.got - 4:size]
      if not select.select([sock], [], [], max(deadline - time.monotonic(), 0.))[0]:
        return False
      n = sock.recv_into(part)
      if not n:
        raise ConnectionError('IPC disconnected')
      self.got += n

  def take(self):
    """The packet of a poll() that said True."""
    size, self.got = self.got - 4, 0
    return memoryview(self.payload)[:size]

  def receive(self, sock, deadline=None):
    read_into(sock, memoryview(self.header), deadline)
    size, = struct.unpack('<I', self.header)
    if not 0 < size <= len(self.payload):
      raise ValueError('invalid IPC packet size')
    result = memoryview(self.payload)[:size]
    try:
      read_into(sock, result, deadline)
    except TimeoutError:
      raise ConnectionError('IPC payload timed out') from None
    return result


def read_into(sock, result, deadline=None):
  offset = 0
  while offset < result.nbytes:
    if deadline is not None:
      remaining = deadline - time.monotonic()
      if remaining <= 0:
        if offset:
          raise ConnectionError('partial IPC packet timed out')
        raise TimeoutError('IPC deadline exceeded')
      sock.settimeout(remaining)
    try:
      n = sock.recv_into(result[offset:])
    except TimeoutError:
      if offset:
        raise ConnectionError('partial IPC packet timed out') from None
      raise
    if not n:
      raise ConnectionError('IPC disconnected')
    offset += n


def state():
  try:
    value = json.loads(STATUS.read_text())
    if 0 <= time.monotonic() - value['updated'] < 3:
      return value
  except (OSError, ValueError, KeyError, TypeError):
    pass
  return {'state': 'unavailable'}


def validate_spec(spec):
  if spec.to_dict() != SPEC.to_dict():
    raise ValueError('Jetlink model identity or input/output contract mismatch')


def has_map(spec):
  return 'nav_map' in spec.input_shapes and spec.packed_nelem == SCALARS + MAP_PIXELS + GUIDANCE


def fault_active():
  try:
    return 0 <= time.monotonic() - float(FAULT.read_text()) < FAULT_HOLD_SECONDS
  except (OSError, ValueError):
    return False


class Client:
  can_forget = False  # orin.can_forget
  split_map = False
  map = None  # that jetlinkd has, as in `packed`

  def __init__(self, path=SOCKET, timeout=.15):
    self.timeout = timeout
    self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    self.sock.settimeout(timeout)
    try:
      self.sock.connect(path)
      hello = json.loads(receive(self.sock, time.monotonic() + timeout))
      self.orin_v3 = hello.get('orin_v3') is True
      if self.orin_v3 and not jetson_models.compatible(hello.get('peer')):
        raise ValueError('Missing V3 Orin capability')
      self.spec = validate_model_spec(ModelSpec.from_dict(hello['spec']), orin_v3=self.orin_v3)
      if self.orin_v3:
        approved = jetson_models.read('approved') or {}
        if approved.get('sha') != self.spec.sha256 or approved.get('contract') != contract_id(self.spec):
          raise ValueError('Jetson did not return the approved model')
    except Exception:
      self.sock.close()
      raise
    self.timings = (0, 0, 0)
    self.deadline = 0.
    self.reader = PacketReader(REPLY.size + self.spec.output_nbytes)
    self.split_map = hello.get('bytes_map') is True and self.orin_v3 and has_map(self.spec)
    self.can_forget = hello.get('can_forget') is True and self.orin_v3

  def infer(self, image, packed, frame, reset=False, source_sof=0):
    self.submit(image, packed, frame, reset, source_sof)
    return self.result(frame)

  def submit(self, image, packed, frame, reset=False, source_sof=0, within=None, hidden=False):
    """Send one frame, in at most `within` seconds. The caller may do other work before result().
    hidden: a V3 Jetson sends hidden_state with this frame too, which is zeros otherwise."""
    if image.dtype != np.uint8 or image.shape != self.spec.warped_shape or not image.flags.c_contiguous:
      raise ValueError('invalid warped image')
    if packed.dtype != np.float32 or packed.size != self.spec.packed_nelem or not packed.flags.c_contiguous:
      raise ValueError('invalid recurrent input')
    flags, parts, pixels = (RESET if reset else 0) | (WANT_HIDDEN if hidden else 0), (packed,), self.map
    if self.split_map:
      flat = packed.reshape(-1)
      parts = flat[:SCALARS], flat[-GUIDANCE:]
      flags |= SPLIT_MAP
      if self.map is None or not np.array_equal(flat[SCALARS:-GUIDANCE], self.map):
        pixels = flat[SCALARS:-GUIDANCE].copy()
        if not (pixels.min() >= 0 and pixels.max() <= 255):
          raise ValueError('invalid map input')
        parts += (pixels.astype(np.uint8),)
        flags |= NEW_MAP
    if not all(finite(part) for part in parts[:2]):
      raise ValueError('invalid recurrent input')
    now = time.monotonic()
    self.deadline = now + self.timeout
    self.sock.settimeout(self.timeout)
    send_parts(self.sock, REQUEST.pack(frame, flags, source_sof), image, *parts, deadline=self.deadline if within is None else now + within)
    self.map = pixels

  def ready(self, wait=0.):
    """The whole reply is here."""
    return self.reader.poll(self.sock, max(wait, 0.))

  def result(self, frame, ready=False):
    """ready: for a reply that is ready(), however long ago it was asked for."""
    reply = self.reader.take() if ready else self.reader.receive(self.sock, self.deadline)
    if len(reply) != REPLY.size + self.spec.output_nbytes:
      raise ValueError('invalid inference reply size')
    fid, *self.timings = REPLY.unpack_from(reply)
    if fid != frame:
      raise ValueError('stale inference reply')
    output = np.frombuffer(reply, np.float32, self.spec.output_nelem, REPLY.size).copy()
    if not finite(output):
      raise ValueError('nonfinite inference reply')
    return output

  def close(self):
    self.sock.close()


class ClientConnection:
  """One bounded handshake, without waiting on the camera inference thread."""
  def __init__(self):
    self.future = Future()
    threading.Thread(target=self._connect, args=(self.future,), name='jetlink-connect', daemon=True).start()

  @staticmethod
  def _connect(future):
    client = None
    try:
      # A thread otherwise inherits modeld's realtime scheduling policy.
      if hasattr(os, 'sched_setscheduler'):
        os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
      client = Client()
      future.set_result(client)
    except InvalidStateError:
      if client is not None:
        client.close()  # The join opportunity expired during the handshake.
    except Exception as exc:
      try:
        future.set_exception(exc)
      except InvalidStateError:
        pass

  def close(self):
    if not self.future.cancel():
      try:
        client = self.future.result()
      except Exception:
        return
      client.close()
