"""Bluetooth link straight to the phone, standing in for the Navdy HUD (the HUD broke on 2026-12-09).

The phone's Wayon Navdy Bridge (com.wayon.navdybridge) keeps an RFCOMM server open under the Navdy phone/display
UUID and treats whoever connects as the HUD: it sends its device info, the clock, the latest guidance and music, then
every guidance, road-limit, camera, section, lane and model-navigation frame TMAP and Naver give it. The comma connects
to that server over the existing bond (never pairs on its own: an unbonded address is refused before any query) and keeps the HUD's side of the conversation in
PhoneHud (phone_hud.py), so the bridge loop and every consumer of the Navdy feedback stay as they were.
"""
from __future__ import annotations

import json
from pathlib import Path
import re
import select
import socket
import subprocess
import threading
import time

from openpilot.selfdrive.navdy.phone_protocol import FrameReader, ProtocolError, parse_event

NAVDY_PHONE_UUID = '1992b7d7-c9b9-4f4f-aa7f-9fe33d95851e'
CONFIG_PATH = Path('/data/navdy/phone.json')
MAC_PATTERN = re.compile(r'(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}')
# Linux values; macOS Python has no AF_BLUETOOTH, so the Mac tests can still build the call.
AF_BLUETOOTH = getattr(socket, 'AF_BLUETOOTH', 31)
BTPROTO_RFCOMM = getattr(socket, 'BTPROTO_RFCOMM', 3)
SOL_BLUETOOTH = 274
BT_SECURITY = 4
BT_SECURITY_MEDIUM = 2
SDP_TIMEOUT = 8.0
CONNECT_TIMEOUT = 8.0
# The phone pings every 10 s (NavdyTransport heartbeat); a link that has said nothing for longer than this is gone.
SILENCE_LIMIT = 25.0
RETRY_DELAYS = (2.0, 4.0, 8.0, 10.0)
RECV_SIZE = 65536


def service_channel(text, uuid=NAVDY_PHONE_UUID):
  """The single RFCOMM channel of the record carrying this service UUID in `sdptool browse` output, else an error."""
  matches = []
  for block in re.split(r'(?=Service Name:|Service RecHandle:)', text):
    if uuid not in block.lower():
      continue
    channels = re.findall(r'Channel:\s*(\d+)', block)
    if len(channels) != 1:
      raise ValueError('Ambiguous Navdy phone service')
    matches.append(int(channels[0]))
  matches = sorted(set(matches))
  if len(matches) != 1 or not 1 <= matches[0] <= 30:
    raise ConnectionError('Navdy phone service not advertised')
  return matches[0]


def bonded(info) -> bool:
  """BlueZ holds a link key for the device: Paired yes and, where `bluetoothctl info` reports it, Bonded yes."""
  if not re.search(r'^\s*Paired: yes\s*$', info, re.MULTILINE):
    return False
  line = re.search(r'^\s*Bonded: (yes|no)\s*$', info, re.MULTILINE)
  return line is None or line[1] == 'yes'


def phone_class(info) -> bool:
  """The Class of Device names a phone (major class 2) even where BlueZ gives no Icon; Carrot Web uses the same test."""
  line = re.search(r'^\s*Class: (0x[0-9a-fA-F]+)\b', info, re.MULTILINE)   # BlueZ 5.72: 'Class: 0x005a020c (5898764)'
  return line is not None and (int(line[1], 16) >> 8) & 0x1f == 2


def phone_candidates(command=subprocess.run):
  """Bonded devices that may run the phone bridge, as (listing the Navdy phone service, other bonded phones).

  BlueZ lists the UUIDs it found in the device's last service search, which may predate the bridge app's service, so a
  bonded phone without the UUID is still worth a fresh SDP query. The Navdy display itself never counts."""
  listing = command(['bluetoothctl', 'devices', 'Paired'], capture_output=True, text=True, timeout=3, check=True).stdout
  advertised, phones = [], []
  for address in sorted({address.upper() for address in MAC_PATTERN.findall(listing)}):
    info = command(['bluetoothctl', 'info', address], capture_output=True, text=True, timeout=3, check=True).stdout
    if not bonded(info) or re.search(r'^\s*Name: .*navdy', info, re.MULTILINE | re.IGNORECASE):
      continue
    if NAVDY_PHONE_UUID in info.lower():
      advertised.append(address)
    elif re.search(r'^\s*Icon: phone\s*$', info, re.MULTILINE) or phone_class(info):
      phones.append(address)
  return advertised, phones


def configured_phone(path=CONFIG_PATH):
  """An explicit phone address from /data/navdy/phone.json ({"peer": "AA:BB:..."}), else None (auto-detect)."""
  try:
    with path.open('rb') as stream:
      raw = stream.read(4097)
  except FileNotFoundError:
    return None
  if len(raw) > 4096:
    raise ValueError('Navdy phone config exceeds bound')
  value = json.loads(raw)
  peer = value.get('peer') if isinstance(value, dict) else None
  if not isinstance(peer, str) or not MAC_PATTERN.fullmatch(peer):
    raise ValueError('Navdy phone config needs an exact paired address')
  return peer.upper()


class PhoneLink:
  """Owns the RFCOMM socket to the phone on a background thread and feeds every received event to `hud`.

  `hud` is a PhoneHud: hud.receive(event) for each frame, hud.outgoing() for frames to send back (the model
  navigation challenge), hud.tick() on every pass of the loop, hud.link_changed(connected) on connect and drop."""
  def __init__(self, hud, *, config=CONFIG_PATH, command=subprocess.run, socket_factory=socket.socket,
               monotonic=time.monotonic, log=None):
    self.hud = hud
    self.config = config
    self.command = command
    self.socket_factory = socket_factory
    self.monotonic = monotonic
    self.log = log or (lambda *args, **kwargs: None)
    self.lock = threading.Lock()
    self.stop_event = threading.Event()
    self.thread = None
    self.conn = None
    self.peer = None
    self.connected_at = None
    self.last_rx = None
    self.state = 'idle'
    self.reason = ''
    self.failures = 0
    self.frames = 0
    self.bytes = 0

  # --- lifecycle ---
  def start(self):
    if self.thread is None:
      self.thread = threading.Thread(target=self._run, name='navdy-phone-link', daemon=True)
      self.thread.start()

  def close(self):
    self.stop_event.set()
    self._drop('stopped')
    if self.thread is not None:
      self.thread.join(timeout=3)
      self.thread = None

  def connected(self):
    with self.lock:
      return self.conn is not None

  def status(self):
    with self.lock:
      now = self.monotonic()
      return {'state': self.state, 'reason': self.reason, 'connected': self.conn is not None,
              'peer': self.peer if self.conn is not None else None,   # which phone, for Carrot Web's phone list
              'connectedFor': round(now - self.connected_at, 1) if self.conn is not None and self.connected_at else None,
              'lastRxAge': round(now - self.last_rx, 2) if self.last_rx is not None else None,
              'frames': self.frames, 'bytes': self.bytes, 'failures': self.failures}

  # --- worker ---
  def _run(self):
    while not self.stop_event.is_set():
      try:
        self._connect()
        self.failures = 0
        self._serve()
      except Exception as error:   # every failure (BlueZ, socket, protocol) ends in a retry, never in a dead thread
        self.failures += 1
        self._drop(_reason(error))
      else:
        self._drop('stopped')   # _serve only returns once close() asked it to
      if self.stop_event.is_set():
        break
      self.stop_event.wait(RETRY_DELAYS[min(self.failures, len(RETRY_DELAYS)) - 1] if self.failures else RETRY_DELAYS[0])

  def _set_state(self, state, reason=''):
    with self.lock:
      self.state, self.reason = state, reason

  def _command(self, *args, timeout):
    return self.command(list(args), capture_output=True, text=True, timeout=timeout, check=True).stdout

  def _find(self):
    """(address, RFCOMM channel) of the one bonded phone serving the Navdy phone service. Never pairs."""
    configured = configured_phone(self.config)
    if configured is not None:
      # An address in phone.json still has to be bonded already: connecting with BT_SECURITY_MEDIUM to an unbonded
      # device would start a pairing, and the socket's security option cannot tell the two apart afterwards.
      if not bonded(self._command('bluetoothctl', 'info', configured, timeout=3)):
        raise ConnectionError('phone_not_paired')
      candidates = [configured]
    else:
      advertised, phones = phone_candidates(self.command)
      # The cached UUIDs only order the search: they may be stale on one phone while another serves the bridge now.
      # Every bonded phone is asked; two that serve it are refused (name one in phone.json), not guessed.
      candidates = advertised + [peer for peer in phones if peer not in advertised]
      if not candidates:
        raise ConnectionError('no_paired_phone')
    self._set_state('sdp')
    found, error = [], None
    for peer in candidates:
      if self.stop_event.is_set():
        raise ConnectionError('stopped')
      try:
        found.append((peer, service_channel(self._command('sdptool', 'browse', peer, timeout=SDP_TIMEOUT))))
      except (subprocess.SubprocessError, ConnectionError, ValueError) as failure:
        error = failure
    if len(found) > 1:
      raise ConnectionError('ambiguous_phone')
    if not found:
      raise error
    return found[0]

  def _connect(self):
    self._set_state('finding_phone')
    peer, channel = self._find()
    if self.stop_event.is_set():
      raise ConnectionError('stopped')   # close() returned during the SDP query: no new RFCOMM attempt
    self.peer = peer
    self._set_state('connecting')
    conn = self.socket_factory(AF_BLUETOOTH, socket.SOCK_STREAM, BTPROTO_RFCOMM)
    try:
      # Authenticated and encrypted with the bond's link key (_find made sure there is one).
      conn.setsockopt(SOL_BLUETOOTH, BT_SECURITY, bytes([BT_SECURITY_MEDIUM, 0]))
      conn.settimeout(CONNECT_TIMEOUT)
      conn.connect((peer, channel))
      if conn.getsockopt(SOL_BLUETOOTH, BT_SECURITY, 2)[0] < BT_SECURITY_MEDIUM:
        raise ConnectionError('phone_link_not_encrypted')
      conn.setblocking(False)
      with self.lock:
        if self.stop_event.is_set():
          # close() ran while this connect was in flight; it found no socket to close, so this one is ours to close.
          raise ConnectionError('stopped')
        self.conn = conn
        self.connected_at = self.last_rx = self.monotonic()
        self.state, self.reason = 'connected', ''
        self.hud.link_changed(True)   # under the link lock, so a concurrent _drop's link_changed(False) comes after
    except Exception:
      conn.close()
      raise
    self.log('phone_link_connected', channel=channel)

  def _serve(self):
    reader = FrameReader()
    with self.lock:
      conn = self.conn
    while not self.stop_event.is_set():
      now = self.monotonic()
      self._flush(conn)
      self.hud.tick()
      if now - self.last_rx > SILENCE_LIMIT:
        raise TimeoutError('phone_link_silent')
      readable, _, _ = select.select([conn], [], [], 0.1)
      if not readable:
        continue
      data = conn.recv(RECV_SIZE)
      if not data:
        raise ConnectionError('phone_link_closed')
      now = self.monotonic()
      self.last_rx = now
      self.bytes += len(data)
      for body in reader.feed(data):
        self.frames += 1
        try:
          event = parse_event(body)
        except ProtocolError:
          continue   # one malformed frame is skipped; a broken stream (bad marker/size) already raised
        self.hud.receive(event)

  def _flush(self, conn):
    for frame in self.hud.outgoing():
      view = memoryview(frame)
      deadline = self.monotonic() + 2.0
      while view:
        if self.monotonic() > deadline:
          raise TimeoutError('phone_link_write_timeout')
        _, writable, _ = select.select([], [conn], [], 0.2)
        if writable:
          sent = conn.send(view)
          view = view[sent:]

  def _drop(self, reason):
    if self.stop_event.is_set():
      reason = 'stopped'   # whatever the worker hit while closing is the close itself
    with self.lock:
      conn, self.conn = self.conn, None
      self.connected_at = None
      self.state, self.reason = ('stopped' if reason == 'stopped' else 'retrying'), reason
      if conn is not None:
        self.hud.link_changed(False)   # first: from here on the HUD refuses ACKs (PhoneHud.ack)
    if conn is not None:
      try:
        conn.close()
      except OSError:
        pass
      self.log('phone_link_dropped', reason=reason)


PUBLIC_REASONS = {'no_paired_phone', 'phone_not_paired', 'ambiguous_phone', 'phone_link_not_encrypted',
                  'phone_link_silent', 'phone_link_closed', 'phone_link_write_timeout', 'phone_link_down', 'stopped',
                  'Navdy phone service not advertised', 'Ambiguous Navdy phone service'}


def _reason(error):
  """A short reason that never carries an address, a path or a payload."""
  if isinstance(error, subprocess.TimeoutExpired):
    return 'sdp_timeout'
  if isinstance(error, subprocess.CalledProcessError):
    return 'sdp_failed'
  if isinstance(error, ProtocolError):
    return 'protocol_error'
  message = str(error)
  if message in PUBLIC_REASONS:
    return message
  if isinstance(error, OSError) and isinstance(error.errno, int):
    import os
    return os.strerror(error.errno)
  return type(error).__name__


class PhoneTransport:
  """The bridge's transport in phone direct mode: each display frame gets the ACK the HUD would have sent back."""
  peer = None

  def __init__(self, link):
    self.link = link
    self.last_exchange = None

  def connect(self):
    if self.link is None or not self.link.connected():
      raise ConnectionError('phone_link_down')

  def exchange(self, payload):
    self.connect()
    return self.link.hud.ack(payload)

  def close(self):
    pass   # the phone link outlives one bridge session; only a mode change or shutdown closes it
