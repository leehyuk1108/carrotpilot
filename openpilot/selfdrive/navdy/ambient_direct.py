"""The comma drives the ambient light module over BLE itself (phone direct mode: no Navdy HUD in between).

AmbientScene (ambient_scene.py) decides what the lights should do, exactly as the HUD did; this file carries its packets
to the module the way the HUD's AmbientGattSession / AmbientWriteLane (v154) did: one write at a time, a reply FF to
every module frame, a reconnect on a negative reply (FC/F0/F3) or an unanswered final OFF, and a back-off up to 60 s
while the module does not answer. The BLE side goes through BlueZ on the system D-Bus (jeepney), on its own thread.

The module ("Pocket Link" main module, GATT service ae30) takes one central at a time: while anything else holds it
(the original CarLED app, or a Navdy that is still powered), the comma cannot find it and keeps retrying.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import queue
import re
import threading
import time

from openpilot.selfdrive.navdy.ambient_dark import MIN_VALID_WALL, SUN_DOWN_DEG, sun_elevation_deg
from openpilot.selfdrive.navdy.ambient_scene import ACK, DAY_BRIGHTNESS, NIGHT_BRIGHTNESS, OFF, AmbientScene

CONFIG_PATH = Path('/data/navdy/ambient.json')          # {"address": "AA:BB:..."}: written once a module answered
PROFILE_PATH = Path('/data/navdy/ambient-profile.json')  # the last Wayon profile, which the HUD used to keep
SERVICES = ('0000ae30-0000-1000-8000-00805f9b34fb', '0000ae00-0000-1000-8000-00805f9b34fb')
WRITE_UUID = '0000ae01-0000-1000-8000-00805f9b34fb'
NOTIFY_UUID = '0000ae02-0000-1000-8000-00805f9b34fb'
NAME_HINTS = ('lamp', 'frgn', 'ambient', 'carled', 'pocket')   # AmbientLightController's module filter
NAME_EXCLUDE = 'slave'                                          # RZ-Slave sub-modules follow the main one
MAC = re.compile(r'(?:[0-9A-F]{2}:){5}[0-9A-F]{2}')
DEVICE = 'org.bluez.Device1'
ADAPTER = 'org.bluez.Adapter1'
GATT_SERVICE = 'org.bluez.GattService1'
GATT_CHAR = 'org.bluez.GattCharacteristic1'
PROPERTIES = 'org.freedesktop.DBus.Properties'

SCAN_S = 10.0
CONNECT_S = 20.0
RESOLVE_S = 10.0
CALL_S = 5.0
WRITE_GAP_S = 0.03            # the HUD's lane: one frame (two packets) per 66 ms
REPLY_WAIT_S = 0.15           # a module reply usually comes within a few tens of ms; the next write waits this long
OFF_REPLY_S = 1.5             # v154: a final OFF needs the module's reply, not only the ATT write
TICK_S = 0.033
CLOSE_S = 2.5               # at bridge exit: OFF_REPLY_S for the OFF's answer, then StopNotify and Disconnect
# A system stop (`sudo reboot`: systemd SIGTERMs the bridge and SIGKILLs it 1 s later, and stops bluetoothd at the same
# time) has no room for CLOSE_S: the OFF and the Disconnect go out within HURRY_S, HURRY_DISCONNECT_S of it kept for the
# Disconnect (12/16: every ambient drop in three days was such a reboot, the module was left lit with no goodbye).
HURRY_S = 0.7
HURRY_DISCONNECT_S = 0.25
RETRY_S = (5.0, 10.0, 20.0, 40.0, 60.0)
REFRESH_S = 3.0             # bound discovery for an already registered module
RECONNECT_S = 8.0           # shorter attempts between full connection windows
HEALTH_S = 5.0              # check the local BlueZ cache, no traffic to the lamp
WAKE_GAP_S = 10.0           # repeated door/CAN changes must not cause a retry storm
SILENCE_WINDOW_S = 3.0     # isolated late replies must not add up across a drive
SILENCE_GRACE_S = 0.8      # wait longer for the last reply before declaring a silent link
NACKS = (0xfc, 0xf0, 0xf3)


LINK_LOCK = threading.Lock()   # one worker at a time drives the module: a closing one finishes its OFF and Disconnect first

# Zone 1 automatic brightness from the comma's road camera, in place of the HUD's light sensor. The input is the one
# the comma screen's own auto-brightness reads (ui_state: wideRoadCameraState.exposureValPercent, filtered over 2 s);
# the curve is fitted to the HUD's logs: zone 1 = CAMERA_BRIGHTNESS_K / exposure %, within 1-50.
# - comma 4 in the Traverse, 12/06-12/09 drives (moving): exposure 0.4-1 % in daylight, 10-12 % in daylight tunnels,
#   8-30 % at night (median 12 after sunset, 17-19 after midnight);
# - the HUD's last logged evening (12/05, sun -6 to -18 deg) read zone 1 at 1 (6 %), 2 (40 %), 3 (34 %), 4 (14 %),
#   5 (5 %); K = 32 gives 1 (4 %), 2 (40 %), 3 (39 %), 4 (12 %), 5 (3 %) on the comma's drives at the same sun height,
#   50 in sunshine (the HUD's 11/04 daytime value) and about 3 in daylight tunnels (the HUD's 2-5 on 12/05);
# - the comma screen's own curve is far flatter (about 77 % by day, 27 % at night): through the HUD's screen mapping it
#   would have kept zone 1 near 30 after sunset.
CAMERA_BRIGHTNESS_K = 32.0
CAMERA_FILTER_S = 2.0         # the comma screen's brightness filter
CAMERA_HYSTERESIS = 0.8       # zone 1 moves once the camera's value is this far from it (2 <-> 3 every 5 s at night)
CAMERA_GAP_S = 5.0            # a camera gap this long counts as a camerad (re)start, like a frame id that went back
CAMERA_WARMUP_S = 5.0         # camerad's auto-exposure after a start: 0.02 %, 0.25 %, about 5 % in the first 3 s even
                              # at night (all 16 drives 12/06-12/09), which would read as sunshine; then it overshoots
                              # on the dark side for about 10 s. Meanwhile the car's sensor or the sun decides.
CAMERA_HOLD_S = 10.0          # a camera that stops (no restart seen yet) keeps its last value this long
CAMERA_FPS = 20               # wideRoadCameraState frames per second
CAMERA_RESTART_CHECK_S = 1.0  # over a gap longer than this, a frame id that advanced less than half of CAMERA_FPS per
                              # second is a new session too (its first ids seen may be at or past the last ones seen)
MIN_EXPOSURE = 0.05           # % (bright sun reads 0)


class AmbientError(ConnectionError):
  """A failure with a short public reason (no address, path or payload)."""


def _exposure_ok(exposure) -> bool:
  return isinstance(exposure, (int, float)) and not isinstance(exposure, bool) and math.isfinite(exposure) and exposure >= 0


FINE_HYSTERESIS = 0.75   # under a 1 % step: from 4 % the curve settles on 3 % at 3.25, not only at 3.0


class CameraBrightness:
  """Zone 1 automatic brightness from the road camera's exposure (see CAMERA_BRIGHTNESS_K). The 9.2" cluster HUD uses
  the same filter with its own curve: brightness = k / exposure %, within low-high, in steps of `step`, moving once
  the curve is `hysteresis` away from the value; below `fine_below` % the step is 1 and the hysteresis
  FINE_HYSTERESIS, so a dim night can sit at 2-4 % and settles on the nearest step from either side."""

  def __init__(self, *, k: float = CAMERA_BRIGHTNESS_K, low: int = 1, high: int = DAY_BRIGHTNESS,
               hysteresis: float = CAMERA_HYSTERESIS, step: int = 1, fine_below: int = 0):
    self.k, self.low, self.high, self.hysteresis, self.step = float(k), int(low), int(high), float(hysteresis), int(step)
    self.fine_below = int(fine_below)
    self.level = None        # filtered log of the exposure %
    self.filtered_at = None  # monotonic seconds of the last exposure in the filter
    self.sample_at = None    # monotonic seconds of the last fresh exposure, warm-up included
    self.frame = None        # frame id of that exposure
    self.started_at = None   # monotonic seconds of the first exposure of this camera session
    self.value = None        # zone 1 %
    self.value_at = None     # monotonic seconds the camera last set or confirmed the value

  def update(self, exposure, now: float, frame=None) -> int | None:
    """Zone 1 % (or the HUD's %) from the camera, `exposure` being its exposure % and `frame` its frame id (None: no fresh camera).
    None when there is no camera value: before the first one, while a new camera session settles (a camerad start:
    its frame ids begin again near 0, so they go back or advance too little for the time; or a gap over CAMERA_GAP_S),
    and CAMERA_HOLD_S after the last one."""
    if _exposure_ok(exposure):
      frame = frame if isinstance(frame, int) and not isinstance(frame, bool) and frame >= 0 else None
      gap = now - self.sample_at if self.sample_at is not None else None
      restarted = gap is None or not 0 <= gap <= CAMERA_GAP_S
      if not restarted and frame is not None and self.frame is not None:
        restarted = frame < self.frame or (gap > CAMERA_RESTART_CHECK_S and frame - self.frame < gap * CAMERA_FPS / 2)
      if restarted:
        # A new camerad session: its first seconds read like daylight, and the old session's value may be stale.
        self.started_at, self.level, self.value, self.value_at = now, None, None, None
      self.sample_at = now
      if frame is not None:
        self.frame = frame
      if now - self.started_at >= CAMERA_WARMUP_S:
        level = math.log(max(float(exposure), MIN_EXPOSURE))
        fresh = self.level is None
        if fresh:
          self.level = level
        else:
          self.level += (1.0 - math.exp(-max(0.0, now - self.filtered_at) / CAMERA_FILTER_S)) * (level - self.level)
        self.filtered_at = now
        raw = min(max(self.k / math.exp(self.level), float(self.low)), float(self.high))
        fine = self.value is not None and min(raw, self.value) < self.fine_below
        if fresh or self.value is None or abs(raw - self.value) >= (FINE_HYSTERESIS if fine else self.hysteresis):
          step = 1 if raw < self.fine_below else self.step
          self.value = int(min(max(round(raw / step) * step, self.low), self.high))
        self.value_at = now
        return self.value
    if self.value is not None and self.value_at is not None and 0 <= now - self.value_at <= CAMERA_HOLD_S:
      return self.value
    return None

  def exposure(self):
    return round(math.exp(self.level), 2) if self.level is not None else None


def auto_brightness(dark, wall) -> int:
  """Zone 1 automatic brightness without the camera (before camerad runs, or a long camera gap): the car's light
  sensor, else the sun."""
  if dark is True:
    return NIGHT_BRIGHTNESS
  if dark is False:
    return DAY_BRIGHTNESS
  try:
    if math.isfinite(wall) and wall >= MIN_VALID_WALL and sun_elevation_deg(wall) <= SUN_DOWN_DEG:
      return NIGHT_BRIGHTNESS
  except Exception:
    pass
  return DAY_BRIGHTNESS


def module_name(name) -> bool:
  name = str(name or '').lower()
  return any(hint in name for hint in NAME_HINTS) and NAME_EXCLUDE not in name


def response(value: bytes):
  """AmbientGattSession.normalizedResponse: FF alone, or one checksummed 2E frame (an FF in front is dropped)."""
  if not value:
    return None
  if value == ACK:
    return value
  if len(value) > 1 and value[0] == 0xff:
    value = value[1:]
  if len(value) < 4 or value[0] != 0x2e or len(value) != value[2] + 4:
    return None
  return value if sum(value[1:]) & 0xff == 0xff else None


def answers(reply: bytes, command: bytes) -> bool:
  """Whether a module reply answers this command (stock CarLED: FF, or the same first payload byte, or type BC)."""
  return len(reply) == 1 or (len(reply) > 4 and len(command) > 4 and (reply[3] == command[3] or reply[1] == 0xbc))


def read_address(path=CONFIG_PATH):
  try:
    with path.open('rb') as stream:
      raw = stream.read(4097)
  except FileNotFoundError:
    return None
  value = json.loads(raw) if len(raw) <= 4096 else None
  address = value.get('address') if isinstance(value, dict) else None
  if not isinstance(address, str) or not MAC.fullmatch(address.upper()):
    raise ValueError('ambient config needs a module address')
  return address.upper()


def write_json(path, value):
  path.parent.mkdir(parents=True, exist_ok=True)
  temp = path.with_suffix('.tmp')
  temp.write_text(json.dumps(value, separators=(',', ':')))
  os.replace(temp, path)


def read_profile(path=PROFILE_PATH):
  try:
    with path.open('rb') as stream:
      raw = stream.read(65537)
    value = json.loads(raw) if len(raw) <= 65536 else None
  except (OSError, ValueError):
    return None
  return value if isinstance(value, dict) else None


class Bluez:
  """The few BlueZ calls the module link needs, over one system bus connection (jeepney, blocking with timeouts)."""
  def __init__(self):
    from jeepney.io.threading import DBusRouter, open_dbus_connection
    self.connection = open_dbus_connection(bus='SYSTEM')
    self.router = DBusRouter(self.connection)

  def call(self, path, interface, method, signature=None, body=(), timeout=CALL_S):
    from jeepney import DBusAddress, new_method_call
    from jeepney.wrappers import unwrap_msg
    message = new_method_call(DBusAddress(path, bus_name='org.bluez', interface=interface), method, signature, body)
    return unwrap_msg(self.router.send_and_get_reply(message, timeout=timeout))

  def objects(self) -> dict:
    """{path: {interface: {property: value}}} with the variants unwrapped."""
    from jeepney import DBusAddress, new_method_call
    from jeepney.wrappers import unwrap_msg
    message = new_method_call(DBusAddress('/', bus_name='org.bluez', interface='org.freedesktop.DBus.ObjectManager'),
                              'GetManagedObjects')
    managed = unwrap_msg(self.router.send_and_get_reply(message, timeout=CALL_S))[0]
    return {path: {iface: {key: value[1] for key, value in props.items()} for iface, props in interfaces.items()}
            for path, interfaces in managed.items()}

  def get(self, path, interface, name):
    return self.call(path, PROPERTIES, 'Get', 'ss', (interface, name))[0][1]

  def subscribe(self, device_path):
    """A queue of PropertiesChanged signals under the device (its Connected flag and the notify value)."""
    from jeepney.bus_messages import MatchRule, message_bus
    rule = MatchRule(type='signal', interface=PROPERTIES, member='PropertiesChanged', path_namespace=device_path)
    self.router.send_and_get_reply(message_bus.AddMatch(rule), timeout=CALL_S)
    return self.router.filter(rule, queue=queue.Queue(maxsize=256))

  @staticmethod
  def signal(message):
    """(path, interface, changed properties) of a PropertiesChanged signal."""
    from jeepney import HeaderFields
    interface, changed, _invalidated = message.body
    return message.header.fields.get(HeaderFields.path), interface, {key: value[1] for key, value in changed.items()}

  def close(self):
    try:
      self.router.close()
    finally:
      self.connection.close()


class Session:
  """One GATT connection to the module."""
  def __init__(self, bus, device, write_path, notify_path, command_writes, handle):
    self.bus, self.device, self.write_path, self.notify_path = bus, device, write_path, notify_path
    self.options = {'type': ('s', 'command' if command_writes else 'request')}
    self.handle = handle
    self.answered = False

  def write(self, packet: bytes, timeout=CALL_S):
    self.bus.call(self.write_path, GATT_CHAR, 'WriteValue', 'aya{sv}', (packet, self.options), timeout=timeout)

  def receive(self, timeout):
    """The next module notification (raw bytes), or None. Raises when the module disconnected."""
    try:
      message = self.handle.queue.get(timeout=max(0., timeout))
    except queue.Empty:
      return None
    path, interface, changed = self.bus.signal(message)
    if interface == DEVICE and path == self.device and changed.get('Connected') is False:
      raise AmbientError('ambient_disconnected')
    if interface == GATT_CHAR and path == self.notify_path and isinstance(changed.get('Value'), (bytes, bytearray)):
      return bytes(changed['Value'])
    return b''   # some other property: nothing to act on

  def close(self, disconnect=True, budget=None):
    """budget (seconds): a system stop, only the Disconnect (it ends the notifications too), bounded by it."""
    try:
      self.handle.close()
    except Exception:
      pass
    calls = ((self.notify_path, GATT_CHAR, 'StopNotify'), (self.device, DEVICE, 'Disconnect'))
    for path, interface, method in (calls if budget is None else calls[1:]):
      if method == 'Disconnect' and not disconnect:
        continue
      try:
        self.bus.call(path, interface, method, timeout=2.0 if budget is None else budget)
      except Exception:
        pass


class AmbientDirect:
  """The ambient lights in phone direct mode: the bridge calls update() every loop, a thread does the rest."""
  def __init__(self, *, config=CONFIG_PATH, profile_path=PROFILE_PATH, bus_factory=Bluez, monotonic=time.monotonic,
               wall=time.time, log=None, link_lock=LINK_LOCK):  # noqa: TID251 -- the sun and Wayon's expiresAt need the wall clock
    self.config = config
    self.profile_path = profile_path
    self.bus_factory = bus_factory
    self.monotonic = monotonic
    self.wall = wall
    self.log = log or (lambda *args, **kwargs: None)
    self.link_lock = link_lock        # held by the worker from before it connects until it let go of the module
    self.lock = threading.Lock()
    self.scene = AmbientScene(read_profile(profile_path))
    self.stop_event = threading.Event()
    self.retry_wake = threading.Event()
    self.wake_at = 0.
    self.activity = (False, False)
    self.seen_rssi = None
    self.last_failure = None
    self.retry_at = None
    self.closing = False
    self.thread = None
    self.bus = None
    self.session = None
    self.state = 'idle'
    self.reason = ''
    self.failures = 0
    self.connected_at = None
    self.writes = 0
    self.replies = 0
    self.unanswered = 0
    self.candidate = None             # address of a module picked by name, until it answers
    self.shutdown_off = None          # 'confirmed' or 'unconfirmed' once close() asked for the final OFF (v156)
    self.hurry_by = None              # a system stop: the OFF and the Disconnect are done by then (HURRY_S)
    self.off_written = False          # the closing OFF went out (the worker's write returned)
    self.failed = {}                  # address -> when a module picked by name last failed before answering
    self.camera = CameraBrightness()
    self.brightness_source = None     # 'camera', 'car' or 'sun': where zone 1's automatic brightness came from

  def _clocks(self):
    return int(self.monotonic() * 1000), int(self.wall() * 1000)

  # --- bridge side ---
  def start(self):
    if self.thread is None:
      self.thread = threading.Thread(target=self._run, name='navdy-ambient-direct', daemon=True)
      self.thread.start()

  def alive(self) -> bool:
    return self.thread is not None and self.thread.is_alive()

  def update(self, payload: dict, *, dark, camera_limit: int, exposure=None, frame=None):
    """One display payload (onroad, displayPower, doorOpen, gear, ambientOverride, vEgoKph); `exposure` and `frame`
    are the road camera's exposure % and frame id (wideRoadCameraState) while it is fresh, else None."""
    speed = payload.get('vEgoKph')
    speed = int(round(speed)) if isinstance(speed, (int, float)) and math.isfinite(speed) else 0
    with self.lock:
      if self.closing:
        return
      now, wall = self._clocks()
      brightness = self.camera.update(exposure, now / 1000, frame)
      if brightness is not None:
        self.brightness_source = 'camera'
      else:
        brightness = auto_brightness(dark, wall / 1000)
        self.brightness_source = 'car' if dark in (True, False) else 'sun'
      self.scene.feed(payload, now, wall, brightness=brightness, speed_kph=max(0, speed),
                      camera_limit=int(camera_limit or 0))
      wake = (self.scene.onroad, self.scene.door)
      if (self.session is None and now / 1000 >= self.wake_at and
          any(new and not old for new, old in zip(wake, self.activity, strict=True))):
        self.wake_at = now / 1000 + WAKE_GAP_S
        self.retry_wake.set()
      self.activity = wake
      changed, self.scene.profile_changed = self.scene.profile_changed, False
      profile = self.scene.profile if changed else None
    if profile is not None:
      try:
        write_json(self.profile_path, profile)
      except OSError:
        pass

  def close(self, wait=CLOSE_S, hurry=False):
    """Leave the lights dark (the module keeps its last state without us), then let go of the module.

    A connected worker sends the OFF, waits for its answer (at most OFF_REPLY_S) and disconnects on its own; close()
    waits up to `wait` for that (0 for a mode change: the bridge loop goes on, and the next AmbientDirect's worker
    cannot take the module before this one let go of it, see LINK_LOCK). hurry: a system stop, all of it within
    HURRY_S from the first hurried close."""
    with self.lock:
      if not self.closing:
        self.closing = True
        self.scene.shutdown()
      if hurry and self.hurry_by is None:
        self.hurry_by = self.monotonic() + HURRY_S
        self.scene.queue[:] = [packet for packet in self.scene.queue if packet == OFF]   # the OFF first, nothing else
      connected = self.session is not None
      hurry_by = self.hurry_by
    if not connected:
      self.stop_event.set()   # finding or connecting: nothing to tell the module, stop now
      self.retry_wake.set()
    if self.thread is None or wait <= 0:
      return
    if hurry_by is None:
      self.thread.join(timeout=wait)
      return
    self.thread.join(timeout=min(wait, max(0., hurry_by - HURRY_DISCONNECT_S - self.monotonic())))
    if self.thread.is_alive():
      self._disconnect_now(hurry_by)   # the worker is stuck in a BlueZ call: the Disconnect cannot wait for it
    self.thread.join(timeout=min(wait, max(0., hurry_by - self.monotonic()) + 0.05))

  def _disconnect_now(self, hurry_by):
    """From the closing thread: the OFF too unless the worker got it out, then the Disconnect."""
    session = self.session
    if session is None:
      return
    if not self.off_written:
      try:
        session.write(OFF, timeout=max(0.05, hurry_by - HURRY_DISCONNECT_S / 2 - self.monotonic()))
      except Exception:
        pass
    try:
      session.bus.call(session.device, DEVICE, 'Disconnect', timeout=max(0.05, hurry_by - self.monotonic()))
    except Exception:
      pass

  def status(self) -> dict:
    with self.lock:
      now = self.monotonic()
      return {'state': self.state, 'reason': self.reason, 'failures': self.failures,
              'connectedFor': round(now - self.connected_at, 1) if self.connected_at is not None else None,
              'writes': self.writes, 'replies': self.replies, 'unanswered': self.unanswered,
              'lastFailure': self.last_failure, 'lastRssi': self.seen_rssi,
              'retryIn': round(max(0., self.retry_at - now), 1) if self.retry_at is not None else None,
              'skippedModules': len(self.failed), 'shutdownOff': self.shutdown_off,
              'brightnessSource': self.brightness_source, 'cameraExposure': self.camera.exposure(),
              'scene': self.scene.status()}

  # --- worker ---
  def _set_state(self, state, reason=''):
    with self.lock:
      self.state, self.reason = state, reason

  def _done(self):
    return self.stop_event.is_set() or self.closing

  def _run(self):
    self._set_state('waiting_previous')
    while not self.link_lock.acquire(timeout=0.2):
      if self._done():
        self._set_state('stopped', 'stopped')
        return
    try:
      self._attempts()
    finally:
      self._close_bus()
      self.link_lock.release()

  def _retry_delay(self):
    delay = RETRY_S[max(0, min(self.failures, len(RETRY_S)) - 1)]
    # When the module is advertising, do not sleep a full minute after an aborted handshake.
    # Keep the longer backoff for missing hardware, and avoid frequent scans while parked.
    if self.seen_rssi is not None:
      return min(delay, 6. if any(self.activity) else 20.)
    return delay

  def _attempts(self):
    while not self._done():
      self.retry_wake.clear()
      if self._done():
        break
      started = self.monotonic()
      self.seen_rssi = None
      try:
        if self.bus is None:
          self.bus = self.bus_factory()
        self._connect()
        self._serve()
      except Exception as error:   # BlueZ, D-Bus or module trouble: always a retry, never a dead thread
        if not self._done():
          self.failures += 1
          if self.candidate is not None:
            self.failed[self.candidate] = self.monotonic()   # next time, another module that fits the name first
        elif self.shutdown_off is None and self.closing:
          self.shutdown_off = 'unconfirmed'
        reason = _reason(error)
        if not self._done():
          self.last_failure = reason
          if self.session is None:
            # An unsuccessful connection has no Session, so _drop cannot report it.
            self.log('connect_failed', local_only=True, phase='connect', phaseMs=round((self.monotonic() - started) * 1000),
                     reason=reason, retryInSeconds=self._retry_delay(), ambientRssi=self.seen_rssi)
        self._drop(reason)
        self._close_bus()   # the next attempt starts from a fresh bus connection
      else:
        self._drop('stopped')
      self.candidate = None
      if self._done():
        break
      delay = self._retry_delay()
      self.retry_at = self.monotonic() + delay
      self.retry_wake.wait(delay)
      self.retry_at = None

  def _close_bus(self):
    bus, self.bus = self.bus, None
    if bus is not None:
      try:
        bus.close()
      except Exception:
        pass

  @staticmethod
  def _find(objects, address, failed=None):
    """(path, address) of the remembered module, or else of the module the name filter accepts that failed least
    recently (never failed first), strongest first; (None, None) when there is none."""
    found = []
    for path, interfaces in objects.items():
      props = interfaces.get(DEVICE)
      if props is None:
        continue
      mac = str(props.get('Address', '')).upper()
      if address is not None:
        if mac == address:
          return path, mac
      elif module_name(props.get('Name') or props.get('Alias')):
        rssi = props.get('RSSI')
        last = (failed or {}).get(mac)
        found.append((last is None, -(last or 0.0), rssi if isinstance(rssi, int) else -999, path, mac))
    if not found:
      return None, None
    best = max(found)
    return best[3], best[4]

  def _locate(self):
    """(device path, remembered address, module address). Scans LE for up to SCAN_S when BlueZ does not know the
    module yet, or when every module it knows by name already failed (then the one that failed longest ago)."""
    address = read_address(self.config)
    objects = self.bus.objects()
    adapters = [path for path, interfaces in objects.items()
                if ADAPTER in interfaces and interfaces[ADAPTER].get('Powered') is True]
    if not adapters:
      raise AmbientError('ambient_adapter_off')

    def fresh(objects):
      path, mac = self._find(objects, address, self.failed)
      return path is not None and (address is not None or mac not in self.failed), path, mac

    ok, path, mac = fresh(objects)
    # BlueZ retains the device object even when the module is no longer in range.
    # After a failed handshake, refresh only this address. Never switch to a lookalike.
    refresh = ok and address is not None and self.failures > 0 and not objects[path][DEVICE].get('Connected')
    if ok and not refresh:
      return path, address, mac
    cached = (path, address, mac) if refresh else None
    self._set_state('scanning')
    adapter = next((a for a in adapters if path and path.startswith(a + '/')), adapters[0])
    scanning = False
    try:
      self.bus.call(adapter, ADAPTER, 'SetDiscoveryFilter', 'a{sv}', ({'Transport': ('s', 'le')},))
      self.bus.call(adapter, ADAPTER, 'StartDiscovery')
      scanning = True
      deadline = self.monotonic() + (min(SCAN_S, REFRESH_S) if refresh else SCAN_S)
      while self.monotonic() < deadline and not self._done():
        if self.stop_event.wait(0.25 if refresh else 0.5):
          break
        objects = self.bus.objects()
        ok, path, mac = fresh(objects)
        if ok:
          props = objects[path][DEVICE]
          rssi = props.get('RSSI')
          if type(rssi) is int and -127 <= rssi <= 20:
            self.seen_rssi = rssi
          if not refresh or self.seen_rssi is not None or props.get('Connected'):
            return path, address, mac
    except Exception:
      if cached is None:
        raise
    finally:
      if scanning:
        try:
          self.bus.call(adapter, ADAPTER, 'StopDiscovery')
        except Exception:
          pass
    if cached and not self._done():
      return cached  # discovery may be busy or the scan response missed
    if path is None or self._done():
      raise AmbientError('stopped' if self._done() else 'ambient_not_found')
    return path, address, mac

  def _connect(self):
    self._set_state('finding')
    device, address, mac = self._locate()
    if self._done():
      raise AmbientError('stopped')
    self.candidate = mac if address is None else None
    self._set_state('connecting')
    session = None
    opened = False   # only a link this worker opened (or tried to) is ours to take down on a failure
    try:
      if self.bus.get(device, DEVICE, 'Connected') is not True:
        opened = True
        # Retain a full connection window periodically for slow controllers.
        quick = address and self.seen_rssi is not None and self.failures % 4
        try:
          self.bus.call(device, DEVICE, 'Connect', timeout=min(CONNECT_S, RECONNECT_S) if quick else CONNECT_S)
        except (TimeoutError, queue.Empty) as error:
          raise AmbientError('ambient_connect_timeout') from error
      deadline = self.monotonic() + RESOLVE_S
      while self.bus.get(device, DEVICE, 'ServicesResolved') is not True:
        if self.monotonic() > deadline or self._done():
          raise AmbientError('stopped' if self._done() else 'ambient_services_timeout')
        self.stop_event.wait(0.2)
      objects = self.bus.objects()
      services = {path for path, interfaces in objects.items() if path.startswith(device + '/')
                  and str(interfaces.get(GATT_SERVICE, {}).get('UUID', '')).lower() in SERVICES}
      chars = {}
      for path, interfaces in objects.items():
        props = interfaces.get(GATT_CHAR)
        if props is not None and props.get('Service') in services:
          chars[str(props.get('UUID', '')).lower()] = (path, props)
      if WRITE_UUID not in chars or NOTIFY_UUID not in chars:
        raise AmbientError('ambient_no_service')
      write_path, write_props = chars[WRITE_UUID]
      notify_path = chars[NOTIFY_UUID][0]
      session = Session(self.bus, device, write_path, notify_path,
                        'write-without-response' in (write_props.get('Flags') or []), self.bus.subscribe(device))
      try:
        self.bus.call(notify_path, GATT_CHAR, 'StartNotify')
      except Exception as error:
        if 'InProgress' not in type(error).__name__ + str(error):   # already notifying (a previous session) is fine
          raise
      with self.lock:
        if self._done():
          raise AmbientError('stopped')
        self.session = session
        self.connected_at = self.monotonic()
        self.state, self.reason = 'connected', ''
        self.scene.set_connected(True, *self._clocks())   # START first, then the state the lights should be in
    except Exception:
      # Connect may have gone through (or still be under way) even when this failed: BlueZ would keep the link, and
      # the module takes one central at a time. Device1.Disconnect also cancels a connection attempt in progress.
      # A device that was already connected and turned out not to be the module is left alone.
      if session is not None:
        session.close()
      elif opened:
        try:
          self.bus.call(device, DEVICE, 'Disconnect', timeout=2.0)
        except Exception:
          pass
      raise
    self.log('ambient_link_connected')

  def _serve(self):
    session = self.session
    health_at = self.monotonic() + HEALTH_S
    missed = 0
    miss_until = 0.
    last_reply = self.replies
    owed = 0   # a system stop cut these waits short: their bare FF may still come, and must not answer the OFF
    while not self.stop_event.is_set():
      if self.monotonic() >= health_at and not self.closing:
        # Lost disconnect signals must not leave an idle worker stuck in "connected".
        if (not session.bus.get(session.device, DEVICE, 'Connected') or
            not session.bus.get(session.device, DEVICE, 'ServicesResolved')):
          raise AmbientError('ambient_disconnected')
        if session.bus.get(session.notify_path, GATT_CHAR, 'Notifying') is False:
          raise AmbientError('ambient_notify_lost')
        health_at = self.monotonic() + HEALTH_S
      while (value := session.receive(0)) is not None:   # what came after the answer: module frames get FF first
        self._handle(session, value, None)
      with self.lock:
        self.scene.tick(*self._clocks())
        packet = self.scene.take()
        closing = self.closing
      if packet is None:
        if closing:
          if self.shutdown_off is None:
            self.shutdown_off = 'confirmed'
          return   # the OFF went out and was answered: _run disconnects
        self._handle(session, session.receive(TICK_S), None)
        continue
      session.write(packet, timeout=self._call_timeout())
      if packet == OFF and closing:
        self.off_written = True
      with self.lock:
        self.writes += 1
      if packet == ACK:
        continue
      now = self.monotonic()
      if self.replies != last_reply or now >= miss_until:
        last_reply, missed = self.replies, 0
      wait = SILENCE_GRACE_S if missed >= 2 else REPLY_WAIT_S
      deadline = now + (OFF_REPLY_S if packet == OFF else wait)
      answered = False
      while not answered:
        remaining = self._until(deadline, packet) - self.monotonic()
        if remaining <= 0:
          break
        # in short steps: a system stop arriving during this wait shortens it
        value = session.receive(min(remaining, TICK_S))
        answered = self._handle(session, value, packet)
        if answered and owed and value == ACK:
          owed, answered = owed - 1, False
      if not answered and packet != OFF and self.hurry_by is not None:
        owed += 1
      if self.replies != last_reply:
        last_reply, missed = self.replies, 0
      elif not answered:
        if not missed:
          miss_until = now + SILENCE_WINDOW_S
        missed += 1
      if not answered:
        with self.lock:
          self.unanswered += 1
        if packet == OFF:
          raise AmbientError('ambient_off_unanswered')   # the next connection restores OFF
        if missed >= 3 and not self.closing:
          raise AmbientError('ambient_no_replies')
      elif packet == OFF and closing and self.shutdown_off is None:
        self.shutdown_off = 'confirmed'   # now, before a disconnect notice that may already be queued behind it
      if answered and self.candidate is not None:
        mac, self.candidate = self.candidate, None
        self.failed.pop(mac, None)
        try:
          write_json(self.config, {'address': mac})   # from now on this module only
        except OSError:
          pass
      if self.hurry_by is None:
        self.stop_event.wait(WRITE_GAP_S)

  def _until(self, deadline, packet):
    """The end of a reply wait. At a system stop the OFF's answer is waited for until the Disconnect's share of HURRY_S,
    any other packet's not at all."""
    hurry_by = self.hurry_by
    if hurry_by is None:
      return deadline
    return min(deadline, hurry_by - (HURRY_DISCONNECT_S if packet == OFF else HURRY_S))

  def _call_timeout(self):
    hurry_by = self.hurry_by
    return CALL_S if hurry_by is None else max(0.05, hurry_by - HURRY_DISCONNECT_S - self.monotonic())

  def _handle(self, session, value, command) -> bool:
    """React to one notification; True when it answers `command`."""
    if not value:
      return False
    if len(value) == 1 and value[0] in NACKS:
      raise AmbientError('ambient_nack')
    reply = response(value)
    if reply is None:
      return False
    with self.lock:
      self.replies += 1
      self.failures = 0   # v154: any valid module response ends the run of failures (the next retry is the shortest)
    if reply[0] == 0x2e:
      session.write(ACK)   # the HUD answered every module frame with FF
    return command is not None and answers(reply, command)

  def _drop(self, reason):
    with self.lock:
      session, self.session = self.session, None
      self.connected_at = None
      self.state, self.reason = ('stopped' if self._done() else 'retrying'), reason
      self.scene.set_connected(False, *self._clocks())
    if session is not None:
      # Logged before the StopNotify/Disconnect calls (up to 2 s each): at bridge exit close() may stop waiting
      # before they return, and the bridge drains these events only once more.
      hurry_by = self.hurry_by
      if hurry_by is not None:
        self.log('ambient_link_dropped', reason=reason, shutdownOff=self.shutdown_off or 'unconfirmed', hurried=True)
      elif self.closing:
        self.log('ambient_link_dropped', reason=reason, shutdownOff=self.shutdown_off or 'unconfirmed')
      else:
        self.log('ambient_link_dropped', reason=reason)
      session.close(budget=None if hurry_by is None else max(0.05, hurry_by - self.monotonic()))


PUBLIC_REASONS = frozenset(('ambient_adapter_off', 'ambient_not_found', 'ambient_services_timeout', 'ambient_no_service',
                            'ambient_disconnected', 'ambient_nack', 'ambient_off_unanswered', 'ambient_connect_timeout',
                            'ambient_no_replies', 'ambient_notify_lost', 'stopped'))


def _reason(error):
  message = str(error)
  if message in PUBLIC_REASONS:
    return message
  name = type(error).__name__
  if name == 'DBusErrorResponse':
    if 'le-connection-abort-by-local' in message:
      return 'ambient_connect_aborted'
    return 'ambient_bluez_error'
  if isinstance(error, (TimeoutError, queue.Empty)):
    return 'ambient_timeout'
  return name
