"""The ambient light scene the Navdy HUD used to run, on the comma (phone direct mode: the HUD broke on 2026-12-09).

A port of the HUD's AmbientLightController as installed (v198: the v7 source plus the v149-v195 patches): the same
inputs the comma always sent the HUD (onroad, displayPower, doorOpen, gear, ambientOverride), the same profile,
timers, fades, overspeed warning and packets. Pure logic with no I/O: AmbientDirect (ambient_direct.py) feeds it, ticks
it and carries its packets to the module over BLE. Times are milliseconds (monotonic `now`, epoch `wall`).

Two inputs only the HUD had are replaced:
- zone 1 automatic brightness followed the HUD screen's light sensor; here it follows the comma's road camera
  exposure (ambient_direct.CameraBrightness, fitted to the HUD's logs), and without the camera the car's light sensor
  (0x140, via carState.ambientLight) or else the sun: DAY_BRIGHTNESS or NIGHT_BRIGHTNESS;
- the overspeed check compared the HUD's speed with the phone's camera limit; here the comma's displayed speed with
  the camera limit from the phone link (PhoneHud).
"""
from __future__ import annotations

import copy
from datetime import datetime
import json
import math

# --- packets (AmbientLightController.buildPacket and friends) ---


def packet(kind: int, data) -> bytes:
  """0x2E, type, length, data, then the inverted low byte of type + length + data."""
  data = [value & 0xff for value in data]
  return bytes([0x2e, kind, len(data), *data, ~(kind + len(data) + sum(data)) & 0xff])


START = packet(0x81, [0x01])
ACK = b'\xff'
OFF = packet(0x8d, [0x00, 0x00, 0x00, 0x00])


def _clamp(value, low, high):
  return max(low, min(high, int(value)))


def color_packet(zone1, zone2) -> bytes:
  return packet(0x8d, [0x01, 0x08, *(_clamp(c, 0, 255) for c in zone1), *(_clamp(c, 0, 255) for c in zone2)])


def brightness_packet(on: bool, zone1: int, zone2: int) -> bytes:
  return packet(0x8d, [0x00, 0x48 if on else 0x00, _clamp(zone1, 0, 100) if on else 0, _clamp(zone2, 0, 100) if on else 0])


def is_color(data: bytes) -> bool:
  return len(data) == 12 and data[1] == 0x8d and data[3] == 0x01


def is_brightness(data: bytes) -> bool:
  return len(data) == 8 and data[1] == 0x8d and data[3] == 0x00


# --- profile ---
ORANGE = [255, 109, 43]
# The profile the user's HUD held (handoff log 2026-11-09: settings system navdy_ambient_profile_json, colors already
# gamma-corrected on their way from the Wayon app). It died with the HUD; a Wayon "profile" command replaces it.
# exitCourtesy zone 2 was not recorded and is the driving orange here (the HUD's fallback would have been white).
DEFAULT_PROFILE = {
  'enabled': True,
  'driving': {'zone1': {'rgb': ORANGE, 'brightness': 6, 'automaticBrightness': True},
              'zone2': {'rgb': ORANGE, 'brightness': 60}},
  'onroadDoor': {'enabled': True, 'zone1': {'rgb': [255, 0, 0], 'brightness': 20},
                 'zone2': {'rgb': ORANGE, 'brightness': 100}},
  'offroadDoor': {'enabled': True, 'zone1': {'rgb': ORANGE, 'brightness': 100},
                  'zone2': {'rgb': ORANGE, 'brightness': 100}},
  'exitCourtesy': {'enabled': True, 'zone2': {'rgb': ORANGE, 'brightness': 100}},
}

# Zone 1 automatic brightness. The HUD mapped its screen brightness to 1-50 %: 50 in daylight and 1-2 % at night
# (v151 notes). Without the comma's camera (ambient_direct.CameraBrightness) these two are the fallback levels.
DAY_BRIGHTNESS = 50
NIGHT_BRIGHTNESS = 2
LOW_LIGHT = 8                     # MIN_FADE_AMBIENT_BRIGHTNESS: below this the warning stays lit instead of blinking
ZONE2_DEFAULT = 40
DAY_WARNING_DIM_PERCENT = 45
BRIGHTNESS_UPDATE_DELTA = 1       # v151: one-percent changes count (night is 1-2 %)
NORMAL_FADE_MS = 1000
FRAME_STEP_MS = 66                # one color + one brightness frame per step (33 ms x 2)
BRIGHTNESS_SYNC_MS = 5000
DAY_WARNING_STEP_MS = 700
LOW_LIGHT_CHECK_MS = 1000
OVERSPEED_ON_DELAY_MS = 1000
OVERSPEED_OFF_DELAY_MS = 2000
OVERSPEED_MIN_ACTIVE_MS = 3000
OFFROAD_DELAYED_OFF_MS = 60000
OFFROAD_DOOR_ZONE1 = 20
OFFROAD_DOOR_ZONE2 = 100
MANUAL_MAX_MS = 1_200_000
VEHICLE_DATA_TIMEOUT_MS = 3000
EXIT_RESTORE_WINDOW_MS = 10000    # v195: a manual off released this soon after ignition-off brings exit courtesy back
WHITE = (255, 255, 255)


def _iso_ms(value) -> int:
  if not isinstance(value, str) or not value:
    return 0
  try:
    parsed = datetime.fromisoformat(value.replace('Z', '+00:00'))
  except ValueError:
    return 0
  return int(parsed.timestamp() * 1000) if parsed.tzinfo is not None else 0


def _int(value, fallback):
  """org.json optInt: numbers (and numeric strings) truncate to int, anything else is the fallback."""
  if isinstance(value, bool):
    return fallback
  if isinstance(value, (int, float)):
    try:
      return int(value)
    except (OverflowError, ValueError):
      return fallback
  if isinstance(value, str):
    try:
      return int(float(value))
    except (OverflowError, ValueError):
      return fallback
  return fallback


def _bool(value, fallback):
  if isinstance(value, bool):
    return value
  if isinstance(value, str) and value.lower() in ('true', 'false'):
    return value.lower() == 'true'
  return fallback


def _obj(value):
  return value if isinstance(value, dict) else {}


def zone_value(zone, name, fallback, maximum):
  return fallback if not zone else _clamp(_int(zone.get(name), fallback), 0, maximum)


def color_value(zone, index, fallback):
  rgb = zone.get('rgb') if zone else None
  if not isinstance(rgb, list):
    return fallback
  return _clamp(_int(rgb[index] if index < len(rgb) else None, fallback), 0, 255)


def _rgb(zone, fallback=WHITE):
  return tuple(color_value(zone, i, fallback[i]) for i in range(3))


def normalize_gear(gear) -> str:
  text = str(gear).strip().lower()
  for name in ('reverse', 'park', 'neutral', 'drive'):
    if text.endswith('.' + name):
      return name
  return text


class _Timers:
  """Handler.postDelayed / removeCallbacks over named runnables."""
  def __init__(self):
    self.due = {}

  def post(self, name, now, delay):
    self.due[name] = now + max(0, int(delay))

  def cancel(self, *names):
    for name in names:
      self.due.pop(name, None)

  def pending(self, name):
    return name in self.due

  def next_due(self, now):
    ready = [(at, name) for name, at in self.due.items() if at <= now]
    if not ready:
      return None
    _at, name = min(ready)
    del self.due[name]
    return name


class AmbientScene:
  def __init__(self, profile=None):
    self.profile = copy.deepcopy(profile if isinstance(profile, dict) else DEFAULT_PROFILE)
    self.profile_changed = False
    self.timers = _Timers()
    self.queue = []                  # packets for the module, oldest first
    self.now = 0
    self.wall = 0
    self.connected = False
    self.shut = False                # shutdown(): the bridge let go; nothing lights up again
    self.reverse = False
    self.overspeed = False
    self.requested_overspeed = False
    self.overspeed_at = 0
    self.active = False
    self.warning_started = self.low_light_warning = self.day_dimmed = False
    self.known = False
    self.timed_out = False
    self.onroad = False
    self.door = False
    self.door_max_expired = False
    self.current = [0, 0]
    self.current_rgb = [WHITE, WHITE]
    self.fade_from = [0, 0]
    self.fade_from_rgb = [WHITE, WHITE]
    self.fade_to_rgb = [WHITE, WHITE]
    self.target = [0, 0]
    self.target_rgb = [WHITE, WHITE]
    self.fade_started = 0
    self.fade_ms = 0
    self.last_brightness = -1
    # zone 1 of the steady low-light warning's last packet. The HUD compared with last_brightness, which the 5 s sync also
    # sets during the warning without sending: a change it saw first (3 -> 2 % at night) never went out (Codex review 5).
    self.warning_sent = -1
    self.last_gear = ''
    self.exit_courtesy = False
    self.exit_skipped_at = 0
    self.manual = False
    self.manual_expires = 0
    self.manual_id = ''
    self.manual_enabled = [True, True]
    self.manual_rgb = [WHITE, WHITE]
    self.manual_brightness = [20, 40]
    self.manual_blocks_overspeed = False
    self.instant = False             # v178: a user's manual color (and its release) applies without a fade
    self.brightness = DAY_BRIGHTNESS
    self.events = []                 # short state notes for the status file

  # --- inputs ---
  def feed(self, payload: dict, now: int, wall: int, *, brightness: int, speed_kph: int, camera_limit: int):
    """One comma display payload (the fields the HUD read), plus the stand-ins for the HUD's own inputs."""
    self.tick(now, wall)
    self.brightness = _clamp(brightness, 1, 50)
    power = payload.get('displayPower')
    if power != 'unknown':
      # v159: an unknown power state is no vehicle data at all; the watchdog then fades the lights out.
      self._note_vehicle_data()
      gear = payload.get('gear')
      if isinstance(gear, str) and gear:
        self._set_gear(gear)
      onroad = power == 'onroad' if power in ('onroad', 'offroad') else _bool(payload.get('onroad'), True)
      self._set_vehicle_state(onroad, _bool(payload.get('doorOpen'), False))
    override = payload.get('ambientOverride')
    if isinstance(override, dict):
      self._set_override(override)
    self._camera_speed(speed_kph, camera_limit)

  def set_connected(self, connected: bool, now: int, wall: int):
    self.tick(now, wall)
    if connected == self.connected:
      return
    self.connected = connected
    if not connected:
      self.queue.clear()
      return
    # restoreActiveStateAfterConnect (v198): the module keeps whatever it last got, so START, then the state it should
    # be in. Reverse, no vehicle data for 3 s, or shutdown: OFF. A running warning starts over; lights fade to target.
    self.queue = [START]
    if self._output_blocked():
      self._send(OFF)
    elif self.overspeed:
      self._start_blink(resend=True)
    elif self.active:
      self._fade(self.target[0], self.target[1], self._profile_fade_ms(), self.target_rgb, resend=True)
      if self.onroad:
        self.timers.post('brightness_sync', self.now, self._profile_fade_ms())
    else:
      self._send(OFF)

  def tick(self, now: int, wall: int):
    self.now, self.wall = max(self.now, now), wall
    for _ in range(64):
      name = self.timers.next_due(self.now)
      if name is None:
        break
      getattr(self, '_run_' + name)()

  def take(self):
    """The next packet for the module, or None."""
    return self.queue.pop(0) if self.queue else None

  def busy(self) -> bool:
    return any(is_color(p) or is_brightness(p) for p in self.queue)

  # --- profile ---
  def _section(self, name):
    return _obj(self.profile.get(name))

  def _zone(self, section, zone):
    return _obj(self._section(section).get(zone))

  def _master(self):
    return _bool(self.profile.get('enabled'), True)

  def _feature(self, name, fallback=True):
    return _bool(self._section(name).get('enabled'), fallback)

  def _profile_brightness(self, section, zone, fallback):
    return zone_value(self._zone(section, zone), 'brightness', fallback, 100)

  def _timing(self, name, fallback, low, high):
    return max(low, min(high, _int(self._section('timing').get(name), fallback)))

  def _profile_fade_ms(self):
    return self._timing('fadeMilliseconds', NORMAL_FADE_MS, 200, 5000)

  def _fade_ms(self):
    return 0 if self.instant else self._profile_fade_ms()

  def _output_blocked(self):
    """ambientOutputBlocked (v198): shutting down, reverse, or the vehicle data timed out. Every fade is then an OFF."""
    return self.shut or self.reverse or self.timed_out

  def _door_close_ms(self):
    return self._timing('doorCloseDelaySeconds', 20, 0, 120) * 1000

  def _door_max_ms(self):
    return self._timing('doorMaxOnMinutes', 20, 1, 60) * 60000

  def _exit_ms(self):
    return max(0, min(600, _int(self._section('exitCourtesy').get('durationSeconds'), 120))) * 1000

  def _profile_colors(self, section1, section2):
    return (_rgb(self._zone(section1, 'zone1')), _rgb(self._zone(section2, 'zone2')))

  def _active_colors(self):
    if self.manual:
      return self._normal_colors()
    if self.exit_courtesy:
      return self._profile_colors('driving', 'exitCourtesy')
    if not self.onroad and self.door and self._feature('offroadDoor'):
      return self._profile_colors('offroadDoor', 'offroadDoor')
    if self.onroad and self.door and self._feature('onroadDoor'):
      return self._profile_colors('onroadDoor', 'onroadDoor')
    return self._profile_colors('driving', 'driving')

  def _normal_colors(self):
    if not self.manual:
      return self._profile_colors('driving', 'driving')
    return tuple(self.manual_rgb)

  def _warning_colors(self):
    if self.manual:
      return ((255, 0, 0), self.manual_rgb[1])
    zone1 = self._zone('overspeed', 'zone1')
    zone2 = self._zone('onroadDoor', 'zone2') if self.door and self._feature('onroadDoor') else self._zone('driving', 'zone2')
    return (_rgb(zone1, (255, 0, 0)), _rgb(zone2))

  # --- brightness targets ---
  def _normal1(self):
    if self.manual:
      return self.manual_brightness[0] if self.manual_enabled[0] else 0
    zone = self._zone('driving', 'zone1')
    if not _bool(zone.get('automaticBrightness'), True):
      return self._profile_brightness('driving', 'zone1', 20)
    return self.brightness

  def _normal2(self):
    if self.manual:
      return self.manual_brightness[1] if self.manual_enabled[1] else 0
    return self._profile_brightness('driving', 'zone2', ZONE2_DEFAULT)

  def _onroad_door1(self):
    return self._normal1() if self.manual else self._profile_brightness('onroadDoor', 'zone1', self._normal1())

  def _onroad_door2(self):
    return self._normal2() if self.manual else self._profile_brightness('onroadDoor', 'zone2', 100)

  def _door_rule(self):
    return self.door and self._feature('onroadDoor')

  def _active1(self):
    return self._onroad_door1() if self._door_rule() else self._normal1()

  def _active2(self):
    return self._onroad_door2() if self._door_rule() else self._normal2()

  def _warning2(self):
    return self._onroad_door2() if self._door_rule() else self._normal2()

  def _offroad_door1(self):
    return self._normal1() if self.manual else self._profile_brightness('offroadDoor', 'zone1', OFFROAD_DOOR_ZONE1)

  def _offroad_door2(self):
    return self._normal2() if self.manual else self._profile_brightness('offroadDoor', 'zone2', OFFROAD_DOOR_ZONE2)

  def _exit2(self):
    return self._normal2() if self.manual else self._profile_brightness('exitCourtesy', 'zone2', OFFROAD_DOOR_ZONE2)

  # --- vehicle state ---
  def _note_vehicle_data(self):
    # v151: the timeout lasts until a valid vehicle state arrives (_set_vehicle_state clears it).
    self.timers.post('watchdog', self.now, VEHICLE_DATA_TIMEOUT_MS)

  def _run_watchdog(self):
    self.timed_out = True
    self.known = False
    self.onroad = self.door = False
    self.requested_overspeed = False
    self.timers.cancel('overspeed')
    self.overspeed = False
    self.overspeed_at = 0
    self.exit_skipped_at = 0
    self._stop_blink()
    self._stop_brightness_sync()
    self._cancel_offroad()
    self.events.append('vehicle_data_timeout')
    self._fade(0, 0, NORMAL_FADE_MS)   # timed out: output is blocked, so this is the HUD's immediate OFF

  def _set_gear(self, gear):
    gear = normalize_gear(gear)
    if gear == self.last_gear:
      return
    self.last_gear = gear
    if gear in ('r', 'reverse'):
      self.reverse = self._feature('reverseOff', True)
      if self.reverse:
        self.exit_skipped_at = 0
        self._stop_blink()
        self._stop_brightness_sync()
        self._hard_off()
      return
    if gear in ('p', 'park', 'n', 'neutral', 'd', 'drive'):
      was_reverse, self.reverse = self.reverse, False
      if was_reverse:
        if self.known and self.onroad:
          self._start_brightness_sync()
        else:
          self._apply_targets()
      elif not self.known:
        self.onroad = True
        self.active = True
        self._start_brightness_sync()
        self._fade(self._normal1(), self._normal2(), self._fade_ms())

  def _set_vehicle_state(self, onroad, door):
    first = not self.known
    onroad_changed = first or self.onroad != onroad
    door_changed = first or self.door != door
    self.known = True
    self.timed_out = False
    self.onroad, self.door = onroad, door
    if not self._master() and not self.manual:
      self._cancel_offroad()
      self._hard_off()
      return
    if onroad:
      self.exit_courtesy = False
      self.exit_skipped_at = 0
      self._cancel_offroad()
      self.door_max_expired = False
      if onroad_changed:
        self._start_brightness_sync()
      elif door_changed:
        self._apply_targets()
      return
    self._stop_brightness_sync()
    self.requested_overspeed = False
    self.timers.cancel('overspeed')
    if self.overspeed:
      self._set_overspeed(False)
    if door:
      self.exit_courtesy = False
      self.exit_skipped_at = 0
      self.timers.cancel('delayed_off', 'door_close')
      if not self._feature('offroadDoor') and not self.manual:
        self._hard_off()
        return
      if door_changed or onroad_changed:
        self.door_max_expired = False
        self.timers.post('door_max', self.now, self._door_max_ms())
      if not self.door_max_expired and (door_changed or onroad_changed):
        self._fade(self._offroad_door1(), self._offroad_door2(), self._fade_ms())
      return
    if self.manual:
      if not first and onroad_changed and not door_changed and self._exit_wanted():
        self.exit_skipped_at = self.now   # v195: the manual command hid the exit courtesy (not with a door change)
      self._cancel_offroad()
      self._fade(self._normal1(), self._normal2(), self._fade_ms())
      return
    self.timers.cancel('door_max')
    self.door_max_expired = False
    if door_changed and not first:
      self.timers.cancel('delayed_off', 'door_close')
      self.timers.post('door_close', self.now, self._door_close_ms())
    elif not first and onroad_changed:
      self.timers.cancel('delayed_off', 'door_close')
      if self._exit_wanted():
        self.exit_courtesy = True
        self._fade(self.current[0], self._exit2(), self._fade_ms())
        self.timers.post('delayed_off', self.now, self._exit_ms())
      else:
        self.exit_courtesy = False
        self._fade(0, 0, self._fade_ms())
    elif first:
      self.timers.cancel('delayed_off', 'door_close')
      self.timers.post('delayed_off', self.now, OFFROAD_DELAYED_OFF_MS)

  def _exit_wanted(self):
    return self._master() and self._feature('exitCourtesy') and self._exit_ms() > 0

  def _apply_targets(self):
    if not self._master() and not self.manual:
      self._hard_off()
    elif self.reverse or self.timed_out:
      self._hard_off()
    elif self.onroad:
      self.exit_courtesy = False
      self._fade(self._active1(), self._active2(), self._fade_ms())
    elif self.door and not self.door_max_expired:
      if self._feature('offroadDoor') or self.manual:
        self._fade(self._offroad_door1(), self._offroad_door2(), self._fade_ms())
      else:
        self._hard_off()
    elif self.manual:
      self._fade(self._normal1(), self._normal2(), self._fade_ms())

  def _cancel_offroad(self):
    self.timers.cancel('delayed_off', 'door_max', 'door_close')

  def _run_delayed_off(self):
    if not self.onroad and not self.door:
      self.exit_courtesy = False
      if self.manual:
        self._fade(self._normal1(), self._normal2(), self._fade_ms())
      else:
        self._fade(0, 0, self._fade_ms())

  def _run_door_max(self):
    if not self.onroad and self.door:
      self.door_max_expired = True
      self.exit_courtesy = False
      self._hard_off()

  def _run_door_close(self):
    if not self.onroad and not self.door and not self.reverse:
      self.exit_courtesy = False
      if self.manual:
        self._fade(self._normal1(), self._normal2(), self._fade_ms())
      else:
        self._fade(0, 0, self._fade_ms())

  # --- manual override and profile ---
  def _set_override(self, command):
    mode = str(command.get('mode', 'manual')).lower()
    if mode == 'profile':
      self._set_profile(command.get('profile'))
      return
    if mode == 'auto':
      instant = self.manual and not self.manual_id.startswith('carrot-dark-')
      self._clear_manual('auto command', instant=instant)
      return
    if mode != 'manual':
      return
    ident = command.get('id', '')
    ident = ident if isinstance(ident, str) else str(ident)
    if self.manual and ident and ident == self.manual_id:
      return
    expires = _iso_ms(command.get('expiresAt'))
    if expires <= self.wall:
      self._clear_manual('stale command')
      return
    zone1, zone2 = command.get('zone1'), command.get('zone2')
    if not isinstance(zone1, dict) or not isinstance(zone2, dict):
      return
    self.manual_id = ident
    self.manual_enabled = [_bool(zone1.get('enabled'), True), _bool(zone2.get('enabled'), True)]
    self.manual_rgb = [_rgb(zone1), _rgb(zone2)]
    self.manual_brightness = [zone_value(zone1, 'brightness', 20, 100), zone_value(zone2, 'brightness', 40, 100)]
    self.manual_blocks_overspeed = _bool(command.get('blockOverspeed'), False)
    self.manual_expires = min(expires, self.wall + MANUAL_MAX_MS)
    self.manual = True
    self._cancel_offroad()
    self.timers.post('manual_expiry', self.now, max(1, self.manual_expires - self.wall))
    if not self.reverse:
      # v178: the Wayon app's colors and the cancel-switch off apply at once; the comma's dark-off keeps its fade.
      self.instant = not ident.startswith('carrot-dark-')
      try:
        self._apply_targets()
      finally:
        self.instant = False
    if self.manual_blocks_overspeed:
      # v195: the driver's switch-off keeps the overspeed warning dark too.
      self.requested_overspeed = False
      self.timers.cancel('overspeed')
      if self.overspeed:
        self._set_overspeed(False)

  def _run_manual_expiry(self):
    if self.manual and self.wall >= self.manual_expires:
      self._clear_manual('expired')
    elif self.manual:
      self.timers.post('manual_expiry', self.now, max(1, self.manual_expires - self.wall))

  def _clear_manual(self, reason, instant=False):
    if not self.manual and not self.manual_id:
      return
    self.manual = False
    self.manual_expires = 0
    self.manual_id = ''
    self.manual_blocks_overspeed = False
    self.timers.cancel('manual_expiry')
    self.events.append('manual_cleared:' + reason)
    self.instant = instant
    try:
      if self.reverse:
        self.exit_skipped_at = 0
        self._hard_off()
      elif self._restore_exit_courtesy():
        pass
      elif not self.onroad and not self.door:
        self._fade(0, 0, self._fade_ms())
      else:
        self._apply_targets()
    finally:
      self.instant = False

  def _restore_exit_courtesy(self):
    """v195: a manual command that hid the exit courtesy at ignition-off, released within 10 s, gives back the rest."""
    skipped, self.exit_skipped_at = self.exit_skipped_at, 0
    if not skipped or self.onroad or self.door or self.reverse or not self.known or self.timed_out:
      return False
    elapsed = self.now - skipped
    remaining = self._exit_ms() - elapsed
    if elapsed > EXIT_RESTORE_WINDOW_MS or remaining <= 0 or not self._exit_wanted():
      return False
    self.exit_courtesy = True
    self.instant = False
    self._fade(self.current[0], self._exit2(), self._fade_ms())
    self.timers.cancel('delayed_off', 'door_close')
    self.timers.post('delayed_off', self.now, remaining)
    return True

  def _set_profile(self, profile):
    if not isinstance(profile, dict):
      return
    if profile == self.profile and not self.manual:
      return
    self.profile = copy.deepcopy(profile)
    self.profile_changed = True
    was_manual = self.manual
    self.manual = False
    self.manual_expires = 0
    self.manual_id = ''
    self.manual_blocks_overspeed = False
    self.timers.cancel('manual_expiry')
    if not self._master():
      self.exit_skipped_at = 0
      self._hard_off()
    elif self.reverse:
      self.exit_skipped_at = 0
    elif self.onroad and not self.timed_out:
      self.exit_skipped_at = 0
      self._start_brightness_sync()   # v198: driving, the brightness polling (stopped by an earlier OFF) starts again
    elif not (was_manual and self._restore_exit_courtesy()):
      self._apply_targets()

  # --- overspeed ---
  def _camera_speed(self, speed, limit):
    if limit <= 0 or speed <= limit:
      self._request_overspeed(False)
    elif speed >= limit + 2:
      self._request_overspeed(True)
    else:
      self._request_overspeed(self.overspeed)

  def _request_overspeed(self, over):
    if (self.manual and self.manual_blocks_overspeed) or not self._master() or not self._feature('overspeed') \
        or not self.known or self.timed_out or not self.onroad or self.reverse:
      over = False
    if self.requested_overspeed == over:
      return
    self.requested_overspeed = over
    self.timers.cancel('overspeed')
    if self.overspeed == over:
      return
    delay = OVERSPEED_ON_DELAY_MS if over else OVERSPEED_OFF_DELAY_MS
    if not over and self.overspeed_at > 0:
      delay = max(delay, OVERSPEED_MIN_ACTIVE_MS - (self.now - self.overspeed_at))
    self.timers.post('overspeed', self.now, delay)

  def _run_overspeed(self):
    if self.requested_overspeed != self.overspeed:
      self._set_overspeed(self.requested_overspeed)

  def _set_overspeed(self, over):
    if self.overspeed == over:
      return
    self.overspeed = over
    self.overspeed_at = self.now if over else 0
    if over:
      if self.onroad and not self.reverse and not self.timed_out:
        self._start_blink()
    elif not self.reverse:
      self._restore_fade()
    else:
      self._stop_blink()

  def _start_blink(self, resend=False):
    if not self.onroad or self.reverse or self.timed_out:
      return
    self._stop_blink()
    self._stop_brightness_sync()
    self.active = True
    fade = self._fade_ms()
    self._fade(self.brightness, self._warning2(), fade, self._warning_colors(), resend=resend)
    self.timers.post('warning_start', self.now, fade)

  def _run_warning_start(self):
    if not self.overspeed or not self.onroad or self.reverse or self.timed_out:
      return
    self.warning_started = True
    self._start_brightness_sync()
    self.timers.post('blink', self.now, 0)

  def _run_blink(self):
    if not self.overspeed or self.reverse:
      return
    brightness = self.brightness
    if brightness < LOW_LIGHT:
      if not self.warning_started or not self.low_light_warning:
        self._send(color_packet(*self._warning_colors()))
        self._send(brightness_packet(True, brightness, self._warning2()))
        self.warning_started = self.low_light_warning = True
        self.day_dimmed = False
        self.warning_sent = brightness
      elif self.warning_sent < 0 or abs(brightness - self.warning_sent) >= BRIGHTNESS_UPDATE_DELTA:
        self._send(brightness_packet(True, brightness, self._warning2()))
        self.warning_sent = brightness
      self.last_brightness = brightness
      self.timers.post('blink', self.now, LOW_LIGHT_CHECK_MS)
      return
    if not self.warning_started:
      self._send(color_packet(*self._warning_colors()))
      self.warning_started = True
      self.low_light_warning = self.day_dimmed = False
    elif self.low_light_warning:
      self.low_light_warning = self.day_dimmed = False
    dim = max(1, (brightness * DAY_WARNING_DIM_PERCENT + 50) // 100)
    self._send(brightness_packet(True, dim if self.day_dimmed else brightness, self._warning2()))
    self.last_brightness = brightness
    self.day_dimmed = not self.day_dimmed
    self.timers.post('blink', self.now, DAY_WARNING_STEP_MS)

  def _stop_blink(self):
    self.timers.cancel('blink', 'warning_start')
    self.warning_started = self.low_light_warning = self.day_dimmed = False
    self.warning_sent = -1

  def _restore_fade(self):
    """beginRestoreFade (v198): the profile's fade back to the driving light, then brightness polling 5 s later."""
    self.timers.cancel('blink')
    self._stop_blink()
    if not self.onroad or self.reverse or self.timed_out:
      return
    self._fade(self._active1(), self._active2(), self._fade_ms())
    self.timers.post('brightness_sync', self.now, BRIGHTNESS_SYNC_MS)

  # --- brightness sync ---
  def _start_brightness_sync(self):
    self.timers.cancel('brightness_sync')
    self._sync_brightness(True)
    self.timers.post('brightness_sync', self.now, BRIGHTNESS_SYNC_MS)

  def _stop_brightness_sync(self):
    self.timers.cancel('brightness_sync')
    self.last_brightness = -1

  def _run_brightness_sync(self):
    if self.reverse or self.timed_out or not self.onroad:
      return
    self._sync_brightness(False)
    self.timers.post('brightness_sync', self.now, BRIGHTNESS_SYNC_MS)

  def _sync_brightness(self, force):
    if not self.onroad or self.reverse or self.timed_out:
      return
    brightness = self._active1()
    if self.warning_started:
      self.last_brightness = brightness   # the HUD's reading, for the sync after the warning (see warning_sent)
      return
    # The HUD returned on an unchanged reading alone. A warning that ended before any sync saw a new reading faded to
    # that new reading and left the old one here, so a reading back at the old value never moved the light again
    # (Codex review 7): an unchanged reading only skips when the light is already there.
    if (not force and self.last_brightness >= 0 and abs(brightness - self.last_brightness) < BRIGHTNESS_UPDATE_DELTA
        and brightness == self.target[0]):
      return
    self.last_brightness = brightness
    zone2 = self._active2()
    if force or brightness != self.target[0] or zone2 != self.target[1] or self._active_colors() != tuple(self.target_rgb):
      self._fade(brightness, zone2, NORMAL_FADE_MS)

  # --- fades and packets ---
  def _fade(self, zone1, zone2, duration, colors=None, resend=False):
    if self._output_blocked():
      self._hard_off()   # startAmbientFade (v198): no fade while blocked, an OFF instead
      return
    colors = self._active_colors() if colors is None else colors
    target, target_rgb = [_clamp(zone1, 0, 100), _clamp(zone2, 0, 100)], [tuple(colors[0]), tuple(colors[1])]
    if not resend and target == self.target and target_rgb == self.target_rgb and (
        self.timers.pending('fade') or (self.current == target and self.current_rgb == target_rgb)):
      # Already there or on the way. The HUD restarted the fade anyway (setVehicleState ran for every payload, so a
      # manual override while parked kept a fade running and resent frames every 66 ms); the light is the same.
      return
    self.timers.cancel('fade')
    self._drop_pending_frames()
    self.fade_from = list(self.current)
    # A dark zone has no color: one lighting up starts in its target color and one going dark keeps its own. The HUD
    # mixed the colors anyway, so the overspeed red from the dark-off (whose color is white) lit up and went out through
    # a pinkish white that looked white at night (2026-12-18).
    self.fade_from_rgb = [target_rgb[z] if self.current[z] <= 0 else self.current_rgb[z] for z in range(2)]
    self.fade_to_rgb = [self.fade_from_rgb[z] if target[z] <= 0 else target_rgb[z] for z in range(2)]
    self.target, self.target_rgb = target, target_rgb
    self.fade_started = self.now
    self.fade_ms = max(0, int(duration))
    if self.target[0] > 0 or self.target[1] > 0:
      self.active = True
    self.timers.post('fade', self.now, min(FRAME_STEP_MS, self.fade_ms))

  def _run_fade(self):
    if self._output_blocked():
      return
    if not self.connected:
      self.fade_started = self.now   # the fade starts over once the module is there
      self.timers.post('fade', self.now, FRAME_STEP_MS)
      return
    if self.busy():
      self.timers.post('fade', self.now, FRAME_STEP_MS)
      return
    progress = 1.0 if self.fade_ms <= 0 else min(1.0, (self.now - self.fade_started) / self.fade_ms)
    eased = progress * progress * (3.0 - 2.0 * progress)

    def mix(start, end):
      return math.floor(start + (end - start) * eased + 0.5)   # Math.round

    zones = [mix(self.fade_from[i], self.target[i]) for i in range(2)]
    colors = [tuple(mix(self.fade_from_rgb[z][c], self.fade_to_rgb[z][c]) for c in range(3)) for z in range(2)]
    if progress >= 1.0:
      colors = list(self.target_rgb)   # a zone that went dark takes its target color unseen, so the fade counts as there
    self._apply_frame(zones, colors, progress >= 1.0)
    if progress < 1.0:
      self.timers.post('fade', self.now, FRAME_STEP_MS)

  def _apply_frame(self, zones, colors, finished):
    self.current = [_clamp(z, 0, 100) for z in zones]
    self.current_rgb = [tuple(_clamp(c, 0, 255) for c in rgb) for rgb in colors]
    if finished and self.current == [0, 0]:
      self.active = False
      self._send(OFF)
    else:
      self.active = True
      self._send_frame(color_packet(*self.current_rgb), brightness_packet(True, *self.current))

  def _send_frame(self, color, brightness):
    self._send(color)
    self._send(brightness)

  def _drop_pending_frames(self):
    self.queue = [p for p in self.queue if not (is_color(p) or is_brightness(p) or p == OFF)]

  def _send(self, data: bytes):
    if not self.connected:
      return   # the connect restore sends the state the module should be in
    if data == OFF:
      self._drop_pending_frames()     # v155: an off supersedes every queued color and brightness
    elif is_color(data):
      self.queue = [p for p in self.queue if not is_color(p)]
    elif is_brightness(data):
      self.queue = [p for p in self.queue if not is_brightness(p)]
    self.queue.append(data)

  def _hard_off(self):
    """hardAmbientOff (v198): also ends the overspeed warning (requested and active) and the brightness polling."""
    self.timers.cancel('fade', 'overspeed')
    self._stop_blink()
    self._stop_brightness_sync()
    self.requested_overspeed = self.overspeed = False
    self.overspeed_at = 0
    self.current = [0, 0]
    self.target = [0, 0]
    self.active = False
    self._send(OFF)

  def shutdown(self):
    """The bridge is leaving phone direct mode or stopping: the module keeps its last state, so leave it dark."""
    self.timers.due.clear()
    self.shut = True
    self._hard_off()

  def status(self) -> dict:
    return {'known': self.known, 'onroad': self.onroad, 'door': self.door, 'reverse': self.reverse,
            'manual': self.manual, 'manualId': self.manual_id[:40], 'overspeed': self.overspeed,
            'exitCourtesy': self.exit_courtesy, 'zones': list(self.current), 'target': list(self.target),
            'brightness': self.brightness, 'timedOut': self.timed_out}


def profile_json(profile) -> str:
  return json.dumps(profile, separators=(',', ':'), sort_keys=True)
