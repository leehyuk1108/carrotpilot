"""Read-only vehicle telemetry to Navdy; bounded navigation feedback to Carrot."""
from __future__ import annotations

import argparse
from contextlib import ExitStack
import fcntl
import json
import math
import os
from pathlib import Path
import queue
import select
import shlex
import signal
import subprocess
import threading
import time

from openpilot.selfdrive.navdy.navigation import FEEDBACK_PATH, STATUS_PATH
from openpilot.selfdrive.navdy.transport import AdbTransport, LineReader, encode_frame
from openpilot.selfdrive.navdy.bluetooth import BluetoothTransport, CONFIG_PATH, configured_connection
from openpilot.selfdrive.navdy.bluetooth_pipeline import STALL_TOLERANCE_NS
from openpilot.selfdrive.navdy.connection import UsbProbe
from openpilot.selfdrive.navdy.ambient import DoorMonitor, led_gamma, read_override, road_state
from openpilot.selfdrive.navdy.ambient_dark import DarkAmbient
from openpilot.selfdrive.navdy.ambient_direct import AmbientDirect
from openpilot.selfdrive.navdy import ambient_toggle as navdy_toggle
from openpilot.selfdrive.navdy.ambient_toggle import AmbientToggle, CancelClicks
from openpilot.selfdrive.navdy import trip_summary
from openpilot.selfdrive.navdy.trip_summary import TripSummary
from openpilot.selfdrive.navdy.model_navigation import ModelNavigationTracker, ModelRouteCache, age_model_feedback
from openpilot.selfdrive.navdy.diagnostics import LinkDiagnostics, public_error
from openpilot.selfdrive.navdy.feedback import is_no_observation
from openpilot.selfdrive.navdy.journal import CONNECT_TIMINGS, LocalJournal, sanitize
from openpilot.selfdrive.navdy.camera_objects import CameraObjects
from openpilot.selfdrive.navdy.radar_cues import RadarCues
from openpilot.selfdrive.navdy.vehicles import VehicleOverlay, annotate_camera
from openpilot.selfdrive.navdy.sprite_overlap import settle_overlaps
from openpilot.selfdrive.navdy.policy import link_policy, migrate_legacy_phone_direct, read_ambient_module, read_lane_change_min_kph
from openpilot.selfdrive.navdy.phone_hud import PhoneHud
from openpilot.selfdrive.navdy.phone_link import PhoneLink, PhoneTransport
from openpilot.selfdrive.navdy.phone_media_relay import PhoneMediaRelay
from openpilot.selfdrive.car.radar_display_alignment import read_alignment
from openpilot.selfdrive.navdy.usb_health import RecoveryGuard, UsbHealth, recovery_messages
from openpilot.selfdrive.navdy.usb_faults import UsbFaultRecorder

MAINTENANCE_STATE = Path('/data/hl-jetson')
JETSON_PYTHON = '/opt/carrot-jetlink/venv/bin/python'
JETSON_RELAY = '/opt/carrot-jetlink/current/openpilot/selfdrive/navdy/transport.py'
SERVICES = ['deviceState', 'pandaStates', 'carState', 'selfdriveState', 'controlsState', 'carControl',
            'carOutput', 'modelV2', 'radarState', 'liveTracks', 'longitudinalPlan', 'carrotMan',
            'wideRoadCameraState']   # phone direct mode: the ambient zone 1 brightness (ambient_direct.CameraBrightness)
DISPLAY_INTERVAL = 0.2
DISPLAY_MAX_AGE = 0.5
DEVICE_MAX_AGE = 1.5  # deviceState is published at 2 Hz.
BLUETOOTH_FAST_RETRY = 0.2
BLUETOOTH_FAST_RETRY_COOLDOWN = 30.0
# A USB link that drops after a healthy session (an adb 'Protocol error', 2026-11-26) is retried every
# USB_QUICK_RETRY for USB_QUICK_WINDOW instead of the 2-4-8 s backoff, which kept the HUD blank about 4 s per drop.
USB_QUICK_RETRY = 0.25
USB_QUICK_WINDOW = 4.0
BLUETOOTH_HEALTHY_SECONDS = 2.0
BLUETOOTH_ACK_MAX_GAP = 1.0
BLUETOOTH_ACK_MAX_AGE = 2.0  # how long a received ACK may wait for the display poll that counts it
# A link may now ride out a radio stall of up to STALL_TOLERANCE_NS before it fails, so it still counts as recently
# healthy that long after its last ACK (Codex review 2026-11-26: the 2 s bound cost the fast retry after every stall).
BLUETOOTH_HEALTHY_RECENT = STALL_TOLERANCE_NS / 1e9 + 0.5
# Phone direct mode (no HUD): the phone link runs on its own thread, so asking whether it is up again costs nothing.
PHONE_RETRY = 0.5


class BluetoothReconnect:
  """One quick retry for a recently healthy radio, not just an open socket."""
  def __init__(self):
    self.next_fast_retry = 0.0
    self.reset_session()

  def reset_session(self):
    self.first_ack = None
    self.last_ack = None

  def acknowledge(self, received_at, now):
    if not math.isfinite(received_at) or not 0 <= now - received_at <= BLUETOOTH_ACK_MAX_AGE:
      self.reset_session()
      return
    if self.last_ack is not None and received_at <= self.last_ack:
      return
    if self.last_ack is None or received_at - self.last_ack > BLUETOOTH_ACK_MAX_GAP:
      self.first_ack = received_at
    self.last_ack = received_at

  def healthy(self, now):
    return (self.first_ack is not None and self.last_ack - self.first_ack >= BLUETOOTH_HEALTHY_SECONDS
            and 0 <= now - self.last_ack <= BLUETOOTH_HEALTHY_RECENT)

  def take_fast_retry(self, now):
    if not self.healthy(now) or now < self.next_fast_retry:
      return False
    self.next_fast_retry = now + BLUETOOTH_FAST_RETRY_COOLDOWN
    return True


def atomic_json(path, value):
  temporary = path.with_suffix('.tmp')
  temporary.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':')))
  temporary.replace(path)


def connect_timings(connection):
  if not isinstance(connection, dict) or not isinstance(connection.get('steps'), list):
    return None
  steps = {step['phase']: step for step in connection['steps']
           if type(step) is dict and type(step.get('phase')) is str and step['phase'] in CONNECT_TIMINGS}
  return sanitize(steps, CONNECT_TIMINGS)


class SshTransport:
  def __init__(self, host, state=MAINTENANCE_STATE):
    from tools.jetlink.manage_jetson import address, paired_config, ssh_options  # noqa: TID251 -- operational tools live at repository root
    config = paired_config(state)
    relay = (["sudo", "-n", "/usr/bin/python3", "-u", "/run/carrot-data/hl-navdy/navdy_management.py", "relay"]
             if config.get('navdy_relay') == 'protected-tools-v1' else [JETSON_PYTHON, '-u', JETSON_RELAY, '--stdio'])
    remote = shlex.join(relay)
    self.process = subprocess.Popen(['ssh', *ssh_options(state), '-T', 'jetlink@' + address(host), remote],
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
    os.set_blocking(self.process.stdin.fileno(), False)
    os.set_blocking(self.process.stdout.fileno(), False)
    self.reader = LineReader()
    self.deadline = 0.0

  def connect(self):
    from openpilot.selfdrive.navdy.display import payload_from_messages
    # Old relays have no readiness handshake. An inactive bootstrap is compatible
    # with them and cannot forward active telemetry captured before SSH/ADB setup.
    self.exchange(payload_from_messages(seq=0, onroad=False))

  def recv(self, size):
    timeout = self.deadline - time.monotonic()
    if timeout <= 0 or not select.select([self.process.stdout], [], [], timeout)[0]:
      raise TimeoutError('Jetson Navdy relay response timed out')
    return os.read(self.process.stdout.fileno(), size)

  def exchange(self, payload):
    # First SSH setup may take longer; subsequent display/feedback exchanges are bounded.
    self.deadline = time.monotonic() + (6 if not getattr(self, 'connected', False) else 1)
    data = encode_frame(payload)
    while data:
      timeout = self.deadline - time.monotonic()
      if timeout <= 0 or not select.select([], [self.process.stdin], [], timeout)[1]:
        raise TimeoutError('Jetson Navdy relay write timed out')
      sent = os.write(self.process.stdin.fileno(), data)
      data = data[sent:]
    result = self.reader.receive(self)
    self.connected = True
    return result

  def close(self):
    self.process.terminate()
    try:
      self.process.wait(timeout=2)
    except subprocess.TimeoutExpired:
      self.process.kill()
      self.process.wait(timeout=2)
    self.process.stdin.close()
    self.process.stdout.close()


def jetson_candidates():
  try:
    from tools.jetlink.manage_jetson import candidates, discover, paired_config  # noqa: TID251 -- operational tools live at repository root
    config = paired_config(MAINTENANCE_STATE)
    return candidates(config, MAINTENANCE_STATE, discover())
  except (OSError, ValueError, ImportError, subprocess.SubprocessError):
    return []


def display_sources(sm):
  now = time.monotonic()
  sources = {}
  for service in SERVICES:
    received_age = now - sm.recv_time[service]
    published_age = now - sm.logMonoTime[service] / 1e9
    clock_ok = (sm.logMonoTime[service] > 0 and math.isfinite(received_age) and math.isfinite(published_age)
                and received_age >= 0 and published_age >= 0)
    age = max(received_age, published_age) if clock_ok else None
    limit = DEVICE_MAX_AGE if service in ('deviceState', 'pandaStates') else DISPLAY_MAX_AGE
    if not sm.seen[service]:
      reason = 'not_seen'
    elif not sm.valid[service]:
      reason = 'invalid'
    elif age is None:
      reason = 'invalid_timestamp'
    elif age >= limit:
      reason = 'stale'
    else:
      reason = ''
    sources[service] = {'usable': not reason, 'reason': reason, 'alive': bool(sm.alive[service]),
                        'valid': bool(sm.valid[service]), 'ageSeconds': round(age, 4) if age is not None else None}
  return sources


def usb_recovery_allowed(sm):
  sm.update(0)
  return recovery_messages(sm, time.monotonic())


def dark_ambient_inputs(sm, sources=None, tunnel=None) -> dict:
  """Road state, darkness, camera light view and radar tunnel flag for DarkAmbient, from fresh inputs only."""
  from openpilot.selfdrive.car.ambient_light import ambient_dark, camera_lights
  sources = display_sources(sm) if sources is None else sources
  car_state = sm['carState'] if sources['carState']['usable'] else None
  known_road = road_state(sm['deviceState'] if sources['deviceState']['usable'] else None,
                          sm['pandaStates'] if sources['pandaStates']['usable'] else None)
  usable = known_road is True and car_state is not None
  return {'onroad': known_road, 'dark': ambient_dark(car_state) if usable else None,
          'camera': camera_lights(car_state) if usable else None,
          'tunnel': tunnel if usable and tunnel in (True, False) else None}


def road_camera(sm, sources=None):
  """(exposure %, frame id) of the wide road camera while its state is fresh (the exposure is the comma screen's
  auto-brightness input; the frame id starts again near 0 when camerad restarts), else (None, None)."""
  sources = display_sources(sm) if sources is None else sources
  if not sources['wideRoadCameraState']['usable']:
    return None, None
  state = sm['wideRoadCameraState']
  value, frame = getattr(state, 'exposureValPercent', None), getattr(state, 'frameId', None)
  if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
    return None, None
  return float(value), int(frame) if isinstance(frame, int) and not isinstance(frame, bool) else None


def fresh_road_state(sm, sources=None) -> bool | None:
  """road_state from fresh deviceState/pandaStates only (None: unknown)."""
  sources = display_sources(sm) if sources is None else sources
  return road_state(sm['deviceState'] if sources['deviceState']['usable'] else None,
                    sm['pandaStates'] if sources['pandaStates']['usable'] else None)


def switch_road_state(sm, sources=None) -> bool | None:
  """Road state for the ambient switch: fresh_road_state, except that two things are an ignition-off (the end of the
  drive) even while the other input still says onroad:
  - a fresh deviceState that says not started: hardwared is between drives, and the next one gets a new id (Codex
    re-review 8: the panda sample that ended the drive may never reach the bridge);
  - a fresh pandaStates in which no panda of a known type has its ignition on (hardwared's own ignition test), while
    the last deviceState (up to DEVICE_MAX_AGE old) still says started, unless that drive started after the sample
    was published (Codex re-review 6, 7, 8)."""
  sources = display_sources(sm) if sources is None else sources
  device = sm['deviceState'] if sources['deviceState']['usable'] else None
  if device is not None and not device.started:
    return False
  pandas = sm['pandaStates'] if sources['pandaStates']['usable'] else None
  if pandas is not None and len(pandas) > 0 and not any(p.ignitionLine or p.ignitionCan for p in pandas
                                                        if str(getattr(p, 'pandaType', '')) != 'unknown'):
    started = int(getattr(device, 'startedMonoTime', 0) or 0) if device is not None else 0
    if started <= sm.logMonoTime['pandaStates']:
      return False
  return fresh_road_state(sm, sources)


def fresh_drive_id(sm, sources=None) -> int | None:
  """deviceState.startedMonoTime of the current drive from a fresh deviceState (None: unknown or not started)."""
  sources = display_sources(sm) if sources is None else sources
  if not sources['deviceState']['usable']:
    return None
  device = sm['deviceState']
  started = int(getattr(device, 'startedMonoTime', 0) or 0)
  return started if device.started and started > 0 else None


def trip_inputs(sm, sources=None) -> dict:
  """Road state and fresh carState/selfdriveState for TripSummary."""
  sources = display_sources(sm) if sources is None else sources
  usable = lambda service: sm[service] if sources[service]['usable'] else None
  return {'onroad': road_state(usable('deviceState'), usable('pandaStates')),
          'car_state': usable('carState'), 'selfdrive_state': usable('selfdriveState')}


def live_payload(sm, sequence, *, sources=None, door_open=False, ambient_override=None, vehicles=None, dark_ambient=None,
                 camera=None, tunnel=None, trip=None, radar_alignment=None, cues=None, ambient_toggle=None,
                 lane_change_min_kph=None):
  from openpilot.selfdrive.navdy.display import payload_from_messages, resolve_operating_state
  sources = display_sources(sm) if sources is None else sources

  def recent(service):
    # SubMaster's 100 ms liveness cutoff is shorter than this display's 200 ms
    # tick. Tolerate a missed tick, not an invalid message or an old queued frame.
    return sm[service] if sources[service]['usable'] else None

  device = recent('deviceState')
  onroad = device is not None and bool(device.started)
  car_state = recent('carState')
  known_road = road_state(device, recent('pandaStates'))
  if known_road is True and car_state is not None and car_state.canValid and not car_state.canTimeout:
    door_open = bool(car_state.doorOpen)
  payload = payload_from_messages(
    seq=sequence, onroad=onroad, car_state=car_state, selfdrive_state=recent('selfdriveState'),
    controls_state=recent('controlsState'), car_control=recent('carControl'), car_output=recent('carOutput'),
    model=recent('modelV2'), radar_state=recent('radarState'), longitudinal_plan=recent('longitudinalPlan'),
    carrot_man=recent('carrotMan'), door_open=door_open, radar_alignment=radar_alignment,
    lane_change_min_kph=lane_change_min_kph,
  )
  objects = lamps = None
  if camera is not None:
    camera_now = time.monotonic()
    objects, lamps = camera.snapshot(camera_now)  # one consistent observation: lamps carry the id they belong to
  if vehicles is not None:
    vehicles.update(payload, recent('modelV2'), recent('liveTracks'),
                    timestamp=sm.logMonoTime['liveTracks'] / 1e9, now=time.monotonic(), radar_alignment=radar_alignment,
                    camera_objects=objects)
  if camera is not None:
    annotate_camera(payload, recent('modelV2'), objects, lamps,
                    lanes=None if vehicles is None else vehicles.camera_lanes, now=camera_now)
  if vehicles is not None and cues is not None:
    try:
      cues.apply(payload, recent('radarState'), camera.radar() if camera is not None else None, recent('modelV2'),
                 now=time.monotonic(), v_ego=float(car_state.vEgo) if car_state is not None else math.nan,
                 radar_alignment=radar_alignment)
    except Exception:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception('navdy radar cues failed; drawing vehicles without them')
  if vehicles is not None:
    try:
      settle_overlaps(payload, recent('modelV2'))  # last: needs every entry's kind, yaw and sprite scale
    except Exception:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception('navdy sprite overlap pass failed; drawing every vehicle')
  # Offroad has no card/selfdrived messages. Ambient/power state instead comes
  # from fresh device/panda state; never grant active telemetry from this path.
  payload['displayPower'] = 'unknown' if known_road is None else 'onroad' if known_road else 'offroad'
  if known_road is not None:
    payload['onroad'] = known_road
    payload['ambientState'] = resolve_operating_state(connected=True, onroad=known_road,
                                                     door_open=door_open, gear=payload['gear'] if known_road else 'unknown')
  else:
    payload['ambientState'] = 'disconnected'
  user_override = ambient_override = led_gamma(ambient_override)
  if dark_ambient is not None:
    light = dark_ambient_inputs(sm, sources, tunnel)
    dark_override = dark_ambient.update(now=time.monotonic(), wall=time.time(), dark=light['dark'],
                                        onroad=light['onroad'], door_open=door_open,
                                        parked=payload['gear'] == 'park', user_override=ambient_override,
                                        camera=light['camera'], tunnel=light['tunnel'])
    if dark_override is not None:
      ambient_override = dark_override
  if ambient_toggle is not None:
    # The driver's cancel double click: its off wins over everything; its release only fills an empty slot.
    quiet = ambient_toggle.update(now=time.monotonic(), wall=time.time(), onroad=known_road, door_open=door_open,
                                  gear=payload['gear'], user_override=user_override)
    if quiet is not None and (ambient_toggle.active or ambient_override is None):
      ambient_override = quiet
  if ambient_override is not None:
    payload['ambientOverride'] = ambient_override
  if trip is not None:
    summary = trip.payload(time.monotonic())
    if summary is not None:
      payload['tripSummary'] = summary  # post-drive screen on the Navdy (v182); absent otherwise
  if payload['active'] and 'navPathLeft' not in payload:
    # The HUD retains geometry when keys are omitted; empty arrays explicitly clear it.
    payload.update(navPathLeft=[], navPathRight=[], navLaneLeft=[], navLaneRight=[])
  return payload


def run(*, feedback=FEEDBACK_PATH, status=STATUS_PATH, duration=None, bluetooth_config=CONFIG_PATH):
  from openpilot.cereal import messaging
  from openpilot.common.swaglog import cloudlog
  sm = messaging.SubMaster(SERVICES)
  lock_path = feedback.with_suffix('.lock')
  with lock_path.open('a') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    transport = None
    transport_name = 'usb'
    hud_transport_name = transport_name   # transport_name before phone direct took it over
    connected_at = 0.0
    sequence = 0
    start = time.monotonic()
    next_attempt = 0.0
    candidate_index = 0
    failures = 0
    usb_quick_until = 0.0
    usb_session_healthy = False  # this USB session got replies for 2 s or more
    bluetooth_reconnect = BluetoothReconnect()
    bluetooth_connect = None
    peer = None
    bluetooth_only = False
    legacy_bluetooth_only = False
    policy = None
    connection_mode = 0
    config_error = ''
    config_checked = -math.inf
    move_error = ''
    radar_alignment = None
    lane_change_min_kph = None
    last_handover = None
    last_connected_transport = None
    previous_available = False
    extended_feedback = False
    feedback_received_at = -math.inf
    last_display_dropout = None
    model_navigation = ModelNavigationTracker()
    model_route_path = feedback.with_name(feedback.stem + '-model-route.json')
    model_route_cache = ModelRouteCache(model_route_path, atomic_json)
    vehicles = VehicleOverlay()
    cues = RadarCues()
    camera = CameraObjects()
    doors = DoorMonitor(camera=camera)
    dark_ambient = DarkAmbient()
    observe_dark = True
    ambient_toggle = AmbientToggle(store=navdy_toggle.STORE_PATH)  # a restarted bridge keeps the drive's choice
    cancel_clicks = CancelClicks()
    trip = TripSummary(save_path=trip_summary.SAVE_PATH)  # a restarted bridge resumes the ignition's trip
    observe_trip = True
    diagnostics = LinkDiagnostics(cloudlog.event, journal=LocalJournal())
    recovery_events = queue.Queue(maxsize=32)
    def record_recovery(*args, **kwargs):
      try:
        recovery_events.put_nowait((args, kwargs))
      except queue.Full:
        pass
    def drain_recovery():
      for _ in range(32):
        try:
          args, kwargs = recovery_events.get_nowait()
        except queue.Empty:
          break
        diagnostics.record(*args, **kwargs)
    usb_health = UsbHealth(status.with_suffix('.usb-recovery.json'), RecoveryGuard(), record_recovery)
    def usb_transport():
      candidate = AdbTransport()
      candidate.usb_health = usb_health
      return candidate
    usb_probe = UsbProbe(usb_transport)
    usb_faults = UsbFaultRecorder()
    phone_link = None
    ambient_direct = None   # phone direct mode only: the comma drives the ambient module itself (no Navdy HUD)
    ambient_module = False  # NavdyAmbientModule: the car has a module for it (most have none)
    retired_ambient = []    # closed ones whose worker may still be sending the OFF and letting go of the module
    def last_ambient_status():
      last = ambient_direct if ambient_direct is not None else (retired_ambient[-1] if retired_ambient else None)
      return last.status() if last is not None else None
    phone_waiting_status = -math.inf
    try:
      diagnostics.record('bridge_started')
      doors.start()
      cancel_clicks.start()
      while duration is None or time.monotonic() - start < duration:
        tick = time.monotonic()
        drain_recovery()
        sm.update(0)
        sequence += 1
        if observe_dark:
          try:
            # Also while the Navdy link is down, so a stop or daylight in between clears the camera record.
            dark_ambient.observe(now=time.monotonic(), **dark_ambient_inputs(sm, tunnel=camera.tunnel()))
          except Exception:
            observe_dark = False
            cloudlog.exception('navdy dark ambient observe failed; observing only with payloads')
        try:
          # Every loop, linked or not: a double click switches and an ignition-off or a new drive starts it on.
          ambient_toggle.observe(onroad=switch_road_state(sm), clicks=cancel_clicks.take(), drive=fresh_drive_id(sm))
        except Exception:
          cloudlog.exception('navdy ambient toggle observe failed')
        if observe_trip:
          try:
            # Every loop, linked or not, so the trip covers the whole ignition cycle.
            trip.observe(now=time.monotonic(), **trip_inputs(sm))
          except Exception:
            observe_trip = False
            cloudlog.exception('navdy trip summary failed; no post-drive summary this run')
        if tick - config_checked >= 5:
          config_checked = tick
          radar_alignment = read_alignment()  # display only; never raises; None unless the last car was a Traverse
          lane_change_min_kph = read_lane_change_min_kph()  # display only; never raises
          old_policy = policy
          try:
            peer, legacy_bluetooth_only = configured_connection(bluetooth_config)
            config_error = ''
          except (OSError, ValueError) as error:
            peer, config_error = None, str(error)[:160]
          try:
            if migrate_legacy_phone_direct():
              diagnostics.record('phone_direct_moved_to_navigation_input')
            move_error = ''
          except Exception as error:   # the old value still reads as phone direct; the next check tries again
            if str(error) != move_error:   # once per cause, not every 5 s
              move_error = str(error)
              cloudlog.exception('navdy phone direct setting move failed')
          # The saved input and connection mode, except that with network saved the Navdy HUD/Bluetooth link
          # carrot_serv still reads stays until it restarts (policy.link_policy; kept in /dev/shm, so a restart of
          # this process alone keeps it too). Never raises.
          policy, connection_mode, mode_error = link_policy(legacy_bluetooth_only, keep=True, previous=old_policy)
          if mode_error:
            config_error = mode_error
          bluetooth_only = policy == 'bluetooth_only'
          if policy == 'phone_direct' and phone_link is None:
            # Its thread logs through the recovery queue, which this loop drains: diagnostics stay single-threaded.
            phone_link = PhoneLink(PhoneHud(media=PhoneMediaRelay()),
                                   log=lambda kind, **fields: record_recovery(kind, transport='phone', **fields))
            phone_link.start()
          elif policy != 'phone_direct' and phone_link is not None:
            phone_link.close()
            phone_link = None
          ambient_module = read_ambient_module()   # never raises; off unless set
          if policy == 'phone_direct' and ambient_module and ambient_direct is None:
            # Its worker takes the module only once every earlier worker let go of it (ambient_direct.LINK_LOCK).
            ambient_direct = AmbientDirect(log=lambda kind, **fields: record_recovery(kind, transport='ambient', **fields))
            ambient_direct.start()
          elif (policy != 'phone_direct' or not ambient_module) and ambient_direct is not None:
            ambient_direct.close(wait=0)   # dark, then the module is free for a Navdy again; its worker finishes that
            retired_ambient = [old for old in retired_ambient if old.alive()] + [ambient_direct]
            ambient_direct = None
          if old_policy != policy or (transport is not None and transport_name == 'bluetooth' and peer != transport.peer):
            closing = transport_name if transport is not None else None
            if policy == 'phone_direct':
              # From here this loop only waits for the phone link (its own thread) and never makes a connect attempt
              # that would name it: the journal (this event when nothing is open, periodic_status) names the phone,
              # not the 'usb' start value or the last HUD link tried. An open link still closes under its own name.
              if transport_name != 'phone':
                hud_transport_name = transport_name
              transport_name = 'phone'
            elif transport_name == 'phone':
              # Leaving it: the HUD modes' name from before, until a connect attempt names the link, so the first
              # records and a config error's retry (backoff and message) are theirs, not the phone link's (Codex 9, 10).
              transport_name = hud_transport_name
            diagnostics.record('policy_changed', transport=closing or transport_name, bluetoothOnly=bluetooth_only)
            if transport is not None:
              transport.close()
              diagnostics.record('transport_closed', transport=closing)
            transport = None
            bluetooth_reconnect.reset_session()
            usb_probe.close()
            usb_probe = UsbProbe(usb_transport)
            feedback.unlink(missing_ok=True)
            extended_feedback = False
            model_navigation.clear('model_link_changed')
            model_route_cache.update(model_navigation)
            next_attempt, failures, candidate_index = 0.0, 0, 0
            if old_policy is not None:
              atomic_json(status, {'updatedAt': time.monotonic(), 'connected': False,
                                   'transportPolicy': policy, 'connectionMode': connection_mode,
                                   'reason': 'connection_mode_changed'})
        if not bluetooth_only and transport_name in ('bluetooth', 'jetson') and transport is not None:
          ready = usb_probe.poll(tick)
          if ready is not None:
            diagnostics.record('usb_handover', transport=transport_name)
            transport.close()
            diagnostics.record('transport_closed', transport=transport_name)
            usb_probe.close()
            usb_probe = UsbProbe(usb_transport)
            transport = ready
            transport.usb_health = usb_health
            usb_health.verified(getattr(transport, 'serial', None))
            bluetooth_reconnect.reset_session()
            feedback.unlink(missing_ok=True)
            extended_feedback = False
            model_navigation.clear('model_link_changed')
            model_route_cache.update(model_navigation)
            if ready is not None:
              transport_name, connected_at = 'usb', time.monotonic()
              diagnostics.record('transport_open', transport=transport_name, connectedAt=connected_at, local_only=True)
            next_attempt, failures = 0.0, 0
            sm.update(0)
        if ambient_direct is not None:
          try:
            # Every loop, phone linked or not: doors, ignition and the dark-off and switch overrides need no phone.
            ambient_sources = display_sources(sm)
            ambient_payload = live_payload(sm, sequence, sources=ambient_sources, door_open=doors.door_open,
                                           ambient_override=read_override(), dark_ambient=dark_ambient,
                                           tunnel=camera.tunnel(), ambient_toggle=ambient_toggle)
            linked = phone_link is not None and phone_link.connected()
            exposure, frame = road_camera(sm, ambient_sources)
            ambient_direct.update(ambient_payload, dark=dark_ambient_inputs(sm, ambient_sources, camera.tunnel())['dark'],
                                  camera_limit=phone_link.hud.camera_limit() if linked else 0, exposure=exposure, frame=frame)
          except Exception:
            cloudlog.exception('navdy ambient direct update failed')
        diagnostics.periodic(connected=transport is not None, transport=transport_name, bluetooth_only=bluetooth_only,
                             retry_in=next_attempt - tick, wireless=getattr(transport, 'last_exchange', None))
        if transport is None and tick < next_attempt:
          time.sleep(0.1)
          continue
        if transport is None and policy == 'phone_direct' and (phone_link is None or not phone_link.connected()):
          # The phone link retries on its own thread; until it is up there is nothing to attempt or to log here.
          if tick - phone_waiting_status >= 1.0:
            phone_waiting_status = tick
            atomic_json(status, {'updatedAt': tick, 'connected': False, 'transport': 'phone',
                                 'transportPolicy': policy, 'connectionMode': connection_mode,
                                 'phoneLink': phone_link.status() if phone_link is not None else None,
                                 'ambientDirect': ambient_direct.status() if ambient_direct is not None else None,
                                 'ambientModule': ambient_module,
                                 'diagnostics': diagnostics.snapshot(), 'reason': 'phone_link_waiting'})
          time.sleep(0.1)
          continue
        phase = 'connect'
        diagnostics.begin_phase(phase)
        try:
          if transport is None:
            vehicles.clear()
            bluetooth_reconnect.reset_session()
            if policy == 'invalid':
              raise ValueError(config_error)
            transport_name = 'phone' if policy == 'phone_direct' else 'bluetooth' if bluetooth_only else 'usb'
            diagnostics.record('connect_attempt', transport=transport_name)
            try:
              if transport_name == 'phone':
                # No HUD: the comma is the phone's HUD. Never a cable, a Navdy peer or a Jetson relay in this mode.
                transport = PhoneTransport(phone_link)
              elif bluetooth_only:
                if peer is None:
                  raise ConnectionError(config_error or 'Bluetooth-only mode requires an enabled paired peer')
                transport = BluetoothTransport(peer)
              else:
                transport = usb_transport()
              transport.connect()
            except (OSError, ValueError, subprocess.SubprocessError) as connect_error:
              if transport_name == 'bluetooth':
                bluetooth_connect = getattr(transport, 'connect_diagnostics', None)
              diagnostics.record('connect_failed', transport=transport_name,
                                  reason=public_error(connect_error),
                                  phaseMs=(time.monotonic() - diagnostics.phase_started) * 1000,
                                  connectTimings=connect_timings(bluetooth_connect) if transport_name == 'bluetooth' else None)
              if transport is not None:
                transport.close()
              transport = None
              if bluetooth_only or transport_name == 'phone':
                raise
              # The cable dropped just now: no Jetson relay detour (its connect waits 4 s) while the cable is retried
              # quickly; a configured Bluetooth peer is still tried as before (Codex review 2026-11-26 P2).
              hosts = [] if time.monotonic() < usb_quick_until else jetson_candidates()
              options = ([('bluetooth', peer)] if peer and policy != 'usb_only' else [])
              options.extend(('jetson', host) for host in hosts)
              if not options:
                if policy == 'usb_only':
                  raise ConnectionError('Navdy USB not found; no paired Jetson relay (wired mode)') from None
                raise ConnectionError(config_error or 'Navdy USB not found; no paired Jetson or enabled Bluetooth peer') from None
              transport_name, target = options[candidate_index % len(options)]
              candidate_index += 1
              diagnostics.record('connect_attempt', transport=transport_name)
              if transport_name == 'bluetooth':
                transport = BluetoothTransport(target)
                transport.connect()
              else:
                transport = SshTransport(target)
                transport.connect()
            if transport_name == 'bluetooth':
              bluetooth_connect = getattr(transport, 'connect_diagnostics', None)
            connected_at = time.monotonic()
            usb_session_healthy = False
            diagnostics.record('transport_open', transport=transport_name, connectedAt=connected_at,
                                connectTimings=connect_timings(bluetooth_connect) if transport_name == 'bluetooth' else None)
            # Discovery/service startup can block. Drain fresh messages before sending.
            sm.update(0)
          phase = 'payload'
          diagnostics.begin_phase(phase)
          captured_ns = time.monotonic_ns()
          sources = display_sources(sm)
          try:
            # A connect or a USB handover may have refreshed sm with an ignition-off or a new drive since the loop's
            # observe: settle the switch on the very snapshot (sources) this payload is built from.
            ambient_toggle.observe(onroad=switch_road_state(sm, sources), drive=fresh_drive_id(sm, sources))
          except Exception:
            cloudlog.exception('navdy ambient toggle observe failed')
          device = sm['deviceState'] if sources['deviceState']['usable'] else None
          camera_on = doors.gm and device is not None and bool(device.started)
          # Phone direct: the ambient inputs went to AmbientDirect at the top of this loop; the phone never reads them.
          hud_ambient = ambient_direct is None
          payload = live_payload(sm, sequence, sources=sources, door_open=doors.door_open,
                                 ambient_override=read_override() if hud_ambient else None, vehicles=vehicles,
                                 dark_ambient=dark_ambient if hud_ambient else None,
                                 camera=camera if camera_on else None, tunnel=camera.tunnel(), cues=cues,
                                 trip=trip if observe_trip else None, radar_alignment=radar_alignment,
                                 ambient_toggle=ambient_toggle if hud_ambient else None,
                                 lane_change_min_kph=lane_change_min_kph)
          payload['modelRoute'] = model_navigation.request(time.monotonic())
          car_state = sm['carState']
          diagnostics.sources(sources, payload,
                              can_valid=car_state.canValid if sources['carState']['usable'] else True,
                              can_timeout=car_state.canTimeout if sources['carState']['usable'] else False)
          phase = 'exchange'
          diagnostics.begin_phase(phase)
          exchange_started = time.monotonic()
          if transport_name == 'bluetooth':
            replies = transport.exchange_batch(payload, captured_ns=captured_ns)
          else:
            response = transport.exchange(payload)
            received = time.monotonic()
            replies = [(response, received, (received - exchange_started) * 1000.)]
          received = time.monotonic()
          diagnostics.exchanged(len(replies))
          phase = 'feedback'
          diagnostics.begin_phase(phase)
          latest_feedback = None
          for response, reply_received, elapsed_ms in replies:
            diagnostics.feedback(response, transport=transport_name, received_at=reply_received, elapsed_ms=elapsed_ms,
                                 wireless=getattr(transport, 'last_exchange', None))
            if transport_name == 'bluetooth':
              bluetooth_reconnect.acknowledge(reply_received, received)
            if is_no_observation(response):
              continue
            if (type(reply_received) not in (int, float) or not math.isfinite(reply_received)
                or not 0 <= reply_received <= received or reply_received <= feedback_received_at):
              continue
            had_model_field = 'modelNavigation' in response
            age_model_feedback(response, elapsed_ms)
            if not had_model_field or is_no_observation(response):
              # Aging may insert or replace the model with null. This was a
              # real observation, so preserve its navigation clear, not a
              # synthetic two-null discard sentinel in the reader's file.
              response.pop('modelNavigation', None)
            model_navigation.accept(response.get('modelNavigation'), reply_received, received)
            latest_feedback = response, reply_received
            feedback_received_at = reply_received
          model_navigation._fresh(received)
          cache_token = model_route_cache.update(model_navigation)
          if transport_name == 'usb':
            # Every new cable loss starts with the configured wireless peer,
            # not the next failed relay left over from an earlier handover.
            candidate_index = 0
          if last_connected_transport is not None and last_connected_transport != transport_name:
            last_handover = {'at': received, 'from': last_connected_transport, 'to': transport_name}
          last_connected_transport = transport_name
          healthy = bluetooth_reconnect.healthy(received) if transport_name == 'bluetooth' else received - connected_at >= 2
          if transport_name == 'usb' and healthy:
            usb_session_healthy = True  # a real reply 2 s or more into the session (Codex review 2026-11-26 P2)
          if healthy:
            failures = 0
            if transport_name == 'bluetooth':
              # Retry a proven wireless link first after a transient loss. A
              # failed reconnect still advances to the paired Jetson relays.
              candidate_index = 0
          missing = {service: sources[service]['reason'] for service in ('deviceState', 'carState', 'selfdriveState')
                     if not sources[service]['usable']}
          car_state = sm['carState']
          if sources['carState']['usable'] and (not car_state.canValid or car_state.canTimeout):
            missing['carState'] = 'can_invalid' if not car_state.canValid else 'can_timeout'
          if previous_available and missing:
            last_display_dropout = {'at': received, 'sources': missing}
          previous_available = not missing
          # No observation (including discard ACKs) must not refresh the old
          # receipt or clear it. A later malformed/real-clear ACK still wins.
          if latest_feedback is not None:
            response, reply_received = latest_feedback
            extended_feedback = 'navigationFeedback' in response
            atomic_json(feedback, {'receivedAt': reply_received, 'feedback': response, 'modelRouteCacheToken': cache_token})
          phase = 'status'
          diagnostics.begin_phase(phase)
          atomic_json(status, {'updatedAt': received, 'connected': True, 'transport': transport_name,
                               'connectedAt': connected_at, 'extendedFeedback': extended_feedback,
                               'display': {'sequence': sequence, 'onroad': payload['onroad'], 'active': payload['active'],
                                           'ambientState': payload['ambientState'], 'sources': sources,
                                           'vehicleCount': len(payload['navVehicles']),
                                           'radarAlignment': None if radar_alignment is None else list(radar_alignment.key())},
                               'power': payload['displayPower'],
                               'ambient': {'doorOpen': payload['doorOpen'], 'gmDoorMonitor': doors.gm, 'error': doors.error,
                                           'darkOff': dark_ambient.state(), 'toggle': ambient_toggle.state(),
                                           'clicksError': cancel_clicks.error},
                               'camera': {'objects': len(camera.objects(time.monotonic())),
                                          'lamps': camera.lead_lamps(time.monotonic()) is not None,
                                          'error': doors.camera_error},
                               'lastDisplayDropout': last_display_dropout,
                               'lastHandover': last_handover, 'wirelessConfigured': peer is not None,
                               'transportPolicy': policy, 'connectionMode': connection_mode,
                               'wireless': getattr(transport, 'last_exchange', None),
                               'bluetoothConnect': bluetooth_connect,
                               'modelNavigation': {'routeReady': bool(model_navigation.points),
                                                   'reason': model_navigation.reason},
                               'phoneLink': phone_link.status() if phone_link is not None else None,
                               'ambientDirect': ambient_direct.status() if ambient_direct is not None else None,
                               'ambientModule': ambient_module,
                               'diagnostics': diagnostics.snapshot(),
                               'reason': ''})
          diagnostics.end_phase()
        except (OSError, ValueError, subprocess.SubprocessError) as error:
          failed_at = time.monotonic()  # before any cleanup (a forward removal can take seconds)
          if transport_name == 'usb' and phase == 'exchange' and usb_session_healthy:
            usb_quick_until = failed_at + USB_QUICK_WINDOW
          usb_session_healthy = False
          if transport_name == 'usb' and phase == 'exchange':
            usb_faults.capture(getattr(transport, 'serial', None))
          if transport_name == 'bluetooth' and transport is not None and phase == 'connect':
            bluetooth_connect = getattr(transport, 'connect_diagnostics', None)
            # The USB-first fallback bypasses the initial connect_failed handler.
            diagnostics.record('connect_failed', transport=transport_name,
                                phaseMs=(time.monotonic() - diagnostics.phase_started) * 1000,
                                connectTimings=connect_timings(bluetooth_connect))
          fast_retry = (transport_name == 'bluetooth' and phase == 'exchange' and isinstance(error, OSError)
                        and bluetooth_reconnect.take_fast_retry(time.monotonic()))
          bluetooth_reconnect.reset_session()
          diagnostics.failure(phase=phase, transport=transport_name, error=error, connected_at=connected_at,
                              wireless=getattr(transport, 'last_exchange', None))
          diagnostics.end_phase()
          if transport_name in ('bluetooth', 'jetson'):
            usb_probe.close()
            usb_probe = UsbProbe(usb_transport)
          if transport is not None:
            transport.close()
            diagnostics.record('transport_closed', transport=transport_name)
            transport = None
          feedback.unlink(missing_ok=True)
          extended_feedback = False
          model_navigation.clear('model_disconnected')
          model_route_cache.update(model_navigation)
          # only a failing cable attempt: a Bluetooth fallback keeps its own fast-retry rule and backoff
          # (Codex review 2026-11-26 P2)
          quick_usb = transport_name == 'usb' and not bluetooth_only and time.monotonic() < usb_quick_until
          if not quick_usb:
            failures += 1
          if transport_name == 'phone':
            retry_delay = PHONE_RETRY
          elif fast_retry:
            retry_delay = BLUETOOTH_FAST_RETRY
          elif quick_usb:
            retry_delay = USB_QUICK_RETRY
          else:
            retry_delay = min(10, 2 ** min(failures, 4))
          diagnostics.record('retry_scheduled', transport=transport_name, retryInSeconds=retry_delay, fastRetry=fast_retry)
          atomic_json(status, {'updatedAt': time.monotonic(), 'connected': False, 'transport': transport_name,
                               'transportPolicy': policy, 'connectionMode': connection_mode,
                               'retryInSeconds': retry_delay, 'wirelessConfigured': peer is not None,
                               'bluetoothConnect': bluetooth_connect,
                               'phoneLink': phone_link.status() if phone_link is not None else None,
                               'ambientDirect': ambient_direct.status() if ambient_direct is not None else None,
                               'ambientModule': ambient_module,
                               'diagnostics': diagnostics.snapshot(),
                               'reason': public_error(error) if transport_name in ('bluetooth', 'phone') else str(error)[:200]})
          next_attempt = time.monotonic() + retry_delay
        time.sleep(max(0, DISPLAY_INTERVAL - (time.monotonic() - tick)))
    finally:
      # Every cleanup runs even if an earlier resource or status write fails.
      # Journal close is last and only joins its daemon for a bounded interval.
      with ExitStack() as cleanup:
        cleanup.callback(usb_faults.close)
        cleanup.callback(diagnostics.close)
        cleanup.callback(lambda: atomic_json(status, {'updatedAt': time.monotonic(), 'connected': False, 'reason': 'bridge_stopped',
                                                      'bluetoothConnect': bluetooth_connect,
                                                      'ambientDirect': last_ambient_status(),
                                                      'diagnostics': diagnostics.snapshot()}))
        cleanup.callback(diagnostics.record, 'bridge_stopped', timings=diagnostics.timings,
                         exchanges=diagnostics.exchanges, replies=diagnostics.replies, feedback=diagnostics.feedback_stats)
        cleanup.callback(model_route_path.unlink, missing_ok=True)
        cleanup.callback(feedback.unlink, missing_ok=True)
        if transport is not None:
          cleanup.callback(transport.close)
        cleanup.callback(usb_probe.close)
        cleanup.callback(doors.close)
        cleanup.callback(cancel_clicks.close)
        cleanup.callback(drain_recovery)   # what the phone and ambient workers logged while letting go (shutdown OFF, NACK)
        if phone_link is not None:
          cleanup.callback(phone_link.close)
        hurry = SYSTEM_STOP.is_set()
        for old in retired_ambient:
          if old.alive():
            cleanup.callback(old.close, hurry=hurry)   # still letting go after a mode change: give it the time
        if ambient_direct is not None:
          cleanup.callback(ambient_direct.close, hurry=hurry)   # first: the lights go dark before the bridge is gone
        if hurry:
          # before any of those waits: every worker starts on its OFF and Disconnect now, so they share HURRY_S
          for direct in (ambient_direct, *retired_ambient):
            if direct is not None:
              cleanup.callback(direct.close, wait=0, hurry=True)


# Set by SIGTERM. The manager stops the bridge with SIGINT and gives it 5 s; SIGTERM comes from systemd stopping
# comma.service at a system reboot or poweroff, which SIGKILLs it 1 s later and stops bluetoothd alongside.
SYSTEM_STOP = threading.Event()


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--feedback-file', type=Path, default=FEEDBACK_PATH)
  parser.add_argument('--status-file', type=Path, default=STATUS_PATH)
  parser.add_argument('--duration', type=float)
  args = parser.parse_args()

  def stop(*_args):
    SYSTEM_STOP.set()
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGINT, signal.SIG_IGN)   # the manager's own SIGINT follows: it must not cut the hurried close
    raise SystemExit(0)

  signal.signal(signal.SIGTERM, stop)
  run(feedback=args.feedback_file, status=args.status_file, duration=args.duration)


if __name__ == '__main__':
  main()
