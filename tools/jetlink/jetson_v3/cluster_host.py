"""Run the installed WIP-FR cluster unmodified on the Jetson GPU and its local USB panel."""
from dataclasses import replace
import json
from pathlib import Path
import sys
import threading
import time

from cluster_link import PACKET, RUN, hud
import hud as bridge
import hud_road
import hud_window
import socket_power

hud.HUD_PACKET = PACKET
CONNECTED = RUN / 'connected'
STORE = Path('/var/lib/hl-cluster/screens.json')
RENDERER = STORE.with_name('renderer.json')  # what the renderer was last made with
STREAM = RUN / 'stream.json'  # the panel that is set up for video
WOKEN = RUN / 'woken'  # nap.py: when the comma woke this Jetson, normally because the car was unlocked
DEVICES, COMMA, DRIVER = Path('/sys/bus/usb/devices'), ('1209', '0001'), 'jetlink driver'  # daemon.name_driver on the comma
ALONE = RUN / 'alone'  # The comma has said that nobody is at the car, only an update or a model is to be done. For start() after main(), too.
MARK = 45.  # s for which it counts (cluster_screens.WELCOME_S)
GOING = 3.  # s for a welcome that was taken back to leave the screen
MISSING = 4., 15., 60.  # s that the panel is not on the USB, with the comma's data there, when the sockets are switched off and on
WAKE_DARK = .15  # s the panel stays dark for the first frames when it needs no setup (cluster_screens.WAKE_DARK_S otherwise)


# s without data from the comma before the panel goes dark. A packet .5 s late (twice on 2026-12-26), or the comma setting its USB
# up anew (6 s), is not the ignition going off, but this program ended for it, and starting again takes 6 s at best.
# Only what the comma asked for lasts this long: what the car says is gone from the screen at once (Source).
HOLD = 10.
# s of unbroken data after that before it is drawn again. The first packet may be a late one, and the comma repeats what it had.
SETTLE = 1.
# What the live source remembers of the drive, besides its parser. The rest are settings, and its readers.
MEMORY = ('_deceleration_match', '_nav_signal', '_nav_signal_source', '_next_signal_read', '_held_navi_traffic_light',
          '_held_navi_traffic_light_received_t', '_alert_onroad', '_alert_onroad_started_t', '_selfdrive_seen_onroad', '_nav_route_coords',
          '_nav_route_model_path', '_nav_route_anchor', '_carrot_navi', '_carrot_navi_generation', '_carrot_navi_next_expiry_s',
          '_cached_live_debug', '_cached_navi_debug', '_cached_navi_image', '_next_debug_param_read_t', '_next_car_params_read_t')
_last = None
_woken = None  # the last mark that woken() has seen
_dark_until = 0.  # time.monotonic()
_sockets = ''  # what sockets_on() said last


def event(message):
  print(f'WIP-FR {time.clock_gettime(time.CLOCK_BOOTTIME):.3f} {message}', flush=True)


def current():
  record = hud.read_snapshot()
  return record[1] if record else {}


def since():
  """When the data that is coming now began to come without a gap (cluster_link.receive), or None."""
  try:
    return float((RUN / 'since').read_text()) if current() else None
  except (OSError, ValueError):
    return 1.  # sent by a receiver of before an update


def recent():
  global _last
  record = hud.read_snapshot()
  if record:
    _last = record
  return _last[1] if _last and time.monotonic() - _last[0] < HOLD else {}


def woken():
  """When the comma has woken this Jetson (time.monotonic()), once, or None. Its data is 2 s away, so go by what it last said until then.
  The mark stays until it is known for whom (take_back), because this program may be started anew before."""
  global _last, _woken
  try:
    at = float(WOKEN.read_text())
  except (OSError, ValueError):
    return None
  ago = time.clock_gettime(time.CLOCK_BOOTTIME) - at
  if at == _woken or not 0 <= ago < MARK:
    return None
  _woken = at
  if _last is not None:
    _last = time.monotonic(), _last[1]
  return time.monotonic() - ago


def since_nap(woke):
  """The comma's data, but none from before the nap: the clock stood still in it, so that may not look old yet."""
  record = hud.read_snapshot()
  return record[1] if record and record[0] > woke else {}


def comma_name():
  """What the comma calls itself on the USB, or None as long as it is not there."""
  try:
    for entry in DEVICES.glob('*-*'):
      if ':' not in entry.name and ((entry / 'idVendor').read_text().strip(), (entry / 'idProduct').read_text().strip()) == COMMA:
        return (entry / 'configuration').read_text().strip() or None
  except OSError:  # It comes or goes just now.
    pass
  return None


def nobody(data, woke=True):
  """Whether the comma says that no driver is there. It does not know of one as long as its Jetson does not sleep. One of before is silent."""
  return data.get('door') is not True and (data.get('errand') is True or woke and data.get('driver') is False)


def dismiss(screens):
  """No welcome, but one for the driver who comes later."""
  ALONE.touch()
  if (hold := screens.read_hold()) and hold[0] == screens.WELCOME:
    screens.write_hold(screens.WELCOME, 0.)  # noqa: TID251


def take_back(screens, woke):
  """The welcome is made ready right after the nap, in the dark. It is lit when the comma has said that a driver is there: with its name on
  the USB, or with its first data. That has the last word."""
  global _dark_until
  end = time.monotonic() + screens.WELCOME_S
  try:
    while (now := time.monotonic()) < end:
      if data := since_nap(woke):
        alone = nobody(data)
        if alone:
          event('nobody')
          dismiss(screens)
        _dark_until = now + GOING if alone else 0.
        return
      if comma_name() == DRIVER:
        _dark_until = 0.
      time.sleep(.02)
  finally:
    WOKEN.unlink(missing_ok=True)


class Params(bridge.DisplayParams):
  def get(self, key, *args, **kwargs):
    if not self.values:
      self.values = recent().get('params', {})
    if key == 'ClusterHud':
      data = recent().get('params', {})
      import base64
      return b'1' if all(base64.b64decode(data.get(k, '')) == b'1' for k in (key, 'ClusterHudOutput')) else b'0'
    return super().get(key, *args, **kwargs)

  def put_bool_nonblocking(self, key, value):
    if key == 'ClusterHudConnected':
      if value:
        CONNECTED.touch()
      else:
        CONNECTED.unlink(missing_ok=True)


def sleeps():
  """Whether it may sleep in a parked car. Otherwise nothing is kept for the next time."""
  return Params().get_int('JetsonSleep') > 0


def remember(path, text):
  """None: no more. It only saves time, so the display goes on without it."""
  try:
    if text is None:
      path.unlink(missing_ok=True)
    elif not path.exists() or path.read_text() != text:
      path.write_text(text)
  except OSError as exc:
    event(f'{path.name}: {exc!r}')


def configure():
  cluster, _ = bridge.configure(Params)
  import cluster_ar
  import cluster_h264_pipeline as video
  import cluster_live as live
  import cluster_screens as screens
  import cluster_usb_display as usb
  import cluster_window
  from openpilot.common import usbgpu_bus_lock as bus
  bus.USBGPU_BUS_LOCK_PATH = str(RUN / 'usb.lock')
  for name in ('road', 'window'):
    (RUN / name).unlink(missing_ok=True)
  cluster_ar.open_video = lambda pictures=True: hud_road.RoadVideo(RUN / 'road', pictures=pictures)
  cluster_window.open_video = lambda: hud_window.WindowVideo(RUN / 'window')
  usb._usbgpu_reset_protected = lambda: True
  cluster.usbgpu_startup_expected = lambda: False
  cluster.read_door = lambda: current().get('door')

  class Source(cluster.OpenpilotLiveSource):
    drawn = None  # since() of the data on the screen
    gap = False
    car = None  # card sends carParams every 50 s, so a new connection may not have it for a while

    def __init__(self, *args, **kwargs):
      super().__init__(*args, **kwargs)
      self.blank = {name: getattr(self, name) for name in MEMORY}

    def update(self):
      began = since()
      if began and (self.drawn in (began, None) or time.monotonic() - began >= SETTLE):
        if self.drawn not in (began, None):
          self.start_over()
        self.gap, self.drawn = False, began
        state = super().update()
        # The first packets of a new connection have no carState yet: still no reason to show a standing car's 0 km/h.
        known = self._service_alive('carState') or self.onroad_state() is False
        self.last_state = state if known else replace(state, speed_known=False)
        return self.last_state
      if not began:
        super().update()
      if not self.gap:
        self.gap = True
        self.start_over()
      self.last_state = replace(self._standby_state, speed_known=False)
      return self.last_state

    def start_over(self):
      """As if this program had just started: whether openpilot was on, or how it steered, says nothing about now. Only the car stays."""
      before = self.parser
      self.parser = live.live_route_parser()
      self.parser.trip_report_tracker = before.trip_report_tracker
      self._load_cached_car_params()
      self._load_cached_calibration()
      if self.sm['carParams'].brand:
        self.car = self.sm['carParams']
      if self.car is not None:
        self.parser._update_car_params(self.car)
      self.parser.ego_model = before.ego_model
      vars(self).update(self.blank)
      vars(self).pop('_phone_maneuver', None)
      self.sm.forget()

  class Inputs(cluster.ClusterScreenInputs):
    def __init__(self):
      super().__init__()
      snapshot = screens.load_snapshot(STORE) if STORE.exists() else screens.Snapshot.from_json(recent().get('saved', {}))
      self.director = screens.ScreenDirector(snapshot=snapshot, save=lambda data: screens.save_snapshot(data, STORE))

    def _offroad_values(self, now):
      return current().get('readings', {})

  class Gate(cluster.ClusterHudOutputGateParamReader):
    def allowed(self):
      return self._params.get_int('ClusterHud') == 1 and super().allowed()

    def off_reason(self):
      return super().off_reason() if recent() else f'no data from the comma for {HOLD:g} s'

  class Rate(cluster.ClusterUsbFpsReader):
    def read(self):
      return self._configured_fps()

  class LocalDisplay(usb.TuringUsbDisplay):
    """The panel. If this Jetson may sleep it stays set up for video as long as it has power. The setup takes 1.3 s."""
    announced = keep = False
    kept = None  # what start_h264_stream answered when it was set up

    def _setup(self):
      return {'panel': [self.dev.bus, self.dev.address], 'orientation': self.orientation, 'fps': self.display_fps}

    def _initialize_device(self):
      self.keep = sleeps()
      try:
        setup = json.loads(STREAM.read_text()) if self.keep else {}
        self.kept = setup.pop('chunk') if setup == {**self._setup(), 'chunk': setup['chunk']} else None
      except (OSError, ValueError, KeyError, TypeError, AttributeError):
        self.kept = None
      if self.kept is None:
        super()._initialize_device()
      else:
        event('panel_still_set_up')
        self._send_brightness(self.brightness, 'brightness')
        cluster.WAKE_DARK_S = screens.WAKE_DARK_S = WAKE_DARK

    def start_h264_stream(self, requested_chunk_size=0):
      if self.kept is None:
        chunk = super().start_h264_stream(requested_chunk_size)
        remember(STREAM, json.dumps({**self._setup(), 'chunk': chunk}) if self.keep else None)
        return chunk
      return self.kept

    def _reset_and_reconnect(self):
      remember(STREAM, None)
      self.kept = None
      super()._reset_and_reconnect()

    def stop_h264_stream(self):
      if self.keep and not sleeps():  # Switched off since
        self.keep = False
        remember(STREAM, None)
        remember(RENDERER, None)
      if not self.keep:  # else the backlight goes off with close(), and the panel waits for the next frame
        super().stop_h264_stream()

    def ready(self):
      if not self.announced and self.brightness > 0 and not self._frame_error_count:
        event('first_lit_transfer')
        self.announced = True

    def send_jpeg(self, frame):
      super().send_jpeg(frame)
      self.ready()

    def send_h264_chunk(self, *args, **kwargs):
      super().send_h264_chunk(*args, **kwargs)
      self.ready()

  renderer = cluster.ClusterUiRenderer
  made = {}

  def prepare(*args, **settings):
    """The one made before (warm_up) if it is the same, else a new one: raylib has one window."""
    key = json.dumps([args, settings], sort_keys=True)
    ready = made.pop(key, None)
    while made:
      made.popitem()[1].close()
    if ready is None:
      ready = renderer(*args, **settings)
    return ready

  def make(*args, **settings):
    remember(RENDERER, json.dumps([args, settings], sort_keys=True) if sleeps() else None)
    return prepare(*args, **settings)

  def warm_up():
    """Do ahead what the first frame would wait for: the graphics window, a welcome with its fonts, and the panel's libraries."""
    try:
      args, settings = json.loads(RENDERER.read_text())
      ready = prepare(*args, **settings)
      ready.open(hidden=True)
      ready.display_layout = 3
      ready.cluster_screen = screens.Screen(screens.WELCOME, 1., screens.sample_welcome(time.time()))  # noqa: TID251
      ready.render_to_rgba_bytes(live.standby_state())
      ready.cluster_screen = None
      ready._get_nv12_pack_shader()
      made[json.dumps([args, settings], sort_keys=True)] = ready
      LocalDisplay()._load_protocol_helpers()
      event('warm')
    except (OSError, ValueError, TypeError, RuntimeError) as exc:
      event(f'not warm: {exc!r}')

  video.H264UsbPipeline._available_ffmpeg_muxers = lambda *_: {'h264'}  # this image's ffmpeg has it, and asking takes .15 s
  cluster.ClusterUiRenderer = make
  cluster.warm_up = warm_up
  cluster.create_display = LocalDisplay
  # This program only drives the panel in the Jetson's own USB port, and may not look into /data for a registered Wi-Fi display.
  cluster.load_wifi_config = lambda: None
  cluster.OpenpilotLiveSource = Source
  class Fade(screens.PanelFade):
    def update(self, now, lit):
      return super().update(now, lit and now >= _dark_until)

  cluster.ClusterScreenInputs = Inputs
  cluster.PanelFade = Fade
  cluster.ClusterHudOutputGateParamReader = Gate
  resolve = cluster.resolve_usb_output_rate

  def rate(args):
    target = Rate(fps_param=True)
    fps = target.read()
    return fps, 'ClusterHudFps', target, int(fps), True

  cluster.resolve_usb_output_rate = lambda args: rate(args) if args.output == 'usb' else resolve(args)
  return cluster


def arguments(encoder, fps):
  # The comma native H264 backend uses Qualcomm hardware. Use libx264 for an explicit H264 request here.
  codec = (['--usb-codec', 'h264', '--usb-h264-backend', 'ffmpeg', '--usb-h264-ffmpeg-encoder', 'libx264']
           if encoder in (2, 3) else ['--usb-codec', 'jpeg', '--usb-jpeg-quality', '85'])
  return [__file__, '--input', 'live', '--output', 'usb', '--cluster-hud-mode', '1', '--cluster-hud-encoder', str(encoder),
          '--fps', str(fps), '--usb-display-fps', str(fps), *codec]


def look_for_panel(missing, tries):
  """One that hangs is not on the USB until it has lost its power for a moment. Takes 2 s."""
  if tries and time.monotonic() - missing >= tries[0]:
    tries.pop(0)
    try:
      event('sockets off and on: ' + (' '.join(socket_power.cycle()) or 'none'))
    except (OSError, ValueError) as exc:
      event(f'sockets not switched: {exc!r}')


def sockets_on():
  """Those that were left without power: this program was ended in between, or the hub did not take it."""
  global _sockets
  try:
    said = 'sockets on again' if socket_power.switch_on() else 'sockets still off'
  except (OSError, ValueError) as exc:
    said = f'sockets still off: {exc!r}'
  if said != _sockets:
    event(said)
  _sockets = said


def keep_on_trying():
  """The same while the panel shows something: start() has ended then."""
  while socket_power.LEFT_OFF.exists():
    sockets_on()
    time.sleep(5)


def start(cluster):
  global _dark_until
  import cluster_screens as screens
  params = Params()
  gate = cluster.ClusterHudOutputGateParamReader()
  connected = False
  previous_door = None
  waiting, missing, tries, look_again = False, None, [], 0.
  product = cluster.product_id_for_hud_mode(1)
  woke, greet = -HOLD, False
  cluster.warm_up()
  while True:
    if time.monotonic() >= look_again and socket_power.LEFT_OFF.exists():
      sockets_on()
      look_again = time.monotonic() + 5
    if (at := woken()) is not None:
      event('woken')
      woke, greet, waiting = at, True, False
      ALONE.unlink(missing_ok=True)
      screens.write_quiet(0)  # It slept, so the driver has left. Whoever opens a door now arrives, also right after a drive.
    told = since_nap(woke)
    if nobody(told, False):
      ALONE.touch()
    elif told.get('driver') is True and ALONE.exists():  # The car was unlocked meanwhile.
      ALONE.unlink()
      greet = True
    data = told or (recent() if time.monotonic() - woke < HOLD else {})
    if not data or params.get_int('ClusterHud') != 1:
      waiting = False
      time.sleep(.05)
      continue
    if not connected:
      event('comma_data')
      connected = True
    # A late USB panel must still get its full welcome window.
    if cluster.find_supported_usb_product(product) is None:
      if not waiting:
        event('waiting_for_turzx')
        waiting, missing = True, None
      if not told:  # What the comma said before a nap is no word that it needs the panel now.
        missing = None
      elif missing is None or (since() or 0.) > missing:  # Its data may have stopped for less than a turn of this.
        missing, tries = time.monotonic(), list(MISSING)
      else:
        look_for_panel(missing, tries)
      time.sleep(.2)
      continue
    if waiting:
      event('turzx')
      waiting = False
    onroad = params.get_bool('IsOnroad')
    door = data.get('door')
    first = not (RUN / 'boot-seen').exists()
    if first:
      (RUN / 'boot-seen').touch()
    # After a nap the driver is coming. The door may be open already when the first data arrives, with none from before the nap.
    if first or (door is True and previous_door is False) or greet:
      alone, waits, greet = nobody(told, woke > 0), False, False  # after the restart of an update, too
      if alone:
        dismiss(screens)
      hold = screens.read_hold()
      if (not alone and not onroad and params.get_int('ClusterHudDisplayMode') in (3, 4, 5) and not screens.read_quiet()
          and (hold is None or hold[0] == screens.WELCOME)):
        screens.write_hold(screens.WELCOME, time.time() + screens.WELCOME_S)  # noqa: TID251
        if waits := woke > 0 and not told:
          _dark_until = time.monotonic() + screens.WELCOME_S
          threading.Thread(target=take_back, args=(screens, woke), daemon=True).start()
      if not waits:
        WOKEN.unlink(missing_ok=True)
    if door is not None:
      previous_door = door
    if gate.allowed():
      break
    time.sleep(.12)

  sys.argv = arguments(params.get_int('ClusterHudEncoder'), params.get_int('ClusterHudFps') or 10)
  event('render_start')
  threading.Thread(target=keep_on_trying, daemon=True).start()
  try:
    cluster.main(exit_on_error=False)
  finally:
    CONNECTED.unlink(missing_ok=True)


if __name__ == '__main__':
  event('start')
  start(configure())
