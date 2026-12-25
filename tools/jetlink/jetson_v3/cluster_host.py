"""Run the installed WIP-FR cluster unmodified on the Jetson GPU and its local USB panel."""
from dataclasses import replace
from pathlib import Path
import sys
import time

from cluster_link import PACKET, RUN, hud
import hud as bridge

hud.HUD_PACKET = PACKET
CONNECTED = RUN / 'connected'
STORE = Path('/var/lib/hl-cluster/screens.json')


# s without data from the comma before the panel goes dark. A packet .5 s late (twice on 2026-12-26), or the comma setting its USB
# up anew (6 s), is not the ignition going off, but this program ended for it, and starting again takes 6 s at best.
# Only what the comma asked for lasts this long: what the car says is gone from the screen at once (Source).
HOLD = 10.
CONTROL = ('carState', 'carControl', 'carOutput', 'controlsState', 'longitudinalPlan', 'selfdriveState')
_last = None


def event(message):
  print(f'WIP-FR {time.clock_gettime(time.CLOCK_BOOTTIME):.3f} {message}', flush=True)


def current():
  record = hud.read_snapshot()
  return record[1] if record else {}


def recent():
  global _last
  record = hud.read_snapshot()
  if record:
    _last = record
  return _last[1] if _last and time.monotonic() - _last[0] < HOLD else {}


class Params(bridge.DisplayParams):
  def get(self, key, *args, **kwargs):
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


def configure():
  cluster, _ = bridge.configure(Params)
  import cluster_live as live
  import cluster_screens as screens
  import cluster_usb_display as usb
  from openpilot.common import usbgpu_bus_lock as bus
  bus.USBGPU_BUS_LOCK_PATH = str(RUN / 'usb.lock')
  usb._usbgpu_reset_protected = lambda: True
  cluster.usbgpu_startup_expected = lambda: False
  cluster.read_door = lambda: current().get('door')

  class Source(cluster.OpenpilotLiveSource):
    gap = False
    silent = frozenset()  # CONTROL services not heard since the gap: the comma repeats their last message, from before it
    car = None  # card sends carParams every 50 s, so a new connection may not have it for a while

    def update(self):
      state = super().update()
      if current():
        self.gap = False
        # The first packets of a new connection have no carState yet: still no reason to show a standing car's 0 km/h.
        known = self._service_alive('carState') or self.onroad_state() is False
        self.last_state = state if known else replace(state, speed_known=False)
        return self.last_state
      if not self.gap:
        self.gap = True
        self.start_over()
      self.last_state = replace(self._standby_state, speed_known=False)
      return self.last_state

    def start_over(self):
      """Whether openpilot was on before the gap, or how it steered, says nothing about after it. Only the car stays the same."""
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
      self.silent = frozenset(CONTROL)
      self.sm.forget()

    def _is_silent(self, service):
      if service in self.silent and self._service_alive(service):
        self.silent -= {service}
      return service in self.silent

    def _service_data(self, service):
      return None if self._is_silent(service) else super()._service_data(service)

    def _apply_service_update(self, service, event_t):
      if not self._is_silent(service):
        super()._apply_service_update(service, event_t)

    def _live_cluster_alert(self, current_alert, onroad):
      silent, self.silent = self.silent, frozenset()  # whether openpilot was on as it stopped decides between two alerts
      try:
        return super()._live_cluster_alert(current_alert, onroad)
      finally:
        self.silent = silent

  class Inputs(cluster.ClusterScreenInputs):
    def __init__(self):
      super().__init__()
      snapshot = screens.load_snapshot(STORE) if STORE.exists() else screens.Snapshot.from_json(current().get('saved', {}))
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
    announced = False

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

  cluster.create_display = LocalDisplay
  # This program only drives the panel in the Jetson's own USB port, and may not look into /data for a registered Wi-Fi display.
  cluster.load_wifi_config = lambda: None
  cluster.OpenpilotLiveSource = Source
  cluster.ClusterScreenInputs = Inputs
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


def start(cluster):
  import cluster_screens as screens
  params = Params()
  gate = cluster.ClusterHudOutputGateParamReader()
  connected = False
  previous_door = None
  waiting = False
  product = cluster.product_id_for_hud_mode(1)
  while True:
    data = current()
    if not data or params.get_int('ClusterHud') != 1:
      time.sleep(.1)
      continue
    if not connected:
      event('comma_data')
      connected = True
    # A late USB panel must still get its full welcome window.
    if cluster.find_supported_usb_product(product) is None:
      if not waiting:
        event('waiting_for_turzx')
        waiting = True
      time.sleep(.2)
      continue
    onroad = params.get_bool('IsOnroad')
    door = data.get('door')
    first = not (RUN / 'boot-seen').exists()
    if first:
      (RUN / 'boot-seen').touch()
    if first or (door is True and previous_door is False):
      hold = screens.read_hold()
      if (not onroad and params.get_int('ClusterHudDisplayMode') == 3 and not screens.read_quiet()
          and (hold is None or hold[0] == screens.WELCOME)):
        screens.write_hold(screens.WELCOME, time.time() + screens.WELCOME_S)  # noqa: TID251
    if door is not None:
      previous_door = door
    if gate.allowed():
      break
    time.sleep(.12)

  sys.argv = arguments(params.get_int('ClusterHudEncoder'), params.get_int('ClusterHudFps') or 10)
  event('render_start')
  try:
    cluster.main(exit_on_error=False)
  finally:
    CONNECTED.unlink(missing_ok=True)


if __name__ == '__main__':
  event('start')
  start(configure())
