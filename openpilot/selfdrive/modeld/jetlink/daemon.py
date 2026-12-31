"""USB gadget owner and Jetlink client, isolated from modeld's frame deadline."""
import contextlib
import fcntl
import gc
import json
import logging
import os
from pathlib import Path
import socket
import sys
import time

import numpy as np

from openpilot.common.jetlink_peer import classify_auto_peer, may_provision
from openpilot.selfdrive.modeld.jetlink import VENDOR
from openpilot.selfdrive.modeld.jetlink.link import (SOCKET, STATUS, REQUEST, RESET, WANT_HIDDEN, SPLIT_MAP, NEW_MAP, SCALARS, VALUES, MAP_PIXELS,
                                                     REPLY, PacketReader, has_map, send, send_parts)
from openpilot.selfdrive.modeld.jetlink.phase import Publisher as PhasePublisher
from openpilot.selfdrive.modeld.jetlink.mac import prepare, PreparationDeferred
from openpilot.selfdrive.modeld.jetlink.compat import ProtocolChoice
from openpilot.selfdrive.modeld.jetlink.mobile import transport_mode, setup_gadget, MobileCable, AutoTransport, MobileLinkError
from openpilot.selfdrive.modeld.jetlink.mobile import initialize_management, activate_management, deactivate_management
from openpilot.selfdrive.modeld.jetlink.contracts import model_name
from openpilot.selfdrive.modeld.jetlink.host import HostLink, host_link
from openpilot.selfdrive.modeld.jetlink.inputs import finite
from openpilot.selfdrive.modeld.jetlink.fan import Fan
from openpilot.selfdrive.modeld.jetlink.nap import Nap, come_back
from openpilot.selfdrive.modeld.jetlink.selection import ModelChanged, check_loaded
from openpilot.selfdrive.modeld.jetlink.startup import (CAPABILITY as BOOT_UPDATE_CAPABILITY, CONNECTION_GRACE,
                                                       RuntimeHandoff, initial_connection_wait, no_answer, wait_for_boot_update)
from openpilot.common import jetson_models
from openpilot.selfdrive.modeld.jetlink.orin import OrinClient as JetlinkClient, cached, needs_switch, prepare_orin, start_over, usb_hello, wait_for_choice
from jetlink.transport.base import LinkError, LinkTimeout
from jetlink.transport.ffs import FfsTransport

GADGET = '/sys/kernel/config/usb_gadget/jetlink'
DRIVER = 'jetlink driver'  # name_driver()
ROLE = Path('/sys/class/power_supply/usb/typec_mode')
DATA_ROLE = Path('/sys/class/usbpd/usbpd0/current_dr')
TRANSPORT_MODE = 'usb'
SESSION_MODE = 'usb'
ACTIVE_UDC = None
ACTIVE_HOST = None
SESSION_DETACHED = False
NAP = None
SLEPT = False  # nothing was plugged out since the Jetson slept
STATE = None  # what was published last, or 'building' while the Jetson works on a model
CLEANUP_RETRY = 5.  # s
SENSORS_KEPT = 10.  # s
log = logging.getLogger('carrot.jetlink')
sys.path.insert(0, str(VENDOR.parents[1] / 'tools/jetlink'))
from hud_protocol import Publisher, HUD_CAPABILITY, HUD_MESSAGE
from hud_navi import CAPABILITY as NAVI_CAPABILITY, MESSAGE as NAVI_MESSAGE
from hud_navi import send_ready_after_reply, PUMP_CAPABILITY
from wifi_protocol import CAPABILITY as WIFI_CAPABILITY, Publisher as WifiPublisher


class UnsafeCleanupError(LinkError):
  pass


def management_safety():
  try:
    from tools.jetlink.manage_jetson import Safety
    return Safety()
  except Exception:
    log.exception('USB management safety unavailable; retaining ordinary inference USB')
    return None


def management_allowed(safe, timeout=0.):
  if safe is None:
    return False
  deadline = time.monotonic() + timeout
  try:
    while True:
      if safe():
        return True
      if time.monotonic() >= deadline:
        return False
      time.sleep(min(.05, max(0., deadline - time.monotonic())))
  except Exception:
    log.exception('USB management offroad check failed; retaining ordinary inference USB')
    return False


def update_affinity():
  from openpilot.common.params import Params
  onroad = Params().get_bool('IsOnroad') and Path('/sys/devices/system/cpu/cpu7/online').read_text().strip() == '1'
  # Keep USB completion and IPC work off modeld/DM's core7. Pinning the
  # reader there delayed runnable reads behind DM and blocked the host's
  # response write. Include the normal-priority watchdog in this placement.
  # Model/DM policies and the display children's separate policy are unchanged.
  cores = set(range(4))
  os.sched_setscheduler(0, os.SCHED_FIFO if onroad else os.SCHED_OTHER, os.sched_param(1 if onroad else 0))
  for thread in Path('/proc/self/task').iterdir():
    try:
      os.sched_setaffinity(int(thread.name), cores)
    except ProcessLookupError:
      pass


def publish_hud(client, publisher):
  if publisher is not None:
    try:
      packet = publisher.packet()
    except Exception:
      log.exception('display snapshot unavailable')
      return
    if packet:
      client.t.send(HUD_MESSAGE, client._next_seq(), [packet])
    # At most one small fragment per inference window. No video
    # decoding or unbounded stream draining occurs on the USB owner's thread.
    media = publisher.media_packet()
    if media:
      client.t.send(NAVI_MESSAGE, client._next_seq(), [media])


def host_attached():
  global SESSION_DETACHED
  if NAP is not None and NAP.asleep:
    SESSION_DETACHED = SESSION_DETACHED or ACTIVE_UDC is not None
    return False
  if TRANSPORT_MODE == 'host':
    # The comma's own data role says nothing here: the display alone also makes it a host.
    attached = host_link.find() is not None if ACTIVE_HOST is None else ACTIVE_HOST.present()
    if not attached and ACTIVE_HOST is not None:
      SESSION_DETACHED = True
    return attached
  attached = _role_attached()
  if attached and ACTIVE_UDC is not None:
    try:
      attached = (Path('/sys/class/udc') / ACTIVE_UDC / 'state').read_text().strip() == 'configured'
    except OSError:
      # A selected active session must not treat unknown controller presence
      # as a working cable. Startup arbitration uses the transport's checks.
      attached = False
  if not attached and ACTIVE_UDC is not None:
    SESSION_DETACHED = True
  return attached


def unanswered(udc, since, used=False):
  """Why nobody answers although the cable has power, for the web settings.
  The controller is only "configured" while something on the other side uses the USB of the comma. A Jetson whose boot firmware is
  missing, or does not start the SSD, mostly does not. One that is just starting is given time.
  "used": it was configured during this attempt. A failed one takes the comma off the bus itself, so the state says nothing then."""
  if TRANSPORT_MODE in ('host', 'ios', 'android') or not udc or time.monotonic() - since < CONNECTION_GRACE:
    return {}
  if used:
    return {'unanswered': 'silent'}
  try:
    state = (Path('/sys/class/udc') / udc / 'state').read_text().strip()
  except OSError:
    return {}
  return {'unanswered': 'silent' if state == 'configured' else 'off'}


def _role_attached():
  if TRANSPORT_MODE == 'auto':
    try:
      return DATA_ROLE.read_text().strip() == 'ufp'
    except FileNotFoundError:
      # Older systems have no data-role attribute. Never substitute the power
      # role when a present attribute reports dfp or is unreadable.
      pass
    except OSError:
      return False
  try:
    if TRANSPORT_MODE in ('ios', 'android'):
      return DATA_ROLE.read_text().strip() == 'ufp'
    # CC orientation alone also detects eGPU/hub cables. Require the peer to
    # be a source/host: never seize the existing eGPU's USB role.
    return ROLE.read_text().strip().startswith('Source attached')
  except OSError:
    return False


ON_JETSON = ('upload', 'patch', 'parse', 'build', 'load', 'warmup')  # stages of a preparation that a nap must not cut


def progress_of(peer):
  """A preparation's progress once a second, but a new stage at once: the Jetson may sleep during one and not during the next."""
  shown, at = None, 0.

  def progress(stage, fraction, message, current_peer=peer):
    nonlocal shown, at
    if stage != shown or time.monotonic() - at >= 1:
      publish('loading', peer=current_peer, preparation={'stage': stage, 'fraction': fraction, 'message': str(message)[:160]})
      shown, at = stage, time.monotonic()
  return progress


def publish(status, spec=None, **extra):
  global STATE
  stage = (extra.get('preparation') or {}).get('stage')
  # 'waiting' for the driver's choice: nothing is on its way into the Jetson, so nap.py has nothing to wait for either.
  STATE = 'building' if status == 'loading' and stage in ON_JETSON else 'ready' if status == 'loading' and stage == 'waiting' else status
  if NAP is not None and NAP.why:
    extra['nap'] = NAP.why  # why the Jetson cannot sleep
  if NAP is not None:
    extra.update({name: True for name in ('driver', 'errand', 'busy') if getattr(NAP, name)})
  if SLEPT:
    extra['slept'] = True
  record = dict(state=status, updated=time.monotonic(), model=model_name(spec) if spec else 'App selection',
                sha256=spec.sha256 if spec else None,
                transport=SESSION_MODE if TRANSPORT_MODE == 'auto' else TRANSPORT_MODE,
                configured_transport=TRANSPORT_MODE, **extra)
  temporary = STATUS.with_suffix('.tmp')
  temporary.write_text(json.dumps(record))
  os.replace(temporary, STATUS)


class CarrotTransport(FfsTransport):
  # A reply is 23.5 KB. In two reads of 16 KB, .4 ms went by before the second one was asked for. This is as much as the kernel
  # finds in one piece without giving up (order 3), and where it cannot, _shrink() goes back to 16 KB.
  read_chunk = 32 * 1024

  def _prepare(self, mount, gadget):
    super()._prepare(mount, gadget)
    self._read_size = self.read_chunk

  def send_json(self, msg_type, seq, obj, flags=0):
    if TRANSPORT_MODE in ('usb', 'auto'):
      obj = usb_hello(self.protocol_version, msg_type, obj)
    super().send_json(msg_type, seq, obj, flags)

  @property
  def used(self):
    """Whether the other side has set up this USB device since it was connected."""
    return self._had_host

  @property
  def heard(self):
    """Whether any byte arrived for the message that was waited for last."""
    return any(self.last_receive.values())

  def _configured(self):
    deadline = getattr(self, '_probe_deadline', None)
    if deadline is not None and time.monotonic() >= deadline:
      raise LinkTimeout('Auto USB discovery deadline expired')
    return super()._configured()

  def _write_timeout(self, default=None):
    timeout = super()._write_timeout(default)
    deadline = getattr(self, '_probe_deadline', None)
    if deadline is not None:
      remaining = deadline - time.monotonic()
      if remaining <= 0:
        raise LinkTimeout('Auto USB discovery deadline expired')
      return remaining if timeout is None else min(timeout, remaining)
    return timeout

  def recv(self, timeout=None):
    deadline = getattr(self, '_probe_deadline', None)
    if deadline is not None:
      remaining = deadline - time.monotonic()
      if remaining <= 0:
        raise LinkTimeout('Auto USB discovery deadline expired before HELLO receive')
      timeout = remaining if timeout is None else min(timeout, remaining)
    return super().recv(timeout)

  def _wait_for_host_ready(self):
    deadline = getattr(self, '_probe_deadline', None)
    if deadline is not None and time.monotonic() >= deadline:
      return False
    return super()._wait_for_host_ready()

  def close(self):
    reader = getattr(self, '_reader', None)
    watchdog = getattr(getattr(self, '_write_guard', None), 'thread', None)
    gadget = getattr(self, 'gadget', None)
    super().close()
    if any(thread is not None and thread.is_alive() for thread in (reader, watchdog)):
      raise UnsafeCleanupError('FunctionFS cleanup left an active reader/watchdog; refusing to rebind')
    if gadget is not None:
      try:
        bound = (Path(gadget) / 'UDC').read_text().strip()
      except OSError as exc:
        raise UnsafeCleanupError(f'Cannot verify FunctionFS controller cleanup: {exc}') from exc
      if bound:
        raise UnsafeCleanupError(f'FunctionFS controller remains bound to {bound}; refusing to rebind')
    if getattr(self, 'management', False):
      deactivate_management()
      self.management = False

  def _widen_affinity(self):
    os.sched_setaffinity(0, set(range(min(4, os.cpu_count() or 1))))

  def _raise_reader_priority(self):
    # The short USB receive/copy worker is realtime, below modeld/DM.
    # Display workers remain normal priority. Existing camera/control/sensor
    # placements and priorities are untouched.
    os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(1))


class Sensors:
  """The V3 server leaves its temperature and power out of about every second reply, for up to 4 s in a row."""
  values, at = {}, 0.

  def fill(self, state):
    now = time.monotonic()
    if not isinstance(state, dict) or 'temp_c' in state:
      self.values, self.at = state or {}, now
      return state
    return {**self.values, **state} if now - self.at < SENSORS_KEPT else state


def serve_local(listener, client, peer, wifi=None):
  from openpilot.common.params import Params
  from openpilot.selfdrive.carrot.obd_control import is_gm
  publisher = Publisher(navi=bool(peer.get(NAVI_CAPABILITY))) if peer.get(HUD_CAPABILITY) else None
  phase = PhasePublisher()
  blinker = None
  try:
    car_name = Params().get('CarName') or ''
    if not is_gm(car_name):
      from tools.jetlink.blink_protocol import Sender as BlinkerSender  # noqa: TID251
      blinker = BlinkerSender(client, peer)
    _serve_local(listener, client, peer, publisher, phase, wifi, blinker if blinker is not None and blinker.enabled else None)
  finally:
    if blinker is not None:
      blinker.close()
    phase.close()
    if publisher is not None:
      publisher.close()


def _serve_local(listener, client, peer, publisher, phase, wifi=None, blinker=None):
  from openpilot.common.params import Params
  from openpilot.common.runtime_diagnostics import RuntimeDiagnostics
  from openpilot.common.swaglog import cloudlog
  params = Params()
  diagnostics = RuntimeDiagnostics('jetlinkd', cloudlog.event)
  last_status = 0.
  last_ping = time.monotonic()
  telemetry_updated = 0.
  sensors = Sensors()
  spec = client.spec
  requested = True
  follows_app = peer.get('protocol') == 3 and may_provision(peer, session_mode())
  orin_v3 = getattr(client, 'orin_v3', False) is True
  while host_attached():
    if follows_app and requested and params.get_bool('IsOffroad') and not params.get_bool('IsOnroad'):
      # The App's Use Model must not compete with our old ENGINE_REQ.
      # HELLO clears that request without dropping the physical cable.
      fresh_peer = client.hello()
      check_loaded(client, fresh_peer)
      requested = False
    if time.monotonic() - last_status >= 1:
      # No modeld socket is serving frames here. A live client first
      # returns to the internal model in park and closes its socket.
      if orin_v3 and needs_switch():
        raise PreparationDeferred('Preparing the requested Jetson model')
      update_affinity()
      publish('ready', spec=spec, peer=peer, telemetry=sensors.fill(client.last_state), telemetry_updated=telemetry_updated)
      last_status = time.monotonic()
    try:
      connection, _ = listener.accept()
    except TimeoutError:
      if wifi is not None:
        wifi.send(client)
      if blinker is not None:
        blinker.send(client)
      publish_hud(client, publisher)
      if time.monotonic() - last_ping > (.2 if blinker is not None else 2):
        client.last_state = client.state()
        check_loaded(client, client.last_state)
        telemetry_updated = time.monotonic()
        last_ping = time.monotonic()
      continue
    with connection:
      connection.settimeout(.1 if blinker is not None else .5)
      reader = PacketReader(REQUEST.size + spec.warped_nbytes + spec.packed_nbytes)
      try:
        if not requested:
          check_loaded(client, client.state())
          result = client.ensure_engine(spec.sha256, spec.nbytes, frame_skip=spec.frame_skip, build_timeout=30)
          if result.to_dict() != spec.to_dict():
            raise ModelChanged('Jetlink model contract changed before local inference')
          requested = True
        bytes_map, road_map = orin_v3 and has_map(spec), None
        send(connection, json.dumps({'spec': spec.to_dict(), 'peer': peer, 'orin_v3': orin_v3, 'bytes_map': bytes_map,
                                     'can_forget': orin_v3 and getattr(client, 'can_forget', False) is True}).encode())
        while host_attached():
          loop_started, cpu_started = time.monotonic(), time.thread_time()
          if time.monotonic() - last_status >= 1:
            update_affinity()
            if publisher is not None:
              params.put_bool_nonblocking('ClusterHudConnected', bool((client.last_state or {}).get('carrot_hud_connected')))
            publish('ready', spec=spec, peer=peer, timings=list(client.last_timings),
                    switch_pending=orin_v3 and needs_switch(),
                    telemetry=sensors.fill(client.last_state), telemetry_updated=telemetry_updated,
                    navigation_tail=getattr(publisher, 'tail_stats', {}))
            last_status = time.monotonic()
          receive_started = time.monotonic()
          try:
            request = reader.receive(connection)
          except TimeoutError:
            if wifi is not None:
              wifi.send(client)
            if blinker is not None:
              blinker.send(client)
            publish_hud(client, publisher)
            client.last_state = client.state()
            check_loaded(client, client.last_state)
            telemetry_updated = time.monotonic()
            continue
          received = time.monotonic()
          if len(request) < REQUEST.size:
            raise ValueError('invalid local inference request')
          frame, flags, source_sof = REQUEST.unpack_from(request)
          if flags & ~(RESET | WANT_HIDDEN | (SPLIT_MAP | NEW_MAP if bytes_map else 0)):
            raise ValueError('invalid request flags')
          split, new_map = bool(flags & SPLIT_MAP), bool(flags & NEW_MAP)
          values = REQUEST.size + spec.warped_nbytes
          size = values + (VALUES + new_map * MAP_PIXELS if split else spec.packed_nbytes)
          if new_map and not split or len(request) != size:
            raise ValueError('invalid local inference request')
          images = np.frombuffer(request, np.uint8, spec.warped_nbytes, REQUEST.size).reshape(spec.warped_shape)
          packed = np.frombuffer(request, np.float32, VALUES // 4 if split else spec.packed_nelem, values)
          if new_map:
            road_map = bytes(request[values + VALUES:])
          if split and road_map is None or not finite(packed):
            raise ValueError('invalid local model context')
          started = time.monotonic()
          client.want_hidden = bool(flags & WANT_HIDDEN)
          when = {'reset': bool(flags & RESET), 'want_state': blinker is not None or frame % 20 == 0}
          if split:
            seq = client.infer_begin_map(images, packed[:SCALARS], packed[SCALARS:], road_map, frame, **when)
          else:
            seq = client.infer_begin(images, packed, frame, **when)
          sent = time.monotonic()
          if orin_v3 or peer.get('carrot_host') == 'jetson':
            phase.sent(source_sof)
          phase_done = time.monotonic()
          if peer.get(NAVI_CAPABILITY):
            publish_hud(client, publisher)
          hud_done = time.monotonic()
          previous_state = client.last_state
          output = client.infer_end(seq)
          check_loaded(client, client.last_state)
          if client.last_state is not previous_state:
            telemetry_updated = time.monotonic()
          completed = time.monotonic()
          try:
            send_parts(connection, REPLY.pack(frame, *client.last_timings), output)
          finally:
            # Preserve the send/response split even when modeld already timed
            # out and the local reply raises BrokenPipeError.
            if completed - started > .05:
              log.warning('USB frame %d: send %.1f response %.1f IPC %.1f ms', frame,
                          (sent-started)*1000, (completed-sent)*1000, (time.monotonic()-completed)*1000)
          replied = time.monotonic()
          if not peer.get(NAVI_CAPABILITY):
            publish_hud(client, publisher)
          else:
            # modeld already has its reply. Drain only a bounded ready tail;
            # never add these fragments before infer_end or delay its reply.
            send_ready_after_reply(client, publisher, fast_receiver=peer.get(PUMP_CAPABILITY) is True)
          tail_done = time.monotonic()
          if wifi is not None:
            wifi.send(client)
          if blinker is not None:
            blinker.send(client)
          finished = time.monotonic()
          # Record in rlog as well as stderr. Receive time includes normal idle
          # waiting; the reply tail may delay admission of the NEXT request.
          diagnostics.record(
            context={'frame_id': frame, 'usb_seq': seq},
            housekeeping_ms=(receive_started-loop_started)*1000,
            ipc_receive_ms=(received-receive_started)*1000,
            request_parse_ms=(started-received)*1000,
            usb_send_ms=(sent-started)*1000,
            phase_ms=(phase_done-sent)*1000,
            hud_ms=(hud_done-phase_done)*1000,
            usb_response_ms=(completed-hud_done)*1000,
            ipc_reply_ms=(replied-completed)*1000,
            display_tail_ms=(tail_done-replied)*1000,
            wifi_tail_ms=(finished-tail_done)*1000,
            server_gpu_ms=client.last_timings[0]/1000,
            server_queue_ms=client.last_timings[1]/1000,
            server_total_ms=client.last_timings[2]/1000,
            loop_ms=(finished-loop_started)*1000,
            thread_cpu_ms=(time.thread_time()-cpu_started)*1000,
          )
      except (ConnectionError, BrokenPipeError, ValueError) as exc:
        log.info('local client ended: %s', exc)
    last_ping = time.monotonic()


def main():
  global TRANSPORT_MODE, SESSION_MODE, ACTIVE_UDC, ACTIVE_HOST, SESSION_DETACHED, NAP, SLEPT
  logging.basicConfig(level=logging.INFO)
  TRANSPORT_MODE = transport_mode()
  SESSION_MODE = TRANSPORT_MODE
  ACTIVE_UDC, ACTIVE_HOST, SESSION_DETACHED = None, None, False
  protocol = ProtocolChoice()
  if TRANSPORT_MODE in ('ios', 'android'):
    if protocol.version != 3:
      raise ValueError('Phone Jetlink mode requires protocol 3')
    protocol.automatic = False
  elif TRANSPORT_MODE == 'host':
    protocol = ProtocolChoice('3')
  # Like modeld, do not let cyclic GC scan the manager's inherited object graph
  # while an inference reply is due. Collect between USB sessions instead.
  gc.disable()
  # The manager forks us with its large, long-lived Python object graph.
  # Session cleanup must not dirty all those shared pages on the first plug-in.
  # Freeze only once, before creating any USB session; new session cycles still
  # participate in the existing between-session collections below.
  gc.freeze()
  os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  os.sched_setaffinity(0, set(range(min(4, os.cpu_count() or 1))))
  lock = open('/dev/shm/carrot-jetlink.lock', 'w')
  fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
  management_requested = TRANSPORT_MODE != 'host' and initialize_management()
  management_safe = management_safety() if management_requested and TRANSPORT_MODE == 'usb' else None
  Path(SOCKET).unlink(missing_ok=True)
  listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
  listener.bind(SOCKET)
  os.chmod(SOCKET, 0o600)
  listener.listen(1)
  listener.settimeout(.05)
  peer = None
  owner = cable = None
  cleanup_error = None
  stuck, retry_at = None, 0.  # the cable to close again, when that is all that did not clean up
  usb_probes = 0
  usb_mode = udc = None
  tcp_seen = False
  mobile_unavailable = False
  initial_connect_started = None
  runtime_handoff_started = None
  ready_once = False
  quiet_since = None  # Since when a host on the cable could have answered and did not. Not the same as the grace above: this one starts again.
  if TRANSPORT_MODE == 'auto':
    NAP = Nap(state=lambda: STATE, attached=_role_attached).start()
    Fan(state=lambda: STATE, attached=_role_attached, asleep=lambda: NAP.asleep).start()
  elif TRANSPORT_MODE == 'host':
    Fan(state=lambda: STATE, attached=lambda: host_link.find() is not None).start()
  try:
    while True:
      update_affinity()
      if cleanup_error:
        # The helper checks its own DHCP server, firewall rule and address again: once they are gone the cable may be set up anew.
        if stuck is not None and time.monotonic() >= retry_at:
          cleanup_error, stuck = close_cable(stuck, None)
          retry_at = time.monotonic() + CLEANUP_RETRY
          if cleanup_error is None:
            log.warning('Jetlink cable cleanup finished late; connecting again')
            # Nobody watched the cable meanwhile: what was chosen for the last host is not for the next one.
            SESSION_DETACHED = True
            continue
        publish('blocked', peer=None, error=cleanup_error)
        time.sleep(1)
        continue
      if SESSION_DETACHED or not host_attached():
        if owner is not None or cable is not None:
          cleanup_error, stuck = close_cable(cable, owner)
          retry_at = time.monotonic() + CLEANUP_RETRY
          owner = cable = None
        peer = quiet_since = None
        SESSION_MODE = TRANSPORT_MODE
        usb_probes, usb_mode, tcp_seen = 0, None, False
        mobile_unavailable = False
        ACTIVE_UDC, SESSION_DETACHED = None, False
        # Forget a previous host's wire choice after a physical detach.
        protocol = ProtocolChoice()
        if TRANSPORT_MODE in ('ios', 'android'):
          protocol.automatic = False
        elif TRANSPORT_MODE == 'host':
          protocol = ProtocolChoice('3')
          # The Jetson's USB leaves the bus with its ACC power. The next drive is an ordinary cold start.
          initial_connect_started, ready_once = None, False
        if cleanup_error:
          continue
        if NAP is not None and NAP.asleep:
          owner, cable, cleanup_error = sit_out(NAP)
          initial_connect_started = None
          continue
        hint, SLEPT = {}, False
        if TRANSPORT_MODE == 'host':
          hint['preparation'] = {'stage': 'usb-host', 'message': 'Waiting for the Jetson on the powered USB 3 hub'}
        if TRANSPORT_MODE in ('auto', 'ios', 'android'):
          hint['preparation'] = {'stage': 'usb-role', 'message': 'Phone must host USB; use a powered USB 3 hub or adapter'}
        publish('waiting', peer=peer, **hint)
        time.sleep(1)
        continue
      client = None
      wifi = None
      transport = None
      handshaking = False
      # Retries and USB re-enumeration must not renew the initial grace period.
      if initial_connect_started is None:
        initial_connect_started = time.monotonic()
      if quiet_since is None:
        quiet_since = time.monotonic()
      try:
        publish('connecting', peer=peer, protocol=protocol.version)
        gc.collect()
        if TRANSPORT_MODE == 'host':
          handshaking = True
          owner = HostLink()  # The second network function may appear later, or another Jetson may.
          validate_speed(owner.speed, TRANSPORT_MODE)
          transport = owner.connect()
        elif owner is None:
          # Optional iOS networking must not make existing bulk USB depend on
          # NCM, dnsmasq or a firewall backend. Cleanup is verified below first.
          management = TRANSPORT_MODE == 'usb' and management_allowed(management_safe, timeout=1.)
          setup_gadget('usb' if mobile_unavailable else TRANSPORT_MODE, management=management)
          udc = next(Path('/sys/class/udc').iterdir()).name
          owner = CarrotTransport('/dev/ffs-jetlink', gadget=GADGET, udc=udc)
          owner.management = management
          if management and management_allowed(management_safe):
            activate_management()
          if TRANSPORT_MODE in ('auto', 'ios') and not mobile_unavailable:
            cable = MobileCable(owner)
            cable.start()
            if TRANSPORT_MODE == 'auto':
              log.warning('%s', AutoTransport.diagnostic)
        else:
          udc = owner.bound_udc
        if TRANSPORT_MODE != 'host':
          transport = owner
        if TRANSPORT_MODE == 'auto' and usb_mode is not None:
          SESSION_MODE = usb_mode
        elif TRANSPORT_MODE in ('auto', 'ios') and not mobile_unavailable:
          limit = 2 if protocol.automatic else 1
          arbitration = (AutoTransport(owner, cable, allow_usb=not tcp_seen,
                                       grace=AutoTransport.RETRY_GRACE if usb_probes >= limit else None)
                         if TRANSPORT_MODE == 'auto' else None)
          while host_attached():
            try:
              if arbitration is not None:
                # During first install a Jetson has SSH but no bulk reader yet. A
                # failed HELLO would unbind the entire gadget and break SSH/DHCP.
                if not tcp_seen and Path('/dev/shm/hl-jetson-v3-install.json').exists():
                  from v3_usb import installing
                  if installing():
                    publish('connecting', peer=None, preparation={'stage': 'usb-install', 'message': 'USB SSH setup'})
                    time.sleep(1.)
                    continue
                transport, SESSION_MODE = arbitration.accept(timeout=1.)
                if transport is owner and usb_probes >= limit:
                  usb_probes = 0
                if transport is not owner:
                  # A decisive dial locks this attachment to NCM even if its
                  # HELLO fails or the App takes a long time to redial.
                  tcp_seen = True
              else:
                transport = cable.accept(timeout=1.)
              break
            except (TimeoutError, LinkTimeout):
              message = ''
              if arbitration:
                message = ('NCM selected; waiting for the App to redial, without USB probing' if tcp_seen else
                           arbitration.fallback_diagnostic if usb_probes >= limit else arbitration.diagnostic)
              hint = {'preparation': {'stage': 'transport-selection', 'message': message}} if arbitration else {}
              publish('connecting', peer=None, protocol=protocol.version, **hint, **({} if tcp_seen else unanswered(udc, quiet_since)))
          else:
            raise LinkError('Cable disconnected before a transport was selected')
        wire_protocol = protocol
        if session_mode() == 'ios':
          if not protocol.automatic and protocol.version != 3:
            raise ValueError('Selected iOS cable requires protocol 3')
          wire_protocol = ProtocolChoice('3')
        transport.protocol_version = wire_protocol.version
        client = JetlinkClient(transport, name='carrot-jetlink')
        handshaking = True
        if TRANSPORT_MODE == 'auto' and transport is owner and usb_mode is None and not mobile_unavailable:
          usb_probes += 1
          publish('connecting', peer=None, preparation={'stage': 'usb-probe',
                  'message': f'Bounded USB HELLO probe {usb_probes}/{limit}, protocol {wire_protocol.version} (3 seconds); failure re-enumerates NCM'})
          peer = probe_usb(client, wire_protocol)
        else:
          peer = greet(client, wire_protocol)
        handshaking = False
        if TRANSPORT_MODE == 'auto':
          selected = classify_auto_peer(peer, 'tcp' if transport is not owner else 'usb')
          if selected is None and transport is owner and legacy_usb_peer(peer):
            selected = 'usb'
          if selected is None:
            raise ValueError('Unrecognized Jetlink App HELLO on the selected auto transport')
          SESSION_MODE = selected
          if transport is owner:
            usb_mode = selected
        if TRANSPORT_MODE == 'host':
          if not jetson_models.compatible(peer, TRANSPORT_MODE):
            raise ValueError('The comma-host wiring needs the V3 Jetson model server')
          ACTIVE_HOST = owner
        else:
          speed = (Path('/sys/class/udc') / udc / 'current_speed').read_text().strip()
          validate_speed(speed, TRANSPORT_MODE, peer=peer, selected=session_mode())
          ACTIVE_UDC = udc
        if peer.get(WIFI_CAPABILITY) is True:
          wifi = WifiPublisher()
          # Provision before ensure_engine: a new host may need Internet to
          # fetch its first model. This is outside every model frame deadline.
          wifi.send(client, initial=True)
        wait_for_boot_update(client, peer, wifi, host_attached, publish)
        publish('loading', peer=peer)
        from openpilot.common.params import Params
        params = Params()

        while True:
          progress = progress_of(peer)

          try:
            if jetson_models.compatible(peer, session_mode()):
              with contextlib.suppress(OSError):  # A full disk is no reason to stay without the Jetson.
                jetson_models.set_held(cached(peer))
              peer = wait_for_choice(client, peer, host_attached, progress)
              prepare_orin(client, peer, host_attached, progress)
            else:
              peer = wait_for_selection(client, peer, progress)
              prepare(client, peer, lambda current=params: current.get_bool('IsOffroad') and not current.get_bool('IsOnroad'),
                      host_attached, progress, mode=session_mode())
            spec = client.spec
            if spec is None:
              raise ValueError('Jetlink preparation completed without a model spec')
            # Warm independently of camera/modeld; every real session resets state.
            if getattr(client, 'orin_v3', False) is not True:
              for frame in range(10):
                client.infer(np.zeros(spec.warped_shape, np.uint8), np.zeros(spec.packed_nelem, np.float32), frame, reset=True)
            log.info('Jetlink ready: %s', peer)
            ready_once = True
            runtime_handoff_started = None
            serve_local(listener, client, peer, wifi)
            break
          except PreparationDeferred as exc:
            if getattr(client, 'orin_v3', False) is not True or client.dead or SESSION_DETACHED or not host_attached():
              raise
            log.info('%s', exc, exc_info=exc.__cause__)
            publish('loading', peer=peer, preparation={'stage': 'waiting', 'message': str(exc)[:160]})
            time.sleep(1)
          # A Jetson that does not answer this gets the cable set up anew, as after any other failure.
          peer = start_over(client)
      except RuntimeHandoff as exc:
        now = time.monotonic()
        if runtime_handoff_started is None:
          runtime_handoff_started = now
        # Updating can take longer than the first HELLO grace. Start a separate
        # runtime deadline once, and never renew it for repeated gate sessions.
        if 0 <= now - runtime_handoff_started < CONNECTION_GRACE:
          log.info('%s', exc)
          publish('connecting', peer=peer, preparation={'stage': 'runtime-handoff', 'message': str(exc)})
        else:
          error = f'Jetson runtime handoff exceeded {CONNECTION_GRACE:g}s: {exc}'
          log.error('%s', error)
          publish('retrying', peer=peer, error=error[:300])
      except PreparationDeferred as exc:
        log.info('%s', exc)
        publish('loading', peer=peer, preparation={'stage': 'waiting', 'message': str(exc)})
      except UnsafeCleanupError as exc:
        log.exception('Jetlink constructor cleanup was unsafe')
        cleanup_error = f'Unsafe Jetlink cleanup; restart/reboot offroad before retrying: {exc}'[:300]
        publish('blocked', peer=None, error=cleanup_error)
      except MobileLinkError as exc:
        log.exception('Jetlink cable setup failed')
        if TRANSPORT_MODE == 'auto' and not mobile_unavailable:
          mobile_unavailable = True
          publish('retrying', peer=None, error=f'iOS/NCM unavailable; retrying bulk USB after verified cleanup: {exc}'[:300])
        else:
          publish('retrying', peer=None, error=str(exc)[:300])
      except Exception as exc:
        started = initial_connect_started if runtime_handoff_started is None else runtime_handoff_started
        greeted = handshaking and transport is not None and transport is owner
        if greeted and transport.heard:
          quiet_since = None  # Something runs there, even when it is not what was expected.
        if initial_connection_wait(exc, elapsed=time.monotonic() - started,
                                   ready_once=ready_once, preparing=not handshaking):
          log.info('Waiting for initial Jetlink handshake: %s', exc)
          publish('connecting', peer=peer, error=str(exc)[:300],
                  preparation={'stage': 'waiting-host', 'message': str(exc)[:300]})
        else:
          log.exception('Jetlink connection failed')
          # Not for a phone on the network of the cable, and not for a wrong answer.
          silent = greeted and quiet_since is not None and no_answer(exc)
          publish('retrying', peer=peer, error=str(exc)[:300], **(unanswered(udc, quiet_since, transport.used) if silent else {}))
      finally:
        ACTIVE_UDC = ACTIVE_HOST = None
        if client is not None and client.last_state is not None and 'carrot_hud_connected' in client.last_state:
          from openpilot.common.params import Params
          try:
            Params().put_bool_nonblocking('ClusterHudConnected', False)
          except Exception:
            log.exception('Jetlink HUD cleanup failed')
        cleanup_error = close_resources(wifi, client) or cleanup_error
        if client is None and transport is not owner:
          cleanup_error = close_resources(transport) or cleanup_error
        if TRANSPORT_MODE == 'host':
          pass  # The network device outlives a TCP session. A new attachment gets a new owner.
        elif TRANSPORT_MODE not in ('auto', 'ios'):
          if client is None:
            cleanup_error = close_resources(owner) or cleanup_error
          owner = None
        elif transport is owner or cable is None or getattr(cable, 'listener', None) is None:
          # Failed startup is not a valid persistent listener. Do not retry a
          # gadget whose cleanup could not prove the previous owner is gone.
          error, stuck = close_cable(cable, owner)
          stuck = None if cleanup_error else stuck
          cleanup_error = cleanup_error or error
          retry_at = time.monotonic() + CLEANUP_RETRY
          cable = owner = None
        if peer is not None:
          peer = quiet_since = None
        SESSION_MODE = TRANSPORT_MODE
      time.sleep(2)
  finally:
    close_resources(cable, owner, listener)
    Path(SOCKET).unlink(missing_ok=True)
    publish('stopped')


def name_driver(gadget=None):
  """The Jetson wakes up for somebody at the car. It reads this name as soon as the comma is on its USB, and lights the panel seconds before
  the first data (cluster_host.py). With the usual one, which setup_gadget.sh writes every time, it waits for that."""
  try:
    (Path(gadget or GADGET) / 'configs/c.1/strings/0x409/configuration').write_text(DRIVER)
  except OSError:
    log.warning('The Jetson was not told that it wakes for the driver', exc_info=True)


def sit_out(nap):
  """Off the USB until the Jetson is needed: (owner, cable, cleanup error) for the next session. All but the signal on the bus is ready."""
  global SLEPT, SESSION_DETACHED
  nap.leave()
  SLEPT, noted, error = True, -1., None

  def note(state='waiting', stage='nap', always=True):
    nonlocal noted
    if always or time.monotonic() - noted >= 1:  # A report counts for some seconds.
      noted = time.monotonic()
      publish(state, peer=None, preparation={'stage': stage, 'message': 'The Jetson sleeps' if stage == 'nap' else 'The Jetson wakes up'})

  for _ in range(2):  # Once more after a failure: the way of any other session signals only once.
    try:
      owner = None
      note()
      setup_gadget('auto')
      owner = CarrotTransport('/dev/ffs-jetlink')
      owner.gadget = GADGET
      while nap.asleep:
        note(always=False)
        time.sleep(.02)
      if nap.lost:
        SLEPT = False
        return None, None, close_resources(owner)
      if nap.driver:
        name_driver()
      note('connecting', 'wake')
      cable, took = come_back(nap, owner, MobileCable, next(Path('/sys/class/udc').iterdir()).name, _role_attached,
                              lambda: note('connecting', 'wake', always=False))
      if took is None:
        nap.gone()
        SLEPT, SESSION_DETACHED = False, True  # The next one is met from the beginning.
      log.warning('Jetson nap over: on its USB after %s s', took and round(took, 2))
      return owner, cable, None
    except Exception:
      log.exception('Jetson nap')
      error = close_resources(owner)
      while nap.asleep:
        note()
        time.sleep(.2)
      SLEPT = not nap.lost
      if error or nap.lost:
        break
  return None, None, error


def close_one(resource):
  try:
    if resource is not None:
      resource.close()
  except Exception as exc:
    log.exception('Jetlink %s cleanup failed', type(resource).__name__)
    return exc


def unsafe(failures):
  text = '; '.join(f'{type(resource).__name__}: {exc}' for resource, exc in failures if exc is not None)
  return f'Unsafe Jetlink cleanup; restart/reboot offroad before retrying: {text}'[:300] if text else None


def close_resources(*resources):
  """Log every cleanup failure; caller must block rather than reclaim unsafely."""
  return unsafe([(resource, close_one(resource)) for resource in resources])


def close_cable(cable, owner):
  """(error, the cable if closing it again may be all that is missing). An owner that may still hold USB stays blocked."""
  late, held = close_one(cable), close_one(owner)
  again = isinstance(late, MobileLinkError) and not isinstance(late, UnsafeCleanupError) and held is None
  return unsafe([(cable, late), (owner, held)]), cable if again else None


def session_mode():
  return SESSION_MODE if TRANSPORT_MODE == 'auto' else TRANSPORT_MODE


def legacy_usb_peer(peer):
  if not (isinstance(peer, dict) and type(peer.get('protocol')) is int and peer['protocol'] in (2, 3)):
    return False
  # The signed-update bootstrap intentionally has no inference backend/device.
  # It must reach Wi-Fi provisioning and wait_for_boot_update before model setup.
  if peer.get('carrot_host') == 'jetson' and peer.get(BOOT_UPDATE_CAPABILITY) is True:
    return True
  return (peer.get('carrot_host') in (None, 'jetson') and peer.get('backend') == 'trt'
          and isinstance(peer.get('device'), str) and 'orin' in peer['device'].lower())


def probe_usb(client, protocol, timeout=3.):
  """Bound endpoint readiness, every write and HELLO receive; never parallel TCP."""
  client.t._probe_deadline = time.monotonic() + timeout
  try:
    return greet(client, protocol, timeout=timeout)
  finally:
    client.t._probe_deadline = None


def validate_speed(speed, mode, peer=None, selected=None):
  accepted = ('super-speed', 'super-speed-plus')
  phone_or_mac = mode in ('ios', 'android')
  if mode == 'auto':
    path = 'tcp' if selected == 'ios' else 'usb'
    phone_or_mac = classify_auto_peer(peer, path) is not None
  if phone_or_mac:
    accepted += ('high-speed',)
  if speed not in accepted:
    raise RuntimeError(f'Unsupported USB speed {speed!r} for {mode}; use a USB 3 data cable')
  if mode == 'auto' and speed == 'high-speed':
    log.warning('Recognized %s App is using USB 2; real-time throughput is not guaranteed', selected)


def wait_for_selection(client, peer, progress):
  if peer.get('protocol') != 3 or not may_provision(peer, session_mode()):
    return peer
  while peer.get('loaded') is None:
    if not host_attached():
      raise PreparationDeferred('Jetlink host disconnected before App model preparation')
    progress('app-selection', None, 'With ignition off, select Use Model in the Jetlink App')
    time.sleep(1)
    current = client.state()
    if not isinstance(current, dict) or 'loaded' not in current:
      raise ValueError('Jetlink App did not report its loaded model')
    peer = dict(peer, loaded=current['loaded'])
  return peer


def greet(client, protocol, timeout=None):
  try:
    return client.hello() if timeout is None else client.hello(timeout=timeout)
  except LinkError:
    attempted = protocol.version
    protocol.handshake_failed()
    log.warning('Jetlink HELLO failed using protocol %d; next fresh session will use %d',
                attempted, protocol.version)
    raise


if __name__ == '__main__':
  main()
