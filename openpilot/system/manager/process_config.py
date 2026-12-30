import os
import time
import platform
import importlib.util

from openpilot.cereal import car
from openpilot.common import jetson_models
from openpilot.common.params import Params
from openpilot.system.hardware import PC, TICI
from openpilot.system.manager.process import PythonProcess, NativeProcess, DaemonProcess
from openpilot.system.manager.parked import offroad_or_parked, restart_spawns
from openpilot.system.wayon_camera import (wayon_ready, wayon_offroad, wayon_impact_ready,
                                          wayon_camera_requested, wayon_panorama_requested)

try:
  BODYTELEOP_AVAILABLE = importlib.util.find_spec("openpilot.tools.bodyteleop.web") is not None
except ModuleNotFoundError:
  BODYTELEOP_AVAILABLE = False

WEBCAM = os.getenv("USE_WEBCAM") is not None
CARROT_WEB_EXTERNAL = os.getenv("CARROT_WEB_EXTERNAL") == "1"

def driverview(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started or params.get_bool("IsDriverViewEnabled")

def normal_camera(started, params, CP):
  return driverview(started, params, CP) and managed_processes["wayon_camerad"].proc is None

def remote_camera(started, params, CP):
  return (wayon_camera_requested(started, params, CP) and not params.get_bool("IsDriverViewEnabled")
          and managed_processes["camerad"].proc is None)

def camera_handed_over(started, params, CP):
  # The parked camera (wayon_camerad) serves the driver and wide streams under the same "camerad" name. A reader
  # started while it is still shutting down attaches to those streams and keeps waiting on them after it exits, so it
  # never sees camerad's frames. 2026-12-21 13:12, ignition on 31 s after boot: dmonitoringmodeld sent no driverStateV2
  # and encoderd recorded no video for the whole drive. Camera readers start with camerad, once the parked one is gone.
  return managed_processes["wayon_camerad"].proc is None

class CameraProcess(NativeProcess):
  def start(self):
    # Params may change between predicates; recheck ownership at actual launch.
    other = "wayon_camerad" if self.name == "camerad" else "camerad"
    if managed_processes[other].proc is None:
      super().start()

def notcar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and CP.notCar

def iscar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not CP.notCar

def logging(started: bool, params: Params, CP: car.CarParams) -> bool:
  run = (not CP.notCar) or not params.get_bool("DisableLogging")
  return started and run

def ublox_available() -> bool:
  return os.path.exists('/dev/ttyHS0') and not os.path.exists('/persist/comma/use-quectel-gps')

def ublox(started: bool, params: Params, CP: car.CarParams) -> bool:
  use_ublox = ublox_available()
  if use_ublox != params.get_bool("UbloxAvailable"):
    params.put_bool("UbloxAvailable", use_ublox)
  return started and use_ublox

class _SwitchWhenDisengaged:
  """Follows a param, but onroad only changes once openpilot has been disengaged, with nothing actuated
  (controls_engaged), for SETTLE_S, so a switch flipped mid-drive (e.g. from Carrot web) never swaps controlsd and
  joystickd under a car openpilot controls. While engaged the change waits until the driver disengages. manager
  reports engagement with note_engaged(); without it a mid-drive change waits for the next ignition. manager calls
  update() once per loop, before ensure_running(), so every process predicate in that loop reads the same state.

  A mid-drive swap is a handshake with card through swap_key (2026-11-29, route 0000027a: the swap left card without
  carControl and the GM ECM faulted cruise and LKAS within 0.54 s):
  1. prepare: set swap_key. card then actuates nothing and keeps the car's frames going (controls_swap_bridge.py).
  2. on a later loop, at least PREPARE_S after the flag was written, if still settled, take the new value: manager
     stops the old process and spawns the new one
     (switched_onroad; forking the live manager mid-drive left it spinning in the kernel with no child, as in the
     Kona and Xiaoge cases). Re-engaging or flipping back during prepare cancels.
  3. clear swap_key once a controls process answers in the new mode (note_controls), or after SWAP_TIMEOUT_S.
  selfdrived refuses to engage on its own while controlsState/carControl are missing."""
  SETTLE_S = 1.0
  PREPARE_S = 0.2       # card reads swap_key every frame; manager loops at 2 Hz
  SWAP_TIMEOUT_S = 20.0

  def __init__(self, key: str, swap_key: str | None = None, clock=time.monotonic):
    self.key = key
    self.swap_key = swap_key
    self.clock = clock
    self.value = False
    self.disengaged_since: float | None = None
    self.switched_onroad = False  # changed during this drive; cleared offroad
    self.prepare_at: float | None = None
    self.swap_at: float | None = None
    self.controls_alive = False
    self.controls_joystick = False
    self.flag: bool | None = None  # last value written to swap_key

  def note_engaged(self, engaged: bool) -> None:
    if engaged:
      self.disengaged_since = None
    elif self.disengaged_since is None:
      self.disengaged_since = self.clock()

  def note_controls(self, alive: bool, joystick: bool) -> None:
    """A controls process is publishing, and whether it is joystickd (controlsState.debugState)."""
    self.controls_alive, self.controls_joystick = alive, joystick

  @staticmethod
  def swaps_controls(params: Params, CP: car.CarParams) -> bool:
    # with the gamepad joystick mode, or on a comma body, joystickd runs either way
    return not (CP.notCar or params.get_bool("JoystickDebugMode"))

  def update(self, started: bool, params: Params, CP: car.CarParams) -> None:
    """Once per manager loop, after note_engaged()/note_controls() and before ensure_running()."""
    want = params.get_bool(self.key)
    if not started:
      self.value = want
      self.switched_onroad = False
      self.prepare_at = self.swap_at = None
      self._set_flag(params, False)
      return
    now = self.clock()
    settled = self.disengaged_since is not None and now - self.disengaged_since >= self.SETTLE_S
    if want == self.value or not settled:
      self.prepare_at = None    # nothing to do, flipped back, or engaged/actuating again
    elif not self.swaps_controls(params, CP):
      self.value, self.switched_onroad = want, True
    elif self.prepare_at is None:
      self._set_flag(params, True)
      self.prepare_at = self.clock()  # after the write; the swap happens on a later loop
    elif now - self.prepare_at >= self.PREPARE_S:
      self.value, self.switched_onroad = want, True
      self.prepare_at, self.swap_at = None, now
    if self.swap_at is not None and (now - self.swap_at >= self.SWAP_TIMEOUT_S or
                                     (self.controls_alive and self.controls_joystick == self.value)):
      self.swap_at = None       # the new process answers (the old one ran the other mode)
    self._set_flag(params, self.prepare_at is not None or self.swap_at is not None)

  def __call__(self, started: bool, params: Params, CP: car.CarParams) -> bool:
    # a process predicate: reads only, so one ensure_running() never sees two states
    return started and self.value

  def _set_flag(self, params: Params, on: bool) -> None:
    if self.swap_key is not None and on != self.flag:
      params.put_bool(self.swap_key, on)
      self.flag = on

# Carrot web switch: drives take their sticks from a DJI RC 2 on the same network; onroad it switches only while disengaged
rc2_drive = _SwitchWhenDisengaged("Rc2RemoteControl", swap_key="Rc2ControlsSwap")

def controls_engaged(sm) -> bool:
  """What manager reports to rc2_drive: openpilot engaged, the controls process asking to actuate anything with
  openpilot disengaged (AlwaysLateral steers in a driving gear; carControl is the request, before card's guards), or
  selfdrived not being up yet. A stale carControl, the swap gap itself, does not count."""
  cc = sm['carControl']
  actuating = sm.alive['carControl'] and (cc.enabled or cc.latActive or cc.longActive)
  return sm['selfdriveState'].enabled or actuating or not sm.alive['selfdriveState']

def joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  rc2 = rc2_drive(started, params, CP)
  return started and (params.get_bool("JoystickDebugMode") or rc2)

def not_joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not joystick(started, params, CP)

def rc2_receiver(started: bool, params: Params, CP: car.CarParams) -> bool:
  # also offroad, so the RC 2 screen shows the comma before the drive
  rc2 = rc2_drive(started, params, CP)
  return rc2 or params.get_bool("Rc2RemoteControl")

def gamepad_joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  # only one testJoystick publisher at a time
  return started and params.get_bool("JoystickDebugMode") and not rc2_receiver(started, params, CP)

def long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LongitudinalManeuverMode")

def lat_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LateralManeuverMode")

def not_long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("LongitudinalManeuverMode")

def qcomgps(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not ublox_available()

def obd_control(started: bool, params: Params, CP: car.CarParams) -> bool:
  # Runs onroad on a GM car while a setting is on (and ObdControl, the master switch, is on), and afterwards until
  # the lamps it drove are confirmed handed back.
  from openpilot.selfdrive.carrot.obd_control import LIT_PATH, SHOW_PATH, TURN_PATH, _param_bool, control_on, is_gm, signal_check
  gm = started and is_gm(getattr(CP, "carFingerprint", ""))
  # (_param_bool: a key newer than the Params build reads as off instead of failing manager's check)
  wanted = gm and control_on(params) and (any(_param_bool(params, k) for k in ("ObdPocketLight", "ObdTurnSignalHold", "ObdNightMode",
                                                          "ObdHighBeamButton", "ObdLightShow", "ObdReverseLamp",
                                                          "ObdHighBeamLamp", "ObdReverseButton", "ObdTurnButtons",
                                                          "ObdTrunkLight")) or
                         params.get_int("ObdLampTest") > 0 or signal_check() is not None)   # (the settings page's test)
  return wanted or any(os.path.isfile(p) for p in (LIT_PATH, TURN_PATH, SHOW_PATH))

def hkg_obdd(started: bool, params: Params, CP: car.CarParams) -> bool:
  # 현대·기아·제네시스 전용 BLE ELM327 센서 수집/진단 데몬 (GM 차량에서는 절대 실행되지 않음)
  from opendbc.car.drive_profiles import is_hyundai_brand_isolated
  if not started or not is_hyundai_brand_isolated(CP):
    return False
  try:
    return params.get_bool("ObdBleDongle")
  except Exception:
    return False

def ccnc_lane_marking(started: bool, params: Params, CP: car.CarParams) -> bool:
  # 현대·기아 CAN-FD HDA1 CCNC 차선 점선·노란선 카메라 ROI 데몬 (GM·EV6·엘란트라 AD 자동 제외)
  from opendbc.car.drive_profiles import is_hyundai_canfd_enhanced
  if not started or not is_hyundai_canfd_enhanced(CP):
    return False
  try:
    return params.get_int("CcncLaneTypeDetection") > 0
  except Exception:
    return False

def b1_alerts(started: bool, params: Params, CP: car.CarParams) -> bool:
  # The Carrot-B1 board, only on the GM car this comma is paired for. Onroad: seat vibration and cluster turn arrows.
  # Always: vehicle commands from the phone app and the car state it shows (b1_remote). Until carParams
  # arrive the key alone says which car this is, so turning the ignition on does not cut a command short.
  # Without the board, a comma with an OBD dongle and a wayon key still does the app's windows, sunroof and horn.
  from openpilot.selfdrive.carrot.obd_control import ADDRESS_PATH, is_gm
  if not os.path.isfile("/data/carrot-b1/key") and not (os.path.isfile(ADDRESS_PATH) and wayon_ready(started, params, CP)):
    return False
  model = getattr(CP, "carFingerprint", "")
  return not model or is_gm(model)

def phone_doors(started: bool, params: Params, CP: car.CarParams) -> bool:
  # Opens the doors for the phone registered in Settings -> Bluetooth and locks them when it leaves, through the
  # Carrot-B1 board or, without one, through the phone, which knows this comma by its wayon key (phone_doors/by_phone).
  # Mostly with the car off, but also in P with the ignition on, so it stays up: a start mid-drive costs more.
  from openpilot.selfdrive.carrot.obd_control import is_gm
  if not os.path.isfile("/data/wayon-door/system-phone.address") or not (
      os.path.isfile("/data/carrot-b1/key") or wayon_ready(started, params, CP)):
    return False
  model = getattr(CP, "carFingerprint", "")
  return not model or is_gm(model)

def always_run(started: bool, params: Params, CP: car.CarParams) -> bool:
  return True

def only_onroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started


def signal_color_observer(started: bool, params: Params, CP: car.CarParams) -> bool:
  from openpilot.selfdrive.modeld.signal_color_shadow import requested
  return started and requested()


def only_offroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started

def enable_updated(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started and params.get_bool("SoftwareMenu")

def or_(*fns):
  return lambda *args: any(fn(*args) for fn in fns)

def and_(*fns):
  return lambda *args: all(fn(*args) for fn in fns)

def enable_dm(started, params, CP: car.CarParams) -> bool:
  return started or params.get_bool("IsDriverViewEnabled")

def enable_dm_model(started, params, CP: car.CarParams) -> bool:
  return (started and params.get_bool("DriverMonitoringEnabled") and
          not params.get_bool("DriverMonitoringSessionDisabled")) or params.get_bool("IsDriverViewEnabled")

#def enable_connect(started, params, CP: car.CarParams) -> bool:
#  return params.get_int("EnableConnect") > 0

def enable_xiaoge_data(started, params, CP: car.CarParams) -> bool:
  # Manager additionally waits for this onroad session's healthy startup.
  return started and params.get_bool("ShareData")

def cluster_hud_active(params: Params) -> bool:
  try:
    return params.get_int("ClusterHud") == 1
  except Exception:
    return False

def enable_webrtc(started, params, CP: car.CarParams) -> bool:
  # Cluster HUD and Carrot Vision can consume the road camera concurrently.
  # The web encoder remains idle until a Carrot Vision session requests it.
  return params.get_bool("CarrotVisionEnabled")

def c3x_lite(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("HardwareC3xLite")



def jetson_display_selected(params):
  try:
    return params.get_int("ClusterHudOutput") == 1
  except Exception:
    # Older native Params builds know only the direct USB output.
    return False

def enable_cluster_hud(started, params, CP: car.CarParams) -> bool:
  return cluster_hud_active(params) and not jetson_display_selected(params)

def enable_jetson_cluster(started, params, CP: car.CarParams) -> bool:
  return cluster_hud_active(params) and jetson_display_selected(params)

def jetson_image_wanted(started, params, CP: car.CarParams) -> bool:
  """The owner asked for the image of a Jetson SSD on the web page, and it is not complete yet (tools/jetlink/image_store.py)."""
  return os.path.exists("/data/media/0/hl-jetson-image/request.json")

def jetson_models_wanted(started, params, CP: car.CarParams) -> bool:
  """A model was chosen, or asked for ahead of time, that the Jetson does not have (modeld/jetlink/builder.py)."""
  try:
    return jetson_models.builder_wanted()
  except Exception:
    return False

procs = [
  DaemonProcess("manage_athenad", "openpilot.system.athena.manage_athenad", "AthenadPid"),

  NativeProcess("loggerd", "openpilot/system/loggerd", ["./loggerd"], logging),
  NativeProcess("encoderd", "openpilot/system/loggerd", ["./encoderd"], and_(only_onroad, camera_handed_over)),
  # Preserve generic multi-camera WebRTC for notCar users. Carrot Vision on a
  # real device is road-only and independently enabled by CarrotVisionEnabled.
  NativeProcess("stream_encoderd", "openpilot/system/loggerd", ["./encoderd", "--stream"], and_(notcar, camera_handed_over)),
  NativeProcess("wayon_encoderd", "openpilot/system/loggerd",
                ["/usr/bin/env", "STREAM_BITRATE=1500000", "./encoderd", "--wayon-panorama"], wayon_panorama_requested, sigkill=True),
  # Prewarm the hardware encoder with the rest of the onroad stack. The
  # encoder process stays idle until CarrotVisionActive is set by a session.
  NativeProcess("carrot_vision_encoderd", "openpilot/system/loggerd", ["./encoderd", "--carrot-vision-road"],
                and_(iscar, enable_webrtc, camera_handed_over)),
  PythonProcess("logmessaged", "openpilot.system.logmessaged", always_run),

  # Separate ownership keeps the onroad wide-camera preference untouched.
  CameraProcess("wayon_camerad", "openpilot/system/camerad",
                ["/usr/bin/env", "-u", "DISABLE_WIDE_ROAD", "-u", "DISABLE_DRIVER", "DISABLE_ROAD=1", "./camerad"],
                remote_camera, enabled=not WEBCAM),
  CameraProcess("camerad", "openpilot/system/camerad", ["./camerad"], normal_camera, enabled=not WEBCAM),
  PythonProcess("webcamerad", "openpilot.tools.webcam.camerad", driverview, enabled=WEBCAM),
  PythonProcess("proclogd", "openpilot.system.proclogd", only_onroad, enabled=platform.system() != "Darwin"),
  PythonProcess("journald", "openpilot.system.journald", only_onroad, platform.system() != "Darwin"),
  PythonProcess("micd", "openpilot.system.micd", iscar),
  PythonProcess("timed", "openpilot.system.timed", always_run, enabled=not PC),

  # restart_spawns: started again mid-drive after compile now, from the forkserver (system/manager/parked.py)
  PythonProcess("modeld", "openpilot.selfdrive.modeld.modeld", and_(only_onroad, camera_handed_over), spawn=restart_spawns),
  PythonProcess("signalcolord", "openpilot.selfdrive.modeld.signal_color_shadow", signal_color_observer, spawn=True),
  PythonProcess("jetlinkd", "openpilot.selfdrive.modeld.jetlink.daemon", always_run, enabled=TICI, restart_if_crash=True),
  # downloads and compiles the internal driving model selected in carrot web: with the car off, or parked in P with the
  # ignition on (system/manager/parked.py), where it yields the GPU, CPU and memory to the driving processes
  PythonProcess("internal_model_manager", "openpilot.selfdrive.modeld.internal_model_manager", offroad_or_parked, enabled=TICI, spawn=True),
  PythonProcess("dmonitoringmodeld", "openpilot.selfdrive.modeld.dmonitoringmodeld", and_(enable_dm_model, camera_handed_over),
                enabled=(WEBCAM or not PC),
                spawn=restart_spawns),
  PythonProcess("sensord", "openpilot.system.sensord.sensord", or_(only_onroad, wayon_impact_ready), enabled=not PC),
  PythonProcess("ui", "openpilot.selfdrive.ui.ui", always_run, restart_if_crash=True),
  PythonProcess("soundd", "openpilot.selfdrive.ui.soundd", driverview),
  PythonProcess("locationd", "openpilot.selfdrive.locationd.locationd", only_onroad),
  NativeProcess("_pandad", "openpilot/selfdrive/pandad", ["./pandad"], always_run, enabled=False),
  PythonProcess("calibrationd", "openpilot.selfdrive.locationd.calibrationd", only_onroad),
  PythonProcess("torqued", "openpilot.selfdrive.locationd.torqued", only_onroad),
  # an RC 2 switch mid-drive starts these under a running drive, where forking the manager has hung it (rc2_drive)
  PythonProcess("controlsd", "openpilot.selfdrive.controls.controlsd", and_(not_joystick, iscar),
                spawn=lambda: rc2_drive.switched_onroad),
  PythonProcess("joystickd", "openpilot.tools.joystick.joystickd", or_(joystick, notcar), spawn=True),
  PythonProcess("selfdrived", "openpilot.selfdrive.selfdrived.selfdrived", only_onroad),
  PythonProcess("card", "openpilot.selfdrive.car.card", only_onroad),
  PythonProcess("deleter", "openpilot.system.loggerd.deleter", always_run),
  PythonProcess("dmonitoringd", "openpilot.selfdrive.monitoring.dm2d", enable_dm, enabled=(WEBCAM or not PC)),
  PythonProcess("qcomgpsd", "openpilot.system.qcomgpsd.qcomgpsd", qcomgps, enabled=TICI),
  PythonProcess("mapsd", "openpilot.selfdrive.navigation.mapsd", only_onroad),
  PythonProcess("pandad", "openpilot.selfdrive.pandad.pandad", always_run),
  PythonProcess("paramsd", "openpilot.selfdrive.locationd.paramsd", only_onroad),
  PythonProcess("lagd", "openpilot.selfdrive.locationd.lagd", only_onroad),
  PythonProcess("ubloxd", "openpilot.system.ubloxd.ubloxd", ublox, enabled=TICI),
  PythonProcess("pigeond", "openpilot.system.ubloxd.pigeond", ublox, enabled=TICI),
  PythonProcess("plannerd", "openpilot.selfdrive.controls.plannerd", not_long_maneuver),
  PythonProcess("maneuversd", "openpilot.tools.longitudinal_maneuvers.maneuversd", long_maneuver),
  PythonProcess("lateral_maneuversd", "openpilot.tools.lateral_maneuvers.lateral_maneuversd", lat_maneuver),
  PythonProcess("radard", "openpilot.selfdrive.carrot.radar.radard_dpath", only_onroad),
  PythonProcess("radarcan", "openpilot.selfdrive.carrot.radar.radarcan", only_onroad),
  PythonProcess("hardwared", "openpilot.system.hardware.hardwared", always_run),
  # One PPP owner. AGNOS 20.8 runs the modem daemon as a system service (carrot 342659560).
  PythonProcess("modem", "openpilot.system.hardware.tici.modem", always_run,
                enabled=TICI and not os.path.isfile("/usr/lib/systemd/system/modem.service")),
  PythonProcess("tombstoned", "openpilot.system.tombstoned", always_run, enabled=not PC),
  PythonProcess("updated", "openpilot.system.updated.updated", enable_updated, enabled=not PC),
  #PythonProcess("uploader", "openpilot.system.loggerd.uploader", enable_connect),
  PythonProcess("statsd", "openpilot.system.statsd", always_run),
  PythonProcess("feedbackd", "openpilot.selfdrive.ui.feedback.feedbackd", only_onroad),

  # debug procs
  NativeProcess("bridge", "openpilot/cereal/messaging", ["./bridge"], notcar),
  PythonProcess("webrtcd", "openpilot.system.webrtc.webrtcd", notcar),
  PythonProcess("carrot_webrtcd", "openpilot.system.webrtc.carrot_webrtcd", and_(iscar, enable_webrtc), spawn=restart_spawns),
  PythonProcess("webjoystick", "openpilot.tools.bodyteleop.web", notcar, enabled=BODYTELEOP_AVAILABLE),
  PythonProcess("joystick", "openpilot.tools.joystick.joystick_control", and_(gamepad_joystick, iscar)),
  PythonProcess("rc2_joystick", "openpilot.tools.joystick.rc2_receiver", rc2_receiver, spawn=True),  # starts whenever the switch is flipped

  # Recovery happens after manager's IPC threads are running. Do not fork that
  # live interpreter: a blocked restart also stops managerState publication.
  PythonProcess("carrot_man", "openpilot.selfdrive.carrot.carrot_man", always_run, restart_if_crash=True, spawn=True),
  PythonProcess("navdy_bridge", "openpilot.selfdrive.navdy.bridge", always_run, enabled=not PC, restart_if_crash=True, spawn=True),
  PythonProcess("jetson_maintenance", "openpilot.selfdrive.carrot.jetson_maintenance", always_run, enabled=not PC, restart_if_crash=True),
  PythonProcess("jetson_image", "openpilot.selfdrive.carrot.jetson_image", jetson_image_wanted, enabled=not PC, restart_if_crash=True, spawn=True),
  PythonProcess("jetson_models", "openpilot.selfdrive.modeld.jetlink.builder", jetson_models_wanted, enabled=not PC, restart_if_crash=True, spawn=True),
  PythonProcess("comma_remote", "openpilot.selfdrive.carrot.comma_remote", always_run, enabled=not PC, restart_if_crash=True),
  PythonProcess("wayon_cloud", "openpilot.system.wayon_cloud_uploader", wayon_ready, enabled=not PC, restart_if_crash=True, spawn=True),
  PythonProcess("wayon_impactd", "openpilot.system.wayon_impactd", wayon_impact_ready, enabled=not PC, restart_if_crash=True, spawn=True),
  PythonProcess("wayon_live", "openpilot.system.wayon_live_stream", wayon_offroad, enabled=not PC, restart_if_crash=True, spawn=True),
  PythonProcess("wayon_relay", "openpilot.system.wayon_remote_relay", wayon_ready, enabled=not PC, restart_if_crash=True, spawn=True),
  # carrot_navi permanently owns TCP 7714 and publishes navigation data over cereal.
  PythonProcess("carrot_navi", "openpilot.selfdrive.carrot.carrot_navi", always_run, restart_if_crash=True),

  PythonProcess("carrot_server", "openpilot.selfdrive.carrot.carrot_server", always_run, enabled=not CARROT_WEB_EXTERNAL),
  PythonProcess("carrot_bluetooth", "openpilot.selfdrive.carrot.bluetooth.daemon", always_run, enabled=TICI, restart_if_crash=True),
  PythonProcess("obd_control", "openpilot.selfdrive.carrot.obd_control", obd_control, enabled=TICI, restart_if_crash=True, spawn=True),
  PythonProcess("hkg_obdd", "openpilot.selfdrive.carrot.hkg_obd.obdd", hkg_obdd, enabled=TICI, restart_if_crash=True, spawn=True),
  PythonProcess("ccnc_lane_marking", "openpilot.selfdrive.carrot.lane_type.marking_daemon", ccnc_lane_marking, enabled=TICI, restart_if_crash=True, spawn=True),
  PythonProcess("b1_alerts", "openpilot.selfdrive.carrot.b1_alerts", b1_alerts, enabled=TICI, restart_if_crash=True),
  PythonProcess("phone_doors", "openpilot.selfdrive.carrot.phone_doors.monitor", phone_doors, enabled=TICI, restart_if_crash=True),
  PythonProcess("cweb_push", "openpilot.selfdrive.carrot.cweb_push", always_run, enabled=not PC),
  # ClusterHud can be turned on from Carrot Web in the middle of a drive: forking the running manager then can hang
  # in the kernel and stop it for good (2026-12-16, comma-7dfede6f), so this starts like the other mid-drive daemons.
  PythonProcess("carrot_cluster", "openpilot.selfdrive.carrot.cluster_autorun", enable_cluster_hud, restart_if_crash=True,
                spawn=True),

  PythonProcess("jetson_cluster", "openpilot.selfdrive.carrot.jetson_cluster", enable_jetson_cluster, restart_if_crash=True, spawn=True),

  #Xiaoge data broadcaster (conditional on ShareData param)
  # Starts after onroad readiness, when manager already has live IPC mappings.
  # Launch a fresh interpreter instead of forking that running manager state.
  PythonProcess("xiaoge_data", "openpilot.selfdrive.carrot.xiaoge_data", enable_xiaoge_data, spawn=True),

  # C3x lite has no speaker; mirror alerts to the GPIO buzzer instead.
  PythonProcess("beep", "openpilot.selfdrive.controls.beep", c3x_lite, enabled=TICI),
]

managed_processes = {p.name: p for p in procs}


def start_after_camera_handover(process):
  # ensure_running decides every process before it starts any, so the parked camera can be started in the same loop
  # in which a reader was decided on (driver view turned on between their predicates). Recheck at launch, as
  # CameraProcess does for the two cameras.
  start = process.start

  def start_when_handed_over():
    if managed_processes["wayon_camerad"].proc is None:
      start()

  process.start = start_when_handed_over
  return process


for _name in ("encoderd", "stream_encoderd", "carrot_vision_encoderd", "modeld", "dmonitoringmodeld"):
  if _name in managed_processes:
    start_after_camera_handover(managed_processes[_name])
