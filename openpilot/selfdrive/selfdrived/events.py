#!/usr/bin/env python3
import bisect
import copy
import math
import os
from enum import IntEnum
from collections.abc import Callable

from opendbc.car.hyundai.values import HyundaiFlags

from openpilot.cereal import log, car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.git import get_short_branch
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.locationd.calibrationd import MIN_SPEED_FILTER
from openpilot.system.micd import SAMPLE_RATE, SAMPLE_BUFFER
from openpilot.selfdrive.ui.feedback.feedbackd import FEEDBACK_MAX_DURATION
from openpilot.system.hardware import HARDWARE
from openpilot.system.ui.lib.multilang import tr, trn, tr_noop
from openpilot.selfdrive.selfdrived import alert_presentation
from openpilot.selfdrive.selfdrived.fast_car_warning import signaled_fast_car
from openpilot.system.manager.parked import JETSON_DISK, read_state as read_parked_state, stopped_for

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
EventName = log.OnroadEvent.EventName


# Alert priorities
class Priority(IntEnum):
  LOWEST = 0
  NOTICE = 1   # modelLaneChange: under every warning, but over the blank ones (gas and steer override), which show nothing at all
  LOWER = 2
  LOW = 3
  MID = 4
  HIGH = 5
  URGENT = 6   # brakeNoResponse: over every HIGH notice (speed, driver monitoring), under a collision warning
  HIGHEST = 7


# Event types
class ET:
  ENABLE = 'enable'
  PRE_ENABLE = 'preEnable'
  OVERRIDE_LATERAL = 'overrideLateral'
  OVERRIDE_LONGITUDINAL = 'overrideLongitudinal'
  NO_ENTRY = 'noEntry'
  WARNING = 'warning'
  USER_DISABLE = 'userDisable'
  SOFT_DISABLE = 'softDisable'
  IMMEDIATE_DISABLE = 'immediateDisable'
  PERMANENT = 'permanent'


# get event name from enum
EVENT_NAME = {v: k for k, v in EventName.schema.enumerants.items()}

TEMP_STEER_EVENTS = (EventName.steerTempUnavailable, EventName.steerTempUnavailableSilent)
TEMP_STEER_WARNING_DELAY_FRAMES = round(0.12 / DT_CTRL)
TEMP_STEER_WARNING_RESET_FRAMES = round(1.0 / DT_CTRL)
# steerUnavailable lasts until the car is restarted: warn loudly for 4 s, then keep a silent banner. One more cycle
# because AlertManager shows the immediate disable alert through its last frame, which would flash in between.
STEER_FAULT_CRITICAL_FRAMES = round(4.0 / DT_CTRL) + 1
STEER_FAULT_RESET_FRAMES = round(1.0 / DT_CTRL)


class Events:
  def __init__(self):
    self.events: list[int] = []
    self.static_events: list[int] = []
    self.event_counters = dict.fromkeys(EVENTS.keys(), 0)
    self._steer_warning_fault_frames = 0
    self._steer_warning_clear_frames = 0
    self._steer_fault_frames = 0
    self._steer_fault_clear_frames = 0
    self._slow_steer_stopped = False

  @property
  def names(self) -> list[int]:
    return self.events

  def __len__(self) -> int:
    return len(self.events)

  def add(self, event_name: int, static: bool=False) -> None:
    if static:
      bisect.insort(self.static_events, event_name)
    bisect.insort(self.events, event_name)

  def clear(self) -> None:
    # Count completed cycles, sharing history across audible/silent variants.
    # Short healthy gaps must not hide repeated interruptions indefinitely.
    if any(e in self.events for e in TEMP_STEER_EVENTS):
      self._steer_warning_fault_frames = min(self._steer_warning_fault_frames + 1, TEMP_STEER_WARNING_DELAY_FRAMES)
      self._steer_warning_clear_frames = 0
    else:
      self._steer_warning_clear_frames = min(self._steer_warning_clear_frames + 1, TEMP_STEER_WARNING_RESET_FRAMES)
      if self._steer_warning_clear_frames >= TEMP_STEER_WARNING_RESET_FRAMES:
        self._steer_warning_fault_frames = 0
    # Time since the permanent fault began. Gaps under a second belong to the same fault and do not sound again.
    fault = EventName.steerUnavailable in self.events
    self._steer_fault_clear_frames = 0 if fault else min(self._steer_fault_clear_frames + 1, STEER_FAULT_RESET_FRAMES)
    if self._steer_fault_clear_frames >= STEER_FAULT_RESET_FRAMES:
      self._steer_fault_frames = 0
    elif fault or self._steer_fault_frames > 0:
      self._steer_fault_frames = min(self._steer_fault_frames + 1, STEER_FAULT_CRITICAL_FRAMES)
    self.event_counters = {k: (v + 1 if k in self.events else 0) for k, v in self.event_counters.items()}
    self.events = self.static_events.copy()

  def contains(self, event_type: str) -> bool:
    return any(event_type in EVENTS.get(e, {}) for e in self.events)

  def create_alerts(self, event_types: list[str], callback_args=None):
    if callback_args is None:
      callback_args = []

    # Whether the car stood since it got too slow to steer. Also from enabling on, before any warning is made.
    if EventName.belowSteerSpeed not in self.events or not {ET.WARNING, ET.PRE_ENABLE, ET.ENABLE} & set(event_types):
      self._slow_steer_stopped = False
    elif callback_args and callback_args[1].standstill:
      self._slow_steer_stopped = True

    ret = []
    for e in self.events:
      types = EVENTS[e].keys()
      for et in event_types:
        if et in types:
          alert = EVENTS[e][et]
          if (e == EventName.steerUnavailable and et == ET.PERMANENT and
              self._steer_fault_frames >= STEER_FAULT_CRITICAL_FRAMES):
            alert = STEER_FAULT_QUIET_ALERT
          if not isinstance(alert, Alert):
            alert = alert(*callback_args)

          # Presentation only: too slow to steer is not shown at a standstill, and comes back without its sound when the
          # car pulls away (it sounded on the way down). It is hidden, not left out: AlertManager puts the newer of two
          # equals first, so one that starts again when the car pulls away would cover a steering fault from the stop.
          if e == EventName.belowSteerSpeed:
            alert.hidden = callback_args[1].standstill
            if self._slow_steer_stopped:
              alert.audible_alert = AudibleAlert.none

          # Presentation only: keep fault events, no-entry and the state-machine
          # deadline immediate. Critical takeover alerts always bypass the delay.
          if (e in TEMP_STEER_EVENTS and et in (ET.SOFT_DISABLE, ET.WARNING) and
              alert.alert_status != AlertStatus.critical and
              self._steer_warning_fault_frames < TEMP_STEER_WARNING_DELAY_FRAMES):
            continue

          # Static alerts are shared objects in EVENTS. Translate a copy so the
          # canonical English text remains available when the language changes.
          alert = copy.copy(alert)
          if HARDWARE.get_device_type() == 'mici':
            values = alert_presentation.format_values(
              callback_args, display_speed=get_display_speed, min_speed_filter=MIN_SPEED_FILTER,
              feedback_duration=FEEDBACK_MAX_DURATION, sample_buffer=SAMPLE_BUFFER, sample_rate=SAMPLE_RATE,
              fields=alert_presentation.format_fields(EVENT_NAME[e], et))
            angle_offset_invalid = False
            if e == EventName.paramsdTemporaryError and et == ET.NO_ENTRY and len(callback_args) >= 3:
              angle_offset_invalid = not callback_args[2]['liveParameters'].angleOffsetValid
            alert_presentation.apply_text(
              alert, EVENT_NAME[e], et, values, critical=alert.alert_status == AlertStatus.critical,
              angle_offset_invalid=angle_offset_invalid)
          alert.alert_text_1 = tr(alert.alert_text_1)
          alert.alert_text_2 = tr(alert.alert_text_2)

          if DT_CTRL * (self.event_counters[e] + 1) >= alert.creation_delay:
            alert.alert_type = f"{EVENT_NAME[e]}/{et}"
            alert.event_type = et
            ret.append(alert)
    return ret

  def add_from_msg(self, events):
    for e in events:
      bisect.insort(self.events, e.name.raw)

  def to_msg(self):
    ret = []
    for event_name in self.events:
      event = log.OnroadEvent.new_message()
      event.name = event_name
      for event_type in EVENTS.get(event_name, {}):
        setattr(event, event_type, True)
      ret.append(event)
    return ret


class Alert:
  def __init__(self,
               alert_text_1: str,
               alert_text_2: str,
               alert_status: log.SelfdriveState.AlertStatus,
               alert_size: log.SelfdriveState.AlertSize,
               priority: Priority,
               visual_alert: car.CarControl.HUDControl.VisualAlert,
               audible_alert: car.CarControl.HUDControl.AudibleAlert,
               duration: float,
               creation_delay: float = 0.):

    self.alert_text_1 = alert_text_1
    self.alert_text_2 = alert_text_2
    self.alert_status = alert_status
    self.alert_size = alert_size
    self.priority = priority
    self.visual_alert = visual_alert
    self.audible_alert = audible_alert

    self.duration = int(duration / DT_CTRL)

    self.creation_delay = creation_delay

    self.alert_type = ""
    self.event_type: str | None = None
    self.hidden = False   # keeps its place in AlertManager, but another alert or none is shown

  def __str__(self) -> str:
    return f"{self.alert_text_1}/{self.alert_text_2} {self.priority} {self.visual_alert} {self.audible_alert}"

  def __gt__(self, alert2) -> bool:
    if not isinstance(alert2, Alert):
      return False
    return self.priority > alert2.priority

EmptyAlert = Alert("" , "", AlertStatus.normal, AlertSize.none, Priority.LOWEST,
                   VisualAlert.none, AudibleAlert.none, 0)

class NoEntryAlert(Alert):
  def __init__(self, alert_text_2: str,
               alert_text_1: str = tr_noop("openpilot Unavailable"),
               visual_alert: car.CarControl.HUDControl.VisualAlert=VisualAlert.none):
    if HARDWARE.get_device_type() == 'mici':
      alert_text_1, alert_text_2 = alert_text_2, alert_text_1
    super().__init__(alert_text_1, alert_text_2, AlertStatus.normal,
                     AlertSize.mid, Priority.LOW, visual_alert,
                     AudibleAlert.refuse, 3.)


class SoftDisableAlert(Alert):
  def __init__(self, alert_text_2: str):
    super().__init__(tr_noop("TAKE CONTROL IMMEDIATELY"), alert_text_2,
                     AlertStatus.userPrompt, AlertSize.full,
                     Priority.MID, VisualAlert.steerRequired,
                     AudibleAlert.warningSoft, 2.),


# less harsh version of SoftDisable, where the condition is user-triggered
class UserSoftDisableAlert(SoftDisableAlert):
  def __init__(self, alert_text_2: str):
    super().__init__(alert_text_2),
    self.alert_text_1 = tr_noop("openpilot will disengage")


class ImmediateDisableAlert(Alert):
  def __init__(self, alert_text_2: str):
    super().__init__(tr_noop("TAKE CONTROL IMMEDIATELY"), alert_text_2,
                     AlertStatus.critical, AlertSize.full,
                     Priority.HIGHEST, VisualAlert.steerRequired,
                     AudibleAlert.warningImmediate, 4.),


class EngagementAlert(Alert):
  def __init__(self, audible_alert: car.CarControl.HUDControl.AudibleAlert):
    super().__init__("", "",
                     AlertStatus.normal, AlertSize.none,
                     Priority.MID, VisualAlert.none,
                     audible_alert, .2),


class NormalPermanentAlert(Alert):
  def __init__(self, alert_text_1: str, alert_text_2: str = "", duration: float = 0.2, priority: Priority = Priority.LOWER, creation_delay: float = 0.,
               audible_alert: car.CarControl.HUDControl.AudibleAlert = AudibleAlert.none):
    super().__init__(alert_text_1, alert_text_2,
                     AlertStatus.normal, AlertSize.mid if len(alert_text_2) else AlertSize.small,
                     priority, VisualAlert.none, audible_alert, duration, creation_delay=creation_delay),


class StartupAlert(Alert):
  def __init__(self, alert_text_1: str, alert_text_2: str = tr_noop("Always keep hands on wheel and eyes on road"), alert_status=AlertStatus.normal):
    alert_size = AlertSize.mid
    if HARDWARE.get_device_type() == 'mici':
      if alert_text_2 == "Always keep hands on wheel and eyes on road":
        alert_text_2 = ""
      alert_size = AlertSize.small
    super().__init__(alert_text_1, alert_text_2,
                     alert_status, alert_size,
                     Priority.LOWER, VisualAlert.none, AudibleAlert.none, 5.),



STEER_FAULT_QUIET_ALERT = NormalPermanentAlert("LKAS Fault: Restart the car to engage")


# ********** helper functions **********
def get_display_speed(speed_ms: float, metric: bool) -> str:
  speed = int(round(speed_ms * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH)))
  unit = 'km/h' if metric else 'mph'
  return f"{speed} {unit}"


# ********** alert callback functions **********

AlertCallbackType = Callable[[car.CarParams, car.CarState, messaging.SubMaster, bool, int, log.ControlsState], Alert]


def soft_disable_alert(alert_text_2: str) -> AlertCallbackType:
  def func(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
    if soft_disable_time < int(0.5 / DT_CTRL):
      return ImmediateDisableAlert(alert_text_2)
    return SoftDisableAlert(alert_text_2)
  return func

def user_soft_disable_alert(alert_text_2: str) -> AlertCallbackType:
  def func(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
    if soft_disable_time < int(0.5 / DT_CTRL):
      return ImmediateDisableAlert(alert_text_2)
    return UserSoftDisableAlert(alert_text_2)
  return func

def startup_master_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  branch = get_short_branch()  # Ensure get_short_branch is cached to avoid lags on startup
  if "REPLAY" in os.environ:
    branch = "replay"

  return StartupAlert("WARNING: This branch is not tested", branch, alert_status=AlertStatus.userPrompt)

def programs_stopped_title() -> str:
  """What the driving models are stopped for in P (system/manager/parked.py)."""
  return "젯슨 SSD 만드는 중" if stopped_for(read_parked_state()) == JETSON_DISK else "주행 모델 컴파일 중"


def programs_stopped_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return Alert(
    programs_stopped_title(),
    "끝날 때까지 오픈파일럿을 못 켜요",
    AlertStatus.normal, AlertSize.mid,
    Priority.LOW, VisualAlert.none, AudibleAlert.none, .2)


def programs_stopped_no_entry(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return NoEntryAlert(programs_stopped_title())


def below_engage_speed_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return NoEntryAlert(tr("Drive above {speed} to engage").format(speed=get_display_speed(CP.minEnableSpeed, metric)))


def lane_change_fast_car_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  found = signaled_fast_car(CS)
  if found is None:
    title, subtitle = tr("Fast Car Behind"), tr("Check Before Changing Lanes")
  else:
    side, kph = found
    title = tr("Fast Car Behind on the Left") if side == "left" else tr("Fast Car Behind on the Right")
    subtitle = tr("Closing at +{speed}").format(speed=get_display_speed(kph * CV.KPH_TO_MS, metric))
  return Alert(
    title,
    subtitle,
    AlertStatus.critical, AlertSize.mid,
    Priority.MID, VisualAlert.none, AudibleAlert.warningSoft, .5)


def auto_lane_change_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  side = "왼쪽" if str(sm['modelV2'].meta.autoLaneChange) == "left" else "오른쪽"
  return Alert(
    "차선변경합니다",
    f"{side} 차로로 옮겨요",
    AlertStatus.normal, AlertSize.mid,
    Priority.LOW, VisualAlert.none, AudibleAlert.none, .2)   # its sound: audioLaneChange, once


def model_lane_change_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  side = "왼쪽" if str(sm['modelV2'].meta.modelLaneChange) == "left" else "오른쪽"
  return Alert(
    "모델이 곧 차선을 변경합니다",
    f"{side} 차로로 옮겨요",
    AlertStatus.normal, AlertSize.mid,
    Priority.NOTICE, VisualAlert.none, AudibleAlert.laneChange, .2)   # it sounds once (soundd)


def below_steer_speed_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return Alert(
    tr("Steer Assist Unavailable Below {speed}").format(speed=get_display_speed(CP.minSteerSpeed, metric)),
    "",
    AlertStatus.userPrompt, AlertSize.small,
    Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 0.4)


def calibration_incomplete_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  first_word = tr("Recalibrating") if sm['liveCalibration'].calStatus == log.LiveCalibrationData.Status.recalibrating else tr("Calibrating")
  return Alert(
    tr("{calibration_state}: {percent:.0f}%").format(calibration_state=first_word, percent=sm['liveCalibration'].calPerc),
    tr("Drive Above {speed}").format(speed=get_display_speed(MIN_SPEED_FILTER, metric)),
    AlertStatus.normal, AlertSize.mid,
    Priority.LOWEST, VisualAlert.none, AudibleAlert.none, .2)


def audio_feedback_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  duration = FEEDBACK_MAX_DURATION - ((sm['audioFeedback'].blockNum + 1) * SAMPLE_BUFFER / SAMPLE_RATE)
  seconds = round(duration)
  return NormalPermanentAlert(
    "Recording Audio Feedback",
    trn("{seconds} second remaining. Press again to save early.",
        "{seconds} seconds remaining. Press again to save early.", seconds).format(seconds=seconds),
    priority=Priority.LOW)


def nnff_car_name(words: str) -> str:
  # Platform names arrive in capitals ("CHEVROLET VOLT"). The car stays in English in every language (the owner's
  # call, 2026-12-05), in title case; short codes such as KIA, EV, PE and RAV4 keep their capitals.
  return " ".join(w.capitalize() if w.isalpha() and len(w) > 3 else w for w in words.split())


def torque_nn_load_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  # The one startup notice with a sound now that systemReady is silent: an information box, not an orange prompt.
  model_name = Params().get("NNFFModelName")
  if model_name == "":
    return Alert(
      "NNFF Unavailable",
      "No model for this car yet",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 6.0)
  # interfaces.get_params writes "<CAR WORDS>", sometimes tagged " (selected)" or " (substitute)"; the driver sees the car.
  return Alert(
    "NNFF Active",
    nnff_car_name(model_name.partition(" (")[0]),
    AlertStatus.normal, AlertSize.mid,
    Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 5.0)

# *** debug alerts ***

def out_of_space_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  full_perc = round(100. - sm['deviceState'].freeSpacePercent)
  return NormalPermanentAlert("Out of Storage", tr("{percent}% full").format(percent=full_perc))


def posenet_invalid_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  mdl = sm['modelV2'].velocity.x[0] if len(sm['modelV2'].velocity.x) else math.nan
  err = CS.vEgo - mdl
  msg = tr("Speed Error: {error:.1f} m/s").format(error=err)
  return NoEntryAlert(msg, alert_text_1="Posenet Speed Invalid")


def process_not_running_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  not_running = [p.name for p in sm['managerState'].processes if not p.running and p.shouldBeRunning]
  msg = ', '.join(not_running)
  return NoEntryAlert(msg, alert_text_1="Process Not Running")


def comm_issue_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  bs = [s for s in sm.data.keys() if not sm.all_checks([s, ])]
  msg = ', '.join(bs[:4])  # can't fit too many on one line
  return NoEntryAlert(msg, alert_text_1="Communication Issue Between Processes")


def camera_malfunction_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  all_cams = ('roadCameraState', 'driverCameraState', 'wideRoadCameraState')
  bad_cams = [s.replace('State', '') for s in all_cams if s in sm.data.keys() and not sm.all_checks([s, ])]
  return NormalPermanentAlert("Camera Malfunction", ', '.join(bad_cams))


def calibration_invalid_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  rpy = sm['liveCalibration'].rpyCalib
  yaw = math.degrees(rpy[2] if len(rpy) == 3 else math.nan)
  pitch = math.degrees(rpy[1] if len(rpy) == 3 else math.nan)
  angles = tr("Remount Device (Pitch: {pitch:.1f}°, Yaw: {yaw:.1f}°)").format(pitch=pitch, yaw=yaw)
  return NormalPermanentAlert("Calibration Invalid", angles)


def paramsd_invalid_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  if not sm['liveParameters'].angleOffsetValid:
    angle_offset_deg = sm['liveParameters'].angleOffsetDeg
    title = tr("Steering misalignment detected")
    text = tr("Angle offset too high (Offset: {angle_offset:.1f}°)").format(angle_offset=angle_offset_deg)
  elif not sm['liveParameters'].steerRatioValid:
    steer_ratio = sm['liveParameters'].steerRatio
    title = tr("Steer ratio mismatch")
    text = tr("Steering rack geometry may be off (Ratio: {steer_ratio:.1f})").format(steer_ratio=steer_ratio)
  elif not sm['liveParameters'].stiffnessFactorValid:
    stiffness_factor = sm['liveParameters'].stiffnessFactor
    title = tr("Abnormal tire stiffness")
    text = tr("Check tires, pressure, or alignment (Factor: {stiffness_factor:.1f})").format(stiffness_factor=stiffness_factor)
  else:
    return NoEntryAlert("paramsd Temporary Error")

  return NoEntryAlert(alert_text_1=title, alert_text_2=text)

def overheat_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  cpu = max(sm['deviceState'].cpuTempC, default=0.)
  gpu = max(sm['deviceState'].gpuTempC, default=0.)
  temp = max((cpu, gpu, sm['deviceState'].memoryTempC))
  return NormalPermanentAlert("System Overheated", tr("{temperature:.0f} °C").format(temperature=temp))


def low_memory_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return NormalPermanentAlert("Low Memory", tr("{percent}% used").format(percent=sm['deviceState'].memoryUsagePercent))


def high_cpu_usage_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  x = max(sm['deviceState'].cpuUsagePercent, default=0.)
  return NormalPermanentAlert("High CPU Usage", tr("{percent}% used").format(percent=x))


def modeld_lagging_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  return NormalPermanentAlert("Driving Model Lagging", tr("{percent:.1f}% frames dropped").format(percent=sm['modelV2'].frameDropPerc))


def wrong_car_mode_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  text = tr("Enable Adaptive Cruise to Engage")
  if CP.brand == "honda":
    text = tr("Enable Main Switch to Engage")
  return NoEntryAlert(text)


def joystick_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  gb = sm['carControl'].actuators.accel / 4.
  steer = sm['carControl'].actuators.torque
  vals = tr("Gas: {gas}%, Steer: {steer}%").format(gas=round(gb * 100.), steer=round(steer * 100.))
  return NormalPermanentAlert("Joystick Mode", vals)


def longitudinal_maneuver_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  ad = sm['alertDebug']
  audible_alert = AudibleAlert.prompt if 'Active' in ad.alertText1 else AudibleAlert.none
  alert_status = AlertStatus.userPrompt if 'Active' in ad.alertText1 else AlertStatus.normal
  alert_size = AlertSize.mid if ad.alertText2 else AlertSize.small
  return Alert(ad.alertText1, ad.alertText2,
               alert_status, alert_size,
               Priority.LOW, VisualAlert.none, audible_alert, 0.2)


def personality_changed_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  personality = str(personality).title()
  return NormalPermanentAlert(tr("Driving Personality: {personality}").format(personality=personality), duration=1.5)


def invalid_lkas_setting_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  text = tr("Toggle stock LKAS on or off to engage")
  if CP.brand == "tesla":
    text = tr("Switch to Traffic-Aware Cruise Control to engage")
  elif CP.brand == "mazda":
    text = tr("Enable your car's LKAS to engage")
  elif CP.brand == "nissan":
    text = tr("Disable your car's stock LKAS to engage")
  return NormalPermanentAlert("Invalid LKAS setting", text)

def car_parser_result(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  params = Params()
  if (CP.brand == "hyundai" and not (CP.flags & HyundaiFlags.CAMERA_SCC)
      and params.get_int("HyundaiCameraSCC") == 0 and params.get_bool("HyundaiCameraSccHint")):
    return Alert(
      "CAN Error: Enable CameraSCC",
      "SCC detected on camera bus",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 1., creation_delay=1.)
  results = params.get("CanParserResult")
  if results is None:
    results = ""
  return Alert(
    "CAN Error: Check Connections!!",
    results,
    AlertStatus.normal, AlertSize.small,
    Priority.LOW, VisualAlert.none, AudibleAlert.none, 1., creation_delay=1.)


EVENTS: dict[int, dict[str, Alert | AlertCallbackType]] = {
  # ********** events with no alerts **********

  EventName.stockFcw: {},
  EventName.actuatorsApiUnavailable: {},

  # ********** events only containing alerts displayed in all states **********

  EventName.joystickDebug: {
    ET.WARNING: joystick_alert,
    ET.PERMANENT: NormalPermanentAlert("Joystick Mode"),
  },

  EventName.longitudinalManeuver: {
    ET.WARNING: longitudinal_maneuver_alert,
    ET.PERMANENT: NormalPermanentAlert("Longitudinal Maneuver Mode",
                                       "Ensure road ahead is clear"),
  },

  EventName.lateralManeuver: {
    ET.WARNING: longitudinal_maneuver_alert,
    ET.PERMANENT: NormalPermanentAlert("Lateral Maneuver Mode"),
  },

  EventName.selfdriveInitializing: {
    ET.NO_ENTRY: NoEntryAlert("System Initializing"),
  },

  EventName.startup: {
    ET.PERMANENT: StartupAlert("Be ready to take over at any time")
  },

  EventName.startupMaster: {
    ET.PERMANENT: startup_master_alert,
  },

  EventName.startupNoControl: {
    ET.PERMANENT: StartupAlert("Dashcam mode"),
    ET.NO_ENTRY: NoEntryAlert("Dashcam mode"),
  },

  EventName.startupNoCar: {
    ET.PERMANENT: StartupAlert("Dashcam mode for unsupported car"),
  },

  EventName.startupNoSecOcKey: {
    ET.PERMANENT: NormalPermanentAlert("Dashcam Mode",
                                       "Security Key Not Available",
                                       priority=Priority.HIGH),
  },

  EventName.dashcamMode: {
    ET.PERMANENT: NormalPermanentAlert("Dashcam Mode",
                                       priority=Priority.LOWEST),
  },

  EventName.invalidLkasSetting: {
    ET.PERMANENT: invalid_lkas_setting_alert,
    ET.NO_ENTRY: NoEntryAlert("Invalid LKAS setting"),
  },

  EventName.cruiseMismatch: {
    #ET.PERMANENT: ImmediateDisableAlert("openpilot failed to cancel cruise"),
  },

  # openpilot doesn't recognize the car. This switches openpilot into a
  # read-only mode. This can be solved by adding your fingerprint.
  # See https://github.com/commaai/openpilot/wiki/Fingerprinting for more information
  EventName.carUnrecognized: {
    ET.PERMANENT: NormalPermanentAlert("Dashcam Mode",
                                       "Car Unrecognized",
                                       priority=Priority.LOWEST),
  },

  EventName.aeb: {
    ET.PERMANENT: Alert(
      "BRAKE!",
      "Emergency Braking: Risk of Collision",
      AlertStatus.critical, AlertSize.full,
      Priority.HIGHEST, VisualAlert.fcw, AudibleAlert.stopStop, 2.),
    ET.NO_ENTRY: NoEntryAlert("AEB: Risk of Collision"),
  },

  EventName.stockAeb: {
    ET.PERMANENT: Alert(
      "BRAKE!",
      "Stock AEB: Risk of Collision",
      AlertStatus.critical, AlertSize.full,
      Priority.HIGHEST, VisualAlert.fcw, AudibleAlert.stopStop, 2.),
    ET.NO_ENTRY: NoEntryAlert("Stock AEB: Risk of Collision"),
  },

  EventName.stockLkas: {
    ET.NO_ENTRY: NoEntryAlert("Stock LKAS: Lane Departure Detected"),
  },

  EventName.fcw: {
    ET.PERMANENT: Alert(
      "BRAKE!",
      "Risk of Collision",
      AlertStatus.critical, AlertSize.full,
      Priority.HIGHEST, VisualAlert.fcw, AudibleAlert.stopStop, 2.),
  },

  # openpilot sends the friction brake and the car does not slow down (selfdrived brake_response_alert.py; user request
  # 2026-12-22). Up until the driver takes over, the car slows as asked or stands: DT_CTRL, the module holds it itself.
  # brakePressed, not fcw: it does not light the collision warning on the cluster itself. URGENT, not HIGHEST: a
  # collision warning that is up (fcw, stockAeb) stays up, on the cluster too, and no lesser notice covers this one.
  EventName.brakeNoResponse: {
    ET.PERMANENT: Alert(
      "브레이크 밟으세요",
      "차가 제동에 반응하지 않아요",
      AlertStatus.critical, AlertSize.full,
      Priority.URGENT, VisualAlert.brakePressed, AudibleAlert.stopStop, DT_CTRL),
  },

  EventName.sleepWarning: {
    ET.PERMANENT: Alert(
      "졸음 감지",
      "주의하세요",
      AlertStatus.userPrompt, AlertSize.full,
      Priority.HIGH, VisualAlert.steerRequired, AudibleAlert.prompt, 3.),
  },

  EventName.ldw: {
    ET.PERMANENT: Alert(
      "Lane Departure Detected",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.ldw, AudibleAlert.prompt, 3.),
  },

  # ********** events only containing alerts that display while engaged **********

  EventName.steerTempUnavailableSilent: {
    ET.WARNING: Alert(
      "Steering Assist Temporarily Unavailable",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.steerRequired, AudibleAlert.none, 1.8),
  },

  # Retain the schema event for historical logs, without a fallback banner.
  EventName.driverMonitorFallback: {},

  # The global UI renders the cancellable countdown, including over settings.
  # Keep sound below critical driving alerts and honor normal user volume.
  EventName.impactDetected: {
    ET.PERMANENT: Alert("", "", AlertStatus.normal, AlertSize.none, Priority.LOW,
                        VisualAlert.none, AudibleAlert.prompt, 0.2),
  },
  EventName.impactDashcamReboot: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Rebooting into Dashcam Mode"),
    ET.NO_ENTRY: NoEntryAlert("Dashcam Mode"),
    ET.PERMANENT: NormalPermanentAlert("Rebooting into Dashcam Mode", priority=Priority.LOW),
  },

  # Silent: the chime played with nothing on screen a few seconds after the NNFF notice, or minutes into a drive
  # when the services came up late, and drivers could not tell what it was (2026-12-05). The event is still
  # logged once per drive as the moment selfdrived saw every service healthy.
  EventName.systemReady: {},

  EventName.driverDistracted1: {
    ET.PERMANENT: Alert(
      "Pay Attention",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .1),
  },

  EventName.driverDistracted2: {
    ET.PERMANENT: Alert(
      "Pay Attention",
      "Driver Distracted",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.steerRequired, AudibleAlert.promptDistracted, .1),
  },

  EventName.driverDistracted3: {
    ET.PERMANENT: Alert(
      "DISENGAGE IMMEDIATELY",
      "Driver Distracted",
      AlertStatus.critical, AlertSize.full,
      Priority.HIGH, VisualAlert.steerRequired, AudibleAlert.warningImmediate, .1),
  },

  EventName.driverUnresponsive1: {
    ET.PERMANENT: Alert(
      "Touch Steering Wheel: No Face Detected",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.steerRequired, AudibleAlert.none, .1),
  },

  EventName.driverUnresponsive2: {
    ET.PERMANENT: Alert(
      "Touch Steering Wheel",
      "Driver Unresponsive",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.steerRequired, AudibleAlert.promptDistracted, .1),
  },

  EventName.driverUnresponsive3: {
    ET.PERMANENT: Alert(
      "DISENGAGE IMMEDIATELY",
      "Driver Unresponsive",
      AlertStatus.critical, AlertSize.full,
      Priority.HIGH, VisualAlert.steerRequired, AudibleAlert.warningImmediate, .1),
  },

  EventName.manualRestart: {
    ET.WARNING: Alert(
      "TAKE CONTROL",
      "Resume Driving Manually",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .2),
  },

  EventName.resumeRequired: {
    ET.WARNING: Alert(
      "Press Resume to Exit Standstill",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .2),
  },

  EventName.belowSteerSpeed: {
    ET.WARNING: below_steer_speed_alert,
  },

  EventName.preLaneChangeLeft: {
    ET.WARNING: Alert(
      "Steer Left to Start Lane Change Once Safe",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .1),
  },

  EventName.preLaneChangeRight: {
    ET.WARNING: Alert(
      "Steer Right to Start Lane Change Once Safe",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .1),
  },

  EventName.laneChangeBlocked: {
    ET.WARNING: Alert(
      "Car Detected in Blindspot",
      "",
      AlertStatus.userPrompt, AlertSize.none,
      Priority.LOW, VisualAlert.none, AudibleAlert.bsdWarning, .1),
  },

  # A hold handed to the parking brake (carState.autoHoldSession.epbTransferred, 4 s; Wayon sunnypilot's notice).
  # Informational: silent, LOWER so it never hides a prompt or a critical alert; engaged or not.
  EventName.autoHoldEpbTransferred: {
    ET.PERMANENT: Alert(
      "Switched to Parking Brake",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOWER, VisualAlert.none, AudibleAlert.none, .2),
  },

  # Always Lateral turned on or off (selfdrived always_lateral_change; user request 2026-12-07): raised for one frame,
  # shown 3 s on the C4 and the Navdy banner. Informational: silent, LOWER so it never hides a prompt; engaged or not.
  EventName.alwaysLateralOn: {
    ET.PERMANENT: Alert(
      "상시 조향 켜짐",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOWER, VisualAlert.none, AudibleAlert.none, 3.),
  },
  EventName.alwaysLateralOff: {
    ET.PERMANENT: Alert(
      "상시 조향 꺼짐",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOWER, VisualAlert.none, AudibleAlert.none, 3.),
  },

  # Stopped-car notices (selfdrived stop_depart_notice; user request 2026-12-11): raised for one frame, shown 3 s on the
  # C3/C3X, C4, Carrot Web and the Navdy banner, engaged or not. MID so a standstill prompt does not hide them; never
  # above a warning. The C3 NewUi 1 screen and the web new ui draw leadDeparting full screen (alert kind "leaddeparting").
  EventName.leadDeparting: {
    ET.PERMANENT: Alert(
      "앞차가 출발했어요",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.MID, VisualAlert.none, AudibleAlert.prompt, 3.),
  },
  EventName.greenLight: {
    ET.PERMANENT: Alert(
      "초록불로 바뀌었어요",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.MID, VisualAlert.none, AudibleAlert.prompt, 3.),
  },

  # Below the minimum steering speed (openpilot does not steer), hands off the wheel and drifting over a lane line
  # (selfdrived low_speed_lane_alert.py; user request 2026-12-16): raised while that holds, engaged or Always Lateral.
  # MID, above belowSteerSpeed (LOW) that is up at the same time; warningSoft loops until the driver steers or it ends
  # (at least 1.5 s otherwise). DT_CTRL: it goes with the module, which holds it itself (soundd still finishes the
  # sound's current loop, 0.37 s).
  EventName.lowSpeedLaneDeparture: {
    ET.PERMANENT: Alert(
      "핸들을 잡으세요",
      "저속 조향 꺼짐, 차선에 가까워요",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.steerRequired, AudibleAlert.warningSoft, DT_CTRL),
  },

  # Compile now (Carrot Web; user request 2026-12-17): the driving and driver-monitoring models are stopped while the
  # internal driving model compiles in P (system/manager/parked.py). Shown as long as it lasts, silent; engaging names it.
  # Then, until the restarted model's history is full (InternalModelSwitching, which also refuses engaging and keeps
  # AlwaysLateral off), compileNowRestarting says why nothing steers yet.
  EventName.compileNowActive: {
    ET.PERMANENT: programs_stopped_alert,
    ET.NO_ENTRY: programs_stopped_no_entry,
  },
  EventName.compileNowRestarting: {
    ET.PERMANENT: Alert(
      "주행 모델 다시 켜는 중",
      "잠시 뒤 오픈파일럿을 켤 수 있어요",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .2),
  },

  # Refreshed only while the check is relevant (at most 2 s). soundd plays prompt.wav once.
  EventName.overtakeLeftCheck: {
    ET.WARNING: Alert(
      "추월 전 확인", "왼쪽 뒤와 사각지대를 확인하세요",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.prompt, DT_CTRL),
  },

  EventName.overtakeReturnCheck: {
    ET.WARNING: Alert(
      "복귀 전 확인", "오른쪽 뒤와 사각지대를 확인하세요",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.prompt, DT_CTRL),
  },

  # Blinker toward a lit blind-spot zone whose car came up fast (carState.blindspotApproach, GM 0x142); engaged or not.
  # MID so it replaces laneChangeBlocked / laneChange while both are raised. Alert only: fast_car_warning.py.
  EventName.laneChangeFastCar: {
    ET.PERMANENT: lane_change_fast_car_alert,
  },

  # A lane change turned back for the change side's blind-spot signal (desire_helper LaneChangeBsmAbort): raised for one
  # model frame, shown 3 s. MID so it replaces laneChangeBlocked (a blinker still on waits in preLaneChange) for that time.
  EventName.laneChangeBsmAbort: {
    # raised while modelV2.meta.laneChangeBsmAbort names a side (3 s after the turn-back, or until a new lane change or turn)
    ET.PERMANENT: Alert(
      "차로 변경 취소",
      "사각지대에 차가 있어 원래 차로로 돌아가요",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.none, AudibleAlert.bsdWarning, .3),
  },

  # AutoTurnControl 4 (desire_lib/highway_lane.py): the lamp flashes, the change comes next, or waits for a car on that side.
  EventName.autoLaneChange: {
    ET.WARNING: auto_lane_change_alert,
  },
  # The driving model goes over to the next lane on its own (desire_lib/model_lane_move.py): the lamp flashes from the same moment on.
  EventName.modelLaneChange: {
    ET.PERMANENT: model_lane_change_alert,   # with Always Lateral too
  },
  EventName.autoLaneChangeWaiting: {
    ET.WARNING: Alert(
      "차선변경 대기중입니다",
      "측면에 차량이 사라지면 차선변경합니다",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, .2),
  },

  EventName.autoLaneChangePosts: {
    ET.PERMANENT: Alert(
      "차로 변경 취소",
      "차선에 봉이 서 있어 원래 차로로 돌아가요",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.none, AudibleAlert.prompt, .3),
  },
  EventName.autoLaneChangePostsAhead: {
    ET.PERMANENT: Alert(
      "핸들을 잡으세요",
      "옮기는 차선에 봉이 서 있어요",
      AlertStatus.critical, AlertSize.mid,
      Priority.HIGH, VisualAlert.steerRequired, AudibleAlert.warningImmediate, .5),
  },

  EventName.laneChange: {
    ET.WARNING: Alert(
      "Changing Lanes",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .1),
  },

  EventName.steerSaturated: {
    ET.WARNING: Alert(
      "Take Control",
      "Turn Exceeds Steering Limit",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 1.),
  },

  # Thrown when the fan is driven at >50% but is not rotating
  EventName.fanMalfunction: {
    ET.PERMANENT: NormalPermanentAlert("Fan Malfunction", "Likely Hardware Issue"),
  },

  # Camera is not outputting frames
  EventName.cameraMalfunction: {
    ET.PERMANENT: camera_malfunction_alert,
    ET.SOFT_DISABLE: soft_disable_alert("Camera Malfunction"),
    ET.NO_ENTRY: NoEntryAlert("Camera Malfunction: Reboot Your Device"),
  },
  # Camera framerate too low
  EventName.cameraFrameRate: {
    ET.PERMANENT: NormalPermanentAlert("Camera Frame Rate Low", "Reboot your Device"),
    ET.SOFT_DISABLE: soft_disable_alert("Camera Frame Rate Low"),
    ET.NO_ENTRY: NoEntryAlert("Camera Frame Rate Low: Reboot Your Device"),
  },

  # Unused

  EventName.locationdTemporaryError: {
    ET.NO_ENTRY: NoEntryAlert("locationd Temporary Error"),
    ET.SOFT_DISABLE: soft_disable_alert("locationd Temporary Error"),
  },

  EventName.locationdPermanentError: {
    ET.NO_ENTRY: NoEntryAlert("locationd Permanent Error"),
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("locationd Permanent Error"),
    ET.PERMANENT: NormalPermanentAlert("locationd Permanent Error"),
  },

  # openpilot tries to learn certain parameters about your car by observing
  # how the car behaves to steering inputs from both human and openpilot driving.
  # This includes:
  # - steer ratio: gear ratio of the steering rack. Steering angle divided by tire angle
  # - tire stiffness: how much grip your tires have
  # - angle offset: most steering angle sensors are offset and measure a non zero angle when driving straight
  # This alert is thrown when any of these values exceed a sanity check. This can be caused by
  # bad alignment or bad sensor data. If this happens consistently consider creating an issue on GitHub
  EventName.paramsdTemporaryError: {
    ET.NO_ENTRY: paramsd_invalid_alert,
    ET.SOFT_DISABLE: soft_disable_alert("paramsd Temporary Error"),
  },

  EventName.paramsdPermanentError: {
    ET.NO_ENTRY: NoEntryAlert("paramsd Permanent Error"),
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("paramsd Permanent Error"),
    ET.PERMANENT: NormalPermanentAlert("paramsd Permanent Error"),
  },

  # ********** events that affect controls state transitions **********

  EventName.pcmEnable: {
    ET.ENABLE: EngagementAlert(AudibleAlert.engage),
  },

  EventName.buttonEnable: {
    ET.ENABLE: EngagementAlert(AudibleAlert.engage),
  },

  EventName.pcmDisable: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
  },

  EventName.buttonCancel: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
    ET.NO_ENTRY: NoEntryAlert("Cancel Pressed"),
  },

  EventName.brakeHold: {
    ET.NO_ENTRY: NoEntryAlert("Auto Hold Active"),
    ET.WARNING: Alert(
      "Press Resume to Exit Brake Hold",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .2),
  },

  EventName.parkBrake: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
    ET.NO_ENTRY: NoEntryAlert("Parking Brake Engaged"),
  },

  EventName.pedalPressed: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
    ET.NO_ENTRY: NoEntryAlert("Pedal Pressed",
                              visual_alert=VisualAlert.brakePressed),
  },

  EventName.steerDisengage: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
    ET.NO_ENTRY: NoEntryAlert("Steering Pressed"),
  },

  EventName.preEnableStandstill: {
    ET.PRE_ENABLE: Alert(
      "Release Brake to Engage",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, .1, creation_delay=1.),
  },

  EventName.gasPressedOverride: {
    ET.OVERRIDE_LONGITUDINAL: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, .1),
  },

  EventName.steerOverride: {
    ET.OVERRIDE_LATERAL: Alert(
      "",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, .1),
  },

  EventName.wrongCarMode: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
    ET.NO_ENTRY: wrong_car_mode_alert,
  },

  EventName.resumeBlocked: {
    ET.NO_ENTRY: NoEntryAlert("Press Set to Engage"),
  },

  EventName.wrongCruiseMode: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage),
    ET.NO_ENTRY: NoEntryAlert("Adaptive Cruise Disabled"),
  },

  EventName.steerTempUnavailable: {
    ET.SOFT_DISABLE: soft_disable_alert("Steering Assist Temporarily Unavailable"),
    ET.NO_ENTRY: NoEntryAlert("Steering Temporarily Unavailable"),
  },

  EventName.steerTimeLimit: {
    ET.SOFT_DISABLE: soft_disable_alert("Vehicle Steering Time Limit"),
    ET.NO_ENTRY: NoEntryAlert("Vehicle Steering Time Limit"),
  },

  EventName.outOfSpace: {
    ET.PERMANENT: out_of_space_alert,
    ET.NO_ENTRY: NoEntryAlert("Out of Storage"),
  },

  EventName.belowEngageSpeed: {
    ET.NO_ENTRY: below_engage_speed_alert,
  },

  EventName.sensorDataInvalid: {
    ET.PERMANENT: Alert(
      "Sensor Data Invalid",
      "Possible Hardware Issue",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOWER, VisualAlert.none, AudibleAlert.none, .2, creation_delay=1.),
    ET.NO_ENTRY: NoEntryAlert("Sensor Data Invalid"),
    ET.SOFT_DISABLE: soft_disable_alert("Sensor Data Invalid"),
  },

  EventName.noGps: {
  },

  EventName.tooDistracted: {
    ET.NO_ENTRY: NoEntryAlert("Distraction Level Too High"),
  },

  EventName.excessiveActuation: {
    ET.SOFT_DISABLE: soft_disable_alert("Excessive Actuation"),
    ET.NO_ENTRY: NoEntryAlert("Excessive Actuation"),
  },

  EventName.overheat: {
    ET.PERMANENT: overheat_alert,
    ET.SOFT_DISABLE: soft_disable_alert("System Overheated"),
    ET.NO_ENTRY: NoEntryAlert("System Overheated"),
  },

  EventName.wrongGear: {
    ET.USER_DISABLE: EngagementAlert(AudibleAlert.disengage), #carrot
    #ET.SOFT_DISABLE: user_soft_disable_alert("Gear not D"),
    ET.NO_ENTRY: NoEntryAlert("Gear not D"),
  },

  # This alert is thrown when the calibration angles are outside of the acceptable range.
  # For example if the device is pointed too much to the left or the right.
  # Usually this can only be solved by removing the mount from the windshield completely,
  # and attaching while making sure the device is pointed straight forward and is level.
  # See https://comma.ai/setup for more information
  EventName.calibrationInvalid: {
    ET.PERMANENT: calibration_invalid_alert,
    ET.SOFT_DISABLE: soft_disable_alert("Calibration Invalid: Remount Device & Recalibrate"),
    ET.NO_ENTRY: NoEntryAlert("Calibration Invalid: Remount Device & Recalibrate"),
  },

  EventName.calibrationIncomplete: {
    ET.PERMANENT: calibration_incomplete_alert,
    ET.SOFT_DISABLE: soft_disable_alert("Calibration Incomplete"),
    ET.NO_ENTRY: NoEntryAlert("Calibration in Progress"),
  },

  EventName.calibrationRecalibrating: {
    ET.PERMANENT: calibration_incomplete_alert,
    ET.SOFT_DISABLE: soft_disable_alert("Device Remount Detected: Recalibrating"),
    ET.NO_ENTRY: NoEntryAlert("Remount Detected: Recalibrating"),
  },

  EventName.doorOpen: {
    ET.SOFT_DISABLE: user_soft_disable_alert("Door Open"),
    ET.NO_ENTRY: NoEntryAlert("Door Open"),
  },

  EventName.seatbeltNotLatched: {
    ET.SOFT_DISABLE: user_soft_disable_alert("Seatbelt Unlatched"),
    ET.NO_ENTRY: NoEntryAlert("Seatbelt Unlatched"),
  },

  EventName.espDisabled: {
    ET.SOFT_DISABLE: soft_disable_alert("Electronic Stability Control Disabled"),
    ET.NO_ENTRY: NoEntryAlert("Electronic Stability Control Disabled"),
  },

  EventName.lowBattery: {
    ET.SOFT_DISABLE: soft_disable_alert("Low Battery"),
    ET.NO_ENTRY: NoEntryAlert("Low Battery"),
  },

  # Different openpilot services communicate between each other at a certain
  # interval. If communication does not follow the regular schedule this alert
  # is thrown. This can mean a service crashed, did not broadcast a message for
  # ten times the regular interval, or the average interval is more than 10% too high.
  EventName.commIssue: {
    ET.SOFT_DISABLE: soft_disable_alert("Communication Issue Between Processes"),
    ET.NO_ENTRY: comm_issue_alert,
  },
  EventName.commIssueAvgFreq: {
    ET.SOFT_DISABLE: soft_disable_alert("Low Communication Rate Between Processes"),
    ET.NO_ENTRY: NoEntryAlert("Low Communication Rate Between Processes"),
  },

  EventName.selfdrivedLagging: {
    ET.SOFT_DISABLE: soft_disable_alert("System Lagging"),
    ET.NO_ENTRY: NoEntryAlert("Selfdrive Process Lagging: Reboot Your Device"),
  },

  # Thrown when manager detects a service exited unexpectedly while driving
  EventName.processNotRunning: {
    ET.NO_ENTRY: process_not_running_alert,
    ET.SOFT_DISABLE: soft_disable_alert("Process Not Running"),
  },

  EventName.radarFault: {
    ET.SOFT_DISABLE: soft_disable_alert("Radar Error: Restart the Car"),
    ET.NO_ENTRY: NoEntryAlert("Radar Error: Restart the Car"),
  },

  EventName.radarTempUnavailable: {
    ET.SOFT_DISABLE: soft_disable_alert("Radar Temporarily Unavailable"),
    ET.NO_ENTRY: NoEntryAlert("Radar Temporarily Unavailable"),
  },

  # Every frame from the camera should be processed by the model. If modeld
  # is not processing frames fast enough they have to be dropped. This alert is
  # thrown when over 20% of frames are dropped.
  EventName.modeldLagging: {
    ET.SOFT_DISABLE: soft_disable_alert("Driving Model Lagging"),
    ET.NO_ENTRY: NoEntryAlert("Driving Model Lagging"),
    ET.PERMANENT: modeld_lagging_alert,
  },

  # Besides predicting the path, lane lines and lead car data the model also
  # predicts the current velocity and rotation speed of the car. If the model is
  # very uncertain about the current velocity while the car is moving, this
  # usually means the model has trouble understanding the scene. This is used
  # as a heuristic to warn the driver.
  EventName.posenetInvalid: {
    ET.SOFT_DISABLE: soft_disable_alert("Posenet Speed Invalid"),
    ET.NO_ENTRY: posenet_invalid_alert,
  },

  # When the localizer detects an acceleration of more than 40 m/s^2 (~4G) we
  # alert the driver the device might have fallen from the windshield.
  EventName.deviceFalling: {
    ET.SOFT_DISABLE: soft_disable_alert("Device Fell Off Mount"),
    ET.NO_ENTRY: NoEntryAlert("Device Fell Off Mount"),
  },

  EventName.lowMemory: {
    ET.SOFT_DISABLE: soft_disable_alert("Low Memory: Reboot Your Device"),
    ET.PERMANENT: low_memory_alert,
    ET.NO_ENTRY: NoEntryAlert("Low Memory: Reboot Your Device"),
  },

  EventName.accFaulted: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Cruise Fault: Restart the Car"),
    ET.PERMANENT: NormalPermanentAlert("Cruise Fault: Restart the car to engage"),
    ET.NO_ENTRY: NoEntryAlert("Cruise Fault: Restart the Car"),
  },

  EventName.espActive: {
    ET.SOFT_DISABLE: soft_disable_alert("Electronic Stability Control Active"),
    ET.NO_ENTRY: NoEntryAlert("Electronic Stability Control Active"),
  },

  EventName.controlsMismatch: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Controls Mismatch"),
    ET.NO_ENTRY: NoEntryAlert("Controls Mismatch"),
  },

  # Sometimes the USB stack on the device can get into a bad state
  # causing the connection to the panda to be lost
  EventName.usbError: {
    ET.SOFT_DISABLE: soft_disable_alert("USB Error: Reboot Your Device"),
    ET.PERMANENT: NormalPermanentAlert("USB Error: Reboot Your Device"),
    ET.NO_ENTRY: NoEntryAlert("USB Error: Reboot Your Device"),
  },

  # This alert can be thrown for the following reasons:
  # - No CAN data received at all
  # - CAN data is received, but some message are not received at the right frequency
  # If you're not writing a new car port, this is usually cause by faulty wiring
  EventName.canError: {
    ET.PERMANENT: car_parser_result,
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Unknown Vehicle Variant"),
    #ET.PERMANENT: Alert(
    # "Unknown Vehicle Variant",
    #  "",
    #  AlertStatus.normal, AlertSize.small,
    #  Priority.LOW, VisualAlert.none, AudibleAlert.none, 1., creation_delay=1.),
    ET.NO_ENTRY: NoEntryAlert("Unknown Vehicle Variant"),
  },

  EventName.canBusMissing: {
    ET.PERMANENT: car_parser_result,
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("CAN Bus Disconnected"),
    #ET.PERMANENT: Alert(
    #  "CAN Bus Disconnected: Likely Faulty Cable",
    #  "",
    #  AlertStatus.normal, AlertSize.small,
    #  Priority.LOW, VisualAlert.none, AudibleAlert.none, 1., creation_delay=1.),
    ET.NO_ENTRY: NoEntryAlert("CAN Bus Disconnected: Check Connections"),
  },

  EventName.steerUnavailable: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("LKAS Fault: Restart the Car"),
    # The first seconds only, engaged or not (always-on lateral has no immediate disable); then STEER_FAULT_QUIET_ALERT
    ET.PERMANENT: ImmediateDisableAlert("LKAS Fault: Restart the car to engage"),
    ET.NO_ENTRY: NoEntryAlert("LKAS Fault: Restart the Car"),
  },

  EventName.reverseGear: {
    ET.PERMANENT: Alert(
      "Reverse\nGear",
      "",
      AlertStatus.normal, AlertSize.none,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.reverseGear, .2, creation_delay=0.5),
    ET.SOFT_DISABLE: SoftDisableAlert("Reverse Gear"),
    ET.NO_ENTRY: NoEntryAlert("Reverse Gear"),
  },

  # On cars that use stock ACC the car can decide to cancel ACC for various reasons.
  # When this happens we can no long control the car so the user needs to be warned immediately.
  EventName.cruiseDisabled: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Cruise Is Off"),
  },

  # When the relay in the harness box opens the CAN bus between the LKAS camera
  # and the rest of the car is separated. When messages from the LKAS camera
  # are received on the car side this usually means the relay hasn't opened correctly
  # and this alert is thrown.
  EventName.relayMalfunction: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Harness Relay Malfunction"),
    ET.PERMANENT: NormalPermanentAlert("Harness Relay Malfunction", "Check Hardware"),
    ET.NO_ENTRY: NoEntryAlert("Harness Relay Malfunction"),
  },

  EventName.pandaCanFault: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("CAN Controller Fault"),
    ET.NO_ENTRY: NoEntryAlert("CAN Controller Fault: Check Connections"),
    ET.PERMANENT: NormalPermanentAlert("CAN Controller Fault: Check Connections"),
  },

  EventName.speedTooLow: {
    ET.IMMEDIATE_DISABLE: Alert(
      "openpilot Canceled",
      "Speed too low",
      AlertStatus.normal, AlertSize.mid,
      Priority.HIGH, VisualAlert.none, AudibleAlert.disengage, 3.),
  },

  # When the car is driving faster than most cars in the training data, the model outputs can be unpredictable.
  EventName.speedTooHigh: {
    ET.WARNING: Alert(
      "Speed Too High",
      "Model uncertain at this speed",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.HIGH, VisualAlert.steerRequired, AudibleAlert.promptRepeat, 4.),
    ET.NO_ENTRY: NoEntryAlert("Slow down to engage"),
  },

  EventName.vehicleSensorsInvalid: {
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Vehicle Sensors Invalid"),
    ET.PERMANENT: NormalPermanentAlert("Vehicle Sensors Calibrating", "Drive to Calibrate"),
    ET.NO_ENTRY: NoEntryAlert("Vehicle Sensors Calibrating"),
  },

  EventName.personalityChanged: {
    ET.WARNING: personality_changed_alert,
  },

  EventName.userBookmark: {
    ET.PERMANENT: NormalPermanentAlert("Bookmark Saved", duration=2.5, audible_alert=AudibleAlert.prompt),
  },

  EventName.audioFeedback: {
    ET.PERMANENT: audio_feedback_alert,
  },

  EventName.softHold: {
    ET.WARNING: Alert(
      "SoftHold",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .1),
  },
  EventName.trafficStopping: {
    ET.WARNING: Alert(
      "정지합니다",
      "전방 신호 감지됨.",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, 2.),
  },
  EventName.audioPrompt: {
     ET.WARNING: EngagementAlert(AudibleAlert.prompt),
  },
  EventName.radarCutin: {
    ET.WARNING: Alert(
      "끼어드는 차량 감지",
      "전방 차량을 확인하세요",
      AlertStatus.normal, AlertSize.small,
      Priority.LOWER, VisualAlert.none, AudibleAlert.radarCutin, 2.),
  },
  EventName.phoneLeadClosing: {
    ET.WARNING: Alert(
      "전방 주의",
      "전방 차량과 접근중",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.none, AudibleAlert.prompt, 2.),
  },
  EventName.radarStationaryLead: {
    ET.WARNING: Alert(
      "전방 물체 주의", "전방을 확인하고 감속을 준비하세요",
      AlertStatus.normal, AlertSize.mid,
      Priority.HIGH, VisualAlert.none, AudibleAlert.prompt, 2.),
  },
  EventName.audioRefuse: {
     ET.WARNING: EngagementAlert(AudibleAlert.refuse),
  },
  EventName.stopStop: {
     ET.WARNING: EngagementAlert(AudibleAlert.stopStop),
  },
  EventName.audioLaneChange: {
     ET.WARNING: EngagementAlert(AudibleAlert.laneChange),
  },
  EventName.audioTurn: {
     ET.WARNING: EngagementAlert(AudibleAlert.audioTurn),
  },
  # Silent: the high beep came with nothing on screen, mostly while slowing for a light that
  # turned green, and drivers could not tell what it was. Kept for logs; the start/stop
  # decision in carrot_functions does not depend on this alert.
  EventName.trafficSignGreen: {},
  EventName.trafficSignChanged: {
    ET.WARNING: Alert(
      "신호가바뀌었어요.",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.trafficSignChanged, 1.),
  },
  EventName.turningLeft: {
    ET.WARNING: Alert(
      "Turning Left",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .1),
  },

  EventName.turningRight: {
    ET.WARNING: Alert(
      "Turning Right",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .1),
  },
  EventName.audio1: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio1),
  },
  EventName.audio2: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio2),
  },
  EventName.audio3: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio3),
  },
  EventName.audio4: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio4),
  },
  EventName.audio5: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio5),
  },
  EventName.audio6: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio6),
  },
  EventName.audio7: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio7),
  },
  EventName.audio8: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio8),
  },
  EventName.audio9: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio9),
  },
  EventName.audio10: {
     ET.WARNING: EngagementAlert(AudibleAlert.audio10),
  },
  EventName.audio0: {
     ET.WARNING: EngagementAlert(AudibleAlert.longDisengaged),
  },
  EventName.torqueNNLoad: {
    ET.PERMANENT: torque_nn_load_alert,
  },
  # modeld is switching the internal driving model selected in the carrot web while driving, or the new model's
  # history is still filling (modeld.LiveSwitch). Only engagement is refused; unlike selfdriveInitializing it does not
  # stop card from sending the car's control messages.
  EventName.internalModelSwitching: {
    ET.NO_ENTRY: NoEntryAlert("주행 모델 바꾸는 중"),
  },

  # GM: the EPS refused lateral (PSCMStatus LKATorqueDeliveredStatus 2) and openpilot waits before requesting it again
  # (controls/lib/eps_fault_hold.py). Shown from the refusal until the EPS takes a request (car_specific.py), so it stays
  # up while the EPS keeps refusing. Permanent so it also shows with AlwaysLateral and nothing engaged; silent, and not a
  # temporary steering fault, so it neither shortens the existing fault alert's delay nor touches its soft disable.
  EventName.steerRetryHold: {
    ET.PERMANENT: NormalPermanentAlert("조향 보조 대기", "EPS 재요청 대기 중"),
  },

  # GM Traverse: the EBCM has not verified its yaw and lateral sensors since ignition (carState.lateralSensorsNotReady,
  # opendbc gm/lateral_sensors.py) and the EPS would refuse every request, so controlsd sends none. Shown from when
  # lateral would have started until the sensors are ready (car_specific.py), usually within a minute of driving off.
  # Permanent and silent like steerRetryHold, which it replaces meanwhile.
  EventName.steerSensorsWaiting: {
    ET.PERMANENT: NormalPermanentAlert("조향 보조 대기", "차량 센서 확인 중"),
  },

  # GM Malibu ASCM harness on openpilot longitudinal: the ASCM marked its own speed and yaw rate invalid (opendbc
  # gm/ascm_fault.py). Its stock ACC, forward-collision alert and automatic braking stay off until restart while openpilot
  # keeps driving on the radar tracks. Permanent (also while not engaged), no entry or disengagement, and only for the
  # first 10 s (car_specific.py): any alert hides the DM face, the C4 top icons and the Navdy deceleration badge.
  # ascmFaultStart is the first second, with the one prompt, at LOWER so it never hides a LOW alert such as steerSaturated;
  # ascmFault is the silent rest at LOWEST so it never hides another permanent alert such as overheat.
  EventName.ascmFault: {
    ET.PERMANENT: Alert(
      "순정 전방경고·자동제동 꺼짐",
      "ASCM 고장 · 시동을 다시 걸면 복구",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.none, 0.2),
  },
  EventName.ascmFaultStart: {
    ET.PERMANENT: Alert(
      "순정 전방경고·자동제동 꺼짐",
      "ASCM 고장 · 시동을 다시 걸면 복구",
      AlertStatus.normal, AlertSize.mid,
      Priority.LOWER, VisualAlert.none, AudibleAlert.prompt, 0.2),
  },

  # the minimum-distance clamp's laneless correction pushing the car off a line (controlsState.clampSteerActive): a
  # short ding once when it starts (soundd plays a sound when the alert's sound changes), shown while it lasts
  EventName.clampSteerActive: {
    ET.PERMANENT: Alert(
      "클램프 조향 보정 작동",
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOWEST, VisualAlert.none, AudibleAlert.prompt, 0.2),
  },
  EventName.updateRebootRequired: {
    ET.PERMANENT: Alert(
      "Reboot to Apply Update",
      "Park safely before rebooting your device",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 8.0),
  },

}
if HARDWARE.get_device_type() == 'mici':
  EVENTS.update({
    EventName.driverDistracted1: {
      ET.PERMANENT: Alert(
        "Pay Attention",
        "",
        AlertStatus.normal, AlertSize.small,
        Priority.LOW, VisualAlert.none, AudibleAlert.none, 2),
    },
    EventName.driverDistracted2: {
      ET.PERMANENT: Alert(
        "Pay Attention",
        "Driver Distracted",
        AlertStatus.userPrompt, AlertSize.mid,
        Priority.MID, VisualAlert.steerRequired, AudibleAlert.promptDistracted, 1),
    },
    EventName.resumeRequired: {
      ET.WARNING: Alert(
        "Press Resume",
        "",
        AlertStatus.userPrompt, AlertSize.small,
        Priority.LOW, VisualAlert.none, AudibleAlert.none, .2),
    },
    EventName.preLaneChangeLeft: {
      ET.WARNING: Alert(
        "Steer Left",
        "Confirm Lane Change",
        AlertStatus.normal, AlertSize.mid,
        Priority.LOW, VisualAlert.none, AudibleAlert.none, .1),
    },
    EventName.preLaneChangeRight: {
      ET.WARNING: Alert(
        "Steer Right",
        "Confirm Lane Change",
        AlertStatus.normal, AlertSize.mid,
        Priority.LOW, VisualAlert.none, AudibleAlert.none, .1),
    },
    EventName.laneChangeBlocked: {
      ET.WARNING: Alert(
        "Car in Blindspot",
        "",
        AlertStatus.userPrompt, AlertSize.small,
        Priority.LOW, VisualAlert.none, AudibleAlert.prompt, .1),
    },
    EventName.steerSaturated: {
      ET.WARNING: Alert(
        "take control",
        "turn exceeds limit",
        AlertStatus.userPrompt, AlertSize.mid,
        Priority.LOW, VisualAlert.steerRequired, AudibleAlert.promptRepeat, 2.),
    },
    EventName.calibrationIncomplete: {
      ET.PERMANENT: calibration_incomplete_alert,
      ET.SOFT_DISABLE: soft_disable_alert("Calibration Incomplete"),
      ET.NO_ENTRY: NoEntryAlert("Calibrating"),
    },
    EventName.reverseGear: {
      ET.PERMANENT: Alert(
        "Reverse",
        "",
        AlertStatus.normal, AlertSize.full,
        Priority.LOWEST, VisualAlert.none, AudibleAlert.none, .2, creation_delay=0.5),
      ET.USER_DISABLE: ImmediateDisableAlert("Reverse"),
      ET.NO_ENTRY: NoEntryAlert("Reverse"),
    },
  })


if __name__ == '__main__':
  # print all alerts by type and priority
  from openpilot.cereal.services import SERVICE_LIST
  from collections import defaultdict

  event_names = {v: k for k, v in EventName.schema.enumerants.items()}
  alerts_by_type: dict[str, dict[Priority, list[str]]] = defaultdict(lambda: defaultdict(list))

  CP = car.CarParams.new_message()
  CS = car.CarState.new_message()
  sm = messaging.SubMaster(list(SERVICE_LIST.keys()))

  for i, alerts in EVENTS.items():
    for et, alert in alerts.items():
      if not isinstance(alert, Alert):
        alert = alert(CP, CS, sm, False, 1, log.LongitudinalPersonality.standard)
      alerts_by_type[et][alert.priority].append(event_names[i])

  all_alerts: dict[str, list[tuple[Priority, list[str]]]] = {}
  for et, priority_alerts in alerts_by_type.items():
    all_alerts[et] = sorted(priority_alerts.items(), key=lambda x: x[0], reverse=True)

  for status, evs in sorted(all_alerts.items(), key=lambda x: x[0]):
    print(f"**** {status} ****")
    for p, alert_list in evs:
      print(f"  {repr(p)}:")
      print("   ", ', '.join(alert_list), "\n")
