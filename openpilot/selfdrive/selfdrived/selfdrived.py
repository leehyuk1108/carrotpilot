#!/usr/bin/env python3
import os
import time

import openpilot.cereal.messaging as messaging

from openpilot.cereal import car, log
from msgq.visionipc import VisionIpcClient, VisionStreamType
from opendbc.safety import ALTERNATIVE_EXPERIENCE


from openpilot.common.control_io import ControlIO, Tuning
from openpilot.common.params import Params
from openpilot.common.impact_dashcam import ImpactDashcam
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper, DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.common.runtime_diagnostics import communication_snapshot
from openpilot.common.gps import get_gps_location_service

from openpilot.selfdrive.car.car_specific import CarSpecificEvents
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose
from openpilot.selfdrive.selfdrived.camera_config import get_camera_packets
from openpilot.selfdrive.selfdrived.events import Events, ET, EmptyAlert
from openpilot.selfdrive.selfdrived.always_lateral_notice import always_lateral_change
from openpilot.selfdrive.selfdrived.brake_response_alert import BrakeResponseAlert
from openpilot.selfdrive.selfdrived.fast_car_warning import FAST_CAR_DEFAULT_KPH, blind_spot_alerts, fast_car_side
from openpilot.selfdrive.selfdrived.low_speed_lane_alert import LowSpeedLaneAlert, gaps_ahead, line_gaps, wheel_curvature
from openpilot.selfdrive.selfdrived.pass_advisory import PassAdvisory
from openpilot.selfdrive.selfdrived.stop_depart_notice import StopDepartNotice, read_stop_depart_mode
from openpilot.selfdrive.selfdrived.helpers import ExcessiveActuationCheck
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.selfdrived.impact_detector import ImpactDetector
from openpilot.selfdrive.selfdrived.vehicle_faults import VehicleFaultMonitor
from openpilot.selfdrive.controls.lib.radar_only_warning import RadarOnlyWarning
from openpilot.selfdrive.controls.lib.upstream_long import uses_upstream_long
from openpilot.selfdrive.controls.lib.phone_forward_risk import PhoneForwardRisk
from openpilot.selfdrive.carrot.radar_motion.timing import front_radar_distance_delay_s
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager, set_offroad_alert
from openpilot.selfdrive.controls.lib.cutin_alert import (
  CutinAlertCandidate,
  CutinAlertTracker,
  promoted_cutin_candidates,
)

from openpilot.system.hardware import HARDWARE
from openpilot.system.manager.parked import read_state as read_parked_state
from openpilot.system.version import get_build_metadata

REPLAY = "REPLAY" in os.environ
SIMULATION = "SIMULATION" in os.environ
TESTING_CLOSET = "TESTING_CLOSET" in os.environ

LONGITUDINAL_PERSONALITY_MAP = {v: k for k, v in log.LongitudinalPersonality.schema.enumerants.items()}

ThermalStatus = log.DeviceState.ThermalStatus
State = log.SelfdriveState.OpenpilotState
PandaType = log.PandaState.PandaType
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
GearShifter = car.CarState.GearShifter
SafetyModel = car.CarParams.SafetyModel
AlertLevel = log.DriverMonitoringState.AlertLevel
MonitoringPolicy = log.DriverMonitoringState.MonitoringPolicy

IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)
MODEL_LANE_CHANGE_ALERT_S = 4.0   # "about to": the lamp may flash for longer


class SelfdriveD:
  def __init__(self, CP=None):
    self.params = Params()
    self.impact_dashcam = ImpactDashcam(self.params, Params("/dev/shm/params"))
    self.impact_detector = ImpactDetector()

    # Ensure the current branch is cached, otherwise the first cycle lags
    get_build_metadata()

    if CP is None:
      cloudlog.info("selfdrived is waiting for CarParams")
      self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
      cloudlog.info("selfdrived got CarParams")
    else:
      self.CP = CP

    self.car_events = CarSpecificEvents(self.CP)
    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None
    self.excessive_actuation_check = ExcessiveActuationCheck()
    self.excessive_actuation = self.params.get("Offroad_ExcessiveActuation") is not None

    # Setup sockets
    self.pm = messaging.PubMaster(['selfdriveState', 'onroadEvents'])

    self.gps_location_service = get_gps_location_service(self.params)
    self.gps_packets = [self.gps_location_service]
    self.sensor_packets = ["accelerometer", "gyroscope"]
    self.use_wide_camera = bool(self.params.get("UseWideCamera", return_default=True))
    self.camera_packets = get_camera_packets(self.use_wide_camera)

    # TODO: de-couple selfdrived with card/conflate on carState without introducing controls mismatches
    self.car_state_sock = messaging.sub_sock('carState', timeout=20)

    # Optional advisory input must not become a controls-readiness dependency.
    ignore = self.sensor_packets + self.gps_packets + ['alertDebug', 'liveTracks']
    if SIMULATION:
      ignore += ['driverCameraState', 'managerState']
    if self.CP.notCar or SIMULATION:
      ignore += ['driverMonitoringState']

    if REPLAY:
      # no vipc in replay will make them ignored anyways
      ignore += ['roadCameraState']
      if self.use_wide_camera:
        ignore += ['wideRoadCameraState']
    self.sm = messaging.SubMaster(['deviceState', 'pandaStates', 'peripheralState', 'modelV2', 'liveCalibration',
                                   'carOutput', 'driverMonitoringState', 'longitudinalPlan', 'livePose', # 'liveDelay',
                                   'managerState', 'liveParameters', 'radarState', 'liveTracks', 'liveTorqueParameters',
                                   'carrotMan',
                                   'controlsState', 'carControl', 'driverAssistance', 'alertDebug', 'userBookmark', 'audioFeedback'] + \
                                   self.camera_packets + self.sensor_packets + self.gps_packets,
                                  ignore_alive=ignore, ignore_avg_freq=ignore,
                                  ignore_valid=ignore, frequency=int(1/DT_CTRL))

    # read params
    self.is_metric = self.params.get_bool("IsMetric")
    self.is_ldw_enabled = self.params.get_bool("IsLdwEnabled")
    self.fast_car_warn_kph = self.read_fast_car_warn_param()
    self.stop_depart_mode = read_stop_depart_mode(self.params)

    car_recognized = self.CP.brand != 'mock'

    # cleanup old params
    if not self.CP.alphaLongitudinalAvailable:
      self.params.remove("AlphaLongitudinalEnabled")
    if not self.CP.openpilotLongitudinalControl:
      self.params.remove("ExperimentalMode")

    self.CS_prev = car.CarState.new_message()
    self.AM = AlertManager()
    self.events = Events()

    self.initialized = False
    self.enabled = False
    self.active = False
    self.mismatch_counter = 0
    self.vehicle_fault_monitor = VehicleFaultMonitor() if uses_upstream_long(self.CP) else None
    self.cruise_mismatch_counter = 0
    self.last_steering_pressed_frame = 0
    self.distance_traveled = 0
    self.last_functional_fan_frame = 0
    self.events_prev = []
    self.logged_comm_issue = None
    self.not_running_prev = None
    self._manager_frame = -1
    self._not_running = set()
    self.experimental_mode = False
    self.personality = self.read_personality_param()
    self.recalibrating_seen = False
    self.dm_lockout_set = self.params.get_bool("DriverTooDistracted")
    self.cutin_audio_tracker = CutinAlertTracker()
    self.radar_only_warning = RadarOnlyWarning(front_radar_distance_delay_s(self.CP))
    self.phone_forward_risk = PhoneForwardRisk()
    self.car_state_time_s = 0.0
    # brake counts per m/s^2 and the delay were only checked on the Traverse
    self.brake_response = BrakeResponseAlert() if self.CP.carFingerprint == "CHEVROLET_TRAVERSE" and \
                                                  self.CP.openpilotLongitudinalControl else None
    self.pass_advisory = PassAdvisory() if self.CP.carFingerprint == "CHEVROLET_TRAVERSE" and HARDWARE.get_device_type() == "mici" else None
    self.dm_uncertain_alerted = False
    self.dm_disabled_prev = False
    self.update_reboot_alerted = False
    self.system_ready_alerted = False
    self.system_ready_since = None
    self.nnff_alerted = False
    self.big_model_loading = False
    self.big_model_active = False
    self.big_model_ready_t = 0.0
    self.internal_model_switching = False
    self.model_startup_complete = False
    self.state_machine = StateMachine()
    self.rk = Ratekeeper(100, print_delay_threshold=None)

    self.atc_type_last = ""
    self.atc_turn_start = 0
    self.atc_turn_direction = log.LaneChangeDirection.none
    self.auto_lane_change_last = "none"
    self.model_lane_change = ("none", 0.0)   # modelV2.meta.modelLaneChange, and since when
    self.always_lateral_on: bool | None = None  # last carState Always Lateral seen (None: none yet this run)
    self.stop_depart = StopDepartNotice()
    self.low_speed_lane = LowSpeedLaneAlert()


    # Remote access, maintenance and the optional display do not supply driving data.
    # Manager still logs their failures and restarts them.
    self.ignored_processes = {'jetson_maintenance', 'jetson_image', 'jetson_models', 'comma_remote', 'carrot_cluster', 'navdy_bridge', 'mapsd'}
    # Some comma three with NVMe experience dropouts mid-drive that crash loggerd.
    if HARDWARE.get_device_type() == 'tici' and os.path.exists('/dev/nvme0'):
      self.ignored_processes.add('loggerd')

    # Determine startup event
    self.compile_now = False  # Compile now (system/manager/parked.py): the driving models are stopped on purpose
    self.after_compile_now = False  # compile now ran this drive: InternalModelSwitching is its restart's block
    self.startup_event = EventName.startup #if build_metadata.openpilot.comma_remote and build_metadata.tested_channel else EventName.startupMaster
    if HARDWARE.get_device_type() == 'mici':
      self.startup_event = None
    if not car_recognized:
      self.startup_event = EventName.startupNoCar
    elif car_recognized and self.CP.passive:
      self.startup_event = EventName.startupNoControl
    elif self.CP.secOcRequired and not self.CP.secOcKeyAvailable:
      self.startup_event = EventName.startupNoSecOcKey

    if not car_recognized:
      self.events.add(EventName.carUnrecognized, static=True)
      set_offroad_alert("Offroad_CarUnrecognized", True)
    elif self.CP.passive:
      self.events.add(EventName.dashcamMode, static=True)

  def _update_phone_forward_risk(self, CS):
    if self.phone_forward_risk.update_live(
      self.car_state_time_s if REPLAY else time.monotonic(), CS, self.sm,
      self.initialized and not self.CP.passive and not self.CP.notCar,
      car_state_time_s=self.car_state_time_s,
    ):
      self.events.add(EventName.phoneLeadClosing)

  def _big_model_settling(self) -> bool:
    """Allow modeld to settle after eGPU startup or runtime fallback."""
    loading = self.params.get_bool("UsbGpuLoading")
    active = self.params.get_bool("UsbGpuActive")

    if (self.big_model_loading and not loading) or (self.big_model_active and not active):
      self.big_model_ready_t = time.monotonic()

    self.big_model_loading = loading
    self.big_model_active = active
    return loading or time.monotonic() < self.big_model_ready_t + 5.0

  def update_events(self, CS):
    """Compute onroadEvents from carState"""

    self.events.clear()
    from openpilot.selfdrive.modeld.jetlink.link import fault_active
    if fault_active():
      self.events.add(EventName.commIssue)

    # Compile now (Carrot Web): the manager stopped the models and cameras for a compile in P (system/manager/parked.py).
    # Its state file (tmpfs) is read often enough to know before the stopped cameras count as dead (0.5 s); a missing or
    # stale file reads as not compiling.
    if self.sm.frame % int(0.2 / DT_CTRL) == 0:
      state = read_parked_state()
      self.compile_now = bool(state and state.get("compile_now"))
      self.after_compile_now = bool(state and state.get("after_compile_now"))
    if self.compile_now:
      self.events.add(EventName.compileNowActive)
    elif self.after_compile_now and self.internal_model_switching:
      # the restarted driving model's history is filling (modeld.LiveSwitch clears InternalModelSwitching after it)
      self.events.add(EventName.compileNowRestarting)

    if self.sm['controlsState'].lateralControlState.which() == 'debugState':
      self.events.add(EventName.joystickDebug)
      self.startup_event = None

    if self.sm.recv_frame['alertDebug'] > 0:
      self.events.add(EventName.longitudinalManeuver)
      self.startup_event = None

    # Add startup event
    if self.startup_event is not None:
      self.events.add(self.startup_event)
      self.startup_event = None

    # Don't add any more events if not initialized
    if not self.initialized:
      self.events.add(EventName.selfdriveInitializing)
      return

    self.update_reboot_alert()

    # Check for user bookmark press (bookmark button or end of LKAS button feedback)
    if self.sm.updated['userBookmark']:
      self.events.add(EventName.userBookmark)

    if self.sm.updated['audioFeedback']:
      self.events.add(EventName.audioFeedback)

    # Don't add any more events while in dashcam mode
    if self.CP.passive:
      return

    cutin_enabled = self.enabled and self.sm.valid['radarState']
    cutin_candidates = tuple(
      CutinAlertCandidate(
        int(lead.radarTrackId),
        float(lead.dRel),
        float(lead.yRel),
        float(lead.vRel),
      )
      for lead in self.sm['radarState'].leadsCutIn
    ) if cutin_enabled else ()
    lead_two = self.sm['radarState'].leadTwo
    promoted_lead = CutinAlertCandidate(
      int(lead_two.radarTrackId),
      float(lead_two.dRel),
      float(lead_two.yRel),
      float(lead_two.vRel),
    ) if cutin_enabled and lead_two.status else None
    promoted_cutins = promoted_cutin_candidates(cutin_candidates, promoted_lead)
    cutin_alert = self.cutin_audio_tracker.update(promoted_cutins, cutin_enabled)
    if cutin_alert:
      self.events.add(EventName.radarCutin)

    if self.radar_only_warning.update_live(
      self.car_state_time_s if REPLAY else time.monotonic(), CS, self.sm,
      self.enabled and self.CP.openpilotLongitudinalControl,
    ):
      self.events.add(EventName.radarStationaryLead)

    # Block resume if cruise never previously enabled
    resume_pressed = any(be.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for be in CS.buttonEvents)
    if not self.CP.pcmCruise and CS.vCruise > 250 and resume_pressed:
      self.events.add(EventName.resumeBlocked)

    # Handle DM
    dm_disabled = self.sm['driverMonitoringState'].dm2Disabled
    if dm_disabled and not self.dm_disabled_prev:
      set_offroad_alert("Offroad_DriverMonitoringUncertain", False)
      self.dm_uncertain_alerted = False
    self.dm_disabled_prev = dm_disabled
    if not self.CP.notCar and not dm_disabled:
      # Camera availability silently selects vision or interaction monitoring.
      # Actual attention warnings, lockout and service-health checks still apply.
      self.update_dm_lockout()
      # No entry conditions
      if self.sm['driverMonitoringState'].lockout or self.sm['driverMonitoringState'].alwaysOnLockout:
        self.events.add(EventName.tooDistracted)
      # Alerts
      # _has: reading an unset struct through a message builder would create it.
      vision_state = self.sm['driverMonitoringState'].visionPolicyState
      if self.sm.updated['driverMonitoringState'] and self.sm['driverMonitoringState'].alertLevel == AlertLevel.none and \
         vision_state._has('alwaysOnSleep') and vision_state.alwaysOnSleep.warning:
        self.events.add(EventName.sleepWarning)
      vision_dm = self.sm['driverMonitoringState'].activePolicy == MonitoringPolicy.vision
      if self.sm['driverMonitoringState'].alertLevel == AlertLevel.one:
        self.events.add(EventName.driverDistracted1 if vision_dm else EventName.driverUnresponsive1)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.two:
        self.events.add(EventName.driverDistracted2 if vision_dm else EventName.driverUnresponsive2)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.three:
        self.events.add(EventName.driverDistracted3 if vision_dm else EventName.driverUnresponsive3)
      # Warn consistent DM uncertainty
      if self.sm['driverMonitoringState'].visionPolicyState.uncertainOffroadAlertPercent >= 100 and not self.dm_uncertain_alerted:
        set_offroad_alert("Offroad_DriverMonitoringUncertain", True)
        self.dm_uncertain_alerted = True

    self._update_phone_forward_risk(CS)

    self.events.add_from_msg(self.sm['longitudinalPlan'].events)  ## carrot

    # Add car events, ignore if CAN isn't valid
    if CS.canValid:
      car_events = self.car_events.update(CS, self.CS_prev, self.sm['carControl']).to_msg()
      self.events.add_from_msg(car_events)

      if self.CP.notCar:
        # wait for everything to init first
        if self.sm.frame > int(2. / DT_CTRL) and self.initialized:
          # body always wants to enable
          self.events.add(EventName.pcmEnable)

      # Disable on rising edge of accelerator or brake. Also disable on brake when speed > 0
      # Enabling pedal disengagement takes effect immediately; disabling waits for new safety config.
      disengage_on_gas = self.params.get_bool("DisengageOnAccelerator") or not (
        self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.DISABLE_DISENGAGE_ON_GAS)
      if (CS.gasPressed and not self.CS_prev.gasPressed and disengage_on_gas) or \
        (CS.brakePressed and (not self.CS_prev.brakePressed or not CS.standstill)) or \
        (CS.regenBraking and (not self.CS_prev.regenBraking or not CS.standstill)):
        self.events.add(EventName.pedalPressed)

      if CS.latEnabled != self.CS_prev.latEnabled:
        self.events.add(EventName.audioPrompt)

    # Create events for temperature, disk space, and memory
    if self.sm['deviceState'].thermalStatus >= ThermalStatus.red:
      self.events.add(EventName.overheat)
    if self.sm['deviceState'].freeSpacePercent < 7 and not SIMULATION:
      self.events.add(EventName.outOfSpace)
    if self.sm['deviceState'].memoryUsagePercent > 90 and not SIMULATION:
      self.events.add(EventName.lowMemory)

    # Alert if fan isn't spinning for 5 seconds
    if self.sm['peripheralState'].pandaType != log.PandaState.PandaType.unknown:
      if self.sm['peripheralState'].fanSpeedRpm < 500 and self.sm['deviceState'].fanSpeedPercentDesired > 50:
        # allow enough time for the fan controller in the panda to recover from stalls
        if (self.sm.frame - self.last_functional_fan_frame) * DT_CTRL > 15.0:
          self.events.add(EventName.fanMalfunction)
      else:
        self.last_functional_fan_frame = self.sm.frame

    # Handle calibration status
    cal_status = self.sm['liveCalibration'].calStatus
    if cal_status != log.LiveCalibrationData.Status.calibrated:
      if cal_status == log.LiveCalibrationData.Status.uncalibrated:
        self.events.add(EventName.calibrationIncomplete)
      elif cal_status == log.LiveCalibrationData.Status.recalibrating:
        if not self.recalibrating_seen:
          set_offroad_alert("Offroad_Recalibration", True)
        self.recalibrating_seen = True
        self.events.add(EventName.calibrationRecalibrating)
      else:
        self.events.add(EventName.calibrationInvalid)

    # Lane departure warning
    if self.is_ldw_enabled and self.sm.valid['driverAssistance']:
      if self.sm['driverAssistance'].leftLaneDeparture or self.sm['driverAssistance'].rightLaneDeparture:
        self.events.add(EventName.ldw)

    if self.sm.updated['liveCalibration']:
      self.pose_calibrator.feed_live_calib(self.sm['liveCalibration'])
    if self.sm.updated['livePose']:
      device_pose = Pose.from_live_pose(self.sm['livePose'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_pose)

    if self.calibrated_pose is not None:
      excessive_actuation = self.excessive_actuation_check.update(self.sm, CS, self.calibrated_pose)
      if not self.excessive_actuation and excessive_actuation is not None:
        set_offroad_alert("Offroad_ExcessiveActuation", True, extra_text=str(excessive_actuation))
        self.excessive_actuation = True

    if self.excessive_actuation:
      self.events.add(EventName.excessiveActuation)
    # ******************************************************************************************

    if self.sm.alive['carrotMan']:
      atc_type = self.sm['carrotMan'].atcType
      if atc_type != self.atc_type_last:
        if "prepare" not in atc_type and "prepare" in self.atc_type_last: # fork left/right prepare -> fork left/right
          if "fork" in atc_type:
            self.events.add(EventName.audioLaneChange)
        elif "prepare" in atc_type:
          pass
        elif "turn" in atc_type and "turn" not in self.atc_type_last:   # fork left/right -> turn left/right
          self.events.add(EventName.audioTurn)
          _turn_dir = {"turn left": log.LaneChangeDirection.left, "turn right": log.LaneChangeDirection.right}.get(atc_type)
          if _turn_dir is not None:
            self.atc_turn_start = time.monotonic_ns()
            self.atc_turn_direction = _turn_dir
        self.atc_type_last = atc_type

    # A hold handed to the parking brake (display-only session from card, Traverse): a 4 s notice
    if CS.autoHoldSession.valid and CS.autoHoldSession.epbTransferred:
      self.events.add(EventName.autoHoldEpbTransferred)

    # Always Lateral turned on or off (a long cancel press in CancelButtonMode 2, or the steering allowance it needs):
    # a 3 s notice on the C4 and the Navdy banner (user request 2026-12-07). The first value seen sets the baseline.
    event, self.always_lateral_on = always_lateral_change(self.always_lateral_on, CS)
    if event is not None:
      self.events.add(event)

    # Stopped behind a lead that drives off, or at a red light that the model sees turn green: a 3 s notice, engaged or
    # not (user request 2026-12-11). Alert only; StopDepartAlert picks which.
    lead = self.sm['radarState'].leadOne
    event = self.stop_depart.update(
      DT_CTRL, mode=self.stop_depart_mode,
      stopped=bool(CS.standstill) and CS.gearShifter not in (GearShifter.park, GearShifter.reverse),
      gas=bool(CS.gasPressed), radar_ok=self.sm.valid['radarState'] and self.sm.alive['radarState'],
      lead_status=bool(lead.status), d_rel=float(lead.dRel), v_lead=float(lead.vLeadK),
      plan_ok=self.sm.valid['longitudinalPlan'] and self.sm.alive['longitudinalPlan'],
      traffic_state=int(self.sm['longitudinalPlan'].trafficState))
    if event is not None:
      self.events.add(event)

    # Blinker toward a car coming up fast from behind (GM 0x142 approach speed): alert only, engaged or not. A lane change
    # turned back for the change side's blind-spot signal (LaneChangeBsmAbort; the model flag names that side for 3 s
    # unless a new lane change or turn starts) replaces it for that side; a fast car the other way wins.
    fast_car = fast_car_side(CS, self.fast_car_warn_kph)
    posts = self.sm['modelV2'].meta.autoLaneChangePosts
    for name in blind_spot_alerts(self.sm['modelV2'].meta.laneChangeBsmAbort, fast_car[0] if fast_car else None):
      self.events.add(EventName.autoLaneChangePosts if name == "laneChangeBsmAbort" and posts else getattr(EventName, name))
    if posts and str(self.sm['modelV2'].meta.laneChangeBsmAbort) == "none":
      self.events.add(EventName.autoLaneChangePostsAhead)   # the change goes on

    # Below the minimum steering speed openpilot does not steer: hands off the wheel and drifting over a lane line, warn
    # (user request 2026-12-16; low_speed_lane_alert.py). Alert only.
    md = self.sm['modelV2']
    now = self.car_state_time_s if REPLAY else time.monotonic()
    if self.low_speed_lane.update(
        now,
        lat_expected=bool((self.active or CS.alwaysLateral) and CS.latEnabled),
        lat_active=bool(self.sm['carControl'].latActive), v_ego=float(CS.vEgo),
        min_steer_speed=float(self.CP.minSteerSpeed), standstill=bool(CS.standstill),
        drive=CS.gearShifter not in (GearShifter.park, GearShifter.reverse, GearShifter.neutral, GearShifter.unknown),
        blinker=bool(CS.leftBlinker or CS.rightBlinker), lane_change=md.meta.laneChangeState != LaneChangeState.off,
        steering_pressed=bool(CS.steeringPressed),
        model_ok=self.sm.valid['modelV2'] and self.sm.alive['modelV2'] and self.sm.recv_frame['modelV2'] > 0,
        model_age=now - self.sm.logMonoTime['modelV2'] * 1e-9,
        gaps=line_gaps(md.laneLines, md.laneLineProbs), a_ego=float(CS.aEgo),
        ahead=lambda distances: gaps_ahead(md.laneLines, md.laneLineStds, distances, wheel_curvature(self.CP, CS, self.sm))):
      self.events.add(EventName.lowSpeedLaneDeparture)

    # The friction brake is asked for and the car does not slow down: tell the driver to brake (user request 2026-12-22;
    # brake_response_alert.py). Alert only.
    if self.brake_response is not None:
      cc = self.sm['carControl']
      was_on = self.brake_response.on
      brake = float(self.sm['carOutput'].actuatorsOutput.brake)
      if self.brake_response.update(
          now, controlling=bool(self.enabled and cc.longActive),
          fresh=bool(CS.canValid and all(self.sm.alive[s] and self.sm.valid[s] for s in ('carOutput', 'carControl'))),
          brake=brake, a_ego=float(CS.aEgo), v_ego=float(CS.vEgo), standstill=bool(CS.standstill),
          pedal_pressed=bool(CS.brakePressed or CS.gasPressed),
          pitch=float(cc.orientationNED[1]) if len(cc.orientationNED) > 1 else 0.0):
        self.events.add(EventName.brakeNoResponse)
        if not was_on:
          cloudlog.event("brakeNoResponse", brake=brake, aEgo=float(CS.aEgo), vEgo=float(CS.vEgo), error=True)

    # Handle lane change
    own = str(self.sm['modelV2'].meta.modelLaneChange) if self.sm.alive['modelV2'] else "none"   # the model goes over on its own
    if own != self.model_lane_change[0]:
      self.model_lane_change = (own, time.monotonic())
    if own != "none" and time.monotonic() - self.model_lane_change[1] < MODEL_LANE_CHANGE_ALERT_S:
      self.events.add(EventName.modelLaneChange)
    auto_lane_change = str(self.sm['modelV2'].meta.autoLaneChange)
    if auto_lane_change not in ("none", self.auto_lane_change_last):
      self.events.add(EventName.audioLaneChange)
    self.auto_lane_change_last = auto_lane_change
    if auto_lane_change != "none":
      # AutoTurnControl 4 has asked for this one: not the driver who has to steer into it
      self.events.add(EventName.autoLaneChangeWaiting if self.sm['modelV2'].meta.autoLaneChangeWaits else EventName.autoLaneChange)
    elif self.sm['modelV2'].meta.laneChangeState == LaneChangeState.preLaneChange:
      direction = self.sm['modelV2'].meta.laneChangeDirection
      if (CS.leftBlindspot and direction == LaneChangeDirection.left) or \
         (CS.rightBlindspot and direction == LaneChangeDirection.right):
        self.events.add(EventName.laneChangeBlocked)
      else:
        if direction == LaneChangeDirection.left:
          self.events.add(EventName.preLaneChangeLeft)
        else:
          self.events.add(EventName.preLaneChangeRight)
    elif self.sm['modelV2'].meta.laneChangeState in (LaneChangeState.laneChangeStarting,
                                                    LaneChangeState.laneChangeFinishing):
      self.events.add(EventName.laneChange)

    # the minimum-distance clamp's laneless correction is on (controlsd decides, with its own cooldown); a stale or
    # invalid controlsState's last True is not a correction that is happening
    if self.sm.valid['controlsState'] and self.sm.alive['controlsState'] and self.sm['controlsState'].clampSteerActive:
      self.events.add(EventName.clampSteerActive)

    if self.vehicle_fault_monitor is not None and self.vehicle_fault_monitor.update_pandas(
        self.sm['pandaStates'], self.sm.logMonoTime['pandaStates'] * 1e-9,
        valid=self.sm.all_checks(['pandaStates'])):
      self.events.add(EventName.pandaCanFault)

    for i, pandaState in enumerate(self.sm['pandaStates']):
      # All pandas must match the list of safetyConfigs, and if outside this list, must be silent or noOutput
      if i < len(self.CP.safetyConfigs):
        safety_mismatch = pandaState.safetyModel != self.CP.safetyConfigs[i].safetyModel or \
                          pandaState.safetyParam != self.CP.safetyConfigs[i].safetyParam or \
                          pandaState.alternativeExperience != self.CP.alternativeExperience
      else:
        safety_mismatch = pandaState.safetyModel not in IGNORED_SAFETY_MODES
        safety_mismatch  = False #carrot

      # safety mismatch allows some time for pandad to set the safety mode and publish it back from panda
      if (safety_mismatch and self.sm.frame*DT_CTRL > 10.) or pandaState.safetyRxChecksInvalid or self.mismatch_counter >= 200:
        self.events.add(EventName.controlsMismatch)

      if log.PandaState.FaultType.relayMalfunction in pandaState.faults:
        self.events.add(EventName.relayMalfunction)

    # Handle HW and system malfunctions
    # Order is very intentional here. Be careful when modifying this.
    # All events here should at least have NO_ENTRY and SOFT_DISABLE.
    num_events = len(self.events)

    if self.sm.recv_frame['managerState'] != self._manager_frame:
      self._manager_frame = self.sm.recv_frame['managerState']
      self._not_running = {p.name for p in self.sm['managerState'].processes if not p.running and p.shouldBeRunning}
    not_running = self._not_running
    if self.sm.recv_frame['managerState'] and len(not_running):
      if not_running != self.not_running_prev:
        cloudlog.event("process_not_running", not_running=not_running, error=True)
      self.not_running_prev = not_running
    dm_fallback_processes = {'dmonitoringmodeld'} if (self.sm.all_checks(['driverMonitoringState']) and
                            (self.sm['driverMonitoringState'].cameraUnavailable or
                             self.sm['driverMonitoringState'].dm2Disabled)) else set()
    if self.sm.recv_frame['managerState'] and (not_running - self.ignored_processes - dm_fallback_processes):
      self.events.add(EventName.processNotRunning)
    else:
      # Compile now stops the cameras on purpose. Engaging stays blocked until the restarted driving model has seen a
      # full history of their frames (internalModelSwitching).
      cameras_stopped = self.compile_now or (self.after_compile_now and self.internal_model_switching)
      if not SIMULATION and not self.rk.lagging and not cameras_stopped:
        if not self.sm.all_alive(self.camera_packets):
          self.events.add(EventName.cameraMalfunction)
        elif not self.sm.all_freq_ok(self.camera_packets):
          self.events.add(EventName.cameraFrameRate)
    if not REPLAY and self.rk.lagging:
      self.events.add(EventName.selfdrivedLagging)
    big_model_settling = self._big_model_settling()
    if self.sm.frame % 10 == 0:
      self.internal_model_switching = self.params.get_bool("InternalModelSwitching")
    if self.internal_model_switching:
      # modeld is loading an internal model selected while driving, or its history is still filling (modeld.LiveSwitch)
      self.events.add(EventName.internalModelSwitching)
    pose = self.sm['livePose']
    radar_errors = self.sm['radarState'].radarErrors
    model_inputs_ready = (self.sm.all_checks(['modelV2', 'radarState', 'livePose', 'liveCalibration',
                                             'liveParameters', 'longitudinalPlan', 'driverAssistance']) and
                          pose.inputsOK and pose.sensorsOK and pose.posenetOK)
    if self.enabled or model_inputs_ready:
      self.model_startup_complete = True
    startup_fault = (radar_errors.canError or radar_errors.radarFault or radar_errors.wrongConfig or
                     radar_errors.radarUnavailableTemporary or
                     (self.sm.seen['livePose'] and (not pose.sensorsOK or not pose.posenetOK)))
    model_starting = big_model_settling and not self.model_startup_complete and not startup_fault
    if model_starting and not model_inputs_ready:
      # The first model output precedes readiness of its downstream services.
      # Keep engagement blocked while they settle, without calling this a radar fault.
      self.events.add(EventName.selfdriveInitializing)
    if not self.sm.valid['radarState']:
      if self.sm['radarState'].radarErrors.canError:
        self.events.add(EventName.canError)
      elif self.sm['radarState'].radarErrors.radarUnavailableTemporary:
        self.events.add(EventName.radarTempUnavailable)
      elif self.sm['radarState'].radarErrors.radarFault or self.sm['radarState'].radarErrors.wrongConfig:
        self.events.add(EventName.radarFault)
      elif model_starting:
        if EventName.selfdriveInitializing not in self.events.names:
          self.events.add(EventName.selfdriveInitializing)
      else:
        # Aggregate input validity is independent of decoded radar hardware errors.
        self.events.add(EventName.commIssue)
    if not self.sm.valid['pandaStates']:
      self.events.add(EventName.usbError)
    if CS.canTimeout:
      self.events.add(EventName.canBusMissing)
    elif not CS.canValid:
      self.events.add(EventName.canError)

    # generic catch-all. ideally, a more specific event should be added above instead
    has_disable_events = self.events.contains(ET.NO_ENTRY) and (self.events.contains(ET.SOFT_DISABLE) or self.events.contains(ET.IMMEDIATE_DISABLE))
    no_system_errors = (not has_disable_events) or (len(self.events) == num_events)
    if not self.sm.all_checks() and no_system_errors and not model_starting:
      if not self.sm.all_alive():
        self.events.add(EventName.commIssue)
      elif not self.sm.all_freq_ok():
        self.events.add(EventName.commIssueAvgFreq)
      else:
        self.events.add(EventName.commIssue)

      logs = {
        'invalid': [s for s, valid in self.sm.valid.items() if not valid],
        'not_alive': [s for s, alive in self.sm.alive.items() if not alive],
        'not_freq_ok': [s for s, freq_ok in self.sm.freq_ok.items() if not freq_ok],
      }
      if logs != self.logged_comm_issue:
        services = list(dict.fromkeys(logs['not_freq_ok'] + logs['not_alive'] + logs['invalid'] +
                                      ['modelV2', 'driverAssistance', 'longitudinalPlan']))
        cloudlog.event("commIssue", error=True, **logs, timing=communication_snapshot(self.sm, services))
        self.logged_comm_issue = logs
    else:
      self.logged_comm_issue = None

    if not self.CP.notCar:
      # Defaults before the first message must not hide the actual startup failure.
      if self.sm.seen['livePose'] and not self.sm['livePose'].posenetOK:
        self.events.add(EventName.posenetInvalid)
      if self.sm.seen['livePose'] and not self.sm['livePose'].inputsOK:
        if model_starting and self.sm['livePose'].sensorsOK and self.sm['livePose'].posenetOK:
          if EventName.selfdriveInitializing not in self.events.names:
            self.events.add(EventName.selfdriveInitializing)
        else:
          self.events.add(EventName.locationdTemporaryError)
      if (self.sm.seen['liveParameters'] and not self.sm['liveParameters'].valid and cal_status == log.LiveCalibrationData.Status.calibrated
          and not TESTING_CLOSET and (not SIMULATION or REPLAY)):
        self.events.add(EventName.paramsdTemporaryError)

    # conservative HW alert. if the data or frequency are off, locationd will throw an error
    if any((self.sm.frame - self.sm.recv_frame[s])*DT_CTRL > 10. for s in self.sensor_packets):
      self.events.add(EventName.sensorDataInvalid)

    if not REPLAY:
      # Check for mismatch between openpilot and car's PCM
      #cruise_mismatch = CS.cruiseState.enabled and (not self.enabled or not self.CP.pcmCruise)
      cruise_mismatch = CS.cruiseState.enabled and not self.enabled
      self.cruise_mismatch_counter = self.cruise_mismatch_counter + 1 if cruise_mismatch else 0
      if self.cruise_mismatch_counter > int(6. / DT_CTRL):
        self.events.add(EventName.cruiseMismatch)

    # Send a "steering required alert" if saturation count has reached the limit
    if CS.steeringPressed:
      self.last_steering_pressed_frame = self.sm.frame
    recent_steer_pressed = (self.sm.frame - self.last_steering_pressed_frame)*DT_CTRL < 2.0
    controlstate = self.sm['controlsState']
    lac = getattr(controlstate.lateralControlState, controlstate.lateralControlState.which())
    if lac.active and not recent_steer_pressed and not self.CP.notCar:
      clipped_speed = max(CS.vEgo, 0.3)
      actual_lateral_accel = controlstate.curvature * (clipped_speed**2)
      desired_lateral_accel = self.sm['modelV2'].action.desiredCurvature * (clipped_speed**2)
      undershooting = abs(desired_lateral_accel) / abs(1e-3 + actual_lateral_accel) > 1.2
      turning = abs(desired_lateral_accel) > 1.0
      # TODO: lac.saturated includes speed and other checks, should be pulled out
      if undershooting and turning and lac.saturated:
        self.events.add(EventName.steerSaturated)

    # Check for FCW
    stock_long_is_braking = self.enabled and not self.CP.openpilotLongitudinalControl and CS.aEgo < -1.25
    model_fcw = self.sm['modelV2'].meta.hardBrakePredicted and not CS.brakePressed and not stock_long_is_braking
    planner_fcw = self.sm['longitudinalPlan'].fcw and self.enabled
    # Car events may already carry fcw (the GM Traverse stock camera FCW). A second copy in the
    # same frame restarts the alert, so it would outrank later takeover alerts of equal priority.
    if (planner_fcw or model_fcw) and not self.CP.notCar and EventName.fcw not in self.events.names:
      self.events.add(EventName.fcw)

    # TODO: fix simulator
    if not SIMULATION or REPLAY:
      # Not show in first 1.5 km to allow for driving out of garage. This event shows after 5 minutes
      gps_ok = self.sm.recv_frame[self.gps_location_service] > 0 and (self.sm.frame - self.sm.recv_frame[self.gps_location_service]) * DT_CTRL < 2.0
      if not gps_ok and self.sm['livePose'].inputsOK and (self.distance_traveled > 1500):
        if self.distance_traveled < 1600:
          self.events.add(EventName.noGps)
      #if gps_ok:
      #  self.distance_traveled = 0
      self.distance_traveled += abs(CS.vEgo) * DT_CTRL

      if self.sm['modelV2'].frameDropPerc > 20:
        self.events.add(EventName.modeldLagging)
    # decrement personality on distance button press
    #if self.CP.openpilotLongitudinalControl:
    #  if any(not be.pressed and be.type == ButtonType.gapAdjustCruise for be in CS.buttonEvents):
    #    self.personality = (self.personality - 1) % 3
    #    self.params.put_nonblocking('LongitudinalPersonality', str(self.personality))
    #    self.events.add(EventName.personalityChanged)

  def update_dm_lockout(self):
    # One writer persists both lock and release from fresh DM output. Otherwise
    # restarting DM after a parked reset would reload the old saved lockout.
    if not self.sm.all_checks(['driverMonitoringState']):
      return
    age = time.monotonic() - self.sm.logMonoTime['driverMonitoringState'] / 1e9
    if not 0 <= age < 0.25:
      return
    locked = self.sm['driverMonitoringState'].lockout
    if locked != self.dm_lockout_set:
      self.params.put_bool("DriverTooDistracted", locked)
      self.dm_lockout_set = locked

  def update_reboot_alert(self):
    # One NNFF-style notice per onroad session, after startup alerts finish.
    # Use the manager's fixed startup identity across ignition cycles.
    if (not REPLAY and not SIMULATION and not self.update_reboot_alerted
        and self.sm.frame * DT_CTRL >= 15.0 and self.sm.all_checks(['managerState'])
        and self.sm['managerState'].rebootRequired):
      self.events.add(EventName.updateRebootRequired)
      self.update_reboot_alerted = True

  def data_sample(self):
    car_state = messaging.recv_one(self.car_state_sock)
    CS = car_state.carState if car_state else self.CS_prev
    if car_state is not None:
      self.car_state_time_s = car_state.logMonoTime * 1e-9

    self.sm.update(0)

    if not self.initialized:
      all_valid = CS.canValid and self.sm.all_checks()
      # Leave room for model startup; healthy services can finish sooner.
      timed_out = self.sm.frame * DT_CTRL > 10.
      if all_valid or timed_out or (SIMULATION and not REPLAY):
        available_streams = VisionIpcClient.available_streams("camerad", block=False)
        if VisionStreamType.VISION_STREAM_ROAD not in available_streams:
          self.sm.ignore_alive.append('roadCameraState')
          self.sm.ignore_valid.append('roadCameraState')
        if self.use_wide_camera and VisionStreamType.VISION_STREAM_WIDE_ROAD not in available_streams:
          self.sm.ignore_alive.append('wideRoadCameraState')
          self.sm.ignore_valid.append('wideRoadCameraState')

        if REPLAY and any(ps.controlsAllowed for ps in self.sm['pandaStates']):
          self.state_machine.state = State.enabled

        self.initialized = True
        cloudlog.event(
          "selfdrived.initialized",
          dt=self.sm.frame*DT_CTRL,
          timeout=timed_out,
          canValid=CS.canValid,
          invalid=[s for s, valid in self.sm.valid.items() if not valid],
          not_alive=[s for s, alive in self.sm.alive.items() if not alive],
          not_freq_ok=[s for s, freq_ok in self.sm.freq_ok.items() if not freq_ok],
          error=True,
        )

    # When the panda and selfdrived do not agree on controls_allowed
    # we want to disengage openpilot. However the status from the panda goes through
    # another socket other than the CAN messages and one can arrive earlier than the other.
    # Therefore we allow a mismatch for two samples, then we trigger the disengagement.
    if not self.enabled:
      self.mismatch_counter = 0

    # All pandas not in silent mode must have controlsAllowed when openpilot is enabled
    if self.enabled and any(not ps.controlsAllowed for ps in self.sm['pandaStates']
           if ps.safetyModel not in IGNORED_SAFETY_MODES):
      self.mismatch_counter += 1

    return CS

  def update_system_ready_alert(self, CS):
    # Initialization can time out with unhealthy services. Require actual health
    # and engageability for half a second, then wait for existing alerts to clear.
    if self.system_ready_alerted or REPLAY or SIMULATION:
      return
    ready = (self.initialized and not self.CP.passive and self.sm['deviceState'].started
             and CS.canValid and not CS.canTimeout and self.sm.all_checks()
             and not self.events.contains(ET.NO_ENTRY))
    if not ready:
      self.system_ready_since = None
      return
    if self.system_ready_since is None:
      self.system_ready_since = self.sm.frame
    if (self.sm.frame - self.system_ready_since) * DT_CTRL < 0.5 or self.AM.current_alert is not EmptyAlert:
      return
    self.events.add(EventName.systemReady)
    self.update_alerts(CS)
    self.system_ready_alerted = True

  def update_nnff_alert(self, CS):
    # Retry after startup instead of losing the notice when initialization takes
    # longer than 5.5 seconds. Poll at 2 Hz, including a late model-name write.
    if self.nnff_alerted or self.sm.frame < 550 or self.sm.frame % 50:
      return
    if (not self.initialized or self.CP.passive or not self.sm['deviceState'].started
        or not CS.canValid or CS.canTimeout or not self.sm.all_checks()
        or self.events.contains(ET.NO_ENTRY) or self.AM.current_alert is not EmptyAlert):
      return
    if self.params.get("NNFFModelName") is None:
      return
    # Called after this frame's alert selection and readiness marker, so neither
    # an existing warning nor a new warning can consume the one-shot notice.
    self.events.add(EventName.torqueNNLoad)
    self.update_alerts(CS)
    self.nnff_alerted = True

  def update_impact_dashcam(self, CS):
    if REPLAY or SIMULATION or self.CP.notCar:
      return
    now = time.monotonic()
    trigger, quiet, accel = False, None, None
    if self.sm.updated['accelerometer']:
      sample = self.sm['accelerometer']
      pose = self.sm['livePose']
      calibration = self.sm['liveCalibration']
      valid = (self.sm.valid['accelerometer'] and self.sm.alive['accelerometer']
               and sample.which() == 'acceleration'
               and sample.source in (log.SensorEventData.SensorSource.lsm6ds3,
                                     log.SensorEventData.SensorSource.lsm6ds3trc)
               and self.sm.all_checks(['livePose', 'liveCalibration'])
               and pose.orientationNED.valid and pose.inputsOK and pose.sensorsOK
               and 0 <= now - pose.timestamp / 1e9 < 0.2
               and calibration.calStatus == log.LiveCalibrationData.Status.calibrated)
      orientation = [pose.orientationNED.x, pose.orientationNED.y, pose.orientationNED.z]
      trigger, quiet, accel = self.impact_detector.update(
        now=now, timestamp=sample.timestamp / 1e9,
        sensor=list(sample.acceleration.v) if sample.which() == 'acceleration' else [],
        orientation=orientation, calibration=list(calibration.rpyCalib), valid=valid)
    elif not self.sm.alive['accelerometer']:
      self.impact_detector.above = False
      quiet = False
    was_pending, was_committed = self.impact_dashcam.pending, self.impact_dashcam.committed
    try:
      self.impact_dashcam.update(now=now,
        allowed=self.initialized and not self.CP.passive and self.sm['deviceState'].started,
        trigger=trigger, quiet=quiet, details={'acceleration': accel, 'aEgo': CS.aEgo})
    except OSError:
      self.impact_dashcam.cancel()
      cloudlog.exception("Impact dashcam parameter write failed")
    if self.impact_dashcam.pending and not was_pending:
      cloudlog.warning(f"Impact suspected: acceleration={accel}, aEgo={CS.aEgo}")
    if self.impact_dashcam.committed and not was_committed:
      cloudlog.warning("Impact dashcam countdown completed; openpilot disabled, reboot requested")

  def update_alerts(self, CS):
    clear_event_types = set()
    if ET.WARNING not in self.state_machine.current_alert_types:
      clear_event_types.add(ET.WARNING)
    if self.enabled:
      clear_event_types.add(ET.NO_ENTRY)

    pers = LONGITUDINAL_PERSONALITY_MAP[self.personality]
    alerts = self.events.create_alerts(self.state_machine.current_alert_types, [self.CP, CS, self.sm, self.is_metric,
                                                                                self.state_machine.soft_disable_timer, pers])
    if not self.enabled and EventName.selfdriveInitializing in self.events.names:
      # Retain wrongGear in the state machine/logs, but explain the current
      # startup block when an early enable request also finds Park/Neutral.
      alerts = [a for a in alerts if a.alert_type != 'wrongGear/noEntry']
      self.AM.alerts.pop('wrongGear/noEntry', None)
    self.AM.add_many(self.sm.frame, alerts)
    self.AM.process_alerts(self.sm.frame, clear_event_types)

  def publish_selfdriveState(self, CS):
    # selfdriveState
    ss_msg = messaging.new_message('selfdriveState')
    ss_msg.valid = True
    ss = ss_msg.selfdriveState
    ss.enabled = self.enabled
    ss.active = self.active
    ss.state = self.state_machine.state
    ss.engageable = not self.events.contains(ET.NO_ENTRY)
    ss.experimentalMode = self.experimental_mode
    ss.personality = self.personality

    ss.alertText1 = self.AM.current_alert.alert_text_1
    ss.alertText2 = self.AM.current_alert.alert_text_2
    ss.alertSize = self.AM.current_alert.alert_size
    ss.alertStatus = self.AM.current_alert.alert_status
    ss.alertType = self.AM.current_alert.alert_type
    ss.alertSound = self.AM.current_alert.audible_alert
    ss.alertHudVisual = self.AM.current_alert.visual_alert

    ss.distanceTraveled = float(self.distance_traveled)
    ss.atcTurnStartMonoTime = self.atc_turn_start
    ss.atcTurnDirection = self.atc_turn_direction
    if self.pass_advisory is not None:
      self.pass_advisory.publish_check(ss, self.AM.current_alert)

    self.pm.send('selfdriveState', ss_msg)

    # onroadEvents - logged every second or on change
    if (self.sm.frame % int(1. / DT_CTRL) == 0) or (self.events.names != self.events_prev):
      ce_send = messaging.new_message('onroadEvents', len(self.events))
      ce_send.valid = True
      ce_send.onroadEvents = self.events.to_msg()
      self.pm.send('onroadEvents', ce_send)
    self.events_prev = self.events.names.copy()

  def step(self):
    CS = self.data_sample()
    self.update_impact_dashcam(CS)
    self.update_events(CS)
    if self.impact_dashcam.pending:
      self.events.add(EventName.impactDetected)
    if self.impact_dashcam.committed:
      self.events.add(EventName.impactDashcamReboot)
    if not self.CP.passive and self.initialized:
      self.enabled, self.active = self.state_machine.update(self.events)
    # Advisory events cannot participate in state transitions or request a maneuver.
    if self.pass_advisory is not None:
      try:
        self.pass_advisory.add_event(self, CS, self.car_state_time_s if REPLAY else time.monotonic())
      except Exception:
        self.pass_advisory = None
        cloudlog.exception("pass reminders disabled for this drive")
    self.update_alerts(CS)

    self.update_system_ready_alert(CS)
    self.update_nnff_alert(CS)

    self.publish_selfdriveState(CS)

    self.CS_prev = CS

  def read_fast_car_warn_param(self) -> int:
    try:
      value = self.params.get("LaneChangeFastCarWarn", return_default=True)
      return FAST_CAR_DEFAULT_KPH if value is None else int(value)
    except (ValueError, TypeError):
      return FAST_CAR_DEFAULT_KPH

  def read_personality_param(self):
    try:
      return int(self.params.get('LongitudinalPersonality'))
    except (ValueError, TypeError):
      return log.LongitudinalPersonality.standard

  def _refresh_params(self):
    self.is_metric = self.params.get_bool("IsMetric")
    self.experimental_mode = self.params.get_bool("ExperimentalMode") and self.CP.openpilotLongitudinalControl
    self.personality = self.read_personality_param()
    self.fast_car_warn_kph = self.read_fast_car_warn_param()
    self.stop_depart_mode = read_stop_depart_mode(self.params)

  def run(self):
    io = ControlIO()
    self.params = Tuning(io, self.params, live=('UsbGpuLoading', 'UsbGpuActive', 'DisengageOnAccelerator', 'InternalModelSwitching'))
    io.every(self._refresh_params, .1)
    io.start()
    try:
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      io.close()


def main():
  # Pair short 100Hz state/control work on core6, leaving core4 for planning
  # and radar preprocessing. Camerad remains SCHED_OTHER on the same core.
  config_realtime_process(6, Priority.CTRL_HIGH)
  s = SelfdriveD()
  s.run()

if __name__ == "__main__":
  main()
