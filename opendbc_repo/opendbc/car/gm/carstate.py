import math
import copy
from opendbc.can import CANDefine, CANParser
from openpilot.cereal import car
from openpilot.common.params import Params #kans
import numpy as np
from opendbc.car import Bus, DT_CTRL, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm import gmcan
from opendbc.car.gm.ascm_fault import AscmPathDataWatch, ascm_path_watch_supported
from opendbc.car.gm.cluster_speed import gm_bolt_cluster_ratio, gm_bolt_cluster_speed_from_raw_ms, \
  gm_cluster_cruise_speed_from_raw_ms, gm_malibu_cluster_speed_from_raw_ms, \
  MALIBU_CLUSTER_RATIO
from opendbc.car.gm.values import BOLT_CLUSTER_CAR, MALIBU_CLUSTER_CAR
from opendbc.car.gm.traverse_pedal import GAS_PRESSED_THRESHOLD as TRAVERSE_PEDAL_GAS_THRESHOLD, PEDAL_SENSOR_LEN, \
  REST_AVERAGE as TRAVERSE_PEDAL_REST_AVERAGE, \
  REST_ALPHA as TRAVERSE_PEDAL_REST_ALPHA
from opendbc.car.gm.manual_auto_hold import ManualAutoHold, manual_hold_supported
from opendbc.car.gm.lateral_sensors import EBCM_VEHICLE_DYNAMIC_ADDR, LateralSensorsWatch
from opendbc.car.gm.stock_fcw import StockFcw, stock_fcw_replay_supported, stock_fcw_supported
from opendbc.car.gm.values import DBC, AccState, CruiseButtons, STEER_THRESHOLD, CAR, DBC, CanBus, GMFlags, CAMERA_ACC_CAR, \
  ASCM_INT_CAR, is_bolt_acc_pedal_starpilot, is_bolt_camera_long, is_cc_only
from opendbc.car.interfaces import CarStateBase
from opendbc.safety import ALTERNATIVE_EXPERIENCE

ButtonType = structs.CarState.ButtonEvent.Type
TransmissionType = structs.CarParams.TransmissionType
NetworkLocation = structs.CarParams.NetworkLocation
GearShifter = structs.CarState.GearShifter
STANDSTILL_THRESHOLD = 10 * 0.0311 * CV.KPH_TO_MS

BUTTONS_DICT = {CruiseButtons.RES_ACCEL: ButtonType.accelCruise, CruiseButtons.DECEL_SET: ButtonType.decelCruise,
                CruiseButtons.MAIN: ButtonType.mainCruise, CruiseButtons.CANCEL: ButtonType.cancel,
                CruiseButtons.GAP_DIST: ButtonType.gapAdjustCruise}


def create_stock_long_cancel_button_events() -> list[structs.CarState.ButtonEvent]:
  """Create an atomic synthetic cancel click for a stock ACC authority loss."""
  # VCruiseCarrot tracks button duration from matching press/release edges. A
  # press-only synthetic cancel latches that tracker forever, is eventually
  # interpreted as a long press, and prevents later SET/RES button handling.
  # Keep both edges in one carState message so they cannot be lost separately.
  return [
    structs.CarState.ButtonEvent(pressed=True, type=ButtonType.cancel),
    structs.CarState.ButtonEvent(pressed=False, type=ButtonType.cancel),
  ]

# GAS_SENSOR scaling in the GM DBC (INTERCEPTOR_GAS 0.125677/-75.909, INTERCEPTOR_GAS2 0.251976/-76.601)
INTERCEPTOR_GAS_SCALE = ((0.125677, -75.909), (0.251976, -76.601))
GM_PANDA_INTERCEPTOR_GAS_THRESHOLD = 550  # safety_gm.h GM_GAS_INTERCEPTOR_THRESHOLD
BOLT_ACC_PEDAL_PANDA_GAS_THRESHOLD = 595  # safety_gm.h, Bolt ACC with pedal in StarPilot mode (bit 2048)
# Bolt with a pedal: a press may be held down to this many raw counts below the panda's threshold. A light foot sits
# right on 550 (rlog 00000023--f5c4a454cd--13: 535-565, the ECM's AcceleratorPedal2 1-13), so the panda-exact threshold
# flipped gasPressed every 20-120 ms; carrot took each flip as a gas tap (+10 km/h, 30 -> 140) and the panda dropped
# the gas frames sent in the gaps. The pedal rests at ~475 (450-486 in both logged segments, AcceleratorPedal2 0).
# The Bolt without ACC (BOLT_CC) had only its own scaled threshold (20, raw 569) above the panda's 550: a foot resting at
# 566-570 flipped it 22 times in a minute and took the set speed 70 -> 150 in 0.53 s, while the panda saw one press
# (rlog 0000001a--096289e150--43, 2026-12-27; rest 467-484 with AcceleratorPedal2 0, 3 or more from raw 530 up).
BOLT_ACC_PEDAL_GAS_RELEASE_MARGIN = 35
BOLT_PEDAL_REST_AVERAGE = 475
# Let go, a pedal springs back below its rest for one sample: down to 369 on Bolts (106 below) and 415 on the Traverse (10 below), in
# the logs up to 2026-12-30. The faulty one of rlog 00000116--9366dae51b--9 read 281-355, 120-194 below it.
PEDAL_SPRING_BACK = 110
# Malibu ASCM harness without 0xBE: the pedal position in 0xF1 (raw) from which openpilot also counts the brake as
# pressed. The brake switch in 0xC9 came a median 0.1 s (up to 1.5 s) after the pedal reached 8, and the ECM faulted
# its cruise (AcceleratorPedal2 CruiseState 3, "cruise fault") 0.87 s into a light press (9-11) that kept the switch
# off while openpilot kept sending its long commands (rlog 0000004e--877ac7e666--11, 2026-11-26, 66 km/h). In the 92
# logged segments the pedal rests at 0 with the switch off, and 8 or more without the switch came only while a foot
# pressed or left the pedal (140 runs replayed through this check, 121 then reaching the switch).
ASCM_INT_BRAKE_PEDAL_POSITION = 8


def pedal_depth(raw, threshold, rest):
  """How far the pedal is down: -1 with the foot off, 0 at the press threshold. For the gas taps in cruise.py. -inf where no pedal
  can be: the sensor jumped."""
  return (raw - threshold) / (threshold - rest) if raw >= rest - PEDAL_SPRING_BACK else -math.inf


def interceptor_raw_average(gas, gas2):
  """The panda's (track1 + track2) / 2 on the raw counts, recovered from the scaled DBC values."""
  (scale1, offset1), (scale2, offset2) = INTERCEPTOR_GAS_SCALE
  return (round((gas - offset1) / scale1) + round((gas2 - offset2) / scale2)) // 2


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["ECMPRDNL2"]["PRNDL2"]
    self.cluster_speed_hyst_gap = CV.KPH_TO_MS / 2.
    self.cluster_min_speed = CV.KPH_TO_MS / 2.

    self.loopback_lka_steering_cmd_updated = False
    self.loopback_lka_steering_cmd_ts_nanos = 0
    self.pt_lka_steering_cmd_counter = 0
    self.cam_lka_steering_cmd_counter = 0
    self.cam_ascm_2cb_counter = 0
    self.cam_ascm_2cb_counter_updated = False
    self.cam_ascm_2cb_counter_ts_nanos = 0
    self.cam_stock_long_active = None
    self.cam_stock_long_cancel = False
    self.cam_acc_status = None
    self.stock_fcw = StockFcw() if stock_fcw_replay_supported(CP) else None
    self.stock_fcw_event = stock_fcw_supported(CP)
    self.cam_fcw_alert = 0
    # Malibu ASCM harness on openpilot long: the ASCM giving up its path data turns its stock ACC, FCW and AEB off
    self.ascm_path_watch = AscmPathDataWatch() if ascm_path_watch_supported(CP) else None
    # Bolt ACC with pedal: mode 1 runs camera long with the pedal only tapping to leave the ECM's ACC standstill; mode 2
    # (StarPilot) runs as a CC-only pedal-long car and replays the camera's 0x370 FCWAlert level on openpilot's 0x370.
    self.is_bolt_acc_pedal = CP.carFingerprint == CAR.CHEVROLET_BOLT_ACC_PEDAL and CP.enableGasInterceptorDEPRECATED
    self.is_bolt_starpilot = self.is_bolt_acc_pedal and is_bolt_acc_pedal_starpilot(CP)
    # The Bolt on camera long, with the pedal (mode 1) or without one: keeps the ECM's standstill (see update)
    self.bolt_camera_long = is_bolt_camera_long(CP)
    # Bolts whose pedal press is the panda's own decision, held just under it (BOLT_ACC_PEDAL_GAS_RELEASE_MARGIN)
    self.is_bolt_pedal = self.is_bolt_acc_pedal or \
      (CP.carFingerprint == CAR.CHEVROLET_BOLT_CC and CP.enableGasInterceptorDEPRECATED)
    self.bolt_gas_pressed = False
    self.gas_pedal_sample = None  # (when it came, pedal_depth), for the cars with a pedal whose rest is known. Read by card
    self.cc_only = is_cc_only(CP)
    self.stock_fcw_alert = 0
    self.is_metric = False
    self.manual_auto_hold = ManualAutoHold() if manual_hold_supported(CP) else None
    # Traverse with a pedal: the last GAS_SENSOR STATE (-1 for a short frame) and when it came (traverse_pedal.py)
    self.traverse_pedal_state = -1
    self.traverse_pedal_ts_nanos = 0
    self.traverse_pedal_rest_d = None  # the pedal's resting APP D (channel 2 counts), learned while the foot is off
    self.manual_hold_controls_active = True  # Wait for an actual CarControl before arming.
    # Traverse: the EPS refuses lateral until the EBCM verified its sensors after ignition (lateral_sensors.py)
    self.lateral_sensors = LateralSensorsWatch() if CP.carFingerprint == CAR.CHEVROLET_TRAVERSE else None
    self.brake_pedal_position = 0.

    self.buttons_counter = 0
    self.auto_stop_off = 0
    self.auto_stop_off_ts = 0
    self.button_frame_ts = 0
    self.button_park_brake = 0
    self.button_auto_stop_pressed = False
    self.buttons_idle = False
    self.auto_stop_off_zero_seen = False
    self.single_pedal_mode = False
    self.pedal_steady = 0.
    self.cruise_buttons = 0
    # GAP_DIST
    self.distance_button = 0

    # cruiseMain default(test from nd0706-vision)
    self.cruiseMain_on = True if Params().get_int("AutoEngage") == 2 else False
    # Traverse with openpilot long: RES engages only once the ECM holds a set speed (ecm_resume_ready)
    self.resume_needs_set_speed = CP.carFingerprint == CAR.CHEVROLET_TRAVERSE and not CP.pcmCruise
    self.ecm_resume_ready = False
    self.ecm_active_frames = 0
    self.ecm_acc_active = False
    self.ecm_acc_msg_age = 0

  def update_button_enable(self, buttonEvents: list[structs.CarState.ButtonEvent]):
    if not self.CP.pcmCruise:
      for b in buttonEvents:
        # The ECM allows enabling on falling edge of set, but only rising edge of resume
        if (b.type == ButtonType.accelCruise and b.pressed and CarState.resume_allowed(self)) or \
          (b.type == ButtonType.decelCruise and not b.pressed):
          return True
    return False

  def resume_allowed(self) -> bool:
    """The Traverse ECM faults its cruise (AcceleratorPedal2 CruiseState 3, 0.5 s after engaging) when RES engages
    openpilot long while the ECM holds no set speed: the first engagement of a drive or right after MAIN was toggled
    (rlog 0000024c 11:25:20 and 11:25:29, 00000252 12:21:33). Our commands were not the cause: 11:25:20 and 11:25:23
    sent the same gas and brake frames and only 11:25:20 faulted. Every SET engagement, and every RES engagement after
    one in the same MAIN session, kept the cruise."""
    return not getattr(self, "resume_needs_set_speed", False) or getattr(self, "ecm_resume_ready", False)

  def update_ecm_resume_ready(self, main_on_values, acc_state_values) -> None:
    """The ECM holds a set speed once its cruise stayed active for a second (AcceleratorPedal2 CruiseState 1). The
    values are the ones received in this update (oldest first), not the parser's last value, so a message that stops
    arriving is not counted again: a pause over 0.1 s restarts the second. MAIN off, a fault, or AcceleratorPedal2
    missing for half a second drops a set speed already seen."""
    self.ecm_acc_msg_age = 0 if acc_state_values else self.ecm_acc_msg_age + 1
    if (self.ecm_acc_msg_age > int(0.5 / DT_CTRL) or any(int(v) == 0 for v in main_on_values) or
        any(int(v) == AccState.FAULTED for v in acc_state_values)):
      self.ecm_resume_ready = self.ecm_acc_active = False
      self.ecm_active_frames = 0
      return
    if acc_state_values:
      if any(int(v) != AccState.ACTIVE for v in acc_state_values):
        self.ecm_active_frames = 0
      self.ecm_acc_active = int(acc_state_values[-1]) == AccState.ACTIVE
    if self.ecm_acc_msg_age > int(0.1 / DT_CTRL):
      self.ecm_active_frames = 0   # the 33 Hz message paused: the active spell is not seen continuously
    elif self.ecm_acc_active:
      self.ecm_active_frames += 1
      # confirmed only on a fresh ACTIVE sample, never during a pause in the message
      if acc_state_values and self.ecm_active_frames >= int(1.0 / DT_CTRL):
        self.ecm_resume_ready = True

  def update(self, can_parsers) -> structs.CarState:
    pt_cp = can_parsers[Bus.pt]
    cam_cp = can_parsers[Bus.cam]
    loopback_cp = can_parsers[Bus.loopback]

    ret = structs.CarState()

    prev_cruise_buttons = self.cruise_buttons
    prev_distance_button = self.distance_button
    self.cruise_buttons = pt_cp.vl["ASCMSteeringButton"]["ACCButtons"]
    self.distance_button = pt_cp.vl["ASCMSteeringButton"]["DistanceButton"]
    self.buttons_counter = pt_cp.vl["ASCMSteeringButton"]["RollingCounter"]
    # Time of the newest wheel-button frame (CAN logMonoTime clock): card hands it to the cruise helper so a held
    # button counts only while its frames keep arriving (CancelButtonMode 2 long cancel).
    self.cruise_button_ts = pt_cp.ts_nanos["ASCMSteeringButton"]["ACCButtons"]
    if self.CP.carFingerprint == CAR.CHEVROLET_TRAVERSE:
      # AutoStopOff inputs: auto stop off latch (0x1F4 byte2 bit1) and the real 0x1E1 frame's state.
      # 0x1F4 is registered with ignore-alive in get_can_parsers, so it never affects canValid. The controller
      # checks freshness of these timestamps against the current time (same monotonic clock as CAN logMonoTime).
      self.auto_stop_off = int(pt_cp.vl["SportMode"]["AutoStopOff"])
      self.auto_stop_off_ts = pt_cp.ts_nanos["SportMode"]["AutoStopOff"]
      btn = pt_cp.vl["ASCMSteeringButton"]
      self.button_frame_ts = pt_cp.ts_nanos["ASCMSteeringButton"]["ACCButtons"]
      self.button_park_brake = int(btn["ParkBrakeEngaged"])
      # Several frames can arrive in one update; look at all of them (vl_all), not just the newest (vl).
      # Our own TX comes back as src 128 and is not parsed here, so these reflect the real buttons only.
      btn_all = pt_cp.vl_all["ASCMSteeringButton"]
      self.button_auto_stop_pressed = bool(btn["AutoStopOffButton"]) or any(btn_all["AutoStopOffButton"])
      frames = list(zip(btn_all["ACCButtons"], btn_all["DistanceButton"], btn_all["LKAButton"],
                        btn_all["DriveModeButton"], btn_all["AutoStopOffButton"]))
      frames.append((btn["ACCButtons"], btn["DistanceButton"], btn["LKAButton"], btn["DriveModeButton"],
                     btn["AutoStopOffButton"]))
      self.buttons_idle = all(int(acc) == CruiseButtons.UNPRESS and not (gap or lka or mode or aso)
                              for acc, gap, lka, mode, aso in frames)
      self.auto_stop_off_zero_seen = any(int(v) == 0 for v in pt_cp.vl_all["SportMode"]["AutoStopOff"])

    self.pscm_status = copy.copy(pt_cp.vl["PSCMStatus"])
    # GAP_DIST
    if self.cruise_buttons in [CruiseButtons.UNPRESS, CruiseButtons.INIT] and self.distance_button:
      self.cruise_buttons = CruiseButtons.GAP_DIST

    if self.CP.enableBsm:
      ret.leftBlindspot = pt_cp.vl["BCMBlindSpotMonitor"]["LeftBSM"] == 1
      ret.rightBlindspot = pt_cp.vl["BCMBlindSpotMonitor"]["RightBSM"] == 1

    # Variables used for avoiding LKAS faults
    self.loopback_lka_steering_cmd_updated = len(loopback_cp.vl_all["ASCMLKASteeringCmd"]["RollingCounter"]) > 0
    if self.loopback_lka_steering_cmd_updated:
      self.loopback_lka_steering_cmd_ts_nanos = loopback_cp.ts_nanos["ASCMLKASteeringCmd"]["RollingCounter"]
    if self.CP.networkLocation == NetworkLocation.fwdCamera and not self.CP.flags & GMFlags.NO_CAMERA.value:
      self.pt_lka_steering_cmd_counter = pt_cp.vl["ASCMLKASteeringCmd"]["RollingCounter"]
      self.cam_lka_steering_cmd_counter = cam_cp.vl["ASCMLKASteeringCmd"]["RollingCounter"]

    # The stock 0x2CB counter lags ASCM_2CD by one cycle during some cold starts
    # and aligns with it after ACC activates. Follow 0x2CB itself instead.
    self.cam_ascm_2cb_counter_updated = False
    self.cam_stock_long_cancel = False
    if self.CP.openpilotLongitudinalControl and self.CP.carFingerprint == CAR.CHEVROLET_TRAILBLAZER:
      counters = cam_cp.vl_all["ASCMGasRegenCmd"]["RollingCounter"]
      active_states = cam_cp.vl_all["ASCMGasRegenCmd"]["GasRegenCmdActive"]
      self.cam_ascm_2cb_counter_updated = len(counters) > 0 and len(active_states) > 0
      if self.cam_ascm_2cb_counter_updated:
        previous_stock_long_active = self.cam_stock_long_active
        self.cam_ascm_2cb_counter = int(counters[-1])
        self.cam_ascm_2cb_counter_ts_nanos = cam_cp.ts_nanos["ASCMGasRegenCmd"]["RollingCounter"]
        self.cam_stock_long_active = bool(active_states[-1])
        self.cam_stock_long_cancel = previous_stock_long_active is True and not self.cam_stock_long_active

      # Keep the camera's complete ACC state as the template for the replacement
      # 0x370. This Trailblazer generation expects ACCCruiseState and the two
      # constant bits to retain the stock values (2, 0, 0).
      if len(cam_cp.vl_all["ASCMActiveCruiseControlStatus"]["ACCCruiseState"]) > 0:
        self.cam_acc_status = copy.copy(cam_cp.vl["ASCMActiveCruiseControlStatus"])

    # This is to avoid a fault where you engage while still moving backwards after shifting to D.
    # An Equinox has been seen with an unsupported status (3), so only check if either wheel is in reverse (2)
    left_whl_sign = -1 if pt_cp.vl["EBCMWheelSpdRear"]["RLWheelDir"] == 2 else 1
    right_whl_sign = -1 if pt_cp.vl["EBCMWheelSpdRear"]["RRWheelDir"] == 2 else 1
    ret.wheelSpeeds = self.get_wheel_speeds(
      left_whl_sign * pt_cp.vl["EBCMWheelSpdFront"]["FLWheelSpd"],
      right_whl_sign * pt_cp.vl["EBCMWheelSpdFront"]["FRWheelSpd"],
      left_whl_sign * pt_cp.vl["EBCMWheelSpdRear"]["RLWheelSpd"],
      right_whl_sign * pt_cp.vl["EBCMWheelSpdRear"]["RRWheelSpd"],
    )
    ret.vEgoRaw = float(np.mean([ret.wheelSpeeds.fl, ret.wheelSpeeds.fr, ret.wheelSpeeds.rl, ret.wheelSpeeds.rr]))
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    # sample rear wheel speeds, standstill=True if ECM allows engagement with brake
    ret.standstill = abs(ret.wheelSpeeds.rl) <= STANDSTILL_THRESHOLD and abs(ret.wheelSpeeds.rr) <= STANDSTILL_THRESHOLD

    if pt_cp.vl["ECMPRDNL2"]["ManualMode"] == 1:
      ret.gearShifter = self.parse_gear_shifter("T")
    else:
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(pt_cp.vl["ECMPRDNL2"]["PRNDL2"], None))

    if self.CP.flags & GMFlags.NO_ACCELERATOR_POS_MSG.value:
      ret.brake = pt_cp.vl["EBCMBrakePedalPosition"]["BrakePedalPosition"] / 0xd0
    else:
      ret.brake = pt_cp.vl["ECMAcceleratorPos"]["BrakePedalPos"]
    self.brake_pedal_position = pt_cp.vl["ECMAcceleratorPos"]["BrakePedalPos"] if self.manual_auto_hold is not None else 0.
    if self.CP.carFingerprint in ASCM_INT_CAR:
      # Behind an ASCM the brake comes from the pedal position, as on the ASCM path (StarPilot ASCM_INT). Same byte and
      # threshold as the panda's 0xBE check for this harness (HW_ASCM_INT), which also requires 0xBE in its RX checks.
      # Without 0xBE the panda uses the brake switch in 0xC9 (ASCM_INT_C9_BRAKE; it then RX-checks 0xF1, which ret.brake
      # above reads). openpilot takes the switch or the pedal position in 0xF1, whichever comes first, so a light press
      # disengages it before the ECM faults its cruise (ASCM_INT_BRAKE_PEDAL_POSITION). On the same input it is
      # pressed whenever the panda's is, so openpilot never notices the brake later than the panda.
      if self.CP.flags & GMFlags.NO_ACCELERATOR_POS_MSG.value:
        ret.brakePressed = (pt_cp.vl["ECMEngineStatus"]["BrakePressed"] != 0 or
                            pt_cp.vl["EBCMBrakePedalPosition"]["BrakePedalPosition"] >= ASCM_INT_BRAKE_PEDAL_POSITION)
      else:
        ret.brakePressed = pt_cp.vl["ECMAcceleratorPos"]["BrakePedalPos"] >= 10
    elif self.CP.networkLocation == NetworkLocation.fwdCamera:
      ret.brakePressed = pt_cp.vl["ECMEngineStatus"]["BrakePressed"] != 0
    else:
      # Some Volt 2016-17 have loose brake pedal push rod retainers which causes the ECM to believe
      # that the brake is being intermittently pressed without user interaction.
      # To avoid a cruise fault we need to use a conservative brake position threshold
      # https://static.nhtsa.gov/odi/tsbs/2017/MC-10137629-9999.pdf
      ret.brakePressed = ret.brake >= 10

    # Regen braking is braking
    if self.CP.transmissionType == TransmissionType.direct:
      ret.regenBraking = pt_cp.vl["EBCMRegenPaddle"]["RegenPaddle"] != 0
      self.single_pedal_mode = ret.gearShifter == GearShifter.low or pt_cp.vl["EVDriveMode"]["SinglePedalModeActive"] == 1
      if self.is_bolt_starpilot:
        self.single_pedal_mode = True  # StarPilot sets it for this car with the pedal (informational only)

    if self.CP.enableGasInterceptorDEPRECATED:
      ret.gas = (pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS"] + pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS2"]) / 2.
      threshold = 20 if self.CP.carFingerprint in CAMERA_ACC_CAR else 4
      ret.gasPressed = ret.gas > threshold
      if self.is_bolt_pedal:
        # The panda's own decision (raw track average > 550, or StarPilot's 595 in mode 2) on the same frame is always a
        # press, so the host never releases while the panda sees one. Just under it a press is held (down to
        # BOLT_ACC_PEDAL_GAS_RELEASE_MARGIN below) only while
        #  - the panda ignores gas edges (DisengageOnAccelerator off, carrot's default): with them on it drops control
        #    on every edge of its own and the host must see the same edges, and
        #  - the ECM still reads the driver's pedal as pressed (AcceleratorPedal2, 0 with the foot off), so a pedal
        #    resting inside the band cannot hold a press forever.
        threshold = BOLT_ACC_PEDAL_PANDA_GAS_THRESHOLD if self.is_bolt_starpilot else GM_PANDA_INTERCEPTOR_GAS_THRESHOLD
        raw = interceptor_raw_average(pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS"], pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS2"])
        hold = (self.bolt_gas_pressed and raw > threshold - BOLT_ACC_PEDAL_GAS_RELEASE_MARGIN and
                bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.DISABLE_DISENGAGE_ON_GAS) and
                pt_cp.vl["AcceleratorPedal2"]["AcceleratorPedal2"] > 0)
        self.bolt_gas_pressed = raw > threshold or hold
        ret.gasPressed = self.bolt_gas_pressed
        self.gas_pedal_sample = pt_cp.ts_nanos["GAS_SENSOR"]["INTERCEPTOR_GAS"], pedal_depth(raw, threshold, BOLT_PEDAL_REST_AVERAGE)
      elif self.CP.carFingerprint == CAR.CHEVROLET_TRAVERSE:
        # The Traverse with a pedal (traverse_pedal.py): the panda's own decision on the same frame (its Traverse
        # threshold, the re-tuned pedal resting at a track average of ~425), so the host and the panda never disagree
        # about the driver's foot.
        raw = interceptor_raw_average(pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS"], pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS2"])
        ret.gasPressed = raw > TRAVERSE_PEDAL_GAS_THRESHOLD
        self.gas_pedal_sample = (pt_cp.ts_nanos["GAS_SENSOR"]["INTERCEPTOR_GAS"],
                                 pedal_depth(raw, TRAVERSE_PEDAL_GAS_THRESHOLD, TRAVERSE_PEDAL_REST_AVERAGE))
        # The tap and manual hold read the pedal only from a full frame reporting no fault; the controller judges its age
        # at command time (traverse_pedal.pedal_healthy; Codex review 2026-12-13 R1, R2)
        frame = pt_cp.dat.get(0x201)
        full = frame is not None and len(frame) == PEDAL_SENSOR_LEN
        self.traverse_pedal_state = int(pt_cp.vl["GAS_SENSOR"]["STATE"]) if full else -1
        self.traverse_pedal_ts_nanos = pt_cp.ts_nanos["GAS_SENSOR"]["STATE"]
        if full and self.traverse_pedal_state == 0 and not ret.gasPressed:
          # the tap presses from here (traverse_pedal.tap_command); the sensor report never includes the pedal's own press
          _, (scale2, offset2) = INTERCEPTOR_GAS_SCALE
          d = round((pt_cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS2"] - offset2) / scale2)
          rest = self.traverse_pedal_rest_d
          self.traverse_pedal_rest_d = float(d) if rest is None else rest + (d - rest) * TRAVERSE_PEDAL_REST_ALPHA
    else:
      ret.gas = pt_cp.vl["AcceleratorPedal2"]["AcceleratorPedal2"] / 254.
      ret.gasPressed = ret.gas > 1e-5

    ret.steeringAngleDeg = pt_cp.vl["PSCMSteeringAngle"]["SteeringWheelAngle"]
    ret.steeringRateDeg = pt_cp.vl["PSCMSteeringAngle"]["SteeringWheelRate"]
    ret.steeringTorque = pt_cp.vl["PSCMStatus"]["LKADriverAppldTrq"]
    ret.steeringTorqueEps = pt_cp.vl["PSCMStatus"]["LKATorqueDelivered"]
    ret.steeringPressed = abs(ret.steeringTorque) > STEER_THRESHOLD

    # 0 inactive, 1 active, 2 temporarily limited, 3 failed
    self.lkas_status = pt_cp.vl["PSCMStatus"]["LKATorqueDeliveredStatus"]
    ret.steerFaultTemporary = self.lkas_status == 2
    ret.steerFaultPermanent = self.lkas_status == 3
    if self.lateral_sensors is not None:
      # every 0x1E9 frame of this update at its own CAN time (the parser keeps one per value), not by update count
      status = pt_cp.vl_all["EBCMVehicleDynamic"]["SensorStatus"]
      times = list(pt_cp.message_states[EBCM_VEHICLE_DYNAMIC_ADDR].timestamps)[-len(status):] if len(status) else []
      ret.lateralSensorsNotReady = self.lateral_sensors.update(status, times, pt_cp._last_update_nanos,
                                                               len(pt_cp.dat.get(EBCM_VEHICLE_DYNAMIC_ADDR, b"")))

    # 1 - open, 0 - closed
    ret.doorOpen = (pt_cp.vl["BCMDoorBeltStatus"]["FrontLeftDoor"] == 1 or
                    pt_cp.vl["BCMDoorBeltStatus"]["FrontRightDoor"] == 1 or
                    pt_cp.vl["BCMDoorBeltStatus"]["RearLeftDoor"] == 1 or
                    pt_cp.vl["BCMDoorBeltStatus"]["RearRightDoor"] == 1)

    # 1 - latched
    ret.seatbeltUnlatched = pt_cp.vl["BCMDoorBeltStatus"]["LeftSeatBelt"] == 0
    ret.leftBlinker = pt_cp.vl["BCMTurnSignals"]["TurnSignals"] == 1
    ret.rightBlinker = pt_cp.vl["BCMTurnSignals"]["TurnSignals"] == 2

    ret.parkingBrake = pt_cp.vl["BCMGeneralPlatformStatus"]["ParkBrakeSwActive"] == 1

    ret.cruiseState.available = pt_cp.vl["ECMEngineStatus"]["CruiseMainOn"] != 0
    # display only (the cluster HUD's shift light); 0xC9 bytes 1-2, 0.25 rpm/bit: the Traverse idles near 700
    ret.engineRpm = pt_cp.vl["ECMEngineStatus"]["EngineRPM"]
    self.cruiseMain_on =  ret.cruiseState.available
    ret.espDisabled = pt_cp.vl["ESPStatus"]["TractionControlOn"] != 1
    ret.accFaulted = (pt_cp.vl["AcceleratorPedal2"]["CruiseState"] == AccState.FAULTED or
                      pt_cp.vl["EBCMFrictionBrakeStatus"]["FrictionBrakeUnavailable"] == 1)
    if self.resume_needs_set_speed:
      self.update_ecm_resume_ready(pt_cp.vl_all["ECMEngineStatus"]["CruiseMainOn"], pt_cp.vl_all["AcceleratorPedal2"]["CruiseState"])

    ret.cruiseState.enabled = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] != AccState.OFF
    ret.cruiseState.standstill = pt_cp.vl["AcceleratorPedal2"]["CruiseState"] == AccState.STANDSTILL
    # kans: avoid to accFault
    # The Bolt ACC with pedal keeps the ECM's ACC standstill: in mode 1 the controller taps the pedal while it is set to
    # start from a stop, in mode 2 it releases StarPilot's pedal stop hold (as in StarPilot); controlsd sets
    # cruiseControl.resume from it and LongControl does not let it hold off starting.
    # The same car on camera long without a pedal keeps it too, as StarPilot does for it (user request 2026-11-28, Codex
    # review R1): LongControl then waits on it with the FullStop / 0xD hold on and "Press Resume" shows until the
    # driver's RES or gas takes the ECM out of it, and a RES there resumes instead of raising the set speed. The stock
    # camera does the same: it kept FullStop and 0xD through the ECM's standstill and let go only once the ECM was active
    # again (rlogs 00000023--f5c4a454cd--13 at 12.88 s and 00000028--02c4808d1b--21 at 43.40 s, its frames on bus 2).
    # Clearing it ("avoid accFault") let LongControl release the hold and ask for gas with the ECM still in standstill.
    if self.CP.carFingerprint not in CAR.CHEVROLET_VOLT and not self.is_bolt_acc_pedal and not self.bolt_camera_long:
      ret.cruiseState.standstill = False
    if self.CP.networkLocation == NetworkLocation.fwdCamera and not self.CP.flags & GMFlags.NO_CAMERA.value:
      if not self.cc_only:
        ret.cruiseState.speed = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCSpeedSetpoint"] * CV.KPH_TO_MS
      ret.stockAeb = False
      if self.is_bolt_starpilot:
        # StarPilot reads the camera's 0x370 on this CC-only platform: its FCW level is replayed on openpilot's 0x370
        # (the panda blocks the camera's), and AEBCmd reports the stock AEB. StarPilot also sets stockFcw, whose event
        # has no alert there; here GM's car_specific turns stockFcw into an audible FCW (meant for the Traverse), so it
        # stays False. The replayed 0x370 level is the same either way (the level is used first).
        self.stock_fcw_alert = int(cam_cp.vl["ASCMActiveCruiseControlStatus"]["FCWAlert"])
        ret.stockAeb = cam_cp.vl["AEBCmd"]["AEBCmdActive"] != 0
      # openpilot controls nonAdaptive when not pcmCruise. The ASCM's 0x370 cruise state is not the camera's, so it is
      # not read as non-adaptive cruise there (StarPilot skips it for ASCM_INT too).
      if self.CP.pcmCruise and not self.cc_only and self.CP.carFingerprint not in ASCM_INT_CAR:
        ret.cruiseState.nonAdaptive = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCCruiseState"] not in (2, 3)
    if self.stock_fcw is not None:
      # The camera 0x370 is already registered by the set-speed read above; a plain
      # dict lookup never adds a parser requirement. Only the dashboard FCW uses this.
      camera_status = cam_cp.vl_all.get("ASCMActiveCruiseControlStatus")
      camera_times = cam_cp.ts_nanos.get("ASCMActiveCruiseControlStatus") or {}
      # Aged against the real boot clock, which keeps running even when no CAN event arrives.
      self.cam_fcw_alert = self.stock_fcw.update(camera_status.get("FCWAlert", ()) if camera_status else (),
                                                 camera_times.get("FCWAlert", 0))
      # 3 is the collision alert seen with the seat pulse (11/4); 1 and 2 are not confirmed as one,
      # so only 3 sets stockFcw, which car_specific turns into the existing forward-collision alert (the Traverse only).
      ret.stockFcw = self.stock_fcw_event and self.cam_fcw_alert == 3
    if self.cc_only:
      ret.accFaulted = False
      ret.cruiseState.speed = pt_cp.vl["ECMCruiseControl"]["CruiseSetSpeed"] * CV.KPH_TO_MS
      ret.cruiseState.enabled = pt_cp.vl["ECMCruiseControl"]["CruiseActive"] != 0
      if self.is_bolt_starpilot and not self.CP.flags & GMFlags.NO_CAMERA.value:
        # The factory camera runs this car's ACC and 0x3D1 stays 0: stock ACC is on when the camera's 0x370 says so.
        # openpilot's controller cancels it from the camera side while this is set (StarPilot carstate.py:428-433).
        ret.cruiseState.enabled = cam_cp.vl["ASCMActiveCruiseControlStatus"]["ACCCmdActive"] != 0
    prev_lkas_enabled = self.lkas_enabled
    self.lkas_enabled = pt_cp.vl["ASCMSteeringButton"]["LKAButton"]

    self.pcm_acc_status = pt_cp.vl["AcceleratorPedal2"]["CruiseState"]
    if self.CP.carFingerprint in (CAR.CHEVROLET_TRAX, CAR.CHEVROLET_TRAILBLAZER, CAR.CHEVROLET_TRAILBLAZER_CC): 
      ret.vCluRatio = 0.96
    elif self.CP.flags & GMFlags.SPEED_RELATED_MSG.value and self.CP.carFingerprint not in BOLT_CLUSTER_CAR:
      # kans: use cluster speed & vCluRatio(longitudialPlanner)
      # Not on the Bolts, which take the measured table below in every direction: reading 0x260 would also make it a
      # required message, so a Bolt that stopped sending it would lose canValid for a speed it no longer uses (Codex R2).
      self.is_metric = (getattr(self, 'control_params', None) or Params()).get_bool("IsMetric")
      speed_conv = CV.MPH_TO_MS if self.is_metric else CV.KPH_TO_MS
      cluSpeed = pt_cp.vl["SPEED_RELATED"]["ClusterSpeed"]
      ret.vEgoCluster = cluSpeed * speed_conv
      vEgoClu, aEgoClu = self.update_clu_speed_kf(ret.vEgoCluster)
      if self.CP.carFingerprint in CAR.CHEVROLET_VOLT:
        ret.vCluRatio = 1.0 #(ret.vEgo / vEgoClu) if (vEgoClu > 3. and ret.vEgo > 3.) else 1.0
      else:
        ret.vCluRatio = 0.96

    if self.CP.carFingerprint == CAR.CHEVROLET_TRAVERSE:
      # Wayon's measured display mapping, not a chassis-speed correction.
      if ret.vEgo > 0.0:
        ret.vEgoCluster = gm_cluster_cruise_speed_from_raw_ms(ret.vEgo)
      if ret.cruiseState.speed > 0.0:
        ret.cruiseState.speedCluster = gm_cluster_cruise_speed_from_raw_ms(ret.cruiseState.speed)

    if self.CP.carFingerprint in MALIBU_CLUSTER_CAR:
      # Like the Traverse: the comma shows the cluster's numbers. A Malibu with the SPEED_RELATED cluster speed keeps that
      # message's speed and ratio (above); without it, the measured fixed offset. vCluRatio turns a set speed taken in
      # cluster numbers back into wheel speed for the planner, as on the Trailblazer and Trax, so SET keeps the speed.
      if not self.CP.flags & GMFlags.SPEED_RELATED_MSG.value:
        if ret.vEgo > 0.0:
          ret.vEgoCluster = gm_malibu_cluster_speed_from_raw_ms(ret.vEgo)
        ret.vCluRatio = 1.0 / MALIBU_CLUSTER_RATIO
      if ret.cruiseState.speed > 0.0:
        ret.cruiseState.speedCluster = gm_malibu_cluster_speed_from_raw_ms(ret.cruiseState.speed)

    if self.CP.carFingerprint in BOLT_CLUSTER_CAR:
      # The Malibu's way with the user's measured Bolt table (user request 2026-12-04: cluster ACC set speed 100 when the
      # comma showed 95): the comma shows the cluster's numbers, and vCluRatio (raw / cluster at the current speed) turns a
      # set speed in cluster numbers back into wheel speed for the planner, so SET keeps the speed and a steady set speed N
      # settles where the cluster reads N. Wheel speeds, vEgo and aEgo are untouched. Also with the SPEED_RELATED message
      # (0x260, in the stored Bolt fingerprints though not on the two Bolts' logs), which the Bolts don't read at all (above):
      # its fixed 0.96 for the planner would disagree with the table the 0x370 set speed goes through (Codex review R1).
      if ret.vEgo > 0.0:
        ret.vEgoCluster = gm_bolt_cluster_speed_from_raw_ms(ret.vEgo)
      ret.vCluRatio = gm_bolt_cluster_ratio(ret.vEgo)
      if ret.cruiseState.speed > 0.0:
        ret.cruiseState.speedCluster = gm_bolt_cluster_speed_from_raw_ms(ret.cruiseState.speed)

    # Don't add event if transitioning from INIT, unless it's to an actual button
    if self.cruise_buttons != CruiseButtons.UNPRESS or prev_cruise_buttons != CruiseButtons.INIT:
      ret.buttonEvents = [
        *create_button_events(self.cruise_buttons, prev_cruise_buttons, BUTTONS_DICT,
                              unpressed_btn=CruiseButtons.UNPRESS),
        *create_button_events(self.distance_button, prev_distance_button,
                              {1: ButtonType.gapAdjustCruise}),
        *create_button_events(self.lkas_enabled, prev_lkas_enabled,
                              {1: ButtonType.lkas})
      ]
    if self.cam_stock_long_cancel:
      # Treat the camera's active-to-inactive edge like a complete momentary
      # cancel click. The controller has already neutralized this cycle's
      # actuation; this edge also prevents openpilot from remaining visually
      # engaged with no ACC without latching the cruise-button state machine.
      ret.buttonEvents = [*ret.buttonEvents, *create_stock_long_cancel_button_events()]

    if self.ascm_path_watch is not None:
      path = can_parsers[Bus.radar].vl_all["ASCMAccSpeedStatus"]
      ret.ascmPathDataInvalid = self.ascm_path_watch.update(path["LongVelInvalid"], path["YawRateInvalid"])

    return ret

  @staticmethod
  def get_can_parsers(CP):
    pt_messages = []
    cam_messages = []
    if CP.networkLocation == NetworkLocation.fwdCamera:
      pt_messages += [
        ("ASCMLKASteeringCmd", float('nan')),
      ]
    cam_messages += gmcan.get_longitudinal_sync_messages(CP)
    if CP.transmissionType == TransmissionType.direct:
      pt_messages += [
        ("EBCMRegenPaddle", 50),
        ("EVDriveMode", float('nan')),
      ]
    if CP.carFingerprint == CAR.CHEVROLET_TRAVERSE:
      # AutoStopOff feedback only; a missing 0x1F4 must not make CAN invalid (freshness is checked by the feature)
      pt_messages += [
        ("SportMode", float('nan')),
        # EBCM sensor status (lateral_sensors.py): like 0x1F4, never part of canValid; staleness is checked by the watch
        ("EBCMVehicleDynamic", float('nan')),
      ]
    loopback_messages = [
      ("ASCMLKASteeringCmd", float('nan')),
    ]

    parsers = {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, 2),
      Bus.loopback: CANParser(DBC[CP.carFingerprint][Bus.pt], loopback_messages, 128),
    }
    if ascm_path_watch_supported(CP):
      # The ASCM's feed to the radar on the object bus. NaN: never part of canValid or canTimeout (ignore-alive, and the
      # GM DBCs have no counter or checksum checks), so a quiet object bus only means no alert.
      parsers[Bus.radar] = CANParser(DBC[CP.carFingerprint][Bus.radar], [("ASCMAccSpeedStatus", float('nan'))],
                                     CanBus.OBSTACLE)
    return parsers
