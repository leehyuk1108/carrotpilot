from openpilot.common.params import Params
from openpilot.common.fcw_warning_test import FcwWarningTest
from openpilot.common.filter_simple import FirstOrderFilter

from collections import deque

import numpy as np
from opendbc.can.packer import CANPacker
from opendbc.car import Bus, DT_CTRL, apply_driver_steer_torque_limits, structs, create_gas_interceptor_command
from opendbc.car.gm import gmcan
from opendbc.car.gm.steer_fade import LowSpeedSteerFade
from opendbc.car.gm.torque_rt_guard import PandaRtGuard
from opendbc.car.gm.auto_resume import GMAutoResume
from opendbc.car.gm.auto_stop_off import AutoStopOff, BUTTON_MAX_AGE_NS, LATCH_MAX_AGE_NS, feature_now_ns, fresh
from openpilot.common.swaglog import cloudlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm.cluster_speed import gm_raw_display_kph_from_cluster_display_kph, \
  gm_malibu_raw_display_kph_from_cluster_display_kph, gm_bolt_raw_display_kph_from_cluster_display_kph
from opendbc.car.gm.values import ASCM_INT_CAR, BOLT_CLUSTER_CAR, MALIBU_CLUSTER_CAR
from opendbc.car.gm.stock_fcw import stock_fcw_replay_supported
from opendbc.car.gm.manual_auto_hold import manual_hold_supported
from opendbc.car.gm.bolt_acc_pedal import BoltAccPedalLongController, supports_bolt_acc_pedal_friction_experiment
from opendbc.car.gm.bolt_cc_paddle import BoltCcRegenPaddle
from opendbc.car.gm.traverse_pedal import TraversePedalTap, create_traverse_pedal_command, pedal_healthy, \
  supports_traverse_pedal, tap_command, tap_strength
from opendbc.car.gm.gas_brake_hysteresis import GasBrakeHysteresis, has_gas_brake_step
from opendbc.car.gm.bolt_low_speed_brake import BOLT_LOW_SPEED_BRAKE_PREFILL, BOLT_LOW_SPEED_BRAKE_DEFAULT, \
  brake_prefill, read_low_speed_brake_mode
from opendbc.car.gm.values import DBC, CanBus, CarControllerParams, CruiseButtons, GMFlags, GMSafetyFlags, CC_ONLY_CAR, EV_CAR, AccState, CC_REGEN_PADDLE_CAR, CAR, \
  is_bolt_camera_long, is_engine_acc_long
from opendbc.car.interfaces import CarControllerBase
from openpilot.selfdrive.controls.lib.drive_helpers import apply_deadzone
from opendbc.car.vehicle_model import ACCELERATION_DUE_TO_GRAVITY
from openpilot.selfdrive.car.cruise import VCruiseCarrot

VisualAlert = structs.CarControl.HUDControl.VisualAlert
NetworkLocation = structs.CarParams.NetworkLocation
LongCtrlState = structs.CarControl.Actuators.LongControlState
GearShifter = structs.CarState.GearShifter

# Camera cancels up to 0.1s after brake is pressed, ECM allows 0.5s
CAMERA_CANCEL_DELAY_FRAMES = 10
# Enforce a minimum interval between steering messages to avoid a fault
MIN_STEER_MSG_INTERVAL_MS = 15

# constants for pitch compensation
PITCH_DEADZONE = 0.01 # [radians] 0.01 ? 1% grade
BRAKE_PITCH_FACTOR_BP = [5., 10.] # [m/s] smoothly revert to planned accel at low speeds
BRAKE_PITCH_FACTOR_V = [0., 1.] # [unitless in [0,1]]; don't touch

# The Bolt on camera long sends no friction brake under gas (user request 2026-12-15) only where gravity is trusted to give
# the request. Separate enter and leave limits, so a request, speed or gas hovering at one does not toggle the brake
BOLT_GAS_ONLY_MIN_ACCEL = -0.4  # m/s^2, the planned request: leave below (gas_brake_hysteresis.BRAKE_NOW)
BOLT_GAS_ONLY_ENTER_ACCEL = -0.3  # m/s^2: enter from here up
BOLT_GAS_ONLY_MIN_SPEED = 1.0  # m/s: leave below (a stop being made, rolling back)
BOLT_GAS_ONLY_ENTER_SPEED = 1.4  # m/s: enter from here up
BOLT_GAS_ONLY_ENTER_GAS = 20  # Nm of 0x2CB gas above ZERO_GAS to enter; leave at ZERO_GAS (no torque to lose there)
BOLT_GAS_ONLY_GEARS = (GearShifter.drive, GearShifter.low, GearShifter.manumatic)


def cluster_take_steering_requested(mode, hud_control):
  """GmClusterTakeSteering: 0 off, 1 while openpilot's DM alert is audible (level >= 2),
  2 from the first DM alert (level >= 1). driverMonitoringAlert is 0 unless a fresh, enabled DM warns."""
  if mode not in (1, 2):
    return False
  level = int(getattr(hud_control, "driverMonitoringAlert", 0))
  return level >= (2 if mode == 1 else 1)


def get_acc_dashboard_speed_kph(CP, cluster_target_kph):
  if CP.carFingerprint == CAR.CHEVROLET_TRAVERSE:
    return gm_raw_display_kph_from_cluster_display_kph(cluster_target_kph)
  if CP.carFingerprint in MALIBU_CLUSTER_CAR:
    return gm_malibu_raw_display_kph_from_cluster_display_kph(cluster_target_kph)
  if CP.carFingerprint in BOLT_CLUSTER_CAR:  # the cluster shows the set speed through the measured table (2026-12-04)
    return gm_bolt_raw_display_kph_from_cluster_display_kph(cluster_target_kph)
  return cluster_target_kph


def read_int_param(params, key):
  """An int Param through Params.get (cast in Python, None when unreadable), never raising."""
  try:
    value = params.get(key)
    return None if value is None or isinstance(value, bool) else int(float(value))
  except Exception:
    return None


STOP_BRAKE_RISE = 3  # friction brake counts per 25 Hz command at least, while stopping (rises only)
STOP_SMOOTH_MAX_SPEED = 2.0  # m/s: the stopping brake rise is joined up only below this
STOP_SMOOTH_MAX_BRAKE = 80  # counts (-0.8 m/s^2): and only up to this; a stronger stopping brake goes on at once
# The limit is on the stopping request: the creep brake (STOP_CREEP_*) grows by up to 25 counts while the car slows down,
# and must not take a stop over it half way. Traverse 00000345--1ec6909358--16 (user request 2026-12-24): eased to 47, the
# request 61 + 20 creep passed 80, so both the easing and the joined-up rise let go and the brake went 47 -> 81 at once.
# Only on the Traverse, and only in a stop that easing has lowered the brake of: any other brake over 80 goes on at once.
# Easing off just before the stop (StopBrakeEase %, StopBrakeEaseSpeed km/h; user request 2026-11-26)
STOP_EASE_MAX_PCT = 100  # wide on purpose (user request 2026-11-26); STOP_EASE_MIN_BRAKE stays the floor
STOP_EASE_SPEED_MAX = 20  # km/h, StopBrakeEaseSpeed 1-20
STOP_EASE_MIN_BRAKE = 30  # counts: never eased below this (1-5 km/h logs: about -0.15 m/s^2 against the engine's creep)
STOP_EASE_CANCEL_COMMANDS = 8  # 25 Hz commands (0.32 s, net) of a non-decelerating car end easing for that stop
STOP_EASE_MIN_DECEL = -0.05  # m/s^2: weaker than this counts as not decelerating
STOP_EASE_MAX_COMMANDS = 125  # 25 Hz commands (5 s): easing ends for a stop that takes longer
# A brake that has only just come up to STOP_EASE_MIN_BRAKE has not had time to slow the car (the car starts to answer after
# 0.15-0.2 s), so nothing is counted against it until then. Traverse 00000341--93eff39330 (user request 2026-12-24):
# creeping up behind a standing lead at 1.4 km/h with 17-20 counts, or with the brake just let go, the stop began at
# aEgo 0, the 8 commands above ran out before the brake could act, easing ended and the brake went 24 -> 72 and stopped
# the car at -0.8 m/s^2.
STOP_EASE_BITE_COMMANDS = 6  # 25 Hz commands (0.24 s), Traverse only
# Easing off is gradual, and only as far as the car keeps slowing (user report 2026-12-23, Traverse
# 0000033b--ac1f505ba2--1: 90 % easing cut the brake 59 -> 30 in one command at 1.5 km/h, the car rolled on at 1.1 km/h
# for a second, and the brake then came back 30 -> 72 and stopped it with a thump). In 11 logged stops the same 30 counts
# slowed the car by anything from 0 to 0.3 m/s^2, with no relation to the pitch, so aEgo decides how far it may go down.
STOP_EASE_FALL = 3  # counts per command at least, or a quarter of the gap, as STOP_BRAKE_RISE
STOP_EASE_WEAK_DECEL = -0.2  # m/s^2: slowing less than this, the brake is not eased any further in this stop, and ...
STOP_EASE_GIVE_BACK = 2  # ... unless that is getting better, it comes back by this many counts per command
STOP_EASE_GIVE_BACK_TRAVERSE = 3  # with the longer easing above, for the same stopping distance (user request 2026-12-24)
# The wheel speed reads 0 below about 0.75 km/h, so standstill comes 0.4-0.5 s before the car really stops (user report
# 2026-11-26 "a thump at the very end", rlog 00000260: the accelerometer kept decelerating 0.4-0.5 s after standstill,
# then rocked back). Jumping to the hold at standstill braked those last centimetres harder (-0.23 -> -0.36 m/s^2).
STOP_SETTLE_COMMANDS = 12  # 25 Hz commands (0.48 s) the eased brake is kept after standstill, then it rises to the hold
# StopBrakeSettleTime (user request 2026-11-26): that time in 0.01 s, 0-3 s, default 48; one 25 Hz command is 4 of it
STOP_SETTLE_MAX_TIME = 300  # 0-3 s (user request 2026-11-26: wide ranges)
STOP_SETTLE_TIME_PER_COMMAND = 4
STOP_SETTLE_MAX_PITCH = 0.03  # rad (about a 3 % grade): on a steeper road the hold comes at standstill as before
# After the settle time the brake rises to the hold by STOP_BRAKE_RISE per command. On a car whose CP.stopAccel hold
# floor is above STOP_SMOOTH_MAX_BRAKE (the Malibus, 200) it rises faster: the whole gap to the hold within this many
# 25 Hz commands (0.48 s). Other cars keep the rise of 3 (Codex review 2026-11-26 P2).
STOP_SETTLE_RISE_COMMANDS = 12
# The Malibus' hold floor waits for standstill (the request brakes the last 0.1 m/s) for at most this many commands
# (1 s) of a stop, and only while easing is on and not ended (Codex review 2026-11-26 P1)
STOP_HOLD_DELAY_MAX_COMMANDS = 25
# Low-speed creep brake (StopCreepBrake %, user request 2026-11-26 "it crawls at low speed instead of stopping"):
# below about 6 km/h the engine's creep ate part of a braking request. Traverse 00000261, 319 samples, achieved aEgo
# 0.3 s later minus the request: 1.3-1.6 m/s +0.13, 1.0-1.3 +0.17, 0.6-1.0 +0.18..+0.21, 0.15-0.6 +0.25..+0.30 m/s^2;
# the car crawled at 1-1.5 km/h for 1-1.5 s before it stopped. At 100 % about 90 % of that is added as brake counts
# (100 counts ~ 1 m/s^2), scaled by the request: full from -0.3 m/s^2, none above -0.05. Only while rolling.
STOP_CREEP_BP = [0.3, 0.6, 1.0, 1.5, 1.8]  # m/s
STOP_CREEP_V = [25, 21, 16, 10, 0]  # brake counts at 100 %
STOP_CREEP_MAX_PCT = 300  # StopCreepBrake 0-300 %, a wide range on purpose (user request 2026-11-26)
# A Bolt camera-long stop that keeps rolling (BoltPedalLongMode 1 and the Bolt EUV without a pedal: is_bolt_camera_long;
# user report 2026-12-17 #70, rlog 000000cb--5c634a6b9d--34 of 2efbab78, "it kept going at 1 km/h and did not stop").
# Entered at a crawl behind a creeping queue, the stop's -0.25 m/s^2 (LongControl BOLT_MODE_1_STOP_ACCEL) sent brake 26
# in 0xA while the motor's creep torque (0xD3) rose from +74 to +96 Nm: the car went on at 0.6-0.9 km/h for 27 s and
# closed from 4.7 to 2.6 m on the lead until the driver braked. The stock camera asked for 0xD with 48-49 meanwhile; the
# 0xD hold here comes only at the wheels' standstill, which never came. 00000054--3178139cec--93 34.4 s was the same
# (1.6 km/h, 10.8 s, to 2.3 m). These EVs keep their stops (smooth_stop, the creep brake above, is off for them), so:
# once this stop has had the wheels turning (not standstill, above BOLT_STOP_ROLL_MIN_SPEED) with the speed fallen by
# less than BOLT_STOP_ROLL_MIN_FALL over the last second of the stop for BOLT_STOP_ROLL_GRACE in all, the brake goes up
# from what was being sent then by BOLT_STOP_ROLL_RATE per further second of that, to at most BOLT_STOP_ROLL_MAX_BRAKE
# (a stronger brake stays its own). Time slowing or standing does not count and what was reached is kept for the stop,
# also below NEAR_STOP_BRAKE_PHASE and at standstill, where the hold floor would otherwise replace it. Codex review
# 2026-12-17: raising LongControl's request stepped 40 -> 74 -> 40 at the 0.1 m/s edge and had nothing more to come if
# 40 did not stop the car (R1 P1); raising the request's brake under the near-stop hold jumped 40 -> 93 for a strong
# request and stayed at 40 for one of 100 (R2 P1), so it rises from what is sent. Whether the car slows is the speed's
# fall within this stop, not aEgo (whose delay and noise added up to 46-74 on gentle stops, R1 P2) nor a window reaching
# back before the stop (a steady crawl before it counted its first second whole, R2 P2); so the first second of a stop
# never counts. Logs: the two stops that never came fell 0.003 and 0.017-0.036 m/s per second; the 21 others of both
# Bolts never counted. Leaving the stop (starting, pid, off) or soft hold starts it over. LongControl is unchanged.
BOLT_STOP_ROLL_GRACE = 1.0  # s
BOLT_STOP_ROLL_RATE = 25.  # brake counts per s (0.25 m/s^2 per s)
BOLT_STOP_ROLL_MAX_BRAKE = 100  # counts (-1.0 m/s^2)
BOLT_STOP_ROLL_WINDOW = 100  # frames (1 s) the fall is measured over
BOLT_STOP_ROLL_MIN_FALL = 0.05  # m/s over that second
BOLT_STOP_ROLL_MIN_SPEED = 0.05  # m/s


class JoystickSteerRamp:
  """CarControllerParams as the torque limiter sees them in joystick mode (the DJI RC 2 remote control): the
  fastest ramps the panda accepts. Rising torque is capped by the panda's 250 ms real-time check
  (max_custom_steer_delta_up: 20 since the 2026-12-17 real-time limit of 200; 12 before), torque falling toward zero only by its
  per-message rate (PANDA_MAX_RATE_DOWN). Everything else is the normal params."""
  def __init__(self, params):
    self._params = params

  def __getattr__(self, name):
    return getattr(self._params, name)

  @property
  def STEER_DELTA_UP(self):
    return self._params.max_custom_steer_delta_up()

  @property
  def STEER_DELTA_DOWN(self):
    return self._params.PANDA_MAX_RATE_DOWN


class DriverOverrideRelease:
  """The torque limiter's params while the driver's torque holds the limit below the last command: torque falls toward
  zero at least at the panda's per-message rate (PANDA_MAX_RATE_DOWN, 25). The panda's GM check then demands that
  much per command, and a custom down step of 15 (the default) stayed above it while the driver held the wheel
  against the steering (Codex review 2026-12-17; the panda only logs it, it does not drop the frame)."""
  def __init__(self, limits):
    self._limits = limits

  def __getattr__(self, name):
    return getattr(self._limits, name)

  @property
  def STEER_DELTA_DOWN(self):
    return max(self._limits.STEER_DELTA_DOWN, self._limits.PANDA_MAX_RATE_DOWN)


def driver_overrides(apply_torque_last, driver_torque, limits) -> bool:
  """The panda's driver limit is below the last command, so it demands a drop of PANDA_MAX_RATE_DOWN per command.
  Computed as the panda does: with its own max steer (a lower CustomSteerMax alone is not the driver) and the raw
  driver torque in 0.01 Nm (the Float32 Nm value of -66 raw is -0.660000026, which would land just below a limit of
  296 and count as an override)."""
  driver = int(round(driver_torque * limits.STEER_DRIVER_FACTOR))
  driver_max = limits.PANDA_MAX_STEER + (limits.STEER_DRIVER_ALLOWANCE + driver) * limits.STEER_DRIVER_MULTIPLIER
  driver_min = -limits.PANDA_MAX_STEER + (-limits.STEER_DRIVER_ALLOWANCE + driver) * limits.STEER_DRIVER_MULTIPLIER
  if apply_torque_last > 0:
    return max(driver_max, 0) < apply_torque_last
  if apply_torque_last < 0:
    return min(driver_min, 0) > apply_torque_last
  return False


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.start_time = 0.
    self.apply_torque_last = 0
    self.apply_gas = 0
    self.apply_brake = 0
    self.last_sent_brake = 0  # friction brake in the last 0x315 sent (the stopping brake rises from it)
    self.bolt_gas_only = False  # the Bolt's camera long is dropping the friction brake under gas (BOLT_GAS_ONLY_*)
    # Bolt No-ACC with pedal: the regen paddle, only when the panda has the BOLT_CC_PEDAL path (bolt_cc_paddle.py)
    self.bolt_cc_paddle = BoltCcRegenPaddle() if CP.carFingerprint in CC_REGEN_PADDLE_CAR and CP.safetyConfigs and \
      CP.safetyConfigs[0].safetyParam & GMSafetyFlags.BOLT_CC_PEDAL else None
    # Engine camera-ACC / SDGM cars under openpilot long (user report 2026-11-26, Traverse): the end of a stop stepped
    # the brake up (41 -> 52, entering stopping) and down (52 -> 40, in the instant the car stopped). The Malibus are
    # engine cars too (user request 2026-11-26: the ASCM harness with a SASCM, and the gateway Malibu); their hold is
    # CP.stopAccel's -2.0 (brake 200), above STOP_SMOOTH_MAX_BRAKE, so their settle never starts and the hold comes at
    # standstill as before. EVs (the Bolts: their stop hold follows the stock camera's, which their ECM needs) and
    # CC-only cars keep their stops.
    self.smooth_stop = is_engine_acc_long(CP)
    self.stop_ease_pct = 0  # StopBrakeEase, read every 0.5 s
    self.stop_ease_speed = 4. / 3.6  # StopBrakeEaseSpeed, m/s
    self.stop_ease_cancelled = False
    self.stop_ease_not_slowing = 0
    self.stop_ease_commands = 0
    self.stop_ease_floor = STOP_EASE_MIN_BRAKE  # not eased below this; rises in a stop that slows too little
    self.stop_ease_target = None  # what the last command was easing the brake down to, None when it was not easing
    self.stop_ease_a_ego = 0.  # aEgo at the last eased command
    self.traverse_stop = self.CP.carFingerprint == CAR.CHEVROLET_TRAVERSE  # its user's changes of 2026-12-24
    self.stop_ease_give_back = STOP_EASE_GIVE_BACK_TRAVERSE if self.traverse_stop else STOP_EASE_GIVE_BACK
    self.stop_ease_bite_commands = STOP_EASE_BITE_COMMANDS if self.traverse_stop else 0
    self.stop_creep_added = 0  # the creep brake's counts in this command's brake (Traverse, not in soft hold)
    self.brake_bite_commands = 0  # 25 Hz commands in a row with STOP_EASE_MIN_BRAKE or more sent, up to STOP_EASE_BITE_COMMANDS
    self.stop_ease_applied = False  # easing lowered the brake in this stop
    self.stop_ease_given_up = False  # easing ended for this stop because the car was not slowing or took too long
    self.stop_rolling = False  # this stop was seen rolling (not standstill) while stopping
    self.stop_standstill_seen = False  # and has reached standstill since
    self.stop_settle_brake = None  # the brake kept just after standstill (STOP_SETTLE_COMMANDS), None when not settling
    self.stop_settle_left = 0
    self.stop_settle_commands = STOP_SETTLE_COMMANDS  # StopBrakeSettleTime, read every 0.5 s
    self.stop_settle_start = 0
    self.stop_hold_delay_commands = 0
    self.stop_request_brake = None  # the stopping request's own brake in this command, below the hold floor
    self.stop_creep_pct = 100  # StopCreepBrake, read every 0.5 s
    self.stop_keep_brake = 0  # brake sent at the first standstill above the hold (creep brake, no easing), kept
    self.apply_speed = 0 # kans: button spam
    self.frame = 0
    self.last_steer_frame = 0
    self.last_steer_active = False  # the active bit of the last ASCMLKASteeringCmd sent
    # Bolt No-ACC (user request 2026-12-25): when steering turns off, send the first inactive command at the active rate.
    # At the inactive rate the bus is silent for up to 100 ms after an active command with torque, whenever the counter
    # happens to be in sync with the camera's. A Bolt EV latched its LKA fault 9 s after such a gap (log #100); that the
    # gap causes the fault is not proven.
    self.prompt_steer_off = CP.carFingerprint == CAR.CHEVROLET_BOLT_CC
    # Same car (user request 2026-12-29): slowing down to the minimum steer speed, the torque is back at zero when the
    # steering ends there.
    self.steer_fade = LowSpeedSteerFade(CP.minSteerSpeed, DT_CTRL) if CP.carFingerprint == CAR.CHEVROLET_BOLT_CC else None
    self.last_button_frame = 0
    self.cancel_counter = 0
    self.pedal_steady = 0.

    self.lka_steering_cmd_counter = 0
    self.lka_icon_status_last = (False, False)

    self.params = CarControllerParams(self.CP)
    # set by card while joystickd drives (RC 2 remote control); only then the steering ramps run at the panda maximum
    self.joystick_mode = False
    self.joystick_steer_params = JoystickSteerRamp(self.params)
    self.panda_rt_guard = PandaRtGuard(self.params.PANDA_MAX_RT_DELTA, self.params.PANDA_RT_INTERVAL_MS)
    self.params_ = Params() # kans: button spam
    self.traverse_sdgm_long = bool(
      CP.carFingerprint == CAR.CHEVROLET_TRAVERSE and CP.openpilotLongitudinalControl
      and CP.networkLocation == NetworkLocation.fwdCamera
      and CP.safetyConfigs and CP.safetyConfigs[0].safetyParam & GMSafetyFlags.HW_SDGM
    )
    self.fcw_warning_test = FcwWarningTest() if self.traverse_sdgm_long else None
    self.stock_fcw_replay = stock_fcw_replay_supported(CP)

    self.packer_pt = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    self.packer_obj = CANPacker(DBC[self.CP.carFingerprint][Bus.radar])
    self.packer_ch = CANPacker(DBC[self.CP.carFingerprint][Bus.chassis])

    self.long_pitch = False
    self.use_ev_tables = False
    self.cluster_take_steering_mode = 0
    self.cluster_take_steering_supported = self.traverse_sdgm_long
    # TraverseCoastBrake (default 0, read every 0.5 s): weak pid braking requests get no friction brake
    # (CarControllerParams.coast_brake). Only on the Traverse SDGM openpilot-long setup its table was fitted on.
    self.coast_brake_supported = self.traverse_sdgm_long
    self.coast_brake = False

    self.pitch =FirstOrderFilter(0., 0.09 * 4, DT_CTRL * 4)  # runs at 25 Hz
    self.accel_g = 0.0
    # GM: AutoResume
    self.activateCruise_after_brake = False
    self.v_cruise_carrot = VCruiseCarrot(self.CP)
    # 트래버스 오픈파일럿 롱컨: 오토리쥼/오토크루즈 모듈 사용
    self.traverse_long = CP.carFingerprint == CAR.CHEVROLET_TRAVERSE and CP.openpilotLongitudinalControl
    self.auto_resume = GMAutoResume(self.CP, self.params) if self.traverse_long else None
    # Traverse with a comma pedal: taps the accelerator out of the ECM's ACC standstill when starting (traverse_pedal.py)
    self.traverse_pedal = TraversePedalTap() if supports_traverse_pedal(CP) else None
    self.pedal_counter = 0  # its own 4-bit counter: the comma pedal skips a frame whose counter does not step by one
    # Bolt ACC with pedal, BoltPedalLongMode 1: camera long, with the pedal only tapped to leave the ECM's ACC standstill
    # (see below). Mode 2 (PEDAL_LONG) runs StarPilot's whole longitudinal flow instead (self.bolt_acc_pedal).
    self.bolt_acc_pedal_sng = CP.carFingerprint == CAR.CHEVROLET_BOLT_ACC_PEDAL and CP.enableGasInterceptorDEPRECATED and \
                              not CP.flags & GMFlags.PEDAL_LONG.value
    # Mode 1 and the same car on camera long without a pedal (values.is_bolt_camera_long): one ECM, so they share its
    # stop hold, apply through a resume and the standby gap; only the pedal tap is mode 1's (user request 2026-11-28).
    self.bolt_camera_long = is_bolt_camera_long(CP)
    # BoltLowSpeedBrake (bolt_low_speed_brake.py, user request 2026-12-04): 2 also keeps a small friction brake under a
    # low-speed deceleration request (PREFILL); read every 0.5 s with the other Params below
    self.bolt_low_speed_brake = BOLT_LOW_SPEED_BRAKE_DEFAULT
    self.bolt_start_from_stop = False  # this start sent its own gas side from a stop: the hysteresis runs through it
    self.bolt_start_seen_stop = False  # this start came out of stopping or has had the wheels still
    self.bolt_last_long_state = LongCtrlState.off  # LongControl's state in the frame before
    self.bolt_stop_roll_frames = 0  # frames of this stop rolling without slowing (BOLT_STOP_ROLL_*)
    self.bolt_stop_roll_from = None  # the brake being sent when this stop's raise began
    self.bolt_stop_speeds = deque(maxlen=BOLT_STOP_ROLL_WINDOW + 1)  # |vEgo| of this stop's last second
    # Bolt ACC with pedal, BoltPedalLongMode 2: StarPilot's whole longitudinal flow replaces the carrot one below (none of
    # carrot's SET/RES button features, 0x2CB, 0x2CD or 0x3D1), and stock ACC is cancelled toward the camera.
    self.bolt_acc_pedal = BoltAccPedalLongController(CP, self.packer_pt, self.packer_ch) \
      if supports_bolt_acc_pedal_friction_experiment(CP) else None
    # Camera ACC / SDGM openpilot long (gas and friction brake meet at 0): keep a side near 0 (gas_brake_hysteresis.py)
    # and fade the brake side in after the coast (blend, user request 2026-11-25, every Chevrolet that has it)
    self.gas_brake_hysteresis = GasBrakeHysteresis(blend=True, blend_regen=CP.carFingerprint in EV_CAR) \
      if CP.openpilotLongitudinalControl and self.bolt_acc_pedal is None and has_gas_brake_step(self.params) else None
    self.btn_rc_pt = -1
    # 오토스톱 자동 끄기(AutoStopOff, 기본 0). 판다는 오파 롱컨(pcmCruise=False)에서만 0x1E1 UNPRESS 송신을 허용
    self.auto_stop_off = AutoStopOff() if self.traverse_long and not CP.pcmCruise else None
    self._params_rw = Params()
    self.auto_stop_off_enabled = self._read_auto_stop_off()
    self.last_other_btn_frame = -1000

  @staticmethod
  def calc_pedal_command(accel: float, long_active: bool, car_velocity) -> tuple[float, bool]:
    if not long_active: return 0., False
    press_regen_paddle = False

    if accel < -0.3: #-0.15:
      press_regen_paddle = True
      pedal_gas = 0
    else:
      # pedaloffset = 0.24
      pedaloffset = np.interp(car_velocity, [0., 3, 6, 30], [0.08, 0.175, 0.240, 0.240])
      pedal_gas = np.clip((pedaloffset + accel * 0.6), 0.0, 1.0)

      ####for safety.
      pedal_gas_max = np.interp(car_velocity, [0.0, 5, 30], [0.21, 0.3175, 0.3525])
      pedal_gas = np.clip(pedal_gas, 0.0, pedal_gas_max)
      ####for safety. end.

    return pedal_gas, press_regen_paddle

  def bolt_pedal_tap(self, CC, CS, actuators, stopping) -> bool:
    """Mode 1's pedal tap out of the ECM's standstill (see update)."""
    return bool(self.bolt_acc_pedal_sng and self.CP.enableGasInterceptorDEPRECATED and CC.longActive and not stopping and
                CS.out.cruiseState.standstill and actuators.accel > 0. and
                actuators.longControlState == LongCtrlState.starting and abs(CS.out.vEgo) <= self.CP.vEgoStarting)

  def update_bolt_stop_roll(self, CC, CS, actuators):
    """BOLT_STOP_ROLL_*: this stop's time with the wheels turning and not slowing, counted every frame."""
    if not (CC.longActive and actuators.longControlState == LongCtrlState.stopping) or CS.out.softHoldActive > 0:
      self.bolt_stop_roll_frames = 0
      self.bolt_stop_roll_from = None
      self.bolt_stop_speeds.clear()
      return
    speed = abs(CS.out.vEgo)
    self.bolt_stop_speeds.append(speed)
    full = len(self.bolt_stop_speeds) == self.bolt_stop_speeds.maxlen
    if full and not CS.out.standstill and speed > BOLT_STOP_ROLL_MIN_SPEED and \
       self.bolt_stop_speeds[0] - speed < BOLT_STOP_ROLL_MIN_FALL:
      self.bolt_stop_roll_frames += 1

  def bolt_stop_roll_brake(self, brake):
    """This command's stop brake for a stop that keeps rolling (BOLT_STOP_ROLL_*): `brake` (what would be sent) until
    the grace has passed, then what was being sent at that moment plus the raise, never below `brake` and never raised
    past BOLT_STOP_ROLL_MAX_BRAKE."""
    rolled = self.bolt_stop_roll_frames * DT_CTRL - BOLT_STOP_ROLL_GRACE
    if rolled <= 0.:
      return brake
    if self.bolt_stop_roll_from is None:
      self.bolt_stop_roll_from = brake
    raised = self.bolt_stop_roll_from + int(round(rolled * BOLT_STOP_ROLL_RATE))
    return max(brake, min(raised, max(BOLT_STOP_ROLL_MAX_BRAKE, self.bolt_stop_roll_from)))

  def ease_stop_brake(self, CC, CS, stopping):
    """Ease the brake off just before the stop, like a driver (StopBrakeEase, user request 2026-11-26): from
    StopBrakeEaseSpeed down to the stop the brake goes down to (100 - StopBrakeEase) % of the stopping brake, never
    below STOP_EASE_MIN_BRAKE; at standstill the hold is back at once (nothing is eased or ramped there) and easing is
    over for that stop. A car that is not decelerating (aEgo above STOP_EASE_MIN_DECEL, counted leakily up to
    STOP_EASE_CANCEL_COMMANDS, on the Traverse once the brake has had STOP_EASE_BITE_COMMANDS to act; a downhill, the
    creep) or a stop eased for longer than STOP_EASE_MAX_COMMANDS ends easing until LongControl leaves stopping. The
    brake goes down by a quarter of the gap per command (at least STOP_EASE_FALL) from what was sent. While the car slows
    by less than STOP_EASE_WEAK_DECEL it goes no further down, and comes back by STOP_EASE_GIVE_BACK per command unless
    that is getting better (user report 2026-12-23)."""
    ease_target, self.stop_ease_target = self.stop_ease_target, None  # any way out of easing below forgets it
    self.brake_bite_commands = min(self.brake_bite_commands + 1, STOP_EASE_BITE_COMMANDS) \
      if self.last_sent_brake >= STOP_EASE_MIN_BRAKE else 0
    if not (self.smooth_stop and CC.longActive and stopping):
      self.stop_ease_floor = STOP_EASE_MIN_BRAKE
      self.stop_ease_cancelled = False
      self.stop_ease_not_slowing = 0
      self.stop_ease_commands = 0
      self.stop_ease_applied = self.stop_ease_given_up = False
      self.stop_hold_delay_commands = 0
      return
    if CS.out.standstill:
      # stopped once: no easing again in this stop, also when the wheel speed comes back above the standstill threshold
      # (Codex review R2: 52 -> 38 -> 52 around it)
      self.stop_ease_cancelled = True
      self.stop_ease_target = ease_target  # the settle finishes what the last rolling command was easing down to
      return
    # An easing under way goes on when only the growing creep brake takes the brake over the limit; none starts there.
    max_brake = STOP_SMOOTH_MAX_BRAKE + (self.stop_creep_added if ease_target is not None else 0)
    if self.stop_ease_cancelled or self.stop_ease_pct <= 0 or not (0. < CS.out.vEgo < self.stop_ease_speed) or \
       not (STOP_EASE_MIN_BRAKE < self.apply_brake <= max_brake):
      return
    # a leaky count, so noise cannot keep it at 0 (Codex review R1: a creeping car at aEgo 0 stayed eased)
    if CS.out.aEgo > STOP_EASE_MIN_DECEL:
      # soft hold does not wait for the brake to bite: the hold is wanted as soon as before (Codex review 2026-12-24)
      if CS.out.softHoldActive > 0 or self.brake_bite_commands >= self.stop_ease_bite_commands:
        self.stop_ease_not_slowing += 1
    else:
      self.stop_ease_not_slowing = max(0, self.stop_ease_not_slowing - 1)
    self.stop_ease_commands += 1
    if self.stop_ease_not_slowing >= STOP_EASE_CANCEL_COMMANDS or self.stop_ease_commands > STOP_EASE_MAX_COMMANDS:
      self.stop_ease_cancelled = self.stop_ease_given_up = True
    if self.stop_ease_cancelled:
      return
    closeness = (self.stop_ease_speed - CS.out.vEgo) / self.stop_ease_speed  # 0 at the start speed, 1 at the stop
    eased = self.apply_brake * (1. - self.stop_ease_pct / 100. * closeness)
    if CS.out.aEgo > STOP_EASE_WEAK_DECEL:
      worse = ease_target is not None and CS.out.aEgo >= self.stop_ease_a_ego
      self.stop_ease_floor = max(self.stop_ease_floor, self.last_sent_brake) + (self.stop_ease_give_back if worse else 0)
    self.stop_ease_a_ego = CS.out.aEgo
    self.stop_ease_target = int(round(min(max(self.stop_ease_floor, eased), self.apply_brake)))
    # also when the weak deceleration above holds the brake where it is from the first command on: the stop settles
    self.stop_ease_applied = self.stop_ease_applied or eased < self.apply_brake
    self.apply_brake = self.fall_to(self.stop_ease_target, self.last_sent_brake)

  @staticmethod
  def fall_to(target, sent):
    """The next brake on the way down from `sent` to `target`: a quarter of the gap, at least STOP_EASE_FALL."""
    return int(round(max(target, sent - max(STOP_EASE_FALL, (sent - target) / 4.))))

  def creep_brake(self, CS, request):
    """Brake counts that make up for the engine's creep at low speed (STOP_CREEP_BP / STOP_CREEP_V at StopCreepBrake
    100 %), scaled by the braking request; 0 at standstill, above STOP_CREEP_BP[-1] or for a request above -0.05."""
    if not self.smooth_stop or self.stop_creep_pct <= 0 or CS.out.standstill or \
       not (0. < CS.out.vEgo < STOP_CREEP_BP[-1]):
      return 0
    scale = float(np.interp(request, [-0.3, -0.05], [1., 0.]))
    return int(round(float(np.interp(CS.out.vEgo, STOP_CREEP_BP, STOP_CREEP_V)) * scale * self.stop_creep_pct / 100.))

  def settle_stop_brake(self, CC, CS, stopping):
    """Keep the eased brake until the car has really stopped (StopBrakeEase on): at the first standstill of a stop that
    was rolling and eased (not given up for a creep / downhill / a too long stop), the brake stays at what was sent (at
    least STOP_EASE_MIN_BRAKE) for StopBrakeSettleTime (default STOP_SETTLE_COMMANDS; 0 starts the rise at once), then
    rises to the hold by STOP_BRAKE_RISE per command (a hold floor above STOP_SMOOTH_MAX_BRAKE, the Malibus': the gap to
    it over STOP_SETTLE_RISE_COMMANDS when that is more).
    Checked every command: a stopping request above STOP_SMOOTH_MAX_BRAKE (the request, not CP.stopAccel's hold floor,
    which is 200 on the Malibus), a road steeper than STOP_SETTLE_MAX_PITCH, soft hold and wheels turning again
    (standstill lost) end it at once (Codex review 2026-11-26 R1, R2); a stop settles once. Wheels turning again in a
    stop that has stood still get at least the standstill hold (-100 * CP.stopAccel), not the lower stopping brake."""
    if not (self.smooth_stop and CC.longActive and stopping):
      self.stop_rolling = self.stop_standstill_seen = False
      self.stop_settle_brake = None
      self.stop_keep_brake = 0
      return
    if CS.out.softHoldActive > 0:
      self.stop_settle_brake = self.stop_ease_target = None
      return
    if not CS.out.standstill:
      if self.stop_standstill_seen:
        # Rolling again in a stop that already stood still (user report 2026-11-26, Malibu ASCM 00000050: the car let
        # go of the mode 0xD hold 1.2 s after standstill and rolled to 0.37 m/s, and the brake sent fell from the
        # hold, 200, to the stopping brake, 73, because standstill was lost): at least the hold until it stands again.
        self.apply_brake = int(max(self.apply_brake, min(-100 * self.CP.stopAccel, self.params.MAX_BRAKE)))
      self.stop_rolling = True
      self.stop_settle_brake = None  # never kept while the wheels turn: the hold (or the stopping brake) at once
      return
    pitch = CC.orientationNED[1] if len(CC.orientationNED) > 1 else 0.
    request = self.apply_brake if self.stop_request_brake is None else self.stop_request_brake
    # The real hold: at the first standstill vEgo can still be above NEAR_STOP_BRAKE_PHASE, when this command's target is
    # only the stopping brake (Codex review 2026-12-23: the Malibu's brake, 42 against a request of 41, went to 200 at
    # once). While controlsd resumes no hold is coming.
    hold_floor = min(-100 * self.CP.stopAccel, self.params.MAX_BRAKE)
    hold = self.apply_brake if CC.cruiseControl.resume else int(max(self.apply_brake, hold_floor))
    if request > STOP_SMOOTH_MAX_BRAKE or abs(pitch) > STOP_SETTLE_MAX_PITCH:
      # a strong stop request or a steep road: the hold now, also mid-settle
      self.stop_settle_brake = self.stop_ease_target = None
    elif not self.stop_standstill_seen and self.stop_rolling and self.stop_ease_pct > 0 and self.stop_ease_applied and \
         not self.stop_ease_given_up and \
         (self.last_sent_brake < hold or (self.stop_ease_target is not None and self.stop_ease_target < hold)):
      self.stop_settle_brake = self.stop_settle_start = max(self.last_sent_brake, STOP_EASE_MIN_BRAKE)
      self.stop_settle_left = self.stop_settle_commands
    if not self.stop_standstill_seen and self.stop_settle_brake is None and self.stop_rolling and \
       self.last_sent_brake > self.apply_brake:
      # what was sent while rolling (the creep brake, without easing) is above the hold: keep it for this stop rather
      # than let go of brake in the instant the car stops
      self.stop_keep_brake = int(min(self.last_sent_brake, STOP_SMOOTH_MAX_BRAKE))
    self.stop_standstill_seen = True
    if self.stop_settle_brake is None:
      self.apply_brake = int(max(self.apply_brake, self.stop_keep_brake))
      return
    settling = self.stop_settle_left > 0
    if settling:
      self.stop_settle_left -= 1
    # The wheels can stop reading before the easing is done: the car still rolls 0.4-0.5 s, so finish it. After the settle
    # time a brake still above the hold goes down to that the same way.
    down_to = hold if not settling else self.stop_ease_target
    if down_to is not None and self.stop_settle_brake > down_to:
      self.stop_settle_brake = self.stop_settle_start = self.fall_to(down_to, self.stop_settle_brake)
      self.apply_brake = self.stop_settle_brake
      return
    if not settling:
      rise = STOP_BRAKE_RISE
      if hold_floor > STOP_SMOOTH_MAX_BRAKE:
        rise = max(STOP_BRAKE_RISE, (hold - self.stop_settle_start) / STOP_SETTLE_RISE_COMMANDS)
      self.stop_settle_brake += rise
    if self.stop_settle_brake >= hold:
      self.stop_settle_brake = None  # at the hold
      return
    self.apply_brake = int(self.stop_settle_brake)

  def update(self, CC, CS, now_nanos):
    test_fcw = self.fcw_warning_test.update(CS.out, CC) if self.fcw_warning_test is not None else False
    if self.traverse_pedal is not None:
      self.traverse_pedal.observe(CC, CS)  # every frame; the press itself only on the longitudinal commands below

    params = getattr(CS, 'control_params', None) or Params()  # card's, read outside its loop
    if self.frame % 50 == 0:
      steerMax = params.get_int("CustomSteerMax")
      steerDeltaUp = params.get_int("CustomSteerDeltaUp")
      steerDeltaDown = params.get_int("CustomSteerDeltaDown")
      if steerMax > 0:
        self.params.STEER_MAX = min(steerMax, self.params.STEER_MAX_EPS)
      # a stored value larger than the panda limits for this command rate is clipped to them
      if steerDeltaUp > 0:
        self.params.STEER_DELTA_UP = min(steerDeltaUp, self.params.max_custom_steer_delta_up())
      if steerDeltaDown > 0:
        self.params.STEER_DELTA_DOWN = min(steerDeltaDown, self.params.PANDA_MAX_RATE_DOWN)
      self.cluster_take_steering_mode = params.get_int("GmClusterTakeSteering")
      if self.coast_brake_supported:
        coast = read_int_param(params, "TraverseCoastBrake")  # an unreadable value keeps it off
        self.coast_brake = coast == 1
      if self.bolt_camera_long:
        self.bolt_low_speed_brake = read_low_speed_brake_mode(params)
      if self.traverse_pedal is not None:
        # an unreadable value keeps the last one, so a tap turned off stays off (Codex review 2026-12-13 R1)
        self.traverse_pedal.strength = tap_strength(read_int_param(params, "TraversePedalTap"), self.traverse_pedal.strength)
      if self.smooth_stop:
        # Params.get casts in Python and gives None for a value it cannot read; get_int's C++ parse would terminate
        # the process on such a value (Codex review R3). An unreadable StopBrakeEase turns easing off.
        pct = read_int_param(params, "StopBrakeEase")
        speed = read_int_param(params, "StopBrakeEaseSpeed")
        self.stop_ease_pct = int(np.clip(pct, 0, STOP_EASE_MAX_PCT)) if pct is not None else 0
        self.stop_ease_speed = float(np.clip(speed if speed is not None else 4, 1, STOP_EASE_SPEED_MAX)) / 3.6
        creep = read_int_param(params, "StopCreepBrake")  # an unreadable value keeps the default 100 %
        self.stop_creep_pct = 100 if creep is None else int(np.clip(creep, 0, STOP_CREEP_MAX_PCT))
        settle = read_int_param(params, "StopBrakeSettleTime")  # an unreadable value keeps the default 0.48 s
        if settle is None:
          self.stop_settle_commands = STOP_SETTLE_COMMANDS
        else:
          settle = int(np.clip(settle, 0, STOP_SETTLE_MAX_TIME))
          self.stop_settle_commands = (settle + STOP_SETTLE_TIME_PER_COMMAND // 2) // STOP_SETTLE_TIME_PER_COMMAND
    # The Bolt on camera long (mode 1 with the pedal, and the Bolt EUV without one) always takes carrot's pitch
    # compensation: in rlogs 0000005b--a8dd19d66c--10/--12 (2026-12-02, LongPitch off) starts on 6.7 % and 4.3 % grades
    # stood still on gas 100-370 while the stock camera asked for 1070-1500 (user report: "slight uphill, no restart",
    # "lurched off"), and carrot's speed PID (LongTuningKiV 0 there) has no integral to make up a grade. StarPilot's mode 2
    # runs its own acceleration PID with a narrower grade feed-forward instead.
    self.long_pitch = params.get_bool("LongPitch") or self.bolt_camera_long
    self.use_ev_tables = params.get_bool("EVTable")

    actuators = CC.actuators
    accel = brake_accel = actuators.accel
    hud_control = CC.hudControl
    hud_alert = hud_control.visualAlert
    hud_v_cruise = hud_control.setSpeed
    if hud_v_cruise > 70:
      hud_v_cruise = 0


    # Send CAN commands.
    can_sends = []

    # Traverse: no lateral request until the EBCM verified its sensors (lateral_sensors.py), from the newest carState.
    # controlsd already holds latActive off then; this also covers a carControl made before that carState and the
    # joystick path. The command goes out inactive, as for any latActive off.
    lat_active = CC.latActive and not CS.out.lateralSensorsNotReady
    if self.steer_fade is not None:
      self.steer_fade.update(CS.out.vEgo, CS.out.aEgo)

    # Steering (Active: 50Hz, inactive: 10Hz)
    steer_step = self.params.STEER_STEP if lat_active else self.params.INACTIVE_STEER_STEP

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      # Also send at 50Hz:
      # - on startup, first few msgs are blocked
      # - until we're in sync with camera so counters align when relay closes, preventing a fault.
      #   openpilot can subtly drift, so this is activated throughout a drive to stay synced
      out_of_sync = self.lka_steering_cmd_counter % 4 != (CS.cam_lka_steering_cmd_counter + 1) % 4
      if CS.loopback_lka_steering_cmd_ts_nanos == 0 or out_of_sync:
        steer_step = self.params.STEER_STEP

    if self.prompt_steer_off and self.last_steer_active and not lat_active:
      steer_step = self.params.STEER_STEP

    self.lka_steering_cmd_counter += 1 if CS.loopback_lka_steering_cmd_updated else 0

    # Avoid GM EPS faults when transmitting messages too close together: skip this transmit if we
    # received the ASCMLKASteeringCmd loopback confirmation too recently
    last_lka_steer_msg_ms = (now_nanos - CS.loopback_lka_steering_cmd_ts_nanos) * 1e-6
    if (self.frame - self.last_steer_frame) >= steer_step and last_lka_steer_msg_ms > MIN_STEER_MSG_INTERVAL_MS:
      # Initialize ASCMLKASteeringCmd counter using the camera until we get a msg on the bus
      if CS.loopback_lka_steering_cmd_ts_nanos == 0:
        self.lka_steering_cmd_counter = CS.pt_lka_steering_cmd_counter + 1

      if lat_active:
        new_torque = int(round(actuators.torque * self.params.STEER_MAX))
        limits = self.joystick_steer_params if self.joystick_mode else self.params
        faded = False
        if self.steer_fade is not None and not self.joystick_mode:
          allowed = self.steer_fade.allowed
          new_torque = int(max(-allowed, min(allowed, new_torque)))
          faded = abs(self.apply_torque_last) > allowed  # a slower custom down step would miss the fade
        if faded or driver_overrides(self.apply_torque_last, CS.out.steeringTorque, limits):
          limits = DriverOverrideRelease(limits)
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, limits)
      else:
        apply_torque = 0
      # stays inside the panda's 250 ms change limit even when the loop runs late and catches up
      apply_torque = self.panda_rt_guard.clip(apply_torque, now_nanos)

      self.last_steer_frame = self.frame
      self.last_steer_active = lat_active
      self.apply_torque_last = apply_torque
      idx = self.lka_steering_cmd_counter % 4
      can_sends.append(gmcan.create_steering_control(self.packer_pt, CanBus.POWERTRAIN, apply_torque, idx, lat_active))

    if self.bolt_acc_pedal is not None:
      # Pitch compensation is always on for this car: StarPilot's LongPitch defaults to on, carrot's to off.
      self.apply_gas, self.apply_brake = self.bolt_acc_pedal.update(CC, CS, self.frame, True, can_sends)
    elif self.CP.openpilotLongitudinalControl:
      hold = getattr(CS, "manual_auto_hold", None)
      manual_brake = hold.command(CS.out, CC.enabled or CC.longActive) if hold is not None and manual_hold_supported(self.CP) else 0

      if self.CP.carFingerprint in (CAR.CHEVROLET_VOLT):
        button_counter = (CS.buttons_counter + 1) % 4
        # Auto Cruise
        if CS.out.activateCruise and not CS.out.cruiseState.enabled:
          self.activateCruise_after_brake = False # 오토크루즈가 되기 위해 브레이크 신호는 OFF여야 함.
          if (self.frame - self.last_button_frame) * DT_CTRL > 0.04: # 25Hz(40ms 버튼주기)
            self.last_button_frame = self.frame
            can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.POWERTRAIN, button_counter, CruiseButtons.DECEL_SET))

        # GM: AutoResume
        elif actuators.longControlState == LongCtrlState.starting:
          if CS.out.cruiseState.enabled and not self.activateCruise_after_brake: #브레이크신호 한번만 보내기 위한 조건.
            idx = (self.frame // 4) % 4
            brake_force = -0.5  #롱컨캔슬을 위한 브레이크값(0.0 이하)
            apply_brake = self.brake_input(brake_force)
            # 브레이크신호 전송(롱컨 꺼짐)
            can_sends.append(gmcan.create_brake_command(self.packer_ch, CanBus.CHASSIS, apply_brake, idx))
            Params().put_bool_nonblocking("ActivateCruiseAfterBrake", True) # cruise.py에 브레이크 ON신호 전달
            self.activateCruise_after_brake = True # 브레이크신호는 한번만 보내고 초기화
      elif self.traverse_long:
        self.auto_resume.latch_activate(CS.out.activateCruise)
      else:
        auto_cruise_control = self.v_cruise_carrot.autoCruiseControl
        if not manual_brake and (CS.out.activateCruise or auto_cruise_control > 0) and \
           not CS.out.cruiseState.enabled:
          if (self.frame - self.last_button_frame) * DT_CTRL > 0.04:
            self.last_button_frame = self.frame
            can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.POWERTRAIN, (CS.buttons_counter + 1) % 4, CruiseButtons.DECEL_SET))
        
      # Gas/regen, brakes, and UI commands - all at 25Hz. The 2021-22
      # Trailblazer changes the 0x2CB counter phase between cold/inactive and
      # active ACC states, so follow that stock command rather than ASCM_2CD.
      longitudinal_command_due, idx = gmcan.get_longitudinal_command_timing(self.CP, CS, self.frame)
      # Every frame, not only those that send: an inactive or non-pid frame between two commands still ends the side
      # (Codex review 2026-11-20 R3).
      if self.bolt_camera_long:
        # Decided before this frame's hysteresis reset and update, so the first start command of its own is in it and a
        # pedal tap's frame (the tap replaces the start's gas: the same condition as the tap below) is out of it in the
        # same frame (Codex review 2026-12-02 R6/R7). Only a start that came out of stopping or has had the wheels still:
        # engaging (or the driver's gas ending) while rolling, even slowly, is no start from a stop (R3/R7). Up to twice
        # vEgoStarting, as LongControl decided starting on the carState before.
        starting = CC.longActive and actuators.longControlState == LongCtrlState.starting
        if not starting:
          self.bolt_start_seen_stop = False
          self.bolt_start_from_stop = False
        else:
          if CS.out.standstill or self.bolt_last_long_state == LongCtrlState.stopping:
            self.bolt_start_seen_stop = True
          if self.bolt_pedal_tap(CC, CS, actuators, CS.out.softHoldActive > 0):
            self.bolt_start_from_stop = False
          elif self.bolt_start_seen_stop and abs(CS.out.vEgo) <= 2. * self.CP.vEgoStarting:
            self.bolt_start_from_stop = True
        self.bolt_last_long_state = actuators.longControlState if CC.longActive else LongCtrlState.off
        self.update_bolt_stop_roll(CC, CS, actuators)
      # A Bolt start from a stop runs the gas/brake hysteresis through starting (on its gas side, as a start never asks
      # for regen, below), so pid takes over from that side under the hysteresis' own hold and fade-in rules: on a
      # downhill the pitch can take pid's first input below 0, which a fresh hysteresis sent straight to MAX_ACC_REGEN
      # (Codex review 2026-12-02 R2-R5; a separate coast rule had differed from the hysteresis at its edges). Not for the
      # one-frame start of engaging at speed, which would otherwise hold a brake request on the gas side (R3).
      hysteresis_starting = self.bolt_start_from_stop and actuators.longControlState == LongCtrlState.starting
      if self.gas_brake_hysteresis is not None and (not CC.longActive or CS.out.softHoldActive > 0 or
                                                    (actuators.longControlState != LongCtrlState.pid and
                                                     not hysteresis_starting)):
        self.gas_brake_hysteresis.reset()
      if not CC.longActive or CS.out.softHoldActive > 0 or actuators.longControlState != LongCtrlState.pid:
        # every frame, not only on commands: a 20 ms override between two commands must also make the next pid command
        # meet the ENTER limits again (Codex review 2026-12-15 R3)
        self.bolt_gas_only = False
      if longitudinal_command_due:
        # GM: softHold
        stopping = actuators.longControlState == LongCtrlState.stopping or CS.out.softHoldActive > 0

        # Pitch compensated acceleration;
        # TODO: include future pitch (sm['modelDataV2'].orientation.y) to account for long actuator delay
        if self.long_pitch and len(CC.orientationNED) > 1:
          self.pitch.update(CC.orientationNED[1])
          self.accel_g = ACCELERATION_DUE_TO_GRAVITY * apply_deadzone(self.pitch.x, PITCH_DEADZONE) # driving uphill is positive pitch
          accel += self.accel_g
          brake_accel = actuators.accel + self.accel_g * np.interp(CS.out.vEgo, BRAKE_PITCH_FACTOR_BP, BRAKE_PITCH_FACTOR_V)
        if self.bolt_camera_long and actuators.longControlState == LongCtrlState.starting:
          # A start never asks for regen: downhill a compensated start below 0 coasts instead of stepping to the Bolt's
          # maximum regen, which its gas lookup does right below 0 (Codex review 2026-12-02).
          accel = max(accel, 0.)

        at_full_stop = CC.longActive and CS.out.standstill
        near_stop = CC.longActive and (abs(CS.out.vEgo) < self.params.NEAR_STOP_BRAKE_PHASE)
        interceptor_gas_cmd = 0
        traverse_pedal_cmd = (0, 0)  # the Traverse pedal's (E, D) counts (traverse_pedal.tap_command)
        press_regen_paddle = False
        gas_brake_hysteresis_active = False
        self.stop_request_brake = None
        self.stop_creep_added = 0
        bolt_gas_only_was, self.bolt_gas_only = self.bolt_gas_only, False  # kept only by normal operation below
        if not CC.longActive:
          # ASCM sends max regen when not enabled
          self.apply_gas = self.params.INACTIVE_REGEN
          self.apply_brake = 0
        elif near_stop and stopping and (self.bolt_camera_long or not CC.cruiseControl.resume):
          # The Bolt on camera long keeps holding while LongControl is stopping even if controlsd's resume is set (the
          # plan's end speed crossing 0.1 m/s while shouldStop): it leaves the hold only when starting (mode 1: with the
          # tap; without a pedal: once the driver's RES or gas has taken the ECM out of its standstill).
          self.apply_gas = self.params.INACTIVE_REGEN
          self.apply_brake = int(min(-100 * self.CP.stopAccel, self.params.MAX_BRAKE))
          if self.smooth_stop:
            # Never below what the stopping request was getting (user report 2026-11-26: the brake went from carrot's
            # StoppingAccel 52 to CP.stopAccel's 40 in the very instant the car stopped, and the car rocked back).
            stop_request = brake_accel if self.long_pitch else actuators.accel
            stop_brake = int(round(np.interp(stop_request, self.params.BRAKE_LOOKUP_BP, self.params.BRAKE_LOOKUP_V)))
            creep = self.creep_brake(CS, stop_request)
            self.stop_creep_added = creep if self.traverse_stop and CS.out.softHoldActive == 0 else 0
            stop_brake += creep
            self.apply_brake = int(min(max(self.apply_brake, stop_brake), self.params.MAX_BRAKE))
            self.stop_request_brake = stop_brake
            pitch = CC.orientationNED[1] if len(CC.orientationNED) > 1 else 0.
            if not CS.out.standstill and CS.out.vEgo > 0. and not self.stop_standstill_seen and \
               STOP_EASE_MIN_BRAKE < stop_brake and STOP_SMOOTH_MAX_BRAKE < self.apply_brake and \
               stop_brake <= STOP_SMOOTH_MAX_BRAKE + (self.stop_creep_added if self.stop_ease_target is not None else 0) and \
               abs(pitch) <= STOP_SETTLE_MAX_PITCH and self.stop_ease_pct > 0 and not self.stop_ease_cancelled and \
               self.stop_hold_delay_commands < STOP_HOLD_DELAY_MAX_COMMANDS:
              # A hold floor far above the request (the Malibus' CP.stopAccel 200) waits for standstill: in the last
              # 0.1 m/s the request (and its easing) brakes, as on the cars whose floor is near it (user request
              # 2026-11-26; Malibu 00000050 stepped 73 -> 200 at 0.09 m/s, before standstill). Only while easing runs
              # (a car that is not slowing or a long stop ends it), with a request easing can act on, and for at most
              # STOP_HOLD_DELAY_MAX_COMMANDS; then the hold (Codex review 2026-11-26 P1).
              self.stop_hold_delay_commands += 1
              self.apply_brake = stop_brake
          if self.bolt_camera_long and CS.out.softHoldActive == 0:
            # a stop that kept rolling keeps what its brake has gone up to here too (BOLT_STOP_ROLL_*)
            self.apply_brake = int(min(self.bolt_stop_roll_brake(self.apply_brake), self.params.MAX_BRAKE))
          press_regen_paddle = False
        else:
          # Normal operation
          if self.CP.carFingerprint in EV_CAR and self.use_ev_tables:
            self.params.update_ev_gas_brake_threshold(CS.out.vEgo)
            self.apply_gas = int(round(np.interp(accel if self.long_pitch else actuators.accel, self.params.EV_GAS_LOOKUP_BP, self.params.GAS_LOOKUP_V)))
            self.apply_brake = int(round(np.interp(brake_accel if self.long_pitch else actuators.accel, self.params.EV_BRAKE_LOOKUP_BP, self.params.BRAKE_LOOKUP_V)))
          else:
            brake_request = brake_accel if self.long_pitch else actuators.accel
            self.apply_gas = int(round(np.interp(accel if self.long_pitch else actuators.accel, self.params.GAS_LOOKUP_BP, self.params.GAS_LOOKUP_V)))
            if self.coast_brake and not stopping and actuators.longControlState == LongCtrlState.pid:
              self.apply_brake = int(round(self.params.coast_brake(CS.out.vEgo, brake_request)))
            else:
              self.apply_brake = int(round(np.interp(brake_request, self.params.BRAKE_LOOKUP_BP, self.params.BRAKE_LOOKUP_V)))
            if self.gas_brake_hysteresis is not None and not stopping and \
               (actuators.longControlState == LongCtrlState.pid or hysteresis_starting):
              self.apply_gas, self.apply_brake = self.gas_brake_hysteresis.update(
                accel if self.long_pitch else actuators.accel, brake_accel if self.long_pitch else actuators.accel,
                self.apply_gas, self.apply_brake, self.params.ZERO_GAS, self.params.MAX_ACC_REGEN)
              gas_brake_hysteresis_active = True
            # a Traverse start that waits for the plan (longcontrol.py START_PLAN_MIN_ACCEL) brakes as pid does
            waiting_start = self.traverse_stop and actuators.longControlState == LongCtrlState.starting and actuators.accel < 0.
            if self.apply_brake > 0 and (actuators.longControlState in (LongCtrlState.pid, LongCtrlState.stopping) or waiting_start):
              # the share of the brake side the hysteresis is sending, so its fade-in stays a fade-in
              share = self.gas_brake_hysteresis.blend if gas_brake_hysteresis_active else 1.
              creep = self.creep_brake(CS, brake_accel if self.long_pitch else actuators.accel) * share
              self.stop_creep_added = int(round(creep)) if self.traverse_stop and CS.out.softHoldActive == 0 else 0
              self.apply_brake = int(min(self.apply_brake + int(round(creep)), self.params.MAX_BRAKE))
          if self.bolt_camera_long and self.bolt_low_speed_brake >= BOLT_LOW_SPEED_BRAKE_PREFILL and \
             actuators.longControlState == LongCtrlState.pid and not stopping and not CS.out.standstill and \
             self.apply_gas <= self.params.ZERO_GAS:
            # Below 15 km/h the Bolt's friction brake bites 0.5-0.8 s after it is asked for and regen does next to
            # nothing: keep a small share of a deceleration request on it even where the hysteresis coasts or fades in,
            # so what follows rises from it (bolt_low_speed_brake.py PREFILL, user request 2026-12-04). Never with gas.
            prefill = brake_prefill(CS.out.vEgo, brake_accel if self.long_pitch else actuators.accel)
            self.apply_brake = int(min(max(self.apply_brake, prefill), self.params.MAX_BRAKE))
          if self.bolt_camera_long:
            # No friction brake under gas (user request 2026-12-15). The Bolt drops its drive torque whenever the
            # friction brake is asked for, even a few counts that build no pressure: 0x214's ACC braking bit comes on
            # and the axle torque (0xD3) falls to about 0 within 0.1-0.16 s whatever 0x2CB asks. Bolt ACC with pedal
            # 2efbab78, 000000b0--65ffb7b4e7--73 (2026-12-14), a 5 % uphill at 8-11 km/h behind a lead: 14 requests of
            # 1-6 counts under 230-300 Nm of gas each took the axle torque from 240-310 to -20..-40 Nm and the car to
            # -0.55..-0.69 m/s^2 for a -0.03..-0.17 request, then the torque came back 0.2-0.3 s after the brake left:
            # a buck about every 1.2 s. The pitch made both: the gas side takes all of it, the brake side none below
            # 5 m/s (BRAKE_PITCH_FACTOR), so a slightly negative request on an uphill drives and brakes at once. A
            # pitch-compensated gas input at or above 0 counts on gravity for the request; if the pitch is overestimated
            # the controller's request keeps falling until it does not. The brake stays as before for a request stronger
            # than BOLT_GAS_ONLY_MIN_ACCEL (the pitch is not trusted that far), below BOLT_GAS_ONLY_MIN_SPEED (a stop
            # being made, rolling back), out of D/L, outside pid (starting, stopping) and with no gas (nothing to cut,
            # so the BoltLowSpeedBrake prefill stays). Entering needs the stricter ENTER limits, so a value hovering at a
            # limit does not toggle the brake (Codex review 2026-12-15 R1/R2). On the brake side (regen) nothing
            # changes, and its fade-in starts from the 0 sent, as after any gas phase.
            gas_input = accel if self.long_pitch else actuators.accel
            if actuators.longControlState == LongCtrlState.pid and not stopping and gas_input >= 0. and \
               self.apply_gas > self.params.ZERO_GAS and actuators.accel >= BOLT_GAS_ONLY_MIN_ACCEL and \
               CS.out.vEgo >= BOLT_GAS_ONLY_MIN_SPEED and CS.out.gearShifter in BOLT_GAS_ONLY_GEARS:
              self.bolt_gas_only = bolt_gas_only_was or (
                actuators.accel >= BOLT_GAS_ONLY_ENTER_ACCEL and CS.out.vEgo >= BOLT_GAS_ONLY_ENTER_SPEED and
                self.apply_gas >= self.params.ZERO_GAS + BOLT_GAS_ONLY_ENTER_GAS)
            if self.bolt_gas_only:
              self.apply_brake = 0
          # Don't allow any gas above inactive regen while stopping
          # FIXME: brakes aren't applied immediately when enabling at a stop
          if stopping:
            self.apply_gas = self.params.INACTIVE_REGEN
            if self.bolt_camera_long and CS.out.softHoldActive == 0:
              self.apply_brake = int(min(self.bolt_stop_roll_brake(self.apply_brake), self.params.MAX_BRAKE))  # BOLT_STOP_ROLL_*
          if self.CP.carFingerprint in CC_ONLY_CAR:
            # gas interceptor only used for full long control on cars without ACC
            interceptor_gas_cmd, press_regen_paddle = self.calc_pedal_command(actuators.accel, CC.longActive, CS.out.vEgo)

        if self.gas_brake_hysteresis is not None and not gas_brake_hysteresis_active:
          self.gas_brake_hysteresis.reset()
        self.ease_stop_brake(CC, CS, stopping)
        self.settle_stop_brake(CC, CS, stopping)
        # not again once the stop has reached standstill: wheels turning after it get the hold at once (the settle above
        # may have left the last sent brake below it)
        if self.smooth_stop and CC.longActive and stopping and not CS.out.standstill and not self.stop_standstill_seen and \
           0. < CS.out.vEgo < STOP_SMOOTH_MAX_SPEED and \
           self.last_sent_brake < self.apply_brake <= \
           STOP_SMOOTH_MAX_BRAKE + (self.stop_creep_added if self.stop_ease_applied and self.stop_ease_pct > 0 else 0):
          # The stopping brake rises from what was sent, not in one step (user report 2026-11-26: entering stopping
          # near 1 km/h stepped the brake 41 -> 52 just before the stop): a quarter of the gap per command, at least
          # STOP_BRAKE_RISE, so it still reaches the stopping brake within a few commands. Only the gentle end of a
          # stop, while still rolling forward (Codex review: a stop entered at speed with -2.0 was delayed 0.5 s; a
          # standstill hold after an AutoResume creep release or entering soft hold was below its floor for 0.2-0.3 s;
          # rolling back at -2.1 m/s in drive must brake at once).
          rise = max(STOP_BRAKE_RISE, (self.apply_brake - self.last_sent_brake) / 4.)
          self.apply_brake = int(min(self.apply_brake, self.last_sent_brake + rise))

        sng_tap = self.CP.enableGasInterceptorDEPRECATED and self.apply_gas > self.params.INACTIVE_REGEN and CS.out.cruiseState.standstill
        if self.bolt_acc_pedal_sng:
          # Only while LongControl is starting and the car has not rolled past vEgoStarting either way (a rollback has
          # negative vEgo): if the ECM still reports standstill once the car moves, stop tapping instead of holding the
          # pedal while 0x2CB and the brake are overridden (Codex review 2026-11-18). LongControl's own (positive) start
          # request decides, not the pitch-compensated gas: this car's start can be as low as 0.15 m/s^2, which a
          # downhill turns into regen, and the ECM then never left its standstill (Codex review 2026-11-20 R2). Inactive
          # and soft hold frames keep blocking it, as INACTIVE_REGEN did before (Codex review 2026-11-20 N1).
          sng_tap = self.bolt_pedal_tap(CC, CS, actuators, stopping)
        if sng_tap:
          # "Tap" the accelerator pedal to re-engage ACC
          interceptor_gas_cmd = self.params.SNG_INTERCEPTOR_GAS
          self.apply_brake = 0
          press_regen_paddle = False
          self.apply_gas = self.params.INACTIVE_REGEN
        if self.traverse_pedal is not None:
          # The generic tap above never runs here (the Traverse's cruiseState.standstill is always cleared); this one
          # reads the ECM's own state. The newest plan first, so a start guard that has just arrived holds this command
          # (AutoResume reads it again below; Codex review 2026-12-13 R1).
          self.auto_resume.refresh_plan(self.frame)  # AutoResume keeps this reading for the rest of the command (R2)
          rest_d = getattr(CS, "traverse_pedal_rest_d", None)  # no resting D learned yet: no tap
          pedal_ok = pedal_healthy(getattr(CS, "traverse_pedal_state", -1), getattr(CS, "traverse_pedal_ts_nanos", 0),
                                   now_nanos) and rest_d is not None
          tap = self.traverse_pedal.update(CC, CS, stopping, bool(manual_brake), self.auto_resume.start_blocked,
                                           pedal_ok, now_nanos)
          if tap > 0:
            # The press replaces the start's gas and brake until the ECM has left its standstill, so the start's gas
            # (CP.startAccel) is not already waiting in 0x2CB when the ECM begins to take it.
            traverse_pedal_cmd = tap_command(rest_d, tap)
            self.apply_brake = 0
            self.apply_gas = self.params.INACTIVE_REGEN

        if self.CP.flags & GMFlags.CC_LONG.value:
          if CC.longActive and CS.out.vEgo > self.CP.minEnableSpeed:
            # Using extend instead of append since the message is only sent intermittently
            can_sends.extend(gmcan.create_gm_cc_spam_command(self.packer_pt, self, CS, actuators))
        if self.CP.enableGasInterceptorDEPRECATED:
          pedal_idx = idx
          if self.traverse_pedal is not None:
            # The 2-bit 0x2CB index went 3 -> 0, and the comma pedal drops a frame whose 4-bit counter does not step by
            # one: a release could wait a command (Codex review 2026-12-13 R1)
            self.pedal_counter = (self.pedal_counter + 1) % 16
            # Only the tap ever presses this pedal, with its own channel layout (E, D = 2 E; traverse_pedal.py)
            can_sends.append(create_traverse_pedal_command(*traverse_pedal_cmd, self.pedal_counter))
          else:
            if self.bolt_cc_paddle is not None:
              paddle_frames, paddle_pressed = self.bolt_cc_paddle.update(
                self.packer_pt, CanBus.POWERTRAIN, self.CP, CC.enabled, CC.longActive, CS.out.gearShifter,
                CS.out.regenBraking, CS.out.vEgo, CS.out.aEgo, actuators.aTarget, interceptor_gas_cmd <= 0.)
              if paddle_pressed:
                interceptor_gas_cmd = 0.  # no gas while openpilot holds the paddle
              can_sends.extend(paddle_frames)
            can_sends.append(create_gas_interceptor_command(self.packer_pt, interceptor_gas_cmd, pedal_idx))
        if self.CP.carFingerprint not in CC_ONLY_CAR:
          at_full_stop = CC.longActive and CS.out.standstill
          near_stop = CC.longActive and (abs(CS.out.vEgo) < self.params.NEAR_STOP_BRAKE_PHASE)
          friction_brake_bus = CanBus.CHASSIS
          # GM Camera exceptions
          # TODO: can we always check the longControlState?
          if self.CP.networkLocation == NetworkLocation.fwdCamera and self.CP.carFingerprint not in CC_ONLY_CAR:
            at_full_stop = at_full_stop and stopping
            sdgm_brake = self.CP.safetyConfigs[0].safetyParam & GMSafetyFlags.HW_SDGM
            friction_brake_bus = CanBus.CAMERA if sdgm_brake else CanBus.POWERTRAIN


          # The Bolt ACC with pedal holds a stop like its stock camera ACC (0x2CB FullStop with friction brake mode 0xD,
          # as on the Bolt EUV without a pedal); without them its ECM went from Active to Faulted 3.2 s after a stop
          # (rlog 0000001d--96a597633a--10, 2026-11-19). The hold already ends when LongControl starts (stopping above),
          # which is when the pedal taps.
          if self.CP.autoResumeSng and not self.bolt_acc_pedal_sng:
            resume = actuators.longControlState != LongCtrlState.starting or CC.cruiseControl.resume
            at_full_stop = at_full_stop and not resume

          # The Bolt on camera long keeps apply=1 while enabled, as its stock camera does through a stop and a resume:
          # dropping it at the ECM's standstill turned the ECM's ACC Off, and the next apply=1 then left it Faulted
          # (rlog 0000001d--96a597633a--10, 2026-11-19, the Bolt ACC with pedal; the Bolt EUV has the same ECM). StarPilot
          # drops it only for its Volt SNG option. It also lets the panda grant control on a button-less engage.
          if CC.cruiseControl.resume and CS.pcm_acc_status == AccState.STANDSTILL and not self.bolt_camera_long:
            acc_engaged = False
          else:
            acc_engaged = CC.enabled

          gated_from = (self.apply_gas, self.apply_brake)
          self.apply_gas, self.apply_brake, at_full_stop, near_stop = gmcan.apply_driver_gas_override(
            self.CP.carFingerprint, CS.out.gasPressed, self.params.INACTIVE_REGEN,
            self.apply_gas, self.apply_brake, at_full_stop, near_stop,
          )
          self.apply_gas, self.apply_brake, at_full_stop, near_stop, acc_engaged = gmcan.apply_stock_longitudinal_gate(
            self.CP.carFingerprint, CS.cam_stock_long_active, self.params.INACTIVE_REGEN,
            self.apply_gas, self.apply_brake, at_full_stop, near_stop, acc_engaged,
          )
          if self.gas_brake_hysteresis is not None and (self.apply_gas, self.apply_brake) != gated_from:
            # the stock gate or the driver's gas replaced the command: the side it picked was never sent (Codex R4)
            self.gas_brake_hysteresis.reset()

          send_gas = self.apply_gas
          if self.traverse_long:
            brake_in = self.apply_brake
            send_gas, self.apply_brake, at_full_stop, acc_engaged = self.auto_resume.update(
              CC, CS, self.frame, self.apply_gas, self.apply_brake, at_full_stop, lambda btn: self.send_btn(CS, can_sends, btn),
              bool(manual_brake))
            if self.apply_brake < brake_in:
              # AutoResume took the brake off (its creep release can open 1 s into a stop, inside a StopBrakeSettleTime of
              # up to 1 s): the settle is over, so a release that is called off gets the hold back at once, not the eased
              # brake rising from where it was (Codex review 2026-11-26 P1)
              self.stop_settle_brake = None
            # 판다는 2CB apply 상승 에지로 권한을 주므로, 오픈파일럿이 꺼져 있으면 apply와 가스 펄스를 내보내지 않음
            acc_engaged = acc_engaged and CC.enabled
            # With the pedal the start is its tap and then CP.startAccel: AutoResume's AccelForce pulse (default 1346, the
            # maximum gas, meant to push 0x2CB through the ECM's standstill, which never moved the car) would go out with the
            # tap and right after the ECM wakes (Codex review 2026-12-13 R1)
            if not CC.longActive or self.traverse_pedal is not None:
              send_gas = self.apply_gas
          elif not manual_brake and actuators.longControlState in [LongCtrlState.stopping, LongCtrlState.starting]:
            if (self.frame - self.last_button_frame) * DT_CTRL > 0.04:
              self.last_button_frame = self.frame
              can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.POWERTRAIN, (CS.buttons_counter + 1) % 4, CruiseButtons.RES_ACCEL))
          # GasRegenCmdActive needs to be 1 to avoid cruise faults. It describes the ACC state, not actuation
          can_sends.append(gmcan.create_gas_regen_command(self.packer_pt, CanBus.POWERTRAIN, send_gas, idx,
                                                          acc_engaged, at_full_stop, self.CP.carFingerprint))
          if manual_brake:
            self.apply_brake = manual_brake
            near_stop, at_full_stop = True, False
          if self.gas_brake_hysteresis is not None:
            # what is really sent: the brake fade continues from it (AutoResume / the manual hold may have replaced it)
            self.gas_brake_hysteresis.note_sent(self.apply_brake)
          self.last_sent_brake = self.apply_brake
          can_sends.append(gmcan.create_friction_brake_command(self.packer_ch, friction_brake_bus, self.apply_brake,
                                                               idx, CC.enabled, near_stop, at_full_stop, self.CP))

          # Send dashboard UI commands (ACC status)
          send_fcw = hud_alert == VisualAlert.fcw or test_fcw
          dashboard_speed_kph = get_acc_dashboard_speed_kph(self.CP, hud_v_cruise * CV.MS_TO_KPH)
          dashboard_gap_level = None
          if self.traverse_sdgm_long or self.bolt_camera_long:
            # Request up to three display bars even in standby, without asserting ACC active. The Bolt's stock camera
            # (the Bolt ACC with pedal's, the same camera as the Bolt EUV's) sends its gap there too (0x370 00 02 22 cd 00 00 before engaging, rlog
            # 00000028--02c4808d1b--21); with 0 the cluster kept an old gap while the comma showed the new one after a
            # gap press (user report 2026-11-21: cluster 2, comma 3).
            dashboard_gap_level = min(hud_control.leadDistanceBars, 3) if CS.out.canValid and CS.out.cruiseState.available else 0
          is_trailblazer = self.CP.carFingerprint == CAR.CHEVROLET_TRAILBLAZER
          stock_acc_status = CS.cam_acc_status if is_trailblazer else None
          # Reverse/park and a stock ACC veto must retain the Trailblazer
          # camera state instead of reasserting ACCCmdActive from CC.enabled.
          dashboard_enabled = gmcan.get_acc_dashboard_enabled(
            self.CP.carFingerprint, CC.enabled, CS.out.gearShifter == GearShifter.drive,
            CS.cam_stock_long_active, stock_acc_status,
          )

          # The panda blocks the camera's (Malibu: the ASCM's) 0x370 here, so its FCW only reaches the car through
          # this frame.
          stock_fcw_alert = CS.cam_fcw_alert if self.stock_fcw_replay else 0

          # Do not emit the generic invalid Trailblazer state during startup;
          # wait at most one camera cycle for a stock 0x370 template.
          if not is_trailblazer or stock_acc_status is not None:
            can_sends.append(gmcan.create_acc_dashboard_command(self.packer_pt, CanBus.POWERTRAIN, dashboard_enabled,
                                                                dashboard_speed_kph, hud_control, send_fcw,
                                                                stock_acc_status, gap_level=dashboard_gap_level,
                                                                stock_fcw_alert=stock_fcw_alert))
      else:
        # to keep accel steady for logs when not sending gas
        accel += self.accel_g

      # Radar needs to know current speed and yaw rate (50hz),
      # and that ADAS is alive (10hz)
      # Traverse receives stock radar traffic without these ASCM replacement messages. Behind a live ASCM (Malibu ASCM
      # harness) the ASCM still sends them on the object bus, so openpilot's copies would collide (StarPilot ASCM_INT too).
      if not self.CP.radarUnavailable and self.CP.carFingerprint != CAR.CHEVROLET_TRAVERSE and \
         self.CP.carFingerprint not in ASCM_INT_CAR:
        tt = self.frame * DT_CTRL
        time_and_headlights_step = 10
        if self.frame % time_and_headlights_step == 0:
          idx = (self.frame // time_and_headlights_step) % 4
          can_sends.append(gmcan.create_adas_time_status(CanBus.OBSTACLE, int((tt - self.start_time) * 60), idx))
          can_sends.append(gmcan.create_adas_headlights_status(self.packer_obj, CanBus.OBSTACLE))

        speed_and_accelerometer_step = 2
        if self.frame % speed_and_accelerometer_step == 0:
          idx = (self.frame // speed_and_accelerometer_step) % 4
          can_sends.append(gmcan.create_adas_steering_status(CanBus.OBSTACLE, idx))
          can_sends.append(gmcan.create_adas_accelerometer_speed_status(CanBus.OBSTACLE, abs(CS.out.vEgo), idx))

      if self.CP.networkLocation == NetworkLocation.gateway and self.frame % self.params.ADAS_KEEPALIVE_STEP == 0:
        can_sends += gmcan.create_adas_keepalive(CanBus.POWERTRAIN)

      # TODO: integrate this with the code block below?
      if (
          (self.CP.flags & GMFlags.PEDAL_LONG.value)  # Always cancel stock CC when using pedal interceptor
          or (self.CP.flags & GMFlags.CC_LONG.value and not CC.enabled)  # Cancel stock CC if OP is not active
      ) and CS.out.cruiseState.enabled:
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.04:
          self.last_button_frame = self.frame
          can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.POWERTRAIN, (CS.buttons_counter + 1) % 4, CruiseButtons.CANCEL))

    else:
      # While car is braking, cancel button causes ECM to enter a soft disable state with a fault status.
      # A delayed cancellation allows camera to cancel and avoids a fault when user depresses brake quickly
      self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

      # Stock longitudinal, integrated at camera
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.04:
        if self.cancel_counter > CAMERA_CANCEL_DELAY_FRAMES:
          self.last_button_frame = self.frame
          can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.CAMERA, (CS.buttons_counter + 1) % 4, CruiseButtons.CANCEL))

    if self.CP.networkLocation == NetworkLocation.fwdCamera:
      # Silence "Take Steering" alert sent by camera, forward PSCMStatus with HandsOffSWlDetectionStatus=1.
      # GmClusterTakeSteering instead reports hands-off while openpilot's own DM alert is up, so the stock
      # camera can show its "Take Steering" message on the cluster. Steering commands are unchanged.
      if self.frame % 10 == 0:
        hands_off = self.cluster_take_steering_supported and \
          cluster_take_steering_requested(self.cluster_take_steering_mode, hud_control)
        can_sends.append(gmcan.create_pscm_status(self.packer_pt, CanBus.CAMERA, CS.pscm_status, hands_off=hands_off))

    if self.auto_stop_off is not None:
      self._update_auto_stop_off(CC, CS, can_sends, now_nanos)

    new_actuators = actuators.as_builder()
    new_actuators.accel = accel
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.gas = self.apply_gas
    new_actuators.brake = self.apply_brake
    new_actuators.speed = self.apply_speed # kans: button spam

    self.frame += 1
    return new_actuators, can_sends

  def _read_auto_stop_off(self):
    try:
      return self._params_rw.get_int("AutoStopOff") == 1
    except Exception:
      return False

  def _update_auto_stop_off(self, CC, CS, can_sends, now_nanos):
    if self.frame % 10 == 0:
      self.auto_stop_off_enabled = self._read_auto_stop_off()
    # Other 0x1E1 senders (auto cruise SET, auto resume RES) keep their own counters. While we press and briefly
    # after, drop their frames so no two injected frames share a counter slot; otherwise keep 1 s away from them.
    # CANCEL is never dropped: it stays queued and aborts our attempt instead.
    others = [dat for addr, dat, _ in can_sends if addr == 0x1E1]
    if others:
      cancel = any(((dat[5] >> 4) & 0x7) == CruiseButtons.CANCEL for dat in others)
      if self.auto_stop_off.holds_bus() and not cancel:
        can_sends[:] = [m for m in can_sends if m[0] != 0x1E1]
        cloudlog.warning(f"[gm autostopoff] dropped other 0x1E1 while pressing: {[d.hex() for d in others]}")
      else:
        self.last_other_btn_frame = self.frame
    now = feature_now_ns(now_nanos)
    # A CarState without these inputs (e.g. a test stand-in) reads as stale, so nothing is pressed.
    latch_ts = getattr(CS, 'auto_stop_off_ts', 0)
    latch = getattr(CS, 'auto_stop_off', 0)
    latch_fresh = fresh(latch_ts, now, LATCH_MAX_AGE_NS)
    can_ok = (getattr(CS.out, 'canValid', False) and not getattr(CS.out, 'canTimeout', True) and
              fresh(getattr(CS, 'button_frame_ts', 0), now, BUTTON_MAX_AGE_NS))
    press = self.auto_stop_off.update(
      enabled=self.auto_stop_off_enabled,
      latch_fresh=latch_fresh,
      latch=latch,
      counter=int(CS.buttons_counter),
      standstill=CS.out.standstill,
      cruise_engaged=CS.out.cruiseState.enabled,
      op_enabled=CC.enabled,
      can_ok=can_ok,
      buttons_idle=getattr(CS, 'buttons_idle', False),
      driver_switch=getattr(CS, 'button_auto_stop_pressed', False),
      other_btn_recent=(self.frame - self.last_other_btn_frame) < 100,
      latch_zero_seen=getattr(CS, 'auto_stop_off_zero_seen', False),
    )
    if press:
      can_sends.append(gmcan.create_buttons(self.packer_pt, CanBus.POWERTRAIN, (int(CS.buttons_counter) + 1) % 4,
                                            CruiseButtons.UNPRESS, park_brake=getattr(CS, 'button_park_brake', 0),
                                            auto_stop_off=1))
    if self.auto_stop_off.event is not None:
      cloudlog.warning(f"[gm autostopoff] {self.auto_stop_off.event} latch={latch} fresh={latch_fresh}")

  # 버튼 송신 (첫 송신때만 BCM 카운터를 읽고 이후 자체 증가)
  def send_btn(self, CS, can_sends, cruise_btn):
    bus = self.auto_resume.button_bus()
    if self.btn_rc_pt < 0:
      self.btn_rc_pt = int(CS.buttons_counter) & 0x3
    self.btn_rc_pt = (self.btn_rc_pt + 1) & 0x3
    can_sends.append(gmcan.create_buttons(self.packer_pt, bus, self.btn_rc_pt, cruise_btn))

  # GM: AutoResume
  def brake_input(self, brake_force):
    MAX_BRAKE = 400
    ZERO_GAS = 0.0

    if brake_force > 0.0:
      raise ValueError("brake_force는 0.0이하라야 됨.")

    scaled_brake = max(0, min(MAX_BRAKE, int(brake_force * -100)))  # -를 +로 변환
    return -scaled_brake
