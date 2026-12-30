import math
import time
import numpy as np

from openpilot.cereal import car
from openpilot.common.constants import CV
from openpilot.selfdrive.carrot.carrot_man_input import get_carrot_man
from openpilot.selfdrive.carrot.deceleration_source import speed_camera_kph
from openpilot.selfdrive.carrot.lead_entry import LeadEntryPreview, fresh as entry_fresh, preview_vehicle
from openpilot.selfdrive.carrot.cruise_gap import cruise_gap_levels, next_gap_personality, supported_gap_levels
from openpilot.selfdrive.carrot.bluetooth.model import BLUETOOTH_CANCEL, CommandReader, REMOTE_BUTTONS, WEB_RUNTIME, \
  WEB_SPEED_ACTIONS
from openpilot.selfdrive.car.toyota_pcm_speed import ToyotaPcmSetSpeedSync
from openpilot.selfdrive.controls.lib.upstream_long import uses_upstream_long

from opendbc.car import structs
from opendbc.car.gm.values import CAR as GM_CAR, GMFlags, is_bolt_camera_long
# Stock-ACC cars whose cluster set speed is always shown. Not the Malibu CC: openpilot drives it with cruise buttons
# while it reports pcmCruise, so its own target must stay on screen (Codex review 2026-11-20).
# The Bolts with the factory ACC too (2026-12-04, Codex review R1): on the stock ACC openpilot sends it only cancel.
STOCK_SET_SPEED_DISPLAY_CARS = (GM_CAR.CHEVROLET_TRAVERSE, GM_CAR.CHEVROLET_MALIBU_ASCM, GM_CAR.CHEVROLET_BOLT_EUV,
                                GM_CAR.CHEVROLET_BOLT_ACC_PEDAL)
# The planner drives a set speed in cluster numbers times vCluRatio on these (the Bolt cluster table, 2026-12-04), so
# SpeedFromPCM 1 takes the PCM set speed in cluster numbers too; the raw one would be scaled down a second time, and a
# No-ACC Bolt on button long would then press DECEL_SET at its own set speed, again and again (Codex review R1).
PCM_SET_IN_CLUSTER_CARS = (GM_CAR.CHEVROLET_BOLT_EUV, GM_CAR.CHEVROLET_BOLT_ACC_PEDAL, GM_CAR.CHEVROLET_BOLT_CC)
GearShifter = structs.CarState.GearShifter


def driver_button_engage_only(CP) -> bool:
  """openpilot-longitudinal cars whose panda grants control only from the driver's SET/RES on the wheel, never from a
  0x2CB apply: the Bolt ACC with pedal in StarPilot mode (BoltPedalLongMode 2, GMFlags.PEDAL_LONG = 1; mode 1 runs
  camera long, where the panda grants control from 0x2CB) and the Malibu ASCM harness with a SASCM on openpilot
  longitudinal (Codex review 2026-11-21)."""
  fingerprint = getattr(CP, "carFingerprint", "")
  if fingerprint == "CHEVROLET_BOLT_ACC_PEDAL":
    return bool(getattr(CP, "enableGasInterceptorDEPRECATED", False)) and bool(int(getattr(CP, "flags", 0)) & 1)
  return fingerprint == "CHEVROLET_MALIBU_ASCM" and bool(getattr(CP, "openpilotLongitudinalControl", False))


# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
V_CRUISE_INITIAL_EXPERIMENTAL_MODE = 105
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
# CancelButtonMode 2: a short press acts as mode 0 (cruise only); a long press switches Always Lateral on or off for
# this drive (card's own value, sent in carState.alwaysLateral; the saved AlwaysLateral is not touched) instead of
# only turning steering off.
CANCEL_MODE_TOGGLE_ALWAYS_LATERAL = 2
# While a wheel button is held, its own frames must keep arriving (GM 0x1E1 is 33 Hz; Traverse logs show gaps up to
# 43 ms): the parser calls a message valid for 10 periods, which would hide a lost release.
BUTTON_FRAME_MAX_AGE_NS = 100_000_000
ALWAYS_LATERAL_PARAM = "AlwaysLateral"
# Keep automatic re-engagement out of parking/full-lock turns. Hyundai EPS
# fault avoidance begins at 85 degrees, so leave margin below that boundary.
AUTO_CRUISE_MAX_STEERING_ANGLE = 70.0
WEB_SPEED_STEP = 5  # km/h, the Carrot web remote's set-speed buttons (VCruiseCarrot._web_speed_step)
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}


def is_hold_interlock_active(CS) -> bool:
  return CS.brakeHoldActive or CS.parkingBrake


class VCruiseHelper:
  def __init__(self, CP):
    self.CP = CP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric):
    self.v_cruise_kph_last = self.v_cruise_kph

    if CS.cruiseState.available:
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, enabled, is_metric)
        self.v_cruise_cluster_kph = self.v_cruise_kph
        self.update_button_timers(CS, enabled)
      else:
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      self.v_cruise_kph = V_CRUISE_UNSET
      self.v_cruise_cluster_kph = V_CRUISE_UNSET

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
    if long_press and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise):
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    self.v_cruise_kph = np.clip(round(self.v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX)

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, experimental_mode: bool) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    initial = V_CRUISE_INITIAL_EXPERIMENTAL_MODE if experimental_mode else V_CRUISE_INITIAL

    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_initialized:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(np.clip(CS.vEgo * CV.MS_TO_KPH, initial, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph



from openpilot.common.params import Params
#from openpilot.selfdrive.selfdrived.events import Events
#EventName = log.OnroadEvent.EventName

GM_GAP_MENU_FRAMES = 350  # 3.5 s at 100 Hz, StarPilot's display_timer


def has_gm_gap_menu(CP) -> bool:
  """GM with its camera: the cluster shows a following-gap menu for the wheel's distance button."""
  return getattr(CP, "brand", "") == "gm" and not (int(getattr(CP, "flags", 0)) & GMFlags.NO_CAMERA.value)


# A gas tap (set speed +10, or cruise on) is a push of its own, shorter than 0.4 s. A foot resting on the press threshold, or a
# pedal sensor that jumps, makes presses of 0.02-0.1 s with gaps just as short: each counted as a tap and the set speed ran
# 70 -> 150 in 0.53 s (Bolt without ACC, rlog 0000001a--096289e150--43) and 30 -> 100 -> 150 (Bolt EUV, rlog
# 00000116--9366dae51b--9). Where only the press is known, a tap is 0.1 s long after 0.3 s with the foot off.
# Real taps can be shorter: on the Traverse 0.04-0.29 s, down to 0.13 s after the one before, and those limits let 5 of 13 through
# (rlogs 00000368 and 00000369, 2026-12-28/29). Where the way of the pedal is known (gas_pedal_sample) that tells them apart: a tap
# comes from the rest position and goes well past the threshold, a resting foot stays around it.
GAS_TAP_LONG_FRAMES, GAS_TAP_LONG_REST_FRAMES = 10, 30
GAS_TAP_MIN_FRAMES, GAS_TAP_MIN_REST_FRAMES = 3, 10  # with a known way
# Depths, from -1 with the foot off to 0 at the threshold. Resting feet: -0.5 to 0.3, taps: from -1 to 0.4-3.6. The second sample
# from the end counts, not the outermost: one alone (they come every 0.02 s) may be a jump of the sensor. -inf is one for certain,
# as on the Bolt EUV above, and then there was no tap. Nor when three samples are lower than the rest position: a pedal let go
# springs back that far for two at most, and that faulty one stayed there.
GAS_TAP_OFF_DEPTH, GAS_TAP_DEPTH = -0.6, 0.3
GAS_REST_DEPTH_MIN = -1.65
GAS_REST_SAMPLES = 25  # the last 0.5 s with the foot off


class VCruiseCarrot:
  button_frame_ts: int | None = None  # newest wheel-button frame time, set by card each frame (GM)
  # this drive's Always Lateral from a long cancel press (CancelButtonMode 2), None until one: card's own value, sent
  # to controlsd in carState.alwaysLateral and never stored, so the next drive starts from the saved setting
  _always_lateral_drive: bool | None = None
  _always_lateral_saved = False  # the saved AlwaysLateral, read with the other settings
  _drive_id = 0  # deviceState.startedMonoTime of the drive card is in; 0 until known and while offroad
  gas_pedal_sample: tuple[int, float] | None = None  # set by card each frame, for cars whose pedal is measured: (time, depth)
  _gas_rest_frames = GAS_TAP_LONG_REST_FRAMES  # frames the foot was off before the current press
  _gas_rest_depths: tuple[float, ...] = ()  # the last samples of them
  _gas_press_depths: tuple[float, ...] = ()  # the two deepest samples of the current press, the deepest last
  _gas_sample_time: int | None = None  # of the sample that was looked at last
  _gas_press_engaged = False  # the current press began while engaged
  _gas_flicker = False  # the last press began before the foot was really off
  _gas_bounce = False  # the press _gas_tok reports was no push of its own, so no tap
  _had_drive = False  # card has been in a drive (a later drive id is one card was not restarted for)
  # card was started within a drive another card had already reached its loop in (card.py: CarParams was already
  # there); _restart_off: the first drive it learns is that drive, so it cannot know what a long cancel set before
  _card_restarted = False
  _restart_off = False
  # Hyundai, Kia and Genesis: upstream's set speed, gap and paddle handling (controls/lib/upstream_long.py)
  _upstream_long = False
  _road_limit_live = False
  _speed_up_limit = 0
  lead_entry = None
  _preview_accel = None
  stock_adopt_pending = False  # set by card: that hand-over may still come (also before the camera's first SCC frame)
  stock_adopt_kph = 0.  # set by card from Hyundai CAN-FD carstate: stock SCC set speed while a restart hand-over waits
  _paddle_resume_kph = 0  # PaddleMode 2: set speed to restore after a rolling hand-off to a stop (0 = none)
  _paddle_resume_cnt = 0

  def __init__(self, CP, card_restarted=False):
    self.CP = CP
    self._upstream_long = uses_upstream_long(CP)
    self.lead_entry = LeadEntryPreview() if preview_vehicle(CP) and not CP.pcmCruise else None
    self._card_restarted = card_restarted
    self.bluetooth_commands = CommandReader('cruise')
    self.web_speed_commands = CommandReader('speed', root=WEB_RUNTIME, actions=WEB_SPEED_ACTIONS)
    self.frame = 0
    self.params_memory = Params("/dev/shm/params")
    self.params = Params()
    self.v_cruise_kph = 20 #V_CRUISE_UNSET
    self.v_cruise_cluster_kph = 20 #V_CRUISE_UNSET
    self.v_cruise_kph_last = 20
    self._cruise_speed_initialized = False
    self.toyota_pcm_speed_sync = ToyotaPcmSetSpeedSync(V_CRUISE_MAX)

    self.enabled_last = False

    self.long_pressed = False
    self.button_cnt = 0
    self.button_prev = ButtonType.unknown
    self._button_press_can_ok = False  # CAN arrived valid on every frame since that press
    # A GM cluster (any GM with its camera) opens its following-gap menu on the first distance press and changes the
    # gap only on presses while that menu is up. StarPilot does the same ("Only change driving personality if the menu
    # is open (GM only)": display_timer 350 frames). Changing on every press left the comma one step ahead of the
    # cluster (Bolt ACC w Pedal rlog 00000034--85cda4f166--12, user report 2026-11-23).
    self._gm_gap_menu = has_gm_gap_menu(CP)
    self._gm_gap_menu_last_press = -GM_GAP_MENU_FRAMES
    self.button_long_time = 40
    self.button_big_step = False  # VW stage-2 (swipe) press -> immediate +10 (round) on release
    self._resume_button_active = False
    # The Bolt on camera long keeps the ECM's standstill and leaves it on the driver's RES (opendbc gm CarState). A RES
    # pressed in that standstill only resumes, even when the ECM goes active before it is released: the release then
    # saw no standstill and raised the set speed (80 -> 81, or 90 with CruiseButtonMode 2; Codex review 2026-11-28 R2-2).
    # Upstream's VCruiseHelper keeps the standstill of the press for the same reason (button_change_states).
    self._standstill_res_guard = is_bolt_camera_long(CP)
    self._standstill_res_active = False

    self.is_metric = True

    self.v_ego_kph_set = 0
    self._cruise_speed_min, self._cruise_speed_max = 5, 161
    self._cruise_speed_unit = 10
    self._cruise_speed_unit_basic = 1
    self._cruise_button_mode = 2
    self._cancel_button_mode = 0
    self._lfa_button_mode = 0
    self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")

    self._gas_pressed_count = 0
    self._gas_pressed_count_last = 0
    self._gas_pressed_value = 0
    self._gas_tok_timer = int(0.4 / 0.01) # 0.4 sec
    self._gas_tok = False
    self.speedcam_gas_tok_consumed = False  # set by card when carstate spent this tap on a camera skip
    self._brake_pressed_count = 0
    self._soft_hold_count = 0
    self._soft_hold_active = 0
    self.soft_hold_on_cancel = self.params.get_bool("SoftHoldOnCancel")
    self._cruise_ready = False
    self._cruise_cancel_state = False
    self._pause_auto_speed_up = False
    self._activate_cruise = 0
    # Cars whose panda grants longitudinal control only from the driver's SET/RES (see _cruise_control and
    # driver_button_engage_only).
    self._driver_button_engage_only = driver_button_engage_only(CP)
    # card sets it every frame from the car's CarState.resume_allowed() (GM Traverse: the ECM holds a set speed)
    self.resume_allowed = True
    self._cruise_available = False
    self._hold_interlock_active = False
    self._steering_interlock_active = False
    self._lat_enabled = self.params.get_int("AutoEngage") > 0
    self._v_cruise_kph_at_brake = 0
    self.cruise_state_available_last = False

    self._paddle_decel_active = False
    self.carrot_cruise_active = False

    #self.events = []
    self.xState = 0
    self.trafficState = 0
    self.aTarget = 0
    self.nRoadLimitSpeed = 30
    self._set_speed_road_limit = 0
    self.navigation_set_speed = self.params.get_bool("NavigationSetSpeed")
    self.desiredSpeed = 250
    self.road_limit_kph = 30
    self.nRoadLimitSpeed_last = 30

    self.carrot_cmd_index_last = 0
    self.carrot_cmd_index = 0
    self.carrot_cmd = ""
    self.carrot_arg = ""


    self._cancel_timer = 0
    self.d_rel = 0
    self.v_rel = 0
    self.v_lead_kph = 0
    self.model_v_kph = 0

    self._log_timer = 0
    self._log_timeout = int(3/0.01)
    self.log = ""

    self.autoCruiseControl = 0
    self.autoCruiseControl_cancel_timer = 0
    self.AutoSpeedUptoRoadSpeedLimit = 0.0
    self.autoGasCancelSpeed = 30
    self.e2e_long_enabled = False
    self.e2e_long = False

    self.useLaneLineSpeed = self.params.get_int("UseLaneLineSpeed")
    self.useLaneLineSpeedApply = self.useLaneLineSpeed


  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def _add_log(self, log):
    if len(log) == 0:
      self._log_timer = max(0, self._log_timer - 1)
      if self._log_timer <= 0:
        self.log = ""
        #self.event = -1
    else:
      self.log = log
      #self.event = event
      self._log_timer = self._log_timeout

  def _sync_always_lateral_drive(self, sm):
    """Keep this drive's Always Lateral with the drive (deviceState.startedMonoTime), every card frame.

    A new drive starts from the saved setting: card keeps the long-cancel value only in memory, so nothing from an
    earlier drive (a late or failed write, a missed ignition-off) can come back (Codex review 2026-12-06 rounds 1-6).
    A card restarted within the drive (card.py tells it from CarParams, which manager clears on the onroad
    transition and card writes before its loop) does not know what a long cancel set before, so in CancelButtonMode 2
    Always Lateral stays off until the next long press, also when the saved setting is on: the driver may have turned
    it off (rounds 6-7). A later drive this card was not restarted for (manager missed the ignition-off) starts the
    steering allowance as a new card would, not as the last drive left it. A cancel held across the change is not
    this drive's press (rounds 3-4)."""
    drive_id = sm['deviceState'].startedMonoTime
    if drive_id == self._drive_id:
      return
    first_drive = drive_id > 0 and not self._had_drive
    later_drive = drive_id > 0 and self._had_drive
    self._had_drive = self._had_drive or drive_id > 0
    self._drive_id = drive_id
    self._button_press_can_ok = False
    self._always_lateral_drive = None
    self._restart_off = first_drive and self._card_restarted
    if self._restart_off and self._cancel_button_mode == CANCEL_MODE_TOGGLE_ALWAYS_LATERAL:
      self._add_log("Always lateral off (restarted)")
    if later_drive:
      self._lat_enabled = self.params.get_int("AutoEngage") > 0  # as __init__

  def always_lateral_now(self) -> bool:
    """carState.alwaysLateral for controlsd: this drive's value from a long cancel press, else off in
    CancelButtonMode 2 for a card restarted within the drive, else the saved setting; false before the drive is known
    (card's first frames before deviceState) and offroad. The restart's off follows the mode: modes 0 and 1 never
    switch it, so they keep the saved setting (Codex review 2026-12-06 round 7)."""
    if self._drive_id <= 0:
      return False
    if self._always_lateral_drive is not None:
      return self._always_lateral_drive
    if self._restart_off and self._cancel_button_mode == CANCEL_MODE_TOGGLE_ALWAYS_LATERAL:
      return False
    return self._always_lateral_saved

  def _toggle_always_lateral(self, CS, remote=None):
    """Long cancel in CancelButtonMode 2: switch Always Lateral for this drive.

    Each long press flips what applies now (always_lateral_now: this drive's value, else the saved AlwaysLateral as
    card last read it, the value it sends); card sends the result to controlsd in carState.alwaysLateral. It is kept
    for this drive only and the saved setting is never written (user request 2026-12-06).
    Turning it on also allows steering now (as SET/RES would), so it steers right away without engaging; turning it
    off also drops the steering allowance, as the other modes' long press does. It works in any gear, Park included
    (a cancel in P no longer shuts the device down, 2026-12-05). A wheel press counts only if CAN arrived valid on
    every frame it was held: the long press is counted in card frames from the press, which go on without CAN, so a
    release lost while CAN was out would otherwise read as a long press. Nothing while the drive is not known
    (card's first frames before deviceState, or offroad): there is no drive to switch it for, and a press from then
    must not become the next drive's choice (Codex review 2026-12-06 round 3).
    """
    if not self._drive_id:
      return
    if not self._can_fresh(CS):
      return
    if remote is None and not self._button_press_can_ok:
      return
    always_lateral = not self.always_lateral_now()
    self._always_lateral_drive = always_lateral
    self._lat_enabled = always_lateral
    self._add_log("Always lateral " + ("on" if always_lateral else "off"))

  def _can_fresh(self, CS) -> bool:
    """CAN arrived on this card frame (card fills radarInput before the cruise update) and is valid, and for brands
    that report it (button_frame_ts, set by card), the newest wheel-button frame is recent."""
    if not (CS.canValid and not CS.canTimeout and CS.radarInput.canPacketCount > 0):
      return False
    ts = self.button_frame_ts
    return ts is None or 0 <= CS.radarInput.lastCanMonoTime - ts <= BUTTON_FRAME_MAX_AGE_NS

  def _current_speed_for_initial_resume(self):
    return max(self.v_ego_kph_set, self._cruise_speed_min)

  def _navigation_set_speed(self, CS):
    speed = self._current_speed_for_initial_resume()
    limit = getattr(self, '_set_speed_road_limit', 0)
    if (not getattr(self, 'navigation_set_speed', False)
        or getattr(self.CP, 'pcmCruise', True) or not getattr(self.CP, 'openpilotLongitudinalControl', False)
        or not CS.canValid or not CS.cruiseState.available or CS.gearShifter != GearShifter.drive
        or CS.brakePressed or (CS.gasPressed and self.disengage_on_accelerator) or CS.brakeHoldActive or CS.parkingBrake
        or not 0 < limit <= self._cruise_speed_max):
      return None
    return min(self._cruise_speed_max, max(speed, limit + (5 if limit == 30 else 10)))

  def update_params(self, is_metric):
    unit_factor = 1.0 if is_metric else CV.MPH_TO_KPH
    if self.frame % 10 == 0:
      self.navigation_set_speed = self.params.get_bool("NavigationSetSpeed")
      self.autoCruiseControl = self.params.get_int("AutoCruiseControl") * unit_factor
      if self._upstream_long:
        self.autoCruiseControl = self.params.get_int("AutoCruiseControl")  # mode index, independent of speed units
      # 트래버스 SDGM 롱컨: 합성 SET이 ECM에 닿지 않고 2CB apply만으로 켜면 0.5초 뒤 크루즈 폴트. 자동 체결 금지
      if getattr(self.CP, 'carFingerprint', None) == GM_CAR.CHEVROLET_TRAVERSE and getattr(self.CP, 'openpilotLongitudinalControl', False):
        self.autoCruiseControl = 0
      self.soft_hold_on_cancel = self.params.get_bool("SoftHoldOnCancel")
      self._always_lateral_saved = self.params.get_bool(ALWAYS_LATERAL_PARAM)
      self.autoGasTokSpeed = self.params.get_int("AutoGasTokSpeed") * unit_factor
      self.autoGasCancelSpeed = self.params.get_int("AutoGasCancelSpeed") * unit_factor
      self.autoGasSyncSpeed = self.params.get_int("AutoGasSyncSpeed")
      self.applyModelSpeed = self.params.get_float("ApplyModelSpeed") * 0.01
      self.autoSpeedUptoRoadSpeedLimit = self.params.get_float("AutoSpeedUptoRoadSpeedLimit") * 0.01
      self.autoRoadSpeedAdjust = self.params.get_float("AutoRoadSpeedAdjust") * 0.01
      self.e2e_long_enabled = self.params.get_int("ExperimentalAutospeed") > 0

      useLaneLineSpeed = self.params.get_int("UseLaneLineSpeed") * unit_factor
      if self.useLaneLineSpeed != useLaneLineSpeed:
        self.useLaneLineSpeedApply = useLaneLineSpeed
      self.useLaneLineSpeed = useLaneLineSpeed

      self.speed_from_pcm = self.params.get_int("SpeedFromPCM")
      self._cruise_speed_unit = self.params.get_int("CruiseSpeedUnit")
      self._cruise_button_long_delay = self.params.get_int("CruiseButtonLongDelay")
      self._cruise_speed_unit_basic = self.params.get_int("CruiseSpeedUnitBasic")
      self._paddle_mode = self.params.get_int("PaddleMode")
      self._cruise_button_mode = self.params.get_int("CruiseButtonMode")
      self._cancel_button_mode = self.params.get_int("CancelButtonMode")
      self._lfa_button_mode = self.params.get_int("LfaButtonMode")
      self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
      self.autoRoadSpeedLimitOffset = self.params.get_int("AutoRoadSpeedLimitOffset")
      self.autoNaviSpeedSafetyFactor = self.params.get_float("AutoNaviSpeedSafetyFactor") * 0.01
      self.cruiseOnDist = self.params.get_float("CruiseOnDist") * 0.01
      cruiseSpeed1 = self.params.get_float("CruiseSpeed1") * unit_factor
      cruiseSpeed2 = self.params.get_float("CruiseSpeed2") * unit_factor
      cruiseSpeed3 = self.params.get_float("CruiseSpeed3") * unit_factor
      cruiseSpeed4 = self.params.get_float("CruiseSpeed4") * unit_factor
      cruiseSpeed5 = self.params.get_float("CruiseSpeed5") * unit_factor
      if cruiseSpeed1 <= 0:
        if self.autoRoadSpeedLimitOffset < 0:
          cruiseSpeed1 = self.nRoadLimitSpeed * self.autoNaviSpeedSafetyFactor
        else:
          cruiseSpeed1 = self.nRoadLimitSpeed + self.autoRoadSpeedLimitOffset
      self._cruise_speed_table = [cruiseSpeed1, cruiseSpeed2, cruiseSpeed3, cruiseSpeed4, cruiseSpeed5]

  def _update_carrot_man(self, sm):
    carrot_man = get_carrot_man(sm)
    self._set_speed_road_limit = 0
    if carrot_man is not None:
      self.nRoadLimitSpeed = carrot_man.nRoadLimitSpeed
      # Navigation app (1, 2 with SDI) or KISA (2) keeps the limit fresh. 3-6 are stock-navi events (decel, section, bump,
      # limit) that leave carrot_serv's last value in place: tester route 505 (12-15) seg 2 held boot 30 under a bump
      # event while the sign showed 50, seg 25 held an old 60 on a 30 road.
      self._road_limit_live = (getattr(carrot_man, 'activeCarrot', 0) in (1, 2) or
                               bool(getattr(carrot_man, 'externalNavigationActive', False) and getattr(carrot_man, 'roadLimitSpeedValid', False)))
      if getattr(carrot_man, 'externalNavigationActive', False) and getattr(carrot_man, 'roadLimitSpeedValid', False):
        self._set_speed_road_limit = self.nRoadLimitSpeed
      # E2E: the only slowdown the planner keeps is a speed camera's, so it alone may auto-engage (Codex review 2026-12-21)
      self.desiredSpeed = speed_camera_kph(carrot_man) if getattr(self, 'e2e_long', False) else carrot_man.desiredSpeed
      self.carrot_cmd_index = carrot_man.carrotCmdIndex
      self.carrot_cmd = carrot_man.carrotCmd
      self.carrot_arg = carrot_man.carrotArg
    else:
      self.nRoadLimitSpeed = 0
      self._road_limit_live = False
      self.desiredSpeed = 250
      self.carrot_cmd = ""
      self.carrot_arg = ""

  def _open_gm_gap_menu(self) -> bool:
    """A wheel distance press on a GM cluster: True when it only opens the gap menu (no change)."""
    was_open = self.frame - self._gm_gap_menu_last_press < GM_GAP_MENU_FRAMES
    self._gm_gap_menu_last_press = self.frame
    return not was_open

  def update_v_cruise(self, CS, sm, is_metric):
    prior_cruise_kph = self.v_cruise_kph
    self._add_log("")
    self.update_params(is_metric)
    self._sync_always_lateral_drive(sm)
    self.frame += 1
    if CS.gearShifter != GearShifter.drive:
      self.autoCruiseControl_cancel_timer = 20 * 100  # 20 sec
    else:
      self.autoCruiseControl_cancel_timer = max(0, self.autoCruiseControl_cancel_timer - 1)

    CC = sm['carControl']
    # the web set-speed buttons trust carControl.enabled only while it is current (SubMaster keeps the last one)
    self._web_cc_ok = bool(sm.alive.get('carControl', False) and sm.valid.get('carControl', False))
    # E2E 가감속 제어 as the planner applies it (longitudinalPlan.e2eLong), or as it is about to: the 100 Hz driver's
    # mode with the toggle, before the 20 Hz plan catches up or while it is missing. Either one keeps the set speed the
    # driver's (Codex review 2026-12-21: one ACC frame on a stale plan set 90 -> 40 for good).
    plan_e2e = bool(sm.alive['longitudinalPlan'] and getattr(sm['longitudinalPlan'], 'e2eLong', False))
    self.e2e_long = plan_e2e or bool(getattr(self, 'e2e_long_enabled', False) and sm['selfdriveState'].experimentalMode)
    self._update_carrot_man(sm)
    self._speed_up_limit = self._live_road_limit(CS)  # 0 = carrot_serv's limit may be stale: no model speed-up raise
    if sm.alive['longitudinalPlan']:
      lp = sm['longitudinalPlan']
      self.xState = lp.xState
      self.trafficState = lp.trafficState
      self.aTarget = lp.aTarget
    if sm.alive['radarState']:
      lead = sm['radarState'].leadOne
      self.d_rel = lead.dRel if lead.status else 0
      self.v_rel = lead.vRel if lead.status else 0
      self.v_lead_kph = lead.vLeadK * CV.MS_TO_KPH if lead.status else 0
    if sm.alive['drivingModelData']:
      self.model_v_kph = sm['drivingModelData'].action.desiredVelocity * CV.MS_TO_KPH

    self.v_cruise_kph_last = self.v_cruise_kph
    self.is_metric = is_metric

    self._cancel_timer = max(0, self._cancel_timer - 1)

    #self.events = []
    self.v_ego_kph_set = int(CS.vEgoCluster * CV.MS_TO_KPH + 0.5)
    self._activate_cruise = 0
    self._cruise_available = CS.cruiseState.available
    if not self._cruise_available:
      self._cruise_ready = False
      self._paddle_decel_active = False
      self._soft_hold_count = 0
      self._soft_hold_active = 0
    self._hold_interlock_active = is_hold_interlock_active(CS)
    self._steering_interlock_active = abs(CS.steeringAngleDeg) >= AUTO_CRUISE_MAX_STEERING_ANGLE
    if self._hold_interlock_active:
      # Drop queued automatic engagement state while AVH or the parking brake
      # owns longitudinal control.
      self._cruise_ready = False
      self._paddle_decel_active = False
      self._soft_hold_active = 0
    if self.lead_entry is not None:
      now = time.monotonic()
      allowed = (self.autoCruiseControl == 1 and not CC.enabled and not CC.longActive and CC.latActive and not self.e2e_long
                 and self.cruiseOnDist > 0. and not self._cruise_cancel_state and not self._cancel_timer
                 and not self.autoCruiseControl_cancel_timer and not self._soft_hold_active and not self._paddle_decel_active
                 and not self.carrot_cruise_active and entry_fresh(sm, 'carControl', now))
      self._preview_accel = self.lead_entry.update(sm, CS, now, allowed)
    self._prepare_brake_gas(CS, CC)
    if CC.enabled:
      self._cruise_ready = False
    v_cruise_kph = self._update_cruise_buttons(CS, CC, self.v_cruise_kph)
    pcm_speed = self.toyota_pcm_speed_sync.update(
      self.CP, self.speed_from_pcm, CS,
      local_changed=abs(v_cruise_kph - prior_cruise_kph) > 1e-3,
    )

    if self._activate_cruise > 0:
      #self.events.append(EventName.buttonEnable)
      self._cruise_ready = False
    elif self._activate_cruise < 0:
      #self.events.append(EventName.buttonCancel)
      self._cruise_ready = True if self._activate_cruise == -2 else False

    if CS.cruiseState.available:
      if not self.cruise_state_available_last:
        self._lat_enabled = True
        if not self._navigation_set_applied:
          v_cruise_kph = self.v_ego_kph_set
      v_cruise_kph = self._adopt_stock_cruise(CC, v_cruise_kph)
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self.v_cruise_kph = np.clip(v_cruise_kph, self._cruise_speed_min, self._cruise_speed_max)
        self.v_cruise_cluster_kph = self.v_cruise_kph
      else:
        if self.speed_from_pcm == 1 or (self.speed_from_pcm == 3 and self.CP.brand == "toyota"):
          # Toyota reports RES/SET through the PCM set speed, not buttonEvents.
          # Its dedicated mode must not retain an unrelated Carrot set speed.
          pcm_set = CS.cruiseState.speedCluster if self.CP.carFingerprint in PCM_SET_IN_CLUSTER_CARS else CS.cruiseState.speed
          self.v_cruise_kph = pcm_set * CV.MS_TO_KPH
          self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        else:
          if pcm_speed is not None:
            v_cruise_kph = pcm_speed[0]
          self.v_cruise_kph = np.clip(v_cruise_kph, 30, self._cruise_speed_max)
          self.v_cruise_cluster_kph = (
            self.v_cruise_kph if pcm_speed is None else np.clip(pcm_speed[1], 30, self._cruise_speed_max)
          )
    else:
      self.v_cruise_kph = np.clip(v_cruise_kph, self._cruise_speed_min, self._cruise_speed_max) #max(20, self.v_ego_kph_set) #V_CRUISE_UNSET
      self.v_cruise_cluster_kph = self.v_cruise_kph #V_CRUISE_UNSET
      #if self.cruise_state_available_last: # 최초 한번이라도 cruiseState.available이 True였다면
      #  self._lat_enabled = False

    # Stock Traverse ACC owns the displayed set speed, even in Carrot PCM modes
    # that retain a separate local target. Do not rescale that control target.
    # The stock-ACC Malibu (ASCM harness) too: its panda only lets openpilot send cancel, so a Carrot target could never
    # reach the car's set speed (user request 2026-11-20: Malibu like the Traverse).
    if self.CP.carFingerprint in STOCK_SET_SPEED_DISPLAY_CARS and self.CP.pcmCruise and CS.cruiseState.available:
      self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH

    self.cruise_state_available_last = CS.cruiseState.available
    self.enabled_last = CC.enabled

  def initialize_v_cruise(self, CS, experimental_mode: bool) -> None:
    return
    # initializing is handled by the PCM
    if self.CP.pcmCruise and self.speed_from_pcm == 1:
      return

    initial = V_CRUISE_INITIAL_EXPERIMENTAL_MODE if experimental_mode else CS.vEgoCluster * CV.MS_TO_KPH

    v_ego_kph = int(round(np.clip(CS.vEgoCluster * CV.MS_TO_KPH, initial, V_CRUISE_MAX)))
    print(CS.buttonEvents)
    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents): # and self.v_cruise_initialized:
      self.v_cruise_kph = max(self._v_cruise_kph_at_brake, v_ego_kph) if self._v_cruise_kph_at_brake > 0 else self.v_cruise_kph_last
      self._add_log(f"{self.v_cruise_kph},{self._v_cruise_kph_at_brake} Cruise resume")
    else:
      self.v_cruise_kph = v_ego_kph
      self._add_log(f"{self.v_cruise_kph} Cruise Set")

    self.v_cruise_kph = np.clip(self.v_cruise_kph, self._cruise_speed_min, self._cruise_speed_max)
    self.v_cruise_cluster_kph = self.v_cruise_kph

  def _prepare_buttons(self, CS, v_cruise_kph, remote=None):
    button_kph = v_cruise_kph
    button_type = 0
    buttonEvents = CS.buttonEvents
    if remote and remote.endswith('Long') and remote[:-4] in REMOTE_BUTTONS:
      # A mapped long action represents one native long-press step, even when
      # assigned to a short HID gesture. Never leave a synthetic held button.
      button_type = getattr(ButtonType, remote[:-4])
      if button_type in (ButtonType.accelCruise, ButtonType.decelCruise):
        button_kph = self._long_button_speed(button_kph, button_type)
      return button_kph, button_type, True
    if remote in REMOTE_BUTTONS:
      buttonEvents = [ButtonEvent.new_message(type=remote, pressed=True), ButtonEvent.new_message(type=remote, pressed=False)]

    SPEED_UP_UNIT = self._cruise_speed_unit_basic
    SPEED_DOWN_UNIT = self._cruise_speed_unit if self._cruise_button_mode in [1, 2, 3] else self._cruise_speed_unit_basic
    is_metric = self.is_metric

    # long press tracking
    if self.button_cnt > 0:
      self.button_cnt += 1
      self._button_press_can_ok = self._button_press_can_ok and self._can_fresh(CS)
      # VW 쓸어올리기(2단) 래치: GRA_Tip_Stufe_2는 2단으로 밀고 있는 동안만 1이고 뗄 때는 이미 0.
      # 뗄 때 샘플하면 항상 짧은누름으로 오인되므로, 누르고 있는 동안 한 번이라도 1이면 래치.
      if self.button_prev in [ButtonType.accelCruise, ButtonType.decelCruise] and CS.cruiseSpeedBigStep:
        self.button_big_step = True

    for b in buttonEvents:
      bt = b.type

      if bt in [ButtonType.paddleLeft, ButtonType.paddleRight] and b.pressed:
        # Paddle: 즉시 이벤트 발생
        button_type = bt
        self.long_pressed = False
        self.button_cnt = 0
        continue

      if b.pressed and self.button_cnt == 0 and bt in [
        ButtonType.accelCruise, ButtonType.decelCruise,
        ButtonType.gapAdjustCruise, ButtonType.cancel,
        ButtonType.lfaButton
      ]:
        self.button_cnt = 1
        self.button_prev = bt
        self._button_press_can_ok = self._can_fresh(CS)
        # VW 쓸어올리기(2단): 누르기 시작 시점의 GRA_Tip_Stufe_2 샘플 (이후 유지 중 래치로 보강)
        self.button_big_step = remote is None and bt in [ButtonType.accelCruise, ButtonType.decelCruise] and CS.cruiseSpeedBigStep
        self.button_long_time = self._cruise_button_long_delay if bt in [ButtonType.accelCruise, ButtonType.decelCruise] else self._cruise_button_long_delay + 30

      elif not b.pressed and self.button_cnt > 0 and bt == self.button_prev:
        # VW 쓸어올리기: 래치된 self.button_big_step 사용 (뗄 때 신호를 다시 읽으면 이미 0)
        if bt == ButtonType.cancel:
          button_type = bt
        elif self.button_big_step and not self.long_pressed and bt in [ButtonType.accelCruise, ButtonType.decelCruise]:
          # VW swipe (stage-2): jump to the next multiple of 10 like the stock stalk.
          button_kph = self._long_button_speed(button_kph, bt)
          button_type = bt
        elif not self.long_pressed:
          if bt == ButtonType.accelCruise:
            unit = SPEED_UP_UNIT if is_metric else SPEED_UP_UNIT * CV.MPH_TO_KPH
            button_kph = math.ceil((button_kph + 0.01) / unit) * unit
          elif bt == ButtonType.decelCruise:
            unit = SPEED_DOWN_UNIT if is_metric else SPEED_DOWN_UNIT * CV.MPH_TO_KPH
            button_kph = math.floor((button_kph - 0.01) / unit) * unit
          button_type = bt
        self.long_pressed = False
        self.button_cnt = 0
        self.button_big_step = False

    # Long press 처리
    if self.button_cnt > self.button_long_time:
      self.long_pressed = True
      bt = self.button_prev

      #if bt == ButtonType.cancel:
      #  button_type = bt
      #  self.button_cnt = 0
      if bt in [ButtonType.accelCruise, ButtonType.decelCruise]:
        button_kph = self._long_button_speed(button_kph, bt)
        button_type = bt
        self.button_cnt %= self.button_long_time
      else: #if bt in [ButtonType.gapAdjustCruise, ButtonType.lfaButton]:
        if self.button_cnt < self.button_long_time + 2:
          button_type = bt
        #self.button_cnt %= self.button_long_time

    # Dedicated SET/RES are one-shot actions on release, even after a long hold.
    # They do not borrow +/- timers or their speed-step/swipe behavior.
    if button_type != ButtonType.cancel:
      for b in buttonEvents:
        if not b.pressed and b.type in (ButtonType.setCruise, ButtonType.resumeCruise):
          return button_kph, b.type, False
    return button_kph, button_type, self.long_pressed

  def _web_speed_step(self, CS, CC, v_cruise_kph, busy, now=None):
    """The Carrot web remote's set-speed buttons (carrot/server/features/cruise_speed_buttons.py): the stepped set speed,
    or None when no press applies this frame. Each press moves the set speed to the next multiple of WEB_SPEED_STEP km/h
    up or down from the value as the screens show it (rounded), within the set-speed range; presses waiting together
    apply in turn.
    A press applies only if it was made after the first frame of the current stretch in which it could apply: openpilot
    engaged (carControl received, valid and enabled), openpilot longitudinal setting the speed itself (not a PCM-cruise
    car), CAN valid, cruise available, gas not pressed and no engagement change under way. That is checked on every
    frame, busy ones too, so a press made while disengaged (then RES), or while the gas was pressed, never lands
    afterwards, also one made between the last blocked frame and the first allowed one (Codex review 2026-12-16 round 3
    A-1). The tap time is the earlier of the server-checked page estimate and the server's own write time.
    The first step starts from the lower of this frame's value and the value the page showed at the tap ('shown'), so an
    automatic rise between the tap and this frame (a road-limit change during the network delay) is not stepped from
    (round 3 A-3).
    Not read on a frame a wheel or Bluetooth button acts on: presses wait in the journal for a free frame, within their
    0.4 s life. Down pauses the automatic speed-up like the wheel's decel button, from after this frame's automatic
    rules (_web_down_applied), so a lower model speed on the same frame still applies (round 3 A-2); up leaves that as it
    is. Existing rules that release that pause (standstill, a gas press) still do, as for the wheel's button."""
    self._web_down_applied = False
    reader = getattr(self, 'web_speed_commands', None)
    if reader is None:
      return None
    now = time.monotonic() if now is None else now
    ok = bool(CC.enabled and getattr(self, '_web_cc_ok', False) and CS.canValid and CS.cruiseState.available and
              not CS.gasPressed and not self.CP.pcmCruise and self.CP.openpilotLongitudinalControl and
              self._activate_cruise == 0)
    if not ok:
      self._web_allowed_since = None
    elif getattr(self, '_web_allowed_since', None) is None:
      self._web_allowed_since = now
    allowed_since = getattr(self, '_web_allowed_since', None)
    if busy:
      return None
    stepped = None
    for message in reader.take(allowed=ok, now=now):
      pressed, written = message.get('pressed'), message.get('time')
      if (type(pressed) not in (int, float) or type(written) not in (int, float) or
          not math.isfinite(pressed) or not math.isfinite(written)):
        continue
      if allowed_since is None or min(pressed, written) < allowed_since:
        self._add_log("Cruise speed step dropped: pressed while it could not apply (web remote)")
        continue
      base = v_cruise_kph if stepped is None else stepped
      shown = message.get('shown')
      if stepped is None and type(shown) in (int, float) and math.isfinite(shown) and 0 < shown < 250:
        base = min(base, shown)
      target = self._web_step_target(base, message.get('action'))
      if target is None:
        continue
      if message.get('action') == 'speedDown5':
        self._web_down_applied = True
      self._add_log(f"Cruise speed {base:.0f} -> {target:.0f} (web remote)")
      stepped = target
    return stepped

  def _web_step_target(self, v_cruise_kph, action):
    """The next multiple of WEB_SPEED_STEP km/h above (speedUp5) or below (speedDown5) the set speed as shown (rounded
    half up, as the web and the cluster show it), clipped to the set-speed range; None for an unusable set speed."""
    if action not in WEB_SPEED_ACTIONS or not math.isfinite(v_cruise_kph):
      return None
    shown = math.floor(v_cruise_kph + 0.5)
    if action == 'speedUp5':
      target = (shown // WEB_SPEED_STEP + 1) * WEB_SPEED_STEP
    else:
      target = (-(-shown // WEB_SPEED_STEP) - 1) * WEB_SPEED_STEP
    return float(np.clip(target, self._cruise_speed_min, self._cruise_speed_max))

  def _long_button_speed(self, speed, button):
    if self._upstream_long and not self.is_metric:
      # The stored/control speed stays km/h; snap in the driver's selected unit.
      selected = round(speed / CV.MPH_TO_KPH, 6)
      tens = math.floor(selected / 10) + 1 if button == ButtonType.accelCruise else math.ceil(selected / 10) - 1
      return tens * 10 * CV.MPH_TO_KPH
    step = 10
    remainder = speed % step
    return speed + step - remainder if button == ButtonType.accelCruise else speed - step + (-remainder % step)

  def _carrot_command(self, v_cruise_kph, button_type, long_pressed):
    if self.carrot_cmd_index_last != self.carrot_cmd_index:
      self.carrot_cmd_index_last = self.carrot_cmd_index
      print(f"Carrot command(cruise.py): {self.carrot_cmd} {self.carrot_arg}")
      if self.carrot_cmd == "CRUISE":
        if self.carrot_arg == "OFF":
          self._cruise_control(-2, -1, "Cruise off (carrot command)")
          if self.stock_adopt_pending:
            # OFF while a stock SCC hand-over waits counts as a CANCEL press: it ends the wait (carstate), and no
            # automatic engagement of this or a later frame may take the car over until SET/RES.
            self._cruise_cancel_state = True
        elif self.carrot_arg == "ON":
          self._cruise_control(1, -1, "Cruise on (carrot command)")
        elif self.carrot_arg == "GO":
          if button_type == 0:
            button_type = ButtonType.accelCruise
            long_pressed = False
            self._add_log("Cruise accelCruise (carrot command)")
        elif self.carrot_arg == "STOP":
          v_cruise_kph = 5
          self._cruise_speed_initialized = False
          self._add_log("Cruise stop (carrot command)")

      elif self.carrot_cmd == "SPEED":
        if self.carrot_arg == "UP":
          v_cruise_kph = self._auto_speed_up(v_cruise_kph)
          self._add_log("Cruise speed up (carrot command)")
        elif self.carrot_arg == "DOWN":
          if v_cruise_kph > 20:
            v_cruise_kph -= 10
            self._add_log("Cruise speed downup (carrot command)")
        else:
          speed_kph = int(self.carrot_arg)
          if 0 < speed_kph < 200:
            v_cruise_kph = speed_kph
            self._add_log(f"Cruise speed set to {v_cruise_kph} (carrot command)")       
    
    return v_cruise_kph, button_type, long_pressed

  def _update_cruise_buttons(self, CS, CC, v_cruise_kph):
    set_engagement = False
    self._navigation_set_applied = False
    remote = self.bluetooth_commands.read(allowed=(CS.canValid and CS.cruiseState.available and
      CS.gearShifter == GearShifter.drive and not CS.buttonEvents and self.button_cnt == 0))
    if getattr(self.bluetooth_commands, 'is_repeat', False) and not CC.enabled:
      remote = None  # Holding a remote must never re-engage after disengagement.
    # RES that must not engage yet (GM Traverse before the ECM holds a set speed, opendbc CarState.resume_allowed): the
    # press is refused, and its hold and release are consumed like an engaging press, so it does not raise the speed.
    resume_refused = not CC.enabled and not getattr(self, "resume_allowed", True)
    if resume_refused and remote in ('accelCruise', 'accelCruiseLong'):
      self._add_log("Cruise on (Bluetooth RES) > no set speed in the car yet: press SET")
      remote = None   # neither engages nor changes the speed, as the wheel's RES
    resume_on_press = False
    if any(b.type == ButtonType.accelCruise and b.pressed for b in CS.buttonEvents):
      self._resume_button_active = not CC.enabled and (CS.buttonEnable or resume_refused)
      resume_on_press = self._resume_button_active and not resume_refused
    button_kph, button_type, long_pressed = self._prepare_buttons(CS, v_cruise_kph, remote)
    # GM engages on RES press, before release/hold speed handling sees enabled=True.
    # Select the resume speed once, then consume the rest of that physical gesture.
    if self._resume_button_active and remote is None:
      if resume_on_press:
        button_type, long_pressed = ButtonType.accelCruise, False
      elif button_type == ButtonType.accelCruise:
        button_type = 0
      if any(b.type == ButtonType.accelCruise and not b.pressed for b in CS.buttonEvents):
        self._resume_button_active = False
    standstill_res = False
    if getattr(self, "_standstill_res_guard", False) and remote is None:
      if any(b.type == ButtonType.accelCruise and b.pressed for b in CS.buttonEvents):
        self._standstill_res_active = bool(CC.enabled and CS.cruiseState.standstill)
      standstill_res = self._standstill_res_active and button_type == ButtonType.accelCruise
      if standstill_res:
        long_pressed = False  # a held RES there resumes too, never steps the speed
      if any(b.type == ButtonType.accelCruise and not b.pressed for b in CS.buttonEvents):
        self._standstill_res_active = False
    remote_enable = remote in ('accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong') and not CC.enabled
    # SET during soft hold retains its existing cancel behavior.
    if remote == 'decelCruise' and self._soft_hold_active > 0:
      remote_enable = False

    # Dedicated +/- buttons on some vehicles are not engagement requests.
    set_enable = CS.buttonEnable or (remote_enable and not CS.gasPressed)

    v_cruise_kph, button_type, long_pressed = self._carrot_command(v_cruise_kph, button_type, long_pressed)

    if button_type in [ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise]:
      self._paddle_decel_active = False
      self._paddle_resume_kph = 0
      if self.autoCruiseControl_cancel_timer > 0:
        self._add_log(f"AutoCruiseControl cancel timer RESET {button_type}")
        self.autoCruiseControl_cancel_timer = 0
      if self._cruise_cancel_state:
        self._add_log(f"Cruise Cancel state RESET {button_type}")
        self._cruise_cancel_state = False

    if not long_pressed:
      if button_type in (ButtonType.setCruise, ButtonType.resumeCruise):
        self._lat_enabled = True
        self._soft_hold_active = 0
        self._cruise_ready = False
        self.carrot_cruise_active = False
        self._pause_auto_speed_up = button_type == ButtonType.setCruise
        if button_type == ButtonType.setCruise:
          nav_set_speed = self._navigation_set_speed(CS) if not CC.enabled and set_enable else None
          v_cruise_kph = self._current_speed_for_initial_resume() if nav_set_speed is None else nav_set_speed
          self._navigation_set_applied = nav_set_speed is not None
        elif self._v_cruise_kph_at_brake > 0:
          v_cruise_kph = self._v_cruise_kph_at_brake
        elif not self._cruise_speed_initialized:
          v_cruise_kph = self._current_speed_for_initial_resume()
        self._v_cruise_kph_at_brake = 0
        self._cruise_speed_initialized = True

      elif button_type == ButtonType.accelCruise:
        self._lat_enabled = True
        self._pause_auto_speed_up = False
        if self._soft_hold_active > 0:
          self._soft_hold_active = 0
        elif self.carrot_cruise_active:
          self._v_cruise_kph_at_brake = 0
        elif self._cruise_ready or not CC.enabled or CS.cruiseState.standstill or standstill_res:
          if self._v_cruise_kph_at_brake > 0:
            v_cruise_kph = max(v_cruise_kph, self._v_cruise_kph_at_brake)
            self._v_cruise_kph_at_brake = 0
            self._cruise_speed_initialized = True
          elif not self._cruise_speed_initialized:
            v_cruise_kph = self._current_speed_for_initial_resume()
            self._cruise_speed_initialized = True
            self._add_log(f"{v_cruise_kph} Cruise resume from current speed")
          if False: #self._cruise_button_mode in [2, 3]:
            road_limit_kph = self.nRoadLimitSpeed * self.autoSpeedUptoRoadSpeedLimit
            if road_limit_kph > 1.0:
              v_cruise_kph = max(v_cruise_kph, road_limit_kph)
        else:
          # Once cruise is already active, RES/+ is a speed adjustment. Stale resume or
          # initialization state must not consume the first press without changing speed.
          self._v_cruise_kph_at_brake = 0
          if self._cruise_button_mode == 0:
            v_cruise_kph = button_kph
          else:
            v_cruise_kph = self._v_cruise_desired(CS, v_cruise_kph)
        self._cruise_speed_initialized = True
        self.carrot_cruise_active = False

      elif button_type == ButtonType.decelCruise:
        self._lat_enabled = True
        self._pause_auto_speed_up = True
        #self.carrot_cruise_active = False

        if self._soft_hold_active > 0:
          self._cruise_control(-1, -1, "Cruise off,softhold mode (decelCruise)")
        elif self._cruise_ready:
          self._paddle_decel_active = True
          pass
        elif not CC.enabled:
          nav_set_speed = self._navigation_set_speed(CS) if set_enable else None
          v_cruise_kph = self._current_speed_for_initial_resume() if nav_set_speed is None else nav_set_speed
          set_engagement = nav_set_speed is not None
          self._navigation_set_applied = set_engagement
        elif self.v_ego_kph_set > v_cruise_kph + 2 and self._cruise_button_mode in [2, 3]:
          v_cruise_kph = max(self.v_ego_kph_set, self._cruise_speed_min)
        elif self._cruise_button_mode in [0, 1]:
          v_cruise_kph = button_kph
        elif self.v_ego_kph_set < 1.0:
          self.carrot_cruise_active = True
        elif self.v_ego_kph_set > self._cruise_speed_min and v_cruise_kph > self.v_ego_kph_set:
          v_cruise_kph = self.v_ego_kph_set
        else:
          #self._cruise_control(-2, -1, "Cruise off (decelCruise)")
          self.carrot_cruise_active = True
          #self.events.append(EventName.audioPrompt)
        self._v_cruise_kph_at_brake = 0
        self._cruise_speed_initialized = True

      elif button_type == ButtonType.gapAdjustCruise and self._gm_gap_menu and remote != 'gapAdjustCruise' and \
           self._open_gm_gap_menu():
        pass  # the first press only shows the cluster's gap menu
      elif button_type == ButtonType.gapAdjustCruise:
        longitudinalPersonalityMax = supported_gap_levels(self.params.get_int("LongitudinalPersonalityMax"))
        gap_levels = cruise_gap_levels(self.params.get_int("CruiseGapLevels"), longitudinalPersonalityMax)
        if not self.CP.openpilotLongitudinalControl:
          gap_levels = longitudinalPersonalityMax
        # Upstream: openpilot long cycles its own gap. CAN-FD op long reports the camera's stock SCC gap as pcmCruiseGap,
        # but the camera changes it 64-90 ms after the button release (Ioniq 5 PE, 11-08/09 rlogs, 15/15 presses) while
        # this runs on the release frame: it read the old gap, so the press was lost and CameraGapSync then pulled the
        # camera back. The camera follows our bars through CameraGapSync. Stock ACC still follows the car's gap.
        if ((self._upstream_long and self.CP.openpilotLongitudinalControl) or remote == 'gapAdjustCruise' or
            CS.pcmCruiseGap == 0 or gap_levels < longitudinalPersonalityMax):
          personality = next_gap_personality(self.params.get_int('LongitudinalPersonality'), gap_levels)
        else:
          personality = int(np.clip(CS.pcmCruiseGap - 1, 0, longitudinalPersonalityMax - 1))
        self.params.put_int_nonblocking('LongitudinalPersonality', personality)
        #self.events.append(EventName.personalityChanged)
      elif button_type == ButtonType.lfaButton:
        if self._lfa_button_mode == 0:
          self._lat_enabled = not self._lat_enabled
          self._add_log("Lateral " + "enabled" if self._lat_enabled else "disabled")
        elif self._lfa_button_mode == 2:
          self.carrot_cruise_active = True
        else:
          if False: #CC.enabled and self._paddle_decel_active:  # 수정필요...
            self._paddle_decel_active = False
          else:          
            self._paddle_decel_active = True
        print("lfaButton")
      elif button_type == ButtonType.cancel:
        self._paddle_decel_active = False
        if self._cancel_button_mode in [1]:
          self._lat_enabled = False
          self._add_log("Lateral " + "enabled" if self._lat_enabled else "disabled")
        self._cruise_cancel_state = True
        #self._v_cruise_kph_at_brake = 0
    else:
      if button_type == ButtonType.accelCruise:
        v_cruise_kph = button_kph
        self._v_cruise_kph_at_brake = 0
      elif button_type == ButtonType.decelCruise:
        self._pause_auto_speed_up = True
        v_cruise_kph = button_kph
        self._v_cruise_kph_at_brake = 0
      elif button_type == ButtonType.gapAdjustCruise:
        self.params.put_int_nonblocking("MyDrivingMode", self.params.get_int("MyDrivingMode") % 4 + 1) # 1,2,3,4 (1:eco, 2:safe, 3:normal, 4:high speed)
      elif button_type == ButtonType.lfaButton:
        useLaneLineSpeed = max(1, self.useLaneLineSpeed)
        self.useLaneLineSpeedApply = useLaneLineSpeed if self.useLaneLineSpeedApply == 0 else 0

      elif button_type == ButtonType.cancel:
        self._cruise_cancel_state = True
        self._paddle_decel_active = False
        if self._cancel_button_mode == CANCEL_MODE_TOGGLE_ALWAYS_LATERAL:
          self._toggle_always_lateral(CS, remote)
        else:
          self._lat_enabled = False
          #self.params.put_bool_nonblocking("ExperimentalMode", not self.params.get_bool("ExperimentalMode"))
          self._add_log("Lateral " + "enabled" if self._lat_enabled else "disabled")

    if remote == 'carrotCruise':
      # Same acceleration-limiting mode as LFA mode 2 / paddle mode 3.
      # Repeated requests keep the mode on; RES/+ retains its existing exit path.
      self.carrot_cruise_active = True
    elif remote == 'paddleDecel':
      self._cruise_control(-2, -1, "Cruise off & Ready (Bluetooth paddle)")
      self._paddle_decel_active = True
    elif self._paddle_mode > 0 and button_type in [ButtonType.paddleLeft, ButtonType.paddleRight]:  # paddle button
      if self._paddle_mode == 3:
        self.carrot_cruise_active = True
      else:
        self._cruise_control(-2, -1, "Cruise off & Ready (paddle)")
        if self._paddle_mode == 2:
          self._paddle_decel_active = True
    elif self._paddle_decel_active:
      if not CC.enabled:
        self._cruise_control(1, -1, "Cruise on (paddle decel)")

    # The web remote's set-speed buttons: from the set speed as this frame's buttons and commands left it, before the
    # automatic rules; none of those may raise the frame's result above the pressed value (a road-limit change, the lead
    # speed-up), while lower results (a lower limit, a paddle-decel release, a stop) still win.
    stepped = self._web_speed_step(CS, CC, v_cruise_kph,
                                   busy=bool(CS.buttonEvents) or self.button_cnt > 0 or remote is not None or
                                   button_type != 0)
    if stepped is not None:
      v_cruise_kph = stepped
    updated_speed = self._update_cruise_state(CS, CC, v_cruise_kph)
    if stepped is not None and updated_speed > stepped:
      updated_speed = stepped
    if self._web_down_applied:   # after this frame's rules: a lower model speed on the press frame still applies
      self._pause_auto_speed_up = True
    # Keep automatic engagement/disengagement checks, but let an explicit SET/RES
    # own the speed selected on this frame (e.g. simultaneous pedal release).
    if not set_engagement and button_type not in (ButtonType.setCruise, ButtonType.resumeCruise):
      v_cruise_kph = updated_speed
    if remote in ('cancel', 'cancelLong'):
      self._cruise_control(BLUETOOTH_CANCEL, -1, 'Cruise off (Bluetooth cancel)', allow_cancel_state=True, manual=True)
    elif remote_enable and not CS.brakePressed and not CS.gasPressed and self._activate_cruise >= 0:
      self._cruise_control(1, -1, 'Cruise on (Bluetooth button)', manual=True)
      if self._activate_cruise > 0:
        self._lat_enabled = True
    return v_cruise_kph

  ## desiredSpeed :
  #   leadCar_distance, leadCar_speed, leadCar_accel,
  #   v_ego, tbt_distance, tbt_speed,
  #   nRoadLimitSpeed, vTurnSpeed
  #   gasPressed, brakePressed, standstill
  def _v_cruise_desired(self, CS, v_cruise_kph):
    if self._cruise_button_mode == 3:
      for speed in self._cruise_speed_table:
        if v_cruise_kph < speed:
          v_cruise_kph = speed
          break
      else:
        v_cruise_kph = ((v_cruise_kph // self._cruise_speed_unit) + 1) * self._cruise_speed_unit

    elif v_cruise_kph < 30: #self.nRoadLimitSpeed:
      v_cruise_kph = 30 #self.nRoadLimitSpeed
    else:
      for speed in range (40, 160, self._cruise_speed_unit):
        if v_cruise_kph < speed:
          v_cruise_kph = speed
          break
    return v_cruise_kph

  def _live_road_limit(self, CS):
    # carrot_serv keeps its last limit (boot 30, or an old road's) when the stock navigation sends 0. Trust it only while
    # a source is live: the car reports a limit this cycle (carrot_serv copies CS.speedLimit), or the navigation app / KISA.
    if self.nRoadLimitSpeed <= 0:
      return 0
    if self._road_limit_live:
      return self.nRoadLimitSpeed
    # The stock CAN limit can change before the next carrotMan publication.
    stock = getattr(CS, 'speedLimit', 0)
    return min(stock, self.nRoadLimitSpeed) if stock > 0 else 0

  def _auto_speed_up(self, v_cruise_kph):
    if getattr(self, 'e2e_long', False):   # helpers built without __init__ in the tests
      # E2E longitudinal control (2026-12-21, the owner): the model drives and the set speed is the driver's alone,
      # never raised or lowered by the model speed or the road limit, by a carrot SPEED UP command neither. The road
      # limit seen now is not a change when E2E ends.
      self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
      return v_cruise_kph
    # Zero denotes missing navigation data, never a zero-speed target.
    if self.nRoadLimitSpeed <= 0:
      return v_cruise_kph
    #if self._pause_auto_speed_up:
    #  return v_cruise_kph
    if not self._pause_auto_speed_up and self.applyModelSpeed != 0.0:
      model_kph = self.model_v_kph * abs(self.applyModelSpeed)
      # Upstream: raise only up to a live limit, never a stale one. The model lowering the cruise is unchanged.
      raise_limit = self._speed_up_limit if self._upstream_long and self.applyModelSpeed > 0.0 else self.nRoadLimitSpeed
      apply_speed = min(model_kph, raise_limit * 1.1)

      if self.applyModelSpeed < 0.0:
        v_cruise_kph = min(model_kph, apply_speed)
      elif raise_limit > 0 and v_cruise_kph < apply_speed:
        v_cruise_kph = apply_speed

    road_limit_kph = self.nRoadLimitSpeed * self.autoSpeedUptoRoadSpeedLimit
    if road_limit_kph < 1.0:
      return v_cruise_kph

    if self.autoRoadSpeedLimitOffset > 0:
      self._v_cruise_kph_at_brake = self.nRoadLimitSpeed + self.autoRoadSpeedLimitOffset

    if not self._pause_auto_speed_up and self.v_lead_kph + 5 > v_cruise_kph and v_cruise_kph < road_limit_kph and self.d_rel < 60:
      v_cruise_kph = min(v_cruise_kph + 5, road_limit_kph)
    elif self.autoRoadSpeedAdjust < 0 and self.nRoadLimitSpeed != self.nRoadLimitSpeed_last:  # 도로제한속도가 바뀌면, 바뀐속도로 속도를 바꿈.
      if self.autoRoadSpeedLimitOffset < 0:
        v_cruise_kph = self.nRoadLimitSpeed * self.autoNaviSpeedSafetyFactor
      else:
        v_cruise_kph = self.nRoadLimitSpeed + self.autoRoadSpeedLimitOffset
    elif self.nRoadLimitSpeed < self.nRoadLimitSpeed_last and self.autoRoadSpeedAdjust > 0:
      new_road_limit_kph = self.nRoadLimitSpeed * self.autoRoadSpeedAdjust + v_cruise_kph * (1 - self.autoRoadSpeedAdjust)
      self._add_log(f"AutoSpeed change {v_cruise_kph} -> {new_road_limit_kph:.1f}")
      v_cruise_kph = min(v_cruise_kph, new_road_limit_kph)
    self.road_limit_kph = road_limit_kph
    self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
    return v_cruise_kph

  def _adopt_stock_cruise(self, CC, v_cruise_kph):
    # The device (re)started while the camera's stock SCC was cruising: take it over at the driver's stock set speed.
    # Interlocks and the cancel latch in _cruise_control still apply (the latch starts False after a restart, so it
    # only blocks a cancel the driver gave since). Re-request every 0.5 s: engage needs a rising edge, and an early one
    # can fall on a no-entry frame (e.g. still initializing). carstate ends the wait on any cancel / off request.
    if self.stock_adopt_kph <= 0 or CC.enabled:
      return v_cruise_kph
    if self.frame % 50 == 0:
      self._cruise_control(1, -1, "Cruise on (stock SCC)", manual=True)
    return self.stock_adopt_kph

  def _cruise_control(self, enable, cancel_timer, reason, allow_cancel_state=False, manual=False):
    # The panda of these cars (driver_button_engage_only) allows longitudinal control only after the driver's own
    # SET/RES on the wheel, so an engage that is not that button (auto cruise, soft hold, remote, carrot command) would
    # be refused there and end in Controls Mismatch. Those wait for the button instead.
    if enable > 0 and getattr(self, "_driver_button_engage_only", False):
      self._activate_cruise = 0
      self._soft_hold_active = 0
      self._add_log(reason + " > needs the driver's SET/RES")
      return
    # Explicit HID button requests bypass automatic-engage preferences only;
    # availability/interlocks below and selfdrived's normal no-entry checks remain.
    if enable > 0 and not self._cruise_available:
      self._activate_cruise = 0
      self._add_log(reason + " > Cruise unavailable")
      return
    if enable > 0 and self._steering_interlock_active:
      self._activate_cruise = 0
      self._add_log(reason + " > Steering angle interlock active")
      return
    if enable > 0 and self._hold_interlock_active:
      self._activate_cruise = 0
      self._add_log(reason + " > Brake hold interlock active")
      return
    if self._cruise_cancel_state and not allow_cancel_state:
      self._add_log(reason + " > Cancel state")
    elif enable > 0 and self._cancel_timer > 0 and cancel_timer >= 0:
      enable = 0
      self._add_log(reason + " > Canceled")
    else:
      if not manual and self.autoCruiseControl == 0 and enable != 0:
        enable = 0
        self._soft_hold_active = 0
        return
      if not manual and self.autoCruiseControl_cancel_timer > 0 and enable != 0:
        self._add_log(reason + " > timer Canceled")
        enable = 0
        self._soft_hold_active = 0
        return
      self._activate_cruise = enable
      self._cancel_timer = int(cancel_timer / 0.01)   # DT_CTRL: 0.01
      self._add_log(reason)

  def _check_safe_stop(self, CS, safe_distance = 3):
    v_ego = CS.vEgo
    decel_rate = 1.5
    d_stop_ego = (v_ego ** 2) / (2 * decel_rate)
    d_stop_rel = (self.v_rel ** 2) / (2 * decel_rate)

    d_final = self.d_rel - d_stop_ego - d_stop_rel

    if d_final >= safe_distance:
      return True, d_final
    else:
      return False, d_final

  def _engage_soft_hold(self):
    self._soft_hold_active = 2
    self._cruise_control(1, -1, "Cruise on (soft hold)", allow_cancel_state=self.soft_hold_on_cancel)

  def _update_cruise_state(self, CS, CC, v_cruise_kph):
    # Disabling automatic activation also disables its re-engagement speed selection.
    auto_cruise_enabled = self.autoCruiseControl != 0
    if not CC.enabled:
      self._paddle_resume_kph = 0
      #self._pause_auto_speed_up = False
      if self._brake_pressed_count == -1 and self._soft_hold_active > 0:
        #self.autoCruiseControl_cancel_timer = 0
        self._engage_soft_hold()
      # GM: autoResume
      elif self.params.get_bool("ActivateCruiseAfterBrake"):
        self.params.put_bool_nonblocking("ActivateCruiseAfterBrake", False)
        self._cruise_control(1, -1, "Cruise on (brake)")
      elif self.v_cruise_kph < self.v_ego_kph_set:
        self.v_cruise_kph = self.v_ego_kph_set

    if self._soft_hold_active > 0:
      #self.events.append(EventName.softHold)
      #self._cruise_cancel_state = False
      pass

    if not self.disengage_on_accelerator and self._gas_tok and self.v_ego_kph_set >= self.autoGasTokSpeed:
      if self._gas_bounce:
        pass  # no tap: neither faster nor on. Below autoGasTokSpeed it is a pedal release like any other (next branch)
      elif not CC.enabled:
        #self._cruise_cancel_state = False
        self._cruise_control(1, -1, "Cruise on (gas tok)")
        if auto_cruise_enabled and self.v_ego_kph_set > v_cruise_kph:
          v_cruise_kph = self.v_ego_kph_set
      else:
        # An engaged gas tap is a manual speed request, not automatic engagement.
        v_cruise_kph = self._v_cruise_desired(CS, v_cruise_kph)
    elif self._gas_pressed_count == -1:
      if 0 < self.d_rel < CS.vEgo * 0.8:
        if CS.vEgo < 1.0:
          self._cruise_control(1, -1 if self.aTarget > 0.0 else 0, "Cruise on (safe speed)")
        else:
          self._cruise_control(-1, 0, "Cruise off (lead car too close)")
      elif self.v_ego_kph_set < self.autoGasCancelSpeed:
        self._cruise_control(-1, 0, "Cruise off (gas speed)")
      elif self.xState == 3:
        if auto_cruise_enabled:
          v_cruise_kph = min(self.v_ego_kph_set, v_cruise_kph)
        self._cruise_control(-1, 3, "Cruise off (traffic sign)")
      elif CS.leftBlinker or CS.rightBlinker:
        pass
      elif not self.disengage_on_accelerator and self.v_ego_kph_set >= self.autoGasTokSpeed and not CC.enabled:
        if auto_cruise_enabled:
          v_cruise_kph = min(self.v_ego_kph_set, v_cruise_kph)
        self._cruise_control(1, -1 if self.aTarget > 0.0 else 0, "Cruise on (gas pressed)")
    elif self._brake_pressed_count == -1 and self._soft_hold_active == 0:
      if CS.leftBlinker or CS.rightBlinker:
        pass
      elif self.v_ego_kph_set > self.autoGasTokSpeed:
        if auto_cruise_enabled:
          v_cruise_kph = self.v_ego_kph_set
        self._cruise_control(1, -1 if self.aTarget > 0.0 else 0, "Cruise on (speed)")
      elif abs(CS.steeringAngleDeg) < 20:
        if self.xState in [3, 5]:
          if auto_cruise_enabled and self.xState == 3:  # 감속중
            v_cruise_kph = self.v_ego_kph_set
          self._cruise_control(1, 0, "Cruise on (traffic sign)")
        elif 0 < self.d_rel < 20: 
          # v_cruise_kph = self.v_ego_kph_set # 전방에 차가 가까이 있을때, 기존속도 유지
          self._cruise_control(1, -1 if self.v_ego_kph_set < 1 else 0, "Cruise on (lead car)")

    elif self._brake_pressed_count < 0 and self._gas_pressed_count < 0:
      if not CC.enabled:
        if self.d_rel > 0 and CS.vEgo > 0.02:
          safe_state, safe_dist = self._check_safe_stop(CS, 4)
          if abs(CS.steeringAngleDeg) > 70:
            pass
          elif not safe_state:
            self._cruise_control(1, -1, "Cruise on (fcw)")
          elif self.d_rel < self.cruiseOnDist:
            self._cruise_control(1, 0, "Cruise on (fcw dist)")
          elif self._preview_accel is not None and not self._activate_cruise:
            self._cruise_control(1, 0, "Cruise on (lead preview)")
          else:
            self._add_log(f"leadCar d={self.d_rel:.1f},v={self.v_rel:.1f},{CS.vEgo:.1f}, {safe_dist:.1f}")
            #self.events.append(EventName.stopStop)
        if CS.leftBlinker or CS.rightBlinker:
          pass
        else:
          if self.desiredSpeed < self.v_ego_kph_set:
            self._cruise_control(1, -1, "Cruise on (desired speed)")
          if self._cruise_ready:
            if self.xState in [3]:
              self._cruise_control(1, 0, "Cruise on (traffic sign)")
            elif self.d_rel > 0:
              self._cruise_control(1, 0, "Cruise on (lead car)")
      elif self._paddle_decel_active and self._upstream_long and self._paddle_mode == 2:
        # PaddleMode 2 paddle stop: hand it to the traffic-light stop (xState 3 slowing, 5 stopped) or to a lead that is
        # (nearly) stopped, and keep the driver's set speed. The other paddle modes keep the hand-off below unchanged.
        # The hand-off below sets the current speed, so a hand-off at a stop leaves the 5 km/h floor (Ioniq 5 PE drive,
        # engaged at 30 km/h, paddle, stopped: set speed 5 km/h for 33 s until RES+), and any detected lead, even a
        # moving one, cancels the stop request (a 60 km/h set speed synced to 36 behind a moving lead).
        if self.xState in [3, 5] or (self.d_rel > 0 and CS.vEgo + self.v_rel < 1.0):
          self._paddle_decel_active = False
          if CS.vEgo > 0.5:
            # Still rolling: hold the current speed into the stop; the set speed returns once stopped.
            self._paddle_resume_kph = v_cruise_kph
            self._paddle_resume_cnt = 0
            v_cruise_kph = self.v_ego_kph_set
      elif self._paddle_decel_active:
        if self.xState in [3]:
          self._paddle_decel_active = False
          v_cruise_kph = self.v_ego_kph_set
        elif self.d_rel > 0:
          self._paddle_decel_active = False
          v_cruise_kph = self.v_ego_kph_set
      elif self._paddle_resume_kph > 0:
        # PaddleMode 2 after a rolling hand-off: give the set speed back once stopped, or when the light stops asking
        # for a stop for 1 s (green before we stopped); otherwise the speed at hand-off (e.g. 30 of 60) would stick.
        self._paddle_resume_cnt = self._paddle_resume_cnt + 1 if self.xState not in [3, 5] else 0
        if CS.vEgo < 0.1 or self._paddle_resume_cnt > int(1.0 / 0.01):
          v_cruise_kph = max(v_cruise_kph, self._paddle_resume_kph)
          self._paddle_resume_kph = 0
          

    if self._gas_pressed_count > self._gas_tok_timer:
      if CS.aEgo < -0.5:
        self._cruise_control(-1, 5.0, "Cruise off (gas pressed while braking)")
      if self.v_ego_kph_set > v_cruise_kph and self.autoGasSyncSpeed:
        v_cruise_kph = self.v_ego_kph_set

    if self._gas_pressed_count == 1 or CS.vEgo < 0.1:
      self._pause_auto_speed_up = False
      if self._gas_pressed_count == 1 and CS.vEgo < 0.1:
        self._cruise_control(-1, -1, "Cruise off (gasPressed)")
    elif self._brake_pressed_count > 0:
      self._pause_auto_speed_up = True

    return self._auto_speed_up(v_cruise_kph)

  def _is_gas_tap(self, pressed, depth):
    """The press that ends now, pressed frames long and at this depth, was a tap. Remembers whether it was a flicker for the next one."""
    rest = self._gas_rest_frames
    long_rest = rest >= GAS_TAP_LONG_REST_FRAMES
    if self.gas_pedal_sample is None:
      return long_rest and pressed >= GAS_TAP_LONG_FRAMES
    low = sorted(self._gas_rest_depths)[:3]
    foot_off = rest >= GAS_TAP_MIN_REST_FRAMES and len(low) > 1 and low[1] <= GAS_TAP_OFF_DEPTH
    flicker, self._gas_flicker = self._gas_flicker, not foot_off
    if not foot_off or flicker and not long_rest or -math.inf in (low[0], *depth) or low[-1] < GAS_REST_DEPTH_MIN:
      return False
    return pressed >= GAS_TAP_MIN_FRAMES and len(self._gas_press_depths) == 2 and self._gas_press_depths[0] >= GAS_TAP_DEPTH

  def _new_gas_depth(self):
    """The depth in a tuple, or an empty one while the last sample is still the newest."""
    if self.gas_pedal_sample is None or self.gas_pedal_sample[0] == self._gas_sample_time:
      return ()
    self._gas_sample_time, depth = self.gas_pedal_sample
    return (depth,)

  def _prepare_brake_gas(self, CS, CC):
    depth = self._new_gas_depth()
    if CS.gasPressed:
      gas_pressed_start = self._gas_pressed_count <= 0
      if gas_pressed_start:
        self._gas_rest_frames = -self._gas_pressed_count  # 0: the foot was on the pedal from the first frame
        self._gas_press_depths, self._gas_press_engaged = (), CC.enabled
      self._gas_press_depths = tuple(sorted(self._gas_press_depths + depth)[-2:])
      cancel_soft_hold = gas_pressed_start and self._soft_hold_active > 0 and self._cruise_cancel_state
      self._paddle_decel_active = False
      self._paddle_resume_kph = 0
      self._gas_pressed_count = max(1, self._gas_pressed_count + 1)
      self._gas_pressed_count_last = self._gas_pressed_count
      self._gas_pressed_value = max(CS.gas, self._gas_pressed_value) if self._gas_pressed_count > 1 else CS.gas
      self._gas_tok = self._gas_bounce = False
      self._soft_hold_active = 0
      if cancel_soft_hold:
        self._cruise_ready = False
        self.carrot_cruise_active = False
        self._cruise_control(-1, -1, "Cruise off (cancel soft hold released)", allow_cancel_state=True)
      elif gas_pressed_start and self.disengage_on_accelerator:
        self._cruise_ready = False
        self.carrot_cruise_active = False
        self._cruise_control(-1, 0, "Cruise off (gas pressed)")
    else:
      self._gas_tok = True if 0 < self._gas_pressed_count < self._gas_tok_timer and not self.speedcam_gas_tok_consumed else False
      if self._gas_pressed_count > 0:
        # A press from before engaging asked for no speed.
        self._gas_bounce = (not self._is_gas_tap(self._gas_pressed_count, depth) or CC.enabled and not self._gas_press_engaged) and self._gas_tok
        self._gas_rest_depths = ()
      else:
        self._gas_bounce = False
      self._gas_rest_depths = (self._gas_rest_depths + depth)[-GAS_REST_SAMPLES:]
      self._gas_pressed_count = min(-1, self._gas_pressed_count - 1)
      if self._gas_pressed_count < -1:
        self._gas_pressed_count_last = 0
        self._gas_tok = False

    if CS.brakePressed:
      self._cruise_ready = False
      self._paddle_decel_active = False
      self._paddle_resume_kph = 0
      self._brake_pressed_count = max(1, self._brake_pressed_count + 1)
      if self._brake_pressed_count == 1 and self.enabled_last:
        self._v_cruise_kph_at_brake = self.v_cruise_kph
        self._add_log(f"{self.v_cruise_kph} Cruise speed at brake")
      soft_hold_available = CS.cruiseState.available and self.autoCruiseControl != 0 and not self.CP.pcmCruise and \
                            self.autoCruiseControl_cancel_timer == 0 and \
                            (not self._cruise_cancel_state or self.soft_hold_on_cancel)
      self._soft_hold_count = self._soft_hold_count + 1 if soft_hold_available and CS.vEgo < 0.1 and CS.gearShifter == GearShifter.drive else 0
      if not soft_hold_available:
        self._soft_hold_active = 0
      else:
        self._soft_hold_active = 1 if self._soft_hold_count > 60 else 0
    else:
      self._soft_hold_count = 0
      self._brake_pressed_count = min(-1, self._brake_pressed_count - 1)
