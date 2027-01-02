from collections import deque
from datetime import datetime
from enum import IntEnum
import math
import time

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.params import Params
from openpilot.common.tbt_signal import navigation_allowed
from openpilot.selfdrive.car.stock_lane_markings import UNKNOWN_LANES, stock_lane_codes
from openpilot.selfdrive.carrot.bluetooth.model import RUNTIME, WEB_RUNTIME, CommandReader, read_json
from openpilot.selfdrive.carrot.bluetooth.physical import HOLD_PATH
from openpilot.selfdrive.controls.lib.desire_lib.boundary_indicator import BoundaryIndicator
from openpilot.selfdrive.controls.lib.desire_lib.boundary_lane import MANUAL_INDICATOR_MIN_SPEED
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane import (
  KST,
  external_sdi_bus_lane_active,
  extract_gps_position,
  gyeongbu_bus_lane_operating,
  gyeongbu_bus_lane_zone,
)
from openpilot.selfdrive.controls.lib.desire_lib.indicator_observer import ModelIndicator
from openpilot.selfdrive.controls.lib.desire_lib.auto_signal_echo import AutoSignalEcho
from openpilot.selfdrive.carrot.road_view import NO_LANE_M, road_edges

from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LaneChangeState, LaneChangeDirection, TurnDirection,
  LANE_CHANGE_SPEED_MIN, LANE_CHANGE_TIME_MAX,
  BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT,
  DESIRES, TURN_DESIRES
)
from openpilot.selfdrive.controls.lib.desire_lib.highway_lane import ANY_LINE as HIGHWAY_ANY_LINE, MERGING as HIGHWAY_MERGING, SIDES as HIGHWAY_SIDES, HighwayLane
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState
from openpilot.selfdrive.controls.lib.desire_lib.maneuver_classifier import classify_maneuver_type
from openpilot.selfdrive.controls.lib.desire_lib.lever import (
  LEVER_LATCHED, LEVER_REQUEST_WAIT_S, LaneCrossing, LeverForcedTurn, LeverRequestWait, lever_maneuver,
)
from openpilot.selfdrive.controls.lib.desire_lib.right_lane import RightLaneAhead, distance_setting, front_clear, room
from openpilot.selfdrive.controls.lib.desire_lib.web_lane import WebLaneRequest
from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import HybridLaneEstimator, LanePositionEstimate, is_solid_lane_line

# Without a model-detected crossing, a lever press this early in laneChangeFinishing is still the driver
# re-lighting the lamp of the change that just crossed, not a request for the next one.
STALK_QUEUE_GUARD_S = 0.3
AUTO_SIGNAL_ECHO_STARTUP_TAP_S = 0.5
AUTO_SIGNAL_ECHO_DARK_CLEAR_S = 0.6
AUTO_SIGNAL_ECHO_TAIL_MAX_S = 12.0
# LaneChangeBsmAbort (see _bsm_abort). The model plans back to the lane the car centre is in once its desire history is
# cleared (modeld clears it on bsm_aborted): open-loop replays of Traverse lane changes, 2026-12-14 with the stock model and
# 2026-12-30 with every other one for the comma's GPU and with Springbok (modeld.desire_history_clearable).
# It turns a change back only this early: the model's line crossing misses some crossings (4 of 24 comma changes on the
# 2026-10~12 Traverse logs; the change-side line probability drops to ~0.1 during a change), and changes started from the
# lane centre crossed 2.06-4.16 s after the start (28 changes). Camera time (modelV2.timestampEof), so a dropped frame
# never stretches it.
BSM_ABORT_MAX_S = 1.8
# ... and never once a change-side line (any confidence) shows the car centre this close to it or past it, in case the
# model relabels the lines late
BSM_ABORT_CROSS_M = 0.1
# ... and never for a change that started with the car centre this close to the change-side line (already on its way
# over, e.g. the driver steering it: those crossed 0.35-1.95 s after the start, or before it), when that line is seen.
BSM_ABORT_MIN_START_Y = 1.0
BSM_ABORT_START_LINE_PROB = 0.3
# the signal must stay on this long (camera time, and at least 2 model frames): two 10 Hz samples of GM 0x142 at least,
# so one stray sample never steers the car back
BSM_ABORT_CONFIRM_S = 0.15
# modelV2.meta.laneChangeBsmAbort (the alert, the side turned back from) stays on this long after a turn-back, unless
# a new lane change or turn starts
BSM_ABORT_ALERT_S = 3.0
# after a turn-back no lane change or turn that way starts until nothing (driver lamp, lever, ATC, a remote or carrot
# command) has asked for it this long
BSM_ABORT_RELEASE_S = 0.5
# AutoTurnControl 4: posts were in the way there within that time (they stand up to some 15 m apart, and one is missed now and then)
POSTS_S = 2.0

ATC_PRE_LANE_MAX_DIST_M = 2000.0
SIDE_REAR_FAR_MIN_DIST = 24.85
AUTO_OVERTAKE_RETURN_MIN_WAIT_S = 5.0
AUTO_OVERTAKE_RETURN_CLEAR_S = 3.0
AUTO_OVERTAKE_RETURN_MIN_LANE_PROB = 0.5
AUTO_OVERTAKE_RETURN_FRONT_MIN_GAP_M = 25.0
AUTO_OVERTAKE_RETURN_FRONT_GAP_TIME_S = 1.2
AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S = 3.0
AUTO_OVERTAKE_RETURN_FRONT_TTC_S = 5.0
AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M = 65.0
AUTO_OVERTAKE_RETURN_REAR_BLOCK_M = 15.0
AUTO_OVERTAKE_RETURN_REAR_CLOSING_M = 25.0
AUTO_OVERTAKE_RETURN_CORNER_FRONT_M = 15.0
AUTO_OVERTAKE_RETURN_CORNER_REAR_M = 20.0
AUTO_OVERTAKE_RETURN_MAX_DPATH_M = 5.2

AUTO_OVERTAKE_FAST_CONFIRM_S = 0.8
AUTO_OVERTAKE_LEFT_CLEAR_S = 0.3
AUTO_OVERTAKE_REAR_SAMPLE_S = 0.5
AUTO_OVERTAKE_REAR_SAMPLE_MIN_S = 0.3
AUTO_OVERTAKE_REAR_MIN_CLOSURE_M = 0.4
AUTO_OVERTAKE_REAR_PROJECT_S = 2.5
AUTO_OVERTAKE_REAR_PROJECT_GAP_M = 22.0
AUTO_OVERTAKE_FAST_MIN_DIST_M = 25.0
AUTO_OVERTAKE_FAST_MAX_DIST_M = 130.0
AUTO_OVERTAKE_FAST_MIN_LEAD_SPEED_KPH = 30.0
AUTO_OVERTAKE_FAST_MIN_LEAD_ACCEL_MPS2 = -1.5
AUTO_OVERTAKE_BLUE_LANE_HOLD_S = 10.0


class ReturnGate(IntEnum):
  CLEAR = 0
  MINIMUM = 1
  DWELL = 2
  ROUTE = 3
  HOLD = 4
  LANE = 5
  LINE = 6
  BLINDSPOT = 7
  REAR = 8
  FRONT = 9
  INVALID = 13
  SIDE = 14
  QUEUED = 15


class DesireHelper:
  def __init__(self, *, has_rear_bsm: bool = False, require_live_bsm: bool = False,
               boundary_indicator_supported: bool = False):
    self.has_rear_bsm = has_rear_bsm
    self.require_live_bsm = require_live_bsm
    self.params = Params()
    self.pass_nudge = None
    self.nudged_change = False
    self.bluetooth_commands = CommandReader('lane')
    self.web_commands = CommandReader('lane', root=WEB_RUNTIME)
    self.web_lane = WebLaneRequest()   # a Carrot web lane-change button press (desire_lib/web_lane.py)
    self.highway_lane = HighwayLane()  # AutoTurnControl 4: a lane change for the route (desire_lib/highway_lane.py)
    self.right_ahead = RightLaneAhead()   # AutoTurnControlRightLaneChange: asks for the same ahead of a right turn or fork
    self.right_ahead_asked = False     # the one under way in highway_lane is from there
    self.right_ahead_change = False    # and so is the change under way
    self.web_change = False            # the change under way started from one of them: its side stays for the counter-steer cancel
    self.highway_change = False        # ... from the latter
    self.params_read = False           # no web request before the lane-change settings were read once
    self.frame = 0

    # FSM core
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay = 0.0
    self.maneuver_type = "none"  # "none" / "turn" / "lane_change"

    self.desire = log.Desire.none
    self.turn_direction = TurnDirection.none
    self.enable_turn_desires = True
    self.turn_desire_state = False
    self.desire_disable_count = 0
    self.turn_disable_count = 0

    # per-side states
    self.left = SideState("left")
    self.right = SideState("right")
    self.previous_stock_lane_codes: tuple[int, int] | None = None

    # blinker/ATC state (원본 변수들 유지)
    self.blinker_ignore = False
    self.driver_blinker_state = BLINKER_NONE
    self.carrot_blinker_state = BLINKER_NONE
    self.carrot_lane_change_count = 0
    self.carrot_cmd_index_last = 0
    self.atc_type = ""
    self.atc_active = 0  # 0: 없음, 1: ATC 동작, 2: 충돌

    # auto lane change
    self.auto_lane_change_enable = False
    self.next_lane_change = False

    # turn-signal lever presses (carState.*BlinkerStalkCount): an explicit request for the next lane change
    self.stalk_counts = None
    self.queued_lane_change = BLINKER_NONE
    self.finishing_timer = 0.0
    self.queued_wait = 0.0
    self.lever_wait = LeverRequestWait()
    self.lever_forced_turn = LeverForcedTurn()
    self.crossing = LaneCrossing()
    self.blinker_hold_direction = LaneChangeDirection.none  # modelV2.meta.laneChangeBlinkerHold
    self.lever_turn = False  # modelV2.meta.leverTurn: the turn desire comes from a latched lever
    self.boundary_indicator_supported = bool(boundary_indicator_supported)
    self.auto_blinker_mode = 0
    self.boundary_indicator_enabled = False
    self.manual_turn_indicator_enabled = False
    self.model_desire_indicator_enabled = False
    self.model_path_indicator_enabled = False
    self.manual_indicator_minimum = MANUAL_INDICATOR_MIN_SPEED
    journal = read_json(RUNTIME / 'boundary-indicator.json', {}) if self.boundary_indicator_supported else None
    self.boundary_indicator = BoundaryIndicator(journal, minimum_speed=MANUAL_INDICATOR_MIN_SPEED)
    self.indicator_journal_time = 0.0
    self.model_indicator = ModelIndicator()
    self.signal_echo = AutoSignalEcho()
    self.auto_turn_signal = LaneChangeDirection.none
    self.auto_turn_signal_lane_change = False
    self.auto_signal_echo_side = BLINKER_NONE
    self.auto_signal_echo_active = False
    self.auto_signal_echo_age = 0.0
    self.auto_signal_echo_dark_timer = 0.0
    self.auto_signal_echo_tail_timer = 0.0
    self.manual_blinker_override = False

    # keep pulse
    self.keep_pulse_timer = 0.0

    # params
    self.laneChangeNeedTorque = 0
    self.laneChangeBsd = 0
    self.laneLineCheck = 0
    self.laneChangeDelay = 0.0
    self.laneChangeMinSpeed = self._read_min_speed()  # m/s, 0 = no minimum; from the first frame on, not 5 s later
    self.blinkerLatchedTurn = 0.0  # m/s, 0 = off
    self.laneChangeLeverWait = False
    self.laneChangeBsmAbort = False

    # LaneChangeBsmAbort
    self.external_model = False
    self.bsm_abort_supported = False  # set by modeld each frame: the model now driving has a desire history it can clear
    self.bsm_abort_enabled = False    # decided when this laneChangeStarting began (setting, model, start position)
    self.bsm_abort_armed = False      # the change side's signal was off at the start, or seen off since
    self.bsm_abort_on_frames = 0
    self.bsm_abort_on_since = None    # camera time (s) the signal came on, this run of frames
    self.bsm_abort_start_t = None     # camera time (s) of the start transition
    self.bsm_abort_crossed = False    # a change-side line put the car centre at or past it during this change
    self.bsm_aborted = False          # this update wants the change turned back: modeld clears the model's desire
                                      # history, then bsm_abort_commit() (or bsm_abort_clear_failed()) settles it
    self.bsm_abort_pending_dir = LaneChangeDirection.none
    self.bsm_abort_alert_frames = 0  # model frames the turn-back alert has left, this one included
    self.bsm_abort_alert_side = LaneChangeDirection.none
    self.bsm_abort_alert = LaneChangeDirection.none   # modelV2.meta.laneChangeBsmAbort: the side turned back from
    # per side: frames nothing has asked for that side since a turn-back from it (None: not blocked)
    self.bsm_abort_blocks = {BLINKER_LEFT: None, BLINKER_RIGHT: None}

    self.highway_line_ok = False      # the line on the side of the route's request may be crossed now
    self.highway_merging = False           # to the left, over a double line or one that is not known
    self.highway_any_line = BLINKER_NONE   # the side where any white line may be, seen well or not: within 1 km of the exit or fork
    self.posts_at = {BLINKER_LEFT: -1e9, BLINKER_RIGHT: -1e9}   # frame posts were last seen in the way there (AutoTurnControl 4)
    self.posts_frames = 0
    self.abort_from_centre = False    # the change began far enough from its line to be turned back in time
    self.bsm_abort_posts = False      # modelV2.meta.autoLaneChangePosts: the turn-back was for posts
    self.posts_ahead = False          # ... or they are there and the change goes on: the driver has to steer
    self.auto_change = LaneChangeDirection.none   # modelV2.meta.autoLaneChange: about to change there for the route
    self.auto_change_waits = False                # modelV2.meta.autoLaneChangeWaits: somebody is there

    # misc
    self.prev_desire_enabled = False
    self.desireLog = ""

    # externally readable flags
    self.lane_change_available_left = False
    self.lane_change_available_right = False
    self.lane_change_obstacle_left = False
    self.lane_change_obstacle_right = False

    # 자동 추월 & 하위차선 자동 복귀 (현대·기아·제네시스 후측방 BSM + 전방 레이더 격리)
    self.autoOvertakeEnabled = False
    self.autoOvertakeReturnEnabled = False
    self.autoOvertakeMinSpeedKph = 60
    self.autoOvertakeSpeedDropPct = 10
    self.autoOvertakeMaxDropPct = 30
    self.autoOvertakeFastSpeedDiffKph = 20
    self.autoOvertakeSlowTime = 10
    self.autoOvertakeCooldown = 30
    self.vNaviJunctionAssist = False

    self.auto_overtake_direction = LaneChangeDirection.none
    self.auto_overtake_slow_timer = 0.0
    self.auto_overtake_fast_timer = 0.0
    self.auto_overtake_left_clear_timer = 0.0
    self.auto_overtake_rear_samples = {"left": deque(), "right": deque()}
    self.auto_overtake_rear_block_until = {"left": 0.0, "right": 0.0}
    self.auto_overtake_near_junction = False
    self.overtake_start_lane = (0, 0)
    self.auto_overtake_fast_track_id = -1
    self.auto_overtake_fast_triggered = False
    self.auto_overtake_cooldown = 0.0
    self.auto_overtake_in_progress = False
    self.auto_overtake_return_pending = False
    self.auto_overtake_return_in_progress = False
    self.auto_overtake_return_wait_timer = 0.0
    self.auto_overtake_return_clear_timer = 0.0
    self.auto_overtake_blue_lane_hold = 0.0
    self._bus_lane_now_kst = None
    self._bus_lane_cached_kst = None
    self._bus_lane_kst_frame = -100

    # 중앙선 역주행 방지 복귀 가드 및 하이브리드 진입 차로 추정기
    self.centerlineReturnGuard = False
    self.centerline_wrong_way_timer = 0.0
    self.centerline_left_yellow_hold = 0.0
    self.centerline_crossed_left = False
    self.centerline_return_active = False
    self.centerline_guard_cooldown = 0.0
    self.lane_estimator = HybridLaneEstimator()
    self.lane_position = LanePositionEstimate()

  @property
  def auto_lane_allowed(self) -> bool:
    return bool(self.has_rear_bsm and not self.require_live_bsm)

  # ─────────────────────────────────────────────
  # params/model
  # ─────────────────────────────────────────────
  def _update_params_periodic(self):
    if self.frame == 1 or self.frame % 20 == 0:
      try:
        mode_raw = self.params.get_int("AutoBlinkerControl")
        self.auto_blinker_mode = mode_raw if mode_raw in (0, 1, 2) else 0
        lamp_mode = self.boundary_indicator_supported and self.auto_blinker_mode in (1, 2)
        self.boundary_indicator_enabled = lamp_mode and self.params.get_bool("ManualLaneChangeIndicator")
        self.manual_turn_indicator_enabled = lamp_mode and self.params.get_bool("ManualTurnIndicator")
        self.model_desire_indicator_enabled = lamp_mode and self.params.get_bool("ModelDesireIndicator")
        self.model_path_indicator_enabled = lamp_mode and self.params.get_bool("ModelPathIndicator")
        self._sync_indicator_journal()
      except Exception:
        pass
      try:
        self.autoOvertakeEnabled = bool(self.params.get_bool("AutoOvertakeEnabled"))
        self.autoOvertakeReturnEnabled = bool(self.params.get_bool("AutoOvertakeReturnEnabled"))
        self.autoOvertakeMinSpeedKph = max(40, min(110, int(self.params.get_int("AutoOvertakeMinSpeed"))))
        self.autoOvertakeSpeedDropPct = max(5, min(30, int(self.params.get_int("AutoOvertakeSpeedDropPct"))))
        self.autoOvertakeMaxDropPct = max(0, min(70, int(self.params.get_int("AutoOvertakeMaxDropPct"))))
        self.autoOvertakeFastSpeedDiffKph = max(0, min(50, int(self.params.get_int("AutoOvertakeFastSpeedDiff"))))
        self.autoOvertakeSlowTime = max(3, min(30, int(self.params.get_int("AutoOvertakeSlowTime"))))
        self.autoOvertakeCooldown = max(5, min(120, int(self.params.get_int("AutoOvertakeCooldown"))))
        self.vNaviJunctionAssist = bool(self.params.get_bool("VNaviJunctionAssist"))
        self.centerlineReturnGuard = bool(self.params.get_bool("CenterlineReturnGuard"))
      except Exception:
        pass
    if self.frame % 100 == 0:
      self.laneChangeNeedTorque = self.params.get_int("LaneChangeNeedTorque")
      self.laneChangeBsd = self.params.get_int("LaneChangeBsd")
      self.laneLineCheck = self.params.get_int("LaneLineCheck")
      self.laneChangeDelay = self.params.get_float("LaneChangeDelay") * 0.1
      self.laneChangeMinSpeed = self._read_min_speed()
      self.blinkerLatchedTurn = self.params.get_int("BlinkerLatchedTurn") * CV.KPH_TO_MS
      self.laneChangeLeverWait = self.params.get_bool("LaneChangeLeverWait")
      self.laneChangeBsmAbort = self.params.get_bool("LaneChangeBsmAbort")
      self.right_ahead.limit = distance_setting(self.params)
      try:
        self.auto_blinker_mode = self.params.get_int("AutoBlinkerControl")
        lamp_mode = self.boundary_indicator_supported and self.auto_blinker_mode in (1, 2)
        self.boundary_indicator_enabled = lamp_mode and self.params.get_bool("ManualLaneChangeIndicator")
        self.manual_turn_indicator_enabled = lamp_mode and self.params.get_bool("ManualTurnIndicator")
        self.model_desire_indicator_enabled = lamp_mode and self.params.get_bool("ModelDesireIndicator")
        self.model_path_indicator_enabled = lamp_mode and self.params.get_bool("ModelPathIndicator")
      except Exception:
        pass
      self.params_read = True
    elif self.right_ahead.limit and self.frame % 10 == 0:
      self.right_ahead.limit = distance_setting(self.params)   # switched off, it starts nothing more

  def _sync_indicator_journal(self, now: float | None = None) -> None:
    if not self.boundary_indicator_supported:
      return
    journal = read_json(RUNTIME / 'boundary-indicator.json', {})
    if not isinstance(journal, dict):
      return
    stamp = journal.get('time')
    direction = journal.get('mask', journal.get('direction'))
    now_s = time.monotonic() if now is None else now
    if (type(stamp) in (int, float) and math.isfinite(stamp) and
        self.indicator_journal_time < stamp <= now_s and now_s - stamp < 20 and
        type(direction) is int and direction in (1, 2, 3)):
      self.boundary_indicator.own(now_s, direction)
      self.indicator_journal_time = float(stamp)

  def _read_min_speed(self):
    """LaneChangeMinSpeed (km/h) in m/s. Never written, a Params table that predates it, or below 0: the default, not 0
    (as Navdy reads it, policy.read_lane_change_min_kph)."""
    try:
      value = int(self.params.get("LaneChangeMinSpeed"))
    except Exception:
      value = -1
    return LANE_CHANGE_SPEED_MIN if value < 0 else min(value, 200) * CV.KPH_TO_MS

  def _check_desire_state(self, modeldata, carstate, maneuver_type):
    desire_state = modeldata.meta.desireState
    orientation_rate = abs(modeldata.orientationRate.z[5])
    orientation_rate_future = abs(modeldata.orientationRate.z[15])

    self.turn_desire_state = (desire_state[1] + desire_state[2]) > 0.1

    if maneuver_type == "turn" and abs(carstate.steeringAngleDeg) > 80 and orientation_rate_future < orientation_rate:
      self.turn_disable_count = int(10.0 / DT_MDL)
    else:
      self.turn_disable_count = max(0, self.turn_disable_count - 1)

  # ─────────────────────────────────────────────
  # blinkers/ATC (원본 로직 유지, side 계산은 별개)
  # ─────────────────────────────────────────────
  def _update_driver_blinker(self, carstate):
    raw_st = carstate.leftBlinker * 1 + carstate.rightBlinker * 2
    st = self.boundary_indicator.filter_lamp(raw_st) if self.boundary_indicator_supported else raw_st
    changed = st != self.driver_blinker_state
    self.driver_blinker_state = st

    enabled = st in (BLINKER_LEFT, BLINKER_RIGHT)
    if self.laneChangeNeedTorque < 0:
      enabled = False
    return st, changed, enabled

  def _filter_external_auto_signal_echo(self, carstate, driver_st, driver_changed, driver_enabled,
                                        physical_stalk_press, stalk_press, lever):
    """외부 물리 깜빡이 보드(B1 BLE 등)가 자동 차선변경/회전 신호(auto_turn_signal)를 출력할 때,
    원터치 접점 펄스(op=1 탭 + op=4 홀드) 및 종료 후 BCM 잔여 점멸을 운전자 레버 조작으로 오인하지 않도록 분리한다."""
    if not self.boundary_indicator_supported or self.auto_signal_echo_side == BLINKER_NONE:
      self.auto_signal_echo_side = BLINKER_NONE
      self.auto_signal_echo_active = False
      self.auto_signal_echo_age = 0.0
      self.auto_signal_echo_dark_timer = 0.0
      self.auto_signal_echo_tail_timer = 0.0
      return driver_st, driver_changed, driver_enabled, physical_stalk_press, stalk_press, lever

    echo_side = self.auto_signal_echo_side
    self.auto_signal_echo_age += DT_MDL
    opp_side = BLINKER_RIGHT if echo_side == BLINKER_LEFT else BLINKER_LEFT
    raw_lamps = int(bool(carstate.leftBlinker)) | (int(bool(carstate.rightBlinker)) << 1)
    driver_valid = bool(getattr(carstate, "turnSignalDriverValid", False))
    driver_dir = int(getattr(carstate, "turnSignalDriverDirection", 0) or 0) if driver_valid else BLINKER_NONE

    same_side_driver_tap = (
      self.auto_signal_echo_age > max(AUTO_SIGNAL_ECHO_STARTUP_TAP_S, 0.75) and
      physical_stalk_press == echo_side
    )
    real_driver_override = (
      lever == LEVER_LATCHED or
      physical_stalk_press == opp_side or
      bool(raw_lamps & opp_side) or
      driver_dir in (BLINKER_LEFT, BLINKER_RIGHT) or
      same_side_driver_tap
    )
    if real_driver_override:
      if driver_st == echo_side:
        driver_changed = True
      self.manual_blinker_override = True
      self.auto_signal_echo_side = BLINKER_NONE
      self.auto_signal_echo_active = False
      self.auto_signal_echo_age = 0.0
      self.auto_signal_echo_dark_timer = 0.0
      self.auto_signal_echo_tail_timer = 0.0
      return driver_st, driver_changed, driver_enabled, physical_stalk_press, stalk_press, lever

    if not self.auto_signal_echo_active:
      self.auto_signal_echo_tail_timer += DT_MDL
      if (raw_lamps & echo_side) == 0 and lever == 0:
        self.auto_signal_echo_dark_timer += DT_MDL
      else:
        self.auto_signal_echo_dark_timer = 0.0
      if (self.auto_signal_echo_dark_timer >= AUTO_SIGNAL_ECHO_DARK_CLEAR_S or
          self.auto_signal_echo_tail_timer >= AUTO_SIGNAL_ECHO_TAIL_MAX_S):
        self.auto_signal_echo_side = BLINKER_NONE
        self.auto_signal_echo_age = 0.0
        self.auto_signal_echo_dark_timer = 0.0
        self.auto_signal_echo_tail_timer = 0.0
        return driver_st, driver_changed, driver_enabled, physical_stalk_press, stalk_press, lever

    if driver_st == echo_side:
      driver_st = BLINKER_NONE
      driver_enabled = False
      driver_changed = False
    if physical_stalk_press == echo_side:
      physical_stalk_press = BLINKER_NONE
    if stalk_press == echo_side:
      stalk_press = BLINKER_NONE
    if lever == 1:
      lever = 0
    return driver_st, driver_changed, driver_enabled, physical_stalk_press, stalk_press, lever

  def _update_external_auto_signal_echo_owner(self):
    if not self.boundary_indicator_supported:
      self.auto_signal_echo_side = BLINKER_NONE
      self.auto_signal_echo_active = False
      return
    required_mode = 2 if self.auto_turn_signal_lane_change else 1
    active_side = (
      BLINKER_LEFT if self.auto_turn_signal == LaneChangeDirection.left else
      BLINKER_RIGHT if self.auto_turn_signal == LaneChangeDirection.right else
      BLINKER_NONE
    )
    if active_side != BLINKER_NONE and self.auto_blinker_mode >= required_mode:
      if self.auto_signal_echo_side != active_side or not self.auto_signal_echo_active:
        self.auto_signal_echo_age = 0.0
      self.auto_signal_echo_side = active_side
      self.auto_signal_echo_active = True
      self.auto_signal_echo_dark_timer = 0.0
      self.auto_signal_echo_tail_timer = 0.0
    elif self.auto_signal_echo_active:
      self.auto_signal_echo_active = False
      self.auto_signal_echo_dark_timer = 0.0
      self.auto_signal_echo_tail_timer = 0.0

  def _update_stalk(self, carstate) -> int:
    """Side of a turn-signal lever press since the last update (BLINKER_LEFT/RIGHT), else BLINKER_NONE.

    The lamp-based blinker cannot show a press while the lamp is already flashing (one press flashes
    for ~4 s); the lever counters can, and a counter never misses a press between 20 Hz updates.
    """
    counts = (getattr(carstate, "leftBlinkerStalkCount", None), getattr(carstate, "rightBlinkerStalkCount", None))
    if counts[0] is None or counts[1] is None:
      return BLINKER_NONE
    last, self.stalk_counts = self.stalk_counts, counts
    if last is None:
      return BLINKER_NONE
    if counts[0] != last[0]:
      return BLINKER_LEFT
    if counts[1] != last[1]:
      return BLINKER_RIGHT
    return BLINKER_NONE

  def _leave_pre(self, request):
    """A web or route request ends. Waiting in preLaneChange on it, the FSM goes back to off so whatever asks next (the
    driver's lever, say) starts afresh, with its own delay instead of the time this one already waited."""
    if request.confirmed and not self.web_change and self.lane_change_state == LaneChangeState.preLaneChange:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.prev_desire_enabled = False

  def _drop_web_lane(self, why):
    self._leave_pre(self.web_lane)
    self.web_lane.drop(why)

  def _drop_asked(self, asked, why):
    (self._drop_highway_lane if asked is self.highway_lane else self._drop_web_lane)(why)

  def _drop_highway_lane(self, why, refused=False):
    self._leave_pre(self.highway_lane)
    if refused and self.right_ahead_asked:   # which keeps it for that point only
      self.right_ahead.refuse(self.highway_lane.clock())
      self.highway_lane.drop(why)
    elif refused:
      self.highway_lane.refuse(self.highway_lane.side, why)
    else:
      self.highway_lane.drop(why)

  def _highway_line(self, side, view, carstate):
    """0 (dashed) when AutoTurnControl 4 may cross the line there: by the Jetson's look at the road alone, see road_view.py. However it
    looks, not where the radar has the edge of the road too near for a lane."""
    if self.frame - self.posts_at[side] < POSTS_S / DT_MDL:
      return 1
    edge = road_edges(carstate)[0 if side == BLINKER_LEFT else 1]
    if edge is not None and edge < NO_LANE_M:
      return 1
    if view is None:
      return -1
    i = 0 if side == BLINKER_LEFT else 1
    if not view.colored[i] and (side == self.highway_any_line or
                                side == BLINKER_LEFT and self.highway_merging and not view.opens[i] and
                                (view.lines[i] != 1 or view.double[i])):
      return 0
    return view.lines[i]

  def _ahead_line(self, view, carstate, stock_sample_fresh):
    """0 (dashed) when AutoTurnControlRightLaneChange may cross the line on the right: as the Jetson sees it, and where that sees none by
    the car's own camera. No other car tells what its lines are (see _web_line_ok), so there it takes the Jetson."""
    line, codes = self._highway_line(BLINKER_RIGHT, view, carstate), stock_lane_codes(carstate)
    if line != -1 or codes is None or not stock_sample_fresh or not carstate.canValid or getattr(carstate, "canTimeout", False):
      return line
    return codes[1]

  def _want_right_ahead(self, carstate, modeldata, radarState, carrotMan, view, carrot_fresh, radar_fresh, stock_sample_fresh):
    """AutoTurnControlRightLaneChange: the side it wants now, and whether the lane there may be entered and is free ahead."""
    if not self.right_ahead.on:
      self.right_ahead.reset()
      return BLINKER_NONE, (False, False)
    lane_ok = self._ahead_line(view, carstate, stock_sample_fresh) == 0 and room(modeldata, self.right.lane_width)
    front = radar_fresh and front_clear(radarState)
    settled = self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange) and not carstate.steeringPressed
    side = self.right_ahead.update(self.highway_lane.clock(), carstate.vEgo, carrotMan if carrot_fresh else None, lane_ok and front and settled,
                                   self.right_ahead_asked)
    return side, (lane_ok, front)

  def _update_highway_lane(self, carstate, wanted, allowed, other_request, view, ahead=None):
    """AutoTurnControl 4: the lane change the route asks for, once its lamp is answered to the FSM like a web button's.
    ahead: it is AutoTurnControlRightLaneChange that asks, see _want_right_ahead."""
    lane = self.highway_lane
    left, right = (bool(side.bsd_detected_now) or bool(side.side_object_detected) for side in (self.left, self.right))
    lane.look(left, right or ahead is not None and not ahead[1])
    asker = lane.side if lane.active else wanted
    line_ok = opens = False
    if asker != BLINKER_NONE:
      line, side = self._highway_line(asker, view, carstate), self._get_selected_side(asker)
      line_ok = line == 0 and (side.lane_available or side.edge_available)
      opens = line == -1 and view is not None and view.opens[0 if asker == BLINKER_LEFT else 1]
      if ahead is not None:
        line_ok, opens = ahead[0] and (side.lane_available or side.edge_available), False
    if lane.active:
      against = self._against(carstate, lane.side)
      if against or self.driver_blinker_state == (BLINKER_RIGHT if lane.side == BLINKER_LEFT else BLINKER_LEFT):
        self._drop_highway_lane("the driver steers the other way" if against else "the driver signals the other way", refused=True)
        if ahead is not None:
          wanted = BLINKER_NONE   # (asked for before this no)
      elif other_request:
        self._drop_highway_lane("another request")
      elif not allowed:
        self._drop_highway_lane("lane changes not possible now")
    # (the ordinary ATC to the same side may be waiting in preLaneChange: this one goes first)
    off = self.lane_change_state == LaneChangeState.off or ahead is not None and self.lane_change_state == LaneChangeState.preLaneChange
    off = off and self.turn_direction == TurnDirection.none and self.desire_disable_count == 0
    off = off and self.bsm_abort_blocks.get(wanted) is None   # just turned back from there: it asks anew, with its lamp, after that
    if why := lane.update(wanted, allowed and not other_request and off, line_ok or opens):
      self._drop_highway_lane(why)
    self.right_ahead_asked = lane.active and ahead is not None
    self.highway_line_ok = line_ok and lane.active

  def _web_buttons_on(self):
    """ObdTurnButtons, read every frame while a web request lives (a few seconds): turning it off ends the request at
    once rather than at the next periodic read."""
    try:
      return bool(self.params.get_bool("ObdTurnButtons"))
    except Exception:
      return False

  @staticmethod
  def _against(carstate, side):
    """The driver steers against that side (positive torque is to the left)."""
    return bool(carstate.steeringPressed) and (
      (carstate.steeringTorque < 0 and side == BLINKER_LEFT) or (carstate.steeringTorque > 0 and side == BLINKER_RIGHT))

  @staticmethod
  def _web_line_ok(carstate, stock_sample_fresh, blinker_state):
    """The line to cross is not known to be solid: the car's camera (Traverse stockLaneMarkings, fresh) where it has
    one, else the lane-line type (mod 0 or 5, as LaneLineCheck reads it). The FSM alone does not check lines with
    LaneLineCheck 0. A car that reports no line type (every GM but the Traverse: leftLaneLine/rightLaneLine are never set
    and read 0) changes lanes over any line: the owner's choice on 2026-12-16, when the OBD buttons opened to every GM."""
    i = 0 if blinker_state == BLINKER_LEFT else 1
    codes = stock_lane_codes(carstate)
    if codes is not None:
      if not stock_sample_fresh or not carstate.canValid or getattr(carstate, "canTimeout", False):
        return False
      return codes[i] == 0
    code = carstate.leftLaneLine if i == 0 else carstate.rightLaneLine
    return int(code) % 10 in (0, 5)

  def _update_atc_blinker(self, carrotMan, driver_blinker_state, remote=None, *, nav_allowed=True):
    atc_type = carrotMan.atcType if nav_allowed else "none"
    atc_blinker_state = BLINKER_NONE

    # 유지 카운트는 DesireHelper에서 관리
    if self.carrot_lane_change_count > 0:
      atc_blinker_state = self.carrot_blinker_state
    elif remote in ('laneLeft', 'laneRight'):
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if remote == 'laneLeft' else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif carrotMan.carrotCmdIndex != self.carrot_cmd_index_last and carrotMan.carrotCmd == "LANECHANGE":
      self.carrot_cmd_index_last = carrotMan.carrotCmdIndex
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif atc_type in ("turn left", "turn right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type == "turn left" else BLINKER_RIGHT
        self.atc_active = 1
        self.blinker_ignore = False
    elif atc_type in ("fork left", "fork right", "atc left", "atc right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type in ("fork left", "atc left") else BLINKER_RIGHT
        self.atc_active = 1
    else:
      self.atc_active = 0

    # 충돌 시 ATC 무효
    if driver_blinker_state != BLINKER_NONE and atc_blinker_state != BLINKER_NONE and driver_blinker_state != atc_blinker_state:
      atc_blinker_state = BLINKER_NONE
      self.atc_active = 2

    atc_desire_enabled = atc_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT)

    # blinker_ignore
    if driver_blinker_state == BLINKER_NONE:
      self.blinker_ignore = False
    if self.blinker_ignore:
      atc_blinker_state = BLINKER_NONE
      atc_desire_enabled = False

    # 타입 변경 1프레임 무시
    if self.atc_type != atc_type:
      atc_desire_enabled = False
    self.atc_type = atc_type

    return atc_blinker_state, atc_desire_enabled

  # ─────────────────────────────────────────────
  # per-side processing (핵심: 좌/우 모두 매 프레임 계산)
  # ─────────────────────────────────────────────
  def _process_sides(self, carstate, modeldata, radarState, stock_codes=None):
    # geometry (좌/우)
    # left: outer laneLines[0], current laneLines[1], edge[0], cur_prob laneLineProbs[1]
    self.left.update_lane_geometry(
      modeldata.laneLines[0], modeldata.laneLineProbs[0],
      modeldata.laneLines[1],
      modeldata.roadEdges[0],
      cur_prob=modeldata.laneLineProbs[1],
    )
    # right: outer laneLines[3], current laneLines[2], edge[1], cur_prob laneLineProbs[2]
    self.right.update_lane_geometry(
      modeldata.laneLines[3], modeldata.laneLineProbs[3],
      modeldata.laneLines[2],
      modeldata.roadEdges[1],
      cur_prob=modeldata.laneLineProbs[2],
    )

    # Leave the legacy fields untouched for HUD and other vehicle ports.
    left_code, right_code = stock_codes if stock_codes is not None else (carstate.leftLaneLine, carstate.rightLaneLine)
    self.left.update_lane_line_info(left_code)
    self.right.update_lane_line_info(right_code)
    if stock_codes is not None:
      # An OEM marking transition is a classification, not a maneuver request.
      self.left.lane_line_info_edge_detect = self.right.lane_line_info_edge_detect = False

    # BSD 설정
    ignore_bsd = (self.laneChangeBsd < 0)

    # obstacles
    v_ego = carstate.vEgo
    ahead = (radarState.leadOne, *radarState.leadsCenter)
    self.left.update_obstacles(v_ego, radarState.leadLeft, carstate.leftBlindspot, ignore_bsd,
                               bsd_hold_sec=2.0, radar_objects=radarState.leadsLeft, ahead_objects=ahead,
                               other_objects=radarState.leadsRight)
    self.right.update_obstacles(v_ego, radarState.leadRight, carstate.rightBlindspot, ignore_bsd,
                                bsd_hold_sec=2.0, radar_objects=radarState.leadsRight, ahead_objects=ahead,
                                other_objects=radarState.leadsLeft)

    # compute available (include BSD+object)
    if stock_codes is not None:
      left_line_ok, right_line_ok = (left_code == 0, right_code == 0)
    elif self.laneLineCheck >= 1:
      left_line_ok = self.left.lane_line_info_mod in (0, 5)
      right_line_ok = self.right.lane_line_info_mod in (0, 5)
    else:
      # Hyundai lane color: 0 none, 1 white, 2 yellow, 3 blue. Only yellow blocks a lane change.
      left_line_ok = self.left.lane_line_info_raw // 10 != 2
      right_line_ok = self.right.lane_line_info_raw // 10 != 2
    if self.centerline_return_active and self.centerlineReturnGuard and self.auto_lane_allowed:
      right_line_ok = True
    self.left.compute_lane_change_available(lane_line_info_lt_20=left_line_ok, ignore_bsd=ignore_bsd)
    self.right.compute_lane_change_available(lane_line_info_lt_20=right_line_ok, ignore_bsd=ignore_bsd)
    if stock_codes is not None:
      # Keep radar/BSM release handling on a stable dashed marking, but don't
      # generate that trigger when only the marking becomes usable again.
      for side, previous in zip((self.left, self.right), self.previous_stock_lane_codes or UNKNOWN_LANES, strict=True):
        if previous != 0:
          side.lane_change_available_released = False
    self.previous_stock_lane_codes = stock_codes

    self.left.update_triggers()
    self.right.update_triggers()

    # externally readable
    self.lane_change_available_left = self.left.lane_change_available
    self.lane_change_available_right = self.right.lane_change_available
    # Display only (Navdy lane-change icon): what this helper treats as a car on each side, before any LaneChangeBsd
    # ignore, so a car the driver chose to ignore is still shown.
    self.lane_change_obstacle_left = self._side_obstacle(self.left)
    self.lane_change_obstacle_right = self._side_obstacle(self.right)

    # 광각 좌회전 유도선 보조(_approach) 등을 위한 하이브리드 진입 차로 추정 업데이트
    nav_lane, nav_count = self._navi_lane_position(carstate)
    left_edge_m = right_edge_m = 0.0
    cur_lane_w = HybridLaneEstimator.DEFAULT_LANE_W
    try:
      r_edges = getattr(modeldata, "roadEdges", None)
      if r_edges and len(r_edges) >= 2:
        if r_edges[0] is not None and len(r_edges[0].y) > 0:
          left_edge_m = abs(float(r_edges[0].y[0]))
        if r_edges[1] is not None and len(r_edges[1].y) > 0:
          right_edge_m = abs(float(r_edges[1].y[0]))
      l_lines = getattr(modeldata, "laneLines", None)
      l_probs = getattr(modeldata, "laneLineProbs", None)
      if l_lines and l_probs and len(l_lines) >= 3 and len(l_probs) >= 3:
        if (l_lines[1] is not None and l_lines[2] is not None and
            float(l_probs[1]) >= 0.4 and float(l_probs[2]) >= 0.4 and
            len(l_lines[1].y) > 0 and len(l_lines[2].y) > 0):
          w_est = abs(float(l_lines[2].y[0]) - float(l_lines[1].y[0]))
          if 2.7 <= w_est <= 4.5:
            cur_lane_w = w_est
    except (AttributeError, IndexError, TypeError, ValueError):
      pass
    controlled_est = self._controlled_access_road(carstate)
    left_raw_est = self.left.lane_line_info_raw
    right_raw_est = self.right.lane_line_info_raw
    left_solid_est = is_solid_lane_line(left_raw_est)
    right_solid_est = is_solid_lane_line(right_raw_est)
    left_yellow_est = (
      (left_raw_est // 10 == 2) and left_solid_est and
      not (controlled_est and self.left.lane_available and self.left.edge_available)
    )
    left_leads_est = list(getattr(radarState, "leadsLeft", ()) or ()) + list(getattr(radarState, "leadsLeft2", ()) or ())
    right_leads_est = list(getattr(radarState, "leadsRight", ()) or ()) + list(getattr(radarState, "leadsRight2", ()) or ())
    self.lane_position = self.lane_estimator.update(
      navi_current_lane=nav_lane,
      navi_lane_count=nav_count,
      mapped_lane_count=getattr(carstate, "vehicleNaviMappedLaneCount", 0),
      controlled=controlled_est,
      lane_width_m=cur_lane_w,
      left_road_edge_m=left_edge_m,
      right_road_edge_m=right_edge_m,
      left_lane_available=bool(self.left.lane_available or self.left.edge_available),
      right_lane_available=bool(self.right.lane_available or self.right.edge_available),
      left_line_yellow=left_yellow_est,
      left_line_blue=controlled_est and (left_raw_est // 10 == 3),
      left_line_solid=left_solid_est,
      right_line_solid=right_solid_est,
      left_line_dashed=(left_raw_est in (10, 15, 30, 35)) or (controlled_est and left_raw_est in (20, 25)),
      right_line_dashed=(right_raw_est in (10, 15, 30, 35)) or (controlled_est and right_raw_est in (20, 25)),
      left_blindspot=bool(getattr(carstate, "leftBlindspot", False)),
      right_blindspot=bool(getattr(carstate, "rightBlindspot", False)),
      left_radar_leads=left_leads_est,
      right_radar_leads=right_leads_est,
      v_ego=float(getattr(carstate, "vEgo", 0.0)),
    )

  @staticmethod
  def _side_obstacle(side: SideState) -> bool:
    return bool(side.bsd_detected_now or side.bsd_hold_counter > 0 or side.side_object_detected)

  @staticmethod
  def _change_line_distance(modeldata, left: bool):
    """Distance from the car centre to the change-side lane line now (m), or None when that line is not seen (the model
    fills line coordinates whatever its confidence)."""
    lines = getattr(modeldata, "laneLines", None)
    probs = getattr(modeldata, "laneLineProbs", None)
    i = 1 if left else 2
    if lines is None or probs is None or len(lines) < 3 or len(probs) < 3 or not len(getattr(lines[i], "y", None) or ()):
      return None
    if probs[i] < BSM_ABORT_START_LINE_PROB:
      return None
    return abs(float(lines[i].y[0]))

  @staticmethod
  def _change_line_signed(modeldata, left: bool):
    """How far the change-side lane line still is toward the change side (m; 0 or less once the car centre reached it),
    whatever its confidence, or None without lines. Model y is to the right: the left line is negative."""
    lines = getattr(modeldata, "laneLines", None)
    i = 1 if left else 2
    if lines is None or len(lines) < 3 or not len(getattr(lines[i], "y", None) or ()):
      return None
    y = float(lines[i].y[0])
    return -y if left else y

  @staticmethod
  def _camera_time(modeldata):
    """modelV2.timestampEof in seconds, or None when not filled in."""
    t = getattr(modeldata, "timestampEof", 0) or 0
    return t * 1e-9 if t > 0 else None

  @staticmethod
  def _oem_blindspot(carstate, left: bool) -> bool:
    """The vehicle's own blind-spot signal, without a camera (ONNX/Xiaoge) detection merged into carState.*Blindspot."""
    if getattr(carstate, "blindspotSplitSourcesValid", False):
      return bool(getattr(carstate, "leftBlindspotOem" if left else "rightBlindspotOem", False))
    return bool(getattr(carstate, "leftBlindspot" if left else "rightBlindspot", False))

  def nudge_start_visible(self, modeldata, left):
    # Require the turn-back window to be available at the start of a proposed change.
    line = self._change_line_signed(modeldata, left)
    return (line is not None and BSM_ABORT_MIN_START_Y <= line <= 3.0 and
            self._change_line_distance(modeldata, left) is not None and
            BSM_ABORT_START_LINE_PROB <= modeldata.laneLineProbs[1 if left else 2] <= 1.)

  def model_drives(self, external: bool, forgets: bool) -> None:
    """From modeld with each frame, before update(): whether the Jetson's model drives, and whether the one that drives can forget a
    lane change. When the link to the Jetson fails in the middle of one, the internal model starts from nothing and is asked for the
    change anew: a signal that came on before that counts only after it has gone off."""
    if external != self.external_model:
      self.bsm_abort_armed = False
      self.bsm_abort_on_frames = 0
    self.external_model, self.bsm_abort_supported = external, forgets

  def _bsm_abort_start(self, carstate, modeldata) -> None:
    """The first laneChangeStarting frame: whether this change may be turned back, and whether the change side's signal
    was off as it started (a signal already on means the driver pushed the change on against it)."""
    self.bsm_abort_enabled = False
    self.bsm_abort_on_frames = 0
    self.bsm_abort_on_since = None
    self.bsm_abort_crossed = False
    self.bsm_abort_start_t = self._camera_time(modeldata)
    self.posts_frames, self.abort_from_centre = 0, False
    if self.lane_change_direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      return
    left = self.lane_change_direction == LaneChangeDirection.left
    start_y = self._change_line_distance(modeldata, left)
    line = self._change_line_signed(modeldata, left)
    self.bsm_abort_crossed = line is not None and line <= BSM_ABORT_CROSS_M
    self.abort_from_centre = start_y is None or start_y >= BSM_ABORT_MIN_START_Y
    if not (self.laneChangeBsmAbort and self.bsm_abort_supported and self.laneChangeBsd >= 0):
      return
    self.bsm_abort_enabled = self.abort_from_centre
    # armed only by a signal read off on valid CAN
    self.bsm_abort_armed = bool(carstate.canValid) and not self._oem_blindspot(carstate, left)

  def _bsm_abort(self, carstate, modeldata, since_crossing: float) -> bool:
    """LaneChangeBsmAbort: turn a change back when the vehicle's blind-spot signal on the change side comes on before
    the car centre crossed the line, and stays on BSM_ABORT_CONFIRM_S.

    Only for a change it was enabled for at the start (setting on, LaneChangeBsd not -1, a model whose desire history
    modeld can clear, not started near the line), while the setting still allows it and that model still drives, and
    only in the first BSM_ABORT_MAX_S. Only a signal that comes on during the change counts: one on at the start, one
    the driver pushes the wheel on against, or one seen while another model drove, counts only after it has gone off.
    Never once the model saw the crossing or a line put the centre at it, and nothing counts on invalid CAN."""
    if not (self.bsm_abort_enabled and self.laneChangeBsmAbort and self.laneChangeBsd >= 0):
      return False
    if not self.bsm_abort_supported:
      self.bsm_abort_armed = False   # another model drives: its own history, and the run of frames breaks
      self.bsm_abort_on_frames = 0
      return False
    if not carstate.canValid:
      self.bsm_abort_on_frames = 0   # an invalid frame neither confirms nor re-arms
      return False
    left = self.lane_change_direction == LaneChangeDirection.left
    line = self._change_line_signed(modeldata, left)
    if line is not None and line <= BSM_ABORT_CROSS_M:
      self.bsm_abort_crossed = True
    if not self._oem_blindspot(carstate, left):
      self.bsm_abort_armed = True
      self.bsm_abort_on_frames = 0
      return False
    toward = carstate.steeringTorque > 0 if left else carstate.steeringTorque < 0
    if carstate.steeringPressed and toward:
      self.bsm_abort_armed = False   # the driver carries on with the signal on: their call until it goes off
      self.bsm_abort_on_frames = 0
      return False
    if not self.bsm_abort_armed:
      self.bsm_abort_on_frames = 0
      return False
    now = self._camera_time(modeldata)
    elapsed = self.lane_change_timer
    if now is not None and self.bsm_abort_start_t is not None:
      elapsed = max(elapsed, now - self.bsm_abort_start_t)
    if since_crossing >= 0.0 or self.bsm_abort_crossed or elapsed > BSM_ABORT_MAX_S:
      return False   # possibly over the line already: carrying on is the safer side
    if self.bsm_abort_on_frames == 0:
      self.bsm_abort_on_since = now
    self.bsm_abort_on_frames += 1
    if now is not None and self.bsm_abort_on_since is not None:
      span = now - self.bsm_abort_on_since
    else:
      span = (self.bsm_abort_on_frames - 1) * DT_MDL
    return self.bsm_abort_on_frames >= 2 and span >= BSM_ABORT_CONFIRM_S - 1e-6

  def bsm_abort_commit(self) -> None:
    """modeld cleared the model's desire history (bsm_aborted): the model plans back to the lane the car centre is still
    in. End the change as a steering cancel does, and let nothing that way start again until the request is gone
    (bsm_abort_blocks), so a lamp still on never retries on its own. Runs after update(), before modelV2 is filled."""
    side = self.bsm_abort_pending_dir
    self.bsm_abort_blocks[BLINKER_LEFT if side == LaneChangeDirection.left else BLINKER_RIGHT] = 0
    self.bsm_abort_alert_side = side
    self.bsm_abort_alert_frames = round(BSM_ABORT_ALERT_S / DT_MDL)
    self.bsm_abort_alert = side
    self.bsm_abort_enabled = False
    self.queued_lane_change = BLINKER_NONE
    self.next_lane_change = False
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.turn_direction = TurnDirection.none
    self.lane_change_timer = 0.0
    self.keep_pulse_timer = 0.0
    self.crossing = LaneCrossing()
    self.blinker_ignore = True
    self.blinker_hold_direction = LaneChangeDirection.none
    self.desire = log.Desire.none
    self.desireLog = "BSM:ABORT"
    if self.auto_overtake_in_progress or self.auto_overtake_return_in_progress or self.auto_overtake_return_pending:
      self._cancel_auto_overtake()
    if self.centerline_return_active:
      self.centerline_return_active = False
      self.centerline_wrong_way_timer = 0.0
      self.centerline_guard_cooldown = 10.0

  def bsm_abort_clear_failed(self) -> None:
    """modeld could not clear the model's desire history: the model carries on with the change, so the change carries
    on here too (as with the setting off) and is never turned back."""
    self.bsm_abort_enabled = False
    self.desireLog = "BSM:ABORT_NOT_CLEARED"

  @staticmethod
  def _atc_side(atc_type: str) -> int:
    if atc_type in ("turn left", "fork left", "atc left"):
      return BLINKER_LEFT
    if atc_type in ("turn right", "fork right", "atc right"):
      return BLINKER_RIGHT
    return BLINKER_NONE

  def _bsm_abort_blocked(self, requested: set) -> set:
    """Sides still blocked after a turn-back: a side unblocks once nothing asked for it for BSM_ABORT_RELEASE_S. Any
    request counts, also one this frame would not act on (an ATC type change, a lamp the setting ignores)."""
    release = int(BSM_ABORT_RELEASE_S / DT_MDL)
    for side, quiet in self.bsm_abort_blocks.items():
      if quiet is None:
        continue
      quiet = 0 if side in requested else quiet + 1
      self.bsm_abort_blocks[side] = None if quiet >= release else quiet
    return {side for side, quiet in self.bsm_abort_blocks.items() if quiet is not None}

  def _get_selected_side(self, blinker_state: int) -> SideState:
    return self.left if blinker_state == BLINKER_LEFT else self.right

  @staticmethod
  def _is_last_lane(side: SideState) -> bool:
    return side.lane_exist_count.counter <= 0 and not side.lane_change_available_geom

  def _posts_abort(self, modeldata, since_crossing: float) -> bool:
    """AutoTurnControl 4's own change, and posts come up on its line or behind it (the Jetson sees them from some 30 m on, a row of them
    along the line from 60 m, so not all of them before the start): back to the lane, as _bsm_abort does and no later than that. Where
    it cannot (an engine on the Jetson that does not forget the change) the driver is told to take the wheel: posts_ahead."""
    if not self.highway_change:
      return False
    left = self.lane_change_direction == LaneChangeDirection.left
    there = self.posts_at[BLINKER_LEFT if left else BLINKER_RIGHT] == self.frame
    self.posts_frames = self.posts_frames + 1 if there else 0
    self.posts_ahead = self.posts_frames >= 2 and since_crossing < 0.
    if not (self.bsm_abort_supported and self.abort_from_centre):
      return False
    line = self._change_line_signed(modeldata, left)
    if line is not None and line <= BSM_ABORT_CROSS_M:
      self.bsm_abort_crossed = True
    now, elapsed = self._camera_time(modeldata), self.lane_change_timer
    if now is not None and self.bsm_abort_start_t is not None:
      elapsed = max(elapsed, now - self.bsm_abort_start_t)
    return self.posts_ahead and not self.bsm_abort_crossed and elapsed <= BSM_ABORT_MAX_S

  # ─────────────────────────────────────────────
  # 자동 추월 & 하위차선 자동 복귀 헬퍼
  # ─────────────────────────────────────────────
  @staticmethod
  def _controlled_access_road(carstate) -> bool:
    return bool(
      getattr(carstate, "vehicleNaviControlledAccessRoad", False) or
      getattr(carstate, "naviMotorway", False) or
      getattr(carstate, "vehicleNaviCurveRoadAllowed", False)
    )

  @staticmethod
  def _navi_lane_position(cs) -> tuple[int, int]:
    if not getattr(cs, "canValid", True):
      return 0, 0
    lane = int(getattr(cs, "vehicleNaviCurrentLane", 0) or 0)
    count = int(getattr(cs, "vehicleNaviLaneCount", 0) or 0)
    if 1 <= lane <= count < 15:
      return lane, count
    return 0, 0

  @staticmethod
  def _curve_speed_kph(carrotMan) -> float:
    if carrotMan is not None and getattr(carrotMan, "desiredSource", "") in ("route", "vturn", "hda_curve", "hda_ramp", "turn", "curve"):
      speed = float(getattr(carrotMan, "desiredSpeed", 0) or 0)
      if 0.0 < speed <= 250.0:
        return speed
    return math.inf

  @staticmethod
  def _pass_cruise_ms(cs) -> float:
    kph = float(getattr(cs, "vCruise", 0.0) or 0.0)
    if 0.0 < kph <= 250.0:
      return kph * CV.KPH_TO_MS
    cruise_state = getattr(cs, "cruiseState", None)
    return float(getattr(cruise_state, "speed", 0.0) or 0.0)

  def _too_slow_to_pass(self, v_ego: float, cruise_ms: float) -> bool:
    drop = int(getattr(self, "autoOvertakeMaxDropPct", 0))
    if not (math.isfinite(cruise_ms) and cruise_ms > 0.0 and math.isfinite(v_ego)):
      return True
    return drop > 0 and v_ego <= cruise_ms * (1.0 - drop * 0.01) + 1e-6

  @staticmethod
  def _atc_blocks_auto_overtake(carrotMan, preparation_m: float = 0.0) -> bool:
    atc_type = str(getattr(carrotMan, "atcType", "") or "")
    if atc_type in ("", "none", "none prepare", "straight", "straight prepare"):
      return False
    if atc_type.endswith(" prepare"):
      dist = float(getattr(carrotMan, "xDistToTurn", 0.0) or 0.0)
      return not (dist > max(ATC_PRE_LANE_MAX_DIST_M, float(preparation_m)))
    return True

  def _right_exit_blocks_left_overtake(self, cs, nav) -> bool:
    if not self._controlled_access_road(cs):
      return False
    atc_type = str(getattr(nav, "atcType", "") or "").removesuffix(" prepare")
    if atc_type not in ("fork right", "atc right", "fork"):
      return False
    lane, count = self._navi_lane_position(cs)
    lanes_to_exit = max(1, count - lane + 1) if count > 0 else 2
    prep_after_pass = max(ATC_PRE_LANE_MAX_DIST_M, lanes_to_exit * 500.0)
    distance = float(getattr(nav, "xDistToTurn", 0.0) or 0.0)
    return 0.0 < distance <= prep_after_pass + max(0.0, float(getattr(cs, "vEgo", 0.0) or 0.0)) * LANE_CHANGE_TIME_MAX

  def _vehicle_navi_junction_overtake_blocked(self, carstate, carrotMan) -> bool:
    if not self.vNaviJunctionAssist:
      return False
    frw_info = int(getattr(carstate, "vehicleNaviFrwInfo", 0) or 0)
    jtype = int(getattr(carstate, "vehicleNaviJunctionType", 0) or 0)
    jdist = float(getattr(carstate, "vehicleNaviJunctionDistance", 0.0) or 0.0)
    if jtype not in (1, 2) and carrotMan is not None:
      jtype = int(getattr(carrotMan, "vehicleNaviJunctionType", 0) or 0)
      jdist = float(getattr(carrotMan, "vehicleNaviJunctionDistance", 0.0) or 0.0)
    return frw_info > 0 or (jtype in (1, 2) and 0.0 <= jdist <= 500.0)

  @staticmethod
  def _auto_lane_rear_blocked(distance: float, relative: float) -> bool:
    if -AUTO_OVERTAKE_RETURN_REAR_BLOCK_M <= distance <= 5.0:
      return True
    if -AUTO_OVERTAKE_RETURN_REAR_CLOSING_M <= distance < -AUTO_OVERTAKE_RETURN_REAR_BLOCK_M:
      return relative > -1.0
    return False

  def _update_auto_overtake_rear_clearance(self, side: str, distance: float, now: float) -> None:
    samples = self.auto_overtake_rear_samples[side]
    while samples and now - samples[0][0] > AUTO_OVERTAKE_REAR_SAMPLE_S:
      samples.popleft()
    if not math.isfinite(distance) or distance <= 0.0:
      samples.clear()
      return
    if samples and now - samples[-1][0] > AUTO_OVERTAKE_REAR_SAMPLE_MIN_S:
      samples.clear()
    if samples and 0.0 < distance < SIDE_REAR_FAR_MIN_DIST:
      then, previous = samples[0]
      elapsed = now - then
      closure = previous - distance
      if elapsed >= AUTO_OVERTAKE_REAR_SAMPLE_MIN_S and closure >= AUTO_OVERTAKE_REAR_MIN_CLOSURE_M:
        projected = distance - closure / elapsed * AUTO_OVERTAKE_REAR_PROJECT_S
        if projected < AUTO_OVERTAKE_REAR_PROJECT_GAP_M:
          self.auto_overtake_rear_block_until[side] = now + AUTO_OVERTAKE_REAR_SAMPLE_S
    samples.append((now, distance))

  def _get_bus_lane_kst(self) -> datetime:
    if self._bus_lane_now_kst is not None:
      return self._bus_lane_now_kst
    if self._bus_lane_cached_kst is None or self.frame - self._bus_lane_kst_frame >= 20:
      self._bus_lane_cached_kst = datetime.now(KST)
      self._bus_lane_kst_frame = self.frame
    return self._bus_lane_cached_kst

  def _bus_lane_overtake_status(self, carstate, carrotMan, *, update_hold: bool = False) -> tuple[bool, bool]:
    controlled = self._controlled_access_road(carstate)
    gps = extract_gps_position(carstate, carrotMan) if controlled else None
    zone = gyeongbu_bus_lane_zone(gps[0], gps[1], gps[2]) if gps is not None else ""
    gyeongbu_operating = gyeongbu_bus_lane_operating(zone, self._get_bus_lane_kst()) if zone else False
    gyeongbu_off_hours = bool(zone and not gyeongbu_operating)

    lane, count = self._navi_lane_position(carstate)
    lane_valid = 1 <= lane <= count < 15
    moving_into_lane1 = (not lane_valid) or (lane <= 2)

    left_line = int(getattr(carstate, "leftLaneLine", 0) or 0)
    left_is_blue = (left_line // 10) == 3

    if update_hold:
      if self.crossing.since >= 0.0 and not left_is_blue:
        self.auto_overtake_blue_lane_hold = 0.0
      elif left_is_blue and not gyeongbu_off_hours:
        self.auto_overtake_blue_lane_hold = AUTO_OVERTAKE_BLUE_LANE_HOLD_S
      else:
        self.auto_overtake_blue_lane_hold = max(0.0, self.auto_overtake_blue_lane_hold - DT_MDL)

    if gyeongbu_operating and moving_into_lane1:
      return True, False
    if not gyeongbu_off_hours and (left_is_blue or self.auto_overtake_blue_lane_hold > 0.0):
      return True, False
    if not gyeongbu_off_hours and moving_into_lane1 and external_sdi_bus_lane_active(carrotMan):
      return True, False
    return False, gyeongbu_off_hours

  def _overtake_lane_confirmed(self, cs, *, allow_blue_dashed: bool = False) -> bool:
    if not getattr(cs, "canValid", True):
      return False
    lane, count = self._navi_lane_position(cs)
    if 1 <= lane <= count < 15 and lane <= 1:
      return False
    left_line = int(getattr(cs, "leftLaneLine", 0) or 0)
    if left_line == 0:
      return True
    controlled = self._controlled_access_road(cs)
    line_color = left_line // 10
    if controlled:
      return (left_line % 10 in (0, 5)) and (allow_blue_dashed or line_color != 3)
    return left_line in (10, 15)

  def _auto_overtake_return_gate(self, carstate, modeldata, radarState, *, check_rear_approach: bool = False) -> ReturnGate:
    if self.right.lane_line_info_mod not in (0, 5):
      return ReturnGate.LINE
    if getattr(carstate, "naviTunnel", False) or getattr(carstate, "naviRoundabout", False):
      return ReturnGate.ROUTE
    if getattr(carstate, "steeringPressed", False):
      return ReturnGate.HOLD
    if getattr(carstate, "rightBlindspot", False) or getattr(carstate, "rightBlindspotOnnx", False) or self.right.bsd_hold_counter > 0:
      return ReturnGate.BLINDSPOT
    if self.right.side_object_detected:
      return ReturnGate.SIDE
    if not self.right.lane_change_available or not self.right.lane_available:
      return ReturnGate.LANE
    if getattr(carstate, "tbtRearInputsAvailable", False) and getattr(carstate, "tbtRightRearBlocked", False):
      return ReturnGate.REAR
    right_front_dist = float(getattr(carstate, "rightLongDist", 0.0) or 0.0)
    if 0.0 < right_front_dist < AUTO_OVERTAKE_RETURN_CORNER_FRONT_M:
      return ReturnGate.FRONT
    right_rear_dist = float(getattr(carstate, "rightRearLongDist", 0.0) or 0.0)
    if 0.0 < right_rear_dist < AUTO_OVERTAKE_RETURN_CORNER_REAR_M:
      return ReturnGate.REAR
    if check_rear_approach and time.monotonic() < self.auto_overtake_rear_block_until["right"]:
      return ReturnGate.REAR
    if getattr(self.right, "rear_far_blocked", False) or getattr(self.right, "rear_ttc_blocked", False):
      return ReturnGate.REAR

    v_ego = max(0.0, float(getattr(carstate, "vEgo", 0.0) or 0.0))
    min_front_gap = max(AUTO_OVERTAKE_RETURN_FRONT_MIN_GAP_M, v_ego * AUTO_OVERTAKE_RETURN_FRONT_GAP_TIME_S)

    if modeldata is not None:
      lane_probs = getattr(modeldata, "laneLineProbs", None)
      if lane_probs is not None and len(lane_probs) >= 4:
        if float(lane_probs[2]) < AUTO_OVERTAKE_RETURN_MIN_LANE_PROB or float(lane_probs[3]) < AUTO_OVERTAKE_RETURN_MIN_LANE_PROB:
          return ReturnGate.LINE
      right_y_min, right_y_max = 1.2, 5.5
      lane_lines = getattr(modeldata, "laneLines", None)
      if lane_lines is not None and len(lane_lines) >= 4:
        try:
          y2 = float(lane_lines[2].y[0])
          y3 = float(lane_lines[3].y[0])
          if math.isfinite(y2) and math.isfinite(y3) and y3 > y2:
            right_y_min = max(1.0, y2 - 0.5)
            right_y_max = max(right_y_min + 2.5, y3 + 0.8)
        except (AttributeError, IndexError, TypeError, ValueError):
          pass
      leads_v3 = getattr(modeldata, "leadsV3", None)
      if leads_v3 is not None:
        for vlead in leads_v3:
          if float(getattr(vlead, "prob", 0.0) or 0.0) < 0.35:
            continue
          try:
            vx = float(vlead.x[0])
            vy = float(vlead.y[0])
            vv = float(vlead.v[0]) if len(vlead.v) > 0 else v_ego
          except (AttributeError, IndexError, TypeError, ValueError):
            continue
          if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vv)):
            return ReturnGate.INVALID
          if right_y_min <= vy <= right_y_max:
            v_rel_vis = vv - v_ego
            if vx <= min_front_gap or vx + v_rel_vis * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S < min_front_gap:
              return ReturnGate.FRONT
            if v_rel_vis < -0.5 and vx < AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M and (vx / (-v_rel_vis)) < AUTO_OVERTAKE_RETURN_FRONT_TTC_S:
              return ReturnGate.FRONT

    if radarState is not None:
      errors = getattr(radarState, "radarErrors", None)
      if errors is not None and any(bool(getattr(errors, name, False)) for name in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")):
        return ReturnGate.INVALID
      right_tracks = []
      for list_name in ("leadsRight", "leadsRight2"):
        tracks = getattr(radarState, list_name, None)
        if tracks is not None:
          right_tracks.extend((obj, False) for obj in tracks)
      lead_right = getattr(radarState, "leadRight", None)
      if lead_right is not None:
        right_tracks.append((lead_right, False))
      cutin_tracks = getattr(radarState, "leadsCutIn", None)
      if cutin_tracks is not None:
        right_tracks.extend((obj, True) for obj in cutin_tracks)
      cutin_risk = getattr(radarState, "leadCutInRisk", None)
      if cutin_risk is not None:
        right_tracks.append((cutin_risk, True))

      for obj, require_right_side in right_tracks:
        if obj is None or not bool(getattr(obj, "status", False)):
          continue
        try:
          d_rel = float(getattr(obj, "dRel", 255.0))
          d_path = float(getattr(obj, "dPath", -3.0))
          y_rel = float(getattr(obj, "yRel", d_path))
          v_lead = float(getattr(obj, "vLead", v_ego))
          v_rel = float(getattr(obj, "vRel", v_lead - v_ego))
        except (TypeError, ValueError):
          return ReturnGate.INVALID
        if not (math.isfinite(d_rel) and math.isfinite(v_rel)):
          return ReturnGate.INVALID
        if require_right_side and not (d_path < -1.0 or y_rel < -1.0):
          continue
        if math.isfinite(d_path) and abs(d_path) > AUTO_OVERTAKE_RETURN_MAX_DPATH_M:
          continue
        if self._auto_lane_rear_blocked(d_rel, v_rel):
          return ReturnGate.SIDE
        if d_rel > 5.0:
          if d_rel < min_front_gap or d_rel + v_rel * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S < min_front_gap:
            return ReturnGate.FRONT
          if v_rel < -0.5 and d_rel < AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M and (d_rel / (-v_rel)) < AUTO_OVERTAKE_RETURN_FRONT_TTC_S:
            return ReturnGate.FRONT

    return ReturnGate.CLEAR

  def _auto_overtake_left_safe(self, carstate, modeldata, radarState) -> bool:
    if not self.left.lane_change_available or not self.left.lane_available:
      return False
    if self.left.lane_line_info_mod not in (0, 5):
      return False
    if getattr(carstate, "naviTunnel", False) or getattr(carstate, "naviRoundabout", False):
      return False
    if getattr(carstate, "steeringPressed", False):
      return False
    if getattr(carstate, "leftBlindspot", False) or getattr(carstate, "leftBlindspotOnnx", False):
      return False
    if self.left.bsd_hold_counter > 0 or self.left.side_object_detected:
      return False
    if getattr(carstate, "tbtRearInputsAvailable", False) and getattr(carstate, "tbtLeftRearBlocked", False):
      return False
    left_front_dist = float(getattr(carstate, "leftLongDist", 0.0) or 0.0)
    if 0.0 < left_front_dist < AUTO_OVERTAKE_RETURN_CORNER_FRONT_M:
      return False
    left_rear_dist = float(getattr(carstate, "leftRearLongDist", 0.0) or 0.0)
    if 0.0 < left_rear_dist < AUTO_OVERTAKE_RETURN_CORNER_REAR_M:
      return False
    if (time.monotonic() < self.auto_overtake_rear_block_until["left"] or
        getattr(self.left, "rear_far_blocked", False) or getattr(self.left, "rear_ttc_blocked", False)):
      return False

    v_ego = max(0.0, float(getattr(carstate, "vEgo", 0.0) or 0.0))
    min_front_gap = max(AUTO_OVERTAKE_RETURN_FRONT_MIN_GAP_M, v_ego * AUTO_OVERTAKE_RETURN_FRONT_GAP_TIME_S)

    if modeldata is not None:
      lane_probs = getattr(modeldata, "laneLineProbs", None)
      if lane_probs is not None and len(lane_probs) >= 4:
        if float(lane_probs[0]) < AUTO_OVERTAKE_RETURN_MIN_LANE_PROB or float(lane_probs[1]) < AUTO_OVERTAKE_RETURN_MIN_LANE_PROB:
          return False
      left_y_min, left_y_max = -5.5, -1.2
      lane_lines = getattr(modeldata, "laneLines", None)
      if lane_lines is not None and len(lane_lines) >= 4:
        try:
          y0 = float(lane_lines[0].y[0])
          y1 = float(lane_lines[1].y[0])
          if math.isfinite(y0) and math.isfinite(y1) and y0 < y1:
            left_y_max = min(-1.0, y1 + 0.5)
            left_y_min = min(left_y_max - 2.5, y0 - 0.8)
        except (AttributeError, IndexError, TypeError, ValueError):
          pass
      leads_v3 = getattr(modeldata, "leadsV3", None)
      if leads_v3 is not None:
        for vlead in leads_v3:
          if float(getattr(vlead, "prob", 0.0) or 0.0) < 0.35:
            continue
          try:
            vx = float(vlead.x[0])
            vy = float(vlead.y[0])
            vv = float(vlead.v[0]) if len(vlead.v) > 0 else v_ego
          except (AttributeError, IndexError, TypeError, ValueError):
            continue
          if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vv)):
            return False
          if left_y_min <= vy <= left_y_max:
            v_rel_vis = vv - v_ego
            if vx <= min_front_gap or vx + v_rel_vis * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S < min_front_gap:
              return False
            if v_rel_vis < -0.5 and vx < AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M and (vx / (-v_rel_vis)) < AUTO_OVERTAKE_RETURN_FRONT_TTC_S:
              return False

    if radarState is not None:
      errors = getattr(radarState, "radarErrors", None)
      if errors is not None and any(bool(getattr(errors, name, False)) for name in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")):
        return False
      left_tracks = []
      for list_name in ("leadsLeft", "leadsLeft2"):
        tracks = getattr(radarState, list_name, None)
        if tracks is not None:
          left_tracks.extend((obj, False) for obj in tracks)
      lead_left = getattr(radarState, "leadLeft", None)
      if lead_left is not None:
        left_tracks.append((lead_left, False))
      cutin_tracks = getattr(radarState, "leadsCutIn", None)
      if cutin_tracks is not None:
        left_tracks.extend((obj, True) for obj in cutin_tracks)
      cutin_risk = getattr(radarState, "leadCutInRisk", None)
      if cutin_risk is not None:
        left_tracks.append((cutin_risk, True))

      for obj, require_left_side in left_tracks:
        if obj is None or not bool(getattr(obj, "status", False)):
          continue
        try:
          d_rel = float(getattr(obj, "dRel", 255.0))
          d_path = float(getattr(obj, "dPath", 3.0))
          y_rel = float(getattr(obj, "yRel", d_path))
          v_lead = float(getattr(obj, "vLead", v_ego))
          v_rel = float(getattr(obj, "vRel", v_lead - v_ego))
        except (TypeError, ValueError):
          return False
        if not (math.isfinite(d_rel) and math.isfinite(v_rel)):
          return False
        if require_left_side and not (d_path > 1.0 or y_rel > 1.0):
          continue
        if math.isfinite(d_path) and abs(d_path) > AUTO_OVERTAKE_RETURN_MAX_DPATH_M:
          continue
        if self._auto_lane_rear_blocked(d_rel, v_rel):
          return False
        if d_rel > 5.0:
          if d_rel < min_front_gap or d_rel + v_rel * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S < min_front_gap:
            return False
          if v_rel < -0.5 and d_rel < AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M and (d_rel / (-v_rel)) < AUTO_OVERTAKE_RETURN_FRONT_TTC_S:
            return False

    return True

  def _auto_overtake_driver_veto(self, carstate) -> int:
    if self.lane_change_state == LaneChangeState.off and self.carrot_lane_change_count <= 0:
      return BLINKER_NONE
    if self.auto_overtake_in_progress:
      side, opposed = BLINKER_LEFT, carstate.steeringTorque < 0
    elif self.auto_overtake_return_in_progress:
      side, opposed = BLINKER_RIGHT, carstate.steeringTorque > 0
    elif self.centerline_return_active:
      side, opposed = BLINKER_RIGHT, carstate.steeringTorque > 0
      if not (carstate.steeringPressed and opposed):
        return BLINKER_NONE
      self.centerline_return_active = False
      self.centerline_wrong_way_timer = 0.0
      self.centerline_guard_cooldown = 10.0
      if self.carrot_lane_change_count > 0:
        self.carrot_lane_change_count = 0
      return side
    else:
      return BLINKER_NONE
    if not (carstate.steeringPressed and opposed):
      return BLINKER_NONE
    self._cancel_auto_overtake()
    return side

  def _cancel_auto_overtake(self) -> None:
    self.auto_overtake_in_progress = False
    self.auto_overtake_fast_triggered = False
    self.auto_overtake_return_pending = False
    self.auto_overtake_return_in_progress = False
    self.auto_overtake_return_wait_timer = 0.0
    self.auto_overtake_return_clear_timer = 0.0
    self.overtake_start_lane = (0, 0)
    self.auto_overtake_cooldown = float(self.autoOvertakeCooldown)
    if self.carrot_lane_change_count > 0:
      self.carrot_lane_change_count = 0

  def _update_centerline_return_guard(self, carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
                                      carrotMan, driver_enabled, stalk_press, remote):
    self.centerline_guard_cooldown = max(0.0, self.centerline_guard_cooldown - DT_MDL)
    self.centerline_left_yellow_hold = max(0.0, self.centerline_left_yellow_hold - DT_MDL)

    left_raw = int(getattr(carstate, "leftLaneLine", 0) or 0)
    right_raw = int(getattr(carstate, "rightLaneLine", 0) or 0)
    left_yellow = (left_raw // 10) == 2
    right_yellow = (right_raw // 10) == 2

    # 고속도로·자동차전용도로 및 3차로 이상 다차로, 또는 좌측에 백색 점선/청색 전용차로선이 있는 도로는
    # 우측 황색선이 중앙선이 아니라 갓길·주정차금지선·우측 전용차로선이므로 역주행 복귀 가드를 무장하지 않는다.
    highway_or_multilane = (
      bool(getattr(carstate, "naviMotorway", False)) or
      bool(getattr(carstate, "vehicleNaviCurveRoadAllowed", False)) or
      int(getattr(carstate, "vehicleNaviLaneCount", 0) or 0) >= 3 or
      int(getattr(carstate, "vehicleNaviMappedLaneCount", 0) or 0) >= 3 or
      int(getattr(self.lane_position, "lane_count", 0) or 0) >= 3 or
      left_raw in (10, 15, 30, 31, 35)
    )
    if highway_or_multilane:
      self.centerline_left_yellow_hold = 0.0
      self.centerline_crossed_left = False
    elif left_yellow and not right_yellow and lateral_active and not below_lane_change_speed:
      # 좌측 황색 중앙선이 실제로 차선 경계 근처(또는 좌측 차선변경 중)에서 관측된 직후 4초 이내에
      # 우측 황색선으로 반전될 때만 실제 중앙선 좌측 침범(centerline_crossed_left)으로 인정한다.
      left_close = True
      lane_lines = getattr(self, "_last_model_lane_lines", None)
      if lane_lines is not None and len(lane_lines) >= 2 and getattr(lane_lines[1], "y", None):
        try:
          y_left = float(lane_lines[1].y[0])
          changing_left = (
            self.lane_change_direction == LaneChangeDirection.left and
            self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
          )
          left_close = changing_left or (-1.35 <= y_left <= 0.35)
        except (IndexError, TypeError, ValueError):
          left_close = True
      if left_close:
        self.centerline_left_yellow_hold = 4.0
    elif right_yellow and not left_yellow:
      if self.centerline_left_yellow_hold > 0.0:
        self.centerline_crossed_left = True
    else:
      if self.centerline_left_yellow_hold <= 0.0:
        self.centerline_crossed_left = False

    same_side_cl_echo = (self.centerline_return_active and stalk_press == BLINKER_NONE and
                         int(bool(carstate.leftBlinker)) == 0 and int(bool(carstate.rightBlinker)) == 1)
    if not self.auto_lane_allowed or not self.centerlineReturnGuard or highway_or_multilane or \
       (driver_enabled and not same_side_cl_echo) or \
       stalk_press != BLINKER_NONE or not lateral_active or trailer_maneuver_blocked or below_lane_change_speed or \
       remote or self.turn_desire_state or \
       getattr(carrotMan, "atcType", "") not in ("", "none", "none prepare", "straight", "straight prepare"):
      self.centerline_wrong_way_timer = 0.0
      self.centerline_return_active = False
      return

    if self.lane_change_state != LaneChangeState.off:
      if not right_yellow and self.lane_change_state == LaneChangeState.preLaneChange:
        self.centerline_return_active = False
      return

    if self.centerline_return_active and self.carrot_lane_change_count > 0 and right_yellow and not left_yellow:
      return

    self.centerline_return_active = False
    if right_yellow and not left_yellow and self.centerline_crossed_left:
      self.centerline_wrong_way_timer += DT_MDL
    else:
      self.centerline_wrong_way_timer = 0.0

    # 갓길(edge_available 단독)로 진입하지 않도록 실제 우측 주행 차로(lane_available)가 확인될 때만 복귀한다.
    right_clear = (not self.right.side_object_detected) and (self.right.bsd_hold_counter == 0) and \
                  (not carstate.rightBlindspot) and (getattr(self.right, "lane_width", 0.0) >= 2.2) and \
                  bool(self.right.lane_available)
    if self.centerline_wrong_way_timer >= 1.5 and self.centerline_guard_cooldown <= 0.0 and \
       self.carrot_lane_change_count == 0 and right_clear:
      eff_delay = self.laneChangeDelay
      if self.boundary_indicator_supported and self.auto_blinker_mode >= 2:
        eff_delay = max(eff_delay, min(1.1, max(0.7, 20.0 / max(float(carstate.vEgo), 10.0))))
      self.carrot_lane_change_count = max(int(0.5 / DT_MDL), int((eff_delay + 0.5) / DT_MDL))
      self.carrot_blinker_state = BLINKER_RIGHT
      self.centerline_wrong_way_timer = 0.0
      self.centerline_left_yellow_hold = 0.0
      self.centerline_crossed_left = False
      self.centerline_return_active = True
      self.centerline_guard_cooldown = 10.0
      ignore_bsd = self.laneChangeBsd < 0
      self.right.compute_lane_change_available(lane_line_info_lt_20=True, ignore_bsd=ignore_bsd)
      self.lane_change_available_right = self.right.lane_change_available

  def _update_auto_overtake(self, carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
                            carrotMan, radarState, driver_enabled, stalk_press, remote, driver_st=BLINKER_NONE,
                            modeldata=None, route_blocks_overtake=False) -> None:
    self.auto_overtake_cooldown = max(0.0, self.auto_overtake_cooldown - DT_MDL)
    now = time.monotonic()

    if self.autoOvertakeEnabled and self.auto_lane_allowed:
      self._update_auto_overtake_rear_clearance("right", float(getattr(carstate, "rightRearLongDist", 0.0) or 0.0), now)
    else:
      self.auto_overtake_rear_samples["right"].clear()
      self.auto_overtake_rear_block_until["right"] = 0.0

    if not self.auto_lane_allowed or not self.autoOvertakeEnabled:
      self.auto_overtake_rear_samples["left"].clear()
      self.auto_overtake_rear_block_until["left"] = 0.0
      self.auto_overtake_blue_lane_hold = 0.0
      self.auto_overtake_slow_timer = 0.0
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_left_clear_timer = 0.0
      self.auto_overtake_fast_track_id = -1
      self.auto_overtake_fast_triggered = False
      self.auto_overtake_return_clear_timer = 0.0
      self.auto_overtake_return_wait_timer = 0.0
      self.auto_overtake_in_progress = False
      self.auto_overtake_return_pending = False
      self.auto_overtake_return_in_progress = False
      return

    self._update_auto_overtake_rear_clearance("left", float(getattr(carstate, "leftRearLongDist", 0.0) or 0.0), now)
    bus_lane_blocked, gyeongbu_off_hours = self._bus_lane_overtake_status(carstate, carrotMan, update_hold=True)

    executing_lc = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    expected_echo = (BLINKER_LEFT if self.auto_overtake_in_progress else
                     BLINKER_RIGHT if self.auto_overtake_return_in_progress else BLINKER_NONE)
    same_side_lamp_echo = (executing_lc and expected_echo != BLINKER_NONE and
                           stalk_press == BLINKER_NONE and driver_st == expected_echo)
    driver_cancel = (driver_enabled and not same_side_lamp_echo) or stalk_press != BLINKER_NONE

    if driver_cancel or not lateral_active or trailer_maneuver_blocked or \
       not getattr(getattr(carstate, "cruiseState", None), "enabled", False):
      self.auto_overtake_slow_timer = 0.0
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_left_clear_timer = 0.0
      self.auto_overtake_fast_track_id = -1
      self.auto_overtake_fast_triggered = False
      self.auto_overtake_return_clear_timer = 0.0
      self.auto_overtake_return_wait_timer = 0.0
      self.auto_overtake_in_progress = False
      self.auto_overtake_return_pending = False
      self.auto_overtake_return_in_progress = False
      return

    prep_dist = float(getattr(self.right_ahead, "limit", 0) or 0)
    hold = below_lane_change_speed or bool(remote) or self.turn_desire_state
    if hold or self._vehicle_navi_junction_overtake_blocked(carstate, carrotMan) or \
       self._atc_blocks_auto_overtake(carrotMan, prep_dist):
      self.auto_overtake_slow_timer = 0.0
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_left_clear_timer = 0.0
      self.auto_overtake_fast_track_id = -1
      self.auto_overtake_return_clear_timer = 0.0
      return

    if self.lane_change_state != LaneChangeState.off or self.carrot_lane_change_count > 0:
      return

    eff_delay = self.laneChangeDelay
    if self.boundary_indicator_supported and self.auto_blinker_mode >= 2:
      eff_delay = max(eff_delay, min(1.1, max(0.7, 20.0 / max(float(carstate.vEgo), 10.0))))
    pulse_frames = max(int(0.5 / DT_MDL), int((eff_delay + 0.5) / DT_MDL))

    if self.auto_overtake_return_pending:
      if not self.autoOvertakeReturnEnabled:
        self.auto_overtake_return_pending = False
        self.auto_overtake_return_wait_timer = 0.0
        self.auto_overtake_return_clear_timer = 0.0
        return
      self.auto_overtake_return_wait_timer += DT_MDL
      gate = self._auto_overtake_return_gate(carstate, modeldata, radarState, check_rear_approach=True)
      if gate == ReturnGate.CLEAR:
        self.auto_overtake_return_clear_timer += DT_MDL
      else:
        self.auto_overtake_return_clear_timer = 0.0

      waited = self.auto_overtake_return_wait_timer >= AUTO_OVERTAKE_RETURN_MIN_WAIT_S
      ready = waited and self.auto_overtake_return_clear_timer >= AUTO_OVERTAKE_RETURN_CLEAR_S
      if ready:
        self.carrot_lane_change_count = pulse_frames
        self.carrot_blinker_state = BLINKER_RIGHT
        self.auto_overtake_return_pending = False
        self.auto_overtake_return_in_progress = True
        self.auto_overtake_return_wait_timer = 0.0
        self.auto_overtake_return_clear_timer = 0.0
      return

    if route_blocks_overtake or bus_lane_blocked or not self._overtake_lane_confirmed(carstate, allow_blue_dashed=gyeongbu_off_hours):
      self.auto_overtake_slow_timer = self.auto_overtake_fast_timer = self.auto_overtake_left_clear_timer = 0.0
      self.auto_overtake_fast_track_id = -1
      return

    if self.auto_overtake_cooldown > 0.0 or self.auto_overtake_in_progress or self.auto_overtake_return_in_progress:
      return

    v_cruise_ms = self._pass_cruise_ms(carstate)
    pass_speed = min(v_cruise_ms, self._curve_speed_kph(carrotMan) * CV.KPH_TO_MS)
    if carrotMan is not None and getattr(carrotMan, "desiredSource", "") in ("hda", "cam", "hda_section", "section", "school"):
      cap = float(getattr(carrotMan, "desiredSpeed", 0) or 0)
      if 0.0 < cap <= 250.0:
        pass_speed = min(pass_speed, cap * CV.KPH_TO_MS)

    lead_one = getattr(radarState, "leadOne", None)
    lead_active = bool(lead_one is not None and getattr(lead_one, "status", False))

    min_cruise_ms = float(self.autoOvertakeMinSpeedKph) * CV.KPH_TO_MS
    speed_ratio = max(0.5, min(0.98, 1.0 - float(self.autoOvertakeSpeedDropPct) * 0.01))
    slow_time_s = float(self.autoOvertakeSlowTime)
    cooldown_s = float(self.autoOvertakeCooldown)

    too_slow_for_overtake = self._too_slow_to_pass(carstate.vEgo, v_cruise_ms)
    lead_passable = pass_speed >= v_cruise_ms or float(getattr(lead_one, "vLead", math.inf)) < pass_speed
    slow_candidate = (v_cruise_ms >= min_cruise_ms and lead_active and lead_passable and not too_slow_for_overtake and
                      carstate.vEgo <= pass_speed * speed_ratio + 1e-6)
    if slow_candidate:
      self.auto_overtake_slow_timer += DT_MDL
    else:
      self.auto_overtake_slow_timer = 0.0

    fast_diff_kph = int(getattr(self, "autoOvertakeFastSpeedDiffKph", 0))
    fast_candidate = False
    if fast_diff_kph > 0 and self._controlled_access_road(carstate) and \
       v_cruise_ms >= min_cruise_ms and not too_slow_for_overtake and \
       lead_active and bool(getattr(lead_one, "radar", False)):
      track_id = int(getattr(lead_one, "radarTrackId", -1))
      d_rel = float(getattr(lead_one, "dRel", 0.0) or 0.0)
      v_lead = float(getattr(lead_one, "vLead", 0.0) or 0.0)
      a_lead = float(getattr(lead_one, "aLeadK", 0.0) or 0.0)
      fast_diff_ms = float(fast_diff_kph) * CV.KPH_TO_MS
      min_lead_ms = AUTO_OVERTAKE_FAST_MIN_LEAD_SPEED_KPH * CV.KPH_TO_MS
      fast_candidate = (
        track_id >= 0 and math.isfinite(d_rel) and math.isfinite(v_lead) and math.isfinite(a_lead) and
        AUTO_OVERTAKE_FAST_MIN_DIST_M <= d_rel <= AUTO_OVERTAKE_FAST_MAX_DIST_M and
        v_lead >= min_lead_ms and a_lead >= AUTO_OVERTAKE_FAST_MIN_LEAD_ACCEL_MPS2 and
        (pass_speed - v_lead) >= fast_diff_ms - 1e-6 and
        carstate.vEgo >= v_lead - 5.0 * CV.KPH_TO_MS
      )
      if fast_candidate:
        if track_id != self.auto_overtake_fast_track_id:
          self.auto_overtake_fast_track_id = track_id
          self.auto_overtake_fast_timer = 0.0
        self.auto_overtake_fast_timer += DT_MDL
      else:
        self.auto_overtake_fast_timer = 0.0
        self.auto_overtake_fast_track_id = -1
    else:
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_fast_track_id = -1

    if (slow_candidate or fast_candidate) and self._auto_overtake_left_safe(carstate, modeldata, radarState):
      self.auto_overtake_left_clear_timer += DT_MDL
    else:
      self.auto_overtake_left_clear_timer = 0.0

    left_clear = self.auto_overtake_left_clear_timer + 1e-6 >= AUTO_OVERTAKE_LEFT_CLEAR_S
    fast_ready = left_clear and self.auto_overtake_fast_timer + 1e-6 >= AUTO_OVERTAKE_FAST_CONFIRM_S
    slow_ready = left_clear and self.auto_overtake_slow_timer + 1e-6 >= slow_time_s
    if fast_ready or slow_ready:
      self.carrot_lane_change_count = pulse_frames
      self.carrot_blinker_state = BLINKER_LEFT
      self.auto_overtake_slow_timer = 0.0
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_left_clear_timer = 0.0
      if slow_ready:
        self.auto_overtake_fast_track_id = -1
      self.auto_overtake_near_junction = self._vehicle_navi_junction_overtake_blocked(carstate, carrotMan)
      self.auto_overtake_fast_triggered = fast_ready and not slow_ready
      self.auto_overtake_in_progress = True
      self.auto_overtake_return_pending = False
      self.auto_overtake_return_in_progress = False
      self.auto_overtake_cooldown = cooldown_s

  # ─────────────────────────────────────────────
  # main update
  # ─────────────────────────────────────────────
  def nobody_asks(self, atc_type: str) -> bool:
    """No lane change and no turn is asked for, waits, goes on or was just turned back (ModelLaneMove)"""
    none = LaneChangeDirection.none
    return self.lane_change_state == LaneChangeState.off and self.turn_direction == TurnDirection.none and \
      self.desire == log.Desire.none and none == self.blinker_hold_direction == self.auto_change == self.bsm_abort_alert and \
      self.auto_turn_signal == none and not self.auto_overtake_in_progress and \
      not self.auto_overtake_return_pending and not self.auto_overtake_return_in_progress and \
      not self.centerline_return_active and self.carrot_lane_change_count == 0 and \
      self._atc_side(atc_type) == BLINKER_NONE

  def update(self, carstate, modeldata, lateral_active, lane_change_prob, carrotMan, radarState, *, stock_sample_fresh=False,
             carrot_fresh=False, radar_fresh=False, road_view=None, long_active=True):
    """carrot_fresh: carrotMan is alive (a route request must not outlive it); radar_fresh: so is radarState;
    road_view: carrot.road_view.RoadView or None"""
    self.frame += 1
    self.posts_ahead = False
    self._update_params_periodic()

    # counts
    self.carrot_lane_change_count = max(0, self.carrot_lane_change_count - 1)
    self.lane_change_delay = max(0.0, self.lane_change_delay - DT_MDL)

    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < self.laneChangeMinSpeed
    trailer_maneuver_blocked = carstate.trailerConnected

    prev_lane_change_state = self.lane_change_state
    lever_decided_turn = False
    self.bsm_aborted = False
    self.manual_blinker_override = False
    overtake_completed = False

    # per-side compute (좌/우 모두)
    self.highway_any_line = HIGHWAY_ANY_LINE.get(carrotMan.atcType, BLINKER_NONE) if carrot_fresh else BLINKER_NONE
    self.highway_merging = carrot_fresh and carrotMan.atcType == HIGHWAY_MERGING
    stock_codes = stock_lane_codes(carstate) if self.laneLineCheck >= 1 else None
    if stock_codes is not None and (not stock_sample_fresh or not carstate.canValid or getattr(carstate, "canTimeout", False)):
      stock_codes = UNKNOWN_LANES
    for side, there in zip((BLINKER_LEFT, BLINKER_RIGHT), road_view.posts if road_view is not None else (), strict=False):
      if there:
        self.posts_at[side] = self.frame
    if stock_codes is not None and self.highway_lane.active:
      line = self._ahead_line(road_view, carstate, stock_sample_fresh) if self.right_ahead_asked else \
        self._highway_line(self.highway_lane.side, road_view, carstate)
      stock_codes = (line, stock_codes[1]) if self.highway_lane.side == BLINKER_LEFT else (stock_codes[0], line)
    self._process_sides(carstate, modeldata, radarState, stock_codes=stock_codes)
    if trailer_maneuver_blocked:
      self.left.lane_change_available = False
      self.right.lane_change_available = False
      self.lane_change_available_left = False
      self.lane_change_available_right = False
      self.auto_lane_change_enable = False
      self.next_lane_change = False
      self.desireLog = "TRAILER:MANEUVER_BLOCKED"

    # desire state from model
    self._check_desire_state(modeldata, carstate, self.maneuver_type)

    # blinkers
    nav_allowed = navigation_allowed(carrotMan, carstate, long_active)
    driver_st, driver_changed, driver_enabled = self._update_driver_blinker(carstate)
    physical_stalk_press = self._update_stalk(carstate)
    stalk_press = self.boundary_indicator.filter_lamp(physical_stalk_press) if self.boundary_indicator_supported else physical_stalk_press
    lever = getattr(carstate, "blinkerLever", 0)
    if self.boundary_indicator_supported:
      (driver_st, driver_changed, driver_enabled,
       physical_stalk_press, stalk_press, lever) = self.signal_echo.filter(
        carstate, self.auto_blinker_mode in (1, 2), driver_st, driver_changed, driver_enabled,
        physical_stalk_press, stalk_press, lever)
      (driver_st, driver_changed, driver_enabled,
       physical_stalk_press, stalk_press, lever) = self._filter_external_auto_signal_echo(
        carstate, driver_st, driver_changed, driver_enabled, physical_stalk_press, stalk_press, lever)
    forced_turn = self.lever_forced_turn.update(lever, getattr(carstate, "blinkerLamp", 0))
    if self.lever_wait.update(self.laneChangeLeverWait, stalk_press, lever, driver_st, self.lane_change_state,
                              self.laneChangeDelay):
      driver_enabled = driver_changed = False  # one-touch request timed out: ignore the lamp until it goes dark
    remote_allowed = lateral_active and carstate.canValid and not below_lane_change_speed and not trailer_maneuver_blocked
    remote = self.bluetooth_commands.read(allowed=remote_allowed)
    cancel_auto_overtake = self._auto_overtake_driver_veto(carstate)
    route_blocks_overtake = bool(
      (nav_allowed and self._atc_side(carrotMan.atcType)) or
      self.highway_lane.active or self.right_ahead_asked or self.web_lane.active or
      (self.pass_nudge is not None and self.pass_nudge.pending) or
      self._right_exit_blocks_left_overtake(carstate, carrotMan)
    )
    self._update_auto_overtake(
      carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
      carrotMan, radarState, driver_enabled, stalk_press, remote,
      driver_st=driver_st, modeldata=modeldata, route_blocks_overtake=route_blocks_overtake,
    )
    self._last_model_lane_lines = getattr(modeldata, "laneLines", None)
    self._update_centerline_return_guard(
      carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
      carrotMan, driver_enabled, stalk_press, remote,
    )
    atc_st, atc_enabled = self._update_atc_blinker(carrotMan, driver_st, remote, nav_allowed=nav_allowed)

    # Carrot web lane-change button: only when nothing else asks for a change or a turn, and it gives way to anything
    # that does (the driver's lever either way included: that request then starts afresh, with its own delay).
    other_request = bool(driver_st or stalk_press or remote or atc_st or (nav_allowed and self._atc_side(carrotMan.atcType)) or
                         self.carrot_lane_change_count or self.queued_lane_change or
                         (self.pass_nudge is not None and self.pass_nudge.pending))
    web_allowed = (remote_allowed and self.params_read and not getattr(carstate, "canTimeout", False) and
                   self.laneChangeNeedTorque >= 0 and not getattr(carstate, "hazardLights", False))
    route_waits = self.highway_lane.active and self.lane_change_state == LaneChangeState.preLaneChange
    web = self.web_commands.read(allowed=(web_allowed and not other_request and not self.web_lane.active and
                                          (self.lane_change_state == LaneChangeState.off or route_waits) and
                                          self.turn_direction == TurnDirection.none and self.desire_disable_count == 0))
    if web in ('laneLeft', 'laneRight'):
      flashing = self.highway_lane.side
      if self.highway_lane.active:   # the driver's own button goes first, and the other way it is a no to the route's change
        self._drop_highway_lane("the web button", refused=flashing != (BLINKER_LEFT if web == 'laneLeft' else BLINKER_RIGHT))
      self.web_lane.take(web, self.laneChangeDelay, before=flashing)
    if self.web_lane.active:
      if other_request:
        self._drop_web_lane("another request")
      elif not web_allowed:
        self._drop_web_lane("lane changes not possible now")
      elif self._against(carstate, self.web_lane.side):
        self._drop_web_lane("the driver steers the other way")
      elif not self._web_buttons_on():
        self._drop_web_lane("the button setting was turned off")
      elif not self.web_lane.update():
        self._drop_web_lane(self.web_lane.why)
    route, ahead = HIGHWAY_SIDES.get(carrotMan.atcType, BLINKER_NONE) if carrot_fresh else BLINKER_NONE, None
    if (self.right_ahead_asked or self.right_ahead_change) and BLINKER_LEFT in (driver_st, stalk_press):
      # The lever alone does not turn a change back, here as in any other: but no further lane after this one.
      self.right_ahead.refuse(self.highway_lane.clock())
    if self.right_ahead.on and self.highway_lane.active and not self.right_ahead_asked:
      self._drop_highway_lane("AutoTurnControl is not 4 any more")   # its side and its line are not those looked at from here on
    if self.right_ahead.on or self.right_ahead_asked:   # (never together with AutoTurnControl 4)
      route, ahead = self._want_right_ahead(carstate, modeldata, radarState, carrotMan, road_view, carrot_fresh, radar_fresh,
                                            stock_sample_fresh)
      if carrotMan.atcType in ("atc right", "fork right"):   # the ordinary ATC, to the same side, is nobody else's request
        other_request = bool(driver_st or stalk_press or remote or self.carrot_lane_change_count or self.queued_lane_change or
                             (self.pass_nudge is not None and self.pass_nudge.pending))
    else:
      self.right_ahead.reset()
    self._update_highway_lane(carstate, route, web_allowed, other_request or self.web_lane.active, road_view, ahead)
    if self.right_ahead_asked:
      atc_st, atc_enabled = BLINKER_NONE, False   # it waits until this one is over
    asked = self.highway_lane if self.highway_lane.active else self.web_lane   # never both
    web_st = asked.side if asked.confirmed else BLINKER_NONE
    if web_st:
      atc_st, atc_enabled = web_st, True   # confirmed: to the FSM like an automatic request

    desire_enabled = driver_enabled or atc_enabled
    blinker_state = driver_st if driver_enabled else atc_st

    # after a BSM turn-back nothing that way (the same lamp, a lever press, ATC, a turn) starts until the request is gone
    requested = {driver_st, stalk_press, atc_st, self._atc_side(carrotMan.atcType), asked.side}
    if self.carrot_lane_change_count > 0:
      requested.add(self.carrot_blinker_state)
    blocked = self._bsm_abort_blocked(requested)
    if blocked and asked.side in blocked:
      self._drop_asked(asked, "blind-spot turn-back")
      if web_st:
        atc_st, atc_enabled, web_st = BLINKER_NONE, False, BLINKER_NONE
        desire_enabled = driver_enabled
        blinker_state = driver_st if driver_enabled else BLINKER_NONE
    if blocked:
      if stalk_press in blocked:
        stalk_press = BLINKER_NONE
      if desire_enabled and blinker_state in blocked:
        desire_enabled = driver_enabled = driver_changed = atc_enabled = False
        blinker_state = BLINKER_NONE

    # Traverse's BCM blinker is the only driver signal eligible for this
    # check. Keep remote, ATC and queued requests separate from it.
    nudge = 0
    if self.pass_nudge is not None:
      conflict = bool(stalk_press or atc_st or self._atc_side(carrotMan.atcType) or lever or blocked or
                      self.queued_lane_change or self.carrot_lane_change_count or asked.active)
      nudge = self.pass_nudge.update(self, carstate, modeldata, conflict, stock_sample_fresh and lateral_active)
      if self.pass_nudge.inhibit:
        desire_enabled = driver_enabled = driver_changed = atc_enabled = False
        stalk_press = BLINKER_NONE
        blinker_state = BLINKER_NONE
        self.carrot_lane_change_count = 0
        if asked.active:
          self._drop_asked(asked, "pass check")
          web_st = BLINKER_NONE
      if nudge:
        desire_enabled, blinker_state = True, nudge

    # 선택된 side (FSM은 이 side만 참고)
    side = self._get_selected_side(blinker_state) if blinker_state in (BLINKER_LEFT, BLINKER_RIGHT) else None
    atc_lane_change_requested = (
      atc_enabled and
      self.atc_type in ("fork left", "fork right", "atc left", "atc right")
    )
    atc_lane_change_manual_only = (
      atc_enabled and
      not driver_enabled and
      self.atc_type in ("fork left", "atc left")
    )
    atc_lane_change_only = atc_lane_change_requested and not driver_enabled
    # Do not treat a blocked->available retry as permission to cross solid/unknown lines.
    # Geometry-based ATC at the last lane still works when the lane/road edge opens up.
    atc_lane_change_retry_line_blocked = (
      atc_lane_change_only and
      side is not None and
      side.lane_line_info_mod not in (0, 5)
    )

    # auto lane change trigger (기존 로직 유지하되 side 기반)
    auto_lane_change_trigger = False
    web_driving = bool(web_st) and not driver_enabled and blinker_state == web_st
    if desire_enabled and side is not None and not trailer_maneuver_blocked:
      # carrot_lane_change_count>0이면 강제 허용 (웹 버튼도 같음)
      if self.carrot_lane_change_count > 0 or web_driving:
        auto_lane_change_trigger = side.lane_change_available
      else:
        # 기존 조건: edge_available + (trigger or appeared) + not side_object_detected
        auto_lane_change_trigger = (
          self.auto_lane_change_enable and
          (not atc_lane_change_manual_only) and
          side.edge_available and
          (side.lane_available_trigger or side.lane_appeared) and
          (not side.side_object_detected) and
          (side.bsd_hold_counter == 0)
        )
      self.desireLog = (
        f"{side.name}:ALC={self.auto_lane_change_enable}, "
        #f"L={side.lane_available},E={side.edge_available}, "
        #f"T={side.lane_available_trigger},A={side.lane_appeared}, "
        #f"OBJ={side.side_object_detected},BSD={side.bsd_hold_counter>0}"
      )
    else:
      self.auto_lane_change_enable = False
      self.next_lane_change = False

    # ───────────────────────── FSM ─────────────────────────
    if cancel_auto_overtake or not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or trailer_maneuver_blocked:
      if cancel_auto_overtake:
        self.blinker_ignore = True
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    elif self.desire_disable_count > 0:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    else:
      # classify maneuver type using selected side
      if desire_enabled and side is not None:
        new_type = classify_maneuver_type(
          blinker_state=blinker_state,
          carstate=carstate,
          side=side,
          turn_desire_state=self.turn_desire_state,
          atc_type=self.atc_type,
          old_type=self.maneuver_type,
        )
      else:
        new_type = "none"

      # BlinkerLatchedTurn: the driver's lever replaces the speed/lane-line guess (see lever_maneuver).
      lever_type, lever_undecided = (None, False)
      if driver_enabled and side is not None:
        lever_type, lever_undecided = lever_maneuver(lever, v_ego, self.blinkerLatchedTurn, forced_turn)
      if lever_type is not None:
        new_type = lever_type
      lever_decided_turn = lever_type == "turn"
      if web_driving and new_type == "turn":
        new_type = "lane_change"   # the web button and the route ask for a lane change, never an intersection turn

      if trailer_maneuver_blocked and new_type in ("lane_change", "turn"):
        new_type = "none"
      if nudge and new_type != "lane_change":
        # A pass proposal can never be reclassified as an intersection turn.
        desire_enabled = False
        new_type = "none"

      # switching rules
      if self.maneuver_type == "lane_change" and new_type == "turn" and self.lane_change_state not in (
        LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting
      ):
        self.maneuver_type = "turn"
        self.lane_change_state = LaneChangeState.off
      elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self.maneuver_type = new_type

      # ─ TURN mode ─
      if desire_enabled and self.maneuver_type == "turn" and self.enable_turn_desires:
        self.lane_change_state = LaneChangeState.off
        if self.turn_disable_count > 0:
          self.turn_direction = TurnDirection.none
          self.lane_change_direction = LaneChangeDirection.none
        else:
          self.turn_direction = TurnDirection.turnLeft if blinker_state == BLINKER_LEFT else TurnDirection.turnRight
          self.lane_change_direction = self.turn_direction

      # ─ Lane change FSM ─
      else:
        self.turn_direction = TurnDirection.none

        if self.lane_change_state == LaneChangeState.off and not nudge:
          # A lever press while the lamp is still flashing has no lamp edge but is still a fresh request.
          driver_desire_started = driver_enabled and (driver_changed or stalk_press == blinker_state)
          if desire_enabled and (not self.prev_desire_enabled or driver_desire_started) and \
             not below_lane_change_speed and side is not None:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_ll_prob = 1.0
            is_auto_lc = not driver_enabled and (
              self.auto_overtake_in_progress or self.auto_overtake_return_in_progress or
              self.centerline_return_active
            )
            if is_auto_lc and self.boundary_indicator_supported and self.auto_blinker_mode >= 2:
              # 자동 차선변경·추월 결정 시 조향 시작 약 20m 전부터 방향지시등이 먼저 점등되도록 선행 점멸 시간을 확보한다.
              lead_in_s = min(1.1, max(0.7, 20.0 / max(float(v_ego), 10.0)))
              self.lane_change_delay = max(self.laneChangeDelay, lead_in_s)
            else:
              self.lane_change_delay = self.laneChangeDelay

            # 맨 끝 차선이 아니면, ATC 자동 차선변경 비활성
            # (원본 유지: 차선 존재하거나 geom 가능하면 auto off, 아니면 on)
            self.auto_lane_change_enable = self._is_last_lane(side)
            self.next_lane_change = False

        elif self.lane_change_state == LaneChangeState.preLaneChange or nudge:
          if side is None:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
          else:
            self.lane_change_direction = LaneChangeDirection.left if blinker_state == BLINKER_LEFT else LaneChangeDirection.right
            # An explicit lever press asks for this change: no steering-torque confirmation needed.
            if self.next_lane_change and driver_enabled and stalk_press == blinker_state:
              self.next_lane_change = False

            # torque direction cond
            torque_cond = (carstate.steeringTorque > 0) if blinker_state == BLINKER_LEFT else (carstate.steeringTorque < 0)
            torque_applied = carstate.steeringPressed and torque_cond

            # BSD config
            ignore_bsd = (self.laneChangeBsd < 0)
            block_lanechange_bsd = (self.laneChangeBsd == 1)
            bsd_active = (side.bsd_hold_counter > 0) and (not ignore_bsd)
            side_clear_without_line = (side.lane_available or side.edge_available) and \
                                      (not side.side_object_detected) and (not bsd_active)
            atc_driver_confirm = atc_lane_change_requested and driver_enabled
            atc_geometry_release = atc_lane_change_only and auto_lane_change_trigger
            atc_line_release = (atc_driver_confirm or atc_geometry_release) and side_clear_without_line

            # Arm automatic ATC only after this side has actually become the last lane.
            # Keep it latched so a newly appearing lane can start the maneuver later.
            if atc_lane_change_only and self._is_last_lane(side):
              self.auto_lane_change_enable = True

            if not desire_enabled or below_lane_change_speed:
              self.lane_change_state = LaneChangeState.off
              self.lane_change_direction = LaneChangeDirection.none
            else:
              # 차선변경 시작 조건:
              # - side.lane_change_available는 BSD+object 포함(요구사항)
              # - 하지만 BSD 중에도 torque override 허용해야 하므로, BSD 분기를 별도로 둠(원본 동작 유지)
              # LaneLineCheck=2: 실선에서도 토크 override 허용
              solid_line_blocked = (self.laneLineCheck >= 2) and (not side.lane_change_available_geom) and \
                                   (side.lane_available or side.edge_available)
              block_released = side.lane_change_available_released
              # A BSD/radar release must not start pure ATC unless ATC was armed at a last lane.
              # Driver blinkers retain the existing retry behavior.
              block_released_auto = block_released and (driver_enabled or self.auto_lane_change_enable) and \
                                    not atc_lane_change_retry_line_blocked
              fast_skip_delay = self.auto_overtake_fast_triggered and not (
                self.boundary_indicator_supported and self.auto_blinker_mode >= 2
              )
              start_gate = (side.lane_change_available_geom and (self.lane_change_delay == 0 or fast_skip_delay)) or \
                           side.lane_line_info_edge_detect or solid_line_blocked or block_released_auto or atc_line_release
              if stock_codes is not None and not (self.centerline_return_active and blinker_state == BLINKER_RIGHT):
                stock_line = stock_codes[0 if blinker_state == BLINKER_LEFT else 1]
                # Neither ATC nor an availability transition can bypass the
                # stock marking gate or the configured delay. Mode 2 retains
                # the intentional driver torque override on a known solid.
                if stock_line != 0:
                  atc_line_release = False
                  start_gate = (stock_line == 1 and solid_line_blocked and driver_enabled and
                                torque_applied and side_clear_without_line)
                start_gate = start_gate and (self.lane_change_delay == 0 or fast_skip_delay)
              if self.centerline_return_active and not driver_enabled:
                cl_still_clear = (not self.right.side_object_detected) and (self.right.bsd_hold_counter == 0) and \
                                 (not carstate.rightBlindspot) and (getattr(self.right, "lane_width", 0.0) >= 2.2) and \
                                 bool(self.right.lane_available)
                if not cl_still_clear:
                  start_gate = False
                  self.centerline_return_active = False
                  self.carrot_lane_change_count = 0
                  self.lane_change_state = LaneChangeState.off
                  self.lane_change_direction = LaneChangeDirection.none
              if web_driving and not (asked.ready and (self.highway_line_ok if asked is self.highway_lane else
                                                       self._web_line_ok(carstate, stock_sample_fresh, blinker_state))):
                start_gate = False   # never over a line not known to be dashed, never without its lamp seen answered
              if web_driving and asked is self.highway_lane and route != blinker_state:
                start_gate = False   # the route has just stopped asking for it (the lane there is one for buses, say)
              if self.auto_overtake_return_in_progress and not driver_enabled:
                if self._auto_overtake_return_gate(carstate, modeldata, radarState, check_rear_approach=True) != ReturnGate.CLEAR:
                  start_gate = False
                  self.carrot_lane_change_count = 0
                  self.lane_change_state = LaneChangeState.off
                  self.lane_change_direction = LaneChangeDirection.none
              if self.auto_overtake_in_progress and not driver_enabled:
                bus_blocked_now, gyeongbu_off_now = self._bus_lane_overtake_status(carstate, carrotMan, update_hold=False)
                if (
                  route_blocks_overtake or bus_blocked_now or self.auto_overtake_near_junction or
                  not self._overtake_lane_confirmed(carstate, allow_blue_dashed=gyeongbu_off_now) or
                  not self._auto_overtake_left_safe(carstate, modeldata, radarState)
                ):
                  start_gate = False
                  self.carrot_lane_change_count = 0
                  self.lane_change_state = LaneChangeState.off
                  self.lane_change_direction = LaneChangeDirection.none
                  self.auto_overtake_in_progress = False
                  self.auto_overtake_fast_triggered = False
                  self.auto_overtake_left_clear_timer = 0.0
                  self.auto_overtake_cooldown = 0.0
              if start_gate and not lever_undecided:
                if nudge:
                  # No torque override of a solid marking, radar obstacle or BSD.
                  if (new_type == "lane_change" and not solid_line_blocked and not bsd_active and
                      not side.side_object_detected and side.lane_change_available and self.lane_change_delay == 0):
                    self.lane_change_ll_prob = 1.0
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif solid_line_blocked:
                  if atc_line_release or (torque_applied and not (bsd_active and block_lanechange_bsd)):
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif bsd_active:
                  if torque_applied and (not block_lanechange_bsd):
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif self.laneChangeNeedTorque > 0 or self.next_lane_change:
                  if torque_applied:
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif driver_enabled:
                  # driver blinker면 바로 시작(원본 유지)
                  # 단, object/bzd 막힘은 side.lane_change_available에서 걸림
                  if side.lane_change_available or atc_line_release:
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                else:
                  if torque_applied or ((not atc_lane_change_manual_only) and (
                    auto_lane_change_trigger or side.lane_line_info_edge_detect or block_released_auto
                  )):
                    # 여기서는 시작 직전 안전성 체크
                    if side.lane_change_available or atc_line_release:
                      self.lane_change_state = LaneChangeState.laneChangeStarting
                if self.lane_change_state == LaneChangeState.laneChangeStarting:
                  if self.auto_overtake_in_progress or self.auto_overtake_return_in_progress or self.centerline_return_active:
                    self.carrot_lane_change_count = 0
                  if self.auto_overtake_in_progress:
                    self.overtake_start_lane = self._navi_lane_position(carstate)
                    self.auto_overtake_fast_track_id = -1

        elif self.lane_change_state == LaneChangeState.laneChangeStarting:
          # A press before the car centre crossed the line re-lights this change's lamp and is ignored (never a second
          # lane at once); one after it asks for the next change. The model keeps the lane-change probability up
          # ~1.5 s past the crossing, so waiting for laneChangeFinishing missed them (2026-10-05 drive: 4/4 next-lane
          # presses came 0.1-1.1 s after the crossing, all still in laneChangeStarting).
          since_crossing = self.crossing.update(modeldata, self.lane_change_direction == LaneChangeDirection.left)
          posts = self._posts_abort(modeldata, since_crossing)
          if self._bsm_abort(carstate, modeldata, since_crossing) or posts:
            # The change carries on in this update; modeld clears the model's desire history and only then ends it
            # (bsm_abort_commit), so a failed clear leaves model and state agreeing (bsm_abort_clear_failed).
            self.bsm_aborted, self.bsm_abort_posts, self.posts_ahead = True, posts, False
            self.bsm_abort_pending_dir = self.lane_change_direction
          if stalk_press != BLINKER_NONE and since_crossing >= 0.0:
            self.queued_lane_change = stalk_press
          self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
          if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
            self.lane_change_state = LaneChangeState.laneChangeFinishing
            self.finishing_timer = 0.0

        elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
          self.finishing_timer += DT_MDL
          crossed = self.crossing.since >= 0.0  # the crossing was seen during laneChangeStarting
          if stalk_press != BLINKER_NONE and (crossed or self.finishing_timer >= STALK_QUEUE_GUARD_S):
            self.queued_lane_change = stalk_press
          self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)
          if self.lane_change_ll_prob > 0.99:
            finished_dir = self.lane_change_direction
            if finished_dir == LaneChangeDirection.left:
              self.lane_estimator.notify_lane_change_completed("left")
            elif finished_dir == LaneChangeDirection.right:
              self.lane_estimator.notify_lane_change_completed("right")
            if finished_dir == LaneChangeDirection.left and self.auto_overtake_in_progress:
              start_lane, start_count = self.overtake_start_lane
              lane, count = self._navi_lane_position(carstate)
              moved_left = count == start_count and lane > 0 and lane == start_lane - 1
              overtake_completed = (crossed or moved_left) and not carstate.steeringPressed
            self.lane_change_direction = LaneChangeDirection.none
            if desire_enabled:
              self.lane_change_state = LaneChangeState.preLaneChange
              # Holding the blinker through the change still needs torque for the next one; a lever press
              # made during finishing (same side as the lamp) is an explicit request and does not.
              self.next_lane_change = not (driver_enabled and self.queued_lane_change == blinker_state)
              self.queued_wait = 0.0
            else:
              self.lane_change_state = LaneChangeState.off

    # timer
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    # commit last per-side
    self.left.commit_last()
    self.right.commit_last()

    self.prev_desire_enabled = desire_enabled

    if nudge:
      self.nudged_change = self.lane_change_state == LaneChangeState.laneChangeStarting
      self.pass_nudge.settle(self.nudged_change)
      if not self.nudged_change:
        self.lane_change_direction = LaneChangeDirection.none
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.nudged_change = False
    # Preserve counter-steer cancellation when there is no stalk held.
    if self.nudged_change:
      blinker_state = BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT

    # The web request is used once its change starts; the FSM leaving preLaneChange any other way (counter-steer,
    # too slow, a turn) ends it. Its change keeps the side for the counter-steer cancel, as a nudged one does.
    if web_st and asked.active:
      if (self.lane_change_state == LaneChangeState.laneChangeStarting and
          prev_lane_change_state == LaneChangeState.preLaneChange and self.turn_direction == TurnDirection.none):
        self.web_change, self.highway_change = True, asked is self.highway_lane
        self.right_ahead_change = self.highway_change and self.right_ahead_asked
        asked.drop("started")
      elif self.lane_change_state != LaneChangeState.preLaneChange:
        self._drop_asked(asked, "the lane-change logic let it go")
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.web_change = self.highway_change = self.right_ahead_change = False
    if (self.web_change or self.auto_overtake_in_progress or self.auto_overtake_return_in_progress or self.centerline_return_active) and not driver_enabled and \
       self.lane_change_direction in (LaneChangeDirection.left, LaneChangeDirection.right):
      blinker_state = BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT

    # 반대 방향 토크로 cancel (기존 유지)
    steering_pressed_cancel = carstate.steeringPressed and (
      (carstate.steeringTorque < 0 and blinker_state == BLINKER_LEFT) or
      (carstate.steeringTorque > 0 and blinker_state == BLINKER_RIGHT)
    )
    if self.web_change and self.lane_change_direction in (LaneChangeDirection.left, LaneChangeDirection.right):
      # a web change: against its own side, whatever the lever says now (the other way plus torque cancels it too)
      steering_pressed_cancel = steering_pressed_cancel or self._against(
        carstate, BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT)
    if steering_pressed_cancel and (self.auto_overtake_in_progress or self.auto_overtake_return_in_progress):
      self._cancel_auto_overtake()
    if steering_pressed_cancel and self.centerline_return_active:
      self.centerline_return_active = False
    if steering_pressed_cancel and self.right_ahead_change:
      self.right_ahead.refuse(self.highway_lane.clock())
    elif steering_pressed_cancel and self.highway_change:
      self.highway_lane.refuse(BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT,
                               "the driver steers the other way")
    if steering_pressed_cancel:
      self.highway_change = False
    if steering_pressed_cancel and self.lane_change_state != LaneChangeState.off:
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_state = LaneChangeState.off
      self.blinker_ignore = True

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.crossing = LaneCrossing()
      self.bsm_abort_enabled = False
    elif self.lane_change_state == LaneChangeState.laneChangeStarting and \
         prev_lane_change_state != LaneChangeState.laneChangeStarting:
      self._bsm_abort_start(carstate, modeldata)
    # A queued request lives until the next change starts; waiting in preLaneChange (blocked) it gets the same
    # 5 flashes as a one-touch press, and it ends if the lamp side changes or everything goes off.
    if self.lane_change_state == LaneChangeState.preLaneChange and self.queued_lane_change != BLINKER_NONE:
      self.queued_wait += DT_MDL
    if self.lane_change_state == LaneChangeState.off or        (self.lane_change_state == LaneChangeState.laneChangeStarting and
        prev_lane_change_state == LaneChangeState.preLaneChange) or        (self.lane_change_state == LaneChangeState.preLaneChange and
        (self.queued_wait >= LEVER_REQUEST_WAIT_S or self.queued_lane_change != blinker_state)):
      self.queued_lane_change = BLINKER_NONE

    hold = self.lever_wait.update_hold(self.lane_change_state, blinker_state)
    if asked.active:
      hold = asked.side   # flash that side from the press on, as for a one-touch press
    if self.pass_nudge is not None and self.pass_nudge.hold:
      hold = self.pass_nudge.hold
    if self.queued_lane_change != BLINKER_NONE:
      # The lamp of a press made during a change may stop before that change ends (2026-10-05: ~2.5 s after the
      # press), which would drop the request just as it becomes due: keep it lit until the queued change starts.
      hold = self.queued_lane_change
    self.blinker_hold_direction = {BLINKER_LEFT: LaneChangeDirection.left,
                                   BLINKER_RIGHT: LaneChangeDirection.right}.get(hold, LaneChangeDirection.none)
    route = self.highway_lane
    self.auto_change = LaneChangeDirection.none if not route.confirmed else \
      LaneChangeDirection.left if route.side == BLINKER_LEFT else LaneChangeDirection.right
    self.auto_change_waits = route.confirmed and route.waits

    # final desire
    if self.turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.turn_direction]
      self.lane_change_direction = self.turn_direction
    else:
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]
    self.lever_turn = lever_decided_turn and self.turn_direction != TurnDirection.none

    # keep pulse
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none

    # the turn-back notice ends with anything new: a lane change (waiting too) or a turn
    if self.lane_change_state != LaneChangeState.off or self.desire != log.Desire.none:
      self.bsm_abort_alert_frames = 0
    self.bsm_abort_alert_frames = max(0, self.bsm_abort_alert_frames - 1)
    self.bsm_abort_alert = self.bsm_abort_alert_side if self.bsm_abort_alert_frames > 0 else LaneChangeDirection.none

    lc_active_states = (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    lc_signal_states = (LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    if self.lane_change_state not in lc_signal_states:
      self.auto_overtake_direction = LaneChangeDirection.none
    elif not (driver_enabled or physical_stalk_press or remote or self.web_change):
      if self.auto_overtake_in_progress:
        self.auto_overtake_direction = LaneChangeDirection.left
      elif self.auto_overtake_return_in_progress or self.centerline_return_active:
        self.auto_overtake_direction = LaneChangeDirection.right
    else:
      self.auto_overtake_direction = LaneChangeDirection.none

    if self.auto_overtake_in_progress and self.lane_change_state not in lc_active_states:
      if prev_lane_change_state in lc_active_states:
        self.auto_overtake_in_progress = False
        self.auto_overtake_fast_triggered = False
        self.auto_overtake_return_pending = overtake_completed and self.autoOvertakeReturnEnabled
        self.overtake_start_lane = (0, 0)
        self.auto_overtake_return_wait_timer = 0.0
        self.auto_overtake_return_clear_timer = 0.0
        self.auto_overtake_cooldown = float(self.autoOvertakeCooldown)
      elif self.lane_change_state == LaneChangeState.off and (
        prev_lane_change_state == LaneChangeState.preLaneChange or self.carrot_lane_change_count <= 0
      ):
        self.auto_overtake_in_progress = False
        self.auto_overtake_fast_triggered = False

    if self.auto_overtake_return_in_progress and self.lane_change_state not in lc_active_states:
      if prev_lane_change_state in lc_active_states:
        self.auto_overtake_return_in_progress = False
        self.auto_overtake_cooldown = float(self.autoOvertakeCooldown)
      elif self.lane_change_state == LaneChangeState.off and (
        prev_lane_change_state == LaneChangeState.preLaneChange or self.carrot_lane_change_count <= 0
      ):
        self.auto_overtake_return_in_progress = False
        self.auto_overtake_return_pending = True
        self.auto_overtake_return_clear_timer = 0.0

    if self.centerline_return_active and self.lane_change_state not in lc_active_states and prev_lane_change_state in lc_active_states:
      self.centerline_return_active = False

    return self.desire

  def update_external_indicators(self, carstate, modeldata, lateral_active, carrotMan, carrot_fresh,
                                 indicator_valid=False, indicator_curvature=0.0, indicator_yaw_rate=None, long_active=True):
    import time as _time
    now = _time.monotonic()
    if self.boundary_indicator_supported:
      lamp_busy = getattr(carstate, 'cruiseCancelState', False) or self.lane_change_state in (
        LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
      self.boundary_indicator.update(now, carstate, modeldata,
        enabled=self.boundary_indicator_enabled, valid=indicator_valid, busy=lamp_busy)
      if self.model_indicator.active and self.model_indicator.active.source == 'manual' and not self.boundary_indicator_enabled:
        self.model_indicator.active = None
      self.model_indicator.update(now, carstate, modeldata,
        valid=indicator_valid, lateral_active=lateral_active,
        desire_enabled=self.model_desire_indicator_enabled, path_enabled=self.model_path_indicator_enabled,
        busy=lamp_busy, isolation=self.boundary_indicator,
        manual_edge=self.boundary_indicator.request_direction, command_curvature=indicator_curvature,
        feedback=read_json(HOLD_PATH, {}) if self.model_indicator.active else None,
        manual_turn_enabled=self.manual_turn_indicator_enabled, yaw_rate=indicator_yaw_rate,
        manual_minimum=self.manual_indicator_minimum)
    else:
      self.auto_turn_signal = LaneChangeDirection.none
      self.auto_turn_signal_lane_change = False
      return

    nav_allowed = navigation_allowed(carrotMan, carstate, indicator_valid and long_active)
    turning = self.turn_direction != TurnDirection.none
    lc_active = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    lc_signaling = lc_active or self.lane_change_state == LaneChangeState.preLaneChange
    atc_auto_lc_committed = self.auto_lane_change_enable and self.atc_type in ("fork right", "atc right")
    atc_lc_signaling = lc_signaling if atc_auto_lc_committed else lc_active
    target_dir = self.lane_change_direction
    if target_dir == LaneChangeDirection.none and self.lane_change_state == LaneChangeState.preLaneChange:
      if self.auto_overtake_direction != LaneChangeDirection.none:
        target_dir = self.auto_overtake_direction
      elif self.atc_active == 1 and atc_auto_lc_committed:
        target_dir = LaneChangeDirection.right
      elif self.highway_lane.active and self.highway_lane.confirmed:
        target_dir = LaneChangeDirection.left if self.highway_lane.side == BLINKER_LEFT else LaneChangeDirection.right

    raw_lamps = (carstate.leftBlinker * 1 + carstate.rightBlinker * 2)
    echo_owned = (self.auto_signal_echo_side != BLINKER_NONE and (raw_lamps & self.auto_signal_echo_side) == raw_lamps)
    driver_owned = self.manual_blinker_override or (
      raw_lamps != 0 and not (self.boundary_indicator.blocked & raw_lamps) and not echo_owned
    )
    if driver_owned:
      # 운전자가 수동 방향지시등을 조작하면 자동 방향지시등 출력을 즉시 해제하고 수동 입력을 최우선한다.
      self.auto_turn_signal = LaneChangeDirection.none
      self.auto_turn_signal_lane_change = False
      self.auto_signal_echo_side = BLINKER_NONE
      self.auto_signal_echo_active = False
    else:
      continuing = lc_signaling if self.auto_turn_signal_lane_change else turning
      overtake_continuing = lc_signaling and self.auto_overtake_direction != LaneChangeDirection.none
      if ((not overtake_continuing and (not carrot_fresh or not nav_allowed)) or
          not continuing or target_dir != self.auto_turn_signal):
        self.auto_turn_signal = LaneChangeDirection.none
      if self.auto_turn_signal == LaneChangeDirection.none and nav_allowed and self.atc_active == 1:
        if turning and self.atc_type in ("turn left", "turn right"):
          self.auto_turn_signal = target_dir
          self.auto_turn_signal_lane_change = False
        elif atc_lc_signaling and target_dir != LaneChangeDirection.none and self.atc_type in ("fork left", "fork right", "atc left", "atc right"):
          self.auto_turn_signal = target_dir
          self.auto_turn_signal_lane_change = True
      elif (self.auto_turn_signal == LaneChangeDirection.none and lc_signaling and
            target_dir != LaneChangeDirection.none and
            ((nav_allowed and (self.highway_change or self.right_ahead_change or
                               (self.highway_lane.active and self.highway_lane.confirmed))) or
             self.auto_overtake_direction != LaneChangeDirection.none)):
        self.auto_turn_signal = target_dir
        self.auto_turn_signal_lane_change = True
    self.signal_echo.update(self.auto_turn_signal, self.auto_turn_signal_lane_change)
    self._update_external_auto_signal_echo_owner()
