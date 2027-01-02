import fcntl
import json
import math
import os
import socket
import struct
import subprocess
import threading
import time
import numpy as np
from datetime import datetime

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper
from openpilot.common.params import Params
from openpilot.common.filter_simple import MyMovingAverage
from openpilot.system.hardware import PC, TICI
from openpilot.system.timezone_helper import apply_timezone
from openpilot.system.zone_file import LOCALTIME_PATH
from openpilot.common.constants import CV
from openpilot.common.gps import get_gps_location_service
from openpilot.common.tbt_signal import StockTurnResumeGuard
from openpilot.selfdrive.carrot.gps_sources import GPSSources
from openpilot.selfdrive.carrot.speed_calib import camera_target_kph
from openpilot.selfdrive.carrot.pass_conditions import ROAD_MAX_NS
from openpilot.selfdrive.carrot.carrot_navi_control import CarrotNaviControl, parse_carrot_navi_control
from openpilot.selfdrive.carrot.deceleration_source import deceleration_candidates, e2e_speed_camera_cap
from openpilot.selfdrive.navdy.navigation import NavigationReader
from openpilot.selfdrive.navdy.policy import read_navigation_pair
from openpilot.selfdrive.carrot.atc_highway import HighwayAtc
from openpilot.selfdrive.car.stock_lane_markings import stock_lane_codes, stock_lane_sample_fresh
from openpilot.selfdrive.carrot.lane_index import LaneIndexEstimator, fill_lane_estimate
from openpilot.selfdrive.carrot.road_view import road_edges, road_view
from openpilot.selfdrive.navigation.provenance import RoutePublication

NAVI_SOURCE_NETWORK = 0
NAVI_SOURCE_NAVDY = 1
NAVI_SOURCE_BLUETOOTH = 2   # the setting only: the phone apps over Bluetooth, read through the Navdy bridge as Navdy

nav_type_mapping = {
  12: ("turn", "left", 1),
  16: ("turn", "sharp left", 1),
  1000: ("turn", "slight left", 1),
  1001: ("turn", "slight right", 2),
  1002: ("fork", "slight left", 3),
  1003: ("fork", "slight right", 4),
  1006: ("off ramp", "left", 3),
  1007: ("off ramp", "right", 4),
  13: ("turn", "right", 2),
  19: ("turn", "sharp right", 2),
  102: ("off ramp", "slight left", 3),
  105: ("off ramp", "slight left", 3),
  112: ("off ramp", "slight left", 3),
  115: ("off ramp", "slight left", 3),
  101: ("off ramp", "slight right", 4),
  104: ("off ramp", "slight right", 4),
  111: ("off ramp", "slight right", 4),
  114: ("off ramp", "slight right", 4),
  7: ("fork", "left", 3),
  44: ("fork", "left", 3),
  17: ("fork", "left", 3),
  75: ("fork", "left", 3),
  76: ("fork", "left", 3),
  118: ("fork", "left", 3),
  6: ("fork", "right", 4),
  43: ("fork", "right", 4),
  73: ("fork", "right", 4),
  74: ("fork", "right", 4),
  123: ("fork", "right", 4),
  124: ("fork", "right", 4),
  117: ("fork", "right", 4),
  131: ("rotary", "slight right", 5),
  132: ("rotary", "slight right", 5),
  140: ("rotary", "slight left", 5),
  141: ("rotary", "slight left", 5),
  133: ("rotary", "right", 5),
  134: ("rotary", "sharp right", 5),
  135: ("rotary", "sharp right", 5),
  136: ("rotary", "sharp left", 5),
  137: ("rotary", "sharp left", 5),
  138: ("rotary", "sharp left", 5),
  139: ("rotary", "left", 5),
  142: ("rotary", "straight", 5),
  14: ("turn", "uturn", 5),
  201: ("arrive", "straight", 5),
  51: ("notification", "straight", None),
  52: ("notification", "straight", None),
  53: ("notification", "straight", None),
  54: ("notification", "straight", None),
  55: ("notification", "straight", None),
  153: ("", "", 6),  #TG
  154: ("", "", 6),  #TG
  249: ("", "", 6)   #TG
}

import collections

COUNTDOWN_NEW_TARGET_MIN_JUMP_M = 20.0
TBT_BEAR_RIGHT = 18
SCHOOL_ZONE_GAS_OVERRIDE_TIMEOUT_S = 3.0
# Intersection-turn speed cap (_turn_desire_speed). GM lateral drops out below 10-12 km/h (minSteerSpeed), so a turn
# cap (this one and ATC's) never asks for less than 15 km/h whatever AutoTurnControlSpeedTurn says (user, 2026-12-17).
TURN_CAP_MIN_KPH = 15.0
TURN_CAP_ENTRY_MAX_KPH = 40.0  # a turn starts the cap only below this; blinker turns start below 30-40 km/h
TURN_CAP_HOLD_PROB = 0.5       # model desireState for the turn that keeps the cap after the desire input ends
TURN_CAP_HOLD_MAX_S = 10.0     # longest hold after that input ends (12/17 Bolt EUV: 3.1 s)

# Section hold (Navdy and the phone navigation JSON). Phone navigation stops reporting
# a section (and the road limit) when it loses GPS, e.g. in a long tunnel with section
# enforcement, while turn guidance continues by dead reckoning. The physical section has
# not ended, so its last limit is kept for the remaining distance measured by ego motion.
SECTION_HOLD_MIN_DISTANCE_M = 50.0      # a section that had (nearly) ended is not held
SECTION_HOLD_RELEASE_S = 3.0            # location-backed absence needed before releasing
SECTION_HOLD_TIME_FACTOR = 1.5          # time bound (odometry-failure guard only):
SECTION_HOLD_TIME_MARGIN_S = 60.0       #   remaining / 30 km/h x 1.5 + 60 s
SECTION_HOLD_MIN_SPEED_KPH = 30.0
# Satellite fixes that prove the phone navigation can locate itself again. TMAP's matched
# position (external_navi) and the Hyundai head-unit position (vehicle, 0x374) can keep moving
# by dead reckoning inside a tunnel, so they cannot release a network section hold.
SECTION_HOLD_GNSS_SOURCES = ('phone', 'device')
SECTION_HOLD_GNSS_FRESH_S = 3.0
SDI_SPEED_TYPES = (0, 1, 2, 3, 4, 7, 8, 75, 76)  # SDI types whose speed limit _update_sdi uses
# Point cameras held after the pass (AutoNaviCameraPassHoldTime), section start/end (2/3) included; not inside a
# section (4, its own hold), bumps (22) or police/Waze reports (100/101).
CAMERA_PASS_HOLD_TYPES = (0, 1, 2, 3, 7, 8, 75, 76)
CAMERA_PASS_ARM_M = 50.0  # the final approach, as for the rear-camera hold
CAMERA_PASS_MAX_S = 10
INFERRED_FORK_END_M = 80.0
ATC_POST_EXIT_ARM_DIST_M = 50.0
ATC_POST_EXIT_ARM_MAX_AGE_S = 1.5
ATC_POST_EXIT_HOLD_DIST_M = 160.0
ATC_POST_EXIT_HOLD_SEC = 7.5
ATC_POST_EXIT_SPEED_MARGIN_KPH = 10.0
VEHICLE_BUMP_DROPOUT_HOLD_MAX_DIST = 80.0
VEHICLE_BUMP_DROPOUT_HOLD_SEC = 1.8
VEHICLE_BUMP_DROPOUT_MAX_STEER_DEG = 45.0


class CarrotServ:
  def __init__(self):
    self.params = Params()
    self.params_memory = Params("/dev/shm/params")
    # Latch at process startup; changing guidance sources while driving can
    # otherwise mix route, camera and traffic-light data from different inputs.
    # With the connection mode, read together: (1, 3) is the old phone direct setting, i.e. Bluetooth. A damaged
    # value is network (input) or None (mode), never a crash (navdy/policy.py).
    configured, self.configured_navi_mode = read_navigation_pair(self.params)
    # Bluetooth (2) comes through the same bridge and messages as the Navdy HUD (the bridge links the phone in its
    # place), so it takes Navdy guidance here.
    self.configured_navi_source = configured   # carrot_man main() tells the Navdy bridge (navdy/policy.py)
    self.navi_source = NAVI_SOURCE_NAVDY if configured == NAVI_SOURCE_BLUETOOTH else configured
    self.navdy_navigation = NavigationReader()
    self.lane_estimator = LaneIndexEstimator()  # current-lane estimate, for logs and AutoTurnControl 4
    self.lane_estimate = None
    self.highway_atc = HighwayAtc()
    self.bear_right = 0, 0., 0.   # nTBTDist as sent last, what is left of it, and when that was
    self.highway_atc_failed = False
    self.model_routes = RoutePublication()
    self.model_guidance_current = self.model_guidance_next = None

    self.nRoadLimitSpeed = 30
    self.nRoadLimitSpeed_last = 30
    self.nRoadLimitSpeed_counter = 0
    self.legacy_road_limit_received_at = 0.0
    self.legacy_road_limit_kph = 0.0

    self.active_carrot = 0     ## 1: CarrotMan Active, 2: sdi active , 3: speed decel active, 4: section active, 5: bump active, 6: speed limit active
    self.active_count = 0
    self.active_sdi_count = 0
    self.active_sdi_count_max = 200 # 20 sec

    self.active_kisa_count = 0
    self.external_navigation_active = False

    self.nSdiType = -1
    self.nSdiSpeedLimit = 0
    self.nSdiSection = 0
    self.nSdiDist = 0
    self.nSdiBlockType = -1
    self.nSdiBlockSpeed = 0
    self.nSdiBlockDist = 0

    self.nTBTDist = 0
    self.nTBTTurnType = -1
    self.szTBTMainText = ""
    self.szNearDirName = ""
    self.szFarDirName = ""
    self.nTBTNextRoadWidth = 0

    self.nTBTDistNext = 0
    self.nTBTTurnTypeNext = -1
    self.szTBTMainTextNext = ""

    self.nGoPosDist = 0
    self.nGoPosTime = 0
    self.route_traffic_total = 0
    self.route_traffic_segments = ()
    self.route_road_name = self.route_destination_name = ""
    self.szPosRoadName = ""
    self.nSdiPlusType = -1
    self.nSdiPlusSpeedLimit = 0
    self.nSdiPlusDist = 0
    self.nSdiPlusBlockType = -1
    self.nSdiPlusBlockSpeed = 0
    self.nSdiPlusBlockDist = 0

    self.goalPosX = 0.0
    self.goalPosY = 0.0
    self.szGoalName = ""
    self.vpPosPointLatNavi = 0.0
    self.vpPosPointLonNavi = 0.0
    self.vpPosPointLat = 0.0
    self.vpPosPointLon = 0.0
    self.roadcate = 8

    self.nPosSpeed = 0.0
    self.nPosAngle = 0.0
    self.nPosAnglePhone = 0.0

    self.diff_angle_count = 0
    self.last_calculate_gps_time = 0
    self.position_mono_time = 0
    self.last_update_gps_time = 0
    self.last_update_gps_time_phone = 0
    self.last_update_gps_time_navi = 0
    self.bearing_offset = 0.0
    self.bearing_measured = 0.0
    self.bearing = 0.0
    self.gps_valid = False

    self.phone_gps_accuracy = 0.0
    self.gps_accuracy_device = 0.0
    self.phone_latitude = 0.0
    self.phone_longitude = 0.0
    self.phone_gps_frame = 0

    self.totalDistance = 0
    self.xSpdLimit = 0
    self.xSpdDist = 0
    self.xSpdType = -1
    self.rear_camera_events = []
    self.camera_pass_events = []
    self.camera_hold_clock = time.monotonic

    self.xTurnInfo = -1
    self.xDistToTurn = 0
    self.xTurnInfoNext = -1
    self.xDistToTurnNext = 0

    self.navType, self.navModifier = "invalid", ""
    self.navTypeNext, self.navModifierNext = "invalid", ""

    self.carrotIndex = 0
    self.carrotCmdIndex = 0
    self.carrotCmd = ""
    self.carrotArg = ""
    self.carrotCmdIndex_last = 0

    self.traffic_light_q = collections.deque(maxlen=int(2.0/0.1))  # 2 secnods
    self.traffic_light_count = -1
    self.traffic_state = 0

    self.left_spd_sec = 100
    self.left_tbt_sec = 100
    self.speed_countdown_distance_last = 0.0
    self.turn_countdown_distance_last = 0.0
    self.left_sec = 100
    self.max_left_sec = 100
    self.carrot_left_sec = 100
    self.sdi_inform = False


    self.atc_paused = False
    self.atc_activate_count = 0
    # intersection-turn speed cap (_turn_desire_direction): side, when its desire was last seen, accelerator floor
    self.turn_cap_direction = 0
    self.turn_cap_desire_seen = 0.0
    self.turn_cap_gas_floor = 0.0
    self.gas_override_speed = 0
    self.gas_pressed_state = False
    self.speed_event_gas_pressed = False
    self.gas_floor_vision = False   # the floor was taken by a new press while the vision curve set the target
    self.source_last = "none"
    self.route_preview_curve = 0
    self.school_zone_gas_override_started_at = None
    self.school_zone_suppressed = False

    self.carrot_navi_session_id = ""
    self.carrot_navi_speed_sequence = -1
    self.carrot_navi_current_sequence = -1
    self.carrot_navi_next_sequence = -1
    self.carrot_navi_vehicle_sequence = -1
    self.carrot_navi_route_sequence = -1
    self.carrot_navi_active = False
    self.carrot_navi_has_control = False
    self.carrot_navi_road_limit_valid = False
    self.carrot_navi_off_route = False
    self.carrot_navi_traffic_active = False
    self.carrot_navi_control = None
    self.navdy_section_limit = 0
    self.navdy_section_distance = 0
    self._navdy_section_hazard = None
    self._navdy_section_last = None
    self.navdy_section_hold = None
    self.navdy_section_release_since = None
    self.navdy_section_effective_distance = 0.0
    self._network_section_last = None
    self.network_section_hold = None
    self.network_section_release_since = None
    self.network_position_since = None
    # update() writes one atomic record per legacy packet: (packet sequence, last reported section as
    # (its packet sequence, limit, distance), or None after an explicit end). The control loop only reads it.
    self.network_section_report = None
    self._network_last_section = None  # receiver-side
    self._network_report_counter = 0
    self._network_odometer = 0.0  # control-side distance, for distances counted from a section packet
    self._network_section_seq = 0  # the section packet the control loop last took
    self.device_gps_fix_since = None
    self.section_clock = time.monotonic

    self.debugText = ""

    # 默认语言，稍后在 update_params 中从 Params 读取覆盖，
    # 规则：main_ko -> 韩语；main_zh-CHS -> 中文；其他 -> 英文
    self.lang = "en"
    self.vNaviCurveControl = 0
    self.vNaviCurveMppControl = True
    self.vNaviRampCurveControl = True
    self.vNaviCurveSpeedFactor = 1.0
    self.vNaviCurveControlEnd = 3.0
    self.vNaviRouteDrive = False
    self.vNaviAllowWithoutLong = False
    self.last_atc_from_stock = False
    from openpilot.common.tbt_signal import StockTurnResumeGuard as _StockTurnResumeGuard
    self.stock_turn_resume = _StockTurnResumeGuard()
    self.vNaviJunctionAssist = False
    self.gpsSpeedRatio = 0.0
    self.vehicle_navi_tbt_active = False
    self.vehicle_navi_tbt_hold = None
    self.vehicle_navi_tbt_display_type = 0
    self.vehicle_navi_guidance = None
    self.stock_noo_route_id = 0
    self.stock_noo_published_id = 0
    self.stock_noo_next_publish = 0.0
    self.ramp_post_exit_arm = None
    self.ramp_post_exit_hold = None
    self.vehicle_bump_hold_dist = 0.0
    self.vehicle_bump_hold_time = 0.0
    self.vehicle_bump_hold_last_mono = 0.0
    self.vehicle_bump_last_v_cruise = 0.0

    self.update_params()

  def update_params(self):
    self.autoNaviSpeedBumpSpeed = float(self.params.get_int("AutoNaviSpeedBumpSpeed"))
    self.autoNaviSpeedBumpTime = float(self.params.get_int("AutoNaviSpeedBumpTime"))
    self.autoNaviSpeedBumpEndDistance = float(min(5000, max(0, self.params.get_int("AutoNaviSpeedBumpEndDistance")))) * 0.01
    self.autoNaviSpeedCtrlEnd = float(self.params.get_int("AutoNaviSpeedCtrlEnd"))
    self.autoNaviRearCameraHoldDistance = float(min(300, max(0, self.params.get_int("AutoNaviRearCameraHoldDistance"))))
    try:
      camera_pass_hold = self.params.get_int("AutoNaviCameraPassHoldTime")
    except Exception:
      camera_pass_hold = 2  # a params library built before the key existed
    self.autoNaviCameraPassHoldTime = float(min(CAMERA_PASS_MAX_S, max(0, camera_pass_hold)))
    self.autoNaviSpeedCtrlMode = self.params.get_int("AutoNaviSpeedCtrlMode")
    self.vehicleNaviCanControl = min(3, max(0, self.params.get_int("VehicleNaviCanControl")))
    self.vehicleNaviSchoolZoneControl = self.params.get_bool("VehicleNaviSchoolZoneControl")
    self.vehicleSpeedCameraControlMode = min(3, max(0, self.params.get_int("VehicleSpeedCameraControlMode")))
    self.autoNaviSpeedSafetyFactor = float(self.params.get_int("AutoNaviSpeedSafetyFactor")) * 0.01
    try:
      self.gpsSpeedRatio = self.params.get_float("GpsSpeedRatio") if self.params.get_bool("GpsSpeedCalib") else 0.0
    except Exception:
      self.gpsSpeedRatio = 0.0
    self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
    self.autoNaviCountDownMode = self.params.get_int("AutoNaviCountDownMode")
    self.turnSpeedControlMode= self.params.get_int("TurnSpeedControlMode")
    self.mapTurnSpeedFactor= self.params.get_float("MapTurnSpeedFactor") * 0.01

    self.autoTurnControlSpeedTurn = self.params.get_int("AutoTurnControlSpeedTurn")
    self.autoTurnMapChange = self.params.get_int("AutoTurnMapChange")
    self.autoTurnControl = self.params.get_int("AutoTurnControl")
    self.autoTurnControlTurnEnd = self.params.get_int("AutoTurnControlTurnEnd")
    self.useHiPass = self.params.get_bool("UseHiPass")
    #self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
    self.autoCurveSpeedLowerLimit = self.params.get_int("AutoCurveSpeedLowerLimit") or 30
    self.is_metric = self.params.get_bool("IsMetric")
    self.autoRoadSpeedLimitOffset = self.params.get_int("AutoRoadSpeedLimitOffset")
    try:
      self.vNaviCurveControl = min(3, max(0, int(self.params.get_int("VNaviCurveControl"))))
      self.vNaviCurveMppControl = bool(self.params.get_bool("VNaviCurveMppControl"))
      self.vNaviRampCurveControl = bool(self.params.get_bool("VNaviRampCurveControl"))
      raw_vn_factor = int(self.params.get_int("VNaviCurveSpeedFactor"))
      self.vNaviCurveSpeedFactor = min(3.0, max(0.5, (raw_vn_factor if raw_vn_factor > 0 else 100) * 0.01))
      self.vNaviCurveControlEnd = max(0.0, float(self.params.get_int("VNaviCurveCtrlEnd")))
      self.vNaviRouteDrive = bool(self.params.get_bool("VNaviRouteDrive"))
      self.vNaviAllowWithoutLong = bool(self.params.get_bool("VNaviAllowWithoutLong"))
      self.vNaviJunctionAssist = bool(self.params.get_bool("VNaviJunctionAssist"))
    except Exception:
      pass

    # 读取语言设置：优先使用 LanguageSetting，与 UI 保持一致；回退读取可能存在的 "lang"
    try:
      lang_val = self.params.get('LanguageSetting') or self.params.get('lang')
    except Exception:
      lang_val = None
    if isinstance(lang_val, bytes):
      try:
        lang_val = lang_val
      except Exception:
        lang_val = None
    if lang_val == "main_ko":
      self.lang = "ko"
    elif lang_val == "main_zh-CHS":
      self.lang = "zh"
    else:
      self.lang = "en"


  def _update_cmd(self):
    if self.carrotCmdIndex != self.carrotCmdIndex_last:
      self.carrotCmdIndex_last = self.carrotCmdIndex
      command_handlers = {
        "DETECT": self._handle_detect_command,
      }

      handler = command_handlers.get(self.carrotCmd)
      if handler:
        handler(self.carrotArg)

    self.traffic_light_q.append((-1, -1, "none", 0.0))
    self.traffic_light_count -= 1
    if self.traffic_light_count < 0:
      self.traffic_light_count = -1
      self.traffic_state = 0

  def _handle_detect_command(self, xArg):
    elements = [e.strip() for e in xArg.split(',')]
    if len(elements) >= 4:
      try:
        state = elements[0]
        value1 = float(elements[1])
        value2 = float(elements[2])
        value3 = float(elements[3])
        self.traffic_light(value1, value2, state, value3)
        self.traffic_light_count = int(0.5 / 0.1)
      except ValueError:
        pass

  def traffic_light(self, x, y, color, cnf):
    traffic_red = 0
    traffic_green = 0
    traffic_left = 0
    traffic_red_trig = 0
    traffic_green_trig = 0
    traffic_left_trig = 0
    for pdata in self.traffic_light_q:
      px, py, pcolor,pcnf = pdata
      if abs(x - px) < 0.2 and abs(y - py) < 0.2:
        if pcolor in ["Green Light", "Left turn"]:
          if color in ["Red Light", "Yellow Light"]:
            traffic_red_trig += cnf
            traffic_red += cnf
          elif color in ["Green Light", "Left turn"]:
            traffic_green += cnf
        elif pcolor in ["Red Light", "Yellow Light"]:
          if color in ["Green Light"]: #, "Left turn"]:
            traffic_green_trig += cnf
            traffic_green += cnf
          elif color in ["Left turn"]:
            traffic_left_trig += cnf
            traffic_left += cnf
          elif color in ["Red Light", "Yellow Light"]:
            traffic_red += cnf

    #print(self.traffic_light_q)
    if traffic_red_trig > 0:
      self.traffic_state = 1
      #self._add_log("Red light triggered")
      #print("Red light triggered")
    elif traffic_green_trig > 0 and traffic_green > traffic_red:  #주변에 red light의 cnf보다 더 크면 출발... 감지오류로 출발하는경우가 생김.
      self.traffic_state = 2
      #self._add_log("Green light triggered")
      #print("Green light triggered")
    elif traffic_left_trig > 0:
      self.traffic_state = 3
    elif traffic_red > 0:
      self.traffic_state = 1
      #self._add_log("Red light continued")
      #print("Red light continued")
    elif traffic_green > 0:
      self.traffic_state = 2
      #self._add_log("Green light continued")
      #print("Green light continued")
    else:
      self.traffic_state = 0
      #print("TrafficLight none")

    self.traffic_light_q.append((x,y,color,cnf))


  def _camera_target_kph(self, target_kph, CS):
    return camera_target_kph(target_kph, getattr(self, "gpsSpeedRatio", 0.0), float(getattr(CS, "vCluRatio", 0.0) if CS is not None else 0.0))

  def calculate_current_speed(self, left_dist, safe_speed_kph, safe_time, safe_decel_rate):
    safe_speed = safe_speed_kph / 3.6
    safe_dist = safe_speed * safe_time
    decel_dist = left_dist - safe_dist

    if decel_dist <= 0:
      return safe_speed_kph

    # v_i^2 = v_f^2 + 2ad
    temp = safe_speed**2 + 2 * safe_decel_rate * decel_dist  # 공식에서 감속 적용

    if temp < 0:
      speed_mps = safe_speed
    else:
      speed_mps = math.sqrt(temp)
    return max(safe_speed_kph, min(250, speed_mps * 3.6))

  def _external_navigation_connected(self):
    # Connection freshness, not the presence of a camera/bump or active guidance.
    return self.carrot_navi_active or self.active_count > 0 or self.active_kisa_count > 0

  def _road_limit_speed_valid(self):
    if not self.external_navigation_active:
      return False
    if self.carrot_navi_active:
      navi = getattr(self, 'carrot_navi_control', None)
      if not (self.carrot_navi_road_limit_valid and navi is not None
              and navi.speed.road_limit_kph == self.nRoadLimitSpeed):
        return False
      if self.accepts_navigation(NAVI_SOURCE_NAVDY):
        return True  # The Navdy reader already expires the original road component.
      received = navi.speed.received_mono_time_ns
      # Match the v2 JSON stream's 10-second timeout, not its IPC publication age.
      return received > 0 and 0 <= time.monotonic_ns() - received < 10_000_000_000
    if self.accepts_navigation(NAVI_SOURCE_NAVDY):
      return False
    received = getattr(self, 'legacy_road_limit_received_at', 0.0)
    limit = getattr(self, 'legacy_road_limit_kph', 0.0)
    # Other navigation heartbeats must not renew a missing or old road limit.
    return received > 0 and 0 <= time.monotonic() - received <= 4.0 and 0 < limit == self.nRoadLimitSpeed

  def _current_highway_time(self, now_ns):
    if self.carrot_navi_active:
      control = self.carrot_navi_control
      if not self.carrot_navi_has_control or control is None or control.off_route:
        return 0
      stamp = control.highway_mono_time_ns
    elif self.accepts_navigation(NAVI_SOURCE_NETWORK):
      stamp = getattr(self, "legacy_highway_ns", 0)
    else:
      return 0
    return stamp if stamp > 0 and 0 <= now_ns - stamp < ROAD_MAX_NS else 0

  def _update_navigation_source(self):
    external_active = self._external_navigation_connected()
    changed = external_active != self.external_navigation_active
    self.external_navigation_active = external_active
    if changed:
      self.rear_camera_events = []
      self.camera_pass_events = []
      self.speed_countdown_distance_last = self.turn_countdown_distance_last = 0.0
      self.left_spd_sec = self.left_tbt_sec = 100
      self.gas_override_speed = 0
      self.school_zone_gas_override_started_at = None
      self.school_zone_suppressed = False
    return changed

  def _rear_camera_speed(self, CS, delta_dist):
    # TMAP EDC SDI 75/76: rear speed / rear signal-and-speed camera.
    # Arm only on the final approach. Keep the wheel-distance endpoint even
    # when the app removes the SDI at the camera or announces the next item.
    hold_distance = self.autoNaviRearCameraHoldDistance
    if (CS is None or delta_dist < 0 or not self.external_navigation_active or
        self.autoNaviSpeedCtrlMode <= 0 or hold_distance <= 0 or self.carrot_navi_off_route):
      self.rear_camera_events = []
      return 250.0, 0.0

    self.rear_camera_events = [event for event in self.rear_camera_events
                               if event["target"] + hold_distance > self.totalDistance]
    if (self.active_carrot > 1 and self.xSpdType in (75, 76) and
        0 < self.xSpdDist <= 50 and self.xSpdLimit > 0):
      target = self.totalDistance + self.xSpdDist
      matching = next((event for event in self.rear_camera_events if abs(event["target"] - target) <= 40), None)
      if matching is None:
        self.rear_camera_events.append({"target": target, "speed": self.xSpdLimit})
      else:
        # Repeated zero/near-zero reports must not move the hold endpoint.
        matching["speed"] = min(matching["speed"], self.xSpdLimit)

    if not self.rear_camera_events:
      return 250.0, 0.0
    event = min(self.rear_camera_events, key=lambda event: event["speed"])
    return event["speed"], max(0.0, event["target"] + hold_distance - self.totalDistance)

  def _camera_pass_speed(self, CS, delta_dist):
    """External-navigation speed camera: keep its cap until the car has passed the camera point and then for
    AutoNaviCameraPassHoldTime more seconds. Without it the cap ends the moment the counted-down distance reaches 0,
    or earlier when the app drops the camera or moves on to the next item a few metres short of it (Malibu logs:
    2-6 m). Armed only on the final 50 m, so a camera the route turns away from is held at most 50 m more.
    Returns (speed, metres to the camera point, seconds of hold left)."""
    hold_sec = self.autoNaviCameraPassHoldTime
    # The phone navigation that reported the camera must still be sending: Waze alone keeps
    # external_navigation_active up but never reports these cameras.
    camera_source_alive = self.active_count > 0 or self.carrot_navi_active
    if (CS is None or delta_dist < 0 or not self.external_navigation_active or not camera_source_alive or
        self.autoNaviSpeedCtrlMode <= 0 or hold_sec <= 0 or self.carrot_navi_off_route):
      self.camera_pass_events = []
      return 250.0, 0.0, 0.0

    now = self.camera_hold_clock()
    factor = self.autoNaviSpeedSafetyFactor if self.autoNaviSpeedSafetyFactor > 0 else 1.0
    reported = None  # the camera the app reports this frame: its own SDI caps it, the hold only takes over after
    if (self.active_carrot > 1 and self.xSpdType in CAMERA_PASS_HOLD_TYPES and
        self.xSpdDist > 0 and self.xSpdLimit > 0):
      target = self.totalDistance + self.xSpdDist
      raw_limit = self.xSpdLimit / factor  # the camera's own limit, so a changed safety factor is the same camera
      # The same camera: the same kind and limit at about the same point. Another camera close behind it is its
      # own event, so the first keeps its hold while the app already reports the next.
      matching = next((event for event in self.camera_pass_events
                       if event["type"] == self.xSpdType and abs(event["raw"] - raw_limit) < 0.5
                       and abs(event["target"] - target) <= 40), None)
      if self.xSpdDist > CAMERA_PASS_ARM_M:
        # Reported beyond the final approach again (a distance correction): its own SDI governs while it is
        # reported. The remembered point stays, so a drop out there still holds that point (at most 50 m on).
        reported = matching
      elif matching is None:
        reported = {"target": target, "type": self.xSpdType, "raw": raw_limit, "passed_at": None}
        self.camera_pass_events.append(reported)
      else:
        reported = matching
        # The farthest report wins: the app still placing the camera ahead means it has not been passed.
        matching["target"] = max(matching["target"], target)
        if matching["target"] > self.totalDistance:
          matching["passed_at"] = None

    kept = []
    for event in self.camera_pass_events:
      if event["passed_at"] is None and self.totalDistance >= event["target"]:
        event["passed_at"] = now
      if event["passed_at"] is None or now - event["passed_at"] < hold_sec:
        kept.append(event)
    self.camera_pass_events = kept
    holding = [event for event in kept if event is not reported]
    if not holding:
      return 250.0, 0.0, 0.0
    event = min(holding, key=lambda event: event["raw"])
    remaining_m = max(0.0, event["target"] - self.totalDistance)
    remaining_s = hold_sec if event["passed_at"] is None else max(0.0, hold_sec - (now - event["passed_at"]))
    return event["raw"] * factor, remaining_m, remaining_s

  def _vehicle_speed_camera_enabled(self, CS):
    return (not self.external_navigation_active and
            self.vehicleSpeedCameraControlMode > 0 and CS.speedLimit > 0 and CS.speedLimitDistance > 0 and
            not (CS.schoolZoneActive and self.school_zone_suppressed) and
            not (self.vehicleSpeedCameraControlMode == 3 and CS.gasPressed))

  def _speed_bump_control_active(self, distance):
    return distance > self.autoNaviSpeedBumpEndDistance

  def _vehicle_speed_bump_enabled(self, CS):
    return (not self.external_navigation_active and self.vehicleNaviCanControl and self.autoNaviSpeedCtrlMode >= 2 and
            self._speed_bump_control_active(CS.speedBumpDistance))

  def _clear_vehicle_bump_hold(self):
    self.vehicle_bump_hold_dist = 0.0
    self.vehicle_bump_hold_time = 0.0
    self.vehicle_bump_hold_last_mono = 0.0

  def _effective_vehicle_bump_distance(self, CS, delta_dist, now):
    if CS is None or self.external_navigation_active or not self.vehicleNaviCanControl or self.autoNaviSpeedCtrlMode < 2:
      self._clear_vehicle_bump_hold()
      return 0.0

    raw_dist = float(getattr(CS, "speedBumpDistance", 0.0))
    v_ego = float(getattr(CS, "vEgo", 0.0))
    v_cruise = float(getattr(CS, "vCruise", 0.0))
    gas_pressed = bool(getattr(CS, "gasPressed", False))
    brake_pressed = bool(getattr(CS, "brakePressed", False))
    steer_deg = abs(float(getattr(CS, "steeringAngleDeg", 0.0)))
    last_v_cruise = float(getattr(self, "vehicle_bump_last_v_cruise", 0.0))
    cruise_increased = last_v_cruise > 0.0 and v_cruise > last_v_cruise + 0.5
    self.vehicle_bump_last_v_cruise = v_cruise

    if self._speed_bump_control_active(raw_dist):
      if raw_dist <= VEHICLE_BUMP_DROPOUT_HOLD_MAX_DIST and not gas_pressed and not brake_pressed and v_ego > 2.0:
        self.vehicle_bump_hold_dist = raw_dist
        self.vehicle_bump_hold_time = VEHICLE_BUMP_DROPOUT_HOLD_SEC
        self.vehicle_bump_hold_last_mono = now
      else:
        self._clear_vehicle_bump_hold()
      return raw_dist

    if raw_dist > 0.0:
      self._clear_vehicle_bump_hold()
      return raw_dist

    hold_time = float(getattr(self, "vehicle_bump_hold_time", 0.0))
    hold_dist = float(getattr(self, "vehicle_bump_hold_dist", 0.0))
    hold_last_mono = float(getattr(self, "vehicle_bump_hold_last_mono", 0.0))
    if (hold_time > 0.0 and self._speed_bump_control_active(hold_dist) and
        not gas_pressed and not brake_pressed and not cruise_increased and
        v_ego > 2.0 and steer_deg < VEHICLE_BUMP_DROPOUT_MAX_STEER_DEG):
      dt = min(0.2, max(0.0, now - hold_last_mono)) if hold_last_mono > 0.0 else 0.05
      self.vehicle_bump_hold_last_mono = now
      self.vehicle_bump_hold_time = hold_time - dt
      self.vehicle_bump_hold_dist = hold_dist - max(0.0, float(delta_dist))
      if self.vehicle_bump_hold_time > 0.0 and self._speed_bump_control_active(self.vehicle_bump_hold_dist):
        return self.vehicle_bump_hold_dist

    self._clear_vehicle_bump_hold()
    return 0.0

  def _update_ramp_post_exit_hold(self, CS, v_ego_kph, delta_dist, road_allowed,
                                  ramp_speed, is_ramp, now=None):
    """0x2A3 TBT 미송출 차량(2022 GV80 등)에서 진출로 0m 고어 통과 후 새 경로 커브가 도착할 때까지 램프 속도를 유지한다."""
    now = time.monotonic() if now is None else now
    if (CS is None or self.vNaviCurveControl <= 0 or self.vehicle_navi_tbt_active or
        not getattr(self, "vNaviRampCurveControl", False) or
        not road_allowed or not getattr(CS, "canValid", True)):
      self.ramp_post_exit_arm = None
      self.ramp_post_exit_hold = None
      return 250.0

    gas_pressed = bool(getattr(CS, "gasPressed", False))
    cruise_canceled = bool(getattr(CS, "cruiseCancelState", False))
    j_type = int(getattr(CS, "vehicleNaviJunctionType", 0))
    j_dist = float(getattr(CS, "vehicleNaviJunctionDistance", 0.0))

    if (is_ramp and 0.0 < float(ramp_speed) < 250.0 and
        j_type == 1 and 0.0 <= j_dist <= ATC_POST_EXIT_ARM_DIST_M and
        not gas_pressed and not cruise_canceled):
      lower_limit = float(getattr(self, "autoCurveSpeedLowerLimit", 10.0))
      target_speed = float(ramp_speed)
      hold_speed = max(lower_limit, min(target_speed, max(float(v_ego_kph), target_speed - ATC_POST_EXIT_SPEED_MARGIN_KPH)))
      self.ramp_post_exit_arm = {
        "speed": hold_speed,
        "j_dist": j_dist,
        "mono": now,
      }
      self.ramp_post_exit_hold = None
      return 250.0

    arm = getattr(self, "ramp_post_exit_arm", None)
    if arm is not None:
      arm_fresh = 0.0 <= now - arm["mono"] <= ATC_POST_EXIT_ARM_MAX_AGE_S
      still_before_exit = (
        j_type == 1 and 0.0 < j_dist <= ATC_POST_EXIT_ARM_DIST_M and j_dist <= arm["j_dist"] + 5.0
      )
      if arm_fresh and not gas_pressed and not cruise_canceled and not is_ramp and not still_before_exit:
        self.ramp_post_exit_hold = {
          "speed": arm["speed"],
          "remaining_m": ATC_POST_EXIT_HOLD_DIST_M,
          "expires": now + ATC_POST_EXIT_HOLD_SEC,
        }
      self.ramp_post_exit_arm = None

    hold = getattr(self, "ramp_post_exit_hold", None)
    if hold is None:
      return 250.0

    if gas_pressed or cruise_canceled or is_ramp or now >= hold["expires"]:
      self.ramp_post_exit_hold = None
      return 250.0

    hold["remaining_m"] -= max(0.0, float(delta_dist))
    if hold["remaining_m"] <= 0.0:
      self.ramp_post_exit_hold = None
      return 250.0

    return hold["speed"]

  @staticmethod
  def _vehicle_navi_curve_available(CS):
    if CS is None:
      return False
    road_allowed = bool(getattr(CS, "vehicleNaviCurveRoadAllowed", False))
    reference_speed = float(getattr(CS, "vehicleNaviCurveSpeed", 0.0))
    curvature = float(getattr(CS, "vehicleNaviCurveCurvature", 0.0))
    route_active = bool(getattr(CS, "vehicleNaviCurveRouteActive", False))
    route_state = int(getattr(CS, "vehicleNaviCurveRouteState", 1 if route_active else 3))
    handed_off_ramp = route_state == 2 and bool(getattr(CS, "vehicleNaviCurveIsRamp", False))
    return road_allowed and (route_active or route_state in (0, 1) or handed_off_ramp) and reference_speed > 0.0 and abs(curvature) >= 1e-7

  def _vehicle_navi_curve_enabled(self, CS):
    if self.vNaviCurveControl <= 0 or not self._vehicle_navi_curve_available(CS):
      return False
    is_ramp = bool(getattr(CS, "vehicleNaviCurveIsRamp", False))
    if is_ramp and not self.vNaviRampCurveControl:
      return False
    route_active = bool(getattr(CS, "vehicleNaviCurveRouteActive", False))
    route_state = int(getattr(CS, "vehicleNaviCurveRouteState", 1 if route_active else 3))
    return route_active or (self.vNaviCurveMppControl and (route_state == 0 or (is_ramp and route_state == 2)))

  def _vehicle_navi_curve_speed(self, CS):
    if not self._vehicle_navi_curve_enabled(CS):
      return 250.0
    reference_speed = float(getattr(CS, "vehicleNaviCurveSpeed", 0.0))
    target_speed = max(float(self.autoCurveSpeedLowerLimit), reference_speed * self.vNaviCurveSpeedFactor)
    return self.calculate_current_speed(float(getattr(CS, "vehicleNaviCurveDistance", 0.0)),
                                        target_speed, self.vNaviCurveControlEnd, self.autoNaviSpeedDecelRate)

  def _vehicle_navi_junction_speed(self, CS):
    if (not self.vNaviJunctionAssist or self.external_navigation_active or CS is None or
        not getattr(CS, "canValid", False) or self.autoTurnControl not in (2, 3)):
      return 250.0
    # vehicleNaviJunctions는 경로 진출 여부와 무관하게 전방 도로상의 모든 IC/JC·휴게소 감속차로 지형을 보고하므로,
    # 순정 내비 경로 안내가 활성 상태이고 해당 분기 방향·위치(±200m)와 일치하는 실제 진출 안내가 있을 때만 감속한다.
    if (not bool(getattr(CS, "vehicleNaviCurveRouteActive", False)) or
        int(getattr(CS, "vehicleNaviCurveRouteState", 0)) != 1):
      return 250.0
    jtype = int(getattr(CS, "vehicleNaviJunctionType", 0))
    jdist = float(getattr(CS, "vehicleNaviJunctionDistance", 0.0))
    jside = int(getattr(CS, "vehicleNaviJunctionSide", 0))
    if jtype != 1 or not (0.0 <= jdist <= 350.0):
      return 250.0
    turn_info = int(getattr(self, "xTurnInfo", -1))
    turn_dist = float(getattr(self, "xDistToTurn", -1.0))
    atc_type = str(getattr(self, "atcType", ""))
    want_left = turn_info == 3 or atc_type in ("fork left", "fork left prepare", "atc left", "atc left prepare")
    want_right = turn_info in (2, 4) or atc_type in ("fork right", "fork right prepare", "atc right", "atc right prepare")
    want_any_fork = turn_info == 11
    side_matches = (
      (want_left and jside in (0, 1)) or
      (want_right and jside in (0, 2)) or
      (want_any_fork and jside in (0, 1, 2))
    )
    dist_matches = 0.0 <= turn_dist <= 550.0 and abs(turn_dist - jdist) <= 200.0
    if not (side_matches and dist_matches):
      return 250.0
    # 고속도로/전용도로 진출 분기·감속차로(diverge taper) 안전 감속 보조
    ceiling = max(float(self.autoCurveSpeedLowerLimit), 65.0)
    return self.calculate_current_speed(jdist, ceiling, 2.0, self.autoNaviSpeedDecelRate)

  def _vehicle_navi_tbt_label(self, display_type, turn_info):
    lang = getattr(self, "lang", "ko")
    if turn_info == 11:
      return {"ko": "분기점", "en": "Fork", "zh": "分岔"}.get(lang, "Fork")
    if display_type in (0x47, 0x0D) and turn_info == 1:
      return {"ko": "좌측 방향", "en": "Slight left", "zh": "向左前方"}.get(lang, "Slight left")
    if display_type in (0xA4, 0x11, 0x51, 0x93, 0x95) or (display_type == 0x2C and turn_info in (2, 4)):
      return {"ko": "우측 출구", "en": "Right exit", "zh": "右侧出口"}.get(lang, "Right exit")
    if display_type == 0xA1:
      return {"ko": "고속도로 진입", "en": "Highway entry", "zh": "进入高速"}.get(lang, "Highway entry")
    by_turn = {
      1: {"ko": "좌회전", "en": "Left turn", "zh": "左转"},
      2: {"ko": "우회전", "en": "Right turn", "zh": "右转"},
      3: {"ko": "좌측 분기", "en": "Left fork", "zh": "左侧分岔"},
      4: {"ko": "우측 분기", "en": "Right fork", "zh": "右侧分岔"},
      6: {"ko": "톨게이트", "en": "Tollgate", "zh": "收费站"},
      7: {"ko": "유턴", "en": "U-turn", "zh": "掉头"},
      8: {"ko": "목적지", "en": "Destination", "zh": "目的地"},
    }
    entry = by_turn.get(int(turn_info))
    return entry.get(lang, entry["en"]) if entry is not None else ""

  def _selected_fork(self, sm, cs):
    # 양갈래 CAN 세그먼트/스텁 대조로 추론한 분기 정보는 ATC 입력으로만 사용하며(남은 거리 80m 전까지만),
    # 명시적 TBT 아이콘이나 목표 차로·제한속도·램프 직접 조작으로 승격하지 않는다.
    side = int(getattr(cs, "vehicleNaviAdasisForkSide", 0))
    if (side not in (1, 2) or sm is None or
        self.autoTurnControl not in (1, 2, 3) or not getattr(cs, "canValid", False) or getattr(cs, "canTimeout", False) or
        getattr(cs, "gearShifter", "") != "drive" or not math.isfinite(cs.vEgo) or cs.vEgo < 15 / 3.6 or
        not getattr(cs, "vehicleNaviCurveRoadAllowed", False) or not getattr(cs, "vehicleNaviCurveRouteActive", False) or
        getattr(cs, "vehicleNaviCurveRouteState", 0) != 1 or getattr(cs, "vehicleNaviTurnDistanceUnconfirmed", False) or
        getattr(cs, "vehicleNaviTurnDisplayType", 0)):
      return None
    now = time.monotonic()
    for service in ("carState", "selfdriveState", "carControl"):
      received = sm.recv_time.get(service, 0.)
      if not (sm.valid.get(service) and sm.alive.get(service) and received > 0 and 0 <= now - received < .35):
        return None
    if not (sm["selfdriveState"].enabled or getattr(sm["carControl"], "latActive", False)):
      return None
    distance = float(getattr(cs, "vehicleNaviAdasisForkDistance", 0.0))
    if INFERRED_FORK_END_M < distance <= 2000.0:
      return (3 if side == 1 else 4), distance
    return None

  @staticmethod
  def _vehicle_navi_tbt_maneuver(display_type, turn_info):
    if turn_info == 11:
      return "fork", ""
    if display_type in (0x47, 0x0D) and turn_info == 1:
      return "turn", "slight left"
    if display_type in (0xA4, 0x11, 0x51, 0x93, 0x95) or (display_type == 0x2C and turn_info in (2, 4)):
      return "off ramp", "right"
    if display_type == 0xA1:
      return "on ramp", "right"
    return {
      1: ("turn", "left"),
      2: ("turn", "right"),
      3: ("fork", "left"),
      4: ("fork", "right"),
      5: ("fork", "left"),
      6: ("continue", "straight"),
      7: ("turn", "uturn"),
      8: ("continue", "straight"),
    }.get(int(turn_info), ("invalid", ""))

  def _stock_noo_observation_ns(self, sm, cs):
    if (not self.vNaviRouteDrive or self.external_navigation_active or self._external_navigation_connected() or
        cs is None or not bool(getattr(cs, "vehicleNaviAvailable", False)) or
        not bool(getattr(cs, "canValid", True)) or bool(getattr(cs, "canTimeout", False))):
      return 0
    if sm is not None and hasattr(sm, "valid") and "carState" in sm.valid and not sm.valid["carState"]:
      return 0
    if sm is not None and hasattr(sm, "alive") and "carState" in sm.alive and not sm.alive["carState"]:
      return 0
    now_s = time.monotonic()
    now_ns = max(1, time.monotonic_ns())
    recv_s = float(sm.recv_time.get("carState", 0.0)) if (sm is not None and hasattr(sm, "recv_time")) else 0.0
    if recv_s > 0.0:
      if not (0.0 <= now_s - recv_s < 2.0):
        return 0
      return max(1, min(now_ns, int(recv_s * 1e9)))
    return now_ns

  def _apply_vehicle_navi_tbt(self, CS, delta_dist=0.0, *, sm=None):
    self.vehicle_navi_guidance = None
    if (not self.vNaviRouteDrive or self.external_navigation_active
        or self.xTurnInfo >= 0 or getattr(self, "nGoPosDist", 0) > 0 or CS is None):
      self.vehicle_navi_tbt_hold = None
      self.vehicle_navi_tbt_display_type = 0
      if self.vehicle_navi_tbt_active:
        if not self.external_navigation_active and self.xTurnInfo < 0:
          self.szTBTMainText = ""
        self.vehicle_navi_tbt_active = False
      return
    turn_info = int(getattr(CS, "vehicleNaviTurnInfo", -1))
    turn_dist = float(getattr(CS, "vehicleNaviTurnDistance", 0.0))
    display_type = int(getattr(CS, "vehicleNaviTurnDisplayType", 0))
    horizon_turn = int(getattr(CS, "vehicleNaviTurnSource", 0)) == 2
    if horizon_turn:
      self.vehicle_navi_tbt_hold = None
      if turn_info == -1:
        fork = self._selected_fork(sm, CS)
        if fork is not None:
          turn_info, turn_dist = fork
    now = time.monotonic()
    cancel_display_types = (0x00, 0x02, 0x03, 0x08, 0x09)
    hold = self.vehicle_navi_tbt_hold
    if hold is not None:
      stock_roundabout_near = turn_info == 10 and turn_dist <= 60.0
      advanced_same_route = (
        display_type not in cancel_display_types and
        (turn_info != hold["turn_info"] or turn_dist > max(45.0, hold["dist_m"] + 40.0))
      )
      if advanced_same_route and not stock_roundabout_near:
        hold["dist_m"] -= max(0.0, float(delta_dist))
        if hold["dist_m"] > -35.0 and now < hold["expires"]:
          self.xTurnInfo = hold["turn_info"]
          self.xDistToTurn = hold["dist_m"]
          self.vehicle_navi_tbt_display_type = hold["display_type"]
          self.szTBTMainText = self._vehicle_navi_tbt_label(hold["display_type"], hold["turn_info"])
          self.vehicle_navi_tbt_active = True
          return
      self.vehicle_navi_tbt_hold = None

    if ((1 <= turn_info <= 8 or turn_info == 11) and turn_dist >= 0.0) or (horizon_turn and turn_info in (1, 2) and -35.0 < turn_dist < 0.0):
      self.xTurnInfo = turn_info
      self.xDistToTurn = turn_dist
      self.vehicle_navi_tbt_display_type = display_type
      self.szTBTMainText = self._vehicle_navi_tbt_label(display_type, turn_info)
      self.vehicle_navi_tbt_active = True
      if not horizon_turn and turn_info in (1, 2) and turn_dist <= 35.0:
        if turn_dist <= 0.0 and hold is not None and hold["turn_info"] == turn_info and hold["display_type"] == display_type:
          hold["dist_m"] = min(0.0, hold["dist_m"]) - max(0.0, float(delta_dist))
          self.vehicle_navi_tbt_hold = hold
        else:
          self.vehicle_navi_tbt_hold = {
            "turn_info": turn_info,
            "dist_m": turn_dist,
            "display_type": display_type,
            "expires": now + 8.0,
          }
      return
    if self.vehicle_navi_tbt_active:
      self.szTBTMainText = ""
      self.vehicle_navi_tbt_active = False
    self.vehicle_navi_tbt_display_type = 0
    if (bool(getattr(CS, "vehicleNaviAvailable", False)) and
        bool(getattr(CS, "canValid", True)) and not bool(getattr(CS, "canTimeout", False))):
      lang = getattr(self, "lang", "ko")
      if turn_info == 9 and turn_dist >= 0.0:
        self.vehicle_navi_guidance = ("continue", "straight", float(turn_dist), "")
      elif turn_info == 10 and turn_dist >= 0.0:
        r_label = {"ko": "회전교차로", "en": "Roundabout", "zh": "环岛"}.get(lang, "Roundabout")
        self.vehicle_navi_guidance = ("roundabout", "right", float(turn_dist), r_label)
      elif turn_info == 12 and display_type == 0x44 and 0.0 <= turn_dist <= 100.0:
        s_label = {"ko": "4시 방향 우회전", "en": "Sharp right", "zh": "4点钟方向右转"}.get(lang, "Sharp right")
        self.vehicle_navi_guidance = ("turn", "sharp right", float(turn_dist), s_label)
      elif (turn_info == -1 and bool(getattr(CS, "vehicleNaviCurveRouteActive", False)) and
            int(getattr(CS, "vehicleNaviCurveRouteState", 0)) == 1 and
            not (int(getattr(CS, "vehicleNaviTurnSource", 0)) == 1 and display_type in cancel_display_types)):
        self.vehicle_navi_guidance = ("continue", "straight", 1000.0, "")

  def _vehicle_school_zone_enabled(self, CS):
    if not CS.schoolZoneActive:
      self.school_zone_gas_override_started_at = None
      self.school_zone_suppressed = False
      return False
    return (not self.external_navigation_active and
            self.vehicleNaviSchoolZoneControl and self.vehicleSpeedCameraControlMode > 0 and not self.school_zone_suppressed and
            not (self.vehicleSpeedCameraControlMode == 3 and CS.gasPressed))

  def _vehicle_school_zone_speed(self, CS):
    return 30 if self._vehicle_school_zone_enabled(CS) else 250

  def _vehicle_section_zone_enabled(self, CS):
    return (not self.external_navigation_active and self.vehicleNaviCanControl and self.vehicleSpeedCameraControlMode > 0 and
            getattr(CS, "vehicleNaviSectionActive", False) and getattr(CS, "vehicleNaviSpeed", 0) > 0 and
            not (self.vehicleSpeedCameraControlMode == 3 and CS.gasPressed))

  def _vehicle_navigation_display(self, CS):
    if self.external_navigation_active or CS is None or not self.vehicleNaviCanControl or not getattr(CS, "vehicleNaviActive", False):
      return False, 0, False
    if CS.schoolZoneActive:
      speed = 30
    elif getattr(CS, "vehicleNaviSpeed", 0) > 0:
      speed = int(CS.vehicleNaviSpeed * self.autoNaviSpeedSafetyFactor)
    elif self._speed_bump_control_active(CS.speedBumpDistance):
      speed = int(self.autoNaviSpeedBumpSpeed)
    else:
      speed = 0
    return speed > 0, speed, bool(getattr(CS, "vehicleNaviSectionActive", False))

  def _speed_countdown_distance(self, CS):
    distances = []
    legacy_bump_suppressed = self.xSpdType == 22 and self.autoNaviCountDownMode == 1
    if self.external_navigation_active and self.xSpdDist > 0 and not legacy_bump_suppressed:
      distances.append(self.xSpdDist)

    vehicle_navi_active = (not self.external_navigation_active and CS is not None and self.vehicleNaviCanControl and
                           getattr(CS, "vehicleNaviActive", False))
    if vehicle_navi_active:
      camera_distance = getattr(CS, "speedLimitDistance", 0)
      if camera_distance > 0:
        distances.append(camera_distance)
      bump_distance = getattr(CS, "speedBumpDistance", 0)
      if self.autoNaviCountDownMode >= 2 and bump_distance > 0:
        distances.append(bump_distance)

    return min(distances, default=0)

  def _update_countdown_alert(self, left_sec, source, v_ego_kph):
    if left_sec > 11:
      self.left_sec = 100
      self.max_left_sec = 100
      self.carrot_left_sec = 100
      self.sdi_inform = False
      return

    self.sdi_inform = source in ("cam", "hda")
    self.max_left_sec = min(11, max(6, int(v_ego_kph / 10) + 1))
    if left_sec != self.left_sec:
      if left_sec == self.max_left_sec and self.sdi_inform:
        self.carrot_left_sec = 11
      elif 1 <= left_sec < self.max_left_sec:
        self.carrot_left_sec = left_sec
      elif left_sec == 0 and self.left_sec == 1:
        self.carrot_left_sec = left_sec

      self.left_sec = left_sec

  @staticmethod
  def _countdown_channel(distance, previous_distance, previous_left_sec, v_ego):
    if distance <= 0:
      return 100, 0.0, False

    calculated = int(max(distance - v_ego, 1) / max(1, v_ego) + 0.5)
    new_target = (previous_distance > 0 and
                  distance - previous_distance > max(COUNTDOWN_NEW_TARGET_MIN_JUMP_M, v_ego * 2.0))
    rearmed = new_target and previous_left_sec <= 11
    left_sec = calculated if new_target else min(previous_left_sec, calculated)
    return (100 if rearmed else left_sec), float(distance), rearmed

  def _update_school_zone_gas_override(self, override_active):
    if not override_active:
      self.school_zone_gas_override_started_at = None
      return

    now = time.monotonic()
    if self.school_zone_gas_override_started_at is None:
      self.school_zone_gas_override_started_at = now
    elif now - self.school_zone_gas_override_started_at >= SCHOOL_ZONE_GAS_OVERRIDE_TIMEOUT_S:
      self.school_zone_suppressed = True

  def _turn_cap_clear(self) -> int:
    self.turn_cap_direction = 0
    self.turn_cap_gas_floor = 0.0
    return 0

  def _turn_desire_direction(self, sm) -> int:
    """The intersection turn the model is making: 1 left, 2 right (log.Desire numbers), 0 none.

    It starts with the turn desire (modelV2.meta.desire turnLeft/turnRight: the blinker at low speed once the side
    opens up, or ATC) below TURN_CAP_ENTRY_MAX_KPH. The desire helper drops that desire mid-turn once the wheel is past
    80 degrees and the planned yaw rate eases (turn_disable_count; 12/17 Bolt EUV: 0.34 s of desire for a 3 s turn),
    while the model goes on turning from its own state, which is at 0.99-1.0 by then. So the turn is held while the
    model's desireState for that side stays at TURN_CAP_HOLD_PROB, for at most TURN_CAP_HOLD_MAX_S. A turn the model
    has not taken up yet (cancelled at once) and any other desire (a lane change) end it at once.
    """
    try:
      if not (sm.alive['modelV2'] and sm.valid['modelV2']):
        return self._turn_cap_clear()
      meta = sm['modelV2'].meta
      desire = meta.desire
      probs = list(meta.desireState)
    except (KeyError, AttributeError, TypeError):
      return self._turn_cap_clear()
    try:
      now = sm.logMonoTime['modelV2'] * 1e-9
    except (KeyError, AttributeError, TypeError):
      now = time.monotonic()

    if desire == log.Desire.turnLeft or desire == log.Desire.turnRight:
      direction = 1 if desire == log.Desire.turnLeft else 2
      if direction != self.turn_cap_direction:
        self._turn_cap_clear()
        try:
          live = sm.alive['carState'] and sm.valid['carState']
          v_ego_kph = sm['carState'].vEgo * 3.6 if live else float('nan')
        except (KeyError, AttributeError, TypeError):
          v_ego_kph = float('nan')
        if not (math.isfinite(v_ego_kph) and v_ego_kph < TURN_CAP_ENTRY_MAX_KPH):
          return 0
        # The accelerator floor of ATC's slowdown carries over when its guidance is this same turn (xTurnInfo 1 left,
        # 2 right, as direction), never from a fork or a turn the other way.
        if self.source_last == "atc" and self.gas_override_speed > 0 and self.xTurnInfo == direction:
          self.turn_cap_gas_floor = float(self.gas_override_speed)
      self.turn_cap_direction = direction
      self.turn_cap_desire_seen = now
    elif desire != log.Desire.none:
      return self._turn_cap_clear()
    elif self.turn_cap_direction:
      prob = probs[self.turn_cap_direction] if len(probs) > self.turn_cap_direction else 0.0
      held = math.isfinite(prob) and TURN_CAP_HOLD_PROB <= prob <= 1.0
      if not held or now - self.turn_cap_desire_seen > TURN_CAP_HOLD_MAX_S:
        return self._turn_cap_clear()
    return self.turn_cap_direction

  def _turn_desire_speed(self, sm) -> float:
    """AutoTurnControlSpeedTurn (at least TURN_CAP_MIN_KPH) during an intersection turn while engaged, else 250.

    Nothing else slowed for a blinker turn with ATC off (the default), and the curve floor (AutoCurveSpeedLowerLimit,
    30) keeps the vision curve speed from going lower: on 12/17 a Bolt EUV took two such right turns at 27-29 km/h
    (4.9 and 6.1 m/s^2, the driver turning the rest) while the model's own plan slowed to 19-21 km/h. So this cap is
    not floored by the curve limit, and it applies with any ATC mode. 0 turns it off, as for ATC. Disengaged it asks
    for nothing (no automatic cruise engage for it).
    """
    direction = self._turn_desire_direction(sm)
    speed = self.autoTurnControlSpeedTurn
    engaged = False
    if speed > 0 and direction:
      try:
        engaged = bool(sm.alive['carControl'] and sm.valid['carControl'] and sm['carControl'].enabled)
      except (KeyError, AttributeError, TypeError):
        engaged = False
    if not engaged:
      self.turn_cap_gas_floor = 0.0
      return 250.0
    return float(max(speed, TURN_CAP_MIN_KPH))

  def _apply_turn_cap(self, CS, desired_speed, source, turn_speed, v_ego_kph):
    """Lower the selected speed to the turn cap; the accelerator holds the highest speed reached during the turn.

    Applied after every other source and its own accelerator handling, so it only ever lowers their result (cameras,
    sections and school zones keep their own rules).
    """
    if turn_speed >= 250:
      return desired_speed, source
    if CS.brakePressed or CS.vEgo < 0.1:
      self.turn_cap_gas_floor = 0.0
    elif CS.gasPressed:
      self.turn_cap_gas_floor = max(self.turn_cap_gas_floor, v_ego_kph)
    capped, capped_source = turn_speed, "turn"
    if self.turn_cap_gas_floor > turn_speed:
      capped, capped_source = self.turn_cap_gas_floor, "gas"
    if capped < desired_speed:
      return capped, capped_source
    return desired_speed, source

  @staticmethod
  def _e2e_long(sm) -> bool:
    try:
      return bool(sm.alive['longitudinalPlan'] and sm['longitudinalPlan'].e2eLong)
    except (AttributeError, KeyError, TypeError):
      return False

  def _apply_speed_source_gas_floor(self, CS, desired_speed, source, v_ego_kph, road_speed_limit_changed):
    speed_event_gas_rising = CS.gasPressed and not self.speed_event_gas_pressed
    self.speed_event_gas_pressed = CS.gasPressed

    if source in ("hda", "hda_section", "hda_bump", "school"):
      # Vehicle speed bumps always allow an intentional accelerator override.
      # Camera, section, and school sources follow mode 2 only after their
      # target has fallen below the current speed and actual deceleration is
      # requested.
      gas_floor_active = source == "hda_bump" or self.vehicleSpeedCameraControlMode == 2
      if not gas_floor_active:
        self.gas_override_speed = 0
      else:
        reset_floor = (source != self.source_last or CS.vEgo < 0.1 or desired_speed > 150 or
                       CS.brakePressed or road_speed_limit_changed)
        if reset_floor:
          self.gas_override_speed = 0
        if self.gas_override_speed <= 0:
          if (speed_event_gas_rising and not CS.brakePressed and CS.vEgo >= 0.1 and
              desired_speed <= 150 and desired_speed < v_ego_kph):
            # A new accelerator input during active event deceleration means
            # the driver wants to ignore the remaining slowdown.
            self.gas_override_speed = v_ego_kph
        elif CS.gasPressed:
          # Keep the highest speed reached while overriding this event.
          self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)

      self.source_last = source
      override_active = gas_floor_active and desired_speed < self.gas_override_speed
      if source == "school":
        self._update_school_zone_gas_override(override_active)
      elif not self.school_zone_suppressed:
        self.school_zone_gas_override_started_at = None
      if override_active:
        return self.gas_override_speed, "gas"
      return desired_speed, source

    # Vehicle speed-camera modes must not change the existing accelerator
    # override behavior for road limits, curves, or other navigation sources.
    if source != self.source_last:
      self.gas_override_speed = 0
      self.gas_pressed_state = CS.gasPressed

    reset_floor = (CS.vEgo < 0.1 or desired_speed > 150 or source in ["cam", "section", "police"] or
                   CS.brakePressed or road_speed_limit_changed)
    if reset_floor:
      self.gas_override_speed = 0
    elif source == "bump":
      if self.gas_override_speed <= 0:
        if speed_event_gas_rising and desired_speed < v_ego_kph:
          self.gas_override_speed = v_ego_kph
      elif CS.gasPressed:
        self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)
    elif CS.gasPressed and not self.gas_pressed_state:
      self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)
    else:
      self.gas_pressed_state = False

    self.source_last = source
    if desired_speed < self.gas_override_speed:
      return self.gas_override_speed, "gas"
    return desired_speed, source

  def _update_tbt(self):
    #xTurnInfo : 1: left turn, 2: right turn, 3: left lane change, 4: right lane change, 5: rotary, 6: tg, 7: arrive or uturn
    turn_type_mapping = {
      12: ("turn", "left", 1),
      16: ("turn", "sharp left", 1),
      13: ("turn", "right", 2),
      19: ("turn", "sharp right", 2),
      102: ("off ramp", "slight left", 3),
      105: ("off ramp", "slight left", 3),
      112: ("off ramp", "slight left", 3),
      115: ("off ramp", "slight left", 3),
      101: ("off ramp", "slight right", 4),
      104: ("off ramp", "slight right", 4),
      111: ("off ramp", "slight right", 4),
      114: ("off ramp", "slight right", 4),
      7: ("fork", "left", 3),
      44: ("fork", "left", 3),
      17: ("fork", "left", 3),
      75: ("fork", "left", 3),
      76: ("fork", "left", 3),
      118: ("fork", "left", 3),
      6: ("fork", "right", 4),
      43: ("fork", "right", 4),
      73: ("fork", "right", 4),
      74: ("fork", "right", 4),
      123: ("fork", "right", 4),
      124: ("fork", "right", 4),
      117: ("fork", "right", 4),
      131: ("rotary", "slight right", 5),
      132: ("rotary", "slight right", 5),
      140: ("rotary", "slight left", 5),
      141: ("rotary", "slight left", 5),
      133: ("rotary", "right", 5),
      134: ("rotary", "sharp right", 5),
      135: ("rotary", "sharp right", 5),
      136: ("rotary", "sharp left", 5),
      137: ("rotary", "sharp left", 5),
      138: ("rotary", "sharp left", 5),
      139: ("rotary", "left", 5),
      142: ("rotary", "straight", 5),
      14: ("turn", "uturn", 7),
      201: ("arrive", "straight", 8),
      51: ("notification", "straight", 0),
      52: ("notification", "straight", 0),
      53: ("notification", "straight", 0),
      54: ("notification", "straight", 0),
      55: ("notification", "straight", 0),
      153: ("", "", 6),  #TG
      154: ("", "", 6),  #TG
      249: ("", "", 6)   #TG
    }

    if self.nTBTTurnType in turn_type_mapping:
      self.navType, self.navModifier, self.xTurnInfo = turn_type_mapping[self.nTBTTurnType]
    else:
      self.navType, self.navModifier, self.xTurnInfo = "invalid", "", -1

    if self.nTBTTurnTypeNext in turn_type_mapping:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = turn_type_mapping[self.nTBTTurnTypeNext]
    else:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = "invalid", "", -1

    if self.nTBTDist > 0 and self.xTurnInfo > 0:
      self.xDistToTurn = self.nTBTDist
    if self.nTBTDistNext > 0 and self.xTurnInfoNext > 0:
      self.xDistToTurnNext = self.nTBTDistNext + self.nTBTDist

  def _get_sdi_descr(self, nSdiType):
    # 多语言映射：ko（韩语，原始），zh（简体中文），en（英文）。
    sdi_ko = {
        75: "후면 과속 단속",
        76: "후면 신호·과속 단속",
        0: "신호과속",
        1: "과속 (고정식)",
        2: "구간단속 시작",
        3: "구간단속 끝",
        4: "구간단속중",
        5: "꼬리물기단속카메라",
        6: "신호 단속",
        7: "과속 (이동식)",
        8: "고정식 과속위험 구간(박스형)",
        9: "버스전용차로구간",
        10: "가변 차로 단속",
        11: "갓길 감시 지점",
        12: "끼어들기 금지",
        13: "교통정보 수집지점",
        14: "방범용cctv",
        15: "과적차량 위험구간",
        16: "적재 불량 단속",
        17: "주차단속 지점",
        18: "일방통행도로",
        19: "철길 건널목",
        20: "어린이 보호구역(스쿨존 시작 구간)",
        21: "어린이 보호구역(스쿨존 끝 구간)",
        22: "과속방지턱",
        23: "lpg충전소",
        24: "터널 구간",
        25: "휴게소",
        26: "톨게이트",
        27: "안개주의 지역",
        28: "유해물질 지역",
        29: "사고다발",
        30: "급커브지역",
        31: "급커브구간1",
        32: "급경사구간",
        33: "야생동물 교통사고 잦은 구간",
        34: "우측시야불량지점",
        35: "시야불량지점",
        36: "좌측시야불량지점",
        37: "신호위반다발구간",
        38: "과속운행다발구간",
        39: "교통혼잡지역",
        40: "방향별차로선택지점",
        41: "무단횡단사고다발지점",
        42: "갓길 사고 다발 지점",
        43: "과속 사발 다발 지점",
        44: "졸음 사고 다발 지점",
        45: "사고다발지점",
        46: "보행자 사고다발지점",
        47: "차량도난사고 상습발생지점",
        48: "낙석주의지역",
        49: "결빙주의지역",
        50: "병목지점",
        51: "합류 도로",
        52: "추락주의지역",
        53: "지하차도 구간",
        54: "주택밀집지역(교통진정지역)",
        55: "인터체인지",
        56: "분기점",
        57: "휴게소(lpg충전가능)",
        58: "교량",
        59: "제동장치사고다발지점",
        60: "중앙선침범사고다발지점",
        61: "통행위반사고다발지점",
        62: "목적지 건너편 안내",
        63: "졸음 쉼터 안내",
        64: "노후경유차단속",
        65: "터널내 차로변경단속",
        66: "",
    }

    sdi_en = {
        75: "Rear speed camera",
        76: "Rear signal and speed camera",
        0: "Signal speed enforcement",
        1: "Speed camera (fixed)",
        2: "Section control start",
        3: "Section control end",
        4: "Under section control",
        5: "Block-the-box camera",
        6: "Signal violation enforcement",
        7: "Speed camera (mobile)",
        8: "Fixed speed camera zone (box)",
        9: "Bus-only lane zone",
        10: "Reversible/variable lane enforcement",
        11: "Shoulder surveillance point",
        12: "No cut-in",
        13: "Traffic data collection point",
        14: "Security CCTV",
        15: "Overloaded vehicle risk zone",
        16: "Improper loading enforcement",
        17: "Parking enforcement point",
        18: "One-way road",
        19: "Railroad crossing",
        20: "School zone start",
        21: "School zone end",
        22: "Speed bump",
        23: "LPG station",
        24: "Tunnel section",
        25: "Rest area",
        26: "Toll gate",
        27: "Fog caution area",
        28: "Hazardous materials area",
        29: "Accident-prone section",
        30: "Sharp curve area",
        31: "Sharp curve section 1",
        32: "Steep slope section",
        33: "Wild animal crossing area",
        34: "Poor visibility (right)",
        35: "Poor visibility",
        36: "Poor visibility (left)",
        37: "Frequent signal violations",
        38: "Frequent speeding",
        39: "Traffic congestion area",
        40: "Lane selection by direction",
        41: "Frequent jaywalking accidents",
        42: "Frequent shoulder accidents",
        43: "Frequent speeding accidents",
        44: "Frequent drowsy driving accidents",
        45: "Accident-prone spot",
        46: "Frequent pedestrian accidents",
        47: "Frequent vehicle theft",
        48: "Falling rock caution area",
        49: "Icy road caution area",
        50: "Bottleneck point",
        51: "Merging road",
        52: "Cliff/Drop caution area",
        53: "Underpass section",
        54: "Residential area (traffic calming)",
        55: "Interchange",
        56: "Junction",
        57: "Rest area (LPG available)",
        58: "Bridge",
        59: "Frequent brake failure accidents",
        60: "Center line invasion accidents",
        61: "Violation-of-passage accidents",
        62: "Destination on opposite side",
        63: "Drowsy rest area",
        64: "Old diesel control",
        65: "Lane change enforcement in tunnel",
        66: "",
    }

    sdi_zh = {
        75: "后向测速摄像头",
        76: "后向闯红灯及测速摄像头",
        0: "信号测速/闯灯拍照",
        1: "固定测速摄像头",
        2: "区间测速开始",
        3: "区间测速结束",
        4: "区间测速中",
        5: "路口压线摄像头",
        6: "闯红灯拍照",
        7: "流动测速摄像头",
        8: "测速拍照",
        9: "公交专用车道区间",
        10: "可变/潮汐车道拍照",
        11: "应急车道拍照",
        12: "禁止加塞",
        13: "交通信息采集点",
        14: "治安监控",
        15: "超载车辆风险区",
        16: "装载不当拍照",
        17: "违停拍照点",
        18: "单行道",
        19: "铁路道口",
        20: "学校区域开始",
        21: "学校区域结束",
        22: "减速带",
        23: "LPG加气站",
        24: "隧道区间",
        25: "服务区",
        26: "ETC计费拍照",
        27: "多雾路段",
        28: "危险品区域",
        29: "事故多发路段",
        30: "急弯路段",
        31: "急弯区段1",
        32: "陡坡路段",
        33: "野生动物出没路段",
        34: "右侧视野不良点",
        35: "视野不良点",
        36: "左侧视野不良点",
        37: "闯红灯多发",
        38: "超速多发",
        39: "交通拥堵区域",
        40: "按方向选择车道点",
        41: "行人乱穿马路多发处",
        42: "应急车道事故多发",
        43: "超速事故多发",
        44: "疲劳驾驶事故多发",
        45: "事故多发点",
        46: "行人事故多发点",
        47: "车辆盗窃多发点",
        48: "落石危险路段",
        49: "路面结冰危险",
        50: "瓶颈路段",
        51: "汇入道路",
        52: "坠落危险路段",
        53: "地下车道区间",
        54: "居民区（交通缓和）",
        55: "立交",
        56: "分岔点",
        57: "服务区（可加气）",
        58: "桥梁",
        59: "制动故障事故多发点",
        60: "越线事故多发点",
        61: "违法通行事故多发点",
        62: "目的地在对面",
        63: "瞌睡停车区",
        64: "老旧柴油车管制",
        65: "隧道内变道拍照",
        66: "",
    }

    sdi_map = sdi_en
    if self.lang == "ko":
      sdi_map = sdi_ko
    elif self.lang == "zh":
      sdi_map = sdi_zh

    return sdi_map.get(nSdiType, "")

  def _display_sign(self, section=None, section_selected=False):
    """The external HUD's sign, display only: the enforcement section Carrot holds when it is the cap or nothing else is
    ahead, else Carrot's own SDI (the cameras it slows for, and every kind from its own navigation), else the
    Navdy/phone navigation's SDI slot (bus lane, signal camera, school zone, ...), else the secondary SDI (a bump
    behind a camera). section: (posted limit km/h, remaining m) or None.
    (type, distance m, posted limit km/h); (-1, 0, 0) for none."""
    def bounded(value, high):
      try:
        return max(0, min(int(value), high))
      except (TypeError, ValueError):
        return 0
    own = self.nSdiType >= 0 and self.nSdiDist > 0
    if section is not None and (section_selected or not own):
      return 4, bounded(section[1], 10**6), bounded(section[0], 300)
    if own:
      return int(self.nSdiType), bounded(self.nSdiDist, 10**6), bounded(self.nSdiSpeedLimit, 300)
    speed = getattr(getattr(self, 'carrot_navi_control', None), 'speed', None) if self.carrot_navi_active else None
    if speed is not None and getattr(speed, 'sign_type', -1) >= 0 and getattr(speed, 'sign_distance_m', 0) > 0:
      return int(speed.sign_type), bounded(speed.sign_distance_m, 10**6), 0
    if self.nSdiPlusType >= 0 and self.nSdiPlusDist > 0:
      return int(self.nSdiPlusType), bounded(self.nSdiPlusDist, 10**6), bounded(self.nSdiPlusSpeedLimit, 300)
    return -1, 0, 0

  def _update_sdi(self):
    #sdiBlockType
    # 1: startOSEPS: 구간단속시작
    # 2: inOSEPS: 구간단속중
    # 3: endOSEPS: 구간단속종료
    # 0:감속안함,1:과속카메라,2:+사고방지턱,3:+이동식카메라
    if self.nSdiType in SDI_SPEED_TYPES and self.nSdiSpeedLimit > 0 and self.autoNaviSpeedCtrlMode > 0:
      self.xSpdLimit = self.nSdiSpeedLimit * self.autoNaviSpeedSafetyFactor
      self.xSpdDist = self.nSdiDist
      self.xSpdType = self.nSdiType
      if self.nSdiBlockType in [2,3]:
        self.xSpdDist = self.nSdiBlockDist
        self.xSpdType = 4
      elif self.nSdiType == 7 and self.autoNaviSpeedCtrlMode < 3: #이동식카메라
        self.xSpdLimit = self.xSpdDist = 0
    elif (self.nSdiPlusType == 22 or self.nSdiType == 22) and self.roadcate > 1 and self.autoNaviSpeedCtrlMode >= 2: # speed bump, roadcate:0,1: highway
      self.xSpdLimit = self.autoNaviSpeedBumpSpeed
      self.xSpdDist = self.nSdiPlusDist if self.nSdiPlusType == 22 else self.nSdiDist
      self.xSpdType = 22
    else:
      self.xSpdLimit = 0
      self.xSpdType = -1
      self.xSpdDist = 0

  def _reset_carrot_navi_sequences(self, session_id):
    self.rear_camera_events = []
    self.camera_pass_events = []
    self.navdy_section_limit = self.navdy_section_distance = 0
    self._navdy_section_hazard = None
    self._network_section_last = None
    self._release_network_section_hold('navigation session changed')
    self.carrot_navi_section_report = self._carrot_navi_last_section = self._carrot_navi_section_item = None
    self.model_guidance_current = self.model_guidance_next = None
    self.carrot_navi_session_id = session_id
    self.carrot_navi_speed_sequence = -1
    self.carrot_navi_current_sequence = -1
    self.carrot_navi_next_sequence = -1
    self.carrot_navi_vehicle_sequence = -1
    self.carrot_navi_route_sequence = -1

  def _clear_carrot_navi_traffic(self):
    if not getattr(self, "carrot_navi_traffic_active", False):
      return
    params_memory = getattr(self, "params_memory", None)
    if params_memory is not None:
      try:
        params_memory.remove("TrafficLight")
      except Exception:
        pass
    self.carrot_navi_traffic_active = False

  def _clear_carrot_navi_control(self):
    self.rear_camera_events = []
    self.camera_pass_events = []
    self.active_count = 0
    self.active_sdi_count = 0
    self.carrot_navi_has_control = False
    self.carrot_navi_road_limit_valid = False
    self.carrot_navi_off_route = False
    self.carrot_navi_control = None
    self._reset_carrot_navi_sequences("")

    self.nSdiType = self.nSdiBlockType = self.nSdiPlusType = self.nSdiPlusBlockType = -1
    self.nSdiSection = -1
    self.nSdiSpeedLimit = self.nSdiDist = 0
    self.nSdiBlockSpeed = self.nSdiBlockDist = 0
    self.nSdiPlusSpeedLimit = self.nSdiPlusDist = 0
    self.nSdiPlusBlockSpeed = self.nSdiPlusBlockDist = 0
    self.xSpdType = -1
    self.xSpdLimit = self.xSpdDist = 0

    self.nTBTTurnType = self.nTBTTurnTypeNext = -1
    self.nTBTDist = self.nTBTDistNext = 0
    self.xTurnInfo = self.xTurnInfoNext = -1
    self.xDistToTurn = self.xDistToTurnNext = 0
    self.navType = self.navTypeNext = "invalid"
    self.navModifier = self.navModifierNext = ""

    self.nGoPosDist = self.nGoPosTime = 0
    self.route_traffic_total = 0
    self.route_traffic_segments = ()
    self.route_road_name = self.route_destination_name = ""
    self.last_update_gps_time_navi = 0
    self._gps_sources().remove('external_navi')
    self.szPosRoadName = ""
    self._clear_carrot_navi_traffic()

  def _apply_navdy_section(self, speed, preserve_distance):
    hazard = ((speed.section_session_id, speed.section_speed_limit_kph, speed.section_remaining_distance_m)
              if speed.section_active else None)
    if hazard is None:
      self.navdy_section_limit = self.navdy_section_distance = 0
    else:
      self.navdy_section_limit = speed.section_speed_limit_kph
      if not preserve_distance or hazard != getattr(self, '_navdy_section_hazard', None):
        self.navdy_section_distance = speed.section_remaining_distance_m
    self._navdy_section_hazard = hazard

  def _navdy_section_end(self):
    reader = getattr(self, 'navdy_navigation', None)
    section_end = getattr(reader, 'section_end', None)
    try:
      return section_end() if callable(section_end) else ''
    except Exception:
      return ''

  def _navdy_section_absence_confirmed(self, now):
    """The phone has a valid location again and still reports no section.

    Both confirmations run concurrently: a continuous comma GPS fix and a fresh
    Navdy road limit without any section, each for SECTION_HOLD_RELEASE_S.
    """
    if not (self.carrot_navi_active and self.carrot_navi_road_limit_valid):
      self.navdy_section_release_since = None
      return False
    if getattr(self, 'navdy_section_release_since', None) is None:
      self.navdy_section_release_since = now
    gps_since = getattr(self, 'device_gps_fix_since', None)
    return (gps_since is not None and now - gps_since >= SECTION_HOLD_RELEASE_S
            and now - self.navdy_section_release_since >= SECTION_HOLD_RELEASE_S)

  def _release_navdy_section_hold(self, reason):
    if getattr(self, 'navdy_section_hold', None) is not None:
      print(f'[navdy section] hold released: {reason}', flush=True)
    self.navdy_section_hold = None
    self.navdy_section_release_since = None

  def _navdy_section_speed(self, delta_dist):
    delta = max(0, delta_dist)
    now = getattr(self, 'section_clock', time.monotonic)()
    self.navdy_section_distance = max(0, getattr(self, 'navdy_section_distance', 0) - delta)
    enabled = self.accepts_navigation(NAVI_SOURCE_NAVDY) and self.autoNaviSpeedCtrlMode > 0
    limit = getattr(self, 'navdy_section_limit', 0)
    if (enabled and self.external_navigation_active and self.active_carrot > 0 and not self.carrot_navi_off_route
        and self.navdy_section_distance > 0 and limit > 0):
      # A fresh observation always owns the cap, including a different or new section.
      self._release_navdy_section_hold('fresh section')
      self._navdy_section_last = (limit, self.navdy_section_distance)
      self.navdy_section_effective_distance = self.navdy_section_distance
      return limit * self.autoNaviSpeedSafetyFactor

    last, self._navdy_section_last = getattr(self, '_navdy_section_last', None), None
    end = self._navdy_section_end() if enabled else ''
    hold = getattr(self, 'navdy_section_hold', None)
    if not enabled or end or self.carrot_navi_off_route:
      self._release_navdy_section_hold(end or ('off_route' if self.carrot_navi_off_route else 'disabled'))
    elif hold is None and last is not None and last[1] - delta > SECTION_HOLD_MIN_DISTANCE_M:
      held_limit, remaining = last[0], last[1] - delta
      duration = remaining / (SECTION_HOLD_MIN_SPEED_KPH / 3.6) * SECTION_HOLD_TIME_FACTOR
      self.navdy_section_hold = [held_limit, remaining, now + duration + SECTION_HOLD_TIME_MARGIN_S]
      self.navdy_section_release_since = None
      print(f'[navdy section] holding {held_limit} km/h for {remaining:.0f} m after the source stopped reporting it',
            flush=True)
    elif hold is not None:
      hold[1] = max(0.0, hold[1] - delta)

    hold = getattr(self, 'navdy_section_hold', None)
    if hold is not None:
      if hold[1] <= 0:
        self._release_navdy_section_hold('distance consumed')
      elif now >= hold[2]:
        self._release_navdy_section_hold('time bound')
      elif self._navdy_section_absence_confirmed(now):
        self._release_navdy_section_hold('location-backed absence')
      else:
        self.navdy_section_effective_distance = hold[1]
        return hold[0] * self.autoNaviSpeedSafetyFactor
    self.navdy_section_effective_distance = self.navdy_section_distance
    return 250.0

  def _record_carrot_navi_section(self, session_id, speed):
    """7714 counterpart of the section record update() keeps for the legacy JSON.

    One record per new speed item (session, sequence); a re-application of the same item (an
    off-route flip) is not a new report. Only an explicit section off-route ends the section:
    suspended, inactive or absent section data are not evidence of the end (TMAP reports those
    when it loses its position in a tunnel), as for the Navdy hold. Neither is an active section at
    0 m: the cereal message gives 0 for a missing or invalid distance too, so it cannot tell them
    apart, and a section that really ends is reported within 50 m of its end before that.
    """
    item = (session_id, speed.sequence)
    if item == getattr(self, '_carrot_navi_section_item', None):
      return
    self._carrot_navi_section_item = item
    counter = self._carrot_navi_section_counter = getattr(self, '_carrot_navi_section_counter', 0) + 1
    key = ('7714', counter)
    if speed.section_off_route:
      self._carrot_navi_last_section = None
    elif speed.section_active and speed.section_remaining_distance_m > 0 and self.autoNaviSpeedCtrlMode > 0:
      self._carrot_navi_last_section = (key, speed.section_speed_limit_kph * self.autoNaviSpeedSafetyFactor,
                                        speed.section_remaining_distance_m)
    self.carrot_navi_section_report = (key, getattr(self, '_carrot_navi_last_section', None))

  def _release_network_section_hold(self, reason):
    if getattr(self, 'network_section_hold', None) is not None:
      print(f'[network section] hold released: {reason}', flush=True)
    self.network_section_hold = None
    self.network_section_release_since = None

  def _network_gnss_fix(self):
    """A fresh satellite fix (phone GPS within 30 m accuracy, or the comma GPS)."""
    fixes = self._gps_sources().fixes
    now = time.monotonic()  # the clock of the fix stamps
    return any(fix is not None and 0 <= now - fix.stamp < SECTION_HOLD_GNSS_FRESH_S
               for fix in map(fixes.get, SECTION_HOLD_GNSS_SOURCES))

  def _network_section_absence_confirmed(self, now):
    """A satellite fix has been back for SECTION_HOLD_RELEASE_S and the phone still reports no section."""
    since = getattr(self, 'network_position_since', None)
    if since is None:
      self.network_section_release_since = None
      return False
    if getattr(self, 'network_section_release_since', None) is None:
      self.network_section_release_since = now
    return (now - since >= SECTION_HOLD_RELEASE_S
            and now - self.network_section_release_since >= SECTION_HOLD_RELEASE_S)

  def _network_section_speed(self, delta_dist, sdi_live, navi_alive):
    """Section hold for the phone navigation JSON (network source), as for the Navdy above.

    TMAP drops the section block (nSdiBlockType 2/3) a few seconds after losing GPS in a
    tunnel, while it keeps counting the end camera down as a plain fixed camera, so the
    section cap vanished mid-section (00000055--211573c949--7, Bolt EUV, 2026-12-07).
    The held section and its end come from network_section_report (one record per packet, carrying
    the last reported section), or carrot_navi_section_report while 7714 is connected (one record per
    speed item); its remaining distance is counted from that section record by this loop's own
    odometer. A hold that ends for good drops its section record; a later one is needed.
    sdi_live: this frame's sdi_speed already caps a section, so nothing needs holding.
    navi_alive: the phone navigation itself is still being received (not Waze alone).
    """
    delta = max(0, delta_dist)
    now = getattr(self, 'section_clock', time.monotonic)()
    if not self._network_gnss_fix():
      self.network_position_since = None
    elif getattr(self, 'network_position_since', None) is None:
      self.network_position_since = now
    odometer = self._network_odometer = getattr(self, '_network_odometer', 0.0) + delta
    # 7714 records come from this loop (_update_carrot_navi); legacy ones from the receiver thread.
    # Each source has its own taken record, and the records of the source not in use are marked taken,
    # so switching sources never revives a section reported before or meanwhile.
    carrot_navi = getattr(self, 'carrot_navi_active', False)
    legacy = (getattr(self, 'network_section_report', None) or (0, None))[1]
    v2 = (getattr(self, 'carrot_navi_section_report', None) or (0, None))[1]
    section, other = (v2, legacy) if carrot_navi else (legacy, v2)
    seq_name, other_seq_name = (('_carrot_navi_section_seq', '_network_section_seq') if carrot_navi else
                                ('_network_section_seq', '_carrot_navi_section_seq'))
    if other is not None:
      setattr(self, other_seq_name, other[0])
    fresh = section is not None and section[0] != getattr(self, seq_name, 0)
    if fresh:
      # A section record not taken before. It arrived during the last interval, so this frame's motion
      # already counts against its distance.
      setattr(self, seq_name, section[0])
      self._network_section_last = (section[1], section[2], odometer - delta)
    # Legacy JSON and 7714 alike. On 7714 navi_alive follows the connection, and a speed item that
    # stops changing or goes absent is not an end, like the Navdy link loss.
    enabled = (self.accepts_navigation(NAVI_SOURCE_NETWORK) and self.autoNaviSpeedCtrlMode > 0
               and self.external_navigation_active and navi_alive and not self.carrot_navi_off_route)
    if not enabled or section is None:
      self._network_section_last = None
      self._release_network_section_hold('section end' if enabled else
                                         'off route' if self.carrot_navi_off_route else 'disabled')
      return 250.0
    if fresh:
      # A fresh section always owns the cap, including a different or new section.
      self._release_network_section_hold('fresh section')
    if sdi_live:
      self._release_network_section_hold('live section')
      return 250.0

    # The candidate stays while a hold runs: a live or fresh section only suspends the hold, and the
    # candidate is dropped when a hold ends for good (below), when disabled, or at an explicit end.
    last = getattr(self, '_network_section_last', None)
    hold = getattr(self, 'network_section_hold', None)
    if hold is None and last is not None:
      remaining = last[1] - (odometer - last[2])
      if remaining > SECTION_HOLD_MIN_DISTANCE_M:
        held_limit = last[0]
        duration = remaining / (SECTION_HOLD_MIN_SPEED_KPH / 3.6) * SECTION_HOLD_TIME_FACTOR
        self.network_section_hold = [held_limit, remaining, now + duration + SECTION_HOLD_TIME_MARGIN_S]
        self.network_section_release_since = None
        print(f'[network section] holding {held_limit:.0f} km/h for {remaining:.0f} m after the phone stopped reporting it',
              flush=True)
    elif hold is not None:
      hold[1] = max(0.0, hold[1] - delta)

    hold = getattr(self, 'network_section_hold', None)
    if hold is not None:
      ended = ('distance consumed' if hold[1] <= 0 else 'time bound' if now >= hold[2] else
               'location-backed absence' if self._network_section_absence_confirmed(now) else '')
      if not ended:
        return hold[0]
      self._release_network_section_hold(ended)
      self._network_section_last = None  # this section packet does not seed another hold
    return 250.0

  def _apply_carrot_navi_speed(self, navi: CarrotNaviControl, *, preserve_navdy_distance=False):
    speed = navi.speed
    navdy_selected = self.accepts_navigation(NAVI_SOURCE_NAVDY)
    if navdy_selected:
      self._apply_navdy_section(speed, preserve_navdy_distance)
    previous_distance = self.xSpdDist
    self.carrot_navi_road_limit_valid = speed.road_limit_kph is not None
    if speed.road_limit_kph is not None:
      self.nRoadLimitSpeed = speed.road_limit_kph

    if speed.section_active and not navdy_selected:
      self.nSdiType = 4
      self.nSdiSpeedLimit = speed.section_speed_limit_kph
      self.nSdiDist = speed.section_remaining_distance_m
      self.nSdiSection = 1
      self.nSdiBlockType = 2
      self.nSdiBlockSpeed = speed.section_speed_limit_kph
      self.nSdiBlockDist = speed.section_remaining_distance_m
    elif speed.sdi_present:
      self.nSdiType = speed.sdi_type
      self.nSdiSpeedLimit = speed.sdi_speed_limit_kph
      self.nSdiDist = speed.sdi_distance_m
      self.nSdiSection = speed.sdi_section_type
      self.nSdiBlockType = speed.sdi_block_type
      self.nSdiBlockSpeed = speed.sdi_block_speed_kph
      self.nSdiBlockDist = speed.sdi_block_distance_m
    else:
      self.nSdiType = -1
      self.nSdiSpeedLimit = 0
      self.nSdiDist = 0
      self.nSdiSection = -1
      self.nSdiBlockType = -1
      self.nSdiBlockSpeed = 0
      self.nSdiBlockDist = 0

    if speed.secondary_sdi_present:
      self.nSdiPlusType = speed.secondary_sdi_type
      self.nSdiPlusSpeedLimit = speed.secondary_sdi_speed_limit_kph
      self.nSdiPlusDist = speed.secondary_sdi_distance_m
      self.nSdiPlusBlockType = speed.secondary_sdi_block_type
      self.nSdiPlusBlockSpeed = speed.secondary_sdi_block_speed_kph
      self.nSdiPlusBlockDist = speed.secondary_sdi_block_distance_m
    else:
      self.nSdiPlusType = -1
      self.nSdiPlusSpeedLimit = 0
      self.nSdiPlusDist = 0
      self.nSdiPlusBlockType = -1
      self.nSdiPlusBlockSpeed = 0
      self.nSdiPlusBlockDist = 0
    self._update_sdi()
    if not navdy_selected:
      self._record_carrot_navi_section(navi.session_id, speed)

    if self.accepts_navigation(NAVI_SOURCE_NAVDY):
      # Compare only the hazard selected by the existing SDI policy. Road-limit
      # and unselected-hazard updates must not replay its pre-motion distance.
      hazard = None
      if self.xSpdType >= 0 and self.xSpdLimit > 0:
        if self.xSpdType == 22 and self.nSdiPlusType == 22:
          hazard = ("secondary", self.nSdiPlusType, self.nSdiPlusSpeedLimit, self.nSdiPlusDist,
                    self.nSdiPlusBlockType, self.nSdiPlusBlockSpeed, self.nSdiPlusBlockDist)
        else:
          hazard = ("primary", self.nSdiType, self.nSdiSpeedLimit, self.nSdiDist,
                    self.nSdiSection, self.nSdiBlockType, self.nSdiBlockSpeed, self.nSdiBlockDist)
        hazard = (hazard, self.xSpdType, self.xSpdLimit)
      if preserve_navdy_distance and hazard is not None and hazard == getattr(self, "_navdy_speed_hazard", None):
        self.xSpdDist = previous_distance
      self._navdy_speed_hazard = hazard

  def _apply_carrot_navi_vehicle(self, navi: CarrotNaviControl):
    vehicle = navi.vehicle
    if not vehicle.present:
      self.last_update_gps_time_navi = 0
      self._gps_sources().remove('external_navi')
      self.szPosRoadName = ""
      return

    if vehicle.sequence == self.carrot_navi_vehicle_sequence:
      return
    now = time.monotonic()
    # A cereal heartbeat is not a GPS fix. Retain the original local receipt
    # time so dead reckoning and map freshness cannot restart on repeated data.
    # Older senders without receipt metadata use their first observation only.
    received = vehicle.received_mono_time_ns / 1e9 if vehicle.received_mono_time_ns else now
    if received > now:
      return
    self.carrot_navi_vehicle_sequence = vehicle.sequence
    self.vpPosPointLatNavi = vehicle.latitude
    self.vpPosPointLonNavi = vehicle.longitude
    self.nPosAngle = vehicle.heading_deg
    self.nPosSpeed = vehicle.speed_kph
    self.szPosRoadName = vehicle.road_name
    self.last_update_gps_time_navi = self.last_calculate_gps_time = received
    self._gps_sources().put('external_navi', vehicle.latitude, vehicle.longitude, vehicle.heading_deg,
                            vehicle.speed_kph / 3.6, received)

  def _apply_carrot_navi_route(self, navi: CarrotNaviControl):
    route = navi.route
    self.carrot_navi_route_sequence = route.sequence
    self.nGoPosDist = route.remaining_distance_m if route.present else 0
    self.nGoPosTime = route.remaining_time_sec if route.present else 0
    self.route_traffic_total = route.traffic_total_m if route.present else 0
    self.route_traffic_segments = route.traffic_segments if route.present else ()
    self.route_road_name = route.road_name if route.present else ""
    self.route_destination_name = route.destination_name if route.present else ""

  def _apply_carrot_navi_traffic(self, navi: CarrotNaviControl):
    traffic = navi.traffic
    if not traffic.present or not traffic.visible or not traffic.lamp or traffic.remain_sec <= 0:
      self._clear_carrot_navi_traffic()
      return

    params_memory = getattr(self, "params_memory", None)
    if params_memory is None:
      return
    value = {
      "distance": traffic.distance_m,
      "lamp": traffic.lamp,
      "remain": traffic.remain_sec,
      "source": traffic.source,
      "ts": time.monotonic(),
    }
    try:
      params_memory.put_nonblocking("TrafficLight", json.dumps(value))
      self.carrot_navi_traffic_active = True
    except Exception:
      pass

  def _apply_carrot_navi_guidance(self, navi: CarrotNaviControl, force=False):
    current = navi.current
    current_changed = force or current.sequence != self.carrot_navi_current_sequence
    next_guidance = navi.next
    next_changed = force or next_guidance.sequence != self.carrot_navi_next_sequence
    if not current_changed and not next_changed:
      return

    old_current_dist = self.xDistToTurn
    old_next_dist = self.xDistToTurnNext
    source = 'navdy' if self.accepts_navigation(NAVI_SOURCE_NAVDY) else 'network-v2'
    if current_changed:
      self.carrot_navi_current_sequence = current.sequence
      self.model_guidance_current = (source, navi.session_id, current.received_mono_time_ns,
                                     current.turn_type, current.distance_m) if current.present else None
      self.nTBTDist = current.distance_m if current.present else 0
      self.nTBTTurnType = current.turn_type if current.present else -1
      self.szTBTMainText = current.main_text if current.present else ""
      self.szNearDirName = current.near_direction if current.present else ""
      self.szFarDirName = current.far_direction if current.present else ""

    if next_changed:
      self.carrot_navi_next_sequence = next_guidance.sequence
      self.model_guidance_next = (source, navi.session_id, next_guidance.received_mono_time_ns,
                                  next_guidance.turn_type, next_guidance.distance_m) if next_guidance.present else None
      self.nTBTDistNext = next_guidance.distance_m if next_guidance.present else 0
      self.nTBTTurnTypeNext = next_guidance.turn_type if next_guidance.present else -1
      self.szTBTMainTextNext = next_guidance.main_text if next_guidance.present else ""

    self._update_tbt()
    if not current_changed:
      self.xDistToTurn = old_current_dist
    if not next_changed:
      self.xDistToTurnNext = old_next_dist

  def _highway_atc_type(self, sm, CS, v_ego):
    """AutoTurnControl 4: the side to change lanes to next for the route on a motorway (atc_highway.py), else "none"."""
    if CS is None:
      return "none"
    try:
      now, navdy = time.monotonic(), self.accepts_navigation(NAVI_SOURCE_NAVDY)
      active = self.carrot_navi_active and self.carrot_navi_has_control if navdy else self.external_navigation_active
      model = sm['modelV2']
      changing = 0
      if str(model.meta.laneChangeState) in ("laneChangeStarting", "laneChangeFinishing"):
        changing = {"left": -1, "right": 1}.get(str(model.meta.laneChangeDirection), 0)
        if str(model.meta.laneChangeState) == "laneChangeFinishing":
          changing *= 2   # over the line
      steering = not sm.seen['carControl'] or sm['carControl'].latActive
      if not steering and CS.leftBlinker != CS.rightBlinker:
        changing = -1 if CS.leftBlinker else 1      # the driver's own: which lane that ends in is not known
      view = road_view(sm['roadMarks'] if sm.seen['roadMarks'] else None, model.timestampEof)
      info, distance = self.xTurnInfo, self.xDistToTurn
      if info <= 0 and self.nTBTTurnType == TBT_BEAR_RIGHT and self.nTBTDist > 0:   # an exit, too (Naver, 2026-12-31); 17, to the left, is in the table
        sent, left, at = self.bear_right
        left = left - v_ego * min(now - at, 1.) if sent == self.nTBTDist else float(self.nTBTDist)
        self.bear_right = self.nTBTDist, left, now
        info, distance = 4, left
      self.highway_atc.update(
        now, v_ego, active and self._current_highway_time(time.monotonic_ns()) > 0, info, distance,
        self.navdy_navigation.lane() if navdy else None,
        # (what navigation and the radar's road edge make of it counts the shoulder as a lane)
        self.lane_estimate.lane_from_left if self.lane_estimate and self.lane_estimate.left_source == 'camera' else 0,
        view, view.lines if view is not None else (-1, -1), changing,
        road_edges(CS)[1], stock_lane_codes(CS) if CS.canValid and stock_lane_sample_fresh(CS) else None, road_edges(CS)[0], steering)
      return self.highway_atc.type
    except Exception:
      if not self.highway_atc_failed:
        self.highway_atc_failed = True
        traceback.print_exc()
      self.highway_atc.reset()
      return "none"

  def _publish_lane_estimate(self, carrot_man, CS, navdy_selected):
    """Current-lane estimate (lane_index.py), for logs and AutoTurnControl 4. A failure disables it for this run, never the publish."""
    if self.lane_estimator is None:
      return
    try:
      navi = self.navdy_navigation.lane() if navdy_selected else None
      self.lane_estimate = self.lane_estimator.update(time.monotonic(), CS, navi)
      fill_lane_estimate(carrot_man.laneEstimate, self.lane_estimate)
    except Exception:
      # Stop first, publish an empty estimate rather than a half-written one; neither step nor the report may raise.
      self.lane_estimator = self.lane_estimate = None
      try:
        carrot_man.init('laneEstimate')
      except Exception:
        pass
      try:
        print("lane estimate disabled for this run")
        traceback.print_exc()
      except Exception:
        pass

  def _update_carrot_navi(self, sm):
    navdy_selected = self.accepts_navigation(NAVI_SOURCE_NAVDY)
    service_active = not navdy_selected and sm.alive['carrotNavi'] and sm.valid['carrotNavi']
    if service_active and not sm.updated['carrotNavi']:
      if self.carrot_navi_active and self.carrot_navi_has_control:
        self.active_count = 80
        self.active_sdi_count = self.active_sdi_count_max
      return self.carrot_navi_active and self.carrot_navi_has_control

    navi = (self.navdy_navigation.read() if navdy_selected else
            parse_carrot_navi_control(sm['carrotNavi']) if service_active else None)
    was_active = self.carrot_navi_active
    self.carrot_navi_active = navi is not None
    if navi is None:
      if was_active:
        self._clear_carrot_navi_control()
      return False

    self.carrot_navi_control = navi
    self.legacy_highway_ns = 0
    new_session = navi.session_id != self.carrot_navi_session_id
    if navi.session_id != self.carrot_navi_session_id:
      self._reset_carrot_navi_sequences(navi.session_id)
    off_route_changed = navi.off_route != self.carrot_navi_off_route
    self.carrot_navi_off_route = navi.off_route
    self.carrot_navi_road_limit_valid = navi.speed.road_limit_kph is not None
    self.carrot_navi_has_control = (
      navi.speed.present or navi.current.present or navi.next.present
      or navi.guidance_active or navi.route.present
    )

    if new_session or off_route_changed or navi.speed.sequence != self.carrot_navi_speed_sequence:
      self.carrot_navi_speed_sequence = navi.speed.sequence
      self._apply_carrot_navi_speed(navi, preserve_navdy_distance=navdy_selected and not new_session and not off_route_changed)

    # Traffic Params use the service heartbeat; GPS only accepts new fixes.
    self._apply_carrot_navi_vehicle(navi)
    self._apply_carrot_navi_traffic(navi)
    if new_session or navi.route.sequence != self.carrot_navi_route_sequence:
      self._apply_carrot_navi_route(navi)

    if navi.road_category is not None:
      self.roadcate = navi.road_category
    self._apply_carrot_navi_guidance(navi, force=new_session or off_route_changed)
    if self.carrot_navi_has_control:
      self.active_count = 80
      self.active_sdi_count = self.active_sdi_count_max
    return self.carrot_navi_has_control

  def _gps_sources(self):
    if not hasattr(self, 'gps_sources'):
      self.gps_sources = GPSSources()
    return self.gps_sources

  def _update_gps(self, v_ego, sm, gps_service):
    now = time.monotonic()
    sources = self._gps_sources()
    model_navigation = getattr(self, 'navdy_model_navigation', None)
    if (self.accepts_navigation(NAVI_SOURCE_NAVDY) and model_navigation is not None
        and 0 <= now - model_navigation.observed < 2. and model_navigation.position is not None):
      sources.put('navdy_model', *model_navigation.position)
    else:
      sources.remove('navdy_model')
    gps = sm[gps_service]
    if sm.updated[gps_service]:
      if sm.valid[gps_service] and gps.hasFix:
        sources.put('device', gps.latitude, gps.longitude, gps.bearingDeg, gps.speed, sm.recv_time[gps_service])
        if getattr(self, 'device_gps_fix_since', None) is None:
          self.device_gps_fix_since = now
      else:
        sources.remove('device')
        self.device_gps_fix_since = None
    if not sm.alive[gps_service] or not sm.valid[gps_service]:
      sources.remove('device')
      self.device_gps_fix_since = None
    vehicle = sm['carState'].vehicleGps
    ego_speed = v_ego if math.isfinite(v_ego) and 0 <= v_ego <= 90 else 0.
    if sm.alive['carState'] and sm.valid['carState'] and vehicle.valid:
      sources.put('vehicle', vehicle.latitude, vehicle.longitude,
                  vehicle.headingDeg if vehicle.headingValid else None, ego_speed, vehicle.sampleMonoTime / 1e9)
    else:
      sources.remove('vehicle')
    source, fix = sources.select(now)
    if source != getattr(self, 'position_source', 'none'):
      print(f'[GPS] source={source}', flush=True)
    self.position_source = source
    self.position_mono_time = now
    self.position_heading_valid = fix is not None and fix.heading is not None
    if fix is None:
      self.vpPosPointLat = self.vpPosPointLon = 0.
      self.last_calculate_gps_time = 0.
      return float(self.nPosAngle)
    self.last_calculate_gps_time = fix.stamp
    if fix.heading is not None:
      self.nPosAngle = fix.heading
    self.nPosSpeed = fix.speed * 3.6
    # Unknown direction permits a raw position, never guessed motion.
    elapsed = now - fix.stamp if fix.heading is not None else 0.
    self.vpPosPointLat, self.vpPosPointLon = self.estimate_position(
      fix.latitude, fix.longitude, ego_speed, self.nPosAngle, elapsed)
    return float(self.nPosAngle)


  def estimate_position(self, lat, lon, speed, angle, dt):
    R = 6371000
    angle_rad = math.radians(angle)
    delta_d = speed * dt
    delta_lat = delta_d * math.cos(angle_rad) / R
    new_lat = lat + math.degrees(delta_lat)
    delta_lon = delta_d * math.sin(angle_rad) / (R * math.cos(math.radians(lat)))
    new_lon = lon + math.degrees(delta_lon)

    return new_lat, new_lon

  def update_auto_turn(self, v_ego_kph, sm, x_turn_info, x_dist_to_turn, check_steer=False):
    turn_speed = self.autoTurnControlSpeedTurn
    if turn_speed > 0:
      turn_speed = max(turn_speed, TURN_CAP_MIN_KPH)   # steering stays on through the turn
    fork_speed = self.nRoadLimitSpeed
    toll_speed = 0 if self.useHiPass else fork_speed   # 0: no slowing down for a toll gate
    stop_speed = 1
    turn_dist_for_speed = self.autoTurnControlTurnEnd * turn_speed / 3.6 # 5
    fork_dist_for_speed = self.autoTurnControlTurnEnd * fork_speed / 3.6 # 5
    stop_dist_for_speed = 5
    start_fork_dist = np.interp(self.nRoadLimitSpeed, [30, 50, 100], [180, 220, 370])
    start_turn_dist = np.interp(self.nTBTNextRoadWidth, [5, 10], [43, 60])
    turn_info_mapping = {
        1: {"type": "turn left", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_fork_dist},
        2: {"type": "turn right", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_fork_dist},
        5: {"type": "straight", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_turn_dist},
        3: {"type": "fork left", "speed": fork_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
        4: {"type": "fork right", "speed": fork_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
        6: {"type": "straight", "speed": toll_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
        7: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
        8: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
    }

    default_mapping = {"type": "none", "speed": 0, "dist": 0, "start": 1000}

    mapping = turn_info_mapping.get(x_turn_info, default_mapping)

    atc_type = mapping["type"]
    atc_speed = mapping["speed"]
    atc_dist = mapping["dist"]
    atc_start_dist = mapping["start"]

    if x_dist_to_turn > atc_start_dist:
      atc_type += " prepare"
      if check_steer:
        self.atc_activate_count = min(0, self.atc_activate_count - 1)
    else:
      if check_steer:
        self.atc_activate_count = max(0, self.atc_activate_count + 1)
      if atc_type in ["turn left", "turn right"] and x_dist_to_turn > start_turn_dist:
        atc_type = "atc left" if atc_type == "turn left" else "atc right"

    if self.autoTurnMapChange > 0 and check_steer:
      #print(f"x_dist_to_turn: {x_dist_to_turn}, atc_start_dist: {atc_start_dist}")
      #print(f"atc_activate_count: {self.atc_activate_count}")
      if self.atc_activate_count == 2:
        self.carrotCmdIndex += 100
        self.carrotCmd = "DISPLAY";
        self.carrotArg = "MAP";
      elif self.atc_activate_count == -50:
        self.carrotCmdIndex += 100
        self.carrotCmd = "DISPLAY";
        self.carrotArg = "ROAD";

    if check_steer:
      if 0 <= x_dist_to_turn < atc_start_dist and atc_type in ["fork left", "fork right"]:
        if not self.atc_paused:
          steering_pressed = sm["carState"].steeringPressed
          steering_torque = sm["carState"].steeringTorque
          if steering_pressed and steering_torque < 0 and atc_type in ["fork left", "atc left"]:
            self.atc_paused = True
          elif steering_pressed and steering_torque > 0 and atc_type in ["fork right", "atc right"]:
            self.atc_paused = True
      else:
        self.atc_paused = False

      if self.atc_paused:
        atc_type += " canceled"

    atc_desired = 250
    if atc_speed > 0 and x_dist_to_turn > 0:
      decel = self.autoNaviSpeedDecelRate
      safe_sec = 2.0
      atc_desired = min(atc_desired, self.calculate_current_speed(x_dist_to_turn - atc_dist, atc_speed, safe_sec, decel))


    return atc_desired, atc_type, atc_speed, atc_dist

  def accepts_navigation(self, source):
    return self.navi_source == source

  def update_kisa(self, data):
    if not self.accepts_navigation(NAVI_SOURCE_NETWORK):
      return
    self.active_kisa_count = 100
    if "kisawazecurrentspd" in data:
      pass
    if "kisawazeroadspdlimit" in data:
      road_limit_speed = data["kisawazeroadspdlimit"]
      self.legacy_road_limit_received_at = time.monotonic()
      self.legacy_road_limit_kph = 0.0
      if road_limit_speed > 0:
        print(f"kisawazeroadspdlimit: {road_limit_speed} km/h")
        if not self.is_metric:
          road_limit_speed *= CV.MPH_TO_KPH
        self.nRoadLimitSpeed = road_limit_speed
        self.legacy_road_limit_kph = road_limit_speed
    if "kisawazealert" in data:
      pass
    if "kisawazeendalert" in data:
      pass
    if "kisawazeroadname" in data:
      print(f"kisawazeroadname: {data['kisawazeroadname']}")
      self.szPosRoadName = data["kisawazeroadname"]
    if "kisawazereportid" in data and "kisawazealertdist" in data:
      id_str = data["kisawazereportid"]
      dist_str = data["kisawazealertdist"].lower()
      import re
      match = re.search(r'(\d+)', dist_str)
      distance = int(match.group(1)) if match else 0
      if not self.is_metric:
        distance = int(distance * 0.3048)
      print(f"{id_str}: {distance} m")
      xSpdType = -1
      if 'camera' in id_str:
        xSpdType = 101    # 101: waze speed cam, 100: police
      elif 'police' in id_str:
        xSpdType = 100

      if xSpdType >= 0:
        self.xSpdLimit = self.nRoadLimitSpeed * self.autoNaviSpeedSafetyFactor if self.nRoadLimitSpeed > 0 else 0
        self.xSpdDist = distance
        self.xSpdType = xSpdType

  def update_navi(self, remote_ip, sm, pm, vturn_speed, coords, distances, route_speed, gps_service,
                  *, vturn_target=0.0, route_target=0.0, route_preview_speed=250.0, route_preview_target=0.0,
                  route_preview_curve=0):

    self.debugText = ""
    self.update_params()
    carrot_navi_active = self._update_carrot_navi(sm)
    if sm.alive['carState'] and sm.alive['selfdriveState']:
      CS = sm['carState']
      v_ego = CS.vEgo
      v_ego_kph = v_ego * 3.6
      distanceTraveled = sm['selfdriveState'].distanceTraveled
      delta_dist = distanceTraveled - self.totalDistance
      self.totalDistance = distanceTraveled
    else:
      v_ego = v_ego_kph = 0
      delta_dist = 0
      CS = None

    #self.bearing = self.nPosAngle #self._update_gps(v_ego, sm)
    self.bearing = self._update_gps(v_ego, sm, gps_service)

    self.xSpdDist = max(self.xSpdDist - delta_dist, -1000)
    self.xDistToTurn = self.xDistToTurn - delta_dist
    self.xDistToTurnNext = self.xDistToTurnNext - delta_dist
    self.active_count = max(self.active_count - 1, 0)
    self.active_sdi_count = max(self.active_sdi_count - 1, 0)
    self.active_kisa_count = max(self.active_kisa_count - 1, 0)
    navigation_source_changed = self._update_navigation_source()
    if not self.external_navigation_active and CS is not None and CS.speedLimit > 0:
      self.nRoadLimitSpeed = CS.speedLimit
    road_speed_limit_changed = self.nRoadLimitSpeed != self.nRoadLimitSpeed_last
    self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
    if self.active_kisa_count > 0:
      self.active_carrot = 2

    elif self.active_count > 0:
      self.active_carrot = 2 if self.active_sdi_count > 0 else 1
    else:
      self.active_carrot = 0
      # The lost phone's last guidance: a bump or school zone of the car's own navigation publishes navInstructionCarrot.
      self.nTBTDist = self.nTBTDistNext = self.nGoPosTime = 0
      self.szTBTMainText = self.szNearDirName = self.szFarDirName = ""

    limit_speed = 200
    road_limit_valid = self.carrot_navi_road_limit_valid if self.accepts_navigation(NAVI_SOURCE_NAVDY) else (
      not carrot_navi_active or self.carrot_navi_road_limit_valid)
    if self.autoRoadSpeedLimitOffset >= 0 and self.active_carrot>=2 and road_limit_valid:
      if self.nRoadLimitSpeed >= 30:
        road_speed_limit_offset = self.autoRoadSpeedLimitOffset
        if not self.is_metric:
          road_speed_limit_offset *= CV.KPH_TO_MPH
        limit_speed = self.nRoadLimitSpeed + road_speed_limit_offset

    if self.active_carrot <= 1:
      self.xSpdType = self.navType = self.xTurnInfo = self.xTurnInfoNext = -1
      self.nSdiType = self.nSdiBlockType = self.nSdiPlusBlockType = -1
      self.nTBTTurnType = self.nTBTTurnTypeNext = -1
      self.roadcate = 8
      self.nGoPosDist = 0

    rear_camera_speed, rear_camera_remaining = self._rear_camera_speed(CS, delta_dist)
    rear_camera_speed = self._camera_target_kph(rear_camera_speed, CS)
    camera_pass_speed, camera_pass_remaining_m, camera_pass_remaining_s = self._camera_pass_speed(CS, delta_dist)
    if self.xSpdType < 0 or (self.xSpdType not in [100,101] and self.xSpdDist <= 0) or (self.xSpdType in [100,101] and self.xSpdDist < -250):
      self.xSpdType = -1
      self.xSpdDist = self.xSpdLimit = 0
    if self.xTurnInfo < 0 or self.xDistToTurn < -50:
      if self.xDistToTurn > 0:
        self.xDistToTurn = 0
      self.xTurnInfo = -1
      self.xDistToTurnNext = 0
      self.xTurnInfoNext = -1
    self._apply_vehicle_navi_tbt(CS, delta_dist, sm=sm)
    model_route = self._publish_model_route(sm, pm)  # external navigation wins; stock-navi NOO activates only when no external route is connected

    now_mono = time.monotonic()
    sdi_speed = 250
    vehicle_camera_speed = 250
    vehicle_speed_camera_active = CS is not None and self._vehicle_speed_camera_enabled(CS)
    effective_bump_dist = self._effective_vehicle_bump_distance(CS, delta_dist, now_mono)
    vehicle_bump_active = effective_bump_dist > 0.0 and self._speed_bump_control_active(effective_bump_dist)
    vehicle_bump_speed = 250
    vehicle_school_zone_speed = 250
    vehicle_section_zone_speed = 250
    ### 과속카메라, 사고방지턱
    # The phone navigation itself, not Waze, which keeps active_carrot up on its own: legacy data, or a
    # 7714 connection even while its speed item is absent and nothing else is guided (free driving).
    navi_data_alive = self.active_count > 0 or self.carrot_navi_active
    # One read of the SDI the receiver thread writes, so this frame's sdi_speed and section agree.
    spd_type, spd_limit, spd_dist = self.xSpdType, self.xSpdLimit, self.xSpdDist
    if self.autoNaviSpeedCtrlMode <= 0 and spd_type not in (100, 101):
      # Speed control off. An SDI applied before the change stays while its source sends nothing new
      # (an unchanged 7714 or Navdy speed item), so it does not control this frame. It is kept, still
      # counted down, so turning the mode back on resumes it at its true distance.
      spd_type, spd_limit, spd_dist = -1, 0, 0
    legacy_sdi_active = (self.external_navigation_active and
                         spd_limit > 0 and (spd_dist > 0 or spd_type in [100, 101]) and
                         self.active_carrot > 0 and
                         (spd_type != 22 or self._speed_bump_control_active(spd_dist)))
    network_section_live = legacy_sdi_active and spd_type == 4
    if legacy_sdi_active:
      safe_sec = self.autoNaviSpeedBumpTime if spd_type == 22 else self.autoNaviSpeedCtrlEnd
      decel = self.autoNaviSpeedDecelRate
      sdi_limit = spd_limit if spd_type == 22 else self._camera_target_kph(spd_limit, CS)
      sdi_speed = min(sdi_speed, self.calculate_current_speed(spd_dist, sdi_limit, safe_sec, decel))
      self.active_carrot = 5 if spd_type == 22 else 3
      if spd_type == 4 or (spd_type in [100, 101] and spd_dist <= 0):
        sdi_speed = sdi_limit
        self.active_carrot = 4
    if vehicle_speed_camera_active:
      vehicle_camera_speed = self.calculate_current_speed(CS.speedLimitDistance,
                                                          self._camera_target_kph(CS.speedLimit * self.autoNaviSpeedSafetyFactor, CS),
                                                          self.autoNaviSpeedCtrlEnd,
                                                          self.autoNaviSpeedDecelRate)
      #self.active_carrot = 6

    if vehicle_bump_active:
      vehicle_bump_speed = self.calculate_current_speed(effective_bump_dist,
                                                        self.autoNaviSpeedBumpSpeed,
                                                        self.autoNaviSpeedBumpTime,
                                                        self.autoNaviSpeedDecelRate)
      self.active_carrot = 5

    if CS is not None:
      vehicle_school_zone_speed = self._vehicle_school_zone_speed(CS)
      if vehicle_school_zone_speed < 250:
        self.active_carrot = 6
      if self._vehicle_section_zone_enabled(CS):
        vehicle_section_zone_speed = self._camera_target_kph(CS.vehicleNaviSpeed * self.autoNaviSpeedSafetyFactor, CS)
        self.active_carrot = 4

    #print(f"sdi_speed: {sdi_speed}, vehicle_speed_camera_active: {vehicle_speed_camera_active}, xSpdType: {self.xSpdType}, xSpdDist: {self.xSpdDist}, active_carrot: {self.active_carrot}, v_ego_kph: {v_ego_kph}, nRoadLimitSpeed: {self.nRoadLimitSpeed}")
    ### TBT 속도제어
    atc_desired, self.atcType, self.atcSpeed, self.atcDist = self.update_auto_turn(v_ego*3.6, sm, self.xTurnInfo, self.xDistToTurn, True)
    atc_desired_next, _, atc_speed_next, _ = self.update_auto_turn(v_ego*3.6, sm, self.xTurnInfoNext, self.xDistToTurnNext, False)

    if self.nSdiType  >= 0: # or self.active_carrot > 0:
      pass
      # self.debugText = (
      #   f"Atc:{atc_desired:.1f}," +
      #   f"{self.xTurnInfo}:{self.xDistToTurn:.1f}, " +
      #   f"I({self.nTBTNextRoadWidth},{self.roadcate}) " +
      #   f"Atc2:{atc_desired_next:.1f}," +
      #   f"{self.xTurnInfoNext},{self.xDistToTurnNext:.1f}"
      # )
      #self.debugText = "" #f" {self.nSdiType}/{self.nSdiSpeedLimit}/{self.nSdiDist},BLOCK:{self.nSdiBlockType}/{self.nSdiBlockSpeed}/{self.nSdiBlockDist}, PLUS:{self.nSdiPlusType}/{self.nSdiPlusSpeedLimit}/{self.nSdiPlusDist}"
    #elif self.nGoPosDist > 0 and self.active_carrot > 1:
    #  self.debugText = " 목적지:{:.1f}km/{:.1f}분 남음".format(self.nGoPosDist/1000., self.nGoPosTime / 60)
    else:
      #self.debugText = ""
      pass

    if self.vehicle_navi_tbt_active or self.xTurnInfo >= 0 or self.external_navigation_active:
      self.last_atc_from_stock = self.vehicle_navi_tbt_active
    requires_long = bool(self.last_atc_from_stock and not self.vNaviAllowWithoutLong)
    recv_cc = sm.recv_time.get("carControl", 0.0) if hasattr(sm, "recv_time") else 0.0
    cc_fresh = (recv_cc <= 0.0) or (0.0 <= now_mono - recv_cc < 0.35)
    sm_valid = getattr(sm, "valid", None)
    sm_alive = getattr(sm, "alive", None)
    long_active = bool(
      requires_long and CS is not None and
      (sm_valid is None or sm_valid.get("carControl", False)) and (sm_alive is None or sm_alive.get("carControl", False)) and cc_fresh and
      sm["carControl"].longActive and
      (sm_valid is None or sm_valid.get("carState", False)) and (sm_alive is None or sm_alive.get("carState", False)) and
      not getattr(CS, "brakePressed", False)
    )
    held_only = bool(self.vehicle_navi_tbt_hold is not None)
    nav_blocked = bool(self.stock_turn_resume.blocked(
      now_mono, requires_long, long_active, self.xTurnInfo, self.xDistToTurn,
      float(getattr(CS, "steeringAngleDeg", 0.0)) if (CS is not None and long_active) else 0.0,
      held_only=held_only,
    ))

    if self.autoTurnControl not in [2, 3]:    # auto turn speed control
      atc_desired = atc_desired_next = 250

    if self.autoTurnControl not in [1,2]:    # auto turn control
      self.atcType = self._highway_atc_type(sm, CS, v_ego) if self.autoTurnControl == 4 else "none"
    elif nav_blocked:
      self.atcType = "none"


    rear_camera_holding = rear_camera_speed < 250 and rear_camera_speed <= sdi_speed
    sdi_speed = min(sdi_speed, rear_camera_speed)
    # Strictly below: while the camera's own SDI still caps the same speed, it is shown as that camera, not a hold.
    camera_pass_holding = camera_pass_speed < 250 and camera_pass_speed < sdi_speed
    sdi_speed = min(sdi_speed, camera_pass_speed)
    camera_holding = rear_camera_holding or camera_pass_holding
    if camera_holding:
      self.active_carrot = 3
    section_speed = self._navdy_section_speed(delta_dist)
    section_distance = self.navdy_section_effective_distance
    network_section_speed = self._network_section_speed(delta_dist, network_section_live, navi_data_alive)
    if network_section_speed < section_speed:
      section_speed, section_distance = network_section_speed, self.network_section_hold[1]
    section_selected = section_speed < 250 and section_speed <= sdi_speed
    if section_selected:
      self.active_carrot = 4
    # Named from the SDI this frame's sdi_speed was computed from, not a newer one the receiver thread just wrote
    # (Codex review 2026-12-21: a bump's speed could go out as a camera, or a camera's as a bump).
    sdi_source = ("cam" if camera_holding else "bump" if spd_type == 22 else "section" if spd_type == 4 else
                  "police" if spd_type == 100 else
                  "waze" if spd_type == 101 else "cam")
    # A camera not passed yet, merged into sdi_speed under a lower next item (a bump 22 m on, its hold 10 m short of
    # the camera): published on its own too, since E2E longitudinal control keeps only speed cameras (Codex review
    # 2026-12-21). Control (speed_n_sources) is unchanged.
    if rear_camera_speed <= camera_pass_speed:
      hidden_camera_speed, hidden_camera_remaining = rear_camera_speed, rear_camera_remaining
    else:
      hidden_camera_speed, hidden_camera_remaining = camera_pass_speed, camera_pass_remaining_m
    hidden_camera = (hidden_camera_speed < 250 and sdi_source != "cam" and
                     hidden_camera_speed >= sdi_speed)
    speed_n_sources = [
      (atc_desired, "atc"),
      (atc_desired_next, "atc2"),
      (sdi_speed, sdi_source),
      (vehicle_camera_speed, "hda"),
      (vehicle_bump_speed, "hda_bump"),
      (vehicle_school_zone_speed, "school"),
      (vehicle_section_zone_speed, "hda_section"),
      (limit_speed, "road"),
    ]
    if section_speed < 250:
      speed_n_sources.insert(0, (section_speed, "section"))
    if self.turnSpeedControlMode in [1,2]:
      speed_n_sources.append((max(abs(vturn_speed), self.autoCurveSpeedLowerLimit), "vturn"))
    # An intersection turn the model is steering into (blinker or ATC): not floored by the curve limit above, and
    # applied after the others (_apply_turn_cap), so it is not in speed_n_sources.
    turn_desire_speed = self._turn_desire_speed(sm)

    # vNAVI 순정 내비 커브 감속 & 분기 보조 (모드 1·2: OSM 분리, 모드 3: 실험적 동시 사용)
    vnavi_curve_speed = self._vehicle_navi_curve_speed(CS) if CS is not None else 250.0
    vnavi_curve_is_ramp = bool(CS is not None and vnavi_curve_speed < 250.0 and getattr(CS, "vehicleNaviCurveIsRamp", False))
    ramp_road_allowed = bool(CS is not None and (sm_valid is None or sm_valid.get("carState", False)) and getattr(CS, "vehicleNaviCurveRoadAllowed", False))
    ramp_post_exit_speed = self._update_ramp_post_exit_hold(
      CS, v_ego * 3.6, delta_dist, ramp_road_allowed, vnavi_curve_speed, vnavi_curve_is_ramp, now_mono,
    )
    if ramp_post_exit_speed < vnavi_curve_speed:
      vnavi_curve_speed = ramp_post_exit_speed
      vnavi_curve_is_ramp = True
    vnavi_junction_speed = self._vehicle_navi_junction_speed(CS) if CS is not None else 250.0
    vnavi_curve_active = vnavi_curve_speed < 250.0
    if vnavi_curve_active:
      speed_n_sources.append((vnavi_curve_speed, "hda_curve"))
      if self.active_carrot == 0:
        self.active_carrot = 6
    if vnavi_junction_speed < 250.0:
      speed_n_sources.append((vnavi_junction_speed, "atc"))
      if self.active_carrot == 0:
        self.active_carrot = 6
    # VNaviCurveControl == 1: vNAVI 커브가 활성일 때 OSM(route) 커브 감속 제외 (이중 감속·충돌 방지)
    # VNaviCurveControl == 2: vNAVI 커브 단독 모드 (OSM 커브 항상 제외)
    # VNaviCurveControl == 3: vNAVI + OSM 동시 사용 (실험) — 둘 다 켜고 매 순간 더 낮은 속도를 따름
    osm_curve_suppressed = (self.vNaviCurveControl == 2) or (self.vNaviCurveControl == 1 and vnavi_curve_active)

    # Navdy route preview (TMAP / Naver, 400 m ahead): a curve speed by the same physics as vturn, computed in
    # carrot_man only for TurnSpeedControlMode 2-4 in Navdy mode. Not scaled by MapTurnSpeedFactor, which belongs
    # to the turn-based route speed below.
    preview_route_active = (not osm_curve_suppressed and self.turnSpeedControlMode in [2, 3, 4]
                            and math.isfinite(route_preview_speed) and abs(route_preview_speed) < 250)
    if preview_route_active:
      speed_n_sources.append((max(abs(route_preview_speed), self.autoCurveSpeedLowerLimit), "route"))

    route_speed = max(route_speed * self.mapTurnSpeedFactor, self.autoCurveSpeedLowerLimit)
    if not osm_curve_suppressed:
      if self.turnSpeedControlMode == 2:
        if -500 < self.xDistToTurn < 500:
          speed_n_sources.append((route_speed, "route"))
      elif self.turnSpeedControlMode in [3, 4]:
        speed_n_sources.append((route_speed, "route"))
      #speed_n_sources.append((self.calculate_current_speed(dist, speed * self.mapTurnSpeedFactor, 0, 1.2), "route"))

    # This extra payload describes existing calculations; control still selects
    # the unchanged speed_n_sources below, including the existing gas override.
    display_targets = {}
    if self.autoTurnControl in [2, 3]:
      if 0 < self.atcSpeed < 200 and self.xDistToTurn > 0:
        display_targets['atc'] = self.atcSpeed
      if 0 < atc_speed_next < 200 and self.xDistToTurnNext > 0:
        display_targets['atc2'] = atc_speed_next
    if legacy_sdi_active or camera_holding:
      display_targets[sdi_source] = (rear_camera_speed if rear_camera_holding else
                                     camera_pass_speed if camera_pass_holding else spd_limit)
    if section_speed < 250:
      display_targets['section'] = section_speed
    if vehicle_speed_camera_active:
      display_targets['hda'] = CS.speedLimit * self.autoNaviSpeedSafetyFactor
    if vehicle_bump_active:
      display_targets['hda_bump'] = self.autoNaviSpeedBumpSpeed
    if vehicle_school_zone_speed < 250:
      display_targets['school'] = vehicle_school_zone_speed
    if vehicle_section_zone_speed < 250:
      display_targets['hda_section'] = vehicle_section_zone_speed
    if limit_speed < 200:
      display_targets['road'] = limit_speed
    display_targets['vturn'] = max(vturn_target, self.autoCurveSpeedLowerLimit) if vturn_target > 0 else 0.0
    if turn_desire_speed < 250:
      display_targets['turn'] = turn_desire_speed
    if vnavi_curve_active and CS is not None:
      display_targets['hda_curve'] = max(float(self.autoCurveSpeedLowerLimit),
                                         float(getattr(CS, "vehicleNaviCurveSpeed", 0.0)) * self.vNaviCurveSpeedFactor)
    display_targets['route'] = (0.0 if osm_curve_suppressed else
                                max(route_target * self.mapTurnSpeedFactor, self.autoCurveSpeedLowerLimit) if route_target > 0 else 0.0)
    if preview_route_active and route_preview_target > 0:
      display_targets['route'] = max(route_preview_target, self.autoCurveSpeedLowerLimit)
    display_distances = {'atc': self.xDistToTurn, 'atc2': self.xDistToTurnNext,
                         sdi_source: (rear_camera_remaining if rear_camera_holding else
                                      camera_pass_remaining_m if camera_pass_holding else max(0.0, spd_dist))}
    if section_speed < 250:
      display_distances['section'] = section_distance
    if CS is not None:
      display_distances.update(hda=CS.speedLimitDistance, hda_bump=CS.speedBumpDistance)
      if vnavi_curve_active:
        display_distances['hda_curve'] = float(getattr(CS, "vehicleNaviCurveDistance", -1.0))
    # Only while E2E drives (the badge shows the camera it slows for); ACC's badge and Navdy stay as they were
    # (Codex review 2026-12-21).
    hidden_camera_shown = hidden_camera and self._e2e_long(sm)
    if hidden_camera_shown:
      display_targets["cam"] = hidden_camera_speed
      display_distances["cam"] = hidden_camera_remaining
    display_candidates = deceleration_candidates(
      speed_n_sources + ([(turn_desire_speed, "turn")] if turn_desire_speed < 250 else []) +
      ([(hidden_camera_speed, "cam")] if hidden_camera_shown else []),
      display_targets, display_distances)
    e2e_cameras = speed_n_sources + ([(hidden_camera_speed, "cam")] if hidden_camera else [])

    desired_speed, source = min(speed_n_sources, key=lambda x: x[0])
    lowest_source = source   # what an accelerator floor this frame is taken against

    # The route preview stays the winning source across consecutive corners; an accelerator floor taken in one corner
    # must not carry into the next, as it would not for the vision curve (which goes to no limit between corners).
    if route_preview_curve != self.route_preview_curve:
      self.route_preview_curve = route_preview_curve
      if self.source_last == "route":
        self.gas_override_speed = 0

    e2e_floor = None
    if CS is None:
      self.gas_floor_vision = False
    else:
      gas_rising = CS.gasPressed and not self.speed_event_gas_pressed
      lowest = (desired_speed, source)
      desired_speed, source = self._apply_speed_source_gas_floor(
        CS, desired_speed, source, v_ego_kph, road_speed_limit_changed,
      )
      if source == "gas":
        e2e_floor = desired_speed
      # source_last is now this cycle's lowest source under the floor. The floor lifts the vision curve speed only when
      # a new press took it while that speed held the car (as before: the floor starts from the speed then, also over
      # a floor left from a press held into the vision curve, or on the cycle the source turned to it); not when it was
      # taken against a map curve, a limit or a turn, nor when a press held from then carries over to the vision speed.
      vision = min((item[0] for item in speed_n_sources if item[1] == "vturn"), default=250.0)
      if (gas_rising and self.source_last == "vturn" and vision < v_ego_kph and not CS.brakePressed
          and CS.vEgo >= 0.1 and vision <= 150):
        self.gas_override_speed = v_ego_kph
        self.gas_floor_vision = True
        desired_speed, source = (v_ego_kph, "gas") if lowest[0] < v_ego_kph else lowest
      elif self.gas_override_speed <= 0 or self.source_last != "vturn":
        self.gas_floor_vision = False
      if source == "gas":
        # Cameras and sections are never overridden by an accelerator floor, even when a lower curve or bump target
        # owned the cap when the pedal was pressed. Nor is the vision curve, but for the floor above: the camera sees
        # the curve the car is about to drive. 2026-12-20 16:01: a 1 s press 65 m before a ramp the map gave 43 km/h
        # held 54 through it while the vision speed fell to 45; the steering torque sat at its limit and the driver
        # braked.
        hard = [item for item in speed_n_sources if item[0] < 250 and (
          item[1] in ("cam", "section", "police") or (item[1] == "vturn" and not self.gas_floor_vision))]
        if hard:
          hard_speed, hard_source = min(hard, key=lambda x: x[0])
          if hard_speed < desired_speed:
            desired_speed, source = hard_speed, hard_source
      desired_speed, source = self._apply_turn_cap(CS, desired_speed, source, turn_desire_speed, v_ego_kph)

      self.debugText += f"route={route_speed:.1f}"#f"desired={desired_speed:.1f},{source},g={self.gas_override_speed:.0f}"

    left_spd_sec = 100
    left_tbt_sec = 100
    speed_countdown_rearmed = False
    turn_countdown_rearmed = False
    if self.autoNaviCountDownMode > 0:
      speed_countdown_distance = section_distance if section_selected else self._speed_countdown_distance(CS)
      left_spd_sec, self.speed_countdown_distance_last, speed_countdown_rearmed = self._countdown_channel(
        speed_countdown_distance, self.speed_countdown_distance_last, self.left_spd_sec, v_ego,
      )
      left_tbt_sec, self.turn_countdown_distance_last, turn_countdown_rearmed = self._countdown_channel(
        self.xDistToTurn, self.turn_countdown_distance_last, self.left_tbt_sec, v_ego,
      )
    else:
      self.speed_countdown_distance_last = 0.0
      self.turn_countdown_distance_last = 0.0

    self.left_spd_sec = left_spd_sec
    self.left_tbt_sec = left_tbt_sec

    left_sec = 100 if navigation_source_changed or speed_countdown_rearmed or turn_countdown_rearmed else min(left_spd_sec, left_tbt_sec)
    self._update_countdown_alert(left_sec, source, v_ego_kph)

    self._update_cmd()
    navdy_selected = self.accepts_navigation(NAVI_SOURCE_NAVDY)
    # Zero is unknown, not a speed target. Do not publish the last Navdy limit
    # after its own component expires while TBT or camera data is still fresh.
    published_road_limit = 0 if navdy_selected and not self.carrot_navi_road_limit_valid else int(self.nRoadLimitSpeed)
    msg = messaging.new_message('carrotMan')
    msg.valid = True
    msg.carrotMan.activeCarrot = self.active_carrot
    msg.carrotMan.nRoadLimitSpeed = published_road_limit
    msg.carrotMan.roadLimitSpeedValid = self._road_limit_speed_valid() and published_road_limit > 0
    msg.carrotMan.remote = remote_ip
    msg.carrotMan.externalNavigationSource = 'navdy' if navdy_selected else 'network'
    msg.carrotMan.externalNavigationActive = (
      self.carrot_navi_active and self.carrot_navi_has_control if navdy_selected else self.external_navigation_active)
    if msg.carrotMan.externalNavigationActive and msg.carrotMan.roadLimitSpeedValid:
      msg.carrotMan.currentHighwayMonoTime = self._current_highway_time(time.monotonic_ns())
    msg.carrotMan.routeTrafficTotalMeters = self.route_traffic_total
    msg.carrotMan.routeTrafficSegments = [{'endM': end, 'status': status} for end, status in self.route_traffic_segments]
    # the road pill's names: the phone's when it sends them, else the road (no debug text) and the goal Carrot's own
    # navigation reported
    goal_name = self.szGoalName if isinstance(self.szGoalName, str) and self.nGoPosDist > 0 else ""
    msg.carrotMan.routeRoadName = self.route_road_name or str(self.szPosRoadName or "")
    msg.carrotMan.routeDestinationName = self.route_destination_name or ("" if goal_name == "null" else goal_name)
    msg.carrotMan.xSpdType = 4 if section_selected else int(self.xSpdType)
    msg.carrotMan.xSpdLimit = int(section_speed if section_selected else self.xSpdLimit)
    msg.carrotMan.xSpdDist = int(section_distance if section_selected else self.xSpdDist)
    msg.carrotMan.xSpdCountDown = int(left_spd_sec)
    msg.carrotMan.xTurnInfo = int(self.xTurnInfo)
    # display only (the external HUD's turn icons): the coming maneuver's TMAP code, the next one's and the gap
    turn_type, next_type = int(self.nTBTTurnType), int(self.nTBTTurnTypeNext)
    msg.carrotMan.nTBTTurnType = turn_type if -1 <= turn_type < 2**31 else -1
    msg.carrotMan.nTBTTurnTypeNext = next_type if -1 <= next_type < 2**31 else -1
    msg.carrotMan.nTBTDistNext = max(0, min(int(self.nTBTDistNext), 2**31 - 1))
    # display only (the external HUD's sign): which sign is ahead, how far, its posted limit
    section = None
    if section_speed < 250 and section_distance > 0:
      factor = self.autoNaviSpeedSafetyFactor if 0.5 <= self.autoNaviSpeedSafetyFactor <= 1.5 else 1.0
      section = (int(round(section_speed / factor)), int(section_distance))
    msg.carrotMan.sdiType, msg.carrotMan.sdiDist, msg.carrotMan.sdiSpeedLimit = self._display_sign(section, section_selected)
    msg.carrotMan.xDistToTurn = int(self.xDistToTurn)
    msg.carrotMan.xTurnCountDown = int(left_tbt_sec)
    msg.carrotMan.atcType = self.atcType
    msg.carrotMan.vTurnSpeed = int(vturn_speed)
    msg.carrotMan.szPosRoadName = f"{self.szPosRoadName} {self.debugText}".strip()
    msg.carrotMan.szTBTMainText = self.szTBTMainText
    msg.carrotMan.desiredSpeed = int(desired_speed)
    msg.carrotMan.desiredSource = source
    msg.carrotMan.decelerationCandidates = display_candidates
    msg.carrotMan.speedCameraKph, msg.carrotMan.speedCameraSource = e2e_speed_camera_cap(
      e2e_cameras, e2e_floor, lowest_source)
    self._publish_lane_estimate(msg.carrotMan, CS, navdy_selected)
    vehicle_navi_active, vehicle_navi_speed, vehicle_navi_section_active = self._vehicle_navigation_display(CS)
    msg.carrotMan.vehicleNaviActive = vehicle_navi_active
    msg.carrotMan.vehicleNaviSpeed = vehicle_navi_speed
    msg.carrotMan.vehicleNaviSectionActive = vehicle_navi_section_active
    msg.carrotMan.vehicleNaviAvailable = bool(getattr(CS, "vehicleNaviAvailable", False))
    msg.carrotMan.vehicleNaviAtcRequiresLong = requires_long
    msg.carrotMan.vehicleNaviAtcBlocked = nav_blocked
    msg.carrotMan.carrotCmdIndex = int(self.carrotCmdIndex)
    msg.carrotMan.carrotCmd = self.carrotCmd
    msg.carrotMan.carrotArg = self.carrotArg
    msg.carrotMan.trafficState = self.traffic_state

    msg.carrotMan.xPosSpeed = float(v_ego_kph) #float(self.nPosSpeed)
    msg.carrotMan.xPosAngle = float(self.bearing)
    msg.carrotMan.xPosLat = float(self.vpPosPointLat)
    msg.carrotMan.positionFixMonoTime = max(0, int(self.last_calculate_gps_time * 1e9))
    msg.carrotMan.positionMonoTime = max(0, int(self.position_mono_time * 1e9))
    msg.carrotMan.positionSource = getattr(self, 'position_source', 'none')
    msg.carrotMan.positionHeadingValid = getattr(self, 'position_heading_valid', False)
    msg.carrotMan.xPosLon = float(self.vpPosPointLon)

    msg.carrotMan.nGoPosDist = self.nGoPosDist
    msg.carrotMan.nGoPosTime = self.nGoPosTime
    description_type = 4 if section_selected else 22 if self.xSpdType == 22 else self.nSdiType
    msg.carrotMan.szSdiDescr = self._get_sdi_descr(-1 if description_type == 0 and self.nSdiDist == 0 else description_type)
    if rear_camera_holding and source == "cam":
      label = {"ko": "후면단속 속도 유지", "en": "Rear camera speed hold", "zh": "后向测速限速保持"}.get(self.lang, "Rear camera speed hold")
      msg.carrotMan.szSdiDescr = f"{label} {math.ceil(rear_camera_remaining)}m"
    elif camera_pass_holding and source == "cam":
      label = {"ko": "과속카메라 통과 유지", "en": "Camera pass hold", "zh": "测速摄像头通过保持"}.get(self.lang, "Camera pass hold")
      if camera_pass_remaining_m > 0:
        msg.carrotMan.szSdiDescr = f"{label} {math.ceil(camera_pass_remaining_m)}m"
      else:
        unit = {"ko": "초", "zh": "秒"}.get(self.lang, "s")
        msg.carrotMan.szSdiDescr = f"{label} {math.ceil(camera_pass_remaining_s)}{unit}"

    #coords_str = ";".join([f"{x},{y}" for x, y in coords])
    coords_str = ";".join([f"{x:.2f},{y:.2f},{d:.2f}" for (x, y), d in zip(coords, distances, strict=False)])
    msg.carrotMan.naviPaths = coords_str

    msg.carrotMan.leftSec = int(self.carrot_left_sec)
    pm.send('carrotMan', msg)

    inst = messaging.new_message('navInstructionCarrot', valid=False)
    if self.active_carrot > 1 and self.active_kisa_count <= 0:
      inst.valid = True

      instruction = inst.navInstructionCarrot
      instruction.distanceRemaining = self.nGoPosDist
      instruction.timeRemaining = self.nGoPosTime
      instruction.speedLimit = published_road_limit / 3.6 if published_road_limit > 0 else 0
      instruction.maneuverDistance = float(self.nTBTDist)
      instruction.maneuverSecondaryText = self.szNearDirName
      if self.szFarDirName and len(self.szFarDirName):
        instruction.maneuverSecondaryText += "[{}]".format(self.szFarDirName)
      instruction.maneuverPrimaryText = self.szTBTMainText
      instruction.timeRemainingTypical = self.nGoPosTime

      navType, navModifier, xTurnInfo1 = "invalid", "", -1
      if self.nTBTTurnType in nav_type_mapping:
        navType, navModifier, xTurnInfo1 = nav_type_mapping[self.nTBTTurnType]
      navTypeNext, navModifierNext, xTurnInfoNext = "invalid", "", -1
      if self.nTBTTurnTypeNext in nav_type_mapping:
        navTypeNext, navModifierNext, xTurnInfoNext = nav_type_mapping[self.nTBTTurnTypeNext]

      instruction.maneuverType = navType
      instruction.maneuverModifier = navModifier

      maneuvers = []
      if self.nTBTTurnType >= 0:
        maneuver = {}
        maneuver['distance'] = float(self.xDistToTurn)
        maneuver['type'] = navType
        maneuver['modifier'] = navModifier
        maneuvers.append(maneuver)
        if self.nTBTDistNext >= self.nTBTDist:
          maneuver = {}
          maneuver['distance'] = float(self.nTBTDistNext)
          maneuver['type'] = navTypeNext
          maneuver['modifier'] = navModifierNext
          maneuvers.append(maneuver)

      instruction.allManeuvers = maneuvers

    self._stamp_model_instruction(inst, model_route, v_ego)
    pm.send('navInstructionCarrot', inst)

  def _stamp_model_instruction(self, inst, model_route, speed=0.):
    from openpilot.selfdrive.navigation.helpers import finite_number, guidance_speed, valhalla_type
    from openpilot.selfdrive.navigation.provenance import SAME_TURN, TBT_MAX_AGE, PassedInstruction

    speed = guidance_speed(speed)
    if self.accepts_navigation(NAVI_SOURCE_NAVDY):
      instruction = inst.navInstructionCarrot
      instruction.carrotRouteId = instruction.instructionMonoTime = instruction.distanceMonoTime = 0
      instruction.navigationSource = ''
      state = getattr(self, 'navdy_model_navigation', None)
      now = time.monotonic()
      if (state is not None and model_route.generation and model_route.source == 'navdy'
          and model_route.session == state.session and 0 <= now - state.observed < TBT_MAX_AGE
          and speed is not None):
        if state.distance < speed * (now - state.observed):
          instruction.navigationSource = PassedInstruction('navdy', model_route.generation, int(state.observed * 1e9), state.maneuver_type,
                                                           state.modifier, state.distance).text()
          return
        inst.valid = True
        instruction.carrotRouteId = model_route.generation
        instruction.navigationSource = 'navdy'
        instruction.instructionMonoTime = instruction.distanceMonoTime = int(state.observed * 1e9)
        instruction.allManeuvers = [{'distance': state.distance, 'type': state.maneuver_type, 'modifier': state.modifier}]
      return

    if not self._external_navigation_connected():
      if getattr(model_route, 'source', '') == 'vehicle-navi' and getattr(model_route, 'generation', 0) > 0:
        instruction = inst.navInstructionCarrot
        instruction.carrotRouteId = instruction.instructionMonoTime = instruction.distanceMonoTime = 0
        instruction.navigationSource = ''
        if speed is None or model_route.observed <= 0:
          return
        if getattr(self, 'vehicle_navi_tbt_active', False) and self.xTurnInfo > 0:
          nav_type, modifier = self._vehicle_navi_tbt_maneuver(getattr(self, 'vehicle_navi_tbt_display_type', 0), self.xTurnInfo)
          dist = float(self.xDistToTurn)
          label = self.szTBTMainText
          unsided = (self.xTurnInfo == 11)
        elif getattr(self, 'vehicle_navi_guidance', None) is not None:
          nav_type, modifier, dist, label = self.vehicle_navi_guidance
          unsided = False
        else:
          return
        if nav_type == 'invalid':
          return
        command = valhalla_type(nav_type, modifier)
        if dist < 0.0 and command is not None and command > 6:
          inst.valid = True
          instruction.navigationSource = PassedInstruction('vehicle-navi', model_route.generation, model_route.observed,
                                                           nav_type, modifier, 0.0).text()
          return
        inst.valid = True
        instruction.maneuverDistance = float(max(0.0, dist))
        instruction.maneuverPrimaryText = label
        instruction.maneuverType = nav_type
        instruction.maneuverModifier = modifier
        instruction.carrotRouteId = model_route.generation
        instruction.navigationSource = 'vehicle-navi'
        instruction.instructionMonoTime = instruction.distanceMonoTime = model_route.observed
        instruction.allManeuvers = [] if unsided else [{'distance': float(max(0.0, dist)), 'type': nav_type, 'modifier': modifier}]
      return
    instruction = inst.navInstructionCarrot
    instruction.carrotRouteId = instruction.instructionMonoTime = instruction.distanceMonoTime = 0
    instruction.navigationSource = ''
    if not inst.valid or not model_route.generation or speed is None:
      return
    now_ns = time.monotonic_ns()
    # Shared display/control fields can be updated by either network protocol.
    # Model inputs use immutable, independently timed observations instead.
    current = getattr(self, 'model_guidance_current', None)
    upcoming = getattr(self, 'model_guidance_next', None)
    # What the car has come up to, for the model that keeps to a turn. led: the current turn and the next one when that model was last led
    # on from the one to the other. The first does not come back when the second is over
    passed, gone, led = None, False, getattr(self, 'model_guidance_led', None)
    for item in (current, upcoming):
      if item is None:
        break
      source, session, observed, turn_type, distance = item
      if (source != model_route.source or session != model_route.session
          or observed <= 0 or observed < model_route.observed or now_ns < observed
          or not finite_number(distance) or distance < 0):
        break
      if now_ns - observed >= int(TBT_MAX_AGE * 1e9):
        if item is not current or (current, upcoming) != led:
          break
        gone = True  # the model is at the next one already
        continue
      maneuver_type, modifier, _ = nav_type_mapping.get(turn_type, ('invalid', '', -1))
      command = valhalla_type(maneuver_type, modifier)
      if command is None:
        break
      ahead = distance - speed * ((now_ns - observed) / 1e9)
      # The phone moves the next turn up to current, and says so before it drops the old one: they are the same turn then
      moved_up = item is upcoming and passed is not None and command == passed[1] and abs(ahead - passed[2]) < SAME_TURN
      if command <= 6 or ahead < 0:
        if passed is None or (command > 6 and not moved_up):  # the last turn that the car has come up to
          passed = item, command, ahead, PassedInstruction(source, model_route.generation, observed, maneuver_type, modifier, float(distance))
        continue
      if gone:
        return
      if item is upcoming and not moved_up:
        self.model_guidance_led = current, upcoming
      # The wire format has one clock for all maneuvers. Emit only the selected
      # model maneuver, with its own original distance; MapInput projects it.
      instruction.allManeuvers = [{'distance': float(distance), 'type': maneuver_type, 'modifier': modifier}]
      instruction.carrotRouteId = model_route.generation
      instruction.navigationSource = source
      instruction.instructionMonoTime = instruction.distanceMonoTime = observed
      return
    if passed is not None:
      if passed[0] is upcoming:
        self.model_guidance_led = current, upcoming
      elif led is not None and passed[0] == led[0]:
        return
      instruction.navigationSource = passed[3].text()

  def _publish_model_route(self, sm, pm):
    from openpilot.cereal import messaging
    from openpilot.selfdrive.navigation.provenance import EXTERNAL_SOURCES, VEHICLE_NAVI_SOURCE, SelectedRoute
    if not hasattr(self, 'model_routes'):
      self.model_routes = RoutePublication()
    self.navdy_model_navigation = None
    cs = sm['carState'] if (isinstance(sm, dict) and 'carState' in sm) else getattr(sm, 'carState', None)
    if cs is None and sm is not None and hasattr(sm, '__getitem__') and hasattr(sm, 'valid') and isinstance(sm.valid, dict) and 'carState' in sm.valid:
      cs = sm['carState']
    obs_ns = self._stock_noo_observation_ns(sm, cs)
    stock_ready = bool(obs_ns > 0 and (getattr(self, 'vehicle_navi_tbt_active', False) or
                                       getattr(self, 'vehicle_navi_guidance', None) is not None))
    if self.accepts_navigation(NAVI_SOURCE_NAVDY):
      state = self.navdy_navigation.model_read()
      self.navdy_model_navigation = state
      route_key = (state.identity, state.points) if state else None
      if route_key != getattr(self, 'navdy_model_route_key', None) or state is None:
        self.model_routes.offer('navdy', [{'latitude': lat, 'longitude': lon} for lat, lon in state.points] if state else (),
                                session=state.session if state else '', observed=int(state.observed * 1e9) if state else 0)
      self.navdy_model_route_key = route_key
      if state is not None or self.external_navigation_active or not stock_ready:
        if getattr(self, 'stock_noo_published_id', 0):
          self.model_routes.next_publish = 0.
        self.stock_noo_route_id = self.stock_noo_published_id = 0
        return self.model_routes.publish('navdy', pm)
      self.model_routes.choose('navdy')
    else:
      self.navdy_model_route_key = None
      navi = self.carrot_navi_control if self.carrot_navi_active else None
      if navi is not None:
        source = 'navdy' if self.accepts_navigation(NAVI_SOURCE_NAVDY) else 'network-v2'
        points = navi.route.polyline if navi.route.present and not navi.off_route else ()
        self.model_routes.offer(source, [{'latitude': lat, 'longitude': lon} for lat, lon in points],
                                session=navi.session_id, observed=navi.route.received_mono_time_ns)
      elif self.accepts_navigation(NAVI_SOURCE_NAVDY):
        source = 'navdy'
        self.model_routes.offer(source, ())
      else:
        # None without the phone itself: a route does not outlive it, and Waze or KISA data does not stand in for it.
        source = 'network-v1' if self.active_count > 0 else ''
      if source != '' or not stock_ready:
        if getattr(self, 'stock_noo_published_id', 0):
          self.model_routes.next_publish = 0.
        self.stock_noo_route_id = self.stock_noo_published_id = 0
        return self.model_routes.publish(source, pm)
      self.model_routes.choose('')
      if self.model_routes.holds(EXTERNAL_SOURCES):
        if getattr(self, 'stock_noo_published_id', 0):
          self.model_routes.next_publish = 0.
        self.stock_noo_route_id = self.stock_noo_published_id = 0
        return self.model_routes.publish(source, pm)
    if not getattr(self, 'stock_noo_route_id', 0):
      self.stock_noo_route_id = max(1, time.monotonic_ns())
    now = time.monotonic()
    if self.stock_noo_route_id != getattr(self, 'stock_noo_published_id', 0) or now >= getattr(self, 'stock_noo_next_publish', 0.0):
      msg = messaging.new_message('navRoute', valid=True)
      msg.navRoute.carrotRouteId = self.stock_noo_route_id
      msg.navRoute.navigationSource = VEHICLE_NAVI_SOURCE
      msg.navRoute.coordinates = []
      pm.send('navRoute', msg)
      self.stock_noo_published_id = self.stock_noo_route_id
      self.stock_noo_next_publish = now + 2.
    return SelectedRoute(VEHICLE_NAVI_SOURCE, self.stock_noo_route_id, obs_ns)

  def set_time(self, epoch_time, timezone):
    import datetime
    new_time = datetime.datetime.utcfromtimestamp(epoch_time)
    diff = datetime.datetime.utcnow() - new_time
    close = abs(diff) < datetime.timedelta(seconds=10)
    if close and not LOCALTIME_PATH.is_symlink() and LOCALTIME_PATH.is_file() and LOCALTIME_PATH.stat().st_size:
      return

    if not apply_timezone(timezone, "app", self.params):
      return
    if close:
      return

    try:
      subprocess.run(f"TZ=UTC date -s '{new_time}'", shell=True, check=True)
      #subprocess.run()
    except subprocess.CalledProcessError:
      print("timed.failed_setting_time")

  def update(self, json, *, source=NAVI_SOURCE_NETWORK, sender=''):
    """sender: the phone's address, which its route is known by as well."""
    def _i(v, default=0):
      return default if v is None else int(v)
    def _f(v, default=0.0):
      return default if v is None else float(v)  
    def _s(v, default=""):
      return default if v is None else str(v)  
    if json is None:
      return
    selected = self.accepts_navigation(source)
    guides = selected and any(key in json for key in ('nRoadLimitSpeed', 'nTBTTurnType', 'goalPosX'))
    if guides and source == NAVI_SOURCE_NETWORK and not self.model_routes.heard(sender):
      selected = guides = False  # another phone guides on its route
    if not selected:
      # UDP also carries clock sync, phone GPS and non-navigation commands.
      # Do not let those packets refresh the selected navigation heartbeat.
      json = {key: value for key, value in json.items() if key in (
        "carrotIndex", "epochTime", "timezone", "carrotCmd", "carrotArg",
        "latitude", "longitude", "heading", "accuracy", "gps_speed",
      )}
      if json.get("carrotCmd") == "DETECT":
        json.pop("carrotCmd", None)
        json.pop("carrotArg", None)
      if not json:
        return
    if "carrotIndex" in json:
      self.carrotIndex = int(json.get("carrotIndex") or self.carrotIndex + 1)

    #print(json)
    if self.carrotIndex % 60 == 0 and "epochTime" in json:
      epoch = json.get("epochTime")
      if epoch is not None:
        # op는 ntp를 사용하기때문에... 필요없는 루틴으로 보임.
        timezone_remote = json.get("timezone", "Asia/Seoul")

        if not PC:
          self.set_time(int(epoch), timezone_remote)

    if "carrotCmd" in json:
      #print(json.get("carrotCmd"), json.get("carrotArg"))
      self.carrotCmdIndex = self.carrotIndex
      self.carrotCmd = json.get("carrotCmd")
      self.carrotArg = json.get("carrotArg")
      print(f"carrotCmd = {self.carrotCmd}, {self.carrotArg}")

    if guides:
      self.active_count = 80
    now = time.monotonic()

    if "goalPosX" in json:
      gx = json.get("goalPosX")
      gy = json.get("goalPosY")
      if gx is not None and gy is not None:
        self.goalPosX = float(json.get("goalPosX", self.goalPosX))
        self.goalPosY = float(json.get("goalPosY", self.goalPosY))
        self.szGoalName = json.get("szGoalName", self.szGoalName)

    if "roadcate" in json and "nRoadLimitSpeed" not in json:
      # A partial update can invalidate, but never certify, the previous link.
      self.legacy_highway_ns = 0
    if "nRoadLimitSpeed" in json:
      # Legacy TMAP's roadcate is the current link. Never promote the
      # speed-bump logic's implicit zero, or a packet from a competing source.
      category = json.get("roadcate")
      self.legacy_highway_ns = (round(now * 1e9) if source == NAVI_SOURCE_NETWORK and not self.carrot_navi_active
                                and type(category) is int and category in (0, 1) else 0)
      self.model_guidance_current = self.model_guidance_next = None
      #print(json)
      self.active_sdi_count = self.active_sdi_count_max
      ### roadLimitSpeed
      nRoadLimitSpeed = int(json.get("nRoadLimitSpeed", 20))
      self.legacy_road_limit_received_at = now
      self.legacy_road_limit_kph = 0.0
      if nRoadLimitSpeed > 0:
        if nRoadLimitSpeed > 200:
          nRoadLimitSpeed = (nRoadLimitSpeed - 20) / 10
        elif nRoadLimitSpeed == 120:
          nRoadLimitSpeed = 115 # 120 -> 115 fix bug
        self.legacy_road_limit_kph = nRoadLimitSpeed
      else:
        nRoadLimitSpeed = 30
      #self.nRoadLimitSpeed = nRoadLimitSpeed
      if self.nRoadLimitSpeed != nRoadLimitSpeed:
        self.nRoadLimitSpeed_counter += 1
        if self.nRoadLimitSpeed_counter > 5:
          self.nRoadLimitSpeed = nRoadLimitSpeed
      else:
        self.nRoadLimitSpeed_counter = 0

      ### SDI
      self.nSdiType = _i(json.get("nSdiType"), -1)
      self.nSdiSpeedLimit = _i(json.get("nSdiSpeedLimit"), 0)
      self.nSdiSection = _i(json.get("nSdiSection"), -1)
      self.nSdiDist = _i(json.get("nSdiDist"), -1)
      self.nSdiBlockType = _i(json.get("nSdiBlockType"), -1)
      self.nSdiBlockSpeed = _i(json.get("nSdiBlockSpeed"), 0)
      self.nSdiBlockDist = _i(json.get("nSdiBlockDist"), 0)
      # Record for the network section hold, built from this packet's own fields and published in one
      # assignment before its SDI is applied. The hold never reads a section from xSpd*: update_navi
      # decrements xSpdDist in place, which can overwrite a packet's distance under the race.
      block_dist = _i(json.get("nSdiBlockDist"), 0) if json.get("nSdiBlockDist") is not None else None
      section = None
      if (self.nSdiBlockType in (2, 3) and block_dist is not None and block_dist > 0 and self.nSdiSpeedLimit > 0
          and self.nSdiType in SDI_SPEED_TYPES and self.autoNaviSpeedCtrlMode > 0):  # as _update_sdi
        section = (self.nSdiSpeedLimit * self.autoNaviSpeedSafetyFactor, block_dist)
      counter = self._network_report_counter = getattr(self, '_network_report_counter', 0) + 1
      if self.nSdiBlockType == 3 and block_dist is not None and block_dist <= 0:
        # An explicit end. A missing distance also parses to 0 above, and the end block may carry no
        # speed limit. It stands until a section is reported again, whatever packets come between.
        self._network_last_section = None
      elif section is not None:
        self._network_last_section = (counter, section[0], section[1])
      self.network_section_report = (counter, getattr(self, '_network_last_section', None))

      self.nSdiPlusType = _i(json.get("nSdiPlusType"), -1)
      self.nSdiPlusSpeedLimit = _i(json.get("nSdiPlusSpeedLimit"), 0)
      self.nSdiPlusDist = _i(json.get("nSdiPlusDist"), 0)
      self.nSdiPlusBlockType = _i(json.get("nSdiPlusBlockType"), -1)
      self.nSdiPlusBlockSpeed = _i(json.get("nSdiPlusBlockSpeed"), 0)
      self.nSdiPlusBlockDist = _i(json.get("nSdiPlusBlockDist"), 0)
      self.roadcate = _i(json.get("roadcate"), 0)

      ## GuidePoint
      self.nTBTDist = int(json.get("nTBTDist", 0))
      self.nTBTTurnType = int(json.get("nTBTTurnType", -1))
      self.szTBTMainText = _s(json.get("szTBTMainText"))
      self.szNearDirName = _s(json.get("szNearDirName"))
      self.szFarDirName = _s(json.get("szFarDirName"))

      self.nTBTNextRoadWidth = int(json.get("nTBTNextRoadWidth", 0))
      self.nTBTDistNext = int(json.get("nTBTDistNext", 0))
      self.nTBTTurnTypeNext = int(json.get("nTBTTurnTypeNext", -1))
      self.szTBTMainTextNext = json.get("szTBTMainText", "")

      self.nGoPosDist = int(json.get("nGoPosDist", 0))
      self.nGoPosTime = int(json.get("nGoPosTime", 0))
      self.szPosRoadName = _s(json.get("szPosRoadName"))
      if self.szPosRoadName == "null":
        self.szPosRoadName = ""

      self.vpPosPointLatNavi = float(json.get("vpPosPointLat", 0.0))
      self.vpPosPointLonNavi = float(json.get("vpPosPointLon", 0.0))
      if self.vpPosPointLatNavi != 0.0:
        self.last_update_gps_time_navi = self.last_calculate_gps_time = now
        self.nPosAngle = float(json.get("nPosAngle", self.nPosAngle))
        self._gps_sources().put('external_navi', self.vpPosPointLatNavi, self.vpPosPointLonNavi,
                                _f(json.get('nPosAngle'), math.nan), _f(json.get('nPosSpeed'), 0) / 3.6, now)
      else:
        self._gps_sources().remove('external_navi')

      self.nPosSpeed = float(json.get("nPosSpeed", self.nPosSpeed))
      self._update_tbt()
      self._update_sdi()
      source_name = 'network-v1' if source == NAVI_SOURCE_NETWORK else 'navdy'
      observed = int(now * 1e9)
      self.model_guidance_current = (source_name, sender, observed, int(json.get('nTBTTurnType', -1)),
                                     int(json.get('nTBTDist', 0)))
      self.model_guidance_next = (source_name, sender, observed, int(json.get('nTBTTurnTypeNext', -1)),
                                  int(json.get('nTBTDistNext', 0)))
      print(
        f"sdi = {self.nSdiType}, {self.nSdiSpeedLimit}, {self.nSdiPlusType}, " +
        f"tbt = {self.nTBTTurnType}, {self.nTBTDist}, " +
        f"next = {self.nTBTTurnTypeNext}, {self.nTBTDistNext}"
      )
      #print(json)
    else:
      #print(json)
      pass

    # 3초간 navi 데이터가 없으면, phone gps로 업데이트
    if "latitude" in json:
      self.phone_latitude = _f(json.get("latitude"), math.nan)
      self.phone_longitude = _f(json.get("longitude"), math.nan)
      self.nPosAnglePhone = _f(json.get("heading"), math.nan)
      self.phone_gps_accuracy = _f(json.get("accuracy"), math.nan)
      if math.isfinite(self.phone_gps_accuracy) and 0 <= self.phone_gps_accuracy <= 30:
        self.last_update_gps_time_phone = now
        self._gps_sources().put('phone', self.phone_latitude, self.phone_longitude, self.nPosAnglePhone,
                                _f(json.get('gps_speed'), 0) / 3.6, now)
      else:
        self._gps_sources().remove('phone')


import traceback

def main():
  print("CarrotManager Started")
  #print("Carrot GitBranch = {}, {}".format(Params().get("GitBranch"), Params().get("GitCommitDate")))
  # 延迟导入，避免与 carrot_man 中导入 CarrotServ 的循环依赖
  from openpilot.selfdrive.carrot.carrot_man import CarrotMan
  carrot_man = CarrotMan()

  print(f"CarrotMan {carrot_man}")
  threading.Thread(target=carrot_man.kisa_app_thread).start()
  while True:
    try:
      carrot_man.carrot_man_thread()
    except Exception as e:
      print(f"carrot_man error...: {e}")
      traceback.print_exc()
      time.sleep(10)


if __name__ == "__main__":
  main()
