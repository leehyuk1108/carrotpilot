#!/usr/bin/env python3
import json
import math
import os
import time

import openpilot.cereal.messaging as messaging

from openpilot.cereal import car, log

from openpilot.common.control_io import ControlIO, Tuning
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.runtime_diagnostics import RuntimeDiagnostics
from opendbc.can.native import BACKEND as CAN_BACKEND
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car
from opendbc.car.gm.values import CAR as GM_CAR
from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR, HyundaiFlags
from opendbc.car.interfaces import CarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.alternative_experience import get_alternative_experience
from openpilot.selfdrive.car.card_diagnostics import invalid_can_messages, report_card_stages, should_log_card_diagnostics
from openpilot.selfdrive.car.controls_swap_bridge import ControlsSwapBridge, inactive_control
from openpilot.selfdrive.car.cruise import ALWAYS_LATERAL_PARAM, VCruiseCarrot
from openpilot.selfdrive.car.car_specific import MockCarState
from openpilot.selfdrive.car.openpilot_toggle import CruiseMainOpenpilotToggle
from openpilot.selfdrive.car.stock_lane_markings import ElantraStockLaneMarkings, TraverseStockLaneMarkings, UNKNOWN_LANES, lane_boottime_ns
from openpilot.selfdrive.car.outside_air_temp import ElantraOutsideAirTemp, TraverseOutsideAirTemp
from openpilot.selfdrive.car.ambient_light import TraverseAmbientLight, TraverseCameraLights
from openpilot.selfdrive.car.lane_context import TraverseLaneContext, clear_lane_context, fill_lane_context
from openpilot.selfdrive.car.vehicle_care import RPM_KEY, ElantraVehicleCare, MalibuVehicleCare, TraverseVehicleCare, \
  clear_vehicle_care, fill_vehicle_care
from openpilot.selfdrive.car.blindspot_approach import TraverseBlindspotApproach, fill_blindspot_approach
from openpilot.selfdrive.car.auto_hold_session import AutoHoldSessionTracker, fill_auto_hold_session
from openpilot.selfdrive.car.hazard_lights import TraverseHazardLights
from openpilot.selfdrive.car.elantra_lamps import ElantraLamps
from openpilot.selfdrive.car.transmission_gear import fill_transmission_gear, gm_transmission_gear, hyundai_transmission_gear
from openpilot.selfdrive.controls.lib.lateral_readiness import LateralStartupGate
from openpilot.selfdrive.carrot.xiaoge.xiaoge_vision import (
  XiaogeVisionResult,
  apply_xiaoge_vision_result,
  parse_xiaoge_vision_payload,
  xiaoge_blindspot_vision,
)

REPLAY = "REPLAY" in os.environ
XIAOGE_LANE_ERROR_LOG_INTERVAL_NS = 5_000_000_000
XIAOGE_SOURCE_HEARTBEAT_NS = 1_000_000_000

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


class Car:
  CI: CarInterfaceBase
  CP: car.CarParams

  def __init__(self, CI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    # deviceState: card follows the drive by its start time, for this drive's Always Lateral (cruise.py _sync_always_lateral_drive)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents', 'carrotMan', 'longitudinalPlan',
                                   'radarState', 'modelV2', 'drivingModelData', 'customReservedRawData0',
                                   'liveParameters', 'livePose', 'selfdriveState', 'lateralPlan', 'controlsState',
                                   'deviceState'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'customReservedRawData1'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.initialized_prev = False
    self.controls_swap_bridge = ControlsSwapBridge()
    self.lateral_startup = LateralStartupGate()
    self.cruise_main_toggle = CruiseMainOpenpilotToggle(ButtonType.mainCruise)

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = True #self.params.get_bool("IsReleaseBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")
      num_pandas = len(messaging.recv_one_retry(self.sm.sock['pandaStates']).pandaStates)

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, num_pandas, cached_params)
      self.CP = self.CI.CP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True)
    else:
      self.CI, self.CP = CI, CI.CP

    self.CP.alternativeExperience = get_alternative_experience(self.params.get_bool("DisengageOnAccelerator"))
    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp)

    # manager clears CarParams at manager start and on the onroad transition, and card writes it below before its loop:
    # finding it means an earlier card of this drive reached its loop (Always Lateral, cruise.py)
    card_restarted = self.params.get("CarParams") is not None

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes)
    self.params.put_nonblocking("CarParamsCache", cp_bytes)
    self.params.put_nonblocking("CarParamsPersistent", cp_bytes)

    self.mock_carstate = MockCarState()
    self.v_cruise_helper = VCruiseCarrot(self.CP, card_restarted) #VCruiseHelper(self.CP)

    self.is_metric = self.params.get_bool("IsMetric")
    self.experimental_mode = self.params.get_bool("ExperimentalMode")

    #self.t1 = time.monotonic()
    #self.t2 = self.t1
    #self.t3 = self.t2
    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)
    self.card_diag_recv_ns = 0
    self.card_diag_prev_recv_ns = 0
    self.report_stages = report_card_stages
    self.card_diag_frames = 0
    self.card_diag_loop_max_us = 0
    self.card_diag_process_max_us = 0
    self.card_diag_slow_loop = 0
    self.card_diag_slow_process = 0
    self.card_diag_can_timeouts = 0
    self.can_parser_result = None  # None: also clears what a card before this one left
    self.xiaoge_vision_result: XiaogeVisionResult | None = None
    self.stock_lane_markings = TraverseStockLaneMarkings() if self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE else None
    self.display_lane_markings = ElantraStockLaneMarkings() if self.CP.carFingerprint == HYUNDAI_CAR.HYUNDAI_ELANTRA else None
    self.outside_air_temp = TraverseOutsideAirTemp() if self.CP.carFingerprint in \
      (GM_CAR.CHEVROLET_TRAVERSE, GM_CAR.CHEVROLET_MALIBU_ASCM) else \
      ElantraOutsideAirTemp() if self.CP.carFingerprint == HYUNDAI_CAR.HYUNDAI_ELANTRA else None
    self.ambient_light = TraverseAmbientLight() if self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE else None
    self.camera_lights = TraverseCameraLights() if self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE else None
    self.vehicle_care = TraverseVehicleCare() if self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE else \
      MalibuVehicleCare() if self.CP.carFingerprint == GM_CAR.CHEVROLET_MALIBU_ASCM else \
      ElantraVehicleCare() if self.CP.carFingerprint == HYUNDAI_CAR.HYUNDAI_ELANTRA else None
    self.blindspot_approach = TraverseBlindspotApproach() if self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE else None
    # A Hyundai or Kia with CAN FD tells its gear in carState.gearStep.
    self.transmission_gear = gm_transmission_gear() if self.CP.brand == 'gm' else \
      hyundai_transmission_gear() if self.CP.brand == 'hyundai' and not self.CP.flags & HyundaiFlags.CANFD else None
    self.auto_hold_session = AutoHoldSessionTracker() if self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE else None
    # Every GM: the four-byte 0x140 (Traverse, Bolt) carries the hazard switch and lamps; any other length (Malibu's three
    # bytes, unchecked eight-byte ones) is ignored, so the lamps stay unknown there (hazard_lights.FRAME_LEN).
    # The Elantra AD has them in other frames (elantra_lamps.py).
    self.hazard_lights = TraverseHazardLights() if self.CP.brand == 'gm' else \
      ElantraLamps() if self.CP.carFingerprint == HYUNDAI_CAR.HYUNDAI_ELANTRA else None
    self.lane_context = TraverseLaneContext() if self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE else None
    self.xiaoge_blindspot_sources = (False, False, False, False)
    self.xiaoge_blindspot_sources_published = None
    self.xiaoge_blindspot_sources_published_ns = 0
    self.xiaoge_vision_error_log_at_ns = 0
    self.card_diag_stage_names = ('decode', 'ci_update', 'sm_update', 'vision', 'state_tail',
                                  'state_total', 'publish', 'apply', 'sendcan', 'total')
    self.card_diag_stage_current = dict.fromkeys(self.card_diag_stage_names, 0)
    self.card_diag_stage_sum_us = dict.fromkeys(self.card_diag_stage_names, 0)
    self.card_diag_stage_max_us = dict.fromkeys(self.card_diag_stage_names, 0)
    self.runtime_diagnostics = RuntimeDiagnostics('card', cloudlog.event)

  def state_update(self) -> car.CarState:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    recv_ns = time.monotonic_ns()
    if self.card_diag_prev_recv_ns != 0:
      loop_us = (recv_ns - self.card_diag_prev_recv_ns) // 1000
      self.card_diag_loop_max_us = max(self.card_diag_loop_max_us, loop_us)
      self.card_diag_slow_loop += loop_us > 12000
    self.card_diag_prev_recv_ns = recv_ns
    self.card_diag_recv_ns = recv_ns
    can_list = can_capnp_to_list(can_strs)
    decode_done_ns = time.monotonic_ns()

    # Update carState from CAN
    # joongyu01/speedcam: camera skips and section unlock (+ / gas tap) apply only while engaged,
    # and a section unlocks only when the set speed is above its cap.
    self.CI.CS.speedcam_engaged = self.sm['carControl'].enabled
    self.CI.CS.speedcam_v_cruise = self.v_cruise_helper.v_cruise_kph
    CS = self.CI.update(can_list)
    if self.CP.brand == 'mock':
      CS = self.mock_carstate.update(CS)
    ci_done_ns = time.monotonic_ns()
    if self.CP.brand == 'hyundai':
      # canError alert text2 (events.car_parser_result) names the timed-out messages
      can_result = "" if CS.canValid else invalid_can_messages(self.CI.can_parsers.values())
      if can_result != self.can_parser_result:
        self.can_parser_result = can_result
        self.params.put_nonblocking("CanParserResult", can_result)

    self.sm.update(0)
    sm_done_ns = time.monotonic_ns()
    if self.sm.updated['customReservedRawData0']:
      try:
        self.xiaoge_vision_result = parse_xiaoge_vision_payload(bytes(self.sm['customReservedRawData0']))
      except (UnicodeDecodeError, ValueError, TypeError) as error:
        self.xiaoge_vision_result = None
        if sm_done_ns - self.xiaoge_vision_error_log_at_ns >= XIAOGE_LANE_ERROR_LOG_INTERVAL_NS:
          cloudlog.warning(f"invalid Xiaoge vision payload: {error}")
          self.xiaoge_vision_error_log_at_ns = sm_done_ns
    left_oem, right_oem = bool(CS.leftBlindspot), bool(CS.rightBlindspot)
    left_vision, right_vision = xiaoge_blindspot_vision(self.xiaoge_vision_result, sm_done_ns)
    self.xiaoge_blindspot_sources = (left_oem, right_oem, left_vision, right_vision)
    CS.leftBlindspotOem = left_oem
    CS.rightBlindspotOem = right_oem
    CS.leftBlindspotOnnx = left_vision
    CS.rightBlindspotOnnx = right_vision
    CS.blindspotSplitSourcesValid = True
    apply_xiaoge_vision_result(CS, self.xiaoge_vision_result, sm_done_ns)
    if self.stock_lane_markings is not None:
      publisher_ns = lane_boottime_ns()
      input_ns = can_list[-1][0] if REPLAY and can_list else publisher_ns
      lane_codes = self.stock_lane_markings.update(can_list, input_ns)
      stock = CS.stockLaneMarkings
      stock.supported = True
      stock.left, stock.right = lane_codes if CS.canValid and not CS.canTimeout else UNKNOWN_LANES
      if (stock.left, stock.right) != UNKNOWN_LANES:
        # In replay, preserve CAN sample age in the current publisher clock.
        stock.sampleMonoTime = self.stock_lane_markings.publisher_sample_ns(input_ns, publisher_ns)
      left_k, right_k = self.stock_lane_markings.curvatures(input_ns)
      can_ok = CS.canValid and not CS.canTimeout
      stock.leftCurvatureValid = can_ok and math.isfinite(left_k)
      stock.rightCurvatureValid = can_ok and math.isfinite(right_k)
      stock.leftCurvature = left_k if stock.leftCurvatureValid else 0.0
      stock.rightCurvature = right_k if stock.rightCurvatureValid else 0.0
      left_ns, right_ns = self.stock_lane_markings.curvature_publisher_ns(input_ns, publisher_ns)
      stock.leftCurvatureMonoTime = left_ns if stock.leftCurvatureValid else 0
      stock.rightCurvatureMonoTime = right_ns if stock.rightCurvatureValid else 0
    if self.display_lane_markings is not None:
      try:
        codes = self.display_lane_markings.update(can_list, can_list[-1][0] if REPLAY and can_list else lane_boottime_ns())
        stock = CS.stockLaneMarkings
        stock.displayOnly = codes is not None and CS.canValid and not CS.canTimeout
        stock.left, stock.right = codes if stock.displayOnly else UNKNOWN_LANES
      except Exception:
        # Display-only field: never let it stop card. Log once, then stop decoding.
        cloudlog.exception("display lane markings decode failed; disabled for this card run")
        self.display_lane_markings = None
        CS.stockLaneMarkings.displayOnly = False
    if self.outside_air_temp is not None:
      oat_now_ns = can_list[-1][0] if REPLAY and can_list else lane_boottime_ns()
      celsius = self.outside_air_temp.update(can_list, oat_now_ns)
      oat = CS.outsideAirTemp
      oat.valid = celsius is not None and CS.canValid and not CS.canTimeout
      oat.celsius = celsius if oat.valid else 0.0
    if self.ambient_light is not None:
      try:
        light_now_ns = can_list[-1][0] if REPLAY and can_list else lane_boottime_ns()
        dark = self.ambient_light.update(can_list, light_now_ns)
        lights = self.camera_lights.update(can_list, light_now_ns) if self.camera_lights is not None else None
        light = CS.ambientLight
        can_ok = CS.canValid and not CS.canTimeout
        light.valid = dark is not None and can_ok
        light.dark = bool(dark) if light.valid else False
        light.cameraValid = lights is not None and can_ok
        light.cameraLights = lights if light.cameraValid else 0
      except Exception:
        # Display-only field: never let it stop card. Log once, then stop decoding.
        cloudlog.exception("ambient light decode failed; disabled for this card run")
        self.ambient_light = None
        self.camera_lights = None
        try:
          CS.ambientLight.valid = False
          CS.ambientLight.cameraValid = False
        except Exception:
          pass
    if self.vehicle_care is not None:
      try:
        care_now_ns = can_list[-1][0] if REPLAY and can_list else lane_boottime_ns()
        care_values = self.vehicle_care.update(can_list, care_now_ns)
        fill_vehicle_care(CS.vehicleCare, care_values, CS.canValid and not CS.canTimeout)
        if RPM_KEY in care_values:   # the Elantra: Hyundai's carState does not read it
          CS.engineRpm = care_values[RPM_KEY] if CS.canValid and not CS.canTimeout else 0.0
      except Exception:
        # Display/report-only field: never let it stop card. Log once, then stop decoding.
        cloudlog.exception("vehicle care decode failed; disabled for this card run")
        self.vehicle_care = None
        try:
          clear_vehicle_care(CS.vehicleCare)
        except Exception:
          pass
    if self.hazard_lights is not None:
      try:
        hazard_now_ns = can_list[-1][0] if REPLAY and can_list else lane_boottime_ns()
        can_ok = CS.canValid and not CS.canTimeout
        CS.hazardLights = bool(self.hazard_lights.update(can_list, hazard_now_ns)) and can_ok
        # Brake lamp from the same 0x140 frame (display only: Navdy deceleration dot colour, web live view).
        brake_lights = self.hazard_lights.brake_lights if can_ok else None
        CS.brakeLightsValid = brake_lights is not None
        CS.brakeLights = bool(brake_lights)
        # Tail lamps and beams from the same frame (display only: the cluster's own car).
        lamps = self.hazard_lights.exterior_lamps if can_ok else None
        CS.exteriorLamps.valid = lamps is not None
        if lamps is not None:
          CS.exteriorLamps.parkingLights, CS.exteriorLamps.lowBeam, CS.exteriorLamps.highBeam = lamps
      except Exception:
        # Display-only field: never let it stop card. Log once, then stop decoding.
        cloudlog.exception("hazard lights decode failed; disabled for this card run")
        self.hazard_lights = None
        CS.hazardLights = False
        CS.brakeLightsValid = False
        CS.brakeLights = False
        CS.exteriorLamps.valid = False
    if self.transmission_gear is not None:
      try:
        gear_now_ns = can_list[-1][0] if REPLAY and can_list else lane_boottime_ns()
        gears, can_ok = self.transmission_gear.update(can_list, gear_now_ns), CS.canValid and not CS.canTimeout
        fill_transmission_gear(CS.transmissionGear, gears if can_ok else None)
        rpm = self.transmission_gear.rpm(gear_now_ns)
        if rpm is not None and can_ok:   # Hyundai's carState does not read it
          CS.engineRpm = rpm
      except Exception:
        # Display-only field: never let it stop card. Log once, then stop decoding.
        cloudlog.exception("transmission gear decode failed; disabled for this card run")
        self.transmission_gear = None
        CS.transmissionGear.valid = False
    if self.blindspot_approach is not None:
      try:
        bsm_now_ns = can_list[-1][0] if REPLAY and can_list else lane_boottime_ns()
        reading = self.blindspot_approach.update(can_list, bsm_now_ns)
        fill_blindspot_approach(CS.blindspotApproach, reading, CS.canValid and not CS.canTimeout)
      except Exception:
        # Alert/display-only field: never let it stop card. Log once, then stop decoding.
        cloudlog.exception("blindspot approach decode failed; disabled for this card run")
        self.blindspot_approach = None
        try:
          CS.blindspotApproach.valid = False
        except Exception:
          pass
    if self.lane_context is not None:
      try:
        context_now_ns = can_list[-1][0] if REPLAY and can_list else lane_boottime_ns()
        values = self.lane_context.update(can_list, context_now_ns)
        fill_lane_context(CS.laneContext, values, CS.canValid and not CS.canTimeout)
      except Exception:
        # Log-only field: never let it stop card. Stop decoding first; neither clearing nor logging may raise.
        self.lane_context = None
        try:
          clear_lane_context(CS.laneContext)
        except Exception:
          pass
        try:
          cloudlog.exception("lane context decode failed; disabled for this card run")
        except Exception:
          pass
    #self.t1 = time.monotonic()

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1
      self.card_diag_can_timeouts += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    # radarcan consumes the CAN stream independently. These bounds preserve the
    # old update_carrot(CS.vEgo, CS.aEgo, ..., can_list) association exactly.
    CS.radarInput.firstCanMonoTime = can_list[0][0] if can_list else 0
    CS.radarInput.lastCanMonoTime = can_list[-1][0] if can_list else 0
    CS.radarInput.canPacketCount = len(can_list)
    CS.radarInput.receiveMonoTime = self.can_log_mono_time if REPLAY and can_rcv_valid else recv_ns
    vision_done_ns = time.monotonic_ns()
    #self.t2 = time.monotonic()

    #self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    # A gas tap spent on a camera skip must not also raise the set speed by +10.
    self.v_cruise_helper.speedcam_gas_tok_consumed = getattr(self.CI.CS, "speedcam_gas_tok_consumed", False)
    # How far the pedal is down (GM with a pedal), to tell a tap from a foot that rests on it.
    self.v_cruise_helper.gas_pedal_sample = getattr(self.CI.CS, "gas_pedal_sample", None)
    # Newest wheel-button frame time, for brands that report it (GM); None leaves the held-button age unchecked.
    self.v_cruise_helper.button_frame_ts = getattr(self.CI.CS, "cruise_button_ts", None)
    resume_allowed = getattr(self.CI.CS, 'resume_allowed', None)
    self.v_cruise_helper.resume_allowed = resume_allowed() if callable(resume_allowed) else True
    # Hyundai CAN-FD: the stock SCC set speed to take over after a restart while it was cruising (carstate)
    self.v_cruise_helper.stock_adopt_pending = getattr(self.CI.CS, "stock_adopt_pending", False)
    self.v_cruise_helper.stock_adopt_kph = getattr(self.CI.CS, "stock_adopt_kph", 0.)
    self.v_cruise_helper.update_v_cruise(CS, self.sm, self.is_metric)
    #self.t3 = time.monotonic()
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.experimental_mode)

    # TODO: mirror the carState.cruiseState struct?
    #self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.v_cruise_helper._paddle_decel_active:
      v_cruise_kph = v_cruise_cluster_kph = 0
    else:
      v_cruise_kph = self.v_cruise_helper.v_cruise_kph
      v_cruise_cluster_kph = self.v_cruise_helper.v_cruise_cluster_kph
    CS.logCarrot = self.v_cruise_helper.log
    CS.vCruise = float(v_cruise_kph)
    CS.vCruiseCluster = float(v_cruise_cluster_kph)
    CS.softHoldActive = self.v_cruise_helper._soft_hold_active
    CS.activateCruise = self.v_cruise_helper._activate_cruise
    CS.cruiseCancelState = self.v_cruise_helper._cruise_cancel_state
    CS.latEnabled = self.v_cruise_helper._lat_enabled
    CS.alwaysLateral = self.v_cruise_helper.always_lateral_now()  # controlsd's Always Lateral (cruise.py)
    CS.useLaneLineSpeed = self.v_cruise_helper.useLaneLineSpeedApply
    CS.carrotCruise = 1 if self.v_cruise_helper.carrot_cruise_active else 0

    self.CI.CS.softHoldActive = CS.softHoldActive
    if self.auto_hold_session is not None:
      try:
        cc = self.sm['carControl']
        GearShifter = car.CarState.GearShifter
        long_stop_hold = bool(cc.longActive and CS.standstill and
                              cc.actuators.longControlState == car.CarControl.Actuators.LongControlState.stopping)
        session_now = can_list[-1][0] * 1e-9 if REPLAY and can_list else time.monotonic()
        session = self.auto_hold_session.update(
          session_now,
          hold_requested=bool(CS.brakeHoldActive or CS.softHoldActive == 2 or long_stop_hold),
          epb_closed=bool(CS.parkingBrake),
          speed_ms=abs(CS.vEgoRaw),
          gas_pressed=bool(CS.gasPressed),
          drivable_gear=CS.gearShifter in (GearShifter.drive, GearShifter.low),
        )
        fill_auto_hold_session(CS.autoHoldSession, session, CS.canValid and not CS.canTimeout)
      except Exception:
        # Display-only field: never let it stop card. Log once, then stop.
        cloudlog.exception("auto hold session failed; disabled for this card run")
        self.auto_hold_session = None
        try:
          fill_auto_hold_session(CS.autoHoldSession, None, False)
        except Exception:
          pass
    state_done_ns = time.monotonic_ns()
    self.card_diag_stage_current = {
      'decode': (decode_done_ns - recv_ns) // 1000,
      'ci_update': (ci_done_ns - decode_done_ns) // 1000,
      'sm_update': (sm_done_ns - ci_done_ns) // 1000,
      'vision': (vision_done_ns - sm_done_ns) // 1000,
      'state_tail': (state_done_ns - vision_done_ns) // 1000,
      'state_total': (state_done_ns - recv_ns) // 1000,
      'publish': 0,
      'apply': 0,
      'sendcan': 0,
      'total': 0,
    }
    return CS

  def state_publish(self, CS: car.CarState):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    now_ns = time.monotonic_ns()
    sources = self.xiaoge_blindspot_sources
    if sources != self.xiaoge_blindspot_sources_published or \
       now_ns - self.xiaoge_blindspot_sources_published_ns >= XIAOGE_SOURCE_HEARTBEAT_NS:
      payload = json.dumps({
        "type": "xiaogeBlindspotSources",
        "version": 1,
        "receivedMonoTimeNanos": now_ns,
        "left": {"oem": sources[0], "vision": sources[2]},
        "right": {"oem": sources[1], "vision": sources[3]},
      }, separators=(",", ":")).encode()
      source_msg = messaging.new_message("customReservedRawData1", size=len(payload), valid=True)
      source_msg.customReservedRawData1 = payload
      self.pm.send("customReservedRawData1", source_msg)
      self.xiaoge_blindspot_sources_published = sources
      self.xiaoge_blindspot_sources_published_ns = now_ns

    # Publish source metadata before the merged carState so UI never sees a new warning with old source colors.
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

  def controls_update(self, CS: car.CarState, CC: car.CarControl):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool_nonblocking("ControlsReady", True)

    # An RC 2 switch mid-drive: manager flags the controlsd/joystickd swap before stopping the old process and until
    # the new one answers (process_config._SwitchWhenDisengaged). Nothing actuates meanwhile, and card keeps sending
    # inactive frames through the gap, or GM faults cruise and LKAS until the car is restarted.
    controls_swapping = self.params.get_bool("Rc2ControlsSwap")
    cc_alive = self.sm.all_alive(['carControl'])
    swap_bridge = self.controls_swap_bridge.update(time.monotonic(), cc_alive, controls_swapping, self.CC_prev)
    if swap_bridge:
      CC = inactive_control(self.CC_prev, CS.steeringAngleDeg)

    if cc_alive or swap_bridge:
      # Guard the final application boundary, including a queued pre-reboot CC.
      if self.params.get_bool("ImpactDashcamReboot"):
        CC = CC.as_builder()
        CC.enabled = CC.latActive = CC.longActive = False
        CC.actuators = car.CarControl.Actuators.new_message()
        CC.cruiseControl.resume = CC.cruiseControl.override = False
        CC.cruiseControl.cancel = CS.cruiseState.enabled
        CC = CC.as_reader()
      # A live driving model switch (modeld.LiveSwitch): nothing actuates, also for a command controlsd computed
      # before it read the flag and this process applies late. CC.enabled and cancel are left to their own logic.
      if self.params.get_bool("InternalModelSwitching") and (CC.latActive or CC.longActive or CC.cruiseControl.resume):
        CC = CC.as_builder()
        CC.latActive = CC.longActive = False
        CC.actuators = car.CarControl.Actuators.new_message()
        CC.actuators.steeringAngleDeg = CS.steeringAngleDeg
        CC.cruiseControl.resume = False
        CC = CC.as_reader()
      # While an RC 2 controls swap is prepared or under way, send exactly what the gap bridge sends, enabled off too
      # (GM sets its ACC active bit from CC.enabled), so the process manager stops is not driving the car, also if it
      # was re-engaged between manager's last check and the stop. manager cancels the swap on that engagement.
      if controls_swapping:
        CC = inactive_control(CC, CS.steeringAngleDeg)
      # Independently confirm startup once at the final application boundary.
      # Later input failures do not rearm this process-lifetime latch.
      lateral_ready = self.lateral_startup.update(self.sm, CS, 'carControl')
      if CC.latActive and not lateral_ready:
        CC = CC.as_builder()
        CC.latActive = False
        CC.actuators.torque = 0.0
        CC.actuators.steeringAngleDeg = CS.steeringAngleDeg
        CC.actuators.curvature = 0.0
        CC = CC.as_reader()
      # send car controls over can
      apply_start_ns = time.monotonic_ns()
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      model_v2 = self.sm['modelV2'] if self.sm.valid['modelV2'] and self.sm.alive['modelV2'] else None
      radar_state = self.sm['radarState'] if self.sm.valid['radarState'] and self.sm.alive['radarState'] else None
      # joystickd (RC 2 remote control) publishes controlsState with debugState; controllers that care steer faster then
      self.CI.CC.joystick_mode = bool(self.sm.alive['controlsState'] and
                                      self.sm['controlsState'].lateralControlState.which() == 'debugState')
      self.last_actuators_output, can_sends = self.CI.apply(CC, now_nanos, model_v2, radar_state)
      apply_done_ns = time.monotonic_ns()
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))
      sendcan_done_ns = time.monotonic_ns()

      process_us = (sendcan_done_ns - self.card_diag_recv_ns) // 1000
      self.card_diag_stage_current['apply'] = (apply_done_ns - apply_start_ns) // 1000
      self.card_diag_stage_current['sendcan'] = (sendcan_done_ns - apply_done_ns) // 1000
      self.card_diag_stage_current['total'] = process_us
      for name in self.card_diag_stage_names:
        stage_us = self.card_diag_stage_current[name]
        self.card_diag_stage_sum_us[name] += stage_us
        self.card_diag_stage_max_us[name] = max(self.card_diag_stage_max_us[name], stage_us)
      self.card_diag_process_max_us = max(self.card_diag_process_max_us, process_us)
      self.card_diag_slow_process += process_us > 5000
      self.card_diag_frames += 1
      if self.card_diag_frames >= 100:
        if should_log_card_diagnostics(self.card_diag_loop_max_us, self.card_diag_process_max_us, self.card_diag_can_timeouts):
          self.report_stages((self.card_diag_can_timeouts, self.card_diag_loop_max_us, self.card_diag_process_max_us,
                              self.card_diag_slow_loop, self.card_diag_slow_process, self.card_diag_frames,
                              self.card_diag_stage_sum_us, self.card_diag_stage_max_us))
        self.card_diag_frames = 0
        self.card_diag_loop_max_us = 0
        self.card_diag_process_max_us = 0
        self.card_diag_slow_loop = 0
        self.card_diag_slow_process = 0
        self.card_diag_can_timeouts = 0
        self.card_diag_stage_sum_us = dict.fromkeys(self.card_diag_stage_names, 0)
        self.card_diag_stage_max_us = dict.fromkeys(self.card_diag_stage_names, 0)

      self.CC_prev = CC

  def step(self):
    cpu_start = time.thread_time()
    CS = self.state_update()

    if self.cruise_main_toggle.update(CS.buttonEvents, self.sm['carControl'].enabled):
      if self.CI.CC is not None and not self.CP.dashcamOnly:
        openpilot_enabled = not self.params.get_bool("OpenpilotEnabledToggle")
        cloudlog.warning(f"Cruise MAIN long press: setting OpenpilotEnabledToggle to {openpilot_enabled}")
        self.params.put_bool("OpenpilotEnabledToggle", openpilot_enabled)
        self.params.put_bool("OnroadCycleRequested", True)
      else:
        cloudlog.warning("Cruise MAIN long press ignored: vehicle has no openpilot controller")

    publish_start_ns = time.monotonic_ns()
    self.state_publish(CS)
    self.card_diag_stage_current['publish'] = (time.monotonic_ns() - publish_start_ns) // 1000

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'])

    self.initialized_prev = initialized
    self.CS_prev = CS
    self.runtime_diagnostics.record(
      context={'can_backend': CAN_BACKEND},
      work_ms=(time.monotonic_ns() - self.card_diag_recv_ns) / 1e6,
      thread_cpu_ms=(time.thread_time() - cpu_start) * 1000,
      **{f'{name}_ms': value / 1000 for name, value in self.card_diag_stage_current.items()},
    )

  def _refresh_params(self):
    self.is_metric = self.params.get_bool("IsMetric")
    self.experimental_mode = self.params.get_bool("ExperimentalMode") and self.CP.openpilotLongitudinalControl

  def _vehicle_tuning(self, io):
    """What the car's own carstate and carcontroller read as they run, from the I/O thread."""
    brand, CC = self.CP.brand, self.CI.CC
    auto_resume = getattr(CC, 'auto_resume', None) if brand == 'gm' else None
    ints = ('CustomSteerMax', 'CustomSteerDeltaUp', 'CustomSteerDeltaDown')
    floats = bools = raw = ()
    if brand == 'gm':
      ints += ('GmClusterTakeSteering',)
      if auto_resume is not None:
        ints += ('AutoStopOff', 'AutoEngage', 'AccelForce')
        floats = ('CruiseDelay', 'ResumeDelay')
      bools = ('LongPitch', 'EVTable', 'IsMetric')
      raw = ('TraverseCoastBrake', 'BoltLowSpeedBrake', 'TraversePedalTap', 'StopBrakeEase', 'StopBrakeEaseSpeed', 'StopCreepBrake',
             'StopBrakeSettleTime')
    elif brand == 'hyundai':
      ints += ('MaxAngleFrames', 'CustomSteerDeltaUpLC', 'CustomSteerDeltaDownLC', 'HDPuse', 'HapticFeedbackWhenSpeedCamera',
               'CruiseButtonTest1', 'CruiseButtonTest2', 'CruiseButtonTest3', 'CanfdDebug', 'VehicleSpeedCameraDistanceTime',
               'AutoNaviSpeedBumpSpeed', 'AutoNaviSpeedBumpTime', 'AutoNaviSpeedBumpEndDistance', 'AutoNaviSpeedDecelRate',
               'AutoNaviSpeedSafetyFactor', 'CruiseButtonLongDelay')
      floats = ('CarrotCruiseDecel', 'CarrotCruiseAtcDecel')
      ints += ('VehicleNaviCanControl', 'VehicleNaviCurveSpeedFactor', 'AutoCurveSpeedLowerLimit', 'VehicleNaviCurveCtrlEnd',
               'AutoNaviSpeedCtrlMode', 'EnableCornerRadar', 'CanfdBlinkerKickMode', 'HyundaiCameraSCC',
               'AutoCruiseControl', 'SpeedFromPCM', 'PaddleMode', 'LaneLineCheck', 'CcncClusterDisplay',
               'CcncTrafficBackground', 'CanfdReverseBvmSide', 'VNaviCurveControl', 'VNaviCurveSpeedFactor',
               'VNaviCurveCtrlEnd', 'StopGoLongAssist')
      bools = ('VehicleNaviSchoolZoneControl', 'VehicleNaviRampCurveControl', 'VehicleNaviDecelCancel', 'VehicleNaviDecelCancelBox',
               'VehicleNaviDecelCancelMobileZone', 'VehicleNaviDecelCancelBump', 'VehicleNaviDecelCancelUnknown',
               'VehicleNaviDecelCancelEarlyWarning', 'VehicleNaviSectionAvgControl', 'VNaviRouteDrive',
               'VNaviRampCurveControl', 'SmoothLeadStop', 'SmoothFinalStop', 'CanfdBlinkerKick',
               'TunnelLaneChangeHold', 'RoundaboutLaneChangeHold')
    elif brand == 'mazda':
      ints = ('SpeedFromPCM',)
    elif brand not in ('toyota', 'honda'):
      return None
    vehicle = Tuning(io, self.params, ints=ints, floats=floats, bools=bools, raw=raw)
    self.CI.CS.control_params = vehicle
    if brand == 'hyundai':
      self.CI.CS.op_params = vehicle
      if CC is not None:
        CC.hyundai_jerk.params = vehicle
    elif brand == 'gm' and CC is not None:
      CC.params_ = CC._params_rw = vehicle
      if auto_resume is not None:
        auto_resume.params_ = vehicle
    return vehicle

  def card_thread(self):
    # Nothing below waits for a file: the settings are read, and the reports written, by a thread of ordinary priority.
    io = ControlIO()
    self.params = Tuning(io, self.params, live=('Rc2ControlsSwap', 'ImpactDashcamReboot', 'InternalModelSwitching'))
    helper = self.v_cruise_helper
    io.every(self._refresh_params, .1)
    helper.params = Tuning(io, helper.params, live=(ALWAYS_LATERAL_PARAM, 'SoftHoldOnCancel', 'DisengageOnAccelerator', 'ActivateCruiseAfterBrake'),
                           bools=('NavigationSetSpeed',),
                           ints=('AutoCruiseControl', 'AutoGasTokSpeed', 'AutoGasCancelSpeed', 'AutoGasSyncSpeed', 'ExperimentalAutospeed',
                                 'UseLaneLineSpeed', 'SpeedFromPCM', 'CruiseSpeedUnit', 'CruiseButtonLongDelay', 'CruiseSpeedUnitBasic',
                                 'PaddleMode', 'CruiseButtonMode', 'CancelButtonMode', 'LfaButtonMode', 'AutoRoadSpeedLimitOffset'),
                           floats=('ApplyModelSpeed', 'AutoSpeedUptoRoadSpeedLimit', 'AutoRoadSpeedAdjust', 'AutoNaviSpeedSafetyFactor',
                                   'CruiseOnDist', 'CruiseSpeed1', 'CruiseSpeed2', 'CruiseSpeed3', 'CruiseSpeed4', 'CruiseSpeed5'))
    self._vehicle_tuning(io)
    self.report_stages = io.writer(report_card_stages)
    self.runtime_diagnostics.defer_reports(io)
    io.start()
    try:
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      io.close()


def main():
  # Share core5 with lower-priority radard, leaving isolated core6 for camera work.
  config_realtime_process(5, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
