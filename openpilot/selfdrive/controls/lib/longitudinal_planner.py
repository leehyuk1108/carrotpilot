#!/usr/bin/env python3
import math
import time
import numpy as np

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longcontrol_bolt_acc_pedal import bolt_acc_pedal_long_actuator_delay
from opendbc.car.gm.bolt_low_speed_brake import BOLT_LOW_SPEED_BRAKE_EARLY, BOLT_LOW_SPEED_BRAKE_DEFAULT, \
  early_brake_target, read_low_speed_brake_mode
from opendbc.car.gm.values import is_bolt_camera_long
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (J_EGO_COST, J_EGO_COST_UPSTREAM, LongitudinalMpc, N,
                                                                                     StockLeadSpacing)
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, is_volkswagen_meb
from opendbc.car.drive_profiles import is_hyundai_canfd_enhanced, drive_profile_for_cp
from opendbc.car.hyundai.values import SMOOTH_LEAD_STOP_CAR
from openpilot.selfdrive.controls.lib.longitudinal_stop_profile import stopped_lead_profile
from openpilot.selfdrive.controls.lib.stop_go_assist import DEPART_ACCEL, departure_go, soft_stop, stop_guard
from openpilot.selfdrive.controls.lib.cutin_predecel import (
  apply_cutin_predecel_accel_limit,
  get_cutin_predecel_accel_limit,
)
from openpilot.selfdrive.controls.lib.lead2_predecel import (
  LEAD2_PREDECEL_PARAM,
  RADAR_UNSURE_V,
  Lead2Predecel,
  JERK as PREDECEL_JERK,
  PredecelCap,
  lead2_predecel_supported,
)
from openpilot.selfdrive.controls.lib.cutin_early_brake import (CUTIN_EARLY_PARAM, DEFAULT_PROFILE, TRAVERSE_PROFILE,
                                                                 CutInEarlyBrake)
from openpilot.selfdrive.controls.lib.lead_model_stop import GAS_OFF_JERK, SPEED_MARGIN, LeadModelStop, lead_model_stop_supported
from openpilot.selfdrive.controls.lib.lead_margin import LeadMargin
from openpilot.selfdrive.controls.lib.queue_follow import QueueFollow
from openpilot.selfdrive.controls.lib.upstream_long import uses_upstream_long
from openpilot.selfdrive.controls.lib.lead_stop_early import STOP_ACCEL, LeadStopEarly, lead_stop_early_supported
from openpilot.selfdrive.controls.lib.longitudinal_preview import (
  apply_preview_target,
  clip_preview_offset,
  get_lead_preview_request,
  rate_limit_preview,
)
from openpilot.selfdrive.controls.lib.turn_accel import get_future_curvature, limit_accel_in_turns
from openpilot.selfdrive.controls.lib import parallax
from openpilot.selfdrive.controls.lib.autospeed import AUTOSPEED_PARAM, Autospeed
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.stopping_params import get_stopping_speed
from openpilot.selfdrive.carrot.carrot_man_input import get_carrot_man
from openpilot.selfdrive.carrot.deceleration_source import speed_camera_kph
from openpilot.selfdrive.carrot.signal_stop_prepare import PrepareAccel
from openpilot.selfdrive.controls.lib.cruise_coasting import CruiseCoastingPlan, coasting_percent, no_coasting_lead


# E2E handover: how long ACC keeps Carrot's stop while the MPC settles (apply_e2e_handover_stop)
E2E_HANDOVER_FRAMES = int(1.0 / DT_MDL)
# Carrot's stop states, published as e2eCruise while E2E drives (Carrot only watches the lights then)
E2E_MASKED_X_STATES = ('e2eStop', 'e2eStopped', 'e2ePrepare', 'e2eStopPrepare')

LON_MPC_STEP = 0.2  # first step is 0.2s
A_CRUISE_MIN = -2.0 #-1.2
A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
# openpilot 1.0 structure (ExperimentalAutospeed in experimental mode): the set speed is
# its own candidate with this ramp instead of an obstacle inside the MPC.
A_CRUISE_MIN_E2E = -0.5
A_FORCE_DECEL_MIN = -1.2
J_CRUISE_BP = [0., 10.0, 25., 40.]
J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
ALLOW_THROTTLE_THRESHOLD = 0.5
MIN_ALLOW_THROTTLE_SPEED = 2.5
RESET_DECEL_RAMP_TIME = 2.0


def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN_E2E):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  return float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))


def should_stop_1p0(v_ego, a_target):
  return bool(v_ego < 0.3 and a_target < 0.1)


def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    # Hyundai, Kia and Genesis: upstream's jerk cost, moving lead margin, queue following and lead margin trim
    self.upstream_long = uses_upstream_long(CP)
    self.mpc = LongitudinalMpc(dt=dt, j_ego_cost=J_EGO_COST_UPSTREAM if self.upstream_long else J_EGO_COST)
    self.lead_margin = LeadMargin()
    self.queue_follow = QueueFollow()
    self.fcw = False
    # VW MEB(ID.4/ID.5)에서만 True. 가속 오버라이드 중 출발 FCW 오탐을 끄기 위한 게이트.
    self.is_vw_meb = is_volkswagen_meb(CP)
    # Bolt ACC with pedal: StarPilot's 0.6 s from CarParams, not the LongActuatorDelay Param (None for other cars)
    self.fixed_long_actuator_delay = bolt_acc_pedal_long_actuator_delay(CP)
    # Bolt on camera long (mode 1 with the pedal, the Bolt EUV without one): BoltLowSpeedBrake 1-2 brakes earlier at low
    # speed (bolt_low_speed_brake.py EARLY, user request 2026-12-04); read about once a second
    self.bolt_camera_long = is_bolt_camera_long(CP)
    self.bolt_low_speed_brake = BOLT_LOW_SPEED_BRAKE_DEFAULT
    self.bolt_low_speed_brake_count = 0
    self.dt = dt
    self.allow_throttle = True

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
    self.output_a_target = 0.0
    self.output_a_target_base = 0.0
    self.output_v_target_now = 0.0
    self.output_j_target_now = 0.0
    self.output_should_stop = False
    self.e2e_1p0 = False
    self.e2e_handover_frames = 0
    self.a_cruise = 0.0
    self._signal_prepare_accel = PrepareAccel()
    self._signal_prepare_time = None
    self._signal_prepare_previous = None
    self.lead_preview = 0.0
    self.lead_preview_action_time = 0.0
    self.lead_preview_accel = 0.0
    self.lead_track_ids = [-1, -1]
    self.lead_track_frames = [0, 0]

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)
    self.solverExecutionTime = 0.0

    self.vCluRatio = 1.0
    self.reset_decel_timer = 0
    self.reset_decel_start_a = 0.0

    self.v_cruise_kph = 0.0

    self.params = Params()
    self.coasting = CruiseCoastingPlan()
    self.coasting_percent = 0
    self.coasting_param_time = 1.0
    self.coasting_target = 0.0
    # Lead2Predecel (lead2_predecel.py, user request 2026-12-06): ease off when the car ahead of the lead brakes.
    # Traverse radar on openpilot long only; the toggle is read with CruiseCoastingPercent, about once a second.
    self.lead2_predecel = Lead2Predecel(dt)
    self.lead2_predecel_cap = PredecelCap(dt)
    self.lead2_predecel_supported = lead2_predecel_supported(CP)
    self.lead2_predecel_enabled = False
    # 현대·기아·제네시스 CAN-FD 전용 격리 프로필 (GM·EV6·엘란트라 AD는 항상 False/_DISABLED)
    self.hkg_enhanced = is_hyundai_canfd_enhanced(CP)
    self.hkg_profile = drive_profile_for_cp(CP)
    self.since_standstill = 0.0
    self._hkg_stop_go_mode = 0
    self._hkg_smooth_lead_stop = False
    self._hkg_param_count = 0
    self.autospeed_enabled = False
    self.autospeed = Autospeed(self.dt)
    self.lead2_predecel_previous = None
    self.lead2_predecel_live = False
    self.lead2_predecel_cut = 0.0
    # CutInEarlyBrake (cutin_early_brake.py, user request 2026-12-07): slow a little before a car cutting in close is
    # taken as the lead. The same cars as Lead2Predecel (GM radar under openpilot long), measured on the Traverse.
    # The Traverse radar puts cars about 0.4 m right (cutin_early_brake.py); other GM radars were never measured.
    traverse = str(getattr(CP, "carFingerprint", "")) == "CHEVROLET_TRAVERSE"
    self.cutin_early = CutInEarlyBrake(dt, TRAVERSE_PROFILE if traverse else DEFAULT_PROFILE)
    self.cutin_early_cap = PredecelCap(dt)
    self.cutin_early_supported = lead2_predecel_supported(CP)
    self.cutin_early_enabled = False
    self.cutin_early_previous = None
    self.cutin_early_live = False
    self.cutin_early_cut = 0.0
    # No gas behind a lead while the model already sees the stop (lead_model_stop.py, user report 2026-12-26)
    self.lead_model_stop_supported = lead_model_stop_supported(CP)
    self.lead_model_stop = LeadModelStop()
    self.lead_model_stop_cap = PredecelCap(dt)
    self.lead_model_stop_previous = None

    # Brake for the last stop a little earlier behind a standing lead (lead_stop_early.py, user request 2026-12-24)
    self.lead_stop_early_supported = lead_stop_early_supported(CP)
    self.lead_stop_early = LeadStopEarly(dt)
    self.lead_stop_early_accel = STOP_ACCEL  # StoppingAccel, read once a second
    self.lead_stop_early_count = 0
    self.lead_stop_early_published = 0.0  # the final target of the plan before
    self.parallax_pedals = parallax.ParallaxPedals()
    self.parallax_on = False
    self.parallax_count = 0

  def update_lead_tracks(self, radar_state):
    for index, lead in enumerate((radar_state.leadOne, radar_state.leadTwo)):
      track_id = int(lead.radarTrackId) if lead.status and lead.radar and lead.radarTrackId >= 0 else -1
      if track_id >= 0 and track_id == self.lead_track_ids[index]:
        self.lead_track_frames[index] += 1
      elif track_id >= 0:
        self.lead_track_ids[index] = track_id
        self.lead_track_frames[index] = 1
      else:
        self.lead_track_ids[index] = -1
        self.lead_track_frames[index] = 0
    return tuple(self.lead_track_frames)

  @staticmethod
  def parse_model(model_msg):
    if (len(model_msg.position.x) == ModelConstants.IDX_N and
      len(model_msg.velocity.x) == ModelConstants.IDX_N and
      len(model_msg.acceleration.x) == ModelConstants.IDX_N):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x)
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x)
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
      j = np.zeros(len(T_IDXS_MPC))
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
      j = np.zeros(len(T_IDXS_MPC))
    if len(model_msg.meta.disengagePredictions.gasPressProbs) > 1:
      throttle_prob = model_msg.meta.disengagePredictions.gasPressProbs[1]
    else:
      throttle_prob = 1.0
    return x, v, a, j, throttle_prob

  def update(self, sm, carrot):
    self.coasting_param_time += self.dt
    if self.coasting_param_time >= 1.0:
      self.coasting_param_time = 0.0
      self.coasting_percent = coasting_percent(self.params.get_int('CruiseCoastingPercent'))
      self.lead2_predecel_enabled = self.lead2_predecel_supported and self.params.get_int(LEAD2_PREDECEL_PARAM) > 0
      self.cutin_early_enabled = self.cutin_early_supported and self.params.get_int(CUTIN_EARLY_PARAM) > 0
      self.autospeed_enabled = self.params.get_int(AUTOSPEED_PARAM) > 0
    self.mpc.mode = 'blended' if sm['selfdriveState'].experimentalMode else 'acc'

    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)

    # E2E 가감속 제어 (ExperimentalAutospeed in the driver's experimental mode): openpilot 1.0's structure, and the
    # model drives (2026-12-21, the owner): the driver's set speed, speed cameras and the lead MPC at openpilot 1.0's
    # spacing are its only limits. None of Carrot's traffic stops and start hold, map, curve, turn, bump and road
    # limit caps, eco cruise or cut-in braking; Carrot's e2ePrepare blend without the driver's mode keeps its path.
    e2e_1p0_prev = self.e2e_1p0
    self.e2e_1p0 = self.autospeed_enabled and sm['selfdriveState'].experimentalMode
    # Carrot's traffic light logic only watches while E2E drives (see CarrotPlanner.update): nothing of it is applied
    # or published (GM's resume and pedal tap read signalAssistAction), and ACC takes it over as it stands.
    self.v_cruise_kph = carrot.update(sm, v_cruise_kph, self.mpc.mode, signals_off=self.e2e_1p0)
    if e2e_1p0_prev and not self.e2e_1p0:
      self.e2e_handover_frames = E2E_HANDOVER_FRAMES
    self.mpc.mode = carrot.mode
    if self.e2e_1p0:
      self.mpc.mode = 'lead'
      self.v_cruise_kph = min(v_cruise_kph, speed_camera_kph(get_carrot_man(sm)))
      if not e2e_1p0_prev:
        self.a_cruise = float(self.output_a_target)
    v_cruise = self.v_cruise_kph * CV.KPH_TO_MS

    vCluRatio = sm['carState'].vCluRatio
    if vCluRatio > 0.5:
      self.vCluRatio = vCluRatio
      v_cruise *= vCluRatio

    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    reset_state = reset_state or not v_cruise_initialized or carrot.soft_hold_active

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    if self.mpc.mode == 'acc':
      #accel_limits = [A_CRUISE_MIN, get_max_accel(v_ego)]
      accel_limits = [A_CRUISE_MIN, carrot.get_carrot_accel(v_ego)]
      curvature_future = get_future_curvature(sm['modelV2'], sm['controlsState'].desiredCurvature)
      a_lat_max = 3.0
      accel_limits_turns = limit_accel_in_turns(
        v_ego, curvature_future, accel_limits, a_lat_max,
        model_msg=sm['modelV2'], v_cruise=v_cruise,
        current_curvature=sm['controlsState'].curvature,
      )
    else:
      accel_limits = [ACCEL_MIN, ACCEL_MAX]
      accel_limits_turns = [ACCEL_MIN, ACCEL_MAX]

    coasting_turn_blocked = accel_limits_turns[1] < accel_limits[1] - 0.05

    if reset_state:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = np.clip(sm['carState'].aEgo, accel_limits[0], accel_limits[1])

      self.mpc.prev_a = np.full(N+1, self.a_desired) ## carrot

      self.reset_decel_timer = int(RESET_DECEL_RAMP_TIME / self.dt)
      self.reset_decel_start_a = self.a_desired
      self.a_cruise = float(np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX))
      if self.e2e_1p0:
        self.output_a_target = self.a_cruise

    elif self.reset_decel_timer > 0:
      ramp_steps = max(1, int(RESET_DECEL_RAMP_TIME / self.dt))
      t = float(np.clip(self.reset_decel_timer / ramp_steps, 0.0, 1.0))
      self.reset_decel_timer -= 1

      # 2초 동안 감속 하한을 현재 가속도 근처에서 원래 limit으로 천천히 복귀
      soft_min_accel = min(0.0, self.reset_decel_start_a - 0.05)
      ramped_min_accel = soft_min_accel * t + accel_limits_turns[0] * (1.0 - t)

      accel_limits_turns[0] = max(
        accel_limits_turns[0],
        min(0.0, ramped_min_accel)
      )

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    x, v, a, j, throttle_prob = self.parse_model(sm['modelV2'])
    # Don't clip at low speeds since throttle_prob doesn't account for creep
    self.allow_throttle = True #throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    if not self.allow_throttle:
      clipped_accel_coast = max(accel_coast, accel_limits_turns[0])
      clipped_accel_coast_interp = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [accel_limits_turns[1], clipped_accel_coast])
      accel_limits_turns[1] = min(accel_limits_turns[1], clipped_accel_coast_interp)

    if force_slow_decel:
      v_cruise = 0.0
    cutin_predecel_limit = (
      get_cutin_predecel_accel_limit(sm['radarState'])
      if not reset_state and not sm['carState'].gasPressed and not self.e2e_1p0
      else None
    )
    # The 1.0 structure starts the lead MPC from the last output, as openpilot 1.0 does.
    mpc_init_a = float(self.output_a_target) if self.e2e_1p0 else self.a_desired
    a_target_prev = float(self.output_a_target)
    # clip limits, cannot init MPC outside of bounds
    accel_limits_turns[0] = min(accel_limits_turns[0], mpc_init_a + 0.05)
    accel_limits_turns[1] = apply_cutin_predecel_accel_limit(
      accel_limits_turns[1],
      mpc_init_a,
      cutin_predecel_limit,
    )

    lead_track_frames = self.update_lead_tracks(sm['radarState'])
    # Response strength is a driver preference at every following-distance level.
    lead_accel_response_enabled = (
      carrot.leadAccelResponse > 0
      and not carrot.lane_change_active
      and not reset_state
      and not sm['carState'].gasPressed
      and not force_slow_decel
      and accel_limits_turns[1] > 0.0
      and not self.output_should_stop
    )
    self.mpc.set_accel_limits(accel_limits_turns[0], accel_limits_turns[1])
    self.mpc.set_cur_state(self.v_desired_filter.x, mpc_init_a)
    rolling_relief = self.update_queue_follow(sm, carrot, reset_state, force_slow_decel, cutin_predecel_limit, accel_limits_turns[1])
    spacing = StockLeadSpacing(carrot, sm['selfdriveState'].personality) if self.e2e_1p0 else carrot
    self.mpc.update(
      spacing, reset_state, sm['radarState'], v_cruise, x, v, a, j,
      personality=sm['selfdriveState'].personality,
      prev_accel_constraint=prev_accel_constraint,
      jerk_factor=spacing.jerk_factor,
      a_change_cost_starting=spacing.aChangeCostStarting,
      lead_accel_response_enabled=lead_accel_response_enabled,
      lead_gap_enabled=(
        not reset_state and not sm['carState'].gasPressed
        and not force_slow_decel and not carrot.lane_change_active
      ),
      cutout_relief_enabled=(
        not reset_state and not sm['carState'].gasPressed
        and not force_slow_decel and not self.output_should_stop
      ),
      lead_track_frames=lead_track_frames,
      measured_a_ego=sm['carState'].aEgo,
      rolling_relief=rolling_relief,
      moving_lead_enabled=(
        self.upstream_long and not self.e2e_1p0
        and self.CP.openpilotLongitudinalControl and sm['carControl'].longActive
        and not reset_state and not force_slow_decel and not self.output_should_stop
        and not sm['carState'].gasPressed and not sm['carState'].brakePressed
        and sm.all_checks(service_list=['carControl', 'carState', 'radarState'])
        and abs(sm.logMonoTime['radarState'] - sm.logMonoTime['carState']) <= 150_000_000
      ),
    )

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    # VW MEB: 운전자가 가속페달을 밟는 중(오버라이드)이면 출발 FCW 오탐을 억제. 정지 후 급출발 시
    # 레이더 dRel 지연(stale)·vLead 음수 아티팩트로 한 프레임 충돌예측이 떴음. gasPressed 동안엔
    # 운전자가 직접 가속 제어 중이라 경고 의미가 약하고, FCW는 경고표시일 뿐 제동에는 영향 없음.
    # 또 MEB는 crash_cnt 문턱을 높여(>15 ≈ 0.8s 지속) 잠깐 스치는 marginal 예측의 nuisance "삐"를
    # 줄인다. 실제 제동(MPC)은 fcw와 무관하게 동작하므로 안전성 저하 없음. 타 차종은 기존 >2 유지.
    # MEB 추가 억제: 차가 '가속 중'(aEgo>1.0)이면 충돌 임박 상태가 아니므로(임박하면 감속부터 함)
    # 출발/따라잡기 중 nuisance "삐"를 끈다. gasPressed가 순간 누락돼도 이걸로 커버. 진짜 위험은
    # 차가 감속(aEgo<0)으로 들어가면서 그때 FCW가 뜨고, 제동은 fcw와 무관하게 이미 작동한다.
    fcw_crash_thresh = 15 if self.is_vw_meb else 2
    meb_suppress = self.is_vw_meb and (sm['carState'].gasPressed or sm['carState'].aEgo > 1.0)
    self.fcw = (self.mpc.crash_cnt > fcw_crash_thresh and not sm['carState'].standstill and not reset_state
                and not meb_suppress)
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(np.interp(self.dt, CONTROL_N_T_IDX, self.a_desired_trajectory))
    if not self.e2e_1p0:
      self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

    longitudinalActuatorDelay = self.fixed_long_actuator_delay
    if longitudinalActuatorDelay is None:
      longitudinalActuatorDelay = self.params.get_float("LongActuatorDelay")*0.01
    vEgoStopping = get_stopping_speed(self.params)
    action_t =  longitudinalActuatorDelay + DT_MDL

    output_a_target_base, output_should_stop_mpc, output_v_target_mpc, _ = get_accel_from_plan(
      self.v_desired_trajectory,
      self.a_desired_trajectory,
      CONTROL_N_T_IDX,
      action_t=action_t,
      vEgoStopping=vEgoStopping,
    )

    lead_index = 1 if self.mpc.source == 'lead1' else 0
    leads = (sm['radarState'].leadOne, sm['radarState'].leadTwo)
    lead = leads[lead_index]
    preview_enabled = (
      self.mpc.mode == 'acc'
      and not reset_state
      and not sm['carState'].gasPressed
      and not sm['carState'].brakePressed
    )
    preview_request = get_lead_preview_request(
      carrot.myDrivingMode,
      lead_status=(
        preview_enabled
        and lead.status
        and lead.radar
        and lead.radarTrackId >= 0
      ),
      a_lead=lead.aLeadK,
      a_ego=sm['carState'].aEgo,
    )
    if preview_enabled:
      # Losing radar support stops requesting preview; it must not erase an
      # existing braking correction in one frame. Release on the current MPC
      # trajectory, without retaining the old lead or delaying new braking.
      requested_preview = rate_limit_preview(
        preview_request.offset_s,
        self.lead_preview,
      )
      self.lead_preview = clip_preview_offset(action_t, requested_preview)
      self.lead_preview_accel = preview_request.lead_accel_signal
      self.lead_preview_action_time = action_t + self.lead_preview
    else:
      self.lead_preview = 0.0
      self.lead_preview_accel = 0.0
      self.lead_preview_action_time = action_t

    output_a_target_preview, _, _, _ = get_accel_from_plan(
      self.v_desired_trajectory,
      self.a_desired_trajectory,
      CONTROL_N_T_IDX,
      action_t=self.lead_preview_action_time,
      vEgoStopping=vEgoStopping,
    )
    output_a_target_mpc = apply_preview_target(
      output_a_target_base,
      output_a_target_preview,
      carrot.myDrivingMode,
    ) if preview_enabled else output_a_target_base
    if self.upstream_long:
      # Only bias the already-braking lead0 feedforward within the current MPC
      # acceleration limits. Keep the MPC trajectory, stop state and FCW untouched.
      margin_enabled = (
        not rolling_relief and preview_enabled and self.CP.openpilotLongitudinalControl and self.mpc.source == 'lead0'
        and self.mpc.solution_status == 0 and not self.fcw and not output_should_stop_mpc
        and self.reset_decel_timer == 0 and not force_slow_decel and not carrot.lane_change_active
      )
      output_a_target_mpc = self.lead_margin.apply(
        sm, time.monotonic(), output_a_target_mpc, self.mpc.desired_distance,
        margin_enabled, accel_limits_turns[0],
      )
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    if self.e2e_1p0 and not reset_state:
      # openpilot 1.0 Autospeed: curve speed and accel boost on the model's candidate (autospeed.py)
      output_a_target_e2e = self.autospeed.update(sm['modelV2'], sm['liveParameters'].roll, sm['selfdriveState'].personality,
                                                  sm['carState'].vEgo, output_a_target_e2e)
    else:
      self.autospeed.reset()
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    output_v_target_now_e2e = sm['modelV2'].action.desiredVelocity

    if self.mpc.mode == 'acc':
      output_a_target = output_a_target_mpc
      output_v_target_now = output_v_target_mpc
      self.output_should_stop = output_should_stop_mpc
    elif self.e2e_1p0:
      # openpilot 1.0: the lowest of lead MPC, set speed ramp and model (+Autospeed) wins.
      a_cruise_min = A_CRUISE_MIN_E2E
      if force_slow_decel:
        a_cruise_min = A_FORCE_DECEL_MIN
      elif self.v_cruise_kph < v_cruise_kph - 0.5:
        # A speed camera lowered the set speed: keep the braking its approach was tuned with.
        a_cruise_min = A_CRUISE_MIN
      # A NaN set speed or output must not stick in the ramp, and a NaN candidate must never win the min.
      a_prev_ok = a_target_prev if math.isfinite(a_target_prev) else 0.0
      a_cruise_prev = self.a_cruise if math.isfinite(self.a_cruise) else a_prev_ok
      v_cruise_target = v_cruise if math.isfinite(v_cruise) else self.v_desired_filter.x
      self.a_cruise = get_cruise_accel(v_cruise_target, self.v_desired_filter.x, a_cruise_prev, a_prev_ok, self.dt, a_cruise_min)
      candidates = [c for c in (
        (output_a_target_mpc, self.mpc.source, output_should_stop_mpc, output_v_target_mpc),
        (self.a_cruise, 'cruise', should_stop_1p0(v_ego, self.a_cruise), v_ego + self.a_cruise * action_t),
        (output_a_target_e2e, 'e2e', output_should_stop_e2e, output_v_target_now_e2e),
      ) if math.isfinite(c[0])] or [(A_CRUISE_MIN_E2E, 'cruise', False, v_ego)]
      output_a_target, self.mpc.source, _, output_v_target_now = min(candidates, key=lambda c: c[0])
      output_a_target = float(np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX))
      self.output_should_stop = any(c[2] for c in candidates)
    else:
      output_a_target = min(output_a_target_mpc, output_a_target_e2e)
      output_v_target_now = min(output_v_target_mpc, output_v_target_now_e2e)
      self.output_should_stop = output_should_stop_e2e or output_should_stop_mpc

    #for idx in range(2):
    #  accel_clip[idx] = np.clip(accel_clip[idx], self.prev_accel_clip[idx] - 0.05, self.prev_accel_clip[idx] + 0.05)
    #self.output_a_target = np.clip(output_a_target, accel_clip[0], accel_clip[1])
    #self.prev_accel_clip = accel_clip
    self.output_a_target_base = output_a_target_base
    self.output_a_target = output_a_target
    self.output_v_target_now = output_v_target_now
    self.output_j_target_now = self.j_desired_trajectory[0]

    self.update_coasting(sm, carrot, v_cruise_kph, v_cruise, reset_state,
                         force_slow_decel, coasting_turn_blocked, cutin_predecel_limit)
    self.apply_lead2_predecel(sm, carrot, reset_state, force_slow_decel)
    self.apply_cutin_early(sm, carrot, reset_state, force_slow_decel)
    self.apply_signal_stop_prepare(sm, carrot, reset_state)
    if not self.e2e_1p0:   # the model decides when to go
      self.apply_signal_start_guard(carrot, v_ego)
      self.apply_e2e_handover_stop(sm, carrot)
    self.apply_lead_model_stop(sm, carrot, reset_state, force_slow_decel)
    self.apply_lead_stop_early(sm, carrot, reset_state)
    if self.hkg_enhanced:
      self.apply_hkg_smooth_lead_stop(sm, carrot, reset_state, force_slow_decel, cutin_predecel_limit, action_t)
      self.apply_hkg_stop_go_assist(sm, carrot, reset_state, accel_limits_turns[1], v_cruise, force_slow_decel)
      self.apply_hkg_closing_merge_coast(sm, carrot, a_target_prev, reset_state)
    if self.bolt_camera_long:
      if self.bolt_low_speed_brake_count % 20 == 0:
        self.bolt_low_speed_brake = read_low_speed_brake_mode(self.params)
      self.bolt_low_speed_brake_count += 1
      if self.bolt_low_speed_brake >= BOLT_LOW_SPEED_BRAKE_EARLY and not self.output_should_stop:
        # The Bolt's friction brake bites 0.5-0.8 s late below about 10 km/h: brake as the plan will a little later,
        # braking side only, faded out as the plan nears its stop (bolt_low_speed_brake.py EARLY). Last, so that no
        # stop from the MPC, the model or the signal start guard gets it (LongControl's stopping keeps what pid had
        # reached), the lead preview's and the signal prepare's limits stay measured from the plan's target, and
        # vTargetNow, aTargetBase and the MPC's next start are unchanged; the stronger of it and the target so far
        # (Codex review R1, R2).
        early = early_brake_target(self.output_a_target_base, self.v_desired_trajectory, self.a_desired_trajectory,
                                   CONTROL_N_T_IDX, action_t, sm['carState'].vEgo)
        if early < self.output_a_target_base:
          self.output_a_target = min(self.output_a_target, early)
    self.apply_parallax(sm, reset_state)
    self.lead2_predecel_previous = float(self.output_a_target) if self.lead2_predecel_live else None
    self.cutin_early_previous = float(self.output_a_target) if self.cutin_early_live else None
    self.lead_model_stop_previous = float(self.output_a_target) if self.lead_model_stop_supported else None
    if self.e2e_1p0:
      self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_target_prev) / 2.0
      self.a_desired = float(self.output_a_target)

  def update_queue_follow(self, sm, carrot, reset_state, force_slow_decel, cutin_predecel_limit, max_accel):
    """Upstream's shorter gap while a queue crawls (queue_follow.py), in metres; 0 on every other car."""
    if not self.upstream_long:
      return 0.
    enabled = bool(
      carrot.leadAccelResponse == 5 and sm['selfdriveState'].personality == log.LongitudinalPersonality.aggressive
      and self.mpc.mode == 'acc' and not reset_state and not force_slow_decel and not carrot.lane_change_active
      and sm['carControl'].longActive and not self.fcw and not self.mpc.solution_status and not carrot.soft_hold_active
      and not sm['radarState'].leadTwo.status and not sm['radarState'].leadCutInRisk.status
      and len(sm['radarState'].leadsCutIn) == 0 and cutin_predecel_limit is None and max_accel > 0.
      and carrot.stop_dist >= 1000. and carrot.v_cruise > 0. and carrot.xState.name == 'lead'
      and not carrot.carrot_stay_stop and carrot.user_stop_distance < 0
      and not carrot.prepare_control_active and not (carrot.start_decision and carrot.start_decision.hold)
      and carrot.signal_observation_color not in (1, 3)
      and sm.all_checks(service_list=['carControl', 'carState', 'radarState', 'modelV2', 'controlsState', 'selfdriveState'])
      and abs(sm.logMonoTime['radarState'] - sm.logMonoTime['carState']) <= 150_000_000
    )
    return self.queue_follow.update(
      sm['carState'], sm['radarState'].leadOne, sm.logMonoTime['radarState'] * 1e-9, carrot.stop_distance,
      enabled=enabled, stopping=self.output_should_stop,
    )

  def apply_lead2_predecel(self, sm, carrot, reset_state, force_slow_decel, now=None):
    """Cap the final target when the car ahead of the lead brakes (lead2_predecel.py). After the plan, like the signal
    stop prepare: an MPC ceiling barely moved the plan with a lead close ahead. It only lowers aTarget; vTargetNow,
    jTargetNow and the MPC's next start follow only on frames where it did."""
    cs = sm['carState']
    self.lead2_predecel_cut = 0.0
    self.lead2_predecel_live = (self.lead2_predecel_enabled and not self.e2e_1p0 and not reset_state and not cs.gasPressed
                                and not cs.brakePressed and not cs.standstill and math.isfinite(cs.vEgo)
                                and not (cs.ascmPathDataInvalid and cs.vEgo >= RADAR_UNSURE_V))
    if not self.lead2_predecel_live:
      self.lead2_predecel.reset()
      self.lead2_predecel_cap.reset()
      return
    radar_ok = bool(sm.valid['radarState'] and sm.alive['radarState'])
    allowed = (self.mpc.mode == 'acc' and not cs.leftBlinker and not cs.rightBlinker
               and not force_slow_decel and not carrot.lane_change_active and not self.output_should_stop)
    # timed on the radar measurement radarState was built from (radard republishes a track sample until a new one
    # comes); liveTracks is stamped on time.monotonic() at publication (messaging.new_message), so now - it is its age
    now = time.monotonic() if now is None else now
    t_tracks = sm['radarState'].liveTracksMonoTime * 1e-9
    need = self.lead2_predecel.update(sm['radarState'], cs.vEgo, allowed, t_tracks, now, radar_ok=radar_ok)
    # what was finally commanded last plan (after the signal prepare and the Bolt hook), else what the car does
    previous = cs.aEgo if self.lead2_predecel_previous is None else self.lead2_predecel_previous
    uncapped = self.output_a_target
    self.output_a_target = self.lead2_predecel_cap.apply(self.output_a_target, previous, need)
    if self.lead2_predecel_cap.cap is not None or need is not None:
      # Coasting must not cancel it downstream.
      self.coasting_target = 0.0
      self.coasting.reset()
    if self.output_a_target < uncapped:
      self.lead2_predecel_cut = float(uncapped - self.output_a_target)
      self.output_v_target_now = min(self.output_v_target_now, max(0., cs.vEgo + self.output_a_target * self.dt))
      self.output_j_target_now = (self.output_a_target - previous) / self.dt
      # the MPC starts its next plan from what was commanded
      self.a_desired = min(self.a_desired, self.output_a_target)

  def apply_cutin_early(self, sm, carrot, reset_state, force_slow_decel, now=None):
    """Cap the final target for a car cutting in close (cutin_early_brake.py), as apply_lead2_predecel does: after the
    plan, only lowering aTarget, vTargetNow, jTargetNow and the MPC's next start following only on frames where it
    did. After Lead2Predecel, from the same last final output, so with both on the deeper cap wins and neither eases
    in faster than its own jerk."""
    cs = sm['carState']
    self.cutin_early_cut = 0.0
    # our own turn signal or lane change: let go, and nothing turns on for 3 s after (cutin_early_brake.py), counted
    # through a pedal press too
    signal = bool(cs.leftBlinker or cs.rightBlinker or carrot.lane_change_active)
    now = time.monotonic() if now is None else now
    self.cutin_early_live = (self.cutin_early_enabled and not self.e2e_1p0 and not reset_state and not cs.gasPressed
                             and not cs.brakePressed and not cs.standstill and math.isfinite(cs.vEgo)
                             and not (cs.ascmPathDataInvalid and cs.vEgo >= RADAR_UNSURE_V))
    if not self.cutin_early_live:
      self.cutin_early.reset()
      self.cutin_early_cap.reset()
      if signal:
        self.cutin_early.note_signal(now)
      return
    radar_ok = bool(sm.valid['radarState'] and sm.alive['radarState'])
    allowed = self.mpc.mode == 'acc' and not force_slow_decel and not self.output_should_stop
    t_tracks = sm['radarState'].liveTracksMonoTime * 1e-9
    need = self.cutin_early.update(sm['radarState'], cs.vEgo, allowed, signal, t_tracks, now, radar_ok=radar_ok)
    previous = cs.aEgo if self.cutin_early_previous is None else self.cutin_early_previous
    uncapped = self.output_a_target
    self.output_a_target = self.cutin_early_cap.apply(self.output_a_target, previous, need)
    if self.output_a_target < uncapped:
      # only where the cap wins: coasting must not cancel it downstream
      self.coasting_target = 0.0
      self.coasting.reset()
      self.cutin_early_cut = float(uncapped - self.output_a_target)
      self.output_v_target_now = min(self.output_v_target_now, max(0., cs.vEgo + self.output_a_target * self.dt))
      self.output_j_target_now = (self.output_a_target - previous) / self.dt
      # the MPC starts its next plan from what was commanded, so it takes the car over from there
      self.a_desired = min(self.a_desired, self.output_a_target)

  def apply_signal_stop_prepare(self, sm, carrot, reset_state, now=None):
    from openpilot.selfdrive.carrot.signal_stop_prepare import prepare_lead_blocked
    now = time.monotonic() if now is None else now
    elapsed = now-(now-self.dt) if self._signal_prepare_time is None else now-self._signal_prepare_time
    self._signal_prepare_time = now
    cs = sm['carState']
    active = (carrot.prepare_decision is not None and carrot.prepare_decision.active
              and carrot.prepare_control_active
              and not reset_state and not cs.gasPressed and not cs.brakePressed
              and 5/3.6 < cs.vEgo < 82/3.6 and cs.softHoldActive == 0
              and 0 < elapsed <= .2
              and not self.output_should_stop and self.mpc.mode == 'acc'
              and not prepare_lead_blocked(sm['radarState']))
    previous = cs.aEgo if self._signal_prepare_previous is None else self._signal_prepare_previous
    uncapped = self.output_a_target
    self.output_a_target = self._signal_prepare_accel.apply(self.output_a_target, previous, elapsed, active)
    self._signal_prepare_previous = self.output_a_target
    if active:
      # Coasting must not cancel the requested gentle deceleration downstream.
      self.coasting_target = 0.0
      self.output_v_target_now = min(self.output_v_target_now, max(0., cs.vEgo+self.output_a_target*self.dt))
      self.a_desired = min(self.a_desired, self.output_a_target)
      if self.output_a_target < uncapped:
        self.output_j_target_now = min(self.output_j_target_now, (self.output_a_target-previous)/elapsed)
      # No shouldStop or go request: the existing model owns stopping/handover.

  def apply_signal_start_guard(self, carrot, v_ego=0.0):
    from openpilot.selfdrive.carrot.signal_assist import departed_signal_stop
    if self.upstream_long and departed_signal_stop(v_ego):
      return  # upstream: a stopped-car veto ends once the car has left the stop
    if carrot.start_decision is not None and carrot.start_decision.hold:
      # Explicit departure veto, including the first constrained MPC cycle.
      # Preserve any stronger braking and normal longitudinal/Panda gating.
      self.output_should_stop = True
      self.output_v_target_now = 0.0
      self.output_a_target = min(self.output_a_target, 0.0)

  def apply_e2e_handover_stop(self, sm, carrot):
    # E2E handed back at a standstill with Carrot's ACC holding the stop (a red seen while the car stood): the MPC
    # restarts from the lead-only plan and asked to start for three cycles before it settled (Codex review
    # 2026-12-21). Hold it as the start guard does while Carrot keeps the stop, for 1 s at most.
    if self.e2e_handover_frames <= 0:
      return
    self.e2e_handover_frames -= 1
    cs = sm['carState']
    if carrot.xState.name != 'e2eStopped' or cs.gasPressed or abs(cs.vEgo) > 0.3:
      self.e2e_handover_frames = 0
      return
    self.output_should_stop = True
    self.output_v_target_now = 0.0
    self.output_a_target = min(self.output_a_target, 0.0)

  def apply_lead_model_stop(self, sm, carrot, reset_state, force_slow_decel, now=None):
    """Cap the final target behind a lead while the model ends its path in a stop (lead_model_stop.py), as
    apply_cutin_early does: after the plan, only lowering aTarget, vTargetNow, jTargetNow and the MPC's next start."""
    if not self.lead_model_stop_supported:
      return
    cs, model = sm['carState'], sm['modelV2']
    if self.e2e_1p0 or reset_state or cs.gasPressed or cs.brakePressed or cs.standstill or not len(model.velocity.x):
      self.lead_model_stop.reset()
      self.lead_model_stop_cap.reset()
      return
    allowed = self.mpc.mode == 'acc' and not carrot.lane_change_active and not self.output_should_stop
    # a forced slowdown, as for a frame without communication, brakes by itself and forgets nothing
    valid = not force_slow_decel and all(sm.valid[s] and sm.alive[s] for s in ('radarState', 'modelV2'))
    need = self.lead_model_stop.update(allowed=allowed, v_ego=cs.vEgo, lead=sm['radarState'].leadOne if valid else None,
                                       model_accel=model.action.desiredAcceleration, model_end_speed=model.velocity.x[-1],
                                       now=time.monotonic() if now is None else now)
    previous = cs.aEgo if self.lead_model_stop_previous is None else self.lead_model_stop_previous
    uncapped = self.output_a_target
    self.output_a_target = self.lead_model_stop_cap.apply(self.output_a_target, previous, need, GAS_OFF_JERK if previous > 0. else PREDECEL_JERK)
    if need is not None:  # also behind a plan that slows down by itself: a speed target above the car's speed is gas, and
      # LongControl reads the car's speed anew until the next plan is there
      slowing = min(self.output_a_target, max(cs.aEgo, -2.), 0.)
      self.output_v_target_now = min(self.output_v_target_now, max(0., cs.vEgo + slowing * 2 * self.dt - SPEED_MARGIN))
    if self.output_a_target < uncapped:
      self.coasting_target = 0.0
      self.coasting.reset()
      self.output_v_target_now = min(self.output_v_target_now, max(0., cs.vEgo + self.output_a_target * self.dt))
      self.output_j_target_now = (self.output_a_target - previous) / self.dt
      # the MPC starts its next plan from what was commanded, so it takes the car over from there
      self.a_desired = min(self.a_desired, self.output_a_target)

  def apply_lead_stop_early(self, sm, carrot, reset_state, now=None):
    """Lower the final target for the last metre behind a standing lead (lead_stop_early.py), as apply_lead2_predecel
    does: after everything else, only aTarget, vTargetNow, jTargetNow and the MPC's next start; a stronger plan goes through."""
    if not self.lead_stop_early_supported:
      return
    cs = sm['carState']
    if self.lead_stop_early_count % 20 == 0:
      stopping_accel = self.params.get_float("StoppingAccel") * 0.01  # float as LongControl reads it: no int overflow
      self.lead_stop_early_accel = stopping_accel if math.isfinite(stopping_accel) and stopping_accel < 0. else STOP_ACCEL
    self.lead_stop_early_count += 1
    previous, self.lead_stop_early_published = self.lead_stop_early_published, self.output_a_target
    accel = self.lead_stop_early.update(
      allowed=not self.e2e_1p0 and not reset_state and not cs.gasPressed and not cs.brakePressed,
      v_ego=cs.vEgo, a_target=self.output_a_target, should_stop=self.output_should_stop,
      lead=sm['radarState'].leadOne, stop_distance=carrot.stop_distance,
      t_radar=sm['radarState'].liveTracksMonoTime * 1e-9, now=time.monotonic() if now is None else now,
      radar_ok=bool(sm.valid['radarState'] and sm.alive['radarState']), stopping_accel=self.lead_stop_early_accel)
    if accel is not None and accel < self.output_a_target:
      self.output_j_target_now = (accel - previous) / self.dt  # from the last target sent, the plan's or this one
      self.output_a_target = self.lead_stop_early_published = accel
      self.output_v_target_now = min(self.output_v_target_now, max(0., cs.vEgo + accel * self.dt))
      # the MPC starts its next plan from what was commanded, so it asks for the stop as the car slows down
      self.a_desired = min(self.a_desired, accel)
      self.coasting_target = 0.0
      self.coasting.reset()

  def apply_hkg_smooth_lead_stop(self, sm, carrot, reset_state, force_slow_decel, cutin_predecel_limit, action_t):
    """현대·기아·제네시스(GV80·K8 HEV 등) 정지 레이더 앞차 앞 부드러운 계획 정차 (SmoothLeadStop, 기본 OFF)."""
    if (not self.hkg_enhanced or not self._hkg_smooth_lead_stop
        or getattr(self.CP, "carFingerprint", "") not in SMOOTH_LEAD_STOP_CAR
        or not self.CP.openpilotLongitudinalControl or self.mpc.mode != "acc"
        or self.mpc.source != "lead0" or self.mpc.solution_status != 0
        or reset_state or force_slow_decel or self.fcw or cutin_predecel_limit is not None
        or carrot.lane_change_active or carrot.prepare_control_active
        or (carrot.start_decision and carrot.start_decision.hold)
        or not sm.all_checks(["carState", "carControl", "radarState"])):
      return
    cs = sm["carState"]
    orientation = sm["carControl"].orientationNED
    lead_one = sm["radarState"].leadOne
    lead_two = sm["radarState"].leadTwo
    if (lead_one.status and lead_one.radar and lead_one.radarTrackId >= 0
        and len(self.lead_track_frames) > 0 and self.lead_track_frames[0] >= 10
        and abs(lead_one.vLead) <= 0.25 and abs(lead_one.aLeadK) <= 0.3
        and abs(lead_one.vRel + cs.vEgo) <= 0.3
        and (not lead_two.status or lead_two.radarTrackId == lead_one.radarTrackId
             or lead_two.dRel > lead_one.dRel + 2.0)
        and len(orientation) == 3 and abs(orientation[1]) <= 0.025
        and cs.gearShifter == "drive" and not cs.standstill and not cs.brakePressed and not cs.gasPressed
        and self.output_a_target >= -2.0 and carrot.stop_distance >= 3.2):
      distance = lead_one.dRel - carrot.stop_distance - 0.35
      profile = stopped_lead_profile(cs.vEgo, cs.aEgo, distance, action_t)
      if profile is not None:
        _, accel, jerk, duration = profile
        relief = 0.25 if self.output_a_target >= -1.0 else 0.0
        if accel <= self.output_a_target + relief and (not self.output_should_stop or duration <= action_t + 1.0):
          self.output_a_target = accel
          self.output_j_target_now = jerk
          self.output_v_target_now = min(self.output_v_target_now, max(0.0, cs.vEgo + accel * self.dt))
          self.a_desired = min(self.a_desired, accel)
          self.coasting_target = 0.0
          self.coasting.reset()

  def apply_hkg_stop_go_assist(self, sm, carrot, reset_state, accel_max, v_cruise, force_slow_decel=False):
    """현대·기아·제네시스 CAN-FD 전용 정차·출발 보정 (StopGoLongAssist, 기본 OFF)."""
    if not self.hkg_enhanced:
      return
    if self._hkg_param_count % 20 == 0:
      try:
        self._hkg_stop_go_mode = self.params.get_int("StopGoLongAssist")
        self._hkg_smooth_lead_stop = self.params.get_bool("SmoothLeadStop")
      except Exception:
        self._hkg_stop_go_mode = 0
        self._hkg_smooth_lead_stop = False
    self._hkg_param_count += 1
    cs = sm['carState']
    self.since_standstill = 0.0 if cs.standstill else self.since_standstill + self.dt
    mode = self._hkg_stop_go_mode
    if (mode <= 0 or reset_state or self.mpc.mode != 'acc' or cs.gasPressed or cs.brakePressed
        or carrot.soft_hold_active or carrot.lane_change_active):
      return
    lead = sm['radarState'].leadOne
    allow_relax = not force_slow_decel and self.mpc.source == 'lead0' and not sm['radarState'].leadTwo.status
    a_target = self.output_a_target
    if mode >= 1:
      a_target = stop_guard(a_target, cs.vEgo, lead, carrot.stop_distance)
    if mode >= 3 and allow_relax:
      a_target = soft_stop(a_target, cs.vEgo, lead)
    if (mode >= 2 and allow_relax and v_cruise > cs.vEgo and accel_max > 0
        and carrot.xState.name not in ('e2eStop', 'e2eStopped') and getattr(carrot, 'trafficState', None) is not None
        and carrot.trafficState.name != 'red'
        and departure_go(cs.vEgo, lead, self.since_standstill, self.lead_track_frames[0] >= 3)):
      self.output_should_stop = False
      a_target = max(a_target, min(DEPART_ACCEL, accel_max, (v_cruise - cs.vEgo) / self.dt))
    if a_target != self.output_a_target:
      v_next = max(0., cs.vEgo + a_target * self.dt)
      if a_target < self.output_a_target:
        self.output_v_target_now = min(self.output_v_target_now, v_next)
        self.a_desired = min(self.a_desired, a_target)
      else:
        self.output_v_target_now = max(self.output_v_target_now, v_next)
        self.a_desired = max(self.a_desired, a_target)
      self.output_a_target = a_target

  def apply_hkg_closing_merge_coast(self, sm, carrot, previous_a_target, reset_state):
    """현대·기아·제네시스 CAN-FD 전용 합류부 근접 가속 완화 (GM·EV6·엘란트라 AD 제외)."""
    if not (self.hkg_enhanced and self.hkg_profile.closing_merge_coast and self.CP.openpilotLongitudinalControl):
      return
    cs = sm['carState']
    radar_state = sm['radarState']
    if (self.mpc.mode == 'acc' and getattr(radar_state, 'closingMerge', False)
        and not reset_state and sm['carControl'].longActive
        and not cs.gasPressed and not cs.brakePressed and not cs.leftBlinker and not cs.rightBlinker
        and not carrot.lane_change_active and sm.all_checks(['radarState', 'carState', 'carControl'])):
      ceiling = max(-0.25, previous_a_target - 0.75 * self.dt)
      if self.output_a_target > ceiling:
        self.output_a_target = ceiling
        self.a_desired = min(self.a_desired, ceiling)
        self.output_v_target_now = min(self.output_v_target_now, max(0.0, cs.vEgo + ceiling * self.dt))
        self.output_j_target_now = min(self.output_j_target_now, (ceiling - previous_a_target) / self.dt)
        self.coasting_target = 0.0

  def apply_parallax(self, sm, reset_state, now=None, camera_now=None):
    """The lower of the final target and what Parallax asks for, and a stop when either wants one (parallax.py). As apply_lead_stop_early,
    only aTarget, vTargetNow, jTargetNow and the MPC's next start."""
    if self.parallax_count % 20 == 0:  # once a second
      self.parallax_on = self.params.get_bool(parallax.SETTING)
    self.parallax_count += 1
    cs, long_active = sm['carState'], sm['carControl'].longActive and not reset_state
    action = parallax.request(sm, cs, long_active, time.monotonic() if now is None else now, camera_now)
    pedals, stopped, previous = self.parallax_pedals, self.output_should_stop, self.parallax_pedals.target
    accel, self.output_should_stop = pedals.update(action, self.parallax_on, parallax.openpilot_has_pedals(cs, long_active), cs,
                                                   sm['controlsState'].longControlState, self.output_a_target, stopped, self.dt)
    if self.output_should_stop and not stopped:
      self.output_v_target_now = 0.0
    if accel < self.output_a_target:
      self.output_j_target_now = (accel - previous) / self.dt  # from the last target sent, the plan's or this one
      self.output_a_target = accel
      self.output_v_target_now = min(self.output_v_target_now, max(0., cs.vEgo + accel * self.dt))
      # the MPC starts its next plan from what was commanded
      self.a_desired = min(self.a_desired, accel)
      self.coasting_target = 0.0
      self.coasting.reset()

  def update_coasting(self, sm, carrot, v_cruise_kph, v_cruise, reset_state,
                      force_slow_decel, coasting_turn_blocked, cutin_predecel_limit):
    self.coasting_target = 0.0
    # Reject cheap controller/driver states before walking subscriber health or
    # reading navigation. Every veto still clears the coasting stability history.
    if not self.coasting_percent > 0 or not self.CP.openpilotLongitudinalControl or reset_state or self.reset_decel_timer != 0:
      self.coasting.reset()
      return
    if self.mpc.mode != 'acc' or self.mpc.source != 'cruise' or self.mpc.solution_status != 0:
      self.coasting.reset()
      return
    if force_slow_decel or self.output_should_stop or self.fcw:
      self.coasting.reset()
      return
    cs = sm['carState']
    if cs.gasPressed or cs.brakePressed or cs.carrotCruise or cs.standstill or carrot.soft_hold_active:
      self.coasting.reset()
      return
    if cutin_predecel_limit is not None or coasting_turn_blocked or carrot.atc_active or carrot.lane_change_active:
      self.coasting.reset()
      return
    if (carrot.xState.name not in ('cruise', 'e2eCruise') or carrot.eco_target_speed != 0
        or not abs(self.v_cruise_kph - v_cruise_kph) < 0.001 or not abs(carrot.v_cruise - v_cruise) < 0.001):
      self.coasting.reset()
      return
    if not no_coasting_lead(sm['radarState']) or not sm.all_checks(
        service_list=('carState', 'controlsState', 'selfdriveState', 'radarState', 'modelV2')):
      self.coasting.reset()
      return
    carrot_man = get_carrot_man(sm)
    # An unseen publisher is optional; a seen but stale one still cancels relief.
    if sm.seen['carrotMan'] and carrot_man is None:
      self.coasting.reset()
      return
    ratio = cs.vCluRatio if cs.vCluRatio > 0.5 else 1.0
    external_limit = carrot_man.desiredSpeed * CV.KPH_TO_MS * ratio if carrot_man is not None else 250 * CV.KPH_TO_MS
    self.coasting_target = self.coasting.update(
      enabled=True, percent=self.coasting_percent, set_speed=v_cruise_kph,
      target=v_cruise, external_limit=external_limit, dt=self.dt,
    )

  def publish(
    self,
    sm,
    pm,
    carrot,
    *,
    planner_execution_time=0.0,
    live_tracks_mono_time=0,
    fast_lead_mask=0,
    fast_lead_track_id=-1,
    planning_trigger="modelV2",
    fast_radar_execution_time=0.0,
    fast_lead_reason="inactive",
  ):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks(service_list=['carState', 'controlsState', 'selfdriveState'])

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.deprecated.radarStateMonoTime = sm.logMonoTime['radarState']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time
    longitudinalPlan.plannerExecutionTime = float(planner_execution_time)
    longitudinalPlan.liveTracksMonoTime = int(live_tracks_mono_time)
    longitudinalPlan.fastLeadTrackId = int(fast_lead_track_id)
    longitudinalPlan.fastLeadMask = int(fast_lead_mask)
    longitudinalPlan.planningTrigger = planning_trigger
    longitudinalPlan.fastRadarExecutionTime = float(fast_radar_execution_time)
    longitudinalPlan.fastLeadReason = fast_lead_reason

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.status
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.aTargetBase = float(self.output_a_target_base)
    longitudinalPlan.leadPreviewSeconds = float(self.lead_preview)
    longitudinalPlan.leadPreviewActionTime = float(self.lead_preview_action_time)
    longitudinalPlan.leadPreviewAccel = float(self.lead_preview_accel)
    longitudinalPlan.aChangeCost = float(self.mpc.a_change_cost)
    longitudinalPlan.trafficStopModelLeadOffset = float(carrot.trafficStopModelLeadOffset)
    longitudinalPlan.vTargetNow = float(self.output_v_target_now)
    longitudinalPlan.jTargetNow = float(self.output_j_target_now)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    # E2E: Carrot's traffic light logic only watches, so none of it goes out (GM's resume and pedal tap, the cruise's
    # traffic sign engage and the HUDs read these)
    e2e = self.e2e_1p0
    longitudinalPlan.xState = (2 if e2e and carrot.xState.name in E2E_MASKED_X_STATES else  # e2eCruise
                               carrot.xState.value)
    longitudinalPlan.trafficState = 0 if e2e else carrot.trafficState.value
    longitudinalPlan.signalDetectionSuspended = carrot.signal_detection_suspended
    longitudinalPlan.signalObservationColor = 0 if e2e else carrot.signal_observation_color
    longitudinalPlan.signalAssistAction = (0 if e2e else
                                          1 if carrot.start_decision and carrot.start_decision.hold else
                                          2 if carrot.prepare_control_active else
                                          3 if carrot.signal_green_active else 0)
    longitudinalPlan.cruiseTarget = self.v_cruise_kph
    longitudinalPlan.e2eLong = bool(self.e2e_1p0)
    longitudinalPlan.cruiseCoastingTarget = self.coasting_target
    longitudinalPlan.cruiseCoastingPercent = self.coasting_percent
    longitudinalPlan.lead2PredecelCut = float(self.lead2_predecel_cut)
    longitudinalPlan.lead2PredecelTarget = float(self.lead2_predecel.target)
    longitudinalPlan.lead2PredecelTrackId = int(self.lead2_predecel.b_track_id if self.lead2_predecel.active else -1)
    longitudinalPlan.parallaxCut = float(self.parallax_pedals.cut)
    longitudinalPlan.parallaxStop = int(self.parallax_pedals.stop)
    longitudinalPlan.cutInEarlyCut = float(self.cutin_early_cut)
    longitudinalPlan.cutInEarlyTarget = float(self.cutin_early.target)
    longitudinalPlan.cutInEarlyTrackId = int(self.cutin_early.track_id)
    longitudinalPlan.tFollow = float(self.mpc.t_follow)
    longitudinalPlan.desiredDistance = float(self.mpc.desired_distance)
    longitudinalPlan.events = carrot.events.to_msg()
    longitudinalPlan.myDrivingMode = carrot.myDrivingMode.value

    pm.send('longitudinalPlan', plan_send)
