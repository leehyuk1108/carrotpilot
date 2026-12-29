import math
import numpy as np
from openpilot.cereal import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.cruise_coasting import (
  CruiseCoastingControl, MAX_PLAN_AGE, coasting_relief, no_coasting_lead,
)
from openpilot.selfdrive.controls.lib.creep_start import BRAKE_REQUEST, CreepStart, creep_start_supported
from openpilot.selfdrive.controls.lib.longcontrol_bolt_acc_pedal import BoltAccPedalLongControl, is_bolt_acc_pedal_long
from openpilot.selfdrive.controls.lib.parallax import NO_FIXED_GAS, STAY
from openpilot.selfdrive.controls.lib.upstream_long import uses_upstream_long
from openpilot.selfdrive.carrot.lead_entry import MAX_ENTRY_BRAKE
from opendbc.car.gm.values import is_bolt_camera_long
from opendbc.car.hyundai.values import is_ray_pedal_control

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

HYUNDAI_LONGITUDINAL_KP = 1.0
HYUNDAI_LONGITUDINAL_KI = 0.0
HYUNDAI_LONGITUDINAL_KF = 1.0
STOPPING_ACCEL_DEFAULT = -50  # Params use hundredths of m/s^2
STOPPING_ACCEL_MIN = -100
STOPPING_ACCEL_MAX = -1

# Traverse (user request 2026-12-24, found by the Codex review of the same day): control taken back below vEgoStarting
# (0.4 m/s), as after the driver's gas, sent startAccel (+1.0 with the comma pedal, +2.0 without) whatever the plan said,
# so also behind a standing car with a plan of -0.1 or even -1.1. Such a start now asks for the plan itself until the plan
# asks for more than this. The state stays starting, so everything that follows it is as before (a stop is taken at once,
# the gas/brake hysteresis starts fresh; a pid wait was 0.1-0.16 s late in both, Codex review 2026-12-24 R3). AutoResume's
# RES and gas pulse and the pedal's tap wait too (traverse_pedal.py START_REQUEST_MIN_ACCEL). In five routes the first plan of 13 starts
# from a stop was 0.14-0.32, and with control off below 0.4 m/s and no stop asked for it was above 0.1 in 95 % of 843
# samples (all 120 with the gas down).
START_PLAN_MIN_ACCEL = 0.1  # m/s^2

# Bolt on camera long through the ECM (the Bolt ACC with pedal in BoltPedalLongMode 1, and the same car without a pedal:
# opendbc gm values.is_bolt_camera_long), as StarPilot drives this car in mode 2:
# - a stop ramps only to -0.25 m/s^2 (StarPilot's stopAccel here), not carrot's StoppingAccel (default -0.5); a
#   weaker StoppingAccel still applies. In rlogs 00000028--02c4808d1b--18 and --21 the ramp to -0.5 raised the
#   brake from about 25-33 to 40-51 at 0.16-0.38 m/s, just before the stop.
# - a start behind a lead that the plan wants slower than 0.25 m/s^2 follows the plan (StarPilot's lead gap settle),
#   but with at least 0.15 m/s^2: starting already lets go of the stop hold, so a plan of 0 would leave the car on no
#   torque at all (StarPilot's own floor of 0 has the one-pedal regen hold behind it); otherwise CP.startAccel. In the
#   same rlog the fixed startAccel 1.0 held gas 673 for 0.7 s while the ECM let go of its hold, and the car then
#   jumped at 1.4 m/s^2 against a plan of 0.21.
BOLT_MODE_1_STOP_ACCEL = -0.25
BOLT_MODE_1_PLAN_START_MAX_ACCEL = 0.25
BOLT_MODE_1_PLAN_START_MIN_ACCEL = 0.15
# Uphill starts of the same cars (user report 2026-12-02, rlogs 0000005b--a8dd19d66c--10 and --12 of 2efbab78; the pitch
# compensation now always on for them is in opendbc gm carcontroller, which makes a start the level-road one):
# - a start at its own request (not following a slow plan behind a lead: that one stays the plan's) whose wheels have
#   stood BOLT_START_STALL_GRACE with the ECM active gets its request raised by BOLT_START_STALL_RATE per second of
#   standing, up to BOLT_START_STALL_MAX on top; rolling keeps what was reached and does not count. On level ground the
#   wheels turned 0.68-0.81 s after the ECM let go (5 starts, rlogs 00000054 and 00000028--21), so this is only a
#   fallback for a start still short of the road: on a 6.7 % grade --10 stood 1.8 s on gas 370 (0.55 m/s^2) until the
#   driver's gas, while the stock camera asked for 1280-1500 at the same time. Never with a lead (leadOne or leadTwo)
#   within BOLT_START_STALL_LEAD_GAP that is not moving off at BOLT_START_STALL_LEAD_AWAY or more. Codex review
#   2026-12-02: the plan's slow start behind a nearly stopped lead had been raised to 0.65 (and to 1.05 with the plan
#   just above 0.25, or with only leadTwo), and a roll followed by a stop had added the rolling time at once.
# - from a start from a stop into pid the request is held under a ceiling that starts at the last starting request and
#   rises BOLT_START_HANDOFF_RATE, until it passes the accel limit (at most BOLT_START_HANDOFF_TIME: 0.15 -> 2.0 takes
#   1.85 s), so neither its end nor pid meeting it in between lets a step through; falls are free and a release after one
#   goes up to the ceiling. --12 went 0.55 -> 1.45 m/s^2 (gas 370 -> 992) in one step and the car jumped at 1.48 m/s^2;
#   level starts stepped 0.55 -> 0.40-0.85.
BOLT_START_STALL_GRACE = 1.0  # s
BOLT_START_STALL_RATE = 0.5  # m/s^2 per s
BOLT_START_STALL_MAX = 0.5  # m/s^2
BOLT_START_STALL_LEAD_GAP = 20.0  # m
BOLT_START_STALL_LEAD_AWAY = 1.0  # m/s
BOLT_START_HANDOFF_TIME = 2.0  # s
BOLT_START_HANDOFF_RATE = 1.0  # m/s^3

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP, active, long_control_state, v_ego,
                             should_stop, brake_pressed, cruise_standstill, a_ego, stopping_accel, radarState):
  stopping_condition = should_stop
  stopping_accel = stopping_accel if stopping_accel < 0.0 else -0.5
  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)
  started_condition = v_ego > CP.vEgoStarting

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        if starting_condition and CP.startingState:
          long_control_state = LongCtrlState.starting
        else:
          long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition and CP.startingState:
        long_control_state = LongCtrlState.starting
      elif starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state in [LongCtrlState.starting, LongCtrlState.pid]:
      if stopping_condition:
        leadOne = radarState.leadOne
        fcw_stop = leadOne.status and leadOne.dRel < 4.0
        if a_ego > stopping_accel or fcw_stop:
          long_control_state = LongCtrlState.stopping
        elif long_control_state == LongCtrlState.starting:
          long_control_state = LongCtrlState.stopping
      elif started_condition:
        long_control_state = LongCtrlState.pid
  return long_control_state

class LongControl:
  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController((CP.longitudinalTuning.kpBP, CP.longitudinalTuning.kpV),
                             (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             k_f=CP.longitudinalTuning.kf, rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.upstream_long = uses_upstream_long(CP)
    self.recent_gas_time = 0.0  # upstream_long only
    self.coasting = CruiseCoastingControl()


    self.params = Params()
    self.readParamCount = 0
    self._refresh_stopping_accel()
    self.j_lead = 0.0

    ray_pedal_control = is_ray_pedal_control(CP)
    self.hyundai_fixed_longitudinal_tuning = CP.brand == "hyundai" and not ray_pedal_control
    if self.hyundai_fixed_longitudinal_tuning:
      self._apply_hyundai_longitudinal_tuning()
    elif ray_pedal_control:
      self._refresh_longitudinal_tuning()
    elif CP.brand == "toyota":
      self._apply_toyota_longitudinal_tuning()

    self.use_accel_pid = False
    if CP.brand == "toyota":
      self.use_accel_pid = True

    # Bolt ACC with a comma pedal in StarPilot mode (BoltPedalLongMode 2) runs StarPilot's LongControl for that car
    # instead of the code below.
    self.bolt_acc_pedal = BoltAccPedalLongControl(CP) if is_bolt_acc_pedal_long(CP) else None
    if self.bolt_acc_pedal is not None:
      self.pid = self.bolt_acc_pedal.pid  # controlsd logs pid.p/i/f

    # The Bolt ACC with pedal in mode 1 passes the ECM's ACC standstill on so its controller can tap the pedal to leave
    # it, which needs a starting request; so the standstill must not hold off starting here (gas interceptor rule).
    self.ignore_cruise_standstill = (getattr(CP, "carFingerprint", "") == "CHEVROLET_BOLT_ACC_PEDAL" and
                                     bool(getattr(CP, "enableGasInterceptorDEPRECATED", False)))
    self.bolt_acc_pedal_mode_1 = self.ignore_cruise_standstill and self.bolt_acc_pedal is None
    # Mode 1's start and stop below also apply to the same car on camera long without a pedal (user request 2026-11-28):
    # one ECM and one 0x2CB lookup. Only waiting on the ECM's standstill differs (no pedal to tap it away).
    self.bolt_camera_long = self.bolt_acc_pedal is None and is_bolt_camera_long(CP)
    self.start_needs_plan = (getattr(CP, "carFingerprint", "") == "CHEVROLET_TRAVERSE" and
                             bool(CP.openpilotLongitudinalControl))  # START_PLAN_MIN_ACCEL
    self.start_waits_for_plan = False
    # GM engine cars: brake off first, gas once the car rolls and the lead leaves (creep_start.py)
    self.creep_start = CreepStart(DT_CTRL) if creep_start_supported(CP) else None
    self.bolt_start_frames = 0  # frames of this start with the ECM out of its standstill
    self.bolt_start_boost = 0.0  # added to this start's request (BOLT_START_STALL_*)
    self.bolt_handoff_frames = 0  # frames left of the starting -> pid rise limit
    self.bolt_handoff_ceiling = 0.0  # the rising ceiling of that limit
    self.bolt_start_from_stop = False  # this start has had the wheels still (only such a start eases into pid)

  def _refresh_stopping_accel(self):
    try:
      value = float(self.params.get_float("StoppingAccel"))
    except (TypeError, ValueError):
      value = STOPPING_ACCEL_DEFAULT
    # 0 or above is not a deceleration (the menu stops at -1): treat it like a broken value.
    if not math.isfinite(value) or value >= 0:
      value = STOPPING_ACCEL_DEFAULT
    # Enforce the menu bounds even for stale Params or direct writes.
    self.stopping_accel = min(STOPPING_ACCEL_MAX, max(STOPPING_ACCEL_MIN, value)) * 0.01

  def _apply_hyundai_longitudinal_tuning(self):
    # Hyundai, Kia, and Genesis all use the opendbc "hyundai" brand. Keep the
    # complete acceleration/deceleration feedforward path intact instead of
    # allowing a stale or unsafe persistent tuning value to override it.
    self.pid._k_p = ([0.0], [HYUNDAI_LONGITUDINAL_KP])
    self.pid._k_i = ([0.0], [HYUNDAI_LONGITUDINAL_KI])
    self.pid.k_f = HYUNDAI_LONGITUDINAL_KF

  def _refresh_longitudinal_tuning(self):
    if self.hyundai_fixed_longitudinal_tuning:
      self._apply_hyundai_longitudinal_tuning()
    elif self.CP.brand == "toyota":
      self._apply_toyota_longitudinal_tuning()
    elif len(self.CP.longitudinalTuning.kpBP) == 1 and len(self.CP.longitudinalTuning.kiBP) == 1:
      longitudinalTuningKpV = self.params.get_float("LongTuningKpV") * 0.01
      longitudinalTuningKiV = self.params.get_float("LongTuningKiV") * 0.001
      self.pid._k_p = (self.CP.longitudinalTuning.kpBP, [longitudinalTuningKpV])
      self.pid._k_i = (self.CP.longitudinalTuning.kiBP, [longitudinalTuningKiV])
      self.pid.k_f = self.params.get_float("LongTuningKf") * 0.01

  def _apply_toyota_longitudinal_tuning(self):
    # Toyota's CarController closes the acceleration loop at the PCM send rate.
    # Pass the planner target through; a second acceleration PID here feeds
    # measured-acceleration noise and duplicate correction into that loop.
    self.pid._k_p = ([0.0], [0.0])
    self.pid._k_i = ([0.0], [0.0])
    self.pid.k_f = 1.0

  def _update_bolt_start(self, prev_state, CS, long_plan, radarState):
    """BOLT_START_STALL_* and BOLT_START_HANDOFF_* for the Bolt on camera long (see the constants)."""
    starting = self.long_control_state == LongCtrlState.starting
    follows_plan = getattr(long_plan, 'hasLead', False) and long_plan.aTarget <= BOLT_MODE_1_PLAN_START_MAX_ACCEL
    lead_close = any(lead.status and lead.dRel < BOLT_START_STALL_LEAD_GAP and lead.vLead < BOLT_START_STALL_LEAD_AWAY
                     for lead in (radarState.leadOne, radarState.leadTwo))
    if not starting or follows_plan or lead_close or CS.cruiseState.standstill or not CS.cruiseState.enabled:
      # not starting, a slow start behind a lead, a lead close and not moving off, or the ECM in its standstill (mode 1
      # still tapping it away, or its hold back on) or off: nothing to raise, and the stall time starts over
      self.bolt_start_frames = 0
      self.bolt_start_boost = 0.0
    elif CS.standstill:
      self.bolt_start_frames += 1  # only time standing counts, so a roll and a stop again is no jump
      stalled = self.bolt_start_frames * DT_CTRL - BOLT_START_STALL_GRACE
      self.bolt_start_boost = float(np.clip(stalled * BOLT_START_STALL_RATE, 0.0, BOLT_START_STALL_MAX))
    if starting and CS.standstill:
      self.bolt_start_from_stop = True
    if prev_state == LongCtrlState.starting and self.long_control_state == LongCtrlState.pid and self.bolt_start_from_stop:
      # only a start from a stop: engaging or the driver's gas ending at speed also passes starting (Codex review P2)
      self.bolt_handoff_frames = int(round(BOLT_START_HANDOFF_TIME / DT_CTRL))
      self.bolt_handoff_ceiling = max(0.0, float(self.last_output_accel))  # below 0 only when Parallax braked in the start
    elif self.long_control_state != LongCtrlState.pid:
      self.bolt_handoff_frames = 0
    if not starting:
      self.bolt_start_from_stop = False

  def _update_start_waits_for_plan(self, prev_state, v_ego, a_target):
    """A start that takes control back at walking pace waits for a plan that asks to go (START_PLAN_MIN_ACCEL)."""
    if self.long_control_state != LongCtrlState.starting:
      self.start_waits_for_plan = False
    elif prev_state == LongCtrlState.off:
      self.start_waits_for_plan = v_ego < self.CP.vEgoStarting
    if a_target > START_PLAN_MIN_ACCEL + 1e-6:  # the plan is a Float32: its 0.1 is a little more than 0.1
      self.start_waits_for_plan = False

  def _creep_start_limit(self, prev_state, request, go, CS, radarState, pitch):
    if self.long_control_state not in (LongCtrlState.starting, LongCtrlState.pid):
      self.creep_start.reset()
      return request
    # a start from a stop: LongControl held it, or control came at a standstill or walking pace, or the plan braked in it
    if prev_state == LongCtrlState.stopping or (prev_state == LongCtrlState.off and CS.vEgo < self.CP.vEgoStarting) or \
       (self.long_control_state == LongCtrlState.starting and request < BRAKE_REQUEST):
      self.creep_start.begin()
    if self.creep_start.active and self.creep_start.rolled_back and go:
      request = max(request, self.CP.startAccel)  # pid's speed error alone is too little to catch the car (Codex Q4)
    return self.creep_start.limit(request, go, CS.vEgo, radarState.leadOne, pitch)

  def _upstream_lead_handover(self, output_accel, active, CS, should_stop, t_since_plan, radarState, entry_accel):
    """Upstream's no gas toward a close, slower lead just after the driver's gas, and its brake while a closing lead's
    plan settles after engaging (carrot/lead_entry.py)."""
    # On re-entry the reset plan can still contain the driver's positive aEgo.
    # Never add propulsion toward a close, slowing lead during that handover.
    self.recent_gas_time = 1.0 if getattr(CS, "gasPressed", False) else max(0., self.recent_gas_time - DT_CTRL)
    pid = self.long_control_state == LongCtrlState.pid
    if (self.hyundai_fixed_longitudinal_tuning and self.recent_gas_time > 0. and pid and output_accel > 0.
        and not CS.gasPressed and 0.3 < CS.vEgo < 3.0):
      lead = radarState.leadOne
      if lead.status and lead.radar and 0. < lead.dRel < 8. and lead.vRel < -0.2:
        output_accel = 0.

    # A preview may replace stale propulsion, never soften an MPC braking request.
    if (entry_accel is not None and active and pid and not should_stop and not CS.gasPressed and not CS.brakePressed
        and 0. <= t_since_plan <= .12 and -MAX_ENTRY_BRAKE <= entry_accel <= 0.):
      output_accel = min(output_accel, entry_accel)
    return output_accel

  def reset(self):
    if self.bolt_acc_pedal is not None:
      self.bolt_acc_pedal.reset()
    self.pid.reset()
    self.coasting.reset()

  def update(self, active, CS, long_plan, accel_limits, t_since_plan, radarState, pitch=0.0, *, entry_accel=None):

    soft_hold_active = CS.softHoldActive > 0
    a_target_ff = long_plan.aTarget
    v_target_now = long_plan.vTargetNow
    j_target_now = long_plan.jTargetNow
    should_stop = long_plan.shouldStop

    if self.bolt_acc_pedal is not None:
      output_accel = self.bolt_acc_pedal.update(active, CS, a_target_ff, should_stop, accel_limits,
                                                has_lead=long_plan.hasLead, soft_hold_active=soft_hold_active)
      self.long_control_state = self.bolt_acc_pedal.long_control_state
      self.last_output_accel = output_accel
      return self.last_output_accel, a_target_ff, j_target_now

    self.readParamCount += 1
    if self.readParamCount >= 100:
      self.readParamCount = 0
      self._refresh_stopping_accel()
    elif self.readParamCount == 10:
      self._refresh_longitudinal_tuning()


    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    if self.creep_start is not None:
      self.creep_start.observe(CS.vEgoRaw, radarState.leadOne)

    prev_long_control_state = self.long_control_state
    self.long_control_state = long_control_state_trans(self.CP, active, self.long_control_state, CS.vEgo,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill and not self.ignore_cruise_standstill,
                                                       CS.aEgo, self.stopping_accel, radarState)
    if active and soft_hold_active:
      self.long_control_state = LongCtrlState.stopping
    if self.bolt_camera_long and not self.ignore_cruise_standstill and CS.cruiseState.standstill and \
       (self.long_control_state == LongCtrlState.starting or
        (self.long_control_state == LongCtrlState.pid and CS.standstill)):
      # The Bolt on camera long without a pedal waits on the ECM's standstill (the driver's RES or gas ends it). When
      # the plan let go of the stop before the ECM's standstill came in, starting had already released the FullStop /
      # 0xD hold and asked for gas with the ECM in standstill: go back to stopping and hold (Codex review 2026-11-28
      # R2-1). The same once pid has brought the car to a stop without the plan's stop (R3-1); while the wheels still
      # turn pid goes on. Mode 1 taps the pedal instead (ignore_cruise_standstill).
      self.long_control_state = LongCtrlState.stopping
    if self.bolt_camera_long:
      self._update_bolt_start(prev_long_control_state, CS, long_plan, radarState)

    if self.creep_start is not None and self.creep_start.active and should_stop and CS.vEgoRaw < 0.0 and \
       self.long_control_state == LongCtrlState.pid:
      # pid keeps a stop while aEgo is under the stopping accel, which rolling back faster and faster is as well: a second
      # without gas and brake (Codex 2026-12-25 T1)
      self.long_control_state = LongCtrlState.stopping

    if self.start_needs_plan:
      self._update_start_waits_for_plan(prev_long_control_state, CS.vEgo, a_target_ff)

    # not for a stop pid has not handed to stopping yet (Codex 2026-12-25 S1)
    parallax_stop = getattr(long_plan, 'parallaxStop', 0)
    creep_go = self.creep_start is not None and not should_stop and parallax_stop != STAY and self.creep_start.wants_gas(a_target_ff, pitch)

    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel

      if soft_hold_active:
        output_accel = self.CP.stopAccel
      stop_target = max(self.stopping_accel, BOLT_MODE_1_STOP_ACCEL) if self.bolt_camera_long else self.stopping_accel
      # Restore the original one-way ramp. Do not unwind stronger braking.
      if output_accel > stop_target:
        output_accel = min(output_accel, 0.0)
        output_accel -= self.CP.stoppingDecelRate * DT_CTRL
      self.reset()

    elif self.long_control_state == LongCtrlState.starting:
      output_accel = self.CP.startAccel
      if self.creep_start is not None and not creep_go:
        # also once a start has begun: a plan that brakes without its stop, or holds still, is no reason for the gas
        # (Codex 2026-12-25 R1, N8)
        output_accel = float(np.clip(a_target_ff, accel_limits[0], 0.0))
      elif self.start_waits_for_plan and not (self.creep_start is not None and self.creep_start.rolled_back):
        output_accel = float(np.clip(a_target_ff, accel_limits[0], accel_limits[1]))
      if self.bolt_camera_long and getattr(long_plan, 'hasLead', False) and \
         a_target_ff <= BOLT_MODE_1_PLAN_START_MAX_ACCEL:
        output_accel = float(np.clip(a_target_ff, BOLT_MODE_1_PLAN_START_MIN_ACCEL, self.CP.startAccel))
      if self.bolt_camera_long:
        output_accel += self.bolt_start_boost
      if parallax_stop == STAY or parallax_stop == NO_FIXED_GAS and a_target_ff <= START_PLAN_MIN_ACCEL + 1e-6 and not creep_go:
        # Parallax brakes, or this is the start from its stop: no gas against the target (lib/parallax.py)
        output_accel = min(output_accel, float(np.clip(a_target_ff, accel_limits[0], accel_limits[1])))
      self.reset()

    else:  # LongCtrlState.pid
      target = getattr(long_plan, 'cruiseCoastingTarget', 0.0)
      percent = getattr(long_plan, 'cruiseCoastingPercent', 0)
      relief = 0.0
      if (target > 0.0 and percent > 0 and self.CP.openpilotLongitudinalControl and
          0.0 <= t_since_plan <= MAX_PLAN_AGE and
          long_plan.longitudinalPlanSource == 'cruise' and not long_plan.fcw and not should_stop and
          not CS.brakePressed and not CS.gasPressed and not CS.carrotCruise and
          abs(long_plan.cruiseTarget - CS.vCruise) < 0.001 and
          not CS.cruiseState.standstill and no_coasting_lead(radarState) and
          math.isfinite(CS.aEgo) and math.isfinite(a_target_ff) and math.isfinite(v_target_now) and
          accel_limits[1] >= 0.0):
        relief = coasting_relief(CS.vEgo, target, percent)
      if relief == 0.0:
        self.coasting.reset()
      if self.use_accel_pid:
        error = a_target_ff - CS.aEgo
      else:
        error = v_target_now - CS.vEgo
      previous_integral = self.pid.i
      output_accel = self.pid.update(error, speed=CS.vEgo, feedforward=a_target_ff)
      if relief > 0.0 and output_accel < 0.0:
        # Preserve the ordinary PID exactly for positive commands and at 0%.
        # Do not integrate a speed error whose braking output we are suppressing.
        self.pid.i = previous_integral
        output_accel = self.pid.update(error, speed=CS.vEgo, feedforward=a_target_ff, freeze_integrator=True)
        output_accel = self.coasting.apply(output_accel, relief, DT_CTRL)
      else:
        self.coasting.reset()
      if self.bolt_handoff_frames > 0:
        self.bolt_handoff_frames -= 1
        self.bolt_handoff_ceiling += BOLT_START_HANDOFF_RATE * DT_CTRL
        if output_accel > self.bolt_handoff_ceiling:
          self.pid.i = previous_integral  # no wind-up on what is held back
          output_accel = self.bolt_handoff_ceiling
        if self.bolt_handoff_ceiling >= accel_limits[1]:
          self.bolt_handoff_frames = 0  # past anything pid may ask: plain pid from here on

    if self.creep_start is not None:
      limited = self._creep_start_limit(prev_long_control_state, output_accel, creep_go, CS, radarState, pitch)
      if limited != output_accel and self.long_control_state == LongCtrlState.pid:
        self.pid.i = previous_integral  # no wind-up on what is held back
      output_accel = limited

    if self.upstream_long:
      output_accel = self._upstream_lead_handover(output_accel, active, CS, should_stop, t_since_plan, radarState, entry_accel)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel, a_target_ff, j_target_now
