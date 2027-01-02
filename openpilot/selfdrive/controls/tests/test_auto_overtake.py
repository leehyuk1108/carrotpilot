from datetime import datetime
from types import SimpleNamespace
import unittest

from opendbc.car.drive_profiles import (
  _HYUNDAI_CANFD_FLAG,
  _HYUNDAI_CANFD_REAR_BSM_EXT_FLAG,
  _HYUNDAI_CORNER_RADAR_241_EXT_FLAG,
  has_hyundai_auto_overtake_support,
  is_hyundai_canfd_enhanced,
)
from opendbc.car.hyundai.values import HyundaiExtFlags, HyundaiFlags
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane import KST


def _make_car_state(v_kph=98.0, v_cruise_kph=110.0, *, left_blinker=False, right_blinker=False):
  return SimpleNamespace(
    vEgo=v_kph / 3.6,
    aEgo=0.0,
    vCruise=v_cruise_kph,
    cruiseState=SimpleNamespace(enabled=True, speed=v_cruise_kph / 3.6),
    canValid=True,
    canTimeout=False,
    trailerConnected=False,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
    leftBlindspot=False,
    rightBlindspot=False,
    steeringAngleDeg=0.0,
    steeringTorque=0.0,
    steeringPressed=False,
    gasPressed=False,
    brakePressed=False,
    leftLaneLine=0,
    rightLaneLine=0,
    gearShifter="drive",
    standstill=False,
  )


class TestAutoOvertakeAndIsolation(unittest.TestCase):
  def _new_helper(self, *, has_rear_bsm=True, external_blinker=False, enable_return=True):
    h = DesireHelper(has_rear_bsm=has_rear_bsm)
    h._update_params_periodic = lambda: None
    h._process_sides = lambda car, model, radar, stock_codes=None: None
    h._check_desire_state = lambda model, car, maneuver: None
    h.params_read = True
    h.autoOvertakeEnabled = True
    if enable_return:
      h.autoOvertakeReturnEnabled = True
    h.laneChangeNeedTorque = 0
    h.laneChangeBsd = 0
    h.laneLineCheck = 0
    h.laneChangeDelay = 0.8
    h.boundary_indicator_supported = external_blinker
    h.auto_blinker_mode = 2 if external_blinker else 0
    for side in (h.left, h.right):
      side.lane_available = True
      side.edge_available = False
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.lane_line_info_mod = 0
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False
    return h

  def test_hyundai_flag_bits_match_values_and_isolate_cars(self):
    self.assertEqual(_HYUNDAI_CANFD_FLAG, int(HyundaiFlags.CANFD))
    self.assertEqual(_HYUNDAI_CANFD_REAR_BSM_EXT_FLAG, int(HyundaiExtFlags.CANFD_REAR_BSM))
    self.assertEqual(_HYUNDAI_CORNER_RADAR_241_EXT_FLAG, int(HyundaiExtFlags.CORNER_RADAR_OBJECTS_241))

    gv80_2022 = SimpleNamespace(
      brand="hyundai", carFingerprint="GENESIS_GV80", passive=False, radarUnavailable=False,
      enableBsm=False, flags=int(HyundaiFlags.CANFD), extFlags=int(HyundaiExtFlags.CORNER_RADAR_OBJECTS_241),
    )
    gv80_pe = SimpleNamespace(
      brand="hyundai", carFingerprint="GENESIS_GV80_PE", passive=False, radarUnavailable=False,
      enableBsm=True, flags=int(HyundaiFlags.CANFD), extFlags=int(HyundaiExtFlags.CANFD_REAR_BSM),
    )
    k8_hev = SimpleNamespace(
      brand="hyundai", carFingerprint="KIA_K8_HEV_PE", passive=False, radarUnavailable=False,
      enableBsm=True, flags=int(HyundaiFlags.CANFD), extFlags=int(HyundaiExtFlags.CANFD_REAR_BSM),
    )
    front_only_1e5 = SimpleNamespace(
      brand="hyundai", carFingerprint="KIA_EV4", passive=False, radarUnavailable=False,
      enableBsm=True, flags=int(HyundaiFlags.CANFD), extFlags=0,
    )
    ev6 = SimpleNamespace(
      brand="hyundai", carFingerprint="KIA_EV6", passive=False, radarUnavailable=False,
      enableBsm=True, flags=int(HyundaiFlags.CANFD), extFlags=int(HyundaiExtFlags.CANFD_REAR_BSM),
    )
    elantra_ad = SimpleNamespace(
      brand="hyundai", carFingerprint="HYUNDAI_ELANTRA", passive=False, radarUnavailable=False,
      enableBsm=True, flags=0, extFlags=0,
    )
    traverse = SimpleNamespace(
      brand="gm", carFingerprint="CHEVROLET_TRAVERSE", passive=False, radarUnavailable=False,
      enableBsm=True, flags=int(HyundaiFlags.CANFD), extFlags=int(HyundaiExtFlags.CANFD_REAR_BSM),
    )

    self.assertTrue(is_hyundai_canfd_enhanced(gv80_2022))
    self.assertTrue(has_hyundai_auto_overtake_support(gv80_2022))
    self.assertTrue(has_hyundai_auto_overtake_support(gv80_pe))
    self.assertTrue(has_hyundai_auto_overtake_support(k8_hev))
    self.assertFalse(has_hyundai_auto_overtake_support(front_only_1e5))
    self.assertFalse(has_hyundai_auto_overtake_support(ev6))
    self.assertFalse(has_hyundai_auto_overtake_support(elantra_ad))
    self.assertFalse(has_hyundai_auto_overtake_support(traverse))

  def test_no_rear_bsm_blocks_pass_and_return(self):
    for returning in (False, True):
      h = self._new_helper(has_rear_bsm=False)
      h.auto_overtake_slow_timer = 10.0
      h.auto_overtake_return_pending = returning
      h.auto_overtake_return_wait_timer = 5.0
      h.auto_overtake_return_clear_timer = 3.0
      nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
      radar = SimpleNamespace(leadOne=SimpleNamespace(status=True, dRel=18.0))
      for _ in range(30):
        h.update(_make_car_state(98.0, 110.0), SimpleNamespace(), True, 0.1, nav, radar)
        self.assertEqual(h.lane_change_state, log.LaneChangeState.off)
        self.assertFalse(h.auto_overtake_in_progress or h.auto_overtake_return_pending or h.auto_overtake_return_in_progress)

  def test_overtake_without_enabling_return(self):
    self._check_overtake_with_b1(enable_return=False)

  def test_overtake_and_return_with_b1_external_blinker(self):
    self._check_overtake_with_b1(enable_return=True)

  def _check_overtake_with_b1(self, *, enable_return):
    h = self._new_helper(has_rear_bsm=True, external_blinker=True, enable_return=enable_return)
    self.assertEqual(h.autoOvertakeReturnEnabled, enable_return)
    far_cm = SimpleNamespace(atcType="fork right prepare", xDistToTurn=14000.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    near_cm = SimpleNamespace(atcType="fork right prepare", xDistToTurn=1500.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    self.assertFalse(DesireHelper._atc_blocks_auto_overtake(far_cm))
    self.assertTrue(DesireHelper._atc_blocks_auto_overtake(near_cm))

    car = _make_car_state(98.0, 110.0)
    radar = SimpleNamespace(leadOne=SimpleNamespace(status=True, dRel=18.0))
    model = SimpleNamespace(orientationRate=SimpleNamespace(z=[0.0] * 33), laneLines=[], laneLineProbs=[])
    h.auto_overtake_slow_timer = 9.95
    for _ in range(25):
      h.update(car, model, True, 0.1, far_cm, radar)
      h.update_external_indicators(car, model, True, far_cm, carrot_fresh=True, indicator_valid=True, long_active=True)
      if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break

    self.assertEqual(h.lane_change_state, log.LaneChangeState.laneChangeStarting)
    self.assertEqual(h.lane_change_direction, log.LaneChangeDirection.left)
    self.assertEqual(h.auto_overtake_direction, log.LaneChangeDirection.left)
    self.assertEqual(h.auto_turn_signal, log.LaneChangeDirection.left)
    self.assertTrue(h.auto_turn_signal_lane_change)

    # B1 physical lamp echo must not cancel the ongoing pass or return scheduling
    echo_car = _make_car_state(92.0, 110.0, left_blinker=True)
    h.update(echo_car, model, True, 0.1, far_cm, radar)
    h.update_external_indicators(echo_car, model, True, far_cm, carrot_fresh=True, indicator_valid=True, long_active=True)
    self.assertTrue(h.auto_overtake_in_progress)
    self.assertEqual(h.auto_turn_signal, log.LaneChangeDirection.left)

    # Finishing a pass should only schedule a return when explicitly enabled.
    h.crossing.since = 0.2
    h.lane_change_state = log.LaneChangeState.laneChangeFinishing
    h.lane_change_ll_prob = 0.995
    clear_radar = SimpleNamespace(leadOne=SimpleNamespace(status=False, dRel=0.0))
    h.update(_make_car_state(102.0, 110.0), model, True, 0.0, far_cm, clear_radar)
    self.assertEqual(h.lane_change_state, log.LaneChangeState.off)
    self.assertFalse(h.auto_overtake_in_progress)
    self.assertEqual(h.auto_overtake_return_pending, enable_return)

    # Wait 5 s + 3 s right-lane clear -> automatic right-lane return + B1 right signal
    fast_car = _make_car_state(106.0, 110.0)
    for _ in range(135):
      h.update(fast_car, model, True, 0.1, far_cm, clear_radar)
      h.update_external_indicators(fast_car, model, True, far_cm, carrot_fresh=True, indicator_valid=True, long_active=True)
      if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break

    if not enable_return:
      self.assertEqual(h.lane_change_state, log.LaneChangeState.off)
      self.assertFalse(h.auto_overtake_return_pending or h.auto_overtake_return_in_progress)
      self.assertEqual(h.auto_turn_signal, log.LaneChangeDirection.none)
      return

    self.assertEqual(h.lane_change_state, log.LaneChangeState.laneChangeStarting)
    self.assertEqual(h.lane_change_direction, log.LaneChangeDirection.right)
    self.assertTrue(h.auto_overtake_return_in_progress)
    self.assertEqual(h.auto_overtake_direction, log.LaneChangeDirection.right)
    self.assertEqual(h.auto_turn_signal, log.LaneChangeDirection.right)

  def test_preemptive_fast_approach_overtake_on_highway(self):
    h = self._new_helper(has_rear_bsm=True)
    nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    car = _make_car_state(108.0, 110.0)
    car.naviMotorway = True
    car.leftLaneLine = 10
    car.vehicleNaviCurrentLane = 2
    car.vehicleNaviLaneCount = 3
    radar = SimpleNamespace(leadOne=SimpleNamespace(
      status=True, radar=True, radarTrackId=7, dRel=55.0, vLead=80.0 / 3.6, aLeadK=0.0,
    ))
    for _ in range(20):
      h.update(car, SimpleNamespace(), True, 0.1, nav, radar)
      if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    self.assertEqual(h.lane_change_state, log.LaneChangeState.laneChangeStarting)
    self.assertEqual(h.lane_change_direction, log.LaneChangeDirection.left)
    self.assertTrue(h.auto_overtake_fast_triggered)

  def test_driver_countersteer_vetoes_pass_and_return_without_retry(self):
    nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for passing in (True, False):
      for phase in ("waiting", "starting", "finishing"):
        h = self._new_helper(has_rear_bsm=True)
        h.laneChangeDelay = 2.0 if phase == "waiting" else 0.0
        radar = SimpleNamespace(leadOne=SimpleNamespace(status=passing, dRel=18.0))
        v_kph = 98.0 if passing else 105.0
        if passing:
          h.auto_overtake_slow_timer = 9.95
        else:
          h.auto_overtake_return_pending = True
          h.auto_overtake_return_wait_timer = 5.0
          h.auto_overtake_return_clear_timer = 3.0
        target = log.LaneChangeState.preLaneChange if phase == "waiting" else log.LaneChangeState.laneChangeStarting
        for _ in range(40):
          h.update(_make_car_state(v_kph, 110.0), SimpleNamespace(), True, 0.1, nav, radar)
          if h.lane_change_state == target:
            break
        if phase == "finishing":
          for _ in range(30):
            h.update(_make_car_state(v_kph, 110.0), SimpleNamespace(), True, 0.0, nav, radar)
            if h.lane_change_state == log.LaneChangeState.laneChangeFinishing:
              break
        self.assertEqual(h.lane_change_state, log.LaneChangeState.laneChangeFinishing if phase == "finishing" else target)

        veto_car = _make_car_state(v_kph, 110.0)
        veto_car.steeringPressed = True
        veto_car.steeringTorque = -1.5 if passing else 1.5
        h.update(veto_car, SimpleNamespace(), True, 0.1, nav, radar)
        self.assertEqual(h.lane_change_state, log.LaneChangeState.off)
        self.assertFalse(h.auto_overtake_in_progress or h.auto_overtake_return_pending or h.auto_overtake_return_in_progress)
        self.assertGreater(h.auto_overtake_cooldown, 0.0)

  def test_bus_lane_and_yellow_centerline_block_overtake(self):
    h = self._new_helper(has_rear_bsm=True)
    # 1. City yellow centerline (20) blocks overtake
    city_car = _make_car_state(70.0, 90.0)
    city_car.leftLaneLine = 20
    self.assertFalse(h._overtake_lane_confirmed(city_car))

    # 2. Gyeongbu Expressway weekday 10:00 KST in Lane 2 -> bus lane operating blocks overtake into Lane 1
    h._bus_lane_now_kst = datetime(2026, 5, 13, 10, 0, tzinfo=KST)  # Wednesday
    hw_car = _make_car_state(95.0, 110.0)
    hw_car.naviMotorway = True
    hw_car.leftLaneLine = 30  # blue dashed bus lane
    hw_car.vehicleNaviCurrentLane = 2
    hw_car.vehicleNaviLaneCount = 4
    hw_car.vehicleGps = SimpleNamespace(valid=True, latitude=37.39914, longitude=127.10024, headingValid=False, headingDeg=0.0)
    blocked, off_hours = h._bus_lane_overtake_status(hw_car, None, update_hold=True)
    self.assertTrue(blocked)
    self.assertFalse(off_hours)

    # 3. Gyeongbu Expressway weekday 22:30 KST (off-hours) -> allows pass over blue dashed line
    h._bus_lane_now_kst = datetime(2026, 5, 13, 22, 30, tzinfo=KST)
    h.auto_overtake_blue_lane_hold = 0.0
    blocked_off, off_hours = h._bus_lane_overtake_status(hw_car, None, update_hold=True)
    self.assertFalse(blocked_off)
    self.assertTrue(off_hours)
    self.assertTrue(h._overtake_lane_confirmed(hw_car, allow_blue_dashed=off_hours))

  def test_preemptive_overtake_preblink_and_manual_stalk_priority(self):
    h = self._new_helper(has_rear_bsm=True, external_blinker=True, enable_return=True)
    h.laneChangeDelay = 0.0
    nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    car = _make_car_state(98.0, 110.0)
    radar = SimpleNamespace(leadOne=SimpleNamespace(status=True, dRel=18.0))
    model = SimpleNamespace(orientationRate=SimpleNamespace(z=[0.0] * 33), laneLines=[], laneLineProbs=[])
    h.auto_overtake_slow_timer = 9.95
    h.auto_overtake_left_clear_timer = 0.20
    h.update(car, model, True, 0.1, nav, radar)
    h.update(car, model, True, 0.1, nav, radar)
    h.update_external_indicators(car, model, True, nav, carrot_fresh=True, indicator_valid=True, long_active=True)
    self.assertEqual(h.lane_change_state, log.LaneChangeState.preLaneChange)
    self.assertEqual(h.auto_turn_signal, log.LaneChangeDirection.left)

    pre_blink_m = 0.0
    for _ in range(30):
      if h.lane_change_state != log.LaneChangeState.preLaneChange:
        break
      pre_blink_m += car.vEgo * 0.05
      h.update(car, model, True, 0.1, nav, radar)
      h.update_external_indicators(car, model, True, nav, carrot_fresh=True, indicator_valid=True, long_active=True)
      self.assertEqual(h.auto_turn_signal, log.LaneChangeDirection.left)
    self.assertEqual(h.lane_change_state, log.LaneChangeState.laneChangeStarting)
    self.assertGreaterEqual(pre_blink_m, 19.0)

    # 운전자가 반대 방향 또는 래치 수동 깜빡이를 켜면 자동 깜빡이를 즉시 해제하고 수동을 우선한다.
    manual_car = _make_car_state(98.0, 110.0, right_blinker=True)
    manual_car.blinkerLever = 2
    h.update(manual_car, model, True, 0.1, nav, radar)
    h.update_external_indicators(manual_car, model, True, nav, carrot_fresh=True, indicator_valid=True, long_active=True)
    self.assertEqual(h.auto_turn_signal, log.LaneChangeDirection.none)

  def test_centerline_return_guard_ignores_right_yellow_shoulder_but_returns_after_real_left_crossing(self):
    h = self._new_helper(has_rear_bsm=True, external_blinker=True)
    h.centerlineReturnGuard = True
    h.autoOvertakeEnabled = False
    nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    radar = SimpleNamespace(leadOne=SimpleNamespace(status=False, dRel=0.0))
    model = SimpleNamespace(orientationRate=SimpleNamespace(z=[0.0] * 33), laneLines=[], laneLineProbs=[])

    # 1) 우측 황색 갓길선/버스전용차로선(ll=10 또는 0, rl=20) 주행 중에는 절대 우깜빡이 오작동이 발생하지 않아야 한다.
    for ll_code in (10, 0):
      shoulder_car = _make_car_state(68.0, 90.0)
      shoulder_car.leftLaneLine = ll_code
      shoulder_car.rightLaneLine = 20
      h.right.lane_available = True
      h.right.edge_available = True
      h.right.lane_width = 3.2
      for _ in range(45):
        h.update(shoulder_car, model, True, 0.1, nav, radar)
        h.update_external_indicators(shoulder_car, model, True, nav, carrot_fresh=True, indicator_valid=True, long_active=True)
      self.assertFalse(h.centerline_return_active)
      self.assertEqual(h.lane_change_state, log.LaneChangeState.off)
      self.assertEqual(h.auto_turn_signal, log.LaneChangeDirection.none)

    # 2) 왕복 2차로 일반도로에서 좌측 황색 중앙선(ll=20) 주행 중 중앙선을 넘어 역주행 차로(ll=0, rl=20)에 진입하고
    #    우측에 실제 주행 차로(lane_available=True)가 있을 때만 1.5초 후 우측 복귀를 시작한다.
    normal_car = _make_car_state(65.0, 80.0)
    normal_car.leftLaneLine = 20
    normal_car.rightLaneLine = 11
    h.update(normal_car, model, True, 0.1, nav, radar)
    self.assertGreater(h.centerline_left_yellow_hold, 0.0)

    wrong_way_car = _make_car_state(65.0, 80.0)
    wrong_way_car.leftLaneLine = 0
    wrong_way_car.rightLaneLine = 20
    h.right.lane_available = True
    h.right.lane_width = 3.2
    for _ in range(35):
      h.update(wrong_way_car, model, True, 0.1, nav, radar)
      h.update_external_indicators(wrong_way_car, model, True, nav, carrot_fresh=True, indicator_valid=True, long_active=True)
    self.assertTrue(h.centerline_return_active)
    self.assertEqual(h.auto_turn_signal, log.LaneChangeDirection.right)


if __name__ == "__main__":
  unittest.main()
