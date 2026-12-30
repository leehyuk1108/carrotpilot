from types import SimpleNamespace

import math
import re

import pytest

from openpilot.cereal import car
from openpilot.selfdrive.car.cruise import GAS_TAP_LONG_FRAMES, GAS_TAP_LONG_REST_FRAMES, GAS_TAP_MIN_FRAMES, GAS_TAP_MIN_REST_FRAMES, \
  GM_GAP_MENU_FRAMES, ButtonType, VCruiseCarrot, \
  has_gm_gap_menu, is_hold_interlock_active
from openpilot.selfdrive.carrot.cruise_gap import cruise_gap_levels
from openpilot.selfdrive.carrot.bluetooth.model import BLUETOOTH_CANCEL
from openpilot.common.constants import CV
from opendbc.car.gm.carstate import create_stock_long_cancel_button_events


@pytest.mark.parametrize('metric', [True, False])
@pytest.mark.parametrize('speed,button,target', [
  (63, ButtonType.accelCruise, 70), (63, ButtonType.decelCruise, 60),
  (60, ButtonType.accelCruise, 70), (60, ButtonType.decelCruise, 50),
])
def test_long_press_snaps_in_selected_unit_without_conversion_drift(metric, speed, button, target):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._upstream_long = True
  helper.is_metric = metric
  factor = 1 if metric else CV.MPH_TO_KPH
  assert helper._long_button_speed(speed * factor, button) == pytest.approx(target * factor)


def make_cruise_helper(button_kph, cruise_button_mode, carrot_cruise_active, cruise_enabled,
                       cruise_speed_initialized=True, cruise_speed_at_brake=0):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.CP = SimpleNamespace(pcmCruise=False, openpilotLongitudinalControl=True)
  helper.bluetooth_commands = SimpleNamespace(read=lambda **kwargs: None)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (button_kph, ButtonType.accelCruise, False)
  helper._carrot_command = lambda v_cruise_kph, button_type, long_pressed: (v_cruise_kph, button_type, long_pressed)
  helper._update_cruise_state = lambda CS, CC, v_cruise_kph: v_cruise_kph
  helper._add_log = lambda log: None

  helper._paddle_decel_active = False
  helper._activate_cruise = 0
  helper._cancel_timer = 0
  helper.autoCruiseControl = 1
  helper.button_cnt = 0
  helper._resume_button_active = False
  helper.autoCruiseControl_cancel_timer = 0
  helper._cruise_cancel_state = False
  helper._lat_enabled = False
  helper._pause_auto_speed_up = True
  helper._soft_hold_active = 0
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_ready = False
  helper._v_cruise_kph_at_brake = cruise_speed_at_brake
  helper._cruise_speed_initialized = cruise_speed_initialized
  helper._cruise_button_mode = cruise_button_mode
  helper._cruise_speed_unit = 10
  helper._cruise_speed_min = 5
  helper._cruise_speed_max = 161
  helper.navigation_set_speed = False
  helper.disengage_on_accelerator = False
  helper._paddle_mode = 0
  helper.v_ego_kph_set = 70
  helper.carrot_cruise_active = carrot_cruise_active
  helper.frame = 0
  helper._gm_gap_menu = False
  helper._gm_gap_menu_last_press = -GM_GAP_MENU_FRAMES

  CS = car.CarState(cruiseState={"standstill": False})
  CC = car.CarControl(enabled=cruise_enabled)
  return helper, CS, CC


def make_button_tracker():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.button_cnt = 0
  helper.button_prev = ButtonType.unknown
  helper.button_long_time = 40
  helper.button_big_step = False
  helper.long_pressed = False
  helper._cruise_speed_unit_basic = 1
  helper._cruise_speed_unit = 10
  helper._cruise_button_mode = 2
  helper._cruise_button_long_delay = 40
  helper.is_metric = True
  return helper


def test_stock_long_cancel_does_not_latch_the_next_cruise_button():
  helper = make_button_tracker()
  CS = car.CarState(buttonEvents=create_stock_long_cancel_button_events())

  _, button_type, long_pressed = helper._prepare_buttons(CS, 80)
  assert button_type == ButtonType.cancel
  assert not long_pressed
  assert helper.button_cnt == 0

  CS.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=True)]
  helper._prepare_buttons(CS, 80)
  assert helper.button_prev == ButtonType.accelCruise
  assert helper.button_cnt == 1

  CS.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=False)]
  button_kph, button_type, long_pressed = helper._prepare_buttons(CS, 80)
  assert button_type == ButtonType.accelCruise
  assert button_kph == 81
  assert not long_pressed
  assert helper.button_cnt == 0


@pytest.mark.parametrize("cruise_button_mode, button_kph", [(0, 81), (2, 81)])
def test_accel_exits_carrot_cruise_without_increasing_speed(cruise_button_mode, button_kph):
  helper, CS, CC = make_cruise_helper(
    button_kph,
    cruise_button_mode,
    carrot_cruise_active=True,
    cruise_enabled=True,
    cruise_speed_initialized=False,
    cruise_speed_at_brake=90,
  )

  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert not helper.carrot_cruise_active
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("cruise_button_mode, expected_speed", [(0, 81), (2, 90)])
@pytest.mark.parametrize("helper_state", ["resume_speed", "uninitialized"])
def test_accel_always_increases_speed_while_cruise_is_on(cruise_button_mode, expected_speed, helper_state):
  helper, CS, CC = make_cruise_helper(
    81,
    cruise_button_mode,
    carrot_cruise_active=False,
    cruise_enabled=True,
    cruise_speed_initialized=helper_state != "uninitialized",
    cruise_speed_at_brake=95 if helper_state == "resume_speed" else 0,
  )

  assert helper._update_cruise_buttons(CS, CC, 80) == expected_speed
  assert helper._cruise_speed_initialized
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("cruise_speed_at_brake, expected_speed", [(75, 80), (90, 90)])
def test_accel_restores_at_least_brake_speed_while_cruise_is_off(cruise_speed_at_brake, expected_speed):
  helper, CS, CC = make_cruise_helper(
    81,
    cruise_button_mode=0,
    carrot_cruise_active=False,
    cruise_enabled=False,
    cruise_speed_at_brake=cruise_speed_at_brake,
  )

  assert helper._update_cruise_buttons(CS, CC, 80) == expected_speed
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("cruise_button_mode", [0, 2])
def test_accel_keeps_initialized_speed_without_brake_snapshot_while_cruise_is_off(cruise_button_mode):
  helper, CS, CC = make_cruise_helper(81, cruise_button_mode, carrot_cruise_active=False, cruise_enabled=False)

  assert helper._update_cruise_buttons(CS, CC, 80) == 80


@pytest.mark.parametrize(('action', 'expected'), [('accelCruise', 81), ('decelCruise', 79)])
def test_bluetooth_uses_cruise_button_steps(action, expected):
  helper, CS, CC = make_cruise_helper(81, 0, False, True)
  helper._prepare_buttons = VCruiseCarrot._prepare_buttons.__get__(helper)
  helper.button_cnt = 0
  helper.button_long_time = 50
  helper.long_pressed = False
  helper._cruise_speed_unit_basic = 1
  helper._cruise_button_long_delay = 50
  helper.is_metric = True
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: action if allowed else None)
  CS.canValid = True
  CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  CS.cruiseSpeedBigStep = True  # A physical stalk's big-step bit must not affect HID.
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper.button_cnt == 0
  assert len(CS.buttonEvents) == 0  # No fake CAN/CarState events.


@pytest.mark.parametrize('block', ['can', 'available', 'gear', 'button', 'held'])
def test_bluetooth_does_not_override_vehicle_button_or_gate(block):
  helper, CS, CC = make_cruise_helper(81, 0, False, True)
  helper.button_cnt = int(block == 'held')
  CS.canValid = block != 'can'
  CS.cruiseState.available = block != 'available'
  CS.gearShifter = 'park' if block == 'gear' else 'drive'
  if block == 'button':
    CS.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  allowed_values = []
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: allowed_values.append(allowed))
  helper._update_cruise_buttons(CS, CC, 80)
  assert allowed_values == [False]


def test_bluetooth_paddle_decel_uses_ready_path_independent_of_physical_paddle_mode():
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper.button_cnt = 0
  helper._prepare_buttons = lambda *args: (80, 0, False)
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'paddleDecel' if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  calls = []
  helper._cruise_control = lambda *args: calls.append(args[:2])
  helper._update_cruise_buttons(CS, CC, 80)
  assert calls == [(-2, -1)]
  assert helper._paddle_decel_active
  assert helper._paddle_mode == 0


def test_bluetooth_gap_cycles_even_with_pcm_gap():
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper.button_cnt = 0
  helper._prepare_buttons = lambda *args: (80, ButtonType.gapAdjustCruise, False)
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'gapAdjustCruise' if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  CS.pcmCruiseGap = 4
  helper.CP = SimpleNamespace(openpilotLongitudinalControl=True)
  values = {'LongitudinalPersonalityMax': 4, 'CruiseGapLevels': 4, 'LongitudinalPersonality': 3}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  helper._update_cruise_buttons(CS, CC, 80)
  assert values['LongitudinalPersonality'] != 3


@pytest.mark.parametrize('initial', [False, True])
def test_bluetooth_carrot_cruise_enters_existing_mode_without_toggling_or_speed_change(initial):
  helper, CS, CC = make_cruise_helper(80, 0, initial, True)
  helper.button_cnt = 0
  helper._prepare_buttons = lambda *args: (80, 0, False)
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'carrotCruise' if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  calls = []
  helper._cruise_control = lambda *args: calls.append(args)
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper.carrot_cruise_active
  assert not helper._paddle_decel_active
  assert calls == []


def make_remote_helper(action, enabled=False):
  helper, CS, CC = make_cruise_helper(80, 0, False, enabled)
  helper._prepare_buttons = VCruiseCarrot._prepare_buttons.__get__(helper)
  helper.button_long_time = helper._cruise_button_long_delay = 50
  helper.long_pressed = False
  helper._cruise_speed_unit_basic = 1
  helper.is_metric = True
  helper._cancel_button_mode = 0
  helper._lfa_button_mode = 0
  helper.useLaneLineSpeed = 50
  helper.useLaneLineSpeedApply = 0
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: action if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  return helper, CS, CC


@pytest.mark.parametrize('mode', [0, 1, 2, 3])
@pytest.mark.parametrize('held_frames', [3, 55, 130])
@pytest.mark.parametrize('enable_frame', [1, 2, None])
def test_gm_resume_press_does_not_also_increase_speed(mode, held_frames, enable_frame):
  from opendbc.car.gm.carstate import CarState

  helper, CS, CC = make_remote_helper(None)
  helper._cruise_button_mode = mode
  helper._cruise_speed_unit_basic = 5
  helper._cruise_speed_table = [80, 90, 100]
  gm = SimpleNamespace(CP=SimpleNamespace(pcmCruise=False))
  speed = 80

  for frame in range(held_frames + 1):
    CS.buttonEvents = ([{'type': 'accelCruise', 'pressed': True}] if frame == 0 else
                       [{'type': 'accelCruise', 'pressed': False}] if frame == held_frames else [])
    CS.buttonEnable = CarState.update_button_enable(gm, CS.buttonEvents)
    CC.enabled = enable_frame is not None and frame >= enable_frame
    speed = helper._update_cruise_buttons(CS, CC, speed)
    assert speed == 80, (frame, CS.buttonEnable, CC.enabled)

  # A separate press after engagement still increases the speed normally.
  CC.enabled = True
  CS.buttonEvents = [{'type': 'accelCruise', 'pressed': True}]
  CS.buttonEnable = CarState.update_button_enable(gm, CS.buttonEvents)
  assert helper._update_cruise_buttons(CS, CC, speed) == 80
  CS.buttonEvents = [{'type': 'accelCruise', 'pressed': False}]
  CS.buttonEnable = CarState.update_button_enable(gm, CS.buttonEvents)
  assert helper._update_cruise_buttons(CS, CC, speed) == (85 if mode == 0 else 90)


@pytest.mark.parametrize('initialized,saved,expected', [(True, 0, 80), (True, 95, 95), (False, 0, 70)])
def test_gm_resume_selects_speed_before_enabled_feedback(monkeypatch, initialized, saved, expected):
  from opendbc.car.gm.carstate import CarState
  from openpilot.selfdrive.car import cruise
  from openpilot.selfdrive.car.tests.test_toyota_pcm_mode0 import MemoryParams, MemoryReader, SubMaster

  monkeypatch.setattr(cruise, 'Params', MemoryParams)
  monkeypatch.setattr(cruise, 'CommandReader', MemoryReader)
  CP = car.CarParams(brand='gm', carFingerprint='CHEVROLET_TRAVERSE',
                    pcmCruise=False, openpilotLongitudinalControl=True)
  helper = VCruiseCarrot(CP)
  helper.cruise_state_available_last = True
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 80
  helper._cruise_speed_initialized = initialized
  helper._v_cruise_kph_at_brake = saved
  helper._gas_pressed_count = helper._brake_pressed_count = -2
  CS = car.CarState(canValid=True, gearShifter='drive', vEgo=70 / 3.6, vEgoCluster=70 / 3.6,
                    cruiseState={'available': True})
  sm = SubMaster(CS)
  sm['carControl'].enabled = False
  gm = SimpleNamespace(CP=CP)

  for frame in range(56):
    CS.buttonEvents = ([{'type': 'accelCruise', 'pressed': True}] if frame == 0 else
                       [{'type': 'accelCruise', 'pressed': False}] if frame == 55 else [])
    CS.buttonEnable = CarState.update_button_enable(gm, CS.buttonEvents)
    sm['carControl'].enabled = frame > 0
    helper.update_v_cruise(CS, sm, True)
    assert helper.v_cruise_kph == expected, frame
    assert helper.v_cruise_cluster_kph == expected
    assert helper._v_cruise_kph_at_brake == 0
    assert helper._cruise_speed_initialized


def test_gm_resume_gesture_does_not_reengage_after_intervening_disengagement():
  helper, CS, CC = make_remote_helper(None)
  CS.buttonEvents = [{'type': 'accelCruise', 'pressed': True}]
  CS.buttonEnable = True
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  CS.buttonEvents = []
  CS.buttonEnable = False
  CC.enabled = True
  assert helper._update_cruise_buttons(CS, CC, 80) == 80

  CC.enabled = False
  helper._cruise_cancel_state = True
  helper.autoCruiseControl_cancel_timer = 100
  calls = []
  helper._cruise_control = lambda *args, **kwargs: calls.append(args)
  for _ in range(120):
    assert helper._update_cruise_buttons(CS, CC, 80) == 80
    assert helper._cruise_cancel_state
    assert helper.autoCruiseControl_cancel_timer == 100
  CS.buttonEvents = [{'type': 'accelCruise', 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper._cruise_cancel_state
  assert helper.autoCruiseControl_cancel_timer == 100
  assert calls == []

  # After releasing the resume gesture, an engaged long RES retains its +10 step.
  CC.enabled = True
  CS.buttonEvents = [{'type': 'accelCruise', 'pressed': True}]
  speed = helper._update_cruise_buttons(CS, CC, 80)
  CS.buttonEvents = []
  for _ in range(51):
    speed = helper._update_cruise_buttons(CS, CC, speed)
  assert speed == 90
  CS.buttonEvents = [{'type': 'accelCruise', 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, speed) == 90


@pytest.mark.parametrize('physical', ['setCruise', 'resumeCruise', 'accelCruise', 'decelCruise'])
@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('mode', [0, 2])
@pytest.mark.parametrize('long_press', [False, True])
def test_vw_set_resume_are_distinct_from_speed_adjustment(physical, enabled, mode, long_press):
  from opendbc.car.volkswagen.carstate import CarState
  from opendbc.car.volkswagen.values import CAR

  candidate = CAR.VOLKSWAGEN_ID4_MK1
  vw = CarState(car.CarParams(carFingerprint=candidate, flags=int(candidate.config.flags), transmissionType='direct'))
  buttons = vw.CCP.BUTTONS
  cp = SimpleNamespace(vl={})
  for button in buttons:
    cp.vl.setdefault(button.can_addr, {})[button.can_msg] = 0
  source = next(button for button in buttons if button.event_type == getattr(ButtonType, physical))
  helper, CS, CC = make_remote_helper(None, enabled=enabled)
  helper._cruise_button_mode = mode
  helper._v_cruise_kph_at_brake = 95
  helper._cruise_speed_initialized = False
  helper._cruise_cancel_state = True
  helper.autoCruiseControl_cancel_timer = 100
  speed = 80

  for pressed in [True] * (52 if long_press else 3) + [False]:
    cp.vl[source.can_addr][source.can_msg] = source.values[0] if pressed else 0
    CS.buttonEvents = vw.create_button_events(cp, buttons)
    speed = helper._update_cruise_buttons(CS, CC, speed)

  increase = physical in ('resumeCruise', 'accelCruise')
  if physical == 'setCruise':
    expected = 70
  elif physical == 'resumeCruise':
    expected = 95
  elif long_press:
    expected = 90 if increase else 70
  elif not enabled:
    expected = 95 if increase else 70
  elif mode == 0:
    expected = 81 if increase else 79
  else:
    expected = 90 if increase else 70
  assert speed == expected
  assert helper._v_cruise_kph_at_brake == 0
  assert not helper._cruise_cancel_state
  assert helper.autoCruiseControl_cancel_timer == 0
  assert helper.button_cnt == 0
  if not long_press or physical in ('setCruise', 'resumeCruise'):
    assert helper._lat_enabled
    assert helper._cruise_speed_initialized
  assert vw.update_button_enable(CS.buttonEvents) is (physical in ('setCruise', 'resumeCruise'))

  # The real release must not add another short-press speed step after a hold.
  CS.buttonEvents = vw.create_button_events(cp, buttons)
  assert helper._update_cruise_buttons(CS, CC, speed) == speed
  assert not vw.update_button_enable(CS.buttonEvents)


@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('initialized,saved,expected', [(True, 0, 80), (True, 60, 60), (True, 95, 95), (False, 0, 70)])
def test_dedicated_resume_restores_saved_speed_without_increment(enabled, initialized, saved, expected):
  helper, CS, CC = make_remote_helper(None, enabled=enabled)
  helper._cruise_speed_initialized = initialized
  helper._v_cruise_kph_at_brake = saved
  CS.buttonEvents = [{'type': 'resumeCruise', 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper._cruise_speed_initialized
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize('physical', ['setCruise', 'resumeCruise'])
def test_dedicated_set_resume_hold_is_one_action_on_release(physical):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._v_cruise_kph_at_brake = 95
  CS.cruiseSpeedBigStep = True
  CS.buttonEvents = [{'type': physical, 'pressed': True}]
  speed = helper._update_cruise_buttons(CS, CC, 80)
  assert speed == 80
  CS.buttonEvents = []
  for _ in range(200):
    assert helper._update_cruise_buttons(CS, CC, speed) == 80
  CS.buttonEvents = [{'type': physical, 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, speed) == (70 if physical == 'setCruise' else 95)
  assert helper.button_cnt == 0


@pytest.mark.parametrize('physical', ['setCruise', 'resumeCruise'])
def test_dedicated_buttons_leave_hold_ready_and_carrot_modes(physical):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._soft_hold_active = 2
  helper._cruise_ready = helper._paddle_decel_active = helper.carrot_cruise_active = True
  CS.buttonEvents = [{'type': physical, 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, 80) == (70 if physical == 'setCruise' else 80)
  assert helper._soft_hold_active == 0
  assert not helper._cruise_ready
  assert not helper._paddle_decel_active
  assert not helper.carrot_cruise_active
  assert helper._lat_enabled


@pytest.mark.parametrize('physical,expected', [('setCruise', 70), ('resumeCruise', 95)])
def test_explicit_set_resume_speed_wins_over_same_frame_automatic_speed(physical, expected):
  helper, CS, CC = make_remote_helper(None, enabled=False)
  helper._v_cruise_kph_at_brake = 95
  CS.buttonEvents = [{'type': physical, 'pressed': False}]

  def automatic_update(CS, CC, speed):
    helper._activate_cruise = -1
    return 40

  helper._update_cruise_state = automatic_update
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper._activate_cruise == -1


@pytest.mark.parametrize('action', ['accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong'])
@pytest.mark.parametrize('auto_cruise', [0, 1])
def test_remote_cruise_buttons_request_engagement_independently_of_auto_cruise(action, auto_cruise):
  helper, CS, CC = make_remote_helper(action)
  helper.autoCruiseControl = auto_cruise
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == 1
  assert helper._lat_enabled
  assert helper.button_cnt == 0
  assert not CS.buttonEvents


@pytest.mark.parametrize('block', ['brake', 'gas', 'hold', 'steering', 'gear', 'can', 'unavailable', 'physical_cancel', 'negative_request'])
@pytest.mark.parametrize('action', ['accelCruise', 'decelCruiseLong'])
def test_remote_engagement_preserves_interlocks_and_physical_priority(block, action):
  helper, CS, CC = make_remote_helper(action)
  CS.brakePressed = block == 'brake'
  CS.gasPressed = block == 'gas'
  helper._hold_interlock_active = block == 'hold'
  helper._steering_interlock_active = block == 'steering'
  if block == 'gear':
    CS.gearShifter = 'park'
  if block == 'can':
    CS.canValid = False
  if block == 'unavailable':
    CS.cruiseState.available = helper._cruise_available = False
  if block == 'physical_cancel':
    CS.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  if block == 'negative_request':
    helper._activate_cruise = -1
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise <= 0


@pytest.mark.parametrize('block', [None, 'doorOpen', 'seatbeltUnlatched', 'accFaulted'])
def test_remote_engagement_reaches_existing_state_machine_without_bypassing_no_entry(block):
  from openpilot.selfdrive.car.car_specific import CarSpecificEvents
  from openpilot.selfdrive.selfdrived.state import StateMachine
  helper, CS, CC = make_remote_helper('accelCruise')
  helper.autoCruiseControl = 0
  if block:
    setattr(CS, block, True)
  helper._update_cruise_buttons(CS, CC, 80)
  CS.activateCruise = helper._activate_cruise  # card.py publishes this existing field.
  car_events = CarSpecificEvents(SimpleNamespace(pcmCruise=False, openpilotLongitudinalControl=True))
  events = car_events.create_common_events(CS, car.CarState(), pcm_enable=False)
  enabled, _ = StateMachine().update(events)
  assert enabled is (block is None)


@pytest.mark.parametrize('action,expected', [('accelCruiseLong', 90), ('decelCruiseLong', 80)])
def test_remote_long_speed_action_is_one_native_step_without_held_state(action, expected):
  helper, CS, CC = make_remote_helper(action, enabled=True)
  assert helper._update_cruise_buttons(CS, CC, 83) == expected
  assert helper.button_cnt == 0
  assert not helper.long_pressed
  assert helper._activate_cruise == 0
  helper.bluetooth_commands = SimpleNamespace(read=lambda **_: None)
  assert helper._update_cruise_buttons(CS, CC, expected) == expected


@pytest.mark.parametrize('action', ['accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong'])
def test_remote_repeat_cannot_reengage_disabled_cruise(action):
  helper, CS, CC = make_remote_helper(action, enabled=False)
  helper.bluetooth_commands.is_repeat = True
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper._activate_cruise == 0
  assert not helper._lat_enabled


def test_remote_gap_long_cycles_driving_mode_without_changing_gap():
  helper, CS, CC = make_remote_helper('gapAdjustCruiseLong', enabled=True)
  values = {'MyDrivingMode': 4, 'LongitudinalPersonality': 2}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert values == {'MyDrivingMode': 1, 'LongitudinalPersonality': 2}


@pytest.mark.parametrize('button_mode', [2, 3])
def test_legacy_carrot_down_selects_and_up_exits_at_current_speed(button_mode):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._lfa_button_mode = 2
  helper._cruise_button_mode = button_mode
  for button, expected in [('decelCruise', True), ('accelCruise', False)]:
    for pressed in (True, False):
      CS.buttonEvents = [{'type': button, 'pressed': pressed}]
      assert helper._update_cruise_buttons(CS, CC, 70) == 70
    assert helper.carrot_cruise_active == expected


def test_remote_lfa_short_and_long_follow_existing_distinct_handlers():
  helper, CS, CC = make_remote_helper('lfaButton', enabled=True)
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._lat_enabled
  helper.bluetooth_commands = SimpleNamespace(read=lambda **_: 'lfaButtonLong')
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper.useLaneLineSpeedApply == 50
  assert helper._lat_enabled


@pytest.mark.parametrize('action,lat_enabled', [('cancel', True), ('cancelLong', False)])
def test_remote_cancel_actions_disengage_even_with_auto_cruise_disabled(action, lat_enabled):
  helper, CS, CC = make_remote_helper(action, enabled=True)
  helper._lat_enabled = True
  helper.autoCruiseControl = 0
  helper.autoCruiseControl_cancel_timer = 2000
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == BLUETOOTH_CANCEL
  assert helper._lat_enabled is lat_enabled
  assert helper._cruise_cancel_state


def test_remote_set_keeps_soft_hold_cancel_behavior():
  helper, CS, CC = make_remote_helper('decelCruise')
  helper._soft_hold_active = 2
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == -1


@pytest.mark.parametrize('pcm', [False, True])
def test_remote_cancel_reaches_existing_disengagement_state_machine(pcm):
  from openpilot.cereal import log
  from openpilot.selfdrive.car.car_specific import CarSpecificEvents
  from openpilot.selfdrive.selfdrived.state import StateMachine
  helper, CS, CC = make_remote_helper('cancelLong', enabled=True)
  helper._update_cruise_buttons(CS, CC, 80)
  CS.activateCruise = helper._activate_cruise
  CS.cruiseState.enabled = pcm
  previous = car.CarState(cruiseState={'enabled': pcm})
  car_events = CarSpecificEvents(SimpleNamespace(pcmCruise=pcm, openpilotLongitudinalControl=not pcm))
  events = car_events.create_common_events(CS, previous, pcm_enable=pcm)
  state = StateMachine()
  state.state = log.SelfdriveState.OpenpilotState.enabled
  enabled, _ = state.update(events)
  assert not enabled


def test_auto_hold_blocks_automatic_cruise_activation():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = True
  helper._hold_interlock_active = True
  helper._steering_interlock_active = False
  helper._activate_cruise = 0
  helper._add_log = lambda log: None

  helper._cruise_control(1, -1, "Cruise on (test)")

  assert helper._activate_cruise == 0


def make_pedal_speed_helper(auto_cruise, speed=50, enabled=False):
  helper, CS, CC = make_cruise_helper(80, 0, False, enabled)
  helper._update_cruise_state = VCruiseCarrot._update_cruise_state.__get__(helper)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.params = SimpleNamespace(get_bool=lambda key: False)
  helper.autoCruiseControl = auto_cruise
  helper.autoGasTokSpeed = 0
  helper.autoGasCancelSpeed = 30
  helper.autoGasSyncSpeed = 1
  helper.disengage_on_accelerator = False
  helper.enabled_last = enabled
  helper.v_cruise_kph = 80
  helper.v_ego_kph_set = speed
  helper._gas_pressed_count = -100
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper.speedcam_gas_tok_consumed = False
  helper._brake_pressed_count = -10
  helper._soft_hold_count = 0
  helper.soft_hold_on_cancel = False
  helper.xState = 0
  helper.aTarget = 0
  helper.d_rel = helper.v_rel = helper.v_lead_kph = 0
  helper.desiredSpeed = 250
  helper.cruiseOnDist = 0
  helper.nRoadLimitSpeed = helper.nRoadLimitSpeed_last = 80
  helper.applyModelSpeed = helper.autoRoadSpeedAdjust = 0
  helper.autoSpeedUptoRoadSpeedLimit = 0.2
  helper.autoRoadSpeedLimitOffset = -1
  CS.vEgo = CS.vEgoCluster = speed / 3.6
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  return helper, CS, CC


@pytest.mark.parametrize('auto_cruise', [0, 1, 2, 3])
@pytest.mark.parametrize('scenario,speed,enabled,auto_speed,activation', [
  ('brake_release', 50, False, 50, 1),
  ('brake_signal', 20, False, 20, 1),
  ('gas_release', 50, False, 50, 1),
  ('gas_signal', 50, False, 50, -1),
  ('gas_tap_off', 90, False, 90, 1),
])
def test_pedal_release_speed_changes_require_auto_cruise(auto_cruise, scenario, speed, enabled, auto_speed, activation):
  helper, CS, CC = make_pedal_speed_helper(auto_cruise, speed, enabled)
  if scenario.startswith('brake'):
    helper._brake_pressed_count = -1
  else:
    helper._gas_pressed_count = -1
  helper._gas_tok = scenario.startswith('gas_tap')
  if scenario.endswith('signal'):
    helper.xState = 3
  if scenario == 'brake_signal':
    helper.autoGasTokSpeed = 30

  assert helper._update_cruise_state(CS, CC, 80) == (auto_speed if auto_cruise else 80)
  assert helper._activate_cruise == (activation if auto_cruise else 0)


@pytest.mark.parametrize('auto_cruise', [0, 1, 2, 3])
@pytest.mark.parametrize('set_speed,step,expected', [(80, 10, 90), (85, 10, 90), (90, 10, 100), (80, 5, 85)])
def test_engaged_gas_tap_changes_speed_without_automatic_activation(auto_cruise, set_speed, step, expected):
  helper, CS, CC = make_pedal_speed_helper(auto_cruise, 50, True)
  helper._cruise_speed_unit = step
  CS.gasPressed, CS.gas = True, 0.1
  for _ in range(20):
    helper._prepare_brake_gas(CS, CC)
    assert helper._update_cruise_state(CS, CC, set_speed) == set_speed

  CS.gasPressed, CS.gas = False, 0
  helper._prepare_brake_gas(CS, CC)
  assert helper._gas_tok
  assert helper._update_cruise_state(CS, CC, set_speed) == expected
  assert helper._activate_cruise == 0

  for _ in range(3):
    helper._prepare_brake_gas(CS, CC)
    assert not helper._gas_tok
    assert helper._update_cruise_state(CS, CC, expected) == expected
    assert helper._activate_cruise == 0


@pytest.mark.parametrize('pressed_frames', [0, 1, 2, 3, 4, 9, 10, 20, 39, 40, 41, 100])
def test_engaged_gas_tap_duration_boundaries(pressed_frames):
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  CS.gasPressed, CS.gas = True, 0.1
  for _ in range(pressed_frames):
    helper._prepare_brake_gas(CS, CC)
    assert helper._update_cruise_state(CS, CC, 80) == 80
  CS.gasPressed, CS.gas = False, 0
  helper._prepare_brake_gas(CS, CC)
  is_tap = GAS_TAP_LONG_FRAMES <= pressed_frames < helper._gas_tok_timer
  assert (helper._gas_tok and not helper._gas_bounce) == is_tap
  assert helper._update_cruise_state(CS, CC, 80) == (90 if is_tap else 80)
  assert helper._activate_cruise == 0


def play_gas(helper, CS, CC, runs, set_speed):
  """Runs of (gasPressed, frames, depth or nothing) through the pedal and cruise-state steps of each frame: every set speed they gave."""
  speeds = [set_speed]
  for pressed, frames, *depth in runs:
    CS.gasPressed, CS.gas = pressed, 0.1 if pressed else 0
    for frame in range(frames):
      # The pedal sends every 0.02 s, and gasPressed changes only with what it sends
      helper.test_samples = getattr(helper, 'test_samples', 0) + (frame % 2 == 0)
      helper.gas_pedal_sample = (helper.test_samples, depth[0]) if depth else None
      helper._prepare_brake_gas(CS, CC)
      set_speed = helper._update_cruise_state(CS, CC, set_speed)
      if set_speed != speeds[-1]:
        speeds.append(set_speed)
  return speeds


JUMP = -math.inf  # the depth of a sample where no pedal can be


def on_off(*runs):
  """(frames, depth) of a press and of the gap after it, in turns"""
  return [(index % 2 == 0, *run) for index, run in enumerate(runs)]


# gasPressed runs (frames of 10 ms, and the deepest or the highest place of the pedal) of drives whose set speed ran up by itself,
# all while engaged
RESTING_FOOT = on_off((89, 1.5), (10, .2), (6, .3), (8, .2), (3, .3), (1, .2), (11, .3), (2, .2), (4, .3), (2, .2), (4, .3), (4, .2),
                      (4, .3), (2, .2), (4, .3), (2, .2), (2, .3), (94, -.2),
                      (148, 1.3))  # Bolt without ACC, rlog 0000001a--096289e150--43, 28.0-32.0 s: 70 -> 150
JUMPING_PEDAL = on_off((100, 2.), (150, JUMP), (4, .4), (35, JUMP), (2, .5), (2, -1.7), (6, .6), (2, .1), (2, .5), (2, .1), (2, .4), (4, JUMP),
                       (4, 1.2), (2, -.8),
                       (4, 1.5), (2, -.6), (2, 1.6), (3, -.4), (210, 3.3), (2, -.4), (8, 2.7), (2, -.4), (11, 2.3), (2, -1.1), (10, 1.5),
                       (6, -1.), (5, 1.2), (2, -.9), (4, 1.6), (12, -1.2), (12, 1.4), (2, -.9), (2, 1.3), (4, -1.), (13, 1.4),
                       (2, -1.1), (59, 1.))  # Bolt EUV with a faulty pedal, rlog 00000116--9366dae51b--9, 25.6-33.2 s
TRAVERSE_FOOT = on_off((1492, 4.), (41, -.5), (2, .2), (5, -.1), (2, .2), (12, -.1), (2, .2), (2, 0.), (2, .1), (2, 0.), (2, .2), (2, 0.),
                       (2, .1), (8, 0.), (3, 0.), (8, 0.), (4, .2), (6, -.1), (2, 0.), (2, 0.), (6, .1), (4, 0.), (4, .3), (6, 0.), (7, .3),
                       (2, 0.), (12, .3), (2, 0.), (2, .1), (4, 0.), (29, .2), (4, 0.),
                       (54, .3))  # Traverse, rlog 00000364--1e1c7b8f12--20, 23.0-26.5 s: 50 -> 150
TRAVERSE_LIFTING = on_off((60, .6), (30, -.5), (3, 0.), (12, -.1), (2, .2), (4, -.1), (2, .1), (18, -.1), (2, .1), (3, -.2), (2, .1),
                          (18, -.2), (2, .1), (6, -.1), (3, .2), (4, -.1), (6, .1), (2, -.1), (2, .1), (12, -.1), (2, .2), (7, -.1), (2, .1),
                          (282, -.9), (453, 1.2))  # Traverse, rlog 00000364--1e1c7b8f12--71, 15.4-24.9 s: 38 -> 150


@pytest.mark.parametrize('runs', [RESTING_FOOT, JUMPING_PEDAL, TRAVERSE_FOOT, TRAVERSE_LIFTING])
def test_a_flickering_gas_press_is_no_tap(runs):
  helper, CS, CC = make_pedal_speed_helper(0, 9, True)
  assert play_gas(helper, CS, CC, [(False, 200, -1.), *runs], 70) == [70]
  # and the driver's own taps right after it still count
  assert play_gas(helper, CS, CC, [(False, 60, -1.), *on_off((20, 2.), (15, -1.), (5, 1.), (5, -1.))], 70) == [70, 80, 90]


@pytest.mark.parametrize('runs', [RESTING_FOOT, JUMPING_PEDAL, TRAVERSE_FOOT, TRAVERSE_LIFTING])
def test_a_flicker_is_no_tap_either_where_the_pedal_is_not_measured(runs):
  helper, CS, CC = make_pedal_speed_helper(0, 9, True)
  assert play_gas(helper, CS, CC, [(False, 200), *(run[:2] for run in runs)], 70) == [70]


# The driver's own taps while engaged, with the limits of 2026-12-27 (0.1 s after 0.3 s) 5 of 13 counted
DRIVER_TAPS = {
  '00000368--fa3bf22fb3--7 26.6': (3, on_off((6, 3.5), (13, -1.), (4, 2.1), (210, -1.1), (12, 3.1), (38, -1.1))),
  '00000368--fa3bf22fb3--8 34.3': (3, on_off((7, 3.6), (571, -1.1), (4, 1.5), (131, -1.1), (29, 3.7), (38, -1.1))),
  '00000369--b06a4fae62--5 43.0': (3, on_off((12, 3.5), (19, -1.1), (8, 1.6), (82, -1.1), (12, 2.6), (38, -1.1))),
  '00000369--b06a4fae62--7 43.6': (4, on_off((4, .8), (51, -1.1), (7, 1.4), (305, -1.1), (8, 1.3), (156, -1.2), (16, 3.3), (37, -1.1))),
}


@pytest.mark.parametrize('taps,runs', DRIVER_TAPS.values(), ids=DRIVER_TAPS)
def test_every_tap_of_the_driver_counts_at_once(taps, runs):
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  speed = 50
  play_gas(helper, CS, CC, [(False, 60, -1.)], speed)
  for run in runs:
    if run[0]:
      assert play_gas(helper, CS, CC, [run], speed) == [speed]
    else:  # in the first frame with the foot off
      assert play_gas(helper, CS, CC, [(False, 1, run[2])], speed) == [speed, speed + 10]
      speed += 10
      assert play_gas(helper, CS, CC, [(False, run[1] - 1, run[2])], speed) == [speed]
  assert speed == 50 + 10 * taps


@pytest.mark.parametrize('rest,low,frames,peak,tap', [
  (10, -1., 4, .3, True), (9, -1., 4, 2., False), (10, -1., 2, 2., False), (10, -1., 4, .2, False), (100, -1., 10, .2, False), (100, -1., 10, .3, True),
  (10, -.5, 20, 2., False), (100, -.5, 20, 2., False), (100, -.6, 20, 2., True),
  (10, -1.6, 4, 2., True), (25, -2.1, 8, 1.5, False), (100, JUMP, 20, 2., False), (100, -1., 39, .5, True), (100, -1., 40, 2., False)])
def test_what_makes_a_tap(rest, low, frames, peak, tap):
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  assert play_gas(helper, CS, CC, [(False, 60, -1.), *on_off((100, 3.), (rest, low), (frames, peak), (3, -1.))], 80) == [80, 90][:1 + tap]


@pytest.mark.parametrize('frames,rest,times', [(4, 13, 4), (9, 100, 2), (20, 29, 3)])
def test_where_the_pedal_is_not_measured_only_a_long_push_after_a_long_rest_is_a_tap(frames, rest, times):
  """Codex review 2026-12-30: 0.04 s on and 0.13 s off, four times, looks the same from a finger-quick foot and from a flicker."""
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  assert play_gas(helper, CS, CC, [(True, 50), *[(False, rest), (True, frames)] * times, (False, 5)], 80) == [80]


def test_a_foot_on_the_threshold_is_no_tap_however_slowly_it_moves():
  """Codex review 2026-12-30: raw 479 for 0.3 s and 481 for 0.1 s, again and again, on the Traverse."""
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  assert play_gas(helper, CS, CC, [(False, 100, -1.), (True, 50, .5), *[(False, 30, -.02), (True, 10, .02)] * 4, (False, 5, -.02)], 70) == [70]


def test_a_pedal_that_springs_back_below_its_rest_makes_a_tap():
  """Raw 369 for 0.03 s and then 465 again, on a healthy Bolt (rlog 000000c4--91c93d2903--8, 41.7 s)."""
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  taps = [(True, 6, 2.), (False, 4, -2.4), (False, 8, -1.1)] * 3
  assert play_gas(helper, CS, CC, [(False, 60, -1.), *taps], 70) == [70, 80, 90, 100]


def test_a_foot_that_comes_to_rest_on_the_threshold_is_no_tap():
  """Codex review 2026-12-30: raw 425 for 0.6 s, 479 for 0.3 s, 481 for 0.1 s and 479 again, on the Traverse."""
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  assert play_gas(helper, CS, CC, [(False, 60, -1.), (False, 30, -.02), (True, 10, .02), (False, 50, -.02)], 70) == [70]


def test_a_sensor_that_jumps_makes_no_taps():
  """Codex review 2026-12-30: raw 282 for 0.3 s and 481 or 600 for 0.1 s, four times. No pedal comes down to 282."""
  for peak in (.02, 2.):
    helper, CS, CC = make_pedal_speed_helper(0, 50, True)
    assert play_gas(helper, CS, CC, [(False, 60, -1.), *[(False, 30, JUMP), (True, 10, peak)] * 4, (False, 5, JUMP)], 70) == [70]


def test_a_sensor_that_jumps_while_the_pedal_is_pressed_makes_no_tap():
  """Codex review 2026-12-30: raw 600 for 0.1 s, 282 once, and 600 for another 0.5 s."""
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  assert play_gas(helper, CS, CC, [(False, 60, -1.), (True, 10, 2.), (False, 2, JUMP), (True, 50, 2.), (False, 50, -1.)], 70) == [70]


@pytest.mark.parametrize('lost', [1, 2, 3, 9, 20])
def test_one_sample_alone_is_no_tap(lost):
  """Codex review 2026-12-30: one jump of the sensor, and no frame after it for a moment."""
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  play_gas(helper, CS, CC, [(False, 100, -1.)], 70)
  CS.gasPressed, helper.gas_pedal_sample = True, (10 ** 6, .4)
  for _ in range(1 + lost):
    helper._prepare_brake_gas(CS, CC)
  assert play_gas(helper, CS, CC, [(False, 100, -1.)], 70) == [70]


def test_one_sample_from_the_rest_position_does_not_make_it_a_push():
  """Codex review 2026-12-30: raw 425 once, 479 for 0.12 s, 500 once and 481 for 0.03 s, over and over."""
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  runs = [(False, 2, -1.), (False, 12, -.02), (True, 2, .36), (True, 4, .02)] * 5
  assert play_gas(helper, CS, CC, [(False, 100, -1.), (True, 50, 1.), *runs, (False, 5, -.02)], 70) == [70]


@pytest.mark.parametrize('measured', [True, False])
def test_a_push_from_before_engaging_does_not_raise_the_speed(measured):
  helper, CS, CC = make_pedal_speed_helper(0, 50, False)
  def run(pressed, frames, depth):
    return (pressed, frames, depth) if measured else (pressed, frames)
  play_gas(helper, CS, CC, [run(False, 100, -1.), run(True, 12, 2.)], 70)
  CC.enabled = helper.enabled_last = True
  assert play_gas(helper, CS, CC, [run(False, 40, -1.)], 70) == [70]
  assert play_gas(helper, CS, CC, [run(True, 12, 2.), run(False, 5, -1.)], 70) == [70, 80]


def test_only_the_last_moment_with_the_foot_off_is_looked_at():
  """One jump of the sensor long before, or a foot that rested there until a second ago."""
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  for before in (JUMP, -.1):
    assert play_gas(helper, CS, CC, [(False, 100, before), (False, 50, -1.), (True, 5, 2.), (False, 2, -1.)], 80) == [80, 90], before


def test_after_a_flicker_a_tap_needs_a_longer_rest():
  for rest, expected in ((29, [80]), (30, [80, 90])):
    helper, CS, CC = make_pedal_speed_helper(0, 50, True)
    assert play_gas(helper, CS, CC, [(False, 60, -1.), *on_off((50, 2.), (4, -1.), (4, 2.), (rest, -1.), (5, 2.), (3, -1.))], 80) == expected


@pytest.mark.parametrize('rest,expected', [(1, [80]), (29, [80]), (30, [80, 90]), (100, [80, 90])])
def test_a_tap_needs_the_foot_off_first(rest, expected):
  assert (GAS_TAP_MIN_REST_FRAMES, GAS_TAP_LONG_FRAMES, GAS_TAP_LONG_REST_FRAMES) == (10, 10, 30)
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  assert play_gas(helper, CS, CC, [(True, 100), (False, rest), (True, 20), (False, 5)], 80) == expected


def test_a_pedal_pressed_from_the_first_frame_is_no_tap():
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  helper._gas_pressed_count = 0
  assert play_gas(helper, CS, CC, [(True, 20), (False, 40), (True, 20), (False, 5)], 80) == [80, 90]


@pytest.mark.parametrize('enabled,speed', [(True, 20), (True, 50), (False, 50)])
def test_a_bounce_neither_engages_nor_cancels_with_auto_cruise(enabled, speed):
  """Where a tap would act (AutoGasTokSpeed 0) it does nothing, also at 20 km/h, below AutoGasCancelSpeed."""
  helper, CS, CC = make_pedal_speed_helper(1, speed, enabled)
  CS.gasPressed, CS.gas = True, 0.1
  for _ in range(GAS_TAP_MIN_FRAMES - 1):
    helper._prepare_brake_gas(CS, CC)
  CS.gasPressed, CS.gas = False, 0
  helper._prepare_brake_gas(CS, CC)
  assert helper._gas_bounce
  assert helper._update_cruise_state(CS, CC, 80) == 80
  assert helper._activate_cruise == 0
  helper._prepare_brake_gas(CS, CC)
  assert not helper._gas_bounce


def test_below_the_tap_speed_a_bounce_is_a_pedal_release_like_any_other():
  """Codex review 2026-12-27: held for 1 s at 30 km/h, off for 0.05 s, pressed again for 0.2 s and released at 29, below
  AutoGasCancelSpeed. The second release still turns cruise off."""
  helper, CS, CC = make_pedal_speed_helper(1, 30, True)
  helper.autoGasTokSpeed = 200
  assert play_gas(helper, CS, CC, [(True, 100), (False, 5), (True, 20)], 80) == [80]
  assert helper._activate_cruise == 0
  helper.v_ego_kph_set = 29
  assert play_gas(helper, CS, CC, [(False, 1)], 80) == [80]
  assert helper._activate_cruise == -1


def test_a_bounce_released_with_the_brake_does_not_turn_cruise_on():
  """Codex review 2026-12-27: gas for 0.05 s with the brake held, both released in one frame behind a near lead."""
  helper, CS, CC = make_pedal_speed_helper(1, 20, False)
  helper.autoGasTokSpeed = 30
  helper.d_rel = 18
  CS.steeringAngleDeg = 0
  CS.brakePressed = True
  play_gas(helper, CS, CC, [(False, 50), (True, 5)], 80)
  helper._activate_cruise = 0
  CS.brakePressed = False
  play_gas(helper, CS, CC, [(False, 1)], 80)
  assert helper._gas_pressed_count == helper._brake_pressed_count == -1
  assert helper._activate_cruise == -1


def test_the_release_of_a_real_press_keeps_its_auto_cruise_action():
  helper, CS, CC = make_pedal_speed_helper(1, 20, True)
  CS.gasPressed, CS.gas = True, 0.1
  for _ in range(helper._gas_tok_timer):
    helper._prepare_brake_gas(CS, CC)
  CS.gasPressed, CS.gas = False, 0
  helper._prepare_brake_gas(CS, CC)
  assert not helper._gas_bounce
  helper._update_cruise_state(CS, CC, 80)
  assert helper._activate_cruise == -1  # below AutoGasCancelSpeed


@pytest.mark.parametrize('auto_cruise', [0, 1, 2, 3])
@pytest.mark.parametrize('block', ['camera_skip', 'disengage_on_accelerator', 'below_start_speed'])
def test_engaged_gas_tap_preserves_speed_change_gates(auto_cruise, block):
  helper, CS, CC = make_pedal_speed_helper(auto_cruise, 50, True)
  helper.speedcam_gas_tok_consumed = block == 'camera_skip'
  helper.disengage_on_accelerator = block == 'disengage_on_accelerator'
  helper.autoGasTokSpeed = 60 if block == 'below_start_speed' else 0
  helper._gas_pressed_count = 20
  helper._prepare_brake_gas(CS, CC)
  assert helper._update_cruise_state(CS, CC, 80) == 80
  assert helper._activate_cruise == 0


def test_gas_tap_does_not_reactivate_or_change_speed_after_disengagement():
  helper, CS, CC = make_pedal_speed_helper(0, 90, True)
  helper._gas_pressed_count = 20
  CC.enabled = helper.enabled_last = False
  helper._prepare_brake_gas(CS, CC)
  assert helper._gas_tok
  assert helper._update_cruise_state(CS, CC, 80) == 80
  assert helper._activate_cruise == 0


@pytest.mark.parametrize('button,expected', [(ButtonType.accelCruise, 80), (ButtonType.decelCruise, 50)])
def test_manual_braking_keeps_set_and_resume_speed_until_explicit_button(button, expected):
  helper, CS, CC = make_pedal_speed_helper(0, 80, True)
  CS.brakePressed = True
  helper._prepare_brake_gas(CS, CC)
  assert helper._v_cruise_kph_at_brake == 80
  CC.enabled = helper.enabled_last = False
  CS.vEgo = CS.vEgoCluster = 50 / 3.6
  helper.v_ego_kph_set = 50
  assert helper._update_cruise_state(CS, CC, 80) == 80

  CS.brakePressed = False
  helper._prepare_brake_gas(CS, CC)
  assert helper._brake_pressed_count == -1
  assert helper._update_cruise_state(CS, CC, 80) == 80
  assert helper._v_cruise_kph_at_brake == 80
  assert helper._activate_cruise == 0

  helper._prepare_brake_gas(CS, CC)
  helper._prepare_buttons = lambda *args: (80, button, False)
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize('sync,speed,expected', [(0, 90, 80), (1, 90, 90), (1, 50, 80)])
def test_manual_gas_sync_setting_is_independent_of_auto_cruise(sync, speed, expected):
  helper, CS, CC = make_pedal_speed_helper(0, speed, True)
  helper.autoGasSyncSpeed = sync
  helper._gas_pressed_count = helper._gas_tok_timer + 1
  CS.gasPressed = True
  assert helper._update_cruise_state(CS, CC, 80) == expected


@pytest.mark.parametrize('xstate,lead', [(3, 0), (0, 10)])
def test_paddle_decel_speed_selection_is_unchanged(xstate, lead):
  helper, CS, CC = make_pedal_speed_helper(0, 50, True)
  helper._paddle_decel_active = True
  helper.xState, helper.d_rel = xstate, lead
  assert helper._update_cruise_state(CS, CC, 80) == 50
  assert not helper._paddle_decel_active


@pytest.mark.parametrize('button', [ButtonType.decelCruise, ButtonType.setCruise])
@pytest.mark.parametrize('metric', [False, True])
@pytest.mark.parametrize('limit,current,expected', [
  (80, 50, 90), (80, 90, 90), (80, 100, 100),
  (30, 20, 35), (30, 35, 35), (30, 40, 40),
  (50, 0, 60), (160, 140, 161),
  (0, 50, 50), (-1, 50, 50), (200, 50, 50),
])
def test_set_engagement_uses_fresh_road_limit_in_kph(button, metric, limit, current, expected):
  helper, CS, CC = make_remote_helper(None)
  helper.navigation_set_speed = True
  CS.buttonEnable = True
  helper.is_metric = metric
  helper.v_ego_kph_set = current
  helper._set_speed_road_limit = limit
  helper._prepare_buttons = lambda *args: (80, button, False)
  assert helper._update_cruise_buttons(CS, CC, 80) == expected


@pytest.mark.parametrize('button,expected', [(ButtonType.decelCruise, 79), (ButtonType.setCruise, 50),
                                         (ButtonType.accelCruise, 81), (ButtonType.resumeCruise, 80)])
def test_navigation_does_not_change_engaged_buttons(button, expected):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper.navigation_set_speed = True
  CS.buttonEnable = True
  helper._set_speed_road_limit = 80
  helper.v_ego_kph_set = 50
  helper._prepare_buttons = lambda *args: (79 if button == ButtonType.decelCruise else 81, button, False)
  assert helper._update_cruise_buttons(CS, CC, 80) == expected


@pytest.mark.parametrize('button', [ButtonType.accelCruise, ButtonType.resumeCruise])
def test_resume_uses_saved_speed_instead_of_road_limit(button):
  helper, CS, CC = make_remote_helper(None)
  helper.navigation_set_speed = True
  CS.buttonEnable = True
  helper._set_speed_road_limit = 80
  helper._v_cruise_kph_at_brake = 70
  helper._prepare_buttons = lambda *args: (51, button, False)
  assert helper._update_cruise_buttons(CS, CC, 50) == 70


@pytest.mark.parametrize('block', ['pcm', 'lateral_only', 'can', 'unavailable', 'park', 'brake', 'gas', 'hold', 'parking_brake'])
def test_navigation_set_speed_does_not_bypass_engagement_inputs(block):
  helper, CS, _ = make_remote_helper(None)
  helper.navigation_set_speed = True
  helper.disengage_on_accelerator = True
  helper._set_speed_road_limit = 80
  helper.CP.pcmCruise = block == 'pcm'
  helper.CP.openpilotLongitudinalControl = block != 'lateral_only'
  CS.canValid = block != 'can'
  CS.cruiseState.available = block != 'unavailable'
  CS.gearShifter = 'park' if block == 'park' else 'drive'
  CS.brakePressed = block == 'brake'
  CS.gasPressed = block == 'gas'
  CS.brakeHoldActive = block == 'hold'
  CS.parkingBrake = block == 'parking_brake'
  assert helper._navigation_set_speed(CS) is None


def test_navigation_set_owns_engagement_frame_without_changing_no_navigation_behavior():
  helper, CS, CC = make_remote_helper(None)
  helper.navigation_set_speed = True
  CS.buttonEnable = True
  helper.v_ego_kph_set = 50
  helper._prepare_buttons = lambda *args: (79, ButtonType.decelCruise, False)
  calls = []
  helper._update_cruise_state = lambda *args: calls.append(args[2]) or 20
  helper._set_speed_road_limit = 80
  assert helper._update_cruise_buttons(CS, CC, 80) == 90
  assert calls == [90]
  helper._set_speed_road_limit = 0
  assert helper._update_cruise_buttons(CS, CC, 80) == 20


@pytest.mark.parametrize('brand,button,expected', [
  ('gm', ButtonType.decelCruise, 90),
  ('volkswagen', ButtonType.setCruise, 90),
  ('volkswagen', ButtonType.decelCruise, 50),
])
@pytest.mark.parametrize('option', [False, True])
def test_navigation_set_requires_actual_vehicle_enable_button(brand, button, expected, option):
  from opendbc.car.gm.carstate import CarState as GmCarState
  from opendbc.car.volkswagen.carstate import CarState as VwCarState
  cls = GmCarState if brand == 'gm' else VwCarState
  vehicle = cls.__new__(cls)
  vehicle.CP = SimpleNamespace(pcmCruise=False)
  helper, CS, CC = make_remote_helper(None)
  helper.navigation_set_speed = option
  helper._set_speed_road_limit = 80
  helper.v_ego_kph_set = 50
  speed = 80
  for pressed in (True, False):
    CS.buttonEvents = [{'type': button, 'pressed': pressed}]
    CS.buttonEnable = vehicle.update_button_enable(CS.buttonEvents)
    speed = helper._update_cruise_buttons(CS, CC, speed)
  assert speed == (expected if option else 50)
  assert helper._navigation_set_applied == (option and expected == 90)


@pytest.mark.parametrize('disengage_on_gas,expected', [(False, 90), (True, 50)])
def test_physical_navigation_set_keeps_existing_gas_override_policy(disengage_on_gas, expected):
  helper, CS, CC = make_remote_helper(None)
  helper.navigation_set_speed = True
  helper.disengage_on_accelerator = disengage_on_gas
  helper._set_speed_road_limit = 80
  helper.v_ego_kph_set = 50
  CS.buttonEnable = CS.gasPressed = True
  helper._prepare_buttons = lambda *args: (79, ButtonType.decelCruise, False)
  assert helper._update_cruise_buttons(CS, CC, 80) == expected


@pytest.mark.parametrize('gas,expected,activation', [(False, 90, 1), (True, 50, 0)])
def test_bluetooth_navigation_set_preserves_remote_gas_gate(gas, expected, activation):
  helper, CS, CC = make_remote_helper('decelCruise')
  helper._cruise_control = VCruiseCarrot._cruise_control.__get__(helper)
  helper.navigation_set_speed = True
  helper._set_speed_road_limit = 80
  helper.v_ego_kph_set = 50
  CS.gasPressed = gas
  assert not CS.buttonEnable
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper._activate_cruise == activation


def test_navigation_set_toggle_refreshes_live_without_changing_existing_speed():
  helper, CS, CC = make_remote_helper(None)
  values = {'NavigationSetSpeed': 0}
  helper.params = SimpleNamespace(get_bool=lambda key: bool(values.get(key, 0)),
                                  get_int=lambda key: int(values.get(key, 0)),
                                  get_float=lambda key: float(values.get(key, 0)))
  helper._set_speed_road_limit = helper.nRoadLimitSpeed = 80
  helper.v_ego_kph_set = 50
  helper.v_cruise_kph = 75
  CS.buttonEnable = True
  helper._prepare_buttons = lambda *args: (74, ButtonType.decelCruise, False)
  for frame, enabled, expected in [(0, False, 50), (10, True, 90), (20, False, 50)]:
    values['NavigationSetSpeed'] = int(enabled)
    helper.frame = frame
    helper.update_params(True)
    assert helper.navigation_set_speed is enabled
    assert helper.v_cruise_kph == 75
    assert helper._update_cruise_buttons(CS, CC, 75) == expected


def test_navigation_set_is_off_when_setting_is_missing():
  helper, CS, _ = make_remote_helper(None)
  helper._set_speed_road_limit = 80
  del helper.navigation_set_speed
  assert helper._navigation_set_speed(CS) is None


@pytest.mark.parametrize('first_available', [False, True])
def test_navigation_set_full_update_loop_and_live_toggle(monkeypatch, first_available):
  import openpilot.selfdrive.car.cruise as cruise
  from openpilot.selfdrive.carrot.server.services import params as web_params
  from openpilot.selfdrive.car.tests.test_toyota_pcm_mode0 import MemoryParams, MemoryReader, SubMaster

  monkeypatch.setattr(cruise, 'Params', MemoryParams)
  monkeypatch.setattr(cruise, 'CommandReader', MemoryReader)
  helper = VCruiseCarrot(car.CarParams(brand='gm', carFingerprint='CHEVROLET_TRAVERSE',
                                      pcmCruise=False, openpilotLongitudinalControl=True))
  helper.params.put_bool = helper.params.values.__setitem__
  monkeypatch.setattr(web_params, 'HAS_PARAMS', True)
  monkeypatch.setattr(web_params, 'Params', lambda: helper.params)
  monkeypatch.setattr(web_params, 'ParamKeyType', None)
  definition = {'min': 0, 'max': 1, 'default': 0, 'control': 'toggle'}
  helper.cruise_state_available_last = True
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 75
  helper._gas_pressed_count = helper._brake_pressed_count = -2
  CS = car.CarState(canValid=True, gearShifter='drive', vEgo=50 / 3.6, vEgoCluster=50 / 3.6,
                    cruiseState={'available': True})
  sm = SubMaster(CS)
  sm['carControl'].enabled = False
  sm['carrotMan'].externalNavigationActive = sm['carrotMan'].roadLimitSpeedValid = True
  assert not helper.navigation_set_speed

  def tick():
    helper.update_v_cruise(CS, sm, True)
    return helper.v_cruise_kph

  web_params.set_param_value('NavigationSetSpeed', 1, definition)
  for _ in range(10):
    assert tick() == 75  # Enabling the option alone does not retarget cruise.
  assert helper.navigation_set_speed
  CS.buttonEvents = [{'type': 'decelCruise', 'pressed': True}]
  tick()
  CS.buttonEvents = [{'type': 'decelCruise', 'pressed': False}]
  CS.buttonEnable = True
  helper.cruise_state_available_last = not first_available
  assert tick() == 90

  CS.buttonEvents = []
  CS.buttonEnable = False
  sm['carControl'].enabled = True
  web_params.set_param_value('NavigationSetSpeed', 0, definition)
  for _ in range(10):
    assert tick() == 90  # Disabling also leaves the active set speed untouched.
  assert not helper.navigation_set_speed
  sm['carControl'].enabled = False
  CS.buttonEvents = [{'type': 'decelCruise', 'pressed': True}]
  tick()
  CS.buttonEvents = [{'type': 'decelCruise', 'pressed': False}]
  CS.buttonEnable = True
  assert tick() == 50


def test_large_steering_angle_blocks_automatic_cruise_activation():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = True
  helper._activate_cruise = 0
  helper._add_log = lambda log: None

  helper._cruise_control(1, -1, "Cruise on (speed)")

  assert helper._activate_cruise == 0


@pytest.mark.parametrize(("cruise_available", "expected_activate"), [(False, 0), (True, 1)])
def test_cruise_availability_gates_automatic_activation(cruise_available, expected_activate):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = cruise_available
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = False
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_active = 0
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper._add_log = lambda log: None

  helper._cruise_control(1, -1, "Cruise on (test)")

  assert helper._activate_cruise == expected_activate


def test_soft_hold_does_not_arm_when_cruise_is_unavailable():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.autoCruiseControl = 1
  helper.enabled_last = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = 60
  helper._soft_hold_count = 60
  helper._soft_hold_active = 0
  helper.soft_hold_on_cancel = False
  helper._cruise_cancel_state = False
  helper.autoCruiseControl_cancel_timer = 0

  CS = SimpleNamespace(
    gasPressed=False,
    brakePressed=True,
    vEgo=0.0,
    gearShifter=car.CarState.GearShifter.drive,
    cruiseState=SimpleNamespace(available=False),
  )
  helper._prepare_brake_gas(CS, car.CarControl(enabled=False))

  assert helper._soft_hold_count == 0
  assert helper._soft_hold_active == 0


@pytest.mark.parametrize(("cancel_timer", "expected_count", "expected_active"), [
  (1, 0, 0),
  (0, 61, 1),
])
def test_post_shift_cancel_timer_gates_soft_hold(cancel_timer, expected_count, expected_active):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.autoCruiseControl = 1
  helper.enabled_last = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = 60
  helper._soft_hold_count = 60
  helper._soft_hold_active = 0
  helper.soft_hold_on_cancel = False
  helper._cruise_cancel_state = False
  helper.autoCruiseControl_cancel_timer = cancel_timer

  CS = SimpleNamespace(
    gasPressed=False,
    brakePressed=True,
    vEgo=0.0,
    gearShifter=car.CarState.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True),
  )
  helper._prepare_brake_gas(CS, car.CarControl(enabled=False))

  assert helper._soft_hold_count == expected_count
  assert helper._soft_hold_active == expected_active


@pytest.mark.parametrize(("soft_hold_on_cancel", "expected_count", "expected_active"), [
  (False, 0, 0),
  (True, 61, 1),
])
def test_cancel_state_soft_hold_policy(soft_hold_on_cancel, expected_count, expected_active):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.autoCruiseControl = 1
  helper.enabled_last = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = 60
  helper._soft_hold_count = 60
  helper._soft_hold_active = 0
  helper.soft_hold_on_cancel = soft_hold_on_cancel
  helper._cruise_cancel_state = True
  helper.autoCruiseControl_cancel_timer = 0

  CS = SimpleNamespace(
    gasPressed=False,
    brakePressed=True,
    vEgo=0.0,
    gearShifter=car.CarState.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True),
  )
  helper._prepare_brake_gas(CS, car.CarControl(enabled=False))

  assert helper._soft_hold_count == expected_count
  assert helper._soft_hold_active == expected_active


def test_soft_hold_on_cancel_keeps_cancel_state_while_engaging():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = True
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_active = 1
  helper.soft_hold_on_cancel = True
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper._add_log = lambda log: None

  helper._engage_soft_hold()

  assert helper._soft_hold_active == 2
  assert helper._cruise_cancel_state
  assert helper._activate_cruise == 1


@pytest.mark.parametrize(("cancel_state", "expected_activate"), [
  (False, 0),
  (True, -1),
])
def test_gas_releases_cancel_soft_hold_to_cruise_off(cancel_state, expected_activate):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = cancel_state
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_count = 0
  helper._soft_hold_active = 2
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper.disengage_on_accelerator = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper.carrot_cruise_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = -1
  helper._add_log = lambda log: None

  CS = SimpleNamespace(gasPressed=True, gas=0.2, brakePressed=False)
  helper._prepare_brake_gas(CS, car.CarControl(enabled=True))

  assert helper._soft_hold_active == 0
  assert helper._cruise_cancel_state is cancel_state
  assert helper._activate_cruise == expected_activate


@pytest.mark.parametrize(("brake_hold_active", "parking_brake", "active"), [
  (False, False, False),
  (True, False, True),
  (False, True, True),
  (True, True, True),
])
def test_cruise_hold_interlock_sources(brake_hold_active, parking_brake, active):
  CS = car.CarState(brakeHoldActive=brake_hold_active, parkingBrake=parking_brake)

  assert is_hold_interlock_active(CS) is active


@pytest.mark.parametrize("maximum,requested,expected", [
  (4, 4, 4), (3, 4, 3), (4, 2, 2), (3, 2, 2), (4, 3, 3),
  (3, 0, 3), (4, 0, 4), (0, 4, 3), (4, 99, 4), (3, 1, 2),
])
def test_gap_cycle_limits(maximum, requested, expected):
  assert cruise_gap_levels(requested, maximum) == expected


@pytest.mark.parametrize("maximum,requested,pcm_gap,expected", [
  (4, 2, 0, [1, 0, 1, 0]),
  (4, 2, 4, [1, 0, 1, 0]),
  (4, 3, 4, [2, 1, 0, 2]),
  (3, 2, 3, [1, 0, 1, 0]),
  (4, 4, 0, [3, 2, 1, 0]),
  (3, 4, 0, [2, 1, 0, 2]),
])
def test_gap_button_cycles_selected_levels(maximum, requested, pcm_gap, expected):
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, False)
  helper.CP = SimpleNamespace(openpilotLongitudinalControl=True)
  values = {"LongitudinalPersonalityMax": maximum, "CruiseGapLevels": requested, "LongitudinalPersonality": 0}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  CS.pcmCruiseGap = pcm_gap
  for personality in expected:
    assert helper._update_cruise_buttons(CS, CC, 80) == 80
    assert values["LongitudinalPersonality"] == personality
  assert values["CruiseGapLevels"] == requested


@pytest.mark.parametrize("openpilot_long,requested,pcm_gap,current,expected", [
  (True, 2, 4, 3, 1),  # Reducing from TF4 enters TF2 on the next press.
  (True, 4, 3, 0, 3),  # openpilot long cycles its own gap: the camera's gap is still old on the release frame (12-12).
  (True, 4, 4, 3, 2),  # pressed at TF4 with the camera still at 4: one step down, not lost.
  (False, 2, 4, 0, 3),  # Stock ACC owns its gap cycle.
  (False, 2, 0, 0, 3),
  (True, 4, 9, 0, 3),  # Invalid OEM values cannot create an invalid enum.
])
def test_gap_button_reduction_and_oem_gap(openpilot_long, requested, pcm_gap, current, expected):
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper._upstream_long = True  # Hyundai, Kia and Genesis
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, False)
  helper.CP = SimpleNamespace(openpilotLongitudinalControl=openpilot_long)
  values = {"LongitudinalPersonalityMax": 4, "CruiseGapLevels": requested, "LongitudinalPersonality": current}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  CS.pcmCruiseGap = pcm_gap
  helper._update_cruise_buttons(CS, CC, 80)
  assert values["LongitudinalPersonality"] == expected


def test_other_brands_keep_the_vehicle_reported_gap():
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, False)
  values = {"LongitudinalPersonalityMax": 4, "CruiseGapLevels": 4, "LongitudinalPersonality": 0}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  CS.pcmCruiseGap = 3
  helper._update_cruise_buttons(CS, CC, 80)
  assert values["LongitudinalPersonality"] == 2


def test_gap_long_press_still_changes_driving_mode():
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, True)
  values = {"MyDrivingMode": 4, "LongitudinalPersonality": 1}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  helper._update_cruise_buttons(CS, CC, 80)
  assert values == {"MyDrivingMode": 1, "LongitudinalPersonality": 1}


def gm_gap_helper(remote=None):
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, False)
  if remote is not None:
    helper.bluetooth_commands = SimpleNamespace(read=lambda **kwargs: remote)
  helper.CP = SimpleNamespace(openpilotLongitudinalControl=True)
  helper._gm_gap_menu = True
  values = {"LongitudinalPersonalityMax": 3, "CruiseGapLevels": 4, "LongitudinalPersonality": 0}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  CS.pcmCruiseGap = 0
  return helper, CS, CC, values


def gm_gap_press(helper, CS, CC, frame):
  helper.frame = frame
  helper._update_cruise_buttons(CS, CC, 80)


def test_gm_first_gap_press_only_opens_the_cluster_menu():
  """rlog 00000034--85cda4f166--12 (Bolt ACC w Pedal, 2026-11-23): one press moved the comma from 1 to 3 bars while the
  cluster only showed its menu. As StarPilot: the first press opens it, presses within 3.5 s change the gap."""
  helper, CS, CC, values = gm_gap_helper()
  gm_gap_press(helper, CS, CC, 1000)
  assert values["LongitudinalPersonality"] == 0
  gm_gap_press(helper, CS, CC, 1100)
  assert values["LongitudinalPersonality"] == 2
  gm_gap_press(helper, CS, CC, 1100 + GM_GAP_MENU_FRAMES - 1)  # each press keeps the menu up
  assert values["LongitudinalPersonality"] == 1
  gm_gap_press(helper, CS, CC, 1100 + 2 * GM_GAP_MENU_FRAMES)  # closed again: only reopens it
  assert values["LongitudinalPersonality"] == 1
  gm_gap_press(helper, CS, CC, 1100 + 2 * GM_GAP_MENU_FRAMES + 50)
  assert values["LongitudinalPersonality"] == 0


def test_gm_remote_gap_and_other_cars_change_at_once():
  helper, CS, CC, values = gm_gap_helper(remote="gapAdjustCruise")
  gm_gap_press(helper, CS, CC, 1000)
  assert values["LongitudinalPersonality"] == 2
  helper, CS, CC, values = gm_gap_helper()
  helper._gm_gap_menu = False
  gm_gap_press(helper, CS, CC, 1000)
  assert values["LongitudinalPersonality"] == 2


def test_gm_gap_menu_cars():
  assert has_gm_gap_menu(SimpleNamespace(brand="gm", flags=0))
  assert has_gm_gap_menu(SimpleNamespace(brand="gm", flags=1))  # PEDAL_LONG (Bolt ACC w Pedal mode 2)
  assert not has_gm_gap_menu(SimpleNamespace(brand="gm", flags=4))  # NO_CAMERA: no stock cluster menu
  assert not has_gm_gap_menu(SimpleNamespace(brand="hyundai", flags=0))


@pytest.mark.parametrize('held_frames', [3, 55, 130])
def test_gm_refused_resume_neither_engages_nor_changes_speed(held_frames):
  """Traverse before the ECM holds a set speed (opendbc CarState.resume_allowed False): the whole RES gesture is consumed"""
  helper, CS, CC = make_remote_helper(None)
  helper._cruise_button_mode = 2
  helper._cruise_speed_unit_basic = 5
  helper._cruise_speed_table = [80, 90, 100]
  helper.resume_allowed = False
  speed = 80
  for frame in range(held_frames + 1):
    CS.buttonEvents = ([{'type': 'accelCruise', 'pressed': True}] if frame == 0 else
                       [{'type': 'accelCruise', 'pressed': False}] if frame == held_frames else [])
    CS.buttonEnable = False
    speed = helper._update_cruise_buttons(CS, CC, speed)
    assert speed == 80 and helper._activate_cruise <= 0, frame


@pytest.mark.parametrize('action', ['accelCruise', 'accelCruiseLong'])
def test_gm_bluetooth_resume_waits_for_the_ecm_set_speed(action):
  helper, CS, CC = make_remote_helper(action)
  helper.resume_allowed = False
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper._activate_cruise <= 0
  helper.resume_allowed = True
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == 1


@pytest.mark.parametrize('action', ['decelCruise', 'decelCruiseLong'])
def test_gm_bluetooth_set_still_engages_without_a_set_speed(action):
  helper, CS, CC = make_remote_helper(action)
  helper.resume_allowed = False
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == 1


def test_gm_engaged_resume_still_raises_the_speed():
  helper, CS, CC = make_remote_helper('accelCruiseLong', enabled=True)
  helper.resume_allowed = False
  assert helper._update_cruise_buttons(CS, CC, 83) == 90


DRIVE = 1_234_567_890_123  # deviceState.startedMonoTime of the drive in these tests


class AlwaysLateralParams:
  """Only what the CancelButtonMode 2 long press reads: the saved AlwaysLateral. Every write is recorded, and none is
  expected: this drive's value lives in card only (user request 2026-12-06)."""
  def __init__(self, always_lateral):
    self.values = {'AlwaysLateral': always_lateral}
    self.writes = []

  def get_bool(self, key):
    return bool(self.values.get(key))

  def get_int(self, key):
    return int(self.values.get(key, 0))

  def _write(self, key, value=None):
    self.writes.append((key, value))

  put = put_bool = put_nonblocking = put_bool_nonblocking = _write

  def remove(self, key):
    self.writes.append((key, None))


def make_cancel_helper(mode, always_lateral, gear='drive', lat_enabled=True, action=None, drive=DRIVE, restarted=False):
  helper, CS, CC = make_remote_helper(action)
  helper._card_restarted = restarted  # card.py: CarParams was already there when this card started
  helper._cancel_button_mode = mode
  helper._lat_enabled = lat_enabled
  helper.params = AlwaysLateralParams(always_lateral)
  helper._drive_id = drive  # card has seen this drive's deviceState
  helper._had_drive = bool(drive)
  helper._always_lateral_saved = always_lateral  # read with the other settings (update_params)
  CS.gearShifter = gear
  CS.radarInput.canPacketCount = 3  # card fills this from the CAN it just received
  return helper, CS, CC


def sync(helper, drive=DRIVE, frames=1):
  """card frames with this drive's deviceState (update_v_cruise calls the sync every frame)."""
  sm = {'deviceState': SimpleNamespace(startedMonoTime=drive)}
  for _ in range(frames):
    helper._sync_always_lateral_drive(sm)


def hold_cancel(helper, CS, CC, frames):
  """Press the wheel's cancel, hold it for `frames` card frames, then release it."""
  for frame in range(frames + 1):
    if frame == 0:
      CS.buttonEvents = [{'type': 'cancel', 'pressed': True}]
    elif frame == frames:
      CS.buttonEvents = [{'type': 'cancel', 'pressed': False}]
    else:
      CS.buttonEvents = []
    helper._update_cruise_buttons(CS, CC, 80)


@pytest.mark.parametrize('always_lateral', [False, True])
@pytest.mark.parametrize('frames', [82, 300])
def test_mode2_long_cancel_switches_always_lateral_for_the_drive_once(always_lateral, frames):
  helper, CS, CC = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral)
  hold_cancel(helper, CS, CC, frames)
  # this drive's value only, kept in card; the saved AlwaysLateral is never written (user request 2026-12-06)
  assert helper.params.writes == []
  assert helper._always_lateral_drive is (not always_lateral)
  assert helper.always_lateral_now() is (not always_lateral)
  # On: steering is allowed at once (it steers without engaging); off: the allowance goes too.
  assert helper._lat_enabled == (not always_lateral)
  assert helper._cruise_cancel_state


@pytest.mark.parametrize('always_lateral', [False, True])
def test_mode2_short_cancel_is_mode0(always_lateral):
  helper, CS, CC = make_cancel_helper(2, always_lateral)
  hold_cancel(helper, CS, CC, 3)
  assert helper.params.writes == []
  assert helper._lat_enabled
  assert helper._cruise_cancel_state


@pytest.mark.parametrize('always_lateral', [False, True])
def test_mode2_long_cancel_in_park_switches_too(always_lateral):
  # A cancel in P no longer shuts the device down (2026-12-05), so P is an ordinary gear for the switch.
  helper, CS, CC = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral, gear='park')
  hold_cancel(helper, CS, CC, 100)
  assert helper.params.writes == []
  assert helper.always_lateral_now() is (not always_lateral)
  assert helper._lat_enabled == (not always_lateral)


@pytest.mark.parametrize('mode', [0, 1])
def test_other_modes_long_cancel_still_only_drops_lateral(mode):
  helper, CS, CC = make_cancel_helper(mode, False)
  hold_cancel(helper, CS, CC, 100)
  assert helper.params.writes == []
  assert helper._always_lateral_drive is None
  assert not helper._lat_enabled


def test_mode2_bluetooth_long_cancel_switches_too():
  # Bluetooth commands are read only in D (cruise.py), so this one is checked in D.
  helper, CS, CC = make_cancel_helper(2, False, lat_enabled=False, action='cancelLong')
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper.params.writes == [] and helper.always_lateral_now() is True
  assert helper._lat_enabled


@pytest.mark.parametrize('always_lateral', [False, True])
@pytest.mark.parametrize('can_timeout', [False, True])
def test_mode2_lost_release_while_can_is_invalid_changes_nothing(always_lateral, can_timeout):
  # The press arrives, then CAN drops and the release is never seen: the long-press count must not turn that into a
  # switch of the saved setting (turning steering on from a short press).
  helper, CS, CC = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral)
  CS.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  helper._update_cruise_buttons(CS, CC, 80)
  CS.canValid = False
  CS.canTimeout = can_timeout
  CS.buttonEvents = []
  for _ in range(150):
    helper._update_cruise_buttons(CS, CC, 80)
  assert helper.params.writes == []
  assert helper._lat_enabled == always_lateral


@pytest.mark.parametrize('always_lateral', [False, True])
def test_mode2_lost_release_while_can_stopped_with_stale_flags_changes_nothing(always_lateral):
  # CAN stops altogether: card keeps running every 20 ms on empty CAN, and the parser flags can stay at their last
  # (valid) values. No packets on the frames the button is held means the press does not count.
  helper, CS, CC = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral)
  CS.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  helper._update_cruise_buttons(CS, CC, 80)
  CS.buttonEvents = []
  CS.radarInput.canPacketCount = 0
  for _ in range(150):
    helper._update_cruise_buttons(CS, CC, 80)
  assert helper.params.writes == []
  assert helper._lat_enabled == always_lateral


@pytest.mark.parametrize('always_lateral', [False, True])
@pytest.mark.parametrize('outage', ['invalid', 'timeout', 'no_packets'])
def test_mode2_can_outage_during_the_hold_changes_nothing_even_after_recovery(always_lateral, outage):
  # CAN is out for a while during the hold and back (still without a release) before the long-press frame.
  helper, CS, CC = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral)
  for frame in range(101):
    out = 5 <= frame < 65
    CS.canValid = not (out and outage == 'invalid')
    CS.canTimeout = out and outage == 'timeout'
    CS.radarInput.canPacketCount = 0 if out and outage == 'no_packets' else 3
    CS.buttonEvents = [{'type': 'cancel', 'pressed': True}] if frame == 0 else []
    helper._update_cruise_buttons(CS, CC, 80)
  assert helper.params.writes == []


@pytest.mark.parametrize('gap_ms', [40, 160])
def test_mode2_wheel_button_frames_must_keep_arriving(gap_ms):
  # GM: the parser still calls 0x1E1 valid for 300 ms after its last frame, so a release lost in a gap of the button
  # frames alone (other CAN still arriving) would read as a long press. Short gaps are normal and still count.
  helper, CS, CC = make_cancel_helper(2, False, lat_enabled=False)
  t = 1_000_000_000
  last_button = t
  for frame in range(101):
    t += 10_000_000
    if frame % 3 == 0 and not 50 <= frame < 50 + gap_ms // 10:  # 33 Hz button frames, with one gap
      last_button = t
    CS.radarInput.lastCanMonoTime = t
    helper.button_frame_ts = last_button
    CS.buttonEvents = [{'type': 'cancel', 'pressed': True}] if frame == 0 else []
    helper._update_cruise_buttons(CS, CC, 80)
  assert helper.params.writes == []
  assert helper._always_lateral_drive is (True if gap_ms == 40 else None)


def test_mode2_long_cancel_alternates_on_and_off_through_the_drive():
  # user request 2026-12-06: saved 0, then each long press goes 1, 0, 1, ... for the drive; the saved value stays 0
  helper, CS, CC = make_cancel_helper(2, False, lat_enabled=False)
  for n in range(4):
    hold_cancel(helper, CS, CC, 100)
    assert helper.always_lateral_now() is (n % 2 == 0)
    assert helper._lat_enabled == (n % 2 == 0)
  assert helper.params.writes == [] and helper.params.values['AlwaysLateral'] is False


@pytest.mark.parametrize('sent', [False, True])
def test_mode2_long_cancel_flips_what_card_sends_not_a_newer_stored_setting(sent):
  # Codex review 2026-12-06 round 6 #2: Carrot Web changed the saved setting and card has not read it yet (it reads
  # settings every 10 frames); the press flips what card sends now, which is what the driver has
  helper, CS, CC = make_cancel_helper(2, sent, lat_enabled=sent)
  helper.params.values['AlwaysLateral'] = not sent
  assert helper.always_lateral_now() is sent
  hold_cancel(helper, CS, CC, 100)
  assert helper.always_lateral_now() is (not sent)
  assert helper._lat_enabled == (not sent)


NEXT_DRIVE = DRIVE + 600 * 10**9


@pytest.mark.parametrize('always_lateral', [False, True])
def test_a_new_drive_starts_from_the_saved_setting_even_without_an_ignition_off(always_lateral):
  # Codex review 2026-12-06 round 2 #1: manager can miss the ignition-off between two drives (it reads the latest
  # deviceState only) and keep card running; the new drive's start time ends the last drive's value
  helper, CS, CC = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral)
  hold_cancel(helper, CS, CC, 100)
  assert helper.always_lateral_now() is (not always_lateral)
  # card has lived through the change: a new drive, not a restart within one, also for a card that was restarted
  helper._card_restarted = True
  sync(helper, NEXT_DRIVE)
  assert helper._always_lateral_drive is None
  assert helper.always_lateral_now() is always_lateral
  # and the first long press of the new drive flips the saved setting
  hold_cancel(helper, CS, CC, 100)
  assert helper.always_lateral_now() is (not always_lateral)
  assert helper.params.writes == []


@pytest.mark.parametrize('saved', [False, True])
@pytest.mark.parametrize('lat_enabled', [False, True])
@pytest.mark.parametrize('known_late', [False, True])
def test_a_card_restarted_within_the_drive_keeps_always_lateral_off_until_a_long_press(saved, lat_enabled, known_late):
  # Codex review 2026-12-06 rounds 6-7: only card restarts (the ignition and manager stay on), early or late in the
  # drive, and nothing tells it what a long cancel set before; the driver may have turned it off, so it stays off
  # even with the saved setting on
  helper, CS, CC = make_cancel_helper(2, saved, lat_enabled=lat_enabled, drive=0, restarted=True)
  assert helper.always_lateral_now() is False  # nothing before the drive is known
  if known_late:
    sync(helper, 0, frames=100)  # deviceState slow to arrive
  sync(helper)
  assert helper.always_lateral_now() is False
  assert helper._lat_enabled == lat_enabled  # the allowance as the new card started it
  sync(helper, frames=500)
  assert helper.always_lateral_now() is False
  hold_cancel(helper, CS, CC, 100)
  assert helper.always_lateral_now() is True and helper._lat_enabled
  hold_cancel(helper, CS, CC, 100)
  assert helper.always_lateral_now() is False and not helper._lat_enabled
  assert helper.params.writes == []


@pytest.mark.parametrize('saved', [False, True])
def test_a_card_started_with_the_drive_sends_the_saved_setting(saved):
  helper, _, _ = make_cancel_helper(2, saved, drive=0)
  sync(helper)
  assert helper._always_lateral_drive is None and helper.always_lateral_now() is saved


@pytest.mark.parametrize('mode', [0, 1])
@pytest.mark.parametrize('saved', [False, True])
@pytest.mark.parametrize('restarted', [False, True])
def test_other_modes_keep_the_saved_setting_after_a_card_restart(mode, saved, restarted):
  # modes 0 and 1 never switch it, so a restarted card sends the saved setting as before this change
  helper, _, _ = make_cancel_helper(mode, saved, drive=0, restarted=restarted)
  sync(helper)
  assert helper._always_lateral_drive is None and helper.always_lateral_now() is saved


@pytest.mark.parametrize('mode', [0, 1])
def test_the_restart_off_follows_the_mode(mode):
  # Codex review 2026-12-06 round 7 #1: switched from mode 2 to 0 or 1 within the drive, the restart's off goes (those
  # modes never switch it); back in 2 without a long press, it applies again
  helper, CS, CC = make_cancel_helper(2, True, drive=0, restarted=True)
  sync(helper)
  assert helper.always_lateral_now() is False
  helper._cancel_button_mode = mode
  sync(helper, frames=100)
  assert helper.always_lateral_now() is True
  helper._cancel_button_mode = 2
  assert helper.always_lateral_now() is False


@pytest.mark.parametrize('mode', [0, 1])
@pytest.mark.parametrize('saved', [False, True])
def test_a_long_press_value_lasts_the_drive_after_a_mode_change(mode, saved):
  # the driver's own choice for the drive stays until the drive ends (docs); the saved setting is not touched
  helper, CS, CC = make_cancel_helper(2, saved, lat_enabled=saved)
  hold_cancel(helper, CS, CC, 100)
  helper._cancel_button_mode = mode
  assert helper.always_lateral_now() is (not saved)
  sync(helper, NEXT_DRIVE)
  assert helper.always_lateral_now() is saved


@pytest.mark.parametrize('auto_engage', [0, 1])
@pytest.mark.parametrize('through_offroad', [False, True])
def test_a_later_drive_without_a_card_restart_starts_the_allowance_as_a_new_card(auto_engage, through_offroad):
  # round 4 #1: saved 1, the last drive's long presses left the allowance on, manager missed the ignition-off so the
  # same card sees the next drive: it starts as a new card would (AutoEngage), not as the last drive left it
  helper, CS, CC = make_cancel_helper(2, True, lat_enabled=True)
  helper.params.values['AutoEngage'] = auto_engage
  hold_cancel(helper, CS, CC, 100)
  hold_cancel(helper, CS, CC, 100)
  assert helper._lat_enabled and helper._always_lateral_drive is True
  if through_offroad:
    sync(helper, 0)
  sync(helper, NEXT_DRIVE)
  assert helper._always_lateral_drive is None
  assert helper._lat_enabled == bool(auto_engage)


def test_card_start_keeps_the_allowance_its_first_frames_gave():
  # a new card's first deviceState is not a later drive: an allowance set before it (cruise main already on) stays
  helper, CS, CC = make_cancel_helper(2, False, lat_enabled=True, drive=0)
  sync(helper)
  assert helper._lat_enabled


@pytest.mark.parametrize('always_lateral', [False, True])
def test_a_press_before_the_drive_is_known_changes_nothing(always_lateral):
  # card's first frames come before the first deviceState (startedMonoTime 0): no drive to switch it for, and the
  # press must not carry into the drive either (Codex review 2026-12-06 round 3 #1)
  helper, CS, CC = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral, drive=0)
  hold_cancel(helper, CS, CC, 100)
  bluetooth = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral, action='cancelLong', drive=0)
  bluetooth[0]._update_cruise_buttons(bluetooth[1], bluetooth[2], 80)
  for h in (helper, bluetooth[0]):
    assert h._lat_enabled == always_lateral and h._always_lateral_drive is None
    assert h._cruise_cancel_state  # still a cancel
  assert helper.always_lateral_now() is False
  sync(helper)
  assert helper.always_lateral_now() is always_lateral
  hold_cancel(helper, CS, CC, 100)
  assert helper.always_lateral_now() is (not always_lateral)


@pytest.mark.parametrize('always_lateral', [False, True])
@pytest.mark.parametrize('through_offroad', [False, True])
def test_a_cancel_held_across_the_drive_change_does_not_switch(always_lateral, through_offroad):
  # pressed in the last drive (or card's first frames), still held when the new drive id arrives (round 3 #1)
  helper, CS, CC = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral)
  for frame in range(101):
    if frame == 20 and through_offroad:
      sync(helper, 0)
    if frame == 30:
      sync(helper, NEXT_DRIVE)
    CS.buttonEvents = ([{'type': 'cancel', 'pressed': True}] if frame == 0 else
                       [{'type': 'cancel', 'pressed': False}] if frame == 100 else [])
    helper._update_cruise_buttons(CS, CC, 80)
  assert helper._always_lateral_drive is None
  assert not helper._lat_enabled  # the new drive starts the allowance as a new card does (AutoEngage 0)
  # the next press in the new drive works
  hold_cancel(helper, CS, CC, 100)
  assert helper.always_lateral_now() is (not always_lateral)


@pytest.mark.parametrize('always_lateral', [False, True])
def test_a_press_offroad_after_a_drive_is_not_carried_into_the_next(always_lateral):
  # card still running after the ignition-off (deviceState startedMonoTime 0) and not restarted for the next drive
  helper, CS, CC = make_cancel_helper(2, always_lateral, lat_enabled=always_lateral)
  sync(helper, 0)
  assert helper._always_lateral_drive is None
  hold_cancel(helper, CS, CC, 100)
  assert helper._always_lateral_drive is None and helper._lat_enabled == always_lateral
  sync(helper, NEXT_DRIVE)
  assert helper._always_lateral_drive is None and helper.always_lateral_now() is always_lateral


def test_card_sends_nothing_before_the_drive_is_known_then_the_saved_setting():
  helper, _, _ = make_cancel_helper(2, True, drive=0)
  assert helper.always_lateral_now() is False
  sync(helper)
  assert helper.always_lateral_now() is True
  helper._always_lateral_saved = False  # changed in Carrot Web
  assert helper.always_lateral_now() is False
  sync(helper, 0)  # offroad
  helper._always_lateral_saved = True
  assert helper.always_lateral_now() is False


def test_card_syncs_the_drive_every_frame_and_subscribes_device_state():
  import ast
  import inspect
  from pathlib import Path
  from openpilot.selfdrive.car import cruise
  update = next(n for n in ast.walk(ast.parse(inspect.getsource(cruise.VCruiseCarrot)))
                if isinstance(n, ast.FunctionDef) and n.name == 'update_v_cruise')
  calls = [ast.unparse(n) for n in ast.walk(update) if isinstance(n, ast.Call)]
  assert calls.index('self.update_params(is_metric)') < calls.index('self._sync_always_lateral_drive(sm)')
  card = (Path(cruise.__file__).parent / 'card.py').read_text(encoding='utf-8')
  # the restart check reads CarParams before this card writes it, and hands the result to the cruise helper
  check = card.index('card_restarted = self.params.get("CarParams") is not None')
  assert check < card.index('self.params.put("CarParams", cp_bytes)') < card.index('VCruiseCarrot(self.CP, card_restarted)')
  sub = re.search(r"self\.sm = messaging\.SubMaster\(\[(.*?)\]\)", card, re.S)
  assert sub and "'deviceState'" in sub.group(1)
  assert 'CS.alwaysLateral = self.v_cruise_helper.always_lateral_now()' in card
  # nothing about it is stored: the saved setting is only read, and no other key is written
  src = inspect.getsource(cruise)
  assert not re.search(r'put\w*\(ALWAYS_LATERAL_PARAM', src)
  assert 'AlwaysLateralDrive' not in src


class WebSpeedReader:
  """The web set-speed journal reader: records what each read was allowed and hands its presses to an allowed one."""
  def __init__(self, *actions, pressed=1.0, written=None, shown=None):
    written = pressed if written is None else written
    self.messages = [{'action': a, 'pressed': pressed, 'time': written, 'shown': shown} for a in actions if a is not None]
    self.calls = []

  def take(self, allowed=True, now=None):
    self.calls.append(allowed)
    taken, self.messages = self.messages, []
    return taken if allowed else []


def make_web_speed_helper(*actions, enabled=True, pressed=1.0):
  helper, CS, CC = make_remote_helper(None, enabled=enabled)
  helper.web_speed_commands = WebSpeedReader(*actions, pressed=pressed)
  helper._web_cc_ok = True          # carControl received and valid (update_v_cruise sets it from the SubMaster)
  helper._web_allowed_since = 0.0   # a step could apply since well before the presses above
  helper.CP.openpilotLongitudinalControl = True
  CS.gasPressed = False
  return helper, CS, CC


@pytest.mark.parametrize('action,start,expected', [
  ('speedUp5', 83, 85), ('speedUp5', 85, 90), ('speedUp5', 84.4, 85), ('speedUp5', 84.995, 90), ('speedUp5', 159, 160),
  ('speedUp5', 160, 161), ('speedDown5', 83, 80), ('speedDown5', 80, 75), ('speedDown5', 80.4, 75),
  ('speedDown5', 85.005, 80), ('speedDown5', 7, 5), ('speedDown5', 5, 5),
])
def test_web_step_moves_the_shown_set_speed_to_the_next_multiple_of_five(action, start, expected):
  # from the set speed as the screens show it (rounded): 84.995 shows as 85, so +5 is 90 and never a 0.005 step
  helper, CS, CC = make_web_speed_helper(action)
  assert helper._update_cruise_buttons(CS, CC, start) == pytest.approx(expected)
  assert helper.web_speed_commands.calls == [True]
  assert helper._activate_cruise == 0 and helper.button_cnt == 0   # never an engagement or a held button


@pytest.mark.parametrize('is_metric', [True, False])
def test_web_step_is_five_km_h_on_every_car(is_metric):
  # the remote window shows km/h on every car (the live stream's vCruiseCluster), so its step is in km/h too
  helper, CS, CC = make_web_speed_helper('speedUp5')
  helper.is_metric = is_metric
  assert helper._update_cruise_buttons(CS, CC, 80) == 85


def test_web_presses_waiting_together_all_apply_in_order():
  helper, CS, CC = make_web_speed_helper('speedUp5', 'speedUp5')
  assert helper._update_cruise_buttons(CS, CC, 80) == 90
  helper, CS, CC = make_web_speed_helper('speedUp5', 'speedDown5')
  assert helper._update_cruise_buttons(CS, CC, 83) == 80
  assert helper._pause_auto_speed_up is True


@pytest.mark.parametrize('action,auto,expected', [
  ('speedDown5', 105, 80), ('speedUp5', 105, 85),   # a rule raising it on the same frame (a road-limit rise): capped
  ('speedDown5', 50, 50), ('speedUp5', 50, 50),     # a rule lowering it (a lower limit, a paddle-decel release): wins
  (None, 105, 105),
])
def test_web_step_caps_this_frame_s_automatic_rules_and_lower_results_win(action, auto, expected):
  # Codex review 2026-12-16: round 1 P1-1 (a rule raising past the press) and round 2 P1-2/P1-3 (a lower result lost)
  helper, CS, CC = make_web_speed_helper(action)
  seen = []
  helper._update_cruise_state = lambda CS, CC, v_cruise_kph: seen.append(v_cruise_kph) or auto
  assert helper._update_cruise_buttons(CS, CC, 83) == expected
  assert seen == [83 if action is None else 80 if action == 'speedDown5' else 85]   # the rules start from the step


@pytest.mark.parametrize('command,arg,results', [
  ('CRUISE', 'STOP', {None: 5, 'speedDown5': 5, 'speedUp5': 10}),
  ('SPEED', '60', {None: 60, 'speedDown5': 55, 'speedUp5': 65}),
])
@pytest.mark.parametrize('action', [None, 'speedDown5', 'speedUp5'])
def test_web_step_starts_from_a_carrot_command_on_the_same_frame(command, arg, results, action):
  # Codex review 2026-12-16 round 2 P1-1: a STOP or SPEED command consumed on the press frame is kept, the step follows it
  helper, CS, CC = make_web_speed_helper(action)
  helper._carrot_command = VCruiseCarrot._carrot_command.__get__(helper)   # the real one (the helper stubs it)
  helper._cruise_speed_initialized = True
  helper.carrot_cmd_index, helper.carrot_cmd_index_last = 7, 6
  helper.carrot_cmd, helper.carrot_arg = command, arg
  assert helper._update_cruise_buttons(CS, CC, 100) == results[action]
  assert helper._update_cruise_buttons(CS, CC, results[action]) == results[action]   # consumed once, nothing later


def test_web_down_pauses_the_speed_up_only_after_this_frame_s_rules():
  # Codex review 2026-12-16 round 3 A-2: a lower model speed (ApplyModelSpeed < 0) on the press frame still applies
  helper, CS, CC = make_web_speed_helper('speedDown5')
  helper._pause_auto_speed_up = False
  seen = []
  helper._update_cruise_state = lambda CS, CC, v_cruise_kph: seen.append(helper._pause_auto_speed_up) or 79
  assert helper._update_cruise_buttons(CS, CC, 83) == 79
  assert seen == [False] and helper._pause_auto_speed_up is True
  helper.web_speed_commands = WebSpeedReader()
  helper._pause_auto_speed_up = False
  helper._update_cruise_buttons(CS, CC, 79)
  assert helper._pause_auto_speed_up is False     # no press: the flag is not left over from the last frame


@pytest.mark.parametrize('paused', [False, True])
def test_web_down_pauses_the_automatic_speed_up_and_up_leaves_it(paused):
  helper, CS, CC = make_web_speed_helper('speedUp5')
  helper._pause_auto_speed_up = paused
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._pause_auto_speed_up is paused
  helper, CS, CC = make_web_speed_helper('speedDown5')
  helper._pause_auto_speed_up = paused
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._pause_auto_speed_up is True


@pytest.mark.parametrize('block', ['disengaged', 'carcontrol_stale', 'can', 'unavailable', 'pcm', 'gas'])
@pytest.mark.parametrize('action', ['speedUp5', 'speedDown5'])
def test_web_step_is_dropped_unless_openpilot_is_engaged_and_sets_the_speed(block, action):
  helper, CS, CC = make_web_speed_helper(action, enabled=block != 'disengaged')
  if block == 'carcontrol_stale':
    helper._web_cc_ok = False      # SubMaster keeps the last carControl.enabled after messages stop or turn invalid
  if block == 'can':
    CS.canValid = False
  if block == 'unavailable':
    CS.cruiseState.available = False
  if block == 'pcm':
    helper.CP.pcmCruise = True
  if block == 'gas':
    CS.gasPressed = True           # gas sync would undo it on the same frame
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper.web_speed_commands.calls == [False]   # read and dropped, not kept for later
  assert helper._activate_cruise == 0


@pytest.mark.parametrize('busy', ['wheel_press', 'wheel_held', 'bluetooth'])
def test_web_step_waits_while_a_wheel_or_bluetooth_button_acts(busy):
  helper, CS, CC = make_web_speed_helper('speedUp5')
  if busy == 'wheel_press':
    CS.buttonEvents = [{'type': 'gapAdjustCruise', 'pressed': True}]
  if busy == 'wheel_held':
    helper.button_cnt, helper.button_prev, helper._button_press_can_ok = 5, ButtonType.gapAdjustCruise, False
  if busy == 'bluetooth':
    helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'carrotCruise' if allowed else None)
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper.web_speed_commands.calls == []         # not read: it stays in the journal for the next free frame


def test_web_press_made_before_this_engagement_is_dropped():
  # sent while disengaged, read after a wheel RES engaged: never applied (press times are the server-checked tap times)
  helper, CS, CC = make_web_speed_helper(enabled=False)
  assert helper._web_speed_step(CS, CC, 80, busy=False, now=100.0) is None
  assert helper._web_allowed_since is None
  CC.enabled = True
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=100.04)
  assert helper._web_speed_step(CS, CC, 80, busy=True, now=100.05) is None    # RES held: not read, allowed from now
  assert helper._web_allowed_since == 100.05
  assert helper._web_speed_step(CS, CC, 80, busy=False, now=100.12) is None   # pressed before 100.05: dropped
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=100.2)
  assert helper._web_speed_step(CS, CC, 80, busy=False, now=100.3) == 85      # pressed while engaged: applied
  CC.enabled = False                                                           # disengage and engage again
  helper._web_speed_step(CS, CC, 85, busy=False, now=101.0)
  CC.enabled = True
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=101.05)
  assert helper._web_speed_step(CS, CC, 85, busy=False, now=101.1) is None   # allowed again only from 101.1
  assert helper._web_allowed_since == 101.1


@pytest.mark.parametrize('block', ['disengaged', 'gas', 'carcontrol_stale'])
def test_web_press_between_the_last_blocked_and_first_allowed_frame_is_dropped(block):
  # Codex review 2026-12-16 round 3 A-1: blocked at 100.030, pressed 100.033, written 100.037, first allowed 100.040
  helper, CS, CC = make_web_speed_helper()
  if block == 'disengaged':
    CC.enabled = False
  elif block == 'gas':
    CS.gasPressed = True
  else:
    helper._web_cc_ok = False
  helper._web_speed_step(CS, CC, 83, busy=False, now=100.03)
  CC.enabled, CS.gasPressed, helper._web_cc_ok = True, False, True
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=100.033, written=100.037)
  assert helper._web_speed_step(CS, CC, 83, busy=True, now=100.04) is None
  assert helper._web_speed_step(CS, CC, 83, busy=False, now=100.06) is None
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=100.108, written=100.037)   # a future page estimate
  assert helper._web_speed_step(CS, CC, 83, busy=False, now=100.09) is None
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=100.07, written=100.075)
  assert helper._web_speed_step(CS, CC, 83, busy=False, now=100.1) == 85


def test_web_step_needs_openpilot_longitudinal():
  # Codex review 2026-12-16 round 3 A-5
  helper, CS, CC = make_web_speed_helper('speedUp5')
  helper.CP.openpilotLongitudinalControl = False
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper.web_speed_commands.calls == [False]


@pytest.mark.parametrize('action,frame,shown,expected', [
  ('speedDown5', 105, 83, 80), ('speedUp5', 105, 83, 85),   # raised since the tap (a road limit): from what was shown
  ('speedDown5', 55, 83, 50), ('speedUp5', 55, 83, 60),     # lowered since: from the lower value
  ('speedDown5', 83, None, 80), ('speedUp5', 83, float('nan'), 85), ('speedUp5', 83, True, 85),
])
def test_web_step_starts_from_the_lower_of_the_frame_value_and_the_shown_value(action, frame, shown, expected):
  # Codex review 2026-12-16 round 3 A-3: shown 83, raised to 105 during the network delay, -5 gives 80 (not 100)
  helper, CS, CC = make_web_speed_helper()
  helper.web_speed_commands = WebSpeedReader(action, shown=shown)
  assert helper._update_cruise_buttons(CS, CC, frame) == expected


def test_web_press_with_a_future_page_time_uses_the_server_write_time():
  helper, CS, CC = make_web_speed_helper(enabled=False)
  helper._web_speed_step(CS, CC, 80, busy=False, now=100.0)
  CC.enabled = True
  helper._web_speed_step(CS, CC, 80, busy=False, now=100.03)
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=100.108, written=100.008)
  assert helper._web_speed_step(CS, CC, 80, busy=False, now=100.08) is None


def test_web_press_made_while_the_gas_was_pressed_is_dropped_after_release():
  # every frame counts, also the reads the journal's 20 ms poll gap skips
  helper, CS, CC = make_web_speed_helper()
  CS.gasPressed = True
  helper._web_speed_step(CS, CC, 80, busy=False, now=100.46)
  helper._web_speed_step(CS, CC, 80, busy=False, now=100.47)
  CS.gasPressed = False
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=100.465)
  assert helper._web_speed_step(CS, CC, 80, busy=False, now=100.48) is None
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=100.485)
  assert helper._web_speed_step(CS, CC, 80, busy=False, now=100.49) == 85


def test_web_allowed_time_follows_carcontrol_that_is_not_current():
  helper, CS, CC = make_web_speed_helper()
  helper._web_cc_ok = False
  helper._web_speed_step(CS, CC, 80, busy=False, now=50.0)
  helper._web_speed_step(CS, CC, 80, busy=True, now=50.08)      # also on a busy frame
  assert helper._web_allowed_since is None
  helper._web_cc_ok = True
  helper.web_speed_commands = WebSpeedReader('speedUp5', pressed=50.05)
  assert helper._web_speed_step(CS, CC, 80, busy=False, now=50.1) is None   # before carControl came back
  assert helper._web_allowed_since == 50.1


@pytest.mark.parametrize('field', ['pressed', 'time'])
@pytest.mark.parametrize('value', [None, 'x', float('nan'), float('inf'), True])
def test_web_press_without_a_usable_press_time_is_dropped(field, value):
  helper, CS, CC = make_web_speed_helper('speedUp5')
  helper.web_speed_commands.messages[0][field] = value
  assert helper._update_cruise_buttons(CS, CC, 80) == 80


@pytest.mark.parametrize('action', ['speedUp5', 'speedDown5'])
@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf')])
def test_web_step_on_a_non_finite_set_speed_changes_nothing_and_never_raises(action, bad):
  helper, CS, CC = make_web_speed_helper(action)
  result = helper._update_cruise_buttons(CS, CC, bad)
  assert result == bad or (math.isnan(result) and math.isnan(bad))
  assert helper._pause_auto_speed_up is True   # untouched (the helper starts paused)


def test_web_step_through_the_real_journal_waits_for_a_free_frame_and_applies_once(tmp_path):
  import time
  from openpilot.selfdrive.carrot.bluetooth.model import WEB_SPEED_ACTIONS, CommandReader, CommandWriter
  helper, CS, CC = make_web_speed_helper()
  helper.web_speed_commands = CommandReader('speed', root=tmp_path, actions=WEB_SPEED_ACTIONS)
  writer = CommandWriter(tmp_path)
  writer.speed('web', 'speedUp5', time.monotonic(), time.monotonic())
  CS.buttonEvents = [{'type': 'gapAdjustCruise', 'pressed': True}]
  assert helper._update_cruise_buttons(CS, CC, 80) == 80       # a wheel press on this frame: it waits
  CS.buttonEvents = []
  helper.button_cnt = 0
  assert helper._update_cruise_buttons(CS, CC, 80) == 85
  helper.web_speed_commands.last_check = 0.0                   # past the reader's 20 ms poll gap
  assert helper._update_cruise_buttons(CS, CC, 85) == 85       # one press, one step


def test_web_journal_hands_every_waiting_press_to_one_read_and_keeps_a_future_one(tmp_path):
  from openpilot.selfdrive.carrot.bluetooth.model import WEB_SPEED_ACTIONS, CommandReader, CommandWriter
  reader = CommandReader('speed', root=tmp_path, actions=WEB_SPEED_ACTIONS)
  t = reader.started
  writer = CommandWriter(tmp_path)
  writer.speed('web', 'speedUp5', t + 0.001, t)
  writer.speed('web', 'speedDown5', t + 0.009, t)
  writer.speed('web', 'speedUp5', t + 0.3, t)                  # written after the read below took its clock
  taken = reader.take(now=t + 0.2)
  assert [m['action'] for m in taken] == ['speedUp5', 'speedDown5'] and all(m['pressed'] == t for m in taken)
  assert reader.take(now=t + 0.21) == []                       # inside the 20 ms poll gap
  assert [m['action'] for m in reader.take(now=t + 0.35)] == ['speedUp5']   # not lost as "from the future"
  assert reader.take(now=t + 0.5) == []


def test_web_journal_refused_read_drops_what_it_finds(tmp_path):
  from openpilot.selfdrive.carrot.bluetooth.model import WEB_SPEED_ACTIONS, CommandReader, CommandWriter
  reader = CommandReader('speed', root=tmp_path, actions=WEB_SPEED_ACTIONS)
  t = reader.started
  CommandWriter(tmp_path).speed('web', 'speedUp5', t + 0.001, t)
  assert reader.take(allowed=False, now=t + 0.1) == []
  assert reader.take(now=t + 0.2) == []


def make_traverse_full_helper(monkeypatch, tmp_path, *, road_limit=80, gas_sync=0):
  """The real VCruiseCarrot.update_v_cruise for the Traverse with openpilot long, engaged, with the web journal in
  tmp_path. Params, SubMaster and the Bluetooth reader are in memory (test_toyota_pcm_mode0)."""
  import openpilot.selfdrive.car.cruise as cruise
  from openpilot.cereal import log
  from openpilot.selfdrive.carrot.bluetooth.model import WEB_SPEED_ACTIONS, CommandReader
  from openpilot.selfdrive.car.tests.test_toyota_pcm_mode0 import MemoryParams, MemoryReader, SubMaster

  monkeypatch.setattr(cruise, 'Params', MemoryParams)
  monkeypatch.setattr(cruise, 'CommandReader', MemoryReader)
  helper = VCruiseCarrot(car.CarParams(brand='gm', carFingerprint='CHEVROLET_TRAVERSE',
                                      pcmCruise=False, openpilotLongitudinalControl=True))
  helper.web_speed_commands = CommandReader('speed', root=tmp_path, actions=WEB_SPEED_ACTIONS)
  helper.params.values.update({'AutoSpeedUptoRoadSpeedLimit': 100, 'AutoRoadSpeedAdjust': -1,
                               'AutoRoadSpeedLimitOffset': 5, 'ApplyModelSpeed': 0, 'AutoGasSyncSpeed': gas_sync})
  helper.cruise_state_available_last = True
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 83
  helper._gas_pressed_count = helper._brake_pressed_count = -2
  helper._pause_auto_speed_up = False
  CS = car.CarState(canValid=True, gearShifter='drive', vEgo=70 / 3.6, vEgoCluster=70 / 3.6,
                    cruiseState={'available': True, 'enabled': True})
  sm = SubMaster(CS)
  sm['carrotMan'].nRoadLimitSpeed = road_limit
  radar = log.Event.new_message()
  radar.init('radarState')
  radar.radarState.leadOne.status = True
  radar.radarState.leadOne.dRel = 40
  radar.radarState.leadOne.vLeadK = 80 / 3.6
  sm['radarState'] = radar.radarState
  sm.alive.update({'radarState': True, 'carControl': True})
  sm.valid['carControl'] = True
  for _ in range(2):   # the first frame takes the road limit as a change (from the initial 30) and sets limit + offset
    helper.update_v_cruise(CS, sm, True)
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 83
  return helper, CS, sm


@pytest.mark.parametrize('action', [None, 'speedDown5', 'speedUp5'])
def test_full_update_lower_road_limit_on_the_press_frame_still_lowers_and_stays(monkeypatch, tmp_path, action):
  # Codex review 2026-12-16 round 2 P1-3: limit 80 -> 50 (AutoRoadSpeedAdjust -1, offset 5) on the press frame: 55 stays
  import time
  from openpilot.selfdrive.carrot.bluetooth.model import CommandWriter
  helper, CS, sm = make_traverse_full_helper(monkeypatch, tmp_path)
  helper.update_v_cruise(CS, sm, True)
  assert helper.v_cruise_kph == 83
  sm['carrotMan'].nRoadLimitSpeed = 50
  if action is not None:
    now = time.monotonic()
    CommandWriter(tmp_path).speed('web', action, now, now)
  helper.web_speed_commands.last_check = 0.0
  helper.update_v_cruise(CS, sm, True)
  assert helper.v_cruise_kph == 55
  for _ in range(50):
    helper.update_v_cruise(CS, sm, True)
  assert helper.v_cruise_kph == 55


@pytest.mark.parametrize('action,expected', [(None, 88), ('speedDown5', 80), ('speedUp5', 85)])
def test_full_update_web_step_wins_on_the_frame_the_road_limit_changes(monkeypatch, tmp_path, action, expected):
  # Codex review 2026-12-16 P1-1: the road-limit-change branch of _auto_speed_up used to turn this frame's -5 into 105
  import time
  from openpilot.selfdrive.carrot.bluetooth.model import CommandWriter
  helper, CS, sm = make_traverse_full_helper(monkeypatch, tmp_path)
  for _ in range(5):
    helper.update_v_cruise(CS, sm, True)
  assert helper.v_cruise_kph == 83
  sm['carrotMan'].nRoadLimitSpeed = 100
  if action is not None:
    now = time.monotonic()
    CommandWriter(tmp_path).speed('web', action, now, now)
  helper.web_speed_commands.last_check = 0.0
  helper.update_v_cruise(CS, sm, True)
  assert (helper.v_cruise_kph, helper.v_cruise_cluster_kph) == (expected, expected)
  for _ in range(2):
    helper.update_v_cruise(CS, sm, True)
  if action == 'speedDown5':
    assert helper.v_cruise_kph == 80 and helper._pause_auto_speed_up   # the lead speed-up stays paused afterwards


def test_full_update_web_step_ignored_while_carcontrol_is_stale(monkeypatch, tmp_path):
  import time
  from openpilot.selfdrive.carrot.bluetooth.model import CommandWriter
  helper, CS, sm = make_traverse_full_helper(monkeypatch, tmp_path)
  helper.update_v_cruise(CS, sm, True)
  sm.alive['carControl'] = False      # the last carControl (enabled) is still in the SubMaster
  now = time.monotonic()
  CommandWriter(tmp_path).speed('web', 'speedUp5', now, now)
  helper.web_speed_commands.last_check = 0.0
  helper.update_v_cruise(CS, sm, True)
  assert helper.v_cruise_kph == 83
  sm.alive['carControl'] = True
  helper.web_speed_commands.last_check = 0.0
  helper.update_v_cruise(CS, sm, True)
  assert helper.v_cruise_kph == 83    # dropped then, not kept for later


def test_full_update_survives_a_nan_set_speed_with_web_presses(monkeypatch, tmp_path):
  # Codex review P1-3: a NaN set speed (a NaN model speed with ApplyModelSpeed < 0) must not make a press raise in card
  import time
  from openpilot.selfdrive.carrot.bluetooth.model import CommandWriter
  helper, CS, sm = make_traverse_full_helper(monkeypatch, tmp_path)
  helper.update_v_cruise(CS, sm, True)
  helper.v_cruise_kph = float('nan')
  for action in ('speedUp5', 'speedDown5'):
    now = time.monotonic()
    CommandWriter(tmp_path).speed('web', action, now, now)
    helper.web_speed_commands.last_check = 0.0
    helper.update_v_cruise(CS, sm, True)


def test_a_reader_built_without_the_web_journal_changes_nothing():
  helper, CS, CC = make_remote_helper(None, enabled=True)
  assert not hasattr(helper, 'web_speed_commands')   # helpers built field by field (older tests, a card mid-update)
  assert helper._update_cruise_buttons(CS, CC, 80) == 80


@pytest.mark.parametrize('e2e', [False, True])
def test_e2e_leaves_the_set_speed_to_the_driver(e2e):
  # E2E longitudinal control in Experimental mode (2026-12-21): the set speed never follows the model speed or the road limit
  helper, CS, CC = make_pedal_speed_helper(0, 70, True)
  helper.e2e_long = e2e
  helper._pause_auto_speed_up = False
  helper.applyModelSpeed, helper.model_v_kph = -1.0, 40.0             # lower the set speed to the model's speed
  assert helper._update_cruise_state(CS, CC, 90) == (90 if e2e else 40)
  helper.applyModelSpeed = 0
  helper.autoRoadSpeedAdjust, helper.nRoadLimitSpeed, helper.nRoadLimitSpeed_last = 1.0, 60, 80   # the road limit drops
  assert helper._update_cruise_state(CS, CC, 90) == (90 if e2e else 60)
  assert helper.nRoadLimitSpeed_last == 60   # seen either way: turning E2E off later is no road limit change


def test_e2e_follows_the_planner_and_auto_engages_only_for_a_speed_camera():
  # Codex review 2026-12-21: E2E is read from the plan (no toggle read of its own), and a bump the planner ignores
  # must not auto-engage the cruise
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.e2e_long = True
  cands = [SimpleNamespace(source='bump', speedKph=35., targetKph=35., distanceM=10.)]
  nav = SimpleNamespace(nRoadLimitSpeed=80, externalNavigationActive=True, roadLimitSpeedValid=True, desiredSpeed=35,
                        desiredSource='bump', decelerationCandidates=cands, carrotCmdIndex=0, carrotCmd='', carrotArg='')
  sm = {'carrotMan': nav}
  import openpilot.selfdrive.car.cruise as cruise_module
  get = cruise_module.get_carrot_man
  cruise_module.get_carrot_man = lambda sm: sm['carrotMan']
  try:
    helper._update_carrot_man(sm)
    assert helper.desiredSpeed == 250.
    cands.append(SimpleNamespace(source='cam', speedKph=60.7, targetKph=60., distanceM=200.))
    helper._update_carrot_man(sm)
    assert helper.desiredSpeed == 60.
    helper.e2e_long = False
    helper._update_carrot_man(sm)
    assert helper.desiredSpeed == 35
  finally:
    cruise_module.get_carrot_man = get


def test_e2e_carrot_speed_up_command_leaves_the_set_speed():
  helper, CS, CC = make_pedal_speed_helper(0, 70, True)
  helper.e2e_long = True
  helper.applyModelSpeed, helper.model_v_kph = -1.0, 40.0
  assert helper._auto_speed_up(90) == 90


@pytest.mark.parametrize('plan_alive,plan_e2e,toggle,experimental,expected', [
  (True, True, False, False, True),     # the planner applies it
  (True, False, True, True, True),      # the driver turned experimental mode on; the 20 Hz plan has not caught up
  (False, False, True, True, True),     # no plan at all
  (True, False, True, False, False),
  (True, False, False, True, False)])
def test_e2e_is_the_plans_or_the_drivers_mode_with_the_toggle(plan_alive, plan_e2e, toggle, experimental, expected):
  # Codex review 2026-12-21: one ACC frame on a stale plan set the speed 90 -> 40 for good
  import ast
  import inspect
  import openpilot.selfdrive.car.cruise as cruise_module
  src = inspect.getsource(cruise_module.VCruiseCarrot)
  tree = ast.parse(src)
  stmts = [n for n in ast.walk(tree) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) in ('plan_e2e', 'self.e2e_long')
           and ('plan_e2e' in ast.unparse(n.value) or 'longitudinalPlan' in ast.unparse(n.value))]
  assert len(stmts) == 2
  helper = SimpleNamespace(e2e_long_enabled=toggle)
  data = {'longitudinalPlan': SimpleNamespace(e2eLong=plan_e2e), 'selfdriveState': SimpleNamespace(experimentalMode=experimental)}

  class SM(dict):
    alive = {'longitudinalPlan': plan_alive}
  ns = {'self': helper, 'sm': SM(data)}
  exec(compile(ast.Module(body=stmts, type_ignores=[]), 'cruise', 'exec'), ns)
  assert helper.e2e_long is expected


def make_paddle_stop_helper(v_ego, x_state=2, d_rel=0., v_rel=0., resume=0, paddle_mode=2):
  helper, CS, CC = make_cruise_helper(30, 0, False, True)
  helper._upstream_long = True  # Hyundai, Kia and Genesis (controls/lib/upstream_long.py)
  helper._paddle_mode = paddle_mode
  del helper._update_cruise_state  # the real one, not the button-test stub
  helper._paddle_decel_active = resume == 0
  helper._paddle_resume_kph, helper._paddle_resume_cnt = resume, 0
  helper._brake_pressed_count = helper._gas_pressed_count = -2
  helper._gas_tok, helper._gas_tok_timer, helper.disengage_on_accelerator = False, 100, False
  helper.xState, helper.d_rel, helper.v_rel = x_state, d_rel, v_rel
  helper.v_ego_kph_set = round(v_ego * 3.6)
  helper._auto_speed_up = lambda v_cruise_kph: v_cruise_kph
  CS.vEgo = v_ego
  return helper, CS, CC


@pytest.mark.parametrize("v_ego, x_state, d_rel, v_rel, active, speed, resume", [
  (0.3, 5, 0., 0., False, 30, 0),       # stopped at the light: keep the set speed (11-02 19:22 went to 5 km/h)
  (0.3, 2, 8., -0.3, False, 30, 0),     # stopped behind a stopped lead
  (0.3, 2, 0., 0., True, 30, 0),        # nothing to hand off to: stay stopped by the paddle
  (8.0, 3, 0., 0., False, 29, 30),      # slowing for the light: hold current speed, restore once stopped
  (8.0, 2, 30., 0., True, 30, 0),       # a moving lead does not cancel the stop request
])
def test_paddle_stop_hands_off_and_keeps_set_speed(v_ego, x_state, d_rel, v_rel, active, speed, resume):
  helper, CS, CC = make_paddle_stop_helper(v_ego, x_state, d_rel, v_rel)
  assert helper._update_cruise_state(CS, CC, 30) == speed
  assert (helper._paddle_decel_active, helper._paddle_resume_kph) == (active, resume)


@pytest.mark.parametrize("x_state, d_rel, v_rel", [(3, 0., 0.), (2, 30., 0.)])
def test_paddle_stop_hand_off_unchanged_outside_paddle_mode_2(x_state, d_rel, v_rel):
  # A remote / SET- paddle stop with PaddleMode 0: carrot-wip hand-off (current speed, any lead cancels)
  helper, CS, CC = make_paddle_stop_helper(8.0, x_state, d_rel, v_rel, paddle_mode=0)
  assert helper._update_cruise_state(CS, CC, 30) == 29
  assert (helper._paddle_decel_active, helper._paddle_resume_kph) == (False, 0)


def test_paddle_stop_restores_set_speed_once_stopped():
  helper, CS, CC = make_paddle_stop_helper(0.0, x_state=5, resume=30)
  assert helper._update_cruise_state(CS, CC, 5) == 30
  assert helper._paddle_resume_kph == 0


def test_paddle_stop_restores_set_speed_when_the_light_turns_green_before_stopping():
  helper, CS, CC = make_paddle_stop_helper(8.0, x_state=3, resume=60)
  assert helper._update_cruise_state(CS, CC, 29) == 29  # still asked to stop: hold
  helper.xState = 2
  speeds = [helper._update_cruise_state(CS, CC, 29) for _ in range(101)]
  assert speeds[:100] == [29] * 100 and speeds[100] == 60 and helper._paddle_resume_kph == 0


@pytest.mark.parametrize("frame, cancel_latched, requested", [(50, False, True), (51, False, False), (50, True, False)])
def test_stock_cruise_adopt_engages_at_the_stock_set_speed(frame, cancel_latched, requested):
  helper, CS, CC = make_cruise_helper(70, 0, carrot_cruise_active=False, cruise_enabled=False)
  helper.autoCruiseControl = 0  # restart hand-over does not depend on automatic engage settings
  helper._cruise_cancel_state = cancel_latched  # a cancel given since the restart blocks the hand-over
  helper.frame, helper.stock_adopt_kph = frame, 87.
  assert helper._adopt_stock_cruise(CC, 70) == 87.
  assert helper._activate_cruise == (1 if requested else 0)


def test_stock_cruise_adopt_respects_interlocks_and_stops_once_engaged():
  helper, CS, CC = make_cruise_helper(70, 0, carrot_cruise_active=False, cruise_enabled=False)
  helper.frame, helper.stock_adopt_kph = 50, 87.
  helper._steering_interlock_active = True
  helper._adopt_stock_cruise(CC, 70)
  assert helper._activate_cruise == 0
  CC = car.CarControl(enabled=True)
  helper._steering_interlock_active = False
  assert helper._adopt_stock_cruise(CC, 70) == 70 and helper._activate_cruise == 0


@pytest.mark.parametrize("off", [None, 10, 60, 99, 100])  # 10: before the camera's first SCC frame, 100: a request's frame
@pytest.mark.parametrize("cause", ["nothing", "desired speed", "lead", "gas released"])
@pytest.mark.parametrize("auto_cruise", [0, 1])
def test_carrot_cruise_off_ends_the_stock_cruise_adopt(monkeypatch, off, cause, auto_cruise):
  """The real update_v_cruise and the real carstate wait, linked as card links them: OFF outranks every engagement."""
  from opendbc.car.hyundai.carstate import CarState
  from opendbc.car.hyundai.values import HyundaiFlags
  from openpilot.selfdrive.car import cruise
  from openpilot.selfdrive.car.tests.test_toyota_pcm_mode0 import MemoryParams, MemoryReader, SubMaster

  monkeypatch.setattr(cruise, 'Params', MemoryParams)
  monkeypatch.setattr(cruise, 'CommandReader', MemoryReader)
  helper = VCruiseCarrot(car.CarParams(brand='hyundai', carFingerprint='HYUNDAI_IONIQ_5', pcmCruise=False,
                                      flags=int(HyundaiFlags.CANFD | HyundaiFlags.CAMERA_SCC), openpilotLongitudinalControl=True))
  helper.params.values['AutoCruiseControl'] = auto_cruise
  helper.autoCruiseControl = auto_cruise
  helper.cruise_state_available_last = True
  helper._gas_pressed_count = helper._brake_pressed_count = -200
  helper._update_carrot_man = lambda *args: None
  CS = car.CarState(canValid=True, gearShifter='drive', vEgo=20., vEgoCluster=20., cruiseState={'available': True})
  sm = SubMaster(CS)
  sm['carControl'].enabled = False
  state = CarState.__new__(CarState)
  state.stock_adopt_pending, state.stock_adopt_frames, state.MainMode_ACC, state.ACCMode = True, 0, True, 1

  requests = []
  for frame in range(1, 160):
    state._update_stock_adopt(frame >= 52, 87 / 3.6, bool(CS.cruiseCancelState or CS.activateCruise < 0))
    if frame == off:
      helper.carrot_cmd, helper.carrot_arg = "CRUISE", "OFF"
      helper.carrot_cmd_index += 1
    if frame >= (off or 60):
      helper.desiredSpeed = 50 if cause == "desired speed" else 250
      CS.gasPressed = cause == "gas released" and frame < (off or 60) + 5
      if cause == "lead":
        helper.cruiseOnDist = 50.
        sm.alive['radarState'] = sm.valid['radarState'] = True
        sm['radarState'] = SimpleNamespace(leadOne=SimpleNamespace(status=True, dRel=45., vRel=0., vLeadK=20., vLead=20.,
                                                                  aLeadK=0., yRel=0., dPath=0., radar=True, modelProb=1.))
    helper.stock_adopt_pending, helper.stock_adopt_kph = state.stock_adopt_pending, state.stock_adopt_kph
    helper.update_v_cruise(CS, sm, True)
    CS.activateCruise, CS.cruiseCancelState = helper._activate_cruise, helper._cruise_cancel_state
    requests.append(helper._activate_cruise)
  if off is None:
    assert max(requests) == 1  # the hand-over itself works
  else:
    assert max(requests[off - 1:]) <= 0 and not state.stock_adopt_pending


def make_auto_speed_helper(limit, upstream_long=True):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._upstream_long = upstream_long
  helper._add_log = lambda log: None
  helper._pause_auto_speed_up = False
  helper.autoSpeedUptoRoadSpeedLimit, helper.autoRoadSpeedAdjust = 0., 0.
  helper.autoRoadSpeedLimitOffset, helper.autoNaviSpeedSafetyFactor = -1, 1.
  helper.v_lead_kph, helper.d_rel = 0, 0
  helper.nRoadLimitSpeed_last = helper.nRoadLimitSpeed = limit
  return helper


@pytest.mark.parametrize("active, external, live", [
  (0, False, False), (1, False, True), (2, False, True),  # navigation app (1, 2 with SDI) / KISA (2)
  (3, False, False), (4, False, False), (5, False, False), (6, False, False),  # stock-navi events keep an old value
  (5, True, True),  # an external route owns the limit even while a bump event is shown
])
def test_only_navigation_or_kisa_make_carrot_road_limit_live(monkeypatch, active, external, live):
  import openpilot.selfdrive.car.cruise as cruise
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  monkeypatch.setattr(cruise, "get_carrot_man", lambda sm: SimpleNamespace(
    nRoadLimitSpeed=30, activeCarrot=active, externalNavigationActive=external, roadLimitSpeedValid=external, desiredSpeed=250,
    carrotCmdIndex=0, carrotCmd="", carrotArg=""))
  helper._update_carrot_man(None)
  assert helper._road_limit_live is live


@pytest.mark.parametrize("road, live, car_limit, model_speed, expected", [
  (30, False, 0, 1.1, 20),   # 505 seg 2: a stale boot 30 no longer raises the cruise (was 33)
  (60, False, 0, 1.1, 20),   # 505 seg 25: a stale 60 on a 30 road no longer raises to 66
  (60, False, 30, 1.1, 33),  # stock limit fell before carrotMan refreshed
  (30, False, 60, 1.1, 33),  # no premature increase while waiting for confirmation
  (40, True, 0, 1.1, 44),    # live navigation / KISA limit: unchanged
  (40, False, 40, 1.1, 44),  # the car reports a limit this cycle: unchanged
  (60, False, 0, -1.1, 66),  # model-lowers mode keeps carrot_serv's value as before
])
def test_model_speed_up_raises_only_to_a_live_limit(road, live, car_limit, model_speed, expected):
  helper = make_auto_speed_helper(road)
  helper.applyModelSpeed, helper.model_v_kph = model_speed, 100.
  helper._road_limit_live = live
  helper._speed_up_limit = helper._live_road_limit(car.CarState(speedLimit=car_limit))
  assert helper._auto_speed_up(20) == pytest.approx(expected)


@pytest.mark.parametrize("road", [30, 60])
def test_other_brands_keep_raising_to_the_last_road_limit(road):
  helper = make_auto_speed_helper(road, upstream_long=False)
  helper.applyModelSpeed, helper.model_v_kph = 1.1, 100.
  helper._road_limit_live = False
  helper._speed_up_limit = helper._live_road_limit(car.CarState())
  assert helper._auto_speed_up(20) == pytest.approx(road * 1.1)


def test_other_brands_keep_the_paddle_stop_hand_off():
  helper, CS, CC = make_paddle_stop_helper(0.3, x_state=3)
  helper._upstream_long = False
  assert helper._update_cruise_state(CS, CC, 30) == helper.v_ego_kph_set and helper._paddle_resume_kph == 0
