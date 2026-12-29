"""card keeps the car's control frames flowing while manager swaps controlsd and joystickd for the RC 2 switch.

2026-11-29 (route 0000027a): the RC 2 switch was turned on in park, manager stopped controlsd, card stopped sending
when carControl went missing, and the Traverse ECM faulted cruise ("크루즈 오류") 0.54 s later, with LKAS following.
"""
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car.controls_swap_bridge import MAX_GAP_S, ControlsSwapBridge, inactive_control

VisualAlert = car.CarControl.HUDControl.VisualAlert


def cc_msg(enabled=False, lat=False, long=False, cancel=False, set_speed=27.0):
  cc = car.CarControl.new_message()
  cc.enabled, cc.latActive, cc.longActive = enabled, lat, long
  cc.actuators.accel = -1.0 if long else 0.0
  cc.actuators.torque = 0.5 if lat else 0.0
  cc.cruiseControl.cancel = cancel
  cc.hudControl.setSpeed = set_speed
  cc.hudControl.leadDistanceBars = 3
  cc.hudControl.visualAlert = VisualAlert.steerRequired
  return cc.as_reader()


# ---- the decision on its own

def test_bridges_while_manager_flags_a_swap_until_the_new_process_answers():
  b = ControlsSwapBridge()
  last = cc_msg()
  assert not b.update(0.0, True, True, last)    # flagged, old process still publishing
  assert b.update(0.2, False, True, last)       # stopped: gap
  assert b.update(6.0, False, True, last)
  assert not b.update(6.5, True, True, last)    # new process answers
  assert not b.update(7.0, True, False, last)   # manager clears the flag


def test_a_controls_process_that_stops_without_a_flagged_swap_is_left_as_before():
  # also while manager is still waiting out the settle time: the switch alone does not flag anything
  b = ControlsSwapBridge()
  assert not any(b.update(t, False, False, cc_msg()) for t in (0.1, 1.0, 5.0))


@pytest.mark.parametrize('last', [cc_msg(enabled=True, lat=True, long=True), cc_msg(lat=True), cc_msg(long=True)])
def test_never_stands_in_after_card_applied_actuation(last):
  b = ControlsSwapBridge()
  assert not b.update(0.1, False, True, last)


def test_bounded_gap():
  b = ControlsSwapBridge()
  last = cc_msg()
  assert b.update(1.0, False, True, last)
  assert b.update(1.0 + MAX_GAP_S, False, True, last)
  assert not b.update(1.1 + MAX_GAP_S, False, True, last)


@pytest.mark.parametrize('builder', [False, True])
def test_inactive_control_acts_on_nothing_and_keeps_the_display(builder):
  last = cc_msg(enabled=True, lat=True, long=True, cancel=True)
  if builder:
    last = last.as_builder()
  cc = inactive_control(last, -3.5)
  assert not (cc.enabled or cc.latActive or cc.longActive)
  assert not (cc.cruiseControl.cancel or cc.cruiseControl.resume or cc.cruiseControl.override)
  assert cc.actuators.accel == 0 and cc.actuators.torque == 0 and cc.actuators.curvature == 0
  assert cc.actuators.steeringAngleDeg == -3.5
  assert cc.actuators.longControlState == car.CarControl.Actuators.LongControlState.off
  assert cc.hudControl.visualAlert == VisualAlert.none
  assert cc.hudControl.setSpeed == 27.0 and cc.hudControl.leadDistanceBars == 3


# ---- through card's real controls_update

class FakeSM:
  def __init__(self):
    self.alive = {'carControl': True, 'controlsState': True, 'modelV2': False, 'radarState': False}
    self.valid = dict.fromkeys(self.alive, True)
    self.data = {'carControl': cc_msg(), 'controlsState': self.controls(False)}

  @staticmethod
  def controls(joystick):
    cs = log.ControlsState.new_message()
    cs.lateralControlState.init('debugState' if joystick else 'torqueState')
    return cs.as_reader()

  def __getitem__(self, s):
    return self.data[s]

  def all_alive(self, services):
    return all(self.alive[s] for s in services)

  def all_checks(self, services):
    return self.all_alive(services)


def make_car():
  c = card.Car.__new__(card.Car)
  c.sm = FakeSM()
  c.flags = {}
  c.params = SimpleNamespace(get_bool=lambda k: c.flags.get(k, False), put_bool_nonblocking=lambda k, v: None)
  c.applied = []
  c.sent = []

  def apply(cc, now_nanos, model_v2, radar_state):
    c.applied.append(cc)
    return car.CarControl.Actuators.new_message(), []
  c.CI = SimpleNamespace(apply=apply, CC=SimpleNamespace(joystick_mode=False), init=lambda *a: None)
  c.pm = SimpleNamespace(send=lambda name, msg: c.sent.append(name))
  c.initialized_prev = True
  c.lateral_startup = SimpleNamespace(update=lambda *a: True)  # latched long ago
  c.controls_swap_bridge = ControlsSwapBridge()
  c.CC_prev = car.CarControl.new_message()
  c.card_diag_recv_ns = 0
  c.report_stages = lambda report: None
  for k in ('frames', 'loop_max_us', 'process_max_us', 'slow_loop', 'slow_process', 'can_timeouts'):
    setattr(c, f'card_diag_{k}', 0)
  c.card_diag_stage_names = ('decode', 'ci_update', 'sm_update', 'vision', 'state_tail',
                             'state_total', 'publish', 'apply', 'sendcan', 'total')
  c.card_diag_stage_current = dict.fromkeys(c.card_diag_stage_names, 0)
  c.card_diag_stage_sum_us = dict.fromkeys(c.card_diag_stage_names, 0)
  c.card_diag_stage_max_us = dict.fromkeys(c.card_diag_stage_names, 0)
  return c


def cs_msg():
  cs = car.CarState.new_message()
  cs.canValid = True
  cs.steeringAngleDeg = 2.0
  return cs.as_reader()


def drive(c, monkeypatch, seconds, t0):
  """100 Hz card frames; returns how many sent CAN."""
  now = {'t': t0}
  monkeypatch.setattr(card.time, 'monotonic', lambda: now['t'])
  before = c.sent.count('sendcan')
  for i in range(int(seconds * 100)):
    now['t'] = t0 + i * 0.01
    c.controls_update(cs_msg(), c.sm['carControl'])
  return c.sent.count('sendcan') - before


def test_card_keeps_sending_inactive_frames_through_an_rc2_swap(monkeypatch):
  c = make_car()
  assert drive(c, monkeypatch, 1.0, 0.0) == 100
  c.flags['Rc2ControlsSwap'] = True             # manager prepares the swap
  assert drive(c, monkeypatch, 0.5, 1.0) == 50
  c.sm.alive['carControl'] = c.sm.alive['controlsState'] = False   # controlsd stopped; joystickd importing
  assert drive(c, monkeypatch, 5.0, 1.5) == 500
  bridged = c.applied[-1]
  assert not (bridged.enabled or bridged.latActive or bridged.longActive or bridged.cruiseControl.cancel)
  assert bridged.actuators.steeringAngleDeg == 2.0
  # joystickd answers
  c.sm.alive['carControl'] = c.sm.alive['controlsState'] = True
  c.sm.data['controlsState'] = FakeSM.controls(True)
  c.sm.data['carControl'] = cc_msg(set_speed=11.0)
  c.flags['Rc2ControlsSwap'] = False
  assert drive(c, monkeypatch, 1.0, 6.5) == 100
  assert c.applied[-1].hudControl.setSpeed == 11.0 and c.CI.CC.joystick_mode


def test_steering_asked_again_after_manager_checked_is_not_applied_and_the_gap_is_bridged(monkeypatch):
  # Codex review: AlwaysLateral steering can come back between manager's last check and the stop
  c = make_car()
  drive(c, monkeypatch, 1.0, 0.0)
  c.flags['Rc2ControlsSwap'] = True
  c.sm.data['carControl'] = cc_msg(enabled=True, lat=True, long=True, cancel=True)  # re-engaged meanwhile
  drive(c, monkeypatch, 0.1, 1.0)
  # exactly what the gap bridge sends: enabled off too, since GM sets its ACC active bit from CC.enabled
  expected = inactive_control(c.sm['carControl'], 2.0).to_dict()
  assert all(cc.to_dict() == expected for cc in c.applied[-10:])
  c.sm.alive['carControl'] = c.sm.alive['controlsState'] = False
  assert drive(c, monkeypatch, 3.0, 1.1) == 300


def test_card_goes_quiet_as_before_when_controlsd_dies_without_a_flagged_swap(monkeypatch):
  c = make_car()
  drive(c, monkeypatch, 1.0, 0.0)
  c.sm.alive['carControl'] = c.sm.alive['controlsState'] = False
  assert drive(c, monkeypatch, 2.0, 1.0) == 0


def test_card_goes_quiet_as_before_when_it_was_steering_before_the_flag(monkeypatch):
  c = make_car()
  c.sm.data['carControl'] = cc_msg(lat=True)  # applied steering, then the process died
  drive(c, monkeypatch, 1.0, 0.0)
  c.sm.alive['carControl'] = c.sm.alive['controlsState'] = False
  c.flags['Rc2ControlsSwap'] = True
  assert drive(c, monkeypatch, 2.0, 1.0) == 0
