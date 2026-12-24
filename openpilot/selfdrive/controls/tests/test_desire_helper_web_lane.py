from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.carrot.bluetooth.model import WEB_RUNTIME
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.constants import TurnDirection
from openpilot.selfdrive.controls.lib.desire_lib.web_lane import (WEB_ACK_WAIT_S, WEB_LAMP_GRACE_S, WEB_LANE_REQUEST_S,
                                                                 WebLaneRequest)

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
_SIDE = {LCD.left: "left", LCD.right: "right"}


class TestDesireHelperWebLaneButton:
  """Carrot web lane-change buttons (ObdTurnButtons): one press is one lane-change request, like a one-touch lever press,
  that reaches the lane-change logic only once the dongle confirms it flashes that side."""

  def setup_method(self):
    self.pending = {"bt": None, "web": None}
    self.allowed = {"bt": [], "web": []}

    def reader(channel, root=None):
      key = "web" if root == WEB_RUNTIME else "bt"
      mock = MagicMock()

      def read(allowed=True, now=None):
        self.allowed[key].append(allowed)
        action, self.pending[key] = self.pending[key], None   # read once, like CommandReader
        return action if allowed else None
      mock.read.side_effect = read
      return mock

    with patch('openpilot.selfdrive.controls.lib.desire_helper.Params'), \
         patch('openpilot.selfdrive.controls.lib.desire_helper.CommandReader', side_effect=reader):
      self.helper = DesireHelper()
    self.t = 1000.0
    self.dongle = "ok"        # ok: each held side is flashed and answered; refused: flashed, the BCM says no; gone
    self.status = None
    self.helper.web_lane = WebLaneRequest(clock=lambda: self.t, status=lambda now: self.status)
    self.helper._update_params_periodic = lambda: None
    self.helper.params_read = True
    self.override = None      # a status dict the dongle reports instead of the simulated one
    self.helper._process_sides = lambda car, model, radar, **kwargs: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper.laneChangeMinSpeed = 30 / 3.6  # the default, not what the mocked Params says
    self.helper.laneChangeDelay = 0.0
    for side in (self.helper.left, self.helper.right):
      side.lane_available = True
      side.edge_available = False
      side.dist_to_edge_far = 2.0
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.lane_line_info_mod = 0
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False
      side.lane_available_trigger = False
      side.lane_appeared = False
      side.lane_exist_count.counter = 10
    self.carrot_man = SimpleNamespace(atcType="", carrotCmdIndex=0, carrotCmd="", carrotArg="")

  def update(self, web=None, bt=None, lane_change_prob=0.5, v_kph=90.0, a_ego=0.0, lateral=True, left=False,
             right=False, torque=0.0, can_valid=True, dt=DT_MDL, stock=None, lines=(0, 0), hazard=False):
    self.t += dt
    self.pending["web"], self.pending["bt"] = web, bt
    car = SimpleNamespace(canValid=can_valid, canTimeout=False, leftBlinker=left, rightBlinker=right, hazardLights=hazard,
                          vEgo=v_kph / 3.6, aEgo=a_ego, trailerConnected=False, steeringTorque=torque,
                          steeringPressed=torque != 0.0, blinkerLever=0, leftBlinkerStalkCount=0,
                          rightBlinkerStalkCount=0, leftLaneLine=lines[0], rightLaneLine=lines[1])
    if stock is not None:
      car.stockLaneMarkings = SimpleNamespace(supported=True, left=stock[0], right=stock[1])
    self.helper.update(car, SimpleNamespace(), lateral, lane_change_prob, self.carrot_man, SimpleNamespace(),
                       stock_sample_fresh=stock is not None)
    self._dongle_step()
    return self.helper.lane_change_state

  def _dongle_step(self):
    """obd_control between two model frames: it flashes the held side (or the side of a change under way) and, when
    the BCM says yes, reports that turn-on as answered."""
    h = self.helper
    if self.override is not None:
      self.status = dict(self.override)
      return
    side = _SIDE.get(h.blinker_hold_direction) or (
      _SIDE.get(h.lane_change_direction) if h.lane_change_state == LCS.laneChangeStarting else None)
    if self.dongle == "gone":
      self.status = None
    elif side is None:
      self.status = {"turn": None, "turn_ack": None, "turn_ack_mono": 0.0}
    elif self.dongle == "refused":
      self.status = {"turn": side, "turn_ack": None, "turn_ack_mono": 0.0}
    else:
      self.status = {"turn": side, "turn_ack": side, "turn_ack_mono": self.t}
    if self.status is not None:
      self.status.update(connected=True, error="")

  def block_left(self, blocked=True):
    side = self.helper.left
    side.bsd_hold_counter, side.lane_change_available = (40, False) if blocked else (0, True)

  def until(self, state, limit_s=3.0, **kw):
    for _ in range(int(limit_s / DT_MDL)):
      if self.update(**kw) == state:
        return True
    return False

  # --- the normal path ---

  def test_press_flashes_first_and_starts_only_once_the_dongle_confirms(self):
    assert self.update() == LCS.off
    assert self.update(web="laneLeft") == LCS.off            # asked: the lamp first, the lane-change logic not yet
    assert self.helper.blinker_hold_direction == LCD.left    # obd_control flashes the left lamps from the press on
    assert self.update() == LCS.preLaneChange                # the dongle's answered turn-on confirms it
    assert self.update() == LCS.laneChangeStarting
    assert self.helper.lane_change_direction == LCD.left
    assert not self.helper.web_lane.active                   # used up
    assert self.helper.blinker_hold_direction == LCD.none    # the change itself keeps the lamps flashing from here

  def test_the_change_ends_without_starting_another(self):
    self.update()
    self.update(web="laneRight")
    assert self.until(LCS.laneChangeStarting)
    assert self.helper.lane_change_direction == LCD.right
    assert self.until(LCS.laneChangeFinishing, lane_change_prob=0.0)
    assert self.until(LCS.off, lane_change_prob=0.0)
    for _ in range(10):
      assert self.update() == LCS.off

  def test_blocked_request_waits_with_the_lamp_then_gives_up_on_the_clock(self):
    self.update()
    self.block_left()
    self.update(web="laneLeft")
    taken = self.t
    while self.helper.web_lane.active:
      assert self.helper.lane_change_state in (LCS.off, LCS.preLaneChange)
      assert self.helper.blinker_hold_direction == LCD.left
      self.update()
    assert abs(self.t - taken - WEB_LANE_REQUEST_S) <= 2 * DT_MDL
    assert self.helper.lane_change_state == LCS.off and self.helper.blinker_hold_direction == LCD.none
    self.block_left(False)
    for _ in range(10):
      assert self.update() == LCS.off                       # nothing left over starts it once the side clears

  def test_slow_model_frames_do_not_stretch_the_wait(self):
    self.update()
    self.block_left()
    self.update(web="laneLeft")
    taken = self.t
    while self.helper.web_lane.active:
      self.update(dt=0.1)                                    # half the model rate: the wait is still ~4 s, not 8
    assert self.t - taken <= WEB_LANE_REQUEST_S + 0.1 + 1e-6

  def test_request_starts_when_the_side_clears_within_the_wait(self):
    self.update()
    self.block_left()
    self.update(web="laneLeft")
    self.update()
    for _ in range(int(2.0 / DT_MDL)):
      assert self.update() == LCS.preLaneChange
    self.block_left(False)
    assert self.update() == LCS.laneChangeStarting

  # --- no confirmed flash: no change ---

  def test_no_change_when_the_bcm_refuses_the_turn_on(self):
    self.dongle = "refused"
    self.update()
    self.update(web="laneLeft")
    taken = self.t
    while self.helper.web_lane.active:
      assert self.helper.lane_change_state == LCS.off
      self.update()
    assert self.t - taken <= WEB_ACK_WAIT_S + 2 * DT_MDL
    self.dongle = "ok"
    for _ in range(int(3.0 / DT_MDL)):
      assert self.update() == LCS.off

  def test_no_change_without_a_dongle(self):
    self.dongle = "gone"
    self.update()
    self.update(web="laneRight")
    for _ in range(int(3.0 / DT_MDL)):
      assert self.update() == LCS.off
    assert not self.helper.web_lane.active

  def test_an_answer_from_before_the_press_does_not_confirm_it(self):
    self.update()
    self.override = {"turn": "left", "turn_ack": "left", "turn_ack_mono": self.t, "connected": True, "error": ""}
    self.status = dict(self.override)   # an earlier flash's answer
    self.update(web="laneLeft")
    for _ in range(int(3.0 / DT_MDL)):
      assert self.update() == LCS.off
    assert not self.helper.web_lane.active

  def test_waiting_request_ends_when_the_lamp_stops(self):
    self.update()
    self.block_left()
    self.update(web="laneLeft")
    assert self.until(LCS.preLaneChange)
    self.dongle = "gone"                                   # the hold setting turned off, the dongle lost, the hazards
    for _ in range(int((WEB_LAMP_GRACE_S + 0.2) / DT_MDL)):
      self.update()
    assert not self.helper.web_lane.active and self.helper.lane_change_state == LCS.off
    self.dongle = "ok"
    self.block_left(False)
    for _ in range(int(2.0 / DT_MDL)):
      assert self.update() == LCS.off

  def test_waiting_request_ends_when_can_goes_bad_or_lateral_stops(self):
    for kw in (dict(can_valid=False), dict(lateral=False), dict(v_kph=20.0)):
      self.setup_method()
      self.update()
      self.block_left()
      self.update(web="laneLeft")
      assert self.until(LCS.preLaneChange)
      self.update(**kw)
      assert not self.helper.web_lane.active, kw
      self.block_left(False)
      for _ in range(int(2.0 / DT_MDL)):
        assert self.update() == LCS.off, kw

  # --- the driver and other requests come first ---

  def test_driver_lever_the_other_way_cancels_it_and_starts_afresh(self):
    self.helper.laneChangeDelay = 1.0
    self.update()
    self.block_left()
    self.update(web="laneLeft")
    for _ in range(int(2.0 / DT_MDL)):                     # waited past the 1 s delay
      self.update()
    assert self.helper.lane_change_state == LCS.preLaneChange
    self.block_left(False)                                 # left opens just as the driver signals right
    self.update(right=True)
    assert not self.helper.web_lane.active
    assert self.helper.lane_change_state == LCS.preLaneChange   # entered afresh for the lever ...
    assert self.helper.lane_change_delay > 0.9             # ... so it waits its own delay
    self.update(right=True)
    assert self.helper.lane_change_direction == LCD.right
    for _ in range(int(0.5 / DT_MDL)):
      assert self.update(right=True) == LCS.preLaneChange
    for _ in range(int(2.0 / DT_MDL)):                     # lever released: nothing goes left
      self.update()
      assert self.helper.desire != log.Desire.laneChangeLeft
    assert self.helper.blinker_hold_direction == LCD.none

  def test_counter_steer_cancels_a_started_web_change(self):
    self.update()
    self.update(web="laneLeft")
    assert self.until(LCS.laneChangeStarting)
    assert self.update(torque=-2.0) == LCS.off             # steering right against a left change
    for _ in range(int(2.0 / DT_MDL)):
      assert self.update() == LCS.off

  def test_counter_steer_while_waiting_ends_the_request(self):
    self.update()
    self.block_left()
    self.update(web="laneLeft")
    assert self.until(LCS.preLaneChange)
    self.update(torque=-2.0)
    self.update()
    assert not self.helper.web_lane.active
    self.block_left(False)
    self.carrot_man.atcType = "turn right"                  # a later navigation turn does not bring the left one back
    for _ in range(int(2.0 / DT_MDL)):
      self.update()
      assert self.helper.desire != log.Desire.laneChangeLeft

  def test_bluetooth_in_the_same_frame_wins_and_the_press_is_refused(self):
    self.update()
    self.block_left()
    self.update(web="laneLeft", bt="laneRight")
    assert self.allowed["web"][-1] is False and not self.helper.web_lane.active
    assert self.helper.lane_change_direction != LCD.left

  def test_navigation_request_ends_a_waiting_press(self):
    self.update()
    self.block_left()
    self.update(web="laneLeft")
    assert self.until(LCS.preLaneChange)
    self.carrot_man.atcType = "turn right"
    self.update()
    assert not self.helper.web_lane.active
    self.block_left(False)
    for _ in range(int(2.0 / DT_MDL)):
      self.update()
      assert self.helper.desire != log.Desire.laneChangeLeft

  def test_carrot_lane_change_command_is_not_held_back_by_a_press(self):
    self.update()
    self.block_left()
    self.update(web="laneLeft")
    assert self.until(LCS.preLaneChange)
    self.carrot_man.carrotCmdIndex, self.carrot_man.carrotCmd, self.carrot_man.carrotArg = 10, "LANECHANGE", "RIGHT"
    self.update()
    assert self.helper.carrot_cmd_index_last == 10          # read now, not after the press's wait
    assert not self.helper.web_lane.active

  def test_press_is_not_taken_below_lane_change_speed_or_without_lateral_or_with_lane_change_off(self):
    self.update(v_kph=20.0)
    assert self.update(web="laneLeft", v_kph=20.0) == LCS.off
    assert self.update(v_kph=90.0) == LCS.off               # a press dropped then is not picked up later
    assert self.update(web="laneLeft", lateral=False) == LCS.off
    self.helper.laneChangeNeedTorque = -1                   # lane changes switched off for the lever: off for it too
    self.update(web="laneLeft")
    assert not self.helper.web_lane.active
    for _ in range(int(1.0 / DT_MDL)):
      assert self.update() == LCS.off

  def test_press_during_a_change_is_not_taken(self):
    self.update()
    self.update(web="laneLeft")
    assert self.until(LCS.laneChangeStarting)
    assert self.update(web="laneRight") == LCS.laneChangeStarting
    assert self.allowed["web"][-1] is False and not self.helper.web_lane.active

  # --- lines ---

  def test_never_over_a_line_not_known_to_be_dashed(self):
    for stock, lines, starts in (((1, 0), (0, 0), False), ((-1, 0), (0, 0), False), ((0, 1), (0, 0), True),
                                 (None, (1, 0), False), (None, (5, 0), True), (None, (10, 0), True),
                                 (None, (0, 0), True)):   # no line type reported (a GM but the Traverse): any line
      self.setup_method()
      self.update(stock=stock, lines=lines)
      self.update(web="laneLeft", stock=stock, lines=lines)
      started = self.until(LCS.laneChangeStarting, limit_s=WEB_LANE_REQUEST_S + 0.5, stock=stock, lines=lines)
      assert started == starts, (stock, lines)

  def test_web_request_never_becomes_an_intersection_turn(self):
    side = self.helper.left
    side.lane_available, side.dist_to_edge_far = False, 6.0     # what classify_maneuver_type reads as a turn
    side.lane_exist_count.counter = 0
    self.update(v_kph=35.0, a_ego=-1.5)
    self.update(web="laneLeft", v_kph=35.0, a_ego=-1.5)
    self.update(v_kph=35.0, a_ego=-1.5)
    assert self.helper.maneuver_type == "lane_change"
    assert self.helper.turn_direction == TurnDirection.none
    assert self.helper.desire not in (log.Desire.turnLeft, log.Desire.turnRight)

  def test_bluetooth_remote_keeps_its_short_pulse(self):
    self.update()
    self.block_left()
    assert self.update(bt="laneLeft") == LCS.preLaneChange
    for _ in range(int(0.4 / DT_MDL)):
      self.update()
    assert self.helper.lane_change_state == LCS.off            # a remote's 0.2 s request, as before
    assert not self.helper.web_lane.active

  # --- what the dongle reports after the confirmation ---

  def wait_confirmed_left(self):
    self.update()
    self.block_left()
    self.update(web="laneLeft")
    assert self.until(LCS.preLaneChange)
    assert self.helper.web_lane.confirmed

  def test_hazards_flashing_end_it_at_once(self):
    self.wait_confirmed_left()
    self.override = {"turn": "hazard", "turn_ack": "hazard", "turn_ack_mono": self.t, "connected": True, "error": ""}
    self.update()
    self.block_left(False)                                  # the side clears in the very next frame
    self.update()
    assert not self.helper.web_lane.active and self.helper.lane_change_state == LCS.off
    for _ in range(int(2.0 / DT_MDL)):
      assert self.update() == LCS.off

  def test_the_cars_own_hazards_refuse_and_end_it(self):
    self.update(hazard=True)
    self.update(web="laneLeft", hazard=True)
    assert self.allowed["web"][-1] is False and not self.helper.web_lane.active
    self.wait_confirmed_left()
    self.update(hazard=True)
    assert not self.helper.web_lane.active
    self.block_left(False)
    for _ in range(int(2.0 / DT_MDL)):
      assert self.update() == LCS.off

  def test_link_lost_or_an_error_or_a_refused_turn_on_end_it_at_once(self):
    for status in ({"connected": False, "error": "lost", "turn": "left", "turn_ack": "left"},
                   {"connected": True, "error": "refused", "turn": "left", "turn_ack": None},
                   {"connected": True, "error": "", "turn": "left", "turn_ack": None},   # the BCM said no to a later ON
                   {"connected": True, "error": "", "turn": "right", "turn_ack": "right"}):
      self.setup_method()
      self.wait_confirmed_left()
      self.override = {**status, "turn_ack_mono": self.t}
      self.update()
      self.block_left(False)
      self.update()
      assert not self.helper.web_lane.active, status
      for _ in range(int(2.0 / DT_MDL)):
        assert self.update() == LCS.off, status

  def test_no_start_while_the_lamp_is_not_seen(self):
    self.wait_confirmed_left()
    self.override = {"turn": None, "turn_ack": None, "turn_ack_mono": 0.0, "connected": True, "error": ""}
    self.update()
    self.block_left(False)                                  # clear, but the lamp is not seen flashing: wait, never start
    for _ in range(int(WEB_LAMP_GRACE_S / DT_MDL) - 2):
      assert self.update() == LCS.preLaneChange
    self.override = None                                    # back within the grace: it may go now
    assert self.until(LCS.laneChangeStarting, limit_s=0.3)

  def test_no_start_during_the_grace_then_it_ends(self):
    self.wait_confirmed_left()
    self.override = {"turn": None, "turn_ack": None, "turn_ack_mono": 0.0, "connected": True, "error": ""}
    self.status = dict(self.override)                       # seen from the very next frame
    self.block_left(False)
    for _ in range(int((WEB_LAMP_GRACE_S + 0.2) / DT_MDL)):
      assert self.update() in (LCS.preLaneChange, LCS.off)
    assert not self.helper.web_lane.active
    self.override = None
    for _ in range(int(2.0 / DT_MDL)):
      assert self.update() == LCS.off

  def test_an_answer_seen_only_after_the_wait_does_not_count(self):
    self.update()
    self.override = {"turn": "left", "turn_ack": None, "turn_ack_mono": 0.0, "connected": True, "error": ""}
    self.update(web="laneLeft")
    taken = self.t
    while self.t - taken < WEB_ACK_WAIT_S - DT_MDL / 2:
      self.update()
    self.override = {"turn": "left", "turn_ack": "left", "turn_ack_mono": taken + 1.45, "connected": True, "error": ""}
    for _ in range(int(2.0 / DT_MDL)):
      assert self.update() == LCS.off
    assert not self.helper.web_lane.active

  def test_counter_steer_before_the_answer_ends_it(self):
    self.update()
    self.override = {"turn": "left", "turn_ack": None, "turn_ack_mono": 0.0, "connected": True, "error": ""}
    self.update(web="laneLeft")
    self.update(torque=-2.0)                                # the driver pushes right before the dongle answered
    assert not self.helper.web_lane.active
    self.override = None
    for _ in range(int(2.0 / DT_MDL)):
      assert self.update() == LCS.off

  def test_other_lever_and_counter_steer_cancel_a_started_web_change(self):
    for lever, torque, side in ((dict(right=True), -2.0, "laneLeft"), (dict(left=True), 2.0, "laneRight")):
      self.setup_method()
      self.update()
      self.update(web=side)
      assert self.until(LCS.laneChangeStarting)
      assert self.update(torque=torque, **lever) == LCS.off, side

  def test_no_press_before_the_lane_change_settings_were_read(self):
    self.helper.params_read = False
    self.update()
    self.update(web="laneLeft")
    assert self.allowed["web"][-1] is False and not self.helper.web_lane.active

  def test_a_lamp_back_only_after_the_grace_does_not_start_it(self):
    self.wait_confirmed_left()
    self.override = {"turn": None, "turn_ack": None, "turn_ack_mono": 0.0, "connected": True, "error": ""}
    self.status = dict(self.override)
    self.block_left(False)
    self.update()                                           # lost from here
    lost = self.t
    while self.t - lost < WEB_LAMP_GRACE_S - 0.06:
      assert self.update() == LCS.preLaneChange
    self.override = None
    self.status = {"turn": "left", "turn_ack": "left", "turn_ack_mono": self.t, "connected": True, "error": ""}
    assert self.update(dt=0.1) != LCS.laneChangeStarting     # a model-frame gap carries it past the grace
    assert not self.helper.web_lane.active

  def test_turning_the_button_setting_off_ends_a_waiting_request(self):
    self.wait_confirmed_left()
    self.helper.params.get_bool = lambda k: k != "ObdTurnButtons"
    self.update()
    assert not self.helper.web_lane.active
    self.block_left(False)
    for _ in range(int(2.0 / DT_MDL)):
      assert self.update() == LCS.off
