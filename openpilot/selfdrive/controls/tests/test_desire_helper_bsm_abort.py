from types import SimpleNamespace
from unittest.mock import patch

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import (DesireHelper, BLINKER_LEFT, BLINKER_RIGHT, BSM_ABORT_ALERT_S,
                                                             BSM_ABORT_CONFIRM_S, BSM_ABORT_MAX_S, BSM_ABORT_RELEASE_S)

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection

# left change, 2026-10-05 drive: the left line closes in, the model relabels it (the car centre crossed it)
APPROACH = [(-1.3, 1.9), (-0.9, 2.2), (-0.5, 2.7), (-0.34, 2.84)]
CROSSED = [(-2.5, 0.47), (-2.94, 0.16)]
CENTRE = (-1.6, 1.9)
CONFIRM = round(BSM_ABORT_CONFIRM_S / DT_MDL) + 1   # model frames the signal must be on with no dropped frame


class TestBsmAbort:
  """LaneChangeBsmAbort: the vehicle's blind-spot signal coming on during laneChangeStarting turns the change back."""

  def setup_method(self):
    with patch('openpilot.selfdrive.controls.lib.desire_helper.Params'), \
         patch('openpilot.selfdrive.controls.lib.desire_helper.CommandReader') as reader:
      reader.return_value.read.return_value = None
      self.h = DesireHelper()
    self.h._update_params_periodic = lambda: None
    self.h._process_sides = lambda car, model, radar, **kwargs: None
    self.h._check_desire_state = lambda model, car, maneuver: None
    self.h.laneChangeNeedTorque = 0
    self.h.laneChangeBsd = 0
    self.h.laneLineCheck = 0
    self.h.laneChangeBsmAbort = True
    self.h.bsm_abort_supported = True   # modeld: the model that drives can forget a lane change
    for side in (self.h.left, self.h.right):
      side.lane_available = True
      side.edge_available = False
      side.dist_to_edge_far = 2.0
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.bsd_detected_now = False
      side.lane_line_info_mod = 0
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False
      side.lane_available_trigger = False
      side.lane_appeared = False
      side.lane_exist_count.counter = 10
    self.carrot_man = SimpleNamespace(atcType="", carrotCmdIndex=0, carrotCmd="", carrotArg="")
    self.signal = {"left": False, "right": False}
    self.t = None   # camera time (s) for modelV2.timestampEof; None leaves it out (frame counts only)
    self.clear_ok = True   # what modeld's desire-history clear returns

  def bsm(self, side, on):
    """The vehicle signal, and what _process_sides makes of it: on now, held 2 s, the side not available meanwhile."""
    self.signal[side] = on
    s = self.h.left if side == "left" else self.h.right
    s.bsd_detected_now = on
    s.bsd_hold_counter = int(2.0 / DT_MDL) if on else 0
    s.lane_change_available = not on

  def update(self, blinker="left", lines=CENTRE, probs=0.9, prob=0.5, torque=0.0, pressed=False, can_valid=True, dt=DT_MDL):
    car = SimpleNamespace(canValid=can_valid, leftBlinker=blinker == "left", rightBlinker=blinker == "right",
                          vEgo=90 / 3.6, aEgo=0.0, trailerConnected=False, steeringTorque=torque,
                          steeringPressed=pressed, blinkerLever=0, leftBlinkerStalkCount=0, rightBlinkerStalkCount=0,
                          leftBlindspot=self.signal["left"], rightBlindspot=self.signal["right"])
    model = SimpleNamespace(laneLines=[SimpleNamespace(y=[y]) for y in (-5.0, *lines, 5.0)],
                            laneLineProbs=[probs] * 4)
    if self.t is not None:
      self.t += dt
      model.timestampEof = int(self.t * 1e9)
    self.h.update(car, model, True, prob, self.carrot_man, SimpleNamespace())
    if self.h.bsm_aborted:   # modeld: clear the model's desire history, then settle the turn-back
      if self.clear_ok:
        self.h.bsm_abort_commit()
      else:
        self.h.bsm_abort_clear_failed()
    return self.h.lane_change_state

  def frame_args(self, blinker="left", lines=CENTRE, probs=0.9):
    car = SimpleNamespace(canValid=True, leftBlinker=blinker == "left", rightBlinker=blinker == "right",
                          vEgo=90 / 3.6, aEgo=0.0, trailerConnected=False, steeringTorque=0.0, steeringPressed=False,
                          blinkerLever=0, leftBlinkerStalkCount=0, rightBlinkerStalkCount=0,
                          leftBlindspot=self.signal["left"], rightBlindspot=self.signal["right"])
    model = SimpleNamespace(laneLines=[SimpleNamespace(y=[y]) for y in (-5.0, *lines, 5.0)], laneLineProbs=[probs] * 4)
    return car, model, True, 0.5, self.carrot_man, SimpleNamespace()

  def start(self, blinker="left", lines=CENTRE, **kw):
    """Up to the first laneChangeStarting frame (the start transition)."""
    self.update(blinker=None, lines=lines, **kw)
    assert self.update(blinker=blinker, lines=lines, **kw) == LCS.preLaneChange
    assert self.update(blinker=blinker, lines=lines, **kw) == LCS.laneChangeStarting

  def abort(self):
    self.start()
    self.update(lines=APPROACH[0])
    self.bsm("left", True)
    for _ in range(CONFIRM - 1):
      assert self.update(lines=APPROACH[1]) == LCS.laneChangeStarting and not self.h.bsm_aborted
    assert self.update(lines=APPROACH[1]) == LCS.off
    assert self.h.bsm_aborted

  def test_a_signal_coming_on_before_the_crossing_turns_the_change_back(self):
    self.abort()
    assert self.h.lane_change_direction == LCD.none and self.h.desire == log.Desire.none
    assert self.h.bsm_abort_alert == LCD.left
    assert self.update(lines=APPROACH[0]) == LCS.off and not self.h.bsm_aborted   # one frame: modeld clears once

  def test_the_alert_lasts_three_seconds(self):
    self.abort()
    on = 0
    while self.h.bsm_abort_alert:
      on += 1
      self.update()
    assert on == round(BSM_ABORT_ALERT_S / DT_MDL)

  def test_a_lamp_still_on_never_retries(self):
    self.abort()
    self.bsm("left", False)
    self.h.left.lane_change_available_released = True   # _process_sides: the hold ended, the side is free again
    for _ in range(int(5.0 / DT_MDL)):
      assert self.update() == LCS.off and self.h.desire == log.Desire.none

  def test_a_new_request_after_the_lamp_was_off_starts_again(self):
    self.abort()
    self.bsm("left", False)
    for _ in range(int(BSM_ABORT_RELEASE_S / DT_MDL) - 2):
      self.update(blinker=None)
    assert self.update() == LCS.off                       # off too briefly (a flashing lamp): still blocked
    for _ in range(int(BSM_ABORT_RELEASE_S / DT_MDL)):
      self.update(blinker=None)
    assert self.update() == LCS.preLaneChange
    assert self.update() == LCS.laneChangeStarting and self.h.desire == log.Desire.laneChangeLeft

  def test_the_other_side_is_not_blocked(self):
    self.abort()
    assert self.update(blinker="right", lines=CENTRE) == LCS.preLaneChange
    assert self.update(blinker="right") == LCS.laneChangeStarting and self.h.desire == log.Desire.laneChangeRight
    assert not self.h.bsm_abort_alert                     # a new change: the turn-back alert is over

  @pytest.mark.parametrize("atc", ["atc left", "turn left"])
  def test_atc_that_way_is_blocked(self, atc):
    self.abort()
    self.carrot_man.atcType = atc
    for _ in range(int(2.0 / DT_MDL)):
      self.update(blinker=None)
      assert self.h.desire == log.Desire.none and self.h.lane_change_state == LCS.off

  def test_a_one_frame_glitch_never_turns_back(self):
    self.start()
    self.bsm("left", True)
    self.update()
    self.bsm("left", False)
    for _ in range(5):
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_a_signal_the_frame_after_the_start_turns_back(self):
    self.start()
    self.bsm("left", True)
    states = [self.update() for _ in range(CONFIRM)]
    assert states[-1] == LCS.off and self.h.bsm_aborted

  def test_after_the_crossing_it_carries_on(self):
    self.start()
    for lines in APPROACH + CROSSED:
      self.update(lines=lines)
    self.bsm("left", True)
    for _ in range(5):
      assert self.update(lines=CROSSED[-1]) == LCS.laneChangeStarting and not self.h.bsm_aborted

  @pytest.mark.parametrize("change", ["off", "ignore_bsd", "driver_pushes", "other_side", "can_invalid",
                                      "unsupported_model", "model_switched_mid_change", "setting_on_mid_change"])
  def test_no_turn_back(self, change):
    kw = {}
    if change == "off" or change == "setting_on_mid_change":
      self.h.laneChangeBsmAbort = False
    elif change == "ignore_bsd":
      self.h.laneChangeBsd = -1
    elif change == "unsupported_model":
      self.h.bsm_abort_supported = False
    self.start()
    if change == "model_switched_mid_change":
      self.h.bsm_abort_supported = False                  # e.g. the Jetson model took over
    elif change == "setting_on_mid_change":
      self.h.laneChangeBsmAbort = True                    # counts from the next change
    elif change == "driver_pushes":
      kw = dict(torque=1.0, pressed=True)
    elif change == "can_invalid":
      kw = dict(can_valid=False)
    self.bsm("right" if change == "other_side" else "left", True)
    for _ in range(5):
      assert self.update(**kw) == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_a_signal_on_at_the_start_counts_only_after_it_went_off(self):
    self.update(blinker=None)
    assert self.update() == LCS.preLaneChange
    self.bsm("left", True)
    assert self.update(torque=1.0, pressed=True) == LCS.laneChangeStarting   # the driver pushed it on
    for _ in range(5):
      assert self.update() == LCS.laneChangeStarting
    self.bsm("left", False)
    self.update()
    self.bsm("left", True)
    states = [self.update() for _ in range(CONFIRM)]
    assert states[-1] == LCS.off and self.h.bsm_aborted                     # a new car

  def test_a_signal_the_driver_pushes_on_against_counts_only_after_it_went_off(self):
    self.start()
    self.bsm("left", True)
    for _ in range(3):
      assert self.update(torque=1.0, pressed=True) == LCS.laneChangeStarting
    for _ in range(5):
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted   # let go, the same car
    self.bsm("left", False)
    self.update()
    self.bsm("left", True)
    states = [self.update() for _ in range(CONFIRM)]
    assert states[-1] == LCS.off and self.h.bsm_aborted

  @pytest.mark.parametrize("probs", [0.9, 0.05])
  def test_only_the_first_part_of_the_change_turns_back(self, probs):
    self.start(probs=probs)
    while self.h.lane_change_timer + CONFIRM * DT_MDL <= BSM_ABORT_MAX_S + 1e-6:
      self.update(probs=probs)
    self.bsm("left", True)
    for _ in range(5):
      assert self.update(probs=probs) == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_a_change_started_near_the_line_never_turns_back(self):
    self.start(lines=(-0.6, 2.9))                          # the driver already had it on its way over
    self.bsm("left", True)
    for _ in range(5):
      assert self.update(lines=(-0.5, 3.0)) == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_an_unseen_start_line_is_not_judged(self):
    self.start(lines=(-0.6, 2.9), probs=0.1)               # line coordinates without confidence: start position unknown
    self.bsm("left", True)
    states = [self.update(lines=(-0.5, 3.0), probs=0.1) for _ in range(CONFIRM)]
    assert states[-1] == LCS.off and self.h.bsm_aborted

  def test_one_stray_sample_read_twice_never_turns_back(self):
    self.start()
    self.bsm("left", True)
    self.update()
    self.update()                                          # one 10 Hz sample, seen by two 20 Hz model frames
    self.bsm("left", False)
    for _ in range(5):
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_the_signal_must_stay_on_in_camera_time(self):
    self.t = 100.0
    self.start()
    self.bsm("left", True)
    on_at = self.t + 0.01
    while self.update(dt=0.01) == LCS.laneChangeStarting:   # frames 10 ms apart: the frame count says nothing
      assert self.t - on_at < BSM_ABORT_CONFIRM_S
    assert self.h.bsm_aborted and abs(self.t - on_at - BSM_ABORT_CONFIRM_S) < 0.011

  def test_dropped_frames_never_stretch_the_time_limit(self):
    self.t = 100.0
    self.start()
    frames = 0
    while self.t - 100.0 < BSM_ABORT_MAX_S - 0.1:          # camera frames dropped: fewer updates than the time says
      self.update(dt=0.15)
      frames += 1
    assert self.h.lane_change_timer < BSM_ABORT_MAX_S - 0.5
    self.bsm("left", True)
    for _ in range(CONFIRM + 2):
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_a_line_at_the_centre_counts_as_crossed_before_the_relabel(self):
    self.start()
    for lines in APPROACH + [(-0.05, 3.3), (0.02, 3.4)]:   # the left line reaches the centre, not relabelled yet
      self.update(lines=lines)
    self.bsm("left", True)
    for _ in range(CONFIRM + 2):
      assert self.update(lines=(0.03, 3.4)) == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_a_failed_clear_carries_the_change_on(self):
    self.clear_ok = False
    self.start()
    self.update(lines=APPROACH[0])
    self.bsm("left", True)
    states = [self.update(lines=APPROACH[1]) for _ in range(CONFIRM)]
    assert states[-1] == LCS.laneChangeStarting and self.h.desireLog == "BSM:ABORT_NOT_CLEARED"
    assert self.h.desire == log.Desire.laneChangeLeft and self.h.lane_change_direction == LCD.left
    assert self.h.bsm_abort_alert == LCD.none and self.h.bsm_abort_blocks[BLINKER_LEFT] is None
    self.bsm("left", False)
    self.update()
    self.bsm("left", True)
    for _ in range(CONFIRM + 2):                           # never asks again during this change
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_the_turn_back_waits_for_the_clear(self):
    self.start()
    self.update(lines=APPROACH[0])
    self.bsm("left", True)
    self.clear_ok = None                                    # modeld has not answered yet
    for _ in range(CONFIRM):
      self.h.update(*self.frame_args())
    assert self.h.bsm_aborted and self.h.lane_change_state == LCS.laneChangeStarting
    assert self.h.desire == log.Desire.laneChangeLeft and self.h.bsm_abort_alert == LCD.none
    self.h.bsm_abort_commit()
    assert self.h.lane_change_state == LCS.off and self.h.desire == log.Desire.none
    assert self.h.bsm_abort_alert == LCD.left and self.h.blinker_hold_direction == LCD.none

  def test_a_line_at_the_centre_on_the_start_frame_counts_as_crossed(self):
    self.update(blinker=None)
    assert self.update() == LCS.preLaneChange
    assert self.update(lines=(0.056, 3.6), probs=0.056) == LCS.laneChangeStarting   # 0000017c--17 frame 24852
    for _ in range(3):
      self.update(lines=(-1.4, 2.2))                        # the model already labels the next line
    self.bsm("left", True)
    for _ in range(CONFIRM + 2):
      assert self.update(lines=(-1.4, 2.2)) == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_invalid_can_on_the_start_frame_does_not_arm(self):
    self.update(blinker=None)
    assert self.update() == LCS.preLaneChange
    assert self.update(can_valid=False) == LCS.laneChangeStarting
    self.bsm("left", True)
    for _ in range(CONFIRM + 2):
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted
    self.bsm("left", False)
    self.update()
    self.bsm("left", True)
    states = [self.update() for _ in range(CONFIRM)]
    assert states[-1] == LCS.off and self.h.bsm_aborted

  def test_a_new_lane_change_the_other_way_ends_the_notice_while_waiting(self):
    self.abort()
    self.bsm("right", True)                                 # the right side is blocked too: it waits
    assert self.update(blinker="right") == LCS.preLaneChange
    assert self.h.bsm_abort_alert == LCD.none

  @pytest.mark.parametrize("atc", ["atc left", "turn left"])
  def test_an_atc_type_change_frame_still_counts_as_a_request(self, atc):
    self.abort()
    quiet = int(BSM_ABORT_RELEASE_S / DT_MDL) - 1
    for _ in range(quiet):
      self.update(blinker=None)
    self.carrot_man.atcType = atc                          # first frame of a new ATC type: not acted on, still asked
    for _ in range(int(2.0 / DT_MDL)):
      self.update(blinker=None)
      assert self.h.bsm_abort_blocks[BLINKER_LEFT] is not None
      assert self.h.desire == log.Desire.none and self.h.lane_change_state == LCS.off
    self.carrot_man.atcType = ""
    for _ in range(quiet + 1):
      self.update(blinker=None)
    assert self.h.bsm_abort_blocks[BLINKER_LEFT] is None

  def test_a_second_turn_back_keeps_the_first_side_blocked(self):
    self.abort()
    assert self.update(blinker="right") == LCS.preLaneChange
    assert self.update(blinker="right") == LCS.laneChangeStarting
    self.bsm("right", True)
    while self.h.lane_change_state == LCS.laneChangeStarting:
      self.update(blinker="right")
    assert self.h.bsm_aborted and self.h.bsm_abort_alert == LCD.right
    assert self.h.bsm_abort_blocks[BLINKER_LEFT] is not None and self.h.bsm_abort_blocks[BLINKER_RIGHT] is not None
    self.bsm("left", False)
    for _ in range(3):
      assert self.update() == LCS.off                       # left lamp again, not yet off long enough: still blocked

  @pytest.mark.parametrize("change", ["setting_off", "ignore_bsd"])
  def test_switching_it_off_mid_change_stops_it(self, change):
    self.start()
    if change == "setting_off":
      self.h.laneChangeBsmAbort = False
    else:
      self.h.laneChangeBsd = -1
    self.bsm("left", True)
    for _ in range(CONFIRM + 2):
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_a_signal_seen_while_another_model_drove_counts_only_after_it_went_off(self):
    self.start()
    self.bsm("left", True)
    self.update()
    self.h.bsm_abort_supported = False                      # e.g. the Jetson took over for a moment
    self.update()
    self.h.bsm_abort_supported = True
    for _ in range(CONFIRM + 2):
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted
    self.bsm("left", False)
    self.update()
    self.bsm("left", True)
    states = [self.update() for _ in range(CONFIRM)]
    assert states[-1] == LCS.off and self.h.bsm_aborted

  def test_the_link_to_the_jetson_fails_on_the_way_to_turning_back(self):
    self.h.model_drives(True, True)
    self.start()
    self.bsm("left", True)
    for _ in range(CONFIRM - 1):
      self.h.model_drives(True, True)
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted
    for _ in range(CONFIRM + 2):
      self.h.model_drives(False, True)
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted
    for on in (False, True):
      self.bsm("left", on)
      self.h.model_drives(False, True)
      state = self.update()
    for _ in range(CONFIRM - 1):
      state = self.update()
    assert state == LCS.off and self.h.bsm_aborted

  def test_a_change_that_starts_after_the_link_failed_is_turned_back(self):
    self.h.model_drives(True, True)
    self.update(blinker=None)
    self.h.model_drives(False, True)
    self.start()
    self.bsm("left", True)
    assert [self.update() for _ in range(CONFIRM)][-1] == LCS.off and self.h.bsm_aborted

  def test_invalid_can_neither_confirms_nor_rearms(self):
    self.start()
    self.bsm("left", True)
    self.update(torque=1.0, pressed=True)                   # the driver pushes on: disarmed
    self.bsm("left", False)
    self.update(can_valid=False)                            # an "off" read on invalid CAN
    self.bsm("left", True)
    for _ in range(CONFIRM + 2):
      assert self.update() == LCS.laneChangeStarting and not self.h.bsm_aborted
