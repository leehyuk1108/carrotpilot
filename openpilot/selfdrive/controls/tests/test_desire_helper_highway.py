from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.carrot.obd_control import TURN_ON
from openpilot.selfdrive.carrot.road_view import RoadView
from openpilot.selfdrive.carrot.tests.test_obd_control import turn_rig
from openpilot.selfdrive.controls.lib.desire_helper import BSM_ABORT_MAX_S, POSTS_S
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_NONE
from openpilot.selfdrive.controls.lib.desire_lib.highway_lane import AGAIN_S, CLEAR_S, RETRY_S, SIGNAL_S, HighwayLane
from openpilot.selfdrive.controls.lib.desire_lib.web_lane import read_turn_status
from openpilot.selfdrive.controls.tests.test_desire_helper_web_lane import LCD, LCS
from openpilot.selfdrive.controls.tests.test_desire_helper_web_lane import TestDesireHelperWebLaneButton as WebButton


class TestDesireHelperHighway:
  """AutoTurnControl 4: the lamp first, then one lane change at a time, and none while somebody is beside or behind us."""
  _dongle_step = WebButton._dongle_step

  def setup_method(self):
    WebButton.setup_method(self)
    self.helper.highway_lane = HighwayLane(clock=lambda: self.t, status=lambda now: self.status)
    for side in (self.helper.left, self.helper.right):
      side.bsd_detected_now = False
    self.road = RoadView(lines=(0, 0))
    self.fresh = True
    self.status = {"turn": None, "turn_ack": None, "turn_ack_mono": 0.0, "connected": True, "error": ""}

  def ask(self, side):
    self.carrot_man.atcType = f"highway {side}" if side else "none"

  def update(self, web=None, lane_change_prob=0.5, v_kph=100.0, lateral=True, left=False, right=False, torque=0.0,
             stock=(1, 1), hazard=False, stock_fresh=True, edges=(None, None)):
    self.t += DT_MDL
    self.pending["web"], self.pending["bt"] = web, None
    car = SimpleNamespace(canValid=True, canTimeout=False, leftBlinker=left, rightBlinker=right, hazardLights=hazard,
                          vEgo=v_kph / 3.6, aEgo=0.0, trailerConnected=False, steeringTorque=torque, steeringPressed=torque != 0.0,
                          blinkerLever=0, leftBlinkerStalkCount=0, rightBlinkerStalkCount=0, leftLaneLine=0, rightLaneLine=0,
                          stockLaneMarkings=SimpleNamespace(supported=True, left=stock[0], right=stock[1]),
                          laneContext=SimpleNamespace(valid=True, leftRoadEdgeValid=edges[0] is not None, leftRoadEdgeM=edges[0] or 0.,
                                                      rightRoadEdgeValid=edges[1] is not None, rightRoadEdgeM=-(edges[1] or 0.)))
    self.helper.update(car, SimpleNamespace(), lateral, lane_change_prob, self.carrot_man, SimpleNamespace(),
                       stock_sample_fresh=stock_fresh, carrot_fresh=self.fresh, road_view=self.road)
    self._dongle_step()
    return self.helper.lane_change_state

  def run(self, seconds, **kw):
    return [self.update(**kw) for _ in range(round(seconds / DT_MDL))]

  def until(self, state, limit_s=5.0, **kw):
    """Seconds until it is so, or None"""
    start = self.t
    for _ in range(round(limit_s / DT_MDL)):
      if self.update(**kw) == state:
        return self.t - start
    return None

  def finish(self, **kw):
    assert self.until(LCS.laneChangeFinishing, lane_change_prob=0.0, **kw) is not None
    assert self.until(LCS.off, lane_change_prob=0.0, **kw) is not None

  # --- there has to be room for a lane, whatever the line looks like ---

  @pytest.mark.parametrize("side, edges", [("right", (9., 4.)), ("left", (4., 9.))])
  def test_not_where_the_edge_of_the_road_is_too_near(self, side, edges):
    self.run(1, edges=edges)
    self.ask(side)
    states = self.run(6, edges=edges)
    assert set(states) == {LCS.off} and self.helper.blinker_hold_direction == LCD.none   # not even the lamp
    assert self.until(LCS.laneChangeStarting, edges=(9., 9.)) is not None

  def test_goes_on_as_the_edge_comes_nearer_on_the_way_over(self):
    self.run(1, edges=(9., 5.4))
    self.ask("right")
    assert self.until(LCS.laneChangeStarting, edges=(9., 5.4)) is not None
    states = self.run(1.5, edges=(11., 3.), lane_change_prob=.9)
    assert set(states) == {LCS.laneChangeStarting}
    self.finish(edges=(12., 2.))

  # --- the lamp and the message come first ---

  def test_signals_for_two_seconds_then_changes(self):
    self.run(1)
    self.ask("right")
    self.update()
    assert self.helper.blinker_hold_direction == LCD.right                # the lamp at once
    self.run(.2)
    assert self.helper.auto_change == LCD.right and not self.helper.auto_change_waits   # "changing lanes" is announced
    waited = self.until(LCS.laneChangeStarting)
    assert SIGNAL_S - .3 <= waited <= SIGNAL_S + .3
    assert self.helper.lane_change_direction == LCD.right
    assert self.helper.auto_change == LCD.none                            # from here on: the message of any lane change

  def test_one_at_a_time_and_two_seconds_between(self):
    self.ask("right")
    assert self.until(LCS.laneChangeStarting) is not None
    self.finish()
    over = self.t
    assert self.until(LCS.laneChangeStarting) is not None                 # the route still asks: the next one
    assert self.t - over >= SIGNAL_S
    self.ask("")
    self.finish()
    assert set(self.run(5)) == {LCS.off}

  def test_nothing_without_the_route(self):
    assert set(self.run(3)) == {LCS.off} and self.helper.blinker_hold_direction == LCD.none
    self.ask("right")
    self.fresh = False   # carrotMan has died with its last word
    assert set(self.run(3)) == {LCS.off} and self.helper.blinker_hold_direction == LCD.none

  def test_the_route_stops_asking(self):
    self.ask("right")
    self.run(1)
    self.ask("")
    assert set(self.run(5)[20:]) == {LCS.off}
    assert self.helper.blinker_hold_direction == LCD.none and self.helper.auto_change == LCD.none

  @pytest.mark.parametrize("side", ["left", "right"])
  def test_does_not_start_once_the_route_has_stopped_asking(self, side):
    """Found in review: the request lives on for half a second, and the two seconds of the lamp might be over in it."""
    for flashed in range(28, 48):
      self.setup_method()
      self.run(1)
      self.ask(side)
      states = [self.update() for _ in range(flashed)]
      if LCS.laneChangeStarting in states:
        break
      self.ask("")
      assert LCS.laneChangeStarting not in self.run(3), flashed
    assert flashed * DT_MDL >= SIGNAL_S                                     # tried up to the very frame it would start in

  def test_a_route_that_is_silent_for_a_moment_only_holds_it_up(self):
    self.run(1)
    self.ask("left")
    self.run(1.9)
    self.ask("")
    assert LCS.laneChangeStarting not in self.run(.4)
    self.ask("left")
    assert self.until(LCS.laneChangeStarting, limit_s=.6) is not None

  # --- within 1 km of the exit or fork a white solid line is no obstacle ---

  @pytest.mark.parametrize("side", ["left", "right"])
  def test_over_a_solid_line_near_the_exit(self, side):
    i = 0 if side == "left" else 1
    self.road = RoadView(lines=(1, -1))
    self.ask(side)
    assert LCS.laneChangeStarting not in self.run(6)                      # farther than that: as ever
    self.ask(f"{side} any line")
    assert self.until(LCS.laneChangeStarting) is not None
    assert self.helper.lane_change_direction == (LCD.left, LCD.right)[i]

  @pytest.mark.parametrize("road, edges", [
    (RoadView(lines=(0, 1), colored=(False, True)), (None, None)),                # yellow or blue
    (RoadView(lines=(0, 1)), (9., 4.)),                                           # no room
    (RoadView(lines=(0, 1), posts=(False, True)), (None, None)),
    (None, (None, None)),
  ])
  def test_what_still_stops_it_near_the_exit(self, road, edges):
    self.road = road
    self.ask("right any line")
    assert LCS.laneChangeStarting not in self.run(8, edges=edges)

  @pytest.mark.parametrize("line, double, colored, goes", [
    (1, True, False, True), (-1, False, False, True), (0, False, False, True), (1, False, False, False), (1, True, True, False),
  ])
  def test_merging_goes_over_a_double_line_but_not_over_a_single_solid_one(self, line, double, colored, goes):
    self.road = RoadView(lines=(line, 1), double=(double, False), colored=(colored, False))
    self.ask("left merging")
    assert (self.until(LCS.laneChangeStarting) is not None) == goes

  @pytest.mark.parametrize("then", [RoadView(lines=(1, 1)), RoadView(lines=(-1, 1), opens=(True, False))])   # the second begins ahead
  def test_merging_stops_with_the_first_look_that_shows_a_single_solid_line(self, then):
    self.road = RoadView(lines=(1, 1), double=(True, False))
    self.ask("left merging")
    assert LCS.laneChangeStarting not in self.run(1.5)
    self.road = then
    assert LCS.laneChangeStarting not in self.run(6)

  def test_a_car_beside_us_still_stops_it_near_the_exit(self):
    self.road = RoadView(lines=(0, 1))
    self.helper.right.bsd_detected_now = True
    self.ask("right any line")
    assert LCS.laneChangeStarting not in self.run(8)

  def test_the_solid_line_counts_again_once_the_route_is_silent(self):
    self.road = RoadView(lines=(0, 1))
    self.ask("right any line")
    self.run(1)
    self.fresh = False
    assert LCS.laneChangeStarting not in self.run(6)
    self.fresh = True
    self.ask("right")
    assert LCS.laneChangeStarting not in self.run(6)

  # --- somebody is there ---

  @pytest.mark.parametrize("by", ["bsm", "radar"])
  def test_waits_for_a_car_on_that_side(self, by):
    def there(yes):
      self.helper.right.bsd_detected_now = yes and by == "bsm"
      self.helper.right.side_object_detected = yes and by == "radar"
    self.ask("right")
    there(True)
    states = self.run(15)
    assert LCS.laneChangeStarting not in states
    assert self.helper.auto_change == LCD.right and self.helper.auto_change_waits
    assert self.helper.blinker_hold_direction == LCD.right                # the lamp stays on
    there(False)
    assert CLEAR_S - .2 <= self.until(LCS.laneChangeStarting) <= CLEAR_S + .3

  def test_a_car_seen_for_moments_only_still_counts(self):
    self.ask("right")
    states = []
    for i in range(200):
      self.helper.right.bsd_detected_now = i % 30 == 0   # one look in 1.5 s
      states.append(self.update())
    assert LCS.laneChangeStarting not in states

  def test_a_car_on_the_other_side_does_not_matter(self):
    self.helper.left.bsd_detected_now = True
    self.ask("right")
    assert self.until(LCS.laneChangeStarting) is not None

  def test_a_car_that_comes_while_the_lamp_flashes(self):
    self.ask("right")
    self.run(1.5)
    self.helper.right.bsd_detected_now = True
    assert LCS.laneChangeStarting not in self.run(3)
    assert self.helper.auto_change_waits

  # --- the line: the Jetson's look at it alone ---

  @pytest.mark.parametrize("stock", [(0, 0), (1, 1), (-1, -1)])
  @pytest.mark.parametrize("check", [0, 1, 2])
  def test_what_the_cars_own_camera_says_does_not_matter(self, stock, check):
    self.helper.laneLineCheck = check
    self.ask("right")
    assert self.until(LCS.laneChangeStarting, stock=stock, stock_fresh=stock[0] >= 0) is not None
    self.setup_method()
    self.helper.laneLineCheck = check
    self.ask("right")
    self.road = RoadView(lines=(0, 1))
    assert set(self.run(4, stock=stock)) == {LCS.off} and self.helper.blinker_hold_direction == LCD.none

  def test_never_over_a_line_it_has_not_seen_or_without_the_jetson(self):
    self.ask("right")
    for road in (RoadView(lines=(0, -1)), None):
      self.road = road
      assert set(self.run(4, stock=(0, 0))) == {LCS.off} and self.helper.blinker_hold_direction == LCD.none

  def test_the_line_becomes_solid_before_it_starts(self):
    self.ask("right")
    self.run(1)
    self.road = RoadView(lines=(0, 1))
    assert LCS.laneChangeStarting not in self.run(4)
    assert self.helper.blinker_hold_direction == LCD.none

  def test_signals_where_a_lane_opens_and_goes_once_the_line_is_dashed(self):
    self.ask("right")
    self.road = RoadView(lines=(0, -1), opens=(False, True))
    assert LCS.laneChangeStarting not in self.run(3)
    assert self.helper.blinker_hold_direction == LCD.right
    self.road = RoadView(lines=(0, 0))
    assert self.until(LCS.laneChangeStarting) <= .2

  def test_a_driver_still_needs_the_cars_camera(self):
    self.helper.laneLineCheck = 1
    assert LCS.laneChangeStarting not in self.run(3, right=True, stock=(1, 1))   # the lever: as before
    assert self.until(LCS.laneChangeStarting, right=True, stock=(0, 0)) is not None

  # --- posts ---

  def test_does_not_start_where_posts_stand(self):
    self.ask("right")
    self.road = RoadView(lines=(0, 0), posts=(False, True))
    assert set(self.run(4)) == {LCS.off} and self.helper.blinker_hold_direction == LCD.none
    self.road = RoadView(lines=(0, 0))                    # between two of them
    assert set(self.run(POSTS_S - .2)) == {LCS.off}
    assert self.until(LCS.laneChangeStarting) is not None

  def test_posts_on_the_other_side_do_not_matter(self):
    self.ask("right")
    self.road = RoadView(lines=(0, 0), posts=(True, False))
    assert self.until(LCS.laneChangeStarting) is not None

  def change(self, posts_after, supported=True, over=0.):
    """Starts one, posts come into view that long after; the states from then on"""
    self.helper.bsm_abort_supported = supported
    self.ask("right")
    assert self.until(LCS.laneChangeStarting) is not None
    self.over = over
    self.run(posts_after)
    self.road = RoadView(lines=(0, 0), posts=(False, True))
    states = []
    for _ in range(10):
      states.append(self.update())
      if self.helper.bsm_aborted:                         # as modeld does
        self.helper.bsm_abort_commit()
        states[-1] = self.helper.lane_change_state
    return states

  def test_posts_that_come_up_turn_the_change_back(self):
    states = self.change(.8)
    assert states[0] == LCS.laneChangeStarting and set(states[2:]) == {LCS.off}
    assert self.helper.bsm_abort_posts and self.helper.bsm_abort_alert == LCD.right and not self.helper.posts_ahead
    assert set(self.run(4)) == {LCS.off} and self.helper.blinker_hold_direction == LCD.none   # while they stand there
    self.road = RoadView(lines=(0, 0))
    assert POSTS_S + SIGNAL_S - .3 <= self.until(LCS.laneChangeStarting, limit_s=8.)          # and it signals anew

  def test_posts_seen_too_late_do_not_turn_it_back(self):
    assert set(self.change(BSM_ABORT_MAX_S + .1)) == {LCS.laneChangeStarting}
    assert not self.helper.bsm_abort_posts

  def test_a_model_that_cannot_be_turned_back(self):
    assert set(self.change(.8, supported=False)) == {LCS.laneChangeStarting}
    assert self.helper.posts_ahead and not self.helper.bsm_abort_posts                        # the driver has to steer
    self.road = RoadView(lines=(0, 0))
    self.update()
    assert not self.helper.posts_ahead

  def test_posts_do_not_turn_back_the_drivers_own_change(self):
    self.helper.bsm_abort_supported = True
    assert self.until(LCS.laneChangeStarting, right=True) is not None
    self.road = RoadView(lines=(0, 0), posts=(False, True))
    assert set(self.run(1, right=True)) == {LCS.laneChangeStarting} and not self.helper.bsm_aborted

  def test_after_a_blind_spot_turn_back_it_asks_again(self):
    self.ask("right")
    assert self.until(LCS.laneChangeStarting) is not None
    self.helper.bsm_abort_pending_dir = LCD.right
    self.helper.bsm_abort_commit()
    self.helper.right.bsd_detected_now = True
    assert set(self.run(5)[1:]) <= {LCS.off, LCS.preLaneChange} and self.helper.auto_change_waits
    self.helper.right.bsd_detected_now = False
    assert self.until(LCS.laneChangeStarting) is not None

  # --- the driver decides ---

  def test_steering_against_it_is_a_no(self):
    self.ask("right")
    self.run(1)
    self.update(torque=100.0)                            # to the left
    assert self.helper.blinker_hold_direction == LCD.none
    assert set(self.run(10)) == {LCS.off}                # and it does not ask again
    self.ask("")
    self.run(AGAIN_S + 1)
    self.ask("right")
    assert self.until(LCS.laneChangeStarting) is not None

  def test_steering_against_the_change_under_way(self):
    self.ask("right")
    assert self.until(LCS.laneChangeStarting) is not None
    self.run(.5)
    assert self.update(torque=100.0) == LCS.off
    assert set(self.run(10)) == {LCS.off}

  def test_the_lever_to_the_other_side_is_a_no(self):
    self.ask("right")
    self.run(1)
    self.update(left=True)
    assert self.helper.highway_lane.side == BLINKER_NONE
    self.run(1, left=True)
    assert LCD.right not in {self.helper.lane_change_direction}
    self.run(1)
    assert self.helper.blinker_hold_direction != LCD.right

  def test_the_web_button_goes_first(self):
    self.ask("right")
    self.run(1)
    self.update(web="laneLeft", stock=(0, 0))
    assert self.helper.highway_lane.side == BLINKER_NONE and self.helper.blinker_hold_direction == LCD.left
    assert self.until(LCS.laneChangeStarting, stock=(0, 0)) is not None and self.helper.lane_change_direction == LCD.left

  # --- not now ---

  def test_not_engaged_too_slow_or_hazards(self):
    self.ask("right")
    for kw in (dict(lateral=False), dict(v_kph=20.0), dict(hazard=True)):
      assert LCS.laneChangeStarting not in self.run(4, **kw)
      assert self.helper.blinker_hold_direction == LCD.none

  def test_no_lamp_no_change(self):
    self.dongle = "refused"
    self.ask("right")
    states = self.run(RETRY_S)
    assert LCS.laneChangeStarting not in states
    self.dongle = "gone"
    assert LCS.laneChangeStarting not in self.run(10)


class Motorway(TestDesireHelperHighway):
  """The same, with the real obd_control (a fake dongle) in place of _dongle_step, and lane lines that go by"""
  __test__ = False

  def __init__(self, tmp_path):
    self.setup_method()
    self.rig = turn_rig(tmp_path, params={"LaneChangeBsmAbort": True})
    self.t = self.rig.t
    self.helper.highway_lane = HighwayLane(clock=lambda: self.t, status=lambda now: read_turn_status(now, self.rig.ctl.status_path))
    self.md = messaging.new_message('modelV2').modelV2
    self.md.laneLineProbs = [.9] * 4
    self.md.init("laneLines", 4)
    self.cs = messaging.new_message('carState').carState
    self.cs.exteriorLamps.valid = True
    self.over = 0.          # m of the way into the next lane
    self.log = []

  def _dongle_step(self):
    h, meta = self.helper, self.md.meta
    if h.lane_change_state in (LCS.laneChangeStarting, LCS.laneChangeFinishing):
      self.over = min(self.over + 3.5 / 5. * DT_MDL, 3.5)
    else:
      self.over = 0.
    centre = self.over if self.over < 1.75 else self.over - 3.5     # over the line: the lines are the next lane's now
    for line, y in zip(self.md.laneLines, (-5.25, -1.75, 1.75, 5.25), strict=True):
      line.y = [y - centre]
    meta.laneChangeState, meta.laneChangeDirection = h.lane_change_state, h.lane_change_direction
    meta.desire, meta.laneChangeBlinkerHold = h.desire, h.blinker_hold_direction
    self.rig.t = self.t
    self.rig.step(0., self.md, self.cs)
    status = read_turn_status(self.t, self.rig.ctl.status_path)
    self.log.append((self.t, str(meta.laneChangeState), status and status["turn"], self.over, h.auto_change == LCD.right))


def test_two_changes_with_the_real_lamp_control(tmp_path):
  d = Motorway(tmp_path)
  d.run(2)
  d.ask("right")
  for _ in range(2):
    assert d.until(LCS.laneChangeStarting) is not None
    d.run(4.5)
    assert d.until(LCS.off, limit_s=6., lane_change_prob=0.0) is not None
  d.ask("")
  d.run(5)
  starts = [i for i, (_, state, *_) in enumerate(d.log) if state == "laneChangeStarting" and d.log[i - 1][1] != state]
  assert len(starts) == 2
  for start in starts:
    lit = next(i for i in range(start, 0, -1) if d.log[i][2] is None) + 1
    assert SIGNAL_S - .1 <= d.log[start][0] - d.log[lit][0] <= SIGNAL_S + .6     # the lamp has flashed for two seconds
    assert all(entry[4] for entry in d.log[lit + 2:start])            # with the message
    end = next(i for i in range(start, len(d.log)) if d.log[i][2] is None)
    assert 1.75 < d.log[end][3] < 2.4            # it goes off just past the line, as after the lever (LaneChangeHold)
  assert d.rig.sent.count(TURN_ON["right"]) >= 2 and TURN_ON["left"] not in d.rig.sent
  assert not d.rig.turn_held and d.log[-1][2] is None


@pytest.mark.parametrize("own", ["left", "right"])
@pytest.mark.parametrize("asked", ["left", "right"])
def test_the_lamp_of_the_models_own_move_holds_no_change_up(tmp_path, own, asked):
  """The real lamp control flashes for a move the model makes by itself (ModelLaneMove): the same change as without it."""
  def drive(folder, side):
    folder.mkdir()
    d = Motorway(folder)
    d.md.meta.modelLaneChange = side
    d.run(2)
    assert d.rig.ctl.turn_side == (side if side != "none" else None) and d.log[-1][2] is None
    d.ask(asked)
    asked_at = d.t
    assert d.until(LCS.laneChangeStarting) is not None
    assert d.log[-1][2] == asked        # asked for by now: that side flashes, answered
    return d.t - asked_at

  assert drive(tmp_path / "own", own) == pytest.approx(drive(tmp_path / "none", "none"), abs=1.0)


@pytest.mark.parametrize("own", ["left", "right"])
@pytest.mark.parametrize("asked", ["left", "right"])
def test_nor_the_button_on_the_web_page(tmp_path, own, asked):
  d = Motorway(tmp_path)
  d.helper.web_lane.status = lambda now: read_turn_status(now, d.rig.ctl.status_path)
  d.md.meta.modelLaneChange = own
  d.run(2)
  d.update(web="laneLeft" if asked == "left" else "laneRight")
  assert d.until(LCS.preLaneChange, limit_s=1.0) is not None     # taken: the dongle's answer for that side is in
  assert d.helper.web_lane.confirmed and d.log[-1][2] == asked
