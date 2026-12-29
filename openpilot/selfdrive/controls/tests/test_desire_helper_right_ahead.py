from types import SimpleNamespace as NS

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.carrot.road_view import RoadView
from openpilot.selfdrive.controls.lib.desire_lib.highway_lane import AGAIN_S, CLEAR_S, SIGNAL_S, HighwayLane
from openpilot.selfdrive.controls.lib.desire_lib.right_lane import CONFIRM_S, distance_setting, front_clear, room
from openpilot.selfdrive.controls.tests.test_desire_helper_web_lane import LCD, LCS
from openpilot.selfdrive.controls.tests.test_desire_helper_web_lane import TestDesireHelperWebLaneButton as WebButton

NO_ERRORS = NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)


def lead(d_rel, v_rel=0., status=True):
  return NS(status=status, dRel=d_rel, vRel=v_rel)


def radar(*leads):
  return NS(radarErrors=NO_ERRORS, leadsRight=list(leads), leadRight=lead(0., status=False))


def model(edge=9., probs=(.9, .9, .9, .9), turning=0.):
  line = NS(y=[1.7] * 33)
  return NS(laneLines=[line] * 4, laneLineProbs=list(probs), roadEdges=[NS(y=[-9.] * 33), NS(y=[edge] * 33)],
            meta=NS(desireState=[1. - turning, 0., turning] + [0.] * 5))


class TestRightLaneAhead:
  """AutoTurnControlRightLaneChange: to the right ahead of a right turn or fork, through the lamp and the looks of AutoTurnControl 4."""
  _dongle_step = WebButton._dongle_step

  def setup_method(self):
    WebButton.setup_method(self)
    self.helper.highway_lane = HighwayLane(clock=lambda: self.t, status=lambda now: self.status)
    for side in (self.helper.left, self.helper.right):
      side.bsd_detected_now = False
      side.lane_width = 3.4
    self.helper.right_ahead.sensors, self.helper.right_ahead.limit = True, 1000
    self.road, self.radar, self.model = None, radar(), model()
    self.fresh = self.radar_fresh = True
    self.status = {"turn": None, "turn_ack": None, "turn_ack_mono": 0.0, "connected": True, "error": ""}
    self.carrot_man = NS(atcType="none", carrotCmdIndex=0, carrotCmd="", carrotArg="", xTurnInfo=-1, xDistToTurn=0, currentHighwayMonoTime=0)

  def ask(self, turn=4, distance=900., highway=True, atc="fork right prepare"):
    self.carrot_man.xTurnInfo, self.distance, self.carrot_man.atcType = turn, distance, atc
    self.carrot_man.currentHighwayMonoTime = int(highway)

  def update(self, web=None, bt=None, lane_change_prob=.5, v_kph=80., lateral=True, left=False, right=False, torque=0., stock=(1, 0),
             stock_fresh=True, edges=(None, None), move=True, stalk=0):
    self.t += DT_MDL
    if move and self.carrot_man.xTurnInfo >= 0:
      self.distance -= v_kph / 3.6 * DT_MDL
    if self.carrot_man.xTurnInfo >= 0:
      self.carrot_man.xDistToTurn = int(self.distance)
    self.pending["web"], self.pending["bt"] = web, bt
    marks = {} if stock is None else {"stockLaneMarkings": NS(supported=True, left=stock[0], right=stock[1])}
    car = NS(canValid=True, canTimeout=False, leftBlinker=left, rightBlinker=right, hazardLights=False, vEgo=v_kph / 3.6, aEgo=0.,
             trailerConnected=False, steeringTorque=torque, steeringPressed=torque != 0., blinkerLever=0, leftBlinkerStalkCount=stalk,
             rightBlinkerStalkCount=0, leftLaneLine=0, rightLaneLine=0,
             laneContext=NS(valid=True, leftRoadEdgeValid=edges[0] is not None, leftRoadEdgeM=edges[0] or 0.,
                            rightRoadEdgeValid=edges[1] is not None, rightRoadEdgeM=-(edges[1] or 0.)), **marks)
    self.helper.update(car, self.model, lateral, lane_change_prob, self.carrot_man, self.radar, stock_sample_fresh=stock_fresh,
                       carrot_fresh=self.fresh, radar_fresh=self.radar_fresh, road_view=self.road)
    self._dongle_step()
    return self.helper.lane_change_state

  def run(self, seconds, **kw):
    return [self.update(**kw) for _ in range(round(seconds / DT_MDL))]

  def until(self, state, limit_s=6., **kw):
    start = self.t
    for _ in range(round(limit_s / DT_MDL)):
      if self.update(**kw) == state:
        return self.t - start
    return None

  def finish(self, **kw):
    assert self.until(LCS.laneChangeFinishing, lane_change_prob=0., **kw) is not None
    assert self.until(LCS.off, lane_change_prob=0., **kw) is not None

  def never(self, seconds=6., **kw):
    states = set(self.run(seconds, **kw))
    assert states <= {LCS.off, LCS.preLaneChange} and self.helper.blinker_hold_direction == LCD.none and not self.helper.highway_lane.active

  # --- what it does ---

  @pytest.mark.parametrize("turn, atc", [(4, "fork right prepare"), (2, "turn right prepare")])
  def test_confirms_signals_and_changes(self, turn, atc):
    self.run(1)
    self.ask(turn, atc=atc)
    self.run(CONFIRM_S - .1)
    assert self.helper.blinker_hold_direction == LCD.none
    self.run(.3)
    assert self.helper.blinker_hold_direction == LCD.right and self.helper.auto_change == LCD.right
    assert SIGNAL_S - .4 <= self.until(LCS.laneChangeStarting) <= SIGNAL_S + .3
    assert self.helper.lane_change_direction == LCD.right

  def test_lane_by_lane_until_there_is_none(self):
    self.ask()
    for _ in range(2):
      assert self.until(LCS.laneChangeStarting) is not None
      self.finish()
      assert self.helper.blinker_hold_direction == LCD.none
    self.model = model(probs=(.9, .9, .9, .1))   # the last lane
    self.never()

  def test_off_by_default_and_without_the_sensors(self):
    self.ask()
    self.helper.right_ahead.limit = 0
    self.never()
    self.helper.right_ahead.sensors, self.helper.right_ahead.limit = False, 1000
    self.never()

  @pytest.mark.parametrize("turn", [-1, 1, 3, 5, 6, 7, 8])
  def test_only_for_the_right(self, turn):
    self.ask(turn, atc="none")
    self.never()

  @pytest.mark.parametrize("highway, limit, distance, goes", [(True, 1000, 1200., False), (True, 1000, 900., True), (True, 300, 600., False),
                                                              (False, 1000, 900., False), (False, 1000, 480., True), (False, 300, 480., False)])
  def test_how_far_ahead(self, highway, limit, distance, goes):
    self.helper.right_ahead.limit = limit
    self.ask(distance=distance, highway=highway)
    if goes:
      assert self.until(LCS.laneChangeStarting, move=False) is not None
    else:
      self.never(move=False)

  def test_the_motorway_flag_may_drop_out_for_a_moment(self):
    self.ask(distance=990.)
    self.run(.5)
    self.carrot_man.currentHighwayMonoTime = 0
    self.run(2.5)
    self.carrot_man.currentHighwayMonoTime = 1
    assert self.until(LCS.laneChangeStarting) is not None

  def test_not_right_before_the_point_nor_too_slow(self):
    self.ask(distance=100.)
    self.never(move=False)       # 80 km/h: 111 m in 5 s
    self.ask(distance=400.)
    self.never(v_kph=29., move=False)

  # --- where it must not ---

  @pytest.mark.parametrize("name", ["solid", "unknown", "stale", "no_line", "edge", "narrow", "turning", "near_car", "closing_car", "radar",
                                    "carrot", "lateral", "jetson_solid", "jetson_posts", "radar_edge"])
  def test_not_there(self, name):
    kw = {"solid": {"stock": (0, 1)}, "unknown": {"stock": (0, -1)}, "stale": {"stock_fresh": False}, "lateral": {"lateral": False},
          "radar_edge": {"edges": (9., 4.)}}.get(name, {})
    self.model = {"no_line": model(probs=(.9, .9, .9, .4)), "edge": model(edge=4.1), "turning": model(turning=.2)}.get(name, self.model)
    self.radar = {"near_car": radar(lead(3.)), "closing_car": radar(lead(25., -8.))}.get(name, self.radar)
    self.radar_fresh, self.fresh = name != "radar", name != "carrot"
    self.road = {"jetson_solid": RoadView(lines=(0, 1)), "jetson_posts": RoadView(lines=(0, 0), posts=(False, True))}.get(name)
    if name == "narrow":
      self.helper.right.lane_width = 2.2
    self.ask()
    self.never(**kw)

  def test_a_car_that_tells_no_lines_needs_the_jetson(self):
    self.ask()
    self.never(stock=None)
    self.road = RoadView(lines=(-1, 0))
    assert self.until(LCS.laneChangeStarting, stock=None) is not None

  @pytest.mark.parametrize("by", ["bsm", "radar", "window", "front"])
  def test_waits_for_a_car_there(self, by):
    def there(yes):
      self.helper.right.bsd_detected_now = yes and by == "bsm"
      self.helper.right.side_object_detected = yes and by == "radar"
      self.road = RoadView(lines=(0, 0), beside=(False, yes and by == "window"))
      self.radar = radar(lead(3.)) if yes and by == "front" else radar()
    self.ask()
    self.run(1.3)
    assert self.helper.blinker_hold_direction == LCD.right
    there(True)
    assert LCS.laneChangeStarting not in self.run(8) and self.helper.auto_change_waits
    there(False)
    assert self.until(LCS.laneChangeStarting) >= CLEAR_S - .1

  def test_the_line_turns_solid_while_it_signals(self):
    self.ask()
    self.run(1.5)
    assert LCS.laneChangeStarting not in self.run(6, stock=(0, 1)) and self.helper.blinker_hold_direction == LCD.none

  def test_no_lamp_no_change(self):
    self.dongle = "refused"
    self.ask()
    assert LCS.laneChangeStarting not in self.run(12)
    self.dongle, self.status = "gone", None
    assert LCS.laneChangeStarting not in self.run(6)

  # --- the driver, the route and the others ---

  def test_the_driver_steers_against_it(self):
    self.ask(distance=2000.)
    self.helper.right_ahead.limit = 2000
    self.run(2)
    self.update(torque=2.)
    self.never(AGAIN_S + 5)        # not again for the same point
    self.ask(-1)
    self.run(AGAIN_S + 1)
    self.ask(distance=900.)
    assert self.until(LCS.laneChangeStarting) is not None

  def test_the_driver_cancels_the_change_under_way(self):
    self.ask()
    assert self.until(LCS.laneChangeStarting) is not None
    assert self.update(torque=2.) == LCS.off
    self.never(AGAIN_S)

  def test_the_lever_goes_first(self):
    self.ask()
    self.run(2)
    self.update(left=True)
    assert not self.helper.highway_lane.active and self.helper.blinker_hold_direction != LCD.right

  @pytest.mark.parametrize("change", ["gone", "jump", "setting", "turn"])
  def test_the_route_or_the_setting_changes(self, change):
    self.ask()
    self.run(1.5)
    assert self.helper.highway_lane.active
    if change == "gone":
      self.ask(-1, atc="none")
    elif change == "jump":
      self.distance += 80.
    elif change == "setting":
      self.helper.right_ahead.limit = 0
    else:
      self.carrot_man.atcType = "turn right"
    self.run(.8)
    assert not self.helper.highway_lane.active and self.helper.lane_change_state != LCS.laneChangeStarting

  @pytest.mark.parametrize("change", ["gone", "left", "jump", "canceled", "near", "carrot", "radar", "setting", "mode4"])
  def test_nothing_starts_once_the_route_has_changed(self, change):
    """However long the lamp has been on: in each of the last 0.8 s before it would have started."""
    self.ask()
    start = self.until(LCS.laneChangeStarting)
    for before in range(1, 17):
      self.setup_method()
      self.ask()
      self.run(start - before * DT_MDL)
      assert self.helper.highway_lane.active and self.helper.lane_change_state != LCS.laneChangeStarting
      if change == "gone":
        self.ask(-1, atc="none")
      elif change == "left":
        self.carrot_man.xTurnInfo, self.carrot_man.atcType = 3, "fork left prepare"
      elif change == "jump":
        self.distance += 80.
      elif change == "canceled":
        self.carrot_man.atcType = "fork right canceled"
      elif change == "near":
        self.distance = 110.
      elif change == "carrot":
        self.fresh = False
      elif change == "radar":
        self.radar_fresh = False
      else:
        self.helper.right_ahead.limit = 0
        self.carrot_man.atcType = "highway right" if change == "mode4" else self.carrot_man.atcType
      assert LCS.laneChangeStarting not in self.run(1.), before

  @pytest.mark.parametrize("how", ["torque", "lamp", "stalk", "change torque", "change lamp"])
  @pytest.mark.parametrize("then", ["solid", "holds the wheel", "radar", "front", "carrot", "nothing"])
  def test_a_no_holds_for_that_point(self, how, then):
    self.helper.right_ahead.limit = 2000
    self.ask(distance=1900.)
    assert self.until(LCS.laneChangeStarting) is not None if how.startswith("change") else self.run(2)
    self.update(torque=2.) if "torque" in how else self.update(left=True) if "lamp" in how else self.update(stalk=1)
    stalk = {"stalk": int(how == "stalk")}
    if how == "change lamp":
      self.finish()
    away = {"solid": {"stock": (0, 1)}, "holds the wheel": {"torque": 2.}}.get(then, {})
    self.radar_fresh, self.fresh = then != "radar", then != "carrot"
    self.radar = radar(lead(4.)) if then == "front" else self.radar
    self.run(6, **away, **stalk)
    self.radar_fresh, self.fresh, self.radar = True, True, radar()
    self.never(12, **stalk)
    self.distance = 40.                    # past it, the next one is another point
    self.run(1, **stalk)
    self.distance = 900.
    assert self.until(LCS.laneChangeStarting, **stalk) is not None

  @pytest.mark.parametrize("how", ["torque", "lamp", "change torque", "change lamp"])
  @pytest.mark.parametrize("frames", [1, 10, 60])
  def test_a_no_as_the_guidance_drops_out(self, how, frames):
    self.ask()
    assert self.until(LCS.laneChangeStarting) is not None if how.startswith("change") else self.run(2)
    self.ask(-1, distance=self.distance, atc="none")
    self.update(torque=2.) if "torque" in how else self.update(left=True)
    self.run(frames * DT_MDL)
    if how == "change lamp":
      self.finish()
    self.ask(distance=self.distance)
    self.never(12)

  @pytest.mark.parametrize("seen", [(90., 55., 88.), (90., 55., None, 88.), (90., 55., None, None, 88., 56., 90.), (400., 390., 700.)])
  @pytest.mark.parametrize("v_kph", [36., 60.])
  def test_a_no_holds_as_the_distance_jumps(self, seen, v_kph):
    self.ask(distance=300.)
    self.run(2, v_kph=v_kph)
    self.update(torque=2., v_kph=v_kph)
    for metres in seen:
      self.ask(4 if metres else -1, distance=metres or self.distance)
      self.run(.3, v_kph=v_kph)
    assert LCS.laneChangeStarting not in self.run(8, v_kph=v_kph)

  def test_a_no_before_the_lamp_is_answered_puts_it_out(self):
    self.override = dict(self.status)   # it has not taken the request yet
    self.ask()
    while not self.helper.highway_lane.active:
      self.update()
    self.update(torque=2.)
    assert not self.helper.highway_lane.active and self.helper.blinker_hold_direction == LCD.none
    self.never(3)

  def test_a_no_ends_with_the_setting(self):
    limit = self.helper.right_ahead.limit
    self.ask()
    self.run(2)
    self.update(torque=2.)
    self.helper.right_ahead.limit = 0
    self.run(.5)
    self.helper.right_ahead.limit = limit
    assert self.until(LCS.laneChangeStarting) is not None

  def test_a_no_ends_as_the_next_point_follows_at_once(self):
    self.ask()
    self.run(2)
    self.update(torque=2.)
    self.distance = 45.
    self.run(1)
    self.ask(2, 400.)      # no gap, and not much farther
    assert self.until(LCS.laneChangeStarting) is not None

  @pytest.mark.parametrize("to", [{"xTurnInfo": 2}, {"xTurnInfo": 2, "metres": -130.}, {"metres": -130.}])
  def test_another_point_is_looked_at_afresh(self, to):
    self.ask()
    start = self.until(LCS.laneChangeStarting)
    self.setup_method()
    self.ask()
    self.run(start - .1)
    self.distance += to.get("metres", 0.)
    self.carrot_man.xTurnInfo = to.get("xTurnInfo", self.carrot_man.xTurnInfo)
    assert LCS.laneChangeStarting not in self.run(CONFIRM_S - .05)

  @pytest.mark.parametrize("stock", [(1, 0), (1, 1), (0, 0)])
  @pytest.mark.parametrize("check", [0, 1, 2])
  def test_a_request_of_mode_4_ends_when_the_mode_changes(self, stock, check):
    """It is to the left: the line on the right says nothing about it."""
    self.helper.right_ahead.limit, self.helper.laneLineCheck = 0, check
    self.road = RoadView(lines=(0, 0))
    self.ask(3, 700., atc="highway left")
    self.run(1.8)
    assert self.helper.highway_lane.active and self.helper.blinker_hold_direction == LCD.left
    self.helper.right_ahead.limit, self.carrot_man.atcType = 1000, "fork left prepare"
    self.road = RoadView(lines=stock)
    self.never(4, stock=stock)

  def test_switched_off_it_stops_soon(self):
    del self.helper._update_params_periodic
    values = {"AutoTurnControl": 1, "AutoTurnControlRightLaneChange": 1000, "ObdControl": 1, "ObdTurnSignalHold": 1}
    self.helper.params = NS(get=lambda key: 30, get_int=lambda key: values.get(key, 0), get_float=lambda key: 0.,
                            get_bool=lambda key: bool(values.get(key, 0)))
    self.ask()
    self.helper.frame = 99
    self.run(1.5)
    assert self.helper.right_ahead.limit == 1000 and self.helper.highway_lane.active
    values["AutoTurnControl"] = 0
    self.run(.5)
    self.never(4)

  # --- with the ordinary ATC to the same side, within its range ---

  @pytest.mark.parametrize("turn, atc", [(4, "fork right"), (2, "atc right")])
  def test_goes_first_and_then_the_ordinary_atc_waits_again(self, turn, atc):
    self.ask(turn, 340., highway=False, atc=atc)
    self.run(CONFIRM_S / 2)
    assert self.helper.lane_change_state == LCS.preLaneChange            # that one waits for the driver, as ever
    assert self.until(LCS.laneChangeStarting) is not None and self.helper.highway_change
    self.model = model(probs=(.9, .9, .9, .1))
    assert self.until(LCS.laneChangeFinishing, lane_change_prob=0.) is not None
    assert self.until(LCS.preLaneChange, lane_change_prob=0.) is not None
    assert set(self.run(2, v_kph=40.)) == {LCS.preLaneChange} and self.helper.blinker_hold_direction == LCD.none

  def test_cancelled_atc_stays_cancelled(self):
    self.ask(4, 340., atc="fork right canceled")
    self.never()

  def test_a_waiting_atc_is_as_before_when_it_does_not_want_to(self):
    """Nothing it does shows in the ordinary ATC while the lane there is not to be entered."""
    def drive(limit):
      self.setup_method()
      self.helper.right_ahead.limit = limit
      self.ask(4, 340., highway=False, atc="fork right")
      log = []
      for i in range(200):
        self.update(stock=(0, 1), v_kph=60., torque=-2. if 120 < i < 140 else 0.)
        h = self.helper
        log.append((h.lane_change_state, h.lane_change_direction, h.desire, h.blinker_hold_direction, h.auto_lane_change_enable, h.atc_active))
      return log
    assert drive(0) == drive(1000)


def test_the_setting():
  values = {"AutoTurnControl": 1, "LaneChangeNeedTorque": 0, "AutoTurnControlRightLaneChange": 700, "ObdControl": 1, "ObdTurnSignalHold": 1}

  def metres(changed):
    return distance_setting(NS(get_int=changed.__getitem__, get_bool=lambda key: bool(changed[key])))
  assert metres(values) == 700
  for key, value in (("AutoTurnControl", 0), ("AutoTurnControl", 3), ("AutoTurnControl", 4), ("LaneChangeNeedTorque", 1),
                     ("LaneChangeNeedTorque", -1), ("AutoTurnControlRightLaneChange", 0), ("AutoTurnControlRightLaneChange", 2050),
                     ("AutoTurnControlRightLaneChange", -5), ("ObdControl", 0), ("ObdTurnSignalHold", 0)):
    assert metres({**values, key: value}) == 0
  assert metres({**values, "AutoTurnControl": 2}) == 700


def test_what_it_cannot_read_is_not_clear():
  assert front_clear(radar()) and front_clear(radar(lead(3., status=False), lead(-4.), lead(40., -5.)))
  assert not front_clear(NS()) and not front_clear(radar(lead(float('nan'))))
  assert not front_clear(NS(**{**vars(radar()), "radarErrors": NS(**{**vars(NO_ERRORS), "radarFault": True})}))
  assert room(model(), 3.4) and not room(NS(), 3.4) and not room(model(), 5.2)
