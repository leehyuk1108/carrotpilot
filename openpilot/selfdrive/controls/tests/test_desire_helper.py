from types import SimpleNamespace
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


def test_model_lane_move_idle_check():
  # modeld evaluates this even before steering is active, with automatic overtaking off.
  helper = DesireHelper()
  assert helper.nobody_asks("none")
  assert not helper.nobody_asks("fork right")
  helper.carrot_lane_change_count = 3
  assert not helper.nobody_asks("none")
  helper.carrot_lane_change_count = 0
  helper.auto_turn_signal = log.LaneChangeDirection.left
  assert not helper.nobody_asks("none")


@pytest.mark.parametrize("phase", [
  "auto_overtake_in_progress",
  "auto_overtake_return_pending",
  "auto_overtake_return_in_progress",
  "centerline_return_active",
])
def test_model_lane_move_waits_for_overtake_and_return(phase):
  helper = DesireHelper(has_rear_bsm=True)
  helper.autoOvertakeEnabled = True
  setattr(helper, phase, True)
  assert not helper.nobody_asks("none")
  setattr(helper, phase, False)
  assert helper.nobody_asks("none")


def make_car_state(left_blinker=False):
  return SimpleNamespace(
    canValid=True,
    leftBlinker=left_blinker,
    rightBlinker=False,
    vEgo=20.0,
    aEgo=0.0,
    trailerConnected=False,
    steeringTorque=0.0,
    steeringPressed=False,
  )


class TestDesireHelperDriverIntent:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar, **kwargs: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper.laneChangeMinSpeed = 30 / 3.6  # the default, not this device's setting

    side = self.helper.left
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

    self.carrot_man = SimpleNamespace(
      atcType="fork left",
      carrotCmdIndex=0,
      carrotCmd="",
      carrotArg="",
    )

  def update(self, left_blinker=False, lateral_active=True):
    self.helper.update(
      make_car_state(left_blinker),
      SimpleNamespace(),
      lateral_active,
      0.1,
      self.carrot_man,
      SimpleNamespace(),
    )

  def test_driver_blinker_rearms_lane_change_while_atc_desire_is_already_active(self):
    # The first ATC frame is intentionally ignored when its type changes.
    self.update()

    # ATC keeps the combined desire high while lateral control leaves the FSM off.
    self.update(lateral_active=False)
    assert self.helper.prev_desire_enabled
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # A new physical blinker request must be treated as fresh driver intent even
    # though the combined ATC/driver desire has no rising edge.
    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange

    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_atc_desire_alone_does_not_rearm_lane_change(self):
    self.update()
    self.update(lateral_active=False)

    self.update()

    assert self.helper.lane_change_state == log.LaneChangeState.off

  @pytest.mark.parametrize('block', ['inactive', 'can', 'speed', 'trailer'])
  def test_bluetooth_lane_request_rejected_by_existing_gates(self, block):
    state = make_car_state()
    state.canValid = block != 'can'
    state.vEgo = 0 if block == 'speed' else 20
    state.trailerConnected = block == 'trailer'
    self.carrot_man.atcType = ''
    seen = []
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: seen.append(allowed))
    self.helper.update(state, SimpleNamespace(), block != 'inactive', .1, self.carrot_man, SimpleNamespace())
    assert seen == [False]
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def drive(self, kph, frames=2):
    """Straight ahead for a frame, then the left blinker at `kph`."""
    self.carrot_man.atcType = ''
    for blinker in [False] + [True] * frames:
      state = make_car_state(blinker)
      state.vEgo = kph / 3.6
      self.helper.update(state, SimpleNamespace(), True, .1, self.carrot_man, SimpleNamespace())
    return self.helper.lane_change_state

  @pytest.mark.parametrize('minimum, kph, starts', [
    (None, 29.9, False), (None, 30.1, True),   # the default is what it always was
    (0, 3.0, True), (0, 60.0, True), (60, 59.0, False), (60, 60.1, True), (200, 130.0, False)])
  def test_lane_change_min_speed(self, minimum, kph, starts):
    if minimum is not None:
      self.helper.laneChangeMinSpeed = minimum / 3.6
    assert self.drive(kph) == (log.LaneChangeState.laneChangeStarting if starts else log.LaneChangeState.off)

  def test_started_lane_change_goes_on_below_the_min_speed(self):
    self.helper.laneChangeMinSpeed = 60 / 3.6
    assert self.drive(61) == log.LaneChangeState.laneChangeStarting
    self.helper.crossing = SimpleNamespace(since=-1.0, update=lambda *a: -1.0)
    self.helper._bsm_abort = lambda *a: False
    state = make_car_state(True)
    state.vEgo = 30 / 3.6
    self.helper.update(state, SimpleNamespace(), True, .9, self.carrot_man, SimpleNamespace())
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  @pytest.mark.parametrize('stored, kph', [(None, 30), (0, 0), (45, 45), (200, 200), (-5, 30), (250, 200), (10 ** 310, 200)])
  def test_lane_change_min_speed_param(self, stored, kph):
    self.helper.params = SimpleNamespace(get=lambda key: {'LaneChangeMinSpeed': stored}[key])
    assert self.helper._read_min_speed() == pytest.approx(kph / 3.6)

  def test_the_stored_min_speed_counts_from_the_first_frame(self, monkeypatch):
    monkeypatch.setattr(DesireHelper, '_read_min_speed', lambda self: 60 / 3.6)
    assert DesireHelper().laneChangeMinSpeed == pytest.approx(60 / 3.6)

  def test_a_params_table_without_the_key_keeps_30(self):
    def missing(key):
      raise KeyError(key)
    self.helper.params = SimpleNamespace(get=missing)
    assert self.helper._read_min_speed() == pytest.approx(30 / 3.6)

  def test_bluetooth_lane_request_does_not_skip_blindspot(self):
    self.carrot_man.atcType = ''
    self.helper.laneChangeBsd = 1
    self.helper.left.bsd_hold_counter = 10
    self.helper.left.lane_change_available = False
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'laneLeft' if allowed else None)
    self.update()
    self.update()
    assert self.helper.lane_change_state != log.LaneChangeState.laneChangeStarting


class TestLaneChangeObstacle:
  """Display only: the Navdy lane-change icon shows a side as taken while this helper treats it so."""

  @staticmethod
  def side():
    from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState
    return SideState("left")

  def test_bsd_now_then_its_two_second_hold(self):
    from openpilot.common.realtime import DT_MDL
    side = self.side()
    clear = SimpleNamespace(status=False)
    assert not DesireHelper._side_obstacle(side)
    side.update_obstacles(20.0, clear, True, False)
    assert DesireHelper._side_obstacle(side)
    frames = 0
    while True:
      side.update_obstacles(20.0, clear, False, False)
      if not DesireHelper._side_obstacle(side):
        break
      frames += 1
    assert frames == int(2.0 / DT_MDL) - 1

  def test_an_ignored_bsd_is_still_a_car(self):
    side = self.side()
    side.update_obstacles(20.0, SimpleNamespace(status=False), True, True)  # LaneChangeBsd < 0
    assert side.bsd_hold_counter == 0
    assert DesireHelper._side_obstacle(side)

  def test_radar_side_object(self):
    side = self.side()
    side.update_obstacles(20.0, SimpleNamespace(status=True, dRel=3.0, vLead=20.0, vRel=0.0), False, False)
    assert side.side_object_detected and DesireHelper._side_obstacle(side)

  def test_published_defaults(self):
    helper = DesireHelper()
    assert helper.lane_change_obstacle_left is False and helper.lane_change_obstacle_right is False
