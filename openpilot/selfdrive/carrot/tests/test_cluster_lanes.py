"""The lanes of the navigation's next lane guidance point (cluster_lanes.py)."""
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CARROT_DIR / "cluster")]

import cluster_lanes as N
import cluster_road as R
from cluster_lanes import FORWARD, LEFT, LEFT_FORWARD, RIGHT, RIGHT_FORWARD, U_TURN, Lane, NaviLanes, navi_lanes, our_lane


def carrot(turns, available=None, etc=None, provider="naver", distance=300, present=True, visible=True, count=None, **more):
  count = len(turns) if count is None else count
  navi = SimpleNamespace(count=count, distanceM=distance, visible=visible, provider=provider, turnInfo=turns,
                         available=[0] * count if available is None else available, etcInfo=[0] * count if etc is None else etc, **more)
  return SimpleNamespace(laneEstimate=SimpleNamespace(naviPresent=present, navi=navi))


def test_naver_as_it_came_on_the_road():
  """2026-12-16 drive: six lanes, all straight on but the two at the right, which only turn right."""
  known = navi_lanes(carrot([257, 257, 257, 257, 4, 4], distance=945))
  assert known.lanes == (Lane(FORWARD, FORWARD),) * 4 + (Lane(RIGHT),) * 2 and known.distance_m == 945 and known.color == ""
  assert known.take == (True,) * 4 + (False,) * 2
  both = navi_lanes(carrot([80, 321, 261]))                     # left and U-turn; left or straight on; right or straight on
  assert [lane.arrows for lane in both.lanes] == [LEFT | U_TURN, LEFT | FORWARD, RIGHT | FORWARD]
  assert [lane.go for lane in both.lanes] == [0, FORWARD, FORWARD]


def test_the_recommended_lanes_go_before_the_others_that_lead_on():
  known = navi_lanes(carrot([257, 257, 257, 257, 4], available=[1, 1, 1, 0, 0]))
  assert known.take == (True, True, True, False, False)
  assert navi_lanes(carrot([257] * 5, available=[1, 0, 0, 0, 0])).take == (True, False, False, False, False)


def test_tmap_means_the_same_by_other_numbers():
  known = navi_lanes(carrot([2, 8, 8 | 32, 32], available=[0, 0, 32, 32], etc=[1, 0, 0, 2 | 128], provider="", guideColor=1))
  assert known.lanes == (Lane(LEFT, pocket=-1), Lane(FORWARD), Lane(FORWARD | RIGHT, RIGHT), Lane(RIGHT, RIGHT, True, 1))
  assert known.take == (False, False, False, True) and known.color == "pink"
  assert navi_lanes(carrot([4, 16, 1], available=[4, 0, 0], provider="")).lanes == (Lane(LEFT_FORWARD, LEFT_FORWARD), Lane(RIGHT_FORWARD), Lane(U_TURN))


def test_the_color_is_that_of_the_routes_lanes_alone():
  def color(*bits):
    return navi_lanes(carrot([1, 1, 1028, 1028], etc=[bit << 16 for bit in bits])).color
  assert color(0, 0, 1, 1) == "pink" and color(0, 1, 2, 2) == "green"
  assert color(0, 1, 1, 1) == ""                                # the other way has it too
  assert color(0, 0, 1, 2) == "" and color(0, 0, 16, 16) == ""


@pytest.mark.parametrize("message", (
  None, SimpleNamespace(), carrot([257, 4], present=False), carrot([257, 4], visible=False), carrot([257, 4], distance=-1),
  carrot([257, 4], distance=1001), carrot([257]), carrot([257, 4], count=3), carrot([257, 257, 257]), carrot([1, 1, 4]),
  carrot([257, 4], provider="other"), carrot([None, 4]), carrot([1] * 17)))
def test_nothing_where_there_is_nothing_to_choose(message):
  assert navi_lanes(message) is None


def test_our_lane_there():
  plain = NaviLanes((Lane(FORWARD),) * 4)
  assert [our_lane(plain, i, 4) for i in range(6)] == [0, 1, 2, 3, 4, 0]
  assert our_lane(plain, 2, 0) == 2                             # only our place is known, from the left
  assert our_lane(plain, 2, 3) == 0 and our_lane(plain, 2, 5) == 0
  pockets = NaviLanes((Lane(LEFT, pocket=-1), Lane(FORWARD), Lane(FORWARD), Lane(RIGHT, pocket=1)))
  assert our_lane(pockets, 1, 2) == 2 and our_lane(pockets, 2, 2) == 3   # before the pockets open
  assert our_lane(pockets, 1, 4) == 1                                     # and after
  assert our_lane(pockets, 1, 3) == 0 and our_lane(pockets, 1, 0) == 0    # one of the two has opened
  assert our_lane(NaviLanes(pockets.lanes[1:]), 2, 2) == 2 and N.MAX_LANES == 16


L, F, RT = Lane(LEFT, LEFT), Lane(FORWARD, FORWARD), Lane(RIGHT, RIGHT, True)
TURN = NaviLanes((Lane(LEFT), Lane(FORWARD), Lane(FORWARD), RT), 300)


def test_the_lanes_to_be_in_as_seen_from_ours():
  assert N.lit_lanes(TURN, 2, 4) == (2,) and N.lit_lanes(TURN, 4, 4) == (0,) and N.lit_lanes(TURN, 0, 0) == () and N.lit_lanes(None, 2, 4) == ()
  pocket = NaviLanes((Lane(FORWARD), Lane(FORWARD), Lane(RIGHT, RIGHT, True, 1)), 300)
  assert N.lit_lanes(pocket, 1, 2) == (1,) and N.lit_lanes(pocket, 2, 2) == (0,), "not open yet: the lane beside it"
  assert N.lit_lanes(pocket, 2, 3) == (1,)


def test_the_light_stays_on_its_lane_while_we_go_over_to_another():
  light = N.LaneLight()
  for _ in range(20):
    light.update(TURN, 2, 4, 0, 0.05)
  assert light.now() == [(2, 1.0)] and light.color == N.BLUE
  light.update(TURN, 3, 4, -1, 0.05)
  assert light.now() == [(1, 1.0)], "one lane nearer at once, and as bright"
  for _ in range(int(N.HOLD_S / 0.05) - 1):
    light.update(TURN, 0, 0, -1, 0.05)
  assert light.now() == [(1, 1.0)], "for a moment nobody knows which lane is ours"
  for _ in range(20):
    light.update(TURN, 0, 0, -1, 0.05)
  assert light.now() == []


def test_the_row_of_arrows_comes_and_goes_with_its_lanes():
  row = N.LaneRow()
  assert not row.update(None, 2, 4, 0.05)
  row.update(TURN, 2, 4, 0.05)
  for _ in range(20):
    assert row.update(TURN, 2, 4, 0.05)
  assert row.alpha == 1.0 and row.sure == 1.0 and row.place == pytest.approx(1.0)
  row.update(TURN, 3, 4, 0.05)
  assert 1.0 < row.place < 2.0
  other = NaviLanes((L, F), 200)
  row.update(other, 1, 2, 0.05)
  assert row.known is TURN and row.alpha < 1.0, "those before go first"
  for _ in range(20):
    row.update(other, 1, 2, 0.05)
  assert row.known is other and row.alpha == 1.0 and row.place == pytest.approx(0.0)
  for _ in range(20):
    row.update(None, 1, 2, 0.05)
  assert row.alpha == 0.0


def test_the_light_runs_ahead_of_us_wave_after_wave():
  x = np.linspace(0.0, 100.0, 400)
  peaks = [x[np.argmax(R.light_sweep(x, R.LIGHT_SWEEP_S * (5.0 + part)))] for part in (0.3, 0.5, 0.7, 0.9)]
  assert peaks == sorted(peaks) and peaks[0] < 15.0 and peaks[-1] > 60.0
  for now in np.linspace(0.0, 3.0, 40):
    wave = R.light_sweep(x, now)
    assert R.LIGHT_REST - 1e-9 <= wave.min() and wave.max() <= 1.0 + 1e-9
    assert np.abs(R.light_sweep(x, now + 1e-4) - wave).max() < 0.01, "no jump"
