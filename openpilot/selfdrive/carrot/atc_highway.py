"""AutoTurnControl 4: which way to change lanes next on a motorway, so that the car leaves it at the exit or fork of the route, goes on
where a lane leaves the route, and merges out of an entrance lane. One lane at a time; DesireHelper signals, looks and drives
(desire_lib/highway_lane.py), and asks for the next one here after that.

Only where the navigation says the car is on a motorway, an urban expressway or a road for motor vehicles only (carrotMan.
currentHighwayMonoTime: Naver isExpressway, TMAP road category 0/1). The flag drops out for up to 0.8 s at a time: HOLD_S.

What it goes by, the first that applies:
- the colored band on the road that leads to the route's exit or fork (pink, green): the navigation says its color, the Jetson sees which
  lane it is painted in.
- Naver's lane guidance (from about 1 km before the point): which lanes go on along the route. With the car's lane known, the number of
  changes is, too. Pockets are lanes that open only before the point: up to them the car waits in the lane beside. It leaves out a lane
  for buses at any time of the day. The car never goes into one, but where the driver has, it stays while that one goes the same way.
- the exit or fork itself (xTurnInfo 3 / 4): to the right up to the outermost lane, and into a lane that opens there only POCKET_M before
  it, so that the car does not leave at an earlier exit. To the left only from a lane known to be the third or farther: the first one
  may be for buses.
- merging: shortly after an entrance or junction with a slow ramp, in the outermost lane, once the solid line on its left has become a dashed
  one, or a double one with the motorway's width behind it.

Distances: START_M before it, or START_S of driving, more when several lanes have to be crossed. (The time alone, the speed in km/h times ten
metres as the driver did on 2026-12-16, was too late on 2026-12-31: 751 m at 76 km/h, a car beside, and the second lane came too near the
exit.) The other modes begin 160-350 m before it, 6-12 s at that speed.
"""
from dataclasses import dataclass, replace

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.carrot.lane_index import BUS_ONLY, COLOR_SHIFT, POCKET_LEFT, POCKET_RIGHT, POCKET_SHIFT, PROVIDER_NAVER
from openpilot.selfdrive.carrot.road_view import NO_LANE_M

HOLD_S = 3.            # the motorway flag may be gone for that long
START_S = 36.
START_M = 1000.        # from there on Naver has its lane guidance
CHANGE_S = 12.         # one change: 2 s of signal, about 5 s across, and some waiting for a gap
END_S = 5.             # nearer than that a change is not over before the point: better past the exit than across its nose
START_MIN_KPH = 40.
POCKET_M = 500.
SEEN_S = .5            # a lane count for that long the same
SOLID_S = 2.
DASHED_S = 1.
GAP_S = .6             # a line may be not known for that long
MERGE_M = 2500.        # after the entrance or junction (1.2 and 1.7 km on 2026-12-31)
MERGE_WIDE_M = 9.      # the radar's left edge of the road there (12.7 m on 2026-12-31, up to 7.3 m on the ramp): more than one oncoming lane, the
                       # line between which and ours may look white at night
MERGE_WIDE_S = 2.      # it may not be told for that long
MERGE_TIGHT_S = 3.     # and before that it was nearer for so long: a ramp. From a middle lane of the motorway it does not move away like that
MERGE_KPH = 40., 80.   # not slower than that; and so slow the car came round the ramp
RAMP_DOUBLE_S = 5.     # the car's own camera takes a double line for a solid one: no ramp by that so soon after the Jetson saw one
RAMP_M = 300.          # that was within so many metres of it
LANE_M = 400.          # a dashed line to the right for so long: a lane of the road after all, not one for an exit
GUIDE_S = .5           # a band in that lane for that long
GUIDE_GAP_S = 3.       # and out of sight for that long: worn, or cars on it
SECOND_M = 5.5         # the left edge of the road that far: another lane fits in there (in the first lane it was 3 to 4 m, in the second 5 to 7)
SECOND_S = 2.          # as much as a second ago
LANE_MIN_M = 2.5       # lanes are wider than this
KEEP_M = 500.          # so far the car's lane is still the one last known, and the changes since
JOIN_M = 1000.         # after an entrance or junction the lanes of another road join: which one ours becomes only a count tells
EDGE_S = .5
LEFT, STAY, RIGHT = -1, 0, 1
FORKS = {3: LEFT, 4: RIGHT}
MANEUVERS = 1, 2, 3, 4
COLORS = {1: 'pink', 2: 'green'}   # Naver's bits, TMAP's numbers: those the Jetson tells for certain
TYPES = {LEFT: 'highway left', RIGHT: 'highway right', STAY: 'none'}
ANY_LINE_M = 1000.     # so near the exit or fork it does not matter how the white line looks, if there is a lane (the owner's choice, 2026-12-31)
BEHIND_S = 1.          # that lane has to be seen for so long. (A shoulder's line looked double in 8 of 3419 looks, never in three in a row)
ANY_LINE = {side: name + ' any line' for side, name in TYPES.items() if side != STAY}
MERGING = TYPES[LEFT] + ' merging'   # over a double line, or one the Jetson does not know, but never over one it sees as a single solid one


@dataclass(frozen=True)
class Goable:
  """Naver's lane guidance: lanes at the point from the left, pockets on either side of those that are there now, and which lead on."""
  count: int
  left: int
  right: int
  lanes: tuple
  distance: float
  bus: tuple = ()       # lanes for buses left of those, which go the same way: not to be entered, nor left for them


def goable(navi) -> Goable | None:
  """None: no such guidance, or every lane leads on."""
  lane = navi.current if navi is not None else None
  if lane is None or lane.provider != PROVIDER_NAVER or not lane.visible or lane.distance_m < 0 or \
      len(lane.turn_info) != lane.count or len(lane.etc_info) != lane.count:
    return None
  lanes = tuple(i for i, info in enumerate(lane.turn_info, 1) if info >> 8 & 0xff)
  if not lanes or len(lanes) == lane.count:
    return None
  lanes = tuple(i for i in lanes if not lane.etc_info[i - 1] & BUS_ONLY)
  if not lanes:
    return None
  ways, first = lane.turn_info[lanes[0] - 1] >> 8 & 0xff, lanes[0]
  while first > 1 and lane.etc_info[first - 2] & BUS_ONLY and lane.turn_info[first - 2] & ways:
    first -= 1
  pockets = [info >> POCKET_SHIFT & 7 for info in lane.etc_info]
  left = next((i for i, p in enumerate(pockets) if p != POCKET_LEFT), lane.count)
  right = next((i for i, p in enumerate(reversed(pockets[left:])) if p != POCKET_RIGHT), lane.count - left)
  return Goable(lane.count, left, right, lanes, float(lane.distance_m), tuple(range(first, lanes[0])))


def bus_lanes(navi) -> tuple[int, int]:
  """How many lanes for buses there are from the left edge on, and how many lanes in all but the pockets; (0, 0): none, or not told"""
  lane = navi.current if navi is not None else None
  if lane is None or lane.provider != PROVIDER_NAVER or not lane.visible or len(lane.etc_info) != lane.count:
    return 0, 0
  buses = next((i for i, info in enumerate(lane.etc_info) if not info & BUS_ONLY), lane.count)
  return (buses, sum(not info >> POCKET_SHIFT & 7 for info in lane.etc_info)) if buses else (0, 0)


def lane_at_point(go: Goable, index: int, count: int) -> int:
  """The number at the point of the lane that is index from the left now (count lanes now, 0: not known), 0: cannot be told."""
  through = go.count - go.left - go.right
  if not index or count > go.count or 0 < count < through:   # (fewer than go on there: others join before it, on either side)
    return 0
  if not go.left or count == go.count:
    return index if index <= go.count else 0
  return go.left + index if count == through else 0


def lanes_to_go(go: Goable, lane: int) -> int:
  """Lanes to the right (> 0) or left (< 0) up to the nearest one that leads on."""
  return min((n - lane for n in go.lanes), key=lambda n: (abs(n), -n))


def route_color(navi) -> tuple[str, float]:
  """The color of the band that leads along the route ('' none, or not told) and the metres to its point."""
  lane = navi.current if navi is not None else None
  if lane is None or not lane.visible or lane.distance_m < 0:
    return '', 0.
  if lane.provider != PROVIDER_NAVER:
    return COLORS.get(lane.guide_color, ''), float(lane.distance_m)
  go = goable(navi)
  if go is None:
    return '', 0.
  ours = others = 0
  for i, info in enumerate(lane.etc_info, 1):
    if i in go.lanes:
      ours |= info >> COLOR_SHIFT
    else:
      others |= info >> COLOR_SHIFT
  colors = [name for bit, name in COLORS.items() if ours & ~others & bit]
  return (colors[0] if len(colors) == 1 else ''), go.distance


class _Since:
  """For how long something has been so."""
  def __init__(self):
    self.value, self.at = None, 0.

  def __call__(self, value, now):
    if value != self.value:
      self.value, self.at = value, now
    return now - self.at


class _Line(_Since):
  """One of our lane's two lines, and for how long it has been so. Short gaps are left out."""
  def __init__(self):
    super().__init__()
    self.known = -1e9

  def __call__(self, code, now):
    if code != -1:
      self.known = now
    elif self.value is not None and now - self.known < GAP_S:
      code = self.value
    return code, super().__call__(code, now)


class _Beside(_Since):
  """Whether there is a lane on that side: once it has been seen for BEHIND_S, and until it has not been for as long."""
  def __init__(self):
    super().__init__()
    self.there = False

  def __call__(self, seen, now, none=False):
    if super().__call__(seen, now) >= BEHIND_S:
      self.there = seen
    self.there &= not none
    return self.there


class _Guide(_Since):
  """Lanes to the right of ours (0: ours) to the band of the route's color, None: not seen."""
  def __init__(self):
    super().__init__()
    self.known = -1e9

  def __call__(self, color, view, now):
    lanes = [lane for name, lane in view.guides if name == color] if color and view is not None else []
    if not color:
      self.value = None
      return None
    if lanes:
      self.known = now
      return self.value if super().__call__(min(lanes, key=abs), now) >= GUIDE_S else None
    if now - self.known > GUIDE_GAP_S:
      self.value = None
    return self.value if self.value is not None and self.known - self.at >= GUIDE_S else None


class _Number:
  """The car's lane from the left where the Jetson does not tell it for a while: the last one known and the changes since. The car's own
  camera takes the solid line beside an exit lane for the left edge of the road, so it is asked only where nothing else is known, and not
  believed that this is the first lane where there was a dashed line on the left or room for a lane. Neither is what is remembered: on
  2026-12-31 20:45 the car went on as in the first lane for 500 m after a ramp, and wanted to the right."""
  def __init__(self):
    self.value, self.driven, self.second = 0, 0., False

  def forget(self):
    self.value, self.second = 0, False

  def __call__(self, index, estimate, moved, dashed_left, second):
    """second: just now this is not the first lane"""
    self.driven += moved
    if self.driven > KEEP_M or second and self.value == 1:
      self.value = 0
    self.second |= dashed_left
    if index or estimate and self.value in (0, estimate) and not (estimate == 1 and (self.second or second)):
      self.value, self.driven = index or estimate, 0.
    return self.value

  def changed(self, side, over):
    """A lane change has ended, over the line or not"""
    self.value, self.second = max(self.value + side, 0) if self.value and over else 0, side == RIGHT and over


class HighwayAtc:
  def __init__(self):
    self.now, self.until = None, -1.
    self.reset()

  def reset(self):
    self.side, self.why, self.any_line, self.merging, self.near, self.point = STAY, '', False, False, False, 0.
    self.since_join = 0.           # m since the car came onto the motorway or passed a junction
    self.ramp, self.merged, self.slow = False, False, False
    self.outer = False             # to the right there was no lane any more
    self.last = False              # so the lane count said, and nothing has told otherwise since
    self.dashed_right = 0.         # m since it has had a dashed line
    self.pocket = False            # from there the car went into one that opened
    self.last_turn = self.last_go = None
    self.sign = False              # a point of the lane guidance lies behind us
    self.lost_at = None            # since then there is no lane guidance
    self.changing = STAY
    self.over = False              # it is over the line
    self.lane, self.lines, self.guide, self.number, self.edge, self.beside, self.stock = \
      _Since(), (_Line(), _Line()), _Guide(), _Number(), _Since(), (_Beside(), _Beside()), (_Line(), _Line())
    self.double, self.double_at, self.wide_at, self.tight_at, self.tight, self.single, self.close = _Beside(), -1e9, -1e9, -1e9, 0., _Since(), _Since()
    self.second_at, self.far = -1e9, _Since()   # it was not the first lane
    self.barred = False            # the lane to the left is for buses

  def _passed(self, info, distance, v_ego):
    """A fork or turn of the route lies behind us now."""
    last, self.last_turn = self.last_turn, (info, distance) if info in MANEUVERS and distance > 0 else None
    return last is not None and last[1] < max(60., 3. * v_ego) and (self.last_turn is None or info != last[0] or distance > last[1] + 100.)

  def _parted(self, go, v_ego, now):
    """So does a point where only some of the lanes led on: not every exit has a turn_info. Signs before one and the same exit do not count."""
    self.sign = False
    if go is None and self.last_go is not None:   # (for a moment there may be none between two signs)
      self.lost_at = now if self.lost_at is None else self.lost_at
      if now - self.lost_at < GAP_S:
        return False
    self.lost_at = None
    last, self.last_go = self.last_go, go
    self.sign = last is not None and last.distance < max(60., 3. * v_ego) and (go is None or go.distance > last.distance + 100.)
    return self.sign and (go is None or (go.count, go.lanes) != (last.count, last.lanes))

  def update(self, now, v_ego, highway, turn_info, turn_distance, navi, estimate_left, view, lines, changing, edge=None, stock=None, left_edge=None, steering=True):
    """20 Hz. turn_info: xTurnInfo; navi: the lane guidance (lane_index.NaviLaneState); estimate_left: laneEstimate's lane from the
    left; view: road_view.RoadView or None; lines: its lines (left, right): 1 solid, 0 dashed, -1 not known; changing: the side a
    lane change goes to now, twice that once it is over the line; edge: m to the right edge of the road, None: not known, as
    left_edge; stock: the lines by the car's own camera, None: not told; steering: whether we do, or the driver alone. The side to change
    to next: LEFT, STAY, RIGHT."""
    step = min(max(now - self.now, 0.), .5) if self.now is not None else 0.
    self.now = now
    if highway:
      if now >= self.until:
        self.reset()
      self.until = now + HOLD_S
    elif now >= self.until:
      self.reset()
      return self._say(STAY, '')
    self.since_join += v_ego * step
    go = goable(navi)
    if self._passed(turn_info, turn_distance, v_ego) | self._parted(go, v_ego, now):
      self.since_join, self.ramp, self.merged, self.slow, self.outer, self.pocket, self.last = 0., False, False, False, False, False, False
      self.tight = 0.
      self.number.forget()
    elif self.sign:   # the next sign says the same, but lanes may have opened to the right: on 2026-12-31 the fourth of five was the third there
      # (what is known of the edge of the road stays: from the outermost lane only where there is a lane beside after all)
      self.pocket = False
      self.number.forget()
    if self.since_join < RAMP_M and v_ego < MERGE_KPH[1] / 3.6:
      self.slow = True

    (left, left_s), (right, right_s) = (line(code, now) for line, code in zip(self.lines, lines, strict=True))
    # at night the Jetson often does not know: for the ramp and the merging the car's own camera does then (never against the Jetson)
    (cam_left, cam_left_s), (cam_right, _) = (line(code, now) for line, code in zip(self.stock, stock or (-1, -1), strict=True))
    far = self.far(left_edge is not None and left_edge >= SECOND_M, now)
    if changing:
      self.second_at = -1e9
    elif left == 0 and left_s >= DASHED_S or stock is not None and stock[0] == cam_left == 0 and cam_left_s >= DASHED_S or \
        far >= EDGE_S and self.far.value:
      self.second_at = now
    second = now - self.second_at < SECOND_S
    first, last = (view.index == 1, 0 < view.index == view.count) if view is not None else (False, False)
    among = view is not None and 0 < view.index < view.count
    if view is not None and view.index and (second and first or edge is not None and (view.count - view.index) * LANE_MIN_M > edge):
      if self.number.value == view.index:
        self.number.forget()
      view = replace(view, index=0, count=0)      # miscounted: there is a lane to the left, or no room for that many to the right
    index, count = (view.index, view.count) if view is not None else (0, 0)
    if self.lane((index, count), now) < SEEN_S:
      index = count = 0
    self.dashed_right = self.dashed_right + v_ego * step if right == 0 else 0.
    color, to_go = route_color(navi)
    self.point = self._point(turn_info, turn_distance, go.distance if go is not None else to_go)
    self.near = 0. < self.point <= ANY_LINE_M
    if index:
      self.last = index == count
    elif self.dashed_right > LANE_M:
      self.last = False
    by_cam = left == -1 and view is not None and not view.colored[0] and not view.opens[0] and stock is not None and stock[0] == cam_left == 0 and \
      cam_left_s >= BEHIND_S
    if left_edge is not None:
      self.wide_at = now if left_edge >= MERGE_WIDE_M else -1e9
      self.tight += step if left_edge < MERGE_WIDE_M else 0.
      self.tight_at = now if left_edge < MERGE_WIDE_M else self.tight_at
    on_ramp = self.close(left_edge is not None and left_edge < MERGE_WIDE_M, now) >= MERGE_WIDE_S and self.close.value
    double = view is not None and view.double[0]
    if double:
      self.double_at = now
    if self.single(left == 1 and not double, now) >= SOLID_S and self.single.value or \
      left == -1 and cam_left == 1 and cam_left_s >= SOLID_S and now - self.double_at > RAMP_DOUBLE_S:
      self.ramp = True
    # (over a line that is a single solid one now, before the painted island, not even for a moment)
    joins = self.double(double, now, none=view is None or view.colored[0] or view.lines[0] == 1 and not double or now - self.double_at > GAP_S or
                                          now - self.wide_at > MERGE_WIDE_S or self.tight < MERGE_TIGHT_S)
    # once in the outermost lane a double line alone is believed only where the lane for the exit may begin
    seen = [self.near and there for there in self._lanes_beside(view, stock)]
    seen[1] &= not self.last or self.point <= POCKET_M
    narrow = self.edge(edge is not None and edge < NO_LANE_M, now) >= EDGE_S and self.edge.value
    if (changing != 0) != (self.changing != STAY):
      self.beside, self.double = (_Beside(), _Beside()), _Beside()            # now it is about another line
    near_left = self.beside[0](seen[0], now, not self.near or first)
    behind = self.beside[1](seen[1], now, not self.near or last or narrow)
    self._lines_seen(right, right_s, index, count, seen[1], behind)
    self.outer |= narrow
    changing, over = (changing > 0) - (changing < 0), abs(changing) > 1
    if changing != self.changing:   # it begins, or is over: which lane that was is told by the one the car left
      if changing == LEFT:
        self.outer, self.pocket, self.last = False, False, False
        self.merged |= self.side == LEFT or not on_ramp     # (else the driver's, from one lane of the ramp to another)
      elif changing == RIGHT:
        self.pocket, self.tight = self.outer and steering, 0.   # (the driver's lamp alone is no lane)
      if self.changing:
        self.number.changed(self.changing, self.over)
      self.changing, self.guide = changing, _Guide()
    self.over = over
    if not steering:
      self.number.forget()     # the driver changes lanes untold
    here = self.number(0 if changing else index, estimate_left if not changing and self.since_join > JOIN_M else 0, v_ego * step,
                       left == 0 and left_s >= DASHED_S and not changing, second)

    # (with the lane not known: on a road with one lane beside those for buses)
    buses, lanes = bus_lanes(navi)
    self.barred = buses > 0 and 0 < (index or here or lanes) <= buses + 1

    band = self.guide(color if not changing else '', view, now)
    # (to the right not from a lane for buses that goes the same way, nor from one between it and the band)
    if band is not None and to_go > 0 and not (band > 0 and go is not None and 1 in self._staying(go, turn_info, turn_distance)):
      if not band:
        return self._say(STAY, f'on the {color} line')
      if to_go >= END_S * max(v_ego, START_MIN_KPH / 3.6):
        return self._say(RIGHT if band > 0 else LEFT, f'the {color} line, {band:+d}', {LEFT: near_left, RIGHT: behind})
    free = not narrow and (right == 0 and right_s >= DASHED_S or behind or view is not None and view.opens[1])
    route = self._route(v_ego, turn_info, turn_distance, go, here, index, count, free)
    if route is not None:
      return self._say(*route, {LEFT: near_left, RIGHT: behind})
    outer = index == count if index else (right if right != -1 else cam_right) == 1
    # (the Jetson may take the line on the right for another one beside a double one: there either camera will do)
    joins = joins and (outer or not index and cam_right == 1)
    first |= among          # the count of this very moment: a lane of the motorway
    # (with the edge of the road that near a dashed line is one between two lanes of the ramp)
    dashed = outer and (by_cam or left == 0 and left_s >= DASHED_S) and now - self.tight_at > MERGE_WIDE_S
    merge = self._merge(v_ego, turn_info, turn_distance, joins or dashed, first or index == 1)
    self._say(*(merge or (STAY, '')))
    self.merging = self.side == LEFT and (joins or by_cam)
    return self.side

  def _lines_seen(self, right, right_s, index, count, seen, behind):
    if index and index == count or right == 1 and right_s >= SOLID_S and not seen:
      self.outer = True
    elif self.dashed_right > LANE_M:
      self.outer = self.pocket = False
    elif behind:                   # near the exit: a lane is there, whatever the line looks like
      self.outer = False

  @staticmethod
  def _lanes_beside(view, stock):
    """Whether there is a lane to the left and to the right, by the Jetson's lane count. Where that is lost, one solid line may be the edge of
    the road. A double one is none, but to the left yellow ones look white at night: only to the right. Neither is one that the car's own
    camera sees dashed (it takes every double one for solid)."""
    if view is None:
      return False, False
    if view.index:
      return view.index > 1, view.index < view.count
    left, right = stock or (-1, -1)
    return left == 0, right == 0 or view.double[1]

  @staticmethod
  def _point(info, distance, guided):
    """m to the route's exit or fork, 0: not known. Lane guidance alone does not tell, it may be for a point before that one: the farther
    of the two counts"""
    return max(distance, guided) if info in MANEUVERS and distance > 0 else 0.

  def _route(self, v_ego, info, distance, go, here, index, count, free):
    """(side, why), or None: nothing of the route asks for a lane now. free: there is a lane to the right after all, or one opens"""
    v = max(v_ego, START_MIN_KPH / 3.6)
    side = FORKS.get(info, STAY)
    if go is not None and go.distance > 0:
      bus = self._staying(go, info, distance)
      lane = lane_at_point(go, here, count)
      if lane and not index and self.outer and not free and lane < go.count - go.right:
        lane = 0                                    # the outermost lane cannot be that one
      if lane:
        need = STAY if lane in bus else lanes_to_go(go, lane)
      elif go.lanes[0] == 2 and len(go.lanes) > 2:
        return STAY, 'lane not known'               # all but the first one: hardly the car's, and no reason to go all the way to the right
      elif 1 not in go.lanes + bus and go.count in go.lanes:
        need = STAY if self.pocket else RIGHT       # the outermost lane is right in any case. (To the left it may be one for buses)
      elif 1 not in go.lanes + bus and go.count - go.right in go.lanes and go.distance > POCKET_M:
        need = STAY if self.outer else RIGHT        # the last one before the pockets, while there are none yet
      else:
        return STAY, 'lane not known'
      if not need:
        return STAY, 'lane leads on'
      if not self._in_time(go.distance, v, abs(need)):
        return STAY, ''
      if need > 0 and self.outer and (go.distance > POCKET_M or not free):
        return STAY, 'waits for the pocket' if go.right else 'outermost lane'
      return (RIGHT if need > 0 else LEFT), f'lanes {go.lanes} of {go.count} in {go.distance:.0f} m, {need:+d}'
    if side and distance > 0 and self._in_time(distance, v, max(count - index, 1) if side == RIGHT and index else 1):
      if side == RIGHT and not self.pocket and (not self.outer or distance <= POCKET_M):
        return RIGHT, f'exit right in {distance:.0f} m'
      if side == LEFT and index > 2:
        return LEFT, f'fork left in {distance:.0f} m, lane {index}'
      return (STAY, 'outermost lane') if side == RIGHT else None   # (merging goes that way, too)
    return None

  @staticmethod
  def _staying(go, info, distance):
    """The lanes for buses that need not be left: none with the route's exit close behind that point, from there it is far to the right"""
    return () if FORKS.get(info) == RIGHT and 0 < distance < go.distance + POCKET_M else go.bus

  @staticmethod
  def _in_time(distance, v, lanes):
    return END_S * v <= distance <= max(START_M, START_S * v, CHANGE_S * (lanes + 1) * v)

  def _merge(self, v_ego, info, distance, opened, first):
    """Out of the lane that came from an entrance: it ends soon, or is the one for the next exit. opened: the line there tells that one may;
    first: there is no lane to the left, or one to the right"""
    if self.merged or not (self.ramp and self.slow) or self.since_join > MERGE_M or v_ego < MERGE_KPH[0] / 3.6:
      return None
    if not opened or first:
      return None
    if FORKS.get(info) == RIGHT and 0 < distance < START_S * v_ego + POCKET_M:
      return None
    return LEFT, f'merges {self.since_join:.0f} m after the junction'

  @property
  def type(self):
    """carrotMan.atcType for the side asked for last"""
    return MERGING if self.merging else (ANY_LINE if self.any_line else TYPES)[self.side]

  def _say(self, side, why, any_line=None):
    if side == LEFT and self.barred:
      side, why = STAY, 'a lane for buses'
    self.any_line, self.merging = (any_line or {}).get(side, False), False
    if side != self.side:
      cloudlog.info(f"atc_highway: {TYPES[self.side]} -> {TYPES[side]} ({why})")
    self.side, self.why = side, why
    return side
