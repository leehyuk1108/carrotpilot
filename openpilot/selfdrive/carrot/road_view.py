"""What AutoTurnControl 4 needs of the Jetson's roadMarks (tools/jetlink/hud_marks.py): the car's lane, what its two lines are, a lane that
opens beside it, and posts on the way there.

Its lane changes go by these lines alone (the owner's choice, 2026-12-29): the car's own camera calls many dashed ones solid, and has no
word for a line that is dashed on one side and solid on the other. So without a Jetson, with one that is late, or over a line it has not
seen, there is none.
"""
from dataclasses import dataclass

import numpy as np

FRESH_NS = 600_000_000   # the picture it was made from, against the one asked about (10 Hz, 0.1-0.3 s on the way)
AHEAD_M = 45.            # a lane that opens is seen up to 40 m ahead
NO_LANE_M = 4.6          # the edge of the road that near our middle: no lane fits in there. Where the driver went over (2026-12-16, 31 times) it
                         # was 4.8 m or farther
LEFT, RIGHT = 0, 1
UNKNOWN, DASHED, SOLID = -1, 0, 1


@dataclass(frozen=True)
class RoadView:
  index: int = 0                 # the car's lane, 1: the leftmost, 0: not sure
  count: int = 0
  lines: tuple = (UNKNOWN, UNKNOWN)   # as they are from our side: dashed, or solid (also: yellow, blue) and not to be crossed
  opens: tuple = (False, False)  # a lane begins there, a few metres ahead
  posts: tuple = (False, False)  # delineators or bollards stand on that line or in the lane behind it, or a row of them begins there farther on
  behind: tuple = (False, False) # that line is white and there is a lane behind it, however it is painted: no edge of the road
  guides: tuple = ()             # the colored bands in the lanes beside us and in ours: (color, lanes to the right of ours)


def _line(line, side) -> int:
  style, color = str(line.style), str(line.color)
  if not line.seen:              # style and color are only assumed
    return UNKNOWN
  # of two lines the nearer one is ours; styles are told from left to right
  ours = {'solidDashed': ('dashed', 'solid'), 'dashedSolid': ('solid', 'dashed'), 'doubleSolid': ('solid', 'solid')}.get(style, (style, style))[side]
  return DASHED if color == 'white' and ours == 'dashed' else SOLID


def _behind(line, side, index, count) -> bool:
  """Whether there is a lane behind that white line, as the lanes are counted. Where they are not, one solid line may be the edge of the road,
  with the shoulder behind it. Two side by side are none, but to the left yellow ones look white at night: only to the right."""
  if not line.seen or str(line.color) != 'white':
    return False
  if index:
    return index > 1 if side == LEFT else index < count
  return side == RIGHT and str(line.style) in ('doubleSolid', 'solidDashed', 'dashedSolid')


def _posts(marks) -> tuple:
  far = marks.leftPosts, marks.rightPosts
  posts = [(p.x, p.y) for p in marks.posts if p.alpha >= .3 and p.x > -5.]
  if not posts:
    return far
  x, y = np.array(posts).T
  center, width = np.array(marks.center).reshape(-1, 2), marks.laneWidth or 3.3
  off = y - np.interp(x, center[:, 0], center[:, 1]) if len(center) else y
  # up to those on the far line of the next lane, which are in nobody's way
  return tuple(bool(row or ((width / 2 - 1. < sign * off) & (sign * off < 1.5 * width - .8)).any()) for row, sign in zip(far, (-1, 1), strict=True))


def road_edges(car_state) -> tuple:
  """m from our middle to the left and right edge of the road, by the car's radar: day and night, rain or not. None: not known."""
  road = getattr(car_state, 'laneContext', None)
  if not getattr(road, 'valid', False):
    return None, None
  left, right = (road.leftRoadEdgeM if road.leftRoadEdgeValid else -1.), (-road.rightRoadEdgeM if road.rightRoadEdgeValid else -1.)
  return left if left > 0 else None, right if right > 0 else None


def road_view(marks, now_ns) -> RoadView | None:
  """marks: a roadMarks message; now_ns: the camera time (modelV2.timestampEof) it is wanted for. None: too old, or none."""
  try:
    if marks is None or not marks.timestampEof or not 0 <= now_ns - marks.timestampEof + FRESH_NS // 6 < FRESH_NS:
      return None
    lines, opens, behind = [UNKNOWN, UNKNOWN], [False, False], [False, False]
    sure = 0 < marks.laneIndex <= marks.laneCount
    index, count = (marks.laneIndex, marks.laneCount) if sure else (0, 0)
    for line in marks.lines:
      side = line.place   # 0: the left line of our lane, 1: the right one
      if side not in (LEFT, RIGHT) or line.alpha < .3:
        continue
      opens[side] = 0. < line.begin < AHEAD_M
      lines[side] = UNKNOWN if opens[side] else _line(line, side)
      behind[side] = not opens[side] and _behind(line, side, index, count)
    return RoadView(index, count, tuple(lines), tuple(opens), _posts(marks), tuple(behind),
                    tuple((str(g.color), g.lane) for g in marks.guides if g.alpha >= .5))
  except (AttributeError, TypeError, ValueError):
    return None
