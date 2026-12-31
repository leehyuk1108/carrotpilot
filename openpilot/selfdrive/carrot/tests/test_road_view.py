from types import SimpleNamespace

from openpilot.selfdrive.carrot.road_view import RoadView, road_view

NOW = 100_000_000_000


def line(place, style='dashed', color='white', begin=0., seen=True, alpha=1.):
  return SimpleNamespace(place=place, style=style, color=color, begin=begin, end=80., seen=seen, alpha=alpha)


def marks(*lines, index=0, count=0, at=NOW, posts=(), center=(0., 0., 80., 0.), far=(False, False),
          guides=()):
  return SimpleNamespace(timestampEof=at, lines=list(lines), posts=list(posts), center=list(center), laneWidth=3.4, laneIndex=index, laneCount=count,
                         leftPosts=far[0], rightPosts=far[1], guides=list(guides))


def test_only_a_fresh_picture():
  assert road_view(None, NOW) is None and road_view(marks(at=0), NOW) is None
  assert road_view(marks(at=NOW - 300_000_000), NOW) is not None
  assert road_view(marks(at=NOW - 700_000_000), NOW) is None
  assert road_view(marks(at=NOW + 50_000_000), NOW) is not None    # a frame ahead of the model's
  assert road_view(marks(at=NOW + 5_000_000_000), NOW) is None


def test_the_lane():
  assert road_view(marks(index=2, count=3), NOW) == RoadView(2, 3)
  assert road_view(marks(index=0, count=3), NOW).count == 0        # not sure
  assert road_view(marks(index=4, count=3), NOW).index == 0


def test_the_lines_from_our_side():
  lines = lambda *lines: road_view(marks(*lines), NOW).lines
  assert lines() == (-1, -1)
  assert lines(line(0), line(1)) == (0, 0)
  assert lines(line(0, 'solid'), line(1)) == (1, 0)
  assert lines(line(0, color='yellow'), line(1, color='blue')) == (1, 1)
  assert lines(line(0, seen=False), line(1, 'solid', seen=False)) == (-1, -1)   # only guessed
  assert lines(line(0, alpha=.1)) == (-1, -1)
  assert lines(line(2, 'solid'), line(-1, 'solid')) == (-1, -1)                 # other lanes' lines
  # of a double line ours is the one on our side: dashed there, the car may go over it, as out of a pocket lane or into one
  assert lines(line(0, 'dashedSolid'), line(1, 'dashedSolid')) == (1, 0)
  assert lines(line(0, 'solidDashed'), line(1, 'solidDashed')) == (0, 1)
  assert lines(line(0, 'doubleSolid'), line(1, 'doubleSolid')) == (1, 1)


def test_a_lane_that_opens():
  view = road_view(marks(line(1, 'solid', begin=25.)), NOW)
  assert view.opens == (False, True) and view.lines == (-1, -1)
  assert road_view(marks(line(1, begin=60.)), NOW).opens == (False, False)


def test_posts_in_the_way():
  def posts(x, y, alpha=1., **kw):
    return road_view(marks(posts=[SimpleNamespace(x=x, y=y, alpha=alpha)], **kw), NOW).posts
  assert road_view(marks(), NOW).posts == (False, False)
  assert posts(20., 1.7) == (False, True) and posts(20., -1.7) == (True, False)   # on the lines of our lane
  assert posts(20., 3.4) == (False, True)                                         # in the lane beside
  assert posts(20., 5.1) == (False, False) and posts(20., 0.) == (False, False)   # on its far line; right before us
  assert posts(20., 1.7, alpha=.1) == (False, False)
  assert posts(-2., 1.7) == (False, True) and posts(-10., 1.7) == (False, False)  # beside the car, and behind it
  assert road_view(marks(far=(True, False)), NOW).posts == (True, False)            # a row that begins farther on
  assert posts(20., 1.7, far=(True, False)) == (True, True)
  assert posts(30., 6.7, center=(0., 0., 30., 5.)) == (False, True)               # the road bends to the right
  assert posts(30., 1.7, center=(0., 0., 30., 5.)) == (True, False)


def test_the_guide_colors():
  guide = lambda color, lane, alpha=1.: SimpleNamespace(color=color, lane=lane, alpha=alpha)
  assert road_view(marks(), NOW).guides == ()
  assert road_view(marks(guides=[guide('green', 0), guide('pink', 1), guide('pink', -1, .2)]), NOW).guides == (('green', 0), ('pink', 1))


def test_a_lane_behind_the_line():
  behind = lambda *lines, **kw: road_view(marks(*lines, **kw), NOW).behind
  assert behind(line(0, 'solid'), line(1, 'solid')) == (False, False)                          # the shoulder, for all we know
  assert behind(line(0, 'solid'), line(1, 'solid'), index=2, count=3) == (True, True)
  assert behind(line(0, 'solid'), line(1, 'solid'), index=1, count=3) == (False, True)
  assert behind(line(0, 'solid'), line(1, 'solid'), index=3, count=3) == (True, False)
  for double in ('doubleSolid', 'solidDashed', 'dashedSolid'):
    assert behind(line(0, double), line(1, double)) == (False, True)                           # a yellow one at night, on the left
    assert behind(line(0, double), line(1, double), index=3, count=3) == (True, False)         # the count says: the edge of the road
    assert behind(line(0, double), line(1, double), index=1, count=3) == (False, True)
  for color in ('yellow', 'blue'):
    assert behind(line(0, 'solid', color), line(1, 'doubleSolid', color), index=2, count=3) == (False, False)
  assert behind(line(0, 'solid', seen=False), line(1, 'solid', alpha=.1), index=2, count=3) == (False, False)
  assert behind(line(1, 'solid', begin=25.), index=2, count=3) == (False, False)               # a line that only begins ahead
