"""What HLV makes of paint on concrete, of double lines dashed on one side, of the colored bands that lead to an exit, and of posts."""
import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks.tests import test_road_marks as roads
from openpilot.selfdrive.carrot.road_marks.tests.test_road_marks import FOCAL, LANE, WHITE, core, drive, hud_marks  # noqa: F401

GREEN, PINK, ORANGE, BLACK = (85, 128, 116), (100, 124, 140), (90, 110, 170), (45, 128, 128)
SIZE = min(FOCAL)


class Road(roads.Road):
  """Two lanes with a white line on either side of ours, as `right` and `left` say, bands of color along x, and posts"""
  def __init__(self, right='dashed', left='solid', bands=(), posts=(), concrete=False):
    super().__init__(SIZE, crosswalk=900., arrow=900.)
    self.lines, self.bands, self.posts, self.concrete = ((LANE / 2, left), (-LANE / 2, right), (-1.5 * LANE, 'solid')), bands, posts, concrete

  def picture(self, frame, t, way):
    width, height = self.size
    x, y = self.x + way, self.y
    full = np.tile(np.array([60, 128, 128], np.float32), (width * height, 1))
    ground = 120. if self.concrete else 85.
    color = np.stack([ground + 4 * np.sin(x * 9.1) * np.sin(y * 7.3), np.full(len(x), 127.), np.full(len(x), 128.)], 1)
    white = (175, 128, 128) if self.concrete else WHITE
    for off, tone in self.bands:
      color[np.abs(y - off) < .28] = tone
      color[(np.abs(y - off) < .28) & (x % 12 < 1.)] = white            # the arrow heads in it
    dashed = x % 8 < 3
    for at, kind in self.lines:
      if kind in ('dashedSolid', 'solidDashed'):                        # from left to right
        for sign, solid in ((1, kind == 'solidDashed'), (-1, kind == 'dashedSolid')):
          color[(np.abs(y - at - sign * .15) < .075) & (solid | dashed)] = white
      elif kind == 'black':                                             # white and black by turns, as on concrete
        color[(np.abs(y - at) < .075) & dashed] = white
        color[(np.abs(y - at) < .075) & ~dashed & (x % 8 < 7)] = BLACK
      else:
        color[(np.abs(y - at) < .075) & ((kind == 'solid') | dashed)] = white
    full[self.at] = color
    full = full.reshape(height, width, 3)
    for px, py in sorted(self.posts, reverse=True):
      if px - way > 3.:
        foot, top = (self.view @ np.array([px - way, py, z, 1.]) for z in (0., .75))
        wide = max(FOCAL[self.size] * .05 / foot[2], .5)
        u, v0, v1 = foot[0] / foot[2], top[1] / top[2], foot[1] / foot[2]
        full[max(round(v0), 0):max(round(v1), 0), max(round(u - wide), 0):max(round(u + wide), 0) + 1] = ORANGE
    small = full.reshape(height // 2, 2, width // 2, 2, 3).mean((1, 3))
    planes = tuple(np.ascontiguousarray(p).astype(np.uint8).ravel() for p in (full[..., 0], small[..., 1], small[..., 2]))
    return roads.Picture(frame, t, self.size, planes, (width, width // 2, width // 2))


def look(core, *args, **kw):  # noqa: F811
  return [answer for _, answer in drive(Road(*args, **kw), hud_marks.Finder(core), 100)]


def style(answer, place):
  return next((line['style'] for line in answer['lines'] if line['place'] == place and line['alpha'] > .5), None)


@pytest.mark.parametrize('kind', ['dashedSolid', 'solidDashed'])
def test_a_double_line_dashed_on_one_side(core, kind):  # noqa: F811
  last = look(core, right=kind)[-1]
  assert style(last, 1) == kind and style(last, 0) == 'solid'


def test_white_and_black_by_turns_is_a_dashed_line(core):  # noqa: F811
  last = look(core, right='black', concrete=True)[-1]
  assert style(last, 1) == 'dashed' and style(last, 0) == 'solid'


def test_the_colored_bands_and_the_lanes_they_are_in(core):  # noqa: F811
  last = look(core, bands=((0., GREEN), (-LANE, PINK)))[-1]
  assert {(g['color'], g['lane']) for g in last['guides'] if g['alpha'] > .5} == {('green', 0), ('pink', 1)}
  assert next(g['y'] for g in last['guides'] if g['color'] == 'pink') == pytest.approx(LANE, abs=.25)
  assert (style(last, 1), last['leftPosts'], last['rightPosts']) == ('dashed', False, False)


def test_no_band_where_there_is_none(core):  # noqa: F811
  assert not any(answer['guides'] or answer['leftPosts'] or answer['rightPosts'] for answer in look(core))


def test_a_row_of_posts_is_seen_before_each_of_them(core):  # noqa: F811
  said = look(core, posts=[(x, -LANE / 2) for x in np.arange(75., 140., 4.)])
  far = next(n for n, answer in enumerate(said) if answer['rightPosts'])
  near = next((n for n, answer in enumerate(said) if any(p['alpha'] > .3 for p in answer['posts'])), len(said))
  assert far < near and not any(answer['leftPosts'] for answer in said)
