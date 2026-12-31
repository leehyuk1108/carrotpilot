"""What HLV makes of paint on concrete, of double lines dashed on one side, of the colored bands that lead to an exit, and of posts; by day, in
the dark, and where there is little left of the paint."""
import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks import colors
from openpilot.selfdrive.carrot.road_marks.tests import test_road_marks as roads
from openpilot.selfdrive.carrot.road_marks.tests.test_road_marks import FOCAL, LANE, WHITE, YELLOW, core, drive, hud_marks  # noqa: F401

GREEN, PINK, ORANGE, BLACK = (85, 128, 116), (100, 124, 140), (90, 110, 170), (45, 128, 128)
REDDENED = (215, 124, 235)            # white paint in the light of a brake lamp
SIZE = min(FOCAL)


class Road(roads.Road):
  """Two lanes with a white line on either side of ours, as `right` and `left` say, bands of color along x, and posts"""
  def __init__(self, right='dashed', left='solid', bands=(), posts=(), concrete=False, shade=False, lean=0., red=None):
    super().__init__(SIZE, crosswalk=900., arrow=900.)
    self.shade, self.lean, self.red = shade, lean, red
    self.lines, self.bands, self.posts, self.concrete = ((LANE / 2, left), (-LANE / 2, right), (-1.5 * LANE, 'solid')), bands, posts, concrete

  def picture(self, frame, t, way):
    width, height = self.size
    x, y = self.x + way, self.y
    full = np.tile(np.array([60, 128, 128], np.float32), (width * height, 1))
    ground = 120. if self.concrete else 85.
    color = np.stack([ground + 4 * np.sin(x * 9.1) * np.sin(y * 7.3), np.full(len(x), 127.), np.full(len(x), 128.)], 1)
    white = (175, 128, 128) if self.concrete else WHITE
    if self.red:                                                        # paved so from there to there across
      color[(y > self.red[0]) & (y < self.red[1])] = (72, 121, 143)
    for off, tone in self.bands:
      band = np.abs(y - off - self.lean * (self.x - 17.)) < .28
      color[band] = tone
      color[band & (x % 12 < 1.)] = white                               # the arrow heads in it
    dashed = x % 8 < 3
    for at, kind in self.lines:
      if kind in ('dashedSolid', 'solidDashed'):                        # from left to right
        for sign, solid in ((1, kind == 'solidDashed'), (-1, kind == 'dashedSolid')):
          color[(np.abs(y - at - sign * .15) < .075) & (solid | dashed)] = white
      elif kind == 'black':                                             # white and black by turns, as on concrete
        color[(np.abs(y - at) < .075) & dashed] = white
        color[(np.abs(y - at) < .075) & ~dashed & (x % 8 < 7)] = BLACK
      else:
        color[(np.abs(y - at) < .075) & ((kind != 'dashed') | dashed)] = {'yellow': YELLOW, 'reddened': REDDENED}.get(kind, white)
    if self.shade:                                                      # half as bright, and lit by the blue sky alone
      light = (color[:, 0] - 16) * .55
      color = np.stack([light + 16, *((color[:, n] - 128) * .55 + tint * (light + 7) + 128 for n, tint in ((1, .19), (2, -.19)))], 1)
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


class Night(Road):
  """The same, dark: `lamps` is the color of their light (as U and V by the brightness), and `glow` what shines on the wet road: from where to
  where across, how bright, and its color in the same way. `snow` lies on the lines, in heaps of any length."""
  def __init__(self, *args, lamps=(0., 0.), glow=(), snow=False, **kw):
    super().__init__(*args, **kw)
    self.lamps, self.glow, self.snow = lamps, glow, snow

  def picture(self, frame, t, way):
    width, height = self.size
    shown = super().picture(frame, t, way)
    light = shown.planes[0].reshape(height, width).astype(np.float32)
    u, v = (np.kron(p.reshape(height // 2, width // 2).astype(np.float32) - 128, np.ones((2, 2), np.float32)) for p in shown.planes[1:])
    tint = [(c / (light + 7)).ravel() for c in (u, v)]                   # paint is as colored as by day
    light = (light * .2).ravel()                                         # the road 17, white 38, the bands 17 to 20
    ahead, aside = np.full(light.shape, 1e3), np.full(light.shape, 1e3)
    ahead[self.at], aside[self.at] = self.x, self.y
    for off, _ in self.bands:                                            # headlights come back from them
      light[np.abs(aside - off) < .28] *= 1.4
    if self.snow:
      x = ahead + way
      heap = np.sin(x * .7) + np.sin(x * 1.13 + 2) + np.sin(x * .31 + 1) > .2
      for line, _ in self.lines:
        light[(np.abs(aside - line) < .075)] = 17.
        light[(np.abs(aside - line - .05 * np.sin(x * .9)) < .1) & heap] = 34.
    color = [(c + lamp) * (light + 7) for c, lamp in zip(tint, self.lamps, strict=True)]
    for a, b, bright, (cu, cv) in self.glow:                             # as wide as it is far
      on = (aside > a * ahead / 20) & (aside < b * ahead / 20) & (ahead < 24)
      light[on] += bright
      color[0][on] += cu * bright
      color[1][on] += cv * bright
    full = np.stack([light, *(c + 128 for c in color)], 1).reshape(height, width, 3)
    small = full.reshape(height // 2, 2, width // 2, 2, 3).mean((1, 3))
    planes = tuple(np.ascontiguousarray(p.round().clip(0, 255)).astype(np.uint8).ravel() for p in (full[..., 0], small[..., 1], small[..., 2]))
    return roads.Picture(frame, t, self.size, planes, (width, width // 2, width // 2))


def look(core, *args, dark=False, **kw):  # noqa: F811
  return [answer for _, answer in drive((Night if dark else Road)(*args, **kw), hud_marks.Finder(core), 100)]


def seen(answer, place):
  return next((line['seen'] for line in answer['lines'] if line['place'] == place), False)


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


@pytest.mark.parametrize('lean', [0., -.06], ids=['along', 'away'])
def test_a_band_is_no_line_of_a_lane(core, lean):  # noqa: F811
  """as bright as it is: the lanes would be placed by it"""
  finder = hud_marks.Finder(core)
  drive(Road(bands=((-LANE, (130, 120, 108)),), lean=lean), finder, 60)
  at = [y for y, *_ in finder.marks.road.found]
  assert any(abs(y + LANE / 2) < .25 for y in at) and not any(abs(y + LANE) < .7 for y in at), at


@pytest.mark.parametrize('lean', [0., -.06], ids=['along', 'away'])
def test_the_bands_in_the_shade_of_houses(core, lean):  # noqa: F811
  last = look(core, bands=((0., GREEN), (-LANE, PINK)) if not lean else ((-LANE, PINK),), shade=True, lean=lean)[-1]
  assert {(g['color'], g['lane']) for g in last['guides'] if g['alpha'] > .5} == ({('pink', 1)} if lean else {('green', 0), ('pink', 1)})


@pytest.mark.parametrize('shade', [False, True], ids=['sun', 'shade'])
def test_no_band_where_there_is_none(core, shade):  # noqa: F811
  assert not any(answer['guides'] or answer['leftPosts'] or answer['rightPosts'] for answer in look(core, shade=shade))


@pytest.mark.parametrize('shade', [False, True], ids=['sun', 'shade'])
@pytest.mark.parametrize('red', [(-1.5 * LANE, 1.5 * LANE), (-1.4 * LANE, -.6 * LANE)], ids=['all', 'next'])
def test_red_ground_is_no_band(core, red, shade):  # noqa: F811
  assert not any(answer['guides'] for answer in look(core, red=red, shade=shade))


def test_a_row_of_posts_is_seen_before_each_of_them(core):  # noqa: F811
  said = look(core, posts=[(x, -LANE / 2) for x in np.arange(75., 140., 4.)])
  far = next(n for n, answer in enumerate(said) if answer['rightPosts'])
  near = next((n for n, answer in enumerate(said) if any(p['alpha'] > .3 for p in answer['posts'])), len(said))
  assert far < near and not any(answer['leftPosts'] for answer in said)


@pytest.mark.parametrize('lamps', [(0., 0.), (-.09, 0.)], ids=['white', 'yellow'])
def test_the_bands_in_the_dark(core, lamps):  # noqa: F811
  last = look(core, bands=((0., PINK), (-LANE, GREEN)), dark=True, lamps=lamps)[-1]
  assert {(g['color'], g['lane']) for g in last['guides'] if g['alpha'] > .5} == {('pink', 0), ('green', 1)}


def test_what_shines_on_a_wet_road_is_no_band(core):  # noqa: F811
  lamps_of_a_car = (.4, 1., 9., (-.1, 1.)), (-1., -.4, 9., (-.1, 1.))
  assert not any(answer['guides'] for answer in look(core, dark=True, glow=lamps_of_a_car))
  assert not any(answer['guides'] for answer in look(core, dark=True, glow=[(-.5, .5, 8., (.1, -.8))]))     # a green light


def test_no_color_is_told_under_lamps_of_one_color(core):  # noqa: F811
  assert not any(answer['guides'] for answer in look(core, bands=((0., PINK),), dark=True, lamps=(-.18, .14)))


@pytest.mark.parametrize('lamps', [(0., 0.), (-.06, .02), (-.09, 0.)], ids=['white', 'warm', 'yellow'])
def test_a_yellow_line_is_yellow_and_a_white_one_white_in_the_dark(core, lamps):  # noqa: F811
  answers = look(core, left='yellow', dark=True, lamps=lamps)
  told = [{line['place']: line['color'] for line in answer['lines'] if line['alpha'] > .5} for answer in answers]
  assert told[-1][0] == 'yellow' and told[-1][1] == 'white'
  assert all(said.get(1, 'white') == 'white' and said.get(2, 'white') == 'white' for said in told)


@pytest.mark.parametrize('dark', [False, True], ids=['day', 'dark'])
def test_white_paint_that_a_brake_lamp_shines_on_is_not_yellow(core, dark):  # noqa: F811
  for answer in look(core, left='reddened', dark=dark):
    assert not any(line['color'] == 'yellow' for line in answer['lines'])


class Opening(Road):
  """from `at` m on there is another lane beside ours: the yellow line on the right goes on as white dashes. `sun`: it is low, and what it shines on
  there is yellowish, paint and road alike"""
  def __init__(self, at, sun):
    super().__init__(right='yellow', left='dashed')
    self.opens, self.sun = at, sun

  def picture(self, frame, t, way):
    self.lines = (LANE / 2, 'dashed'), (-LANE / 2, 'yellow')
    before = super().picture(frame, t, way)
    self.lines = (LANE / 2, 'dashed'), (-LANE / 2, 'dashed'), (-1.5 * LANE, 'solid')
    after = super().picture(frame, t, way)
    width, height = self.size
    ahead, aside = np.zeros(width * height), np.full(width * height, 99.)
    ahead[self.at], aside[self.at] = self.x + way, self.y
    there = ahead > self.opens
    planes = [np.where(there, after.planes[0], before.planes[0])]
    small, near = (v.reshape(height, width)[::2, ::2].ravel() for v in (there, there & (np.abs(aside + LANE / 2) < .6)))
    for a, b, more in zip(after.planes[1:], before.planes[1:], (-12, 12), strict=True):
      planes.append(np.where(small, a + near * self.sun * more, b).clip(0, 255).astype(np.uint8))
    return roads.Picture(frame, t, self.size, tuple(np.ascontiguousarray(p) for p in planes), (width, width // 2, width // 2))


@pytest.mark.parametrize('sun', [False, True], ids=['high', 'low'])
def test_a_yellow_line_that_goes_on_as_white_dashes_is_white_soon(core, sun):  # noqa: F811
  said = drive(Opening(30., sun), hud_marks.Finder(core), 130)
  told = [(way, next((line['color'] for line in answer['lines'] if line['place'] == 1 and line['alpha'] > .5), None)) for way, answer in said]
  assert {color for way, color in told if 15 < way < 22} == {'yellow'}
  assert {color for way, color in told if way > 42} == {'white'}


@pytest.mark.parametrize('ground', [0., 6., 14.])
def test_the_light_does_not_gild_white_paint(ground):
  """hue is V less U: lamps color white paint as they color the road, the more the brighter it is"""
  def told(yellow, light=60., dark=17.):
    much, bright = colors.gilded(ground * (light + 8) / (dark + 8) * .85 + yellow * light, light, ground, dark)
    return much / bright
  assert told(0.) < .2 < .45 < told(.35)


def test_a_bluish_road_does_not_make_grey_paint_yellow():
  """The light of the paint and that of the road need not be the same. No road was as blue as that in 3260 looks at night (2026-12-30)."""
  much, bright = colors.gilded(0., 44., -6., 15.)
  assert much / bright < .1


def test_dashes_in_the_dark(core):  # noqa: F811
  last = look(core, dark=True)[-1]
  assert style(last, 1) == 'dashed' and seen(last, 1) and style(last, 0) == 'solid' and seen(last, 0)


def test_heaps_of_snow_on_a_line_are_no_dashes(core):  # noqa: F811
  for answer in look(core, right='solid', dark=True, snow=True):
    assert not any(seen(answer, k) and style(answer, k) == 'dashed' for k in (0, 1))
