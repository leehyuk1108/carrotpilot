"""Which strokes come at even steps, as only those of a dashed line do."""
import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks import dashes

AT = np.arange(dashes.FROM, dashes.TO, dashes.STEP)
SEEN = np.ones(len(AT), bool)
STILL = np.zeros(len(AT))


def strokes(step, long, begin=0., strong=.6):
  return np.where((AT - begin) % step < long, strong, 0.)


@pytest.mark.parametrize('step, long', [(8., 3.), (13., 5.), (20., 10.), (7., 3.), (18., 8.)])
@pytest.mark.parametrize('begin', [0., 2.5, 6.])
@pytest.mark.parametrize('strong', [.6, .12])
def test_even_strokes(step, long, begin, strong):
  assert dashes.even(strokes(step, long, begin, strong), STILL, SEEN) >= 3


def test_worn_ones_are_told_from_the_grain_of_the_road():
  grain = .02 + .02 * np.sin(AT * 5.1)
  assert dashes.even(strokes(8., 3., strong=.09) + grain, STILL, SEEN) >= 3
  assert dashes.even(grain, STILL, SEEN) <= 0 and dashes.even(strokes(8., 3., strong=.03), STILL, SEEN) <= 0


def test_one_of_them_may_be_missing():
  top = strokes(8., 3.)
  top[(AT > -1) & (AT < 4)] = 0.
  assert dashes.even(top, STILL, SEEN) >= 3


@pytest.mark.parametrize('top', [np.full(len(AT), .5), np.where(AT % 8 < 7.2, .5, 0.), np.where((AT > 3) & (AT < 6), .5, 0.), np.zeros(len(AT))],
                         ids=['solid', 'hardly any gaps', 'one', 'nothing'])
def test_what_is_not_dashed(top):
  assert dashes.even(top, STILL, SEEN) <= 0


def test_a_solid_line_goes_on_from_there():
  assert dashes.even(np.where(AT > 8, .6, strokes(8., 3.)), STILL, SEEN) < 0


def test_they_are_one_behind_the_other():
  assert dashes.even(strokes(8., 3.), np.where((AT // 8) % 2, .3, -.3), SEEN) <= 0


def test_pieces_of_any_length_anywhere():
  random, wrong = np.random.default_rng(1), 0
  for _ in range(300):
    top, at = np.zeros(len(AT)), 0
    while at < len(AT):
      a = at + int(random.uniform(1, 9) / dashes.STEP)
      b = a + int(random.uniform(1, 9) / dashes.STEP)
      top[a:b], at = random.uniform(.1, .6), b
    wrong += dashes.even(top, STILL, SEEN) > 0
  assert wrong < 45                                                      # one look; it takes some more


def test_where_the_road_was_not_seen():
  assert not dashes.even(strokes(8., 3.), STILL, AT > 20)


def test_it_takes_more_than_one_look_and_is_not_for_ever():
  told = dashes.Dashes()
  for gone in (0., .2, .5, 3.):                                          # standing still tells nothing new
    told.look(gone, True)
  assert not told.sure(3.)
  told.look(6., True)
  told.look(9., False)
  assert told.sure(9.) and not told.sure(9. + dashes.STILL_M)
  told.look(70., True)
  told.forget()
  assert not told.sure(70.) and told.looks == []


def test_a_solid_line_ends_it():
  told = dashes.Dashes()
  for gone in (0., 3., 6., 9.):
    told.look(gone, 5)
  assert told.sure(9.)
  told.look(12., -1)
  assert told.sure(12.)                                                  # one look may be wrong
  told.look(15., -1)
  assert not told.sure(15.)
