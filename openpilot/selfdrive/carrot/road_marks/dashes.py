"""Whether a line is a dashed one, by what only a dashed one has: strokes one after the other at even steps, all at the same place across.

How strong the paint looks tells less. Worn, on a wet road or at night it hardly differs from the road, and a solid line under snow or
slush shows in pieces that look like strokes. Those are of any length, anywhere.
"""
import numpy as np

STEP = .2                                 # along the line, from .. to ..: three strokes on a motorway take 50 m
FROM, TO = -24., 42.
ACROSS = np.arange(-.44, .45, .08)
# m from one stroke to the next, as painted in Korea: 3 + 5 in towns, 5 + 8 on other roads, 10 + 10 on motorways. The picture's metre is
# up to an eighth longer than a real one (marks.scale)
EVEN = (6.4, 8.7), (10.4, 13.8), (16., 21.)
FAINT = .05                               # weaker than that anything may be paint
SHARE = .18, .74                          # of the step that is painted
OFF, MOST = .12, .8                       # of the step: so far from its place may a stroke be. And of all the paint, so much has to be in them
LONGER, STRONG = 13., .3                  # m: no stroke is, where the paint is not that faint
STILL_M, TIMES = 100., 3                  # it takes so many looks at new places within so many metres


def even(top, place, seen):
  """how many strokes on end are at even steps, up to at least some metres ahead of the car (0: not enough of them, -1: it is solid there).
  top, place: how strong the paint is and where across (m), every STEP from FROM on; seen: whether the road was seen there"""
  use = np.flatnonzero(seen)
  if len(use) < 25 / STEP:
    return 0
  a, b = use[0], use[-1] + 1
  t, place = np.where(seen[a:b], top[a:b], 0.), place[a:b]
  smooth = np.convolve(t, np.ones(5) / 5, 'same')
  high = float(np.percentile(smooth, 85))
  if high < FAINT:
    return 0
  edge = np.flatnonzero(np.diff(np.concatenate([[0], (smooth > .45 * high).astype(int), [0]]))).reshape(-1, 2)
  runs = []
  for p, q in edge:                       # what is less than a metre apart is one stroke, and a shorter one is none
    if runs and p - runs[-1][1] < 1 / STEP:
      runs[-1][1] = q
    else:
      runs.append([p, q])
  runs = np.array([r for r in runs if r[1] - r[0] >= 1 / STEP]).reshape(-1, 2)
  long, middle, ends = (runs[:, 1] - runs[:, 0]) * STEP, runs.mean(1) * STEP, (runs[:, 1] + a) * STEP + FROM
  across = np.array([np.average(place[p:q], weights=t[p:q] + 1e-3) for p, q in runs])
  gap, straight = np.diff(middle), np.abs(np.diff(across)) < .16
  if high > STRONG and long[ends > 3].max(initial=0) > LONGER:
    return -1
  best = 0
  for step in {round(float(g) / n, 1) for g in gap for n in (1, 2)}:
    if not any(lo <= step <= hi for lo, hi in EVEN):
      continue
    n = np.round(gap / step)              # one of them may be hidden or worn off
    fits = (n >= 1) & (n <= 2) & (np.abs(gap - n * step) < OFF * step) & straight
    good = (long > SHARE[0] * step) & (long < SHARE[1] * step)
    fits &= good[1:] & good[:-1]
    i = 0
    while i < len(gap):
      j = i
      while j < len(gap) and fits[j]:
        j += 1
      count = j - i + 1                   # what is behind the first of them may be another line
      if count > max(best, 3 if step < 9 else 2) and count > .7 * (n[i:j].sum() + 1) and ends[j] > 6 and long[i:j + 1].sum() > MOST * long[i:].sum():
        best = count
      i = max(j, i + 1)
  return best


class Dashes:
  """what the looks at one line told"""
  def __init__(self):
    self.looks = []                       # how far the car had come at those that said so

  def forget(self):
    self.looks = []

  def look(self, gone, strokes):
    if strokes < 0:
      del self.looks[-1:]
    elif strokes and (not self.looks or gone - self.looks[-1] > 1.):
      self.looks.append(gone)

  def sure(self, gone):
    self.looks = [g for g in self.looks if gone - g < STILL_M]
    return len(self.looks) >= TIMES
