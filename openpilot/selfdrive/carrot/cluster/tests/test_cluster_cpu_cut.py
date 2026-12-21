"""The CPU cuts of 2026-12-21 must give the same results as the code they replaced."""
import copy
import math
import pickle
import random
import sys
from dataclasses import FrozenInstanceError, replace
from pathlib import Path

import pytest

# The cluster modules import each other by bare name (cluster_run.py puts their folder on sys.path).
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cluster_layout2 import LINE_GRID_M, lateral_at, line_on_grid  # noqa: E402
from cluster_models import ModelPathPoint  # noqa: E402


def _same(a, b):
  return a == b and math.copysign(1.0, a) == math.copysign(1.0, b) if not (math.isnan(a) or math.isnan(b)) \
    else math.isnan(a) and math.isnan(b)


def test_line_on_grid_matches_lateral_at_for_every_grid_distance():
  rng = random.Random(21)
  specials = [0.0, -0.0, math.inf, -math.inf, math.nan, 1e-7]
  for _ in range(4000):
    count = rng.randrange(1, 12)
    forwards = sorted(rng.uniform(-10.0, 120.0) for _ in range(count))
    if rng.random() < 0.3:
      rng.shuffle(forwards)
    if rng.random() < 0.2:
      forwards[rng.randrange(count)] = rng.choice(specials)
    if rng.random() < 0.2 and count > 1:
      forwards[1] = forwards[0]
    laterals = [rng.choice(specials) if rng.random() < 0.1 else rng.uniform(-6.0, 6.0) for _ in range(count)]
    points = tuple(ModelPathPoint(f, l) for f, l in zip(forwards, laterals, strict=True))
    expected = [lateral_at(points, x) for x in LINE_GRID_M]
    got = line_on_grid(points)
    assert len(got) == len(expected)
    assert all(_same(g, e) for g, e in zip(got, expected, strict=True)), (points, got, expected)
  assert line_on_grid(()) is None


def test_fast_model_path_point_init_behaves_like_the_dataclass():
  point = ModelPathPoint(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0)
  keyword = ModelPathPoint(forward_m=1.0, lateral_m=2.0)
  assert keyword == ModelPathPoint(1.0, 2.0) and hash(keyword) == hash(ModelPathPoint(1.0, 2.0))
  assert replace(point, lateral_m=9.0).lateral_m == 9.0
  assert pickle.loads(pickle.dumps(point)) == point and copy.copy(point) == point
  with pytest.raises(FrozenInstanceError):
    point.forward_m = 0.0
  with pytest.raises(TypeError):
    ModelPathPoint(1.0)
  with pytest.raises(TypeError):
    ModelPathPoint(*range(8))
