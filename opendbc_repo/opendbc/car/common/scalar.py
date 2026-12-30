"""Scalar fast paths that return exactly what the matching NumPy call returns.

np.clip and np.interp cost about 1-2 us per scalar call in their Python wrappers. That adds up in
the 100 Hz control loop on the device, where Python runs many times slower than on a desktop.
"""
import numpy as np

try:
  # The compiled routine np.interp calls after its wrapper checks. Same C code, so same results.
  from numpy._core.multiarray import interp as _compiled_interp
except ImportError:  # pragma: no cover - fall back to the public wrapper on other NumPy layouts
  _compiled_interp = None

_INT_LIMIT = 2 ** 53  # ints at or beyond this go through NumPy's int64 rules, which differ (overflow, signed zero)


def clip_float(value: float, lower: float, upper: float) -> float:
  # Match float(np.clip(...)) for float inputs, including NaN, reversed bounds
  # and signed zero. Array and integer clip operations keep their NumPy path.
  if value != value:
    return float(value)
  if lower != lower:
    return float(lower)
  if upper != upper or lower > upper:
    return float(upper)
  return float(lower if value < lower else upper if value > upper else value)


_FLOATS = frozenset((float, np.float64))
_INTS = frozenset((int, bool))


def _plain(v) -> bool:
  # Exactly a Python/NumPy float64 or a Python int small enough to clip exactly as a float64. Subclasses could
  # redefine comparisons, and NaN is excluded because NumPy decides which NaN (and its sign) comes back.
  t = type(v)
  if t in _FLOATS:
    return v == v
  return t in _INTS and -_INT_LIMIT < v < _INT_LIMIT


def clip_scalar(value, lower, upper) -> float:
  # float(np.clip(value, lower, upper)). Plain finite-or-infinite float/int inputs use clip_float; anything else
  # (NaN, huge ints, np.float32, np.int64, arrays, ...) keeps the NumPy path.
  if _plain(value) and _plain(lower) and _plain(upper):
    return clip_float(value, lower, upper)
  return float(np.clip(value, lower, upper))


def interp_float(x, xp, fp) -> float:
  # float(np.interp(x, xp, fp)) for a scalar x and real-valued fp. NumPy's compiled interp may use a
  # fused multiply-add, so this calls it rather than re-deriving the formula in Python. Pass module-level
  # float64 arrays for constant tables to also skip the per-call list conversion.
  if _compiled_interp is None:
    return float(np.interp(x, xp, fp))
  return float(_compiled_interp(x, xp, fp, None, None))
