"""Populate the selected Jetlink model's float32 payload for one camera frame."""
import numpy as np


def finite(values):
  """np.isfinite(values).all() in less than half of the time. A NaN makes itself the least and the greatest, and is above and below nothing."""
  return values.size == 0 or bool(values.min() > -np.inf and values.max() < np.inf)


def accepted(name, value):
  """What the driver's map or guidance is to the model, as float32. Raises ValueError for anything else."""
  value = np.asarray(value)
  shapes = ((256, 256), (1, 1, 256, 256)) if name == 'nav_map' else ((47,), (1, 47))
  if value.shape not in shapes or value.dtype.kind not in 'iuf':
    raise ValueError(f'Invalid Jetlink {name} input')
  low, high = value.min(), value.max()  # once for all there is to know, with every camera frame
  if not (low > -np.inf and high < np.inf):
    raise ValueError(f'Invalid Jetlink {name} input')
  if name == 'nav_map' and (low < 0 or high > 255):
    raise ValueError('Jetlink map pixels must remain in 0..255')
  with np.errstate(over='ignore'):
    single = value.astype(np.float32, copy=False)
  if single is not value and not finite(single):
    raise ValueError(f'Invalid Jetlink {name} float32 input')
  return single


def fill_inputs(views, inputs, prev_desire, forget=False, wait=False):
  """forget: what was asked for until now. Only for an engine that can (orin.can_forget), to which the first desire says it.
  wait: what is asked for from now on is said with the first frame without this, if it still is."""
  desire = inputs['desire_pulse'].copy()
  desire[0] = 0
  if wait:
    desire = np.minimum(desire, prev_desire)
  views['desire'][:] = np.where(desire - prev_desire > .99, desire, 0)
  views['desire'][0] = forget
  prev_desire[:] = desire
  for name in ('traffic_convention', 'action_t'):
    views[name][:] = inputs[name]
  # MapInput omits expired/missing route inputs. Clear every frame, including
  # the first frame after a join, so a previous turn/map never persists.
  for name in ('nav_map', 'navigation'):
    if name not in views:
      continue
    try:
      # RL nav takes float32 pixels in 0..255; its graph divides by 255.
      views[name][...] = accepted(name, inputs[name]) if name in inputs else 0
    except ValueError:
      views[name].fill(0)
      raise
