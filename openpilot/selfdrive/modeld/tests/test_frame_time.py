"""What was made faster in a camera frame's way through modeld must come to the same numbers as before (docs/jetlink_40ms_20261229.md)."""
import gc
from types import SimpleNamespace as NS
import weakref

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_driving_model_data, fill_model_msg
from openpilot.selfdrive.modeld.jetlink import model
from openpilot.selfdrive.modeld.jetlink.inputs import fill_inputs, finite


@pytest.mark.parametrize('bad', [None, np.nan, np.inf, -np.inf])
@pytest.mark.parametrize('size', [0, 1, 47, 65595])
def test_finite_is_what_numpy_says(bad, size):
  for place in {0, size // 2, size - 1} if size else {0}:
    values = np.linspace(-1e38, 1e38, size, dtype=np.float32)
    if bad is not None and size:
      values[place] = bad
    assert finite(values) is bool(np.isfinite(values).all())


def before(views, inputs):
  """The map and the guidance as fill_inputs() had them until 2026-12-29."""
  for name in ('nav_map', 'navigation'):
    views[name].fill(0)
    if name in inputs:
      value = np.asarray(inputs[name])
      accepted = ((256, 256), (1, 1, 256, 256)) if name == 'nav_map' else ((47,), (1, 47))
      if value.shape not in accepted or value.dtype.kind not in 'iuf' or not np.isfinite(value).all():
        raise ValueError(f'Invalid Jetlink {name} input')
      if name == 'nav_map' and (np.any(value < 0) or np.any(value > 255)):
        raise ValueError('Jetlink map pixels must remain in 0..255')
      with np.errstate(over='ignore'):
        value = value.astype(np.float32, copy=False)
      if not np.isfinite(value).all():
        raise ValueError(f'Invalid Jetlink {name} float32 input')
      views[name][...] = value


def test_map_and_guidance_reach_the_model_as_before():
  rng = np.random.default_rng(1)
  pixels, guidance = rng.integers(0, 256, (256, 256)), rng.normal(size=47)
  with_one = lambda values, value: np.where(np.arange(values.size).reshape(values.shape) == values.size // 3, value, values)  # noqa: E731
  maps = [None, pixels.astype(np.uint8), pixels.astype(np.float32), pixels.astype(np.float64).reshape(1, 1, 256, 256), pixels[:255],
          pixels > 9,
          *(with_one(pixels.astype(np.float32), value) for value in (np.nan, np.inf, -np.inf, -1, 255.5, 255, -0.))]
  routes = [None, guidance, guidance.astype(np.float32).reshape(1, 47), guidance[:46],
            *(with_one(guidance, value) for value in (np.nan, np.inf, 1e39, -1e39, 3e38))]
  said = set()
  for nav_map, navigation in [(m, guidance) for m in maps] + [(pixels.astype(np.uint8), r) for r in routes]:
    inputs = {'desire_pulse': np.zeros(8, np.float32), 'traffic_convention': np.zeros(2), 'action_t': np.zeros(2)}
    inputs |= {name: value for name, value in (('nav_map', nav_map), ('navigation', navigation)) if value is not None}
    results = []
    for fill in (before, lambda views, inputs: fill_inputs(views, inputs, np.zeros(8, np.float32))):
      views = {'nav_map': np.full((1, 1, 256, 256), 7, np.float32), 'navigation': np.full((1, 47), 7, np.float32), 'desire': np.zeros((1, 8), np.float32),
               'traffic_convention': np.zeros((1, 2), np.float32), 'action_t': np.zeros((1, 2), np.float32)}
      try:
        results.append((fill(views, inputs), views))
      except ValueError as exc:
        results.append((str(exc), views))
    (old, old_views), (new, new_views) = results
    said.add(old)
    assert new == old
    for name in ('nav_map', 'navigation'):  # after an error neither may hold what the model was given last
      np.testing.assert_array_equal(new_views[name], old_views[name])
  assert len(said) == 5  # none of them, and the four errors


def output(rng):
  shapes = {'plan': (33, 15), 'plan_stds': (33, 15), 'lane_lines': (4, 33, 2), 'lane_lines_stds': (4, 33, 2), 'lane_lines_prob': (8,), 'road_edges': (2, 33, 2),
            'road_edges_stds': (2, 33, 2), 'lead': (3, 6, 4), 'lead_stds': (3, 6, 4), 'lead_prob': (3,),
            'desire_state': (8,), 'desire_pred': (4, 8), 'meta': (55,)}
  values = {name: rng.random((1, *shape)).astype(np.float32) for name, shape in shapes.items()}
  speed = rng.uniform(0, 40)
  times = np.array(ModelConstants.T_IDXS)
  values['plan'][0, :, Plan.POSITION] = np.stack([speed * times + rng.normal(0, 1) * times ** 2, rng.normal(0, .3) * times ** 2, rng.normal(0, .1, 33)], axis=1)
  return values


def message(name):
  event = log.Event.new_message()  # as messaging.new_message(), which needs msgq
  event.init(name)
  return event


def line_times(plan_x):
  """The search as it was: from the start for each distance."""
  found = [0.]
  for distance in ModelConstants.X_IDXS[1:]:
    i = 0
    while i < 32 and plan_x[i + 1] < distance:
      i += 1
    if i == 32:
      return np.maximum.accumulate(found + [ModelConstants.T_IDXS[32]] * (33 - len(found)))
    step = plan_x[i + 1] - plan_x[i]
    part = min(max((distance - plan_x[i]) / step, 0.), 1.) if step > 1e-9 else 0.
    found.append(part * ModelConstants.T_IDXS[i + 1] + (1 - part) * ModelConstants.T_IDXS[i])
  return np.maximum.accumulate(found)


def test_messages_hold_the_same_numbers():
  rng = np.random.default_rng(2)
  for i in range(60):
    values = output(rng)
    if i % 3 == 0:  # a plan that goes back and forth
      values['plan'][0, :, Plan.POSITION.start] += rng.normal(0, 4, 33)
    sent, summary, slow = message('modelV2'), message('drivingModelData'), message('drivingModelData')
    fill_model_msg(sent, values, log.ModelDataV2.Action(), PublishState(), i, i, i, 0., 1, .04, True)
    times = line_times(values['plan'][0, :, Plan.POSITION.start].tolist())
    np.testing.assert_array_equal(np.float32(sent.modelV2.laneLines[2].t), np.float32(times))
    fill_driving_model_data(summary, sent, values['plan'])
    fill_driving_model_data(slow, sent)
    assert summary.to_bytes() == slow.to_bytes()
    position = np.stack([sent.modelV2.position.x, sent.modelV2.position.y, sent.modelV2.position.z], axis=1)
    fit = np.polynomial.polynomial.polyfit(ModelConstants.T_IDXS, position, deg=ModelConstants.POLY_PATH_DEGREE)
    path = summary.drivingModelData.path
    np.testing.assert_array_equal(np.float32([path.xCoefficients, path.yCoefficients, path.zCoefficients]).T, np.float32(fit))


def test_warp_inputs_are_worked_out_once_for_a_pair_of_buffers(monkeypatch):
  jit = pytest.importorskip('tinygrad.engine.jit')
  asked, ran = [], []
  monkeypatch.setattr(jit, '_prepare_jit_inputs', lambda args, kwargs: asked.append(kwargs) or (
    [kwargs['frame'], kwargs['big_frame']], {}, sorted(kwargs), ['nv12']))
  captured = type('Captured', (), {'expected_names': ['big_frame', 'frame', 'tfm'], 'expected_input_info': ['nv12'],
                                   '__call__': lambda self, buffers, variables: ran.append(tuple(buffers)) or 'images'})()
  warp = model.Warp.__new__(model.Warp)
  warp.inputs, warp.prepared, warp.run_warp = {'tfm': 'matrix'}, {}, NS(captured=captured, cnt=2)
  buffers = [object() for _ in range(6)]
  pairs = [(buffers[i % 3], buffers[3 + i % 3]) for i in range(9)] + [(buffers[0], buffers[4])]
  for road, wide in pairs:
    assert warp._run({'frame': road, 'big_frame': wide}) == 'images'
  assert ran == pairs and len(asked) == 4  # each time the images of this frame, whatever was kept
  for _ in range(200):
    warp._run({'frame': object(), 'big_frame': buffers[0]})
    assert len(warp.prepared) <= 64
  captured.expected_input_info = ['another camera']
  with pytest.raises(jit.JitError):
    warp._run({'frame': object(), 'big_frame': buffers[0]})


def test_a_warp_that_is_not_ready_runs_as_it_is():
  warp = model.Warp.__new__(model.Warp)
  warp.inputs, warp.prepared, warp.run_warp = {'tfm': 1}, {}, lambda **kwargs: kwargs
  assert warp._run({'frame': 2, 'big_frame': 3}) == {'tfm': 1, 'frame': 2, 'big_frame': 3}


@pytest.mark.parametrize('fails', [False, True])
def test_the_inputs_are_filled_while_the_gpu_works_and_nobody_leaves_before_it(fails):
  pytest.importorskip('tinygrad')
  order = []
  warp = model.Warp.__new__(model.Warp)
  cameras = {name: NS(data=np.full(8, i, np.uint8)) for i, name in enumerate(('img', 'big_img'))}
  warp.size, warp.inputs, warp.prepared = 8, {}, {}
  warp.transforms = {'tfm': np.zeros((3, 3)), 'big_tfm': np.zeros((3, 3))}
  warp.blobs = {(name, camera.data.ctypes.data): name for name, camera in cameras.items()}
  warp.run_warp = lambda **frames: order.append(('gpu', frames)) or NS(numpy=lambda: order.append('done') or 'images')

  def meanwhile():
    order.append('inputs')
    if fails:
      raise ValueError('Invalid Jetlink nav_map input')

  transforms = {'img': np.eye(3), 'big_img': np.eye(3) * 2}
  if fails:
    with pytest.raises(ValueError):
      warp(cameras, transforms, meanwhile)
  else:
    assert warp(cameras, transforms, meanwhile) == 'images' and all(t >= 0 for t in warp.timings)
  assert order == [('gpu', {'frame': 'img', 'big_frame': 'big_img'}), 'inputs', 'done']
  assert (warp.transforms['big_tfm'] == np.eye(3) * 2).all()


class Gpu:
  """Writes past the cache of the CPU, which keeps what it has read until it is told."""
  def __init__(self):
    self.memory, self.told, self.waited = [], [], 0

  def _gpu_alloc(self, size, flags):
    assert flags == 3 << 26  # write-back
    store = np.zeros(size, np.uint8)
    self.memory.append(store)
    return NS(va_addr=store.ctypes.data, meta=(NS(id=41), True))

  def synchronize(self):
    self.waited += 1


def test_the_cache_is_told_before_each_read(monkeypatch):
  tinygrad = pytest.importorskip('tinygrad')
  qcom = pytest.importorskip('tinygrad.runtime.ops_qcom')
  kgsl = qcom.kgsl
  gpu, order = Gpu(), []
  gpu.fd = 7
  monkeypatch.setattr(tinygrad, 'Device', {'QCOM': gpu})
  gpu.synchronize = lambda: order.append('done')
  monkeypatch.setattr(kgsl, 'IOCTL_KGSL_GPUMEM_SYNC_CACHE', lambda fd, **kwargs: order.append((fd, kwargs)))
  graphs, calls = {}, [NS(src=['copy']), NS(src=['graph'])]
  monkeypatch.setattr('tinygrad.engine.realize.graph_cache', graphs)
  shape = model.SPEC.warped_shape
  held = [object()]
  buffer = NS(nbytes=int(np.prod(shape)), _base=None, options=None, is_allocated=lambda: bool(held), deallocate=held.clear, allocate=held.append)
  result = NS(shape=shape, uop=NS(base=NS(buffer=buffer), has_buffer_identity=lambda: True))
  warp = NS(captured=NS(ret=result, linear=NS(src=calls)))
  # Not a warp whose commands already have another address, nor one that writes something else.
  graphs['graph'] = 1
  with pytest.raises(ValueError):
    model.CachedImages.of(warp)
  graphs.clear()
  for change in ({'shape': (1,)}, {'uop': NS(base=NS(buffer=buffer), has_buffer_identity=lambda: False)}):
    with pytest.raises(ValueError):
      model.CachedImages.of(NS(captured=NS(ret=NS(**{**vars(result), **change}), linear=NS(src=calls))))
  assert len(held) == 1 and not gpu.memory and buffer.options is None  # and the memory is as it was

  images = model.CachedImages.of(warp)
  assert len(held) == 1 and held[0].meta[0].id == 41  # the warp writes there from now on
  assert buffer.options.nolru  # tinygrad would give this memory to a buffer that is read without the word to the cache
  with pytest.raises(RuntimeError):
    images.read()  # nothing was written
  order.clear()
  for frame in (1, 2):
    gpu.memory[0][:] = frame
    output = images.read()
    assert output.shape == shape and (output == frame).all()
    assert order == ['done', (7, {'id': 41, 'op': 2})]
    order.clear()
    gpu.memory[0][:] = 9
    assert (output == frame).all()  # its own copy
  graphs['graph'] = 1
  assert model.CachedImages.of(warp) is images and len(gpu.memory) == 1  # the same warp once more


@pytest.mark.parametrize('cache,broken,kept', [
  ('works', False, b'cached'),
  ('is stale', False, b'plain'),
  ('is not there', False, b'plain'),  # just now, for want of memory: a drive might get it, and nobody had looked at it
  ('is refused', False, b'plain'),
  ('works', True, None),
])
def test_a_comma_whose_cache_is_not_known_to_be_right_reads_without_it(monkeypatch, tmp_path, cache, broken, kept):
  tinygrad = pytest.importorskip('tinygrad')
  monkeypatch.setattr(tinygrad, 'Tensor', lambda values, device: NS(realize=lambda: values))
  monkeypatch.setattr('openpilot.selfdrive.modeld.helpers.dump_oob', lambda value, output: output.write(b'cached' if value['cached'] else b'plain'))

  class Restored:
    inputs = {}

    def __init__(self, width, height, data):
      self.cached, self.before = data == b'cached', np.zeros(4, np.uint8)
      self.images = NS(view=self.before) if self.cached and cache != 'is not there' else None

    def run_warp(self, frame, big_frame):
      return frame[:4] + broken

    def _read(self, result):
      if self.cached and cache == 'is refused':
        raise OSError('ioctl')
      shown, self.before = (self.before if cache == 'is stale' and self.cached else result), result
      return shown

  warp = model.Warp.__new__(model.Warp)
  warp.size, warp.inputs, warp.run_warp = 64, {}, lambda frame, big_frame: NS(numpy=lambda: frame[:4])
  monkeypatch.setattr(model, 'Warp', Restored)
  if kept is None:
    with pytest.raises(ValueError):
      warp.save_prepared(tmp_path / 'warp', 8, 8)
    assert not (tmp_path / 'warp').exists()
  else:
    warp.save_prepared(tmp_path / 'warp', 8, 8)
    assert (tmp_path / 'warp').read_bytes() == kept


@pytest.mark.parametrize('refused', [False, True])
def test_inputs_that_are_refused_say_nothing_against_the_warp(refused):
  joining = model.JoiningModel.__new__(model.JoiningModel)
  joining.views, joining.prev_desire = {name: np.zeros(8, np.float32) for name in ('desire', 'traffic_convention', 'action_t')}, np.zeros(8)
  joining.warp = warp = lambda bufs, transforms, meanwhile: meanwhile() or 'images'
  joining.warp_kept, aside = 'key', []
  joining._set_warp_aside = aside.append
  joining.forget, joining.wait = False, 0
  inputs = {'desire_pulse': np.zeros(8), 'traffic_convention': 1, 'action_t': 2}
  if refused:
    del inputs['action_t']
    images = []

    def warp(bufs, transforms, meanwhile):
      meanwhile()
      images.append(weakref.ref(array := np.zeros(8)))
      return array
    joining.warp = warp
    gc.disable()  # as modeld runs
    try:
      with pytest.raises(KeyError):
        joining._images({}, {}, inputs)
      assert images[0]() is None
    finally:
      gc.enable()
  else:
    assert joining._images({}, {}, inputs) == 'images' and (joining.views['action_t'] == 2).all()
  assert joining.warp is warp and joining.warp_kept is None and aside == [False]  # it has worked: the next start may have it


def test_nothing_is_kept_when_the_gpu_fails_with_the_inputs():
  joining = model.JoiningModel.__new__(model.JoiningModel)
  joining.views, joining.prev_desire, joining.warp_kept = {}, np.zeros(8), 'key'

  class Broken:
    def __call__(self, bufs, transforms, meanwhile):
      meanwhile()
      raise OSError('ioctl')
  joining.warp = Broken()
  kept = weakref.ref(joining.warp)
  gc.disable()
  try:
    with pytest.raises(OSError):
      joining._images({}, {}, {})
    assert joining.warp is None and joining.warp_kept is None and kept() is None
  finally:
    gc.enable()
