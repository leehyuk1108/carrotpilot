"""LaneChangeBsmAbort: when desire_helper turns a lane change back, modeld clears the desire history of the model that drives, and it
only offers to turn one back while it can (desire_history_clearable)."""
from types import SimpleNamespace

import numpy as np
import pytest
from tinygrad.tensor import Tensor

from openpilot.selfdrive.modeld.modeld import ModelState, clear_model_desire_history, desire_history_clearable


def model_state(state_model=False, with_queue=True):
  m = ModelState.__new__(ModelState)
  m.state_model = state_model
  m.input_queues = {name: Tensor(np.ones((96, 1, 512), kind)).contiguous().realize()
                    for name, kind in (('state_feat_q', np.float16), ('state_img_q', np.uint8), ('feat_q', np.float32))}
  if with_queue:
    m.input_queues['state_desire_q' if state_model else 'desire_q'] = Tensor(np.ones((132, 1, 8), np.float32)).contiguous().realize()
  return m


@pytest.mark.parametrize('state_model', [False, True])
def test_clear_zeroes_only_the_desire_history(state_model):
  m = model_state(state_model)
  before = dict(m.input_queues)
  assert m.clear_desire_history()
  assert m.input_queues == before  # The compiled model keeps to these buffers.
  for name, queue in m.input_queues.items():
    assert not queue.numpy().any() if name.endswith('desire_q') else queue.numpy().all()


def test_a_model_without_such_a_history_is_not_cleared():
  for state_model in (False, True):
    m = model_state(state_model, with_queue=False)
    assert not m.clear_desire_history() and not desire_history_clearable(m, False)


def test_the_jetlink_wrapper_clears_the_model_that_drives():
  small, asked = model_state(), []
  external = SimpleNamespace(small=small, active=True, desire_clearable=True, clear_desire_history=lambda: asked.append(1) or True)
  assert clear_model_desire_history(external) and asked and small.input_queues['desire_q'].numpy().all()
  external.active = False
  assert clear_model_desire_history(external) and asked == [1] and not small.input_queues['desire_q'].numpy().any()


@pytest.mark.parametrize('state_model', [False, True])
def test_clearable_with_every_model_for_the_comma(state_model):
  model = model_state(state_model)
  assert desire_history_clearable(model, False)
  assert desire_history_clearable(SimpleNamespace(small=model, active=False), False)
  assert not desire_history_clearable(model, True)  # an eGPU model


def test_clearable_on_a_jetson_whose_engine_says_so():
  model = SimpleNamespace(small=model_state(), active=True, desire_clearable=True)
  assert desire_history_clearable(model, False)
  model.desire_clearable = False
  assert not desire_history_clearable(model, False)  # Clearing the internal model would change nothing.
  assert not desire_history_clearable(SimpleNamespace(small=model_state(), active=True), False)
  assert not desire_history_clearable(SimpleNamespace(), False)
