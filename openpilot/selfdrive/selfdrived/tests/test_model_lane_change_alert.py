"""modelV2.meta.modelLaneChange in selfdrived: one sound, and the message for the first seconds of each move."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS

from openpilot.cereal import log

EventName = log.OnroadEvent.EventName
SOURCE = Path(__file__).parents[1] / 'selfdrived.py'


class Clock:
  now = 100.0

  def monotonic(self):
    return self.now


def rig():
  tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
  limit = next(n for n in tree.body if isinstance(n, ast.Assign) and n.targets[0].id == 'MODEL_LANE_CHANGE_ALERT_S').value.value
  body = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'update_events').body
  names = [ast.unparse(s).split(' = ')[0] for s in body]
  part = body[names.index('own'):names.index('auto_lane_change')]
  clock, events = Clock(), []
  me = NS(model_lane_change=('none', 0.0), events=NS(add=events.append), sm={})
  run = compile(ast.fix_missing_locations(ast.Module(body=part, type_ignores=[])), str(SOURCE), 'exec')

  def step(side, dt=0.01):
    clock.now += dt
    events.clear()
    me.sm['modelV2'] = NS(meta=NS(modelLaneChange=side))
    exec(run, dict(self=me, time=clock, EventName=EventName, MODEL_LANE_CHANGE_ALERT_S=limit, str=str))
    return list(events)
  return step, limit


def test_one_sound_and_the_message_until_its_time_is_up():
  step, limit = rig()
  assert step('none') == []
  assert step('left') == [EventName.audioLaneChange, EventName.modelLaneChange]
  assert step('left') == [EventName.modelLaneChange]
  assert step('left', limit - 0.1) == [EventName.modelLaneChange]
  assert step('left', 0.2) == []        # the lamp goes on
  assert step('none') == []
  assert step('right') == [EventName.audioLaneChange, EventName.modelLaneChange]


def test_the_other_side_is_a_new_move():
  step, limit = rig()
  step('left')
  assert step('left', limit + 1.0) == []
  assert step('right') == [EventName.audioLaneChange, EventName.modelLaneChange]
