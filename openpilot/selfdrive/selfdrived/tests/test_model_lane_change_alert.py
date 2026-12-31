"""modelV2.meta.modelLaneChange in selfdrived: the message, with its sound, for the first seconds of each move."""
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
  me = NS(model_lane_change=('none', 0.0), events=NS(add=events.append), sm=type('SM', (dict,), {})())
  me.sm.alive = {'modelV2': True}
  run = compile(ast.fix_missing_locations(ast.Module(body=part, type_ignores=[])), str(SOURCE), 'exec')

  def step(side, dt=0.01, alive=True):
    me.sm.alive['modelV2'] = alive
    clock.now += dt
    events.clear()
    me.sm['modelV2'] = NS(meta=NS(modelLaneChange=side))
    exec(run, dict(self=me, time=clock, EventName=EventName, MODEL_LANE_CHANGE_ALERT_S=limit, str=str))
    return list(events)
  return step, limit


def test_the_message_until_its_time_is_up():
  step, limit = rig()
  assert step('none') == []
  assert step('left') == step('left') == [EventName.modelLaneChange]
  assert step('left', limit - 0.1) == [EventName.modelLaneChange]
  assert step('left', 0.2) == []        # the lamp goes on
  assert step('none') == []
  assert step('right') == [EventName.modelLaneChange]


def test_the_other_side_is_a_new_move():
  step, limit = rig()
  step('left')
  assert step('left', limit + 1.0) == []
  assert step('right') == [EventName.modelLaneChange]


def test_the_last_message_of_a_model_that_is_gone_does_not_stay():
  step, _ = rig()
  step('left')
  assert step('left', alive=False) == []


def test_it_comes_with_its_sound_under_every_warning_and_with_always_lateral_alone():
  from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
  from openpilot.selfdrive.selfdrived.events import ET, AudibleAlert, Events
  args = [None, None, {'modelV2': NS(meta=NS(modelLaneChange='left'))}, True, 0, None]

  def shown(*names, types=(ET.PERMANENT, ET.WARNING), since=0):
    am, sounds = AlertManager(), []
    for frame in range(60):
      events = Events()
      if frame >= 20:
        events.add(EventName.modelLaneChange)
      for name in names:
        if frame >= since:
          events.add(name)
      am.add_many(frame, events.create_alerts(list(types), args))
      am.process_alerts(frame, set())
      sounds.append((am.current_alert.alert_type, am.current_alert.audible_alert))
    return sounds
  alone = shown(types=(ET.PERMANENT,))
  assert alone[19][0] == '' and set(alone[20:]) == {('modelLaneChange/permanent', AudibleAlert.laneChange)}   # from its first frame
  for name in (EventName.steerSaturated, EventName.brakeNoResponse, EventName.fcw, EventName.radarCutin):
    assert not any('modelLaneChange' in kind for kind, _ in shown(name))
  # a foot on the gas or a hand on the wheel only says so to the state machine: it shows nothing, and hides nothing
  overriding = (ET.PERMANENT, ET.WARNING, ET.OVERRIDE_LONGITUDINAL, ET.OVERRIDE_LATERAL)
  for name in (EventName.gasPressedOverride, EventName.steerOverride):
    for since in (0, 20, 35):
      assert all('modelLaneChange' in kind for kind, _ in shown(name, types=overriding, since=since)[20:]), (name, since)
