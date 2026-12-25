"""Shared display-only state of the NOO badge: the driving model of this frame was given a turn of the navigation route."""
from openpilot.selfdrive.navigation.helpers import VALHALLA_TURN_TYPES

GREEN = (32, 216, 106, 255)
ORANGE = (255, 149, 0, 255)
LEFT = {VALHALLA_TURN_TYPES[k] for k in ('slight left', 'left', 'sharp left')}
RIGHT = {VALHALLA_TURN_TYPES[k] for k in ('slight right', 'right', 'sharp right')}
TURN_DISTANCE_M = 35.
PERIOD, VISIBLE = 1.0, 0.6


def steering_meta(sm, started_frame: int):
  """(modelV2.meta, whether the car moves) while openpilot steers with a live model, (None, False) else. The car's own state is of
  this drive and live as well, as ui/mici/onroad/wayon_hud.py asks: the last one received may say "moving" for good."""
  services = ('carState', 'selfdriveState', 'carControl', 'modelV2')
  live = all(sm.valid[s] and sm.alive[s] and sm.recv_frame[s] > 0 and sm.recv_frame[s] >= started_frame for s in services)
  return (sm['modelV2'].meta, not sm['carState'].standstill) if live and sm['carControl'].latActive else (None, False)


def turning(meta) -> bool:
  if meta.leverTurn or meta.laneChangeState != 'off' or not 0 <= meta.navInputDistance <= TURN_DISTANCE_M:
    return False
  # Match the predicted turn to this frame's navigation command. The helper's
  # requested desire alone can come from a stalk or an automatic lane change.
  prediction = meta.desireState
  if len(prediction) < 5:
    return False
  left, right = prediction[1], prediction[2]
  threshold = max(0.1, prediction[3], prediction[4])
  return (meta.navInputCommand in LEFT and left > max(threshold, right)) or (meta.navInputCommand in RIGHT and right > max(threshold, left))


class NooState:
  """The badge's color now: green while the model has the route, blinking orange in its turn, None when there is nothing to draw."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.turn_since = None

  def update(self, meta, moving: bool, now: float):
    if meta is None or not meta.navInputCommand:
      self.reset()
      return None
    if not (moving and turning(meta)):
      self.reset()
      return GREEN
    if self.turn_since is None or now < self.turn_since:
      self.turn_since = now
    return ORANGE if (now - self.turn_since) % PERIOD < VISIBLE else None
