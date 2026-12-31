"""The driving model moves over to the next lane on its own: into a turn pocket for the route, say (2026-12-31 13:29, N16 with NoO, no lamp, no
hand on the wheel). modelV2.meta.modelLaneChange names the side while it does, for the turn lamps (obd_control.LaneChangeHold) and the
modelLaneChange alert. Nothing here steers, and it is no request for a lane change: the model is already making one.

It goes by where the model's path ends up HORIZON_S ahead, against the lane line on the far side (the near one is about to be crossed, and
where a lane opens it leaves with it). All of this for START_S:

- the path has left its place in the lane by ROUTE_M towards the side of the route's next turn, at most ROUTE_NEAR_M away, or by ALONE_M
- it still runs along the road: a path that bends off is a turn
- there is a lane's room between the line on that side and the road edge there
- openpilot steers; no lever, no hazards, no hand on the wheel for HAND_S, and nothing has asked for a lane change or a turn

It is over once the path has stayed in the lane for SETTLED_S (the lines are those of the new lane by then), after MAX_S, or at once with a
lever, a hand against it, or openpilot no longer steering.
"""
import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog

HORIZON_S = 3.0
HORIZON_M = (15.0, 50.0)
ROUTE_M = 0.8
ROUTE_NEAR_M = 300.0
ALONE_M = 1.2
BEND_DEG = 8.0        # path against the line, at the horizon
WHEEL_DEG = 45.0
ROOM_M = 2.2
MIN_PROB = 0.5
MIN_SPEED = 15 / 3.6
START_S = 0.3
SETTLED_M = 0.3
SETTLED_S = 1.0
MIN_S = 3.0
MAX_S = 8.0
AGAIN_S = 3.0
HAND_S = 2.0


class ModelLaneMove:
  def __init__(self):
    self.side = None      # 'left', 'right'
    self.seen = {'left': 0, 'right': 0}   # frames in a row
    self.frames = self.settled = self.wait = 0

  def reset(self, wait=0.0):
    self.side = None
    self.seen = {'left': 0, 'right': 0}
    self.frames = self.settled = 0
    self.wait = max(self.wait, round(wait / DT_MDL))

  def update(self, model, carstate, steering, free, turn=0, turn_m=0.0):
    """steering: openpilot steers; free: nobody has asked for a lane change or a turn; turn: the route's next one, 1 left, 2 right (carrotMan.
    xTurnInfo), turn_m away. 'left', 'right' or None."""
    try:
      return self._update(model, carstate, steering, free, turn, turn_m)
    except Exception:
      cloudlog.exception("model_lane_move")   # a lamp and a message: never worth the driving model
      self.reset(AGAIN_S)
      return None

  def _update(self, model, carstate, steering, free, turn, turn_m):
    self.wait = max(0, self.wait - 1)
    if not free or carstate.leftBlinker or carstate.rightBlinker or getattr(carstate, 'hazardLights', False):
      self.reset(AGAIN_S)   # what the driver or the route asked for may still be on its way when the lamp goes off
      return None
    if not steering or carstate.standstill:
      self.reset()
      return None
    if self.side is not None:
      return self._go_on(model, carstate)
    if carstate.steeringPressed:
      self.reset(HAND_S)   # the driver moves the car over
    if self.wait or carstate.vEgo < MIN_SPEED or abs(carstate.steeringAngleDeg) > WHEEL_DEG:
      self.seen = {'left': 0, 'right': 0}
      return None
    for side, code in (('left', 1), ('right', 2)):
      ahead = turn == code and 0.0 < turn_m < ROUTE_NEAR_M
      self.seen[side] = self.seen[side] + 1 if self._leaves(model, carstate.vEgo, side, ROUTE_M if ahead else ALONE_M) else 0
      if self.seen[side] >= round(START_S / DT_MDL):
        self.reset()
        self.side = side
        cloudlog.event("model lane change", side=side, route=bool(ahead), turn_m=float(turn_m), v_ego=float(carstate.vEgo))
        return side
    return None

  def _go_on(self, model, carstate):
    self.frames += 1
    against = carstate.steeringPressed and (carstate.steeringTorque < 0.0) == (self.side == 'left') and carstate.steeringTorque != 0.0
    moved = self._offset(model, carstate.vEgo, self.side)
    if moved is not None:   # without the line there is nothing to tell by
      self.settled = self.settled + 1 if moved < SETTLED_M else 0
    if against or self.frames * DT_MDL >= MAX_S or (self.frames * DT_MDL >= MIN_S and self.settled * DT_MDL >= SETTLED_S):
      self.reset(AGAIN_S)
    return self.side

  def _offset(self, model, v_ego, side):
    """How far the path gets towards that side, at the horizon, from its place in the lane now (m). None without the line or the path."""
    lines, probs = model.laneLines, model.laneLineProbs
    if len(lines) < 3 or len(probs) < 3:
      return None
    far = 2 if side == 'left' else 1
    if probs[far] < MIN_PROB:
      return None
    at = float(np.clip(v_ego * HORIZON_S, *HORIZON_M))
    path, line = _points(model.position), _points(lines[far])
    if path is None or line is None or path[0][-1] < 0.8 * at:
      return None
    off = _y(path, at) - _y(line, at) - (_y(path, 0.0) - _y(line, 0.0))   # y grows to the right
    return -off if side == 'left' else off

  def _leaves(self, model, v_ego, side, by):
    moved = self._offset(model, v_ego, side)
    if moved is None or moved < by:
      return False
    near, far, edge = (1, 2, 0) if side == 'left' else (2, 1, 1)
    sign = -1.0 if side == 'left' else 1.0
    at = float(np.clip(v_ego * HORIZON_S, *HORIZON_M))
    path, line, near, edge = (_points(p) for p in (model.position, model.laneLines[far], model.laneLines[near], model.roadEdges[edge]))
    if near is None or edge is None:
      return False
    back = max(at - 8.0, 0.0)
    slope = [(_y(p, at) - _y(p, back)) / (at - back) for p in (path, line)]
    if np.degrees(np.arctan(slope[0]) - np.arctan(slope[1])) * sign > BEND_DEG:
      return False
    return sign * (_y(edge, at) - _y(near, at)) > ROOM_M


def _points(line):
  x, y = list(line.x), list(line.y)
  return (x, y) if len(x) > 2 and len(x) == len(y) else None


def _y(points, x):
  return float(np.interp(x, *points))
