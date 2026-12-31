"""The driving model moves over to the next lane on its own: into a turn pocket for the route, say (2026-12-31 13:29, N16 with NoO, no lamp, no
hand on the wheel). modelV2.meta.modelLaneChange names the side while it does, for the turn lamps (obd_control.LaneChangeHold) and the
modelLaneChange alert. Nothing here steers, and it is no request for a lane change: the model is already making one.

It goes by where the model's path ends up HORIZON_S ahead, measured from its place in the lane now. All of this for START_S:

- the path gets further from the line on the far side by ROUTE_M towards the side of the route's next turn, at most ROUTE_NEAR_M away, or
  by ALONE_M, and closer to the line it goes over by half of that (a line alone that runs off is no lane change)
- it still runs along the road: a path that bends off is a turn
- there is a lane's room between the line it goes over and the road edge there
- openpilot steers; no lever, no hazards, no hand on the wheel for HAND_S, and nothing has asked for a lane change or a turn

It is over once the path has stayed in the lane for SETTLED_S (the lines are those of the new lane by then), when it goes the other way, after
MAX_S, or at once with a lever, a hand against it, or openpilot no longer steering. After MAX_S that side has to settle before it counts again.
"""
import time

import numpy as np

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
START_S = 0.25
SETTLED_M = 0.3
SETTLED_S = 1.0
OTHER_WAY_M = 0.5
OTHER_WAY_S = 0.3
MIN_S = 3.0
MAX_S = 8.0
AGAIN_S = 3.0
HAND_S = 2.0
GAP_S = 0.25          # between model frames: longer, and what was seen before does not count

SIDES = {'left': (1, -1.0, 1, 2, 0), 'right': (2, 1.0, 2, 1, 1)}   # route code, sign of y, line it goes over, far line, road edge


class ModelLaneMove:
  def __init__(self, clock=time.monotonic):
    self.clock = clock
    self.last = self.hand = self.wait = -1e9
    self.spent = None     # the side that ran to MAX_S and has not settled since
    self.stop()

  def stop(self, wait=0.0):
    self.side = None      # 'left', 'right'
    self.began = 0.0
    self.since = {}       # side: when its path began to leave; and in a move 'settled', 'back'
    self.wait = max(self.wait, self.last + wait)

  def update(self, model, carstate, steering, free, turn=0, turn_m=0.0):
    """steering: openpilot steers, by the model's path; free: nobody has asked for a lane change or a turn; turn: the route's next one, 1 left,
    2 right (carrotMan.xTurnInfo), turn_m away. 'left', 'right' or None."""
    try:
      return self._update(self.clock(), model, carstate, steering, free, turn, turn_m)
    except Exception:
      cloudlog.exception("model_lane_move")   # a lamp and a message: never worth the driving model
      self.stop(AGAIN_S)
      return None

  def _held(self, name, true, now):
    """How long it has been so, -1 if it is not"""
    if not true:
      self.since.pop(name, None)
      return -1.0
    return now - self.since.setdefault(name, now)

  def _update(self, now, model, carstate, steering, free, turn, turn_m):
    gap, self.last = now - self.last > GAP_S, now
    if gap:
      self.stop()
    if carstate.steeringPressed:
      self.hand = now
    if not free or carstate.leftBlinker or carstate.rightBlinker or getattr(carstate, 'hazardLights', False):
      self.stop(AGAIN_S)   # what the driver or the route asked for may still be on its way when the lamp goes off
      return None
    if not steering or carstate.standstill:
      self.stop()
      return None
    if self.side is not None:
      return self._go_on(now, model, carstate)
    # (without the lines it stays as it was)
    if self.spent is not None and (moved := self._look(model, carstate.vEgo, self.spent)) is not None and moved[0] < SETTLED_M:
      self.spent = None
    if now < self.wait or now - self.hand < HAND_S or carstate.vEgo < MIN_SPEED or abs(carstate.steeringAngleDeg) > WHEEL_DEG:
      self.since.clear()
      return None
    for side, (code, *_) in SIDES.items():
      ahead = turn == code and 0.0 < turn_m < ROUTE_NEAR_M
      seen = self._look(model, carstate.vEgo, side) if side != self.spent else None
      if self._held(side, seen is not None and self._leaves(seen, ROUTE_M if ahead else ALONE_M), now) >= START_S:
        self.stop()
        self.side, self.began = side, now
        cloudlog.event("model lane change", side=side, route=bool(ahead), turn_m=float(turn_m), v_ego=float(carstate.vEgo))
        return side
    return None

  def _go_on(self, now, model, carstate):
    sign = SIDES[self.side][1]
    against = carstate.steeringPressed and carstate.steeringTorque * sign > 0.0   # the torque grows to the left
    turned_away = -carstate.steeringAngleDeg * sign < -WHEEL_DEG                  # and so does the angle
    seen, lasted = self._look(model, carstate.vEgo, self.side), now - self.began
    if seen is not None:   # without the lines there is nothing to tell by
      settled = self._held('settled', seen[0] < SETTLED_M, now)
      back = self._held('back', seen[0] < -OTHER_WAY_M, now)
    else:
      settled = now - self.since['settled'] if 'settled' in self.since else -1.0
      back = -1.0
    if lasted >= MAX_S:
      self.spent = self.side
    if against or turned_away or back >= OTHER_WAY_S or lasted >= MAX_S or (lasted >= MIN_S and settled >= SETTLED_S):
      self.stop(0.0 if back >= OTHER_WAY_S else AGAIN_S)
    return self.side

  def _look(self, model, v_ego, side):
    """How far the path gets towards that side by the horizon: from the far line, from the line it goes over (None: not seen), its angle to the
    far line (deg) and the room beyond the line it goes over (m). None without the path or the far line."""
    _, sign, near_i, far_i, edge_i = SIDES[side]
    lines, probs = model.laneLines, model.laneLineProbs
    if len(lines) < 3 or len(probs) < 3 or not probs[far_i] >= MIN_PROB:
      return None
    path, far = _points(model.position), _points(lines[far_i])
    if path is None or far is None:
      return None
    at = float(np.clip(v_ego * HORIZON_S, *HORIZON_M))
    if path[0][-1] < 0.8 * at:
      return None
    at = min(at, path[0][-1])   # never past its end
    back = max(at - 8.0, 0.0)

    def moved(line):
      return sign * (_y(path, at) - _y(line, at) - _y(path, 0.0) + _y(line, 0.0))   # y grows to the right

    slope = [(_y(p, at) - _y(p, back)) / (at - back) for p in (path, far)]
    bend = sign * float(np.degrees(np.arctan(slope[0]) - np.arctan(slope[1])))
    near, edge = _points(lines[near_i]), _points(model.roadEdges[edge_i])
    over = moved(near) if near is not None and probs[near_i] >= MIN_PROB else None
    room = sign * (_y(edge, at) - _y(near, at)) if near is not None and edge is not None else 0.0
    out = (moved(far), over, bend, room)
    return out if all(x is None or np.isfinite(x) for x in out) else None

  @staticmethod
  def _leaves(seen, by):
    moved, over, bend, room = seen
    return moved >= by and over is not None and over >= by / 2 and bend <= BEND_DEG and room >= ROOM_M


def _points(line):
  x, y = list(line.x), list(line.y)
  return (x, y) if len(x) > 2 and len(x) == len(y) else None


def _y(points, x):
  return float(np.interp(x, *points))
