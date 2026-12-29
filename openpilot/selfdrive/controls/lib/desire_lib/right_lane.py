"""AutoTurnControlRightLaneChange: to the right lane by lane, that many metres ahead of a right turn or a fork to the right of the route,
with AutoTurnControl 1 and 2 (ajouatom carrot-wip, tools/jetlink/blink_tbt.py; there an adapter lights the lamp and the ordinary logic follows).

Here it only says that it wants to; DesireHelper then signals, looks and drives as for AutoTurnControl 4 (highway_lane.py): lamp first, two
seconds of it, one lane at a time, waiting while somebody is there. Within the range of the ordinary ATC (its "atc right" / "fork right",
160-350 m before the point) that one waits for the driver or for a lane that opens, and takes over again once this one is done.

It wants to only after CONFIRM_S with all of these: a lane of ordinary width and both of its lines to the right, the road going on beyond
it, no turn begun, nobody close ahead in it by radar, and a line that may be crossed (DesireHelper._ahead_line). A car without a blind-spot
signal or a front radar never does. The moment the route no longer asks for it nothing starts any more, however long the lamp has been on.
Once the driver has said no, that holds until this point is passed or the guidance has been gone for AGAIN_S.
"""
import math

from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_NONE, BLINKER_RIGHT, LANE_CHANGE_SPEED_MIN

MANEUVERS = 2, 4            # carrotMan.xTurnInfo: right turn, fork right
MAX_M = 2000
LOCAL_MAX_M = 500           # on any road the navigation does not say is a motorway or a road for motor vehicles only
HIGHWAY_HOLD_S = 3.         # that word drops out for moments (atc_highway.HOLD_S)
CONFIRM_S = 1.
END_S = 5.                  # nearer than that a change is not over before the point (atc_highway.END_S)
JUMP_M = 30.                # farther than a moment ago: another point, or another route
AGAIN_S = 5.                # highway_lane.AGAIN_S
PASSED_M, PASSED_S = 60., 3.   # so near when last seen, and now another turn or PASSED_ON_M farther: that one is passed
PASSED_ON_M = 100.
LANE_M = 2.5, 5.
FRONT_GAP_M = 5.
FRONT_AHEAD_S = 3.


def distance_setting(params) -> int:
  """Metres, 0: off. Read with the other lane-change settings."""
  if params.get_int("AutoTurnControl") not in (1, 2) or params.get_int("LaneChangeNeedTorque") != 0:
    return 0
  if not (params.get_bool("ObdControl") and params.get_bool("ObdTurnSignalHold")):   # nothing to light the lamp with
    return 0
  metres = params.get_int("AutoTurnControlRightLaneChange")
  return metres if 0 < metres <= MAX_M else 0


def front_clear(radar) -> bool:
  """Nobody close ahead in the lane to the right, nor in FRONT_AHEAD_S (carrot-wip desire_lib/atc_gap.py). Behind is the blind-spot signal's."""
  try:
    errors = radar.radarErrors
    if errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary:
      return False
    for lead in (*radar.leadsRight, radar.leadRight):
      if not lead.status:
        continue
      if not (math.isfinite(lead.dRel) and math.isfinite(lead.vRel)):
        return False
      if lead.dRel >= 0 and min(lead.dRel, lead.dRel + lead.vRel * FRONT_AHEAD_S) < FRONT_GAP_M:
        return False
    return True
  except (AttributeError, TypeError, ValueError):
    return False


def room(model, width) -> bool:
  """The model sees a lane to the right, and the road does not end there."""
  try:
    lines, edge, turning = model.laneLines, model.roadEdges[1].y, model.meta.desireState
    return (LANE_M[0] < width < LANE_M[1] and model.laneLineProbs[2] > .5 and model.laneLineProbs[3] > .5 and
            all(edge[i] - lines[2].y[i] >= LANE_M[0] for i in (0, 4, 8)) and turning[1] + turning[2] <= .1)
  except (AttributeError, IndexError, TypeError, ValueError):
    return False


class RightLaneAhead:
  def __init__(self):
    self.sensors = False     # set by modeld: the car has a blind-spot signal and a front radar
    self.limit = 0           # distance_setting()
    self.reset()

  def reset(self):
    self.point = None        # what and how far the point was when last seen
    self.refused, self.refused_at = False, 0.
    self.highway_at = -math.inf
    self._stop()

  def _stop(self):
    self.since = self.last = None
    self.sure = False

  def refuse(self, now):
    self.refused, self.refused_at = True, now
    self._stop()

  @staticmethod
  def _another(point, last):
    """Not the point of a moment ago: another turn, or the way to it is another"""
    return point[0] != last[0] or point[1] > last[1] + JUMP_M or point[1] < last[1] - 2 * JUMP_M

  def _still_refused(self, now, v_ego, point):
    last = self.point
    if point is None:   # passed, or only not told for a moment
      self.refused = now - self.refused_at <= AGAIN_S
      return self.refused
    self.refused_at = now
    if last is not None and last[1] < max(PASSED_M, PASSED_S * v_ego):
      self.refused = point[0] == last[0] and point[1] <= last[1] + PASSED_ON_M
    return self.refused

  @property
  def on(self):
    return self.sensors and self.limit > 0

  def update(self, now, v_ego, nav, clear, asked):
    """The side it wants now. clear: this frame a change could be asked for; asked: it has been, and DesireHelper waits or drops it."""
    if not self.on:
      self.reset()
      return BLINKER_NONE
    if nav is None:
      self._stop()
      self.refused_at = now   # (not known to be gone)
      return BLINKER_NONE
    point = (nav.xTurnInfo, float(nav.xDistToTurn)) if nav.xTurnInfo in MANEUVERS and nav.xDistToTurn > 0 else None
    refused = self.refused and self._still_refused(now, v_ego, point)
    self.point = point or self.point
    if refused:
      return BLINKER_NONE
    if nav.currentHighwayMonoTime > 0:
      self.highway_at = now
    limit = self.limit if now - self.highway_at < HIGHWAY_HOLD_S else min(self.limit, LOCAL_MAX_M)
    last = self.last
    wanted = (point is not None and v_ego >= LANE_CHANGE_SPEED_MIN and v_ego * END_S < point[1] <= limit and
              not nav.atcType.endswith("canceled"))   # (the driver steered against the ordinary ATC)
    self.last = point if wanted else None
    if not wanted or (last is not None and self._another(point, last)):
      self.since, self.sure = None, False   # what is under way does not start, and ends, as the asking stops for CONFIRM_S
      return BLINKER_NONE
    if asked and self.sure:
      return BLINKER_RIGHT
    self.since = None if not clear else now if self.since is None else self.since
    self.sure = self.since is not None and now - self.since >= CONFIRM_S
    return BLINKER_RIGHT if self.sure else BLINKER_NONE
