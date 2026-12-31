"""AutoTurnControl 4 in DesireHelper: one lane change at a time for the route (carrotMan.atcType 'highway left' / 'highway right', decided
in carrot/atc_highway.py). Each goes through the phases of a Carrot web button press (WebLaneRequest) and one more:

- the side's lamp first, through obd_control (modelV2.meta.laneChangeBlinkerHold), until the BCM has answered. No lamp, no change.
- "changing lanes" is announced (meta.autoLaneChange) while the lamp has flashed SIGNAL_S. The next change signals again as soon as this
  one is over, so the car never goes over the next line sooner than that.
- while somebody is beside or behind us on that side the lamp stays on and the change waits (meta.autoLaneChangeWaits): the car's
  blind-spot signal or a radar object. Each counts for CLEAR_S after it was last there.
- then the lane-change logic starts it, over a line that the Jetson sees dashed on our side (carrot/road_view.py; the car's own camera is
  not asked), or within 1 km of the exit or fork over any but a yellow or blue one, where there is a lane (atc_highway.py), and with no posts in the way. Posts that come up before the car is over the line turn it back. From there it is a change like any other: the lamp goes off as after a lever press (obd_control.LaneChangeHold).

Steering against it, or the lever to the other side, ends it, and nothing that way starts again until the route has not asked for that
side for AGAIN_S.
"""
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.lib.desire_lib.web_lane import WebLaneRequest, read_turn_status

ANY_LINE = {'highway left any line': BLINKER_LEFT, 'highway right any line': BLINKER_RIGHT}   # within 1 km of the exit or fork
MERGING = 'highway left merging'   # over a double line, or one the Jetson does not know
SIDES = {'highway left': BLINKER_LEFT, 'highway right': BLINKER_RIGHT, MERGING: BLINKER_LEFT, **ANY_LINE}
SIGNAL_S = 2.0
CLEAR_S = 2.0       # as SideState holds the blind-spot signal
ASKS_S = 0.5        # the route may stop asking for that long
LINE_S = 1.5        # and the line may be unclear
RETRY_S = 5.0       # after the lamp could not be lit
AGAIN_S = 5.0


class HighwayLane:
  def __init__(self, clock=time.monotonic, status=read_turn_status):
    self.clock, self.status = clock, status
    self.request = WebLaneRequest(clock, status, wait=float('inf'), name='route lane change')
    self.lit = self.asked_at = self.line_at = self.next_at = 0.
    self.waits = False                # somebody is there
    self.refused = BLINKER_NONE       # the driver did not want that side
    self.refused_at = 0.
    self.there = {BLINKER_LEFT: -1e9, BLINKER_RIGHT: -1e9}

  @property
  def active(self):
    return self.request.active

  @property
  def side(self):
    return self.request.side

  @property
  def confirmed(self):
    return self.request.confirmed

  @property
  def ready(self):
    """This frame the change may start"""
    return self.request.ready and not self.waits and self.clock() - self.lit >= SIGNAL_S

  def look(self, left, right):
    """Every frame: whether somebody is on that side now"""
    now = self.clock()
    for side, seen in ((BLINKER_LEFT, left), (BLINKER_RIGHT, right)):
      if seen:
        self.there[side] = now

  def drop(self, why, wait=0.):
    self.request.drop(why)
    self.waits = False
    self.next_at = max(self.next_at, self.clock() + wait)

  def refuse(self, side, why):
    self.refused, self.refused_at = side, self.clock()
    cloudlog.info(f"desire_helper: route lane change not wanted ({why})")
    self.drop(why)

  def update(self, wanted, may_ask, line_ok):
    """wanted: the side the route asks for; may_ask: nothing else is going on; line_ok: the line on that side (or on the request's, while
    there is one) may be crossed, or a lane opens there. Why the request has to end, '' if it goes on or there is none."""
    now = self.clock()
    if self.refused != BLINKER_NONE:
      if wanted == self.refused:
        self.refused_at = now
        wanted = BLINKER_NONE
      elif now - self.refused_at > AGAIN_S:
        self.refused = BLINKER_NONE
    if not self.active:
      if wanted != BLINKER_NONE and may_ask and line_ok and now >= self.next_at and self._lamp_ready(now):
        self.request.take('laneLeft' if wanted == BLINKER_LEFT else 'laneRight', 0.)
        self.asked_at = self.line_at = self.lit = now
      return ''
    if wanted == self.side:
      self.asked_at = now
    if line_ok:
      self.line_at = now
    if now - self.asked_at > ASKS_S:
      return 'the route does not ask for it any more'
    if now - self.line_at > LINE_S:
      return 'the line may not be crossed'
    was = self.confirmed
    if not self.request.update():
      self.next_at = now + RETRY_S
      return self.request.why
    if not was or not self.confirmed:
      self.lit = now
    self.waits = now - self.there[self.side] < CLEAR_S
    return ''

  def _lamp_ready(self, now):
    s = self.status(now)
    return s is not None and s.get('connected') is True and s.get('error') == '' and s.get('turn') is None
