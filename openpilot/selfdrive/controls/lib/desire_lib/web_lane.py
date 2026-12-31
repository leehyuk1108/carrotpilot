"""Carrot web lane-change button (ObdTurnButtons): one press asks for one lane change, like a one-touch lever press.

carrot_server writes the press into the web command journal (bluetooth.model.WEB_RUNTIME); DesireHelper takes it only
when nothing else asks for a change or a turn, and then it goes through two phases:

- asked: the side's lamp is held (modelV2.meta.laneChangeBlinkerHold), so obd_control flashes it through the OBD
  dongle. The lane-change FSM is not told yet.
- confirmed: once obd_control reports a positive BCM answer to that side's turn-on frame sent after the press was taken
  (status turn_ack / turn_ack_mono), the request goes to the FSM like an automatic request and the change starts when
  it may (and never over a line the car's camera does not report dashed: DesireHelper._web_line_ok).

It ends when the change starts (DesireHelper keeps that change's side for the counter-steer cancel), when its time is
up (WEB_LANE_REQUEST_S plus LaneChangeDelay from the press, on the monotonic clock: dropped model frames do not stretch
it), when no confirmation is seen within WEB_ACK_WAIT_S of taking it, at once when the dongle reports something that
rules the lamp out (link lost or an error, the BCM refusing a later turn-on, another side or the hazards flashing),
when the lamp is not seen flashing that side for WEB_LAMP_GRACE_S (status unreadable, the hold dropped), and as soon as
anything else asks for a change or a condition for one is lost (DesireHelper). The change may start only in a frame
where the lamp is seen flashing that side with the BCM's answer (ready); the grace only keeps the request waiting.
"""
import json
import math
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.carrot.pass_conditions import OBD_STATUS
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.lib.desire_lib.lever import LEVER_REQUEST_WAIT_S

WEB_LANE_REQUEST_S = LEVER_REQUEST_WAIT_S   # as long as a one-touch press's five flashes (plus LaneChangeDelay)
WEB_ACK_WAIT_S = 1.5        # the dongle's first turn-on goes out one step after its marker sync (~0.1-0.3 s)
WEB_LAMP_GRACE_S = 0.6      # a model-frame gap in obd_control's input briefly drops the hold: not a reason to give up
OBD_STATUS_MAX_AGE_S = 1.5  # obd_control rewrites its status at every edge and at least once a second
_NAMES = {BLINKER_LEFT: "left", BLINKER_RIGHT: "right"}


def read_turn_status(now, path=OBD_STATUS):
  """obd_control's fresh status (else None: missing, unreadable or stale). Its "connected" and "error" are the caller's.
  The lamp of a move that the model makes on its own ("turn_own") is nobody's request: here it counts as off."""
  try:
    with open(path, encoding="utf-8") as f:
      s = json.loads(f.read(4096))
  except (OSError, ValueError, RecursionError):
    return None
  if not isinstance(s, dict):
    return None
  mono = s.get("mono")
  if type(mono) not in (int, float) or not math.isfinite(mono) or not 0.0 <= now - mono <= OBD_STATUS_MAX_AGE_S:
    return None
  if s.get("turn_own") is True:
    s["turn"] = s["turn_ack"] = None
  return s


class WebLaneRequest:
  def __init__(self, clock=time.monotonic, status=read_turn_status, wait=WEB_LANE_REQUEST_S, name="web lane change"):
    self.clock, self.status, self.wait, self.name = clock, status, wait, name
    self.reset()

  def reset(self):
    self.side = BLINKER_NONE
    self.taken = self.deadline = 0.0
    self.confirmed = False
    self.ready = False    # this frame: the lamp is seen flashing that side with the BCM's answer (a start may follow)
    self.lamp_lost = None
    self.before = None    # the side another request had the dongle flash when this one took over from it
    self.why = ""

  @property
  def active(self):
    return self.side != BLINKER_NONE

  def take(self, action, delay, before=BLINKER_NONE):
    t = self.clock()
    self.side = BLINKER_LEFT if action == "laneLeft" else BLINKER_RIGHT
    self.taken, self.deadline = t, t + self.wait + max(0.0, float(delay))
    self.confirmed, self.ready, self.lamp_lost, self.before, self.why = False, False, None, _NAMES.get(before), ""
    cloudlog.info(f"desire_helper: {self.name} {_NAMES[self.side]} asked")

  def drop(self, why):
    if self.active:
      cloudlog.info(f"desire_helper: {self.name} {_NAMES[self.side]} ended ({why})")
    self.reset()

  def update(self):
    """Every frame while asked or confirmed. False: drop the request (self.why says why). Sets self.ready."""
    now = self.clock()
    self.ready = False
    if now > self.deadline:
      return self._end("time up")
    s = self.status(now)
    name = _NAMES[self.side]
    if s is not None:
      if s.get("connected") is not True or s.get("error") != "":
        return self._end("the dongle is not ready")
      turn = s.get("turn")
      if turn not in (None, name) and (self.confirmed or turn != self.before):
        return self._end(f"the dongle flashes {turn}")
      answered = turn == name and s.get("turn_ack") == name
      if not self.confirmed:
        if not answered:
          return now - self.taken <= WEB_ACK_WAIT_S or self._end("no answered turn-on")
        ack = s.get("turn_ack_mono")
        # seen within the wait, for a turn-on sent after the request was taken (an earlier flash's answer is not it)
        if now - self.taken > WEB_ACK_WAIT_S:
          return self._end("no answered turn-on in time")
        if type(ack) not in (int, float) or not math.isfinite(ack) or not self.taken <= ack <= now:
          return True
        self.confirmed = True
        cloudlog.info(f"desire_helper: {self.name} {name} confirmed by the dongle {now - self.taken:.2f} s after it")
      elif turn == name and not answered:
        return self._end("the BCM refused a turn-on")
      if answered:
        if self.lamp_lost is not None and now - self.lamp_lost > WEB_LAMP_GRACE_S:
          return self._end("the lamp stopped")   # back only after the grace (a long model-frame gap): too late
        self.ready, self.lamp_lost = True, None
        return True
    elif not self.confirmed:
      return now - self.taken <= WEB_ACK_WAIT_S or self._end("no answered turn-on")
    if self.lamp_lost is None:   # unreadable for a moment, or the hold dropped for a model-frame gap: wait, never start
      self.lamp_lost = now
    return now - self.lamp_lost <= WEB_LAMP_GRACE_S or self._end("the lamp stopped")

  def _end(self, why):
    self.why = why
    return False
