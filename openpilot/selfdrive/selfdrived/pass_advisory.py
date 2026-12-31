"""Traverse mirror-check reminders. Alert-only state, with no vehicle command or lane-clear verdict."""
import math

from openpilot.cereal import log
from openpilot.selfdrive.car.stock_lane_markings import stock_lane_sample_fresh
from openpilot.selfdrive.carrot.pass_conditions import current_highway, pass_link_status
from openpilot.selfdrive.carrot.deceleration_display import deceleration_pick
from openpilot.selfdrive.selfdrived.events import ET, EmptyAlert

NOTICE_S = 2.0
FOLLOW_S = 4.0
RETURN_WAIT_S = 6.0
COOLDOWN_S = 60.0
TBT_BEAR_RIGHT, NAV_EXIT_RIGHT = 18, 23
CHECKS = {"left": log.OnroadEvent.EventName.overtakeLeftCheck, "right": log.OnroadEvent.EventName.overtakeReturnCheck}
CHECK_TYPES = ("overtakeLeftCheck/warning", "overtakeReturnCheck/warning")
SOURCES = ("carControl", "radarState", "longitudinalPlan",
           "modelV2", "driverMonitoringState", "carrotMan")


def _eligible(state, cs, now, *, pending_right=False):
  if not (state.enabled and state.active and state.state_machine.state == log.SelfdriveState.OpenpilotState.enabled and
          state.CP.carFingerprint == "CHEVROLET_TRAVERSE" and
          cs.canValid and not cs.canTimeout and cs.blindspotApproach.valid and 0 <= now - state.car_state_time_s <= .3):
    return False
  sm = state.sm
  if not all(sm.valid[s] and sm.alive[s] and sm.recv_frame[s] > 0 and
             0 <= now - sm.logMonoTime[s] / 1e9 <= .3 for s in SOURCES):
    return False
  plan, cc, nav = sm["longitudinalPlan"], sm["carControl"], sm["carrotMan"]
  if not current_highway(nav, round(now * 1e9)):
    return False
  if not (cc.latActive and cc.longActive and cs.gearShifter == "drive" and
          cs.stockLaneMarkings.supported and stock_lane_sample_fresh(cs) and cs.brakeLightsValid):
    return False
  if (cs.gasPressed or cs.brakePressed or cs.hazardLights or (cs.rightBlinker and not pending_right) or plan.fcw or plan.shouldStop or
      plan.cutInEarlyCut > 0 or sm["modelV2"].meta.laneChangeBsmAbort != "none"):
    return False
  dm = sm["driverMonitoringState"]
  if (dm.dm2Disabled or dm.lockout or dm.alwaysOnLockout or dm.cameraUnavailable or dm.noResponseForceDecel or
      dm.visionPolicyState.isDistracted or not dm.visionPolicyState.faceDetected):
    return False
  radar = sm["radarState"]
  err = radar.radarErrors
  if (err.canError or err.radarFault or err.wrongConfig or err.radarUnavailableTemporary or
      not 0 <= now - radar.liveTracksMonoTime / 1e9 <= .3 or radar.leadCutInRisk.status):
    return False
  if not (70 <= cs.vEgo * 3.6 <= 145 and 70 <= cs.vCruise <= 160 and cs.vCruise - 1 <= plan.cruiseTarget <= 160
          and cs.vCruise - 1 <= nav.desiredSpeed <= 250):
    return False
  if 0 < nav.xDistToTurn <= 1000 or 0 < nav.xSpdDist <= 1000 or 0 < nav.sdiDist <= 1000:
    return False
  # An exit to the right that Naver tells without an xTurnInfo, and a lane change the route asks for just now
  meta, sign = sm["modelV2"].meta, nav.laneEstimate.navi
  if nav.atcType.startswith("highway") or nav.nTBTTurnType == TBT_BEAR_RIGHT and (
      sign.visible and 0 < sign.distanceM <= 1000 or meta.navInputCommand == NAV_EXIT_RIGHT and 0 < meta.navInputDistance <= 1000):
    return False
  pick = deceleration_pick(cs, state, cc, plan, nav)
  return pick is None or (pick.state.phase == "complete" and pick.target_kph >= cs.vCruise)


def _target(sm, cs):
  return min(cs.vCruise, sm["carrotMan"].nRoadLimitSpeed)


def _side_objection(sm, cs, left):
  """A quiet side is only a prerequisite for asking the driver to look."""
  meta, radar = sm["modelV2"].meta, sm["radarState"]
  lanes = sm["carrotMan"].laneEstimate
  if lanes.agreement < 0:
    return True
  if not sm["longitudinalPlan"].signalDetectionSuspended and (lanes.leftSource != "camera" or lanes.laneFromLeft != (2 if left else 1)):
    return True
  if left:
    if (cs.stockLaneMarkings.left != 0 or cs.leftBlindspot or cs.blindspotApproach.left.lit or
        not meta.laneChangeAvailableLeft or meta.laneChangeObstacleLeft or not 2.7 <= meta.laneWidthLeft <= 4.7):
      return True
    objects = (radar.leadLeft, *radar.leadsLeft)
  else:
    if (cs.stockLaneMarkings.right != 0 or cs.rightBlindspot or cs.blindspotApproach.right.lit or
        not meta.laneChangeAvailableRight or meta.laneChangeObstacleRight or not 2.7 <= meta.laneWidthRight <= 4.7):
      return True
    objects = (radar.leadRight, *radar.leadsRight)
  for obj in objects:
    if obj.status and (not math.isfinite(obj.vLead) or not math.isfinite(obj.dRel) or
                       obj.dRel < 2.5 * cs.vEgo or obj.vLead * 3.6 < _target(sm, cs) - 3):
      return True
  return False


def _slower_lead(sm, cs):
  plan = sm["longitudinalPlan"]
  lead = sm["radarState"].leadOne
  # Behind a steady lead the plan is by turns the lead's and the set speed's. That it is the lead that holds us, our speed tells then: with it
  # and no longer rising, well below a target nothing else has lowered (_eligible).
  held = plan.longitudinalPlanSource == "lead0" or \
    plan.longitudinalPlanSource == "cruise" and lead.vLead - cs.vEgo < 1 and cs.aEgo < .4
  if (held and plan.hasLead and lead.status and lead.radar and
      lead.radarTrackId >= 0 and 1.1 * cs.vEgo < lead.dRel < 3.5 * cs.vEgo and
      0 < lead.vLead * 3.6 <= _target(sm, cs) - 10 and abs(lead.vLead - cs.vEgo) < 2 and
      cs.vEgo * 3.6 <= _target(sm, cs) - 8 and not _side_objection(sm, cs, True)):
    return lead.radarTrackId
  return None


class PassAdvisory:
  """Two-second notices expire silently. Observe a separate left signal and model change before considering return."""
  def __init__(self, link_status=pass_link_status):
    self.link_status = link_status
    self.last_time = None
    self.cooldown = 0.
    self._cancel()

  def _cancel(self):
    self.phase = "idle"
    self.track = None
    self.since = None
    self.deadline = 0.
    self.right_seen = None
    self.notice = None

  @property
  def notice_id(self):
    return round(self.since * 1e9) if self.phase in ("left", "right") else 0

  def publish_check(self, ss, selected):
    # No text parsing or alert-only path into the lane change state machine.
    if self.notice is not None and selected.alert_type == CHECK_TYPES[0 if self.notice == "left" else 1]:
      ss.passCheckStartMonoTime = self.notice_id
      ss.passCheckDirection = self.notice

  def add_event(self, state, cs, now):
    current = state.AM.current_alert
    busy = current is not EmptyAlert and current.alert_type not in CHECK_TYPES
    busy = busy or state.events.contains(ET.WARNING) or cs.leftBlindspot or cs.rightBlindspot
    busy = busy or log.OnroadEvent.EventName.modelLaneChange in state.events.names   # it would hide the check from this tick on
    self.notice = None
    side = self.update(state, cs, now, obscured=busy)
    if side is not None and ET.WARNING in state.state_machine.current_alert_types:
      self.notice = side
      state.events.add(CHECKS[side])
    else:
      # Ordinary alerts are held for one extra tick. Drop a cancelled check immediately.
      for key in CHECK_TYPES:
        state.AM.alerts.pop(key, None)

  def update(self, driver, cs, now, obscured=False):
    if self.last_time is None or now < self.last_time:
      self.cooldown = 0.
      self._cancel()
    elif now - self.last_time > .35:
      self._cancel()
    self.last_time = now
    if self.phase == "idle" and now < self.cooldown:
      return None
    sm = driver.sm
    meta = sm["modelV2"].meta
    # A matching lever may arrive before the BCM handoff is acknowledged.
    # Keep the check live only for the pending side and its original window.
    handoff = bool(self.notice_id and meta.passSignalStartMonoTime == self.notice_id and now < self.since + NOTICE_S)
    if (self.phase != "idle" and now >= self.deadline) or not _eligible(driver, cs, now, pending_right=handoff and self.phase == "right"):
      self._cancel()
      return None
    # Only touch the dongle status when a prompt is about to be shown or
    # is already on screen. Never interrupt an ongoing change here.
    proposing = ((self.phase == "idle" and self.since is not None and now - self.since >= FOLLOW_S) or
                 (self.phase == "passed" and self.since is not None and now - self.since >= RETURN_WAIT_S))
    if (proposing or self.notice_id) and self.link_status(round(now * 1e9)) is None:
      self._cancel()
      return None
    blocked = obscured
    state = str(meta.laneChangeState)
    if self.notice_id and meta.passNudgeCancelled == self.notice_id:
      self._cancel()
      return None
    # The Traverse lamp output does not assert the stalk. Only a matching, confirmed
    # change can start return tracking without a stalk edge.
    if (self.phase == "left" and meta.passNudgeAccepted == self.notice_id and
        state == "laneChangeStarting" and meta.laneChangeDirection == "left"):
      self.phase, self.deadline = "changing", now + 12.
    if self.phase == "left" and cs.leftBlinker and not handoff:
      self.phase, self.deadline = "signal", now + 12.
    if self.phase == "signal" and state == "laneChangeStarting" and meta.laneChangeDirection == "left":
      self.phase = "changing"
    if self.phase == "changing" and state == "laneChangeFinishing" and meta.laneChangeDirection == "left":
      self.phase = "finishing"
    if self.phase == "finishing" and state == "off":
      self.phase, self.deadline, self.since = "passing", now + 60., None
    if self.phase in ("signal", "changing", "finishing"):
      if meta.laneChangeDirection == "right" or (self.phase != "signal" and state == "off"):
        self._cancel()
      return None

    if state != "off" or (cs.leftBlinker and not (handoff and self.phase == "left")) or meta.desire != "none":
      self._cancel()
      return None
    if self.phase == "left":
      if blocked or _slower_lead(sm, cs) != self.track:
        self._cancel()
        return None
      return "left" if now < self.since + NOTICE_S else None
    if self.phase == "idle":
      track = None if blocked else _slower_lead(sm, cs)
      if track is None or track != self.track:
        self.track, self.since = track, now
      elif now - self.since >= FOLLOW_S:
        self.phase, self.since, self.deadline = "left", now, now + 10.
        self.cooldown = now + COOLDOWN_S
        return "left"
      return None

    # Seeing the old lead in front on the right, then a receding BSM report, is stronger evidence than
    # a missing radar track. Neither identifies the rear gap. Never turn a timeout into permission.
    if self.phase == "passing":
      if self.right_seen is not None and now - self.right_seen >= 5:
        self._cancel()
        return None
      for obj in sm["radarState"].leadsRight:
        if obj.status and obj.radar and obj.radarTrackId == self.track and 0 < obj.dRel < 20 and obj.vRel < -1:
          self.right_seen = now
      side = cs.blindspotApproach.right
      if self.right_seen is not None and side.lit and side.state == "receding" and side.approachKph < 0:
        self.phase = "passed"
      return None
    if blocked or _side_objection(sm, cs, False):
      if self.phase == "right":
        self._cancel()
      self.since = None
      return None
    if self.phase == "passed":
      if self.since is None:
        self.since = now
      if now - self.since < RETURN_WAIT_S:
        return None
      self.phase, self.since, self.deadline = "right", now, now + NOTICE_S
      self.cooldown = now + COOLDOWN_S
    return "right"
