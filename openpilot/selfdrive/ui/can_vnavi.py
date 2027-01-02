"""Read-only NewUi guidance. Never feed a display decision back into ATC."""
import math
from typing import NamedTuple

from openpilot.selfdrive.carrot.deceleration_source import external_navigation_connected


class Guidance(NamedTuple):
  turn: int  # carState codes 1/2 left/right, 3/4 left/right fork, 6 tollgate, 7 U-turn
  distance: float


def _current(sm, service, start, now, max_age):
  return (sm.valid.get(service, False) and sm.alive.get(service, False)
          and sm.recv_frame[service] >= max(1, start) and 0 <= now - sm.recv_time[service] < max_age)


def _app_owns_display(sm, start, now):
  # Use the existing source arbitration (including Navdy). A missing selector
  # is not evidence that the phone disconnected. Never read mixed xTurnInfo.
  if not _current(sm, 'carrotMan', start, now, .5):
    return True
  cm = sm['carrotMan']
  connected = _current(sm, 'carrotNavi', start, now, 1.5) and sm['carrotNavi'].connected
  return external_navigation_connected(cm.remote, connected, external_navigation_source=cm.externalNavigationSource,
                                       external_navigation_active=cm.externalNavigationActive)


def _maneuver(cs):
  if not cs.canValid or cs.canTimeout or cs.gearShifter != 'drive' or cs.vehicleNaviTurnDistanceUnconfirmed:
    return None
  turn, distance = cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDistance
  route_active = cs.vehicleNaviCurveRouteActive and cs.vehicleNaviCurveRouteState == 1
  # 톨게이트(turn == 6)는 경로 안내 중(0x4B8/0x2A3)뿐 아니라 무경로 주행 중 전방 HDA 톨게이트 감지(0x4A3 TollExist)에서도 표시한다.
  tollgate_ahead = turn == 6 and cs.vehicleNaviTurnSource == 1 and cs.vehicleNaviCurveRouteState in (0, 1)
  if not route_active and not tollgate_ahead:
    return None
  if cs.vehicleNaviTurnSource == 1:
    if turn not in (1, 2, 3, 4, 6, 7):
      return None
  elif cs.vehicleNaviTurnSource == 2 and not cs.vehicleNaviTurnDisplayType:
    if turn == -1 and cs.vehicleNaviAdasisForkSide in (1, 2):
      turn, distance = cs.vehicleNaviAdasisForkSide + 2, cs.vehicleNaviAdasisForkDistance
    elif turn not in (1, 2):
      return None
    if distance > 2000:
      return None
  else:
    return None
  return Guidance(turn, distance) if math.isfinite(distance) and distance > 0 else None


class CanVnavi:
  """Consume fresh vehicle guidance. Only inferred city turns can finish early."""

  def __init__(self):
    self.reset()

  def reset(self):
    self._last = None
    self._stamp = 0.
    self._rotation = 0.
    self._done = False

  def update(self, sm, start, now):
    if not _current(sm, 'carState', start, now, .25):
      self.reset()
      return None
    cs = sm['carState']
    item = _maneuver(cs)
    if item is None:
      self.reset()
      return None
    # Raw offsets accumulate wheel-distance error. Only retire the *same*
    # selected turn once the car has rotated into it near the mapped point.
    # Keep explicit TBT and branch guidance on their own CAN lifetimes.
    if cs.vehicleNaviTurnSource == 2 and item.turn in (1, 2):
      self._advance(item, sm.recv_time['carState'], cs.vEgo, cs.yawRate)
    else:
      self.reset()
    if self._done or _app_owns_display(sm, start, now):
      return None
    return item

  def _advance(self, item, stamp, speed, yaw):
    dt = stamp - self._stamp
    if (not self._last or self._last.turn != item.turn or item.distance > self._last.distance + 5
        or not 0 <= dt < .25):
      self.reset()
    elif not self._done and dt > 0 and item.distance <= 75 and math.isfinite(speed) and speed > 1:
      # Integrate signed yaw, not wheel angle. Countersteer cancels the
      # previous rotation. Reject sensor spikes, stops and repeated UI frames.
      if math.isfinite(yaw) and abs(yaw) < math.pi:
        signed_yaw = yaw if item.turn == 1 else -yaw
        self._rotation = max(0., self._rotation + signed_yaw * dt)
        near = min(25., max(15., 2 * speed))
        self._done = item.distance <= near and self._rotation >= math.radians(45)
    self._last, self._stamp = item, stamp
