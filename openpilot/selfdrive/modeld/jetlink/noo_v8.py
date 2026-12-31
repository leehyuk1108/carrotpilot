"""Springbok NOO v8 on the comma: the route corrections of the model's outputs, and the steering in a right turn.

The file is Springbok with a route branch: its outputs are Springbok's, followed by those of the lateral plan and action as
the route has them. Without a route those are Springbok's own but for 0.001. It takes the map and the 47 guidance values of
N16, so the Jetson runs it as another N16 model. From ssikssik/ssikssik-pilot a928fd0e (MIT, Copyright (c) 2018, Comma.ai, Inc.):
RightTurn is noo_readout.py without its Parallax half, with the weights of weights7.json and weights8.json, and Guidance is
NavigationInputTracker of navigation/helpers.py.
"""
from collections import deque
from dataclasses import dataclass
from itertools import islice
import math
import time

import numpy as np

from openpilot.selfdrive.navigation.helpers import VALHALLA_COMMAND_COUNT, guidance_speed, navigation_input, valhalla_type

SPRINGBOK_NOO = '0e42a00ec008efcce119cbafecf3f4924102316671b2625ca919a4bf8f5ba030'
# The lateral columns of the 33 x 15 plan (position, velocity and acceleration y, yaw and yaw rate), then the curvature action
LATERAL = np.array([917 + 15 * i + j for j in (1, 4, 7, 11, 14) for i in range(33)] + [2062])
CORRECTED = slice(22040, 22206)
MAX_DISTANCE = 3000.  # m. ssikssik gives the model no maneuver farther away; at 50 km it steers for one.
RIGHT, LEFT = 10, 15  # Valhalla commands
RIGHT_TURNS, TURNS = (10, 11), (10, 11, 14, 15)  # sharp ones as well
FRESH = .15  # s
# s: how far ahead the end of a picture may lie. It is the start and a fixed readout (22.85 ms at the most, camerad/sensors), and a C3X
# has the picture up to 12 ms before that. Without this such a frame got no route: 222 of 1200 in a Bolt on 2026-12-31.
EARLY = .025

TEMPORAL = np.array([0.48050146064319915, 0.5469436517943339, -0.06951101132545222])
RECOVERY = np.array([0.9493300703876095, 1.4046784858802928, 0.022967464797489144, 0.8572981610407735, -1.5345514021347118])
LOSS = np.array([0.062048486725761985, 0.04445369596024397, 0.017594790765371803, -0.01873768150277667])


class RightTurn:
  """The curvature to ask for in a right turn, or None outside of one. Called with every frame."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.last = None
    self.grace = 0
    self.base = deque(maxlen=6)
    self.history = deque(maxlen=35)
    self.delay = 0.29
    self.peak = 0.0
    self.phase = 0
    self.yaw = 0.0
    self.travel = 0.0
    self.tail = 0.0
    self.mix = 0.0
    self.smooth = 0.11
    self.prev = None
    self.loss = 0.0

  def _estimate(self, k):
    if len(self.history) < 22:
      return
    pairs = np.array(self.history)
    commands = pairs[:, 0]
    obs = np.r_[pairs[:, 1], k]
    # Fit the time delay to past outputs alone, excluding current output.
    lags = np.arange(0.17, 0.421, 0.005)
    ii = np.arange(max(11, len(commands) - 9), len(commands))
    sampled = np.interp(ii[None, :] + 0.5 - (lags[:, None] - 0.08) / 0.05, np.arange(len(commands)), commands)
    r = np.exp(-0.05 / 0.08)
    residual = obs[ii + 1] - r * obs[ii] - (1 - r) * sampled
    if np.ptp(obs[ii + 1]) > 0.002 and max(obs[ii + 1]) > 0.002:
      best = lags[(residual**2).mean(1).argmin()]
      self.delay += 0.47 * (best - self.delay)

  def select(self, frame, timestamp, v, k, row, command):
    """timestamp: ns. v: m/s. k: curvature driven, 1/m, right is positive. row: the corrected outputs. command: of an active route."""
    # All of this counts frames of 50 ms. The original steers by a first frame too, but its curvature is as noisy as the
    # model's, and a camera with 23 and 77 ms in turn (Ioniq 5) would have nothing else.
    first = self.last is None or frame != self.last[0] + 1 or not 35e6 <= timestamp - self.last[1] <= 65e6
    if first:
      self.reset()
    self.last = (frame, timestamp)
    self.smooth = 0.11 + np.interp(np.exp(float(row[1563])), [0.15, 0.25], [0, 0.22])
    raw = float(row[2062]) / max(2.5, v) ** 2
    self.prev = raw if self.prev is None else self.prev + (1 - np.exp(-0.05 / self.smooth)) * (raw - self.prev)
    right = command == RIGHT
    if command is not None and not right or v <= 2.5 or k < -0.015 or self.travel > 88:
      self.phase = 0
      self.peak = self.yaw = self.travel = self.tail = self.mix = 0.0
    if right and not self.phase and v > 2.5 and k >= -0.015:
      self.phase = 1
    # A turn can be under way before the distance cue expires.
    self.grace = 0 if right else self.grace + 1
    continuing = self.peak >= 0.028 or (self.grace <= 24 and self.peak >= 0.014 and k >= 0.010 and self.yaw >= 0.028)
    if self.phase and not right and not continuing:
      self.phase = 0
      self.peak = self.yaw = self.travel = 0.0
    request = self.prev
    if self.phase:
      self._estimate(k)
      self.peak = max(self.peak, k)
      self.yaw += max(k, 0) * v * 0.05
      if self.peak > 0.028:
        self.travel += v * 0.05
      if self.phase == 1 and self.peak > 0.035 and self.yaw > 0.75 and k < self.peak * 0.68:
        self.phase = 2
      self.mix = min(1.0, self.mix + 0.08)
      if self.travel > 76:
        self.mix = min(self.mix, max(0, (88 - self.travel) / 12))
      base = self.prev
      # Only after a right turn has physically started. No reuse of a
      # cancelled route, map or turn instruction. Fade with observed yaw.
      if not right and self.peak >= 0.014 and self.yaw >= 0.028:
        self.loss = min(1.0, self.loss + 0.125)
      else:
        self.loss *= 0.81
      if self.loss > 0.001 and self.phase == 1 and self.prev > 0.0:
        gate = np.clip((0.99 - self.yaw) / 0.37, 0.0, 1.0) * np.clip((k - 0.010) / 0.010, 0.0, 1.0)
        x = np.array([self.prev * v * v, k * v * v, (self.prev - k) * v * v, self.prev * 30])
        base += float(np.clip(x @ LOSS, 0.0, min(0.25, 0.12 * self.prev * v * v)) * self.loss * gate / v**2)
      self.base.append(base)
      timed = base
      if len(self.base) == 6 and max(self.base) > 0.0005:
        slope = np.array([(base - self.base[-1 - j]) / (j * 0.05) for j in (1, 3, 5)])
        change = (self.delay - 0.29) * float(TEMPORAL @ slope)
        # A falling request with the lane still curving right is not a
        # straight-line recovery. Do not advance the unwind in this phase.
        if self.peak > 0.035 and self.yaw > 0.75 and k > 0.012 and slope[1] < 0:
          change = max(0.0, change)
        timed += np.clip(change, -0.40 / v**2, 0.40 / v**2)
      if self.phase == 2:
        timed += self._recover(v, k, row, timed)
      request = self.prev + self.mix * (timed - self.prev)
    else:
      self.loss = 0.0
      self.base.clear()
      self.delay = 0.29
    self.history.append([request, k])
    return float(request) if self.phase and not first else None

  def _recover(self, v, k, row, timed):
    """At the end of the turn, by the lane that it ends in."""
    left, right_line = float(row[66]), float(row[132])
    e = 0.5 * (left + right_line)
    ahead = 0.5 * float(row[82] + row[148])
    heading = (ahead - e) / 12
    ok = 2.35 <= right_line - left <= 4.5 and abs(e) < 1.7 and abs(heading) < 0.18 and max(row[531], row[533]) > -2.2
    target = np.clip((0.047 - k) / 0.032, 0.0, 1.0) if ok else 0.0
    self.tail += np.clip(target - self.tail, -0.12, 0.055)
    candidate = float(RECOVERY @ [e, heading * v, k * v * v, self.delay * heading * v, self.delay * k * v * v]) / v**2
    delta = np.clip(candidate - timed, -1.05 / v**2, 1.05 / v**2)
    # Keep the steering for the bend until it has nearly straightened.
    if delta < 0 and ahead > 0.25:
      delta *= np.clip((0.020 - k) / 0.010, 0.0, 1.0)
    # Favor a positive forward lane offset at the end of a right turn.
    preview = np.clip((ahead - 0.40) / 0.7, 0.0, 1.0) if ok else 0.0
    lift = np.clip((k - 0.004) / 0.012, 0.0, 1.0)
    return self.tail * (0.90 * delta + 0.17 * preview * lift / v**2)


class Guidance:
  """The 47 guidance values as this model had them in ssikssik's cars: nothing farther than 3 km and no notifications (28 is a
  ferry to Valhalla), and a turn that the car has come up to stays, at 0 m, while the car may still be about to take it."""
  NEAR = 60.0  # m, from where on the way to the turn is followed
  NEAR_AGE = 5.0  # s
  AT_TURN = (20.0, 4.0)  # m and s in motion that it stays
  AT_WIDE_TURN = (35.0, 6.0)  # with the map, unless it is to the right
  STANDING_MAX = 60.0  # s
  MOVING = 0.5  # m/s
  SPEED_MAX = 60 / 3.6  # m/s: faster, the car goes straight on

  def __init__(self):
    self.reset()

  def reset(self):
    self.at = self.route = None
    self.turn = None  # the command that is followed to its place
    self.near = None  # when it was last ahead, within NEAR
    self.there = None  # [since when, s in motion, m] at its place

  def update(self, maneuvers, traveled, now, speed, route, drawn):
    """maneuvers and traveled: as navigation_input takes them. drawn: the model gets the map as well."""
    navigation_input(maneuvers, traveled)  # refuses malformed ones
    if self.at is None or route != self.route or not 0 <= now - self.at < 2:
      self.reset()
    dt = 0.0 if self.at is None else now - self.at
    self.at, self.route = now, route
    turn, distance = (self._command(maneuvers[0]), maneuvers[0].distance) if len(maneuvers) else (None, 0.0)
    if not 0 <= distance <= MAX_DISTANCE + traveled:
      turn = None
    if turn != self.turn:
      self.near = self.there = None
    self.turn = turn
    if turn is None:
      self.at = None  # the next one begins anew
      return self._later(maneuvers, traveled)
    if distance > 0 and distance >= traveled:
      self.near = now if distance <= self.NEAR else None
      if distance > 2:
        self.there = None
      return self._encode(turn, distance - traveled)
    if turn not in TURNS and (later := self._later(maneuvers, traveled)).any():
      self.there = None
      return later
    if not (0 < distance <= self.NEAR or self.near is not None and (self.there is not None or now - self.near <= self.NEAR_AGE)):
      self.there = None
      return self._later(maneuvers, traveled)
    if self.there is None:
      self.there = [now, dt if speed >= self.MOVING else 0.0, max(0.0, traveled - distance)]
    elif speed >= self.MOVING:
      self.there[1] += dt
      self.there[2] += speed * dt
    metres, seconds = self.AT_WIDE_TURN if drawn and turn not in RIGHT_TURNS else self.AT_TURN
    since, moving, moved = self.there
    if turn in TURNS and speed > self.SPEED_MAX or moved > metres or moving > seconds or now - since > self.STANDING_MAX:
      return self._later(maneuvers, traveled)
    return self._encode(turn, 0.0)

  @staticmethod
  def _command(maneuver):
    command = None if maneuver.type == 'notification' else valhalla_type(maneuver.type, maneuver.modifier)
    return command if command is not None and command > 6 else None

  def _later(self, maneuvers, traveled):
    for maneuver in islice(maneuvers, 1, None):
      distance = maneuver.distance
      if distance > 0 and 0 <= distance - traveled <= MAX_DISTANCE and (command := self._command(maneuver)) is not None:
        return self._encode(command, distance - traveled)
    return np.zeros(VALHALLA_COMMAND_COUNT + 1, dtype=np.float32)

  @staticmethod
  def _encode(command, distance):
    navigation = np.zeros(VALHALLA_COMMAND_COUNT + 1, dtype=np.float32)
    navigation[command], navigation[-1] = 1, distance / 100
    return navigation


@dataclass(frozen=True)
class Motion:
  """How the car moved when a frame was taken."""
  frame: int
  timestamp: int  # ns
  speed: float  # m/s
  curvature: float  # 1/m, right is positive
  until: float  # monotonic s: too old then to steer by


class Navigation:
  """One per connection to a Jetson that runs this model."""

  def __init__(self):
    self.guidance = Guidance()
    self.turn = RightTurn()
    self.motion = None
    self.until = self.map_until = math.inf  # monotonic s: how long the guidance and the map of this frame may be sent
    self.command = None
    self.maneuver = None  # (Valhalla command, m): what the model is told to follow with this frame, however far
    self.turning = False

  def prepare(self, views, motion):
    """The route inputs of this frame, as filled for the model. motion: see motion(). They wait here for the reply.
    Whether the model gets the guidance with this frame, and whether the map."""
    navigation, image = views['navigation'], views['nav_map']
    motion, now = current(motion), time.monotonic()
    routed = motion is not None and now < self.until
    mapped = routed and now < self.map_until
    if not routed:
      navigation.fill(0)
    if not mapped:
      image.fill(0)
    command = navigation[0]
    self.maneuver = (int(np.argmax(command[:-1])), float(command[-1]) * 100) if np.count_nonzero(command[:-1]) == 1 else None
    near = 0 <= command[-1] <= 1 and max(command[RIGHT], command[LEFT]) == 1 and np.count_nonzero(command[:-1]) == 1
    self.motion, self.command = motion, int(np.argmax(command[:-1])) if near and image.any() else None
    return routed, mapped

  def correct(self, outputs):
    """The model's raw outputs with its route corrections in place."""
    corrected = outputs[CORRECTED]
    if not np.isfinite(corrected).all():
      raise ValueError('Invalid NOO v8 outputs')
    outputs[LATERAL] = corrected
    return outputs

  def steer(self, outputs):
    """The curvature for a right turn, or None to leave the model's."""
    curvature, motion = None, current(self.motion)
    if motion is None:
      self.turn.reset()
    else:
      curvature = self.turn.select(motion.frame, motion.timestamp, motion.speed, motion.curvature, outputs, self.command)
    if curvature is not None and not math.isfinite(curvature):
      raise ValueError('Invalid NOO v8 steering')
    if (curvature is not None) != self.turning:
      from openpilot.common.swaglog import cloudlog
      self.turning = curvature is not None
      cloudlog.warning('NOO v8 right turn: %s', self.turning)
    return curvature


def current(motion):
  return motion if motion is not None and time.monotonic() < motion.until else None


class Steering:
  """For modeld, with every output of this model."""
  MIN_SPEED = 2.5  # m/s, by which ssikssik makes a curvature of its lateral acceleration (1 for the other models)

  def __init__(self, noo, curvature):
    self.noo, self.curvature = noo, curvature

  def take(self):
    """The curvature to ask for now, or None to leave the model's. Too late for it, this frame counts for no later one either."""
    if current(self.noo.motion) is None:
      self.noo.turn.reset()
      return None
    return self.curvature


def camera_clock():
  """Camera times count the time that the device slept, monotonic() does not."""
  return time.clock_gettime(time.CLOCK_BOOTTIME) if hasattr(time, 'CLOCK_BOOTTIME') else time.monotonic()


def motion(sm, camera):
  """How the car moves with this frame, or None where a right turn cannot be followed. The model gets no route then either."""
  now, cs = time.monotonic(), sm['carState']
  picture = camera_clock() - camera.timestamp_eof * 1e-9
  if picture < -EARLY:
    return None
  ages = [max(0., picture)]
  for service in ('carState', 'carControl'):
    if not (sm.valid[service] and sm.alive[service]):
      return None
    ages += [now - sm.recv_time[service], now - sm.logMonoTime[service] * 1e-9]
  if (str(cs.gearShifter) != 'drive' or not all(0 <= age < FRESH for age in ages) or
      not (sm.valid['liveCalibration'] and sm.alive['liveCalibration'] and str(sm['liveCalibration'].calStatus) == 'calibrated')):
    return None
  v, k = guidance_speed(cs.vEgo), sm['carControl'].currentCurvature
  if v is None or not math.isfinite(k):
    return None
  return Motion(camera.frame_id, camera.timestamp_eof, v, k, now + FRESH - max(ages))
