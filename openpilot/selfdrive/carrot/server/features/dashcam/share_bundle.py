"""Driving data for a shared dashcam clip.

A shared clip is a run of qcamera frames from one route. For every one of those
frames this module records what the car and openpilot were doing at the moment
the frame was taken: speed, the steering wheel angle, the angle the model and
the controller wanted, driver torque, the lead car, and the model's path and
lane lines so the viewer can draw them over the video.

Frames are matched to log messages through ``qRoadEncodeIdx``. loggerd writes
one idx message for every packet it writes to ``qcamera.ts``, so the n-th idx
message of a segment (in ``segmentId`` order) is the n-th frame a decoder gets
from that file. ``segmentId`` itself is not the file position: packets dropped
before the first keyframe are missing from both the file and the log without
renumbering. ``timestampEof`` is when the camera finished the frame. Each frame
takes the newest value of every message logged before that instant, so the
numbers line up with the picture rather than with the encoder's later log time.

The same camera frame is also in ``fcamera.hevc`` when the device records the
original video (RecordRoadCam). ``roadEncodeIdx`` names its packets with the
same ``frameId``, so share.py can send those frames in full quality while the
data stays on the frames the driver picked in the qcamera player.

The output carries no GPS position. Wall-clock time and the car model are kept
so a viewer knows what they are looking at.
"""
from __future__ import annotations

import bisect
import math
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from typing import Any

BUNDLE_VERSION = 1
FPS = 20
FRAMES_PER_SEGMENT = 60 * FPS
MAX_CLIP_SECONDS = 60
MAX_CLIP_FRAMES = MAX_CLIP_SECONDS * FPS
MIN_CLIP_FRAMES = FPS  # one second
# Every other point of the model's 33 keeps the drawn path smooth at half the size.
MODEL_POINTS = tuple(range(0, 33, 2))
MAX_ANGLE_DEG = 900.0

# Native onroad camera profiles (selfdrive/ui, web home_drive.js).
CAMERA_PROFILES = {
  "os04c10": {"width": 1344, "height": 760, "focal": 1141.5},
  "ar0231": {"width": 1928, "height": 1208, "focal": 2648.0},
  "ox03c10": {"width": 1928, "height": 1208, "focal": 2648.0},
}
DEFAULT_CAMERA = CAMERA_PROFILES["ar0231"]
DEFAULT_HEIGHT_M = 1.22

FLAG_ENABLED = 1 << 0
FLAG_LAT_ACTIVE = 1 << 1
FLAG_LONG_ACTIVE = 1 << 2
FLAG_STEER_PRESSED = 1 << 3
FLAG_GAS = 1 << 4
FLAG_BRAKE = 1 << 5
FLAG_LEFT_BLINKER = 1 << 6
FLAG_RIGHT_BLINKER = 1 << 7
FLAG_STANDSTILL = 1 << 8
FLAG_LEAD = 1 << 9
FLAG_LEAD_RADAR = 1 << 10
FLAG_EXPERIMENTAL = 1 << 11

WANTED = frozenset((
  "initData", "carParams", "roadCameraState", "carState", "controlsState", "carControl",
  "selfdriveState", "modelV2", "radarState", "liveParameters", "liveCalibration",
  "longitudinalPlan", "carrotMan",
))
# Why openpilot was holding the speed down, one small number per frame (0: nothing to say). The viewer shows it while
# the car slows. Planner causes come first (the car ahead, a stop), then the speed caps the C4 badge shows
# (deceleration_display), then a set speed below the current speed.
DECEL_CODES = {
  "lead": 1, "lead2": 2, "cutin": 3, "red": 4, "stop": 5, "set": 6,
  "cam": 10, "section": 11, "bump": 12, "police": 13, "school": 14, "turn": 15, "route": 16, "vturn": 17,
  "road": 18, "waze": 19, "model": 20,
}
STOP_X_STATES = (3, 5, 6)  # XState e2eStop, e2eStopped, e2eStopPrepare (carrot_functions.py)
# Everything a clip reads from an rlog; the reader may drop the rest as it goes.
READ_TYPES = WANTED | {"qRoadEncodeIdx", "roadEncodeIdx"}
KEYFRAME_FLAG = 0x8  # V4L2_BUF_FLAG_KEYFRAME
STOP_CHECK_EVERY = 2000


class ShareBundleError(ValueError):
  pass


class ShareStopped(Exception):
  """The car turned on while a clip was being built."""


@dataclass(frozen=True)
class SegmentSpan:
  """Frames ``first``..``last`` (inclusive, decoder order) of one segment's qcamera."""
  name: str
  first: int
  last: int

  @property
  def frames(self) -> int:
    return self.last - self.first + 1


MAX_SPANS = 3
END_SLACK_S = 1.0   # the player's length can run past the last frame (an audio tail); the UI may end the range there


def plan_spans(route_segments: list[str], start_segment: str, start_s: float, end_s: float,
               frame_times: Callable[[str], list[float]],
               start_length: Callable[[], float | None] | None = None) -> list[SegmentSpan]:
  """Turn a range given relative to ``start_segment`` into per-segment frame spans.

  Times are the player's clock. The player shows qcamera.ts copied as it is, so each frame plays at its own
  time stamp (loggerd writes the frame's end-of-frame time), not at its position / 20: a frame the camera
  dropped leaves a gap in time, not a shift. ``frame_times(name)`` gives the time of every frame of a
  segment's video from its first frame, in seconds; it is asked only for segments the range reaches. A frame
  is in the range when its time is within half a frame of [start, end). The next segment's first frame comes
  one frame after the last one of this segment. The start segment ends where ``start_length()`` says (asked
  after its frame times): where the share sheet drew its end, the player's length of it. Its frames past that
  are not in the range, a start past it is refused, and the next segment starts there, so audio running on past
  the last frame never lets the next segment's video into a range that ends before it on the sheet. When it says
  None (not known) the range may not run into the next segment; without ``start_length`` the start segment ends
  one frame after its last frame, like the others. ``route_segments`` lists the route's segment folder names in
  order. The range may run into the following segments but never skips a missing one. Past the last segment on
  the device, a range ending within END_SLACK_S of its last frame ends there (the player plays audio that long).
  """
  if start_segment not in route_segments:
    raise ShareBundleError("segment not found")
  if not (math.isfinite(start_s) and math.isfinite(end_s)):
    raise ShareBundleError("bad range")
  start_frame = max(0, int(math.floor(start_s * FPS)))
  end_frame = int(math.ceil(end_s * FPS)) - 1
  count = end_frame - start_frame + 1
  if count < MIN_CLIP_FRAMES:
    raise ShareBundleError("clip too short")
  # In seconds: a whole minute that starts between two frames touches one more, which is cut off below.
  if end_s - start_s > MAX_CLIP_SECONDS + 1e-3:
    raise ShareBundleError("clip too long")

  base = route_segments.index(start_segment)
  base_number = _segment_number(start_segment)

  def has(offset: int) -> bool:
    idx = base + offset
    return idx < len(route_segments) and _segment_number(route_segments[idx]) == base_number + offset

  def segment_at(offset: int) -> str:
    if not has(offset):
      raise ShareBundleError("the range runs into a segment that is not on the device")
    return route_segments[base + offset]

  half = 0.5 / FPS
  spans: list[SegmentSpan] = []
  offset = 0
  clock = 0.0  # where this segment's first frame plays on the start segment's clock
  known_end = True
  while True:
    if offset >= MAX_SPANS:
      raise ShareBundleError("the log does not cover the range")
    name = segment_at(offset)
    times = [clock + t for t in frame_times(name)]
    if not times:
      raise ShareBundleError("the log does not cover the range")
    video_end = times[-1] + 1.0 / FPS
    segment_end = video_end
    if offset == 0:
      sheet_end = start_length() if start_length else video_end
      if sheet_end is None:
        known_end = False
      else:
        segment_end = sheet_end
      if start_s >= segment_end - half:
        raise ShareBundleError("start is past the segment")
    first = bisect.bisect_left(times, start_s - half)
    # the range's end takes half a frame either way; the segment's end does not: a frame shown just before it is in
    last = min(bisect.bisect_left(times, end_s - half), bisect.bisect_left(times, segment_end)) - 1
    if first <= last:
      spans.append(SegmentSpan(name, first, last))
    clock = segment_end
    if end_s - half <= clock:
      break
    if not has(offset + 1):
      if end_s - video_end <= END_SLACK_S:
        break   # the player's audio can run on a little past the last frame of the route's last segment
      raise ShareBundleError("the range runs into a segment that is not on the device")
    if not known_end:
      raise ShareBundleError("the segment's end is not known")
    offset += 1
  # The times decide which frames, but the clip is held to the frame limits: a range of exactly 60 s whose frames
  # run a little fast can hold 1201, and one with dropped frames fewer than asked.
  extra = sum(s.frames for s in spans) - MAX_CLIP_FRAMES
  while extra > 0:
    last = spans[-1]
    cut = min(extra, last.frames)
    if cut == last.frames:
      spans.pop()
    else:
      spans[-1] = SegmentSpan(last.name, last.first, last.last - cut)
    extra -= cut
  if sum(s.frames for s in spans) < MIN_CLIP_FRAMES:
    raise ShareBundleError("the log does not cover the range")
  return spans


def _segment_number(segment: str) -> int:
  try:
    return int(segment.rsplit("--", 1)[1])
  except (IndexError, ValueError) as exc:
    raise ShareBundleError("bad segment name") from exc


def _f(value: Any, default: float = 0.0) -> float:
  try:
    out = float(value)
  except (TypeError, ValueError):
    return default
  return out if math.isfinite(out) else default


def _r(value: float, digits: int) -> float:
  out = round(value, digits)
  return 0.0 if out == 0 else out


def _text(value: Any, limit: int = 80) -> str:
  if isinstance(value, bytes):
    value = value.decode("utf-8", errors="replace")
  return " ".join(str(value or "").split())[:limit]


def _enum_name(value: Any) -> str:
  raw = getattr(value, "raw", value)
  name = str(value)
  return name if not name.isdigit() else str(raw)


def _set_speed(cs: Any) -> float:
  """Cruise set speed in m/s. carState.vCruiseCluster is km/h (255 = not set); cruiseState.speed is m/s."""
  kph = _f(getattr(cs, "vCruiseCluster", 0.0))
  if 1.0 < kph < 250.0:
    return kph / 3.6
  speed = _f(cs.cruiseState.speed)
  return speed if 0.3 < speed < 70.0 else 0.0


class _State:
  """Newest value of every message the clip needs."""

  def __init__(self) -> None:
    self.car: dict[str, Any] = {}
    self.controls: dict[str, Any] = {}
    self.control: dict[str, Any] = {}
    self.selfdrive: dict[str, Any] = {}
    self.model: dict[str, Any] | None = None
    self.lead: dict[str, Any] = {}
    self.plan: dict[str, Any] = {}
    self.carrot: dict[str, Any] | None = None
    self.params = {"steerRatio": 0.0, "stiffnessFactor": 1.0, "angleOffsetDeg": 0.0, "roll": 0.0, "valid": False}
    self.calib: dict[str, Any] | None = None
    self.car_params: Any = None
    self.sensor = ""
    self.device_type = ""
    self.branch = ""
    self.commit = ""
    self.wall_anchor: tuple[int, int] | None = None  # (logMonoTime, wallTimeNanos)

  def apply(self, which: str, ev: Any) -> None:
    if which == "carState":
      cs = ev.carState
      self.car = {
        "v": _f(cs.vEgo), "a": _f(cs.aEgo), "angle": _f(cs.steeringAngleDeg), "rate": _f(cs.steeringRateDeg),
        "torque": _f(cs.steeringTorque), "pressed": bool(cs.steeringPressed), "gas": bool(cs.gasPressed),
        "brake": bool(cs.brakePressed), "left": bool(cs.leftBlinker), "right": bool(cs.rightBlinker),
        "standstill": bool(cs.standstill), "vSet": _set_speed(cs), "vCruise": _f(getattr(cs, "vCruise", 0.0)),
      }
    elif which == "controlsState":
      ctl = ev.controlsState
      lat_acc_des = lat_acc_act = None
      try:
        if ctl.lateralControlState.which() == "torqueState":
          ts = ctl.lateralControlState.torqueState
          lat_acc_des, lat_acc_act = _f(ts.desiredLateralAccel), _f(ts.actualLateralAccel)
      except Exception:
        pass
      curv, curv_plan = _f(ctl.curvature), _f(ctl.desiredCurvature)
      if lat_acc_des is None:
        # Angle and PID cars log no lateral acceleration: use curvature x speed^2, as the torque controller does.
        v2 = self.car.get("v", 0.0) ** 2
        lat_acc_des, lat_acc_act = curv_plan * v2, curv * v2
      self.controls = {"curv": curv, "curvPlan": curv_plan, "latAccDes": lat_acc_des, "latAccAct": lat_acc_act}
    elif which == "carControl":
      cc = ev.carControl
      self.control = {"lat": bool(cc.latActive), "long": bool(cc.longActive), "torque": _f(cc.actuators.torque), "accel": _f(cc.actuators.accel)}
    elif which == "selfdriveState":
      sd = ev.selfdriveState
      self.selfdrive = {
        "enabled": bool(sd.enabled), "active": bool(sd.active), "state": _enum_name(sd.state),
        "text1": _text(sd.alertText1), "text2": _text(sd.alertText2), "status": _enum_name(sd.alertStatus),
        "experimental": bool(sd.experimentalMode),
      }
    elif which == "longitudinalPlan":
      lp = ev.longitudinalPlan
      self.plan = {
        "source": _enum_name(lp.longitudinalPlanSource), "xState": int(lp.xState), "traffic": int(lp.trafficState),
        "cruiseTarget": _f(lp.cruiseTarget), "lead2Cut": _f(getattr(lp, "lead2PredecelCut", 0.0)),
        "cutInCut": _f(getattr(lp, "cutInEarlyCut", 0.0)), "e2eLong": bool(getattr(lp, "e2eLong", False)),
      }
    elif which == "carrotMan":
      cm = ev.carrotMan
      self.carrot = {
        "desiredSpeed": _f(cm.desiredSpeed), "desiredSource": _text(cm.desiredSource, 16),
        "speedCameraKph": _f(getattr(cm, "speedCameraKph", 0.0)),
        "speedCameraSource": _text(getattr(cm, "speedCameraSource", ""), 16),
        "candidates": [(_text(c.source, 16), _f(c.speedKph), _f(c.targetKph), _f(c.distanceM, -1.0))
                       for c in list(getattr(cm, "decelerationCandidates", []))[:16]],
      }
    elif which == "modelV2":
      self.model = _model_snapshot(ev.modelV2)
    elif which == "radarState":
      lead = ev.radarState.leadOne
      self.lead = {"status": bool(lead.status), "d": _f(lead.dRel), "y": _f(lead.yRel), "v": _f(lead.vLead), "radar": bool(getattr(lead, "radar", False))}
    elif which == "liveParameters":
      lp = ev.liveParameters
      self.params = {
        "steerRatio": _f(lp.steerRatio), "stiffnessFactor": _f(lp.stiffnessFactor, 1.0) or 1.0,
        "angleOffsetDeg": _f(lp.angleOffsetDeg), "roll": _f(getattr(lp, "roll", 0.0)), "valid": bool(lp.valid),
      }
    elif which == "liveCalibration":
      lc = ev.liveCalibration
      if _enum_name(lc.calStatus) in ("calibrated", "1"):
        rpy = [_f(v) for v in lc.rpyCalib]
        height = [_f(v) for v in lc.height]
        if len(rpy) == 3:
          self.calib = {"rpy": [_r(v, 5) for v in rpy], "height": _r(height[0], 3) if height else DEFAULT_HEIGHT_M}
    elif which == "carParams":
      self.car_params = ev.carParams
    elif which == "roadCameraState":
      if not self.sensor:
        self.sensor = _enum_name(ev.roadCameraState.sensor)
    elif which == "initData":
      init = ev.initData
      self.device_type = _enum_name(init.deviceType)
      self.branch = _text(init.gitBranch, 40)
      self.commit = _text(init.gitCommit, 12)[:8]
      wall = int(getattr(init, "wallTimeNanos", 0) or 0)
      if wall > 1_600_000_000 * 10**9:
        self.wall_anchor = (int(ev.logMonoTime), wall)


def _decel_reason(st: _State) -> dict[str, Any]:
  """Why openpilot held the speed down at this moment, as {"decel": code, "decelKph": target or None}."""
  from types import SimpleNamespace as NS
  none = {"decel": 0, "decelKph": None}
  car, sd, cc, plan = st.car, st.selfdrive, st.control, st.plan
  if not sd.get("enabled") or not cc.get("long") or car.get("gas") or car.get("brake"):
    return none
  if plan:
    if plan.get("lead2Cut", 0.0) > 0.01:
      return {"decel": DECEL_CODES["lead2"], "decelKph": None}
    if plan.get("cutInCut", 0.0) > 0.01:
      return {"decel": DECEL_CODES["cutin"], "decelKph": None}
    if plan.get("xState") in STOP_X_STATES:
      return {"decel": DECEL_CODES["red" if plan.get("traffic") == 1 else "stop"], "decelKph": 0}
    if str(plan.get("source", "")).startswith("lead"):
      return {"decel": DECEL_CODES["lead"], "decelKph": None}
  if plan and st.carrot is not None:
    from openpilot.selfdrive.carrot.deceleration_display import deceleration_pick
    from openpilot.selfdrive.carrot.deceleration_source import DECELERATION_SOURCE_LABELS
    carrot = st.carrot
    pick = deceleration_pick(
      NS(vCruise=car.get("vCruise", 0.0), gasPressed=False, brakePressed=False),
      NS(enabled=True), NS(longActive=True), NS(cruiseTarget=plan.get("cruiseTarget", 0.0), e2eLong=plan.get("e2eLong", False)),
      NS(desiredSpeed=carrot["desiredSpeed"], desiredSource=carrot["desiredSource"],
         speedCameraKph=carrot.get("speedCameraKph", 0.0), speedCameraSource=carrot.get("speedCameraSource", ""),
         decelerationCandidates=[NS(source=a, speedKph=b, targetKph=c, distanceM=d) for a, b, c, d in carrot["candidates"]]))
    if pick is not None and pick.state.phase in ("decelerating", "complete"):
      code = DECEL_CODES.get(DECELERATION_SOURCE_LABELS.get(pick.state.source, ""), 0)
      if code:
        kph = pick.target_kph
        return {"decel": code, "decelKph": int(round(kph)) if math.isfinite(kph) and 0 < kph < 250 else None}
  if plan and plan.get("source") == "e2e":
    return {"decel": DECEL_CODES["model"], "decelKph": None}
  v_set = car.get("vSet", 0.0)
  if 0.3 < v_set < 70 and car.get("v", 0.0) > v_set + 0.5:
    return {"decel": DECEL_CODES["set"], "decelKph": int(round(v_set * 3.6))}
  return none


def _model_snapshot(m: Any) -> dict[str, Any]:
  def pick(seq: Any) -> list[float]:
    values = list(seq)
    return [_f(values[i]) for i in MODEL_POINTS if i < len(values)]

  lanes = [[pick(line.y), pick(line.z)] for line in list(m.laneLines)[:4]]
  edges = [[pick(edge.y), pick(edge.z)] for edge in list(m.roadEdges)[:2]]
  lane_x = pick(m.laneLines[0].x) if len(m.laneLines) else []
  try:
    lane_change = _enum_name(m.meta.laneChangeState)
  except Exception:
    lane_change = ""
  try:
    model_curv = _f(m.action.desiredCurvature)
  except Exception:
    model_curv = 0.0
  return {
    "px": pick(m.position.x), "py": pick(m.position.y), "pz": pick(m.position.z),
    "lx": lane_x, "lanes": lanes, "probs": [_f(p) for p in list(m.laneLineProbs)[:4]], "edges": edges,
    "curv": model_curv, "laneChange": lane_change,
  }


def _vehicle_model(car_params: Any) -> Any:
  if car_params is None:
    return None
  try:
    from opendbc.car.vehicle_model import VehicleModel
    return VehicleModel(car_params)
  except Exception:
    return None


def _angle_for_curvature(vm: Any, params: dict[str, Any], curvature: float, v: float) -> float | None:
  """The wheel angle openpilot's controllers would aim for to drive ``curvature``.

  Same relation as latcontrol_angle/pid/torque: angle = VM(-curvature) + offset.
  """
  if vm is None:
    return None
  try:
    if params.get("steerRatio", 0.0) > 1.0:
      vm.update_params(max(0.1, params.get("stiffnessFactor", 1.0)), params["steerRatio"])
    angle = math.degrees(vm.get_steer_from_curvature(-curvature, max(0.0, v), params.get("roll", 0.0)))
    angle += params.get("angleOffsetDeg", 0.0)
  except Exception:
    return None
  if not math.isfinite(angle):
    return None
  return max(-MAX_ANGLE_DEG, min(MAX_ANGLE_DEG, angle))


# Messages that barely change. The first pass applies their first value so the
# clip's opening frames already know the car, the camera and the calibration.
PRELUDE = frozenset(("initData", "carParams", "roadCameraState", "liveParameters", "liveCalibration"))


def frame_eofs(events: Iterable[Any]) -> list[int]:
  """Camera end-of-frame time of every frame in a segment's video, in decoder order.

  The n-th entry belongs to the n-th frame a decoder gets from the segment's qcamera.ts. The index is checked
  as for the original (numbers, camera frame ids and times all go up), so a restarted encoder is refused.
  """
  return [p.eof for p in encode_packets(events, "qRoadEncodeIdx")]


def frame_times(eofs: list[int]) -> list[float]:
  """Seconds from the segment's first frame, the clock the player shows the qcamera on."""
  return [(e - eofs[0]) / 1e9 for e in eofs] if eofs else []


@dataclass(frozen=True)
class Packet:
  """One encoded frame as loggerd wrote it to a segment's video file."""
  frame_id: int
  eof: int
  size: int
  key: bool


def encode_packets(events: Iterable[Any], which: str) -> list[Packet]:
  """The packets of one encoder (``qRoadEncodeIdx`` or ``roadEncodeIdx``) in file order."""
  by_id: dict[int, Packet] = {}
  for ev in events:
    if ev.which() != which:
      continue
    idx = getattr(ev, which)
    packet = Packet(int(idx.frameId), int(idx.timestampEof) or int(ev.logMonoTime), int(idx.len),
                    bool(int(idx.flags) & KEYFRAME_FLAG))
    key = int(idx.segmentId)
    if by_id.get(key, packet) != packet:
      # encoderd restarted inside one loggerd segment: the numbers repeat and the file holds both runs
      raise ShareBundleError("the video restarted inside the segment")
    by_id[key] = packet
  out = [by_id[k] for k in sorted(by_id)]
  if any(b.frame_id <= a.frame_id or b.eof <= a.eof for a, b in zip(out, out[1:])):
    raise ShareBundleError("the video restarted inside the segment")
  return out


def apply_prelude(events: Iterable[Any], state: _State) -> None:
  """Give ``state`` the first value of the slow messages so a clip's opening frames know the car."""
  seen: set[str] = set()
  for ev in events:
    which = ev.which()
    if which in PRELUDE and which not in seen:
      state.apply(which, ev)
      if which != "liveCalibration" or state.calib is not None:
        seen.add(which)
      if len(seen) == len(PRELUDE):
        return


class ClipBuilder:
  """Collects per-frame rows across one or more segments of a clip."""

  def __init__(self) -> None:
    self.state = _State()
    self.rows: list[dict[str, Any]] = []
    self.vm = None
    self._vm_source = None
    self.first_mono: int | None = None

  def add_segment(self, events: list[Any], span: SegmentSpan, eofs: list[int] | None = None,
                  should_stop: Callable[[], bool] = lambda: False) -> int:
    """Record the state at each frame of ``span``. ``events`` must be sorted by logMonoTime.

    Returns how many frames of the span the log covered.
    """
    if eofs is None:
      eofs = frame_eofs(events)
    if not self.rows:
      apply_prelude(events, self.state)
    times = [(frame, eofs[frame]) for frame in range(span.first, span.last + 1) if frame < len(eofs)]
    if not times:
      return 0
    pending = sorted(times, key=lambda item: (item[1], item[0]))
    pos = 0
    for n, ev in enumerate(events):
      if n % STOP_CHECK_EVERY == 0 and should_stop():
        raise ShareStopped()
      which = ev.which()
      if which not in WANTED:
        continue
      mono = int(ev.logMonoTime)
      while pos < len(pending) and pending[pos][1] <= mono:
        self._snapshot(pending[pos][0], pending[pos][1])
        pos += 1
      self.state.apply(which, ev)
    while pos < len(pending):
      self._snapshot(pending[pos][0], pending[pos][1])
      pos += 1
    return len(times)

  def _snapshot(self, frame: int, mono: int) -> None:
    st = self.state
    if st.car_params is not None and self._vm_source is not st.car_params:
      self.vm = _vehicle_model(st.car_params)
      self._vm_source = st.car_params
    if self.first_mono is None:
      self.first_mono = mono
    car, ctl, cc, sd, lead = st.car, st.controls, st.control, st.selfdrive, st.lead
    v = car.get("v", 0.0)
    flags = 0
    flags |= FLAG_ENABLED if sd.get("enabled") else 0
    flags |= FLAG_LAT_ACTIVE if cc.get("lat") else 0
    flags |= FLAG_LONG_ACTIVE if cc.get("long") else 0
    flags |= FLAG_STEER_PRESSED if car.get("pressed") else 0
    flags |= FLAG_GAS if car.get("gas") else 0
    flags |= FLAG_BRAKE if car.get("brake") else 0
    flags |= FLAG_LEFT_BLINKER if car.get("left") else 0
    flags |= FLAG_RIGHT_BLINKER if car.get("right") else 0
    flags |= FLAG_STANDSTILL if car.get("standstill") else 0
    flags |= FLAG_LEAD if lead.get("status") else 0
    flags |= FLAG_LEAD_RADAR if lead.get("status") and lead.get("radar") else 0
    flags |= FLAG_EXPERIMENTAL if sd.get("experimental") else 0
    model = st.model or {}
    self.rows.append({
      "frame": frame,
      "mono": mono,
      "v": v,
      "a": car.get("a", 0.0),
      "angle": car.get("angle", 0.0),
      "rate": car.get("rate", 0.0),
      "angleModel": _angle_for_curvature(self.vm, st.params, model.get("curv", 0.0), v) if model else None,
      "anglePlan": _angle_for_curvature(self.vm, st.params, ctl.get("curvPlan", 0.0), v) if ctl else None,
      "curv": ctl.get("curv", 0.0),
      "curvPlan": ctl.get("curvPlan", 0.0),
      "curvModel": model.get("curv", 0.0),
      "torqueDriver": car.get("torque", 0.0),
      "torqueCmd": cc.get("torque", 0.0),
      "latAccDes": ctl.get("latAccDes"),
      "latAccAct": ctl.get("latAccAct"),
      "accelCmd": cc.get("accel", 0.0),
      "vSet": car.get("vSet", 0.0),
      "leadD": lead.get("d") if lead.get("status") else None,
      "leadY": lead.get("y") if lead.get("status") else None,
      "leadV": lead.get("v") if lead.get("status") else None,
      "flags": flags,
      **_decel_reason(st),
      "state": sd.get("state", ""),
      "alert1": sd.get("text1", ""),
      "alert2": sd.get("text2", ""),
      "alertStatus": sd.get("status", ""),
      "laneChange": model.get("laneChange", ""),
      "model": st.model,
    })

  def bundle(self, spans: list[SegmentSpan], route: str) -> dict[str, Any]:
    if not self.rows:
      raise ShareBundleError("no frames in the log for this range")
    st = self.state
    rows = self.rows
    n = len(rows)

    def series(key: str, digits: int, scale: float = 1.0) -> list[float | None]:
      out: list[float | None] = []
      for row in rows:
        value = row.get(key)
        out.append(None if value is None else _r(value * scale, digits))
      return out

    model_rows = [row["model"] for row in rows]
    camera = CAMERA_PROFILES.get(st.sensor, DEFAULT_CAMERA)
    cp = st.car_params
    start_wall_ms = None
    if st.wall_anchor and self.first_mono is not None:
      mono0, wall0 = st.wall_anchor
      start_wall_ms = int((wall0 + (self.first_mono - mono0)) / 1e6)

    return {
      "v": BUNDLE_VERSION,
      "fps": FPS,
      "frames": n,
      "meta": {
        "route": route,
        "segments": [{"name": s.name, "first": s.first, "last": s.last} for s in spans],
        "startWallMs": start_wall_ms,
        "car": _text(getattr(cp, "carFingerprint", ""), 60) if cp is not None else "",
        "steerControl": _enum_name(getattr(cp, "steerControlType", "")) if cp is not None else "",
        "wheelbase": _r(_f(getattr(cp, "wheelbase", 0.0)), 3) if cp is not None else None,
        "steerRatio": _r(_f(st.params.get("steerRatio")), 2) or (_r(_f(getattr(cp, "steerRatio", 0.0)), 2) if cp is not None else None),
        "branch": st.branch,
        "commit": st.commit,
        "device": st.device_type,
        "camera": {"sensor": st.sensor, **camera},
        "calib": st.calib or {"rpy": [0.0, 0.0, 0.0], "height": DEFAULT_HEIGHT_M, "missing": True},
      },
      "series": {
        "t": [_r(i / FPS, 2) for i in range(n)],
        "v": series("v", 2),
        "a": series("a", 2),
        "angle": series("angle", 1),
        "rate": series("rate", 1),
        "angleModel": series("angleModel", 1),
        "anglePlan": series("anglePlan", 1),
        "curv": series("curv", 6),
        "curvPlan": series("curvPlan", 6),
        "curvModel": series("curvModel", 6),
        "torqueDriver": series("torqueDriver", 2),
        "torqueCmd": series("torqueCmd", 3),
        "latAccDes": series("latAccDes", 2),
        "latAccAct": series("latAccAct", 2),
        "accelCmd": series("accelCmd", 2),
        "vSet": series("vSet", 2),
        "leadD": series("leadD", 1),
        "leadY": series("leadY", 2),
        "leadV": series("leadV", 2),
        "flags": [int(row["flags"]) for row in rows],
        "decel": [int(row.get("decel", 0)) for row in rows],
        "decelKph": [row.get("decelKph") for row in rows],
      },
      "model": _pack_model(model_rows),
      "events": _events(rows),
      "alerts": _alert_spans(rows),
    }


def _pack_model(model_rows: list[dict[str, Any] | None]) -> dict[str, Any]:
  """Model geometry per frame as integers: x in dm, y and z in cm."""
  frames: list[Any] = []
  for m in model_rows:
    if not m:
      frames.append(None)
      continue
    dm = lambda seq: [int(round(v * 10)) for v in seq]  # noqa: E731
    cm = lambda seq: [int(round(v * 100)) for v in seq]  # noqa: E731
    frames.append({
      "p": [dm(m["px"]), cm(m["py"]), cm(m["pz"])],
      "lx": dm(m["lx"]),
      "l": [[cm(y), cm(z)] for y, z in m["lanes"]],
      "pr": [_r(p, 2) for p in m["probs"]],
      "e": [[cm(y), cm(z)] for y, z in m["edges"]],
    })
  return {"units": {"x": 0.1, "yz": 0.01}, "frames": frames}


def _events(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
  """Moments a viewer would want to jump to."""
  out: list[dict[str, Any]] = []
  prev: dict[str, Any] | None = None
  for i, row in enumerate(rows):
    t = _r(i / FPS, 2)
    flags = row["flags"]
    if prev is not None:
      pflags = prev["flags"]
      if flags & FLAG_ENABLED and not pflags & FLAG_ENABLED:
        out.append({"t": t, "kind": "engage"})
      if pflags & FLAG_ENABLED and not flags & FLAG_ENABLED:
        out.append({"t": t, "kind": "disengage"})
      if flags & FLAG_STEER_PRESSED and flags & FLAG_LAT_ACTIVE and not pflags & FLAG_STEER_PRESSED:
        out.append({"t": t, "kind": "steerOverride"})
      if flags & FLAG_BRAKE and not pflags & FLAG_BRAKE:
        out.append({"t": t, "kind": "brake"})
    text = row["alert1"]
    if text and (prev is None or text != prev["alert1"]):
      out.append({"t": t, "kind": "alert", "text": text, "text2": row["alert2"], "status": row["alertStatus"]})
    prev = row
  return out[:200]


def _alert_spans(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
  """Frame spans during which openpilot showed the same alert text."""
  out: list[dict[str, Any]] = []
  for i, row in enumerate(rows):
    text = row["alert1"]
    if not text:
      continue
    last = out[-1] if out else None
    if last and last["to"] == i - 1 and last["text"] == text and last["text2"] == row["alert2"]:
      last["to"] = i
    else:
      out.append({"from": i, "to": i, "text": text, "text2": row["alert2"], "status": row["alertStatus"]})
  return out[:200]
