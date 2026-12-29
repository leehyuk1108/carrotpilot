"""Who else is on the road of the FFSD cluster (ClusterHudDisplayMode 5): cars, trucks, motorcycles and people. No raylib here.

The radar knows well how far away something is and how fast that changes, the front camera where it is across the road and what it
is. Here both tell of the same one, whichever of them sees it: a place and a speed on the ground, where the car's own way
(cluster_ffsd_world.Motion) is taken out, so that it goes on by itself between two words of it and when one of them loses it.
What is new goes over with settle(). A radar echo that stands still is drawn only when the camera or the planner's lead says
that it is somebody. Whom none of them tells of is where the Jetson sees him in the road camera's picture
(state.road_marks.others): on a car without these sensors that is everybody but the lead.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

try:
  import cluster_layout2 as L2
  from cluster_ffsd_camera import Spring
  from cluster_ffsd_road import Ground
  from cluster_ffsd_world import AHEAD_S, KEEP_S, SPEED_MAX_MPS, Motion, _rise, settle
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_camera import Spring
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_road import Ground
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_world import AHEAD_S, KEEP_S, SPEED_MAX_MPS, Motion, _rise, settle

BUMPER_M = 2.0               # the radar measures from there, ahead of the camera in the car
RADAR_LAG_S, CAMERA_LAG_S = 0.05, 0.09
FAR_M, SIDE_M, CAMERA_SIDE_M = 90.0, 9.0, 15.0
FADE_S = 0.35
GLIDE_RATE = 5.0
FAMILY = {"car": "vehicle", "truck": "vehicle", "moto": "moto", "ped": "ped"}
HOLD_S = {"car": 0.4, "truck": 0.4, "moto": 0.5, "ped": 0.6}       # unseen for longer than this it goes
GONE_S = 2.5
RADAR_ALONE_S = L2.RADAR_HOLD_S
STANDS_S = 6.0               # so long an echo that stands still stays who it was, when nobody else says so any more
KIND_S, KIND_FADE_S = L2.KIND_HOLD_S, 0.3
CAMERA_FRESH_S = 0.35
LEAD_SILENT_S = 0.7
LEAD_SURE = 0.9              # the driving model's lead alone: less sure than that it is nobody at times, for a whole red light 20 m ahead of us
LOOKS_S = 1.0                # the Jetson looks for cars: it did so not longer ago
CORRECTED_M = 3.0
BESIDE_X_M = 6.0             # nearer than that he goes out of the picture: where its middle is tells nothing
PUSH = {"car": (2.5, 0.8), "truck": (2.0, 0.6), "moto": (3.0, 1.2), "ped": (1.2, 1.2)}      # m/s2 along and across, what they may do on their own
PUSH_TURN, PUSH_TURN_RPS = 4.0, (0.05, 0.2)       # more across where we turn: whoever is there turns as well
LANE_IN_M, LANE_OVER_S, PULL_RATE = 0.45, 0.5, 3.0
TURN_MAX = math.radians(60.0)  # a second
TURN_ROOM_M, TURN_STILL = 5.5, math.radians(4.0)      # nobody turns on the spot: the circle he can drive; a second, to follow the road when he stands
ROUND_S, ROUND_MPS = 0.5, 3.0  # the other way round only once he has been going that way for so long, so fast
ROUND_LOOKS_S = 2.0            # and for so long when only his looks say so, or when that is not the side of the road for it
SIDE_M_OFF = 0.6, 0.02         # m, and of the distance: so far beyond the center line he is on the other side
SIDE_BARE_M = 8.0, 1.5         # no center line is known: to the left of our lane's middle, further than that they come toward us, nearer they do not
CROSSES = math.radians(35.0)   # more than that off the road's way: he crosses it, or turns off
SEEN_SHAKES = math.radians(12.0)   # the way of one that only the Jetson sees is no better known
TURN_RATE = 5.0
HEADING_MPS = (2.0, 6.0)
PED_MPS = 0.4
WALK_MAX_MPS = 3.5
# who is to be seen whole (Before): nearer than that; and who comes over is so far beside our way, comes this fast to it and will be in it so soon
WHOLE_M = 35.0
COMES_FROM_M, COMES_OFF_M, COMES_MPS, COMES_IN_S = -1.0, (1.2, 4.2), 0.4, 2.0
COMES_TAU_S, COMES_S, COMES_HOLD_S = 0.25, 0.3, 3.0
SIDE_MAX_MPS, ACROSS_MPS = 6.0, 2.5             # as fast as that to the side he goes across
TURN_OFF_M = 40.0              # in a narrower turn than that it is we who move across the others' ways
SEEN_HOLD_S, SEEN_BETTER_S = 0.7, 0.5         # what the Jetson sees comes 6 times a second, and is not asked where a sensor has spoken in this time
SEEN_FAR, SEEN_ASIDE_M = 0.3, 1.3           # its distances are off by a tenth, seldom by more; its directions are good
SEEN_BEHIND = 0.7, 1.9       # a "car" in the direction of a motorcycle, within m to either side of it and so much farther off at most: a part of it
SEEN_TWICE = 1.0, 0.1        # two in one picture that are no farther apart, across and of the distance, are one
SEEN_ROOM = 0.12, 0.015     # of the distance: how much farther off one that a sensor knows may be, and still be him
ZONE_S = 0.1
ZONE_GAP_S = 0.5             # a lamp that goes out for less than this tells of the same one
ZONE_OVER_RATE = 3.0
ZONE_CLEAR_M = 2.6           # he is no nearer beside us than that: while we change lanes the middle of his lane is
ZONE_M, ZONE_COVER_M = (-8.4, -3.2, 0.6), 14.0       # his rear: coming from behind, beside us, going ahead
BODY_M = 9.0
CLEAR_M, CLEAR_FROM_M = 2.15, 1.5             # m to the side of who is beside us, at least; from so far before our bumper on he goes there
ZONE_ROOM_M = 9.0, 2.2       # the lamp says nothing of where he is: as far from there it may still be him
TWIN_S = 0.6
ONE_PLACE_M = (3.5, 1.3), (5.0, 1.7)         # nearer to each other than this they are one; and as long as he is not shown
SAME_KIND_M = {"truck": (9.0, 1.8), "car": (4.5, 1.5)}       # as close to one that the camera or the lead confirms: an echo of it
# two that no sensor has told of at once for APART_S, and that are there for ONE_S: the same one, known to one sensor by this place, to the other by that
ONE_S, APART_S = 0.3, 1.0
ONE_AWAY = {"truck": (9.0, 0.3), "car": (4.5, 0.2), "moto": (4.5, 0.2), "ped": (2.5, 0.25)}    # m between them ahead, or of the distance: the larger
SEEN_AWAY, LEAD_AWAY = 0.3, 0.4         # of the distance, where only the Jetson knows one of them, or only the driving model, and the other is measured
ONE_ASIDE_M = {"truck": 1.7, "car": 1.5, "moto": 1.2, "ped": 0.8}       # and across, as far off as the nearer one
ONE_MPS, STROLL_MPS = 3.0, 3.0
ONE_GLIDES_M = 5.0           # from no farther off he glides to where he is
CAMERA_OFF = 0.35            # of the distance: so far off is the stock camera's guess of one whom the radar measures as well, at most


@dataclass(slots=True)
class Axis:
  """How sure we are of a place and a speed along one way."""
  a: float
  b: float
  c: float

  def wait(self, dt: float, push: float) -> None:
    q = push * push
    self.a += (2.0 * self.b + self.c * dt) * dt + q * dt ** 4 * 0.25
    self.b += self.c * dt + q * dt ** 3 * 0.5
    self.c += q * dt * dt

  def place(self, spread: float) -> tuple[float, float]:
    """What a place that is known that well counts for the place and for the speed."""
    s = self.a + spread * spread
    p, v = self.a / s, self.b / s
    self.c -= v * self.b
    self.a, self.b = self.a * (1.0 - p), self.b * (1.0 - p)
    return p, v

  def speed(self, spread: float) -> tuple[float, float]:
    s = self.c + spread * spread
    p, v = self.b / s, self.c / s
    self.a -= p * self.b
    self.b, self.c = self.b * (1.0 - v), self.c * (1.0 - v)
    return p, v


@dataclass(slots=True)
class Heard:
  """One word of somebody: from where the car was at t, ahead of the camera and to the right."""
  key: tuple
  t: float
  x: float
  y: float
  spread: tuple[float, float]                 # m along and across
  speed: float | None = None                  # m/s on the ground, along the way we look at it
  speed_spread: float = 0.6
  kind: str | None = None
  oncoming: bool = False
  lead: bool = False
  weak: bool = False                          # it only says so of one that others know as well


@dataclass(slots=True)
class Track:
  uid: int
  t: float
  x: float
  y: float
  vx: float
  vy: float
  along: Axis
  across: Axis
  kind: str
  born: float
  heading: float                              # to the right, on the ground; as it is drawn
  kinds: dict = field(default_factory=dict)
  next_kind: str = ""
  next_since: float = 0.0
  off: np.ndarray = field(default_factory=lambda: np.zeros(2))
  speed: np.ndarray = field(default_factory=lambda: np.zeros(2))
  vis: float = 0.0
  shown: bool = False
  moving: bool = False
  radar_t: float = -math.inf
  camera_t: float = -math.inf
  lead_t: float = -math.inf
  zone_t: float = -math.inf
  seen_t: float = -math.inf
  camera_was: float = -math.inf               # the word before
  known: bool = False                         # he would be drawn, if nobody else was there
  faces: int = 0                              # as the Jetson says (cluster_roadmarks.Other)
  goes: tuple[float, float] = (0.0, 0.0)      # and how fast along our way and across it, m/s
  righting: bool = False
  back: bool | None = None                    # he drives toward us, as he is drawn
  back_since: float | None = None             # since when he goes the other way
  lane: int | None = None
  over_since: float | None = None
  pull: tuple[Spring, Spring] = field(default_factory=lambda: (Spring(), Spring()))      # to his lane, on the ground
  glow: float = 0.0
  place: tuple[float, float] = (0.0, 0.0)     # as it is drawn, ahead of the camera and to the right

  @property
  def last(self) -> float:
    return max(self.radar_t, self.camera_t, self.lead_t, self.zone_t, self.seen_t)

  @property
  def measured(self) -> float:
    """When a sensor that knows better than a look into the picture told of him last."""
    return max(self.radar_t, self.camera_t, self.lead_t)

  def at(self, t: float) -> tuple[float, float]:
    dt = t - self.t
    return self.x + self.vx * dt, self.y + self.vy * dt


@dataclass(frozen=True, slots=True)
class Seen:
  """Somebody as he is drawn: his end that is nearer to us, ahead of the camera and to the right."""
  uid: int
  x: float
  y: float
  right: float                                # where he goes
  ahead: float
  kinds: tuple[tuple[str, float], ...]
  alpha: float
  glow: float
  lead: bool
  speed: float                                # along the road, m/s, seen from our car


class Traffic:
  def __init__(self) -> None:
    self.count = 0
    self._forget()

  def _forget(self) -> None:
    self.tracks: list[Track] = []
    self.left: list[Track] = []               # who turned out to be one of them: they fade
    self.close: dict[tuple[int, int], tuple[float, float]] = {}      # two at one place: since when, and when one sensor told of both
    self.keys: dict[tuple, Track] = {}        # what the sensors call them
    self.said: dict[tuple, float] = {}        # and when they last did
    self.radar_t = self.lead_t = self.zone_at = self.seen_t = -math.inf
    self.camera_t: dict[object, float] = {}
    self.aside = 0.0                          # how far to the right of the camera's the radar's places are
    self.zone_x: list[float | None] = [None, None]       # who is in our blind spots, left and right, as far as only their lamps know him
    self.zone_count = [0, 0]
    self.zone_over = [0.0, 0.0]            # m to the right that he still is of where the next lane is now: we have just gone over a line
    self.zone_lanes = 0
    self.zone_lit = [-math.inf, -math.inf]

  def update(self, state, told, motion: Motion, ground: Ground, dt: float) -> list[Seen]:
    if dt <= 0.0:
      self._forget()
    self.motion = motion
    for heard in self._words(state, told, self._zones(state, ground, dt)):
      if math.isfinite(heard.x + heard.y + (heard.speed or 0.0)) and abs(heard.speed or 0.0) < SPEED_MAX_MPS and -AHEAD_S < motion.t - heard.t < KEEP_S:
        self._hear(heard)
    t = motion.t
    self._look(getattr(state, "road_marks", None))
    self._weigh(state)
    if self._join():
      self._weigh(state)
    out = []
    for track in self.tracks + self.left:
      if FADE_S > 0.0:
        track.vis = L2.approach(track.vis, float(track.shown), dt, FADE_S)
      track.off, track.speed = settle(track.off, track.speed, GLIDE_RATE, dt)
      self._place(track, ground, t, dt)
      self._kind(track, t, dt)
      if track.vis > 0.0:
        out.append(self._seen(track, state, dt))
    self.tracks = [track for track in self.tracks if t - track.last < GONE_S and (track.vis > 0.0 or t - track.last < HOLD_S[track.kind])]
    self.left = [track for track in self.left if track.vis > 0.0]
    alive = {id(track) for track in self.tracks}
    self.keys = {key: track for key, track in self.keys.items() if id(track) in alive and t - self.said[key] < GONE_S}
    self.said = {key: self.said[key] for key in self.keys}
    return out

  # --- what the messages say ---
  def _zones(self, state, ground: Ground, dt: float) -> list[tuple[str, float, float, float]]:
    """A blind spot's lamp tells that there is somebody, and how fast he closes in, but not where: beside us then, in the middle of
    his lane. So does who is seen through our windows. The same rule as cluster_layout2._bsm_candidates. (name, x, y, how fast he closes in)"""
    out, marks = [], getattr(state, "road_marks", None)
    window = marks.beside if marks is not None and -AHEAD_S < self.motion.t - marks.beside_t < L2.BESIDE_MAX_S else (False, False)
    lanes, self.zone_lanes = ground.shifted - self.zone_lanes, ground.shifted
    self.zone_over = [(over + lanes * ground.width if abs(lanes) == 1 else 0.0 if lanes else over) * math.exp(-ZONE_OVER_RATE * dt) for over in self.zone_over]
    for i, name in enumerate(("left", "right")):
      sign, said = (-1.0, 1.0)[i], getattr(state, f"{name}_blindspot_state", "none")
      cover = L2.BESIDE_COVER_FORWARD_M if window[i] else ZONE_COVER_M
      beside = [track for track in self.tracks if FAMILY[track.kind] != "ped" and 1.6 < sign * track.place[1] < 6.0 and -9.0 < track.place[0] < cover]
      seen = any(self.motion.t - max(track.measured, track.seen_t) < 0.5 and track.shown for track in beside)
      lit = getattr(state, f"{name}_blindspot") or window[i]
      if lit:
        self.zone_lit[i] = self.motion.t
      if seen or self.motion.t - self.zone_lit[i] > ZONE_GAP_S:
        self.zone_x[i] = None
      if seen or not lit:
        continue
      moves = said in ("approaching", "receding")
      closing = float(getattr(state, f"{name}_blindspot_kph", 0.0) or 0.0) / 3.6 if moves else 0.0
      closing = closing if abs(closing) < SPEED_MAX_MPS else 0.0
      x = self.zone_x[i]
      if x is None:
        self.zone_count[i] += 1
        first = ZONE_M[{"approaching": 0, "receding": 2}.get(said, 1)]
        x = min((track.place[0] for track in beside if track.shown), key=lambda v: abs(v - ZONE_M[1]), default=first)
      start = x
      x = x + closing * dt if moves or said == "leaving" else x + (ZONE_M[1] - x) * L2.ease(dt, L2.BSM_BESIDE_TAU_S)
      self.zone_x[i] = x = max(ZONE_M[0], min(max(ZONE_M[2], start), x))
      middle = float(ground.middle_at(x)) + sign * ground.width if ground.known > 0.5 else sign * L2.BSM_LANE_M
      out.append((f"{name}{self.zone_count[i]}", x, sign * max(ZONE_CLEAR_M, sign * (middle + self.zone_over[i])), closing))
    return out

  def _words(self, state, told, zones):
    out = []
    motion = self.motion
    lead = L2.lead_one(state)
    if told.radar_t != self.radar_t:
      self.radar_t = told.radar_t
      t = told.radar_t - RADAR_LAG_S
      ours = motion.speeds.at(t)
      for point in state.radar_points:
        if not 0.0 < point.longitudinal_m < FAR_M + 10.0 or abs(point.lateral_m) > SIDE_M + 3.0:
          continue
        x, y = point.longitudinal_m, point.lateral_m
        reach = math.hypot(x, y)
        if point.relative_speed_mps is not None:
          speed = point.relative_speed_mps + ours * x / reach
        elif point.absolute_speed_kph is not None:
          speed = point.absolute_speed_kph / 3.6
        else:
          continue
        out.append(Heard(("r", point.label), t, x + BUMPER_M, y - self.aside, (0.35 + 0.006 * reach, 0.45 + 0.02 * reach), speed))
    lead_t, t = told.lead_t, told.lead_t - RADAR_LAG_S
    if not -AHEAD_S < motion.t - lead_t < LEAD_SILENT_S:       # the planner says nothing: what the model sees
      lead = next((one for one in state.detected_vehicles if one.label == "M1" and one.longitudinal_m > 0.0), None) if told.model is not None else None
      lead_t = t = told.model.t if told.model is not None else -math.inf
    if lead is not None and lead_t != self.lead_t:
      self.lead_t = lead_t
      named = ("r", f"T{lead.radar_track_id}") if L2.lead_is_radar(lead) else None
      track = self.keys.get(named) if named is not None else None
      if track is not None and t - track.radar_t < 0.4:
        track.lead_t = t
      else:
        speed = L2.lead_speed_kph(lead, motion.speed * 3.6)
        radar = named is not None
        sure = max((one.probability for one in state.detected_vehicles if one.label == "M1"), default=0.0)
        weak = not radar and motion.t - self.seen_t < LOOKS_S and sure < LEAD_SURE
        out.append(Heard(("l", 1), t, lead.longitudinal_m + BUMPER_M, lead.lateral_m - (self.aside if radar else 0.0),
                         (0.6, 0.8) if radar else (1.5 + 0.03 * lead.longitudinal_m, 0.35), None if speed is None else speed / 3.6, 1.0, lead=True, weak=weak))
    for slot, t, obj in told.objects:
      if obj is None or t == self.camera_t.get(slot):
        continue
      self.camera_t[slot] = t
      if not 0.0 < obj.forward_m < FAR_M + 10.0 or abs(obj.lateral_m) > CAMERA_SIDE_M + 5.0:
        continue
      out.append(Heard(("c", obj.object_id), t - CAMERA_LAG_S, obj.forward_m + BUMPER_M, obj.lateral_m,
                       (0.8 + 0.035 * obj.forward_m, 0.25 + 0.012 * obj.forward_m), kind=obj.kind, oncoming=obj.oncoming and obj.kind != "ped"))
    if zones and motion.t - self.zone_at > ZONE_S:
      self.zone_at = motion.t
      for key, x, y, closing in zones:
        out.append(Heard(("z", key), motion.t, x, y, (2.5, 0.6), motion.speed + closing, 2.0))
    return sorted(out, key=lambda heard: heard.t)

  # --- one word more ---
  def _hear(self, heard: Heard) -> None:
    self.said[heard.key] = self.motion.t
    pose = self.motion.at(heard.t)
    track = self.keys.get(heard.key)
    far = math.hypot(heard.x, heard.y)
    room = ZONE_ROOM_M if track is not None and self._overtakes(track, heard, pose) else (max(5.0, 0.18 * far), 1.8 + 0.03 * far)
    if track is not None and heard.key[0] == "c" and heard.t - track.radar_t < 0.5:      # its distances are guesses, and the radar's are not
      room = max(room[0], CAMERA_OFF * far), room[1]
      if abs(self._error(track, heard, pose)[0]) > 2.0 * heard.spread[0]:
        heard.spread = 99.0, heard.spread[1]
    if track is not None and not self._fits(track, heard, pose, room):
      if self._corrected(track, heard, pose):
        return
      del self.keys[heard.key]                # the sensor says this of another one now
      track = None
    if track is None:
      track = self._find(heard, pose, far)
      if track is None:
        if heard.weak:
          return
        track = self._new(heard, pose)
      self.keys[heard.key] = track
    else:
      twin = self._twin(track, heard, pose, far) if heard.key[0] == "c" else None
      if twin is not None:                    # he had two names: the other one is not told of any more, and goes
        if track.kind != twin.kind:
          twin.kind = twin.next_kind = track.kind
        track.camera_t = min(track.camera_t, heard.t - HOLD_S["ped"])
        self.keys[heard.key] = track = twin
      self._learn(track, heard, pose)
    sensor = heard.key[0]
    if sensor == "r":
      track.radar_t = heard.t
    elif sensor == "c":
      track.camera_t, track.camera_was = heard.t, track.camera_t
      self._class(track, heard)
    elif sensor == "l":
      if not heard.weak or heard.t - max(track.radar_t, track.camera_t, track.seen_t) < LOOKS_S:
        track.lead_t = heard.t
    else:
      track.zone_t = heard.t

  def _look(self, marks) -> None:
    """All that the Jetson has seen in one picture. Whom a sensor tells of it leaves where he is, and says only that he is there."""
    if marks is None or not marks.others_t or marks.others_t == self.seen_t:
      return
    self.seen_t = t = marks.others_t
    if not -AHEAD_S < self.motion.t - t < KEEP_S:
      return
    pose, pairs = self.motion.at(t), []
    for i, one in enumerate(marks.others):
      for track in self.tracks:
        ours, known = FAMILY[track.kind], track.camera_t > t - 1.0 or track.seen_t > t - 1.0
        he = self.keys.get(("v", one.id)) is track
        if ours != FAMILY[one.kind] and (known or "ped" in (ours, one.kind)) and not (he and ours == "moto"):      # (a rider)
          continue
        x, y = pose.sight(*track.at(t))
        if x < 1.0:
          continue
        aside, far = abs(one.y - y * one.x / max(x, 2.0)) / (SEEN_ASIDE_M + 0.015 * one.x), abs(math.log(one.x / x)) / (SEEN_FAR + 3.0 / one.x)
        better = t - track.measured < SEEN_BETTER_S
        if aside < 1.0 and far < 1.0 or he and aside < (2.5 if better else 4.0) and far < 2.0:      # it has followed him from picture to picture
          pairs.append((aside + far - 0.5 * he - 0.5 * better, i, track, better))
    pairs.sort(key=lambda pair: pair[:2])
    done, taken, known = set(), set(), []
    bikes = [track for track in self.tracks if track.kind == "moto"]
    parts = {i for i, one in enumerate(marks.others) if FAMILY[one.kind] == "vehicle" and any(self._part_of(one, track, pose, t) for track in bikes)}
    for _far, i, track, better in pairs:
      if i in done or track.uid in taken or i in parts and not better and FAMILY[track.kind] == "vehicle":      # nobody else knows of such a car
        continue
      done.add(i)
      taken.add(track.uid)
      if better:
        known.append(marks.others[i])
      self._sees(track, marks.others[i], pose, t, better)
    for i, one in enumerate(marks.others):
      twice = any(FAMILY[he.kind] == FAMILY[one.kind] and abs(he.y - one.y) < SEEN_TWICE[0] and abs(math.log(he.x / one.x)) < SEEN_TWICE[1] + 1.0 / one.x
                  for he in known)
      if i not in done and i not in parts and not twice and one.x < FAR_M + 5.0 and abs(one.y) < CAMERA_SIDE_M:
        self._sees(self._new(self._seen_as(one, t), pose), one, pose, t, False)

  def _part_of(self, one, track: Track, pose, t: float) -> bool:
    x, y = pose.sight(*track.at(t))
    return t - track.camera_t < 1.0 and x > 2.0 and 0.7 < one.x / x < SEEN_BEHIND[1] and abs(one.y / one.x * x - y) < SEEN_BEHIND[0]

  @staticmethod
  def _seen_as(one, t: float) -> Heard:
    return Heard(("v", one.id), t, one.x, one.y, (0.6 + 0.07 * one.x, 0.25 + 0.012 * one.x), None if one.kind == "ped" else one.speed, 3.0, one.kind)

  def _sees(self, track: Track, one, pose, t: float, better: bool) -> None:
    heard = self._seen_as(one, t)
    self.keys[heard.key], self.said[heard.key] = track, self.motion.t
    if better and FAMILY[track.kind] == "vehicle" and one.x > BESIDE_X_M:      # how far off he is they know better, but in which direction the picture does
      x = pose.sight(*track.at(t))[0]
      if x > BESIDE_X_M:
        self._learn(track, Heard(heard.key, t, x, one.y * x / one.x, (99.0, 0.3 + 0.012 * x)), pose)
    if not better:
      new = track.seen_t == -math.inf and track.measured == -math.inf
      self._learn(track, heard, pose)
      if one.kind != "ped":                     # he may cross our way: the first word says how fast, the next ones as far as it is not known yet
        off = one.across - self._along(track, pose)[1]
        p, v = (0.0, 1.0) if new else track.across.speed(3.0)
        c, s = math.cos(pose.heading), math.sin(pose.heading)
        track.x, track.y, track.vx, track.vy = track.x + p * off * s, track.y + p * off * c, track.vx + v * off * s, track.vy + v * off * c
        if new:
          track.across.c = 9.0
    if track.camera_t < t - 1.0 and (track.kind, one.kind) != ("moto", "ped"):      # else the stock camera knows what he is
      self._class(track, heard)
    track.seen_t, track.faces, track.goes = t, one.faces, (one.speed, one.across)

  def _overtakes(self, track: Track, heard: Heard, pose) -> bool:
    """Whether the lamp tells of one who comes from behind, and he is farther on than it can say: he drove on while it was out for a
    moment, or since it says no more than that he is beside us. Not one who falls back: his speed was a wrong guess."""
    return heard.key[0] == "z" and heard.speed > self.motion.speed and heard.t - track.zone_t <= ZONE_GAP_S and self._error(track, heard, pose)[0] < 0.0

  def _twin(self, track: Track, heard: Heard, pose, far: float) -> Track | None:
    """The one that only the radar tells of, where only the camera tells of this one, and who drives as he does: the same one."""
    if FAMILY[track.kind] != "vehicle" or heard.t - max(track.radar_t, track.lead_t) < TWIN_S:
      return None
    best, room = None, SAME_KIND_M[track.kind if track.kind in SAME_KIND_M else "car"]
    for other in self.tracks:
      if other is track or FAMILY[other.kind] != "vehicle" or heard.t - other.camera_t < TWIN_S or heard.t - max(other.radar_t, other.lead_t) > 0.3:
        continue
      ex, ey = self._error(other, heard, pose)
      if abs(ex) < max(room[0], 0.1 * far) and abs(ey) < room[1] and math.hypot(track.vx - other.vx, track.vy - other.vy) < 2.5 and \
         (best is None or abs(ex) + 3.0 * abs(ey) < best[0]):
        best = abs(ex) + 3.0 * abs(ey), other
    return None if best is None else best[1]

  def _corrected(self, track: Track, heard: Heard, pose) -> bool:
    """The camera guesses a distance anew, by metres at once, of one that only it knows: he is still the same."""
    if heard.key[0] != "c" or FAMILY[heard.kind] != FAMILY[track.kind] or heard.t - track.camera_t > 0.5 or \
       heard.t - max(track.radar_t, track.lead_t, track.zone_t) < 1.0 or abs(self._error(track, heard, pose)[1]) > CORRECTED_M:
      return False
    before = track.at(self.motion.t)
    track.t, track.camera_t = heard.t, heard.t
    track.x, track.y = pose.place(heard.x, heard.y)
    track.along.a, track.along.b, track.across.a, track.across.b = heard.spread[0] ** 2, 0.0, heard.spread[1] ** 2, 0.0
    after = track.at(self.motion.t)
    track.off = track.off + (before[0] - after[0], before[1] - after[1])
    self._class(track, heard)
    return True

  def _error(self, track: Track, heard: Heard, pose) -> tuple[float, float]:
    """How far from where we think that he is, ahead and to the right."""
    x, y = pose.sight(*track.at(heard.t))
    return heard.x - x, heard.y - y

  def _along(self, track: Track, pose) -> tuple[float, float]:
    """His speed ahead and to the right, as the car looks then."""
    c, s = math.cos(pose.heading), math.sin(pose.heading)
    return track.vx * c - track.vy * s, track.vx * s + track.vy * c

  def _fits(self, track: Track, heard: Heard, pose, room: tuple[float, float]) -> bool:
    ex, ey = self._error(track, heard, pose)
    if abs(ex) > room[0] or abs(ey) > room[1]:
      return False
    # an echo that stands beside a car that drives is not that car
    return heard.speed is None or heard.key[0] != "r" or abs(heard.speed - self._along(track, pose)[0]) < 4.0 + 2.0 * math.sqrt(max(0.0, track.along.c))

  def _find(self, heard: Heard, pose, far: float) -> Track | None:
    """Whom this is about when the sensor has a new name for him, or when only the other one knew him till now."""
    best, sensor = None, heard.key[0]
    room = {"z": ZONE_ROOM_M, "l": (max(5.0, 0.15 * far), 2.0)}.get(sensor, (max(4.0, 0.12 * far), 1.6 + 0.01 * far))
    for track in self.tracks:
      told = {"r": track.radar_t, "c": track.camera_t, "l": track.lead_t, "z": track.zone_t}[sensor]
      if (sensor != "l" and heard.t - told < 0.12) or (heard.kind is not None and FAMILY[heard.kind] != FAMILY[track.kind] and track.camera_t > heard.t - 1.0):
        continue                              # it knows him by another name, or he is something else
      if heard.kind == "ped" and track.moving and track.camera_t < heard.t - 1.0:
        continue
      ex, ey = self._error(track, heard, pose)
      if abs(ex) < room[0] and abs(ey) < room[1] and self._fits(track, heard, pose, room) and (best is None or abs(ex) + 3.0 * abs(ey) < best[0]):
        best = abs(ex) + 3.0 * abs(ey), track
    if best is not None:
      self._learn(best[1], heard, pose)
      return best[1]
    return None

  def _new(self, heard: Heard, pose) -> Track:
    self.count += 1
    kind = heard.kind or "car"
    x, y = pose.place(heard.x, heard.y)
    if heard.speed is not None:
      ahead, spread = heard.speed, 1.5
    elif kind == "ped":
      ahead, spread = 0.0, 1.5
    else:
      ahead, spread = (-L2.CAMERA_ONLY_SPEED_MPS, 6.0) if heard.oncoming else (self.motion.speed * 0.6, 7.0)
    c, s = math.cos(pose.heading), math.sin(pose.heading)
    if heard.key[0] == "v":
      spread = max(spread, 4.0) if kind != "ped" else spread
    track = Track(self.count, heard.t, x, y, ahead * c, -ahead * s, Axis(heard.spread[0] ** 2, 0.0, spread ** 2),
                  Axis(heard.spread[1] ** 2, 0.0, (1.5 if kind == "ped" else 0.8) ** 2), kind, heard.t,
                  -pose.heading + (math.pi if heard.oncoming or ahead < -2.0 else 0.0), {kind: 1.0}, kind, heard.t)
    self.tracks.append(track)
    return track

  def _learn(self, track: Track, heard: Heard, pose) -> None:
    t = self.motion.t
    before, was = track.at(t), (track.vx, track.vy)
    ex, ey = self._error(track, heard, pose)
    dt = max(0.0, heard.t - track.t)
    if dt > 0.0:
      track.x, track.y = track.at(heard.t)
      track.t = heard.t
      push = PUSH[track.kind]
      track.along.wait(dt, push[0])
      track.across.wait(dt, push[1] + (PUSH_TURN * _rise(abs(self.motion.turn), *PUSH_TURN_RPS) if FAMILY[track.kind] != "ped" else 0.0))
    if heard.key[0] == "r" and heard.t - track.camera_t < CAMERA_FRESH_S:
      # the camera knows better where he is across the road; from both together we learn how far the radar's places are off
      self.aside += max(-0.02, min(0.02, ey * 0.02))
      self.aside = max(-0.9, min(0.9, self.aside))
      spread_y = heard.spread[1] * 3.0
    else:
      spread_y = heard.spread[1]
    px, vx = track.along.place(heard.spread[0])
    py, vy = track.across.place(spread_y)
    dx, dy, ax, ay = px * ex, py * ey, vx * ex, vy * ey
    # (who falls back into our blind spot stays there as long as the lamp does not say that he goes on doing so)
    if heard.speed is not None and (heard.x > abs(heard.y) or heard.key[0] == "z" and heard.speed <= self.motion.speed):
      reach = math.hypot(heard.x, heard.y)
      ahead, right = self._along(track, pose)
      off = (heard.speed - (right + ay) * heard.y / reach) * reach / heard.x - (ahead + ax) if heard.key[0] == "r" else heard.speed - (ahead + ax)
      p, v = track.along.speed(heard.speed_spread)
      dx, ax = dx + p * off, ax + v * off
    c, s = math.cos(pose.heading), math.sin(pose.heading)
    track.x, track.y = track.x + dx * c + dy * s, track.y - dx * s + dy * c
    track.vx, track.vy = track.vx + ax * c + ay * s, track.vy - ax * s + ay * c
    if track.kind == "ped":
      size = math.hypot(track.vx, track.vy)
      if size > WALK_MAX_MPS:
        track.vx, track.vy = track.vx * WALK_MAX_MPS / size, track.vy * WALK_MAX_MPS / size
    after = track.at(t)
    track.off = track.off + (before[0] - after[0], before[1] - after[1])
    track.speed = track.speed + (was[0] - track.vx, was[1] - track.vy)

  def _class(self, track: Track, heard: Heard) -> None:
    if heard.kind == track.kind:
      track.next_kind = track.kind
    elif track.vis <= 0.0 and max(track.camera_t, track.seen_t) - track.born < 0.1:
      track.kind = track.next_kind = heard.kind
      track.kinds = {heard.kind: 1.0}
    elif heard.kind != track.next_kind:
      track.next_kind, track.next_since = heard.kind, heard.t
    elif heard.t - track.next_since >= KIND_S:
      track.kind = heard.kind

  # --- who is drawn, and how ---
  def _weigh(self, state) -> None:
    t, pose = self.motion.t, self.motion.pose
    sure = []
    for track in self.tracks:
      track.place = pose.sight(*track.at(t))
      if t - track.camera_t < 1.0 or t - track.lead_t < 1.0:
        sure.append(track)
    for track in self.tracks:
      x, y = track.place
      speed = math.hypot(track.vx, track.vy)
      track.moving = speed >= (L2.MOVING_HIDE_MPS if track.moving else L2.MOVING_SHOW_MPS)
      camera, lead, zone = (t - told < HOLD_S[track.kind] for told in (track.camera_t, track.lead_t, track.zone_t))
      radar = t - track.radar_t < HOLD_S[track.kind] and (track.moving and (track.shown or track.t - track.born >= RADAR_ALONE_S) or
                                                          track.shown and t - max(track.lead_t, track.camera_t, track.seen_t) < STANDS_S)
      beside = x < BUMPER_M + 7.0 and abs(y) > 1.5         # the sensors look ahead: he goes on beside us, out of the picture
      going = beside and track.shown and t - track.last < 1.6
      seen = t - track.seen_t < SEEN_HOLD_S
      known = track.known = lead or camera or zone or radar or seen or going
      if known and track not in sure and not zone and track.kind != "ped":      # (who walks is nobody's echo)
        only = t - track.measured > SEEN_BETTER_S
        more = (SEEN_ROOM[0] * x, SEEN_ROOM[1] * x) if x > 0.0 and only else (0.0, 0.0)
        # (one that is not in the last picture, and beside where he was somebody new: it is him, and the Jetson has lost him for a moment)
        for other in sure + [one for one in self.tracks if only and one.seen_t > track.seen_t and one not in sure]:
          room = SAME_KIND_M.get(other.kind) if other.seen_t != track.seen_t or not seen else None      # (in one picture they are two)
          if room is not None and abs(other.place[0] - x) < room[0] + more[0] and abs(other.place[1] - y) < room[1] + more[1]:
            known = False
            break
      if known and FAMILY[track.kind] == "vehicle":        # no two of them are at one place: the better known one is
        room = ONE_PLACE_M[not track.shown]
        rank = lead, t - track.radar_t < 0.5, -track.uid
        for other in sure:
          if other is not track and FAMILY[other.kind] == "vehicle" and abs(other.place[0] - x) < room[0] and abs(other.place[1] - y) < room[1] and \
             (t - other.lead_t < HOLD_S["car"], t - other.radar_t < 0.5, -other.uid) > rank and t - other.last < HOLD_S["car"]:
            known = False
            break
      side = CAMERA_SIDE_M if t - max(track.camera_t, track.seen_t) < 2.0 else SIDE_M
      inside = -14.0 < x < FAR_M + (6.0 if track.shown else 0.0) and abs(y) < side + (1.0 if track.shown else 0.0)
      track.shown = known and inside

  def _join(self) -> bool:
    """One car, motorcycle or person that the sensors know as two: the radar's echo here, what a camera sees there, farther off by a guess."""
    t, close, gone = self.motion.t, {}, set()
    there = sorted((track for track in self.tracks if track.known and track.place[0] > BUMPER_M and t - track.zone_t > 1.0), key=lambda track: track.uid)
    for i, one in enumerate(there):
      for other in there[:i]:
        kind = _one_kind(one, other)
        if kind is None or one.uid in gone or other.uid in gone or not self._one_place(one, other, kind):
          continue
        since, apart = self.close.get((other.uid, one.uid), (t, -math.inf))
        rides = one.kind != other.kind and "ped" in (one.kind, other.kind) and max(math.hypot(he.vx, he.vy) for he in (one, other)) > STROLL_MPS
        if kind != "ped" and one.radar_t == other.radar_t > t - 0.5 or one.seen_t == other.seen_t > t - 1.0 or not rides and \
           min(one.camera_t, other.camera_t) >= max(one.camera_was, other.camera_was) and min(one.camera_was, other.camera_was) > t - 0.5:
          apart = t                             # (the stock camera tells of a rider and of what he rides)
        if t - since >= ONE_S and t - apart >= APART_S:
          less, better = sorted((one, other), key=lambda track: (t - track.radar_t < 0.5, -track.along.a))
          self._become(better, less, kind)
          gone.add(less.uid)
        else:
          close[other.uid, one.uid] = since, apart
    self.close = close
    return bool(gone)

  def _one_place(self, one: Track, other: Track, kind: str) -> bool:
    (x, y), (u, v) = one.place, other.place
    near, far = min(x, u), max(x, u)
    away = max(ONE_AWAY[kind][0], max(ONE_AWAY[kind][1], self._guess(one, other), self._guess(other, one)) * far)
    both = min(one.radar_t, other.radar_t) > self.motion.t - APART_S       # the radar has an echo of each: more likely two
    if far - near > away or abs(y / x - v / u) * near > ONE_ASIDE_M[kind] * (0.6 if both and kind != "ped" else 1.0) + 0.01 * near:
      return False
    return math.hypot(one.vx - other.vx, one.vy - other.vy) < ONE_MPS + 2.0 * math.sqrt(max(0.0, one.along.c + other.along.c))

  def _guess(self, track: Track, other: Track) -> float:
    """Of the distance: how far off track's place may be, as nobody measures him, but does the other one."""
    t = self.motion.t
    if max(track.radar_t, track.camera_t) > t - 1.0 or max(other.radar_t, other.camera_t) < t - 0.5:
      return 0.0
    return SEEN_AWAY if track.seen_t > t - 0.3 else LEAD_AWAY if track.lead_t > t - 0.5 else 0.0

  def _become(self, track: Track, other: Track, kind: str) -> None:
    """other is nobody but track, whose place is known better: he fades where he is drawn, or if only he is drawn, near there, track goes on from him."""
    before, after = other.at(self.motion.t), track.at(self.motion.t)
    if track.vis < 0.5 * other.vis and math.dist(before, after) < ONE_GLIDES_M:
      track.off = other.off + (before[0] - after[0], before[1] - after[1])
      for name in ("vis", "shown", "heading", "back", "back_since", "lane", "over_since", "pull", "kinds", "glow"):
        setattr(track, name, getattr(other, name))
    else:
      other.shown = False
      self.left.append(other)
    if other.seen_t > track.seen_t:
      track.faces, track.goes = other.faces, other.goes
    for name in ("radar_t", "camera_t", "camera_was", "lead_t", "seen_t"):
      setattr(track, name, max(getattr(track, name), getattr(other, name)))
    track.born, track.kind, track.next_kind = min(track.born, other.born), kind, kind
    for key, he in self.keys.items():
      if he is other:
        self.keys[key] = track
    self.tracks = [one for one in self.tracks if one is not other]

  def _place(self, track: Track, ground: Ground, t: float, dt: float) -> None:
    """Where he is drawn: near the middle of his lane, and only when he has been over its line for a while in the next one."""
    x, y = track.at(t)
    x, y = self.motion.pose.sight(x + float(track.off[0]), y + float(track.off[1]))
    road = ground.road_at(x, y) if ground.known > 0.5 and track.kind != "ped" else None
    zone = track.zone_t > max(track.measured, track.seen_t)      # only the lamp of a blind spot tells of him: always of the lane beside us
    ahead = aside = 0.0
    side = 0
    if road is None:
      track.lane = track.over_since = None
    else:
      off, turn, right = road
      side = _side(ground, off, x)
      lane = round(off / ground.width) - ground.shifted
      if track.lane is None:
        track.lane = lane
      elif lane == track.lane:
        track.over_since = None
      elif track.over_since is None:
        track.over_since = t
      elif t - track.over_since > LANE_OVER_S:
        track.lane, track.over_since = lane, None
      mine = track.lane + ground.shifted
      if FAMILY[track.kind] == "vehicle" and ground.has_lane(mine, x) and self._runs_along(track, turn) and not zone:
        middle = mine * ground.width
        want = max(middle - LANE_IN_M, min(middle + LANE_IN_M, off)) - off
        ahead, aside = float(right[0]) * want, float(right[1]) * want
    c, s = math.cos(self.motion.pose.heading), math.sin(self.motion.pose.heading)
    ahead, aside = ahead * c + aside * s, aside * c - ahead * s
    if track.vis <= 0.0:
      track.pull = Spring(ahead), Spring(aside)
    ahead, aside = (spring.to(want, PULL_RATE, dt) for spring, want in zip(track.pull, (ahead, aside), strict=True))
    x, y = x + ahead * c - aside * s, y + ahead * s + aside * c
    if zone and x < ZONE_M[2] + 5.0:
      y = math.copysign(max(abs(y), ZONE_CLEAR_M), y)
    elif FAMILY[track.kind] == "vehicle" and -BODY_M < x < BUMPER_M + CLEAR_FROM_M:      # two cars are never at one place: who is beside us is beside us
      near = _rise(BUMPER_M + CLEAR_FROM_M - x, 0.0, CLEAR_FROM_M) * _rise(abs(y), 0.6, 1.2)      # (not one right before us)
      y += math.copysign(max(0.0, CLEAR_M - abs(y)) * near, y)
    track.place = x, y
    self._turn(track, road[1] if road is not None else 0.0, side, dt)

  def _runs_along(self, track: Track, turn: float) -> bool:
    if math.hypot(track.vx, track.vy) < HEADING_MPS[0]:
      return True
    off = math.atan2(track.vy, track.vx) + self.motion.pose.heading - turn
    return abs(math.sin(off)) < 0.5

  def _turn(self, track: Track, road: float, side: int, dt: float) -> None:
    """road: which way the road runs there, to the right of where we look; side: _side()."""
    ground = road - self.motion.pose.heading            # on the ground
    speed = math.hypot(track.vx, track.vy)
    way = math.atan2(track.vy, track.vx)
    if track.kind == "ped":
      if speed < PED_MPS:
        return
      want = way
    else:
      only, new = self.motion.t - track.measured > SEEN_BETTER_S and self.motion.t - track.seen_t < 1.0, track.back is None
      along = speed * math.cos(way - ground)
      # (one that stands near us, obliquely, fills as wide a box: when the sensors know him he has to go across as well)
      crosses = track.faces == 0 and self.motion.t - track.seen_t < 1.0 and \
        (only or max(abs(speed * math.sin(way - ground)) - abs(along), abs(track.goes[1]) - abs(track.goes[0])) > 1.5)
      told = track.faces != 0 and self.motion.t - track.seen_t < 1.0 and (only or abs(along) <= L2.ONCOMING_MPS)      # which way he looks
      line = ground + math.pi * self._back(track, along, ground, told, side)
      k = max(0.0, min(1.0, (speed - HEADING_MPS[0]) / (HEADING_MPS[1] - HEADING_MPS[0])))
      k = k * k * (3.0 - 2.0 * k)               # how much his way tells
      if crosses:
        # he is seen from the side: straight across, to where he creeps, or else where he looks already, or away from the side where he stands
        looks, aside = _short(track.heading - ground), speed * math.sin(way - ground)
        if not only and abs(track.goes[1]) > abs(aside):
          aside = track.goes[1]                 # (what the radar measures of him is hardly his way across)
        side = aside if abs(aside) > max(0.4, 0.2 * speed) else looks if abs(math.sin(looks)) > 0.5 * (1.0 - k) and not new else -track.place[1]
        want = ground + math.copysign(math.pi / 2, side)
        want += _short(way - want) * k * only   # and the faster he goes, the more his way
      elif speed < HEADING_MPS[0]:
        # he stands, or nearly: he looks where he did, along the road if that was his way
        looks = abs(_short(track.heading - line))
        want = line if looks < CROSSES or told or only or new or track.vis <= 0.0 else track.heading
      else:
        off = _short(way - line)
        if abs(off) > (CROSSES if only else math.radians(110.0)):
          off = 0.0                             # (not his way: how fast he goes is not known better)
        want = line + math.copysign(max(0.0, abs(off) - (SEEN_SHAKES if only else math.radians(2.0))), off) * k      # what the sensors shake is no turn
    step = _short(want - track.heading)
    if track.vis <= 0.0 or track.kind != "ped" and (new or abs(step) > math.radians(130.0)):      # (the other way round: no car turns like that)
      track.heading = want
    else:
      # (who stands does not turn; but one who was taken to look across the road, and does not, is put right at once)
      wrong = track.kind != "ped" and told and speed < HEADING_MPS[0] and abs(step) > CROSSES
      most = (TURN_MAX if track.kind == "ped" or wrong or track.righting else min(TURN_MAX, speed / TURN_ROOM_M + TURN_STILL)) * dt
      track.righting = wrong or track.righting and abs(step) > TURN_STILL
      track.heading += max(-most, min(most, step * (1.0 - math.exp(-TURN_RATE * dt))))

  def _back(self, track: Track, along: float, ground: float, told: bool, side: int) -> bool:
    """Whether he drives toward us. along: his speed the way the road goes; told: the Jetson knows better which way he looks; side: _side()"""
    drives = abs(along) > ROUND_MPS + math.sqrt(max(0.0, track.along.c))      # and that is no guess
    toward = track.faces < 0 if told else along < 0.0 if drives else None
    if track.back is None:
      if side and not drives:
        toward = side < 0
      track.back = abs(_short(track.heading - ground)) > math.pi / 2 if toward is None else toward
    if toward is None or toward == track.back:
      track.back_since = None
    elif track.vis <= 0.0:
      track.back = toward
    elif track.back_since is None:
      track.back_since = self.motion.t
    elif self.motion.t - track.back_since > (ROUND_S if drives and (along < 0.0) == toward and side * (1 if toward else -1) <= 0 else ROUND_LOOKS_S):
      track.back, track.back_since = toward, None
    return track.back

  def _kind(self, track: Track, t: float, dt: float) -> None:
    if len(track.kinds) > 1 or track.kind not in track.kinds:
      track.kinds.setdefault(track.kind, 0.0)
      for name in list(track.kinds):
        track.kinds[name] = L2.approach(track.kinds[name], float(name == track.kind), dt, KIND_FADE_S)
        if track.kinds[name] <= 0.0 and name != track.kind:
          del track.kinds[name]

  def _seen(self, track: Track, state, dt: float) -> Seen:
    x, y = track.place
    lit = FAMILY[track.kind] != "ped" and x < BUMPER_M + 8.0 and ((state.left_blindspot and y < -1.5) or (state.right_blindspot and y > 1.5))
    track.glow = L2.approach(track.glow, float(bool(lit)), dt, L2.GLOW_FADE_S)
    heading = track.heading + self.motion.pose.heading
    ahead, _right = self._along(track, self.motion.pose)
    v = track.vis
    return Seen(track.uid, x, y, math.sin(heading), math.cos(heading), tuple(track.kinds.items()), v * v * (3.0 - 2.0 * v), track.glow,
                self.motion.t - track.lead_t < HOLD_S["car"], ahead - self.motion.speed)


def _side(ground: Ground, off: float, x: float) -> int:
  """Whose side of the road that is, so far to the right of our lane's middle: 1: ours, -1: of those who come toward us, 0: not known."""
  told = ground.message
  if told is None or ground.known < 0.5:
    return 0
  yellow = [line.place for line in told.lines if line.color == "yellow" and line.place <= 0]
  if yellow or told.lane_index > 0:
    past = ((max(yellow) if yellow else 1 - told.lane_index) - 0.5) * ground.width - off
    room = SIDE_M_OFF[0] + SIDE_M_OFF[1] * max(0.0, x)
    return -1 if past > room else 1 if past < -room else 0
  return -1 if off < -SIDE_BARE_M[0] else 1 if off > -SIDE_BARE_M[1] else 0


def _one_kind(one: Track, other: Track) -> str | None:
  """What the two are if they are one, or None: what a camera says that they are tells more than an echo."""
  told = [max(track.camera_t, track.seen_t) > -math.inf for track in (one, other)]
  if FAMILY[one.kind] == FAMILY[other.kind]:
    return one.kind if told[0] and one.camera_t >= other.camera_t else other.kind if told[1] else one.kind
  if told[0] != told[1]:
    kind, echo = (one.kind, other) if told[0] else (other.kind, one)
    return kind if kind != "ped" or math.hypot(echo.vx, echo.vy) < STROLL_MPS else None
  if {one.kind, other.kind} == {"moto", "ped"}:       # who rides it
    return "moto"
  return None


def _short(angle: float) -> float:
  return (angle + math.pi) % (2.0 * math.pi) - math.pi


def ahead_of_us(cars: list[Seen], ground: Ground) -> Seen | None:
  """The nearest one on the way that we are going to drive."""
  best = None
  for car in cars:
    if car.alpha > 0.3 and car.x > BUMPER_M and car.kinds[0][0] != "ped" and (best is None or car.x < best.x) and \
       abs(car.y - float(ground.route.beside(car.x))) < 1.4:
      best = car
  return best


class Before:
  """Who is to be seen whole: the one that we drive behind, and who comes over into our way from the next lane."""

  def __init__(self) -> None:
    self.known: dict[int, list[float]] = {}      # by uid: how far to the right of our way, how fast to there, since when he comes, and until
                                                 # when he is one

  def update(self, cars: list[Seen], ground: Ground, t: float, dt: float, speed: float = 0.0, turn: float = 0.0) -> list[Seen]:
    """speed, turn: ours, m/s and radians a second"""
    known, self.known = self.known, {}
    if abs(turn) * TURN_OFF_M > max(2.0, abs(speed)):
      return []
    lead, out = ahead_of_us(cars, ground), []
    for car in cars:
      if car.ahead < 0.7 or car.kinds[0][0] == "ped" or not COMES_FROM_M < car.x < WHOLE_M:       # nor who crosses our way
        continue
      off = car.y - float(ground.route.beside(car.x))
      one = known.get(car.uid, [off, 0.0, math.inf, -math.inf])
      if dt > 0.0:
        one[1] += (max(-SIDE_MAX_MPS, min(SIDE_MAX_MPS, (off - one[0]) / dt)) - one[1]) * (1.0 - math.exp(-dt / COMES_TAU_S))
      one[0], far, nearer = off, abs(off), -math.copysign(one[1], one[1] * off)
      comes = nearer > COMES_MPS and COMES_OFF_M[0] < far < COMES_OFF_M[1] and far - nearer * COMES_IN_S < COMES_OFF_M[0]
      one[2] = min(one[2], t) if comes else math.inf
      if t - one[2] >= COMES_S:
        one[3] = t + COMES_HOLD_S
      self.known[car.uid] = one
      if car.alpha > 0.3 and abs(one[1]) < ACROSS_MPS and (car is lead or t < one[3]):
        out.append(car)
    return out
