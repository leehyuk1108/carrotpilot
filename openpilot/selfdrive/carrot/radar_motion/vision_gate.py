"""Ask the camera before following a radar track, for a radar that its own car tells a wrong speed.

When the ASCM of the Malibu harness falls into its fault (carState.ascmPathDataInvalid), the speed it gives the radar stops
following the car until the next ignition cycle. The radar then reports barriers and noise walls as cars 7-30 m ahead, 1-2 m
to the side, moving about as fast as we do. radard took them for cut-ins and leads and the car braked on an empty road:
000000ea--e0b627d5e4 (2026-12-25, the fault begun with the car standing, held at 0.9 km/h: 95 -> 82 km/h and 86 -> 77 km/h)
and 000000fd--5836e54c59 (2026-12-26, begun at 82 km/h, held at 67 km/h: 79 -> 70 km/h and 95 -> 85 km/h).

Measured on 5 drives of that car with the speed held at 0-1 km/h (2026-12, 164 min above 45 km/h, the same controller
replayed; "seen" is leadsV3 at 0.5 or more near the track, from 3 s before to 3 s after):
- 119 leads and cut-ins were never seen. With the real MPC and the car's motion on top, 16 slowdowns below -0.5 m/s^2 came
  from them; 1 is left, a guardrail that seemed to close at 3.6 m/s (000000d9 segment 50).
- 71 were seen: 32 are followed from the start, 21 later (0.5 s median, 1.3 s at most) and 18 not at all. None of the
  last two groups was closing.
- Of the 102 never-seen tracks that became leads, 4 closed faster than 1.5 m/s: that guardrail, a real car in the next lane
  and two that braked by 0.2 m/s^2 at most. At -1.25 m/s two more would brake the car (-1.1 and -1.6 m/s^2). None stayed
  within 0.6 m of our path for 2 s. How long a track lasts says nothing: barriers stayed for up to 35 s.
With it held at a driving speed there are fewer (67 min in 000000fd and 14 older drives): 34 leads were never seen and 6 are
left, among them a real car we closed on at 5 m/s. In 000000fd 5 slowdowns below -0.5 m/s^2 are all gone. The two hardest
came from tracks that had moved away at 4-8 m/s, turned within a second and closed at 1.5-2.4 m/s for 0.15 s before they were
gone, as leadTwo and cut-ins. leadOne waits 0.25 s for a track by itself unless the camera sees something ahead. So a track
that turned as fast as that may only be leadOne, and only after that wait, until it has closed for longer: a real car that
brakes that hard is not followed later for it (Codex reviews 2026-12-26).
So a track counts while it is closing, and for as long as the radar has it once it is known to be a real car: the camera
has seen a car about there, it has closed for a while, it has come 3 m nearer, or it has been in the middle of our lane for
2 s. Without the "as long as" a car we braked for would be dropped as soon as the braking worked. When the fault begins on
the road, the cars the radar already had stay known. What is left is a real car
that the camera does not see and that keeps its distance or closes slowly: it is followed later than before, and if it
brakes hard then ours may not stop in time (simulated: 90 km/h, 12 m, seen 1.3 s late, 3 m/s^2: 2 m left before, 0 now).
A cut-in that brakes like those walls turned and that the camera does not see is followed 0.3 s later than before 2026-12-26
(simulated at 6-7 m/s^2: up to 1.5 m less left; also at 4.5 m/s^2 while we speed up). A car ahead of us is not,
except by 0.25 s when the camera is not sure of it (up to 0.1 m less left) or sees only another one beyond it (0.6 m).
In 114 min without the fault the camera missed none of the 58 cars right ahead within 30 m for more than 1 s. That is the
price in this state, and it ends with the next ignition cycle.
"""
from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass
from typing import Any

from openpilot.selfdrive.carrot.radar_motion.predictor import project_to_model_path
from openpilot.selfdrive.carrot.radar_motion.primary import RADAR_TO_CAMERA_M, RadarPointSnapshot

SPEED_ON = 12.5         # m/s (45 km/h): below, the phantoms did not brake and the radar's own leads were mostly real
SPEED_OFF = 11.0        # m/s; the planner's side-track features rest from here (lead2_predecel.RADAR_UNSURE_V)
VISION_PROB = 0.5
VISION_LEADS = 2        # leadsV3 now and in 2 s: the second one sees a car on its way in earlier
VISION_Y = 2.0          # m
VISION_D = 5.0          # m, or
VISION_D_RATIO = 0.35   # of the range: the camera's distance to a car it has just found is that far off
CLOSING = -1.5          # m/s vRel: followed without the camera while it lasts, to CLOSING_OFF
CLOSING_OFF = -1.0      # m/s
CLOSING_S = 0.3         # closing this long without a break: a real car
RECEDING = 1.5          # m/s vRel: a track that went from this to CLOSING within TURN_S (5 m/s^2) is only leadOne until
TURN_S = 0.6            # it has closed for CLOSING_S. The two walls: 0.44 s and 0.51 s
HEALTHY_S = 2.1         # the fault is only known 2 s after it began: a track older than this then is from before it
CLOSED_D = 3.0          # m nearer than it once was, however slowly: a real car
CENTER_Y = 0.6          # m from our path
CENTER_S = 2.0          # there this long without a break: a real car (the barriers: 1.8 s at most in 164 min)
STEP_S = 0.12           # the radar measures every 0.05-0.09 s; a longer hole breaks the closing and the centre time off
TRACK_GAP_S = 0.5       # a track missing longer, or further than this from where its own speed puts it, is another
TRACK_JUMP_D = 1.5      # m: object under a reused id (real cars: 0.33 m and 0.64 m at most in 34262 measurements)
TRACK_JUMP_Y = 1.0      # m

Identity = tuple[str, int]


@dataclass(slots=True)
class _Track:
  time_s: float           # the frame that d_rel is for
  measured_s: float       # when the radar measured it
  first_s: float          # when it first did
  d_rel: float
  y_rel: float
  v_rel: float
  far_d: float            # the furthest it has been
  closing: bool = False
  closing_s: float = 0.0  # how long it has been closing without a break
  receded_s: float = -math.inf  # when it last moved away from us
  turned: bool = False    # it began to close right after that
  center: bool = False
  center_s: float = 0.0
  known: bool = False     # a real car: followed until the radar loses it, also after our own braking stopped the closing


def _vision_cars(model: Any) -> list[tuple[float, float]]:
  cars = []
  for lead in list(getattr(model, "leadsV3", ()))[:VISION_LEADS]:
    if float(lead.prob) >= VISION_PROB and len(lead.x) and len(lead.y):
      cars.append((float(lead.x[0]) - RADAR_TO_CAMERA_M, -float(lead.y[0])))
  return cars


def _seen(cars: list[tuple[float, float]], point: RadarPointSnapshot) -> bool:
  """Whether the camera sees a car about there. All the tracks around it count: its range is too far off to tell which of
  two tracks it is, and taking the wrong one would hide the real car (Codex review 2026-12-25)."""
  return any(abs(d_rel - point.d_rel) <= max(VISION_D, VISION_D_RATIO * point.d_rel) and abs(y_rel - point.y_rel) <= VISION_Y
             for d_rel, y_rel in cars)


class VisionGate:
  """The front radar tracks not to follow: none while the radar is told the right speed. It has to run then too, so that a
  car we follow when the fault begins on the road stays known (Codex review 2026-12-26)."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.tracks: dict[Identity, _Track] = {}
    self.fault_s: float | None = None  # when the fault was found
    self.active = False

  def update_state(self, time_s: float, v_ego: float, fault: bool) -> None:
    """Every frame before update(), also one without a model path."""
    if fault and self.fault_s is None:
      self.fault_s = time_s
    elif not fault and self.fault_s is not None:
      self.reset()
    self.active = v_ego >= (SPEED_OFF if self.active else SPEED_ON)

  def update(self, time_s: float, measured_s: float, points: Iterable[RadarPointSnapshot], model: Any,
             path: tuple[tuple[float, float], ...]) -> tuple[frozenset[Identity], frozenset[Identity]]:
    """Every frame, also one without a path, so no track is forgotten that the radar still has. The points are moved to
    time_s; measured_s is when the radar sent them, the same again when a frame comes before the next measurement.
    Returns the tracks that are no lead at all and those that may only be leadOne, by the radar alone."""
    cars = _vision_cars(model)
    unseen, turned = set(), set()
    for point in points:
      if point.source != "frontRadar":
        continue
      identity = (point.source, point.track_id)
      track = self.tracks.get(identity)
      dt = time_s - track.time_s if track is not None else 0.0
      if (track is None or dt < 0.0 or not 0.0 <= measured_s - track.measured_s <= TRACK_GAP_S
          or abs(point.d_rel - track.d_rel - track.v_rel * dt) > TRACK_JUMP_D or abs(point.y_rel - track.y_rel) > TRACK_JUMP_Y):
        track = _Track(time_s, measured_s, measured_s, point.d_rel, point.y_rel, point.v_rel, far_d=point.d_rel)
        self.tracks[identity] = track
      step = measured_s - track.measured_s
      track.time_s, track.measured_s = time_s, measured_s
      track.d_rel, track.y_rel, track.v_rel = point.d_rel, point.y_rel, point.v_rel
      track.far_d = max(track.far_d, point.d_rel)
      was_closing, was_center = (track.closing, track.center) if step <= STEP_S else (False, False)
      track.closing = point.v_rel <= (CLOSING_OFF if was_closing else CLOSING)
      track.closing_s = track.closing_s + step if track.closing and was_closing else 0.0
      if point.v_rel >= RECEDING:
        track.receded_s = measured_s
      if track.closing and not was_closing:
        track.turned = measured_s - track.receded_s <= TURN_S
      track.center = len(path) >= 2 and abs(project_to_model_path(path, point.d_rel, point.y_rel).d_path) <= CENTER_Y
      track.center_s = track.center_s + step if track.center and was_center else 0.0
      track.known = (track.known or _seen(cars, point) or track.far_d - point.d_rel >= CLOSED_D
                     or track.closing_s >= CLOSING_S - 1e-6 or track.center_s >= CENTER_S - 1e-6
                     or self.fault_s is not None and self.fault_s - track.first_s >= HEALTHY_S - 1e-6)
      if not track.known:
        if not track.closing:
          unseen.add(identity)
        elif track.turned:
          turned.add(identity)
    self.tracks = {identity: track for identity, track in self.tracks.items() if 0.0 <= measured_s - track.measured_s <= TRACK_GAP_S}
    if self.fault_s is None or not self.active:
      return frozenset(), frozenset()
    return frozenset(unseen), frozenset(turned)
