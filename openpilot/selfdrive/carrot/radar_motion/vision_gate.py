"""Ask the camera before following a radar track, for a radar whose own car says it is parked.

The Malibu ASCM harness can start a drive with the ASCM in its fault (carState.radarStandstillFault): the speed it gives
the radar is held at 0-1 km/h. The radar then works in the mode it otherwise shows only at a standstill, and on the road
it reports barriers and noise walls as cars 7-30 m ahead, 1-2 m to the side, moving about as fast as we do. radard took
them for cut-ins and leads and the car braked on an empty road (000000ea--e0b627d5e4, 2026-12-25: 95 -> 82 km/h and
86 -> 77 km/h).

Measured on 5 drives of that car in this state (2026-12, 164 min above 45 km/h, the same controller replayed; "seen" is
leadsV3 at 0.5 or more near the track, from 3 s before to 3 s after):
- 119 leads and cut-ins were never seen. With the real MPC and the car's motion on top, 16 slowdowns below -0.5 m/s^2 came
  from them; 1 is left, a guardrail that seemed to close at 3.6 m/s (000000d9 segment 50).
- 71 were seen: 32 are followed from the start, 20 later (0.5 s median, 1.3 s at most) and 19 not at all. None of the
  last two groups was closing.
- Of the 102 never-seen tracks that became leads, 4 closed faster than 1.5 m/s: that guardrail, a real car in the next lane
  and two that braked by 0.2 m/s^2 at most. At -1.25 m/s two more would brake the car (-1.1 and -1.6 m/s^2). How long a
  track lasts says nothing: barriers stayed for up to 35 s.
So a track counts while it is closing, and for as long as the radar has it once it is known to be a real car: the camera
has seen it, it has closed for a while, or it has come 3 m nearer. Without the last part a car we braked for would be
dropped as soon as the braking worked. A real car that keeps its distance, or closes slowly, and that the camera does not
see is followed later than before or not at all: that is the price in this state, and it ends with the next ignition cycle.
"""
from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from typing import Any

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
CLOSED_D = 3.0          # m nearer than it once was, however slowly: a real car
STEP_S = 0.12           # the radar sends every 0.05-0.09 s; a longer hole breaks the closing off
TRACK_GAP_S = 0.2       # a track missing longer, or further than this from where its own speed puts it, is another
TRACK_JUMP_D = 1.5      # m: object under a reused id (real cars: 0.09 s, 0.33 m and 0.64 m at most in 34262 measurements)
TRACK_JUMP_Y = 1.0      # m

Identity = tuple[str, int]


@dataclass(slots=True)
class _Track:
  time_s: float
  d_rel: float
  y_rel: float
  v_rel: float
  far_d: float            # the furthest it has been
  closing: bool = False
  closing_s: float = 0.0  # how long it has been closing without a break
  known: bool = False     # a real car: followed until the radar loses it, also after our own braking stopped the closing


def _vision_cars(model: Any) -> list[tuple[float, float]]:
  cars = []
  for lead in list(getattr(model, "leadsV3", ()))[:VISION_LEADS]:
    if float(lead.prob) >= VISION_PROB and len(lead.x) and len(lead.y):
      cars.append((float(lead.x[0]) - RADAR_TO_CAMERA_M, -float(lead.y[0])))
  return cars


def _seen(cars: list[tuple[float, float]], points: list[RadarPointSnapshot]) -> set[Identity]:
  """The one track nearest to each car the camera sees: a barrier beside a real lead is not that lead."""
  seen = set()
  for d_rel, y_rel in cars:
    best = None
    for point in points:
      far = abs(d_rel - point.d_rel) / max(VISION_D, VISION_D_RATIO * point.d_rel)
      aside = abs(y_rel - point.y_rel) / VISION_Y
      if far <= 1.0 and aside <= 1.0 and (best is None or far + aside < best[0]):
        best = far + aside, (point.source, point.track_id)
    if best is not None:
      seen.add(best[1])
  return seen


class VisionGate:
  """The front radar tracks not to follow. Only used while the radar thinks it is parked."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.tracks: dict[Identity, _Track] = {}
    self.active = False

  def update_speed(self, v_ego: float) -> None:
    """Every frame, also one without a model path."""
    self.active = v_ego >= (SPEED_OFF if self.active else SPEED_ON)

  def update(self, time_s: float, points: Iterable[RadarPointSnapshot], model: Any) -> frozenset[Identity]:
    points = [point for point in points if point.source == "frontRadar"]
    seen = _seen(_vision_cars(model), points)
    unseen = set()
    for point in points:
      identity = (point.source, point.track_id)
      track = self.tracks.get(identity)
      dt = time_s - track.time_s if track is not None else 0.0
      if (track is None or not 0.0 <= dt <= TRACK_GAP_S
          or abs(point.d_rel - track.d_rel - track.v_rel * dt) > TRACK_JUMP_D or abs(point.y_rel - track.y_rel) > TRACK_JUMP_Y):
        track, dt = _Track(time_s, point.d_rel, point.y_rel, point.v_rel, far_d=point.d_rel), 0.0
        self.tracks[identity] = track
      track.time_s, track.d_rel, track.y_rel, track.v_rel = time_s, point.d_rel, point.y_rel, point.v_rel
      track.far_d = max(track.far_d, point.d_rel)
      was_closing = track.closing and dt <= STEP_S
      track.closing = point.v_rel <= (CLOSING_OFF if was_closing else CLOSING)
      track.closing_s = track.closing_s + dt if track.closing and was_closing else 0.0
      track.known = (track.known or identity in seen or track.closing_s >= CLOSING_S - 1e-6
                     or track.far_d - point.d_rel >= CLOSED_D)
      if not (track.known or track.closing):
        unseen.add(identity)
    self.tracks = {identity: track for identity, track in self.tracks.items() if 0.0 <= time_s - track.time_s <= TRACK_GAP_S}
    return frozenset(unseen) if self.active else frozenset()
