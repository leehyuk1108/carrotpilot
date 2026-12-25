"""Ask the camera before following a radar track, for a radar whose own car says it is parked.

The Malibu ASCM harness can start a drive with the ASCM in its fault (carState.radarStandstillFault): the speed it gives
the radar is held at 0-1 km/h. The radar then works in the mode it otherwise shows only at a standstill, and on the road
it reports barriers and noise walls as cars 7-30 m ahead, 1-2 m to the side, moving about as fast as we do. radard took
them for cut-ins and leads and the car braked on an empty road (000000ea--e0b627d5e4, 2026-12-25: 95 -> 82 km/h and
86 -> 77 km/h).

Measured on 5 drives of that car in this state (2026-12, 159 min above 45 km/h, the same controller replayed; "seen" is
leadsV3 at 0.5 or more near the track, from 3 s before to 3 s after):
- 115 leads and cut-ins were never seen. With the real MPC on top, 17 slowdowns below -0.5 m/s^2 came from them; 1 is left.
- 70 were seen: 27 at once, the other 43 after 0.55 s (median) and at most 1.4 s. All of those were pulling away but one;
- that one (000000cd segment 55, 55 km/h, a real car that needed the brakes at once) closed at 6 m/s.
- Of the 102 never-seen tracks that became leads, 2 closed faster than 2.5 m/s: a guardrail (000000d9 segment 50) and a
  real car in the next lane. How long a track lasts says nothing: barriers stayed for up to 35 s.
So a track counts once the camera has seen a car there, and while it is closing. A real car that keeps its distance and
that the camera does not see is not followed: that is the price in this state, and it ends with the next ignition cycle.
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
CLOSING = -2.5          # m/s vRel: followed without the camera
CLOSING_S = 0.3         # closing this long is trusted for HOLD_S more, so our own braking does not drop it again
HOLD_S = 2.0            # after a look from the camera (it dropped a real lead for 0.5 s in 000000cd segment 55)
KNOWN_S = 1.0           # seen this long in all: a real car, followed until the radar loses it
TRACK_GAP_S = 0.5       # a track missing longer, or further than this from where its own speed puts it, is another
TRACK_JUMP_D = 1.5      # m: object under a reused id (real cars: 0.33 m and 0.64 m at most in 34262 measurements)
TRACK_JUMP_Y = 1.0      # m

Identity = tuple[str, int]


@dataclass(slots=True)
class _Track:
  time_s: float
  d_rel: float
  y_rel: float
  v_rel: float
  camera_s: float = 0.0   # how long the camera has seen it, in all
  closing_s: float = 0.0  # how long it has been closing without a break
  trusted_until_s: float = float("-inf")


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
        track, dt = _Track(time_s, point.d_rel, point.y_rel, point.v_rel), 0.0
        self.tracks[identity] = track
      track.time_s, track.d_rel, track.y_rel, track.v_rel = time_s, point.d_rel, point.y_rel, point.v_rel
      closing = point.v_rel <= CLOSING
      track.closing_s = track.closing_s + dt if closing else 0.0
      if identity in seen:
        track.camera_s += dt
      if identity in seen or track.closing_s >= CLOSING_S:
        track.trusted_until_s = time_s + HOLD_S
      if not (closing or time_s <= track.trusted_until_s or track.camera_s >= KNOWN_S):
        unseen.add(identity)
    self.tracks = {identity: track for identity, track in self.tracks.items() if 0.0 <= time_s - track.time_s <= TRACK_GAP_S}
    return frozenset(unseen) if self.active else frozenset()
