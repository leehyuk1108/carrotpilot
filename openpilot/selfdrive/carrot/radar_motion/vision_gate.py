"""Ask the camera before following a radar track, for a radar whose own car says it is parked.

The Malibu ASCM harness can start a drive with the ASCM in its fault (carState.radarStandstillFault): the speed it gives
the radar is held at 0-1 km/h. The radar then works in the mode it otherwise shows only at a standstill, and on the road
it reports barriers and noise walls as cars 8-26 m ahead, 1-2 m to the side, moving about as fast as we do. radard took
them for cut-ins and leads and the car braked on an empty road (000000ea--e0b627d5e4, 2026-12-25: 95 -> 82 km/h and
86 -> 77 km/h).

Measured on 5 drives of that car in this state (2026-12, 159 min above 45 km/h, the same controller replayed; "seen" is
leadsV3 at 0.5 or more near the track, from 3 s before to 3 s after):
- 115 leads and cut-ins were never seen. 31 of them came with braking; none closed faster than 3.6 m/s.
- 70 were seen: 27 at once, the other 43 after 0.55 s (median) and at most 1.4 s. All of those were pulling away but one;
- that one (000000cd segment 55, 55 km/h, a real car that needed the brakes at once) closed at 6 m/s.
So a track counts once the camera has seen a car there, and a track closing fast counts by itself.
"""
from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from typing import Any

from openpilot.selfdrive.carrot.radar_motion.primary import RADAR_TO_CAMERA_M, RadarPointSnapshot

SPEED_ON = 12.5         # m/s (45 km/h): below, the phantoms did not brake and the radar's own leads were mostly real
SPEED_OFF = 11.0        # m/s
VISION_PROB = 0.5
VISION_LEADS = 2        # leadsV3 now and in 2 s: the second one sees a car on its way in earlier
VISION_Y = 2.0          # m
VISION_D = 5.0          # m, or
VISION_D_RATIO = 0.35   # of the range: the camera's distance to a car it has just found is that far off
CLOSING_FAST = -4.5     # m/s vRel
HOLD_S = 2.0            # after the camera last saw it (it dropped a real lead for 0.5 s in 000000cd segment 55)
TRACK_GAP_S = 0.5       # a track missing longer, or jumping further, is another object under a reused id
TRACK_JUMP_D = 6.0      # m
TRACK_JUMP_Y = 2.0      # m

Identity = tuple[str, int]


@dataclass(slots=True)
class _Track:
  seen_s: float
  d_rel: float
  y_rel: float
  supported_s: float | None


def _vision_cars(model: Any) -> list[tuple[float, float]]:
  cars = []
  for lead in list(getattr(model, "leadsV3", ()))[:VISION_LEADS]:
    if float(lead.prob) >= VISION_PROB and len(lead.x) and len(lead.y):
      cars.append((float(lead.x[0]) - RADAR_TO_CAMERA_M, -float(lead.y[0])))
  return cars


class VisionGate:
  """The front radar tracks not to follow. update() is only called while the radar thinks it is parked."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.tracks: dict[Identity, _Track] = {}
    self.active = False

  def update(self, time_s: float, v_ego: float, points: Iterable[RadarPointSnapshot], model: Any) -> frozenset[Identity]:
    self.active = v_ego >= (SPEED_OFF if self.active else SPEED_ON)
    cars = _vision_cars(model)
    unseen = set()
    for point in points:
      if point.source != "frontRadar":
        continue
      identity = (point.source, point.track_id)
      track = self.tracks.get(identity)
      if (track is None or not 0.0 <= time_s - track.seen_s <= TRACK_GAP_S
          or abs(point.d_rel - track.d_rel) > TRACK_JUMP_D or abs(point.y_rel - track.y_rel) > TRACK_JUMP_Y):
        track = self.tracks[identity] = _Track(time_s, point.d_rel, point.y_rel, None)
      track.seen_s, track.d_rel, track.y_rel = time_s, point.d_rel, point.y_rel
      if point.v_rel <= CLOSING_FAST or any(
          abs(d_rel - point.d_rel) <= max(VISION_D, VISION_D_RATIO * point.d_rel) and abs(y_rel - point.y_rel) <= VISION_Y
          for d_rel, y_rel in cars):
        track.supported_s = time_s
      if track.supported_s is None or time_s - track.supported_s > HOLD_S:
        unseen.add(identity)
    self.tracks = {identity: track for identity, track in self.tracks.items() if 0.0 <= time_s - track.seen_s <= TRACK_GAP_S}
    return frozenset(unseen) if self.active else frozenset()
