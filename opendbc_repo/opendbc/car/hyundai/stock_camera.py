"""Cars the stock front camera reports on its own CAN bus (0x738 header, 0x739-0x756 objects), for the screens only.

Measured on an Elantra AD with a retrofitted Bosch SCC radar (logs of 2026-12-24, 3 minutes of driving). That radar
sends one lead in SCC11 and its own object list (0x601-0x612) is on no bus we receive, so the only other cars we can
know about are the stock camera's.

SCC11 ACC_ObjLatPos: the DBC (0.1 m, and right-positive as this interface used it) does not fit this car. One count is
about 0.85 m and left is positive: counts -1/0/1/2/3 came with the camera's car at -0.9/0.0/0.5/1.7/2.5 m, and the road
video shows a lead left of centre at count +1. That is too coarse to draw smoothly, so the camera's position is used and
the radar's only tells which camera car is the lead, or stands in when the camera has none.

Nothing here selects a lead or brakes: the lead's yRel is not used for control (radar_motion/controller.py), and the
other cars go to RadarData.displayPoints, which only the screens read.
"""
from dataclasses import dataclass

from opendbc.car import structs
from opendbc.car.hyundai.radar_bosch import BOSCH_CAMERA_HEADER, BOSCH_CAMERA_LAST_OBJECT, BoschCameraCycleCache

# The camera's lateral reads this much further left than the comma camera's lead, at every range (5-60 m).
CAMERA_LEFT_OFFSET_M = 0.25
SCC_LATERAL_SCALE = 8.5             # decoded ACC_ObjLatPos (0.1 per count) -> metres, left positive
MATCH_MIN_DREL_M = 3.0
MATCH_DREL_FRACTION = 0.12
MATCH_MAX_VREL_MPS = 2.0
MATCH_MAX_LATERAL_M = 1.2           # half a radar count plus the spread seen around it
SAME_CAR_BONUS_M = 1.0              # stay with the matched car when another one fits about as well
HOLD_NS = 160_000_000               # four camera cycles
MIN_CYCLES = 5                      # drawn once seen for 0.2 s
MAX_DISTANCE_M = 100.0
MAX_LATERAL_M = 12.0
# Clear of the radar slots (0-411), corner IDs (1000 up) and group 3 IDs (1000000 up).
TRACK_ID_START = 2_000_000


@dataclass(frozen=True, slots=True)
class StockCameraCar:
  track_id: int
  d_rel: float
  y_rel: float      # left positive, in the comma camera's frame
  v_rel: float
  cycles: int


class StockCameraCars:
  def __init__(self, bus: int):
    self.bus = bus
    self.cache = BoschCameraCycleCache()
    self.lead_id: int | None = None
    self._completed = 0
    self._cars: tuple[StockCameraCar, ...] = ()
    self._cars_ns = 0
    self._now_ns = 0

  def update(self, can_packets) -> None:
    for timestamp_ns, frames in can_packets:
      self._now_ns = max(self._now_ns, timestamp_ns)
      for address, data, bus in frames:
        if bus == self.bus and BOSCH_CAMERA_HEADER <= address <= BOSCH_CAMERA_LAST_OBJECT:
          self.cache.ingest(timestamp_ns, address, data)
      if self.cache.completed_cycles != self._completed:
        self._completed = self.cache.completed_cycles
        self._read_cycle(timestamp_ns)

  def _read_cycle(self, timestamp_ns: int) -> None:
    snapshot = self.cache.snapshot(timestamp_ns)
    if snapshot is None:
      return
    objects, count, _, complete_ns = snapshot
    fresh = complete_ns - self._cars_ns <= HOLD_NS
    cycles = {car.track_id: car.cycles for car in self._cars} if fresh else {}
    cars = []
    for obj in objects[:count]:
      track_id = TRACK_ID_START + obj.episode
      cars.append(StockCameraCar(track_id, obj.long_m, -obj.lat_m - CAMERA_LEFT_OFFSET_M, obj.vrel_mps,
                                 cycles.get(track_id, 0) + 1))
    self._cars, self._cars_ns = tuple(cars), complete_ns

  def cars(self) -> tuple[StockCameraCar, ...]:
    return self._cars if self._cars_ns and self._now_ns - self._cars_ns <= HOLD_NS else ()

  def lead_lateral(self, d_rel: float, v_rel: float, scc_lateral: float) -> float:
    """Left-positive lateral of the SCC lead: its car in the camera, else the radar's own coarse value."""
    coarse = scc_lateral * SCC_LATERAL_SCALE
    best = None
    for car in self.cars():
      distance_error, lateral_error = abs(car.d_rel - d_rel), abs(car.y_rel - coarse)
      if (distance_error > max(MATCH_MIN_DREL_M, MATCH_DREL_FRACTION * d_rel) or lateral_error > MATCH_MAX_LATERAL_M or
          abs(car.v_rel - v_rel) > MATCH_MAX_VREL_MPS):
        continue
      cost = distance_error + 2.0 * lateral_error - (SAME_CAR_BONUS_M if car.track_id == self.lead_id else 0.0)
      if best is None or cost < best[0]:
        best = (cost, car)
    self.lead_id = None if best is None else best[1].track_id
    return coarse if best is None else best[1].y_rel

  def display_points(self, v_ego: float) -> list:
    """Every other car. radarSource "scc" (the factory system's) keeps RadarTrackFlip, a radar setting, off them."""
    points = []
    for car in self.cars():
      if (car.track_id == self.lead_id or car.cycles < MIN_CYCLES or not 0.0 < car.d_rel <= MAX_DISTANCE_M or
          abs(car.y_rel) > MAX_LATERAL_M):
        continue
      point = structs.RadarData.RadarPoint()
      point.trackId, point.radarSource, point.measured = car.track_id, "scc", True
      point.dRel, point.yRel, point.vRel = car.d_rel, car.y_rel, car.v_rel
      point.vLead, point.aRel, point.yvRel = v_ego + car.v_rel, float('nan'), 0.0
      points.append(point)
    return points
