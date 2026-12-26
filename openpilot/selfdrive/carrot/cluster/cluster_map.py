"""The small map beside the camera's picture (cluster_ar_draw): the roads around the car, its place on them and its route.

Places are in tiles of the road map (tools/jetlink/hud_map.py sends them), x east and y south; ahead and right are metres.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

EARTH_M = 40075016.686
TILES = 1 << 15
STEP_M = 22.0            # a road's points are at most this far apart, so that it can fade along its length
HOLD_S = 30.0            # without a position (a tunnel) the car goes on by its speed and yaw rate for so long
JUMP_M = 60.0
# (width px, brightness) at the car; the ways through parks and yards are left out
ROADS = {"trunk": (8.0, 140), "primary": (7.0, 135), "secondary": (6.0, 120), "tertiary": (4.6, 100),
         "residential": (2.6, 62), "unclassified": (2.6, 62), "living_street": (2.2, 50)}
HIGHWAY = (9.0, 150)
TUNNEL = 0.45


def metres_per_tile(latitude: float) -> float:
  return EARTH_M * math.cos(math.radians(latitude)) / TILES


@dataclass(frozen=True)
class Roads:
  """Every road around as one set of points; first are those with their road's next point behind them, thin roads first."""
  places: np.ndarray       # N x 2
  normals: np.ndarray      # N x 2, to the right of the road's direction, 1 tile long
  widths: np.ndarray
  lights: np.ndarray       # 0..1
  first: np.ndarray

  @staticmethod
  def join(parts: list[Roads]) -> Roads:
    parts = [part for part in parts if len(part.places)]
    if not parts:
      return NO_ROADS
    starts = np.cumsum([0, *(len(part.places) for part in parts[:-1])])
    first = np.concatenate([part.first + start for part, start in zip(parts, starts, strict=True)])
    widths = np.concatenate([part.widths for part in parts])
    return Roads(np.concatenate([part.places for part in parts]), np.concatenate([part.normals for part in parts]), widths,
                 np.concatenate([part.lights for part in parts]), first[np.argsort(widths[first], kind="stable")])


NO_ROADS = Roads(np.empty((0, 2)), np.empty((0, 2)), np.empty(0), np.empty(0), np.empty(0, int))


def tile_roads(place: tuple[int, int], roads) -> Roads:
  """roads: vector_tile.decode_roads' of that tile."""
  step = STEP_M / (EARTH_M * 0.8 / TILES)
  places, normals, widths, lights, first, count = [], [], [], [], [], 0
  for road in roads:
    style = HIGHWAY if road.kind == "highway" else ROADS.get(road.detail.removesuffix("_link"))
    if style is None:
      continue
    points = np.asarray(place, float) + np.asarray(road.points, float) / road.extent
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))])
    if along[-1] <= 1e-6:
      continue
    keep = np.concatenate([[True], np.diff(along) > 1e-9])
    points, along = points[keep], along[keep]
    at = np.union1d(along, np.arange(0.0, along[-1], step))
    points = np.stack([np.interp(at, along, points[:, 0]), np.interp(at, along, points[:, 1])], axis=1)
    way = np.gradient(points, axis=0)
    way /= np.maximum(np.hypot(way[:, 0], way[:, 1]), 1e-12)[:, None]
    n = len(points)
    places.append(points)
    normals.append(np.stack([-way[:, 1], way[:, 0]], axis=1))
    widths.append(np.full(n, style[0]))
    lights.append(np.full(n, style[1] / 255.0 * (TUNNEL if road.tunnel else 1.0)))
    first.append(np.arange(count, count + n - 1))
    count += n
  if not places:
    return NO_ROADS
  return Roads(np.concatenate(places), np.concatenate(normals), np.concatenate(widths), np.concatenate(lights), np.concatenate(first))


@dataclass(frozen=True)
class Here:
  t: float                 # on the comma's clock, as the pictures' own
  place: tuple[float, float]
  latitude: float
  bearing: float           # degrees from north, clockwise
  speed: float             # m/s
  arrived: float           # on this computer's clock


MAX_TILES = 25     # all that are at most two from the last one


class RoadMap:
  """What has come of the map. One thread feeds it; what it hands out is never changed afterwards."""

  def __init__(self) -> None:
    self.tiles: dict[tuple[int, int], tuple[bytes, Roads]] = {}
    self.roads: Roads = NO_ROADS
    self.at: Here | None = None
    self.route: np.ndarray = np.empty((0, 2))     # places
    self.route_at = 0.0      # when it was told, on this computer's clock

  def here(self, t, place, latitude, bearing, speed, arrived) -> None:
    self.at = Here(t, place, latitude, bearing, speed, arrived)

  def way(self, places: np.ndarray, arrived: float) -> None:
    self.route, self.route_at = places, arrived

  def has(self, place, packed: bytes) -> bool:
    return place in self.tiles and self.tiles[place][0] == packed

  def tile(self, place, packed: bytes, roads) -> None:
    self.tiles[place] = packed, tile_roads(place, roads)
    while len(self.tiles) > MAX_TILES:       # every new one is next to the car (tools/jetlink/hud_map.py)
      del self.tiles[max(self.tiles, key=lambda old: max(abs(old[0] - place[0]), abs(old[1] - place[1])))]
    self.roads = Roads.join([part for _, part in self.tiles.values()])

  def known(self, place) -> bool:
    return (int(place[0]), int(place[1])) in self.tiles


class CarOnMap:
  """The car's place and heading on the map, steady: it goes by its own speed and turning, and the position only corrects it."""

  def __init__(self) -> None:
    self.place: np.ndarray | None = None
    self.heading = 0.0       # radians from north, clockwise
    self.latitude = 0.0
    self.last: float | None = None

  def update(self, here: Here | None, t: float, now: float, speed: float, yaw_rate: float) -> bool:
    """t: the picture's time. False: nobody knows where the car is."""
    if here is None or now - here.arrived >= HOLD_S:   # it may have come since now was read
      self.place = self.last = None
      return False
    dt = t - self.last if self.last is not None else 0.0
    if dt < 0.0 or dt > 1.0:
      self.place = None
    self.last, self.latitude = t, here.latitude
    metre = 1.0 / metres_per_tile(here.latitude)
    bearing = math.radians(here.bearing)
    age = max(-0.5, min(1.5, t - here.t))
    target = np.asarray(here.place, float) + here.speed * age * metre * np.array([math.sin(bearing), -math.cos(bearing)])
    if self.place is not None:
      self.heading += yaw_rate * dt
      self.place = self.place + max(0.0, speed) * dt * metre * np.array([math.sin(self.heading), -math.cos(self.heading)])
    fresh = t - here.t < 1.5
    if self.place is None and not fresh:   # where it went on since then is not known any more
      return False
    if self.place is None or (fresh and np.hypot(*(target - self.place)) > JUMP_M * metre):
      self.place, self.heading = target, bearing
    elif fresh:
      self.place = self.place + (1.0 - math.exp(-dt / 0.8)) * (target - self.place)
      if here.speed > 2.0:   # a standing car's bearing is noise
        turn = (bearing - self.heading + math.pi) % (2.0 * math.pi) - math.pi
        self.heading += (1.0 - math.exp(-dt / 1.2)) * turn
    return True

  def flat(self, places: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Metres ahead of the car and to its right."""
    away = (places - self.place) * metres_per_tile(self.latitude)
    s, c = math.sin(self.heading), math.cos(self.heading)
    return away[:, 0] * s - away[:, 1] * c, away[:, 0] * c + away[:, 1] * s


def route_ahead(car: CarOnMap, route: np.ndarray, end_m: float = 620.0, off_m: float = 40.0) -> np.ndarray | None:
  """(ahead, right) every 3 m from the car on along its route, its corners round; None when the car is not on it."""
  if len(route) < 2:
    return None
  points = np.stack(car.flat(route), axis=1)
  a, step = points[:-1], np.diff(points, axis=0)
  long2 = np.maximum((step ** 2).sum(axis=1), 1e-9)
  share = np.clip(-(a * step).sum(axis=1) / long2, 0.0, 1.0)
  away = np.hypot(*(a + share[:, None] * step).T)
  away = away + 25.0 * (step[:, 0] < 0.0)        # rather the part that goes the car's way, where the route comes back beside itself
  i = int(np.argmin(away))
  if np.hypot(*(a[i] + share[i] * step[i])) > off_m:
    return None
  rest = np.concatenate([[[0.0, 0.0]], points[i + 1:]])
  along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(rest, axis=0).T))])
  if along[-1] < 3.0:
    return None
  at = np.arange(0.0, min(along[-1], end_m), 3.0)
  line = np.stack([np.interp(at, along, rest[:, 0]), np.interp(at, along, rest[:, 1])], axis=1)
  weight = np.hanning(9)[1:-1]
  weight /= weight.sum()
  wide = np.pad(line, ((3, 3), (0, 0)), mode="edge")
  return np.stack([np.convolve(wide[:, k], weight, "valid") for k in (0, 1)], axis=1)
