"""The small map beside the camera's picture (cluster_ar_draw): the roads around the car, its place on them and its route.

Places are in tiles of the road map (tools/jetlink/hud_map.py sends them), x east and y south; ahead and right are metres.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

import numpy as np

EARTH_M = 40075016.686
TILES = 1 << 15
STEP_M = 22.0            # a road's points are at most this far apart, so that it can fade along its length
HOLD_S = 60.0            # without a position (a tunnel) the car goes on by its speed and yaw rate for so long
FIX_S = 2.5              # a position older than this says nothing about now
BLIND_S = 2.0            # driven so long without its turning being told, and where it heads is not known
GAP_S = 3.0              # longer without being drawn, and where it went meanwhile is not known
BEARING_MPS = 2.5        # slower, a position's bearing is noise
SURE, SURE_ANGLE, STEADY_RATE = 5, math.radians(12.0), math.radians(4.0)
FAR_M, FAR_S = 25.0, 1.0           # so far off and for so long: it is there. Before it has driven at a third of it, at once
ROUTE_M = 25.0           # nearer to its route than this, the car is on it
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
    self.put(place, packed, tile_roads(place, roads))

  def put(self, place, packed: bytes, roads: Roads) -> None:
    self.tiles[place] = packed, roads
    while len(self.tiles) > MAX_TILES:       # every new one is next to the car (tools/jetlink/hud_map.py)
      del self.tiles[max(self.tiles, key=lambda old: max(abs(old[0] - place[0]), abs(old[1] - place[1])))]
    self.roads = Roads.join([part for _, part in self.tiles.values()])

  def known(self, place) -> bool:
    return (int(place[0]), int(place[1])) in self.tiles


class CarOnMap:
  """The car's place and heading on the map. It goes by its own speed and turning, which are smooth and on time; the positions,
  which are late and point anywhere while it stands, only correct where it was when they were taken. It never slides: what is
  corrected to its side is a small part of the way it goes meanwhile."""

  def __init__(self) -> None:
    self.reset()
    self.blind = 0.0         # s driven while nobody told its turning
    self.seeing: float | None = None    # until when its heading was known then
    self.place: np.ndarray | None = None
    self.heading = 0.0       # radians from north, clockwise
    self.latitude = 0.0

  def reset(self) -> None:
    """It begins anew with the next position. The place stays, as the map may still be fading out."""
    self.lost = True
    self.last: float | None = None
    self.sure = 0            # positions in a row whose bearing was the heading while it drove
    self.fixed: float | None = None     # when the last position was taken
    self.far: float | None = None       # since when they say that it is somewhere else
    self.off, self.turn = np.zeros(2), 0.0       # still to be corrected
    self.moved, self.turned = np.zeros(2), 0.0   # corrected so far
    self.past: deque[tuple[float, np.ndarray, float, float]] = deque()   # t, place and heading without that, turn rate

  def update(self, here: Here | None, t: float, now: float, speed: float, yaw_rate: float | None, route: np.ndarray | None = None) -> bool:
    """t: now on the comma's clock; speed: negative in reverse; yaw_rate: None when it is not told. False: nobody knows where the car is."""
    if here is None or now - here.arrived >= HOLD_S:   # it may have come since now was read
      self.reset()
      return False
    if self.last is not None and not -1.0 < t - self.last < GAP_S:
      self.reset()
    dt = max(0.0, t - self.last) if self.last is not None else 0.0
    fresh = t - here.t < FIX_S
    if yaw_rate is None:
      yaw_rate, self.blind = 0.0, self.blind + (dt if abs(speed) > 0.3 else 0.0)
      self.seeing = t - dt if self.seeing is None else self.seeing
    elif self.blind < BLIND_S:
      self.blind, self.seeing = 0.0, None
    if self.blind > 0.5:
      old = self.fixed
      if here.t != old and here.t > self.seeing and here.speed > BEARING_MPS:   # taken since while it drove: it tells where it heads
        self.reset()
        self.blind, self.seeing, dt = max(0.0, t - here.t), here.t, 0.0
      elif self.blind >= BLIND_S:
        self.reset()
        self.fixed = old
        return False
    if self.lost and not fresh:   # where it went on since then is not known any more
      return False
    self.last, self.latitude = t if self.last is None else max(t, self.last), here.latitude
    metre = 1.0 / metres_per_tile(here.latitude)
    if self.lost:
      self.lost, self.place, self.heading = False, np.asarray(here.place, float), math.radians(here.bearing)
      if here.t < self.last:   # it was there then, and is further on by now
        self.past.append((here.t, self.place, self.heading, yaw_rate))
        self.place = self.place + here.speed * (t - here.t) * metre * _way(self.heading)
    else:
      self.place = self.place + speed * dt * metre * _way(self.heading + yaw_rate * dt * 0.5)
      self.heading += yaw_rate * dt
    self.past.append((self.last, self.place - self.moved, self.heading - self.turned, yaw_rate))
    while self.past[-1][0] - self.past[0][0] > FIX_S + 1.0:
      self.past.popleft()
    if fresh and here.t != self.fixed:
      self.fixed = here.t
      self._fix(here, speed, yaw_rate, metre, route)
    self._correct(dt, speed, metre)
    return True

  def _then(self, t: float, speed: float, yaw_rate: float, metre: float) -> tuple[np.ndarray, float]:
    """Where it was, or will be, at t."""
    late = t - self.past[-1][0]
    if late >= 0.0:
      return self.place + speed * min(late, 0.5) * metre * _way(self.heading), self.heading + yaw_rate * min(late, 0.5)
    after = next((i for i, one in enumerate(self.past) if one[0] >= t), 0)
    (t0, place0, heading0, _), (t1, place1, heading1, _) = self.past[max(0, after - 1)], self.past[after]
    k = (t - t0) / (t1 - t0) if t1 > t0 and t > t0 else 0.0
    return place0 + (place1 - place0) * k + self.moved, heading0 + (heading1 - heading0) * k + self.turned

  def _fix(self, here: Here, speed: float, yaw_rate: float, metre: float, route: np.ndarray | None) -> None:
    place, heading = self._then(here.t, speed, yaw_rate, metre)
    bearing, target = math.radians(here.bearing), np.asarray(here.place, float)
    lane = None
    if route is not None:
      lane = beside_route(target, bearing if here.speed > BEARING_MPS else heading if self.sure >= SURE else None, route, metre)
    if here.speed > BEARING_MPS and speed > BEARING_MPS * 0.5:
      # Its bearing is that of the last second or so: in a turn it says where the car no longer goes.
      if self.sure < SURE or max(abs(one[3]) for one in self.past if one[0] > here.t - 1.5) < STEADY_RATE:
        self.turn = _angle(bearing - heading)
        self.sure = min(SURE, self.sure + 1) if abs(self.turn) < SURE_ANGLE else self.sure if self.sure >= SURE else 0
    elif self.sure < SURE and lane is not None and abs(speed) < 0.3:   # it has not driven yet: along its route, as nothing else says
      self.turn = _angle(lane[1] - heading)
    if lane is not None:
      target = target + lane[0]
    self.off = target - place
    away = float(np.hypot(*self.off)) / metre
    if away <= (FAR_M if self.sure >= SURE else FAR_M / 3.0):
      self.far = None
    elif self.far is None:
      self.far = here.t
    if self.far is not None and (here.t - self.far >= FAR_S or self.sure < SURE):
      self.moved, self.place, self.off, self.far = self.moved + self.off, self.place + self.off, np.zeros(2), None

  def _correct(self, dt: float, speed: float, metre: float) -> None:
    turn = self.turn * (1.0 - math.exp(-dt / (1.5 if self.sure >= SURE and abs(self.turn) < math.radians(25.0) else 0.25)))
    way = _way(self.heading)
    side = np.array([-way[1], way[0]])
    went, k = abs(speed) * dt * metre, 1.0 - math.exp(-dt / 1.0)
    ahead, right = float(self.off @ way) * k, float(self.off @ side) * k
    share = min(0.2, 0.05 + 0.006 * abs(float(self.off @ side)) / metre)      # of its way: 3 to 11 degrees
    move = min(max(ahead, -0.4 * went), 0.4 * went) * way + min(max(right, -share * went), share * went) * side
    self.place, self.moved, self.off = self.place + move, self.moved + move, self.off - move
    self.heading, self.turned, self.turn = self.heading + turn, self.turned + turn, self.turn - turn

  def flat(self, places: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Metres ahead of the car and to its right."""
    away = (places - self.place) * metres_per_tile(self.latitude)
    s, c = math.sin(self.heading), math.cos(self.heading)
    return away[:, 0] * s - away[:, 1] * c, away[:, 0] * c + away[:, 1] * s


class Nearby:
  """The roads that can be on the panel's map soon, found anew every NEW_M of the way: a city has 30000 points around the car."""
  NEW_M, REACH_M = 60.0, 900.0      # the panel shows 495 m ahead and 640 m aside

  def __init__(self) -> None:
    self.of: Roads | None = None
    self.place = np.zeros(2)
    self.roads = NO_ROADS

  def find(self, car: CarOnMap, roads: Roads) -> Roads:
    metre = 1.0 / metres_per_tile(car.latitude)
    if roads is not self.of or np.abs(car.place - self.place).max() > self.NEW_M * metre:
      self.of, self.place = roads, car.place
      near = (np.abs(roads.places - car.place) < self.REACH_M * metre).all(axis=1)
      first = roads.first[near[roads.first] | near[roads.first + 1]]
      self.roads = part_of(roads, first)
    return self.roads


def part_of(roads: Roads, first: np.ndarray) -> Roads:
  """Only the pieces that begin at first."""
  used = np.zeros(len(roads.places), bool)
  used[first] = used[first + 1] = True
  used = np.flatnonzero(used)
  place = np.empty(len(roads.places), int)
  place[used] = np.arange(len(used))
  return Roads(roads.places[used], roads.normals[used], roads.widths[used], roads.lights[used], place[first])


def _way(heading: float) -> np.ndarray:
  return np.array([math.sin(heading), -math.cos(heading)])


def _angle(a: float) -> float:
  return (a + math.pi) % (2.0 * math.pi) - math.pi


def beside_route(place: np.ndarray, heading: float | None, route: np.ndarray, metre: float) -> tuple[np.ndarray, float] | None:
  """The way from a position to the route beside it, and the route's heading there; None away from it or going another way."""
  if len(route) < 2:
    return None
  a, step = route[:-1] - place, np.diff(route, axis=0)
  share = np.clip(-(a * step).sum(axis=1) / np.maximum((step ** 2).sum(axis=1), 1e-18), 0.0, 1.0)
  near = a + share[:, None] * step
  away = np.hypot(near[:, 0], near[:, 1]) / metre
  way = np.arctan2(step[:, 0], -step[:, 1])
  i = int(np.argmin(away if heading is None else away + 2.0 * ROUTE_M * (np.cos(way - heading) < 0.6)))
  if away[i] >= ROUTE_M or (heading is not None and math.cos(way[i] - heading) < 0.6):
    return None
  return near[i] * min(1.0, (ROUTE_M - away[i]) / 8.0), float(way[i])


ROUND = np.hanning(9)[1:-1] / np.hanning(9).sum()     # over 21 m of a corner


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
  # Onto it at a flat angle: the next point may be half a kilometre on.
  size = math.sqrt(long2[i])
  onto = share[i] + max(12.0, 4.0 * float(np.hypot(*(a[i] + share[i] * step[i])))) / size
  rest = np.concatenate([[[0.0, 0.0]], [a[i] + onto * step[i]] if onto < 1.0 else np.empty((0, 2)), points[i + 1:]])
  along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(rest, axis=0).T))])
  if along[-1] < 3.0:
    return None
  at = np.arange(0.0, min(along[-1], end_m), 3.0)
  line = np.stack([np.interp(at, along, rest[:, 0]), np.interp(at, along, rest[:, 1])], axis=1)
  wide = np.concatenate([line[:1].repeat(3, axis=0), line, line[-1:].repeat(3, axis=0)])
  return np.stack([np.convolve(wide[:, k], ROUND, "valid") for k in (0, 1)], axis=1)
