"""Route-relative map pose and progress tracking."""
import numpy as np

MAX_LATITUDE = 85.05112878


def route_coordinates(route) -> np.ndarray:
  """A navRoute message as (longitude, latitude) rows."""
  return np.array([(c.longitude, c.latitude) for c in route.coordinates], dtype=np.float64).reshape((-1, 2))


# Training renders the map on the route rather than at the measured position:
# the ego is projected onto the route, the frame is centered there and headed along the route's tangent.
PROJECTION_WINDOW = (-30.0, 100.0)  # meters around the previous progress to search; a loop cannot capture the ego
# Without GPS the car may leave that window: 28 s without it lost the route for good (2026-12-26 18:50). The wheels say how far.
GAP = 80.0  # meters driven that the progress along the route does not show: the window may no longer hold the car
GAP_MARGIN = 0.1  # of the way driven: the wheels' speed is a few percent off, and so is the route's length
GAP_NEAR = 50.0  # meters around the place the way driven leads to: the position is late, and so was the last one
GAP_CONFIRM = 20.0  # meters to drive on where it is not clear which spot of the route it is
GAP_SURE = 100.0  # meters to drive on where the way driven leads elsewhere: a position is extrapolated for 2 s at most
GAP_ASIDE = 20.0  # meters by which a position may leave its spot between two of them: their bias is the same, but a corner may be cut
GAP_CLEARLY = 15.0  # meters by which the right spot fits the way driven better than any other one
GAP_CORNER = 5.0  # meters by which it has to fit better than another one around the same corner
GAP_SEPARATE = 30.0, 45.0  # meters along the route, or degrees of heading, between two spots that count as different ones
HEADING_HALF_WINDOW = 50.0  # meters; the heading is the chord of the route this far behind and ahead


def cumulative_distance(route: np.ndarray) -> np.ndarray:
  """Haversine meters along [(longitude, latitude), ...]."""
  points = np.radians(route)
  (lon1, lat1), (lon2, lat2) = points[:-1].T, points[1:].T
  h = np.sin((lat2 - lat1) / 2) ** 2 + np.cos(lat1) * np.cos(lat2) * np.sin((lon2 - lon1) / 2) ** 2
  return np.r_[0.0, np.cumsum(2 * 6371008.8 * np.arctan2(np.sqrt(h), np.sqrt(1 - h)))]


class RouteTracker:
  """Progress of the ego along a route, in meters, and the map pose at that progress."""

  def __init__(self, route: np.ndarray):
    self.route = np.asarray(route, dtype=np.float64).reshape((-1, 2))
    self.distance = cumulative_distance(self.route) if len(self.route) >= 2 else np.zeros(len(self.route))
    self.progress = -np.inf  # the first fix may land anywhere on the route
    self.travelled = 0.0  # meters driven beyond that progress
    self.doubt = None  # ([(spot, travelled when it began)], travelled, position, fix) of positions after a gap that could not be placed

  def travel(self, meters: float) -> None:
    """The way the car makes, with or without a position."""
    if np.isfinite(meters) and meters > 0:
      self.travelled += float(meters)

  def _spots(self, end: float, longitude: float, latitude: float, max_distance: float) -> list[float]:
    """Where between the window's start and `end` the route passes the point (meters along it), the nearest first."""
    near = np.flatnonzero((self.distance[1:] >= self.progress + PROJECTION_WINDOW[0]) & (self.distance[:-1] <= end) &
                          (np.diff(self.distance) > 1e-3))  # a point given twice is no part of the way
    if not len(near):
      return []
    origin = self.route[0]
    scale = np.array([111320.0 * np.cos(np.radians(origin[1])), 110540.0])
    path, point = (self.route - origin) * scale, (np.array([longitude, latitude]) - origin) * scale
    a, ab = path[near], path[near + 1] - path[near]
    foot = ((point - a) * ab).sum(axis=1) / np.maximum((ab * ab).sum(axis=1), 1e-12)
    along = np.clip(foot, 0, 1)
    where = self.distance[near] + along * (self.distance[near + 1] - self.distance[near])
    away = np.sqrt(((a + along[:, None] * ab - point) ** 2).sum(axis=1))
    # Going along the route the point is nearest beside it, or at a corner that both legs end at, or at the end. The legs' distances are not
    # compared: of a road that turns back they are the same but for the rounding (Codex 2026-12-26)
    beside = (foot > 0) & (foot < 1)
    corner = (foot >= 1) & np.r_[foot[1:] <= 0, True]
    spots: list[float] = []
    for i in sorted(np.flatnonzero((beside | corner) & (away <= max_distance)), key=lambda i: away[i]):
      if not any(self._one_place(where[i], spot) for spot in spots):
        spots.append(float(where[i]))
    return spots

  def _one_place(self, spot: float, other: float, turn: float = GAP_SEPARATE[1]) -> bool:
    """Both legs of a corner are, both sides of a road that turns back are not."""
    turned = abs((self.pose(spot)[2] - self.pose(other)[2] + 180) % 360 - 180)
    return abs(spot - other) <= GAP_SEPARATE[0] and turned <= turn

  def _aside(self, spot: float, position, later_spot: float, later_position) -> float:
    """Meters between the way from one spot to the other on the map and the way between their positions."""
    scale = np.array([111320.0 * np.cos(np.radians(position[1])), 110540.0])
    way = np.subtract(self.pose(later_spot)[:2], self.pose(spot)[:2]) - np.subtract(later_position, position)
    return float(np.hypot(*(way * scale)))

  def _after_gap(self, longitude: float, latitude: float, driven: float, max_distance: float, fix: float | None) -> float | None:
    """The progress at a position after a gap, `driven` meters after the last one, or None while it is not clear.

    The way back of a road may be nearer to the first position than the way there, and that position may still be the one from
    before the gap (Codex 2026-12-26). So it is taken at once only where the route passes it once, at about the place the way
    driven leads to. Otherwise the car drives on: the right spot moves along the route as far as the car does, and on the map
    where the positions do: from the end of the road to the way back it is as far, but not that way (Codex 2026-12-26). As long
    as another one fits nearly as well there is none, since a position is some meters off itself. Where the way driven leads elsewhere it has to fit for longer.
    A fix that was not clear says nothing new later: carried on by the speed, it moves with the car anywhere."""
    earlier, then, at, before = self.doubt or ([], -np.inf, (longitude, latitude), None)
    if fix is not None and fix == before:
      return None
    spots = self._spots(self.progress + PROJECTION_WINDOW[1] + driven * (1 + GAP_MARGIN), longitude, latitude, max_distance)
    likely = [spot for spot in spots if abs(spot - self.progress - driven) <= GAP_NEAR + GAP_MARGIN * driven]
    if len(spots) == 1 and likely:
      return spots[0]
    moved = driven - then
    if moved < GAP_CONFIRM:
      self.doubt = (earlier, then, at, fix)
      return None
    since, off = {}, {}  # since when each spot has moved with the car, and by how many meters it has not
    for spot in spots:
      ways = [(abs(spot - other - moved), self._aside(other, at, spot, (longitude, latitude)), began) for other, began in earlier]
      since[spot] = min([began for along, aside, began in ways if along <= GAP_MARGIN * moved + 8 and aside <= GAP_MARGIN * moved + GAP_ASIDE],
                        default=driven)
      off[spot] = min([max(along, aside) for along, aside, _ in ways], default=np.inf)
    self.doubt = (list(since.items()), driven, (longitude, latitude), fix)
    right = [spot for spot in likely if since[spot] < driven and all(
      off[other] - off[spot] > (GAP_CORNER if self._one_place(spot, other, 90.0) else GAP_CLEARLY) for other in likely if other != spot)]
    right = right or [spot for spot in spots if driven - since[spot] >= GAP_SURE]
    return right[0] if len(right) == 1 else None

  def project(self, longitude: float, latitude: float) -> float:
    """Advance to the nearest spot on the route within the window ahead of the previous progress."""
    if len(self.route) < 2:
      raise ValueError("Route needs at least two coordinates")
    origin = self.route[0]
    scale = np.array([111320.0 * np.cos(np.radians(origin[1])), 110540.0])
    path, point = (self.route - origin) * scale, (np.array([longitude, latitude]) - origin) * scale
    near = np.flatnonzero((self.distance[1:] >= self.progress + PROJECTION_WINDOW[0]) & (self.distance[:-1] <= self.progress + PROJECTION_WINDOW[1]))
    if not len(near):
      near = np.arange(len(path) - 1)
    a, ab = path[near], path[near + 1] - path[near]
    along = np.clip(((point - a) * ab).sum(axis=1) / np.maximum((ab * ab).sum(axis=1), 1e-12), 0, 1)
    best = int(((a + along[:, None] * ab - point) ** 2).sum(axis=1).argmin())
    segment = near[best]
    self.progress = max(self.progress, self.distance[segment] + along[best] * (self.distance[segment + 1] - self.distance[segment]))
    return self.progress

  def pose(self, progress: float) -> tuple[float, float, float]:
    """(longitude, latitude, bearing) on the route at a progress, headed along the +-50m chord."""
    ends = np.clip([progress - HEADING_HALF_WINDOW, progress, progress + HEADING_HALF_WINDOW], 0, self.distance[-1])
    (lon0, lon, lon1), (lat0, lat, lat1) = (np.interp(ends, self.distance, self.route[:, axis]) for axis in (0, 1))
    bearing = np.degrees(np.arctan2((lon1 - lon0) * np.cos(np.radians(lat0)), lat1 - lat0)) % 360
    return float(lon), float(lat), float(bearing)

  def snap(self, longitude: float, latitude: float) -> tuple[float, float, float]:
    return self.pose(self.project(longitude, latitude))

  def update_pose(self, longitude: float, latitude: float, advance: float = 0., max_distance: float = 50.,
                  fix: float | None = None) -> tuple[float, float, float] | None:
    """Commit progress only when the resulting map pose passes the distance gate. fix: when the position itself was measured."""
    previous = self.progress
    driven = self.travelled - advance  # until this position was measured
    try:
      if np.isfinite(previous) and driven > GAP:
        spot = self._after_gap(longitude, latitude, driven, max_distance, fix)
        if spot is None:
          return None
        self.progress = spot
      else:
        self.project(longitude, latitude)
      pose = self.pose(self.progress + advance)
      lon, lat, _ = pose
      distance = np.hypot((lon - longitude) * 111320 * np.cos(np.radians(lat)), (lat - latitude) * 110540)
      if not np.isfinite(distance) or distance > max_distance:
        self.progress = previous
        return None
      if np.isfinite(previous) and driven <= GAP:
        # A position that moves with the car leaves nothing behind, whatever the wheels are off by; one that stands still does.
        self.travelled = max(self.travelled - (1 + GAP_MARGIN) * (self.progress - previous), 0.0)
      else:
        self.travelled = advance
      self.doubt = None
      return pose
    except Exception:
      self.progress = previous
      raise
