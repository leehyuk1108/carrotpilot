"""The small map of cluster_ar_draw: what the comma tells the display host of the roads around the car, and its reading there.

The comma has the road map of the driving model's navigation (navigation/local_roads.py). It only hands on the tiles around the
car as they are in the file, a few KB each; unpacking them is the display host's work. They go the way of the camera's
pictures (hud_road.py), so a lost one is sent again in its turn.
"""
from collections import deque
from dataclasses import replace
import math
import struct
import threading
import time
import zlib

TILE, HERE, WAY = b'Tile', b'Here', b'Way '  # a camera picture begins with four zeros (one capnp segment)
TILE_HEAD, HERE_BODY = struct.Struct('<2I'), struct.Struct('<5d')
ZOOM = 15  # the only one in the file, 970 m wide in Korea
METRES = 6371000. * math.pi / 180.  # a degree of latitude, as carrot_serv.estimate_position has it
MAX_TILE = 4 << 20
AGAIN_S = 2.  # the way, and one of the tiles
BEHIND_M, AHEAD_M = 60., 1500.
SERVICES = ('carrotMan', 'gpsLocation', 'gpsLocationExternal', 'navRoute', 'carState', 'cameraOdometry')
LOST = 600.  # s without a position (a tunnel) that the car is taken to go on along its route
GAP = 1.  # s without its speed or its turning after which nobody knows where it went
BESIDE_M = 25.  # further from its route it is not on it
ASTRAY, ASTRAY_S = math.radians(55.), 5.  # it heads so much elsewhere than its route, and for so long: it goes somewhere else
FORGIVEN_S = 20.  # so slowly a small difference adds up to nothing


def taken(position):
  """Where it was when it was seen. Carrot moves the position on by its last bearing, in a turn to the side of the road, while the
  panel knows how the car went since."""
  back = min(3., max(0., position.time - position.fix_time)) * position.speed
  bearing = math.radians(position.bearing)
  return replace(position, time=position.fix_time, latitude=position.latitude - back * math.cos(bearing) / METRES,
                 longitude=position.longitude - back * math.sin(bearing) / (METRES * math.cos(math.radians(position.latitude))))


def tile_place(latitude, longitude):
  """Where it is on the map, in tiles from its north-west corner."""
  return ((longitude + 180) / 360 * (1 << ZOOM),
          (1 - math.asinh(math.tan(math.radians(latitude))) / math.pi) / 2 * (1 << ZOOM))


class MapSource:
  """On the comma, in a thread of its own: a long route takes a while to read, and the car's data must not wait for it."""
  def __init__(self, start=True):
    self.ready = deque(maxlen=64)
    self.archive, self.archive_file, self.open_at = None, None, 0.
    self.sent, self.told, self.again_at, self.turn = set(), None, 0., 0
    self.route_id, self.tracker, self.way_at = 0, None, 0.
    self.seen, self.fixed = None, 0.  # the last position, and when it was taken
    self.base, self.since = None, 0.  # the last place known, by it or along the route since, and how far it had gone there
    self.path, self.heard_at = deque(), 0.  # when, how far it had gone, how much it had turned to the right, its speed and turning
    self.heading, self.turned = None, 0.  # where it headed (radians) when it had turned so much. None: nobody knows
    self.along_at = 0.  # when that was along its route
    self.on, self.progress = None, None  # the route on which the base is, and where. None: beside it
    self.stopped = threading.Event()
    self.thread = threading.Thread(target=self._run, name='hud-map', daemon=True)
    if start:
      self.thread.start()

  def take(self):
    """The next message or None."""
    try:
      return self.ready.popleft()
    except IndexError:
      return None

  def _run(self):
    from openpilot.cereal import messaging
    sm = messaging.SubMaster(list(SERVICES))
    said = None
    try:
      while not self.stopped.wait(.1):
        sm.update(0)
        try:
          self.step(sm, time.monotonic())
        except Exception as exc:  # the map is an extra: the pictures go on without it
          if str(exc) != said:
            said = str(exc)
            print(f'Road map for the panel: {exc!r}', flush=True)
    finally:
      self._shut()

  def step(self, sm, now):
    from openpilot.selfdrive.navigation.helpers import navigation_position
    position = navigation_position(sm)
    self._move(sm, now)
    if position is not None:
      position = taken(position)
      if position.time != self.fixed:  # the last one goes on being told for 2 s when no more come
        self.fixed, self.base, self.on, self.along_at = position.time, None, None, now
        if (then := self._then(position.time)) is not None:
          self.base = position = replace(position, speed=then[2])  # Carrot tells the speed of now with it
          self.since = then[0]
          if position.speed > 2.5:  # else its bearing means nothing, and it heads where its turning says
            self.heading, self.turned = math.radians(position.bearing), then[1]
        elif self.seen is not None and 0. < position.time - self.seen.time < 3.:
          north = (position.latitude - self.seen.latitude) * METRES
          east = (position.longitude - self.seen.longitude) * METRES * math.cos(math.radians(position.latitude))
          position = replace(position, speed=min(position.speed, math.hypot(north, east) / (position.time - self.seen.time)))
        self.seen = position
    self._route(sm, now)
    if position is None:
      position = self._lost(now)
    if position is not None:
      if position.time != self.told:
        self.told = position.time
        self.ready.append(HERE + HERE_BODY.pack(position.time, position.latitude, position.longitude, position.bearing, position.speed))
      self._tiles(position, now)
    self._way(position, now)

  def _move(self, sm, now):
    car, turn, heard = sm['carState'], sm['cameraOdometry'].rot, min(sm.recv_time['carState'], sm.recv_time['cameraOdometry'])
    if now - self.heard_at >= GAP:
      self.path.clear()
      self.base = self.heading = None
    if (heard > self.heard_at and sm.valid['carState'] and sm.valid['cameraOdometry'] and len(turn) == 3
        and math.isfinite(car.vEgo) and math.isfinite(turn[2])):
      rates = max(0., car.vEgo), turn[2]
      at, went, turned, *before = self.path[-1] if self.path else (now, 0., 0., *rates)
      speed, turning = (sum(pair) / 2. for pair in zip(before, rates, strict=True))
      if speed > .3:  # it does not turn where it stands
        turned += turning * (now - at)
      self.path.append((now, went + speed * (now - at), turned, *rates))
      self.heard_at = heard
      while now - self.path[0][0] > 5.:
        self.path.popleft()

  def _then(self, t):
    """How far it had gone, how much it had turned and its speed at t, as a position comes up to 2 s after it was taken. None:
    nobody knows."""
    if not self.path or t < self.path[0][0] - GAP:
      return None
    before = self.path[0]
    if t < before[0]:
      return before[1] - before[3] * (before[0] - t), before[2] - before[4] * (before[0] - t), before[3]
    for one in self.path:
      if one[0] > t:
        k = (t - before[0]) / (one[0] - before[0])
        return tuple(a + (b - a) * k for a, b in zip(before[1:4], one[1:4], strict=True))
      before = one
    return before[1:4]

  def _lost(self, now):
    """Where it is by the way it went along its route since the last place known, or None. The route goes with the navigation app."""
    if now - self.fixed >= LOST:
      self.base = None
    if self.base is None or self.heading is None or self.tracker is None or self.path[-1][0] != now:
      return None
    went, heading = self.path[-1][1] - self.since, self.heading + self.path[-1][2] - self.turned
    if self.base.time == self.fixed and went < 2.:  # it stands where it was seen
      return None
    if self.on is not self.tracker:
      self.on, self.progress = self.tracker, None
      for progress in (self.tracker.progress, -math.inf):  # near where it was on it, else anywhere
        self.tracker.progress = progress
        if self.tracker.update_pose(self.base.longitude, self.base.latitude, max_distance=BESIDE_M) is not None:
          self.progress = self.tracker.progress
          break
    if self.progress is None or self.progress + went >= self.tracker.distance[-1]:
      return None
    self.progress += went
    self.since += went
    longitude, latitude, bearing = self.tracker.pose(self.progress)
    speed = went / max(.05, now - self.base.time)
    self.base = replace(self.base, latitude=latitude, longitude=longitude, bearing=bearing, speed=speed, time=now)
    astray = math.remainder(heading - math.radians(bearing), 2. * math.pi)
    if abs(astray) < ASTRAY:
      self.heading -= astray * (1. - math.exp(-.1 / FORGIVEN_S))
      self.along_at = now
      return self.base
    if now - self.along_at >= ASTRAY_S:
      self.base = None
    return None

  def _tiles(self, position, now):
    px, py = tile_place(position.latitude, position.longitude)
    around = sorted(((x, y) for x in range(int(px) - 1, int(px) + 2) for y in range(int(py) - 1, int(py) + 2)),
                    key=lambda tile: math.hypot(tile[0] + .5 - px, tile[1] + .5 - py))
    self.sent.intersection_update(around)
    tile = next((tile for tile in around if tile not in self.sent), None)
    if tile is None:
      if now < self.again_at:
        return
      self.turn += 1
      tile = around[self.turn % len(around)]
    if not self._open(position, now):
      return
    try:
      found = self.archive.locate(ZOOM, *tile)
      data = self.archive.read(*found) if found else b''
    except (OSError, ValueError, EOFError, zlib.error):  # the file is being replaced, or damaged
      self._shut()
      self.open_at = now + 30.
      return
    self.sent.add(tile)
    self.again_at = now + AGAIN_S
    self.ready.append(TILE + TILE_HEAD.pack(*tile) + data)

  def _open(self, position, now):
    from openpilot.selfdrive.navigation.local_roads import KOREA_ROADS, local_roads
    if now >= self.open_at:
      self.open_at = now + 30.
      try:
        st = KOREA_ROADS.stat()
        file = st.st_ino, st.st_size, st.st_mtime_ns
      except OSError:
        file = None
      if file != self.archive_file or self.archive is None:
        self._shut()
        self.archive, self.archive_file = local_roads(position.latitude, position.longitude), file
    return self.archive is not None

  def _shut(self):
    if self.archive is not None:
      self.archive.close()
    self.archive = None

  def _route(self, sm, now):
    from openpilot.selfdrive.navigation.provenance import ROUTE_MAX_AGE, fresh, route_point_limit
    from openpilot.selfdrive.navigation.route import RouteTracker, route_coordinates
    import numpy as np
    route = sm['navRoute']
    route_id = (route.carrotRouteId if sm.valid['navRoute'] and fresh(sm.recv_time['navRoute'], now, ROUTE_MAX_AGE)
                and 2 <= len(route.coordinates) <= route_point_limit(route.navigationSource) else 0)
    if route_id != self.route_id:
      points = route_coordinates(route) if route_id else None
      self.tracker = RouteTracker(points) if points is not None and np.isfinite(points).all() else None
      self.route_id, self.way_at = route_id, 0.

  def _way(self, position, now):
    import numpy as np
    if now < self.way_at:
      return
    self.way_at = now + AGAIN_S
    part = b''
    if self.tracker is not None and position is not None:
      if self.tracker.update_pose(position.longitude, position.latitude) is None:
        self.tracker.progress = -math.inf  # away from the route: when it is back, it may be at any place of it
      else:
        ends = self.tracker.progress - BEHIND_M, self.tracker.progress + AHEAD_M
        first, last = np.searchsorted(self.tracker.distance, ends)
        part = self.tracker.route[max(0, first - 1):last + 1].astype('<f8').tobytes()
    self.ready.append(WAY + part)

  def close(self):
    self.stopped.set()
    if self.thread.is_alive():
      self.thread.join(timeout=.3)  # it may be at a long route, and ends by itself then


def is_map(raw):
  return raw[:4] in (TILE, HERE, WAY)


def read(raw, road_map, now):
  """On the display host: a message of MapSource into a cluster_map.RoadMap. ValueError: it makes no sense."""
  import numpy as np
  kind, body = raw[:4], raw[4:]
  try:
    if kind == HERE:
      stamp, latitude, longitude, bearing, speed = HERE_BODY.unpack(body)
      if not all(map(math.isfinite, (stamp, latitude, longitude, bearing, speed))) or abs(latitude) > 85 or abs(longitude) > 180:
        raise ValueError('Position')
      road_map.here(stamp, tile_place(latitude, longitude), latitude, bearing, speed, now)
    elif kind == WAY:
      points = np.frombuffer(body, '<f8').reshape(-1, 2)
      if not np.isfinite(points).all() or (np.abs(points) > (180, 85)).any():
        raise ValueError('Route')
      road_map.way(np.array([tile_place(latitude, longitude) for longitude, latitude in points]).reshape(-1, 2), now)
    elif kind == TILE:
      from openpilot.selfdrive.navigation.vector_tile import decode_roads
      place, data = TILE_HEAD.unpack_from(body), body[TILE_HEAD.size:]
      if not road_map.has(place, data):
        if data:
          unpack = zlib.decompressobj(wbits=31)
          data, packed = unpack.decompress(data, MAX_TILE), data
          if not unpack.eof:
            raise ValueError('Tile')
        else:
          packed = data
        road_map.tile(place, packed, decode_roads(data) if data else [])
  except (struct.error, zlib.error, IndexError, UnicodeDecodeError) as exc:
    raise ValueError(f'Map message: {exc!r}') from exc
