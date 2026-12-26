"""Bind model navigation to one selected route and original guidance observation."""
from dataclasses import dataclass
import threading
import time

from openpilot.selfdrive.navigation.helpers import finite_number

ROUTE_MAX_AGE = 3.
TBT_MAX_AGE = 2.
SOURCES = frozenset(('network-v1', 'network-v2', 'navdy'))
NAVDY_ROUTE_MAX_POINTS = 8192
ROUTE_WAIT_NS = 60 * 10**9  # a route the phone sends ahead of its guidance is kept this long


def route_point_limit(source):
  return NAVDY_ROUTE_MAX_POINTS if source == 'navdy' else 4096


def fresh(stamp, now, limit):
  return finite_number(stamp) and stamp > 0 and 0 <= now - stamp < limit


def context_ready(sm, now):
  route, instruction = sm['navRoute'], sm['navInstructionCarrot']
  return bool(sm.valid['navRoute'] and sm.valid['navInstructionCarrot']
              and route.carrotRouteId > 0 and 2 <= len(route.coordinates) <= route_point_limit(route.navigationSource)
              and route.navigationSource in SOURCES
              and instruction.carrotRouteId == route.carrotRouteId
              and instruction.navigationSource == route.navigationSource
              and fresh(sm.recv_time['navRoute'], now, ROUTE_MAX_AGE)
              and fresh(sm.recv_time['navInstructionCarrot'], now, TBT_MAX_AGE)
              and fresh(instruction.instructionMonoTime / 1e9, now, TBT_MAX_AGE)
              and fresh(instruction.distanceMonoTime / 1e9, now, TBT_MAX_AGE)
              and instruction.instructionMonoTime <= instruction.distanceMonoTime)


@dataclass(frozen=True)
class SelectedRoute:
  source: str = ''
  generation: int = 0
  observed: int = 0
  points: tuple = ()
  session: str = ''
  dense: tuple = ()  # every point, when the route has more than the model takes: the curves are measured on these


class RoutePublication:
  """One route for everything: navRoute (the model) and the curve slowdown (carrot_man) both take `selected`.

  Only the main publisher chooses and emits; network threads offer immutable data. A route stays as long as its source
  is chosen, i.e. the phone that sent it is there, and goes with it. One that came since the last choice, or whose phone
  has not been heard yet, waits up to ROUTE_WAIT_NS for that phone's guidance.
  """
  def __init__(self):
    self.lock = threading.Lock()
    self.candidates = {}
    self.offers = {}  # source: (number, monotonic_ns) of its last offer
    self.count = self.chosen = 0
    self.selected = SelectedRoute()
    self.next_publish = 0.

  def offer(self, source, points, *, session='', observed=0, dense=()):
    if source not in SOURCES:
      return
    values = []
    if len(points) <= route_point_limit(source):
      for point in points:
        lat, lon = ((point['latitude'], point['longitude']) if isinstance(point, dict)
                    else (point.latitude, point.longitude))
        if (not finite_number(lat) or not finite_number(lon)
            or abs(lat) > 85.05112878 or abs(lon) > 180):
          values = []
          break
        values.append((float(lat), float(lon)))
    points = tuple(values) if len(values) >= 2 else ()
    dense = tuple(dense) if points else ()
    with self.lock:
      now = time.monotonic_ns()
      self.count += 1
      self.offers[source] = (self.count, now)
      old = self.candidates.get(source)
      if old and old.points == points and old.session == session and old.dense == dense:
        return
      self.candidates[source] = SelectedRoute(source, now if points else 0,
                                              observed if 0 < observed <= now else now, points, session, dense)

  def holds(self, sources):
    """Whether a route of one of these sources is in use or waiting."""
    with self.lock:
      return any(name in sources and route.points for name, route in self.candidates.items())

  def choose(self, source):
    with self.lock:
      now = time.monotonic_ns()
      for name in [name for name in self.candidates if name != source]:
        number, offered = self.offers[name]
        # An external disconnect must not resurrect an old route on reconnection.
        used = name == self.selected.source and number <= self.chosen
        if used or now - offered >= ROUTE_WAIT_NS:
          del self.candidates[name]
      self.chosen = self.count
      self.selected = self.candidates.get(source, SelectedRoute(source=source))
      return self.selected

  def publish(self, source, pm):
    from openpilot.cereal import messaging
    previous = self.selected
    selected = self.choose(source)
    now = time.monotonic()
    if selected != previous or now >= self.next_publish:
      msg = messaging.new_message('navRoute', valid=True)
      msg.navRoute.carrotRouteId = selected.generation
      msg.navRoute.navigationSource = selected.source
      msg.navRoute.coordinates = [{'latitude': lat, 'longitude': lon} for lat, lon in selected.points]
      pm.send('navRoute', msg)
      self.next_publish = now + 2.
    return selected
