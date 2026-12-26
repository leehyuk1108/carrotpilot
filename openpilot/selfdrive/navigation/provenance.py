"""Bind model navigation to one selected route and original guidance observation."""
from dataclasses import dataclass
from itertools import chain
import threading
import time

from openpilot.selfdrive.navigation.helpers import finite_number

ROUTE_MAX_AGE = 3.
TBT_MAX_AGE = 2.
SOURCES = frozenset(('network-v1', 'network-v2', 'navdy'))
NAVDY_ROUTE_MAX_POINTS = 8192
ROUTE_WAIT_NS = 60 * 10**9  # a route the phone sends ahead of its guidance is kept this long
PHONE_GONE_NS = 4 * 10**9   # a network-v1 phone has no connection: silent this long it is gone (carrot_serv's active_count)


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

  Only the main publisher chooses and emits; network threads offer immutable data. A network-v2 or navdy route is there
  while its source is chosen and offers it. A network-v1 route has no connection to tell by: it is used while the phone
  that sent it (its session) is heard() guiding, goes with it, and waits up to ROUTE_WAIT_NS for its first guidance.
  """
  def __init__(self):
    self.lock = threading.Lock()
    self.candidates = {}
    self.offered = 0      # monotonic_ns of the last network-v1 offer
    self.phones = {}      # network-v1 session: monotonic_ns of its last guidance
    self.selected = SelectedRoute()
    self.next_publish = 0.

  def offer(self, source, points, *, session='', observed=0, dense=()):
    if source not in SOURCES:
      return
    points = [(point['latitude'], point['longitude']) if isinstance(point, dict) else (point.latitude, point.longitude)
              for point in points] if len(points) <= route_point_limit(source) else []
    dense = tuple(dense)
    # One bad point spoils the route: the curves are measured on all of them, also those the model does not get.
    if len(points) < 2 or not all(finite_number(lat) and finite_number(lon) and abs(lat) <= 85.05112878 and abs(lon) <= 180
                                  for lat, lon in chain(points, dense)):
      points = dense = ()
    points = tuple((float(lat), float(lon)) for lat, lon in points)
    with self.lock:
      now = time.monotonic_ns()
      if source == 'network-v1':
        self.offered = now
      old = self.candidates.get(source)
      if old and old.points == points and old.session == session and old.dense == dense:
        return
      self.candidates[source] = SelectedRoute(source, now if points else 0,
                                              observed if 0 < observed <= now else now, points, session, dense)

  def holds(self, sources):
    """Whether a route of one of these sources is in use or waiting."""
    with self.lock:
      return any(name in sources and route.points for name, route in self.candidates.items())

  def heard(self, session=''):
    """Guidance from a network-v1 phone. After a silence it does not bring its old route back."""
    with self.lock:
      now = time.monotonic_ns()
      self._expire(now)
      self.phones = {name: at for name, at in self.phones.items() if now - at < PHONE_GONE_NS}
      self.phones[session] = now

  def _expire(self, now, gone=False):
    """Drops the network-v1 route whose phone left after guiding on it, or never guided on it."""
    route = self.candidates.get('network-v1')
    if route is None:
      return
    guided = self.phones.get(route.session, 0)
    if guided >= self.offered:
      over = gone or now - guided >= PHONE_GONE_NS
    else:
      over = now - self.offered >= ROUTE_WAIT_NS
    if over:
      del self.candidates['network-v1']

  def choose(self, source):
    """source: '' once no phone is there."""
    with self.lock:
      now = time.monotonic_ns()
      self._expire(now, gone=not source)
      for name in [name for name in self.candidates if name not in (source, 'network-v1')]:
        del self.candidates[name]   # a disconnected phone sends its route again
      route = self.candidates.get(source)
      if route is None or source == 'network-v1' and now - self.phones.get(route.session, 0) >= PHONE_GONE_NS:
        route = SelectedRoute(source=source)
      self.selected = route
      return route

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
