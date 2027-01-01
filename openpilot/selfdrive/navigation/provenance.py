"""Bind model navigation to one selected route and original guidance observation."""
from dataclasses import astuple, dataclass
from itertools import chain
import json
import threading
import time

from openpilot.selfdrive.navigation.helpers import finite_number, navigation_input

ROUTE_MAX_AGE = 3.
TBT_MAX_AGE = 2.
SAME_TURN = 15.  # m between what the phone says about one turn at two times
EXTERNAL_SOURCES = frozenset(('network-v1', 'network-v2', 'navdy'))
VEHICLE_NAVI_SOURCE = 'vehicle-navi'
SOURCES = EXTERNAL_SOURCES | frozenset((VEHICLE_NAVI_SOURCE,))
NAVDY_ROUTE_MAX_POINTS = 8192
ROUTE_WAIT_NS = 60 * 10**9  # a route the phone sends ahead of its guidance is kept this long
PHONE_GONE_NS = 4 * 10**9   # a network-v1 phone has no connection: silent this long it is gone (carrot_serv's active_count)


def route_point_limit(source):
  return NAVDY_ROUTE_MAX_POINTS if source == 'navdy' else 4096


def route_valid(route):
  route_id = getattr(route, 'carrotRouteId', 0)
  if isinstance(route_id, bool) or not isinstance(route_id, int) or route_id <= 0:
    return False
  source = getattr(route, 'navigationSource', '')
  coords = getattr(route, 'coordinates', ())
  if source == VEHICLE_NAVI_SOURCE:
    return len(coords) == 0
  return source in EXTERNAL_SOURCES and 2 <= len(coords) <= route_point_limit(source)


def fresh(stamp, now, limit):
  return finite_number(stamp) and stamp > 0 and 0 <= now - stamp < limit


def same_points(one, other):
  """The same points, but for the rounding on another port of the phone (7709 has 32 bits for each, a third of a metre)."""
  return len(one) == len(other) and all(abs(a - c) <= 1e-5 and abs(b - d) <= 1e-5 for (a, b), (c, d) in zip(one, other, strict=True))


def context_ready(sm, now):
  route, instruction = sm['navRoute'], sm['navInstructionCarrot']
  return bool(sm.valid['navRoute'] and sm.valid['navInstructionCarrot']
              and route_valid(route)
              and instruction.carrotRouteId == route.carrotRouteId
              and instruction.navigationSource == route.navigationSource
              and fresh(sm.recv_time['navRoute'], now, ROUTE_MAX_AGE)
              and fresh(sm.recv_time['navInstructionCarrot'], now, TBT_MAX_AGE)
              and fresh(instruction.instructionMonoTime / 1e9, now, TBT_MAX_AGE)
              and fresh(instruction.distanceMonoTime / 1e9, now, TBT_MAX_AGE)
              and instruction.instructionMonoTime <= instruction.distanceMonoTime)


@dataclass(frozen=True)
class Maneuver:
  type: str
  modifier: str
  distance: float


@dataclass(frozen=True)
class PassedInstruction:
  """What the phone still says where there is no turn ahead for the other models: a turn that the car has come up to, or the
  destination. Springbok NOO v8 alone uses it (modeld/jetlink/noo_v8.py); it keeps to such a turn, and has the map without one.

  It is in navigationSource of an instruction without a route id, which is nothing to every other reader. So the publisher, who
  sees what the phone says next, decides for modeld and mapsd alike."""
  source: str
  route: int
  observed: int  # ns
  type: str
  modifier: str
  distance: float  # m, when observed

  def text(self):
    return json.dumps(astuple(self))

  @property
  def allManeuvers(self):
    return (Maneuver(self.type, self.modifier, self.distance),)

  @property
  def distanceMonoTime(self):
    return self.observed


def passed_instruction(sm, now):
  """The PassedInstruction of the route in use, or None."""
  route, instruction = sm['navRoute'], sm['navInstructionCarrot']
  if instruction.carrotRouteId or not instruction.navigationSource.startswith('['):
    return None
  try:
    passed = PassedInstruction(*json.loads(instruction.navigationSource))
    observed = passed.observed / 1e9
    navigation_input(passed.allManeuvers, 0.)
  except (TypeError, ValueError):  # of another version
    return None
  return passed if (sm.valid['navRoute'] and route_valid(route) and passed.route == route.carrotRouteId
                    and passed.source == route.navigationSource
                    and fresh(sm.recv_time['navRoute'], now, ROUTE_MAX_AGE)
                    and fresh(sm.recv_time['navInstructionCarrot'], now, TBT_MAX_AGE)
                    and fresh(observed, now, TBT_MAX_AGE)) else None


@dataclass(frozen=True)
class SelectedRoute:
  source: str = ''
  generation: int = 0
  observed: int = 0
  points: tuple = ()
  session: str = ''
  dense: tuple = ()  # every point, when the route has more than the model takes: the curves are measured on these


@dataclass
class Phone:
  """A network-v1 phone. It has no connection, only the times (monotonic_ns) of its last guidance and of its last route."""
  guided: int = 0
  offered: int = 0
  route: SelectedRoute = SelectedRoute()
  used: bool = False  # it guided on this route, or was guiding when it sent it

  def there(self, now):
    return self.guided > 0 and now - self.guided < PHONE_GONE_NS

  def expired(self, now):
    """Whether its route is over. Once used, that goes with the phone; until then the route waits. The same route sent again
    keeps it, but does not make it a new one."""
    return now - max(self.guided, self.offered) >= (PHONE_GONE_NS if self.used else ROUTE_WAIT_NS)


class RoutePublication:
  """One route for everything: navRoute (the model) and the curve slowdown (carrot_man) both take `selected`.

  Only the main publisher chooses and emits; network threads offer immutable data. A network-v2 or navdy route is there
  while its source is chosen and offers it. A network-v1 route belongs to the phone that sent it (its session): it is used
  while that phone is heard() guiding, goes with it, and waits up to ROUTE_WAIT_NS for its first guidance. A phone guiding
  on its route leads until it is gone or cancels the route; the others neither guide nor touch it meanwhile.
  """
  def __init__(self):
    self.lock = threading.Lock()
    self.candidates = {}  # network-v2 and navdy
    self.phones = {}      # network-v1: session: Phone
    self.lead = ''        # the session of the phone that guides
    self.selected = SelectedRoute()
    self.next_publish = 0.

  def offer(self, source, points, *, session='', observed=0, dense=()):
    if source not in EXTERNAL_SOURCES:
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
        self._expire(now)
        phone = self.phones.setdefault(session, Phone())
        phone.offered, old = now, phone.route
      else:
        phone, old = None, self.candidates.get(source)
      if old and old.session == session and same_points(old.dense or old.points, dense or points):
        return
      route = SelectedRoute(source, now if points else 0, observed if 0 < observed <= now else now, points, session, dense)
      if phone is not None:
        phone.route, phone.used = route, phone.there(now)
      else:
        self.candidates[source] = route

  def holds(self, sources):
    """Whether a route of one of these sources is in use or waiting."""
    with self.lock:
      return any(route.source in sources and route.points
                 for route in chain(self.candidates.values(), (phone.route for phone in self.phones.values())))

  def heard(self, session=''):
    """Guidance from a network-v1 phone. False: another one leads on its route, so this one is not to be followed."""
    with self.lock:
      now = time.monotonic_ns()
      self._expire(now)                            # after a silence it does not bring its old route back
      phone = self.phones.setdefault(session, Phone())
      phone.guided, phone.used = now, True
      if self._other_leads(session, now):
        return False
      self.lead = session
      return True

  def other_leads(self, session=''):
    """Whether a network-v1 phone other than this one guides on its route."""
    with self.lock:
      return self._other_leads(session, time.monotonic_ns())

  def _other_leads(self, session, now):
    lead = self.phones.get(self.lead)
    return self.lead != session and lead is not None and bool(lead.route.points) and lead.there(now)

  def _expire(self, now):
    for session, phone in list(self.phones.items()):
      if phone.route.points and phone.expired(now):
        phone.route = SelectedRoute()
      if not phone.route.points and not phone.there(now):
        del self.phones[session]

  def choose(self, source):
    """source: '' once no phone is there."""
    with self.lock:
      now = time.monotonic_ns()
      self._expire(now)
      for name in [name for name in self.candidates if name != source]:
        del self.candidates[name]   # a disconnected phone sends its route again
      if source == 'network-v1':
        lead = self.phones.get(self.lead)
        route = lead.route if lead is not None and lead.route.points and lead.there(now) else None
      else:
        route = self.candidates.get(source)
      self.selected = route or SelectedRoute(source=source)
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
