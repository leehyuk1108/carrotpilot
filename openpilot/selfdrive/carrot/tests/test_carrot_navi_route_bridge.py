"""One phone route feeds two things: the curve slowdown (carrot_man's points) and the model (navRoute with guidance).

These tests run the real 20 Hz cycle of carrot_man and carrot_serv on a virtual clock and hold, every cycle, that the
curves are measured on the very route that was published to the model (Codex review of the Mapbox removal, 2026-12-26).
"""
import math
import threading
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.carrot import carrot_man, carrot_serv
from openpilot.selfdrive.carrot.carrot_man import CarrotMan
from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv
from openpilot.selfdrive.navigation.provenance import ROUTE_WAIT_NS, context_ready

LAT, LON = 37.5, 127.0
NORTH, EAST = 1 / 111_195, 1 / 88_200    # degrees in a metre here
CURVE = [(LON, LAT), (LON, LAT + 50 * NORTH), (LON + 200 * EAST, LAT + 50 * NORTH)]     # a right angle 50 m ahead
STRAIGHT = [(LON, LAT), (LON, LAT + 400 * NORTH)]


class Line:
  """shapely's LineString, as far as carrot_man uses it."""
  def __init__(self, points):
    self.points = np.array(points, float)
    self.at = np.concatenate([[0.], np.cumsum(np.hypot(*np.diff(self.points, axis=0).T))])
    self.length = self.at[-1]

  def interpolate(self, distance):
    return NS(x=np.interp(distance, self.at, self.points[:, 0]), y=np.interp(distance, self.at, self.points[:, 1]))


def guidance(distance=120):
  return {'goalPosX': LON, 'goalPosY': LAT + 1, 'nGoPosDist': 4300, 'nGoPosTime': 400,
          'nRoadLimitSpeed': 60, 'nSdiType': -1, 'nTBTTurnType': 12, 'nTBTDist': distance, 'szTBTMainText': 'Turn left'}


def v2(points, *, sequence=1, stamp=0, off_route=False, session='s1', connected=True):
  meta = {'present': True, 'sequence': sequence, 'receivedMonoTimeNanos': stamp}
  return {'schemaVersion': 1, 'connected': connected, 'sessionId': session,
          'navigationStatus': {'meta': {'present': True, 'sequence': 1}, 'offRoute': off_route, 'guidanceActive': True},
          'guidanceCurrent': {'meta': meta, 'turnType': 12, 'distanceM': 120},
          'route': {'meta': {**meta, 'present': bool(points)},
                    'polyline': [{'latitude': lat, 'longitude': lon} for lon, lat in points]}}


def same(route, other):
  return len(route) == len(other) and np.allclose(np.array(route), np.array(other), rtol=0, atol=1e-5)  # navRoute is 32-bit


def published(event):
  return [(point.longitude, point.latitude) for point in event.navRoute.coordinates]


class Car:
  def __init__(self, monkeypatch, **settings):
    self.clock = 100.
    monkeypatch.setattr('time.monotonic', lambda: self.clock)
    monkeypatch.setattr('time.monotonic_ns', lambda: int(self.clock * 1e9))
    monkeypatch.setattr(carrot_man, 'LineString', Line, raising=False)
    monkeypatch.setattr(carrot_man, 'SHAPELY_AVAILABLE', True)
    serv, self.sm, _, _ = make_serv(monkeypatch, TurnSpeedControlMode=3, **settings)
    for name in ('_update_carrot_navi', '_publish_model_route', '_update_navigation_source'):
      monkeypatch.setattr(serv, name, getattr(carrot_serv.CarrotServ, name).__get__(serv))
    serv.vpPosPointLon, serv.vpPosPointLat = LON, LAT
    self.serv, self.onroad = serv, True
    self.sm.alive = {**self.sm.alive, 'carrotNavi': False}
    self.sm.valid, self.sm.updated = {'carrotNavi': True}, {'carrotNavi': False}
    self.events, self.times = {}, {}
    man = self.man = CarrotMan.__new__(CarrotMan)
    man.carrot_serv, man.sm, man.params = serv, self.sm, NS(get_bool=lambda _key: self.onroad)
    man.navi_route, man.navi_points, man.navi_points_start_index = None, [], 0
    self.before = []

  def send(self, topic, event):
    self.events[topic], self.times[topic] = event, self.clock

  def step(self, message=None):
    """One cycle of broadcast_version_info(); message: a new carrotNavi (7714) for it."""
    self.clock += .05
    if message is not None:
      self.sm['carrotNavi'], self.sm.alive['carrotNavi'] = message, True
    self.sm.updated['carrotNavi'] = message is not None
    path, distances, speed = self.man.route_curves()
    self.serv.update_navi('', self.sm, NS(send=self.send), 250., path, distances, speed, 'gpsLocationExternal')
    assert same(carrot_man.limit_route_points(self.man.navi_points), self.before), 'the curves and the model are on different routes'
    self.before = published(self.events['navRoute'])
    return self

  def run(self, seconds, *, phone=None, every=.5):
    """phone: called every `every` seconds, before the cycle."""
    cycles = round(seconds * 20)
    for i in range(cycles):
      if phone is not None and i % round(every * 20) == 0:
        phone()
      self.step()
    return self

  def guide(self):
    self.serv.update(guidance())

  @property
  def slows(self):
    result = self.events['carrotMan'].carrotMan
    return result.desiredSource == 'route' and bool(result.naviPaths)

  @property
  def model(self):
    """The model may take this route now."""
    context = {name: getattr(self.events[name], name) for name in ('navRoute', 'navInstructionCarrot')}
    sm = NS(valid={name: self.events[name].valid for name in context}, recv_time=self.times, __getitem__=None)
    return context_ready(type('SM', (dict,), {'valid': sm.valid, 'recv_time': sm.recv_time})(context), self.clock)


@pytest.fixture
def navi(monkeypatch):
  return Car(monkeypatch)


def points(route):
  return [{'x': lon, 'y': lat} for lon, lat in route]


def assert_uses(navi, route):
  assert same(navi.man.navi_points, route) and navi.slows == (route is CURVE) and navi.model


def assert_no_route(navi):
  assert navi.man.navi_points == [] and not navi.slows and not navi.model
  assert not navi.events['navRoute'].navRoute.carrotRouteId


def test_a_phone_that_keeps_guiding_keeps_its_route(navi):
  navi.man.handle_route(points(CURVE))
  navi.guide()
  navi.run(1, phone=navi.guide)
  assert_uses(navi, CURVE)
  route = navi.events['navRoute'].navRoute.carrotRouteId
  navi.run(30, phone=navi.guide)
  assert_uses(navi, CURVE)
  assert navi.events['navRoute'].navRoute.carrotRouteId == route


def test_a_route_ahead_of_the_first_guidance_waits_for_it(navi):
  navi.man.handle_route(points(CURVE))
  for _ in range(100):  # 5 s: nobody guides yet, so nothing slows for it either
    assert_no_route(navi.step())
  assert navi.man.carrot_serv.model_routes.holds(carrot_man.NETWORK_ROUTES)
  navi.run(1, phone=navi.guide)
  assert_uses(navi, CURVE)


def test_a_route_no_guidance_ever_came_for_is_dropped(navi):
  navi.man.handle_route(points(CURVE))
  navi.run(ROUTE_WAIT_NS / 1e9 + .1)
  assert not navi.man.carrot_serv.model_routes.holds(carrot_man.NETWORK_ROUTES)
  navi.run(1, phone=navi.guide)  # guidance alone does not bring it back
  assert_no_route(navi)


def test_waze_data_does_not_keep_the_route_of_a_lost_phone(navi):
  navi.man.handle_route(points(CURVE))
  navi.run(1, phone=navi.guide)
  assert_uses(navi, CURVE)

  def waze():
    navi.serv.active_kisa_count = 100
  navi.run(3, phone=waze)
  assert navi.slows  # the phone is given 4 s
  navi.run(2, phone=waze)
  assert_no_route(navi)
  assert navi.serv.external_navigation_active  # Waze itself is there as before


def test_a_legacy_route_does_not_replace_the_one_of_a_7714_phone(navi):
  stamp = int(navi.clock * 1e9)
  navi.step(v2(CURVE, stamp=stamp)).step()
  assert_uses(navi, CURVE)
  navi.man.handle_route(points(STRAIGHT))
  for _ in range(2, 9):
    navi.step(v2(CURVE, stamp=int(navi.clock * 1e9), sequence=1)).run(1)
    assert same(navi.man.navi_points, CURVE) and navi.slows
  navi.step({**v2(CURVE), 'connected': False}).step()
  assert_no_route(navi)
  navi.run(1, phone=navi.guide)  # the 7713 phone's own route, now that it is the one that guides
  assert_uses(navi, STRAIGHT)


@pytest.mark.parametrize('silent', range(78, 84))
def test_guidance_back_around_the_moment_the_phone_counts_as_lost(navi, silent):
  """Gone for both once external navigation counted as gone, there for both before (Codex review R1)."""
  navi.man.handle_route(points(CURVE))
  navi.guide()
  for _ in range(silent):
    navi.step()
  assert navi.serv.external_navigation_active == (silent < 80)
  navi.guide()
  navi.step().step()
  if silent < 80 or silent == 80 and navi.man.navi_points:   # at the very 4 s either will do, for both alike
    assert_uses(navi, CURVE)
  else:
    assert_no_route(navi)


@pytest.mark.parametrize('silent', range(78, 84))
@pytest.mark.parametrize('later', [1, 2, 5, 600])
@pytest.mark.parametrize('route', [STRAIGHT, CURVE], ids=['another', 'the same'])
def test_a_new_route_around_the_moment_the_phone_counts_as_lost_is_kept(navi, silent, later, route):
  navi.man.handle_route(points(CURVE))
  navi.guide()
  for _ in range(silent):
    navi.step()
  navi.man.handle_route(points(route))
  for _ in range(later):
    navi.step()
  navi.guide()
  navi.step().step()
  if silent <= 80 and later == 600:
    assert_no_route(navi)   # it was in use when the phone left (Codex review 3, 1), not waiting for a first guidance
  else:
    assert_uses(navi, route)


def test_a_route_right_behind_the_guidance_does_not_come_back_either(navi):
  """One request with both: the guidance is heard some microseconds before the route is there (Codex review 3, 1)."""
  navi.guide()
  navi.clock += 5e-5
  navi.man.handle_route(points(CURVE))
  navi.step().step()
  assert same(navi.man.navi_points, CURVE) and navi.slows
  navi.run(4.2)
  assert_no_route(navi)
  navi.run(2, phone=navi.guide)
  assert_no_route(navi)


@pytest.fixture
def phones(navi):
  """post(ip, **what it sends): one 7713 request from that phone."""
  navi.man._last_sent, navi.man._phone_lock = {}, threading.Lock()
  navi.man._store_navi_event = navi.man._write_navi_debug_param = lambda *_args: None

  def post(ip, **obj):
    assert navi.man._dispatch_obj(obj, CarrotMan.sender_of((ip, 40000)))
  return post


def test_the_guidance_of_another_phone_does_not_use_the_route(navi, phones):
  # Codex review R2: a phone sends its route, or guides on it, and leaves; another one guides within 4 s
  phones('10.0.0.2', route=points(CURVE))
  navi.run(2)
  navi.run(5, phone=lambda: phones('10.0.0.3', rgdata=guidance(200)))
  assert_no_route(navi)
  phones('10.0.0.2', route=points(CURVE))
  navi.run(2, phone=lambda: phones('10.0.0.2', rgdata=guidance()))
  assert_uses(navi, CURVE)
  navi.run(5, phone=lambda: phones('10.0.0.3', rgdata=guidance(200)))
  assert_no_route(navi)
  phones('10.0.0.3', route=points(STRAIGHT))
  navi.run(1, phone=lambda: phones('10.0.0.3', rgdata=guidance(200)))
  assert_uses(navi, STRAIGHT)


@pytest.mark.parametrize(('sent', 'uses'), [({}, None), ({3: CURVE}, None), ({3: CURVE, 5: CURVE}, None), ({5: CURVE}, CURVE),
                                            ({3: CURVE, 5: STRAIGHT}, STRAIGHT), ({3: STRAIGHT, 5: STRAIGHT}, None)])
def test_a_route_sent_again_does_not_wait_for_a_guidance_it_had(navi, phones, sent, uses):
  """The last guidance at 0 s, the next one at 10 s: a route used before is gone, one sent since is not (Codex review 4, A1)."""
  phones('10.0.0.2', route=points(CURVE), rgdata=guidance())
  navi.step().step()
  assert_uses(navi, CURVE)
  for second in range(1, 11):
    navi.run(1)
    if second in sent:
      phones('10.0.0.2', route=points(sent[second]))
  phones('10.0.0.2', rgdata=guidance())
  navi.step().step()
  assert_no_route(navi) if uses is None else assert_uses(navi, uses)


@pytest.mark.parametrize('order', [(3, 5), (5, 3)], ids=['7713 first', '7709 first'])
@pytest.mark.parametrize('count', [3, 4096, 4097, 5000])
def test_a_route_sent_again_on_the_other_port_is_the_same_one(navi, phones, order, count):
  """7709 has 32 bits for a coordinate, a third of a metre: that made it a new route (Codex review 5), and with more
  points than the model takes only one port gave the curves all of them (6)."""
  route = CURVE if count == 3 else [(LON + 20 * EAST * np.sin(i / 60), LAT + i * NORTH) for i in range(count)]
  rounded = [{'latitude': float(np.float32(lat)), 'longitude': float(np.float32(lon))} for lon, lat in route]
  assert [(point['longitude'], point['latitude']) for point in rounded] != route
  phones('10.0.0.2', route=points(route), rgdata=guidance())
  navi.step().step()
  used = navi.serv.model_routes.selected
  for second in range(1, 11):
    navi.run(1)
    if second == order[0]:
      phones('10.0.0.2', route=points(route))
    if second == order[1]:
      navi.man.send_routes(rounded, '10.0.0.2')
    if second <= 3:
      assert navi.serv.model_routes.selected is used
  phones('10.0.0.2', rgdata=guidance())
  navi.step().step()
  assert_no_route(navi)


@pytest.mark.parametrize('kind', ['sinf', 'ssinf'])
def test_the_traffic_light_of_the_phone_that_guides(navi, phones, monkeypatch, kind):
  # Codex review 4, B1: the light on the way of another phone was shown beside the guidance of the first one
  lights = []
  monkeypatch.setattr(navi.man, '_put_traffic_light', lambda lamp, remain, *_args: lights.append((lamp, remain)), raising=False)
  monkeypatch.setattr(navi.man, 'handle_traffic_light_detail', navi.man.handle_traffic_light, raising=False)
  green, red = {'greenLightOn': True, 'greenLightRemainTime': 31}, {'redLightOn': True, 'redLightRemainTime': 18}
  phones('10.0.0.2', route=points(CURVE), rgdata=guidance(), **{kind: green})
  phones('10.0.0.3', route=points(STRAIGHT), rgdata=guidance(220), **{kind: red})
  assert lights == [('green', 31)]
  navi.run(5)
  phones('10.0.0.3', rgdata=guidance(220), **{kind: red})
  assert lights == [('green', 31), ('red', 18)]


@pytest.mark.parametrize('route', [[], STRAIGHT], ids=['none', 'another'])
def test_the_route_of_another_phone_leaves_the_one_in_use_alone(navi, phones, route):
  # Codex review 3, 2: there was one place for the route of every phone
  phones('10.0.0.2', route=points(CURVE), rgdata=guidance())
  navi.run(.5)
  phones('10.0.0.3', route=points(route))
  navi.run(3, phone=lambda: phones('10.0.0.2', rgdata=guidance()))
  assert_uses(navi, CURVE)


@pytest.mark.parametrize('ending', ['leaves', 'cancels'])
def test_one_phone_guides_at_a_time(navi, phones, ending):
  """Two phones guiding in turn: the screen, the curves and the model stay with the first one until it is through."""
  phones('10.0.0.2', route=points(CURVE), rgdata=guidance(120))
  phones('10.0.0.3', route=points(STRAIGHT))
  for i in range(140):                     # longer than a route waits for its guidance: the second phone is there all along
    phones(f'10.0.0.{2 + i % 2}', rgdata=guidance(120 + 100 * (i % 2)))
    navi.run(.5)
    assert_uses(navi, CURVE)
    assert navi.serv.nTBTDist == 120
  if ending == 'cancels':
    phones('10.0.0.2', route=[])
  navi.run(1 if ending == 'cancels' else 5, phone=lambda: phones('10.0.0.3', rgdata=guidance(220)))
  assert_uses(navi, STRAIGHT)
  assert navi.serv.nTBTDist == 220


def test_a_7713_phone_that_kept_guiding_takes_over_from_a_7714_one(navi, phones):
  # Codex review 3, 4: its route went with the connection of the other
  phones('10.0.0.3', route=points(STRAIGHT), rgdata=guidance(220))
  for sequence in range(1, 9):
    phones('10.0.0.3', rgdata=guidance(220))
    navi.step(v2(CURVE, stamp=int(navi.clock * 1e9), sequence=sequence)).run(1)
    assert same(navi.man.navi_points, CURVE) and navi.slows
  phones('10.0.0.3', rgdata=guidance(220))
  navi.run(.2)
  navi.step({**v2(CURVE), 'connected': False}).step()
  assert_no_route(navi)
  phones('10.0.0.3', rgdata=guidance(220))
  navi.step().step()
  assert_uses(navi, STRAIGHT)


@pytest.mark.parametrize('bad', [{'x': 400, 'y': 37}, {'x': 'east', 'y': 37}, {}, {'x': LON, 'y': LAT, 'valid': False}, None,
                                 {'x': False, 'y': False}, [True, 37], {'x': LON, 'y': 89}, {'x': float('nan'), 'y': 37}, {'x': 10**400, 'y': 37}])
def test_a_route_with_a_bad_point_in_it_is_no_route(navi, bad):
  # Codex review 3, 3: the points around it were joined
  first, *rest = points(CURVE)
  navi.man.handle_route([first, bad, *rest])
  navi.run(1, phone=navi.guide)
  assert_no_route(navi)
  navi.man.handle_route([bad, first, *rest, bad, bad])   # at the ends there is nothing to join
  navi.run(1, phone=navi.guide)
  assert_uses(navi, CURVE)


def test_an_address_names_the_phone_whatever_the_port():
  assert CarrotMan.sender_of(('10.0.0.2', 1)) == CarrotMan.sender_of(('::ffff:10.0.0.2', 2, 0, 0)) == '10.0.0.2'
  assert CarrotMan.sender_of(None) == CarrotMan.sender_of('') == ''


def test_a_late_request_does_not_bring_an_older_route_back(navi, phones):
  # Codex review R6
  phones('10.0.0.2', route=points(CURVE), rgdata=guidance(), timestamp_ms=1_000_103)
  navi.step().step()
  phones('10.0.0.2', route=points(STRAIGHT), rgdata=guidance(), timestamp_ms=1_000_099)
  navi.step().step()
  assert_uses(navi, CURVE)
  phones('10.0.0.2', route=points(STRAIGHT), timestamp_ms=1_000_104)
  phones('10.0.0.2', rgdata=guidance(), timestamp_ms=1_000_200)
  navi.step().step()
  assert_uses(navi, STRAIGHT)
  phones('10.0.0.2', route=points(CURVE), timestamp_ms=900_000)          # its clock was set back
  navi.step().step()
  assert same(navi.man.navi_points, CURVE)


def test_every_phone_has_its_own_clock(navi, phones):
  # Codex review 3, 5 and 6: the time of the last route or guidance was one for all phones
  phones('10.0.0.2', route=points(CURVE), timestamp_ms=1_000_100)
  phones('10.0.0.3', route=points(STRAIGHT), timestamp_ms=990_000)
  phones('10.0.0.2', route=points(STRAIGHT), timestamp_ms=1_000_000)
  phones('10.0.0.2', rgdata=guidance(), timestamp_ms=1_000_110)
  navi.step().step()
  assert_uses(navi, CURVE)
  navi.run(4.5)
  phones('10.0.0.3', rgdata=guidance(220), timestamp_ms=990_010)
  navi.step().step()
  assert_uses(navi, STRAIGHT)


@pytest.mark.parametrize(('back', 'taken'), [(60_000, False), (60_001, True), (100_100, True)])
def test_a_phone_clock_set_back_by_more_than_a_minute_starts_again(navi, phones, back, taken):
  phones('10.0.0.2', route=points(CURVE), rgdata=guidance(), timestamp_ms=300_100)
  navi.step().step()
  phones('10.0.0.2', route=points(STRAIGHT), rgdata=guidance(80), timestamp_ms=300_100 - back)
  navi.step().step()
  assert same(navi.man.navi_points, STRAIGHT if taken else CURVE) and navi.serv.nTBTDist == (80 if taken else 120)
  if taken:
    later = iter(range(300_100 - back + 1000, 300_100, 1000))
    navi.run(6, every=1, phone=lambda: phones('10.0.0.2', rgdata=guidance(), timestamp_ms=next(later)))
    assert_uses(navi, STRAIGHT)


@pytest.mark.parametrize('kind', ['route', 'rgdata'])
def test_a_message_overtaken_on_the_other_port_does_not_undo_the_newer_one(navi, phones, monkeypatch, kind):
  """7712 and 7713 have a thread each: what is compared must be applied before the next one (Codex review 3, 5)."""
  handler = 'handle_route' if kind == 'route' else 'handle_carrot_state'
  apply, begun, done = getattr(navi.man, handler), threading.Event(), threading.Event()
  old, new = (points(CURVE), points(STRAIGHT)) if kind == 'route' else (guidance(120), guidance(80))

  def slow(payload, sender):
    if payload in (old, navi.man._normalize_rgdata(old)):
      begun.set()
      done.wait(.3)
    return apply(payload, sender)
  monkeypatch.setattr(navi.man, handler, slow, raising=False)
  first = threading.Thread(target=phones, args=('10.0.0.2',), kwargs={kind: old, 'timestamp_ms': 200_000})
  first.start()
  assert begun.wait(5)
  phones('10.0.0.2', **{kind: new, 'timestamp_ms': 200_001})
  done.set()
  first.join(5)
  if kind == 'rgdata':
    assert navi.serv.nTBTDist == 80
    return
  phones('10.0.0.2', rgdata=guidance(80), timestamp_ms=200_002)
  navi.step().step()
  assert_uses(navi, STRAIGHT)


@pytest.mark.parametrize('payload', [[], {'route': []}, {'vrtx': []}, [{'nothing': 1}]])
def test_an_empty_route_cancels_it_for_the_model_as_well(navi, payload):
  navi.man.handle_route(points(CURVE))
  navi.run(1, phone=navi.guide)
  assert_uses(navi, CURVE)
  navi.man.handle_route(payload)
  navi.run(3, phone=navi.guide)
  assert_no_route(navi)


def test_a_route_over_7709_works_like_one_over_7713(navi):
  navi.man.send_routes([{'latitude': lat, 'longitude': lon} for lon, lat in CURVE])
  assert_no_route(navi.step())
  navi.run(1, phone=navi.guide)
  assert_uses(navi, CURVE)
  navi.man.send_routes([])
  assert_no_route(navi.run(1, phone=navi.guide))


def test_the_curves_are_measured_on_every_point_of_a_long_route(navi):
  long = [(LON, LAT + i * NORTH) for i in range(5000)]
  navi.man.send_routes([{'latitude': lat, 'longitude': lon} for lon, lat in long])
  navi.guide()
  navi.clock += .05
  navi.serv.update_navi('', navi.sm, NS(send=navi.send), 250., [], [], 300., 'gpsLocationExternal')
  navi.man.carrot_navi_route()
  assert navi.man.navi_points == long and len(navi.events['navRoute'].navRoute.coordinates) == 4096


def walk_to_the_nearest_segment(points, start, position):
  """nearest_segment() one segment after the other."""
  nearest, index, closest = float('inf'), -1, None
  for i in range(start, len(points) - 1):
    (x, y), (x2, y2) = points[i], points[i + 1]
    dx, dy = x2 - x, y2 - y
    t = max(0., min(1., ((position[0] - x) * dx + (position[1] - y) * dy) / (dx * dx + dy * dy))) if dx or dy else 0.
    place = x + t * dx, y + t * dy
    distance = carrot_man.haversine(*position, *place)
    if distance < nearest:
      nearest, index, closest = distance, i, place
    elif distance > nearest and nearest < 10:
      break
  return index, closest


@pytest.mark.parametrize('count', [2, 3, 256, 257, 258, 1281, 3000])
@pytest.mark.parametrize('beside', [0., 4., 15., 400.])
def test_the_nearest_place_on_a_route_is_found_as_by_walking_along_it(count, beside):
  """Off a route of 75,000 points that took longer than a cycle of carrot_man (Codex review 7)."""
  points = [(LON + math.sin(i / 40) * NORTH * 30, LAT + i * NORTH) for i in range(count)]
  points[count // 2] = points[count // 2 - 1]   # the same place twice
  for at in (0, 1, count // 2, count - 1):
    for start in (0, max(0, at - 2), count - 2, count - 1):
      position = points[at][0] + beside / 88800, points[at][1]
      index, closest = carrot_man.nearest_segment(np.array(points), start, position)
      expected, place = walk_to_the_nearest_segment(points, start, position)
      assert index == expected and (closest is None if place is None else closest == pytest.approx(place, abs=1e-10))


@pytest.mark.parametrize('north', [1, -1])
def test_of_two_places_that_are_as_near_the_first_on_the_route_counts(north):
  points = [(127., 37.5 - north * 1e-4), (127.001, 37.5 - north * 1e-4), (127.001, 37.5 + north * 1e-4), (127., 37.5 + north * 1e-4)]
  assert carrot_man.nearest_segment(np.array(points), 0, (127.0005, 37.5))[0] == 0   # Codex review 8


@pytest.mark.parametrize('at', range(253, 260))
def test_a_route_that_comes_back_the_same_way_is_followed_from_where_the_car_is(at):
  out = [(LON, LAT + i * 20 * NORTH) for i in range(400)]
  points = out + [(LON + 6 * EAST, lat) for _, lat in reversed(out)]   # the way back is nearer: 1 m, not 5
  position = LON + 5 * EAST, points[at][1]
  for start in (0, at - 2, at):
    assert carrot_man.nearest_segment(np.array(points), start, position) == walk_to_the_nearest_segment(points, start, position)
    assert carrot_man.nearest_segment(np.array(points), start, position)[0] in (at - 1, at)


def test_a_sharp_bend_of_a_long_route_reaches_the_model(navi):
  # Codex review R7: the one point beside the road was among those left out
  metres = [(0, 0), (0, 5), (0, 10), (20, 50), (0, 90)] + [(0, 90 + 5 * i) for i in range(1, 4996)]
  long = [(LON + east * EAST, LAT + north * NORTH) for east, north in metres]
  navi.man.send_routes([{'latitude': lat, 'longitude': lon} for lon, lat in long])
  navi.guide()
  navi.step()
  route = published(navi.events['navRoute'])
  assert len(route) == 4096 and max(lon for lon, _ in route) == pytest.approx(LON + 20 * EAST, abs=1e-5)
  assert route[0] == pytest.approx(long[0], abs=1e-5) and route[-1] == pytest.approx(long[-1], abs=1e-5)


def test_fewer_points_keep_their_order_the_ends_and_the_bends():
  limit = carrot_man.limit_route_points
  bend = [(LON, LAT + i * NORTH) for i in range(500)] + [(LON + i * EAST, LAT + 499 * NORTH) for i in range(1, 500)]
  for count in (2, 3, 10, 100, 998):
    few = limit(bend, count)
    assert len(few) == count and few[0] == bend[0] and few[-1] == bend[-1]
    assert [bend.index(point) for point in few] == sorted({bend.index(point) for point in few})
    assert count == 2 or bend[499] in few
  assert limit(bend, 0) == [] and limit(bend, 1) == bend[:1] and limit(bend, 5000) == bend
  assert len(limit([bend[0]] * 50, 20)) == 20                             # all the same point: no bend, no error


@pytest.mark.parametrize('bad', [float('inf'), float('nan'), 500.])
def test_one_bad_point_of_a_long_route_does_not_stop_the_next_route(navi, bad):
  # Codex review R4: point 3 of 5000 was only looked at for the curves, and failed there in every cycle
  long = [{'latitude': LAT + i * NORTH, 'longitude': LON} for i in range(5000)]
  navi.man.send_routes([*long[:3], {'latitude': LAT, 'longitude': bad}, *long[4:]])
  navi.run(1, phone=navi.guide)
  assert_no_route(navi)
  navi.man.handle_route(points(CURVE))
  navi.run(1, phone=navi.guide)
  assert_uses(navi, CURVE)


def test_an_error_measuring_the_curves_leaves_the_route_out_and_takes_the_next(navi, monkeypatch):
  navi.man.handle_route(points(CURVE))
  navi.run(1, phone=navi.guide)
  with monkeypatch.context() as patch:
    patch.setattr(carrot_man, 'get_path_after_distance', lambda *_args: 1 / 0)
    assert navi.man.route_curves() == ([], [], 300)
  assert navi.man.route_curves() == ([], [], 300)                     # not tried again in every cycle
  navi.man.handle_route(points(STRAIGHT))
  navi.before = STRAIGHT
  navi.serv.update_navi('', navi.sm, NS(send=navi.send), 250., [], [], 300., 'gpsLocationExternal')
  assert navi.man.route_curves()[0] and same(navi.man.navi_points, STRAIGHT)


def test_a_route_received_before_the_drive_is_there_when_it_starts(navi):
  navi.onroad = False
  navi.man.handle_route(points(CURVE))
  navi.run(5, phone=navi.guide)
  assert not navi.events['carrotMan'].carrotMan.naviPaths
  navi.onroad = True
  navi.run(1, phone=navi.guide)
  assert_uses(navi, CURVE)


def test_a_7714_phone_off_its_route_does_not_slow_for_its_curves(navi):
  navi.step(v2(CURVE, stamp=int(navi.clock * 1e9))).step()
  assert_uses(navi, CURVE)
  navi.step(v2(CURVE, stamp=int(navi.clock * 1e9), off_route=True)).step()
  assert_no_route(navi)
  navi.step(v2(CURVE, stamp=int(navi.clock * 1e9), sequence=2)).step()
  assert_uses(navi, CURVE)


def test_a_7714_phone_that_ends_its_route_or_leaves(navi):
  navi.step(v2(CURVE, stamp=int(navi.clock * 1e9))).step()
  assert_uses(navi, CURVE)
  navi.step(v2([], stamp=int(navi.clock * 1e9), sequence=2)).step()
  assert_no_route(navi)
  navi.step(v2(CURVE, stamp=int(navi.clock * 1e9), sequence=3)).step()
  assert_uses(navi, CURVE)
  navi.sm.alive['carrotNavi'] = False  # the receiver itself died
  assert_no_route(navi.step().step())
  navi.step(v2(CURVE, stamp=int(navi.clock * 1e9), sequence=3)).step()  # back with the same session and route
  assert_uses(navi, CURVE)


def test_navdy_navigation_gives_the_curves_no_points(navi):
  navi.serv.navi_source = carrot_serv.NAVI_SOURCE_NAVDY
  state = NS(identity='r', session='s', observed=navi.clock, points=tuple((lat, lon) for lon, lat in CURVE),
             position=None, distance=100., maneuver_type='turn', modifier='left')
  navi.serv.navdy_navigation = NS(read=lambda: None, model_read=lambda: state)
  navi.serv.update_navi('', navi.sm, NS(send=navi.send), 250., [], [], 300., 'gpsLocationExternal')
  assert same(published(navi.events['navRoute']), CURVE)
  assert navi.man.carrot_navi_route() == ([], [], 300) and navi.man.navi_points == []


def test_a_bump_of_the_cars_own_navigation_does_not_publish_a_lost_phones_guidance(navi):
  navi.man.handle_route(points(CURVE))
  navi.run(1, phone=navi.guide)
  assert navi.events['navInstructionCarrot'].navInstructionCarrot.maneuverDistance == 120
  cs = navi.sm['carState']
  cs.vehicleNaviActive, cs.speedBumpDistance = True, 200
  navi.run(5)
  assert navi.serv.active_carrot > 1  # the bump is braked for as before
  instruction = navi.events['navInstructionCarrot'].navInstructionCarrot
  assert instruction.maneuverDistance == 0 and instruction.maneuverPrimaryText == ''
  assert instruction.distanceRemaining == instruction.timeRemaining == instruction.timeRemainingTypical == 0  # R9
