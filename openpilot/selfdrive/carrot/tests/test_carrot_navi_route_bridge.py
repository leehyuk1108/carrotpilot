from types import SimpleNamespace

from openpilot.selfdrive.carrot.carrot_man import CarrotMan
from openpilot.selfdrive.carrot.carrot_navi_control import parse_carrot_navi_control


class _Params:
  def __init__(self):
    self.onroad = True
    self.values = {}

  def get_bool(self, key):
    assert key == "IsOnroad"
    return self.onroad

  def put(self, key, value):
    self.values[key] = value


def _control(sequence=1, present=True):
  return parse_carrot_navi_control({
    "schemaVersion": 1,
    "connected": True,
    "sessionId": "session",
    "speed": {"meta": {"present": False, "sequence": 0}},
    "guidanceCurrent": {"meta": {"present": False, "sequence": 0}},
    "guidanceNext": {"meta": {"present": False, "sequence": 0}},
    "laneCurrent": {"meta": {"present": False, "sequence": 0}},
    "navigationStatus": {"meta": {"present": True, "sequence": 1}, "guidanceActive": True},
    "route": {
      "meta": {"present": present, "sequence": sequence},
      "polyline": [
        {"latitude": 37.5, "longitude": 127.1},
        {"latitude": 37.6, "longitude": 127.2},
      ] if present else [],
    },
  })


def _man():
  man = CarrotMan.__new__(CarrotMan)
  man.params = _Params()
  man.carrot_navi_route_session_id = ""
  man.carrot_navi_route_sequence = -1
  man.carrot_navi_route_owned = False
  man.navi_points = []
  man.navi_points_start_index = 0
  man.navi_points_active = False
  man.phone_route_active = False
  man.phone_connected = False
  man.carrot_serv = SimpleNamespace(external_navigation_active=False)
  man.sent_routes = []
  man.send_routes = lambda coords, **kwargs: man.sent_routes.append(coords)
  return man


def test_7714_route_updates_existing_route_consumer_and_clears_on_tombstone():
  man = _man()
  control = _control()
  assert control is not None

  man._update_carrot_navi_route(control)
  assert man.navi_points == [(127.1, 37.5), (127.2, 37.6)]
  assert man.navi_points_active and man.phone_route_active
  assert man.carrot_navi_route_owned
  assert man.sent_routes[-1][0] == {"latitude": 37.5, "longitude": 127.1}

  man._update_carrot_navi_route(control)
  assert len(man.sent_routes) == 1

  man.navi_points = []
  man.navi_points_active = False
  man._update_carrot_navi_route(control)
  assert len(man.sent_routes) == 2
  assert man.navi_points_active

  tombstone = _control(sequence=2, present=False)
  assert tombstone is not None
  man._update_carrot_navi_route(tombstone)
  assert not man.navi_points_active
  assert not man.phone_route_active
  assert not man.carrot_navi_route_owned
  assert man.sent_routes[-1] == []


def test_a_lost_phone_takes_its_route_with_it_and_brings_it_back():
  """Nothing else empties the route of the 7713 path: without this its curves would slow the car for the rest of the drive."""
  man = _man()
  man.handle_route([{"x": 126.9, "y": 37.4}, {"x": 127.0, "y": 37.5}])
  man._drop_route_of_lost_phone()
  assert man.navi_points_active, "a route may arrive before the first guidance"
  man.carrot_serv.external_navigation_active = True
  for _ in range(400):  # 20 s: it stays for as long as the phone is there
    man._drop_route_of_lost_phone()
  assert man.navi_points == [(126.9, 37.4), (127.0, 37.5)] and man.phone_route_active
  man.carrot_serv.external_navigation_active = False
  man._drop_route_of_lost_phone()
  assert man.navi_points == [] and not man.navi_points_active and not man.phone_route_active

  man.carrot_serv.external_navigation_active = True
  control = _control()
  man._update_carrot_navi_route(control)
  man._drop_route_of_lost_phone()
  man.carrot_serv.external_navigation_active = False
  man._drop_route_of_lost_phone()
  assert not man.navi_points_active
  man._update_carrot_navi_route(control)  # the 7714 phone is back with the same session and route
  assert man.navi_points == [(127.1, 37.5), (127.2, 37.6)] and man.phone_route_active


def test_legacy_7713_route_path_remains_operational():
  man = _man()
  man.handle_route([
    {"x": 126.9, "y": 37.4, "valid": True},
    {"x": 127.0, "y": 37.5, "valid": True},
  ])

  assert man.navi_points == [(126.9, 37.4), (127.0, 37.5)]
  assert man.navi_points_active and man.phone_route_active
  assert man.sent_routes[-1][0] == {"latitude": 37.4, "longitude": 126.9}
  assert not man.params.values
