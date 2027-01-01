import json
import math
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

import openpilot.cereal as cereal
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.tests.test_vehicle_speed_camera_control import _car_state
from openpilot.selfdrive.modeld.jetlink import noo_v8
from openpilot.selfdrive.modeld.jetlink.contracts import N16_SPEC
from openpilot.selfdrive.navigation import map_client, mapsd, preview
from openpilot.selfdrive.navigation.helpers import NavigationPosition
from openpilot.selfdrive.navigation.map_client import MAP_SHAPE, NAVIGATION_SHAPE, MapInput
from openpilot.selfdrive.navigation.provenance import VEHICLE_NAVI_SOURCE, PassedInstruction, context_ready, passed_instruction
from openpilot.selfdrive.navigation.renderer import EARTH_CIRCUMFERENCE, ROUTE_INTENSITY, SIZE, MapRenderer, Position, mercator
from openpilot.selfdrive.navigation.tests.test_rendering import field, varint
from openpilot.selfdrive.navigation.vehicle_navi_route import VehicleNaviRouteSynthesizer


def zigzag(value: int) -> int:
  return (value << 1) ^ (value >> 31)


ORIGIN_LAT = 37.6611
ORIGIN_LON = 126.8412
ZOOM = 15
EXTENT = 4096


def _encode_mvt_line(points_xy):
  cmds = []
  x = y = 0
  for i, (px, py) in enumerate(points_xy):
    ix, iy = int(round(px)), int(round(py))
    if i == 0:
      cmds.extend([9, zigzag(ix - x), zigzag(iy - y)])
    else:
      if i == 1:
        cmds.append(((len(points_xy) - 1) << 3) | 2)
      cmds.extend([zigzag(ix - x), zigzag(iy - y)])
    x, y = ix, iy
  return b''.join(varint(v) for v in cmds)


def _enu_to_tile_xy(points_enu, tile_x, tile_y):
  origin_m = mercator(np.array([[ORIGIN_LON, ORIGIN_LAT]], dtype=np.float64))[0]
  scale = EARTH_CIRCUMFERENCE * math.cos(math.radians(ORIGIN_LAT))
  n = 1 << ZOOM
  pts = np.asarray(points_enu, dtype=np.float64)
  mx = origin_m[0] + pts[:, 0] / scale
  my = origin_m[1] - pts[:, 1] / scale
  tx = (mx * n - tile_x) * EXTENT
  ty = (my * n - tile_y) * EXTENT
  return np.column_stack((tx, ty))


def _enu_point_to_lonlat(east, north):
  origin_m = mercator(np.array([[ORIGIN_LON, ORIGIN_LAT]], dtype=np.float64))[0]
  scale = EARTH_CIRCUMFERENCE * math.cos(math.radians(ORIGIN_LAT))
  mx = origin_m[0] + east / scale
  my = origin_m[1] - north / scale
  lon = mx * 360.0 - 180.0
  lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * my))))
  return lon, lat


def _protomaps_kind(detail: str) -> str:
  if detail in ('motorway', 'trunk', 'primary', 'motorway_link', 'trunk_link', 'primary_link'):
    return 'highway'
  if detail in ('secondary', 'tertiary', 'secondary_link', 'tertiary_link'):
    return 'major_road'
  return 'minor_road'


def _build_protomaps_tile(tile_x, tile_y, road_specs):
  """Encode a Protomaps 'roads' MVT tile matching kr-roads.pmtiles from ENU road specs."""
  keys = ['kind', 'kind_detail', 'is_bridge', 'is_tunnel', 'is_oneway']
  values = []

  def val_idx(v):
    if v not in values:
      values.append(v)
    return values.index(v)

  features = b''
  for pts_enu, detail, structure, oneway in road_specs:
    txy = _enu_to_tile_xy(pts_enu, tile_x, tile_y)
    kind = _protomaps_kind(detail)
    tags = [
      0, val_idx(('str', kind)),
      1, val_idx(('str', detail)),
      2, val_idx(('bool', structure == 'bridge')),
      3, val_idx(('bool', structure == 'tunnel')),
      4, val_idx(('bool', bool(oneway))),
    ]
    tag_bytes = b''.join(varint(v) for v in tags)
    geom = _encode_mvt_line(txy)
    features += field(2, field(2, tag_bytes) + field(3, 2) + field(4, geom))

  layer = field(15, 2) + field(1, b'roads') + features
  for k in keys:
    layer += field(3, k.encode())
  for v_kind, v in values:
    if v_kind == 'str':
      layer += field(4, field(1, v.encode()))
    else:
      layer += field(4, field(7, 1 if v else 0))
  layer += field(5, EXTENT)
  return field(3, layer)


class _FakeOfflineKoreaArchive:
  min_zoom, max_zoom = 0, 15

  def __init__(self, road_specs):
    self.road_specs = road_specs

  def get(self, zoom, x, y):
    assert zoom == ZOOM
    return _build_protomaps_tile(x, y, self.road_specs)

  def close(self):
    pass


def _gps(east=0.0, north=0.0, bearing=0.0, speed=10.0, t=10.0):
  lon, lat = _enu_point_to_lonlat(east, north)
  return NavigationPosition(lat, lon, bearing, speed, t, t)


def _inst(mtype, modifier, distance):
  return NS(
    maneuverType=mtype,
    maneuverModifier=modifier,
    maneuverDistance=distance,
    allManeuvers=[NS(type=mtype, modifier=modifier, distance=distance)],
  )


def _cross_roads():
  return [
    ([(0, -150), (0, 80), (0, 320)], 'primary', 'none', False),
    ([(-220, 80), (0, 80), (220, 80)], 'secondary', 'none', False),
  ]


def test_offline_protomaps_straight_and_turn_synthesis_and_junction_lock():
  renderer = MapRenderer(_FakeOfflineKoreaArchive(_cross_roads()))
  synth = VehicleNaviRouteSynthesizer()

  # 1. Straight / distant turn traces mainline north for >= 192 m ahead.
  straight = synth.synthesize(_gps(0, 0, bearing=0.0), _inst('continue', 'straight', 450.0), renderer, now=10.0)
  assert straight is not None
  s_route, (s_lon, s_lat, s_brg) = straight
  assert np.max(np.abs(s_route[:, 0] - ORIGIN_LON)) < 0.0002
  s_render = renderer.render(Position(s_lat, s_lon, s_brg), s_route)
  assert s_render.valid and np.any(s_render.image == ROUTE_INTENSITY)

  # 2. Right turn at 80 m selects east branch and locks through the intersection (including PassedInstruction).
  right = synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 80.0), renderer, now=11.0)
  assert right is not None
  r_route, (r_lon, r_lat, r_brg) = right
  assert r_route[-1, 0] > ORIGIN_LON + 0.0012
  assert renderer.render(Position(r_lat, r_lon, r_brg), r_route).valid

  passed = PassedInstruction(VEHICLE_NAVI_SOURCE, 999, 14_000_000_000, 'turn', 'right', 0.0)
  held = synth.synthesize(_gps(5, 80, bearing=45.0, t=14.0), passed, renderer, now=14.0, driven_m=15.0)
  assert held is not None and np.array_equal(held[0], r_route)

  # 3. Left turn selects west branch.
  synth.reset()
  left = synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'left', 80.0), renderer, now=20.0)
  assert left is not None and left[0][-1, 0] < ORIGIN_LON - 0.0012


def test_offline_protomaps_highway_ramp_bridge_oneway_and_fail_closed():
  # Off-ramp prefers motorway_link.
  ramp_roads = [
    ([(0, -150), (0, 100), (0, 350)], 'motorway', 'none', True),
    ([(0, 100), (25, 160), (70, 220), (140, 260)], 'motorway_link', 'none', True),
  ]
  synth = VehicleNaviRouteSynthesizer()
  res = synth.synthesize(_gps(0, 0, bearing=0.0, speed=25.0), _inst('off ramp', 'right', 100.0),
                         MapRenderer(_FakeOfflineKoreaArchive(ramp_roads)), now=10.0)
  assert res is not None and res[0][-1, 0] > ORIGIN_LON + 0.0008

  # Bridge overpass never turns onto ground road underneath.
  bridge_roads = [
    ([(0, -150), (0, 80), (0, 320)], 'motorway', 'bridge', True),
    ([(-200, 80), (0, 80), (200, 80)], 'secondary', 'none', False),
  ]
  assert synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 80.0),
                          MapRenderer(_FakeOfflineKoreaArchive(bridge_roads)), now=10.0) is None

  # Oneway street blocks wrong-way turn, allows legal-direction turn.
  oneway_roads = [
    ([(0, -150), (0, 80), (0, 320)], 'primary', 'none', False),
    ([(220, 80), (0, 80), (-220, 80)], 'secondary', 'none', True),
  ]
  ow_renderer = MapRenderer(_FakeOfflineKoreaArchive(oneway_roads))
  assert synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 80.0), ow_renderer, now=10.0) is None
  ok_left = synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'left', 80.0), ow_renderer, now=10.0)
  assert ok_left is not None and ok_left[0][-1, 0] < ORIGIN_LON - 0.0012

  # Parallel roads fail closed cleanly.
  parallel = [([(x, -150), (x, 350)], 'primary', 'none', True) for x in (-4, 4)]
  assert synth.synthesize(_gps(), _inst('continue', 'straight', 300.0),
                          MapRenderer(_FakeOfflineKoreaArchive(parallel)), now=10.0) is None
  assert synth.last_failure == 'match_ego'


def _make_stock_serv(monkeypatch, *, vnavi_route_drive=1, navi_source=0):
  values = {
    "AutoNaviSpeedBumpSpeed": 22, "AutoNaviSpeedBumpTime": 5,
    "AutoNaviSpeedBumpEndDistance": 600, "AutoNaviSpeedCtrlMode": 2,
    "AutoNaviSpeedCtrlEnd": 10, "AutoNaviSpeedDecelRate": 135,
    "AutoNaviRearCameraHoldDistance": 100, "AutoNaviSpeedSafetyFactor": 100,
    "AutoNaviCountDownMode": 2, "VehicleNaviCanControl": 1,
    "VehicleNaviSchoolZoneControl": 1, "VehicleSpeedCameraControlMode": 1,
    "IsMetric": 1, "AutoRoadSpeedLimitOffset": -1,
    "VNaviRouteDrive": vnavi_route_drive, "CarrotNaviSource": navi_source,
  }

  class FakeParams:
    def __init__(self, *_args):
      pass

    def get(self, key):
      return str(values.get(key, 0))

    def get_int(self, key):
      return int(self.get(key))

    def get_float(self, key):
      return float(self.get(key))

    def get_bool(self, key):
      return bool(self.get_int(key))

  monkeypatch.setattr(carrot_serv, "Params", FakeParams)
  serv = carrot_serv.CarrotServ()
  monkeypatch.setattr(serv, "_update_carrot_navi", lambda _sm: False)
  monkeypatch.setattr(serv, "_update_gps", lambda *_args: 0.)
  monkeypatch.setattr(serv, "update_auto_turn", lambda *_args: (250., "none", 250., 0.))
  cs = _car_state(speed_limit=0, distance=0, v_ego=15.0)

  class SubMaster(dict):
    alive = {"carState": True, "selfdriveState": True}
    valid = {"carState": True, "selfdriveState": True}
    recv_time = {"carState": 10.0, "selfdriveState": 10.0}

  sm = SubMaster(carState=cs, selfdriveState=NS(distanceTraveled=0., enabled=True))
  sent = {}
  pm = NS(send=lambda name, message: sent.update({name: message}))
  return serv, values, cs, sm, pm, sent


def test_stock_navi_noo_gating_gv80_adasis_and_automatic_external_takeover(monkeypatch):
  clock = [10.0]
  monkeypatch.setattr("time.monotonic", lambda: clock[0])
  monkeypatch.setattr("time.monotonic_ns", lambda: int(clock[0] * 1e9))

  # 1. Default VNaviRouteDrive=0: stock-navi NOO stays completely OFF.
  serv, values, cs, sm, pm, sent = _make_stock_serv(monkeypatch, vnavi_route_drive=0)
  cs.canValid = True
  cs.vehicleNaviAvailable = True
  cs.vehicleNaviTurnInfo = 2
  cs.vehicleNaviTurnDistance = 120.0
  serv.update_navi("", sm, pm, 250., [], [], 250., "gpsLocationExternal")
  assert sent["navRoute"].navRoute.carrotRouteId == 0
  assert sent["navRoute"].navRoute.navigationSource == ""
  assert not sent["navInstructionCarrot"].valid

  # 2. Turn VNaviRouteDrive=1, but non-vNAVI car (e.g., GM/VW vehicleNaviAvailable=False): stays OFF!
  values["VNaviRouteDrive"] = 1
  serv.update_params()
  cs.vehicleNaviAvailable = False
  serv.update_navi("", sm, pm, 250., [], [], 250., "gpsLocationExternal")
  assert sent["navRoute"].navRoute.carrotRouteId == 0
  assert not sent["navInstructionCarrot"].valid

  # 3. Hyundai/Kia vNAVI car (vehicleNaviAvailable=True) with GV80/K8 ADASIS straight active route (routeState=1, turnInfo=-1):
  cs.vehicleNaviAvailable = True
  cs.vehicleNaviTurnInfo = -1
  cs.vehicleNaviCurveRouteActive = True
  cs.vehicleNaviCurveRouteState = 1
  serv.update_navi("", sm, pm, 250., [], [], 250., "gpsLocationExternal")
  stock_id = sent["navRoute"].navRoute.carrotRouteId
  assert stock_id > 0
  assert sent["navRoute"].navRoute.navigationSource == VEHICLE_NAVI_SOURCE
  assert len(sent["navRoute"].navRoute.coordinates) == 0
  assert sent["navInstructionCarrot"].valid
  assert sent["navInstructionCarrot"].navInstructionCarrot.navigationSource == VEHICLE_NAVI_SOURCE
  assert sent["navInstructionCarrot"].navInstructionCarrot.carrotRouteId == stock_id
  assert sent["navInstructionCarrot"].navInstructionCarrot.maneuverType == "continue"

  # 4. Approaching right turn (turnInfo=2, 120 m) keeps the same stock route generation & updates maneuver to right turn.
  clock[0] = 10.5
  sm.recv_time["carState"] = 10.5
  cs.vehicleNaviTurnInfo = 2
  cs.vehicleNaviTurnDistance = 120.0
  serv.update_navi("", sm, pm, 250., [], [], 250., "gpsLocationExternal")
  assert sent["navRoute"].navRoute.carrotRouteId == stock_id
  inst = sent["navInstructionCarrot"].navInstructionCarrot
  assert inst.maneuverType == "turn" and inst.maneuverModifier == "right"
  assert len(inst.allManeuvers) == 1 and inst.allManeuvers[0].distance == pytest.approx(120.0)

  # 5. External phone navigation connects (network-v1 route + guidance): AUTOMATICALLY switches to external-navi NOO!
  clock[0] = 11.0
  sm.recv_time["carState"] = 11.0
  serv.model_routes.offer("network-v1", [{"latitude": 37.66, "longitude": 126.84}, {"latitude": 37.67, "longitude": 126.85}], session="10.0.0.2")
  serv.update({"nRoadLimitSpeed": 60, "nTBTTurnType": 12, "nTBTDist": 90, "szTBTMainText": "좌회전"}, source=0, sender="10.0.0.2")
  serv.update_navi("10.0.0.2", sm, pm, 250., [], [], 250., "gpsLocationExternal")
  ext_id = sent["navRoute"].navRoute.carrotRouteId
  assert ext_id != stock_id and ext_id > 0
  assert sent["navRoute"].navRoute.navigationSource == "network-v1"
  assert len(sent["navRoute"].navRoute.coordinates) == 2
  assert sent["navInstructionCarrot"].navInstructionCarrot.navigationSource == "network-v1"

  # 6. External phone disconnects (timeout): AUTOMATICALLY returns to stock-navi NOO!
  clock[0] = 16.0
  sm.recv_time["carState"] = 16.0
  serv.active_count = 0
  serv.update_navi("", sm, pm, 250., [], [], 250., "gpsLocationExternal")
  resumed_id = sent["navRoute"].navRoute.carrotRouteId
  assert resumed_id > 0 and resumed_id != ext_id
  assert sent["navRoute"].navRoute.navigationSource == VEHICLE_NAVI_SOURCE
  assert sent["navInstructionCarrot"].navInstructionCarrot.navigationSource == VEHICLE_NAVI_SOURCE


def test_end_to_end_mapsd_offline_roads_to_map_client_and_noo_v8(monkeypatch, tmp_path):
  now = [10.0]
  lon, lat = ORIGIN_LON, ORIGIN_LAT
  route_id = 777888999

  class Context(dict):
    def __init__(self):
      super().__init__(
        carrotMan=NS(xPosLat=lat, xPosLon=lon, xPosAngle=0.0, xPosSpeed=36.0,
                     positionFixMonoTime=int(9.9 * 1e9), positionMonoTime=int(9.95 * 1e9),
                     positionSource="gps", positionHeadingValid=True),
        gpsLocation=NS(hasFix=True, latitude=lat, longitude=lon, bearingDeg=0.0, speed=10.0),
        gpsLocationExternal=NS(hasFix=True, latitude=lat, longitude=lon, bearingDeg=0.0, speed=10.0),
        carState=NS(vEgo=10.0, gearShifter="drive", standstill=False),
        navRoute=NS(carrotRouteId=route_id, navigationSource=VEHICLE_NAVI_SOURCE, coordinates=[]),
        navInstructionCarrot=NS(
          carrotRouteId=route_id, navigationSource=VEHICLE_NAVI_SOURCE,
          instructionMonoTime=int(9.9 * 1e9), distanceMonoTime=int(9.9 * 1e9),
          maneuverType="turn", maneuverModifier="right", maneuverDistance=80.0,
          allManeuvers=[NS(type="turn", modifier="right", distance=80.0)],
        ),
      )
      self.valid = dict.fromkeys(self, True)
      self.alive = dict.fromkeys(self, True)
      self.recv_time = dict.fromkeys(self, 9.9)
      self.logMonoTime = dict.fromkeys(self, int(9.9 * 1e9))

    def update(self, _timeout):
      pass

  ctx = Context()
  assert context_ready(ctx, 10.0)
  sent_frames, written_frames = [], []

  class Done(Exception):
    pass

  messaging = NS(SubMaster=lambda _: ctx)
  monkeypatch.setitem(sys.modules, "openpilot.cereal.messaging", messaging)
  monkeypatch.setattr(cereal, "messaging", messaging, raising=False)
  monkeypatch.setitem(sys.modules, "openpilot.common.params", NS(Params=lambda: NS(
    get_bool=lambda key: key == "VNaviRouteDrive", get_int=lambda _: 0, get=lambda _: "")))
  monkeypatch.setitem(sys.modules, "msgq.visionipc", NS(
    VisionIpcServer=lambda _: NS(create_buffers_with_sizes=lambda *_: None, start_listener=lambda: None,
                                send=lambda *args: sent_frames.append(args)),
    VisionStreamType=NS(VISION_STREAM_MAP=1)))
  monkeypatch.setitem(sys.modules, "openpilot.common.realtime", NS(
    Ratekeeper=lambda *_a, **_k: NS(frame=1, keep_time=lambda: (_ for _ in ()).throw(Done()))))
  monkeypatch.setitem(sys.modules, "openpilot.common.runtime_diagnostics", NS(
    RuntimeDiagnostics=lambda *_a, **_k: NS(record=lambda **_: None)))
  monkeypatch.setitem(sys.modules, "openpilot.common.swaglog", NS(cloudlog=NS(event=lambda *_: None, warning=lambda *_: None)))
  monkeypatch.setitem(sys.modules, "openpilot.selfdrive.navigation.tiles", NS(RemoteTiles=lambda: None))
  monkeypatch.setattr(mapsd, "local_roads", lambda _lat, _lon: _FakeOfflineKoreaArchive(_cross_roads()))
  monkeypatch.setattr(mapsd, "jetlink_map_demand", lambda **_: True)
  monkeypatch.setattr(mapsd, "jetlink_uses_passed", lambda **_: True)
  monkeypatch.setattr(mapsd, "write_frame", lambda img, rid, ts: written_frames.append((img.copy(), rid, ts)))
  preview_png = tmp_path / "map.png"
  monkeypatch.setattr(mapsd, "write_preview", lambda img, **kw: preview.write_preview(img, preview_png, **kw))
  monkeypatch.setattr(mapsd.time, "monotonic", lambda: now[0])
  monkeypatch.delattr(mapsd.os, "sched_setaffinity", raising=False)

  with pytest.raises(Done):
    mapsd.main()

  assert len(written_frames) == 1
  rendered_img, rendered_rid, rendered_ts = written_frames[0]
  assert rendered_rid == route_id
  assert np.any(rendered_img == ROUTE_INTENSITY)
  meta = json.loads(preview_png.with_name(preview.STATUS_PATH.name).read_text())
  assert meta["reason"] == "ready"
  assert meta["provenance"]["source"] == VEHICLE_NAVI_SOURCE
  assert meta["provenance"]["route_id"] == str(route_id)

  # Feed the rendered offline-synthesized frame directly into MapInput for Springbok NOO v8!
  class SnapClient:
    timestamp_sof = rendered_rid
    timestamp_eof = rendered_ts

    def is_connected(self):
      return True

    def connect(self, _blocking):
      return True

    def recv(self, _timeout):
      return NS(width=SIZE, height=SIZE, data=rendered_img.tobytes())

  monkeypatch.setattr(map_client.time, "monotonic", lambda: 10.0)
  monkeypatch.setattr(noo_v8.time, "monotonic", lambda: 10.0)
  monkeypatch.setattr(map_client, "_make_context", lambda: ctx)
  monkeypatch.setattr(map_client, "_make_client", lambda: SnapClient())

  noo_nav = noo_v8.Navigation()
  model = NS(
    active=True, usbgpu=False, spec=N16_SPEC, noo=noo_nav,
    noo_motion=noo_v8.Motion(frame=1, timestamp=int(9.98 * 1e9), speed=10.0, curvature=0.0, until=10.2),
    views={"nav_map": NS(shape=MAP_SHAPE), "navigation": NS(shape=NAVIGATION_SHAPE)},
  )
  reader = MapInput()
  inputs = reader.update(model, 10.0)
  assert np.array_equal(inputs["nav_map"][0, 0].astype(np.uint8), rendered_img)
  assert inputs["navigation"][0, 10] == 1.0  # Valhalla RIGHT turn command!
  assert inputs["navigation"][0, -1] == pytest.approx(0.79)
  assert reader.status["nav_input_reason"] == "ready"
  assert reader.status["nav_provenance"]["source"] == VEHICLE_NAVI_SOURCE
