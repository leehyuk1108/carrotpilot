import asyncio
import json
import sys
from pathlib import Path
from types import ModuleType

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer


class FakeParams:
  values = {}
  puts = []

  def get_bool(self, k):
    return bool(self.values.get(k, k == "ObdControl"))   # the master switch is on by default

  def put_bool(self, k, v):
    self.puts.append((k, v))
    self.values[k] = v


def load(monkeypatch):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")   # not the package __init__ (BlueZ, D-Bus)
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.features import obd_reverse_lamp as api
  return api


@pytest.fixture
def feature(monkeypatch, tmp_path):
  api = load(monkeypatch)
  FakeParams.values = {"ObdReverseButton": True, "IsOnroad": True, "ObdReverseLamp": False}
  FakeParams.puts = []
  monkeypatch.setattr(api, "_params", FakeParams)
  changes = []
  monkeypatch.setattr(api, "append_param_change", lambda *a, **k: changes.append((a, k)))
  monkeypatch.setattr(api, "_engaged", lambda request: False)
  status = tmp_path / "status.json"
  status.write_text(json.dumps({"connected": True, "reverse": False}))
  monkeypatch.setattr(api._status, "__defaults__", (str(status),))
  return api.register, status, changes


def call(app, method="post", body=None, headers=None, data=None):
  async def run():
    srv = web.Application()   # one per call: an aiohttp app is bound to the loop it first ran on
    app(srv)
    async with TestClient(TestServer(srv)) as client:
      if method == "get":
        r = await client.get("/api/obd/reverse_lamp", headers=headers)
      elif data is not None:
        r = await client.post("/api/obd/reverse_lamp", data=data, headers=headers)
      else:
        r = await client.post("/api/obd/reverse_lamp", json=body, headers=headers)
      return r.status, await r.json()
  return asyncio.run(run())


def test_get_answers_the_button_state_and_whether_they_are_lit(feature):
  app, status, _ = feature
  assert call(app, "get") == (200, {"ok": True, "button": True, "on": False, "lit": False, "blinking": False,
                                    "connected": True})
  FakeParams.values["ObdReverseLamp"] = True
  status.write_text(json.dumps({"connected": True, "reverse": True}))
  assert call(app, "get")[1]["lit"] is True and call(app, "get")[1]["on"] is True


def test_get_hides_the_buttons_while_the_master_switch_is_off(feature):
  app, _, _ = feature
  FakeParams.values["ObdControl"] = False
  assert call(app, "get")[1]["button"] is False


def test_get_without_a_status_file(feature, tmp_path, monkeypatch):
  app, status, _ = feature
  status.unlink()
  assert call(app, "get")[1] == {"ok": True, "button": True, "on": False, "lit": False, "blinking": False,
                                 "connected": False}


def test_a_press_switches_the_setting_and_logs_it(feature):
  app, _, changes = feature
  st, body = call(app, body={"on": True})
  assert st == 200 and body["on"] is True and FakeParams.puts == [("ObdReverseLamp", True)]
  assert changes == [(("ObdReverseLamp", 0, 1), {"source": "drive_button", "engaged": False})]
  st, body = call(app, body={"on": False})
  assert st == 200 and body["on"] is False and FakeParams.puts[-1] == ("ObdReverseLamp", False) and len(changes) == 2


def test_the_same_state_again_is_not_logged(feature):
  app, _, changes = feature
  assert call(app, body={"on": False})[0] == 200 and changes == []


@pytest.mark.parametrize("off", ["ObdReverseButton", "ObdControl"])
def test_on_is_refused_with_the_button_setting_off_but_off_goes_through(feature, off):
  app, _, _ = feature
  FakeParams.values[off] = False
  st, body = call(app, body={"on": True})
  assert st == 409 and body["error_code"] == "obd_reverse_off" and FakeParams.puts == []
  FakeParams.values["ObdReverseLamp"] = True   # lit, then the button hidden from another screen
  assert call(app, body={"on": False})[0] == 200 and FakeParams.puts == [("ObdReverseLamp", False)]


def test_never_switched_on_with_the_car_off_but_always_off(feature):
  app, _, _ = feature
  FakeParams.values["IsOnroad"] = False   # it would light the lamps at the next start
  st, body = call(app, body={"on": True})
  assert st == 409 and body["error_code"] == "obd_reverse_offroad" and FakeParams.puts == []
  FakeParams.values["ObdReverseLamp"] = True
  assert call(app, body={"on": False})[0] == 200 and FakeParams.puts == [("ObdReverseLamp", False)]


@pytest.mark.parametrize("body", [{}, {"on": 1}, {"on": "true"}, [True], {"on": None}])
def test_on_must_be_a_bool(feature, body):
  app, _, _ = feature
  assert call(app, body=body)[0] == 400 and FakeParams.puts == []


def test_bad_json_and_content_type(feature):
  app, _, _ = feature
  assert call(app, data="{", headers={"Content-Type": "application/json"})[0] == 400
  assert call(app, data='{"on": true}', headers={"Content-Type": "text/plain"})[0] == 415
  assert FakeParams.puts == []


@pytest.mark.parametrize("headers", [{"Origin": "https://evil.example.com"}, {"Sec-Fetch-Site": "cross-site"}])
def test_cross_site_writes_are_refused(feature, headers):
  app, _, _ = feature
  assert call(app, body={"on": True}, headers=headers)[0] == 403 and FakeParams.puts == []


def test_registered_with_the_server():
  root = Path(__file__).resolve().parents[1]
  src = (root / "features/__init__.py").read_text()
  assert "obd_reverse_lamp," in src and "obd_reverse_lamp.register(app)" in src


@pytest.fixture
def param_route(monkeypatch):
  import importlib.util
  from types import SimpleNamespace as NS
  root = Path(__file__).resolve().parents[4]
  name = "openpilot.selfdrive.carrot.server.features"
  package = ModuleType(name)
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, name, package)
  monkeypatch.setitem(sys.modules, name + ".system", NS(is_drive_engaged=lambda request: False))
  spec = importlib.util.spec_from_file_location(name + ".params", Path(package.__path__[0]) / "params.py")
  module = importlib.util.module_from_spec(spec)
  monkeypatch.setitem(sys.modules, spec.name, module)
  spec.loader.exec_module(module)
  writes = []
  monkeypatch.setattr(module, "set_param_value", lambda *a: writes.append(a[:2]))
  monkeypatch.setattr(module, "append_param_change", lambda *a, **k: None)
  monkeypatch.setattr(module, "get_settings_cached", lambda: (None, None, {}, None))
  monkeypatch.setattr(module, "get_param_values", lambda names, defaults=None: {n: 0 for n in names})
  return module, writes


class ParamRequest:
  host = "192.168.1.5:7000"

  def __init__(self, name, headers):
    self.body, self.headers = {"name": name, "value": 1}, headers

  async def json(self):
    return self.body


@pytest.mark.parametrize("headers", [{"Origin": "https://evil.example.com"}, {"Sec-Fetch-Site": "cross-site"}])
def test_the_settings_route_refuses_a_cross_site_obd_lamp_write(param_route, headers):
  module, writes = param_route
  for name in ("ObdReverseLamp", "ObdReverseButton", "ObdLightShow", "ObdNightMode"):
    assert asyncio.run(module.api_param_set(ParamRequest(name, headers))).status == 403
  assert writes == []


def test_the_settings_route_still_takes_same_origin_obd_writes_and_other_settings(param_route):
  module, writes = param_route
  same = {"Origin": "http://192.168.1.5:7000", "Sec-Fetch-Site": "same-origin"}
  assert asyncio.run(module.api_param_set(ParamRequest("ObdReverseLamp", same))).status == 200
  assert asyncio.run(module.api_param_set(ParamRequest("ObdReverseLamp", {}))).status == 200   # no Origin: an app
  assert writes == [("ObdReverseLamp", 1), ("ObdReverseLamp", 1)]


def test_a_value_stored_with_the_car_off_never_reaches_the_next_drive():
  keys = (Path(__file__).resolve().parents[4] / "common/params_keys.h").read_text()
  for name in ("ObdReverseLamp", "ObdLightShow"):
    assert f'{{"{name}", {{CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_ONROAD_TRANSITION, BOOL, "0"}}}}' in keys



# --- five fast flashes: POST /api/obd/reverse_lamp/blink -------------------------------------------------------------------

@pytest.fixture
def blink(monkeypatch, tmp_path):
  api = load(monkeypatch)
  FakeParams.values = {"ObdReverseButton": True, "IsOnroad": True}
  FakeParams.puts = []
  monkeypatch.setattr(api, "_params", FakeParams)
  press, status = tmp_path / "rev_blink", tmp_path / "status.json"
  status.write_text(json.dumps({"connected": True}))
  monkeypatch.setattr(api.write_press, "__defaults__", (str(press), lambda: 2345.25))
  monkeypatch.setattr(api._status, "__defaults__", (str(status),))
  return api.register, press, status


def blink_post(app, headers=None, data=None):
  async def run():
    srv = web.Application()
    app(srv)
    async with TestClient(TestServer(srv)) as client:
      if data is None:
        r = await client.post("/api/obd/reverse_lamp/blink", json={}, headers=headers)
      else:
        r = await client.post("/api/obd/reverse_lamp/blink", data=data, headers=headers)
      return r.status, await r.json()
  return asyncio.run(run())


def test_a_blink_press_is_passed_on_with_the_monotonic_time(blink):
  app, press, _ = blink
  assert blink_post(app) == (200, {"ok": True})
  assert press.read_text() == "2345.250000\n" and FakeParams.puts == []   # no setting is written


@pytest.mark.parametrize("change, code", [({"ObdReverseButton": False}, "obd_reverse_off"),
                                          ({"ObdControl": False}, "obd_reverse_off"),
                                          ({"IsOnroad": False}, "obd_reverse_offroad")])
def test_a_blink_is_refused_with_the_button_or_the_car_off(blink, change, code):
  app, press, _ = blink
  FakeParams.values.update(change)
  st, body = blink_post(app)
  assert st == 409 and body["error_code"] == code and not press.exists()


@pytest.mark.parametrize("text", [json.dumps({"connected": False}), "", "[]"])
def test_a_blink_needs_a_connected_dongle(blink, text):
  app, press, status = blink
  status.write_text(text)
  st, body = blink_post(app)
  assert st == 409 and body["error_code"] == "obd_reverse_no_dongle" and not press.exists()


@pytest.mark.parametrize("headers, data, code", [
  ({"Origin": "https://evil.example.com"}, None, 403),
  ({"Sec-Fetch-Site": "cross-site"}, None, 403),
  ({"Content-Type": "text/plain"}, "{}", 415),
])
def test_a_cross_site_or_non_json_blink_is_refused(blink, headers, data, code):
  app, press, _ = blink
  assert blink_post(app, headers, data)[0] == code and not press.exists()


def test_get_reports_a_blink_under_way(feature):
  app, status, _ = feature
  status.write_text(json.dumps({"connected": True, "reverse": True, "reverse_blink": True}))
  assert call(app, "get")[1]["blinking"] is True


def test_blink_path_matches_obd_control(monkeypatch):
  from openpilot.selfdrive.carrot import obd_control as oc
  api = load(monkeypatch)
  assert api.REV_BLINK_PATH == oc.REV_BLINK_PATH and api.STATUS_PATH == oc.STATUS_PATH


def test_remote_tunnel_may_blink_the_reverse_lamps():
  from openpilot.selfdrive.carrot.server import remote_gate
  assert "/api/obd/reverse_lamp/blink" not in remote_gate.REMOTE_BLOCKED


def test_new_lamp_keys_are_cleared_at_both_transitions_and_left_out_of_backups():
  root = Path(__file__).resolve().parents[4]
  keys = (root / "common/params_keys.h").read_text()
  line = next(l for l in keys.splitlines() if '"ObdHighBeamLamp"' in l)
  assert "CLEAR_ON_OFFROAD_TRANSITION" in line and "CLEAR_ON_ONROAD_TRANSITION" in line and "BOOL" in line
  src = (root / "selfdrive/carrot/server/services/params.py").read_text()
  assert '"ObdHighBeamLamp"' in src.split("BACKUP_EXCLUDED_PARAMS", 1)[1].split("})", 1)[0]
  pc = (root / "system/manager/process_config.py").read_text()
  assert '"ObdHighBeamLamp"' in pc and '"ObdReverseButton"' in pc
