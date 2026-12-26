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
  from openpilot.selfdrive.carrot.server.features import obd_high_beam as api
  return api


@pytest.fixture
def feature(monkeypatch, tmp_path):
  api = load(monkeypatch)
  FakeParams.values = {"ObdHighBeamButton": True, "IsOnroad": True}
  monkeypatch.setattr(api, "_params", FakeParams)
  beam, status = tmp_path / "beam", tmp_path / "status.json"
  status.write_text(json.dumps({"connected": True}))
  monkeypatch.setattr(api, "BEAM_PATH", str(beam))
  monkeypatch.setattr(api, "STATUS_PATH", str(status))
  monkeypatch.setattr(api.write_press, "__defaults__", (str(beam), lambda: 1234.5))
  monkeypatch.setattr(api._status, "__defaults__", (str(status),))
  app = web.Application()
  api.register(app)
  return app, beam, status


def post(app, headers=None, data=None):
  async def run():
    async with TestClient(TestServer(app)) as client:
      if data is None:
        r = await client.post("/api/obd/high_beam", json={}, headers=headers)
      else:
        r = await client.post("/api/obd/high_beam", data=data, headers=headers)
      return r.status, await r.json()
  return asyncio.run(run())


def test_a_press_is_passed_on_with_the_monotonic_time(feature):
  app, beam, _ = feature
  assert post(app) == (200, {"ok": True})
  assert beam.read_text() == "1234.500000\n"


@pytest.mark.parametrize("headers, data, status", [
  ({"Origin": "https://evil.example.com"}, None, 403),
  ({"Sec-Fetch-Site": "cross-site"}, None, 403),
  ({"Content-Type": "text/plain"}, "{}", 415),
])
def test_cross_site_or_non_json_writes_are_refused(feature, headers, data, status):
  app, beam, _ = feature
  assert post(app, headers, data)[0] == status and not beam.exists()


def test_same_origin_page_press_passes(feature):
  async def run():
    async with TestClient(TestServer(app)) as client:
      origin = str(client.make_url("/")).rstrip("/")
      r = await client.post("/api/obd/high_beam", json={}, headers={"Origin": origin, "Sec-Fetch-Site": "same-origin"})
      return r.status
  app, beam, _ = feature
  assert asyncio.run(run()) == 200 and beam.exists()


@pytest.mark.parametrize("change, code", [({"ObdHighBeamButton": False}, "obd_high_beam_off"),
                                          ({"ObdControl": False}, "obd_high_beam_off"),
                                          ({"IsOnroad": False}, "obd_high_beam_offroad")])
def test_refused_when_the_button_or_the_car_is_off(feature, change, code):
  app, beam, _ = feature
  FakeParams.values.update(change)
  status, body = post(app)
  assert status == 409 and body["error_code"] == code and not beam.exists()


@pytest.mark.parametrize("text", [json.dumps({"connected": False}), "", "not json", "[]"])
def test_refused_without_a_connected_dongle(feature, text):
  app, beam, status_path = feature
  status_path.write_text(text)
  status, body = post(app)
  assert status == 409 and body["error_code"] == "obd_high_beam_no_dongle" and not beam.exists()


def test_paths_match_obd_control(monkeypatch):
  from openpilot.selfdrive.carrot import obd_control as oc
  api = load(monkeypatch)
  assert api.BEAM_PATH == oc.BEAM_PATH and api.STATUS_PATH == oc.STATUS_PATH


def test_remote_tunnel_may_press_and_turn_it_on():
  from openpilot.selfdrive.carrot.server import remote_gate
  assert "/api/obd/high_beam" not in remote_gate.REMOTE_BLOCKED   # session + exact Origin



# --- the held high beam: GET/POST /api/obd/high_beam/lamp ------------------------------------------------------------------

@pytest.fixture
def lamp(monkeypatch, tmp_path):
  api = load(monkeypatch)
  FakeParams.values = {"ObdHighBeamButton": True, "IsOnroad": True, "ObdHighBeamLamp": False}
  FakeParams.puts = []
  monkeypatch.setattr(api, "_params", FakeParams)
  changes = []
  monkeypatch.setattr(api, "append_param_change", lambda *a, **k: changes.append((a, k)))
  monkeypatch.setattr(api, "_engaged", lambda request: False)
  status = tmp_path / "status.json"
  status.write_text(json.dumps({"connected": True}))
  monkeypatch.setattr(api._status, "__defaults__", (str(status),))
  monkeypatch.setattr(api, "HB_LAMP_PATH", str(tmp_path / "hb_lamp"))
  monkeypatch.setattr(api.write_press, "__defaults__", (str(tmp_path / "beam"), lambda: 3456.5))
  return api.register, status, changes


def lamp_call(register, method="post", body=None, headers=None, data=None):
  async def run():
    srv = web.Application()   # one per call: an aiohttp app is bound to the loop it first ran on
    register(srv)
    async with TestClient(TestServer(srv)) as client:
      if method == "get":
        r = await client.get("/api/obd/high_beam/lamp", headers=headers)
      elif data is not None:
        r = await client.post("/api/obd/high_beam/lamp", data=data, headers=headers)
      else:
        r = await client.post("/api/obd/high_beam/lamp", json=body, headers=headers)
      return r.status, await r.json()
  return asyncio.run(run())


def test_lamp_get_answers_the_state(lamp):
  register, status, _ = lamp
  assert lamp_call(register, "get") == (200, {"ok": True, "button": True, "on": False, "lit": False, "blinking": False,
                                              "connected": True})
  FakeParams.values["ObdHighBeamLamp"] = True
  status.write_text(json.dumps({"connected": True, "high_beam": True, "beam": True}))
  body = lamp_call(register, "get")[1]
  assert body["on"] is True and body["lit"] is True and body["blinking"] is True


def test_lamp_get_hides_the_buttons_while_the_master_switch_is_off(lamp):
  register, _, _ = lamp
  FakeParams.values["ObdControl"] = False
  assert lamp_call(register, "get")[1]["button"] is False


def test_lamp_press_switches_the_setting_and_logs_it(lamp):
  register, _, changes = lamp
  st, body = lamp_call(register, body={"on": True})
  assert st == 200 and body["on"] is True and FakeParams.puts == [("ObdHighBeamLamp", True)]
  assert changes == [(("ObdHighBeamLamp", 0, 1), {"source": "drive_button", "engaged": False})]
  assert lamp_call(register, body={"on": True})[0] == 200 and len(changes) == 1   # the same state is not logged again
  st, body = lamp_call(register, body={"on": False})
  assert st == 200 and body["on"] is False and len(changes) == 2


@pytest.mark.parametrize("change, code", [({"ObdHighBeamButton": False}, "obd_high_beam_off"),
                                          ({"ObdControl": False}, "obd_high_beam_off"),
                                          ({"IsOnroad": False}, "obd_high_beam_offroad")])
def test_lamp_on_is_refused_with_the_button_or_the_car_off_but_off_goes_through(lamp, change, code):
  register, _, _ = lamp
  FakeParams.values.update(change)
  st, body = lamp_call(register, body={"on": True})
  assert st == 409 and body["error_code"] == code and FakeParams.puts == []
  FakeParams.values["ObdHighBeamLamp"] = True
  assert lamp_call(register, body={"on": False})[0] == 200 and FakeParams.puts == [("ObdHighBeamLamp", False)]


@pytest.mark.parametrize("body", [{}, {"on": 1}, {"on": "true"}, [True], {"on": None}])
def test_lamp_on_must_be_a_bool(lamp, body):
  register, _, _ = lamp
  assert lamp_call(register, body=body)[0] == 400 and FakeParams.puts == []


@pytest.mark.parametrize("headers, data, code", [
  ({"Origin": "https://evil.example.com"}, None, 403),
  ({"Sec-Fetch-Site": "cross-site"}, None, 403),
  ({"Content-Type": "text/plain"}, '{"on": true}', 415),
  ({"Content-Type": "application/json"}, "{", 400),
])
def test_lamp_bad_writes_are_refused(lamp, headers, data, code):
  register, _, _ = lamp
  st = lamp_call(register, body={"on": True} if data is None else None, headers=headers, data=data)[0]
  assert st == code and FakeParams.puts == []


def test_remote_tunnel_may_switch_the_held_high_beam():
  from openpilot.selfdrive.carrot.server import remote_gate
  assert "/api/obd/high_beam/lamp" not in remote_gate.REMOTE_BLOCKED


def test_lamp_on_needs_a_connected_dongle_but_off_goes_through(lamp, tmp_path):
  register, status, _ = lamp
  status.write_text(json.dumps({"connected": False}))
  st, body = lamp_call(register, body={"on": True})
  assert st == 409 and body["error_code"] == "obd_high_beam_no_dongle" and FakeParams.puts == []
  FakeParams.values["ObdHighBeamLamp"] = True
  assert lamp_call(register, body={"on": False})[0] == 200 and FakeParams.puts == [("ObdHighBeamLamp", False)]
  assert not (tmp_path / "hb_lamp").exists()


def test_every_lamp_switch_on_leaves_its_time_for_obd_control(lamp, tmp_path):
  register, _, _ = lamp
  assert lamp_call(register, body={"on": True})[0] == 200
  assert (tmp_path / "hb_lamp").read_text() == "3456.500000\n"
  (tmp_path / "hb_lamp").unlink()
  assert lamp_call(register, body={"on": True})[0] == 200 and (tmp_path / "hb_lamp").exists()   # also when already on


def test_lamp_path_matches_obd_control(monkeypatch):
  from openpilot.selfdrive.carrot import obd_control as oc
  api = load(monkeypatch)
  assert api.HB_LAMP_PATH == oc.HB_LAMP_PATH
