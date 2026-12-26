import asyncio
import json
import sys
from pathlib import Path
from types import ModuleType

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.selfdrive.carrot.bluetooth import model as bt_model


class FakeParams:
  values = {}
  puts = []

  def get_bool(self, k):
    return bool(self.values.get(k, k == "ObdControl"))   # the master switch is on by default

  def put_bool(self, k, v):
    self.puts.append((k, v))
    self.values[k] = v

  def get(self, k):   # native Params: a BOOL key reads as True/False (None when it cannot be read)
    return bool(self.values.get(k))


def load(monkeypatch):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")   # not the package __init__ (BlueZ, D-Bus)
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.features import obd_turn_buttons as api
  return api


@pytest.fixture
def feature(monkeypatch, tmp_path):
  api = load(monkeypatch)
  FakeParams.values = {"ObdTurnButtons": True, "IsOnroad": True, "ObdTurnSignalHold": True}
  FakeParams.puts = []
  monkeypatch.setattr(api, "_params", FakeParams)
  status = tmp_path / "status.json"
  clock = {"t": 500.0}
  status.write_text(json.dumps({"connected": True, "mono": 499.5}))
  monkeypatch.setattr(api._status, "__defaults__", (str(status), lambda: clock["t"]))
  monkeypatch.setattr(api._press_age, "__defaults__", (lambda: clock["t"],))
  monkeypatch.setattr(api, "_press_seq", {"lane": {}, "hazard": {}})
  sent = []
  monkeypatch.setattr(api, "send_lane_change", lambda action: sent.append(action))
  changes = []
  monkeypatch.setattr(api, "append_param_change", lambda *a, **k: changes.append((a, k)))
  return api, api, status, sent, changes, clock


def lane(side, age=0.3, clock_t=500.0):
  """A press as the page sends it: its tap time on the device clock, age seconds ago."""
  return {"side": side, "press_mono": clock_t - age}


def hazard(on, age=0.3, clock_t=500.0, **extra):
  return {"on": on, "press_mono": clock_t - age, **extra}


def call(api, method, path, json_body=None, headers=None, data=None):
  app = web.Application()   # one per call: an app is bound to the event loop that first runs it
  api.register(app)

  async def run():
    async with TestClient(TestServer(app)) as client:
      kwargs = {"headers": headers}
      if data is not None:
        kwargs["data"] = data
      elif method == "POST":
        kwargs["json"] = {} if json_body is None else json_body
      r = await client.request(method, path, **kwargs)
      return r.status, await r.json()
  return asyncio.run(run())


@pytest.mark.parametrize("side, action", [("left", "laneLeft"), ("right", "laneRight")])
def test_a_lane_press_is_passed_on(feature, side, action):
  _, api, _, sent, _, _ = feature
  assert call(api, "POST", "/api/obd/lane_change", lane(side)) == (200, {"ok": True})
  assert sent == [action]


@pytest.mark.parametrize("press_mono, ok", [(500.0 - 1.4, True), (500.0 - 1.6, False), (500.0 - 30, False),
                                            (500.1, True), (500.5, False), (None, False), ("500", False),
                                            (float("nan"), False)])
def test_a_press_that_took_too_long_to_arrive_is_refused(feature, press_mono, ok):
  _, api, _, sent, _, _ = feature
  body = {"side": "left"}
  if press_mono is not None:
    body["press_mono"] = press_mono
  status, answer = call(api, "POST", "/api/obd/lane_change", body, data=json.dumps(body, allow_nan=True),
                        headers={"Content-Type": "application/json"})
  if ok:
    assert status == 200 and sent == ["laneLeft"]
  else:
    assert status == 409 and answer["error_code"] == "obd_lane_change_late" and not sent


@pytest.mark.parametrize("body", [{}, {"side": "up"}, {"side": 1}, {"side": "laneLeft"}])
def test_a_lane_press_needs_a_side(feature, body):
  _, api, _, sent, _, _ = feature
  assert call(api, "POST", "/api/obd/lane_change", body)[0] == 400 and not sent


@pytest.mark.parametrize("path", ["/api/obd/lane_change", "/api/obd/hazard"])
@pytest.mark.parametrize("headers, data, status", [
  ({"Origin": "https://evil.example.com"}, None, 403),
  ({"Sec-Fetch-Site": "cross-site"}, None, 403),
  ({"Content-Type": "text/plain"}, '{"side": "left", "on": true}', 415),
])
def test_cross_site_or_non_json_writes_are_refused(feature, path, headers, data, status):
  _, api, _, sent, _, _ = feature
  body = {"side": "left", "on": True}
  assert call(api, "POST", path, body, headers, data)[0] == status
  assert not sent and FakeParams.puts == []


@pytest.mark.parametrize("change, code", [
  ({"ObdTurnButtons": False}, "obd_turn_buttons_off"),
  ({"ObdControl": False}, "obd_turn_buttons_off"),
  ({"IsOnroad": False}, "obd_turn_offroad"),
  ({"ObdTurnSignalHold": False}, "obd_lane_change_no_hold"),
  ({"ObdHazardLamp": True}, "obd_lane_change_hazard"),
])
def test_lane_press_refusals(feature, change, code):
  _, api, _, sent, _, _ = feature
  FakeParams.values.update(change)
  status, body = call(api, "POST", "/api/obd/lane_change", lane("left"))
  assert status == 409 and body["error_code"] == code and not sent


def test_no_lane_press_while_the_dongle_flashes_the_hazards(feature):
  _, api, status, sent, _, _ = feature
  status.write_text(json.dumps({"connected": True, "mono": 499.9, "turn": "hazard"}))
  code, body = call(api, "POST", "/api/obd/lane_change", lane("right"))
  assert code == 409 and body["error_code"] == "obd_lane_change_hazard" and not sent


@pytest.mark.parametrize("status_text", [
  None,                                                 # obd_control never wrote one
  '{"connected": false, "mono": 499.5}',
  '{"connected": true, "mono": 490.0}',                 # obd_control stopped: a stale "connected" is not trusted
  '{"connected": true}',
  'not json',
])
def test_no_live_dongle_refuses_lane_and_hazard_on(feature, status_text):
  _, api, status, sent, _, _ = feature
  if status_text is None:
    status.unlink()
  else:
    status.write_text(status_text)
  for path, body in (("/api/obd/lane_change", lane("right")), ("/api/obd/hazard", hazard(True))):
    code, answer = call(api, "POST", path, body)
    assert code == 409 and answer["error_code"] == "obd_turn_no_dongle"
  assert not sent and FakeParams.puts == []


def test_hazard_switches_on_and_off_and_logs_the_change(feature):
  _, api, status, _, changes, _ = feature
  code, answer = call(api, "POST", "/api/obd/hazard", hazard(True))
  assert code == 200 and answer["on"] is True and answer["button"] is True
  assert FakeParams.puts == [("ObdHazardLamp", True)]
  assert changes[0][0] == ("ObdHazardLamp", 0, 1) and changes[0][1]["source"] == "drive_button"
  status.write_text(json.dumps({"connected": True, "mono": 499.9, "turn": "hazard", "flash": True}))
  code, answer = call(api, "GET", "/api/obd/hazard")
  assert code == 200 and answer["lit"] is False and answer["turn"] == "hazard"   # sent, but the BCM has not said yes
  status.write_text(json.dumps({"connected": True, "mono": 499.9, "turn": "hazard", "flash": True,
                                "turn_ack": "hazard", "turn_ack_mono": 499.8}))
  code, answer = call(api, "GET", "/api/obd/hazard")
  assert code == 200 and answer["lit"] is True and answer["ack"] == "hazard" and answer["flash"] is True
  code, answer = call(api, "POST", "/api/obd/hazard", {"on": False})
  assert code == 200 and answer["on"] is False and FakeParams.puts[-1] == ("ObdHazardLamp", False)
  assert len(changes) == 2


def test_hazard_on_again_logs_nothing(feature):
  _, api, _, _, changes, _ = feature
  FakeParams.values["ObdHazardLamp"] = True
  assert call(api, "POST", "/api/obd/hazard", hazard(True))[0] == 200
  assert changes == []


@pytest.mark.parametrize("change", [{"ObdTurnButtons": False}, {"IsOnroad": False}, {"ObdControl": False}])
def test_hazard_off_always_goes_through(feature, change):
  _, api, status, _, _, _ = feature
  FakeParams.values.update(change, ObdHazardLamp=True)
  status.unlink()
  code, answer = call(api, "POST", "/api/obd/hazard", {"on": False})
  assert code == 200 and answer["on"] is False and FakeParams.puts == [("ObdHazardLamp", False)]


@pytest.mark.parametrize("change, code", [({"ObdTurnButtons": False}, "obd_turn_buttons_off"),
                                          ({"IsOnroad": False}, "obd_turn_offroad")])
def test_hazard_on_refusals(feature, change, code):
  _, api, _, _, _, _ = feature
  FakeParams.values.update(change)
  status, body = call(api, "POST", "/api/obd/hazard", hazard(True))
  assert status == 409 and body["error_code"] == code and FakeParams.puts == []


@pytest.mark.parametrize("body", [{}, {"on": 1}, {"on": "true"}])
def test_hazard_needs_a_boolean(feature, body):
  _, api, _, _, _, _ = feature
  assert call(api, "POST", "/api/obd/hazard", body)[0] == 400 and FakeParams.puts == []


def test_hazard_state_reports_the_side_being_flashed(feature):
  _, api, status, _, _, _ = feature
  status.write_text(json.dumps({"connected": True, "mono": 499.9, "turn": "left", "flash": False,
                                "turn_ack": "left", "turn_ack_mono": 499.5}))
  code, answer = call(api, "GET", "/api/obd/hazard")
  assert answer["turn"] == "left" and answer["ack"] == "left" and answer["lit"] is False and answer["flash"] is False
  assert isinstance(answer["mono"], float)   # the device clock, for the page's press-time estimate
  status.write_text(json.dumps({"connected": True, "mono": 499.9, "turn": "left", "turn_ack": "right"}))
  assert call(api, "GET", "/api/obd/hazard")[1]["ack"] is None   # another side's answer is not this one's
  status.write_text(json.dumps({"connected": True, "mono": 499.9, "turn": "sideways"}))
  assert call(api, "GET", "/api/obd/hazard")[1]["turn"] is None


def test_a_sent_press_reaches_the_desire_helper_reader(monkeypatch, tmp_path):
  """The real writer and the reader DesireHelper uses: one press is read once, a late one is not."""
  api = load(monkeypatch)
  monkeypatch.setattr(bt_model, "WEB_RUNTIME", tmp_path)
  monkeypatch.setattr(api, "_writer", None)
  reader = bt_model.CommandReader("lane", root=tmp_path)
  t0 = reader.started + 1.0
  api.send_lane_change("laneLeft", now=lambda: t0)
  assert reader.read(now=t0 + 0.05) == "laneLeft"
  assert reader.read(now=t0 + 0.10) is None                 # read once
  api.send_lane_change("laneRight", now=lambda: t0 + 1.0)
  assert reader.read(now=t0 + 1.0 + bt_model.COMMAND_TTL + 0.05) is None   # too late: dropped
  api.send_lane_change("laneRight", now=lambda: t0 + 2.0)
  assert reader.read(allowed=False, now=t0 + 2.05) is None
  assert reader.read(now=t0 + 2.10) is None                  # refused once, not picked up later


def test_hazard_press_that_arrives_after_a_newer_one_is_refused(feature):
  _, api, _, _, _, _ = feature
  assert call(api, "POST", "/api/obd/hazard", {"on": False, "page": "p1", "seq": 2})[0] == 200
  code, answer = call(api, "POST", "/api/obd/hazard", hazard(True, page="p1", seq=1))   # the late ON
  assert code == 409 and answer["error_code"] == "obd_hazard_stale" and answer["on"] is False
  assert FakeParams.puts == [("ObdHazardLamp", False)]
  assert call(api, "POST", "/api/obd/hazard", hazard(True, page="p2", seq=1))[0] == 200   # another page
  assert call(api, "POST", "/api/obd/hazard", hazard(True, page="p1", seq=3))[0] == 200


def test_hazard_write_that_did_not_stick_is_an_error(feature, monkeypatch):
  _, api, _, _, changes, _ = feature
  FakeParams.values["ObdHazardLamp"] = True
  monkeypatch.setattr(FakeParams, "put_bool", lambda self, k, v: FakeParams.puts.append((k, v)))   # silently dropped
  code, answer = call(api, "POST", "/api/obd/hazard", {"on": False})
  assert code == 500 and answer["ok"] is False and changes == []


def test_lane_change_and_hazard_work_through_the_remote_tunnel():
  from openpilot.selfdrive.carrot.server import remote_gate
  assert not {"/api/obd/lane_change", "/api/obd/hazard"} & remote_gate.REMOTE_BLOCKED


def test_hazard_switch_never_comes_back_from_a_backup():
  src = (Path(__file__).resolve().parents[1] / "services" / "params.py").read_text()
  assert '"ObdHazardLamp"' in src.split("BACKUP_EXCLUDED_PARAMS", 1)[1].split("})", 1)[0]


def test_general_settings_write_cannot_switch_the_hazards_on(monkeypatch):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.features import params as api
  from openpilot.selfdrive.carrot.server.services import params, settings
  monkeypatch.setattr(params, "HAS_PARAMS", False)
  monkeypatch.setattr(params, "_mem_store", {})
  monkeypatch.setattr(settings, "settings_cache", {**settings.settings_cache,
                      "path": str(root / "selfdrive/carrot_settings.json"), "data": None})
  app = web.Application()
  api.register(app)

  async def run():
    async with TestClient(TestServer(app)) as client:
      hdr = {"Origin": str(client.make_url("/")).rstrip("/"), "Sec-Fetch-Site": "same-origin"}
      for value in (1, True, "1", "true"):
        r = await client.post("/api/param_set", json={"name": "ObdHazardLamp", "value": value}, headers=hdr)
        assert r.status == 403, value
      assert "ObdHazardLamp" not in params._mem_store
      r = await client.post("/api/param_set", json={"name": "ObdHazardLamp", "value": 0}, headers=hdr)
      assert r.status == 200   # off is fine
  asyncio.run(run())


@pytest.mark.parametrize("body, code", [({"on": True}, 409), (hazard(True, age=3.5), 409), (hazard(True, age=2.5), 200),
                                        ({"on": False}, 200)])
def test_hazard_on_needs_a_fresh_press_time_off_does_not(feature, body, code):
  _, api, _, _, _, _ = feature
  status, answer = call(api, "POST", "/api/obd/hazard", body)
  assert status == code
  if code == 409:
    assert answer["error_code"] == "obd_hazard_late" and FakeParams.puts == []


def test_an_older_lane_press_from_the_same_page_is_refused(feature):
  _, api, _, sent, _, _ = feature
  assert call(api, "POST", "/api/obd/lane_change", {**lane("right"), "page": "p", "seq": 2})[0] == 200
  code, answer = call(api, "POST", "/api/obd/lane_change", {**lane("left"), "page": "p", "seq": 1})   # tapped first
  assert code == 409 and answer["error_code"] == "obd_lane_change_stale" and sent == ["laneRight"]


def test_no_answer_is_shown_once_the_dongle_is_gone(feature):
  _, api, status, _, _, _ = feature
  status.write_text(json.dumps({"connected": False, "mono": 499.9, "turn": "hazard", "turn_ack": "hazard"}))
  answer = call(api, "GET", "/api/obd/hazard")[1]
  assert answer["ack"] is None and answer["lit"] is False and answer["connected"] is False


def test_params_without_the_new_keys_answer_instead_of_failing(feature, monkeypatch):
  _, api, _, sent, _, _ = feature
  def get_bool(self, k):
    if k in ("ObdTurnButtons", "ObdHazardLamp"):
      raise KeyError(k)
    return bool(self.values.get(k, k == "ObdControl"))
  monkeypatch.setattr(FakeParams, "get_bool", get_bool)
  code, answer = call(api, "GET", "/api/obd/hazard")
  assert code == 200 and answer["button"] is False and answer["on"] is False
  code, answer = call(api, "POST", "/api/obd/lane_change", lane("left"))
  assert code == 409 and answer["error_code"] == "obd_turn_buttons_off" and not sent


def test_hazard_write_whose_check_read_fails_is_an_error(feature, monkeypatch):
  _, api, _, _, changes, _ = feature
  FakeParams.values["ObdHazardLamp"] = True
  monkeypatch.setattr(FakeParams, "get", lambda self, k: None)   # the check read fails: not taken as "off"
  code, answer = call(api, "POST", "/api/obd/hazard", {"on": False})
  assert code == 500 and changes == []


@pytest.mark.parametrize("name", ["ObdTurnButtons", "ObdControl"])
def test_hiding_the_hazard_button_clears_the_hazard_switch(monkeypatch, name):
  from openpilot.selfdrive.carrot.server.services import params
  monkeypatch.setattr(params, "HAS_PARAMS", False)
  monkeypatch.setattr(params, "_mem_store", {"ObdHazardLamp": "1", name: "1"})
  params.set_param_value(name, 0)
  assert params._mem_store["ObdHazardLamp"] == "0"
  params.set_param_value("ObdHazardLamp", 1)
  params.set_param_value(name, 1)   # showing it again lights nothing
  assert params._mem_store["ObdHazardLamp"] == "1"


def test_a_failed_journal_write_does_not_leave_the_press_for_the_next_one(monkeypatch, tmp_path):
  monkeypatch.setattr(bt_model, "WEB_RUNTIME", tmp_path)
  writer = bt_model.CommandWriter(root=tmp_path)
  reader = bt_model.CommandReader("lane", root=tmp_path)
  t0 = reader.started + 1.0
  real = bt_model.atomic_json
  monkeypatch.setattr(bt_model, "atomic_json", lambda *a, **k: (_ for _ in ()).throw(OSError("disk")))
  with pytest.raises(OSError):
    writer.send("web", "laneLeft", t0)
  monkeypatch.setattr(bt_model, "atomic_json", real)
  writer.send("web", "laneRight", t0 + 0.15)
  assert reader.read(now=t0 + 0.2) == "laneRight"
  assert reader.read(now=t0 + 0.3) is None


def test_a_newer_lane_press_refused_for_another_reason_still_outranks_older_ones(feature):
  _, api, _, sent, _, _ = feature
  FakeParams.values["ObdHazardLamp"] = True
  code, answer = call(api, "POST", "/api/obd/lane_change", {**lane("right"), "page": "p", "seq": 2})
  assert code == 409 and answer["error_code"] == "obd_lane_change_hazard"
  FakeParams.values["ObdHazardLamp"] = False                 # the hazards go out, then the older left press lands
  code, answer = call(api, "POST", "/api/obd/lane_change", {**lane("left"), "page": "p", "seq": 1})
  assert code == 409 and answer["error_code"] == "obd_lane_change_stale" and not sent


def test_press_numbers_are_kept_by_time_not_by_page_count(feature, monkeypatch):
  _, api, _, _, _, clock = feature
  monkeypatch.setattr(api._stale_press, "__defaults__", (lambda: clock["t"],))
  assert call(api, "POST", "/api/obd/hazard", {"on": False, "page": "A", "seq": 5})[0] == 200
  for i in range(40):                                        # many other pages in between
    call(api, "POST", "/api/obd/hazard", {"on": False, "page": f"p{i}", "seq": 1})
  code, answer = call(api, "POST", "/api/obd/hazard", hazard(True, age=2.0, page="A", seq=4))
  assert code == 409 and answer["error_code"] == "obd_hazard_stale"
  clock["t"] += api.PRESS_MEMORY_S + 1                       # long after: forgotten (any ON that old is refused anyway)
  code, answer = call(api, "POST", "/api/obd/hazard", {"on": False, "page": "A", "seq": 4})
  assert code == 200, answer


def test_hazard_off_on_params_without_the_key_answers_off(feature, monkeypatch):
  _, api, _, _, _, _ = feature
  def put_bool(self, k, v):
    raise KeyError(k)
  monkeypatch.setattr(FakeParams, "put_bool", put_bool)
  monkeypatch.setattr(FakeParams, "get_bool", lambda self, k: (_ for _ in ()).throw(KeyError(k)) if k == "ObdHazardLamp"
                      else bool(self.values.get(k, k == "ObdControl")))
  code, answer = call(api, "POST", "/api/obd/hazard", {"on": False})
  assert code == 200 and answer["on"] is False
