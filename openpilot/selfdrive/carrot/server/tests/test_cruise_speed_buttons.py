import asyncio
import itertools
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

  def get_bool(self, k):
    return bool(self.values.get(k))


def load(monkeypatch):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")   # not the package __init__ (BlueZ, D-Bus)
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.features import cruise_speed_buttons as api
  from openpilot.selfdrive.carrot.server.features import obd_turn_buttons as shared
  return api, shared


@pytest.fixture
def feature(monkeypatch):
  api, shared = load(monkeypatch)
  FakeParams.values = {"IsOnroad": True}
  monkeypatch.setattr(api, "_params", FakeParams)
  clock = {"t": 500.0}
  monkeypatch.setattr(shared._press_age, "__defaults__", (lambda: clock["t"],))
  monkeypatch.setattr(shared, "_press_seq", {"lane": {}, "hazard": {}, "speed": {}})
  monkeypatch.setattr(api, "_started", 0.0)   # the server started long before these presses
  sent, pressed, shown = [], [], []
  monkeypatch.setattr(api, "send_speed_step",
                      lambda action, press, seen=None: (sent.append(action), pressed.append(press), shown.append(seen)))
  api.pressed, api.shown = pressed, shown
  return api, sent, clock


_seq = itertools.count(1)


def step(direction, age=0.3, clock_t=500.0, **extra):
  """A press as the page sends it: its tap time on the device clock, age seconds ago, numbered on its page."""
  return {"dir": direction, "press_mono": clock_t - age, "page": "pg", "seq": next(_seq), **extra}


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


@pytest.mark.parametrize("direction, action", [("up", "speedUp5"), ("down", "speedDown5")])
def test_a_step_press_is_passed_on(feature, direction, action):
  api, sent, _ = feature
  assert call(api, "POST", "/api/cruise/speed_step", step(direction, age=0.25)) == (200, {"ok": True})
  assert sent == [action] and api.pressed == [pytest.approx(499.75)]   # with its tap time, for the engagement check


@pytest.mark.parametrize("value, passed", [(83, 83.0), (83.4, 83.4), (None, None), ("83", None), (True, None),
                                           (0, None), (250, None), (float("nan"), None)])
def test_the_shown_set_speed_goes_along_when_it_is_a_usable_number(feature, value, passed):
  # Codex review 2026-12-16 round 3 A-3: the car never steps from a value raised since the tap
  api, sent, _ = feature
  body = step("down")
  if value is not None:
    body["shown"] = value
  data = None
  if isinstance(value, float) and value != value:
    import json
    data, body = json.dumps(body).replace('"shown": NaN', '"shown": NaN'), None
  status = call(api, "POST", "/api/cruise/speed_step", body, data=data,
                headers={"Content-Type": "application/json"} if data else None)[0]
  assert status == 200 and api.shown == [passed]


@pytest.mark.parametrize("body", [{}, {"dir": "left"}, {"dir": 5}, {"dir": "speedUp5"}, {"dir": "UP"}, {"dir": []},
                                  {"dir": {}}, {"dir": ["up"]}])
def test_a_step_press_needs_a_direction(feature, body):
  api, sent, _ = feature
  assert call(api, "POST", "/api/cruise/speed_step", {**step("up"), **body} if body else body)[0] == 400 and not sent


@pytest.mark.parametrize("numbering", [{"page": None}, {"seq": None}, {"page": ""}, {"page": "p" * 65}, {"page": 5},
                                       {"seq": 1.0}, {"seq": True}, {"seq": 0}, {"seq": -3}, {"seq": "4"}])
def test_a_step_press_needs_its_page_and_number(feature, numbering):
  api, sent, _ = feature
  body = step("up")
  for k, v in numbering.items():
    if v is None:
      del body[k]
    else:
      body[k] = v
  assert call(api, "POST", "/api/cruise/speed_step", body)[0] == 400 and not sent


def test_a_resent_press_is_taken_once(feature):
  api, sent, _ = feature
  body = step("up")
  assert call(api, "POST", "/api/cruise/speed_step", body)[0] == 200
  status, answer = call(api, "POST", "/api/cruise/speed_step", body)
  assert status == 409 and answer["error_code"] == "cruise_step_stale" and sent == ["speedUp5"]


def test_a_press_made_before_this_server_started_is_refused(feature, monkeypatch):
  # a retry of a press the previous server may already have passed on (the page and number records went with it)
  api, sent, _ = feature
  monkeypatch.setattr(api, "_started", 499.9)
  status, answer = call(api, "POST", "/api/cruise/speed_step", step("up", age=0.3))
  assert status == 409 and answer["error_code"] == "cruise_step_late" and not sent
  assert call(api, "POST", "/api/cruise/speed_step", step("up", age=0.05))[0] == 200


@pytest.mark.parametrize("press_mono, ok", [(500.0 - 1.4, True), (500.0 - 1.6, False), (500.0 - 30, False),
                                            (500.1, True), (500.5, False), (None, False), ("500", False),
                                            (float("nan"), False), (True, False), (10 ** 400, False)])
def test_a_press_that_took_too_long_to_arrive_is_refused(feature, press_mono, ok):
  api, sent, _ = feature
  body = {"dir": "up", "page": "pg", "seq": next(_seq)}
  if press_mono is not None:
    body["press_mono"] = press_mono
  status, answer = call(api, "POST", "/api/cruise/speed_step", body, data=json.dumps(body, allow_nan=True),
                        headers={"Content-Type": "application/json"})
  if ok:
    assert status == 200 and sent == ["speedUp5"]
  else:
    assert status == 409 and answer["error_code"] == "cruise_step_late" and not sent


def test_no_step_while_the_car_is_off(feature):
  api, sent, _ = feature
  FakeParams.values["IsOnroad"] = False
  status, answer = call(api, "POST", "/api/cruise/speed_step", step("up"))
  assert status == 409 and answer["error_code"] == "cruise_step_offroad" and not sent


@pytest.mark.parametrize("headers, data, status", [
  ({"Origin": "https://evil.example.com"}, None, 403),
  ({"Sec-Fetch-Site": "cross-site"}, None, 403),
  ({"Content-Type": "text/plain"}, '{"dir": "up"}', 415),
])
def test_cross_site_or_non_json_presses_are_refused(feature, headers, data, status):
  api, sent, _ = feature
  assert call(api, "POST", "/api/cruise/speed_step", step("up"), headers, data)[0] == status
  assert not sent


def test_an_older_press_from_the_same_page_is_refused_even_after_a_refused_newer_one(feature):
  api, sent, _ = feature
  assert call(api, "POST", "/api/cruise/speed_step", step("down", page="p", seq=2))[0] == 200
  code, answer = call(api, "POST", "/api/cruise/speed_step", step("up", page="p", seq=1))   # tapped first, came late
  assert code == 409 and answer["error_code"] == "cruise_step_stale" and sent == ["speedDown5"]
  assert call(api, "POST", "/api/cruise/speed_step", step("up", age=5, page="p", seq=3))[0] == 409   # too late ...
  assert call(api, "POST", "/api/cruise/speed_step", step("up", page="p", seq=3))[1]["error_code"] == "cruise_step_stale"
  assert call(api, "POST", "/api/cruise/speed_step", step("up", page="q", seq=1))[0] == 200   # another page
  assert sent == ["speedDown5", "speedUp5"]


def test_the_clock_answer_is_the_device_monotonic_time(feature, monkeypatch):
  api, _, _ = feature
  monkeypatch.setattr(api.time, "monotonic", lambda: 1234.5)
  assert call(api, "GET", "/api/cruise/speed_step") == (200, {"ok": True, "mono": 1234.5})


def test_a_sent_press_reaches_the_cruise_reader_once(monkeypatch, tmp_path):
  """The real writer and the reader VCruiseCarrot uses: one press is taken once with its tap time, a late one is not,
  and neither the Bluetooth remote's cruise reader nor DesireHelper's lane reader ever sees it."""
  api, _ = load(monkeypatch)
  monkeypatch.setattr(bt_model, "WEB_RUNTIME", tmp_path)
  monkeypatch.setattr(api, "_writer", None)
  reader = bt_model.CommandReader("speed", root=tmp_path, actions=bt_model.WEB_SPEED_ACTIONS)
  others = [bt_model.CommandReader(channel, root=tmp_path) for channel in ("cruise", "lane")]
  t0 = reader.started + 1.0
  api.send_speed_step("speedUp5", t0 - 0.2, now=lambda: t0)
  assert all(r.read(now=t0 + 0.05) is None for r in others)
  taken = reader.take(now=t0 + 0.05)
  assert [(m["action"], m["pressed"]) for m in taken] == [("speedUp5", t0 - 0.2)]
  assert reader.take(now=t0 + 0.10) == []                    # taken once
  api.send_speed_step("speedDown5", t0 + 0.9, now=lambda: t0 + 1.0)
  api.send_speed_step("speedDown5", t0 + 0.9, now=lambda: t0 + 1.01)
  assert [m["action"] for m in reader.take(now=t0 + 1.05)] == ["speedDown5", "speedDown5"]   # two taps, two steps
  api.send_speed_step("speedUp5", t0 + 2.0, now=lambda: t0 + 2.0)
  assert reader.take(now=t0 + 2.0 + bt_model.COMMAND_TTL + 0.05) == []   # too late: dropped
  api.send_speed_step("speedUp5", t0 + 3.0, now=lambda: t0 + 3.0)
  assert reader.take(allowed=False, now=t0 + 3.05) == []
  assert reader.take(now=t0 + 3.10) == []                    # refused once, not picked up later


def test_the_journal_takes_only_set_speed_actions_on_its_channel(tmp_path):
  writer = bt_model.CommandWriter(tmp_path)
  for action in ("accelCruise", "laneLeft", "speedUp", ""):
    with pytest.raises(ValueError):
      writer.speed("web", action, 1.0, 1.0)
  assert not (tmp_path / "speed.json").exists()
  plain = bt_model.CommandReader("speed", root=tmp_path)   # a reader left on the Bluetooth actions takes none of them
  writer.speed("web", "speedUp5", plain.started + 1.0, plain.started + 1.0)
  assert plain.read(now=plain.started + 1.05) is None


def test_steps_work_through_the_remote_tunnel():
  from openpilot.selfdrive.carrot.server import remote_gate
  assert "/api/cruise/speed_step" not in remote_gate.REMOTE_BLOCKED
