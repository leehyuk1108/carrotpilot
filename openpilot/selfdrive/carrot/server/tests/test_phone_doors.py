import asyncio
import json
import time
from types import SimpleNamespace

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from openpilot.selfdrive.carrot.phone_doors import doors, monitor, settings
from openpilot.selfdrive.carrot.server.features import phone_doors as api

A, B, HEADSET = "AA:BB:CC:00:11:22", "AA:BB:CC:00:11:33", "AA:BB:CC:00:11:44"
URL = "/api/phone-doors"


def device(address, name, phone=True, bonded=True):
  return {"address": address, "name": name, "phone": phone, "bonded": bonded}


@pytest.fixture
def rig(tmp_path, monkeypatch):
  """시동을 켜고 P에 세운 GM 차. 보드가 등록돼 있고, 짝지은 폰이 곁에 있으며, 앱이 답한다."""
  r = SimpleNamespace(params={"CarName": api.lowcan.oc.TRAVERSE.encode(), "IsOnroad": True, "IsEngaged": False},
                      devices=[device(A, "Fold"), device(B, "Old", bonded=False), device(HEADSET, "Buds", phone=False)],
                      standing=True, reading=-4, levels=[1] * 16, asked=[], snapshots=0, radio=True, home=tmp_path / "home",
                      hlink="wayon_test", answers=["done"])
  r.home.mkdir()
  (r.home / "key").write_text("11" * 32)
  monkeypatch.setattr(api.lowcan.b1, "HOME", r.home)
  monkeypatch.setattr(api.bluetooth, "RUNTIME", tmp_path)
  monkeypatch.setattr(settings, "DIRECTORY", tmp_path / "door")
  monkeypatch.setattr(settings, "RUNTIME", tmp_path / "live")
  monkeypatch.setattr(api, "PAUSE_S", 0)
  monkeypatch.setattr(api, "standing", lambda: r.standing)

  async def sample(address, parked):
    assert parked()
    r.asked.append(("link", address))
    return r.reading() if callable(r.reading) else r.reading

  async def ask(address):
    r.asked.append(("app", address))
    return r.levels
  monkeypatch.setattr(api, "secure_sample", sample)
  monkeypatch.setattr(api.motion, "ask", ask)

  async def tell(address, command):
    r.asked.append(("doors", address, command))
    return r.answers.pop(0) if len(r.answers) > 1 else r.answers[0]
  monkeypatch.setattr(api.by_phone, "tell", tell)
  monkeypatch.setattr(api.by_phone, "key", lambda: r.hlink)
  return r


def play(rig, *steps, headers=None):
  """(작업, 내용) 차례로 → [(상태 코드, 답)]. 작업이 None이면 상태를 읽는다."""
  async def snapshot():
    rig.snapshots += 1
    if not rig.radio:
      raise ValueError("Bluetooth adapter unavailable")
    return {"devices": rig.devices}

  async def go():
    app = web.Application()
    app["params"] = SimpleNamespace(get=rig.params.get, get_bool=rig.params.get)
    app[api.bluetooth.LOCK] = asyncio.Lock()
    app[api.bluetooth.CLIENT] = SimpleNamespace(snapshot=snapshot)
    api.register(app)
    out = []
    async with TestClient(TestServer(app)) as c:
      for operation, body in steps:
        if callable(operation):
          operation()
          continue
        r = await (c.get(URL) if operation is None else c.post(f"{URL}/{operation}", json=body, headers=headers))
        out.append((r.status, await r.json() if r.content_type == "application/json" else await r.text()))
    return out
  return asyncio.run(go())


def errors(rig, *steps):
  return [answer.get("error") for _code, answer in play(rig, *steps)]


def test_register_sees_the_phone_and_its_app_first(rig):
  before, done, after = play(rig, (None, {}), ("register", {"address": A.lower()}), (None, {}))
  assert before[1] == {"ok": True, "supported": True, "started": True, "stationary": False, "doors": "board", "parked": True,
                       "address": None, "state": "unregistered"}
  assert done == (200, {"ok": True}) and rig.asked == [("link", A), ("app", A)]
  assert settings.registered() == A and settings.profile()[0] == {"near": -15, "far": -20, "thresholdRevision": 0}
  assert (after[1]["address"], after[1]["state"]) == (A, "starting")


@pytest.mark.parametrize("change,error", [
  ({"standing": False}, "ignition"), ({"params": {"CarName": b"HYUNDAI_IONIQ_5", "IsOnroad": True, "IsEngaged": False}}, "unsupported"),
  ({"radio": False}, "bluetooth"), ({"devices": []}, "expired"), ({"devices": [device(A, "Fold", bonded=False)]}, "expired"),
  ({"reading": None}, "unreachable"), ({"reading": monitor.CONNECT_NOT_READY}, "unreachable"), ({"reading": monitor.LINK_ERROR}, "insecure"),
  ({"levels": None}, "app"), ({"levels": []}, "app"),
])
def test_what_keeps_a_phone_from_being_registered(rig, change, error):
  vars(rig).update(change)
  assert errors(rig, ("register", {"address": A})) == [error] and settings.registered() is None


def test_without_a_board_the_phone_works_the_doors(rig):
  (rig.home / "key").unlink()
  before, done = play(rig, (None, {}), ("register", {"address": A}))
  assert before[1]["doors"] == "phone" and done == (200, {"ok": True}) and settings.registered() == A
  assert rig.asked == [("link", A), ("app", A), ("doors", A, api.by_phone.CHECK)]


@pytest.mark.parametrize("answers,error", [
  (["no_account"], "multipack"), (["wrong_key"], "key"), (["no_key"], "key"), (["no_app"], "oldApp"), (["not_sent"], "app"),
  (["unreachable"], "app"), (["unknown"], "app"), (["unreachable", "unknown", "done"], None),
])
def test_a_phone_that_cannot_work_the_doors_is_not_taken(rig, answers, error):
  (rig.home / "key").unlink()
  rig.answers = answers
  assert errors(rig, ("register", {"address": A})) == [error] and (settings.registered() is None) == (error is not None)


def test_no_board_and_no_key_no_phone(rig):
  (rig.home / "key").unlink()
  rig.hlink = None
  assert play(rig, (None, {}))[0][1]["doors"] is None
  assert errors(rig, ("register", {"address": A})) == ["board"] and rig.asked == []


def test_the_doors_that_were_proved_are_the_ones_that_count(rig):
  def reading():
    (rig.home / "key").unlink()
    return -4
  rig.reading = reading
  assert errors(rig, ("register", {"address": A})) == ["changed"] and settings.registered() is None


def test_a_phone_that_answers_late_is_waited_for(rig):
  readings = iter([monitor.CONNECT_NOT_READY, None, -9])
  rig.reading = lambda: next(readings)
  assert play(rig, ("register", {"address": A}))[0][0] == 200 and settings.registered() == A


def test_leaving_p_during_the_check_ends_it(rig):
  def reading():
    rig.standing = False
    return -4
  rig.reading = reading
  assert errors(rig, ("register", {"address": A})) == ["changed"] and settings.registered() is None


def test_another_phone_takes_over_only_when_it_has_proved_itself(rig):
  new = "AA:BB:CC:00:11:55"
  rig.devices.append(device(new, "New"))
  settings.register(A)
  rig.levels = None
  assert errors(rig, ("register", {"address": new})) == ["app"] and settings.registered() == A
  rig.levels, rig.standing = [1] * 16, False
  assert errors(rig, ("register", {"address": new})) == ["ignition"] and settings.registered() == A
  rig.standing = True
  assert errors(rig, ("register", {"address": new})) == [None] and settings.registered() == new


def test_the_phone_that_is_registered_keeps_its_sensitivity(rig):
  settings.register(A)
  settings.set_sensitivity(4)
  rig.standing = False   # 이미 그 폰이면 할 일이 없으니 시동도 묻지 않는다
  assert errors(rig, ("register", {"address": A})) == [None] and settings.sensitivity() == 4 and rig.asked == []


def test_a_phone_forgotten_meanwhile_is_not_replaced(rig):
  rig.devices.append(device("AA:BB:CC:00:11:55", "New"))
  settings.register(A)
  rig.reading = lambda: settings.forget() or -4
  assert errors(rig, ("register", {"address": "AA:BB:CC:00:11:55"})) == ["changed"] and settings.registered() is None


def test_forgetting_works_at_any_time(rig):
  settings.register(A)
  rig.standing, rig.radio, rig.params["CarName"] = False, False, None
  assert play(rig, ("forget", {})) == [(200, {"ok": True})] and settings.registered() is None


def test_other_sites_and_bad_requests_are_turned_away(rig):
  assert play(rig, ("register", {"address": A}), headers={"Origin": "http://evil.example"})[0][0] == 403
  assert play(rig, ("register", {"address": A}), headers={"Sec-Fetch-Site": "cross-site"})[0][0] == 403
  bad = ({}, {"address": "x"}, [], {"address": A, "x": "y" * 2000})
  assert [a[0] for a in play(rig, *(("register", body) for body in bad))] == [400] * 4
  assert play(rig, ("open", {}))[0][0] == 404
  assert settings.registered() is None


def test_state_follows_the_live_signal(rig):
  settings.register(A)

  def told(status):
    return lambda: settings.publish(0, None, status)
  out = play(rig, *[s for status in ("received", "not_seen", "park_required", "link_error") for s in ((told(status), 0), (None, {}))])
  assert [a[1]["state"] for a in out] == ["near", "away", "driving", "starting"]
  assert rig.snapshots == 0   # 화면이 1초마다 읽으므로 블루투스에는 묻지 않는다


def test_it_is_reachable_through_the_remote_tunnel():
  # 사용자가 고른 것(2026-12-26). 등록은 원격에서도 시동을 켜고 P에 세워 둔 동안에만 되고, 그 폰이 곁에서 답해야 한다.
  from openpilot.selfdrive.carrot.server import remote_gate
  assert not [r for r in remote_gate.REMOTE_BLOCKED if "phone-doors" in r]


def test_standing_is_the_managers_word(rig, tmp_path, monkeypatch):
  monkeypatch.setattr(monitor, "STANDING_STATE", tmp_path / "parked.json")
  monkeypatch.setattr(api, "standing", monitor.standing)
  assert errors(rig, ("register", {"address": A})) == ["ignition"]
  (tmp_path / "parked.json").write_text(json.dumps({"t": time.monotonic(), "parked": True}))
  assert errors(rig, ("register", {"address": A})) == [None]
  assert doors.PRIVATE_DIR == monitor.PRIVATE_DIR


def test_unpairing_the_phone_takes_its_key_away(rig, monkeypatch, tmp_path):
  bt = api.bluetooth
  monkeypatch.setattr(bt, "CONFIG_PATH", tmp_path / "config.json")
  monkeypatch.setattr(bt, "config", lambda: {"devices": {}})
  bt.atomic_json(tmp_path / "status.json", {"time": time.monotonic(), "stationary": True})
  gone = []

  async def action(mac, operation):
    gone.append((mac, operation))

  async def go(mac, operation):
    app = web.Application()
    app[bt.LOCK] = asyncio.Lock()
    app[bt.CLIENT] = SimpleNamespace(device_action=action)
    app.router.add_post("/bt/{operation}", bt.mutate)
    async with TestClient(TestServer(app)) as c:
      assert (await c.post(f"/bt/{operation}", json={"address": mac})).status == 200
  settings.register(A)
  for mac, operation, left in ((B, "forget", A), (A, "disconnect", A), (A, "forget", None)):
    asyncio.run(go(mac, operation))
    assert settings.registered() == left
  assert len(gone) == 3
