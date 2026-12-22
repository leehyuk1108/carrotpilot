import asyncio
import json
import shutil
import stat
import tempfile
import time
from types import SimpleNamespace

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from openpilot.selfdrive.carrot.server.features import lowcan as api

b1, bt = api.b1, api.bluetooth
A, B = "02:00:00:00:00:01", "02:00:00:00:00:02"
URL = "/api/lowcan/board"
OLD, NEW = b"o" * 32, b"n" * 32


class World:
  """보드 한 대와 콤마의 블루투스 흉내."""
  def __init__(self):
    self.known, self.window, self.firmware, self.reachable, self.enrolled = {OLD}, False, "tx15-20261223", True, 0

  def board(self, key, on_status=None, on_state=None, stream=True, address=None):
    world = self

    class Fake:
      async def look(self, seconds):
        return [{"address": A, "name": "Carrot-B1", "rssi": -50}]

      async def run(self):
        assert address == A and stream is False
        if not world.reachable:
          on_state("retry: ConnectionError")
        elif key in world.known:
          on_state("connected")
          on_status(SimpleNamespace(firmware=world.firmware))
        else:
          on_state("wrong key")
        await asyncio.sleep(60)

      async def enroll(self):
        assert address == A
        world.enrolled += 1
        if world.window:
          world.known.add(NEW)
        return NEW
    return Fake()


@pytest.fixture
def rig(tmp_path, monkeypatch):
  world = World()
  monkeypatch.setattr(b1, "HOME", tmp_path / "home")
  monkeypatch.setattr(b1, "STATUS", str(tmp_path / "status.json"))
  monkeypatch.setattr(api, "SOCKET", str(tmp_path / "s"))
  monkeypatch.setattr(api, "Board", world.board)
  monkeypatch.setattr(api, "ANSWER_S", 0.2)
  monkeypatch.setattr(bt, "RUNTIME", tmp_path)
  world.params = {"CarName": api.oc.TRAVERSE.encode(), "IsOnroad": False, "IsEngaged": False}
  world.home, world.tmp = b1.HOME, tmp_path
  return world


def serve(rig):
  app = web.Application()
  app["params"] = SimpleNamespace(get=rig.params.get, get_bool=rig.params.get)
  app[bt.LOCK] = asyncio.Lock()
  api.register(app)
  return TestClient(TestServer(app))


def play(rig, *steps):
  """(작업, 내용) 차례로 → [(상태 코드, 답)]. 작업이 None이면 상태를 읽는다."""
  async def go():
    out = []
    async with serve(rig) as c:
      for operation, body in steps:
        r = await (c.get(URL) if operation is None else c.post(f"{URL}/{operation}", json=body))
        out.append((r.status, await r.json()))
    return out
  return asyncio.run(go())


CONNECT = [("scan", {}), ("register", {"address": A})]


def test_a_new_board_is_registered_only_after_it_answers_with_the_key(rig):
  rig.window = True
  before, found, done, after = play(rig, (None, None), *CONNECT, (None, None))
  assert before[1]["state"] == "unregistered" and not before[1]["registered"]
  assert found[1]["devices"] == [{"address": A, "name": "Carrot-B1", "rssi": -50}]
  assert done == (200, {"ok": True, "firmware": "tx15-20261223", "old": False})
  key = rig.home / "key"
  assert key.read_text() == NEW.hex() and stat.S_IMODE(key.stat().st_mode) == 0o600
  assert b1.saved_address(rig.home) == A and after[1]["registered"] and after[1]["state"] == "starting" and after[1]["address"] == A
  assert NEW.hex() not in json.dumps([before, found, done, after])   # 키는 화면으로 나가지 않는다
  assert b1.Lock(rig.home).take()                                    # 자리를 돌려줬다


def test_a_board_of_someone_else_is_not_saved(rig):
  _, done = play(rig, *CONNECT)
  assert done == (409, {"ok": False, "error": "closed"}) and not (rig.home / "key").exists()


def test_a_silent_board_is_not_saved(rig):
  rig.reachable, rig.window = False, True
  assert play(rig, *CONNECT)[1] == (409, {"ok": False, "error": "unreachable"}) and not (rig.home / "key").exists()
  # 보드는 새 키로 바뀌었지만 확인을 놓쳤다. 다음 번에는 등록 창이 닫혀 있어도 그 키로 붙는다
  rig.reachable, rig.window = True, False
  assert play(rig, *CONNECT)[1][0] == 200 and rig.enrolled == 1 and (rig.home / "key").read_text() == NEW.hex()


def test_forget_then_connect_again_without_the_window(rig):
  api.save_key(OLD)
  forgot, state, _, again = play(rig, ("forget", {}), (None, None), *CONNECT)
  assert forgot[0] == 200 and state[1]["state"] == "unregistered" and again[0] == 200
  assert rig.enrolled == 0 and (rig.home / "key").read_text() == OLD.hex()


def test_old_firmware_is_told(rig):
  rig.window, rig.firmware = True, "tx12-20261222"
  assert play(rig, *CONNECT)[1][1]["old"] is True


def test_only_a_board_just_found(rig):
  rig.window = True
  assert play(rig, ("register", {"address": A}))[0] == (409, {"ok": False, "error": "expired"})
  assert play(rig, ("scan", {}), ("register", {"address": B}))[1][1]["error"] == "expired"
  assert play(rig, ("scan", {}), ("register", {"address": 3}))[1][1]["error"] == "expired"


def test_registered_board_is_not_replaced_and_missing_one_is_not_forgotten(rig):
  assert play(rig, ("forget", {}))[0][1]["error"] == "changed"
  api.save_key(OLD)
  assert [a[1]["error"] for a in play(rig, *CONNECT)] == ["changed", "changed"]


def test_not_on_other_brands_and_not_while_moving(rig):
  api.save_key(OLD)
  rig.params["IsOnroad"] = True   # 달리는 중이거나 모르는 상태
  assert play(rig, ("forget", {}))[0][1]["error"] == "stationary" and api.saved_key() == OLD
  rig.params.update(IsOnroad=False, CarName=b"HYUNDAI_SONATA")
  assert play(rig, (None, None))[0][1]["state"] == "unsupported"
  assert {a[1]["error"] for a in play(rig, ("scan", {}), ("forget", {}), ("signal", {"side": "left"}))} == {"unsupported"}


@pytest.mark.parametrize("told, age, state", [
  ("connected", 1, "connected"), ("connected", 9, "starting"), ("searching", 1, "searching"), ("resting", 200, "resting"),
  ("resting", 400, "starting"), ("wrong key", 60, "wrong_key"), ("old firmware", 60, "old_firmware"), ("뭔가", 1, "starting")])
def test_state(rig, told, age, state):
  api.save_key(OLD)
  with open(b1.STATUS, "w") as f:
    json.dump({"mono": time.monotonic() - age, "state": told, "firmware": "tx15-20261223", "address": A}, f)
  answer = play(rig, (None, None))[0][1]
  assert answer["state"] == state and answer["firmware"] == (None if state == "starting" else "tx15-20261223")


@pytest.mark.parametrize("says, answer", [("ok", (200, {"ok": True})), ("ignition", (409, {"ok": False, "error": "ignition"})), ("moving", (409, {"ok": False, "error": "moving"})),
                                          ("failed", (409, {"ok": False, "error": "failed"})), (None, (409, {"ok": False, "error": "offline"}))])
def test_cluster_test_goes_to_the_program_that_holds_the_board(rig, monkeypatch, says, answer):
  api.save_key(OLD)
  short = tempfile.mkdtemp(dir="/tmp")   # 유닉스 소켓 경로는 짧아야 한다
  monkeypatch.setattr(api, "SOCKET", short + "/s")
  heard = []

  async def go():
    async def client(reader, writer):
      heard.append(json.loads(await reader.readline()))
      writer.write((json.dumps({"answer": says}) + "\n").encode())
      writer.close()
    server = await asyncio.start_unix_server(client, api.SOCKET) if says else None
    async with serve(rig) as c:
      r = await c.post(URL + "/signal", json={"side": "hazard", "command": "DOOR_UNLOCK"})
      got = r.status, await r.json()
    if server:
      server.close()
    return got
  try:
    assert asyncio.run(go()) == answer
  finally:
    shutil.rmtree(short)
  assert heard == ([{"ask": "signal", "side": "hazard"}] if says else [])   # 다른 것은 넘기지 않는다


def test_another_site_cannot_post(rig):
  async def go():
    async with serve(rig) as c:
      return [(await c.post(URL + "/scan", json={}, headers={"Origin": "http://evil.example"})).status,
              (await c.post(URL + "/scan", data="{}")).status, (await c.post(URL + "/unlock", json={})).status]
  assert asyncio.run(go()) == [403, 415, 404]
