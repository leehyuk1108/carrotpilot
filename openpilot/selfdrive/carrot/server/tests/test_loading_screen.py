import asyncio

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.selfdrive.carrot.server.features import loading_screen as screen
from openpilot.system.ui.loading.options import Options, read_profile

BASE = "/api/loading-screen"


def test_loading_screen(tmp_path, monkeypatch):
  profile = tmp_path / "config"
  lock = tmp_path / "lock"
  lock.touch()
  changes = []
  monkeypatch.setattr(screen, "LOCK", lock)
  monkeypatch.setattr(screen, "PROFILE", profile)
  monkeypatch.setattr(screen, "_parked", lambda: True)
  monkeypatch.setattr(screen, "_apply_plate", changes.append)
  monkeypatch.setattr(screen, "supported", lambda: True)

  async def run():
    app = web.Application()
    screen.register(app)
    async with TestClient(TestServer(app)) as client:
      first = await (await client.get(BASE)).json()
      assert first["settings"] == first["defaults"] == Options()._asdict()
      assert {"id": "white", "name": "HLPilot K8", "style": "lights"} in first["themes"]
      for design in first["themes"]:
        response = await client.get(BASE + "/preview/" + design["id"])
        assert response.status == 200
        assert (await response.read()).startswith(b"\x89PNG")
      assert (await client.get(BASE + "/preview/missing")).status == 404
      for legacy in ("lights", "stock"):
        assert (await client.get(BASE + "/" + legacy)).status == 200
      for opt in (Options("white"), Options("white", False, "fast", 10, False), Options()):
        assert (await client.post(BASE, json=opt._asdict())).status == 200
        assert read_profile(profile) == opt
        assert (await (await client.get(BASE)).json())["settings"] == opt._asdict()
      assert changes == ["white", "stock"]

      data = Options("white")._asdict()
      for key, val in [("speed", "x"), ("minimum", 9), ("design", 7), ("minimum", False), ("welcome", 1), ("progress", "1"), ("extra", 1)]:
        assert (await client.post(BASE, json={**data, key: val})).status == 400
      assert (await client.post(BASE, json=data, headers={"Origin": "https://other.invalid"})).status == 403
      monkeypatch.setattr(screen, "_parked", lambda: False)
      assert (await client.post(BASE, json=data)).status == 409
      assert changes == ["white", "stock"]

      def fail(*args):
        raise OSError

      monkeypatch.setattr(screen, "_parked", lambda: True)
      monkeypatch.setattr(screen, "write_text", fail)
      assert (await client.post(BASE, json=data)).status == 503
      assert changes[-2:] == ["white", "stock"]
      assert read_profile(profile) == Options()

  asyncio.run(run())
