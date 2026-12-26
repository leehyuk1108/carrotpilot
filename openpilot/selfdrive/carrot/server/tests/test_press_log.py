import asyncio

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.selfdrive.carrot.server import press_log


def run(handler, path, body, monkeypatch, remote=False, mono=100.0):
  monkeypatch.setattr(press_log.time, "monotonic", lambda: mono)
  monkeypatch.setattr(press_log.remote_gate, "is_remote", lambda request: remote)
  app = web.Application(middlewares=[press_log.press_log_mw])
  app.router.add_post(path, handler)
  app.router.add_post("/api/other", handler)

  async def go():
    async with TestClient(TestServer(app)) as client:
      r = await client.post(path, json=body)
      return r.status
  return asyncio.run(go())


async def refused(request):
  await request.json()
  return web.json_response({"ok": False, "error_code": "obd_lane_change_late"}, status=409)


async def taken(request):
  await request.json()
  return web.json_response({"ok": True})


async def broken(request):
  raise RuntimeError("boom")


def test_a_refused_press_is_logged_with_its_reason_and_age(monkeypatch, capsys):
  assert run(refused, "/api/obd/lane_change", {"side": "right", "press_mono": 98.17}, monkeypatch, remote=True) == 409
  assert capsys.readouterr().out.strip() == \
    "[press] /api/obd/lane_change side=right 409 obd_lane_change_late age=1.83s took=0ms via=remote"


def test_a_taken_press_is_logged(monkeypatch, capsys):
  assert run(taken, "/api/cruise/speed_step", {"dir": "up", "press_mono": 99.8}, monkeypatch) == 200
  assert capsys.readouterr().out.strip() == "[press] /api/cruise/speed_step dir=up 200 ok age=0.20s took=0ms via=local"


@pytest.mark.parametrize("body", [{"on": True}, {"press_mono": "x"}, [], {"side": "x" * 50, "press_mono": 10 ** 400}])
def test_odd_bodies_are_logged_without_failing_the_request(monkeypatch, capsys, body):
  assert run(taken, "/api/obd/hazard", body, monkeypatch) == 200
  line = capsys.readouterr().out.strip()
  assert line.startswith("[press] /api/obd/hazard ") and " 200 ok " in line


def test_a_failing_handler_is_logged_as_500(monkeypatch, capsys):
  assert run(broken, "/api/obd/high_beam", {"press_mono": 99.0}, monkeypatch) == 500
  assert " 500 error age=- " in capsys.readouterr().out   # failed before reading its body: no age


def test_other_requests_are_not_logged(monkeypatch, capsys):
  monkeypatch.setattr(press_log.remote_gate, "is_remote", lambda request: False)
  app = web.Application(middlewares=[press_log.press_log_mw])
  app.router.add_post("/api/other", taken)

  async def go():
    async with TestClient(TestServer(app)) as client:
      return (await client.post("/api/other", json={})).status
  assert asyncio.run(go()) == 200
  assert capsys.readouterr().out == ""


def test_every_remote_window_button_is_covered():
  from openpilot.selfdrive.carrot.server import remote_gate
  for path in press_log.PRESS_PATHS:
    assert path not in remote_gate.REMOTE_BLOCKED


def test_a_body_the_handler_did_not_read_is_never_awaited(monkeypatch, capsys):
  # Codex review 2026-12-16 round 2 P2-2: the high beam and reverse lamp flashes answer without reading their body; the
  # log must not wait for it (a slow body held their answer back)
  reads = []
  real_json = web.BaseRequest.json

  async def counted(self, *args, **kwargs):
    reads.append(self.path)
    return await real_json(self, *args, **kwargs)
  monkeypatch.setattr(web.BaseRequest, "json", counted)

  async def flash(request):
    return web.json_response({"ok": True})
  assert run(flash, "/api/obd/high_beam", {"press_mono": 98.0}, monkeypatch) == 200
  assert reads == []
  assert capsys.readouterr().out.strip() == "[press] /api/obd/high_beam - 200 ok age=- took=0ms via=local"
  assert run(taken, "/api/obd/lane_change", {"side": "left", "press_mono": 99.5}, monkeypatch) == 200
  assert reads == ["/api/obd/lane_change"]   # the handler's own read only; the log reuses it
  assert "side=left 200 ok age=0.50s" in capsys.readouterr().out
