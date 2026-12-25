"""The version that every answer of the API names, so that a page from before an update can open itself again."""
from __future__ import annotations

import asyncio

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from openpilot.selfdrive.carrot.server.services import server_version

RUNNING = "0123456789ab"


async def answers(monkeypatch, running=RUNNING, remote=None, session=None):
  monkeypatch.setattr(server_version, "RUNNING", running)

  @web.middleware
  async def gate(request, handler):
    if remote:
      request["carrot_remote"] = True
    if session:
      request["carrot_remote_session"] = True
    return await handler(request)

  async def refused(_):
    raise web.HTTPForbidden

  async def fine(_):
    return web.json_response({"ok": True})

  app = web.Application(middlewares=[gate])
  app.router.add_get("/api/fine", fine)
  app.router.add_get("/api/refused", refused)
  app.router.add_get("/page", fine)
  server_version.register(app)
  async with TestClient(TestServer(app)) as client:
    found = {}
    for path in ("/api/fine", "/api/refused", "/api/missing", "/page"):
      async with client.get(path) as response:
        found[path] = response.headers.get(server_version.HEADER)
    return found


def test_every_answer_of_the_api_names_it_and_nothing_else(monkeypatch):
  assert asyncio.run(answers(monkeypatch)) == {"/api/fine": RUNNING, "/api/refused": RUNNING, "/api/missing": RUNNING, "/page": None}


def test_unknown_is_not_named(monkeypatch):
  assert set(asyncio.run(answers(monkeypatch, running="")).values()) == {None}


@pytest.mark.parametrize("session", [False, True])
def test_remote_access_tells_it_only_with_a_session(monkeypatch, session):
  found = asyncio.run(answers(monkeypatch, remote=True, session=session))
  assert found["/api/fine"] == found["/api/refused"] == (RUNNING if session else None)


def test_the_page_is_told_the_same_version(monkeypatch):
  from openpilot.selfdrive.carrot.server.features import static
  assert static._build_bootstrap_payload()["serverVersion"] == static.RUNNING == server_version.RUNNING
