import asyncio
import json
import re
from contextlib import asynccontextmanager

import aiohttp
import pytest
from aiohttp import WSMsgType, WSServerHandshakeError, web
from aiohttp.test_utils import TestClient, TestServer
from yarl import URL

from openpilot.selfdrive.carrot.server import remote_gate
from openpilot.selfdrive.carrot.server.features import static
from openpilot.selfdrive.carrot.server.services.remote_access import SESSION_COOKIE, LoginLimiter, RemoteStore

DONGLE = "3e07889d79b48064"
HOST = f"{DONGLE}.hyuklee.cc"
ORIGIN = f"https://{HOST}"
PASSWORD = "correct horse"
CATALOG = frozenset({"LatSmoothSec", "Rc2RemoteControl", "CustomSteerRatio"})


class FakeParams:
  def __init__(self):
    self.onroad = False
    self.state_missing = False
    self.dongle = DONGLE

  def get(self, key):
    if key == "DongleId":
      return self.dongle.encode()
    if self.state_missing and key in ("IsOnroad", "IsOffroad"):
      return None
    if key == "IsOnroad":
      return b"1" if self.onroad else b"0"
    if key == "IsOffroad":
      return b"0" if self.onroad else b"1"
    return None


async def ok(request):
  return web.json_response({"ok": True, "path": request.path, "names": request.query.get("names")},
                           headers={"Cache-Control": "public, max-age=600"})


async def param_set(request):
  body = await request.json()
  return web.json_response({"ok": True, "name": body.get("name")})


async def ws_handler(request):
  ws = web.WebSocketResponse()
  await ws.prepare(request)
  await ws.send_str("hello")
  async for _ in ws:
    pass
  return ws


class SlowSendResponse(web.StreamResponse):
  """Like FileResponse: the handler returns it unsent and the body goes out inside prepare()."""
  async def prepare(self, request):
    writer = await super().prepare(request)
    for _ in range(100):
      await self.write(b"y" * 10)
      await asyncio.sleep(0.05)
    return writer


async def file_like(request):
  return SlowSendResponse(headers={"Cache-Control": "public, max-age=99"})


async def slow_stream(request):
  resp = web.StreamResponse(headers={"Cache-Control": "public, max-age=99"})
  await resp.prepare(request)
  for _ in range(100):
    await resp.write(b"x" * 10)
    await asyncio.sleep(0.05)
  return resp


async def snapshot(request):
  resp = web.json_response({"ok": True, "values": {"LatSmoothSec": 13}, "device_network": {"ip": "192.168.0.25"},
                            "device_ssh": {"has_keys": True}, "profiles": [{"meta": {"remote": "https://u:p@x"}}],
                            "device_values": {"DongleId": DONGLE, "HardwareSerial": "SERIAL123"}})
  resp.enable_compression()
  return resp


async def web_settings_post(request):
  body = await request.json()
  return web.json_response({"ok": True, "settings": {**body, "web_upload_url": "https://u:p@up"}, "capabilities": {}})


async def upload_test(request):
  return web.json_response({"ok": True, "target": "web", "url": "https://u:p@up"})


async def web_settings(request):
  return web.json_response({"ok": True, "settings": {"theme": "dark", "web_upload_url": "https://u:p@up",
                            "support_permission_mode": 2, "auto_update_reboot": True}, "capabilities": {}})


def build_app(tmp_path, store):
  static_dir = tmp_path / "web"
  (static_dir / "js").mkdir(parents=True, exist_ok=True)
  (static_dir / "js" / "app.js").write_text("console.log(1)")
  (static_dir / "js" / "app.js.map").write_text("{}")
  (static_dir / "index.html").write_text("<html>app</html>")
  app = web.Application(middlewares=[remote_gate.remote_gate_mw])
  app["params"] = FakeParams()
  for path in static.MAIN_PAGE_PATHS:
    app.router.add_get(path, ok)
  app.router.add_get("/api/settings", ok)
  app.router.add_get("/api/params_bulk", ok)
  app.router.add_post("/api/param_set", param_set)
  app.router.add_post("/api/reboot", ok)
  app.router.add_get("/api/ssh_keys", ok)
  app.router.add_post("/api/ssh_keys", ok)
  app.router.add_get("/download/params_backup.json", ok)
  app.router.add_get("/api/dashcam/video/{segment}", slow_stream)
  app.router.add_get("/api/screenrecord/video/{file_id}", file_like)
  app.router.add_get("/api/dashcam/download/{segment}/{kind}", ok)
  app.router.add_get("/api/param_fingerprint", ok)
  app.router.add_post("/api/setting_profiles/apply", ok)
  app.router.add_get("/health", ok)
  app.router.add_get("/api/settings/snapshot", snapshot)
  app.router.add_get("/api/web_settings", web_settings)
  app.router.add_post("/api/web_settings", web_settings_post)
  app.router.add_get("/api/dashcam/preview/{segment}", ok)
  app.router.add_get("/api/dashcam/timeline/{route}", ok)
  app.router.add_post("/api/dashcam/upload/start", ok)
  app.router.add_post("/api/dashcam/upload/test", upload_test)
  app.router.add_get("/api/dashcam/upload/job", upload_job)
  app.router.add_post("/api/dashcam/upload/cancel", upload_job)
  app.router.add_post("/api/dashcam/upload", upload_direct)
  app.router.add_post("/api/dashcam/upload/summary", upload_summary)
  app.router.add_get("/ws/compact_state", ws_handler)
  app.router.add_get("/api/obd/device", ok)
  app.router.add_post("/api/obd/device/{operation}", ok)
  app.router.add_post("/api/obd/high_beam", ok)
  app.router.add_get("/api/obd/reverse_lamp", ok)
  app.router.add_post("/api/obd/reverse_lamp", ok)
  app.router.add_get("/api/obd/hazard", ok)
  app.router.add_post("/api/obd/hazard", ok)
  app.router.add_post("/api/obd/lane_change", ok)
  app.router.add_get("/api/cruise/speed_step", ok)
  app.router.add_post("/api/cruise/speed_step", ok)
  app.router.add_get("/ws/terminal", ws_handler)
  app.router.add_get("/ws/raw/{service}", ws_handler)
  app.router.add_get("/ws/camera/{camera}", ws_handler)
  remote_gate.register(app, store=store, limiter=LoginLimiter())
  app.router.add_static("/", str(static_dir), show_index=True)
  return app


@asynccontextmanager
async def server(tmp_path, monkeypatch, *, remote, enabled=True):
  store = RemoteStore(str(tmp_path / "remote"))
  store.set_password(PASSWORD)
  store.update_state(hostname=HOST, dongle_id=DONGLE)
  store.set_enabled(enabled)
  app = build_app(tmp_path, store)
  monkeypatch.setattr(remote_gate, "_catalog_names", lambda: CATALOG)
  monkeypatch.setattr(remote_gate, "REVOKE_CHECK_S", 0.2)
  srv = TestServer(app, host="127.0.0.1")
  client = TestClient(srv)
  await client.start_server()
  monkeypatch.setattr(remote_gate, "REMOTE_PORT", srv.port if remote else 1)
  try:
    yield client, store, app
  finally:
    await client.close()


def rh(extra=None, cookie=None):
  h = {"Host": HOST, "CF-Connecting-IP": "9.9.9.9"}
  if cookie:
    h["Cookie"] = f"{SESSION_COOKIE}={cookie}"
  h.update(extra or {})
  return h


async def login(client, password=PASSWORD, origin=ORIGIN, ip="9.9.9.9"):
  return await client.post("/remote/api/login", data=json.dumps({"password": password}),
                           headers=rh({"Origin": origin, "Content-Type": "application/json", "CF-Connecting-IP": ip}))


async def session_cookie(client):
  r = await login(client)
  assert r.status == 200
  sc = r.headers["Set-Cookie"]
  return re.search(rf"{re.escape(SESSION_COOKIE)}=([^;]+)", sc).group(1), sc


def run(coro):
  return asyncio.run(coro)


def test_local_port_is_unchanged(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=False) as (c, _, _):
      for path in ("/api/settings", "/download/params_backup.json", "/api/ssh_keys"):
        r = await c.get(path)
        assert r.status == 200
        assert r.headers["Cache-Control"] == "public, max-age=600", "local cache headers untouched"
      assert (await c.post("/api/reboot")).status == 200
      assert (await c.get("/remote/login")).status == 404
  run(body())


def test_unreadable_socket_counts_as_remote():
  class T:
    def get_extra_info(self, _):
      return None

  class R:
    transport = T()
  assert remote_gate.is_remote(R())
  R.transport = None
  assert remote_gate.is_remote(R())


def test_remote_off_wrong_host_or_cloned_identity_answers_nothing(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True, enabled=False) as (c, _, _):
      assert (await c.get("/api/settings", headers=rh())).status == 404
      assert (await c.get("/js/app.js", headers=rh())).status == 404
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, app):
      assert (await c.get("/js/app.js", headers={"Host": "evil.example.com"})).status == 404
      assert (await c.get("/js/app.js", headers={"Host": f"{'0' * 16}.hyuklee.cc"})).status == 404
      app["params"].dongle = "f" * 16
      app[remote_gate.STATE_KEY]["dongle_at"] = -1e9
      assert (await c.get("/js/app.js", headers=rh())).status == 404, "a copied /data on another device stays closed"
  run(body())


def test_static_public_only_for_assets_and_cache_needs_real_version(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      r = await c.get("/js/app.js?v=abc", headers=rh())
      assert r.status == 200 and r.headers["Cache-Control"] == "no-store, private", "unknown version is not cached"
      monkeypatch.setattr(remote_gate, "_immutable_ok", lambda request: True)
      r = await c.get("/js/app.js?v=abc", headers=rh())
      assert r.headers["Cache-Control"] == "public, max-age=31536000, immutable"
      assert (await c.get("/js/app.js.map", headers=rh())).status == 401
      r = await c.get("/index.html", headers=rh({"Accept": "text/html"}), allow_redirects=False)
      assert r.status == 302 and r.headers["Location"] == "/remote/login"
      token, _ = await session_cookie(c)
      assert (await c.get("/index.html", headers=rh(cookie=token))).status == 200
      assert (await c.get("/js/", headers=rh(cookie=token))).status == 403, "no directory listing remotely"
  run(body())


def test_without_session_html_redirects_and_api_is_401(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      r = await c.get("/", headers=rh({"Accept": "text/html"}), allow_redirects=False)
      assert r.status == 302 and r.headers["Location"] == "/remote/login"
      assert (await c.get("/api/settings", headers=rh())).status == 401
      r = await c.get("/remote/login", headers=rh())
      assert r.status == 200 and r.headers["X-Frame-Options"] == "DENY"
      assert (await c.get("/health", headers=rh())).status == 200
      with pytest.raises(WSServerHandshakeError):
        await c.ws_connect("/ws/compact_state", headers=rh({"Origin": ORIGIN}))
  run(body())


def test_login_rules_and_cookie_flags(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      assert (await login(c, origin="https://evil.example.com")).status == 403
      assert (await login(c, origin=f"https://{'1' * 16}.hyuklee.cc")).status == 403, "sibling device origin refused"
      r = await c.post("/remote/api/login", data="password=correct+horse",
                       headers=rh({"Origin": ORIGIN, "Content-Type": "application/x-www-form-urlencoded"}))
      assert r.status == 403
      r = await c.post("/remote/api/login", data=json.dumps({"password": "x" * 5000}),
                       headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}))
      assert r.status == 413
      assert (await login(c, password="wrong password")).status == 401
      _, set_cookie = await session_cookie(c)
      assert set_cookie.startswith("__Host-carrot_remote=")
      low = set_cookie.lower()
      assert "httponly" in low and "secure" in low and "samesite=strict" in low and "path=/" in low
      assert "domain=" not in low
  run(body())


def test_login_lockout(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      for _ in range(5):
        assert (await login(c, password="wrong password")).status == 401
      r = await login(c)
      assert r.status == 429
      assert (await r.json())["retry_after"] > 0
      assert (await login(c, ip="8.8.8.8")).status == 200, "another client is not locked"
  run(body())


def test_session_allows_only_listed_routes(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      r = await c.get("/api/settings", headers=rh(cookie=token))
      assert r.status == 200
      assert r.headers["Cache-Control"] == "no-store, private", "private answers never cacheable remotely"
      for method, path in (("POST", "/api/reboot"), ("GET", "/api/ssh_keys"), ("POST", "/api/ssh_keys"),
                           ("GET", "/download/params_backup.json"), ("GET", "/api/remote_access/status"),
                           ("GET", "/api/dashcam/download/abc--0/rlog"), ("GET", "/api/param_fingerprint"),
                           ("GET", "/api/obd/device"), ("POST", "/api/obd/device/scan"),
                           ("POST", "/api/obd/device/register"), ("POST", "/api/obd/device/forget"),
                           ("POST", "/api/obd/device/reconnect"),
                           ("POST", "/api/setting_profiles/apply"), ("GET", "/api/nope")):
        r = await c.request(method, path, headers=rh({"Origin": ORIGIN}, cookie=token))
        assert r.status == 403, (method, path, r.status)
      for path in ("/ws/terminal", "/ws/raw/carState", "/ws/camera/driver", "/ws/camera/road"):
        with pytest.raises(WSServerHandshakeError):
          await c.ws_connect(path, headers=rh({"Origin": ORIGIN}, cookie=token))
      ws = await c.ws_connect("/ws/compact_state", headers=rh({"Origin": ORIGIN}, cookie=token))
      assert (await ws.receive_str()) == "hello"
      await ws.close()
      with pytest.raises(WSServerHandshakeError):
        await c.ws_connect("/ws/compact_state", headers=rh({"Origin": "https://evil.example.com"}, cookie=token))
      with pytest.raises(WSServerHandshakeError):
        await c.ws_connect("/ws/compact_state", headers=rh(cookie=token))
  run(body())


def test_params_bulk_reads_only_catalog_and_device_keys(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      ok_r = await c.get("/api/params_bulk?names=LatSmoothSec,DongleId,IsOnroad", headers=rh(cookie=token))
      assert ok_r.status == 200
      for names in ("AccessToken", "GithubSshKeys", "HardwareSerial", "AccessToken,MapboxSecretKey", ""):
        r = await c.get(f"/api/params_bulk?names={names}", headers=rh(cookie=token))
        assert r.status == 403, names
      r = await c.get("/api/params_bulk?names=LatSmoothSec,MapboxSecretKey,DongleId,HardwareSerial", headers=rh(cookie=token))
      assert r.status == 200
      assert (await r.json())["names"] == "LatSmoothSec,DongleId", "refused names are left out, the rest answered"
  run(body())


def test_param_writes_need_origin_and_catalog_name_and_work_while_driving(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, app):
      token, _ = await session_cookie(c)

      def post(name, origin=ORIGIN):
        hdr = {"Content-Type": "application/json"}
        if origin:
          hdr["Origin"] = origin
        return c.post("/api/param_set", data=json.dumps({"name": name, "value": 1, "source": "local"}),
                      headers=rh(hdr, cookie=token))
      assert (await post("LatSmoothSec", origin=None)).status == 403
      r = await post("LatSmoothSec")
      assert r.status == 200 and (await r.json())["name"] == "LatSmoothSec"
      for name in ("Rc2RemoteControl", "JoystickDebugMode", "SshEnabled", "GithubSshKeys", "DoReboot", "NotAKey"):
        assert (await post(name)).status == 403, name
      for name in ("ExperimentalMode", "LongitudinalPersonality", "IsLdwEnabled"):
        assert (await post(name)).status == 200, name
      for name in ("AdbEnabled", "AlphaLongitudinalEnabled"):
        assert (await post(name)).status == 403, name
      app["params"].onroad = True
      assert (await post("LatSmoothSec")).status == 200, "settings change while driving too"
      assert (await post("Rc2RemoteControl")).status == 403, "control-path keys stay refused while driving"
      assert (await c.get("/api/dashcam/preview/x--0", headers=rh(cookie=token))).status == 409, "re-encoding stays offroad"
      assert (await c.get("/api/dashcam/timeline/x", headers=rh(cookie=token))).status == 200, "the logs page's marks"
      assert (await c.get("/api/dashcam/timeline/x", headers=rh())).status in (401, 403), "only with a session"
      r = await c.get("/api/dashcam/video/x--0", headers=rh(cookie=token))
      assert r.status == 200, "video (remux) plays while driving"
      r.close()
      app["params"].onroad = False
      app["params"].state_missing = True
      assert (await c.get("/api/dashcam/preview/x--0", headers=rh(cookie=token))).status == 409, "unknown state counts as driving"
  run(body())


def test_high_beam_button_works_remotely_with_the_exact_origin(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, app):
      token, _ = await session_cookie(c)
      app["params"].onroad = True   # pressed while driving
      r = await c.post("/api/obd/high_beam", data="{}", headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"},
                                                                 cookie=token))
      assert r.status == 200
      for origin in (None, "https://evil.example.com"):
        hdr = {"Content-Type": "application/json", **({"Origin": origin} if origin else {})}
        assert (await c.post("/api/obd/high_beam", data="{}", headers=rh(hdr, cookie=token))).status == 403, origin
      assert (await c.post("/api/obd/high_beam", data="{}", headers=rh({"Origin": ORIGIN}))).status == 401
  run(body())


def test_hazard_and_lane_change_buttons_work_remotely_signed_in_and_same_site(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, app):
      token, _ = await session_cookie(c)
      app["params"].onroad = True   # pressed while driving
      assert (await c.get("/api/obd/hazard", headers=rh(cookie=token))).status == 200
      r = await c.post("/api/obd/hazard", data='{"on": true}',
                       headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=token))
      assert r.status == 200
      for origin in (None, "https://evil.example.com"):
        hdr = {"Content-Type": "application/json", **({"Origin": origin} if origin else {})}
        assert (await c.post("/api/obd/hazard", data="{}", headers=rh(hdr, cookie=token))).status == 403, origin
      assert (await c.get("/api/obd/hazard", headers=rh())).status == 401
      r = await c.post("/api/obd/lane_change", data='{"side": "left"}',
                       headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=token))
      assert r.status == 200   # through the tunnel too (owner, 2026-12-16), signed in ...
      assert (await c.post("/api/obd/lane_change", data='{"side": "left"}',
                           headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}))).status == 401
      for origin in (None, "https://evil.example.com"):   # ... and from its own page only
        hdr = {"Content-Type": "application/json", **({"Origin": origin} if origin else {})}
        r = await c.post("/api/obd/lane_change", data='{"side": "left"}', headers=rh(hdr, cookie=token))
        assert r.status == 403, origin
      # the remote window's cruise set-speed buttons, likewise
      assert (await c.get("/api/cruise/speed_step", headers=rh(cookie=token))).status == 200
      r = await c.post("/api/cruise/speed_step", data='{"dir": "up"}',
                       headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=token))
      assert r.status == 200
      assert (await c.get("/api/cruise/speed_step", headers=rh())).status == 401
      assert (await c.post("/api/cruise/speed_step", data='{"dir": "up"}',
                           headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}))).status == 401
      for origin in (None, "https://evil.example.com"):
        hdr = {"Content-Type": "application/json", **({"Origin": origin} if origin else {})}
        r = await c.post("/api/cruise/speed_step", data='{"dir": "up"}', headers=rh(hdr, cookie=token))
        assert r.status == 403, origin
  run(body())


def test_reverse_lamp_button_works_remotely_with_the_exact_origin(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, app):
      token, _ = await session_cookie(c)
      app["params"].onroad = True   # pressed while driving
      assert (await c.get("/api/obd/reverse_lamp", headers=rh(cookie=token))).status == 200
      r = await c.post("/api/obd/reverse_lamp", data='{"on": true}',
                       headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=token))
      assert r.status == 200
      for origin in (None, "https://evil.example.com"):
        hdr = {"Content-Type": "application/json", **({"Origin": origin} if origin else {})}
        assert (await c.post("/api/obd/reverse_lamp", data="{}", headers=rh(hdr, cookie=token))).status == 403, origin
      assert (await c.post("/api/obd/reverse_lamp", data="{}", headers=rh({"Origin": ORIGIN}))).status == 401
      assert (await c.get("/api/obd/reverse_lamp", headers=rh())).status == 401
  run(body())


def test_path_tricks_are_refused(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      for path in ("/js/%2e%2e/api/reboot", "/js/..%2Fapi%2Freboot", "/js//app.js", "/js/%5c..%5capi", "/js/%00x"):
        r = await c.get(path, headers=rh())
        assert r.status in (400, 401, 403, 404), (path, r.status)
  run(body())


def test_open_streams_end_when_access_is_revoked(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, _):
      token, _ = await session_cookie(c)
      ws = await c.ws_connect("/ws/compact_state", headers=rh({"Origin": ORIGIN}, cookie=token))
      assert (await ws.receive_str()) == "hello"
      store.revoke_all_sessions()
      msg = await asyncio.wait_for(ws.receive(), timeout=3)
      assert msg.type in (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR)

      token, _ = await session_cookie(c)
      r = await c.get("/api/dashcam/video/x--0", headers=rh(cookie=token))
      assert r.status == 200 and r.headers["Cache-Control"] == "no-store, private"
      await r.content.read(10)
      store.set_enabled(False)
      with pytest.raises(aiohttp.ClientError):
        await asyncio.wait_for(r.content.read(), timeout=3)
  run(body())


def test_password_change_logs_out_remote_sessions(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, _):
      token, _ = await session_cookie(c)
      assert (await c.get("/api/settings", headers=rh(cookie=token))).status == 200
      store.set_password("another password")
      assert (await c.get("/api/settings", headers=rh(cookie=token))).status == 401
  run(body())


def test_logout(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      r = await c.post("/remote/api/logout", headers=rh({"Origin": ORIGIN}, cookie=token))
      assert r.status == 200
      assert (await c.get("/api/settings", headers=rh(cookie=token))).status == 401
  run(body())


def lh(extra=None):
  h = {"Content-Type": "application/json", "Host": "192.168.0.25:7000", "Origin": "http://192.168.0.25:7000"}
  h.update(extra or {})
  return h


def test_local_management_refuses_cross_site_and_rebinding(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=False) as (c, store, _):
      st = await (await c.get("/api/remote_access/status", headers={"Host": "192.168.0.25:7000"})).json()
      assert st["has_password"] and st["url"] == f"https://{HOST}/"
      assert "tunnel_token" not in json.dumps(st)
      pw = '{"password":"new password 1"}'
      bad = [
        lh({"Content-Type": "text/plain"}),
        lh({"Origin": "http://evil.example.com"}),
        {k: v for k, v in lh().items() if k != "Origin"},
        lh({"Origin": "null"}),
        lh({"Host": "evil.example.com:7000", "Origin": "http://evil.example.com:7000"}),
      ]
      for headers in bad:
        assert (await c.post("/api/remote_access/password", data=pw, headers=headers)).status == 403, headers
      assert not store.verify_password("new password 1")
      for host in ("comma-db5ce68d.tail815b6e.ts.net:7000", "comma-db5ce68d:7000", "localhost:7000"):
        r = await c.post("/api/remote_access/password", data=pw, headers=lh({"Host": host, "Origin": f"http://{host}"}))
        assert r.status == 200, host
      assert store.verify_password("new password 1")
      assert (await c.post("/api/remote_access/password", data='{"password":"short"}', headers=lh())).status == 400
      r = await c.post("/api/remote_access/disable", data="{}", headers=lh())
      assert r.status == 200 and not store.enabled()
  run(body())


def test_management_is_not_reachable_remotely(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      for path in ("/api/remote_access/password", "/api/remote_access/enable", "/api/remote_access/disable"):
        r = await c.post(path, data='{"password":"evil password"}',
                         headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=token))
        assert r.status == 403, path
  run(body())


def test_disable_during_enable_wins(tmp_path, monkeypatch):
  import threading
  import time
  from openpilot.selfdrive.carrot.server.services import remote_tunnel
  gate = threading.Event()

  def slow_enable(store, dongle, should_enable=lambda: True, **_):
    deadline = time.monotonic() + 5
    while not gate.is_set() and time.monotonic() < deadline:
      time.sleep(0.02)
    if should_enable():
      store.set_enabled(True)

  monkeypatch.setattr(remote_tunnel, "enable", slow_enable)

  async def body():
    async with server(tmp_path, monkeypatch, remote=False, enabled=False) as (c, store, app):
      assert (await c.post("/api/remote_access/enable", data="{}", headers=lh())).status == 202
      assert (await c.post("/api/remote_access/disable", data="{}", headers=lh())).status == 200
      gate.set()
      await app[remote_gate.STATE_KEY]["enable_task"]
      assert not store.enabled()
  run(body())


def test_remote_answers_are_trimmed(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      r = await c.get("/api/settings/snapshot", headers=rh({"Accept-Encoding": "gzip"}, cookie=token))
      assert r.status == 200
      data = await r.json()
      assert data["values"] == {"LatSmoothSec": 13}
      assert data["device_network"] == {} and data["device_ssh"] == {} and data["profiles"] == []
      assert data["device_values"] == {"DongleId": DONGLE}
      text = json.dumps(data)
      assert "SERIAL123" not in text and "192.168.0.25" not in text and "u:p@" not in text
      ws = await (await c.get("/api/web_settings", headers=rh(cookie=token))).json()
      assert ws["settings"] == {"theme": "dark"}
    async with server(tmp_path, monkeypatch, remote=False) as (c, _, _):
      data = await (await c.get("/api/settings/snapshot")).json()
      assert data["device_network"] == {"ip": "192.168.0.25"}, "local answers are not trimmed"
  run(body())


def test_file_like_send_is_cancelled_when_access_ends(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, _):
      for revoke in (store.revoke_all_sessions, lambda: store.set_password("new password 9")):
        token, _ = await session_cookie(c)
        r = await c.get("/api/screenrecord/video/a", headers=rh(cookie=token))
        assert r.status == 200 and r.headers["Cache-Control"] == "no-store, private"
        await r.content.read(10)
        revoke()
        with pytest.raises(aiohttp.ClientError):
          await asyncio.wait_for(r.content.read(), timeout=3)
  run(body())


def test_turning_off_ends_sessions_for_good(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, _):
      token, _ = await session_cookie(c)
      store.disable()
      store.set_enabled(True)
      assert (await c.get("/api/settings", headers=rh(cookie=token))).status == 401
  run(body())


def test_login_checked_before_a_revoke_gets_no_session(tmp_path, monkeypatch):
  import threading
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, _):
      started, release = threading.Event(), threading.Event()
      real_check = store.check_password

      def paused_check(rec, pw):
        ok = real_check(rec, pw)
        started.set()
        release.wait(5)
        return ok
      monkeypatch.setattr(store, "check_password", paused_check)
      pending = asyncio.ensure_future(login(c))
      await asyncio.to_thread(started.wait, 5)
      store.revoke_all_sessions()
      release.set()
      r = await pending
      assert r.status == 409
      assert "Set-Cookie" not in r.headers
      assert store.session_count() == 0
  run(body())


def test_login_body_split_into_pieces_still_works(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      async def pieces():
        data = json.dumps({"password": PASSWORD}).encode()
        for i in range(0, len(data), 5):
          yield data[i:i + 5]
          await asyncio.sleep(0.05)
      r = await c.post("/remote/api/login", data=pieces(),
                       headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}))
      assert r.status == 200

      async def slow_forever():
        yield b'{"password":'
        await asyncio.sleep(1.5)
      monkeypatch.setattr(remote_gate, "_read_limited", _fast_timeout(remote_gate._read_limited))
      r = await c.post("/remote/api/login", data=slow_forever(),
                       headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}))
      assert r.status == 413
  run(body())


def _fast_timeout(fn):
  async def wrapped(request, limit, timeout_s=5.0):
    return await fn(request, limit, timeout_s=0.3)
  return wrapped


def test_index_bootstrap_is_trimmed_for_remote(monkeypatch):
  try:
    from openpilot.selfdrive.carrot.server.features import static
  except ModuleNotFoundError as exc:
    pytest.skip(f"features.static needs device modules here: {exc}")
  monkeypatch.setattr(static, "read_web_settings", lambda: {"theme": "dark", "web_upload_url": "https://u:p@up",
                                                            "kmap_url": "https://k/tok", "support_ttl_seconds": 9})
  try:
    remote = static._build_bootstrap_payload(remote=True)
    local = static._build_bootstrap_payload(remote=False)
  except Exception as exc:
    pytest.skip(f"bootstrap needs device modules here: {exc}")
  assert remote["webSettings"] == {"theme": "dark"}
  assert remote["remoteAccess"] is True and local["remoteAccess"] is False
  assert "u:p@" not in json.dumps(remote)
  assert local["webSettings"]["web_upload_url"] == "https://u:p@up"


def test_the_running_version_is_told_only_after_the_login(tmp_path, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import server_version
  monkeypatch.setattr(server_version, "RUNNING", "0123456789ab")
  async def told(client, path, cookie=None):
    async with client.get(path, headers=rh(cookie=cookie), allow_redirects=False) as response:
      return response.headers.get(server_version.HEADER)
  original = build_app

  def with_version(*args):
    app = original(*args)
    server_version.register(app)
    return app
  monkeypatch.setitem(globals(), "build_app", with_version)
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _app):
      assert await told(c, "/api/params_bulk?names=GitCommit") is None
      cookie, _header = await session_cookie(c)
      assert await told(c, "/api/params_bulk?names=GitCommit", cookie) == "0123456789ab"
      assert await told(c, "/api/support_terminal/status", cookie) == "0123456789ab"  # Not offered there, and still said
  run(body())


def test_login_during_a_password_change_never_pairs_new_generation_with_old_password(tmp_path, monkeypatch):
  import threading
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, _):
      in_write, release = threading.Event(), threading.Event()
      real_write = store._write

      def paused_write(name, data):
        if name == "password.json":
          in_write.set()
          release.wait(5)
        return real_write(name, data)
      monkeypatch.setattr(store, "_write", paused_write)
      changer = threading.Thread(target=store.set_password, args=("brand new password",))
      changer.start()
      await asyncio.to_thread(in_write.wait, 5)   # generation already bumped, old password still on disk
      pending = asyncio.ensure_future(login(c))   # old password
      await asyncio.sleep(0.3)
      release.set()
      changer.join(5)
      r = await pending
      assert r.status in (401, 409), r.status
      assert "Set-Cookie" not in r.headers
      assert store.session_count() == 0
      assert (await login(c, password="brand new password")).status == 200
  run(body())


def test_a_login_waiting_in_line_is_void_after_turn_off_or_log_out_all(tmp_path, monkeypatch):
  import threading
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, app):
      for revoke in ("logout_all", "disable"):
        started, release = threading.Event(), threading.Event()
        real_check = store.check_password

        def paused_check(rec, pw, real=real_check, started=started, release=release):
          ok = real(rec, pw)
          started.set()
          release.wait(5)
          return ok
        monkeypatch.setattr(store, "check_password", paused_check)
        first = asyncio.ensure_future(login(c))          # holds the login slot
        await asyncio.to_thread(started.wait, 5)
        monkeypatch.setattr(store, "check_password", real_check)
        queued = asyncio.ensure_future(login(c))         # waits for the slot
        await asyncio.sleep(0.2)
        if revoke == "logout_all":
          store.revoke_all_sessions()
        else:
          store.disable()
        release.set()
        assert (await first).status == 409
        r = await queued
        assert r.status in (404, 409), (revoke, r.status)
        assert "Set-Cookie" not in r.headers
        assert store.session_count() == 0
        store.set_enabled(True)
  run(body())


@pytest.mark.parametrize("values, onroad", [
  ({"IsOffroad": True, "IsOnroad": False}, False),       # device Params: bool for BOOL keys
  ({"IsOffroad": True, "IsOnroad": None}, False),
  ({"IsOffroad": b"1", "IsOnroad": b"0"}, False),
  ({"IsOffroad": "1", "IsOnroad": "0"}, False),
  ({"IsOffroad": False, "IsOnroad": True}, True),
  ({"IsOffroad": True, "IsOnroad": True}, True),
  ({"IsOffroad": None, "IsOnroad": False}, True),
  ({"IsOffroad": "yes", "IsOnroad": "0"}, True),
  ({"IsOffroad": 1, "IsOnroad": 0}, True),               # unknown type counts as driving
])
def test_offroad_flag_forms(values, onroad):
  class P:
    def get(self, key):
      return values.get(key)

  class Req:
    app = {"params": P()}
  assert remote_gate._is_onroad(Req()) is onroad


def test_web_settings_upload_and_deny_log(tmp_path, monkeypatch, capsys):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      hdr = rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=token)
      r = await c.post("/api/web_settings", data=json.dumps({"theme": "light"}), headers=hdr)
      assert r.status == 200
      assert (await r.json())["settings"] == {"theme": "light"}, "answer trimmed"
      for key in ("web_upload_url", "kmap_url", "support_permission_mode", "auto_update_reboot"):
        r = await c.post("/api/web_settings", data=json.dumps({key: "x"}), headers=hdr)
        assert r.status == 403, key
      assert (await c.post("/api/dashcam/upload/start", data="{}", headers=hdr)).status == 200
      t = await (await c.post("/api/dashcam/upload/test", data="{}", headers=hdr)).json()
      assert t == {"ok": True, "target": "web"}, "upload URL never shown remotely"
      assert (await c.post("/api/reboot", headers=hdr)).status == 403
  run(body())
  out = capsys.readouterr().out
  assert "[carrot_remote] deny 403 not_available_remotely POST /api/reboot" in out
  assert "u:p@" not in out


def test_refusal_log_is_rate_limited(tmp_path, monkeypatch, capsys):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      for _ in range(5):
        assert (await c.post("/api/reboot", headers=rh({"Origin": ORIGIN}, cookie=token))).status == 403
  run(body())
  out = capsys.readouterr().out
  assert out.count("[carrot_remote] deny 403 not_available_remotely POST /api/reboot") == 1


def _post_param(c, token, name, value):
  return c.post("/api/param_set", data=json.dumps({"name": name, "value": value}),
                headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=token))


def test_device_params_outside_the_catalog_need_their_own_type_and_range(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      for value in (0, 1, 2, 3, "0", "3"):
        assert (await _post_param(c, token, "LongitudinalPersonality", value)).status == 200, value
      for value in (4, -1, "4", 1.5, True, None, "relaxed", [1], {"v": 1}):
        r = await _post_param(c, token, "LongitudinalPersonality", value)
        assert r.status == 400 and (await r.json())["error"] == "bad_value", value
      for value in (0, 1, True, False, "0", "1"):
        assert (await _post_param(c, token, "ExperimentalMode", value)).status == 200, value
      for value in (2, -1, "2", "true", 0.5, None):
        assert (await _post_param(c, token, "ExperimentalMode", value)).status == 400, value
      for value in ("ko", "main_ko", "en", "main_zh-CHS"):
        assert (await _post_param(c, token, "LanguageSetting", value)).status == 200, value
      for value in ("xx", "main_", "", 1, None, "ko; rm"):
        assert (await _post_param(c, token, "LanguageSetting", value)).status == 400, value
  run(body())



def test_remote_cancel_button_mode_keeps_only_the_modes_that_turn_steering_off(tmp_path, monkeypatch):
  # Mode 2 makes a long cancel press switch Always Lateral on for the drive, which remote sessions may not write.
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      monkeypatch.setattr(remote_gate, "_catalog_names", lambda: CATALOG | {"CancelButtonMode"})
      token, _ = await session_cookie(c)
      for value in (0, 1, "0", "1"):
        assert (await _post_param(c, token, "CancelButtonMode", value)).status == 200, value
      for value in (2, "2", -1, True, 1.0, None, "mode"):
        r = await _post_param(c, token, "CancelButtonMode", value)
        assert r.status == 400 and (await r.json())["error"] == "bad_value", value
  run(body())

CONTROL_AND_MONITORING_KEYS = (
  "AlwaysLateral", "AutoEngage", "DisableMinSteerSpeed", "DriverMonitoringEnabled", "DriverMonitoringMode",
  "SimulationIgnorePhoneDM", "CruiseButtonTest1", "CruiseButtonTest2", "CruiseButtonTest3", "FcwWarningTest",
  "EnableRadarTracks", "EnableCornerRadar", "RadarTrackFlip", "HardwareC3xLite", "HyundaiCanfdClusterDirectTx",
  "Rc2RemoteControl", "JoystickDebugMode", "LongitudinalManeuverMode", "AlphaLongitudinalEnabled",
  # Codex review5: auto cruise and soft hold re-engage, door/seatbelt no-entry checks, camera SCC / CAN bus / LDWS
  # / pedal long setup, cluster fault hiding, auto-stop button presses, camera and live model switching.
  "AutoCruiseControl", "SoftHoldOnCancel", "MuteDoor", "MuteSeatbelt", "HyundaiCameraSCC", "CanfdHDA2", "IsLdwsCar",
  "CanfdDebug", "BoltPedalLongMode", "UseWideCamera", "AutoStopOff", "InternalModelLiveSwitch",
  # the parked OBD lamp test lights brake / reverse lamps through the BCM
  "ObdLampTest",
)


def test_control_and_monitoring_keys_stay_local_even_when_in_the_catalog(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, app):
      monkeypatch.setattr(remote_gate, "_catalog_names", lambda: CATALOG | set(CONTROL_AND_MONITORING_KEYS))
      token, _ = await session_cookie(c)
      for onroad in (False, True):
        app["params"].onroad = onroad
        for name in CONTROL_AND_MONITORING_KEYS:
          r = await _post_param(c, token, name, 1)
          assert r.status == 403 and (await r.json())["error"] == "param_not_available_remotely", (name, onroad)
        assert (await _post_param(c, token, "LatSmoothSec", 1)).status == 200, "tuning values stay writable"
  run(body())


def test_refused_names_are_real_settings_or_device_params():
  root = remote_gate.Path(remote_gate.__file__).resolve().parents[3]
  catalog = set()

  def walk(x):
    if isinstance(x, dict):
      if "name" in x and "default" in x:
        catalog.add(x["name"])
      for v in x.values():
        walk(v)
    elif isinstance(x, list):
      for v in x:
        walk(v)
  walk(json.loads((root / "selfdrive" / "carrot_settings.json").read_text(encoding="utf-8")))
  keys = (root / "common" / "params_keys.h").read_text(encoding="utf-8")
  for name in remote_gate.REMOTE_DENY_WRITE_PARAMS | set(CONTROL_AND_MONITORING_KEYS):
    assert name in catalog or f'"{name}"' in keys, f"{name} renamed? the remote refusal would silently stop applying"
  assert set(CONTROL_AND_MONITORING_KEYS) <= remote_gate.REMOTE_DENY_WRITE_PARAMS
  for name in remote_gate.REMOTE_EXTRA_WRITE_PARAMS:
    assert f'"{name}"' in keys and name in remote_gate.REMOTE_EXTRA_WRITE_VALUES, name


SECRET = "https://user:hunter2@up.example/k/s3cr3t"


def _secret_job():
  segment = "00000012--0a1b2c3d4e--3"
  files = [{"kind": "rlog", "name": "rlog.zst", "size": 10, "sizeLabel": "10 B", "path": "/data/media/0/x"}]
  result = {
    "ok": False, "uploaded": 1, "total": 2, "uploadedAt": "2026-11-29 10:00:00", "target": "web",
    "deviceId": "SERIAL123", "remoteBasePath": f"{SECRET}/routes/car SERIAL123/",
    "meta": {"serial": "SERIAL123", "dongleId": DONGLE},
    "results": [
      {"segment": segment, "route": "00000012--0a1b2c3d4e", "segmentIndex": 3, "ok": True,
       "remotePath": f"{SECRET}/routes/{segment}", "files": files},
      {"segment": segment, "route": "00000012--0a1b2c3d4e", "segmentIndex": 4, "ok": False,
       "remotePath": f"{SECRET}/routes/x", "files": files, "error": f"Cannot connect to host {SECRET}"},
    ],
    "message": f"Upload failed: {SECRET}", "shareText": f"logs at {SECRET}",
    "webComplete": {"ok": False, "error": SECRET}, "discord": {"ok": False, "error": SECRET},
    "error": f"ClientConnectorError {SECRET}",
  }
  return {
    "ok": True, "id": "job1", "action": "upload", "includeAllFiles": False, "status": "failed", "done": True,
    "cancel_requested": False, "log": f"[2/2] {segment} FAILED: {SECRET}", "progress": 50, "revision": 7,
    "phase": "failed", "message": f"Uploaded 1/2 {SECRET}", "step_current": 2, "step_total": 2,
    "phase_current": 1, "phase_total": 1, "bytes_current": 10, "bytes_total": 20, "bytes_per_second": 5,
    "error": f"ClientConnectorError {SECRET}", "created_at": 1, "updated_at": 2, "result": result,
  }


async def upload_job(request):
  return web.json_response(_secret_job())


async def upload_direct(request):
  return web.json_response(_secret_job()["result"])


async def upload_summary(request):
  return web.json_response({"ok": True, "summaries": [{"segment": "s--1", "route": "s", "segmentIndex": 1,
                            "files": [{"kind": "rlog", "name": "rlog.zst", "size": 1, "sizeLabel": "1 B",
                                       "path": "/data/media/0/realdata/s--1/rlog.zst"}],
                            "totalSize": 1, "totalSizeLabel": "1 B"}]})


def test_upload_answers_never_carry_the_saved_url_or_serial(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      hdr = rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=token)
      job = await (await c.get("/api/dashcam/upload/job?id=job1", headers=rh(cookie=token))).json()
      cancel = await (await c.post("/api/dashcam/upload/cancel", data="{}", headers=hdr)).json()
      direct = await (await c.post("/api/dashcam/upload", data="{}", headers=hdr)).json()
      summary = await (await c.post("/api/dashcam/upload/summary", data="{}", headers=hdr)).json()
      for answer in (job, cancel, direct, summary):
        text = json.dumps(answer)
        for leak in ("hunter2", "up.example", "s3cr3t", "SERIAL123", "/data/media", "remotePath", "shareText"):
          assert leak not in text, (leak, text)
      # What the dashcam page needs is still there.
      assert job["status"] == "failed" and job["done"] and job["progress"] == 50 and job["phase"] == "failed"
      assert job["error"] == "upload_failed" and job["message"] == ""
      res = job["result"]
      assert (res["uploaded"], res["total"], res["message"]) == (1, 2, "1/2 uploaded")
      assert [r["ok"] for r in res["results"]] == [True, False]
      assert res["results"][0]["files"] == [{"kind": "rlog", "name": "rlog.zst", "size": 10, "sizeLabel": "10 B"}]
      assert res["results"][1]["error"] == "upload_failed"
      assert direct["uploaded"] == 1 and len(direct["results"]) == 2
      assert summary["summaries"][0]["totalSize"] == 1 and summary["summaries"][0]["files"][0]["name"] == "rlog.zst"
    async with server(tmp_path, monkeypatch, remote=False) as (c, _, _):
      local = await (await c.get("/api/dashcam/upload/job?id=job1")).json()
      assert "hunter2" in json.dumps(local), "local answers keep every field"
  run(body())


def test_upload_start_conflict_and_test_errors_are_generic(tmp_path, monkeypatch):
  from openpilot.selfdrive.carrot.server.services import remote_filters as rf
  busy = rf.filter_upload_answer({"ok": False, "error": "upload already running", "job_id": "job1", "job": _secret_job()})
  assert busy["error"] == "upload already running" and busy["job_id"] == "job1" and busy["job"]["status"] == "failed"
  assert "hunter2" not in json.dumps(busy)
  t = rf.filter_upload_test_answer({"ok": False, "target": "web", "url": SECRET, "error": f"bad port {SECRET}",
                                    "status": 502, "elapsed_ms": 3})
  assert t == {"ok": False, "target": "web", "status": 502, "elapsed_ms": 3, "error": "upload_test_failed"}
  assert rf.filter_upload_answer({"ok": False, "error": "segment is still recording or incomplete: 0000001a--b--2"})[
    "error"] == "segment is still recording or incomplete: 0000001a--b--2"
  assert rf.filter_upload_answer({"ok": False, "error": f"segment is still recording or incomplete: {SECRET}"})[
    "error"] == "upload_failed"


def test_early_refusals_are_logged_too(tmp_path, monkeypatch, capsys):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      assert (await c.post("/api/reboot", headers=rh())).status == 401
      assert (await c.get("/api/settings", headers={"Host": "evil.example"})).status == 404
      assert (await c.get(URL("/js/%00x", encoded=True), headers=rh())).status == 400
  run(body())
  out = capsys.readouterr().out
  assert "[carrot_remote] deny 401 login_required POST /api/reboot" in out
  assert "[carrot_remote] deny 404 remote_off GET /api/settings" in out
  assert "[carrot_remote] deny 400 bad_path GET" in out


def test_polled_status_reads_keep_states_and_drop_free_text():
  from openpilot.selfdrive.carrot.server.services import remote_filters as rf
  secret = "https://user:hunter2@models.example/manifest.json"
  egpu = rf.filter_egpu_status({
    "ok": True, "available": True, "state": "error", "model_id": "n16", "sha256": "ab", "downloaded_bytes": 1,
    "total_bytes": 2, "progress": 50.0, "detail": f"URL can't contain control characters. {secret}",
    "error_code": "download", "retry_count": 1, "retry_in_seconds": 30, "active": False, "compiled": False,
    "engaged": False, "can_restart": True, "recovery": {"state": "waiting", "log": secret},
    "jetlink": {"label": "jetSON", "severity": "error", "reason": f"connect {secret} 192.168.55.1",
                "addresses": ["192.168.55.1"], "temp_c": 51, "fresh": True, "model": "n16", "sha256": "ab"},
  })
  text = json.dumps(egpu)
  assert "hunter2" not in text and "192.168" not in text and "addresses" not in text
  assert egpu["state"] == "error" and egpu["error_code"] == "download" and egpu["detail"] is None
  assert egpu["progress"] == 50.0 and egpu["can_restart"] is True and egpu["recovery"] == {"state": "waiting"}
  assert egpu["jetlink"] == {"label": "jetSON", "severity": "error", "temp_c": 51, "fresh": True, "model": "n16",
                             "sha256": "ab"}
  im = rf.filter_internal_model_status({
    "ok": True, "models": [{"id": "n16", "name": "N16", "size": 1, "stock": False, "recommended": True,
                            "experimental": False, "url": secret}],
    "requested": "n16", "phase": "error", "error_code": "download", "detail": secret, "fallback_reason": "crashed",
    "active": "stock", "in_use": True, "onroad": False, "engaged": False, "live_switch": False, "can_select": True,
  })
  assert "hunter2" not in json.dumps(im) and im["detail"] is None and im["fallback_reason"] == "crashed"
  assert im["models"][0] == {"id": "n16", "name": "N16", "size": 1, "stock": False, "recommended": True,
                             "experimental": False}
  vt = rf.filter_vision_test_status({
    "ok": True, "status": "error", "error": f"spawn failed {secret}", "runner_pid": 77, "runner_alive": False,
    "children": {"webrtcd": {"pid": 9, "alive": True}}, "vipc_streams": [0, 2], "webrtcd_port_open": True,
    "log_path": "/data/tmp/vision_test.log", "cmdline": secret,
    "device": {"carrot_vision_enabled": 1, "is_offroad": True, "is_onroad": False},
  })
  assert "hunter2" not in json.dumps(vt) and "/data/tmp" not in json.dumps(vt) and "runner_pid" not in vt
  assert vt["children"] == {"webrtcd": {"alive": True}} and vt["vipc_streams"] == [0, 2]
  assert vt["device"] == {"carrot_vision_enabled": 1, "is_offroad": True, "is_onroad": False}
  assert vt["error"] == "vision_test_error" and vt["status"] == "error"
  fixed = rf.filter_egpu_status({"ok": True, "jetlink": {"label": "jetSON", "reason": "Host not connected"}})
  assert fixed["jetlink"]["reason"] == "Host not connected", "the card's translated reasons stay"
  for path in ("/api/vision_test/status", "/api/egpu/model", "/api/internal_model"):
    assert path in remote_gate.REMOTE_RESPONSE_FILTERS, path


def test_remote_settings_snapshot_offers_cancel_button_mode_only_up_to_1():
  # The page builds its choices from min/max, so a remote page must not offer the CancelButtonMode 2 the gate refuses,
  # but a 2 already set on the device's own network keeps its range so the page shows 2, not an off switch.
  from openpilot.selfdrive.carrot.server.services import remote_filters as rf
  cancel = {"name": "CancelButtonMode", "min": 0, "max": 2, "default": 0}
  other = {"name": "CruiseButtonLongDelay", "min": 30, "max": 100}
  catalog = {"groups": ["b"], "items_by_group": {"b": [cancel, other]}}
  for current, expected_max in ((0, 1), (1, 1), ("1", 1), (2, 2), ("2", 2), (None, 1)):
    values = {"CruiseButtonLongDelay": 40} if current is None else {"CancelButtonMode": current}
    out = rf.filter_settings_snapshot({"ok": True, "settings": catalog, "values": values, "device_values": {}})
    assert out["settings"]["items_by_group"]["b"] == [dict(cancel, max=expected_max), other], current
    assert out["values"] == values
  assert cancel["max"] == 2, "the cached catalog itself is left alone"
  assert "/api/settings" not in remote_gate.REMOTE_RESPONSE_FILTERS, "the legacy catalog keeps its compressed answer"
  for name, limit in rf.REMOTE_CATALOG_MAX.items():
    check = remote_gate.REMOTE_CATALOG_WRITE_VALUES[name]
    assert check(limit) and check(str(limit)) and check(0) and not check(limit + 1) and not check(str(limit + 1))
