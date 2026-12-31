import asyncio
import json
import re
from contextlib import asynccontextmanager
from pathlib import Path

import aiohttp
import pytest
from aiohttp import WSMsgType, WSServerHandshakeError, web
from aiohttp.test_utils import TestClient, TestServer
from yarl import URL

from openpilot.selfdrive.carrot.server import remote_gate
from openpilot.selfdrive.carrot.server.features import static, viz_can
from openpilot.selfdrive.carrot.server.services.remote_access import SESSION_COOKIE, LoginLimiter, RemoteStore

DONGLE = "3e07889d79b48064"
HOST = f"{DONGLE}.hyuklee.cc"
ORIGIN = f"https://{HOST}"
PASSWORD = "correct horse"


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
  app.router.add_get("/api/dashcam/preview/{segment}", ok)
  app.router.add_get("/api/dashcam/timeline/{route}", ok)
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
  app.router.add_get("/ws/raw_multiplex", ws_handler)
  viz_can.register(app)
  app.router.add_post("/stream", ok)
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
      assert (await c.get("/js/", headers=rh())).status == 401, "no directory listing before the login"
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


@pytest.mark.parametrize("remote", [False, True])  # changed at home, or from another signed-in device
def test_a_new_password_opens_the_device_that_was_locked_out(tmp_path, monkeypatch, remote):
  async def go():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, params):
      cookie, _ = await session_cookie(c)
      for _ in range(5):
        assert (await login(c, "wrong pass", ip="7.7.7.7")).status == 401
      locked = await login(c, ip="7.7.7.7")
      assert (locked.status, (await locked.json())["error"]) == (429, "locked"), "even the right one"
      body = json.dumps({"password": "a new password"})
      if remote:
        r = await c.post("/api/remote_access/password", data=body, headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=cookie))
        assert r.status == 200
      else:
        monkeypatch.setattr(remote_gate, "is_remote", lambda request: request.path == "/remote/api/login")
        r = await c.post("/api/remote_access/password", data=body, headers=lh({"Content-Type": "application/json"}))
        assert r.status == 200, await r.text()
      assert (await login(c, "a new password", ip="7.7.7.7")).status == 200
      assert (await login(c, PASSWORD, ip="7.7.7.7")).status == 401, "the old one is gone"
  run(go())


@pytest.mark.parametrize("saved, tried", [("a new password", " a new password "), ("a new password\n", "a new password"),
                                          (" a new password", " a new password")])
def test_a_space_that_was_copied_along_does_not_matter(tmp_path, saved, tried):
  store = RemoteStore(str(tmp_path / "remote"))
  store.set_password(saved)
  assert store.verify_password(tried) and not store.verify_password("anew password")
  with pytest.raises(ValueError):
    store.set_password("short      ")


def test_one_saved_with_a_space_before_still_works(tmp_path, monkeypatch):
  store = RemoteStore(str(tmp_path / "remote"))
  store.set_password(type("Kept", (str,), {"strip": lambda self: self})("a new password "))
  assert store.verify_password("a new password ") and not store.verify_password("a new password")


def test_a_try_against_the_old_password_does_not_count_for_the_new_one(tmp_path, monkeypatch):
  async def go():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, params):
      check = store.check_password

      def slow(record, password):  # The owner changes it while this one is being compared.
        store.set_password("a new password")
        c.app[remote_gate.LIMITER_KEY].forget()
        return check(record, password)
      monkeypatch.setattr(store, "check_password", slow)
      r = await login(c, "wrong pass", ip="7.7.7.7")
      assert (r.status, (await r.json())["error"]) == (409, "auth_changed")
      assert not c.app[remote_gate.LIMITER_KEY]._client_fails
      monkeypatch.setattr(store, "check_password", check)
      for _ in range(5):
        assert (await login(c, "wrong pass", ip="7.7.7.7")).status == 401
      c.app[remote_gate.LIMITER_KEY]._client_locked_until["7.7.7.7"] = remote_gate.time.monotonic() + .2
      r = await login(c, "a new password", ip="7.7.7.7")
      assert (r.status, (await r.json())["retry_after"]) == (429, 1), "never 0: the page would say 60"
  run(go())


def test_a_password_that_was_not_taken_keeps_the_lock(tmp_path, monkeypatch):
  async def go():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, params):
      cookie, _ = await session_cookie(c)
      for _ in range(5):
        await login(c, "wrong pass", ip="7.7.7.7")
      r = await c.post("/api/remote_access/password", data=json.dumps({"password": "short"}),
                       headers=rh({"Origin": ORIGIN, "Content-Type": "application/json"}, cookie=cookie))
      assert r.status == 400 and (await login(c, ip="7.7.7.7")).status == 429
  run(go())


def test_a_session_may_use_everything_but_the_cameras(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      r = await c.get("/api/settings", headers=rh(cookie=token))
      assert r.status == 200
      assert r.headers["Cache-Control"] == "no-store, private", "private answers never cacheable remotely"
      routes = (("POST", "/api/reboot"), ("GET", "/api/ssh_keys"), ("POST", "/api/ssh_keys"), ("GET", "/download/params_backup.json"),
                ("GET", "/api/remote_access/status"), ("GET", "/api/dashcam/download/abc--0/rlog"), ("GET", "/api/dashcam/preview/x--0"),
                ("GET", "/api/param_fingerprint"), ("GET", "/api/obd/device"), ("POST", "/api/obd/device/scan"),
                ("POST", "/api/setting_profiles/apply"))
      for method, path in routes:
        r = await c.request(method, path, headers=rh({"Origin": ORIGIN}, cookie=token))
        assert r.status == 200, (method, path, r.status)
        assert (await c.request(method, path, headers=rh({"Origin": ORIGIN}))).status == 401, (method, path)
      r = await c.get("/api/nope", headers=rh(cookie=token))
      assert r.status == 404, "an unknown address answers as it does locally"
      for path in ("/ws/compact_state", "/ws/terminal"):
        ws = await c.ws_connect(path, headers=rh({"Origin": ORIGIN}, cookie=token))
        assert (await ws.receive_str()) == "hello"
        await ws.close()
        for headers in (rh({"Origin": "https://evil.example.com"}, cookie=token), rh(cookie=token), rh({"Origin": ORIGIN})):
          with pytest.raises(WSServerHandshakeError):
            await c.ws_connect(path, headers=headers)
  run(body())


def test_the_drawn_views_are_open_to_a_session_alone(tmp_path, monkeypatch):
  class Silent:                                              # the car is off
    @staticmethod
    def sub_sock(_name, conflate=False):
      return None

    @staticmethod
    def drain_sock_raw(_sock):
      return []

  monkeypatch.setattr(viz_can.VizHub, "_read", staticmethod(lambda *_: None))
  monkeypatch.setattr(viz_can.VizHub, "_log_module", lambda self: None)

  async def body():
    for remote in (True, False):
      async with server(tmp_path, monkeypatch, remote=remote) as (c, store, app):
        hub = app["viz_hub"] = viz_can.VizHub(Silent, object())
        token = (await session_cookie(c))[0] if remote else None
        for path in ("/ws/viz", "/ws/viz?navi=1"):
          ws = await c.ws_connect(path, headers=rh({"Origin": ORIGIN}, cookie=token), compress=15)
          hello = await ws.receive_json()
          own = remote or "navi" in path
          assert hello["stream"] == "viz" and hello["got"] is own
          await asyncio.sleep(0.05)
          assert len(hub.clients) == 1 and len(hub.outboxes) == own, "over the tunnel nobody waits for it, and it has to say what it got"
          assert [box.slow == float("inf") for box in hub.outboxes.values()] == [remote] * own
          if remote and "navi" in path:
            store.set_enabled(False)                         # turned off while somebody looks: it ends
            assert (await asyncio.wait_for(ws.receive(), 2)).type in (WSMsgType.CLOSED, WSMsgType.CLOSE, WSMsgType.CLOSING, WSMsgType.ERROR)
            await asyncio.sleep(0.05)
          await ws.close()
          await asyncio.sleep(0.05)
          assert not hub.clients and not hub.outboxes
        if remote:
          store.set_enabled(True)
          token, _ = await session_cookie(c)
          for headers, status in ((rh({"Origin": "https://evil.example.com"}, cookie=token), 403), (rh(cookie=token), 403),
                                  (rh({"Origin": ORIGIN}), 401), (rh({"Origin": ORIGIN}, cookie="x" * 43), 401)):
            with pytest.raises(WSServerHandshakeError) as refused:
              await c.ws_connect("/ws/viz?navi=1", headers=headers)
            assert refused.value.status == status
          assert not hub.clients
  run(body())


def test_the_cameras_and_the_raw_streams_stay_closed(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      hdr = rh({"Origin": ORIGIN}, cookie=token)
      for path in ("/ws/raw/carState", "/ws/raw_multiplex", "/ws/camera/driver", "/ws/camera/road", "/ws/viz_can"):
        with pytest.raises(WSServerHandshakeError) as refused:
          await c.ws_connect(path, headers=hdr)
        assert refused.value.status == 403, path
      r = await c.post("/stream", headers=hdr)
      assert r.status == 403 and (await r.json())["error"] == "not_available_remotely"
  run(body())


def test_the_closed_routes_are_real_ones():
  source = "".join(f.read_text(encoding="utf-8") for f in Path(remote_gate.__file__).parent.glob("features/**/*.py"))
  for path in remote_gate.REMOTE_BLOCKED:
    assert f'"{path}"' in source or f"'{path}'" in source, f"{path} renamed? it would silently open"


def test_reads_come_from_a_page_of_this_device(tmp_path, monkeypatch):
  # Every device is a subdomain of one site, so the SameSite cookie also goes along with a page of another device.
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      for sent, status in (({}, 200), ({"Sec-Fetch-Site": "same-origin", "Sec-Fetch-Mode": "cors"}, 200),
                           ({"Sec-Fetch-Site": "none", "Sec-Fetch-Mode": "navigate"}, 200),
                           ({"Sec-Fetch-Site": "same-site", "Sec-Fetch-Mode": "navigate"}, 200),
                           ({"Sec-Fetch-Site": "same-site", "Sec-Fetch-Mode": "no-cors"}, 403),
                           ({"Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "cors"}, 403)):
        r = await c.get("/api/params_bulk?names=LatSmoothSec,HardwareSerial", headers=rh(sent, cookie=token))
        assert r.status == status, sent
        if status == 200:
          assert (await r.json())["names"] == "LatSmoothSec,HardwareSerial", "the same answer as locally"
  run(body())


def test_every_setting_can_be_written_from_the_devices_own_page(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, app):
      token, _ = await session_cookie(c)

      def post(name, origin=ORIGIN, cookie=token):
        hdr = {"Content-Type": "application/json", **({"Origin": origin} if origin else {})}
        return c.post("/api/param_set", data=json.dumps({"name": name, "value": 1}), headers=rh(hdr, cookie=cookie))
      for onroad in (False, True):
        app["params"].onroad = onroad
        for name in ("LatSmoothSec", "AlwaysLateral", "Rc2RemoteControl", "SshEnabled"):
          r = await post(name)
          assert r.status == 200 and (await r.json())["name"] == name
        for origin in (None, "null", "https://evil.example.com", f"https://{'1' * 16}.hyuklee.cc", f"http://{HOST}"):
          assert (await post("LatSmoothSec", origin=origin)).status == 403, origin
        assert (await post("LatSmoothSec", cookie=None)).status == 401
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


def test_a_session_can_manage_remote_access(tmp_path, monkeypatch):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, store, _):
      hdr = {"Origin": ORIGIN, "Content-Type": "application/json"}
      token, _ = await session_cookie(c)
      st = await (await c.get("/api/remote_access/status", headers=rh(cookie=token))).json()
      assert st["has_password"] and "tunnel_token" not in json.dumps(st)
      new = '{"password":"new password 1"}'
      for path in ("password", "enable", "disable", "logout_all"):
        url = f"/api/remote_access/{path}"
        assert (await c.post(url, data=new, headers=rh(hdr))).status == 401, path
        for bad in ({**hdr, "Origin": "https://evil.example.com"}, {**hdr, "Content-Type": "text/plain"}, {"Content-Type": "application/json"}):
          assert (await c.post(url, data=new, headers=rh(bad, cookie=token))).status == 403, (path, bad)
      assert store.enabled() and store.verify_password(PASSWORD) and store.session_count() == 1
      # Each of these ends the session that asks, and its answer still arrives whole.
      r = await c.post("/api/remote_access/password", data=new, headers=rh(hdr, cookie=token))
      assert r.status == 200 and (await r.json())["ok"] and store.verify_password("new password 1")
      assert (await c.get("/api/settings", headers=rh(cookie=token))).status == 401
      store.set_password(PASSWORD)
      token, _ = await session_cookie(c)
      r = await c.post("/api/remote_access/logout_all", data="{}", headers=rh(hdr, cookie=token))
      assert r.status == 200 and (await r.json())["ok"] and store.session_count() == 0
      token, _ = await session_cookie(c)
      r = await c.post("/api/remote_access/disable", data="{}", headers=rh(hdr, cookie=token))
      assert r.status == 200 and (await r.json())["ok"] and not store.enabled()
      assert (await c.get("/api/settings", headers=rh(cookie=token))).status == 404
  run(body())


def test_features_with_their_own_checks_take_what_the_gate_passed():
  from openpilot.selfdrive.carrot.server.features import navigation, remote_support, wayon_key

  class Asked(dict):  # As behind the tunnel: http inside, https in the page's address.
    headers = {"Host": HOST, "Origin": ORIGIN}
    host, scheme, remote, transport, content_type = HOST, "http", "127.0.0.1", None, "application/json"
    method, query, path = "POST", {}, "/api/x"
  for check in (lambda r: remote_support.validate_request(r, True), lambda r: remote_support.validate_request(r, True, jetson=True),
                lambda r: wayon_key.validate_request(r, True), navigation.same_origin):
    assert not check(Asked(carrot_remote_session=True))
    for asked in (Asked(), Asked(carrot_remote=True)):  # The gate sets the mark only after the login.
      with pytest.raises((ValueError, PermissionError, web.HTTPException)):
        check(asked)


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


def test_remote_answers_are_the_local_ones(tmp_path, monkeypatch):
  async def body():
    answers = []
    for remote in (True, False):
      async with server(tmp_path, monkeypatch, remote=remote) as (c, _, _):
        headers = rh({"Accept-Encoding": "gzip"}, cookie=(await session_cookie(c))[0]) if remote else {}
        answers.append([await (await c.get(path, headers=headers)).json() for path in ("/api/settings/snapshot", "/api/web_settings")])
    assert answers[0] == answers[1] and answers[0][1]["settings"]["web_upload_url"]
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


def test_the_page_is_told_that_it_is_remote(monkeypatch):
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
  assert remote["remoteAccess"] is True and local["remoteAccess"] is False
  assert remote["webSettings"] == local["webSettings"] and local["webSettings"]["web_upload_url"] == "https://u:p@up"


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
      assert await told(c, "/api/support_terminal/status", cookie) == "0123456789ab"  # Also with a 404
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


def test_refusal_log_is_rate_limited(tmp_path, monkeypatch, capsys):
  async def body():
    async with server(tmp_path, monkeypatch, remote=True) as (c, _, _):
      token, _ = await session_cookie(c)
      for _ in range(5):
        assert (await c.post("/stream", headers=rh({"Origin": ORIGIN}, cookie=token))).status == 403
  run(body())
  out = capsys.readouterr().out
  assert out.count("[carrot_remote] deny 403 not_available_remotely POST /stream") == 1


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
