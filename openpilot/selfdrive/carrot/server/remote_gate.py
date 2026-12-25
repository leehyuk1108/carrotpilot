"""Gate for Carrot web requests that arrive through the remote access tunnel.

carrot_server listens on 0.0.0.0:7000 (local; unchanged) and 127.0.0.1:7001 (remote, only cloudflared connects).
The accepting socket decides; headers and peer addresses never do, since cloudflared connects from 127.0.0.1, and a
request whose socket cannot be read is treated as remote. Remote requests need a session, and then only the
(method, route pattern) pairs in REMOTE_ROUTES pass (default deny), matched on aiohttp's resolved route rather than
the raw path. Settings reads and writes are limited to catalog keys. See docs/carrot_remote_access_20261129.md.
"""
from __future__ import annotations

import asyncio
import ipaddress
import json
import time
from pathlib import Path

from aiohttp import web
from aiohttp.web_urldispatcher import StaticResource

from .services import remote_tunnel
from .services.remote_filters import (REMOTE_CATALOG_MAX, REMOTE_EXTRA_READ_PARAMS, filter_egpu_status,
                                      filter_internal_model_status,
                                      filter_settings_snapshot, filter_upload_answer, filter_upload_summary_answer,
                                      filter_upload_test_answer, filter_vision_test_status,
                                      filter_web_settings_answer, is_private_web_setting)
from .services.remote_access import (PASSWORD_MAX_LEN, REMOTE_PORT, SESSION_COOKIE, SESSION_TTL_S, LoginLimiter,
                                     RemoteStore)

STORE_KEY = web.AppKey("remote_store", RemoteStore)
LIMITER_KEY = web.AppKey("remote_limiter", LoginLimiter)
STATE_KEY = web.AppKey("remote_runtime", dict)

READ = "read"                # session
READ_OFFROAD = "read_offroad"  # session, car off (heavy work)
WRITE = "write"              # session + exact Origin
OFFROAD = "offroad"          # session + exact Origin + car off

REMOTE_ROUTES: dict[tuple[str, str], str] = {
  ("GET", "/"): READ,
  ("GET", "/index.html"): READ,
  ("GET", "/api/settings"): READ,
  ("GET", "/api/settings/snapshot"): READ,
  ("GET", "/api/setting_unit_index"): READ,
  ("POST", "/api/setting_unit_index"): WRITE,
  ("GET", "/api/setting_favorites"): READ,
  ("POST", "/api/setting_favorites"): WRITE,
  ("GET", "/api/params_bulk"): READ,
  # Catalog settings may change while driving too, as on the local page (owner's choice, 2026-11-29); the keys that
  # start control paths stay refused below.
  ("POST", "/api/param_set"): WRITE,
  ("GET", "/api/web_settings"): READ,
  ("POST", "/api/web_settings"): WRITE,
  ("GET", "/api/cars"): READ,
  ("GET", "/api/calibration_status"): READ,
  ("GET", "/api/intro/state"): READ,
  ("GET", "/api/intro/hardware"): READ,
  # Closing the update tour only records that it was seen (features/intro/state.py); it changes no setting.
  ("POST", "/api/intro/tour_seen"): WRITE,
  ("GET", "/api/carrot_navi/capabilities"): READ,
  # Status reads the remote page polls: process and model names only, no side effects.
  ("GET", "/api/vision_test/status"): READ,
  ("GET", "/api/egpu/model"): READ,
  ("GET", "/api/internal_model"): READ,
  ("GET", "/api/dashcam/routes"): READ,
  ("GET", "/api/dashcam/recent"): READ,
  ("GET", "/api/dashcam/segments/{route}"): READ,
  # What came up in a drive: alert texts and times, no position. The logs are read only while the car is parked or off.
  ("GET", "/api/dashcam/timeline/{route}"): READ,
  # Video is a remux of the small qcamera file (no re-encode) and thumbnails a single frame: fine while driving.
  # Previews re-encode (360p, 4 fps), so they stay offroad.
  ("GET", "/api/dashcam/thumbnail/{segment}"): READ,
  ("GET", "/api/dashcam/preview/{segment}"): READ_OFFROAD,
  ("GET", "/api/dashcam/video/{segment}"): READ,
  ("GET", "/api/dashcam/read-state"): READ,
  ("POST", "/api/dashcam/read-state"): WRITE,
  # Log upload goes only to the server saved in web settings, which remote pages cannot change.
  ("GET", "/api/dashcam/upload/job"): READ,
  ("POST", "/api/dashcam/upload"): WRITE,
  ("POST", "/api/dashcam/upload/start"): WRITE,
  ("POST", "/api/dashcam/upload/cancel"): WRITE,
  ("POST", "/api/dashcam/upload/summary"): WRITE,
  ("POST", "/api/dashcam/upload/test"): WRITE,
  ("GET", "/api/screenrecord/videos"): READ,
  ("GET", "/api/screenrecord/info/{file_id}"): READ,
  ("GET", "/api/screenrecord/thumbnail/{file_id}"): READ,
  ("GET", "/api/screenrecord/video/{file_id}"): READ,
  ("GET", "/api/screenrecord/download/{file_id}"): READ,
  ("GET", "/ws/compact_state"): WRITE,
  # The drive screen's high-beam buttons (ObdHighBeamButton): five fast high-beam flashes, refused by obd_control
  # while a signal is on, and the held high beam (ObdHighBeamLamp) on/off; remote too by the owner's choice (2026-12-14).
  ("POST", "/api/obd/high_beam"): WRITE,
  ("GET", "/api/obd/high_beam/lamp"): READ,
  ("POST", "/api/obd/high_beam/lamp"): WRITE,
  # The drive screen's reverse-lamp buttons (ObdReverseButton): ObdReverseLamp on/off and five fast flashes; remote too
  # (owner, 2026-12-14).
  ("GET", "/api/obd/reverse_lamp"): READ,
  ("POST", "/api/obd/reverse_lamp"): WRITE,
  ("POST", "/api/obd/reverse_lamp/blink"): WRITE,
  # The drive screen's hazard and lane-change buttons (ObdTurnButtons): remote too (owner, 2026-12-16). A lane-change
  # press carries its tap time and is refused when it took over 1.5 s to arrive (features/obd_turn_buttons.py); the
  # change itself starts only once the dongle confirms the flash, under the lever's conditions.
  ("GET", "/api/obd/hazard"): READ,
  ("POST", "/api/obd/hazard"): WRITE,
  ("POST", "/api/obd/lane_change"): WRITE,
  # The remote window's cruise set-speed buttons (features/cruise_speed_buttons.py), like the lane-change buttons: a
  # press older than 1.5 s or older than one its page already sent is refused; the car takes it only while engaged.
  ("GET", "/api/cruise/speed_step"): READ,
  ("POST", "/api/cruise/speed_step"): WRITE,
  ("POST", "/remote/api/logout"): WRITE,
}
# Route parameters that are further limited remotely.
REMOTE_ROUTE_PARAMS: dict[str, dict[str, frozenset[str]]] = {}

# JSON answers that carry more than a remote page needs are trimmed on the way out (the index page bootstrap
# uses the same filter in features/static.py).
REMOTE_RESPONSE_FILTERS = {
  "/api/settings/snapshot": filter_settings_snapshot,
  "/api/web_settings": filter_web_settings_answer,
  "/api/dashcam/upload": filter_upload_answer,
  "/api/dashcam/upload/start": filter_upload_answer,
  "/api/dashcam/upload/job": filter_upload_answer,
  "/api/dashcam/upload/cancel": filter_upload_answer,
  "/api/dashcam/upload/summary": filter_upload_summary_answer,
  "/api/dashcam/upload/test": filter_upload_test_answer,
  "/api/vision_test/status": filter_vision_test_status,
  "/api/egpu/model": filter_egpu_status,
  "/api/internal_model": filter_internal_model_status,
}

# Settings a remote session may still not write, even though they are in the catalog: they start or widen control
# (steering without engagement, auto engage or auto cruise, soft hold re-engage, low-speed steering,
# remote/joystick/maneuver control, alpha or camera-SCC or pedal long), loosen driver monitoring or the door/seatbelt
# no-entry checks, inject test CAN traffic, alerts or auto-stop button presses, hide cluster faults, or change
# radar/hardware/CAN bus or camera/model setup. Tuning values stay writable (owner's choice; Codex review4 R2,
# review5 #1). tests/test_remote_gate.py keeps its own expected list and checks every name is still a real param.
REMOTE_DENY_WRITE_PARAMS = frozenset({
  "Rc2RemoteControl", "JoystickDebugMode", "LongitudinalManeuverMode", "AlphaLongitudinalEnabled",
  "AlwaysLateral", "AutoEngage", "DisableMinSteerSpeed", "AutoCruiseControl", "SoftHoldOnCancel",
  "DriverMonitoringEnabled", "DriverMonitoringMode", "SimulationIgnorePhoneDM", "MuteDoor", "MuteSeatbelt",
  "CruiseButtonTest1", "CruiseButtonTest2", "CruiseButtonTest3", "FcwWarningTest", "AutoStopOff", "CanfdDebug",
  "EnableRadarTracks", "EnableCornerRadar", "RadarTrackFlip", "HardwareC3xLite", "HyundaiCanfdClusterDirectTx",
  "HyundaiCameraSCC", "CanfdHDA2", "IsLdwsCar", "BoltPedalLongMode", "UseWideCamera", "InternalModelLiveSwitch",
  "ObdLampTest",
})
# Device page toggles (not in the settings catalog) a remote session may write. SSH/ADB and the control-path keys
# above stay local.
REMOTE_EXTRA_WRITE_PARAMS = frozenset({
  "ExperimentalMode", "ExperimentalModeConfirmed", "IsLdwEnabled", "DisengageOnAccelerator", "AlwaysOnDM",
  "RecordFront", "RecordAudio", "IsMetric", "LanguageSetting", "OpenpilotEnabledToggle", "LongitudinalPersonality",
})



def _bool_value(value) -> bool:
  return type(value) is bool or (type(value) is int and value in (0, 1)) or (type(value) is str and value in ("0", "1"))


def _personality_value(value) -> bool:
  # log.capnp LongitudinalPersonality: aggressive 0, standard 1, relaxed 2, moreRelaxed 3. selfdrived looks the value
  # up in a map without a range check, so anything else must never be stored.
  return (type(value) is int and 0 <= value <= 3) or (type(value) is str and value in ("0", "1", "2", "3"))


def _language_codes() -> frozenset[str]:
  # The device UI's language list (selfdrive/ui/translations/languages.json); read directly, since importing the
  # UI's multilang module loads translations and Params as a side effect.
  try:
    with open(Path(__file__).resolve().parents[2] / "ui" / "translations" / "languages.json", encoding="utf-8") as f:
      return frozenset(str(v) for v in json.load(f).values())
  except Exception:
    return frozenset({"en", "de", "fr", "pt-BR", "es", "tr", "uk", "th", "zh-CHT", "zh-CHS", "ko", "ja"})


def _language_value(value) -> bool:
  return type(value) is str and value.removeprefix("main_") in _language_codes()


# Device params outside the catalog have no min/max there, so a remote write must carry a value of the param's own
# type and range (anything else is refused before it is stored).
REMOTE_EXTRA_WRITE_VALUES = dict.fromkeys(REMOTE_EXTRA_WRITE_PARAMS, _bool_value)
REMOTE_EXTRA_WRITE_VALUES["LongitudinalPersonality"] = _personality_value
REMOTE_EXTRA_WRITE_VALUES["LanguageSetting"] = _language_value


def _up_to(limit: int):
  allowed = range(limit + 1)
  texts = frozenset(str(v) for v in allowed)
  return lambda value: (type(value) is int and value in allowed) or (type(value) is str and value in texts)


# Catalog settings a remote session may write only up to REMOTE_CATALOG_MAX (see remote_filters).
REMOTE_CATALOG_WRITE_VALUES = {name: _up_to(limit) for name, limit in REMOTE_CATALOG_MAX.items()}

PUBLIC_STATIC_EXT = (".js", ".mjs", ".css", ".png", ".jpg", ".jpeg", ".gif", ".svg", ".webp", ".ico", ".woff",
                     ".woff2", ".ttf", ".otf", ".glb", ".gltf", ".bin", ".wasm", ".mp3", ".wav", ".ogg", ".json")
_PUBLIC = {("GET", "/remote/login"), ("POST", "/remote/api/login"), ("GET", "/health")}
_SECURITY_HEADERS = {
  "X-Frame-Options": "DENY",
  "X-Content-Type-Options": "nosniff",
  "Referrer-Policy": "no-referrer",
  "Content-Security-Policy": "frame-ancestors 'none'",
}
LOGIN_MAX_BODY = 4096
LOGIN_WAITERS_MAX = 8
REVOKE_CHECK_S = 1.0
IDENTITY_TTL_S = 10.0


def is_remote(request: web.Request) -> bool:
  """Remote unless the accepting socket is readable and is not the remote listener."""
  transport = request.transport
  sock = transport.get_extra_info("sockname") if transport is not None else None
  if not isinstance(sock, tuple) or len(sock) < 2 or not isinstance(sock[1], int):
    return True
  return sock[1] == REMOTE_PORT


def _runtime(app: web.Application) -> dict:
  return app[STATE_KEY]


def _dongle_id(app: web.Application) -> str | None:
  rt = _runtime(app)
  now = time.monotonic()
  if now - rt.get("dongle_at", -1e9) < IDENTITY_TTL_S:
    return rt.get("dongle")
  value = None
  params = app.get("params")
  if params is not None:
    try:
      raw = params.get("DongleId")
      value = raw.decode("utf-8", "ignore") if isinstance(raw, bytes) else raw
    except Exception:
      value = None
  value = value if isinstance(value, str) and len(value) == 16 else None
  rt["dongle"], rt["dongle_at"] = value, now
  return value


def _expected_host(app: web.Application, store: RemoteStore) -> str | None:
  """The registered hostname, only while it still belongs to this device's DongleId (a cloned /data fails)."""
  state = store.state()
  host = state.get("hostname")
  dongle = _dongle_id(app)
  if not isinstance(host, str) or not dongle or state.get("dongle_id") != dongle:
    return None
  if host != remote_tunnel.hostname_for(dongle):
    return None
  return host


def _origin_ok(request: web.Request, host: str) -> bool:
  return request.headers.get("Origin") == f"https://{host}"


def _client_id(request: web.Request) -> str:
  value = request.headers.get("CF-Connecting-IP", "")
  try:
    return str(ipaddress.ip_address(value.strip()))
  except ValueError:
    return "unknown"


DENY_LOG_INTERVAL_S = 60.0


def _remote_deny(request: web.Request, status: int, error: str) -> web.Response:
  # A line per refused remote request kind (method, route pattern, reason; no query, body or cookie), at most once a
  # minute each, with how many were held back, so a page polling a refused route cannot flood the log.
  route = request.match_info.route
  pattern = route.resource.canonical if route is not None and route.resource is not None else "?"
  key = f"{status} {error} {request.method} {pattern}"
  seen = _runtime(request.app).setdefault("deny_log", {})
  now = time.monotonic()
  last, held = seen.get(key, (None, 0))
  if last is None or now - last >= DENY_LOG_INTERVAL_S:
    extra = f" (+{held} more)" if held else ""
    print(f"[carrot_remote] deny {key}{extra}", flush=True)
    seen[key] = (now, 0)
  else:
    seen[key] = (last, held + 1)
  return _deny(status, error)


def _deny(status: int, error: str, **extra) -> web.Response:
  return web.json_response({"ok": False, "error": error, **extra}, status=status, headers={"Cache-Control": "no-store"})


def _wants_html(request: web.Request) -> bool:
  return request.method in ("GET", "HEAD") and "text/html" in request.headers.get("Accept", "")


def _flag(params, key: str) -> bool | None:
  """A boolean Param as True/False; None when missing or unreadable. The device's Params returns bool for BOOL keys,
  older or test ones bytes/str ("1"/"0")."""
  value = params.get(key)
  if isinstance(value, bool):
    return value
  if isinstance(value, bytes):
    value = value.decode("utf-8", "ignore")
  if isinstance(value, str):
    value = value.strip()
    return True if value == "1" else False if value == "0" else None
  return None


def _is_onroad(request: web.Request) -> bool:
  """Offroad only when hardwared says so explicitly (IsOffroad true, IsOnroad not true); anything missing or odd is
  treated as driving."""
  params = request.app.get("params")
  if params is None:
    return True
  try:
    return not (_flag(params, "IsOffroad") is True and _flag(params, "IsOnroad") is not True)
  except Exception:
    return True


def _catalog_names() -> frozenset[str]:
  try:
    from .services.settings import get_settings_cached
    _, _, by_name, _ = get_settings_cached()
    return frozenset(by_name)
  except Exception:
    return frozenset()


def _param_read_allowed(name: str, catalog: frozenset[str]) -> bool:
  return name in catalog or name in REMOTE_EXTRA_READ_PARAMS


async def _route_params_allowed(request: web.Request, canonical: str) -> str | None:
  """Returns an error code when a parameter, query or body field is not allowed remotely."""
  for key, allowed in REMOTE_ROUTE_PARAMS.get(canonical, {}).items():
    if request.match_info.get(key) not in allowed:
      return "not_available_remotely"
  if canonical == "/api/params_bulk":
    names = [n for n in request.query.get("names", "").split(",") if n]
    catalog = _catalog_names()
    if not names or not any(_param_read_allowed(n, catalog) for n in names):
      return "param_not_available_remotely"
  elif canonical == "/api/param_set":
    if request.content_type != "application/json" or (request.content_length or 0) > 65536:
      return "bad_request"
    try:
      body = json.loads(await request.read())
    except Exception:
      return "bad_request"
    name = body.get("name") if isinstance(body, dict) else None
    writable = isinstance(name, str) and (name in _catalog_names() or name in REMOTE_EXTRA_WRITE_PARAMS)
    if not writable or name in REMOTE_DENY_WRITE_PARAMS:
      return "param_not_available_remotely"
    check = REMOTE_EXTRA_WRITE_VALUES.get(name) or REMOTE_CATALOG_WRITE_VALUES.get(name)
    if check is not None and not check(body.get("value")):
      return "bad_value"
  elif canonical == "/api/web_settings" and request.method == "POST":
    if request.content_type != "application/json" or (request.content_length or 0) > 65536:
      return "bad_request"
    try:
      body = json.loads(await request.read())
    except Exception:
      return "bad_request"
    if not isinstance(body, dict) or any(is_private_web_setting(k) for k in body):
      return "setting_not_available_remotely"
  return None


def _public_static(request: web.Request, resource) -> bool:
  if not isinstance(resource, StaticResource) or request.method not in ("GET", "HEAD"):
    return False
  path = request.path
  return path.lower().endswith(PUBLIC_STATIC_EXT) and "/." not in path


def _immutable_ok(request: web.Request) -> bool:
  """Only a version query that matches the file's real fingerprint may be cached for a year."""
  version = request.query.get("v")
  if not version or len(request.query.getall("v", [])) != 1:
    return False
  try:
    from .config import WEB_DIR
    from .services.static_assets import fingerprint_static_asset
    return fingerprint_static_asset(str(WEB_DIR), request.path) == version
  except Exception:
    return False


def _still_allowed(store: RemoteStore, token: str | None) -> bool:
  return store.enabled() and store.session_valid(token)


async def _close_when_revoked(request: web.Request, store: RemoteStore, token: str | None) -> None:
  while True:
    await asyncio.sleep(REVOKE_CHECK_S)
    if not _still_allowed(store, token):
      if request.transport is not None:
        request.transport.close()
      return


async def _run_revocable(request: web.Request, handler, store: RemoteStore, token: str | None, send: bool):
  """Run a remote handler, cancelling it when remote access is turned off or the session ends meanwhile. When
  `send`, the answer's own sending is watched too: aiohttp sends a FileResponse only at prepare(), after this
  middleware returned, so prepare() is wrapped to close the connection once access ends."""
  task = asyncio.ensure_future(handler(request))
  while True:
    done, _ = await asyncio.wait({task}, timeout=REVOKE_CHECK_S)
    if done:
      break
    if not _still_allowed(store, token):
      task.cancel()
      try:
        await task
      except BaseException:
        pass
      if request.transport is not None:
        request.transport.close()
      return _deny(401, "session_ended")
  resp = task.result()
  if send and isinstance(resp, web.StreamResponse) and not resp.prepared:
    original_prepare = resp.prepare

    async def watched_prepare(req):
      if not _still_allowed(store, token):
        if req.transport is not None:
          req.transport.close()
        raise ConnectionResetError("remote access ended")
      watcher = asyncio.ensure_future(_close_when_revoked(req, store, token))
      try:
        return await original_prepare(req)
      finally:
        watcher.cancel()
    resp.prepare = watched_prepare
  return resp


@web.middleware
async def remote_gate_mw(request: web.Request, handler):
  if not is_remote(request):
    if request.path.startswith("/remote/"):
      raise web.HTTPNotFound()
    return await handler(request)

  request["carrot_remote"] = True
  store: RemoteStore = request.app[STORE_KEY]
  host = _expected_host(request.app, store)
  if not store.enabled() or host is None or not store.has_password() or request.host.lower() != host:
    return _remote_deny(request, 404, "remote_off")
  raw = request.rel_url.raw_path
  low = raw.lower()
  if ".." in raw or "//" in raw or "\\" in raw or "%2e" in low or "%2f" in low or "%5c" in low or "%00" in low:
    return _remote_deny(request, 400, "bad_path")

  method = "GET" if request.method == "HEAD" else request.method
  route = request.match_info.route
  resource = route.resource if route is not None else None
  canonical = resource.canonical if resource is not None else ""

  if (method, canonical) in _PUBLIC:
    return await handler(request)
  if _public_static(request, resource):
    request["carrot_remote_public"] = True
    resp = await handler(request)
    if resp.status == 200 and _immutable_ok(request):
      resp.headers["Cache-Control"] = "public, max-age=31536000, immutable"
    else:
      request["carrot_remote_public"] = False
    return resp

  token = request.cookies.get(SESSION_COOKIE)
  if not store.session_valid(token):
    if _wants_html(request):
      raise web.HTTPFound("/remote/login")
    return _remote_deny(request, 401, "login_required")
  request["carrot_remote_session"] = True
  policy = REMOTE_ROUTES.get((method, canonical))
  if isinstance(resource, StaticResource) and method == "GET" and request.path.endswith(".html"):
    policy = READ  # other app pages of the static tree; directory listings stay refused
  if policy is None:
    return _remote_deny(request, 403, "not_available_remotely")
  if policy in (WRITE, OFFROAD) and not _origin_ok(request, host):
    return _remote_deny(request, 403, "bad_origin")
  if policy in (OFFROAD, READ_OFFROAD) and _is_onroad(request):
    return _remote_deny(request, 409, "offroad_only")
  error = await _route_params_allowed(request, canonical)
  if error:
    return _remote_deny(request, 400 if error in ("bad_request", "bad_value") else 403, error)
  trim = REMOTE_RESPONSE_FILTERS.get(canonical)
  if canonical == "/api/params_bulk":
    # Answer the allowed names and leave the others out, instead of failing the whole read (the device page asks
    # for the serial among its fields).
    catalog = _catalog_names()
    names = [n for n in request.query.get("names", "").split(",") if n and _param_read_allowed(n, catalog)]
    request = request.clone(rel_url=request.rel_url.with_query({"names": ",".join(names)}))
  # Logout ends its own session, so its answer is the one send that must not be cut off.
  resp = await _run_revocable(request, handler, store, token, send=trim is None and canonical != "/remote/api/logout")
  if trim is not None and isinstance(resp, web.Response) and not resp.prepared:
    try:
      payload = json.loads(resp.body) if resp.body else None
    except (TypeError, ValueError):
      payload = None
    if not isinstance(payload, dict):
      return _deny(502, "unfilterable_response")
    return web.json_response(trim(payload), status=resp.status)
  return resp


async def _remote_response_headers(request: web.Request, response: web.StreamResponse) -> None:
  """Runs for every response just before its headers go out, streams and WebSockets included."""
  if not request.get("carrot_remote"):
    return
  for k, v in _SECURITY_HEADERS.items():
    response.headers[k] = v
  if not request.get("carrot_remote_public"):
    response.headers["Cache-Control"] = "no-store, private"
    response.headers.pop("ETag", None)
    response.headers.pop("Last-Modified", None)


LOGIN_PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><meta name="robots" content="noindex">
<title>웹설정 원격 로그인</title>
<style>
:root{color-scheme:light dark;--bg:#f6f4f1;--fg:#1d1b19;--muted:#6b645d;--card:#fff;--line:#ddd6cf;--accent:#e8731c}
@media (prefers-color-scheme:dark){:root{--bg:#141210;--fg:#f1ece6;--muted:#a49b92;--card:#1f1c19;--line:#38322c}}
body{margin:0;min-height:100vh;display:grid;place-items:center;background:var(--bg);color:var(--fg);
font:16px/1.5 system-ui,-apple-system,"Apple SD Gothic Neo",sans-serif;padding:16px;box-sizing:border-box}
form{width:100%;max-width:22rem;background:var(--card);border:1px solid var(--line);border-radius:14px;padding:24px;
display:grid;gap:12px}
h1{font-size:1.2rem;margin:0}p{margin:0;color:var(--muted);font-size:.9rem}
input{font:inherit;padding:10px 12px;border:1px solid var(--line);border-radius:10px;background:transparent;color:inherit}
button{font:inherit;padding:10px;border:0;border-radius:10px;background:var(--accent);color:#fff;font-weight:600}
#msg{min-height:1.2em;color:#d23c2c;font-size:.9rem}
</style></head><body>
<form id="f"><h1>웹설정 원격 접속</h1><p>기기에서 정한 원격 비밀번호를 넣으세요.</p>
<input id="pw" type="password" autocomplete="current-password" required minlength="8" maxlength="128" autofocus>
<button type="submit">로그인</button><div id="msg" role="status"></div></form>
<script>
document.getElementById('f').addEventListener('submit', async (e) => {
  e.preventDefault();
  const msg = document.getElementById('msg');
  msg.textContent = '';
  try {
    const r = await fetch('/remote/api/login', {method: 'POST', credentials: 'same-origin',
      headers: {'Content-Type': 'application/json'}, body: JSON.stringify({password: document.getElementById('pw').value})});
    const d = await r.json().catch(() => ({}));
    if (r.ok) { location.replace('/'); return; }
    const why = {401: '비밀번호가 맞지 않습니다.', 403: '이 주소에서는 로그인할 수 없습니다. 주소창의 주소를 확인하세요.',
      409: '그사이 원격 접속 설정이 바뀌었습니다. 다시 로그인하세요.', 413: '요청이 너무 크거나 늦게 도착했습니다. 다시 시도하세요.',
      404: '원격 접속이 꺼져 있습니다.'};
    if (r.status === 429) msg.textContent = '잠시 뒤에 다시 하세요. (' + Math.ceil(d.retry_after || 60) + '초)';
    else msg.textContent = (why[r.status] || '로그인하지 못했습니다.') + ' [' + r.status + (d.error ? ' ' + d.error : '') + ']';
  } catch (_) { msg.textContent = '기기에 연결하지 못했습니다.'; }
});
</script></body></html>"""


async def handle_login_page(request: web.Request) -> web.Response:
  return web.Response(text=LOGIN_PAGE, content_type="text/html")


async def _read_limited(request: web.Request, limit: int, timeout_s: float = 5.0) -> bytes | None:
  """The whole body up to `limit` bytes within `timeout_s`, however it is split; None when larger or late."""
  if (request.content_length or 0) > limit:
    return None
  buf = bytearray()

  async def read_all() -> bool:
    while True:
      chunk = await request.content.read(4096)
      if not chunk:
        return True
      buf.extend(chunk)
      if len(buf) > limit:
        return False

  try:
    complete = await asyncio.wait_for(read_all(), timeout=timeout_s)
  except (TimeoutError, OSError):
    return None
  return bytes(buf) if complete else None


def _login_result(client: str, status: int, error: str, **extra) -> web.Response:
  # One line per attempt in the server log: outcome and client only, never the password.
  print(f"[carrot_remote] login {status} {error} client={client}", flush=True)
  return _deny(status, error, **extra)


async def handle_login(request: web.Request) -> web.Response:
  store: RemoteStore = request.app[STORE_KEY]
  limiter: LoginLimiter = request.app[LIMITER_KEY]
  rt = _runtime(request.app)
  host = _expected_host(request.app, store)
  client = _client_id(request)
  if host is None or not _origin_ok(request, host) or request.content_type != "application/json":
    return _login_result(client, 403, "bad_origin")
  wait = limiter.retry_after(client)
  if wait > 0:
    return _login_result(client, 429, "locked", retry_after=round(wait))
  raw = await _read_limited(request, LOGIN_MAX_BODY)
  if raw is None:
    return _login_result(client, 413, "too_large")
  try:
    body = json.loads(raw)
    password = body.get("password") if isinstance(body, dict) else None
  except ValueError:
    password = None
  if not isinstance(password, str) or not password or len(password) > PASSWORD_MAX_LEN:
    limiter.failure(client)
    return _login_result(client, 401, "wrong_password")
  if rt["login_waiters"] >= LOGIN_WAITERS_MAX:
    return _login_result(client, 429, "busy", retry_after=5)
  arrived_generation = store.auth_generation()  # a turn-off or "log out all" while this waits voids it
  rt["login_waiters"] += 1
  try:
    async with rt["login_slot"]:
      wait = limiter.retry_after(client)
      if wait > 0:
        return _login_result(client, 429, "locked", retry_after=round(wait))
      # Generation and password from one consistent read; the session is issued only if that generation is still
      # current, so a password change that lands during the check leaves this login without a session.
      generation, record = await asyncio.to_thread(store.password_snapshot)
      if generation != arrived_generation:
        return _login_result(client, 409, "auth_changed")
      ok = await asyncio.to_thread(store.check_password, record, password)
  finally:
    rt["login_waiters"] -= 1
  if not ok:
    limiter.failure(client)
    return _login_result(client, 401, "wrong_password")
  limiter.success(client)
  token = store.create_session(generation, require_enabled=True)
  if token is None:  # password changed, logged out all or turned off while this login was being checked
    return _login_result(client, 409, "auth_changed")
  print(f"[carrot_remote] login 200 ok client={client}", flush=True)
  resp = web.json_response({"ok": True})
  resp.set_cookie(SESSION_COOKIE, token, max_age=SESSION_TTL_S, path="/", secure=True, httponly=True, samesite="Strict")
  return resp


async def handle_logout(request: web.Request) -> web.Response:
  store: RemoteStore = request.app[STORE_KEY]
  store.revoke_session(request.cookies.get(SESSION_COOKIE))
  resp = web.json_response({"ok": True})
  resp.del_cookie(SESSION_COOKIE, path="/", secure=True, httponly=True, samesite="Strict")
  return resp


# ----- local-only management (port 7000) -----

def _local_host_ok(host: str) -> bool:
  """Hosts a browser uses to reach the device itself; a DNS-rebinding page carries its own domain instead."""
  name = host.rsplit(":", 1)[0] if host.count(":") == 1 else host
  name = name.strip("[]").lower().rstrip(".")
  if not name:
    return False
  try:
    ipaddress.ip_address(name)
    return True
  except ValueError:
    pass
  return name == "localhost" or "." not in name or name.endswith(".ts.net")


def _local_peer_ok(request: web.Request) -> bool:
  try:
    peer = ipaddress.ip_address((request.remote or "").split("%")[0])
  except ValueError:
    return False
  return peer.is_private or peer.is_loopback or peer.is_link_local or peer in ipaddress.ip_network("100.64.0.0/10")


def _local_ok(request: web.Request, write: bool) -> bool:
  if is_remote(request) or not _local_peer_ok(request) or not _local_host_ok(request.host):
    return False
  if not write:
    return True
  if request.content_type != "application/json":
    return False
  return request.headers.get("Origin") in (f"http://{request.host}", f"https://{request.host}")


def _status(request: web.Request) -> dict:
  store: RemoteStore = request.app[STORE_KEY]
  st = remote_tunnel.status(store, _dongle_id(request.app))
  task = _runtime(request.app).get("enable_task")
  st["busy"] = task is not None and not task.done()
  return st


async def api_remote_status(request: web.Request) -> web.Response:
  if not _local_ok(request, write=False):
    return _deny(403, "local_only")
  return web.json_response({"ok": True, **_status(request)}, headers={"Cache-Control": "no-store"})


async def api_remote_password(request: web.Request) -> web.Response:
  if not _local_ok(request, write=True):
    return _deny(403, "local_only")
  store: RemoteStore = request.app[STORE_KEY]
  raw = await _read_limited(request, LOGIN_MAX_BODY)
  try:
    body = json.loads(raw) if raw is not None else None
    password = body.get("password") if isinstance(body, dict) else None
    await asyncio.to_thread(store.set_password, password)
  except ValueError as exc:
    return _deny(400, str(exc))
  return web.json_response({"ok": True, **_status(request)})


async def api_remote_enable(request: web.Request) -> web.Response:
  if not _local_ok(request, write=True):
    return _deny(403, "local_only")
  store: RemoteStore = request.app[STORE_KEY]
  if not store.has_password():
    return _deny(400, "password_required")
  dongle = _dongle_id(request.app)
  if not dongle:
    return _deny(400, "no_dongle_id")
  rt = _runtime(request.app)
  task = rt.get("enable_task")
  if task is None or task.done():
    generation = rt["generation"] = rt.get("generation", 0) + 1

    async def run():
      try:
        await asyncio.to_thread(remote_tunnel.enable, store, dongle,
                                should_enable=lambda: rt.get("generation") == generation)
      except remote_tunnel.RemoteError:
        pass
    rt["enable_task"] = asyncio.create_task(run())
  return web.json_response({"ok": True, **_status(request)}, status=202)


async def api_remote_disable(request: web.Request) -> web.Response:
  if not _local_ok(request, write=True):
    return _deny(403, "local_only")
  rt = _runtime(request.app)

  def bump():  # under the store lock, so an enable still running cannot turn it back on afterwards
    rt["generation"] = rt.get("generation", 0) + 1
  remote_tunnel.disable(request.app[STORE_KEY], before=bump)
  return web.json_response({"ok": True, **_status(request)})


async def api_remote_logout_all(request: web.Request) -> web.Response:
  if not _local_ok(request, write=True):
    return _deny(403, "local_only")
  request.app[STORE_KEY].revoke_all_sessions()
  return web.json_response({"ok": True, **_status(request)})


def register(app: web.Application, store: RemoteStore | None = None, limiter: LoginLimiter | None = None) -> None:
  app[STORE_KEY] = store or RemoteStore()
  app[LIMITER_KEY] = limiter or LoginLimiter(clock=time.monotonic)
  app[STATE_KEY] = {"login_slot": asyncio.Semaphore(1), "login_waiters": 0, "generation": 0}
  app.on_response_prepare.append(_remote_response_headers)
  app.router.add_get("/remote/login", handle_login_page)
  app.router.add_post("/remote/api/login", handle_login)
  app.router.add_post("/remote/api/logout", handle_logout)
  app.router.add_get("/api/remote_access/status", api_remote_status)
  app.router.add_post("/api/remote_access/password", api_remote_password)
  app.router.add_post("/api/remote_access/enable", api_remote_enable)
  app.router.add_post("/api/remote_access/disable", api_remote_disable)
  app.router.add_post("/api/remote_access/logout_all", api_remote_logout_all)

