"""Carrot web: choose the internal (comma GPU) driving model. See openpilot/selfdrive/modeld/internal_model.py."""
from __future__ import annotations

from typing import Any

from aiohttp import web

from openpilot.selfdrive.modeld import internal_model as im
from openpilot.system.manager import parked as _parked_state
from openpilot.system.manager.parked import parked_fresh as _parked_fresh, web_allowed as _web_allowed

from ..services.params import HAS_PARAMS, Params

RUNNING_PHASES = ("downloading", "verifying", "validating", "compiling")


def _params() -> Any | None:
  return Params() if HAS_PARAMS and Params is not None else None


def _params_bool(params: Any | None, key: str) -> bool:
  if params is None:
    return False
  try:
    return bool(params.get_bool(key))
  except Exception:
    return False


def _stopped_for() -> str | None:
  """The job the manager stopped the driving models for: a compile, or making a Jetson SSD (system/manager/parked.py)."""
  return _parked_state.stopped_for(_parked_state.read_state(max_age=_parked_state.WEB_STALE_S))


def _request_compile_now() -> bool:
  return _parked_state.request_compile_now()


def _ahead_work(key: str) -> dict[str, Any]:
  status = im.read_json(im.ahead_status_path())
  if status.get("model_id") != key:
    return {}
  done, total = status.get("downloaded_bytes"), status.get("total_bytes")
  running = status.get("phase") == "downloading" and isinstance(done, int) and isinstance(total, int) and total > 0
  return {"phase": status.get("phase"), "error_code": status.get("error_code"), "started_at": status.get("started_at"),
          "fraction": min(1.0, max(0.0, done / total)) if running else None}


def build_payload(params: Any | None = None) -> dict[str, Any]:
  requested = im.requested_model()
  status = im.read_json(im.status_path())
  if status.get("sha256") != requested.sha256:
    status = {}  # describes an earlier selection
  runtime = im.read_json(im.runtime_path())
  active = im.find(runtime.get("active_id")) or im.stock_model()
  onroad = _params_bool(params, "IsOnroad")
  engaged = _params_bool(params, "IsEngaged")
  parked = _parked_fresh()  # in P with the ignition on (manager, system/manager/parked.py)
  allowed = _web_allowed(not onroad)   # the car off, or parked
  stopped_for = _stopped_for()
  live_switch = _params_bool(params, "InternalModelLiveSwitch")
  downloaded, total = status.get("downloaded_bytes"), status.get("total_bytes")
  progress = None
  if status.get("phase") == "downloading" and isinstance(downloaded, int) and isinstance(total, int) and total > 0:
    progress = round(min(100.0, max(0.0, downloaded * 100.0 / total)), 1)
  return {
    "ok": True,
    "models": [{
      "id": m.id, "name": m.name, "size": m.size, "stock": m.stock,
      "recommended": m.recommended, "experimental": m.experimental, "prepared": im.prepared(m),
    } for m in im.CATALOG],
    "requested": requested.id,
    # asked for ahead of time and not compiled yet; what the manager does for one of them now
    "ahead": [{"id": key, "failed": problem, **_ahead_work(key)} for key, problem in im.ahead().items()],
    "phase": "stock" if requested.stock else status.get("phase", "waiting"),
    "error_code": status.get("error_code") if not requested.stock else None,
    "detail": status.get("detail") if not requested.stock else None,
    "downloaded_bytes": downloaded,
    "total_bytes": total,
    "progress": progress,
    "started_at": status.get("started_at"),
    "updated_at": status.get("updated_at"),
    # what modeld used at its last start, and why it fell back to the stock model if it did
    "active": active.id,
    # the selected model actually produced outputs in the last modeld start (not only waited behind an eGPU/Jetlink)
    "in_use": active.stock or bool(runtime.get("used")),
    "fallback_reason": runtime.get("fallback_reason") if runtime.get("sha256") == requested.sha256 else None,
    "onroad": onroad,
    "engaged": engaged,
    "parked": parked,
    # InternalModelLiveSwitch on: selecting is allowed while driving and modeld switches to a ready (compiled) model as
    # soon as nothing is engaged (modeld.LiveSwitch); a model that still has to be compiled waits for the parked
    # manager. Off (the default): only while parked, offroad or in P with the ignition on.
    "live_switch": live_switch,
    "can_select": live_switch or (allowed and not engaged),
    # the compile waits for memory with the ignition on: offer to stop the driving models and compile now (in P)
    "compile_now": stopped_for == _parked_state.COMPILE,
    # (this request's own deferral, not one left from an earlier selection; never with an eGPU, system/manager/parked.py)
    "can_compile_now": (parked and not engaged and stopped_for is None and not requested.stock
                        and status.get("phase") == "error" and status.get("error_code") == "deferred"
                        and status.get("token") == im.request_token()
                        and not any(_params_bool(params, key) for key in _parked_state.EGPU_PARAMS)),
  }


async def api_status(_request: web.Request) -> web.Response:
  return web.json_response(build_payload(_params()))


async def api_select(request: web.Request) -> web.Response:
  try:
    body = await request.json()
  except Exception:
    return web.json_response({"ok": False, "error": "invalid json"}, status=400)
  model = im.find(body.get("id") if isinstance(body, dict) else None)
  if model is None:
    return web.json_response({"ok": False, "error": "unknown model"}, status=400)
  params = _params()
  allowed = _web_allowed(not _params_bool(params, "IsOnroad"))
  if not _params_bool(params, "InternalModelLiveSwitch") and (not allowed or _params_bool(params, "IsEngaged")):
    return web.json_response({"ok": False, "error": "stop in P (or turn the ignition off) before changing the driving model"},
                             status=409)
  im.reset_runtime_block(model)
  im.write_request(model)
  return web.json_response(build_payload(params))


async def api_ahead(request: web.Request) -> web.Response:
  """Have a model compiled before it is selected, or not any more. Nothing changes in how the comma drives."""
  try:
    body = await request.json()
  except Exception:
    return web.json_response({"ok": False, "error": "invalid json"}, status=400)
  model = im.find(body.get("id") if isinstance(body, dict) else None)
  if model is None or model.stock or not isinstance(body.get("wanted"), bool):
    return web.json_response({"ok": False, "error": "unknown model"}, status=400)
  im.set_ahead(model, "" if body["wanted"] else None)
  return web.json_response(build_payload(_params()))


async def api_compile_now(_request: web.Request) -> web.Response:
  """Stop the driving and driver-monitoring models while the car stays in P so the waiting compile gets their memory.
  openpilot cannot engage until the compile ends or the car leaves P (system/manager/parked.py)."""
  params = _params()
  payload = build_payload(params)
  if not payload["can_compile_now"]:
    return web.json_response({"ok": False, "error": "only in P, not engaged, while the compile waits for memory"},
                             status=409)
  if not _request_compile_now():
    return web.json_response({"ok": False, "error": "stop in P first"}, status=409)
  return web.json_response(build_payload(params))


def register(app: web.Application) -> None:
  app.router.add_get("/api/internal_model", api_status)
  app.router.add_post("/api/internal_model/select", api_select)
  app.router.add_post("/api/internal_model/ahead", api_ahead)
  app.router.add_post("/api/internal_model/compile_now", api_compile_now)
