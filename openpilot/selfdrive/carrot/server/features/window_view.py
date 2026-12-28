"""Where the front windows are in the driver camera's picture, for the external HUD's window view (cluster/cluster_window.py).

GET /api/window_view: the saved windows ("area", null when none are), and the usual ones and the lens by the camera's picture size.
POST /api/window_view/photo: one picture of the driver camera as it is now (services/window_photo.py), with the camera's size in
X-Camera-Size and in X-Camera-Gain how much brighter it has been made. In a parked car it switches the camera on for some seconds, so it
is a POST, and one at a time. The picture is not kept.
POST /api/window_view/area {"left": [[x, y] x 4], "right": [...]} saves them, {"reset": true} goes back to the usual ones.
"""
from __future__ import annotations

import asyncio
import json
import os
from pathlib import Path
import sys
from urllib.parse import urlsplit

from aiohttp import web

from openpilot.selfdrive.carrot.cluster import cluster_window

ROOT = Path(__file__).resolve().parents[5]
PHOTO = Path(__file__).resolve().parents[1] / "services/window_photo.py"
PHOTO_S, STOP_S = 30.0, 5.0
VIEW = "IsDriverViewEnabled"
_photo = {"busy": False}


def _params():
  from openpilot.common.params import Params   # native: on the device only
  return Params()


def _read(params) -> dict | None:
  try:
    return cluster_window.read_area(params.get(cluster_window.AREA_PARAM))
  except Exception:                            # not built since the setting is there
    return None


def _cross_site(request: web.Request) -> bool:
  origin = request.headers.get("Origin")
  return bool(origin and urlsplit(origin).netloc != request.host) or request.headers.get("Sec-Fetch-Site") == "cross-site"


def _refuse(error: str, code: str, status: int) -> web.Response:
  return web.json_response({"ok": False, "error": error, "error_code": code}, status=status)


def _state(params) -> dict:
  usual, lenses = ({"x".join(map(str, size)): of for size, of in known.items()} for known in (cluster_window.DEFAULT_AREA, cluster_window.LENSES))
  return {"ok": True, "area": _read(params), "usual": usual, "lenses": lenses}


async def api_window_view(_request: web.Request) -> web.Response:
  return web.json_response(await asyncio.to_thread(lambda: _state(_params())))


async def api_window_area(request: web.Request) -> web.Response:
  if _cross_site(request):
    return _refuse("same-origin requests only", "window_view_origin", 403)
  try:
    body = await request.json()
  except ValueError:
    body = None
  if not isinstance(body, dict):
    return _refuse("json object required", "window_view_area", 400)
  if body.get("reset") is True:
    text = ""
  else:
    area = cluster_window.read_area(body)
    if area is None or set(area) != set(cluster_window.SIDES):
      return _refuse("each window needs four corners in their order", "window_view_area", 400)
    text = cluster_window.write_area(area)

  def save():
    params = _params()
    params.put(cluster_window.AREA_PARAM, text)
    return params
  try:
    params = await asyncio.to_thread(save)
  except Exception as exc:
    return _refuse(f"could not save: {type(exc).__name__}", "window_view_save", 500)
  state = await asyncio.to_thread(_state, params)
  if (state["area"] is None) != (not text):    # a write that failed is not reported as done
    return _refuse("could not save", "window_view_save", 500)
  return web.json_response(state)


async def _take_photo() -> bytes:
  viewed = await asyncio.to_thread(lambda: _params().get_bool(VIEW))
  path = os.pathsep.join(filter(None, (str(ROOT / "pydeps"), str(ROOT), os.environ.get("PYTHONPATH"))))
  process = await asyncio.create_subprocess_exec(sys.executable, "-P", str(PHOTO), stdout=asyncio.subprocess.PIPE,
                                                 env={**os.environ, "PYTHONPATH": path})
  try:
    out, _ = await asyncio.wait_for(process.communicate(), PHOTO_S)
  except (TimeoutError, asyncio.CancelledError):
    process.terminate()                        # it switches the camera off again
    try:
      await asyncio.wait_for(process.wait(), STOP_S)
    except TimeoutError:
      process.kill()
      await process.wait()
    raise
  finally:
    if not viewed and (process.returncode is None or process.returncode < 0):      # killed, by us or for its memory: it could not switch it
      await asyncio.to_thread(lambda: _params().put_bool(VIEW, False))             # off, and the car would not start to drive (hardwared)
  if process.returncode != 0:
    raise RuntimeError("the driver camera gave no picture")
  return out


async def api_window_photo(request: web.Request) -> web.Response:
  if _cross_site(request):
    return _refuse("same-origin requests only", "window_view_origin", 403)
  if _photo["busy"]:
    return _refuse("a picture is being taken", "window_view_busy", 409)
  _photo["busy"] = True
  try:
    head, _, picture = (await _take_photo()).partition(b"\n")
    told = json.loads(head)
    (width, height), gain = told["size"], float(told.get("gain", 1.0))
  except (TimeoutError, RuntimeError, OSError, ValueError, KeyError, TypeError) as exc:
    return _refuse(str(exc) or "the driver camera gave no picture", "window_view_photo", 503)
  finally:
    _photo["busy"] = False
  return web.Response(body=picture, content_type="image/jpeg",
                      headers={"Cache-Control": "no-store", "X-Camera-Size": f"{int(width)}x{int(height)}", "X-Camera-Gain": f"{gain:.3f}"})


def register(app: web.Application) -> None:
  app.router.add_get("/api/window_view", api_window_view)
  app.router.add_post("/api/window_view/area", api_window_area)
  app.router.add_post("/api/window_view/photo", api_window_photo)
