"""Carrot web reverse-lamp button: GET/POST /api/obd/reverse_lamp switch the reverse lamps of a GM car (ObdReverseLamp).

The drive screen shows the button while ObdReverseButton (and ObdControl, the master switch) is on. A press posts {"on": true|false}, which writes
ObdReverseLamp; obd_control then holds the reverse lamps lit through the OBD dongle in any gear (CPID 2A) or hands them
back with AE 00. ObdReverseLamp is cleared at both transitions; switching it on is refused with the car off, and
switching off always goes through (the button setting only gates on). GET answers the button state and whether
obd_control has them lit (STATUS_PATH "reverse"). POST /api/obd/reverse_lamp/blink asks obd_control for five fast
flashes (the press time goes to REV_BLINK_PATH, read like the high-beam button's). The remote tunnel lets all of them
through (remote_gate, session + exact Origin).
"""
from __future__ import annotations

import json
import os
import time
from urllib.parse import urlsplit

from aiohttp import web

from ..services.param_changes import append_param_change

STATUS_PATH = "/dev/shm/obd-control.json"  # obd_control.STATUS_PATH
REV_BLINK_PATH = "/dev/shm/obd-reverse-blink"   # obd_control.REV_BLINK_PATH


def _control_on(params) -> bool:
  """ObdControl, the OBD control master switch (obd_control.control_on): off hides the buttons and refuses presses.
  Read as on when this build's Params does not know the key yet."""
  try:
    return bool(params.get_bool("ObdControl"))
  except Exception:
    return True


def _button(params) -> bool:
  return params.get_bool("ObdReverseButton") and _control_on(params)


def _params():
  from openpilot.common.params import Params   # native: on the device only
  return Params()


def _engaged(request: web.Request) -> bool:
  try:
    from .system import is_drive_engaged
    return bool(is_drive_engaged(request))
  except Exception:
    return False


def _status(path: str = STATUS_PATH) -> dict:
  try:
    with open(path) as f:
      st = json.load(f)
  except (OSError, ValueError):
    return {}
  return st if isinstance(st, dict) else {}


def _state(params) -> dict:
  st = _status()
  return {"ok": True, "button": _button(params), "on": params.get_bool("ObdReverseLamp"),
          "lit": bool(st.get("reverse")), "blinking": bool(st.get("reverse_blink")),
          "connected": bool(st.get("connected"))}


def write_press(path: str = REV_BLINK_PATH, now=time.monotonic) -> None:
  tmp = f"{path}.{os.getpid()}.tmp"
  with open(tmp, "w") as f:
    f.write(f"{now():.6f}\n")   # time.monotonic(), the clock obd_control reads on the same device
  os.replace(tmp, path)


def _cross_site(request: web.Request) -> bool:
  """A write started from another site (the local listener has no session gate; features/bluetooth.py guards alike)."""
  origin = request.headers.get("Origin")
  return bool(origin and urlsplit(origin).netloc != request.host) or request.headers.get("Sec-Fetch-Site") == "cross-site"


async def api_obd_reverse_lamp_get(request: web.Request) -> web.Response:
  return web.json_response(_state(_params()))


async def api_obd_reverse_lamp_set(request: web.Request) -> web.Response:
  if _cross_site(request):
    return web.json_response({"ok": False, "error": "same-origin requests only"}, status=403)
  if request.content_type != "application/json":
    return web.json_response({"ok": False, "error": "application/json required"}, status=415)
  try:
    body = await request.json()
  except ValueError:
    return web.json_response({"ok": False, "error": "invalid json"}, status=400)
  on = body.get("on") if isinstance(body, dict) else None
  if not isinstance(on, bool):
    return web.json_response({"ok": False, "error": "on must be true or false"}, status=400)
  params = _params()
  if on and not _button(params):   # off always goes through: a hidden button must not keep them lit
    return web.json_response({"ok": False, "error": "reverse lamp button is off", "error_code": "obd_reverse_off"},
                             status=409)
  if on and not params.get_bool("IsOnroad"):
    return web.json_response({"ok": False, "error": "the car is off", "error_code": "obd_reverse_offroad"}, status=409)
  prev = params.get_bool("ObdReverseLamp")
  try:
    params.put_bool("ObdReverseLamp", on)
  except Exception as e:
    return web.json_response({"ok": False, "error": f"could not switch the reverse lamps: {e}"}, status=500)
  if prev != on:
    append_param_change("ObdReverseLamp", int(prev), int(on), source="drive_button", engaged=_engaged(request))
  return web.json_response(_state(params))


async def api_obd_reverse_blink(request: web.Request) -> web.Response:
  if _cross_site(request):
    return web.json_response({"ok": False, "error": "same-origin requests only"}, status=403)
  if request.content_type != "application/json":
    return web.json_response({"ok": False, "error": "application/json required"}, status=415)
  params = _params()
  if not _button(params):
    return web.json_response({"ok": False, "error": "reverse lamp button is off", "error_code": "obd_reverse_off"},
                             status=409)
  if not params.get_bool("IsOnroad"):
    return web.json_response({"ok": False, "error": "the car is off", "error_code": "obd_reverse_offroad"}, status=409)
  if not _status().get("connected"):
    return web.json_response({"ok": False, "error": "OBD dongle not connected", "error_code": "obd_reverse_no_dongle"},
                             status=409)
  try:
    write_press()
  except OSError as e:
    return web.json_response({"ok": False, "error": f"could not pass the press on: {e}"}, status=500)
  return web.json_response({"ok": True})


def register(app: web.Application) -> None:
  app.router.add_get("/api/obd/reverse_lamp", api_obd_reverse_lamp_get)
  app.router.add_post("/api/obd/reverse_lamp", api_obd_reverse_lamp_set)
  app.router.add_post("/api/obd/reverse_lamp/blink", api_obd_reverse_blink)
