"""Carrot web high-beam buttons: POST /api/obd/high_beam asks obd_control for one burst of high-beam flashes;
GET/POST /api/obd/high_beam/lamp switch the held high beam (ObdHighBeamLamp).

obd_control (GM car, ObdHighBeamButton on, car on) reads the press time from BEAM_PATH and flashes the high beam five
times fast through the OBD dongle (BCM CPID 02 middle pair, bit 0x02). ObdHighBeamLamp (cleared at both transitions)
holds it lit in every CPID 02 frame until switched off; switching it on needs the button setting (and ObdControl, the
master switch), the car on and the dongle connected (so it never lights by itself later), switching off always goes through. Every switch-on also leaves
its time in HB_LAMP_PATH, so obd_control sees an off-and-on quicker than its settings read (after the BCM refused it). The press carries time.monotonic(), the clock obd_control
reads on the same device, so a press it cannot start within 2 s is dropped there. The remote tunnel lets it through
too (remote_gate, session + exact Origin).
"""
from __future__ import annotations

import json
import os
import time
from urllib.parse import urlsplit

from aiohttp import web

from ..services.param_changes import append_param_change

BEAM_PATH = "/dev/shm/obd-high-beam"       # obd_control.BEAM_PATH
STATUS_PATH = "/dev/shm/obd-control.json"  # obd_control.STATUS_PATH
HB_LAMP_PATH = "/dev/shm/obd-high-beam-lamp"  # obd_control.HB_LAMP_PATH


def _control_on(params) -> bool:
  """ObdControl, the OBD control master switch (obd_control.control_on): off hides the buttons and refuses presses.
  Read as on when this build's Params does not know the key yet."""
  try:
    return bool(params.get_bool("ObdControl"))
  except Exception:
    return True


def _button(params) -> bool:
  return params.get_bool("ObdHighBeamButton") and _control_on(params)


def _params():
  from openpilot.common.params import Params   # native: on the device only
  return Params()


def _status(path: str = STATUS_PATH) -> dict:
  try:
    with open(path) as f:
      st = json.load(f)
  except (OSError, ValueError):
    return {}
  return st if isinstance(st, dict) else {}


def write_press(path: str = BEAM_PATH, now=time.monotonic) -> None:
  tmp = f"{path}.{os.getpid()}.tmp"
  with open(tmp, "w") as f:
    f.write(f"{now():.6f}\n")   # not rounded up past the moment obd_control reads its clock
  os.replace(tmp, path)


def _cross_site(request: web.Request) -> bool:
  """A write started from another site (the local listener has no session gate; features/bluetooth.py guards alike)."""
  origin = request.headers.get("Origin")
  return bool(origin and urlsplit(origin).netloc != request.host) or request.headers.get("Sec-Fetch-Site") == "cross-site"


async def api_obd_high_beam(request: web.Request) -> web.Response:
  if _cross_site(request):
    return web.json_response({"ok": False, "error": "same-origin requests only"}, status=403)
  if request.content_type != "application/json":
    return web.json_response({"ok": False, "error": "application/json required"}, status=415)
  params = _params()
  if not _button(params):
    return web.json_response({"ok": False, "error": "high beam button is off", "error_code": "obd_high_beam_off"},
                             status=409)
  if not params.get_bool("IsOnroad"):
    return web.json_response({"ok": False, "error": "the car is off", "error_code": "obd_high_beam_offroad"}, status=409)
  if not _status().get("connected"):
    return web.json_response({"ok": False, "error": "OBD dongle not connected", "error_code": "obd_high_beam_no_dongle"},
                             status=409)
  try:
    write_press()
  except OSError as e:
    return web.json_response({"ok": False, "error": f"could not pass the press on: {e}"}, status=500)
  return web.json_response({"ok": True})


def _engaged(request: web.Request) -> bool:
  try:
    from .system import is_drive_engaged
    return bool(is_drive_engaged(request))
  except Exception:
    return False


def _lamp_state(params) -> dict:
  st = _status()
  return {"ok": True, "button": _button(params), "on": params.get_bool("ObdHighBeamLamp"),
          "lit": bool(st.get("high_beam")), "blinking": bool(st.get("beam")), "connected": bool(st.get("connected"))}


async def api_obd_high_beam_lamp_get(request: web.Request) -> web.Response:
  return web.json_response(_lamp_state(_params()))


async def api_obd_high_beam_lamp_set(request: web.Request) -> web.Response:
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
  if on and not _button(params):   # off always goes through: a hidden button must not keep it lit
    return web.json_response({"ok": False, "error": "high beam button is off", "error_code": "obd_high_beam_off"},
                             status=409)
  if on and not params.get_bool("IsOnroad"):
    return web.json_response({"ok": False, "error": "the car is off", "error_code": "obd_high_beam_offroad"}, status=409)
  if on and not _status().get("connected"):   # accepted now, it would light whenever the dongle connects
    return web.json_response({"ok": False, "error": "OBD dongle not connected", "error_code": "obd_high_beam_no_dongle"},
                             status=409)
  prev = params.get_bool("ObdHighBeamLamp")
  try:
    params.put_bool("ObdHighBeamLamp", on)
  except Exception as e:
    return web.json_response({"ok": False, "error": f"could not switch the high beam: {e}"}, status=500)
  if on:
    try:
      write_press(HB_LAMP_PATH)
    except OSError:
      pass   # only the quick off-and-on after refusals needs it
  if prev != on:
    append_param_change("ObdHighBeamLamp", int(prev), int(on), source="drive_button", engaged=_engaged(request))
  return web.json_response(_lamp_state(params))


def register(app: web.Application) -> None:
  app.router.add_post("/api/obd/high_beam", api_obd_high_beam)
  app.router.add_get("/api/obd/high_beam/lamp", api_obd_high_beam_lamp_get)
  app.router.add_post("/api/obd/high_beam/lamp", api_obd_high_beam_lamp_set)
