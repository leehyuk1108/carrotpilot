"""Carrot web lane-change and hazard buttons (ObdTurnButtons, a GM car with the OBD dongle).

POST /api/obd/lane_change {"side": "left"|"right", "press_mono": s} passes one lane-change request to DesireHelper
through the web command journal (bluetooth.model.WEB_RUNTIME, the same CommandWriter/CommandReader pair as a Bluetooth
remote's laneLeft/laneRight; DesireHelper drops an entry older than 0.4 s). DesireHelper takes it like a one-touch lever
press (desire_lib/web_lane.py): the lamp first, through obd_control's turn-signal hold (ObdTurnSignalHold, required
here), and only once the dongle reports that turn-on answered does the change go ahead, for about 4 s from the press,
only while openpilot steers at LaneChangeMinSpeed or more and nothing else asks for a change, and never over a line known to be
solid (a car that reports no line type, every GM but the Traverse, changes lanes over any line).

press_mono is the press time on this device's monotonic clock as the page estimates it: the last GET's "mono" plus the
time the page counted since that answer arrived. The estimate is never later than the true time (the answer was already
on its way), so a press that took more than LANE_PRESS_MAX_AGE_S to get here (a slow phone network through the remote
tunnel, say) is refused instead of moving the car seconds after the tap. The route works through the remote tunnel too
(remote_gate.REMOTE_ROUTES, the owner's choice on 2026-12-16).

Presses carry {"page", "seq"} (the page's own number for each press): an older press from a page arriving after a
newer one (a slow network) is refused, so a lane change the driver already took back (pressing the other side) or a late
hazard ON never goes through after it.

GET/POST /api/obd/hazard switch ObdHazardLamp (cleared at both transitions): obd_control flashes all four turn lamps until
it is switched off. Switching it on needs the button setting (and ObdControl), the car on, the dongle connected and a
press_mono no older than HAZARD_PRESS_MAX_AGE_S (so a late ON from a page the server no longer remembers, or from before
a restart, never comes back); switching it off always goes through. The answer also says which side the dongle flashes
now ("turn": left, right or hazard) and which side's turn-on the BCM answered while connected ("ack"; "lit" for the
hazards), for the buttons' glow, and "mono" for the press-time estimate.
"""
from __future__ import annotations

import json
import math
import time
from urllib.parse import urlsplit

from aiohttp import web

from ..services.param_changes import append_param_change

STATUS_PATH = "/dev/shm/obd-control.json"  # obd_control.STATUS_PATH
STATUS_MAX_AGE_S = 3.0   # obd_control rewrites its status at least once a second while it runs
LANE_ACTIONS = {"left": "laneLeft", "right": "laneRight"}
LANE_PRESS_MAX_AGE_S = 1.5   # from the tap to here; DesireHelper then waits for the dongle's answered turn-on
LANE_PRESS_EARLY_S = 0.25    # the estimate is never late; a little early is a clock-rate wobble, more is not a real press
HAZARD_PRESS_MAX_AGE_S = 3.0   # a hazard ON is less urgent than a lane change, but a stale one must not come back
PRESS_MEMORY_S = 10.0          # a page's last press number is kept this long (longer than any press is let through)
PAGES_MAX = 4096
_press_seq: dict[str, dict[str, tuple[int, float]]] = {"lane": {}, "hazard": {}, "speed": {}}  # speed: cruise_speed_buttons

_writer = None


def _control_on(params) -> bool:
  """ObdControl, the OBD control master switch (obd_control.control_on): off hides the buttons and refuses presses.
  Read as on when this build's Params does not know the key yet."""
  try:
    return bool(params.get_bool("ObdControl"))
  except Exception:
    return True


def _pb(params, key) -> bool:
  """A setting, read as off when this build's Params does not know the key (Python updated before the native build)."""
  try:
    return bool(params.get_bool(key))
  except Exception:
    return False


def _button(params) -> bool:
  return _pb(params, "ObdTurnButtons") and _control_on(params)


def _params():
  from openpilot.common.params import Params   # native: on the device only
  return Params()


def _status(path: str = STATUS_PATH, now=time.monotonic) -> dict:
  """obd_control's status, or {} when it is missing, unreadable or older than STATUS_MAX_AGE_S (process stopped)."""
  try:
    with open(path) as f:
      st = json.load(f)
  except (OSError, ValueError):
    return {}
  if not isinstance(st, dict):
    return {}
  try:
    fresh = 0.0 <= now() - float(st.get("mono")) <= STATUS_MAX_AGE_S
  except (TypeError, ValueError):
    fresh = False
  return st if fresh else {}


def _engaged(request: web.Request) -> bool:
  try:
    from .system import is_drive_engaged
    return bool(is_drive_engaged(request))
  except Exception:
    return False


def _cross_site(request: web.Request) -> bool:
  """A write started from another site (the local listener has no session gate; features/bluetooth.py guards alike)."""
  origin = request.headers.get("Origin")
  return bool(origin and urlsplit(origin).netloc != request.host) or request.headers.get("Sec-Fetch-Site") == "cross-site"


def _refuse(error: str, code: str, status: int = 409) -> web.Response:
  return web.json_response({"ok": False, "error": error, "error_code": code}, status=status)


def _common_refusal(params) -> web.Response | None:
  if not _button(params):
    return _refuse("lane-change and hazard buttons are off", "obd_turn_buttons_off")
  if not _pb(params, "IsOnroad"):
    return _refuse("the car is off", "obd_turn_offroad")
  if not _status().get("connected"):
    return _refuse("OBD dongle not connected", "obd_turn_no_dongle")
  return None


def send_lane_change(action: str, now=time.monotonic) -> None:
  """One laneLeft/laneRight event in the web command journal (DesireHelper reads it once, within 0.4 s)."""
  global _writer
  from openpilot.selfdrive.carrot.bluetooth.model import WEB_RUNTIME, CommandWriter
  if _writer is None:
    _writer = CommandWriter(root=WEB_RUNTIME)
  _writer.send("web", action, now())


async def _json_body(request: web.Request):
  if _cross_site(request):
    return None, web.json_response({"ok": False, "error": "same-origin requests only"}, status=403)
  if request.content_type != "application/json":
    return None, web.json_response({"ok": False, "error": "application/json required"}, status=415)
  try:
    body = await request.json()
  except ValueError:
    return None, web.json_response({"ok": False, "error": "invalid json"}, status=400)
  if not isinstance(body, dict):
    return None, web.json_response({"ok": False, "error": "json object required"}, status=400)
  return body, None


def _press_age(press_mono, now=time.monotonic) -> float | None:
  try:
    if type(press_mono) not in (int, float) or not math.isfinite(press_mono):
      return None
    return now() - float(press_mono)
  except OverflowError:   # an integer too large for a float
    return None


async def api_obd_lane_change(request: web.Request) -> web.Response:
  body, error = await _json_body(request)
  if error is not None:
    return error
  action = LANE_ACTIONS.get(body.get("side"))
  if action is None:
    return web.json_response({"ok": False, "error": "side must be left or right"}, status=400)
  if _stale_press("lane", body):   # first: a newer press outranks this one even if it was refused
    return _refuse("a newer press was already taken", "obd_lane_change_stale")
  params = _params()
  refusal = _common_refusal(params)
  if refusal is not None:
    return refusal
  if not _pb(params, "ObdTurnSignalHold"):   # without it the change would go unsignalled
    return _refuse("the lane-change turn-signal hold is off", "obd_lane_change_no_hold")
  if _pb(params, "ObdHazardLamp") or _status().get("turn") == "hazard":
    return _refuse("the hazards are flashing", "obd_lane_change_hazard")
  age = _press_age(body.get("press_mono"))   # last, right before passing it on: every wait above counts
  if age is None or not -LANE_PRESS_EARLY_S <= age <= LANE_PRESS_MAX_AGE_S:
    return _refuse("the press arrived too late" if age is not None else "press time missing", "obd_lane_change_late")
  try:
    send_lane_change(action)
  except OSError as e:
    return web.json_response({"ok": False, "error": f"could not pass the press on: {e}"}, status=500)
  return web.json_response({"ok": True})


def _hazard_state(params) -> dict:
  st = _status()
  turn = st.get("turn") if st.get("turn") in ("left", "right", "hazard") else None
  connected = bool(st.get("connected"))
  ack = st.get("turn_ack") if connected and turn is not None and st.get("turn_ack") == turn else None
  return {"ok": True, "button": _button(params), "on": _pb(params, "ObdHazardLamp"),
          "lit": ack == "hazard", "turn": turn, "ack": ack, "flash": bool(turn and st.get("flash")),
          "connected": connected, "mono": time.monotonic()}


def _stale_press(kind: str, body, now=time.monotonic) -> bool:
  """A page's press numbered no higher than one already seen from that page (it came late). Recorded on arrival,
  before any other check: a newer press refused for another reason still outranks the older ones."""
  page, seq = body.get("page"), body.get("seq")
  if not isinstance(page, str) or not 0 < len(page) <= 64 or type(seq) is not int:
    return False
  t = now()
  pages = _press_seq[kind]
  for old in [k for k, (_, at) in pages.items() if t - at > PRESS_MEMORY_S]:
    del pages[old]
  last = pages.get(page)
  if last is not None and seq <= last[0]:
    return True
  pages.pop(page, None)
  pages[page] = (seq, t)
  while len(pages) > PAGES_MAX:
    pages.pop(next(iter(pages)))
  return False


async def api_obd_hazard_get(request: web.Request) -> web.Response:
  return web.json_response(_hazard_state(_params()))


async def api_obd_hazard_set(request: web.Request) -> web.Response:
  body, error = await _json_body(request)
  if error is not None:
    return error
  on = body.get("on")
  if not isinstance(on, bool):
    return web.json_response({"ok": False, "error": "on must be true or false"}, status=400)
  params = _params()
  if _stale_press("hazard", body):
    return web.json_response({**_hazard_state(params), "ok": False, "error": "a newer press was already taken",
                              "error_code": "obd_hazard_stale"}, status=409)
  if on:   # off always goes through: a hidden button must not keep the lamps flashing
    refusal = _common_refusal(params)
    if refusal is not None:
      return refusal
    age = _press_age(body.get("press_mono"))
    if age is None or not -LANE_PRESS_EARLY_S <= age <= HAZARD_PRESS_MAX_AGE_S:
      return _refuse("the press arrived too late" if age is not None else "press time missing", "obd_hazard_late")
  prev = _pb(params, "ObdHazardLamp")
  try:
    params.put_bool("ObdHazardLamp", on)
    stored = params.get("ObdHazardLamp")   # native Params: True/False for a BOOL key, None when it cannot be read
  except Exception as e:
    if not on and type(e).__name__ in ("UnknownKeyName", "KeyError"):
      return web.json_response(_hazard_state(params))   # a build without the key has no hazard switch to clear
    return web.json_response({"ok": False, "error": f"could not switch the hazards: {e}"}, status=500)
  if isinstance(stored, (bytes, str)):
    stored = {b"1": True, b"0": False, "1": True, "0": False}.get(stored)
  if stored is not on:   # a failed write (or a failed read of it) is not reported as done
    return web.json_response({"ok": False, "error": "could not switch the hazards: the setting did not change"},
                             status=500)
  if prev != on:
    append_param_change("ObdHazardLamp", int(prev), int(on), source="drive_button", engaged=_engaged(request))
  return web.json_response(_hazard_state(params))


def register(app: web.Application) -> None:
  app.router.add_post("/api/obd/lane_change", api_obd_lane_change)
  app.router.add_get("/api/obd/hazard", api_obd_hazard_get)
  app.router.add_post("/api/obd/hazard", api_obd_hazard_set)
