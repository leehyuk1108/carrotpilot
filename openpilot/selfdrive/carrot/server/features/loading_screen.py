"""Carrot Web loading screen options. Only bundled themes can be selected."""

import asyncio
import fcntl
import json
import os
import subprocess
from pathlib import Path
from urllib.parse import urlsplit

from aiohttp import web
from openpilot.system.ui.loading.options import PROFILE, Options, read_profile, supported, theme_for, themes, write_text
from openpilot.system.ui import loading

BACKGROUND = Path("/usr/comma/bg.png")
INSTALL_LOGO = Path(loading.__file__).with_name("boot_logo.sh")
LOCK = Path(os.getenv("CARROT_REPO_LOCK_PATH", "/tmp/carrot_repo_update.lock"))


def _parked():
  return all((Path("/data/params/d") / key).read_bytes() == val for key, val in [("IsOffroad", b"1"), ("IsOnroad", b"0"), ("IsEngaged", b"0")])


def _apply_plate(design):
  theme = theme_for(design)
  if not theme or not _parked():
    raise BlockingIOError()
  if Path("/data/hlpilot/keep-comma-logo").exists():
    return
  subprocess.run(["bash", str(INSTALL_LOGO), str(theme.background), "--parked"], check=True)
  if BACKGROUND.is_symlink() or BACKGROUND.read_bytes() != theme.background.read_bytes():
    raise RuntimeError("loading image verification failed")


def save(opt):
  with LOCK.open("rb") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if not _parked():
      raise BlockingIOError()
    before = read_profile(PROFILE)
    if before == opt and PROFILE.exists():
      return opt
    try:
      if before.design != opt.design:
        _apply_plate(opt.design)
      write_text(PROFILE, opt.encode())
    except Exception:
      if before.design != opt.design:
        _apply_plate(before.design)
      raise
  return opt


def response(opt):
  designs = [{"id": t.id, "name": t.name, "style": t.style} for t in themes()]
  return web.json_response({"ok": True, "themes": designs, "settings": opt._asdict(), "defaults": Options()._asdict()}, headers={"Cache-Control": "no-store"})


async def get_settings(request):
  return response(read_profile(PROFILE))


async def set_settings(request):
  origin = request.headers.get("Origin")
  try:
    wrong_host = origin and urlsplit(origin).netloc != request.host
  except ValueError:
    raise web.HTTPForbidden() from None
  if request.content_type != "application/json" or request.headers.get("Sec-Fetch-Site") == "cross-site" or wrong_host:
    raise web.HTTPForbidden()
  try:
    raw = await request.content.readexactly(request.content_length) if 0 < (request.content_length or 0) <= 512 else b""
    opt = Options.checked(json.loads(raw))
  except (ValueError, TypeError, asyncio.IncompleteReadError):
    raise web.HTTPBadRequest() from None
  try:
    return response(await asyncio.to_thread(save, opt))
  except BlockingIOError:
    raise web.HTTPConflict(text="Park before changing loading options") from None
  except (OSError, RuntimeError, subprocess.SubprocessError):
    raise web.HTTPServiceUnavailable(text="Loading profile not saved") from None


async def asset(request):
  key = request.match_info["design"]
  theme = theme_for("white" if key == "lights" and "/preview/" not in request.path else key)
  if not theme:
    raise web.HTTPNotFound()
  return web.FileResponse(theme.preview, headers={"Cache-Control": "private, no-cache"})


def register(app):
  if not supported():
    return
  app.router.add_get("/api/loading-screen", get_settings)
  app.router.add_post("/api/loading-screen", set_settings)
  app.router.add_get("/api/loading-screen/preview/{design}", asset)
  # Older, already-open pages use the original two preview paths.
  app.router.add_get("/api/loading-screen/{design:lights|stock}", asset)
