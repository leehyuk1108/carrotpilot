from __future__ import annotations

import os
import time

from aiohttp import web

from openpilot.selfdrive.carrot.phone_media_store import (  # noqa: F401 -- re-exported for the tests and older callers
  PHONE_MEDIA_ART_BASE64_MAX_CHARS,
  _art_diagnostics,
  _art_input_chars,
  _latest_phone_media_path,
  _normalize_phone_media,
  _preserve_phone_media_art,
  _read_latest_phone_media,
  _safe_int,
  _store_art_diagnostics,
  store_phone_media,
)


async def health(request: web.Request) -> web.Response:
  return web.json_response({"ok": True, "phoneMedia": True})


async def get_phone_media(request: web.Request) -> web.Response:
  try:
    media = _read_latest_phone_media()
  except FileNotFoundError:
    media = {}
  except Exception as exc:
    return web.json_response({"ok": False, "error": str(exc)}, status=500)
  if request.query.get("art") == "0" and isinstance(media, dict):
    # pollers (the web's pretty mode) fetch the picture only when artHash changes
    media = {k: v for k, v in media.items() if k != "artBase64"}
  return web.json_response({"ok": True, "media": media})


async def get_phone_media_diagnostics(request: web.Request) -> web.Response:
  path = _latest_phone_media_path()
  try:
    media = _read_latest_phone_media()
    stat = os.stat(path)
  except FileNotFoundError:
    return web.json_response({"ok": True, "present": False})
  except Exception as exc:
    return web.json_response({"ok": False, "error": str(exc)}, status=500)

  diagnostics = _art_diagnostics(media, _safe_int(media.get("artInputChars")))
  for key in ("artBytes", "artFormat", "artStatus"):
    if key in media:
      diagnostics[key] = media[key]
  return web.json_response({
    "ok": True,
    "present": True,
    "path": path,
    "fileBytes": stat.st_size,
    "fileAgeSeconds": max(0.0, time.time() - stat.st_mtime),  # noqa: TID251 - file mtime uses epoch time
    "title": str(media.get("title") or ""),
    "artist": str(media.get("artist") or ""),
    **diagnostics,
  })


async def set_phone_media(request: web.Request) -> web.Response:
  try:
    body = await request.json()
  except Exception:
    return web.json_response({"ok": False, "error": "invalid json"}, status=400)
  if not isinstance(body, dict):
    return web.json_response({"ok": False, "error": "invalid body"}, status=400)
  try:
    stored = store_phone_media(body)
  except Exception as exc:
    return web.json_response({"ok": False, "error": str(exc)}, status=500)
  return web.json_response({"ok": True, **stored})


def register(app: web.Application) -> None:
  app.router.add_get("/health", health)
  app.router.add_get("/phone/media/diagnostics", get_phone_media_diagnostics)
  app.router.add_get("/phone/media", get_phone_media)
  app.router.add_post("/phone/media", set_phone_media)
