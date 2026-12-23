"""Tells the maintainer's server that this comma runs the branch: once when it is new or updated, then once a day.

Remote access (hyuklee.cc), log and clip uploads and the My Traverse cloud all run on the maintainer's own machines and
accounts, so the maintainer keeps a list of the commas on the branch and can bar one from those servers.

What goes out is `facts()` and nothing else: the DongleId, the device type, the car model, the repository, branch and
commit, and the day the branch was installed. No location, drive, picture, VIN, Wi-Fi or account. It is signed with the
comma's device key so nobody can report another comma's number. A ban closes those servers only; nothing here or
anywhere else on the device acts on it, and driving never depends on this request.
"""
from __future__ import annotations

import asyncio
import hashlib
import json
import os
import re
import time
from contextlib import suppress
from pathlib import Path

from aiohttp import web

from ..config import CARROT_STATE_DIR
from ..features import wayon_key

HELLO_URL = "https://dash.hyuklee.cc/api/hello"
PURPOSE = "hlpilot-hello-v1"
STATE_PATH = Path(CARROT_STATE_DIR) / "hello.json"
REPO_ROOT = Path(__file__).resolve().parents[5]
FIRST_WAIT_S = 15.0      # the network and the clock are rarely ready the moment this server starts
TICK_S = 300.0
EVERY_S = 86400.0
RETRY_MAX_S = 3600.0
GITHUB_REPO = re.compile(r"github\.com[:/]+([A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+?)(?:\.git)?/?$")


def param(name: str) -> str:
  try:
    from openpilot.common.params import Params
    value = Params().get(name)
  except Exception:
    return ""
  return (value.decode("utf-8", "replace") if isinstance(value, bytes) else str(value or "")).strip()


def device_kind() -> str:
  try:
    from openpilot.system.hardware import HARDWARE
    return str(HARDWARE.get_device_type())
  except Exception:
    return ""


def repo_name(remote: str) -> str:
  """owner/name on GitHub; the address itself may carry a login, so nothing else of it is ever used."""
  match = GITHUB_REPO.search(remote)
  return match.group(1) if match else ""


def installed_at(root: Path = REPO_ROOT) -> int | None:
  """When this checkout was made: the first line git wrote to its own log, or a file git writes only when cloning.
  Git drops log lines older than 90 days, so the older of the two is the day of the install."""
  found = []
  try:
    git = root / ".git"
    if git.is_file():
      git = root / git.read_text(encoding="utf-8").partition("gitdir:")[2].strip()
    with suppress(OSError):
      found.append(int((git / "description").stat().st_mtime))
    with (git / "logs" / "HEAD").open(encoding="utf-8", errors="replace") as handle:
      match = re.search(r"> (\d{9,11}) [+-]\d{4}\t", handle.readline(4096))
    if match:
      found.append(int(match.group(1)))
  except OSError:
    pass
  return min(found, default=None)


def facts() -> dict:
  return {
    "id": wayon_key.dongle_id(),
    "kind": device_kind(),
    "car": wayon_key.car_name(),
    "repo": repo_name(param("GitRemote")),
    "branch": param("GitBranch")[:80],
    "commit": param("GitCommit")[:40],
    "installed": installed_at(),
  }


def digest(told: dict) -> str:
  return hashlib.sha256(json.dumps(told, sort_keys=True).encode()).hexdigest()


def due(told: dict, now: float) -> bool:
  try:
    last = json.loads(STATE_PATH.read_text(encoding="utf-8"))
    since = now - float(last["at"])
    return last["told"] != digest(told) or since < 0 or since >= EVERY_S
  except (OSError, ValueError, TypeError, KeyError):
    return True


def device_proof(device: str) -> str:
  """A few-minute JWT signed with this comma's device key; empty when the device has none."""
  try:
    from openpilot.common.api import Api
    api = Api(device)
    if api.private_key is None:
      return ""
    return api.get_token(payload_extra={"hlpilot": {"purpose": PURPOSE}}, expiry_hours=wayon_key.PROOF_LIFETIME_H)
  except Exception:
    return ""


async def say_hello(now: float | None = None) -> bool:
  """True when nothing is left to do for now."""
  now = time.time() if now is None else now
  told = await asyncio.to_thread(facts)
  if not told["id"] or told["kind"] in ("", "pc") or not due(told, now):
    return True
  proof = await asyncio.to_thread(device_proof, told["id"])
  try:
    status, reply = await wayon_key.cloud_post(HELLO_URL, {**told, "proof": proof})
  except wayon_key.CloudUnavailable:
    return False
  if status != 200 or reply.get("ok") is not True:
    return False
  with suppress(OSError):
    wayon_key.write_private_json(STATE_PATH, {"at": now, "told": digest(told)})
  return True


async def hello_context(app: web.Application):
  async def run():
    wait = FIRST_WAIT_S
    while True:
      await asyncio.sleep(wait)
      done = False
      with suppress(Exception):
        done = await say_hello()
      wait = TICK_S if done else min(wait * 2, RETRY_MAX_S)
  task = asyncio.create_task(run())
  yield
  task.cancel()
  with suppress(asyncio.CancelledError):
    await task
