"""Registration with the carrot-remote Worker and the pinned cloudflared connector binary.

Carrot web only writes files under the remote directory; scripts/carrot_remote_watchdog.sh starts and stops the
connector from them, outside manager. See docs/carrot_remote_access_20261129.md.
"""
from __future__ import annotations

import hashlib
import json
import os
import platform
import tempfile
import urllib.error
import urllib.request

from .remote_access import REMOTE_PORT, RemoteStore

REGISTER_URL = os.environ.get("CARROT_REMOTE_REGISTER_URL", "https://hyuklee.cc/api/v1/register")
ZONE_NAME = os.environ.get("CARROT_REMOTE_ZONE", "hyuklee.cc")

# Pinned connector release. Bump together: version, URL, sha256, size (from the GitHub release digests).
CLOUDFLARED_VERSION = "2026.11.0"
CLOUDFLARED_ARM64_URL = f"https://github.com/cloudflare/cloudflared/releases/download/{CLOUDFLARED_VERSION}/cloudflared-linux-arm64"
CLOUDFLARED_ARM64_SHA256 = "abe54a006acf9faf2d19ee9d953cb0d0804e92f59c5382a162e57b84d086f56f"
CLOUDFLARED_ARM64_SIZE = 37668707
CLOUDFLARED_MAX_BYTES = 64 * 1024 * 1024


class RemoteError(RuntimeError):
  """A failure the web UI can show as-is (code + short reason)."""

  def __init__(self, code: str, detail: str = ""):
    super().__init__(f"{code}: {detail}" if detail else code)
    self.code = code
    self.detail = detail


def hostname_for(dongle_id: str) -> str:
  return f"{dongle_id}.{ZONE_NAME}"


def binary_path(store: RemoteStore) -> str:
  return os.path.join(store.root, "cloudflared")


def _file_sha256(path: str) -> str | None:
  try:
    h = hashlib.sha256()
    with open(path, "rb") as f:
      for chunk in iter(lambda: f.read(1 << 20), b""):
        h.update(chunk)
    return h.hexdigest()
  except OSError:  # Missing or unreadable: not ready, and never a reason to lose the answer to a change already made.
    return None


def binary_ready(store: RemoteStore) -> bool:
  path = binary_path(store)
  return os.access(path, os.X_OK) and _file_sha256(path) == CLOUDFLARED_ARM64_SHA256


def ensure_binary(store: RemoteStore, opener=urllib.request.urlopen, machine: str | None = None) -> str:
  """Download the pinned connector if it is missing or does not match the pinned digest."""
  path = binary_path(store)
  if binary_ready(store):
    store._write("cloudflared.sha256", CLOUDFLARED_ARM64_SHA256.encode("ascii"))
    return path
  arch = (machine or platform.machine()).lower()
  if arch not in ("aarch64", "arm64"):
    raise RemoteError("unsupported_arch", arch)
  store._ensure_dir()
  fd, tmp = tempfile.mkstemp(prefix=".cloudflared.", dir=store.root)
  h = hashlib.sha256()
  total = 0
  try:
    with os.fdopen(fd, "wb") as out, opener(CLOUDFLARED_ARM64_URL, timeout=60) as resp:
      while True:
        chunk = resp.read(1 << 20)
        if not chunk:
          break
        total += len(chunk)
        if total > CLOUDFLARED_MAX_BYTES:
          raise RemoteError("download_too_large")
        h.update(chunk)
        out.write(chunk)
      out.flush()
      os.fsync(out.fileno())
    if h.hexdigest() != CLOUDFLARED_ARM64_SHA256:
      raise RemoteError("download_checksum_mismatch")
    os.chmod(tmp, 0o700)
    os.replace(tmp, path)
    store._write("cloudflared.sha256", CLOUDFLARED_ARM64_SHA256.encode("ascii"))
    return path
  except RemoteError:
    raise
  except (OSError, urllib.error.URLError) as exc:
    raise RemoteError("download_failed", str(exc)[:200]) from exc
  finally:
    if os.path.exists(tmp):
      try:
        os.unlink(tmp)
      except OSError:
        pass


def register(store: RemoteStore, dongle_id: str, opener=urllib.request.urlopen) -> str:
  """Ask the Worker for this device's tunnel; saves the token and returns the hostname."""
  if not isinstance(dongle_id, str) or len(dongle_id) != 16 or any(c not in "0123456789abcdef" for c in dongle_id):
    raise RemoteError("no_dongle_id")
  body = json.dumps({"dongle_id": dongle_id, "secret": store.device_secret()}).encode("utf-8")
  req = urllib.request.Request(REGISTER_URL, data=body, method="POST",
                               headers={"content-type": "application/json", "user-agent": "carrot-remote/1"})
  try:
    with opener(req, timeout=30) as resp:
      raw = resp.read(16384)
  except urllib.error.HTTPError as exc:
    try:
      code = json.loads(exc.read(4096).decode("utf-8")).get("error") or f"http_{exc.code}"
    except Exception:
      code = f"http_{exc.code}"
    raise RemoteError(str(code)[:40]) from exc
  except (OSError, urllib.error.URLError) as exc:
    raise RemoteError("network", str(exc)[:200]) from exc
  try:
    data = json.loads(raw.decode("utf-8"))
    token = data["tunnel_token"]
    hostname = data["hostname"]
  except (ValueError, KeyError, TypeError, UnicodeDecodeError) as exc:
    raise RemoteError("bad_reply") from exc
  if hostname != hostname_for(dongle_id):
    raise RemoteError("bad_reply", "hostname")
  store.save_tunnel_token(token)
  write_connector_config(store, hostname)
  store.update_state(hostname=hostname, dongle_id=dongle_id, error=None)
  return hostname


def write_connector_config(store: RemoteStore, hostname: str) -> None:
  """The tunnel is locally managed: this file, not the Cloudflare account, decides where the connector forwards,
  so nobody can point it at the unauthenticated local listener (7000) from the dashboard or the API."""
  config = "\n".join([
    "no-autoupdate: true",
    "ingress:",
    f"  - hostname: {hostname}",
    f"    service: http://127.0.0.1:{REMOTE_PORT}",
    "  - service: http_status:404",
    "",
  ])
  store._write("config.yml", config.encode("ascii"))


def enable(store: RemoteStore, dongle_id: str, opener=urllib.request.urlopen, machine: str | None = None,
           should_enable=lambda: True) -> dict:
  """Register, fetch the connector, then turn on, unless the user turned it off meanwhile (should_enable)."""
  if not store.has_password():
    raise RemoteError("password_required")
  try:
    register(store, dongle_id, opener=opener)
    ensure_binary(store, opener=opener, machine=machine)
  except RemoteError as exc:
    store.update_state(error=exc.code)
    raise
  store.enable_if(should_enable)
  return status(store, dongle_id)


def disable(store: RemoteStore, before=None) -> None:
  """Off, and every remote session ends with it (turning it on again needs a new login)."""
  store.disable(before=before)


def status(store: RemoteStore, dongle_id: str | None) -> dict:
  state = store.state()
  hostname = state.get("hostname") or (hostname_for(dongle_id) if dongle_id else None)
  return {
    "enabled": store.enabled(),
    "has_password": store.has_password(),
    "registered": store.tunnel_token() is not None,
    "binary_ready": binary_ready(store),
    "hostname": hostname,
    "url": f"https://{hostname}/" if hostname else None,
    "short_url": f"https://{ZONE_NAME}/{dongle_id}" if dongle_id else None,
    "notify_url": f"https://{ZONE_NAME}/notify?d={dongle_id}" if dongle_id else f"https://{ZONE_NAME}/notify",
    "error": state.get("error"),
    "sessions": store.session_count(),
  }
