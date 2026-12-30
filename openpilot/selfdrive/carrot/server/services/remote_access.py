"""Remote access state for Carrot web: password, sessions, login throttling, tunnel credentials.

Everything lives under /data/carrot/remote (0700, files 0600) instead of Params, so it never ends up in params
backups, QR backups, param_changes or the settings snapshot. See docs/carrot_remote_access_20261129.md.
"""
from __future__ import annotations

import hashlib
import hmac
import json
import os
import secrets
import tempfile
import threading
import time
from dataclasses import dataclass, field

from ..config import CARROT_DATA_DIR

REMOTE_DIR = os.environ.get("CARROT_REMOTE_DIR", os.path.join(CARROT_DATA_DIR, "remote"))
REMOTE_PORT = int(os.environ.get("CARROT_REMOTE_PORT", "7001"))
SESSION_COOKIE = "__Host-carrot_remote"  # host-only: Secure, Path=/, no Domain
SESSION_TTL_S = 30 * 24 * 3600
MAX_SESSIONS = 20
PASSWORD_MIN_LEN = 8
PASSWORD_MAX_LEN = 128

_SCRYPT_N = 2 ** 14
_SCRYPT_R = 8
_SCRYPT_P = 1
_SCRYPT_DKLEN = 32


def _wall_clock() -> float:
  # Session expiry is stored on disk and must survive a reboot, so it needs wall time, not monotonic time.
  return time.time_ns() / 1e9


def _sha256(text: str) -> str:
  return hashlib.sha256(text.encode("utf-8")).hexdigest()


class RemoteStore:
  """File-backed remote access state. All methods are thread-safe within one process."""

  def __init__(self, root: str = REMOTE_DIR, clock=_wall_clock):
    self.root = root
    self._clock = clock
    self._lock = threading.RLock()

  # ----- files -----
  def _path(self, name: str) -> str:
    return os.path.join(self.root, name)

  def _ensure_dir(self) -> None:
    os.makedirs(self.root, mode=0o700, exist_ok=True)
    try:
      os.chmod(self.root, 0o700)
    except OSError:
      pass

  def _write(self, name: str, data: bytes) -> None:
    self._ensure_dir()
    fd, tmp = tempfile.mkstemp(prefix=f".{name}.", dir=self.root)
    try:
      os.fchmod(fd, 0o600)
      with os.fdopen(fd, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
      os.replace(tmp, self._path(name))
    except BaseException:
      try:
        os.unlink(tmp)
      except OSError:
        pass
      raise

  def _read(self, name: str) -> bytes | None:
    try:
      with open(self._path(name), "rb") as f:
        return f.read()
    except FileNotFoundError:
      return None

  def _read_json(self, name: str, default):
    raw = self._read(name)
    if raw is None:
      return default
    try:
      return json.loads(raw.decode("utf-8"))
    except (ValueError, UnicodeDecodeError):
      return default

  def _write_json(self, name: str, value) -> None:
    self._write(name, json.dumps(value, separators=(",", ":")).encode("utf-8"))

  def _remove(self, name: str) -> None:
    try:
      os.unlink(self._path(name))
    except FileNotFoundError:
      pass

  # ----- password -----
  def has_password(self) -> bool:
    rec = self._read_json("password.json", None)
    return isinstance(rec, dict) and bool(rec.get("hash"))

  def set_password(self, password: str) -> None:
    password = password.strip() if isinstance(password, str) else password  # A copied one may bring a space along.
    if not isinstance(password, str) or not (PASSWORD_MIN_LEN <= len(password) <= PASSWORD_MAX_LEN):
      raise ValueError(f"password must be {PASSWORD_MIN_LEN}-{PASSWORD_MAX_LEN} characters")
    salt = secrets.token_bytes(16)
    digest = hashlib.scrypt(password.encode("utf-8"), salt=salt, n=_SCRYPT_N, r=_SCRYPT_R, p=_SCRYPT_P,
                            dklen=_SCRYPT_DKLEN, maxmem=64 * 1024 * 1024)
    with self._lock:
      self.revoke_all_sessions()  # first: a crash after this leaves every old session invalid
      self._write_json("password.json", {
        "alg": "scrypt", "n": _SCRYPT_N, "r": _SCRYPT_R, "p": _SCRYPT_P,
        "salt": salt.hex(), "hash": digest.hex(), "set_at": int(self._clock()),
      })

  def password_snapshot(self) -> tuple[int, dict | None]:
    """The auth generation and the password record, read together under the lock that set_password holds while it
    changes both, so a login never pairs a new generation with the old password."""
    with self._lock:
      rec = self._read_json("password.json", None)
      return self.auth_generation(), rec if isinstance(rec, dict) else None

  def verify_password(self, password: str) -> bool:
    return self.check_password(self.password_snapshot()[1], password)

  @staticmethod
  def check_password(rec: dict | None, password: str) -> bool:
    if not isinstance(rec, dict) or rec.get("alg") != "scrypt" or not isinstance(password, str):
      return False
    if len(password) > PASSWORD_MAX_LEN:
      return False
    try:
      salt = bytes.fromhex(rec["salt"])
      expected = bytes.fromhex(rec["hash"])
      return any(hmac.compare_digest(hashlib.scrypt(text.encode("utf-8"), salt=salt, n=int(rec["n"]), r=int(rec["r"]), p=int(rec["p"]),
                                                    dklen=len(expected), maxmem=64 * 1024 * 1024), expected)
                 for text in dict.fromkeys((password, password.strip())))
    except (KeyError, ValueError, TypeError):
      return False

  # ----- sessions -----
  # Every password change, "log out all" and turning remote off bumps the auth generation. Sessions are stored
  # with the generation they were issued under and count only while it is current, so an old sessions.json put
  # back, or a login whose password check started before the change, cannot yield a valid session.
  def auth_generation(self) -> int:
    raw = self._read("auth_gen")
    try:
      return int(raw.decode("ascii").strip()) if raw else 0
    except (ValueError, UnicodeDecodeError):
      return -1  # unreadable: matches no session

  def _sessions(self) -> dict[str, float]:
    data = self._read_json("sessions.json", {})
    if not isinstance(data, dict) or data.get("gen") != self.auth_generation() or self.auth_generation() < 0:
      return {}
    entries = data.get("sessions")
    now = self._clock()
    if not isinstance(entries, dict):
      return {}
    return {k: float(v) for k, v in entries.items() if isinstance(v, (int, float)) and v > now}

  def _write_sessions(self, sessions: dict[str, float]) -> None:
    self._write_json("sessions.json", {"gen": self.auth_generation(), "sessions": sessions})

  def create_session(self, generation: int | None = None, require_enabled: bool = False) -> str | None:
    """Issue a session, unless the auth generation moved since `generation` was read, or (require_enabled) remote
    access is off; then None."""
    token = secrets.token_urlsafe(32)
    with self._lock:
      current = self.auth_generation()
      if current < 0 or (generation is not None and generation != current):
        return None
      if require_enabled and not self.enabled():
        return None
      sessions = self._sessions()
      sessions[_sha256(token)] = self._clock() + SESSION_TTL_S
      if len(sessions) > MAX_SESSIONS:
        sessions = dict(sorted(sessions.items(), key=lambda kv: kv[1])[-MAX_SESSIONS:])
      self._write_sessions(sessions)
    return token

  def session_valid(self, token: str | None) -> bool:
    if not token or not isinstance(token, str) or len(token) > 200:
      return False
    key = _sha256(token)
    with self._lock:
      expiry = self._sessions().get(key)
    return expiry is not None

  def revoke_session(self, token: str | None) -> None:
    if not token:
      return
    with self._lock:
      sessions = self._sessions()
      if sessions.pop(_sha256(token), None) is not None:
        self._write_sessions(sessions)

  def revoke_all_sessions(self) -> None:
    with self._lock:
      self._write("auth_gen", str(max(self.auth_generation(), 0) + 1).encode("ascii"))
      self._write_sessions({})

  def session_count(self) -> int:
    with self._lock:
      return len(self._sessions())

  # ----- tunnel credentials -----
  def device_secret(self) -> str:
    with self._lock:
      raw = self._read("device_secret")
      if raw:
        value = raw.decode("ascii", "ignore").strip()
        if len(value) == 64 and all(c in "0123456789abcdef" for c in value):
          return value
      value = secrets.token_hex(32)
      self._write("device_secret", value.encode("ascii"))
      return value

  def tunnel_token(self) -> str | None:
    raw = self._read("tunnel_token")
    value = raw.decode("ascii", "ignore").strip() if raw else ""
    return value or None

  def save_tunnel_token(self, token: str) -> None:
    if not isinstance(token, str) or not token.strip() or len(token) > 4096:
      raise ValueError("bad tunnel token")
    self._write("tunnel_token", token.strip().encode("ascii"))

  # ----- enable flag and status -----
  def enabled(self) -> bool:
    return os.path.exists(self._path("enabled"))

  def set_enabled(self, on: bool) -> None:
    with self._lock:
      if on:
        self._write("enabled", b"1")
      else:
        self._remove("enabled")

  def enable_if(self, still_wanted) -> bool:
    """Turn on only if still wanted, checked and written under the same lock that turning off takes."""
    with self._lock:
      if not still_wanted():
        return False
      self._write("enabled", b"1")
      return True

  def disable(self, before=None) -> None:
    """Turn off and end every remote session; `before` runs under the lock first (e.g. bump an enable generation)."""
    with self._lock:
      if before is not None:
        before()
      self._remove("enabled")
      self.revoke_all_sessions()

  def state(self) -> dict:
    data = self._read_json("state.json", {})
    return data if isinstance(data, dict) else {}

  def update_state(self, **fields) -> dict:
    with self._lock:
      data = self.state()
      data.update(fields)
      self._write_json("state.json", data)
      return data


@dataclass
class LoginLimiter:
  """Per-client and global login failure throttling (in memory; a restart clears it)."""
  per_client_max: int = 5
  per_client_window_s: float = 300.0
  per_client_lock_s: float = 300.0
  global_max: int = 20
  global_window_s: float = 600.0
  global_lock_s: float = 600.0
  clock: object = time.monotonic
  _client_fails: dict[str, list[float]] = field(default_factory=dict)
  _client_locked_until: dict[str, float] = field(default_factory=dict)
  _global_fails: list[float] = field(default_factory=list)
  _global_locked_until: float = 0.0

  def retry_after(self, client: str) -> float:
    now = self.clock()
    wait = max(self._global_locked_until - now, self._client_locked_until.get(client, 0.0) - now)
    return max(0.0, wait)

  def failure(self, client: str) -> None:
    now = self.clock()
    fails = [t for t in self._client_fails.get(client, []) if now - t < self.per_client_window_s]
    fails.append(now)
    self._client_fails[client] = fails
    if len(fails) >= self.per_client_max:
      self._client_locked_until[client] = now + self.per_client_lock_s
      self._client_fails[client] = []
    self._global_fails = [t for t in self._global_fails if now - t < self.global_window_s]
    self._global_fails.append(now)
    if len(self._global_fails) >= self.global_max:
      self._global_locked_until = now + self.global_lock_s
      self._global_fails = []
    if len(self._client_fails) > 1000:
      self._client_fails = dict(list(self._client_fails.items())[-500:])

  def success(self, client: str) -> None:
    self._client_fails.pop(client, None)

  def forget(self) -> None:
    """The password is a new one: what was tried against the old one says nothing about it, and a device that was locked out
    over the old one would be refused with the right one. Only the owner can change it."""
    self._client_fails.clear()
    self._client_locked_until.clear()
    self._global_fails, self._global_locked_until = [], 0.0
