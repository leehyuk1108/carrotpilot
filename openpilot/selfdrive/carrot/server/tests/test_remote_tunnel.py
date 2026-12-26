import hashlib
import io
import json
import urllib.error

import pytest

from openpilot.selfdrive.carrot.server.services import remote_tunnel as rt
from openpilot.selfdrive.carrot.server.services.remote_access import RemoteStore

DONGLE = "3e07889d79b48064"


class Resp(io.BytesIO):
  def __enter__(self):
    return self

  def __exit__(self, *a):
    self.close()


def fake_opener(reply=None, binary=b"bin", http_error=None, calls=None):
  def opener(req, timeout=None):
    url = req if isinstance(req, str) else req.full_url
    if calls is not None:
      calls.append((url, None if isinstance(req, str) else json.loads(req.data)))
    if url == rt.REGISTER_URL:
      if http_error is not None:
        raise http_error
      return Resp(json.dumps(reply).encode())
    if url == rt.CLOUDFLARED_ARM64_URL:
      return Resp(binary)
    raise AssertionError(url)
  return opener


@pytest.fixture
def pinned(monkeypatch):
  data = b"pretend cloudflared"
  monkeypatch.setattr(rt, "CLOUDFLARED_ARM64_SHA256", hashlib.sha256(data).hexdigest())
  return data


def test_register_saves_token_and_sends_stable_secret(tmp_path):
  store = RemoteStore(str(tmp_path))
  calls = []
  host = rt.register(store, DONGLE, opener=fake_opener({"hostname": f"{DONGLE}.hyuklee.cc", "tunnel_token": "T"}, calls=calls))
  assert host == f"{DONGLE}.hyuklee.cc"
  assert store.tunnel_token() == "T"
  assert calls[0][1] == {"dongle_id": DONGLE, "secret": store.device_secret()}
  assert store.state()["dongle_id"] == DONGLE
  config = (tmp_path / "config.yml").read_text()
  assert f"hostname: {DONGLE}.hyuklee.cc" in config
  assert "service: http://127.0.0.1:7001" in config and "7000" not in config
  assert config.rstrip().endswith("http_status:404")
  rt.register(store, DONGLE, opener=fake_opener({"hostname": f"{DONGLE}.hyuklee.cc", "tunnel_token": "T"}, calls=calls))
  assert calls[0][1]["secret"] == calls[1][1]["secret"]


def test_register_rejects_wrong_hostname_and_bad_ids(tmp_path):
  store = RemoteStore(str(tmp_path))
  with pytest.raises(rt.RemoteError) as e:
    rt.register(store, DONGLE, opener=fake_opener({"hostname": "evil.example.com", "tunnel_token": "T"}))
  assert e.value.code == "bad_reply"
  assert store.tunnel_token() is None
  for bad in ("", None, "ABC", "3e07889d79b4806z", "../" * 6):
    with pytest.raises(rt.RemoteError):
      rt.register(store, bad, opener=fake_opener({}))


def test_register_surfaces_worker_error_code(tmp_path):
  store = RemoteStore(str(tmp_path))
  err = urllib.error.HTTPError(rt.REGISTER_URL, 403, "x", {}, io.BytesIO(b'{"error":"dongle_taken"}'))
  with pytest.raises(rt.RemoteError) as e:
    rt.register(store, DONGLE, opener=fake_opener(http_error=err))
  assert e.value.code == "dongle_taken"


def test_binary_download_is_verified(tmp_path, pinned):
  store = RemoteStore(str(tmp_path))
  path = rt.ensure_binary(store, opener=fake_opener(binary=pinned), machine="aarch64")
  assert open(path, "rb").read() == pinned
  assert rt.binary_ready(store)

  store2 = RemoteStore(str(tmp_path / "b"))
  with pytest.raises(rt.RemoteError) as e:
    rt.ensure_binary(store2, opener=fake_opener(binary=b"tampered"), machine="aarch64")
  assert e.value.code == "download_checksum_mismatch"
  assert not (tmp_path / "b" / "cloudflared").exists()
  assert [p for p in (tmp_path / "b").iterdir() if p.name.startswith(".cloudflared")] == []

  with pytest.raises(rt.RemoteError) as e:
    rt.ensure_binary(RemoteStore(str(tmp_path / "c")), opener=fake_opener(binary=pinned), machine="x86_64")
  assert e.value.code == "unsupported_arch"


def test_a_connector_that_cannot_be_read_is_not_ready_and_loses_no_answer(tmp_path, pinned, monkeypatch):
  store = RemoteStore(str(tmp_path))
  rt.ensure_binary(store, opener=fake_opener(binary=pinned), machine="aarch64")

  def broken(path, *args, **kwargs):
    if str(path).endswith("cloudflared"):
      raise OSError(5, "Input/output error")
    return open(path, *args, **kwargs)
  monkeypatch.setattr(rt, "open", broken, raising=False)
  assert not rt.status(store, DONGLE)["binary_ready"]

def test_enable_needs_password_then_registers_downloads_and_flags(tmp_path, pinned):
  store = RemoteStore(str(tmp_path))
  opener = fake_opener({"hostname": f"{DONGLE}.hyuklee.cc", "tunnel_token": "T"}, binary=pinned)
  with pytest.raises(rt.RemoteError) as e:
    rt.enable(store, DONGLE, opener=opener, machine="aarch64")
  assert e.value.code == "password_required"
  assert not store.enabled()

  store.set_password("long enough")
  st = rt.enable(store, DONGLE, opener=opener, machine="aarch64")
  assert store.enabled()
  assert st["url"] == f"https://{DONGLE}.hyuklee.cc/"
  assert st["short_url"] == f"https://hyuklee.cc/{DONGLE}"
  assert st["registered"] and st["binary_ready"] and st["has_password"]
  assert "T" not in json.dumps(st), "status never includes the tunnel token"

  assert (tmp_path / "cloudflared.sha256").read_text() == rt.CLOUDFLARED_ARM64_SHA256

  token = store.create_session()
  rt.disable(store)
  assert not store.enabled()
  assert not store.session_valid(token), "turning off ends remote sessions"
  rt.enable(store, DONGLE, opener=opener, machine="aarch64", should_enable=lambda: False)
  assert not store.enabled(), "turned off while enabling stays off"


def test_enable_failure_records_error_and_stays_off(tmp_path):
  store = RemoteStore(str(tmp_path))
  store.set_password("long enough")
  err = urllib.error.URLError("no route")
  def opener(req, timeout=None):
    raise err
  with pytest.raises(rt.RemoteError):
    rt.enable(store, DONGLE, opener=opener, machine="aarch64")
  assert not store.enabled()
  assert rt.status(store, DONGLE)["error"] == "network"
