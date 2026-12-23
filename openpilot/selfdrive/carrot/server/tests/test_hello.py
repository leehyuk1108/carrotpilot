import asyncio
import json
import os
import sys
from pathlib import Path
from types import ModuleType

import pytest

DEVICE = "a1b2c3d4e5f60718"


@pytest.fixture
def hello(monkeypatch, tmp_path):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.services import hello as api
  values = {"GitRemote": "https://user:ghp_secret@github.com/leehyuk1108/carrotpilot.git", "GitBranch": "WIP-FR", "GitCommit": "5" * 40}
  monkeypatch.setattr(api, "STATE_PATH", tmp_path / "state" / "hello.json")
  monkeypatch.setattr(api, "param", lambda name: values.get(name, ""))
  monkeypatch.setattr(api, "device_kind", lambda: "mici")
  monkeypatch.setattr(api, "installed_at", lambda: 1792142019)
  monkeypatch.setattr(api, "device_proof", lambda device: "signed." + device)
  monkeypatch.setattr(api.wayon_key, "dongle_id", lambda: DEVICE)
  monkeypatch.setattr(api.wayon_key, "car_name", lambda: "CHEVROLET BOLT")
  api.sent, api.values, api.answer = [], values, (200, {"ok": True, "banned": False})

  async def post(url, payload, token=None):
    api.sent.append((url, payload))
    if isinstance(api.answer, Exception):
      raise api.answer
    return api.answer
  monkeypatch.setattr(api.wayon_key, "cloud_post", post)
  return api


def test_says_exactly_what_the_guide_lists(hello):
  assert asyncio.run(hello.say_hello(1000.0)) is True
  (url, body), = hello.sent
  assert url == "https://dash.hyuklee.cc/api/hello"
  assert body == {"id": DEVICE, "kind": "mici", "car": "CHEVROLET BOLT", "repo": "leehyuk1108/carrotpilot", "branch": "WIP-FR",
                  "commit": "5" * 40, "installed": 1792142019, "proof": "signed." + DEVICE}
  assert "ghp_secret" not in json.dumps(body)


def test_once_a_day_and_again_after_an_update(hello):
  for now in (1000.0, 1300.0, 1000.0 + 86399):
    assert asyncio.run(hello.say_hello(now)) is True
  assert len(hello.sent) == 1
  asyncio.run(hello.say_hello(1000.0 + 86400))
  assert len(hello.sent) == 2
  hello.values["GitCommit"] = "6" * 40
  asyncio.run(hello.say_hello(1000.0 + 86500))
  assert len(hello.sent) == 3
  asyncio.run(hello.say_hello(500.0))   # a clock that went back must not silence it for good
  assert len(hello.sent) == 4


def test_a_failed_try_is_repeated(hello):
  for answer in (hello.wayon_key.CloudUnavailable(), (503, {"error": "proof_unavailable"}), (200, {})):
    hello.answer = answer
    assert asyncio.run(hello.say_hello(1000.0)) is False
  assert not hello.STATE_PATH.exists() and len(hello.sent) == 3
  hello.answer = (200, {"ok": True, "banned": True})   # a banned comma is still only told; nothing here acts on it
  assert asyncio.run(hello.say_hello(1000.0)) is True


@pytest.mark.parametrize("device, kind", [("", "mici"), (DEVICE, "pc"), (DEVICE, "")])
def test_a_pc_or_an_unregistered_device_stays_silent(hello, monkeypatch, device, kind):
  monkeypatch.setattr(hello.wayon_key, "dongle_id", lambda: device)
  monkeypatch.setattr(hello, "device_kind", lambda: kind)
  assert asyncio.run(hello.say_hello(1000.0)) is True
  assert hello.sent == []


@pytest.mark.parametrize("remote, name", [
  ("https://github.com/leehyuk1108/carrotpilot.git", "leehyuk1108/carrotpilot"), ("git@github.com:someone/fork.git", "someone/fork"),
  ("https://tok:en@github.com/a/b/", "a/b"), ("https://gitlab.com/a/b.git", ""), ("file:///Users/me/x", ""), ("", ""),
])
def test_repository_name_never_carries_a_login(hello, remote, name):
  assert hello.repo_name(remote) == name


def test_install_day_comes_from_gits_own_log(hello, tmp_path, monkeypatch):
  monkeypatch.undo()
  from openpilot.selfdrive.carrot.server.services import hello as api
  assert api.installed_at(tmp_path) is None
  (tmp_path / ".git/logs").mkdir(parents=True)
  log = tmp_path / ".git/logs/HEAD"
  log.write_text(f"{'0' * 40} {'1' * 40} A B <a@b.c> 1792142019 +0900\tclone: from https://github.com/a/b\n{'1' * 40} {'2' * 40} A <a@b.c> 1800000000 +0900\treset\n")
  assert api.installed_at(tmp_path) == 1792142019
  log.write_text("garbage\n")
  assert api.installed_at(tmp_path) is None
  # git drops log lines older than 90 days; the file it wrote when cloning still has the day
  (tmp_path / ".git/description").write_text("x")
  os.utime(tmp_path / ".git/description", (1792142014, 1792142014))
  log.write_text(f"{'1' * 40} {'2' * 40} A <a@b.c> 1800000000 +0900\treset\n")
  assert api.installed_at(tmp_path) == 1792142014


def test_the_loop_retries_soon_and_stops_with_the_server(hello, monkeypatch):
  waits, real = [], asyncio.sleep

  async def sleep(seconds):
    waits.append(seconds)
    if len(waits) == 4:
      hello.answer = (200, {"ok": True})
    await (asyncio.Event().wait() if len(waits) > 5 else real(0))
  hello.answer = hello.wayon_key.CloudUnavailable()

  async def run():
    context = hello.hello_context(None)
    monkeypatch.setattr(hello.asyncio, "sleep", sleep)
    await anext(context)
    for _ in range(200):
      await real(0.001)
      if len(waits) > 5:
        break
    with pytest.raises(StopAsyncIteration):
      await anext(context)
  asyncio.run(run())
  assert waits == [15.0, 30.0, 60.0, 120.0, 300.0, 300.0]
