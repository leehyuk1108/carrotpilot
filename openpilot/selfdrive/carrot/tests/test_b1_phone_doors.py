"""b1_remote: 앱에서 근접도어 감도를 바꾸는 길."""
import asyncio

import pytest

from openpilot.selfdrive.carrot import b1_remote as b1
from openpilot.selfdrive.carrot.phone_doors import settings
from openpilot.selfdrive.carrot.tests.test_b1_mirrors import OPENED, make  # noqa: F401

PHONE = "AA:BB:CC:00:11:22"


@pytest.fixture(autouse=True)
def folder(tmp_path, monkeypatch):
  monkeypatch.setattr(settings, "DIRECTORY", tmp_path / "door")


def order(r, command):
  r.car.seen[0x414000] = (999.0, bytes.fromhex(OPENED))
  asyncio.run(r.ordered(command, "x" * 12))
  told = [b for p, b in r.cloud.posts if p == "ack"][-1]
  return told, [b["data"]["details"]["phoneDoor"] for p, b in r.cloud.posts if p == "status"]


@pytest.mark.parametrize("step,near", enumerate((-12, -14, -15, -16, -17), 1))
def test_each_step_of_the_slider(make, step, near):  # noqa: F811
  settings.register(PHONE)
  r = make()
  told, shown = order(r, f"DOOR_SENSE_{step}")
  assert told["status"] == "done" and shown == [{"registered": True, "step": step}] and r.board.sent == []
  assert settings.profile()[0]["near"] == near and settings.profile()[0]["far"] == -20


def test_without_a_phone_there_is_nothing_to_set(make):  # noqa: F811
  told, shown = order(make(), "DOOR_SENSE_1")
  assert told["status"] == "failed" and "등록" in told["message"] and shown == [{"registered": False}]
  assert settings.registered() is None and not settings.DIRECTORY.exists()


def test_only_known_steps_and_only_from_the_app():
  import base64
  import json

  def message(command):
    return b1.PREFIX + base64.urlsafe_b64encode(json.dumps({"command": command, "id": "x" * 12}).encode()).decode()
  assert b1.decode(message("DOOR_SENSE_5")) == ("DOOR_SENSE_5", "x" * 12)
  assert b1.decode(message("DOOR_SENSE_0")) is None and b1.decode(message("DOOR_SENSE_6")) is None
  assert not set(b1.SENSE) & {"DOOR_LOCK", "DOOR_UNLOCK"}


def test_a_broken_profile_is_shown_without_a_step():
  settings.register(PHONE)
  (settings.DIRECTORY / settings.PROFILE).write_text("[]")
  assert b1.phone_door() == {"registered": True}


@pytest.mark.parametrize("files,model,runs", [
  (("key", "address"), "", True), (("key", "address"), "CHEVROLET_TRAVERSE", True), (("key", "address"), "HYUNDAI_IONIQ_5", False),
  (("key",), "CHEVROLET_TRAVERSE", False), (("address",), "CHEVROLET_TRAVERSE", False), ((), "", False),
  # Without the board the phone does it, for a comma that it knows by its HLINK key.
  (("address", "hlink"), "CHEVROLET_TRAVERSE", True), (("address", "hlink"), "HYUNDAI_IONIQ_5", False), (("hlink",), "CHEVROLET_TRAVERSE", False),
])
def test_the_manager_runs_it_only_with_a_phone_and_a_way_to_the_doors(monkeypatch, files, model, runs):
  from types import SimpleNamespace

  from openpilot.selfdrive.carrot import obd_control
  from openpilot.system.manager import process_config
  paths = {"key": "/data/carrot-b1/key", "address": "/data/wayon-door/system-phone.address"}
  monkeypatch.setattr(obd_control, "is_gm", lambda m: m.startswith("CHEVROLET"))
  monkeypatch.setattr(process_config.os.path, "isfile", lambda p: p in [paths[f] for f in files if f in paths])
  monkeypatch.setattr(process_config, "wayon_ready", lambda *_: "hlink" in files)
  for started in (True, False):
    assert process_config.phone_doors(started, None, SimpleNamespace(carFingerprint=model)) is runs
  assert paths["address"] == str(settings.Path("/data/wayon-door") / settings.ADDRESS)
