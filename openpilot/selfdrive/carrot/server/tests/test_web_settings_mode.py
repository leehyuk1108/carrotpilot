import json

from openpilot.selfdrive.carrot.server.services import web_settings


def test_settings_mode_defaults_to_beginner_and_accepts_only_the_two_modes():
  assert web_settings.sanitize_web_settings({})["settings_mode"] == "beginner"
  assert web_settings.sanitize_web_settings({"settings_mode": "expert"})["settings_mode"] == "expert"
  assert web_settings.sanitize_web_settings({"settings_mode": "EXPERT"})["settings_mode"] == "expert"
  assert web_settings.sanitize_web_settings({"settings_mode": "pro"})["settings_mode"] == "beginner"

  spec = {field["key"]: field for field in web_settings.web_settings_client_spec()}
  assert spec["settings_mode"] == {"key": "settings_mode", "type": "enum", "default": "beginner", "choices": ["beginner", "expert"]}


def test_saved_settings_without_a_mode_open_in_beginner_mode(tmp_path, monkeypatch):
  # The owner asked for beginner mode as the default (2026-12-21); a device updated from before keeps every other
  # saved setting and gets the switch on top of the settings page.
  settings_path = tmp_path / "web_settings.json"
  settings_path.write_text(json.dumps({"start_page": "setting"}), encoding="utf-8")
  monkeypatch.setattr(web_settings, "CARROT_WEB_SETTINGS_PATH", str(settings_path))

  settings = web_settings.read_web_settings()
  assert settings["settings_mode"] == "beginner"
  assert settings["start_page"] == "setting"

  web_settings.update_web_settings({"settings_mode": "expert"})
  assert web_settings.read_web_settings()["settings_mode"] == "expert"
  assert json.loads(settings_path.read_text(encoding="utf-8"))["settings_mode"] == "expert"
