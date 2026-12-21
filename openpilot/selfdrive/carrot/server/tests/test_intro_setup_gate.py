"""First-install gate on the web side: the intro is forced and trimmed while the device waits, and finishing it lets
the device drive."""
import importlib
import json
import sys
import types
from pathlib import Path

import pytest

FEATURES = "openpilot.selfdrive.carrot.server.features"


class FakeParams:
  store: dict = {}
  defaults: dict = {}

  def get(self, key):
    return self.store.get(key)

  def get_bool(self, key):
    return bool(self.store.get(key))

  def put_bool(self, key, value):
    self.store[key] = bool(value)

  def get_default_value(self, key):
    return self.defaults.get(key)


@pytest.fixture
def state(tmp_path, monkeypatch):
  """features/__init__.py pulls in every route module (msgq on a Mac); load only intro/state.py."""
  saved = {name: sys.modules.get(name) for name in (FEATURES, f"{FEATURES}.intro", f"{FEATURES}.intro.state")}
  pkg = types.ModuleType(FEATURES)
  pkg.__path__ = [str(Path(__file__).resolve().parents[1] / "features")]
  sys.modules[FEATURES] = pkg
  for name in list(saved)[1:]:
    sys.modules.pop(name, None)
  try:
    mod = importlib.import_module(f"{FEATURES}.intro.state")
    FakeParams.store = {}
    FakeParams.defaults = {}
    monkeypatch.setattr(mod, "HAS_PARAMS", True)
    monkeypatch.setattr(mod, "Params", FakeParams)
    monkeypatch.setattr(mod, "CARROT_STATE_DIR", str(tmp_path))
    monkeypatch.setattr(mod, "CARROT_INTRO_STATE_PATH", str(tmp_path / "intro.json"))
    for name in ("CARROT_WEB_SETTINGS_PATH", "CARROT_SETTING_PROFILES_PATH", "CARROT_SETTING_FAVORITES_PATH"):
      monkeypatch.setattr(mod, name, str(tmp_path / f"{name}.json"))
    monkeypatch.setattr(mod, "get_settings_cached", lambda: (None, None, {"LongTuningKf": {}}, None))
    yield mod
  finally:
    for name, module in saved.items():
      if module is None:
        sys.modules.pop(name, None)
      else:
        sys.modules[name] = module


def test_a_waiting_device_always_gets_the_trimmed_intro(state):
  FakeParams.store = {"HLPilotSetupRequired": True, "CarSelected3": "CHEVROLET_TRAVERSE"}
  boot = state.intro_bootstrap()
  # Even with a car already picked (looks onboarded): only finishing the setup lets the device drive.
  assert boot == {"shouldShow": True, "setupRequired": True, "tour": False, "reason": "setup_required"}
  assert not (Path(state.CARROT_INTRO_STATE_PATH)).exists()


def test_finishing_the_intro_lets_the_device_drive(state):
  FakeParams.store = {"HLPilotSetupRequired": True}
  state.mark_completed(state.REASON_FINISHED)
  assert FakeParams.store["HLPilotSetupRequired"] is False
  assert json.loads(Path(state.CARROT_INTRO_STATE_PATH).read_text())["completed"] is True
  assert state.intro_bootstrap()["shouldShow"] is False


def test_a_completed_intro_with_the_flag_left_over_clears_it(state):
  FakeParams.store = {"HLPilotSetupRequired": True}
  Path(state.CARROT_INTRO_STATE_PATH).write_text(json.dumps({"completed": True, "reason": "user_finished"}))
  boot = state.intro_bootstrap()
  assert boot["shouldShow"] is False and boot["setupRequired"] is False
  assert FakeParams.store["HLPilotSetupRequired"] is False


def test_devices_that_are_not_waiting_keep_the_old_behaviour(state):
  # A device in use is still never put through the real intro; it gets the read-only update tour instead.
  FakeParams.store = {"CarSelected3": "CHEVROLET_TRAVERSE"}
  assert state.intro_bootstrap() == {"shouldShow": True, "setupRequired": False, "tour": True, "reason": "updated"}
  assert json.loads(Path(state.CARROT_INTRO_STATE_PATH).read_text())["reason"] == state.REASON_EXISTING

  Path(state.CARROT_INTRO_STATE_PATH).unlink()
  FakeParams.store = {"CarSelected3": "MOCK"}
  assert state.intro_bootstrap() == {"shouldShow": True, "setupRequired": False, "tour": False, "reason": "fresh_install"}


def test_an_updated_device_sees_the_tour_once(state):
  FakeParams.store = {"CarSelected3": "CHEVROLET_TRAVERSE"}
  assert state.intro_bootstrap()["tour"] is True
  assert state.intro_bootstrap()["tour"] is True          # still due until the tour is closed
  state.mark_tour_seen()
  assert state.intro_bootstrap() == {"shouldShow": False, "setupRequired": False, "tour": False,
                                     "reason": state.REASON_EXISTING}
  saved = json.loads(Path(state.CARROT_INTRO_STATE_PATH).read_text())
  assert saved["completed"] is True and saved["tourSeen"] == state.TOUR_VERSION


def test_an_intro_finished_on_an_older_build_gets_the_tour(state):
  Path(state.CARROT_INTRO_STATE_PATH).write_text(json.dumps({"completed": True, "reason": "user_finished"}))
  assert state.intro_bootstrap()["tour"] is True


def test_finishing_the_real_intro_counts_as_seeing_the_tour(state):
  for reason in (state.REASON_FINISHED, state.REASON_RESTORED, state.REASON_SKIPPED):
    Path(state.CARROT_INTRO_STATE_PATH).unlink(missing_ok=True)
    state.mark_completed(reason)
    assert state.intro_bootstrap()["shouldShow"] is False, reason


def test_a_newer_tour_shows_again(state, monkeypatch):
  FakeParams.store = {"CarSelected3": "CHEVROLET_TRAVERSE"}
  state.intro_bootstrap()
  state.mark_tour_seen()
  assert state.intro_bootstrap()["shouldShow"] is False
  monkeypatch.setattr(state, "TOUR_VERSION", state.TOUR_VERSION + 1)
  assert state.intro_bootstrap()["tour"] is True


def test_the_tour_never_replaces_the_first_install_setup(state):
  FakeParams.store = {"HLPilotSetupRequired": True}
  state.mark_tour_seen()
  boot = state.intro_bootstrap()
  assert boot["setupRequired"] is True and boot["tour"] is False
  assert FakeParams.store["HLPilotSetupRequired"] is True


def test_a_setting_never_written_is_not_a_changed_setting(state):
  # A page loaded during the first boot's build, before manager writes the defaults, must not read as tuned.
  FakeParams.defaults = {"LongTuningKf": "100"}
  FakeParams.store = {}
  assert state._settings_touched(FakeParams()) == ""
  FakeParams.store = {"LongTuningKf": "0"}
  assert state._settings_touched(FakeParams()) == "LongTuningKf"
