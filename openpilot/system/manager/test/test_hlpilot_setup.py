"""First-install gate: only a device that has never booted a carrot build is held offroad, and only once."""
from openpilot.system.manager import hlpilot_setup as hs


class FakeParams:
  def __init__(self, values=None):
    self.values = dict(values or {})

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key))

  def put_bool(self, key, value):
    self.values[key] = bool(value)


def test_a_first_install_is_gated(tmp_path):
  params = FakeParams()
  assert hs.decide_setup_gate(params, str(tmp_path)) is True
  assert params.values[hs.SETUP_REQUIRED_PARAM] is True
  assert hs.setup_required(params)


def test_a_device_that_booted_before_is_never_gated(tmp_path):
  for values in ({"CarSelected3": "MOCK"}, {"CarSelected3": b"CHEVROLET_TRAVERSE"}, {"CarName": "CHEVROLET_BOLT_EUV"}):
    params = FakeParams(values)
    assert hs.decide_setup_gate(params, str(tmp_path)) is False
    assert not hs.setup_required(params)


def test_an_intro_on_record_means_the_web_was_used(tmp_path):
  (tmp_path / "intro.json").write_text("{}")
  params = FakeParams()
  assert hs.decide_setup_gate(params, str(tmp_path)) is False


def test_the_decision_is_made_once(tmp_path):
  params = FakeParams({hs.SETUP_REQUIRED_PARAM: False})
  assert hs.decide_setup_gate(params, str(tmp_path)) is None
  assert params.values[hs.SETUP_REQUIRED_PARAM] is False

  # Cleared by the web, then the next boot (CarSelected3 is on disk by now) leaves it alone.
  params = FakeParams({hs.SETUP_REQUIRED_PARAM: True})
  assert hs.decide_setup_gate(params, str(tmp_path)) is None
  assert params.values[hs.SETUP_REQUIRED_PARAM] is True


def test_a_broken_params_read_never_gates():
  class Broken:
    def get_bool(self, key):
      raise RuntimeError("no params")
  assert hs.setup_required(Broken()) is False


def test_manager_decides_before_writing_defaults():
  # The defaults loop would put CarSelected3 on disk and hide the first boot.
  source = (hs.__file__.rsplit("/", 1)[0] + "/manager.py")
  text = open(source, encoding="utf-8").read()
  assert text.index("decide_setup_gate(params)") < text.index("# set unset params to their default value")


def test_hardwared_holds_a_gated_device_offroad():
  # Read, not imported: hardwared needs msgq, which a Mac does not build.
  text = open(hs.__file__.replace("manager/hlpilot_setup.py", "hardware/hardwared.py"), encoding="utf-8").read()
  assert 'startup_conditions["hlpilot_setup_done"] = not params.get_bool("HLPilotSetupRequired")' in text


def test_the_param_has_no_default():
  # Unset must stay distinguishable from "decided: not required".
  keys = open(hs.__file__.replace("system/manager/hlpilot_setup.py", "common/params_keys.h"), encoding="utf-8").read()
  assert '{"HLPilotSetupRequired", {PERSISTENT, BOOL}},' in keys
