"""Selectable internal driving model: catalog, contract check, modeld selection/fallback and the parked manager."""
import json
import os
from pathlib import Path

import pytest

from openpilot.selfdrive.modeld import internal_model as im
from openpilot.selfdrive.modeld import internal_model_manager as imm

RDF = im.find("RDF")
CAM = (1344, 760)


@pytest.fixture(autouse=True)
def model_dirs(monkeypatch, tmp_path):
  monkeypatch.setenv("CARROT_INTERNAL_MODEL_DIR", str(tmp_path / "internal"))
  models_dir = tmp_path / "models"
  models_dir.mkdir()
  (models_dir / ".build_stamp").write_text("stamp-1")
  monkeypatch.setattr(im, "MODELS_DIR", models_dir)
  return tmp_path


def stock_metadata(**changes):
  widths = {**im.REQUIRED_HEADS, **im.OPTIONAL_HEADS}
  slices, start = {}, 0
  for name, width in widths.items():
    slices[name] = slice(start, start + width)
    start += width
  slices["pad"] = slice(-2, None)
  meta = {"input_shapes": dict(im.REQUIRED_INPUTS), "output_shapes": {"outputs": (1, start + 2)}, "output_slices": slices}
  meta.update(changes)
  return meta


def compile_ok(model, stamp="stamp-1", cameras=(CAM,)):
  im.model_dir(model).mkdir(parents=True, exist_ok=True)
  im.pkl_path(model).write_bytes(b"x" * 10)
  im.write_json(im.compiled_path(model), {"sha256": model.sha256, "stamp": stamp, "cameras": [list(c) for c in cameras], "pkl_size": 10})


def test_catalog_has_one_stock_model_and_pinned_https_downloads():
  assert im.stock_model().id == im.STOCK_ID and sum(m.stock for m in im.CATALOG) == 1
  assert len({m.id for m in im.CATALOG}) == len(im.CATALOG)
  for m in im.CATALOG:
    assert len(m.sha256) == 64 and int(m.sha256, 16) >= 0 and m.size > 0
    assert m.stock or m.url.startswith("https://")


def test_contract_accepts_stock_layout_with_or_without_action():
  assert im.contract_errors(stock_metadata()) == []
  meta = stock_metadata()
  del meta["output_slices"]["action"]
  assert im.contract_errors(meta) == []


@pytest.mark.parametrize("change,expected", [
  ({"input_shapes": {**im.REQUIRED_INPUTS, "features_buffer": (1, 28, 512)}}, "input features_buffer shape"),
  # a 32-frame history needs the matching 33-entry desire_pulse
  ({"input_shapes": {**im.REQUIRED_INPUTS, "features_buffer": (1, 32, 512)}}, "input desire_pulse shape (1, 25, 8) != (1, 33, 8)"),
  ({"input_shapes": {**im.REQUIRED_INPUTS, "lateral_control_params": (1, 2)}}, "unexpected input lateral_control_params"),
  ({"output_shapes": {"a": (1, 10), "b": (1, 10)}}, "expected one output"),
])
def test_contract_rejects_other_inputs_and_outputs(change, expected):
  assert any(expected in e for e in im.contract_errors(stock_metadata(**change)))


def state_metadata(history=32, **changes):
  meta = stock_metadata()
  inputs = im.state_history_inputs(history)
  meta["input_shapes"] = dict(inputs)
  meta["output_shapes"] = {**meta["output_shapes"], **{f"next_{k}": v for k, v in inputs.items() if k.startswith("state_")}}
  meta.update(changes)
  return meta


@pytest.mark.parametrize("history", im.QUEUE_HISTORIES)
def test_contract_accepts_the_queue_layout_with_a_24_or_32_frame_history(history):
  meta = stock_metadata(input_shapes=im.queue_history_inputs(history))
  assert im.contract_kind(meta) == "queue" and im.contract_errors(meta) == []


@pytest.mark.parametrize("history", im.QUEUE_HISTORIES)
def test_contract_accepts_the_state_queue_layout(history):
  meta = state_metadata(history)
  assert im.contract_kind(meta) == "state" and im.contract_errors(meta) == []
  assert meta["input_shapes"]["state_feat_q"] == (4 * history, 1, 512)
  assert meta["input_shapes"]["state_desire_q"] == (4 * (history + 1), 1, 8)


def test_contract_rejects_broken_state_layouts():
  meta = state_metadata()
  del meta["output_shapes"]["next_state_feat_q"]
  assert "missing output next_state_feat_q" in im.contract_errors(meta)
  meta = state_metadata()
  meta["output_shapes"]["next_state_desire_q"] = (100, 1, 8)
  assert any("output next_state_desire_q shape" in e for e in im.contract_errors(meta))
  meta = state_metadata()
  meta["input_shapes"]["state_img_q"] = (2, 9, 6, 128, 256)
  assert any("input state_img_q shape" in e for e in im.contract_errors(meta))
  meta = state_metadata()
  meta["input_shapes"]["state_feat_q"] = (112, 1, 512)   # 28 frames: not a history modeld knows
  assert any("input state_feat_q shape" in e for e in im.contract_errors(meta))
  meta = state_metadata()
  meta["output_shapes"]["debug"] = (1, 3)
  meta["input_shapes"]["lateral_control_params"] = (1, 2)
  errors = im.contract_errors(meta)
  assert "unexpected output debug" in errors and "unexpected input lateral_control_params" in errors
  meta = state_metadata()
  meta["output_slices"]["plan"] = slice(0, 900)
  assert any("head plan width 900" in e for e in im.contract_errors(meta))


def test_contract_rejects_wrong_head_width_missing_head_and_unknown_head():
  meta = stock_metadata()
  meta["output_slices"]["meta"] = slice(0, 53)
  del meta["output_slices"]["plan"]
  meta["output_slices"]["mystery"] = slice(0, 1)
  errors = im.contract_errors(meta)
  assert any("head meta width 53" in e for e in errors)
  assert any("missing head plan" in e for e in errors)
  assert any("unexpected head mystery" in e for e in errors)


def test_stock_request_or_garbage_uses_stock():
  assert im.select_for_modeld(*CAM) is None
  im.request_path().write_text("{not json")
  assert im.select_for_modeld(*CAM) is None
  im.write_json(im.request_path(), {"id": "NOPE"})
  assert im.select_for_modeld(*CAM) is None
  assert im.read_json(im.runtime_path())["active_id"] == im.STOCK_ID


@pytest.mark.parametrize("prepare,reason", [
  (lambda: None, "not_compiled"),
  (lambda: compile_ok(RDF, stamp="old"), "stale_build"),
  (lambda: compile_ok(RDF, cameras=((1928, 1208),)), "camera"),
  (lambda: (compile_ok(RDF), im.pkl_path(RDF).write_bytes(b"short")), "missing"),
])
def test_unusable_artifact_falls_back_with_a_reason(prepare, reason):
  im.write_request(RDF)
  prepare()
  assert im.select_for_modeld(*CAM) is None
  runtime = im.read_json(im.runtime_path())
  assert runtime["active_id"] == im.STOCK_ID and runtime["fallback_reason"] == reason


def test_missing_build_stamp_never_uses_a_custom_model():
  im.write_request(RDF)
  compile_ok(RDF)
  (im.MODELS_DIR / ".build_stamp").unlink()
  assert im.select_for_modeld(*CAM) is None


def start(internal_runs=True, loaded=True):
  """One modeld start that stops (or crashes) without reaching healthy."""
  selected = im.select_for_modeld(*CAM)
  if selected is not None and loaded:
    im.mark_loaded(selected)
    im.HealthTracker(selected).attempt(internal_runs)
  return selected


def test_ready_model_is_selected_and_tracked_from_its_first_inference_until_healthy():
  im.write_request(RDF)
  compile_ok(RDF)
  selected = im.select_for_modeld(*CAM)
  assert selected is not None and selected.pkl_path == im.pkl_path(RDF)
  assert im.read_json(im.runtime_path())["loading"] is True
  im.mark_loaded(selected)
  runtime = im.read_json(im.runtime_path())
  assert runtime["loading"] is False and runtime["pending"] is False and runtime["used"] is False
  health = im.HealthTracker(selected)
  health.attempt()
  assert im.read_json(im.runtime_path())["pending"] is True and im.read_json(im.runtime_path())["used"] is True
  for _ in range(im.HEALTHY_PUBLISHES):
    health.publish()
  runtime = im.read_json(im.runtime_path())
  assert runtime["pending"] is False and runtime["unhealthy_starts"] == 0 and runtime["active_id"] == "RDF"


def test_two_unhealthy_starts_block_the_model_until_selected_again():
  im.write_request(RDF)
  compile_ok(RDF)
  assert start() is not None        # start 1, crashes before healthy
  assert start() is not None        # start 2 (1 unhealthy so far), crashes again
  assert im.select_for_modeld(*CAM) is None       # 2 unhealthy starts: stock
  assert im.read_json(im.runtime_path())["fallback_reason"] == "crashed"
  assert im.select_for_modeld(*CAM) is None       # stays blocked
  im.reset_runtime_block(RDF)
  assert im.select_for_modeld(*CAM) is not None


def test_native_crash_while_loading_counts_as_unhealthy():
  im.write_request(RDF)
  compile_ok(RDF)
  assert start(loaded=False) is not None
  assert start(loaded=False) is not None
  assert im.select_for_modeld(*CAM) is None
  assert im.read_json(im.runtime_path())["fallback_reason"] == "crashed"


def test_starts_where_only_an_external_model_ran_never_block_the_selected_model():
  im.write_request(RDF)
  compile_ok(RDF)
  for _ in range(4):
    assert start(internal_runs=False) is not None
  runtime = im.read_json(im.runtime_path())
  assert runtime["unhealthy_starts"] == 0 and runtime["used"] is False


def test_load_failure_blocks_immediately():
  im.write_request(RDF)
  compile_ok(RDF)
  selected = im.select_for_modeld(*CAM)
  im.record_load_failure(selected)
  assert im.select_for_modeld(*CAM) is None
  assert im.read_json(im.runtime_path())["fallback_reason"] == "load_failed"


def test_select_for_modeld_never_raises(monkeypatch):
  monkeypatch.setattr(im, "requested_model", lambda: 1 / 0)
  assert im.select_for_modeld(*CAM) is None


# --- parked manager ------------------------------------------------------------------------------------------
class FakeParams:
  """The manager's parked state (system/manager/parked.py): the car off, or driving with the ignition on."""
  def __init__(self, onroad=False):
    self.onroad = onroad

  def __call__(self):
    return {"allowed": not self.onroad, "started": self.onroad, "ignition": self.onroad, "parked": False,
            "drive": 1.0 if self.onroad else None}


def manager(onroad=False):
  return imm.Manager(FakeParams(onroad), cameras=[CAM])


def test_manager_pipeline_downloads_validates_compiles_then_reports_ready(monkeypatch):
  im.write_request(RDF)
  calls = []
  m = manager()
  monkeypatch.setattr(m, "download", lambda model, token: calls.append("download") or im.onnx_path(model))
  monkeypatch.setattr(m, "validate", lambda model, token, path: calls.append("validate"))
  monkeypatch.setattr(m, "compile", lambda model, token, path, stamp: (calls.append(("compile", stamp)), compile_ok(model)))
  m.step()
  assert calls == ["download", "validate", ("compile", "stamp-1")]
  assert im.read_json(im.status_path())["phase"] == "ready"
  m.step()   # already compiled for this build: nothing to do
  assert len(calls) == 3


def test_manager_contract_failure_is_not_retried_until_selected_again(monkeypatch):
  im.write_request(RDF, now=1)
  m = manager()
  calls = []
  monkeypatch.setattr(m, "download", lambda model, token: im.onnx_path(model))
  def bad(model, token, path):
    calls.append(1)
    raise imm.StepError("contract", "missing head plan")
  monkeypatch.setattr(m, "validate", bad)
  m.step()
  m.step()
  status = im.read_json(im.status_path())
  assert status["phase"] == "error" and status["error_code"] == "contract" and calls == [1]
  im.write_request(RDF, now=2)   # a new selection retries
  m.step()
  assert calls == [1, 1]


def test_manager_stops_work_when_the_ignition_turns_on(monkeypatch):
  im.write_request(RDF)
  m = manager(onroad=True)
  monkeypatch.setattr(m, "download", lambda *a: pytest.fail("must not download onroad"))
  m.step()
  status = im.read_json(im.status_path())
  assert status["phase"] == "error" and status["error_code"] == "waiting_offroad"


def test_manager_recompiles_after_a_build_change(monkeypatch):
  im.write_request(RDF)
  compile_ok(RDF, stamp="stamp-0")
  m = manager()
  monkeypatch.setattr(m, "download", lambda model, token: im.onnx_path(model))
  monkeypatch.setattr(m, "validate", lambda *a: None)
  compiled = []
  monkeypatch.setattr(m, "compile", lambda model, token, path, stamp: (compiled.append(stamp), compile_ok(model, stamp=stamp)))
  m.step()
  assert compiled == ["stamp-1"] and im.artifact_problem(RDF, *CAM) is None


def test_manager_writes_stock_status_for_stock_selection():
  im.write_request(im.stock_model())
  manager().step()
  assert im.read_json(im.status_path())["phase"] == "stock"


def test_real_download_checks_the_pinned_size_and_hash(monkeypatch):
  im.write_request(RDF)
  m = manager()

  def fake_download(manifest, cache_dir, progress_callback=None, phase_callback=None):
    assert manifest.sha256 == RDF.sha256 and manifest.size == RDF.size and manifest.url == RDF.url
    raise OSError(f"model sha256 mismatch: expected {RDF.sha256}, got {'0' * 64}")

  import openpilot.selfdrive.modeld.big_model as big_model
  monkeypatch.setattr(big_model, "_download_model", fake_download)
  with pytest.raises(imm.StepError) as e:
    m.download(RDF, 1)
  assert e.value.code == "sha"


def test_compile_command_uses_the_stock_build_flags(monkeypatch, tmp_path):
  m = manager()
  seen = {}

  class FakeProc:
    returncode = 0
    def __init__(self, cmd, **kw):
      seen.update(cmd=cmd, env=kw["env"])
      Path(cmd[cmd.index("--output") + 1]).write_bytes(b"compiled-pkl")
    def poll(self):
      return 0
  monkeypatch.setattr(imm.subprocess, "Popen", FakeProc)
  monkeypatch.setattr(imm.Path, "is_file", lambda self: str(self) == "/TICI" or Path.exists(self))
  monkeypatch.setattr(imm, "compile_core_available", lambda: False)   # parked comma: cores 4-7 offline
  import openpilot.selfdrive.modeld.helpers as helpers
  monkeypatch.setattr(helpers, "validate_model_file", lambda path: pytest.fail("must not load the model (GPU) in the manager"))
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  im.model_dir(RDF).mkdir(parents=True)
  m.compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  cmd = seen["cmd"]
  assert cmd[0] != "taskset" and Path(cmd[1]).name == "compile_internal.py" and cmd[2] == "queue"
  assert cmd[cmd.index("--camera-resolutions") + 1] == "1344x760" and cmd[cmd.index("--frame-skip") + 1] == "4"
  assert cmd[cmd.index("--model-size") + 1] == "512x256"
  assert all(seen["env"][k] == v for k, v in imm.QCOM_FLAGS.items())
  compiled = json.loads(im.compiled_path(RDF).read_text())
  assert compiled["stamp"] == "stamp-1" and compiled["cameras"] == [list(CAM)] and im.pkl_path(RDF).read_bytes() == b"compiled-pkl"


def test_a_state_queue_model_is_compiled_with_its_own_compiler(monkeypatch):
  m = manager()
  seen = {}

  class FakeProc:
    returncode = 0
    def __init__(self, cmd, **kw):
      seen.update(cmd=cmd)
      Path(cmd[cmd.index("--output") + 1]).write_bytes(b"compiled-pkl")
    def poll(self):
      return 0
  monkeypatch.setattr(imm.subprocess, "Popen", FakeProc)
  monkeypatch.setattr(imm, "compile_core_available", lambda: False)
  monkeypatch.setattr(imm, "read_metadata", lambda path: state_metadata())
  model = im.find("CHDRIVING")
  im.model_dir(model).mkdir(parents=True)
  m.compile(model, 1, im.onnx_path(model), "stamp-1")
  assert Path(seen["cmd"][1]).name == "compile_internal.py" and seen["cmd"][2] == "state"
  assert all((imm.MODELD_DIR / f).is_file() for f in ("compile_internal.py", "compile_modeld_state.py", "compile_modeld.py"))


def test_compile_internal_keeps_kernels_with_large_private_memory_out(monkeypatch):
  import struct
  import tinygrad.engine.realize as realize
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.modeld import compile_internal as ci

  def lib(pvt):
    b = bytearray(0x400)
    struct.pack_into("<I", b, 0x110, 0x200)
    struct.pack_into("<I", b, 0x200 + 0xc8, pvt)
    return bytes(b)
  assert ci.qcom_pvtmem(lib(3232)) == 3232 and ci.qcom_pvtmem(b"short") is None

  from tinygrad.helpers import NOOPT
  calls = []
  def orig(ast, renderer):
    noopt = bool(NOOPT.value)
    calls.append((ast, noopt))
    pvt = {"big": 3232 if not noopt else 120, "small": 60, "worse": 400}[ast]
    return NS(src=(None, None, None, None, NS(arg=lib(pvt))), arg=NS(name=ast))
  monkeypatch.setattr(realize, "to_program", orig)
  qcom = type("QCOMCLRenderer", (), {})()
  qcom.target = NS(device="QCOM")
  logs = []
  ci.keep_kernels_small(log=lambda *a, **k: logs.append(a[0]))
  assert ci.qcom_pvtmem(realize.to_program("small", qcom).src[4].arg) == 60          # small kernels: compiled once
  assert ci.qcom_pvtmem(realize.to_program("big", qcom).src[4].arg) == 120           # recompiled without optimizations
  assert calls[-2:] == [("big", False), ("big", True)] and "needs 3232 B" in logs[-1]
  cpu = type("ClangRenderer", (), {})()
  cpu.target = NS(device="CPU")
  assert ci.qcom_pvtmem(realize.to_program("big", cpu).src[4].arg) == 3232           # other devices untouched


def test_unreadable_metadata_at_compile_is_a_contract_error(monkeypatch):
  def broken(path):
    raise ValueError("truncated")
  monkeypatch.setattr(imm, "read_metadata", broken)
  im.model_dir(RDF).mkdir(parents=True)
  with pytest.raises(imm.StepError) as e:
    manager().compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert e.value.code == "contract"


def test_scarab_of_openpilot_1_0_fits_the_state_contract_as_read_from_its_onnx():
  # Inputs, outputs and output slices exactly as read from commaai/openpilot 5df3948e driving_supercombo.onnx
  # (586696c9…, 69,699,274 B): the state-queue layout with a 32-frame history and an action head.
  inputs = {"new_img": (2, 6, 128, 256), "desire": (8,), "traffic_convention": (1, 2), "action_t": (1, 2),
            "state_img_q": (2, 5, 6, 128, 256), "state_desire_q": (132, 1, 8), "state_feat_q": (128, 1, 512)}
  outputs = {"outputs": (1, 2580), "next_state_img_q": (2, 5, 6, 128, 256), "next_state_desire_q": (132, 1, 8),
             "next_state_feat_q": (128, 1, 512)}
  widths = [("lane_lines", 528), ("lane_lines_prob", 8), ("road_edges", 264), ("meta", 55), ("desire_pred", 32), ("pose", 12),
            ("wide_from_device_euler", 6), ("road_transform", 12), ("plan", 990), ("lead", 144), ("lead_prob", 3),
            ("desire_state", 8), ("action", 4), ("hidden_state", 512)]
  slices, start = {}, 0
  for name, width in widths:
    slices[name] = slice(start, start + width)
    start += width
  slices["pad"] = slice(start, start + 2)
  assert start + 2 == outputs["outputs"][1]
  meta = {"input_shapes": inputs, "output_shapes": outputs, "output_slices": slices}
  assert im.contract_kind(meta) == "state" and im.contract_errors(meta) == []
  scarab = im.find("SCARAB")
  assert scarab is not None and not scarab.stock and scarab.experimental
  assert scarab.sha256 in scarab.url and scarab.size == 69_699_274
  assert im.model_dir(scarab).name == f"SCARAB-{scarab.sha256[:16]}"


@pytest.mark.parametrize("model_id,env", [("CHDRIVING", "CARROT_TEST_CH_ONNX"), ("POLARISVEGA", "CARROT_TEST_POLARIS_ONNX"),
                                          ("POLARISVEGA2", "CARROT_TEST_POLARIS2_ONNX"), ("SCARAB", "CARROT_TEST_SCARAB_ONNX")])
def test_new_catalog_models_match_a_contract_when_available(model_id, env):
  path = Path(os.getenv(env, "/nonexistent"))
  if not path.is_file():
    pytest.skip(f"{env} not set")
  from openpilot.selfdrive.modeld.internal_model_onnx import read_metadata
  meta = read_metadata(path)
  model = im.find(model_id)
  assert im.contract_errors(meta) == [] and meta["model_checkpoint"] == model.checkpoint
  assert path.stat().st_size == model.size


def test_rdf_onnx_metadata_matches_the_contract_when_available():
  path = Path(os.getenv("CARROT_TEST_RDF_ONNX", "/data/tmp/model-sel/rdf.onnx"))
  if not path.is_file():
    pytest.skip("RDF ONNX not downloaded here")
  from openpilot.selfdrive.modeld.get_model_metadata import make_metadata_dict
  assert im.contract_errors(make_metadata_dict(str(path))) == []


def test_runtime_failure_after_healthy_blocks_the_model_with_its_reason():
  im.write_request(RDF)
  compile_ok(RDF)
  selected = im.select_for_modeld(*CAM)
  health = im.HealthTracker(selected)
  for _ in range(im.HEALTHY_PUBLISHES):
    health.publish()
  im.record_runtime_failure(selected)   # modeld is about to stop on an inference error
  assert im.select_for_modeld(*CAM) is None
  assert im.read_json(im.runtime_path())["fallback_reason"] == "runtime_failed"
  assert im.select_for_modeld(*CAM) is None   # still blocked, same reason
  assert im.read_json(im.runtime_path())["fallback_reason"] == "runtime_failed"


def test_outputs_of_an_external_model_do_not_make_the_selected_model_healthy():
  im.write_request(RDF)
  compile_ok(RDF)
  im.write_json(im.runtime_path(), {"sha256": RDF.sha256, "unhealthy_starts": 1})   # one earlier bad start
  selected = im.select_for_modeld(*CAM)
  im.mark_loaded(selected)
  health = im.HealthTracker(selected)
  health.attempt()                      # it ran once, then an external model took over
  for _ in range(im.HEALTHY_PUBLISHES * 2):
    health.publish(produced_by_internal=False)
  runtime = im.read_json(im.runtime_path())
  assert runtime["unhealthy_starts"] == 1 and health.selected is selected   # not reset to healthy


class FakeChild:
  def __init__(self, polls_before_exit=1000, returncode=0, on_poll=None):
    self.polls, self.returncode, self.on_poll, self.killed = polls_before_exit, None, on_poll, False
    self._code = returncode

  def poll(self):
    if self.on_poll:
      self.on_poll(self)
    if self.killed:
      self.returncode = -9
    elif self.polls <= 0:
      self.returncode = self._code
    self.polls -= 1
    return self.returncode

  def kill(self):
    self.killed = True

  def wait(self, timeout=None):
    return self.returncode


def run_compile(monkeypatch, m, child):
  monkeypatch.setattr(imm.subprocess, "Popen", lambda *a, **k: child)
  monkeypatch.setattr(imm.time, "sleep", lambda s: None)
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  return m.compile(RDF, 1, im.onnx_path(RDF), "stamp-1")


@pytest.mark.parametrize("when", ["before", "as it starts"])
def test_a_compile_does_not_start_beside_a_job_that_asked_for_room(monkeypatch, when):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  asked = [when == "before"]
  monkeypatch.setattr(imm, "asked_by", lambda: "jetson-disk" if asked[0] else None)
  m = manager()
  status, phases = m.status, []
  def said(model, token, phase, **kw):
    status(model, token, phase, **kw)
    phases.append(phase)
    asked[0] = True
  monkeypatch.setattr(m, "status", said)
  child = FakeChild(on_poll=lambda _: pytest.fail("the compiler started"))
  with pytest.raises(imm.StepError, match="another job"):
    run_compile(monkeypatch, m, child)
  assert phases == ([] if when == "before" else ["compiling"])


def test_stop_signal_during_compile_kills_the_child_and_leaves_a_resumable_status(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())   # the compiler is faked, the ONNX absent
  im.write_request(RDF)
  m = manager()
  def signal_arrives(child):
    if child.polls == 998 and not m.stopping:
      m.stopping = True      # what the SIGTERM handler does
      m.kill_child()
  child = FakeChild(on_poll=signal_arrives)
  m.status(RDF, 1, "compiling")
  with pytest.raises(imm.Stop):
    run_compile(monkeypatch, m, child)
  assert child.killed and m.child is None
  assert not im.compiled_path(RDF).exists() and not im.pkl_path(RDF).exists()
  m.mark_paused()
  status = im.read_json(im.status_path())
  assert status["phase"] == "error" and status["error_code"] == "waiting_offroad"


def test_ignition_on_as_the_compiler_exits_does_not_finish_the_artifact(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())   # the compiler is faked, the ONNX absent
  im.write_request(RDF)
  params = FakeParams()
  m = imm.Manager(params, cameras=[CAM])
  out = im.pkl_path(RDF).with_name(im.PKL_NAME + ".tmp")
  def exits_while_ignition_turns_on(child):
    if child.polls == 0:
      out.write_bytes(b"compiled-pkl")
      params.onroad = True
  with pytest.raises(imm.StepError) as e:
    run_compile(monkeypatch, m, FakeChild(polls_before_exit=0, on_poll=exits_while_ignition_turns_on))
  assert e.value.code == "waiting_offroad"
  assert not out.exists() and not im.pkl_path(RDF).exists() and not im.compiled_path(RDF).exists()


def test_a_handover_to_an_external_model_then_a_normal_stop_is_not_a_failure():
  im.write_request(RDF)
  compile_ok(RDF)
  for _ in range(4):   # each start: 3 internal outputs, then Jetlink takes over, then the manager stops modeld
    selected = im.select_for_modeld(*CAM)
    assert selected is not None
    im.mark_loaded(selected)
    health = im.HealthTracker(selected)
    for _ in range(3):
      health.attempt(True)
      health.publish(True)
    health.attempt(False)
    health.publish(False)
    assert im.read_json(im.runtime_path())["used"] is False   # the card does not claim it is running
    im.mark_clean_stop()
  assert im.read_json(im.runtime_path())["unhealthy_starts"] == 0


def test_a_crash_when_the_internal_model_takes_back_over_is_counted():
  im.write_request(RDF)
  compile_ok(RDF)
  for _ in range(2):   # internal, Jetlink, then the internal model crashes modeld natively as it takes over again
    selected = im.select_for_modeld(*CAM)
    assert selected is not None
    im.mark_loaded(selected)
    health = im.HealthTracker(selected)
    health.attempt(True)
    health.publish(True)
    health.attempt(False)
    health.publish(False)
    health.attempt(True)   # JoiningModel may still look active here; pending was never cleared anyway
  assert im.select_for_modeld(*CAM) is None
  assert im.read_json(im.runtime_path())["fallback_reason"] == "crashed"


def test_a_normal_stop_before_healthy_is_not_counted():
  im.write_request(RDF)
  compile_ok(RDF)
  for _ in range(3):   # short drives
    selected = im.select_for_modeld(*CAM)
    im.mark_loaded(selected)
    health = im.HealthTracker(selected)
    for _ in range(10):
      health.attempt(True)
      health.publish(True)
    im.mark_clean_stop()
  assert im.select_for_modeld(*CAM) is not None
  assert im.read_json(im.runtime_path())["unhealthy_starts"] == 0


def test_in_use_follows_the_producing_model_after_healthy():
  im.write_request(RDF)
  compile_ok(RDF)
  selected = im.select_for_modeld(*CAM)
  im.mark_loaded(selected)
  health = im.HealthTracker(selected)
  for _ in range(im.HEALTHY_PUBLISHES):
    health.attempt(True)
    health.publish(True)
  assert im.read_json(im.runtime_path())["used"] is True and im.read_json(im.runtime_path())["pending"] is False
  health.publish(False)
  assert im.read_json(im.runtime_path())["used"] is False
  health.publish(True)
  runtime = im.read_json(im.runtime_path())
  assert runtime["used"] is True and runtime["unhealthy_starts"] == 0


def test_modeld_marks_the_managers_sigint_as_a_clean_stop_before_loading_the_model():
  import ast
  tree = ast.parse((Path(im.__file__).parent / "modeld.py").read_text())
  function = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "main")
  body = ast.unparse(function)
  assert body.index("install_clean_stop_handler()") < body.index("create_internal_model(vipc_client_main")
  block = next(n for n in ast.walk(function) if isinstance(n, ast.If) and "install_clean_stop_handler" in ast.unparse(n.body))
  installer = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "install_clean_stop_handler")
  handlers, stops = {}, []
  def default_int_handler(signum, frame):
    raise KeyboardInterrupt
  fake_signal = type("S", (), {"SIGINT": 2, "signal": staticmethod(lambda sig, fn: handlers.__setitem__(sig, fn)),
                               "default_int_handler": staticmethod(default_int_handler)})
  for stock, installed in ((True, False), (False, True)):
    handlers.clear()
    internal = type("I", (), {"mark_clean_stop": staticmethod(lambda: stops.append(1)),
                              "requested_model": staticmethod(lambda stock=stock: type("M", (), {"stock": stock}))})
    scope = {"signal": fake_signal, "internal_model": internal}
    exec(compile(ast.fix_missing_locations(ast.Module(body=[installer, block], type_ignores=[])), "<sigint>", "exec"), scope)
    assert (2 in handlers) == installed   # the stock model keeps the default SIGINT behaviour
  with pytest.raises(KeyboardInterrupt):
    handlers[2](2, None)
  assert stops == [1]


def test_a_normal_stop_while_loading_is_not_counted():
  im.write_request(RDF)
  compile_ok(RDF)
  for _ in range(3):
    assert im.select_for_modeld(*CAM) is not None   # loading=True
    im.mark_clean_stop()                            # the manager stopped modeld during the load
  assert im.select_for_modeld(*CAM) is not None
  assert im.read_json(im.runtime_path())["unhealthy_starts"] == 0


def test_egpu_standby_warmup_failure_blocks_the_selected_model(monkeypatch):
  import ast
  import sys
  import types
  im.write_request(RDF)
  compile_ok(RDF)
  selected = im.select_for_modeld(*CAM)
  im.mark_loaded(selected)
  tree = ast.parse((Path(im.__file__).parent / "modeld.py").read_text())
  block = next(n for n in ast.walk(tree) if isinstance(n, ast.If) and isinstance(n.test, ast.Name)
               and n.test.id == "usbgpu_model_loaded" and any(isinstance(b, ast.ImportFrom) and b.module and
               b.module.endswith("internal_model_warmup") for b in n.body))
  def warm(model, client):
    assert im.read_json(im.runtime_path())["loading"] is True   # a native crash here would count
    raise RuntimeError("selected internal model output is not finite")
  monkeypatch.setitem(sys.modules, "openpilot.selfdrive.modeld.internal_model_warmup",
                      types.SimpleNamespace(warm_internal_model_from_camera=warm))
  scope = {"usbgpu_model_loaded": True, "internal_selected": selected, "internal_model": im,
           "small_model": object(), "vipc_client_main": object()}
  with pytest.raises(RuntimeError):
    exec(compile(ast.fix_missing_locations(ast.Module(body=[block], type_ignores=[])), "<warmup>", "exec"), scope)
  assert im.select_for_modeld(*CAM) is None
  assert im.read_json(im.runtime_path())["fallback_reason"] == "runtime_failed"


def test_compile_core_needs_the_core_online_and_allowed(monkeypatch, tmp_path):
  states = {"online": "0\n", "affinity": {0, 1, 2, 3, 7}}
  real_read_text = Path.read_text
  monkeypatch.setattr(imm.Path, "read_text", lambda self, *a, **k: states["online"] if "cpu7/online" in str(self) else real_read_text(self, *a, **k))
  monkeypatch.setattr(imm.os, "sched_getaffinity", lambda pid: states["affinity"], raising=False)
  real_is_file = Path.is_file
  monkeypatch.setattr(imm.Path, "is_file", lambda self: True if str(self) == "/usr/bin/taskset" else real_is_file(self))
  assert imm.compile_core_available() is False          # offline while parked
  states["online"] = "1\n"
  assert imm.compile_core_available() is True
  states["affinity"] = {0, 1, 2, 3, 4, 5}
  assert imm.compile_core_available() is False          # not allowed for the manager's processes


# --- weight patch models (WMI V11) -------------------------------------------------------------------------------
WMIV11 = im.find("WMIV11")


def test_patch_models_are_pinned_and_their_copies_stay_inside_both_files():
  for m in im.CATALOG:
    if m.patch is None:
      continue
    p = m.patch
    assert p.template_sha256 == im.stock_model().sha256 and p.template_size == im.stock_model().size
    assert len(p.part_sha256) == 64 and p.part_size > 0 and m.url.startswith("https://") and not m.stock
    spans = sorted((dst, dst + n) for dst, _src, n in p.copies)
    assert all(n > 0 and dst + n <= p.template_size and src + n <= p.part_size for dst, src, n in p.copies)
    assert all(a_end <= b_start for (_a, a_end), (b_start, _b) in zip(spans, spans[1:], strict=False))


def _patch_model(tmp_path, template: bytes, part: bytes, copies, result: bytes | None = None):
  import dataclasses
  import hashlib
  out = bytearray(template)
  for dst, src, n in copies:
    out[dst:dst + n] = part[src:src + n]
  result = bytes(out) if result is None else result
  stock_onnx = tmp_path / "models" / im.ONNX_NAME
  stock_onnx.write_bytes(template)
  sha = lambda b: hashlib.sha256(b).hexdigest()
  patch = im.WeightPatch(template_sha256=sha(template), template_size=len(template), part_sha256=sha(part),
                         part_size=len(part), copies=tuple(copies))
  return dataclasses.replace(WMIV11, size=len(result), sha256=sha(result), patch=patch), bytes(out)


def test_build_patched_applies_the_copies_and_checks_every_hash(tmp_path):
  model, expected = _patch_model(tmp_path, b"T" * 64, b"0123456789", [(4, 0, 3), (40, 7, 3)])
  part = tmp_path / "part.onnx"
  part.write_bytes(b"0123456789")
  target = tmp_path / "out.onnx"
  imm.build_patched(model, part, target)
  assert target.read_bytes() == expected == b"TTTT012" + b"T" * 33 + b"789" + b"T" * 21


@pytest.mark.parametrize("broken,code", [("template", "template"), ("part", "sha"), ("result", "sha"), ("range", "contract")])
def test_build_patched_rejects_a_changed_stock_model_part_or_result(tmp_path, broken, code):
  copies = [(4, 0, 3)] if broken != "range" else [(62, 0, 3)]
  model, _ = _patch_model(tmp_path, b"T" * 64, b"0123456789", copies,
                          result=b"x" * 64 if broken == "result" else None)
  if broken == "template":
    (tmp_path / "models" / im.ONNX_NAME).write_bytes(b"U" * 64)   # e.g. an update changed the stock model
  part = tmp_path / "part.onnx"
  part.write_bytes(b"0123456789" if broken != "part" else b"9123456789")
  target = tmp_path / "out.onnx"
  with pytest.raises(imm.StepError) as e:
    imm.build_patched(model, part, target)
  assert e.value.code == code and not target.exists() and not target.with_name(target.name + ".tmp").exists()


def test_download_of_a_patch_model_fetches_the_part_then_builds_and_verifies_the_onnx(monkeypatch, tmp_path):
  model, expected = _patch_model(tmp_path, b"T" * 64, b"0123456789", [(4, 0, 3)])
  monkeypatch.setattr(im, "CATALOG", (*[m for m in im.CATALOG if m.id != model.id], model))
  seen = []

  def fake_download(manifest, cache_dir, progress_callback=None, phase_callback=None):
    seen.append(manifest)
    cache_dir.mkdir(parents=True, exist_ok=True)
    path = cache_dir / manifest.cache_filename
    path.write_bytes(b"0123456789")
    return path

  import openpilot.selfdrive.modeld.big_model as big_model
  monkeypatch.setattr(big_model, "_download_model", fake_download)
  m = manager()
  path = m.download(model, 1)
  assert seen[0].sha256 == model.patch.part_sha256 and seen[0].size == model.patch.part_size and seen[0].url == model.url
  assert path == im.onnx_path(model) and path.read_bytes() == expected
  assert not (im.model_dir(model) / seen[0].cache_filename).exists()   # the part is not kept
  m.download(model, 1)   # the kept ONNX still has the pinned hash: no second download
  assert len(seen) == 1


def test_template_mismatch_is_not_retried_until_selected_again(monkeypatch, tmp_path):
  model, _ = _patch_model(tmp_path, b"T" * 64, b"0123456789", [(4, 0, 3)])
  monkeypatch.setattr(im, "CATALOG", (*[m for m in im.CATALOG if m.id != model.id], model))
  im.write_request(model, now=1)
  m = manager()
  calls = []
  def download(model, token):
    calls.append(1)
    raise imm.StepError("template", "the stock model differs")
  monkeypatch.setattr(m, "download", download)
  m.step()
  m.step()
  status = im.read_json(im.status_path())
  assert status["phase"] == "error" and status["error_code"] == "template" and calls == [1]


def test_wmiv11_patch_of_the_real_stock_model_gives_the_pinned_onnx_when_available(tmp_path):
  stock = Path(os.getenv("CARROT_TEST_STOCK_ONNX", str(Path(im.__file__).parent / "models" / im.ONNX_NAME)))
  part = Path(os.getenv("CARROT_TEST_WMIV9_POLICY", "/data/tmp/model-sel/wmiv9_policy.onnx"))
  if not stock.is_file() or stock.stat().st_size != im.STOCK_SIZE or not part.is_file():
    pytest.skip("stock ONNX or WMI V9 policy not here")
  (tmp_path / "models" / im.ONNX_NAME).write_bytes(stock.read_bytes())
  target = tmp_path / "wmiv11.onnx"
  imm.build_patched(WMIV11, part, target)
  from openpilot.selfdrive.modeld.get_model_metadata import make_metadata_dict
  meta = make_metadata_dict(str(target))
  assert im.contract_errors(meta) == [] and meta["model_checkpoint"] == WMIV11.checkpoint


def test_a_cached_onnx_with_the_right_size_but_wrong_hash_is_rebuilt_not_compiled(monkeypatch, tmp_path):
  model, expected = _patch_model(tmp_path, b"T" * 64, b"0123456789", [(4, 0, 3)])
  monkeypatch.setattr(im, "CATALOG", (*[m for m in im.CATALOG if m.id != model.id], model))
  downloads = []

  def fake_download(manifest, cache_dir, progress_callback=None, phase_callback=None):
    downloads.append(manifest)
    cache_dir.mkdir(parents=True, exist_ok=True)
    path = cache_dir / manifest.cache_filename
    path.write_bytes(b"0123456789")
    return path

  import openpilot.selfdrive.modeld.big_model as big_model
  monkeypatch.setattr(big_model, "_download_model", fake_download)
  m = manager()
  target = m.download(model, 1)
  data = bytearray(target.read_bytes())
  data[5] ^= 1   # same size, one weight byte changed
  target.write_bytes(bytes(data))
  assert m.download(model, 1).read_bytes() == expected and len(downloads) == 2


# --- metadata without tinygrad -------------------------------------------------------------------------------------
def _vint(v: int) -> bytes:
  out = bytearray()
  while True:
    out.append((v & 0x7f) | (0x80 if v > 0x7f else 0))
    v >>= 7
    if not v:
      return bytes(out)


def _ld(fid: int, payload: bytes) -> bytes:
  return _vint(fid << 3 | 2) + _vint(len(payload)) + payload


def _vi(fid: int, value: int) -> bytes:
  return _vint(fid << 3) + _vint(value)


def tiny_onnx(path, inputs, outputs, slices, checkpoint="ck/1"):
  import codecs
  import pickle

  def value_info(name, shape):
    dims = b"".join(_ld(1, _vi(1, d) if isinstance(d, int) else _ld(2, d.encode())) for d in shape)
    return _ld(1, name.encode()) + _ld(2, _ld(1, _vi(1, 10) + _ld(2, dims)))

  graph = _ld(1, _ld(4, b"Relu")) + _ld(5, _ld(8, b"w") + _ld(9, b"\x00" * 8))   # a node and an initializer to skip
  graph += b"".join(_ld(11, value_info(n, s)) for n, s in inputs.items())
  graph += b"".join(_ld(12, value_info(n, s)) for n, s in outputs.items())
  meta = lambda k, v: _ld(14, _ld(1, k.encode()) + _ld(2, v.encode()))
  path.write_bytes(_vi(1, 8) + _ld(7, graph) + meta("model_checkpoint", checkpoint)
                   + meta("output_slices", codecs.encode(pickle.dumps(slices), "base64").decode()))


def test_read_metadata_reads_inputs_outputs_and_metadata_without_initializers(tmp_path):
  from openpilot.selfdrive.modeld.internal_model_onnx import read_metadata
  meta = stock_metadata()
  path = tmp_path / "m.onnx"
  tiny_onnx(path, {**meta["input_shapes"], "dyn": ("batch", 3)}, meta["output_shapes"], meta["output_slices"])
  got = read_metadata(path)
  assert got["input_shapes"] == {**meta["input_shapes"], "dyn": (0, 3)} and got["output_shapes"] == meta["output_shapes"]
  assert got["output_slices"] == meta["output_slices"] and got["model_checkpoint"] == "ck/1"


def test_validate_never_uses_the_tinygrad_metadata_parser(monkeypatch, tmp_path):
  import openpilot.selfdrive.modeld.get_model_metadata as gmm
  monkeypatch.setattr(gmm, "make_metadata_dict", lambda *a: pytest.fail("tinygrad parser touches the default device"))
  meta = stock_metadata()
  path = tmp_path / "m.onnx"
  tiny_onnx(path, meta["input_shapes"], meta["output_shapes"], meta["output_slices"])
  manager().validate(RDF, 1, path)
  tiny_onnx(path, {**meta["input_shapes"], "features_buffer": (1, 32, 512)}, meta["output_shapes"], meta["output_slices"])
  with pytest.raises(imm.StepError) as e:
    manager().validate(RDF, 1, path)
  assert e.value.code == "contract"


@pytest.mark.parametrize("env", ["CARROT_TEST_STOCK_ONNX", "CARROT_TEST_RDF_ONNX"])
def test_read_metadata_matches_get_model_metadata_on_real_models_when_available(env):
  path = Path(os.getenv(env, "/nonexistent"))
  if not path.is_file():
    pytest.skip(f"{env} not set")
  from openpilot.selfdrive.modeld.get_model_metadata import make_metadata_dict
  from openpilot.selfdrive.modeld.internal_model_onnx import read_metadata
  assert read_metadata(path) == make_metadata_dict(str(path))


@pytest.mark.parametrize("shape,axis,n_idx", [((1, 33, 8), 1, 300), ((33, 8), 0, 225), ((2, 5, 40), -1, 64), ((3, 50), 1, 10)])
def test_large_constant_gathers_become_a_matmul_with_the_same_values(monkeypatch, shape, axis, n_idx):
  import numpy as np
  import tinygrad.nn.onnx as onnx
  from tinygrad.tensor import Tensor
  from openpilot.selfdrive.modeld import compile_internal as ci
  monkeypatch.setitem(onnx.onnx_ops, "Gather", onnx.onnx_ops["Gather"])   # restored after the test
  orig = onnx.onnx_ops["Gather"]
  rng = np.random.default_rng(1)
  x = rng.standard_normal(shape).astype(np.float16)
  n = shape[axis]
  idx = [int(i) for i in rng.integers(-n, n, n_idx)]
  want = orig(Tensor(x), idx, axis).numpy()
  ci.gather_large_constant_indices_by_matmul()
  got = onnx.onnx_ops["Gather"](Tensor(x), idx, axis).numpy()
  assert got.shape == want.shape and got.dtype == want.dtype and np.array_equal(got, want)
  with pytest.raises(Exception):
    onnx.onnx_ops["Gather"](Tensor(x), [-2 * n] * 40, axis).numpy()   # out of range: rejected, as before
  ints, int_idx = Tensor(np.arange(12, dtype=np.int32)), list(range(-5, 7)) * 4   # integer data: tinygrad's own gather
  assert np.array_equal(onnx.onnx_ops["Gather"](ints, int_idx, 0).numpy(), orig(ints, int_idx, 0).numpy())


def live_switch_class(create, warm, records, monkeypatch):
  """modeld.LiveSwitch with fakes for what modeld.py imports natively (VisionIPC, tinygrad, cereal)."""
  import ast
  import sys
  import time as time_module
  from types import SimpleNamespace as NS
  tree = ast.parse((Path(im.__file__).parent / "modeld.py").read_text())
  nodes = [n for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in ("LiveSwitch", "install_clean_stop_handler")]
  monkeypatch.setitem(sys.modules, "openpilot.selfdrive.modeld.internal_model_warmup", NS(warm_internal_model=warm))
  internal = NS(**{k: getattr(im, k) for k in ("request_token", "live_switch_ready", "requested_model", "stock_model",
                                                "read_json", "request_path", "find")})
  internal.STOCK_ID = im.STOCK_ID
  internal.record_runtime_failure = lambda selected: records.append(("runtime_failed", selected.model.id))
  internal.mark_loading = lambda selected: records.append(("loading", selected.model.id))
  internal.mark_loaded = lambda selected: records.append(("loaded", selected.model.id))
  internal.mark_clean_stop = lambda: None
  stock_state = getattr(create, "stock_state", None)
  scope = {"internal_model": internal, "create_internal_model": create, "time": time_module,
           "ModelState": lambda *a, **k: stock_state or FakeState("explicit-stock"),
           "log": NS(OnroadEvent=NS(EventName=NS(internalModelSwitching="internalModelSwitching"))),
           "cloudlog": NS(warning=lambda *a: None, exception=lambda *a: None),
           "signal": NS(SIGINT=2, signal=lambda *a: records.append("sigint"), default_int_handler=None)}
  exec(compile(ast.Module(body=nodes, type_ignores=[]), "<live_switch>", "exec"), scope)
  return scope["LiveSwitch"]


class FakeSwitchParams:
  def __init__(self, **values):
    self.values, self.writes = {"InternalModelLiveSwitch": True, **values}, []
  def get_bool(self, key):
    return bool(self.values.get(key, False))
  def put_bool(self, key, value):
    self.values[key] = value
    self.writes.append(value)
  def put_bool_nonblocking(self, key, value):
    raise AssertionError("LiveSwitch must order its flag writes (blocking puts only)")


class FakeState:
  def __init__(self, name, steps=96):
    self.name, self.history_steps, self.vision_input_names = name, steps, ["img", "big_img"]


def fake_sm(t_ns, event=True, enabled=False, lat=False, long=False, events_ns=None, state_ns=None, control_ns=None,
            valid=True, alive=True):
  from types import SimpleNamespace as NS
  return {
    "logMonoTime": {"onroadEvents": events_ns or t_ns, "selfdriveState": state_ns or t_ns + 1, "carControl": control_ns or t_ns + 2},
    "onroadEvents": [NS(name="internalModelSwitching")] if event else [NS(name="other")],
    "selfdriveState": NS(enabled=enabled, active=enabled), "carControl": NS(latActive=lat, longActive=long, enabled=enabled),
    "valid": {"selfdriveState": valid, "carControl": valid}, "alive": {"selfdriveState": alive, "carControl": alive},
  }


class SM(dict):
  @property
  def logMonoTime(self):
    return self["logMonoTime"]

  @property
  def valid(self):
    return self["valid"]

  @property
  def alive(self):
    return self["alive"]


def requested_switch(monkeypatch, create=None, warm=None, token_model=RDF):
  records, params = [], FakeSwitchParams()
  LiveSwitch = live_switch_class(create or (lambda *a, **k: (FakeState("x"), None)), warm or (lambda m, b: None), records, monkeypatch)
  compile_ok(RDF)
  sw = LiveSwitch(params, None, im.request_token())
  im.write_request(token_model, now=7)
  assert sw.wanted(20, False, *CAM)
  sw.request()
  return sw, params, records, LiveSwitch


def test_live_switch_requests_only_a_new_ready_selection_while_nothing_is_engaged(monkeypatch):
  records, params = [], FakeSwitchParams()
  LiveSwitch = live_switch_class(lambda *a, **k: (FakeState("x"), None), lambda m, b: None, records, monkeypatch)
  sw = LiveSwitch(params, None, im.request_token())
  assert params.writes == [False]
  assert not sw.wanted(20, False, *CAM)                 # nothing selected since modeld started
  im.write_request(RDF, now=1)
  assert not sw.wanted(20, False, *CAM)                 # RDF is not compiled: wait for the parked manager
  compile_ok(RDF)
  assert not sw.wanted(21, False, *CAM)                 # checked once a second
  assert not sw.wanted(40, True, *CAM)                  # never while engaged or lateral/longitudinal is active
  assert sw.wanted(40, False, *CAM) and sw.phase == LiveSwitch.IDLE
  sw.request()
  assert sw.phase == LiveSwitch.REQUESTED and params.values["InternalModelSwitching"] is True
  assert not sw.wanted(60, False, *CAM)                 # one request at a time


def test_a_selection_made_while_modeld_loads_is_still_switched_to(monkeypatch):
  records, params = [], FakeSwitchParams()
  LiveSwitch = live_switch_class(lambda *a, **k: (FakeState("x"), None), lambda m, b: None, records, monkeypatch)
  compile_ok(RDF)
  im.write_request(RDF, now=1)
  start_token = im.request_token()                       # modeld reads it, then loads RDF...
  im.write_request(im.stock_model(), now=2)              # ...while the user picks stock
  sw = LiveSwitch(params, im.Selected(RDF, im.pkl_path(RDF)), start_token)
  assert sw.wanted(20, False, *CAM)


def test_live_switch_ignores_the_running_model_selected_again(monkeypatch):
  records, params = [], FakeSwitchParams()
  LiveSwitch = live_switch_class(lambda *a, **k: (FakeState("x"), None), lambda m, b: None, records, monkeypatch)
  compile_ok(RDF)
  sw = LiveSwitch(params, im.Selected(RDF, im.pkl_path(RDF)), im.request_token())
  im.write_request(RDF, now=5)
  assert not sw.wanted(20, False, *CAM)
  im.write_request(im.stock_model(), now=6)
  assert sw.wanted(20, False, *CAM)                     # back to stock: always ready


def test_the_load_waits_for_the_block_to_be_confirmed_after_the_request(monkeypatch):
  sw, params, _, LiveSwitch = requested_switch(monkeypatch)
  t = sw.requested_at_ns
  later = t + int(0.3e9)
  acknowledged = sw.acknowledged
  sw.acknowledged = lambda *a: (setattr(sw, "idle_at", None), acknowledged(*a))[1]   # each of these on its own
  assert sw.acknowledged(SM(fake_sm(t - 10)), False) == "wait"                       # messages from before the request
  assert sw.acknowledged(SM(fake_sm(later, event=False)), False) == "wait"           # selfdrived has not raised it yet
  assert sw.acknowledged(SM(fake_sm(later, enabled=True)), False) == "wait"          # state still engaged
  assert sw.acknowledged(SM(fake_sm(later, lat=True)), False) == "wait"              # AlwaysLateral still steering
  assert sw.acknowledged(SM(fake_sm(t + 10, control_ns=t + int(0.1e9))), False) == "wait"  # controlsd may not have re-read
  assert sw.acknowledged(SM(fake_sm(later, state_ns=later - 5)), False) == "wait"    # state older than the event
  assert sw.acknowledged(SM(fake_sm(later, control_ns=later)), False) == "wait"      # control not after the idle state
  assert sw.acknowledged(SM(fake_sm(later, valid=False)), False) == "wait"           # invalid confirmation
  assert sw.acknowledged(SM(fake_sm(later, alive=False)), False) == "wait"           # stale confirmation
  assert sw.acknowledged(SM(fake_sm(later)), False) == "go"
  assert sw.acknowledged(SM(fake_sm(later)), True) == "engaged"
  import time as _t
  old = _t.monotonic_ns() - int(1e9)
  sw.requested_at_ns = old - int(1e9)
  assert sw.acknowledged(SM(fake_sm(old, control_ns=old + int(0.3e9))), False) == "wait"  # older than 0.3 s now


def test_a_selection_changed_while_waiting_withdraws_the_request(monkeypatch):
  sw, params, _, LiveSwitch = requested_switch(monkeypatch)
  wmi = im.find("WMIV11")
  im.write_request(wmi, now=8)                          # not compiled
  assert sw.acknowledged(SM(fake_sm(sw.requested_at_ns + int(0.3e9))), False) == "changed"
  sw.withdraw()
  assert params.values["InternalModelSwitching"] is False
  assert not sw.wanted(40, False, *CAM)                 # checked from the start: not ready, so no request
  compile_ok(wmi)
  assert sw.wanted(60, False, *CAM)


def test_no_live_switch_while_an_external_model_drives_and_jetlink_is_held_meanwhile(monkeypatch):
  records, params = [], FakeSwitchParams()
  LiveSwitch = live_switch_class(lambda *a, **k: (FakeState("x"), None), lambda m, b: None, records, monkeypatch)
  compile_ok(RDF)
  sw = LiveSwitch(params, None, im.request_token())
  im.write_request(RDF, now=3)
  assert not sw.wanted(20, False, *CAM, internal_only=False)
  joining = type("J", (), {"join_allowed": True})()
  sw.hold_jetlink(joining)
  assert joining.join_allowed is True                   # idle: Jetlink decides as before
  assert sw.wanted(20, False, *CAM, internal_only=True)
  sw.request()
  sw.hold_jetlink(joining)
  assert joining.join_allowed is False


class FakeJetson:
  """The Jetlink wrapper while another model is chosen for the Jetson"""
  def __init__(self):
    self.request, self.left, self.join_allowed = "a", 0, True
  def chosen(self):
    return self.request
  def leave(self):
    self.left += 1


def test_the_jetsons_model_changes_behind_the_same_block(monkeypatch):
  records, params = [], FakeSwitchParams(InternalModelLiveSwitch=False)   # that setting is for the internal model
  LiveSwitch = live_switch_class(lambda *a, **k: (FakeState("x"), None), lambda m, b: None, records, monkeypatch)
  sw, jetson = LiveSwitch(params, None, im.request_token()), FakeJetson()
  assert not sw.wanted_on_jetson(20, True, jetson) and not sw.wanted_on_jetson(21, False, jetson)
  assert not sw.wanted_on_jetson(20, False, FakeState("internal model alone"))
  assert sw.wanted_on_jetson(20, False, jetson)
  sw.request()
  later = sw.requested_at_ns + int(0.3e9)
  for early in (fake_sm(later, event=False), fake_sm(later, lat=True), fake_sm(later, enabled=True), fake_sm(later, valid=False)):
    assert sw.acknowledged(SM(early), False) == "wait" and not jetson.left
  assert sw.acknowledged(SM(fake_sm(later)), False) == "go"
  sw.leave_jetson(96)
  assert jetson.left == 1 and params.values["InternalModelSwitching"] is True
  for _ in range(96 + LiveSwitch.EXTRA_STEPS):
    assert params.values["InternalModelSwitching"] is True
    sw.hold_jetlink(jetson)
    assert jetson.join_allowed is True                  # the chosen one, which fills its own history first
    sw.produced(True, True)
  assert params.values["InternalModelSwitching"] is False and sw.phase == LiveSwitch.IDLE and sw.jetson is None


def test_how_long_the_block_lasts_when_the_chosen_model_joins(monkeypatch):
  """And nothing of one switch counts for the next (Codex 2026-12-31)."""
  sw, params, _, LiveSwitch = requested_switch(monkeypatch)
  sw.withdraw()
  jetson, whole, joined = FakeJetson(), 96 + LiveSwitch.EXTRA_STEPS, LiveSwitch.JOINED_STEPS
  # outputs of the internal model, of the chosen one, and so on (it was lost), and how many of the last ones it takes
  for turns, last in (((), whole), ((30,), whole - 30), ((whole - 10,), joined), ((30, 20), whole), ((whole - 10, joined - 1), whole),
                      ((30, 20, 50), whole - 50)):
    assert sw.wanted_on_jetson(20, False, jetson)
    sw.request()
    sw.leave_jetson(96)
    internal = True
    for count in (*turns, last):
      for _ in range(count):
        assert params.values["InternalModelSwitching"] is True and sw.phase == LiveSwitch.WARMING
        sw.produced(not internal, False)                # a frame without an output
        sw.produced(internal, True)
      internal = not internal
    assert params.values["InternalModelSwitching"] is False and sw.phase == LiveSwitch.IDLE and sw.jetson is None, turns
  sw._block(True)
  sw.phase, sw.steps, sw.steps_needed = LiveSwitch.WARMING, 0, 116   # now the internal model changes
  sw.produced(False, True)
  sw.hold_jetlink(jetson)
  assert params.values["InternalModelSwitching"] is True and sw.steps == 0 and jetson.join_allowed is False


def test_cameras_that_always_see_a_newer_state_than_the_control_that_answers_it(monkeypatch):
  """Codex 2026-12-31: with the state 4 ms and the control 9 ms before every picture nothing was ever confirmed."""
  sw, params, _, LiveSwitch = requested_switch(monkeypatch)
  sw.requested_at_ns -= int(1e9)
  t = sw.requested_at_ns
  at = lambda ms, **k: SM(fake_sm(0, events_ns=t + int(.1e9), state_ns=t + int((ms - 4) * 1e6), control_ns=t + int((ms - 9) * 1e6), **k))
  assert sw.acknowledged(at(900), False) == "wait"
  assert sw.acknowledged(at(950, lat=True), False) == "wait" and sw.acknowledged(at(950, enabled=True), False) == "wait"
  assert sw.acknowledged(at(950), False) == "go"
  sw.withdraw()
  sw.request()
  assert sw.idle_at is None                             # another request, another confirmation


@pytest.mark.parametrize("now", ["b", None])
def test_another_choice_for_the_jetson_or_none_withdraws_the_request(monkeypatch, now):
  records, params = [], FakeSwitchParams()
  LiveSwitch = live_switch_class(lambda *a, **k: (FakeState("x"), None), lambda m, b: None, records, monkeypatch)
  compile_ok(RDF)
  sw, jetson = LiveSwitch(params, None, im.request_token()), FakeJetson()
  assert sw.wanted_on_jetson(20, False, jetson)
  sw.request()
  confirmed = SM(fake_sm(sw.requested_at_ns + int(0.3e9)))
  assert sw.acknowledged(confirmed, True) == "engaged"
  jetson.request = now
  assert sw.acknowledged(confirmed, False) == "changed"
  sw.withdraw()
  assert params.values["InternalModelSwitching"] is False and not jetson.left and sw.jetson is None
  assert sw.wanted_on_jetson(40, False, jetson) is (now is not None)
  im.write_request(RDF, now=9)
  sw.jetson = None
  assert sw.wanted(40, False, *CAM)                     # and the internal model changes as before
  sw.request()
  assert sw.acknowledged(SM(fake_sm(sw.requested_at_ns + int(0.3e9))), False) == "go"


def test_an_unconfirmed_or_interrupted_request_is_withdrawn_and_retried(monkeypatch):
  sw, params, _, LiveSwitch = requested_switch(monkeypatch)
  assert sw.acknowledged(SM(fake_sm(sw.requested_at_ns)), True) == "engaged"
  sw.withdraw()
  assert params.values["InternalModelSwitching"] is False and sw.phase == LiveSwitch.IDLE
  assert sw.wanted(40, False, *CAM)                     # still pending: requested again once disengaged
  sw.request()
  sw.requested_at_ns -= int(4e9)
  assert sw.acknowledged(SM(fake_sm(sw.requested_at_ns)), False) == "timeout"
  sw.withdraw(timed_out=True)
  assert not sw.wanted(60, False, *CAM)                 # paused after an unconfirmed block
  sw.retry_at_ns = 0
  assert sw.wanted(60, False, *CAM)


def test_the_block_lasts_until_the_new_model_itself_produced_a_full_history(monkeypatch):
  selected = im.Selected(RDF, im.pkl_path(RDF))
  new = FakeState("new", steps=128)
  sw, params, records, LiveSwitch = requested_switch(monkeypatch, create=lambda *a, **k: (new, selected))
  old = FakeState("old")
  model, small, sel = sw.switch(old, old, *CAM, False, {"img": 1, "big_img": 2})
  assert (model, small, sel) == (new, new, selected)
  assert records[-2:] == [("loading", "RDF"), ("loaded", "RDF")] and "sigint" in records
  assert sw.phase == LiveSwitch.WARMING and sw.steps_needed == 128 + LiveSwitch.EXTRA_STEPS
  for _ in range(sw.steps_needed - 1):
    sw.produced(True, True)
  sw.produced(True, False)                              # prepare_only: no output, no history step counted
  assert params.values["InternalModelSwitching"] is True
  sw.produced(True, True)
  assert params.values["InternalModelSwitching"] is False and sw.phase == LiveSwitch.IDLE
  assert params.writes == [False, True, False]
  assert not sw.wanted(80, False, *CAM)                 # the switched-to selection is consumed


def test_outputs_the_new_model_did_not_produce_never_end_the_block(monkeypatch):
  sw, params, _, LiveSwitch = requested_switch(monkeypatch)
  wrapper, old = type("J", (), {})(), FakeState("old")
  wrapper.small = old
  model, small, _ = sw.switch(wrapper, old, *CAM, False, {"img": 1, "big_img": 2})
  assert model is wrapper and wrapper.small is small    # the Jetlink wrapper runs it
  for _ in range(1000):
    sw.produced(False, True)                            # an external result, e.g. a Jetlink fallback frame
    sw.produced(True, False)                            # prepare_only: nothing published
  assert params.values["InternalModelSwitching"] is True and sw.phase == LiveSwitch.WARMING and sw.steps == 0


def test_live_switch_falls_back_to_stock_when_the_new_model_fails_its_warmup(monkeypatch):
  import gc
  import weakref
  selected = im.Selected(RDF, im.pkl_path(RDF))
  failed = FakeState("rdf")
  ref = weakref.ref(failed)
  alive_at_fallback = []
  stock = FakeState("stock")
  def create(*a, **k):
    return failed_holder.pop(), selected
  failed_holder = [failed]
  del failed
  def warm(model, bufs):
    if model.name == "rdf":
      im.write_request(im.find("WMIV11"), now=9)        # changed while warming: the fallback is still the stock model
      raise RuntimeError("NaN")
    gc.collect()
    alive_at_fallback.append(ref() is not None)
  create.stock_state = stock
  sw, params, records, LiveSwitch = requested_switch(monkeypatch, create=create, warm=warm)
  old = FakeState("old")
  model, small, sel = sw.switch(old, old, *CAM, False, {"img": 1, "big_img": 2})
  assert model is stock and sel is None and ("runtime_failed", "RDF") in records
  assert alive_at_fallback == [False]                   # the failed model was released before the fallback loaded
  assert sw.running_sha == im.stock_model().sha256 and sw.phase == LiveSwitch.WARMING



def test_a_modeld_restart_during_a_switch_keeps_the_block_until_the_new_history_is_full(monkeypatch):
  records = []
  LiveSwitch = live_switch_class(lambda *a, **k: (FakeState("x"), None), lambda m, b: None, records, monkeypatch)
  params = FakeSwitchParams(InternalModelSwitching=True)      # left set by the modeld that stopped mid-switch
  sw = LiveSwitch(params, None, im.request_token(), history_steps=128)
  assert params.writes == [] and sw.phase == LiveSwitch.WARMING and sw.steps_needed == 128 + LiveSwitch.EXTRA_STEPS
  joining = type("J", (), {"join_allowed": True})()
  sw.hold_jetlink(joining)
  assert joining.join_allowed is False
  for _ in range(sw.steps_needed - 1):
    sw.produced(True, True)
  assert params.values["InternalModelSwitching"] is True
  sw.produced(True, True)
  assert params.values["InternalModelSwitching"] is False and sw.phase == LiveSwitch.IDLE
  normal = FakeSwitchParams()                                  # a normal start: cleared, idle
  assert LiveSwitch(normal, None, im.request_token(), history_steps=96).phase == LiveSwitch.IDLE and normal.writes == [False]
  stuck = FakeSwitchParams(InternalModelSwitching=True)        # no internal model to fill a history: cleared as before
  assert LiveSwitch(stuck, None, im.request_token(), history_steps=0).phase == LiveSwitch.IDLE and stuck.writes == [False]


def test_a_selection_changed_after_the_confirmation_loads_nothing(monkeypatch):
  made = []
  sw, params, _, LiveSwitch = requested_switch(monkeypatch, create=lambda *a, **k: made.append(1) or (FakeState("x"), None))
  im.write_request(im.find("WMIV11"), now=11)
  old = FakeState("old")
  assert sw.switch(old, old, *CAM, False, {"img": 1, "big_img": 2}) is None and made == []
  sw.withdraw()
  assert params.values["InternalModelSwitching"] is False


def test_live_switch_is_off_unless_the_carrot_web_setting_is_on(monkeypatch):
  records, params = [], FakeSwitchParams(InternalModelLiveSwitch=False)
  LiveSwitch = live_switch_class(lambda *a, **k: (FakeState("x"), None), lambda m, b: None, records, monkeypatch)
  compile_ok(RDF)
  sw = LiveSwitch(params, None, im.request_token())
  im.write_request(RDF, now=12)
  assert not sw.wanted(20, False, *CAM) and sw.phase == LiveSwitch.IDLE and params.writes == [False]
  params.values["InternalModelLiveSwitch"] = True        # turned on later: the pending selection is switched to
  assert sw.wanted(40, False, *CAM)


def test_the_switch_loads_the_model_of_the_confirmed_request(monkeypatch):
  seen = []
  selected = im.Selected(RDF, im.pkl_path(RDF))
  def create(cam_w, cam_h, usbgpu, requested=None):
    seen.append(requested)
    im.write_request(im.stock_model(), now=13)            # a later selection never replaces the confirmed one
    return FakeState("new"), selected
  sw, params, _, LiveSwitch = requested_switch(monkeypatch, create=create)
  old = FakeState("old")
  model, small, sel = sw.switch(old, old, *CAM, False, {"img": 1, "big_img": 2})
  assert seen == [RDF] and sel is selected
  assert sw.wanted(80, False, *CAM) is False              # still warming
  assert sw.token != im.request_token()                   # the stock selection made meanwhile stays pending


def test_a_request_is_withdrawn_even_while_camera_frames_are_missing():
  import ast
  src = (Path(im.__file__).parent / "modeld.py").read_text()
  fn = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == "main")
  branch = next(n for n in ast.walk(fn) if isinstance(n, ast.If) and ast.unparse(n.test) == "frames is None")
  body = ast.unparse(branch)
  assert "live_switch.phase == LiveSwitch.REQUESTED" in body and "sm.update(0)" in body
  assert "live_switch.acknowledged(sm" in body and "live_switch.withdraw(timed_out=ack == 'timeout')" in body
  assert body.index("live_switch.withdraw") < body.index("continue")


def test_select_for_modeld_uses_a_request_already_read():
  compile_ok(RDF)
  im.write_request(im.stock_model(), now=14)
  selected = im.select_for_modeld(*CAM, requested=RDF)
  assert selected is not None and selected.model is RDF
  assert im.select_for_modeld(*CAM) is None                # without it: request.json (stock)


def test_turning_the_setting_off_before_the_load_withdraws_the_request(monkeypatch):
  made = []
  sw, params, _, LiveSwitch = requested_switch(monkeypatch, create=lambda *a, **k: made.append(1) or (FakeState("x"), None))
  params.values["InternalModelLiveSwitch"] = False
  assert sw.acknowledged(SM(fake_sm(sw.requested_at_ns + int(0.3e9))), False) == "off"
  old = FakeState("old")
  assert sw.switch(old, old, *CAM, False, {"img": 1, "big_img": 2}) is None and made == []   # also right before loading
  sw.withdraw()
  assert params.values["InternalModelSwitching"] is False and sw.phase == LiveSwitch.IDLE
  assert not sw.wanted(40, False, *CAM)                                 # stays pending for the next start


def test_turning_the_setting_off_while_warming_keeps_the_block(monkeypatch):
  sw, params, _, LiveSwitch = requested_switch(monkeypatch)
  old = FakeState("old")
  sw.switch(old, old, *CAM, False, {"img": 1, "big_img": 2})
  params.values["InternalModelLiveSwitch"] = False
  for _ in range(sw.steps_needed - 1):
    sw.produced(True, True)
  assert params.values["InternalModelSwitching"] is True and sw.phase == LiveSwitch.WARMING
  sw.produced(True, True)
  assert params.values["InternalModelSwitching"] is False


def test_main_loop_withdraws_on_off_and_keeps_a_calibration_received_without_frames():
  import ast
  src = (Path(im.__file__).parent / "modeld.py").read_text()
  fn = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == "main")
  body = ast.unparse(fn)
  assert body.count("if ack in ('engaged', 'changed', 'off', 'timeout'):") == 2
  branch = ast.unparse(next(n for n in ast.walk(fn) if isinstance(n, ast.If) and ast.unparse(n.test) == "frames is None"))
  assert "calib_pending = calib_pending or sm.updated['liveCalibration']" in branch
  assert branch.index("sm.update(0)") < branch.index("calib_pending = calib_pending")
  assert "calib_updated, calib_pending = (sm.updated['liveCalibration'] or calib_pending, False)" in body
  assert "if calib_updated and sm.seen['roadCameraState'] and sm.seen['deviceState']:" in body




def _modeld_functions(*names):
  """Top-level functions of modeld.py run without its native imports (Plan is the real one)."""
  import ast
  import numpy as np
  from openpilot.selfdrive.modeld.constants import Plan
  tree = ast.parse((Path(im.__file__).parent / "modeld.py").read_text())
  nodes = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
  scope = {"np": np, "Plan": Plan, "dict": dict}
  exec(compile(ast.Module(body=nodes, type_ignores=[]), "<modeld>", "exec"), scope)
  return scope


def test_an_internal_action_model_gets_no_lateral_smoothing():
  import numpy as np
  from openpilot.selfdrive.modeld.constants import ModelConstants
  f = _modeld_functions("get_lat_smooth_seconds_dynamic", "lat_smoothing_for_output")["lat_smoothing_for_output"]
  # plan_stds as the Parser gives it: (1, IDX_N, PLAN_WIDTH)
  plan_stds = np.full((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH), 0.3, dtype=np.float32)
  action_model = {"action": np.zeros((1, 4)), "plan_stds": plan_stds}
  plan_model = {"plan_stds": plan_stds}
  assert f(action_model, 0.14, True) == (0.0, 0.0, 0.0)           # RDF / CH / Polaris on the comma GPU: as upstream
  assert f(plan_model, 0.14, True)[0] == pytest.approx(0.14)       # CD210 / WMI V11: LatSmoothSec, as before
  assert f(action_model, 0.14, False)[0] == pytest.approx(0.14)    # a Jetson/eGPU output keeps the current handling
  assert f(action_model, 0.0, False) == (0.0, 0.0, 0.0)


def test_every_backend_but_an_internal_action_head_keeps_the_previous_action_t():
  import ast
  src = (Path(im.__file__).parent / "modeld.py").read_text()
  tree = ast.parse(src)
  fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "main")
  body = ast.unparse(fn)
  # the shared input keeps LatSmoothSec whatever produced the last output, so a Jetson/eGPU join or a switch to a
  # plan-only model never starts from the shorter delay
  assert "'action_t': np.array([lat_action_t, long_action_t], dtype=np.float32)" in body
  assert "lat_action_t = lat_delay_dynamic + frame_delay + action_delay" in body
  assert "lat_smooth_input, y_std_1s, lat_smooth_extra = get_lat_smooth_seconds_dynamic(model_output, lat_smooth_seconds)" in body
  assert "lat_delay_dynamic = lat_delay_base + lat_smooth_input" in body
  assert "'internal_action_t': np.array([lat_delay_base + frame_delay + action_delay, long_action_t], dtype=np.float32)" in body
  # the action's own smoothing: decided after the run for the output that was produced
  decided = "internal_output = model is small_model or (getattr(model, 'small', None) is small_model and (not getattr(model, 'active', False)))"
  smooth = "lat_smooth_seconds_dynamic = lat_smoothing_for_output(model_output, lat_smooth_seconds, internal_output)[0]"
  assert decided in body and smooth in body and body.index(decided) < body.index(smooth)
  assert "get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego, lat_smooth_seconds_dynamic, vEgoStopping, " + \
         "ACTION_MIN_SPEED if noo is None else noo.MIN_SPEED)" in body
  # only an internal ModelState with an action head reads internal_action_t
  ms = ast.unparse(next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "ModelState"))
  assert "self.bare_action_t = not usbgpu and 'action' in self.output_slices" in ms
  assert "self.npy['action_t'][:] = inputs['internal_action_t'] if self.bare_action_t and 'internal_action_t' in inputs else inputs['action_t']" in ms
  assert ms.count("self.npy['action_t'][:]") == 1


def test_low_speed_action_curvature_blends_with_plan_and_keeps_high_speed_exact():
  import ast
  import numpy as np
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, get_curvature_from_plan, smooth_value
  from openpilot.selfdrive.modeld.constants import ModelConstants, Plan

  tree = ast.parse((Path(im.__file__).parent / "modeld.py").read_text())
  fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "get_action_from_model")
  scope = {
    "np": np, "Plan": Plan, "ModelConstants": ModelConstants, "dict": dict,
    "get_accel_from_plan": get_accel_from_plan, "get_curvature_from_plan": get_curvature_from_plan,
    "smooth_value": smooth_value, "LONG_SMOOTH_SECONDS": 0.3, "MIN_LAT_CONTROL_SPEED": 0.3,
    "ACTION_MIN_SPEED": 2.5, "ACTION_PLAN_BLEND_START_SPEED": 1.0,
    "log": NS(ModelDataV2=NS(Action=lambda **kw: NS(**kw))),
  }
  exec(compile(ast.Module(body=[fn], type_ignores=[]), "<modeld>", "exec"), scope)
  get_action = scope["get_action_from_model"]

  plan = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH), dtype=np.float32)
  # 직진 출발(plan=0) 중 action[0,0] = -0.020 m/s^2 영점 편차가 있어도 0.5~1.0 m/s에서는 곡률 0을 유지해야 한다.
  out_biased = {"plan": plan, "action": np.array([[-0.020, 0.5, 0.0, 0.0]], dtype=np.float32)}
  prev = NS(desiredCurvature=0.0, desiredAcceleration=0.0, desiredVelocity=0.0)
  for v in (0.5, 1.0):
    act = get_action(out_biased, prev, 0.34, 0.40, v, 0.0, 0.05)
    assert act.desiredCurvature == pytest.approx(0.0, abs=1e-7)
  # 1.75 m/s (블렌딩 50%): 0.5 * (-0.020 / 2.5^2) = -0.0016 (구형 -0.020 대비 12.5배 억제)
  mid = get_action(out_biased, prev, 0.34, 0.40, 1.75, 0.0, 0.05)
  assert mid.desiredCurvature == pytest.approx(0.5 * (-0.020 / 2.5 ** 2), abs=1e-7)
  # 2.5 m/s 이상 주행 속도에서는 action 헤드 원문 수식(action / v^2)과 100% 일치해야 한다.
  for v in (2.5, 10.0):
    hi = get_action(out_biased, prev, 0.34, 0.40, v, 0.0, 0.05)
    assert hi.desiredCurvature == pytest.approx(-0.020 / (v ** 2), abs=1e-7)
  # 교차로/주차장 회전 출발 시에는 극저속에서도 plan 회전 곡률을 그대로 보존해야 한다.
  turn_plan = plan.copy()
  turn_plan[0, :, 11] = -0.012 * 1.0 * np.asarray(ModelConstants.T_IDXS, dtype=np.float32)
  turn_plan[0, :, 14] = -0.012 * 1.0
  turn_act = get_action({"plan": turn_plan, "action": np.array([[-0.020, 0.5, 0.0, 0.0]], dtype=np.float32)}, prev, 0.34, 0.40, 0.8, 0.0, 0.05)
  assert turn_act.desiredCurvature == pytest.approx(-0.012, rel=1e-2)



# --- in P with the ignition on (system/manager/parked.py) ------------------------------------------------------------
class ParkedCar:
  """The manager's parked state as the job reads it; None when it went stale."""
  def __init__(self, onroad=True, parked=True, drive=1.0, compile_now=False):
    self.onroad, self.parked, self.drive, self.stale, self.now = onroad, parked, drive, False, compile_now

  def __call__(self):
    if self.stale:
      return None
    return {"allowed": self.parked or not self.onroad, "started": self.onroad, "ignition": self.onroad,
            "parked": self.parked, "drive": self.drive if self.onroad else None,
            "compile_now": self.now and self.parked and self.onroad}


def fake_pipeline(monkeypatch, m, calls):
  monkeypatch.setattr(m, "download", lambda model, token: calls.append("download") or im.onnx_path(model))
  monkeypatch.setattr(m, "validate", lambda model, token, path: calls.append("validate"))
  monkeypatch.setattr(m, "compile", lambda model, token, path, stamp: (calls.append("compile"), compile_ok(model)))


def test_manager_works_in_p_with_the_ignition_on(monkeypatch):
  im.write_request(RDF)
  calls = []
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  fake_pipeline(monkeypatch, m, calls)
  m.step()
  assert calls == ["download", "validate", "compile"] and im.read_json(im.status_path())["phase"] == "ready"


def test_a_stale_manager_state_allows_nothing(monkeypatch):
  im.write_request(RDF)
  calls = []
  car = ParkedCar()
  car.stale = True   # the manager stopped rewriting its state (stalled, or its write failed)
  m = imm.Manager(car, cameras=[CAM])
  fake_pipeline(monkeypatch, m, calls)
  m.step()
  status = im.read_json(im.status_path())
  assert calls == [] and status["error_code"] == "waiting_offroad"
  assert m.onroad()   # unknown counts as the ignition on


def test_leaving_p_stops_the_compiler_and_keeps_nothing(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: 0.0)
  im.write_request(RDF)
  car = ParkedCar()
  m = imm.Manager(car, cameras=[CAM])
  out = im.pkl_path(RDF).with_name(im.PKL_NAME + ".tmp")
  unchunked = Path(f"{im.onnx_path(RDF)}.unchunked")
  def shifts_out_of_p(child):
    if child.polls == 998:
      out.write_bytes(b"half")
      unchunked.write_bytes(b"onnx copy")
      car.parked = False
  child = FakeChild(on_poll=shifts_out_of_p)
  with pytest.raises(imm.StepError) as e:
    run_compile(monkeypatch, m, child)
  assert e.value.code == "waiting_offroad" and child.killed and m.child is None
  assert not out.exists() and not unchunked.exists()
  assert not im.pkl_path(RDF).exists() and not im.compiled_path(RDF).exists()


def test_leaving_p_just_before_the_compiler_starts_does_not_start_it(monkeypatch):
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  car = ParkedCar()
  def metadata(path):
    car.parked = False   # shifted while the metadata was read again
    return stock_metadata()
  monkeypatch.setattr(imm, "read_metadata", metadata)
  started = []
  monkeypatch.setattr(imm.subprocess, "Popen", lambda *a, **k: started.append(1))
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  with pytest.raises(imm.StepError) as e:
    imm.Manager(car, cameras=[CAM]).compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert e.value.code == "waiting_offroad" and started == []


def test_compiler_in_p_stays_off_the_model_core_and_yields(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: 0.0)
  monkeypatch.setattr(imm, "compile_core_available", lambda: True)   # ignition on: core 7 is online, modeld is on it
  seen = {}
  class FakeProc(FakeChild):
    def __init__(self, cmd, **kw):
      super().__init__(polls_before_exit=0)
      seen.update(cmd=cmd, preexec=kw["preexec_fn"], env=kw["env"])
      Path(cmd[cmd.index("--output") + 1]).write_bytes(b"compiled-pkl")
  monkeypatch.setattr(imm.subprocess, "Popen", FakeProc)
  monkeypatch.setattr(imm.time, "sleep", lambda s: None)
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  imm.Manager(ParkedCar(), cameras=[CAM]).compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert seen["cmd"][0] != "taskset" and seen["preexec"] is imm._parked_child_setup
  assert seen["env"]["QCOM_PRIORITY"] == imm.PARKED_QCOM_PRIORITY
  assert im.compiled_path(RDF).exists()
  # with the car off the isolated core is used as before, at the normal GPU priority
  imm.Manager(ParkedCar(onroad=False, parked=False), cameras=[CAM]).compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert seen["cmd"][:3] == ["taskset", "-c", "7"] and seen["preexec"] is imm._set_parent_death_signal
  assert seen["env"].get("QCOM_PRIORITY") != imm.PARKED_QCOM_PRIORITY


def test_limits_not_applied_in_p_defer_the_compile(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: 0.0)
  def refuses(*a, **k):
    raise imm.subprocess.SubprocessError("Exception occurred in preexec_fn.")
  monkeypatch.setattr(imm.subprocess, "Popen", refuses)
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  with pytest.raises(imm.StepError) as e:
    m.compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert e.value.code == "deferred" and m.deferred()


def test_parked_child_setup_raises_when_a_limit_fails(monkeypatch):
  monkeypatch.setattr(imm, "_set_parent_death_signal", lambda required=False: None)
  monkeypatch.setattr(imm.os, "sched_setaffinity", lambda pid, cores: None, raising=False)
  monkeypatch.setattr(imm.os, "nice", lambda inc: (_ for _ in ()).throw(PermissionError("nice")))
  with pytest.raises(OSError):
    imm._parked_child_setup()


def test_low_memory_in_p_downloads_but_leaves_the_compile_for_the_next_drive(monkeypatch):
  im.write_request(RDF)
  car = ParkedCar()
  m = imm.Manager(car, cameras=[CAM])
  mem = {"mb": imm.PARKED_COMPILE_START_MB - 1.0}
  calls = []
  monkeypatch.setattr(imm, "available_mb", lambda: mem["mb"])
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: 0.0)
  monkeypatch.setattr(m, "download", lambda model, token: calls.append("download") or im.onnx_path(model))
  monkeypatch.setattr(m, "validate", lambda model, token, path: calls.append("validate"))
  started = []
  monkeypatch.setattr(imm.subprocess, "Popen", lambda *a, **k: started.append(1))
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  m.step()
  status = im.read_json(im.status_path())
  assert status["phase"] == "error" and status["error_code"] == "deferred" and started == []
  assert calls == ["download", "validate"]
  # out of P and back in, memory recovered, a fresh worker (the manager restarts it): still this drive, still waits
  mem["mb"] = 3000.0
  m = imm.Manager(car, cameras=[CAM])
  fake_pipeline(monkeypatch, m, calls)
  m.step()
  assert "compile" not in calls and im.read_json(im.status_path())["error_code"] == "deferred"
  # the next drive tries again in P
  car.drive = 2.0
  m.retry_at.clear()
  m.step()
  assert calls[-1] == "compile" and im.read_json(im.status_path())["phase"] == "ready"


def test_low_memory_in_p_waits_for_the_ignition_off_on_an_always_on_comma(monkeypatch):
  im.write_request(RDF)
  car = ParkedCar()
  m = imm.Manager(car, cameras=[CAM])
  imm.block_path().parent.mkdir(parents=True, exist_ok=True)
  m.defer("short")
  calls = []
  fake_pipeline(monkeypatch, m, calls)
  monkeypatch.setattr(imm, "available_mb", lambda: 3000.0)
  m.step()
  assert "compile" not in calls
  car.onroad, car.parked = False, False
  m.step()
  assert calls[-1] == "compile" and not imm.block_path().exists()


def test_enough_memory_in_p_compiles(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: float(imm.PARKED_COMPILE_START_MB))
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: 0.0)
  child = FakeChild(polls_before_exit=0)
  def writes_output(*a, **k):
    cmd = a[0]
    Path(cmd[cmd.index("--output") + 1]).write_bytes(b"compiled-pkl")
    return child
  monkeypatch.setattr(imm.subprocess, "Popen", writes_output)
  monkeypatch.setattr(imm.time, "sleep", lambda s: None)
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  imm.Manager(ParkedCar(), cameras=[CAM]).compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert im.compiled_path(RDF).exists()


def test_memory_running_short_mid_compile_in_p_stops_it(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: 0.0)
  im.write_request(RDF)
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  mem = {"mb": 1500.0}
  monkeypatch.setattr(imm, "available_mb", lambda: mem["mb"])
  def squeeze(child):
    if child.polls == 998:
      mem["mb"] = imm.PARKED_MIN_AVAILABLE_MB - 1.0
  child = FakeChild(on_poll=squeeze)
  with pytest.raises(imm.StepError) as e:
    run_compile(monkeypatch, m, child)
  assert e.value.code == "deferred" and child.killed and m.deferred()
  assert not im.compiled_path(RDF).exists()


def test_modeld_dropping_frames_mid_compile_in_p_stops_it(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  drop = {"perc": 1.0}   # what it was when the compile started
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: drop["perc"])
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  def lags(child):
    if child.polls == 995:
      drop["perc"] = 1.0 + imm.PARKED_MAX_FRAME_DROP_RISE + 0.5
  child = FakeChild(on_poll=lags)
  with pytest.raises(imm.StepError) as e:
    run_compile(monkeypatch, m, child)
  assert e.value.code == "deferred" and child.killed and m.deferred()


def test_compiler_killed_by_the_system_is_retried(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: 0.0)
  # with the car off: retried a couple of times, then a plain compile failure
  m = imm.Manager(ParkedCar(onroad=False, parked=False), cameras=[CAM])
  codes = []
  for _ in range(imm.MAX_KILLED_RETRIES + 1):
    with pytest.raises(imm.StepError) as e:
      run_compile(monkeypatch, m, FakeChild(polls_before_exit=0, returncode=-9))
    codes.append(e.value.code)
  assert codes == ["killed"] * imm.MAX_KILLED_RETRIES + ["compile"] and "killed" in imm.RETRYABLE
  # in P with the ignition on: waits for the next drive or the ignition off
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  with pytest.raises(imm.StepError) as e:
    run_compile(monkeypatch, m, FakeChild(polls_before_exit=0, returncode=-9))
  assert e.value.code == "deferred" and m.deferred()


def test_offroad_ignores_the_memory_floor(monkeypatch):
  im.write_request(RDF)
  m = imm.Manager(ParkedCar(onroad=False, parked=False), cameras=[CAM])
  monkeypatch.setattr(imm, "available_mb", lambda: 100.0)
  monkeypatch.setattr(m, "download", lambda model, token: im.onnx_path(model))
  monkeypatch.setattr(m, "validate", lambda model, token, path: None)
  monkeypatch.setattr(m, "compile", lambda model, token, path, stamp: compile_ok(model))
  m.step()
  assert im.read_json(im.status_path())["phase"] == "ready"


def test_a_stop_signal_leaves_at_once_from_a_sleep(monkeypatch):
  """The manager sends SIGINT once and does not wait: the job must not linger in its 2 s sleep or a stalled read."""
  im.write_request(RDF)
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  monkeypatch.setattr(imm, "Manager", lambda car: m)
  handlers = {}
  monkeypatch.setattr(imm.signal, "signal", lambda sig, fn: handlers.__setitem__(sig, fn))
  def stalled_download(model, token):
    handlers[imm.signal.SIGINT](imm.signal.SIGINT, None)   # the manager's SIGINT lands mid-read
    raise AssertionError("not reached")
  monkeypatch.setattr(m, "download", stalled_download)
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  imm.main()
  assert m.stopping


def test_modeld_going_quiet_mid_compile_in_p_stops_it(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  drop = {"perc": 0.0}
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: drop["perc"])
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  def quiet(child):
    if child.polls == 995:
      drop["perc"] = None   # modelV2 stopped arriving
  child = FakeChild(on_poll=quiet)
  with pytest.raises(imm.StepError) as e:
    run_compile(monkeypatch, m, child)
  assert e.value.code == "deferred" and child.killed and m.deferred()


def test_no_modeld_baseline_in_p_does_not_start_the_compiler(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  waits = []
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: waits.append(wait_s))   # None: nothing heard
  started = []
  monkeypatch.setattr(imm.subprocess, "Popen", lambda *a, **k: started.append(1))
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  with pytest.raises(imm.StepError) as e:
    m.compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert e.value.code == "deferred" and started == [] and waits and waits[0] > 0


def test_stop_is_not_swallowed_by_a_broad_except(monkeypatch):
  assert not issubclass(imm.Stop, Exception)
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  def metadata(path):
    raise imm.Stop()   # the SIGINT handler raising inside `except Exception` code
  monkeypatch.setattr(imm, "read_metadata", metadata)
  started = []
  monkeypatch.setattr(imm.subprocess, "Popen", lambda *a, **k: started.append(1))
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  with pytest.raises(imm.Stop):
    m.compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert started == [] and im.read_json(im.status_path()).get("error_code") != "contract"


def test_compiler_killed_as_the_car_leaves_p_still_blocks_this_drive(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: 0.0)
  car = ParkedCar()
  m = imm.Manager(car, cameras=[CAM])
  unchunked = Path(f"{im.onnx_path(RDF)}.unchunked")
  def oom_then_shift(child):
    if child.polls == 0:
      unchunked.write_bytes(b"onnx copy")
      car.parked = False
  with pytest.raises(imm.StepError) as e:
    run_compile(monkeypatch, m, FakeChild(polls_before_exit=0, returncode=-9, on_poll=oom_then_shift))
  assert e.value.code == "waiting_offroad" and not unchunked.exists()
  car.parked = True
  assert imm.Manager(car, cameras=[CAM]).deferred()   # a fresh worker back in P: still this drive, still waits


def test_compile_now_stops_waiting_and_clears_the_request_when_done(monkeypatch, tmp_path):
  im.write_request(RDF)
  car = ParkedCar()
  m = imm.Manager(car, cameras=[CAM])
  imm.block_path().parent.mkdir(parents=True, exist_ok=True)
  im.write_json(im.status_path(), {"model_id": RDF.id, "sha256": RDF.sha256, "token": im.read_json(im.request_path())["token"],
                                   "phase": "error", "error_code": "deferred", "detail": "short"})
  m.defer("short")
  m.retry_at[im.read_json(im.request_path())["token"]] = 1e18   # the 30 s retry wait does not hold compile now back
  cleared = []
  monkeypatch.setattr(imm, "end_request", lambda job: cleared.append(1))
  calls = []
  fake_pipeline(monkeypatch, m, calls)
  m.step()
  assert calls == []          # waiting for the next drive
  car.now = True              # Carrot Web asked, the manager stopped the driving models
  m.step()
  assert calls == ["download", "validate", "compile"] and cleared == [1]
  assert im.read_json(im.status_path())["phase"] == "ready"


def test_the_room_of_a_jetson_ssd_is_not_a_compile_now(monkeypatch):
  cleared = []
  monkeypatch.setattr(imm, "end_request", lambda job: cleared.append(1))
  im.write_request(RDF)
  state = {**ParkedCar(compile_now=True)(), "job": "jetson-disk"}
  m, calls = imm.Manager(lambda: state, cameras=[CAM]), []
  fake_pipeline(monkeypatch, m, calls)
  assert not m.compile_now() and not m.allowed()
  m.step()
  assert "compile" not in calls and not cleared   # it neither compiles in there nor ends it
  state["job"] = "compile"
  assert m.compile_now() and m.allowed()


def test_compile_now_waits_for_the_stopped_models_memory_then_compiles(monkeypatch):
  monkeypatch.setattr(imm, "wait_modeld_stopped", lambda deadline, check, quiet_s=1.0: True)   # the manager stopped modeld
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  frees = iter([900.0, 1000.0, 1600.0, 1600.0, 1600.0, 1600.0])
  monkeypatch.setattr(imm, "available_mb", lambda: next(frees, 1600.0))
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: None)   # modeld is stopped on purpose
  child = FakeChild(polls_before_exit=2)
  seen = {}
  def writes_output(*a, **k):
    cmd = a[0]
    seen["env"] = k["env"]
    Path(cmd[cmd.index("--output") + 1]).write_bytes(b"compiled-pkl")
    return child
  monkeypatch.setattr(imm.subprocess, "Popen", writes_output)
  monkeypatch.setattr(imm.time, "sleep", lambda s: None)
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  imm.Manager(ParkedCar(compile_now=True), cameras=[CAM]).compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert im.compiled_path(RDF).exists() and seen["env"]["QCOM_PRIORITY"] == imm.PARKED_QCOM_PRIORITY


def test_compile_now_without_enough_memory_says_so(monkeypatch):
  monkeypatch.setattr(imm, "wait_modeld_stopped", lambda deadline, check, quiet_s=1.0: True)   # the manager stopped modeld
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1000.0)
  clock = {"t": 0.0}
  monkeypatch.setattr(imm.time, "monotonic", lambda: clock["t"])
  monkeypatch.setattr(imm.time, "sleep", lambda s: clock.__setitem__("t", clock["t"] + s))
  started = []
  monkeypatch.setattr(imm.subprocess, "Popen", lambda *a, **k: started.append(1))
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  m = imm.Manager(ParkedCar(compile_now=True), cameras=[CAM])
  with pytest.raises(imm.StepError) as e:
    m.compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert e.value.code == "deferred_now" and started == [] and clock["t"] >= imm.COMPILE_NOW_MEMORY_WAIT_S


def test_compile_now_ending_mid_compile_stops_the_compiler(monkeypatch):
  monkeypatch.setattr(imm, "wait_modeld_stopped", lambda deadline, check, quiet_s=1.0: True)   # the manager stopped modeld
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1600.0)
  car = ParkedCar(compile_now=True)
  m = imm.Manager(car, cameras=[CAM])
  def ends(child):
    if child.polls == 995:
      car.now = False   # the request went away (Carrot Web, a new drive): the driving models come back
  child = FakeChild(on_poll=ends)
  with pytest.raises(imm.StepError) as e:
    run_compile(monkeypatch, m, child)
  assert e.value.code == "waiting_offroad" and child.killed


def test_compile_now_waits_until_modeld_really_stopped(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  monkeypatch.setattr(imm, "available_mb", lambda: 1600.0)
  monkeypatch.setattr(imm, "wait_modeld_stopped", lambda deadline, check, quiet_s=1.0: False)   # still publishing
  started = []
  monkeypatch.setattr(imm.subprocess, "Popen", lambda *a, **k: started.append(1))
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  with pytest.raises(imm.StepError) as e:
    imm.Manager(ParkedCar(compile_now=True), cameras=[CAM]).compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert e.value.code == "deferred" and started == []


def test_wait_modeld_stopped_needs_a_quiet_second(monkeypatch):
  import sys
  import types
  clock = {"t": 0.0}
  monkeypatch.setattr(imm.time, "monotonic", lambda: clock["t"])
  arrivals = {0.0, 0.1, 0.2, 0.3}   # modeld still published for a moment after the stop

  class FakeSM:
    def __init__(self, services):
      self.updated = {"modelV2": False}

    def update(self, timeout):
      clock["t"] = round(clock["t"] + timeout / 1000, 3)
      self.updated["modelV2"] = clock["t"] in arrivals
  fake = types.SimpleNamespace(SubMaster=FakeSM)
  monkeypatch.setitem(sys.modules, "openpilot.cereal.messaging", fake)
  import openpilot.cereal as cereal_pkg
  monkeypatch.setattr(cereal_pkg, "messaging", fake, raising=False)
  checks = []
  assert imm.wait_modeld_stopped(20.0, lambda: checks.append(1)) is True
  assert 1.29 <= clock["t"] <= 1.41 and checks
  arrivals.update(round(i / 10, 1) for i in range(400))   # never stops publishing
  clock["t"] = 0.0
  assert imm.wait_modeld_stopped(5.0, lambda: None) is False and clock["t"] >= 5.0


def test_parked_compile_measures_memory_again_after_the_baseline_wait(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  frees = iter([1500.0, 1500.0, 760.0])   # memory fell while waiting for modeld's first frame-drop sample
  monkeypatch.setattr(imm, "available_mb", lambda: next(frees, 760.0))
  monkeypatch.setattr(imm, "model_frame_drop_perc", lambda wait_s=0.0: 0.0)
  started = []
  monkeypatch.setattr(imm.subprocess, "Popen", lambda *a, **k: started.append(1))
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  with pytest.raises(imm.StepError) as e:
    imm.Manager(ParkedCar(), cameras=[CAM]).compile(RDF, 1, im.onnx_path(RDF), "stamp-1")
  assert e.value.code == "deferred" and started == []


def test_stopping_waits_for_the_compiler_once_in_all(monkeypatch):
  class Stubborn:
    def __init__(self):
      self.waits = []

    def poll(self):
      return None

    def kill(self):
      pass

    def wait(self, timeout=None):
      self.waits.append(timeout)
      raise imm.subprocess.TimeoutExpired("compile", timeout)
  m = imm.Manager(ParkedCar(), cameras=[CAM])
  m.child = child = Stubborn()
  m.stopping = True
  for _ in range(3):   # signal handler, cleanup, finally
    m.kill_child()
  assert child.waits == [0.5, 0.0, 0.0]


def test_the_default_rollout_selects_scarab_once_and_keeps_a_later_pick():
  scarab = im.find(im.DEFAULT_ID)
  assert scarab is not None and not scarab.stock and scarab.recommended
  assert [m.id for m in im.CATALOG if m.recommended] == [im.DEFAULT_ID]
  im.write_request(im.stock_model(), now=1.0)   # picked the stock model before this version
  assert im.apply_default_once(now=2.0) is True
  assert im.requested_model() is scarab and im.request_token() == 2000
  assert im.apply_default_once(now=3.0) is False
  im.write_request(RDF, now=4.0)                # a pick after the rollout stays
  assert im.apply_default_once(now=5.0) is False
  assert im.requested_model() is RDF and im.request_token() == 4000


def test_the_default_rollout_on_a_new_device_and_on_one_already_on_scarab():
  assert im.apply_default_once(now=1.0) is True  # no selection yet
  assert im.requested_model().id == im.DEFAULT_ID
  im.rollout_path().unlink()
  token = im.request_token()
  assert im.apply_default_once(now=2.0) is False  # already selected: the same request, no new token
  assert im.request_token() == token
  assert im.read_json(im.rollout_path())["rollout"] == im.DEFAULT_ROLLOUT


def test_the_default_rollout_retries_a_model_blocked_under_an_earlier_selection():
  scarab = im.find(im.DEFAULT_ID)
  im.write_json(im.runtime_path(), {"sha256": scarab.sha256, "pending": True, "unhealthy_starts": 2})
  im.write_request(RDF, now=1.0)
  assert im.apply_default_once(now=2.0) is True
  runtime = im.read_json(im.runtime_path())
  assert runtime["pending"] is False and runtime["unhealthy_starts"] == 0


# --- models compiled before they are selected -------------------------------------------------------------------
SCARAB = im.find("SCARAB")


@pytest.fixture
def ahead(monkeypatch):
  """The stock model is selected; the pipeline is faked, and `during` can change something while it runs."""
  car = ParkedCar(onroad=False, parked=False)
  m = imm.Manager(car, cameras=[CAM])
  m.car, m.calls, m.during = car, [], lambda step: None

  def step(name, model, token):
    m.calls.append((name, model.id))
    m.during(name)
    m.check_continue()
    m.status(model, token, {"download": "downloading", "validate": "validating", "compile": "compiling"}[name])

  def download(model, token):
    step("download", model, token)
    im.model_dir(model).mkdir(parents=True, exist_ok=True)
    im.onnx_path(model).write_bytes(b"onnx")
    return im.onnx_path(model)
  monkeypatch.setattr(m, "download", download)
  monkeypatch.setattr(m, "validate", lambda model, token, path: step("validate", model, token))
  monkeypatch.setattr(m, "compile", lambda model, token, path, stamp: (step("compile", model, token), compile_ok(model)))
  monkeypatch.setattr(imm, "available_mb", lambda: 1500.0)
  return m


def test_a_model_is_compiled_before_it_is_selected(ahead):
  im.set_ahead(RDF)
  im.set_ahead(SCARAB)
  assert not im.prepared(RDF)
  for _ in range(4):
    ahead.step()
  assert sorted(ahead.calls) == sorted((step, model.id) for step in ("download", "validate", "compile") for model in (RDF, SCARAB))
  assert im.ahead() == {} and im.prepared(RDF) and im.prepared(SCARAB)
  assert im.read_json(im.status_path())["phase"] == "stock" and im.requested_model().stock
  im.write_request(RDF)
  calls = len(ahead.calls)
  ahead.step()
  assert im.read_json(im.status_path())["phase"] == "ready" and len(ahead.calls) == calls


def test_the_selected_model_comes_first(ahead):
  im.set_ahead(SCARAB)
  im.write_request(RDF)
  ahead.step()
  assert {model for _, model in ahead.calls} == {RDF.id}
  ahead.step()
  assert im.prepared(SCARAB) and im.ahead() == {}


@pytest.mark.parametrize("when", ["download", "validate", "compile"])
def test_another_selection_interrupts_it(ahead, when):
  im.set_ahead(RDF)
  ahead.during = lambda step: step == when and im.requested_model().stock and im.write_request(SCARAB)
  ahead.step()
  assert not im.prepared(RDF) and im.ahead() == {RDF.id: ""}
  assert "token" not in im.read_json(im.status_path()) or im.read_json(im.status_path())["model_id"] != RDF.id
  ahead.step()
  assert im.prepared(SCARAB) and im.read_json(im.status_path())["phase"] == "ready"
  ahead.step()
  assert im.prepared(RDF)


def test_selected_while_it_is_compiled_it_goes_on(ahead):
  im.set_ahead(RDF)
  seen = []

  def during(step):
    if step == "compile":
      im.write_request(RDF)
    elif step == "validate":
      seen.append(im.read_json(im.status_path()).get("phase"))
  ahead.during = during
  status = ahead.status
  ahead.status = lambda model, token, phase, **kw: (status(model, token, phase, **kw), seen.append((phase, im.read_json(im.status_path()).get("token"))))
  ahead.step()
  assert seen[-2:] == [("compiling", im.request_token()), ("ready", im.request_token())]   # the web page shows it as the work on the selection
  assert im.read_json(im.ahead_status_path()).get("phase") is None   # else the SSD tool would wait for it
  assert [step for step, _ in ahead.calls] == ["download", "validate", "compile"] and im.prepared(RDF) and im.ahead() == {}
  ahead.step()
  assert im.read_json(im.status_path())["phase"] == "ready" and len(ahead.calls) == 3


@pytest.mark.parametrize("code, tries", [("contract", 1), ("unavailable", 1), ("network", 2)])
def test_a_selected_model_of_the_list_fails_once(ahead, monkeypatch, code, tries):
  im.set_ahead(RDF)
  im.write_request(RDF)

  def fail(model, token):
    ahead.calls.append(("download", model.id))
    raise imm.StepError(code, "no")
  monkeypatch.setattr(ahead, "download", fail)
  for _ in range(4):
    ahead.step()
    if len(ahead.calls) == 1:
      ahead.retry_at.clear()
  assert len(ahead.calls) == tries and im.ahead() == {RDF.id: "" if code == "network" else code}
  assert im.read_json(im.status_path())["error_code"] == code


def test_a_model_that_is_ready_after_all_leaves_the_list(ahead):
  im.set_ahead(RDF, "contract")
  im.write_request(RDF)
  ahead.step()
  ahead.step()
  assert im.prepared(RDF) and im.ahead() == {}


def test_removed_from_the_list_it_stops(ahead):
  im.set_ahead(RDF)
  ahead.during = lambda step: step == "validate" and im.set_ahead(RDF, None)
  ahead.step()
  assert im.ahead() == {} and not im.prepared(RDF)
  ahead.step()
  assert len(ahead.calls) == 2


def test_leaving_p_keeps_it_on_the_list(ahead):
  im.set_ahead(RDF)
  ahead.car.onroad, ahead.car.parked = True, True
  ahead.during = lambda step: setattr(ahead.car, "parked", step != "compile")
  ahead.step()
  status = im.read_json(im.ahead_status_path())
  assert im.ahead() == {RDF.id: ""} and (status["phase"], status["error_code"]) == ("error", "waiting_offroad")
  ahead.car.parked, ahead.during = True, lambda step: None
  ahead.step()   # not at once
  assert len(ahead.calls) == 3
  ahead.retry_at.clear()
  ahead.step()
  assert im.prepared(RDF)


def test_a_broken_model_is_not_tried_again_and_does_not_hold_up_the_others(ahead, monkeypatch):
  im.set_ahead(RDF)
  im.set_ahead(SCARAB)
  validate = ahead.validate

  def bad(model, token, path):
    validate(model, token, path)
    if model is RDF:
      raise imm.StepError("contract", "missing head plan")
  monkeypatch.setattr(ahead, "validate", bad)
  for _ in range(4):
    ahead.step()
  assert im.ahead() == {RDF.id: "contract"} and im.prepared(SCARAB)
  assert ahead.calls.count(("validate", RDF.id)) == 1
  im.set_ahead(RDF)   # asked again
  ahead.step()
  assert ahead.calls.count(("validate", RDF.id)) == 2


@pytest.mark.parametrize("selected", [False, True])
@pytest.mark.parametrize("detail,again", [("HTTP Error 404: Not Found", False), ("HTTP Error 410: Gone", False), ("HTTP Error 403: Forbidden", False),
                                          ("HTTP Error 503: Service Unavailable", True), ("HTTP Error 429: Too Many Requests", True),
                                          ("HTTP Error 408: Request Timeout", True), ("timed out", True)])
def test_a_file_that_is_gone_is_not_asked_for_again(ahead, monkeypatch, detail, again, selected):
  from openpilot.selfdrive.modeld import big_model
  im.write_request(RDF) if selected else im.set_ahead(RDF)
  asked = []

  def download(manifest, *_, **__):
    asked.append(manifest.model_id)
    raise OSError(detail)
  monkeypatch.setattr(big_model, "_download_model", download)
  monkeypatch.setattr(ahead, "download", lambda model, token: imm.Manager.download(ahead, model, token))
  for _ in range(3):
    ahead.step()
    ahead.retry_at.clear()
  code = "network" if again else "unavailable"
  assert len(asked) == (3 if again else 1) and im.read_json(im.status_path() if selected else im.ahead_status_path())["error_code"] == code
  assert im.ahead() == ({} if selected else {RDF.id: "" if again else code})


def test_a_broken_selection_does_not_hold_up_the_list(ahead, monkeypatch):
  im.write_request(RDF)
  im.set_ahead(SCARAB)
  validate = ahead.validate

  def bad(model, token, path):
    validate(model, token, path)
    if model == RDF:
      raise imm.StepError("contract", "x")
  monkeypatch.setattr(ahead, "validate", bad)
  ahead.step()
  assert im.read_json(im.status_path())["error_code"] == "contract"
  ahead.step()
  assert im.prepared(SCARAB) and ahead.calls.count(("validate", RDF.id)) == 1


def test_a_finished_one_no_longer_counts_as_compiling(ahead):
  im.set_ahead(RDF)
  ahead.step()
  assert im.prepared(RDF) and im.read_json(im.ahead_status_path())["phase"] == "ready"


def test_without_room_in_p_only_the_download_is_done(ahead):
  im.set_ahead(RDF)
  ahead.car.onroad, ahead.car.parked = True, True
  ahead.defer("no memory")
  for _ in range(3):
    ahead.step()
    ahead.retry_at.clear()
  assert ahead.calls == [("download", RDF.id), ("validate", RDF.id)] and im.ahead() == {RDF.id: ""}
  assert im.read_json(im.ahead_status_path())["error_code"] == "deferred"
  ahead.car.onroad = False
  ahead.step()
  assert im.prepared(RDF)


def test_a_stop_during_the_work_ahead_leaves_a_resumable_status(ahead):
  im.set_ahead(RDF)

  def stop(step):
    if step == "compile":
      ahead.stopping = True
  ahead.during = stop
  with pytest.raises(imm.Stop):
    ahead._step(False)
  assert im.read_json(im.ahead_status_path())["phase"] == "validating" and ahead.ahead is None
  ahead.mark_paused()
  assert im.read_json(im.ahead_status_path())["error_code"] == "waiting_offroad"
  assert im.read_json(im.status_path())["phase"] == "stock" and im.ahead() == {RDF.id: ""}


# --- a compiled model outlives updates that do not touch the compiler --------------------------------------------
STAMP = "modeld-1:tinygrad:chunker:"


def compiled_with(model, **fields):
  compile_ok(model)
  im.write_json(im.compiled_path(model), {**im.read_json(im.compiled_path(model)), **fields})


def test_an_update_that_leaves_the_compiler_alone_keeps_the_model():
  (im.MODELS_DIR / ".build_stamp").write_text("modeld-2:tinygrad:chunker:")
  compiled_with(RDF, stamp=STAMP, inputs=im.compile_inputs(STAMP))
  assert im.artifact_problem(RDF, *CAM) is None and im.prepared(RDF)
  for changed in ("modeld-2:tinygrad-2:chunker:", "modeld-2:tinygrad:chunker-2:", "modeld-2", "", "commit"):
    (im.MODELS_DIR / ".build_stamp").write_text(changed)
    assert im.artifact_problem(RDF, *CAM) == "stale_build" and not im.prepared(RDF)


def test_a_changed_compiler_makes_it_stale(monkeypatch, tmp_path):
  import shutil
  for name in im.COMPILE_INPUTS:
    (tmp_path / "src" / name).parent.mkdir(parents=True, exist_ok=True)
    shutil.copy(im.SOURCES / name, tmp_path / "src" / name)
  monkeypatch.setattr(im, "SOURCES", tmp_path / "src")
  (im.MODELS_DIR / ".build_stamp").write_text("modeld-2:tinygrad:chunker:")
  compiled_with(RDF, stamp=STAMP, inputs=im.compile_inputs(STAMP))
  assert im.artifact_problem(RDF, *CAM) is None
  for name in im.COMPILE_INPUTS:
    before = (im.SOURCES / name).read_bytes()
    (im.SOURCES / name).write_bytes(before + b"#")
    assert im.artifact_problem(RDF, *CAM) == "stale_build", name
    assert im.artifact_problem(RDF, *CAM, STAMP) == "stale_build", name   # some of them are not in the stamp
    (im.SOURCES / name).write_bytes(before)
  monkeypatch.setattr(im, "COMPILE_FORMAT", im.COMPILE_FORMAT + 1)
  assert im.artifact_problem(RDF, *CAM) == "stale_build"
  monkeypatch.undo()


def test_unreadable_inputs_never_match(monkeypatch, tmp_path):
  (im.MODELS_DIR / ".build_stamp").write_text("modeld-2:tinygrad:chunker:")
  monkeypatch.setattr(im, "SOURCES", tmp_path)
  assert im.compile_inputs(STAMP) == ""
  for inputs in ("", None):
    compiled_with(RDF, stamp=STAMP, inputs=inputs)
    assert im.artifact_problem(RDF, *CAM) == "stale_build"
  compiled_with(RDF, stamp=STAMP)
  assert im.artifact_problem(RDF, *CAM) == "stale_build"


def test_the_compilers_inputs_are_complete():
  """Every file of openpilot that a compile runs, and the ones the stock model's rule names."""
  import ast
  root = im.SOURCES
  # What these decide is which ONNX is taken and how the result is stored, not what the compiler makes of it.
  elsewhere = {"common/file_chunker.py", "common/basedir.py", "system/hardware/hw.py", "selfdrive/modeld/big_model.py",
               "selfdrive/modeld/precompiled_model.py", "common/params.py",
               "common/swaglog.py", "selfdrive/modeld/internal_model.py"}
  known = {n for n in im.COMPILE_INPUTS if n.startswith(("selfdrive/modeld/", "system/"))}
  for name in sorted(known):
    for node in ast.walk(ast.parse((root / name).read_text())):
      if isinstance(node, ast.ImportFrom) and (node.module or "").startswith("openpilot."):
        base = node.module.removeprefix("openpilot.").replace(".", "/")
        found = [p for p in (f"{base}.py", *(f"{base}/{a.name}.py" for a in node.names)) if (root / p).is_file()]
        assert set(found) <= known | elsewhere, f"{name} uses {found}"
  rule = (root / "selfdrive/modeld/SConscript").read_text()
  block = rule[rule.index("compile_modeld_script = ["):]
  block = block[:block.index("\n]")]
  import re
  named = re.findall(r'File\((?:f"\{modeld_dir\}/|"#openpilot/)([^"]+)"\)', block)
  assert len(named) == block.count("File(") >= 5
  assert {n if "/" in n else f"selfdrive/modeld/{n}" for n in named} <= set(im.COMPILE_INPUTS)


@pytest.mark.parametrize("change", ["", "other file", "compiler", "tinygrad", "gone"])
def test_models_of_an_older_build_are_taken_over_when_the_compiler_is_the_same(monkeypatch, tmp_path, change):
  import subprocess
  repo = tmp_path / "repo"
  folder = repo / "openpilot/selfdrive/modeld"
  folder.mkdir(parents=True)
  for name in im.COMPILE_INPUTS:
    (repo / "openpilot" / name).parent.mkdir(parents=True, exist_ok=True)
    (repo / "openpilot" / name).write_text(name)
  (folder / "modeld.py").write_text("1")

  def commit():
    git = ["git", "-c", "user.name=t", "-c", "user.email=t@t", "-C", str(repo)]
    subprocess.run([*git, "add", "."], check=True)
    subprocess.run([*git, "commit", "-qm", "x"], check=True)
    return subprocess.run([*git, "rev-parse", "HEAD:openpilot/selfdrive/modeld"], check=True, capture_output=True, text=True).stdout.strip()
  subprocess.run(["git", "init", "-q", str(repo)], check=True)
  old = commit()
  if change == "compiler":
    (folder / "compile_modeld.py").write_text("changed")
  (folder / "modeld.py").write_text("2")
  new = commit()
  monkeypatch.setattr(im, "SOURCES", repo / "openpilot")
  (im.MODELS_DIR / ".build_stamp").write_text(f"{new}:tinygrad:chunker:")
  compiled_with(RDF, stamp=f"{'0' * 40 if change == 'gone' else old}:{'tinygrad-0' if change == 'tinygrad' else 'tinygrad'}:chunker:")
  compiled_with(SCARAB, stamp=f"{new}:tinygrad:chunker:")
  manager().adopt_compiled()
  assert (im.artifact_problem(RDF, *CAM) is None) == (change in ("", "other file"))
  assert im.artifact_problem(SCARAB, *CAM) is None and im.read_json(im.compiled_path(SCARAB))["inputs"]


def test_a_new_compile_names_its_inputs(monkeypatch):
  monkeypatch.setattr(imm, "read_metadata", lambda path: stock_metadata())
  im.write_request(RDF)
  m = manager()
  out = im.pkl_path(RDF).with_name(im.PKL_NAME + ".tmp")
  monkeypatch.setattr(imm.subprocess, "Popen", lambda *a, **k: FakeChild(polls_before_exit=0, on_poll=lambda child: out.write_bytes(b"compiled-pkl")))
  monkeypatch.setattr(imm.time, "sleep", lambda s: None)
  im.model_dir(RDF).mkdir(parents=True, exist_ok=True)
  m.compile(RDF, 1, im.onnx_path(RDF), STAMP)
  assert im.read_json(im.compiled_path(RDF))["inputs"] == im.compile_inputs(STAMP) != ""
