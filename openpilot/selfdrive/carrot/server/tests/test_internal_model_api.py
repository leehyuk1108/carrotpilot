import asyncio
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.modeld import internal_model as im


@pytest.fixture
def feature(monkeypatch, tmp_path):
  monkeypatch.setenv("CARROT_INTERNAL_MODEL_DIR", str(tmp_path / "internal"))
  spec = importlib.util.spec_from_file_location(
    "openpilot.selfdrive.carrot.server.features.internal_model_test",
    Path(__file__).parents[1] / "features/internal_model.py",
  )
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  module.state = {"onroad": False, "engaged": False, "live": False, "parked": False, "compile_now": False, "requests": 0,
                  "egpu": False}
  params = SimpleNamespace(get_bool=lambda key: {"IsOnroad": module.state["onroad"], "IsEngaged": module.state["engaged"],
                                                 "InternalModelLiveSwitch": module.state["live"],
                                                 "UsbGpuActive": module.state["egpu"]}.get(key, False))
  monkeypatch.setattr(module, "_params", lambda: params)
  # the manager's state file (system/manager/parked.py)
  monkeypatch.setattr(module, "_parked_fresh", lambda: module.state["parked"])
  monkeypatch.setattr(module, "_web_allowed", lambda offroad: offroad or module.state["parked"])
  monkeypatch.setattr(module, "_stopped_for", lambda: module.state["compile_now"] and (module.state.get("job") or "compile") or None)
  def request():
    module.state["requests"] += 1
    return module.state["parked"]
  monkeypatch.setattr(module, "_request_compile_now", request)
  return module


class Request:
  def __init__(self, body):
    self.body = body

  async def json(self):
    if isinstance(self.body, Exception):
      raise self.body
    return self.body


def call(handler, body=None):
  response = asyncio.run(handler(Request(body)))
  import json
  return response.status, json.loads(response.body)


def test_status_lists_the_catalog_and_defaults_to_stock(feature):
  status, payload = call(feature.api_status)
  assert status == 200 and payload["requested"] == im.STOCK_ID and payload["phase"] == "stock"
  assert [m["id"] for m in payload["models"]] == [m.id for m in im.CATALOG]
  assert payload["can_select"] is True and payload["active"] == im.STOCK_ID


def test_select_writes_the_request_offroad(feature):
  status, payload = call(feature.api_select, {"id": "RDF"})
  assert status == 200 and payload["requested"] == "RDF" and payload["phase"] == "waiting"
  assert im.requested_model().id == "RDF"


@pytest.mark.parametrize("key", ["onroad", "engaged"])
def test_select_is_accepted_while_driving_with_the_live_switch_on(feature, key):
  feature.state[key] = True
  feature.state["live"] = True
  status, payload = call(feature.api_select, {"id": "RDF"})
  assert status == 200 and payload["ok"] and payload["can_select"] is True and payload["live_switch"] is True
  assert im.requested_model().id == "RDF" and payload[key] is True


@pytest.mark.parametrize("key", ["onroad", "engaged"])
def test_select_is_refused_while_driving_with_the_live_switch_off(feature, key):
  feature.state[key] = True
  status, payload = call(feature.api_select, {"id": "RDF"})
  assert status == 409 and not payload["ok"] and im.requested_model().id == im.STOCK_ID
  _, payload = call(feature.api_status)
  assert payload["can_select"] is False and payload["live_switch"] is False


@pytest.mark.parametrize("body", [{"id": "NOPE"}, {}, ["RDF"], ValueError("bad json")])
def test_select_rejects_unknown_models_and_bad_bodies(feature, body):
  status, payload = call(feature.api_select, body)
  assert status == 400 and not payload["ok"]


def test_status_reports_progress_and_fallback_for_the_requested_model(feature):
  rdf = im.find("RDF")
  im.write_request(rdf)
  im.write_json(im.status_path(), {"sha256": rdf.sha256, "phase": "downloading", "downloaded_bytes": 50, "total_bytes": 200})
  im.write_json(im.runtime_path(), {"active_id": im.STOCK_ID, "sha256": rdf.sha256, "fallback_reason": "crashed"})
  _, payload = call(feature.api_status)
  assert payload["phase"] == "downloading" and payload["progress"] == 25.0
  assert payload["fallback_reason"] == "crashed" and payload["active"] == im.STOCK_ID


def test_status_of_an_earlier_selection_is_ignored(feature):
  im.write_request(im.find("RDF"))
  im.write_json(im.status_path(), {"sha256": "0" * 64, "phase": "error", "error_code": "compile"})
  _, payload = call(feature.api_status)
  assert payload["phase"] == "waiting" and payload["error_code"] is None


def test_selecting_again_clears_a_crash_block(feature):
  rdf = im.find("RDF")
  im.write_json(im.runtime_path(), {"active_id": im.STOCK_ID, "sha256": rdf.sha256, "pending": False, "unhealthy_starts": 2})
  call(feature.api_select, {"id": "RDF"})
  assert im.read_json(im.runtime_path())["unhealthy_starts"] == 0


def test_selected_model_is_in_use_only_after_it_produced_outputs(feature):
  rdf = im.find("RDF")
  im.write_request(rdf)
  im.write_json(im.status_path(), {"sha256": rdf.sha256, "phase": "ready"})
  im.write_json(im.runtime_path(), {"active_id": "RDF", "sha256": rdf.sha256, "used": False})
  assert call(feature.api_status)[1]["in_use"] is False   # loaded as the fallback behind an eGPU/Jetlink model
  im.write_json(im.runtime_path(), {"active_id": "RDF", "sha256": rdf.sha256, "used": True})
  assert call(feature.api_status)[1]["in_use"] is True


def test_select_is_accepted_in_p_with_the_ignition_on(feature):
  feature.state.update(onroad=True, parked=True)
  _, payload = call(feature.api_status)
  assert payload["can_select"] is True and payload["parked"] is True
  status, payload = call(feature.api_select, {"id": "RDF"})
  assert status == 200 and payload["ok"] and im.requested_model().id == "RDF"


def test_select_in_p_is_refused_while_engaged(feature):
  feature.state.update(onroad=True, parked=True, engaged=True)
  status, payload = call(feature.api_select, {"id": "RDF"})
  assert status == 409 and im.requested_model().id == im.STOCK_ID


def deferred_compile():
  im.write_request(im.find("RDF"))
  im.write_json(im.status_path(), {"model_id": "RDF", "sha256": im.find("RDF").sha256, "token": im.request_token(),
                                   "phase": "error", "error_code": "deferred", "detail": "short"})


def test_compile_now_is_offered_in_p_while_the_compile_waits_for_memory(feature):
  deferred_compile()
  feature.state.update(onroad=True, parked=True)
  assert feature.build_payload(feature._params())["can_compile_now"] is True
  status, payload = call(feature.api_compile_now)
  assert status == 200 and feature.state["requests"] == 1
  feature.state.update(compile_now=True)   # the manager stopped the driving models
  payload = feature.build_payload(feature._params())
  assert payload["compile_now"] is True and payload["can_compile_now"] is False


@pytest.mark.parametrize("state", [{"parked": False}, {"engaged": True}, {"onroad": False, "parked": False}, {"egpu": True}])
def test_compile_now_is_refused_out_of_p_or_engaged(feature, state):
  deferred_compile()
  feature.state.update(onroad=True, parked=True)
  feature.state.update(state)
  assert feature.build_payload(feature._params())["can_compile_now"] is False
  status, _ = call(feature.api_compile_now)
  assert status == 409 and feature.state["requests"] == 0


def test_compile_now_is_not_offered_for_a_deferral_of_an_earlier_selection(feature):
  deferred_compile()
  im.write_request(im.find("RDF"), now=im.request_token() / 1000 + 5)   # the same model picked again: a new token
  feature.state.update(onroad=True, parked=True)
  assert feature.build_payload(feature._params())["can_compile_now"] is False
  assert call(feature.api_compile_now)[0] == 409


def test_compile_now_is_not_offered_unless_the_compile_waits(feature):
  im.write_request(im.find("RDF"))
  feature.state.update(onroad=True, parked=True)
  assert feature.build_payload(feature._params())["can_compile_now"] is False
  assert call(feature.api_compile_now)[0] == 409


def test_a_model_is_asked_for_ahead_of_time(feature):
  rdf = im.find("RDF")
  feature.state.update(onroad=True, engaged=True)   # it changes nothing in how the comma drives
  status, payload = call(feature.api_ahead, {"id": "RDF", "wanted": True})
  assert status == 200 and payload["ahead"] == [{"id": "RDF", "failed": ""}] and payload["requested"] == im.STOCK_ID
  im.write_json(im.ahead_status_path(), {"model_id": "RDF", "phase": "downloading", "downloaded_bytes": 25, "total_bytes": 100, "started_at": 5})
  row = call(feature.api_status)[1]["ahead"][0]
  assert (row["phase"], row["fraction"], row["started_at"]) == ("downloading", .25, 5)
  im.write_json(im.ahead_status_path(), {"model_id": "RDF", "phase": "error", "error_code": "deferred"})
  row = call(feature.api_status)[1]["ahead"][0]
  assert (row["phase"], row["fraction"], row["error_code"]) == ("error", None, "deferred")
  im.set_ahead(rdf, "contract")
  assert call(feature.api_status)[1]["ahead"][0]["failed"] == "contract"
  assert call(feature.api_ahead, {"id": "RDF", "wanted": False})[1]["ahead"] == []


@pytest.mark.parametrize("body", [{"id": "nope", "wanted": True}, {"id": im.STOCK_ID, "wanted": True}, {"id": "RDF", "wanted": 1}, {"id": "RDF"}, [],
                                  ValueError("x")])
def test_a_wrong_wish_is_refused(feature, body):
  assert call(feature.api_ahead, body)[0] == 400 and im.ahead() == {}


def test_the_page_knows_which_models_are_ready(feature, monkeypatch, tmp_path):
  monkeypatch.setattr(im, "MODELS_DIR", tmp_path)
  (tmp_path / ".build_stamp").write_text("s")
  rdf = im.find("RDF")
  im.model_dir(rdf).mkdir(parents=True)
  im.pkl_path(rdf).write_bytes(b"x")
  im.write_json(im.compiled_path(rdf), {"sha256": rdf.sha256, "stamp": "s", "cameras": [[1344, 760]], "pkl_size": 1})
  ready = {m["id"] for m in call(feature.api_status)[1]["models"] if m["prepared"]}
  assert ready == {im.STOCK_ID, "RDF"}
