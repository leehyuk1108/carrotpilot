"""compileNowActive (user request 2026-12-17): while Carrot Web's Compile now has the driving models stopped for a
compile in P (system/manager/parked.py), the comma screen says so and engaging names the reason. Alert only."""
from pathlib import Path

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Events, Priority
from openpilot.system.manager import parked

EventName = log.OnroadEvent.EventName
AudibleAlert = car.CarControl.HUDControl.AudibleAlert


def shown(kind):
  return EVENTS[EventName.compileNowActive][kind](None, None, None, True, 0, None)


def test_it_names_the_job(tmp_path, monkeypatch):
  path = str(tmp_path / "parked.json")
  monkeypatch.setattr(parked, "state_path", lambda: path)
  parked.publish(True, True, True, path=path, compile_now=True, job=parked.JETSON_DISK)
  assert shown(ET.PERMANENT).alert_text_1 == "젯슨 SSD 만드는 중"
  assert shown(ET.NO_ENTRY).alert_text_2 == "젯슨 SSD 만드는 중"
  parked.publish(True, True, True, path=path, compile_now=True)
  assert shown(ET.PERMANENT).alert_text_1 == "주행 모델 컴파일 중" == shown(ET.NO_ENTRY).alert_text_2


def test_event_is_a_silent_notice_that_blocks_engaging():
  assert set(EVENTS[EventName.compileNowActive]) == {ET.PERMANENT, ET.NO_ENTRY}
  alert = shown(ET.PERMANENT)
  assert alert.audible_alert == AudibleAlert.none and alert.priority == Priority.LOW
  assert alert.alert_text_1 == "주행 모델 컴파일 중" and "못 켜요" in alert.alert_text_2
  restarting = EVENTS[EventName.compileNowRestarting]
  assert set(restarting) == {ET.PERMANENT} and restarting[ET.PERMANENT].audible_alert == AudibleAlert.none
  events = Events()
  events.add(EventName.compileNowActive)
  assert events.contains(ET.NO_ENTRY) and events.contains(ET.PERMANENT)


def test_selfdrived_raises_it_from_the_manager_state():
  src = (Path(__file__).parents[1] / "selfdrived.py").read_text()
  assert "from openpilot.system.manager.parked import read_state as read_parked_state" in src
  block = src[src.index("if self.sm.frame % int(0.2 / DT_CTRL) == 0:\n      state = read_parked_state()"):
              src.index("self.events.add(EventName.compileNowActive)")]
  assert 'self.compile_now = bool(state and state.get("compile_now"))' in block
  assert "self.compile_now = False" in src
  after = src[src.index("self.events.add(EventName.compileNowActive)"):src.index("self.events.add(EventName.compileNowRestarting)")]
  assert "elif self.after_compile_now and self.internal_model_switching:" in after


def test_cameras_stopped_for_the_compile_are_not_reported_as_broken():
  src = (Path(__file__).parents[1] / "selfdrived.py").read_text()
  block = src[src.index("cameras_stopped = "):src.index("self.events.add(EventName.cameraFrameRate)")]
  assert block.startswith("cameras_stopped = self.compile_now or (self.after_compile_now and self.internal_model_switching)\n")
  assert "if not SIMULATION and not self.rk.lagging and not cameras_stopped:" in block
  # the flag that ends it also blocks engaging: a camera that stays dead is reported before anything can engage
  assert set(EVENTS[EventName.internalModelSwitching]) >= {ET.NO_ENTRY}


def test_the_state_it_reads(tmp_path):
  path = str(tmp_path / "parked.json")
  parked.publish(True, True, True, path=path, compile_now=True)
  assert parked.read_state(path)["compile_now"]
  parked.publish(True, True, False, path=path, compile_now=True)   # left P: the notice goes
  assert not parked.read_state(path)["compile_now"]
