import ast
import datetime
import json
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from openpilot.cereal import log
from openpilot.common.logging_extra import SwagLogger
from openpilot.system.hardware import automatic_shutdown
from openpilot.system.hardware.automatic_shutdown import (LOW_VOLTAGE_KEY, LOW_VOLTAGE_MAX_MV, LOW_VOLTAGE_MIN_MV, LOW_VOLTAGE_MV, REQUEST_KEY,
                                                           automatic_shutdown_reason, jetson_busy, jetson_disk_running, jetson_working, low_voltage_mv,
                                                           try_automatic_shutdown)

PandaType = log.PandaState.PandaType
HarnessStatus = log.PandaState.HarnessStatus


class Messages:
  def __init__(self):
    self.data = {
      "deviceState": NS(started=False),
      "pandaStates": [NS(pandaType=PandaType.cuatro, ignitionLine=False, ignitionCan=False, harnessStatus=HarnessStatus.normal)],
      "peripheralState": NS(pandaType=PandaType.cuatro, voltage=10800),
    }
    self.seen = dict.fromkeys(self.data, True)
    self.valid = dict.fromkeys(self.data, True)
    self.alive = dict.fromkeys(self.data, True)
    self.recv_time = dict.fromkeys(self.data, 100.)
    self.logMonoTime = dict.fromkeys(self.data, 100_000_000_000)
    self.update = Mock()

  def __getitem__(self, key):
    return self.data[key]


def request(reason="low_voltage", timestamp=100.):
  return {"reason": reason, "monotonicTime": timestamp}


@pytest.mark.parametrize("reason", ["low_voltage", "offroad_timeout"])
def test_fresh_offroad_request_can_poweroff(reason):
  sm, params, shutdown = Messages(), Mock(), Mock()
  params.get.return_value = request(reason)
  assert try_automatic_shutdown(sm, params, shutdown, clock=lambda: 100.) == reason
  sm.update.assert_called_once_with(0)
  assert params.get.call_count == 2
  params.get.assert_called_with(REQUEST_KEY)
  shutdown.assert_called_once_with()
  params.put_bool.assert_not_called()


@pytest.mark.parametrize("value", [None, {}, [], "", {"reason": "manual"}, request(timestamp=None),
                                    request(timestamp=True), request(timestamp=float("nan")),
                                    request(timestamp=float("inf")), request(timestamp=98.499), request(timestamp=100.001)])
def test_bad_expired_and_future_requests_do_not_poweroff(value):
  sm, params, shutdown = Messages(), Mock(), Mock()
  params.get.return_value = value
  assert try_automatic_shutdown(sm, params, shutdown, clock=lambda: 100.) is None
  shutdown.assert_not_called()


@pytest.mark.parametrize("service", ["deviceState", "pandaStates", "peripheralState"])
@pytest.mark.parametrize("field,value", [("seen", False), ("valid", False), ("alive", False),
                                        ("recv_time", 98.), ("recv_time", 101.),
                                        ("logMonoTime", 98_000_000_000), ("logMonoTime", 101_000_000_000)])
def test_unknown_or_stale_state_blocks_shutdown(service, field, value):
  sm = Messages()
  getattr(sm, field)[service] = value
  assert automatic_shutdown_reason(request(), sm, 100.) is None


@pytest.mark.parametrize("field", ["ignitionLine", "ignitionCan"])
@pytest.mark.parametrize("reason", ["low_voltage", "offroad_timeout"])
def test_any_panda_ignition_blocks_automatic_poweroff(field, reason):
  sm = Messages()
  sm.data["pandaStates"].append(NS(pandaType=PandaType.cuatro, ignitionLine=False, ignitionCan=False))
  setattr(sm["pandaStates"][1], field, True)
  assert automatic_shutdown_reason(request(reason), sm, 100.) is None


@pytest.mark.parametrize("reason", ["low_voltage", "offroad_timeout"])
def test_onroad_or_unknown_panda_blocks_automatic_poweroff(reason):
  sm = Messages()
  sm["deviceState"].started = True
  assert automatic_shutdown_reason(request(reason), sm, 100.) is None
  sm["deviceState"].started = False
  sm["pandaStates"][0].pandaType = PandaType.unknown
  assert automatic_shutdown_reason(request(reason), sm, 100.) is None
  sm.data["pandaStates"] = []
  assert automatic_shutdown_reason(request(reason), sm, 100.) is None


@pytest.mark.parametrize("reason,even,expected", [("offroad_timeout", False, None), ("offroad_timeout", True, "offroad_timeout"),
                                                  ("low_voltage", False, "low_voltage"), ("low_voltage", True, "low_voltage")])
def test_an_ssd_that_was_started_after_the_request_blocks_only_the_timer(monkeypatch, reason, even, expected):
  sm, params, shutdown, running = Messages(), Mock(), Mock(), [False]
  monkeypatch.setattr("openpilot.system.hardware.automatic_shutdown.jetson_disk_running", lambda: running[0])
  params.get.return_value = {**request(reason), "evenJetsonDisk": even}
  assert try_automatic_shutdown(sm, params, shutdown, clock=lambda: 100., notify=lambda *_: running.__setitem__(0, True)) == expected
  assert shutdown.call_count == (expected is not None)


@pytest.mark.parametrize("voltage", [0, 11000, 14000])
def test_final_raw_voltage_recovery_blocks_low_voltage_not_timeout(voltage):
  sm = Messages()
  sm["peripheralState"].voltage = voltage
  assert automatic_shutdown_reason(request(), sm, 100.) is None
  assert automatic_shutdown_reason(request("offroad_timeout"), sm, 100.) == "offroad_timeout"


@pytest.mark.parametrize("stored,expected", [(11.0, 11000), (11.3, 11300), (12.4, 12400), (10.5, 10500), (12.5, 12500),
                                             (5.0, LOW_VOLTAGE_MIN_MV), (24.0, LOW_VOLTAGE_MAX_MV), (0.0, LOW_VOLTAGE_MV),
                                             (-1.0, LOW_VOLTAGE_MV), (float("nan"), LOW_VOLTAGE_MV), (float("inf"), LOW_VOLTAGE_MV)])
def test_low_voltage_setting_stays_in_range(stored, expected):
  params = Mock()
  params.get_float.return_value = stored
  assert low_voltage_mv(params) == expected
  params.get_float.assert_called_once_with(LOW_VOLTAGE_KEY)


def test_a_params_build_without_the_setting_keeps_the_default_protection():
  params = Mock()
  params.get_float.side_effect = KeyError(LOW_VOLTAGE_KEY)
  assert low_voltage_mv(params) == LOW_VOLTAGE_MV == 11000


@pytest.mark.parametrize("volts,setting,expected", [(11899, 11.9, "low_voltage"), (11900, 11.9, None), (10800, 10.7, None),
                                                    (10699, 10.7, "low_voltage")])
def test_the_final_check_uses_the_setting(volts, setting, expected):
  sm, params, shutdown = Messages(), Mock(), Mock()
  sm["peripheralState"].voltage = volts
  params.get.return_value = request()
  params.get_float.return_value = setting
  assert try_automatic_shutdown(sm, params, shutdown, clock=lambda: 100.) == expected
  assert shutdown.called == (expected is not None)


def test_lowering_the_setting_during_the_notice_cancels_the_shutdown():
  sm, params, shutdown = Messages(), Mock(), Mock()
  sm["peripheralState"].voltage = 11800
  params.get.return_value = request()
  params.get_float.return_value = 12.0

  def notify(*_):
    params.get_float.return_value = 11.0
  assert try_automatic_shutdown(sm, params, shutdown, clock=lambda: 100., notify=notify) is None
  shutdown.assert_not_called()


def test_usb_power_never_powers_off_automatically():
  """USB power (phone charger, laptop, bench): neither reason passes the final check (user request 2026-11-16)."""
  sm = Messages()
  sm["pandaStates"][0].harnessStatus = HarnessStatus.notConnected
  sm["peripheralState"].voltage = 5000
  assert automatic_shutdown_reason(request(), sm, 100.) is None
  assert automatic_shutdown_reason(request("offroad_timeout"), sm, 100.) is None


def test_actual_cereal_readers_and_ignition_transition():
  sm = Messages()
  panda = log.PandaState.new_message(pandaType="cuatro", harnessStatus="normal", ignitionLine=False, ignitionCan=False)
  sm.data["pandaStates"] = [panda.as_reader()]
  sm.data["deviceState"] = log.DeviceState.new_message(started=False).as_reader()
  sm.data["peripheralState"] = log.PeripheralState.new_message(pandaType="cuatro", voltage=10800).as_reader()
  assert automatic_shutdown_reason(request(), sm, 100.) == "low_voltage"
  panda.ignitionCan = True
  assert automatic_shutdown_reason(request(), sm, 100.) is None


@pytest.mark.parametrize("change", ["ignitionLine", "ignitionCan", "started", "recovery", "stale", "harness", "withdraw", "expired"])
def test_final_message_drain_cancels_pending_poweroff(change):
  sm, params, shutdown = Messages(), Mock(), Mock()
  params.get.return_value = request()
  clock = Mock(return_value=100.)

  def drain(_):
    if change in ("ignitionLine", "ignitionCan"):
      setattr(sm["pandaStates"][0], change, True)
    elif change == "started":
      sm["deviceState"].started = True
    elif change == "recovery":
      sm["peripheralState"].voltage = 12000
    elif change == "stale":
      sm.valid["pandaStates"] = False
    elif change == "harness":
      sm["pandaStates"][0].harnessStatus = HarnessStatus.notConnected
    elif change == "withdraw":
      params.get.return_value = None
    elif change == "expired":
      clock.return_value = 102.
  sm.update.side_effect = drain
  assert try_automatic_shutdown(sm, params, shutdown, clock=clock) is None
  shutdown.assert_not_called()


def test_manager_keeps_manual_requests_separate_and_checks_auto_before_cleanup():
  root = Path(__file__).resolve().parents[3]
  manager = ast.parse((root / "system/manager/manager.py").read_text())
  thread = next(n for n in manager.body if isinstance(n, ast.FunctionDef) and n.name == "manager_thread")
  loops = [n for n in ast.walk(thread) if isinstance(n, ast.For) and isinstance(n.iter, ast.Tuple)]
  assert any([x.value for x in n.iter.elts] == ["DoUninstall", "DoShutdown", "DoReboot"] for n in loops)
  calls = [n for n in ast.walk(thread) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)]
  assert any(n.func.id == "try_automatic_shutdown" for n in calls)
  assert not any(n.func.id == "manager_cleanup" for n in calls)
  hardware = ast.parse((root / "system/hardware/hardwared.py").read_text())
  assert not any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr.startswith("put")
                 and n.args and isinstance(n.args[0], ast.Constant) and n.args[0].value == "DoShutdown"
                 for n in ast.walk(hardware))


@pytest.mark.parametrize("mode", ["automatic", "ignition_during_final_check", "manual_shutdown", "manual_reboot", "reboot_waits_for_jetson"])
def test_actual_manager_loop_uses_cancellable_auto_path(mode):
  root = Path(__file__).resolve().parents[3]
  tree = ast.parse((root / "system/manager/manager.py").read_text())
  thread = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "manager_thread")
  sm, shutdown = Messages(), Mock()
  sm.data["carParams"] = NS()
  sm.data["controlsState"] = NS(lateralControlState=NS(which=lambda: "torqueState"))
  sm.alive.update(controlsState=False, carControl=False)
  sm.all_checks = lambda *_: False
  sm["peripheralState"].voltage = 11400   # low only because the setting below is 11.5 V
  values = {REQUEST_KEY: request(), "DongleId": "isolated-test"}
  if mode == "manual_shutdown":
    values["DoShutdown"] = True
  if mode in ("manual_reboot", "reboot_waits_for_jetson"):
    values["DoReboot"] = True
  waits = Mock(side_effect=lambda off: mode == "reboot_waits_for_jetson" and polls.count(1000) < 2)
  params = NS(get=lambda k: values.get(k), get_bool=lambda k: bool(values.get(k, False)),
              get_float=lambda k: {LOW_VOLTAGE_KEY: 11.5}[k],
              put=lambda k, v: values.update({k: v}), put_bool=lambda k, v: values.update({k: v}))
  polls, noted = [], []

  def update(timeout):
    polls.append(timeout)
    if timeout == 0 and mode == "ignition_during_final_check":
      sm["pandaStates"][0].ignitionCan = True
    elif timeout == 1000 and polls.count(1000) == 2:
      # A second loop proves cancellation did not tear down managed processes.
      values["DoReboot"] = True
    assert polls.count(1000) <= 2
  sm.update = update
  globals_ = {
    "UpdateStatus": object, "Params": lambda: params, "log": log,
    "cloudlog": SwagLogger(), "os": NS(environ={}, getenv=lambda key, default=None: default),
    "UNREGISTERED_DONGLE_ID": "unregistered", "managed_processes": {},
    "messaging": NS(SubMaster=lambda *a, **kw: sm, PubMaster=lambda *_: Mock(),
                    new_message=lambda *a, **kw: NS(managerState=NS())),
    "XiaogeStartupGate": lambda: NS(update=lambda *_: True),
    "rc2_drive": Mock(), "controls_engaged": lambda *_: False, "ParkedGate": lambda: NS(update=lambda *_: False),
    "CompileNow": lambda: NS(update=lambda *_, **__: False, job=None), "COMPILE_NOW_STOPS": (), "track_drive": Mock(),
    "egpu_in_use": lambda *_: False, "ignition_heard": lambda *_: True, "publish_parked": Mock(),
    "jetson_nap": NS(BeforeRestart=lambda: NS(waits=waits)),
    "write_onroad_params": Mock(), "clear_ignition_on_params": Mock(),
    "ensure_running": Mock(), "time": NS(monotonic=lambda: 100.),
    "datetime": datetime, "HARDWARE": NS(shutdown=shutdown),
    "notify_automatic_shutdown": Mock(),
    "try_automatic_shutdown": lambda s, p, fn, **kw: try_automatic_shutdown(s, p, fn, clock=lambda: 100., **kw),
    "restart_record": NS(note_exit=lambda reason, volts: noted.append((reason, volts, shutdown.called)), add_power_chip=Mock()),
    "car_voltage": lambda s: s["peripheralState"].voltage,
  }
  exec(compile(ast.Module(body=[thread], type_ignores=[]), "manager.py", "exec"), globals_)
  globals_["manager_thread"](NS(update=lambda *_: False))
  if mode == "automatic":
    shutdown.assert_called_once_with()
    assert polls == [1000, 0, 0]
    globals_["notify_automatic_shutdown"].assert_called_once_with("low_voltage", sm, params)
    assert values["LastManagerExitReason"].startswith("AutomaticShutdown low_voltage ")
    assert noted == [("AutomaticShutdown low_voltage", 11400, False)]  # before the poweroff, whose SIGTERM may come first
    assert "DoShutdown" not in values
  elif mode == "ignition_during_final_check":
    globals_["notify_automatic_shutdown"].assert_not_called()
    shutdown.assert_not_called()
    assert polls == [1000, 0, 1000]
    assert values["LastManagerExitReason"].startswith("DoReboot ")
    assert noted == [("DoReboot", 11400, False)]
    assert globals_["ensure_running"].call_count == 3
    waits.assert_called_once_with(False)  # The ignition is on.
  elif mode == "reboot_waits_for_jetson":
    assert polls == [1000, 1000] and globals_["ensure_running"].call_count == 3, "the manager goes on with its work meanwhile"
    shutdown.assert_not_called()  # Though a poweroff was asked for as well.
    assert waits.call_args_list == [((True,),)] * 2 and noted == [("DoReboot", 11400, False)]
  else:
    globals_["notify_automatic_shutdown"].assert_not_called()
    shutdown.assert_not_called()  # Manual poweroff/reboot stays in main(), after cleanup.
    assert polls == [1000]
    assert values["LastManagerExitReason"].startswith("DoShutdown " if mode == "manual_shutdown" else "DoReboot ")
    assert noted == [("DoShutdown" if mode == "manual_shutdown" else "DoReboot", 11400, False)]


@pytest.mark.parametrize("reason", ["low_voltage", "offroad_timeout"])
@pytest.mark.parametrize("fails", [False, True])
def test_notice_precedes_poweroff_but_failure_does_not_prevent_it(reason, fails):
  sm, params, shutdown = Messages(), Mock(), Mock()
  params.get.return_value = request(reason)
  order = []
  def notify(*args):
    order.append("notice")
    assert args == (reason, sm, params)
    if fails:
      raise RuntimeError("offline")
  shutdown.side_effect = lambda: order.append("shutdown")
  assert try_automatic_shutdown(sm, params, shutdown, clock=lambda: 100., notify=notify) == reason
  assert order == ["notice", "shutdown"]
  assert sm.update.call_count == 2


@pytest.mark.parametrize("fails", [False, True])
def test_note_has_the_checked_reason_and_never_prevents_the_poweroff(fails):
  sm, params, shutdown, noted = Messages(), Mock(), Mock(), []
  params.get.side_effect = [request(), request(), request("offroad_timeout")]  # hardwared changes it right after the last check
  def note(reason):
    assert not shutdown.called
    noted.append(reason)
    if fails:
      raise OSError("disk")
  assert try_automatic_shutdown(sm, params, shutdown, clock=lambda: 100., note=note) == "low_voltage"
  assert noted == ["low_voltage"] and shutdown.call_count == 1


@pytest.mark.parametrize("change", ["ignition", "onroad", "recovery", "withdraw", "stale", "reason"])
def test_recheck_after_notice_cancels_shutdown(change):
  sm, params, shutdown = Messages(), Mock(), Mock()
  params.get.return_value = request()
  def notify(*_):
    if change == "ignition":
      sm["pandaStates"][0].ignitionCan = True
    elif change == "onroad":
      sm["deviceState"].started = True
    elif change == "recovery":
      sm["peripheralState"].voltage = 12000
    elif change == "withdraw":
      params.get.return_value = None
    elif change == "stale":
      sm.valid["pandaStates"] = False
    else:
      params.get.return_value = request("offroad_timeout")
  assert try_automatic_shutdown(sm, params, shutdown, clock=lambda: 100., notify=notify) is None
  shutdown.assert_not_called()


def test_invalid_request_does_not_notify():
  sm, params, shutdown, notify = Messages(), Mock(), Mock(), Mock()
  params.get.return_value = None
  assert try_automatic_shutdown(sm, params, shutdown, clock=lambda: 100., notify=notify) is None
  notify.assert_not_called()


def test_a_jetson_that_woke_for_an_errand_is_put_to_sleep_first(tmp_path, monkeypatch):
  """On permanent power it would stay awake without the comma until the battery is empty."""
  status = tmp_path / "link.json"
  assert not jetson_working(status, lambda: 1000.)
  for value, expected in (({"busy": True, "updated": 881.}, True), ({"busy": True, "updated": 879.}, False), ({"busy": True, "updated": 1001.}, False),
                          ({"updated": 999.}, False), ({"busy": False, "updated": 999.}, False), ({"busy": True}, False), ([], False)):
    status.write_text(json.dumps(value))
    assert jetson_working(status, lambda: 1000.) is expected
  module = "openpilot.system.hardware.automatic_shutdown."
  for disk, errand, agnos in ((False, False, False), (True, False, False), (False, True, False), (False, False, True)):
    monkeypatch.setattr(module + "agnos_trial_running", lambda agnos=agnos: agnos)
    monkeypatch.setattr(module + "jetson_disk_running", lambda disk=disk: disk)
    monkeypatch.setattr(module + "jetson_working", lambda errand=errand: errand)
    busy = disk or errand or agnos
    assert jetson_busy() is busy
    assert automatic_shutdown_reason(request("offroad_timeout"), Messages(), 100.) == (None if busy else "offroad_timeout")


def test_only_a_live_update_of_the_jetson_counts(tmp_path):
  status, proc = tmp_path / "update.json", tmp_path / "proc"
  (proc / "41").mkdir(parents=True)
  status.write_text(json.dumps({"state": "running", "pid": 41, "updated": 900.}))
  for command, expected in ((b"python3\0-B\0/data/openpilot/tools/jetlink/jetson_release.py\0run\0", True),
                            (b"python3\0/data/openpilot/tools/jetlink/jetson_release.py\0status\0", False),
                            (b"python3\0/data/openpilot/tools/jetlink/jetson_disk.py\0run\0", False)):
    (proc / "41/cmdline").write_bytes(command)
    assert automatic_shutdown.jetson_update_running(status, proc, lambda: 1000.) is expected


@pytest.mark.parametrize("job", ["jetson_disk_running", "jetson_update_running", "jetson_working", "agnos_trial_running"])
def test_the_offroad_timer_waits_for_every_job(monkeypatch, job):
  for name in ("jetson_disk_running", "jetson_update_running", "jetson_working", "agnos_trial_running"):
    monkeypatch.setattr(automatic_shutdown, name, lambda name=name: name == job)
  assert automatic_shutdown.jetson_busy()


def test_only_a_live_ssd_job_counts(tmp_path):
  status, proc, now = tmp_path / "disk.json", tmp_path / "proc", [1000.]

  def running():
    return jetson_disk_running(status, proc, lambda: now[0])
  assert not running()
  (proc / "41").mkdir(parents=True)
  (proc / "41/cmdline").write_bytes(b"python3\0/data/openpilot/tools/jetlink/jetson_disk.py\0run\0")
  other = proc / "43"
  other.mkdir()
  (other / "cmdline").write_bytes(b"python3\0/data/openpilot/tools/jetlink/jetson_disk.py\0status\0")
  for state, pid, expected in (("running", 41, True), ("paused", 41, True), ("done", 41, False), ("error", 41, False), ("cancelled", 41, False),
                               ("running", 42, False), ("running", 43, False), ("running", None, False), ("running", "41", False)):
    status.write_text(json.dumps({"state": state, "pid": pid, "updated": 900.}))
    assert running() is expected
  # The starter wrote this and is gone. The service has not written yet, and gets 90 s for it.
  status.write_text(json.dumps({"state": "running", "pid": 42, "updated": 1000.}))
  for at, expected in ((1000., True), (1089.9, True), (1090., False), (999., False)):
    now[0] = at
    assert running() is expected
  now[0] = 1100.
  status.write_text(json.dumps({"state": "running", "pid": 41, "updated": 1000.}))
  (proc / "41/cmdline").write_bytes(b"another program\0")   # the number was given to another process
  assert not running()
  for damaged in ("{", "[]", "null", "{}", '{"state": "running", "pid": 41}', '{"state": "running", "pid": 41, "updated": "x"}'):
    status.write_text(damaged)
    assert not running()
