"""In P with the ignition on (system/manager/parked.py): what lets offroad-only jobs run with the car on."""
import ast
import json
import time
from pathlib import Path
from types import SimpleNamespace

from openpilot.cereal import car
from openpilot.system.manager import parked
from openpilot.system.manager.parked import (COMPILE_NOW_MAX_S, PARKED_HOLD_S, STALE_S, WEB_STALE_S, CompileNow, ParkedGate,
                                             ignition_on, job_allowed, offroad_or_parked, parked_fresh, parked_now, publish,
                                             read_state, request_compile_now, web_allowed)

P, D = car.CarState.GearShifter.park, car.CarState.GearShifter.drive


class FakeSM:
  def __init__(self, gear=P, standstill=True, v=0.0, enabled=False, active=False, lat=False, long=False, alive=True,
               valid=True, cc_alive=True, lag_ns=0):
    self.data = {
      "carState": SimpleNamespace(gearShifter=gear, standstill=standstill, vEgoRaw=v),
      "selfdriveState": SimpleNamespace(enabled=enabled, active=active),
      "carControl": SimpleNamespace(enabled=False, latActive=lat, longActive=long),
    }
    self.alive = {"carState": alive, "selfdriveState": alive, "carControl": cc_alive}
    self.valid = {"carState": valid, "selfdriveState": valid, "carControl": valid}
    self.logMonoTime = {"deviceState": 10_000_000_000, "carState": 10_000_000_000 - lag_ns}

  def __getitem__(self, key):
    return self.data[key]


def test_parked_needs_ignition_p_standstill_and_nothing_engaged():
  assert parked_now(True, FakeSM())
  assert not parked_now(False, FakeSM())                      # offroad is not "parked with the ignition on"
  assert not parked_now(True, FakeSM(gear=D))
  assert not parked_now(True, FakeSM(standstill=False))       # rolling in P (a GM reads P before stopping)
  assert not parked_now(True, FakeSM(v=0.2))                  # GM standstill is the rear wheels only
  assert not parked_now(True, FakeSM(v=0.069))                # GM: 8 counts on all four wheels
  assert not parked_now(True, FakeSM(enabled=True))
  assert not parked_now(True, FakeSM(active=True))
  assert not parked_now(True, FakeSM(lat=True))               # AlwaysLateral steers disengaged
  assert not parked_now(True, FakeSM(long=True))
  assert not parked_now(True, FakeSM(alive=False))            # unknown is not parked
  assert not parked_now(True, FakeSM(valid=False))
  assert not parked_now(True, FakeSM(lag_ns=int(0.5e9)))      # a carState older than the deviceState that woke us
  assert parked_now(True, FakeSM(cc_alive=False))             # carControl absent (controlsd not up yet) is not active


def hold(gate, t, seconds, sm=None, started=True):
  """Feed the gate at the manager's 2 Hz for this long; returns (last decision, time)."""
  out = False
  for _ in range(int(round(seconds / 0.5))):
    t += 0.5
    out = gate.update(started, sm or FakeSM(), t)
  return out, t


def test_parked_holds_five_seconds_and_any_break_starts_over():
  gate, t = ParkedGate(), 100.0
  assert not gate.update(True, FakeSM(), t)
  out, t = hold(gate, t, PARKED_HOLD_S - 0.5)
  assert not out
  out, t = hold(gate, t, 0.5)
  assert out
  # a three-point turn through P: D, then P again starts the hold over
  out, t = hold(gate, t, 0.5, FakeSM(gear=D))
  assert not out
  out, t = hold(gate, t, PARKED_HOLD_S)
  assert not out
  out, t = hold(gate, t, 0.5)
  assert out
  # the ignition off ends it too
  out, t = hold(gate, t, 0.5, started=False)
  assert not out


def test_a_stall_in_the_manager_loop_starts_the_hold_over():
  gate, t = ParkedGate(), 100.0
  gate.update(True, FakeSM(), t)
  out, t = hold(gate, t, PARKED_HOLD_S)
  assert out
  # nothing was watched for 3 s: whatever happened then (a shift, rolling) is unknown
  t += 3.0
  assert not gate.update(True, FakeSM(), t)
  out, t = hold(gate, t, PARKED_HOLD_S - 0.5)
  assert not out
  out, t = hold(gate, t, 0.5)
  assert out


def test_the_state_file_says_since_when_the_car_stands(tmp_path):
  """Off, and parked with the ignition on, are two stops, and so is P after D."""
  path, seen = str(tmp_path / "parked.json"), []
  for now, (started, ignition, held, known) in enumerate([
      (False, False, False, False), (False, False, False, True), (False, False, False, True), (True, True, False, True), (True, True, True, True),
      (True, True, True, True), (True, True, False, True), (True, True, True, True), (False, False, False, True), (False, True, False, True)]):
    publish(started, ignition, held, known=known, path=path, now=float(now))
    seen.append(read_state(path, now=float(now))["since"])
  assert seen == [None, 1., 1., None, 4., 4., None, 7., 8., None]


def test_the_manager_decision_and_its_state_file(tmp_path):
  path = str(tmp_path / "parked.json")
  # the car off: jobs run
  publish(False, False, False, path=path, now=10.0)
  assert offroad_or_parked(False, None, None) and job_allowed(read_state(path, now=10.5))
  assert not ignition_on(read_state(path, now=10.5))
  # booting before deviceState arrived: the car is not taken to be off
  publish(False, False, False, known=False, path=path, now=11.0)
  assert not offroad_or_parked(False, None, None) and not job_allowed(read_state(path, now=11.0))
  # ignition on, driving
  publish(True, True, False, path=path, now=20.0)
  state = read_state(path, now=20.0)
  assert not offroad_or_parked(True, None, None) and not job_allowed(state) and ignition_on(state)
  drive = state["drive"]
  # parked in P: jobs run, same drive
  publish(True, True, True, path=path, now=30.0)
  state = read_state(path, now=30.0)
  assert offroad_or_parked(True, None, None) and job_allowed(state) and state["drive"] == drive
  # too hot or a restart request: started drops with the ignition still on, nothing runs, still the same drive
  publish(False, True, False, path=path, now=31.0)
  state = read_state(path, now=31.0)
  assert not offroad_or_parked(False, None, None) and not job_allowed(state) and state["drive"] == drive
  # ignition off and on again: a new drive
  publish(False, False, False, path=path, now=40.0)
  publish(True, True, False, path=path, now=50.0)
  assert read_state(path, now=50.0)["drive"] == 50.0 != drive


def test_a_stale_or_broken_state_file_allows_nothing(tmp_path):
  path = str(tmp_path / "parked.json")
  publish(True, True, True, path=path, now=10.0)
  assert job_allowed(read_state(path, now=10.0 + STALE_S))
  assert read_state(path, now=10.0 + STALE_S + 0.1) is None and not job_allowed(read_state(path, now=12.5))
  assert read_state(str(tmp_path / "missing.json")) is None
  (tmp_path / "parked.json").write_text("{")
  assert read_state(path) is None
  assert ignition_on(None)   # unknown counts as on: the resource limits apply


def test_a_failed_write_leaves_the_old_file_to_go_stale(tmp_path, monkeypatch):
  path = str(tmp_path / "parked.json")
  publish(True, True, True, path=path, now=10.0)
  monkeypatch.setattr(parked.json, "dump", lambda *a, **k: (_ for _ in ()).throw(OSError(28, "full")))
  publish(True, True, False, path=path, now=10.5)   # leaving P, but the write fails
  # the manager's own run condition already says no; readers stop once the old "parked" goes stale
  assert not offroad_or_parked(True, None, None)
  assert read_state(path, now=10.0 + STALE_S + 0.1) is None
  assert json.loads((tmp_path / "parked.json").read_text())["parked"]


def test_carrot_web_reads_parked_from_the_fresh_state(tmp_path, monkeypatch):
  path = tmp_path / "parked.json"
  monkeypatch.setattr(parked, "state_path", lambda: str(path))
  assert not parked_fresh()
  publish(True, True, True, path=str(path))
  assert parked_fresh()
  publish(False, False, False, path=str(path))   # the car off is not "parked" (Carrot Web checks IsOnroad for that)
  assert not parked_fresh()


def test_carrot_web_trusts_only_a_fresh_manager_state(tmp_path, monkeypatch):
  path = tmp_path / "parked.json"
  monkeypatch.setattr(parked, "state_path", lambda: str(path))
  # no manager state (an older manager): an explicit IsOnroad False only, as before
  assert web_allowed(True) and not web_allowed(False)
  # the ignition on but not started (booting, too hot): refused even with IsOnroad False
  publish(False, True, False, path=str(path))
  assert not web_allowed(True)
  # parked: allowed though IsOnroad is True
  publish(True, True, True, path=str(path))
  assert web_allowed(False)
  # a parked state older than 0.8 s is not trusted before a setting is written
  publish(True, True, True, path=str(path), now=parked.time.monotonic() - WEB_STALE_S - 0.1)
  assert not web_allowed(False)


def test_compile_now_holds_only_while_parked_in_the_same_drive(tmp_path, monkeypatch):
  state, req = str(tmp_path / "parked.json"), str(tmp_path / "now.json")
  monkeypatch.setattr(parked, "state_path", lambda: state)
  t = parked.time.monotonic()
  publish(True, True, False, path=state, now=t)
  assert not request_compile_now(req)              # not parked: Carrot Web cannot ask
  publish(True, True, True, path=state, now=t)
  assert request_compile_now(req)
  drive = read_state(state)["drive"]
  gate = CompileNow()
  assert gate.update(True, drive, t, req) and gate.update(True, drive, t + 60, req)
  assert not gate.update(True, drive + 1, t + 61, req)   # another drive: the request is gone for good
  assert not (tmp_path / "now.json").exists()
  publish(True, True, True, path=state, now=t)
  request_compile_now(req)
  assert not gate.update(False, drive, t + 1, req)       # leaving P cancels it
  assert not gate.update(True, drive, t + 2, req)        # and back in P it does not come back by itself
  publish(True, True, True, path=state, now=t)
  request_compile_now(req)
  assert not gate.update(True, drive, t + COMPILE_NOW_MAX_S + 1, req)   # a forgotten request expires


def test_making_a_jetson_ssd_keeps_its_room_only_while_the_job_renews_it(tmp_path):
  state, req = str(tmp_path / "s.json"), str(tmp_path / "r.json")
  disk, t = parked.JETSON_DISK, time.monotonic()
  publish(True, True, True, path=state, now=t)
  drive = read_state(state)["drive"]
  assert request_compile_now(req, state, job=disk)
  gate = CompileNow()
  assert gate.update(True, drive, t + 0.5, req) and gate.job == disk
  publish(True, True, True, path=state, now=t, compile_now=True, job=gate.job)
  assert parked.stopped_for(read_state(state)) == disk
  assert not request_compile_now(req, state)                       # a compile cannot take it over
  assert not parked.renew_request(parked.COMPILE, req)
  assert parked.renew_request(disk, req)                    # as long as this goes on, there is no other end
  parked.end_request(parked.COMPILE, req)
  assert gate.update(True, drive, time.monotonic(), req)           # somebody else's request stays
  assert not gate.update(True, drive, time.monotonic() + parked.JOB_STALE_S + 1, req) and gate.job is None   # a killed job
  assert not parked.renew_request(disk, req)                # and it cannot bring it back by renewing
  assert request_compile_now(req, state, job=disk)
  parked.end_request(disk, req)
  assert not gate.update(True, drive, time.monotonic(), req)
  assert request_compile_now(req, state, job=disk)
  assert not gate.update(False, drive, time.monotonic(), req)      # leaving P
  assert not parked.renew_request(disk, req)


def test_a_compile_outlives_the_renewal_limit_and_unknown_jobs_get_nothing(tmp_path):
  state, req = str(tmp_path / "s.json"), str(tmp_path / "r.json")
  t = time.monotonic()
  publish(True, True, True, path=state, now=t)
  drive, gate = read_state(state)["drive"], CompileNow()
  assert request_compile_now(req, state)
  assert gate.update(True, drive, t + parked.JOB_STALE_S + 60, req) and gate.job == parked.COMPILE
  parked._write_json(req, {"drive": drive, "t": t})                # written by an older Carrot Web
  assert gate.update(True, drive, t, req) and gate.job == parked.COMPILE
  parked._write_json(req, {"drive": drive, "t": t, "job": "other"})
  assert not gate.update(True, drive, t, req)


def test_a_request_belongs_to_the_manager_not_to_root(tmp_path, monkeypatch):
  """/dev/shm is sticky: the manager (comma) could not remove a file that root's job left there."""
  state, req = str(tmp_path / "s.json"), str(tmp_path / "r.json")
  publish(True, True, True, path=state)
  owners = []
  monkeypatch.setattr(parked.os, "chown", lambda path, uid, gid: owners.append((uid, gid)))
  assert request_compile_now(req, state, job=parked.JETSON_DISK) and parked.renew_request(parked.JETSON_DISK, req)
  assert owners == [(parked.os.stat(state).st_uid, -1)]


def test_a_request_belongs_to_one_job_from_its_creation_to_its_removal(tmp_path, monkeypatch):
  state, req = str(tmp_path / "s.json"), str(tmp_path / "r.json")
  t = time.monotonic()
  publish(True, True, True, path=state, now=t)
  drive, gate = read_state(state)["drive"], CompileNow()
  assert request_compile_now(req, state)                                 # the manager did not publish it yet
  assert not request_compile_now(req, state, job=parked.JETSON_DISK)     # so the state file does not show it either
  parked.end_request(parked.JETSON_DISK, req)
  assert gate.update(True, drive, t, req) and gate.job == parked.COMPILE
  parked.end_request(parked.COMPILE, req)
  assert request_compile_now(req, state, job=parked.JETSON_DISK)
  utime = parked.os.utime

  def removed_meanwhile(path, times):
    parked.os.unlink(path)                                               # the car left P right after the renewal looked
    utime(path, times)
  monkeypatch.setattr(parked.os, "utime", removed_meanwhile)
  assert not parked.renew_request(parked.JETSON_DISK, req)
  assert not (tmp_path / "r.json").exists()                              # a renewal cannot bring it back
  assert not [p for p in tmp_path.iterdir() if p.suffix == ".tmp"]


def test_the_state_says_when_everything_has_exited(tmp_path):
  path = str(tmp_path / "parked.json")
  for parked_, boost, room in ((True, True, True), (True, True, False), (True, False, True), (False, True, True)):
    publish(True, True, parked_, path=path, compile_now=boost, room=room)
    assert read_state(path)["room"] is (parked_ and boost and room)


def test_the_state_says_compile_now_only_while_parked(tmp_path):
  path = str(tmp_path / "parked.json")
  publish(True, True, True, path=path, compile_now=True)
  assert read_state(path)["compile_now"]
  publish(True, True, False, path=path, compile_now=True)
  assert not read_state(path)["compile_now"]


def test_state_after_only_returns_a_newer_state(tmp_path):
  path = str(tmp_path / "parked.json")
  assert parked.state_after(5.0, path) == {"missing": True}
  parked.publish(True, True, True, path=path, now=10.0)
  assert parked.state_after(9.9, path)["allowed"] is True
  assert parked.state_after(10.0, path) is None


def test_compile_now_needs_no_egpu_and_marks_the_drive_for_spawned_restarts(tmp_path):
  state, req = str(tmp_path / "s.json"), str(tmp_path / "r.json")
  parked._drive = None
  parked._compile_now_drive = None
  t = time.monotonic()
  drive = parked.track_drive(True, True, t)
  parked.publish(True, True, True, path=state, now=t)
  assert parked.request_compile_now(req, state)
  assert not parked.restart_spawns()
  gate = parked.CompileNow()
  assert gate.update(True, drive, t + 0.5, req, egpu=True) is False   # an eGPU reloads at the restart: never
  assert parked.request_compile_now(req, state)
  assert gate.update(True, drive, t + 0.5, req) is True
  assert parked.restart_spawns()                    # the models come back mid-drive: no fork of the manager
  parked.track_drive(False, False, t + 100)
  parked.track_drive(True, True, t + 200)           # the next drive starts them as usual
  assert not parked.restart_spawns()


def test_manager_blocks_control_before_it_stops_the_models():
  src = (Path(parked.__file__).parent / "manager.py").read_text()
  loop = src[src.index("boost = compile_now.update("):src.index("ensure_running(managed_processes.values(), started")]
  assert "if boost:\n      # Before the models stop" in loop and "params.put_bool(BLOCK_PARAM, True)" in loop
  assert "COMPILE_NOW_STOPS" not in loop[:loop.index("params.put_bool(BLOCK_PARAM, True)")]
  call = src[src.index("ensure_running(managed_processes.values(), started"):].split("\n\n", 1)[0]
  assert "stop_soon=COMPILE_NOW_STOPS if boost else ()" in call
  assert loop.index("if not boost:\n        finish_stops(") > loop.index("if boost != compile_now_prev:")
  assert "put_bool(BLOCK_PARAM, False)" not in src   # only the restarted modeld clears it (modeld.LiveSwitch)
  assert parked.BLOCK_PARAM == "InternalModelSwitching"


def config_calls():
  """name -> (class, call) of every process in process_config.py."""
  tree = ast.parse((Path(parked.__file__).parent / "process_config.py").read_text())
  procs = next(n.value for n in tree.body if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == "procs")
  return {n.args[0].value: (n.func.id, n) for n in procs.elts}


def test_what_compile_now_stops_exists_and_starts_again_without_forking_the_manager():
  calls = config_calls()
  for name in parked.COMPILE_NOW_STOPS:
    kind, call = calls[name]
    spawn = {k.arg: ast.unparse(k.value) for k in call.keywords}.get("spawn")
    # a native one is executed directly (ManagerProcess.avoid_fork)
    assert kind in ("NativeProcess", "CameraProcess") or (kind == "PythonProcess" and spawn in ("restart_spawns", "True")), name


def test_compile_now_leaves_the_car_the_screen_and_the_compile_running():
  keep = {"pandad", "card", "controlsd", "joystickd", "selfdrived", "hardwared", "ui", "carrot_server", "logmessaged",
          "internal_model_manager", "modem", "manage_athenad", "navdy_bridge", "calibrationd"}
  assert keep <= set(config_calls())
  assert not keep & set(parked.COMPILE_NOW_STOPS)
  # everything that maps the camera buffers goes with camerad, or their memory stays in use
  assert {"camerad", "encoderd", "carrot_vision_encoderd", "modeld", "dmonitoringmodeld", "signalcolord", "carrot_cluster",
          "xiaoge_data"} <= set(parked.COMPILE_NOW_STOPS)
