import json

import pytest

from openpilot.selfdrive.carrot.tuning_advice import runner as R


class Clock:
  def __init__(self):
    self.t = 0.0
    self.slept = []

  def __call__(self):
    return self.t

  def sleep(self, s):
    self.slept.append(s)
    self.t += s


def make_job(tmp_path, readings, state=R.DRIVING):
  clock = Clock()
  it = iter(readings)
  last = [readings[-1]]
  where = [state]

  def read():
    try:
      last[0] = next(it)
    except StopIteration:
      pass
    return last[0]
  job = R.Job(str(tmp_path), lambda: where[0], sleep=clock.sleep, clock=clock, read_resources=read)
  return job, clock, where


def status(tmp_path):
  return json.loads((tmp_path / R.STATUS_NAME).read_text())


def test_driving_rests_as_long_as_it_worked(tmp_path):
  job, clock, _ = make_job(tmp_path, [(2000, 50.0)])
  clock.t += 2.0                                   # a 2 s step
  job.checkpoint()
  assert clock.slept == [2.0]
  assert status(tmp_path)["pace"] == "gentle" and status(tmp_path)["drive_state"] == "driving"
  clock.t += 30.0                                  # a long step: the rest is capped
  job.checkpoint()
  assert clock.slept[-1] == R.GENTLE_MAX_REST_S


def test_parked_in_p_and_ignition_off_keep_full_pace(tmp_path):
  job, clock, where = make_job(tmp_path, [(2000, 50.0)], state=R.PARKED)
  clock.t += 2.0
  job.checkpoint()
  assert clock.slept == [] and status(tmp_path)["pace"] == "full"
  where[0] = R.DRIVING                             # drives off: the same run goes on, gently
  clock.t += 2.0
  job.checkpoint()
  assert clock.slept == [2.0]
  where[0] = R.OFFROAD
  clock.t += 2.0
  job.checkpoint()
  assert clock.slept == [2.0] and status(tmp_path)["drive_state"] == "offroad"


def test_ignition_on_waits_while_the_comma_is_hot(tmp_path):
  job, clock, _ = make_job(tmp_path, [(2000, 80.0), (2000, 80.0), (2000, 50.0)], state=R.PARKED)
  job.update(step="reading", progress=30)
  job.checkpoint()
  assert clock.slept == [R.GENTLE_WAIT_S, R.GENTLE_WAIT_S]
  assert status(tmp_path)["step"] == "reading" and status(tmp_path)["progress"] == 30   # back to its step after waiting


@pytest.mark.parametrize("state", [R.PARKED, R.DRIVING])
def test_ignition_on_stops_at_once_when_memory_is_tight(tmp_path, state):
  # waiting would keep what the run has read while the comma is short of memory (lowMemory, 2026-12-12)
  job, clock, _ = make_job(tmp_path, [(R.GENTLE_MIN_AVAILABLE_MB - 1, 50.0), (2000, 50.0)], state=state)
  clock.t += 20.0                                  # 20 s of work: driving would rest that long first
  with pytest.raises(InterruptedError, match="busy"):
    job.checkpoint()
  assert clock.slept == []                         # stops before resting or waiting


def test_driving_reads_the_ignition_again_after_resting(tmp_path):
  # the ignition goes off during the rest: offroad does not look at memory, so a short reading must not stop it
  job, clock, where = make_job(tmp_path, [(2000, 50.0), (R.GENTLE_MIN_AVAILABLE_MB - 1, 50.0)])
  real_sleep = clock.sleep
  def sleep_and_park(s):
    real_sleep(s)
    where[0] = R.OFFROAD
  job.sleep = sleep_and_park
  clock.t += 5.0
  job.checkpoint()                                 # no busy
  assert clock.slept == [5.0] and status(tmp_path)["drive_state"] == "offroad"


def test_ignition_off_does_not_wait_for_memory(tmp_path):
  job, clock, _ = make_job(tmp_path, [(500, 90.0)], state=R.OFFROAD)
  job.checkpoint()
  assert clock.slept == []


def test_gives_up_when_it_stays_hot(tmp_path):
  job, clock, _ = make_job(tmp_path, [(2000, 80.0)])
  with pytest.raises(InterruptedError, match="busy"):
    job.checkpoint()
  assert clock.t > R.GENTLE_GIVE_UP_S


def test_drive_state_from_ignition_and_gear(monkeypatch):
  import sys
  import types
  msgs = []
  fake = types.ModuleType("openpilot.cereal.messaging")
  fake.sub_sock = lambda name, conflate=False: object()
  fake.recv_one_or_none = lambda sock: msgs.pop(0) if msgs else None
  monkeypatch.setitem(sys.modules, "openpilot.cereal.messaging", fake)
  import openpilot.cereal as cereal_pkg
  monkeypatch.setattr(cereal_pkg, "messaging", fake, raising=False)
  flags = {"IsOnroad": False}
  params = types.SimpleNamespace(get=lambda k: flags[k])
  state = R.make_drive_state(params)
  assert state() == R.OFFROAD
  flags["IsOnroad"] = None                         # unreadable: not taken as offroad
  assert state() == R.DRIVING
  flags["IsOnroad"] = True
  assert state() == R.DRIVING                      # no carState yet
  import time
  cs = lambda gear, still: types.SimpleNamespace(valid=True, logMonoTime=int(time.monotonic() * 1e9),
                                                 carState=types.SimpleNamespace(gearShifter=gear, standstill=still))
  msgs.append(cs("park", True))
  assert state() == R.PARKED
  assert state() == R.PARKED                       # the latest message still counts
  msgs.append(cs("drive", False))
  assert state() == R.DRIVING
  msgs.append(cs("park", False))                   # P but still rolling
  assert state() == R.DRIVING


def test_while_driving_the_route_being_recorded_is_left_out(tmp_path, monkeypatch):
  for name in ("00000251--ec2aec2b03--0", "00000252--3d51466b37--0", "00000253--121bd0b631--0"):
    (tmp_path / name).mkdir()
  monkeypatch.setattr("openpilot.selfdrive.carrot.tuning_advice.extract.qlog_lateral_seconds", lambda p: 600.0)
  for name in ("00000252--3d51466b37--0", "00000253--121bd0b631--0"):
    (tmp_path / name / "qlog.zst").write_bytes(b"")
  job = R.Job(str(tmp_path), lambda: False)
  assert R.pick_route(str(tmp_path), job, None)[0] == "00000253--121bd0b631"
  route, segs, newest = R.pick_route(str(tmp_path), job, None, exclude_current=True)
  assert (route, segs, newest) == ("00000252--3d51466b37", [0], "00000252--3d51466b37")


def test_one_runner_at_a_time(tmp_path, monkeypatch):
  import os
  monkeypatch.setattr(R, "is_runner", lambda pid: pid == os.getpid())
  assert R.lock_holder(str(tmp_path)) is None and not R.lock_held(str(tmp_path))
  fd = R.acquire_lock(str(tmp_path))
  assert fd is not None
  assert R.lock_held(str(tmp_path)) and R.lock_holder(str(tmp_path)) == os.getpid()
  assert R.acquire_lock(str(tmp_path), attempts=2) is None     # a second runner gives up after its retries
  os.close(fd)
  assert R.lock_holder(str(tmp_path)) is None and not R.lock_held(str(tmp_path))


def test_a_status_check_does_not_stop_a_runner_from_starting(tmp_path):
  import fcntl
  import os
  import threading
  path = tmp_path / R.LOCK_NAME
  path.write_text("")
  fd = os.open(path, os.O_RDONLY)
  fcntl.flock(fd, fcntl.LOCK_SH)                   # a status check holding the lock shared for a moment
  threading.Timer(0.12, lambda: (fcntl.flock(fd, fcntl.LOCK_UN), os.close(fd))).start()
  got = R.acquire_lock(str(tmp_path))
  assert got is not None
  os.close(got)


def test_a_stale_or_invalid_park_message_is_not_parked(monkeypatch):
  import sys
  import time
  import types
  msgs = []
  fake = types.ModuleType("openpilot.cereal.messaging")
  fake.sub_sock = lambda name, conflate=False: object()
  fake.recv_one_or_none = lambda sock: msgs.pop(0) if msgs else None
  monkeypatch.setitem(sys.modules, "openpilot.cereal.messaging", fake)
  import openpilot.cereal as cereal_pkg
  monkeypatch.setattr(cereal_pkg, "messaging", fake, raising=False)
  state = R.make_drive_state(types.SimpleNamespace(get=lambda k: True))
  def park(age, valid=True):
    return types.SimpleNamespace(valid=valid, logMonoTime=int((time.monotonic() - age) * 1e9),
                                 carState=types.SimpleNamespace(gearShifter="park", standstill=True))
  msgs.append(park(90.0))                          # read now, but written 90 s ago
  assert state() == R.DRIVING
  msgs.append(park(0.0, valid=False))
  assert state() == R.DRIVING
  msgs.append(park(0.0))
  assert state() == R.PARKED


def test_memory_for_the_next_step_is_checked_before_it_is_taken(tmp_path):
  job, clock, _ = make_job(tmp_path, [(900, 50.0)], state=R.PARKED)
  job.checkpoint(need_mb=250)                      # 900 >= 600 + 250: goes on
  assert clock.slept == []
  job, clock, _ = make_job(tmp_path, [(700, 50.0)], state=R.PARKED)
  with pytest.raises(InterruptedError, match="busy"):
    job.checkpoint(need_mb=250)                    # 700 < 600 + 250: stops before taking it


def test_checks_are_spaced_but_the_rest_matches_the_work(tmp_path):
  job, clock, _ = make_job(tmp_path, [(2000, 50.0)])
  job.checkpoint()                                 # first check always runs
  clock.t += 0.1
  job.checkpoint()                                 # too soon: nothing
  assert clock.slept == []
  clock.t += 0.3                                   # 0.4 s of work since the last check
  job.checkpoint()
  assert clock.slept == [pytest.approx(0.4)]


def test_settings_changed_mid_drive_come_from_the_history_and_the_later_part_is_used(tmp_path):
  import json as _json
  from types import SimpleNamespace
  start = 1795490331.0
  lines = [
    {"ts": start - 100, "name": "LateralTorqueKiV", "prev": 60, "next": 70},          # before the drive
    {"ts": start + 200, "name": "LateralTorqueKiV", "prev": 70, "next": 60},          # 12:22-ish, during
    {"ts": start + 205, "name": "LateralTorqueKiV", "prev": 60, "next": 50},
    {"ts": start + 210, "name": "CameraOffset", "prev": 0, "next": 5},                # not a tuning value
    {"ts": start + 9000, "name": "LateralAccelLimit", "prev": 35, "next": 40},        # after the drive
  ]
  (tmp_path / R.PARAM_CHANGES_NAME).write_text("\n".join(_json.dumps(x) for x in lines) + "\nnot json\nnull\n[]\n7\n")
  keys = {"LateralTorqueKiV", "LateralAccelLimit"}
  changes = R.tuning_changes(str(tmp_path), start, start + 1320, keys)
  assert [(c["prev"], c["next"]) for c in changes] == [(70, 60), (60, 50)]
  drive = SimpleNamespace(wall_start=start, segments=[SimpleNamespace(number=n) for n in range(22)])
  tuning = {"LateralTorqueKiV": "70", "LateralAccelLimit": "35"}
  segs, after, note = R.settled_part(drive, tuning, changes, lambda parts: len(parts) * 0.5)
  assert [s.number for s in segs] == list(range(4, 22))     # segment 4 starts after the last change (start + 205)
  assert after["LateralTorqueKiV"] == "50" and note["used"] == "after"
  segs, before, note = R.settled_part(drive, tuning, changes, lambda parts: 3.0 if parts[0].number == 0 else 1.0)
  assert [s.number for s in segs] == [0, 1, 2] and before["LateralTorqueKiV"] == "70" and note["used"] == "before"
  segs, _, note = R.settled_part(drive, tuning, [], lambda parts: 10.0)
  assert len(segs) == 22 and note is None



def test_the_replay_runs_with_the_values_of_the_part_analysed(tmp_path, monkeypatch):
  """analyse(): after a mid-drive change the simulator gets the changed value, not the initData one."""
  import json as _json
  import numpy as np
  from openpilot.selfdrive.carrot.tuning_advice import extract
  start = 1795490331.0
  (tmp_path / R.PARAM_CHANGES_NAME).write_text(_json.dumps({"ts": start + 200, "name": "LateralTorqueKiV", "prev": 70, "next": 50}) + "\n")
  segs = []
  for n in range(10):
    a = np.zeros((6000, len(extract.COLS)))
    a[:, extract.C["v"]] = 20.0
    a[:, extract.C["latActive"]] = 1
    segs.append(extract.Segment("r", n, a, []))
  drive = extract.Drive("r", segs, {"LateralTorqueKiV": b"70", "LateralTorqueCustom": b"1"}, b"cp", "X", start)
  monkeypatch.setattr(extract, "list_routes", lambda root: {"r": list(range(10))})
  monkeypatch.setattr(extract, "load_drive", lambda *a, **k: drive)
  seen = {}

  def fake_simulate(d, settings, job):
    seen["params"], seen["settings"], seen["segments"] = dict(d.params), dict(settings), [s.number for s in d.segments]
    return None, {"error": "plant"}
  monkeypatch.setattr(R, "simulate", fake_simulate)
  R.analyse(str(tmp_path), str(tmp_path), "r", lambda: R.OFFROAD)
  assert seen["params"]["LateralTorqueKiV"] == b"50" and seen["settings"]["LateralTorqueKiV"] == 50
  assert seen["segments"] == list(range(4, 10))



def test_learned_steer_ratio_and_delay_beside_the_settings():
  import numpy as np
  from types import SimpleNamespace
  from openpilot.selfdrive.carrot.tuning_advice import advise, extract
  a = np.zeros((6000, len(extract.COLS)))
  a[:, extract.C["latActive"]] = 1
  a[:, extract.C["v"]] = 20.0
  a[:, extract.C["sR"]] = 18.0
  a[:, extract.C["latDelay"]] = 0.42
  segs = [SimpleNamespace(a=a)]
  custom = advise.drive_settings({"CustomSR": "161", "SteerRatioRate": "87", "SteerActuatorDelay": "30"})
  out = R.learned_values(segs, custom, parity=True)
  sr = out["steer_ratio"]
  assert (sr["learned"], sr["used"], sr["param"], sr["now"], sr["match"]) == (18.0, 16.1, "CustomSR", 161, 180)
  assert sr["check"] and sr["diff_pct"] == -10.6
  assert out["lat_delay"] == {"learned": 0.42, "setting": 0.3, "uses_learned": True}
  learned = advise.drive_settings({"CustomSR": "0", "SteerRatioRate": "100"})
  sr = R.learned_values(segs, learned, parity=None)["steer_ratio"]
  assert (sr["used"], sr["param"], sr["now"], sr["match"], sr["check"]) == (18.0, "SteerRatioRate", 100, 100, False)
  assert R.learned_values([SimpleNamespace(a=a[:500])], custom, None) == {}          # too little to say


def test_a_gm_torque_limit_set_back_to_0_mid_drive_keeps_its_last_value(tmp_path):
  from types import SimpleNamespace
  start = 1795490331.0
  drive = SimpleNamespace(wall_start=start, segments=[SimpleNamespace(number=n) for n in range(10)])
  tuning = {"CustomSteerDeltaUp": "0", "CustomSteerMax": "150", "LateralTorqueKiV": "70"}
  changes = [{"name": "CustomSteerDeltaUp", "prev": 0, "next": 12, "at": start + 30},
             {"name": "CustomSteerDeltaUp", "prev": 12, "next": 0, "at": start + 100},     # the car controller keeps 12
             {"name": "CustomSteerMax", "prev": 150, "next": 300, "at": start + 110}]
  segs, after, note = R.settled_part(drive, tuning, changes, lambda parts: len(parts))
  assert after["CustomSteerDeltaUp"] == "12" and after["CustomSteerMax"] == "300"
  assert changes[1]["effective"] == 12 and "effective" not in changes[0]
  assert [s.number for s in segs] == list(range(2, 10)) and note["used"] == "after"


def test_a_max_torque_change_mid_drive_is_seen(tmp_path):
  import json as _json
  from openpilot.selfdrive.carrot.tuning_advice import advise
  start = 1795490331.0
  (tmp_path / R.PARAM_CHANGES_NAME).write_text(_json.dumps({"ts": start + 50, "name": "CustomSteerMax", "prev": 150, "next": 300}) + "\n")
  changes = R.tuning_changes(str(tmp_path), start, start + 600, set(advise.drive_settings({})))
  assert [c["name"] for c in changes] == ["CustomSteerMax"]



def test_a_positive_torque_limit_too_short_to_be_read_is_not_assumed(tmp_path):
  from types import SimpleNamespace
  start = 1795490331.0
  drive = SimpleNamespace(wall_start=start, segments=[SimpleNamespace(number=n) for n in range(10)])
  quick = [{"name": "CustomSteerDeltaUp", "prev": 0, "next": 12, "at": start + 200.1},
           {"name": "CustomSteerDeltaUp", "prev": 12, "next": 0, "at": start + 200.2}]   # back within one 0.5 s read
  segs, _, note = R.settled_part(drive, {"CustomSteerDeltaUp": "0"}, quick, lambda parts: len(parts))
  assert note["unsure"] and note["used"] == "before" and [s.number for s in segs] == [0, 1, 2]
  assert "effective" not in quick[1]
  slow = [dict(quick[0]), dict(quick[1], at=start + 205.0)]
  segs, after, note = R.settled_part(drive, {"CustomSteerDeltaUp": "0"}, slow, lambda parts: len(parts))
  assert not note["unsure"] and note["used"] == "after" and after["CustomSteerDeltaUp"] == "12"
  from_start = [{"name": "CustomSteerDeltaUp", "prev": 12, "next": 0, "at": start + 0.5}]      # 12 since the start
  _, after, note = R.settled_part(drive, {"CustomSteerDeltaUp": "12"}, from_start, lambda parts: len(parts))
  assert note["unsure"] and note["used"] == "none"     # only 0.5 s into the drive: a read may not have happened


def test_the_traverse_curve_switch_mid_drive_splits_only_traverse_drives(tmp_path):
  """TraverseCurveSmooth switches the Traverse controller (latcontrol_torque): switched while driving, the analysed part
  and the replay's value follow the switch there, and another car's analysis ignores it (Codex review 2026-12-18)."""
  import json as _json
  from types import SimpleNamespace
  from openpilot.selfdrive.carrot.tuning_advice import advise
  start = 1795490331.0
  (tmp_path / R.PARAM_CHANGES_NAME).write_text(
    _json.dumps({"ts": start + 200, "name": "TraverseCurveSmooth", "prev": True, "next": 0}) + "\n")
  assert "TraverseCurveSmooth" in advise.tracked_settings("CHEVROLET_TRAVERSE")
  assert "TraverseCurveSmooth" not in advise.tracked_settings("CHEVROLET_BOLT_EUV")
  assert advise.tracked_settings("CHEVROLET_BOLT_EUV") | {"TraverseCurveSmooth", "TraverseLowSpeedSmooth"} == \
    set(advise.SETTING_DEFAULTS)
  assert R.tuning_changes(str(tmp_path), start, start + 600, advise.tracked_settings("CHEVROLET_BOLT_EUV")) == []
  changes = R.tuning_changes(str(tmp_path), start, start + 600, advise.tracked_settings("CHEVROLET_TRAVERSE"))
  assert [c["name"] for c in changes] == ["TraverseCurveSmooth"]
  drive = SimpleNamespace(wall_start=start, segments=[SimpleNamespace(number=n) for n in range(10)])
  segs, after, note = R.settled_part(drive, {"TraverseCurveSmooth": "1"}, changes, lambda parts: len(parts))
  assert [s.number for s in segs] == list(range(4, 10)) and note["used"] == "after"
  assert str(after["TraverseCurveSmooth"]).encode() == b"0"      # what analyse() gives the replay's stand-in Params
  assert advise.drive_settings({"TraverseCurveSmooth": "0"})["TraverseCurveSmooth"] == 0
  assert advise.drive_settings({})["TraverseCurveSmooth"] == 1


def test_a_restored_true_false_switch_replays_as_1_0_and_other_cars_drop_it():
  """Codex review round 2: a backup restore logs true/false; another car's results never carry the setting."""
  from types import SimpleNamespace
  from openpilot.selfdrive.carrot.tuning_advice import advise
  start = 1795490331.0
  drive = SimpleNamespace(wall_start=start, segments=[SimpleNamespace(number=n) for n in range(10)])
  for nxt, want in ((True, "1"), (False, "0")):
    changes = [{"name": "TraverseCurveSmooth", "prev": not nxt, "next": nxt, "at": start + 200}]
    _, after, _ = R.settled_part(drive, {"TraverseCurveSmooth": "0" if nxt else "1"}, changes, lambda parts: len(parts))
    assert after["TraverseCurveSmooth"] == want
  assert advise.as_int({"TraverseCurveSmooth": "inf"}, "TraverseCurveSmooth", 1) == 1
  assert "TraverseCurveSmooth" not in advise.car_settings({"TraverseCurveSmooth": "0"}, "CHEVROLET_BOLT_EUV")
  assert advise.car_settings({"TraverseCurveSmooth": "0"}, "CHEVROLET_TRAVERSE")["TraverseCurveSmooth"] == 0
  bolt = [{"route": r, "settings": advise.car_settings({"TraverseCurveSmooth": v}, "CHEVROLET_BOLT_EUV"), "metrics": {}}
          for r, v in (("a", "1"), ("b", "0"))]
  assert advise.change_review(bolt[1], bolt[:1]) is None          # nothing else differs: no comparison over it


def test_the_traverse_low_speed_switch_is_tracked_on_the_traverse_only(tmp_path):
  """TraverseLowSpeedSmooth (default off) splits the analysis like TraverseCurveSmooth, on the Traverse only."""
  import json as _json
  from types import SimpleNamespace
  from openpilot.selfdrive.carrot.tuning_advice import advise
  start = 1795490331.0
  (tmp_path / R.PARAM_CHANGES_NAME).write_text(
    _json.dumps({"ts": start + 200, "name": "TraverseLowSpeedSmooth", "prev": False, "next": 1}) + "\n")
  assert "TraverseLowSpeedSmooth" in advise.tracked_settings("CHEVROLET_TRAVERSE")
  assert "TraverseLowSpeedSmooth" not in advise.tracked_settings("CHEVROLET_BOLT_EUV")
  assert R.tuning_changes(str(tmp_path), start, start + 600, advise.tracked_settings("CHEVROLET_BOLT_EUV")) == []
  changes = R.tuning_changes(str(tmp_path), start, start + 600, advise.tracked_settings("CHEVROLET_TRAVERSE"))
  assert [c["name"] for c in changes] == ["TraverseLowSpeedSmooth"]
  drive = SimpleNamespace(wall_start=start, segments=[SimpleNamespace(number=n) for n in range(10)])
  _, after, note = R.settled_part(drive, {"TraverseLowSpeedSmooth": "0"}, changes, lambda parts: len(parts))
  assert note["used"] == "after" and str(after["TraverseLowSpeedSmooth"]).encode() == b"1"
  assert advise.drive_settings({})["TraverseLowSpeedSmooth"] == 0
  assert "TraverseLowSpeedSmooth" not in advise.car_settings({"TraverseLowSpeedSmooth": "1"}, "CHEVROLET_BOLT_EUV")
  assert advise.car_settings({"TraverseLowSpeedSmooth": "1"}, "CHEVROLET_TRAVERSE")["TraverseLowSpeedSmooth"] == 1


def test_the_turn_exit_switch_is_tracked_on_gm_cars_only(tmp_path):
  """TurnExitDamp (default on, every GM car) splits the analysis like the Traverse switches, on GM cars only."""
  import json as _json
  from openpilot.selfdrive.carrot.tuning_advice import advise
  start = 1795490331.0
  (tmp_path / R.PARAM_CHANGES_NAME).write_text(
    _json.dumps({"ts": start + 200, "name": "TurnExitDamp", "prev": False, "next": 1}) + "\n")
  for gm in ("CHEVROLET_TRAVERSE", "CHEVROLET_BOLT_EUV", "CHEVROLET_MALIBU_ASCM", "GMC_YUKON", "CADILLAC_XT4",
             "BUICK_LACROSSE", "HOLDEN_ASTRA"):
    assert "TurnExitDamp" in advise.tracked_settings(gm)
    changes = R.tuning_changes(str(tmp_path), start, start + 600, advise.tracked_settings(gm))
    assert [c["name"] for c in changes] == ["TurnExitDamp"]
    assert advise.car_settings({"TurnExitDamp": "1"}, gm)["TurnExitDamp"] == 1
  for other in ("HYUNDAI_IONIQ_5", "KIA_EV6", "TOYOTA_RAV4", ""):
    assert "TurnExitDamp" not in advise.tracked_settings(other)
    assert R.tuning_changes(str(tmp_path), start, start + 600, advise.tracked_settings(other)) == []
    assert "TurnExitDamp" not in advise.car_settings({"TurnExitDamp": "1"}, other)
  assert advise.drive_settings({})["TurnExitDamp"] == 0   # missing: a drive from before the switch, which ran without it
