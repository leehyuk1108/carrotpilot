"""The HUD's view of the turn lamps the OBD dongle flashes (cluster_obd_turn)."""
import json
import os
import sys
from dataclasses import replace
from pathlib import Path

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))

from cluster_models import SimulatorInput
from cluster_obd_turn import OBD_EDGE_LATE_S, OBD_FLASH_ON_S, OBD_STATUS_MAX_AGE_S, OBD_STATUS_PATH, OBD_STATUS_READ_S, ObdTurnReader, with_obd_turn
from cluster_simulator import ClusterSimulator
from openpilot.selfdrive.carrot import obd_control as oc

OBD_CONTROL_WRITES = oc.STATUS_PATH   # the real path: conftest.py moves it aside during a test


class Clock:
  def __init__(self):
    self.mono = 50.0


def write(path, clock, **status):
  tmp = str(path) + ".tmp"
  with open(tmp, "w") as f:
    json.dump(dict(status, mono=clock.mono), f)
  os.replace(tmp, path)
  st = os.stat(path)
  os.utime(path, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000))   # a new mtime even within one clock tick


def reader(tmp_path):
  c = Clock()
  path = tmp_path / "obd-control.json"
  return ObdTurnReader(str(path), mono=lambda: c.mono), path, c


def test_the_hud_reads_obd_controls_own_status_file():
  assert OBD_STATUS_PATH == OBD_CONTROL_WRITES


def test_a_flashing_side_and_its_phase_are_read(tmp_path):
  r, path, c = reader(tmp_path)
  assert r.read() == (None, False)   # no file: obd_control not running
  write(path, c, turn="left", flash=True)
  c.mono += OBD_STATUS_READ_S
  assert r.read() == ("left", True)
  write(path, c, turn="left", flash=False)
  assert r.read() == ("left", True), "read at most every OBD_STATUS_READ_S"
  c.mono += OBD_STATUS_READ_S
  assert r.read() == ("left", False)
  write(path, c, turn=None, flash=False)
  c.mono += OBD_STATUS_READ_S
  assert r.read() == (None, False)


def test_the_rhythm_is_told_only_while_the_lamps_keep_it(tmp_path):
  r, path, c = reader(tmp_path)
  assert OBD_FLASH_ON_S == oc.BLINK_ON_S and OBD_EDGE_LATE_S == oc.BLINK_OFF_S   # by then the cluster's own flash is as good as over
  look = lambda: (setattr(c, "mono", c.mono + OBD_STATUS_READ_S), r.read(), r.beat)[-1]  # noqa: E731
  on = c.mono
  write(path, c, turn="left", flash=True, beat=on)
  assert look() == on
  c.mono = on + OBD_FLASH_ON_S + OBD_EDGE_LATE_S - 0.06   # the OFF is a little late: still the same rhythm
  assert look() == on
  assert look() is None and look() is None                # the lamps are stuck in this flash (an answer does not come)
  write(path, c, turn="left", flash=False, beat=c.mono + 0.35)
  assert look() == c.mono + 0.35 - OBD_STATUS_READ_S
  c.mono += 0.35 + OBD_EDGE_LATE_S
  assert look() is None                                   # the next flash did not come
  write(path, c, turn="left", flash=True)
  assert look() is None and r.read() == ("left", True)    # an ON the BCM did not confirm
  write(path, c, turn=None, flash=False, beat=c.mono)
  assert look() is None


def test_ready_to_take_the_lever_over(tmp_path):
  r, path, c = reader(tmp_path)
  write(path, c, turn=None, flash=False, armed="right", take=False)
  c.mono += OBD_STATUS_READ_S
  assert r.read() == (None, False) and r.armed and r.take is None   # the dongle is not there: nothing on by itself
  write(path, c, turn=None, flash=False, armed="right", take=True)
  c.mono += OBD_STATUS_READ_S
  assert r.read() == (None, False) and r.armed and r.take == "right"
  c.mono += OBD_STATUS_MAX_AGE_S + 0.1
  assert r.read() == (None, False) and not r.armed and r.take is None
  os.remove(path)
  c.mono += OBD_STATUS_READ_S
  assert r.read() == (None, False) and r.take is None and r.beat is None


def test_a_status_left_from_a_stopped_obd_control_is_ignored(tmp_path):
  r, path, c = reader(tmp_path)
  write(path, c, turn="right", flash=True)
  assert r.read() == ("right", True)
  c.mono += OBD_STATUS_MAX_AGE_S + 0.1
  assert r.read() == (None, False)


def test_a_status_without_the_monotonic_stamp_is_ignored(tmp_path):
  r, path, c = reader(tmp_path)
  path.write_text(json.dumps({"turn": "left", "flash": True, "time": 1.0}))
  assert r.read() == (None, False)


def test_obd_control_stamps_its_status_on_the_monotonic_clock(tmp_path):
  import time
  paths = {k: str(tmp_path / k) for k in ("lit_path", "address_path", "turn_path", "beam_path", "show_path",
                                          "rev_blink_path", "hb_lamp_path")}
  ctl = oc.ObdControl(params=None, connect=None, status_path=str(tmp_path / "s.json"), **paths)
  ctl.state, ctl.turn_side, ctl.flash_lit = "ready", "left", True
  before = time.monotonic()
  ctl._publish()
  status = json.loads((tmp_path / "s.json").read_text())
  assert status["turn"] == "left" and status["flash"] is True and before <= status["mono"] <= time.monotonic()


def test_a_broken_status_file_reads_as_no_flash(tmp_path):
  r, path, c = reader(tmp_path)
  path.write_text("{not json")
  assert r.read() == (None, False)


def test_the_flashing_side_counts_as_that_turn_signal_on():
  state = replace(ClusterSimulator().update(SimulatorInput(), 0.05), left_signal=False, right_signal=False)
  assert with_obd_turn(state, None, False) is state
  left = with_obd_turn(state, "left", True)
  assert left.left_signal and not left.right_signal and left.obd_turn == "left" and left.obd_turn_lit
  assert with_obd_turn(left, None, False).obd_turn is None
