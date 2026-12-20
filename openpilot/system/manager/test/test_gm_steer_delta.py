"""The one-time clear of a stored old GM 10/15 (gm_steer_delta.py, user request 2026-12-21): the 33 Hz cars step
+20/-25 by default now, so an explicit 10/15 goes back to 0 (the car's own steps) once."""
import ast
import re
from pathlib import Path

import pytest

from openpilot.cereal import car
from openpilot.system.manager import gm_steer_delta as g

ROOT = Path(__file__).resolve().parents[3]
UP, DOWN, FLAG = "CustomSteerDeltaUp", "CustomSteerDeltaDown", g.FLAG_PARAM


class FakeParams:
  """put_int fails for the keys in fail_put; stuck keys keep their value whatever is written."""
  def __init__(self, values, fail_put=(), stuck=()):
    self.values = dict(values)
    self.fail_put, self.stuck = set(fail_put), set(stuck)
    self.writes = []

  def get(self, key):
    value = self.values.get(key)
    if isinstance(value, Exception):
      raise value
    return value

  def put_int(self, key, value):
    assert type(value) is int
    self.writes.append((key, value))
    if key in self.fail_put:
      raise OSError("write")
    if key not in self.stuck:
      self.values[key] = value



def car_params(brand, fingerprint):
  return car.CarParams.new_message(brand=brand, carFingerprint=fingerprint).to_bytes()


def stored(fingerprint="CHEVROLET_MALIBU_ASCM", brand="gm", up=10, down=15, **kw):
  extra = {k: v for k, v in kw.items() if k not in ("fail_put", "stuck")}
  return FakeParams({"CarParamsPersistent": car_params(brand, fingerprint), UP: up, DOWN: down, FLAG: 0, **extra},
                    kw.get("fail_put", ()), kw.get("stuck", ()))


def manager_init_source():
  src = (ROOT / "system/manager/manager.py").read_text()
  fn = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == "manager_init")
  return ast.get_source_segment(src, fn)


def test_registered_and_run_once_per_boot_before_the_processes():
  keys = (ROOT / "common/params_keys.h").read_text()
  assert re.search(r'\{"GmSteerDelta1015Cleared", \{PERSISTENT, INT, "0"\}\}', keys)
  body = manager_init_source()
  # after the defaults are stored (an unset rate reads 0, not None) and inside manager_init's own guard
  assert body.index("params.put(k, default_value)") < body.index("clear_old_gm_steer_delta(params)")
  guarded = body[body.index("try:\n    from openpilot.system.manager.gm_steer_delta"):]
  assert guarded.index("clear_old_gm_steer_delta(params)") < guarded.index("except Exception:\n    pass")
  assert "gm_steer_delta" not in (ROOT / "system/manager/manager.py").read_text().split("\ndef ")[0]   # no top-level import


def test_carrot_web_keeps_the_flag_out_of_backups_and_restores():
  src = (ROOT / "selfdrive/carrot/server/services/params.py").read_text()
  internal = src.split("INTERNAL_SESSION_PARAMS = frozenset(", 1)[1].split("})", 1)[0]
  assert f'"{FLAG}"' in internal


@pytest.mark.parametrize("fingerprint", ["CHEVROLET_TRAVERSE", "CHEVROLET_MALIBU_ASCM", "CHEVROLET_BOLT_EUV",
                                         "CHEVROLET_BOLT_ACC_PEDAL", "CHEVROLET_TRAILBLAZER", "CHEVROLET_MALIBU",
                                         "CHEVROLET_VOLT_2019"])
def test_the_33_hz_gm_cars_clear_the_old_10_15_once(fingerprint):
  p = stored(fingerprint)
  assert g.clear_old_gm_steer_delta(p) == {UP: 0, DOWN: 0}
  assert (p.values[UP], p.values[DOWN], p.values[FLAG]) == (0, 0, 3)
  # the driver sets 10/15 again afterwards: kept
  p.values.update({UP: 10, DOWN: 15})
  p.writes.clear()
  assert g.clear_old_gm_steer_delta(p) == {} and p.writes == []


@pytest.mark.parametrize("up, down, want", [
  (20, 25, {}),                    # the Traverse, set by hand on 12/17: kept
  (0, 0, {}),                      # already the car's own steps, 20/25 now
  (12, 18, {}),                    # the driver's own values
  (10, 25, {UP: 0}),               # each key on its own
  (12, 15, {DOWN: 0}),
  (15, 10, {}),                    # the old steps on the wrong keys are not the old default
  (6, 8, {}),
])
def test_only_exactly_the_old_steps_clear(up, down, want):
  p = stored(up=up, down=down)
  assert g.clear_old_gm_steer_delta(p) == want
  assert p.values[FLAG] == 3
  assert (p.values[UP], p.values[DOWN]) == (want.get(UP, up), want.get(DOWN, down))
  assert [w for w in p.writes if w[0] != FLAG] == [(k, 0) for k in (UP, DOWN) if k in want]


@pytest.mark.parametrize("brand, fingerprint", [("gm", "CHEVROLET_VOLT"), ("gm", "CADILLAC_ESCALADE_ESV"),
                                                ("gm", "GMC_ACADIA"), ("hyundai", "HYUNDAI_IONIQ_5"),
                                                ("toyota", "TOYOTA_RAV4"), ("gm", "MOCK"), ("", "CHEVROLET_TRAVERSE"),
                                                ("gm", "")])
def test_other_cars_are_left_alone_and_keep_waiting(brand, fingerprint):
  """The 25 Hz GM cars keep their +5/-7 and other brands their values; the flag stays unset for a later GM car."""
  p = stored(fingerprint, brand=brand)
  assert g.clear_old_gm_steer_delta(p) == {} and p.writes == []


@pytest.mark.parametrize("cp", [None, b"", b"\x00garbage", OSError("read")])
def test_an_unknown_car_waits_for_the_next_start(cp):
  p = stored()
  p.values["CarParamsPersistent"] = cp
  assert g.clear_old_gm_steer_delta(p) == {} and p.writes == []
  p.values["CarParamsPersistent"] = car_params("gm", "CHEVROLET_BOLT_EUV")    # the first drive has run
  assert g.clear_old_gm_steer_delta(p) == {UP: 0, DOWN: 0}


def test_already_cleared_does_nothing():
  p = stored(**{FLAG: 3})
  assert g.clear_old_gm_steer_delta(p) == {} and p.writes == []


@pytest.mark.parametrize("bad", [None, OSError("read"), "10", 10.0])
def test_an_unreadable_key_leaves_it_and_tries_again(bad):
  p = stored(up=bad)
  assert g.clear_old_gm_steer_delta(p) == {DOWN: 0}
  assert p.values[FLAG] == 2 and p.values[UP] is bad
  p.values[UP] = 10   # readable at the next start
  assert g.clear_old_gm_steer_delta(p) == {UP: 0} and p.values[FLAG] == 3


@pytest.mark.parametrize("how", ["fail_put", "stuck"])
def test_a_write_that_does_not_read_back_leaves_the_flag_unset(how):
  """Codex review 2026-12-21: Params drops a write error, so the value is read back before the flag goes on."""
  p = stored(**{how: (UP,)})
  assert g.clear_old_gm_steer_delta(p) == {DOWN: 0}
  assert (p.values[UP], p.values[DOWN], p.values[FLAG]) == (10, 0, 2)
  setattr(p, how, set())
  assert g.clear_old_gm_steer_delta(p) == {UP: 0} and p.values[FLAG] == 3


def test_a_key_settled_once_is_left_alone_while_the_other_waits():
  """Codex review 2 (2026-12-21): Down cleared, Up's write failed; the driver puts Down back to 15 before the retry."""
  p = stored(fail_put=(UP,))
  assert g.clear_old_gm_steer_delta(p) == {DOWN: 0}
  p.fail_put.clear()
  p.values[DOWN] = 15
  assert g.clear_old_gm_steer_delta(p) == {UP: 0}
  assert (p.values[UP], p.values[DOWN], p.values[FLAG]) == (0, 15, 3)


@pytest.mark.parametrize("record", [None, OSError("read"), True])
def test_an_unreadable_record_clears_nothing(record):
  """Codex review 2: manager stores the record's default 0 first, so an unreadable one is not a fresh device."""
  p = stored(**{FLAG: record})
  assert g.clear_old_gm_steer_delta(p) == {} and p.writes == []


def test_a_flag_that_does_not_stick_is_harmless():
  p = stored(stuck=(FLAG,))
  assert g.clear_old_gm_steer_delta(p) == {UP: 0, DOWN: 0}
  assert p.values[FLAG] == 0
  p.writes.clear()
  assert g.clear_old_gm_steer_delta(p) == {} and [w for w in p.writes if w[0] != FLAG] == []   # 0/0 stays 0/0


def test_never_raises(monkeypatch):
  class Broken(FakeParams):
    def get(self, key):
      raise RuntimeError("params")
  assert g.clear_old_gm_steer_delta(Broken({})) == {}

  class BrokenWrite(FakeParams):
    def put_int(self, key, value):
      if key == FLAG:
        raise RuntimeError("params")
      super().put_int(key, value)
  q = stored()
  q.__class__ = BrokenWrite
  assert g.clear_old_gm_steer_delta(q) == {}   # the record failed: reported as nothing settled, tried again next start

  def boom(*a, **k):
    raise OSError("log ipc")
  import openpilot.common.swaglog as swaglog
  monkeypatch.setattr(swaglog.cloudlog, "event", boom)
  p = stored()
  assert g.clear_old_gm_steer_delta(p) == {UP: 0, DOWN: 0} and p.values[FLAG] == 3


def test_cleared_cars_take_20_25_and_other_cars_their_own_steps():
  """0 after the clear is the car's own steps: +20/-25 on every 33 Hz car (inside the panda's limits at that rate),
  +5/-7 on the 25 Hz GM cars, so a device moved to another car does not carry 20/25 over."""
  from types import SimpleNamespace as NS
  from opendbc.car.gm.values import CAR, CarControllerParams, FROGPILOT_STEER_TIMING_CAR
  for c in CAR:
    p = CarControllerParams(NS(carFingerprint=c))
    if c in FROGPILOT_STEER_TIMING_CAR:
      assert (p.STEER_STEP, p.STEER_DELTA_UP, p.STEER_DELTA_DOWN) == (3, 20, 25)
      assert p.STEER_DELTA_UP <= p.max_custom_steer_delta_up() and p.STEER_DELTA_DOWN <= p.PANDA_MAX_RATE_DOWN
    else:
      assert (p.STEER_STEP, p.STEER_DELTA_UP, p.STEER_DELTA_DOWN) == (4, 5, 7)
