"""One-time clear of the old GM 33 Hz steering torque rate 10/15 (user request 2026-12-21).

Since 2026-12-21 the GM cars on the Traverse's command timing (opendbc FROGPILOT_STEER_TIMING_CAR) step their steering
torque by +20/-25 per command by default (opendbc gm/values.py has the numbers behind it); before, +10/-15. A
CustomSteerDeltaUp/Down of 0 means the car's own steps, so those cars take 20/25 with the update by themselves. Several
of them store the old steps explicitly (the friends' Malibu and both Bolt EUVs log CustomSteerDeltaUp 10 and Down 15),
which would keep them at 10/15. So once, when the last start's CarParamsPersistent is one of those cars, a stored
exactly 10 up or 15 down is cleared to 0, each key on its own. Clearing to 0 rather than writing 20/25 keeps the
device safe to move: on any other car 0 is that car's own steps.

Other values the driver chose (20/25 on the Traverse, 12/18, ...) are kept, and so is anything set after the clear,
10/15 included. GmSteerDelta1015Cleared records it per key (bit 1 Up, bit 2 Down), so a key settled once is never
looked at again even when the other one has to wait. carrot web keeps the flag out of backups and restores
(INTERNAL_SESSION_PARAMS); an older version that does not know the key deletes it at its manager start, so going back
to one and updating again clears an explicit 10/15 once more.

Runs from manager_init after the param defaults are stored and before any process starts, so the drive's initData
carries the new values. Other brands, the 25 Hz GM cars (+5/-7 of their own) and an unknown car (no
CarParamsPersistent yet: a fresh install, a damaged value) do not set the flag, so a later start on a 33 Hz GM car
still clears. A key that cannot be read, or a write that does not read back, leaves its bit unset to try again at the
next start; so does a record that cannot be read (manager has stored its default 0 before this runs, so None is a read
failure, not a fresh device). Never raises: the boot must not stop here.
"""

FLAG_PARAM = "GmSteerDelta1015Cleared"   # INT bits: 1 CustomSteerDeltaUp settled, 2 CustomSteerDeltaDown settled
OLD_STEPS = (("CustomSteerDeltaUp", 10, 1), ("CustomSteerDeltaDown", 15, 2))
ALL_SETTLED = 3


def _log(event: str, **kw) -> None:
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event(event, **kw)
  except Exception:
    pass


def gm_timing_car(params) -> bool | None:
  """Whether the last started car is a GM car on the Traverse's command timing; None when that is not known."""
  try:
    raw = params.get("CarParamsPersistent")
  except Exception:
    return None
  if not raw:
    return None
  try:
    from openpilot.cereal import car
    with car.CarParams.from_bytes(raw) as cp:
      brand, fingerprint = str(cp.brand), str(cp.carFingerprint)
  except Exception:
    return None
  if not brand or not fingerprint:
    return None
  if brand != "gm":
    return False
  from opendbc.car.gm.values import FROGPILOT_STEER_TIMING_CAR
  return fingerprint in {str(c) for c in FROGPILOT_STEER_TIMING_CAR}


def _read(params, key):
  try:
    value = params.get(key)
  except Exception:
    return None
  return value if type(value) is int else None


def clear_old_gm_steer_delta(params) -> dict[str, int]:
  """Clear a stored old 10/15 to 0 once per key on a 33 Hz GM car. Returns the keys cleared (and read back as 0)."""
  try:
    settled = _read(params, FLAG_PARAM)
    if settled is None or settled & ALL_SETTLED == ALL_SETTLED or gm_timing_car(params) is not True:
      return {}
    cleared, before = {}, settled
    for key, old, bit in OLD_STEPS:
      if settled & bit:
        continue
      value = _read(params, key)
      if value is None:
        continue
      if value == old:
        try:
          params.put_int(key, 0)
        except Exception:
          pass
        if _read(params, key) != 0:
          continue
        cleared[key] = 0
      settled |= bit
    if settled != before:
      params.put_int(FLAG_PARAM, settled)
    _log("gm_steer_delta_1015_cleared", cleared=sorted(cleared), settled=settled, stored=_read(params, FLAG_PARAM))
    return cleared
  except Exception:
    _log("gm_steer_delta_1015_failed")
    return {}
