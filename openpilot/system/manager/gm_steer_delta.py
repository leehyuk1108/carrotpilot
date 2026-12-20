"""One-time move of the GM 33 Hz cars' steering torque rate to 20/25 (user request 2026-12-21).

The Traverse has run CustomSteerDeltaUp/Down 20/25 since 2026-12-17 and the user is very happy with the stronger
steering (torque changes twice as fast; in curves below 45 km/h the share of commands held at the rate limit fell from
42-77% to 15-36%). At 10/15 the friends' cars hit that limit as often: the Malibu ASCM in 59% of its curve commands
below 45 km/h (143 segments), the two Bolt EUVs in 55% (36 segments). A Mac replay of the Malibu's 20 slow turn exits
and 12 entries at 20/25: it follows the target 0.6 deg closer turning in, but goes a little further past the target
letting go (0.9 deg more on average, 3 exits instead of 1 more than 10 deg). Not checked in those cars.
So with this update every car with the Traverse's command timing
(FROGPILOT_STEER_TIMING_CAR) moves to 20/25 once: a stored 0 (the car's own value) or the old 10 up / 15 down becomes
20 / 25, each key on its own. A value the driver chose otherwise is kept, and so is anything set after the move,
10/15 included (GmSteerDelta2025Applied stays set). Both stay inside the panda's GM limits (+20 per command within
its 200 per 250 ms check, -25), which the car controller clips to anyway.

Runs from manager_init before any process starts, so the drive's initData already carries the new values. The car is
known from the last start's CarParamsPersistent; without one (a fresh install, a damaged value) it waits for the next
start. Other brands and the 25 Hz GM cars (+5/-7 of their own) are left alone and do not set the flag, so a device
that later drives a 33 Hz GM car still gets the move.
"""
from openpilot.common.swaglog import cloudlog

APPLIED_PARAM = "GmSteerDelta2025Applied"
# (key, the 33 Hz cars' own value that a stored 0 also means, the new value)
MOVES = (("CustomSteerDeltaUp", 10, 20), ("CustomSteerDeltaDown", 15, 25))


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
  if brand != "gm":
    return False
  from opendbc.car.gm.values import FROGPILOT_STEER_TIMING_CAR
  return fingerprint in {str(c) for c in FROGPILOT_STEER_TIMING_CAR}


def apply_gm_steer_delta_update(params) -> dict[str, int]:
  """Move a 33 Hz GM car's default torque rate to 20/25 once. Returns the keys written and their new values."""
  if params.get_bool(APPLIED_PARAM):
    return {}
  if gm_timing_car(params) is not True:
    return {}
  written = {}
  for key, old, new in MOVES:
    try:
      value = params.get(key)
    except Exception:
      value = None
    if type(value) is int and value in (0, old):
      params.put_int(key, new)
      written[key] = new
  params.put_bool(APPLIED_PARAM, True)
  cloudlog.event("gm_steer_delta_update", written=written)
  return written
