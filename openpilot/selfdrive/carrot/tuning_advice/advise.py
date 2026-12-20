"""Last-drive tuning advice, step 4: one recommended change (or "keep") from the drive's own metrics and the replay.

Rules (Traverse tuning of 2026-11-23/24):
- One change at a time, then a real drive to check it before the next.
- The replay compares settings on the same curves; it decides the lateral accel limit, the integrator and the
  torque-limit P filter. P is never recommended from the replay alone: its replay result is shown for reference, and
  a P change is judged by the next drive (change review below).
- Not enough steering in curves -> no recommendation.
"""
from __future__ import annotations

import numpy as np

# (param, step, low, high); LatTorqueLimitPFilter toggles between off and the recommended 30 (0.3 s). The GM torque rate
# limits step from the value in effect (a 0 setting means the car's own) and stay inside the panda's limits.
CANDIDATES = (
  ("LateralAccelLimit", +5, 30, 90),
  ("LateralAccelLimit", -5, 30, 90),
  ("LatJerkMax", +10, 20, 100),
  ("LatJerkMax", -10, 20, 100),
  ("LateralTorqueKiV", +20, 0, 200),
  ("LateralTorqueKiV", -20, 0, 200),
  ("LateralTorqueKf", +10, 0, 200),
  ("LateralTorqueKf", -10, 0, 200),
  ("LatTorqueLimitPFilter", 0, 0, 60),
  ("CustomSteerDeltaUp", +2, 1, 50),
  ("CustomSteerDeltaUp", -2, 1, 50),
  ("CustomSteerDeltaDown", +3, 1, 50),
  ("CustomSteerDeltaDown", -3, 1, 50),
  ("LateralTorqueKpV", +10, 0, 200),
  ("LateralTorqueKpV", -10, 0, 200),
  ("LateralTorqueKd", +10, 0, 10000),
)
# shown for reference only: P is judged from real drives; the replay has no sensor noise, which is what D reacts to
REFERENCE_ONLY = frozenset({"LateralTorqueKpV", "LateralTorqueKd"})
# used only with LateralTorqueCustom on
CUSTOM_ONLY = frozenset({"LateralTorqueKpV", "LateralTorqueKiV", "LateralTorqueKf", "LateralTorqueKd"})
DELTA_KEYS = ("CustomSteerDeltaUp", "CustomSteerDeltaDown")
P_FILTER_ON = 30

MIN_LAT_MINUTES = 3.0
MIN_CURVE_WINDOWS = 3
# a change must move the car at least this much in the curves to be worth a drive
MIN_OUTWARD_GAIN_CM = 3.0
MIN_ERR_GAIN_PCT = 8.0
# and must not make these worse
MAX_JIT_RISE_PCT = 10.0
MAX_STRAIGHT_ERR_RISE_PCT = 5.0
MAX_SAT_RISE_PP = 1.0


def as_int(values: dict, key: str, default: int) -> int:
  try:
    return int(float(values.get(key, default)))
  except (TypeError, ValueError, OverflowError):
    return default


SETTING_DEFAULTS = {   # carrot_settings.json defaults
  "LateralTorqueCustom": 0, "LateralTorqueKpV": 100, "LateralTorqueKiV": 10, "LateralTorqueKf": 100, "LateralTorqueKd": 0,
  "LateralAccelLimit": 30, "LatJerkMax": 50, "LatTorqueLimitPFilter": 0, "CustomSteerDeltaUp": 0, "CustomSteerDeltaDown": 0,
  "CustomSR": 0, "SteerRatioRate": 100, "SteerActuatorDelay": 30,
  "CustomSteerMax": 0,   # never suggested, but it changes the replay's torque scale, so a change mid-drive must be seen
  "TraverseCurveSmooth": 1,   # never suggested; switches the Traverse controller's fast-curve changes (latcontrol_torque)
  "TraverseLowSpeedSmooth": 0,   # never suggested; the same changes in the Traverse's tight turns below 30 km/h
  # never suggested; wheel-rate damping out of slow turns (GM cars). On by default, but a drive whose params lack it is
  # from before 2026-12-21 and ran without it, as the replay reads a missing value
  "TurnExitDamp": 0,
}
# settings that change the replay only on these cars: a change of one of them mid-drive on another car is not a reason
# to cut the analysed part
CAR_ONLY_SETTINGS = {"TraverseCurveSmooth": ("CHEVROLET_TRAVERSE",), "TraverseLowSpeedSmooth": ("CHEVROLET_TRAVERSE",)}
# the same for a whole brand, by fingerprint prefix (every GM fingerprint starts with one of these; the controls test
# checks it against opendbc's GM car list)
GM_FINGERPRINT_PREFIXES = ("CHEVROLET_", "GMC_", "BUICK_", "CADILLAC_", "HOLDEN_")
BRAND_ONLY_SETTINGS = {"TurnExitDamp": GM_FINGERPRINT_PREFIXES}


def tracked_settings(fingerprint: str) -> set[str]:
  """Settings whose change mid-drive splits the analysis for this car."""
  return {k for k in SETTING_DEFAULTS if fingerprint in CAR_ONLY_SETTINGS.get(k, (fingerprint,))
          and fingerprint.startswith(BRAND_ONLY_SETTINGS.get(k, ("",)))}


def drive_settings(tuning: dict[str, str]) -> dict[str, int]:
  return {key: as_int(tuning, key, default) for key, default in SETTING_DEFAULTS.items()}


def car_settings(tuning: dict[str, str], fingerprint: str) -> dict[str, int]:
  """drive_settings without the ones that do nothing on this car (the Traverse switches off the Traverse, the GM
  ones off GM cars)."""
  keep = tracked_settings(fingerprint)
  return {k: v for k, v in drive_settings(tuning).items() if k in keep}


def lal_value(setting: int) -> float:
  return setting / 10.0 if 30 <= setting <= 90 else 3.0


def jerk_value(setting: int) -> float:
  return setting / 10.0 if 20 <= setting <= 100 else 5.0


def candidate_list(settings: dict[str, int], p_filter_available: bool, torque_limits: dict | None = None) -> list[tuple[str, int, int]]:
  """(param, from, to) for each one-step change that stays inside the setting's range. torque_limits (GM): the car's
  own CustomSteerDeltaUp/Down values and their panda maxima, {key: (car default, max)}; without it they are skipped."""
  out = []
  for key, step, lo, hi in CANDIDATES:
    if key in CUSTOM_ONLY and settings.get("LateralTorqueCustom", 0) <= 0:
      continue
    cur = settings.get(key, SETTING_DEFAULTS[key])
    if key == "LatTorqueLimitPFilter":
      if p_filter_available:
        out.append((key, cur, 0 if cur > 0 else P_FILTER_ON))
      continue
    if key in DELTA_KEYS:
      if not torque_limits or key not in torque_limits:
        continue
      default, top = torque_limits[key]
      in_effect = min(cur, top) if cur > 0 else default
      new = in_effect + step
      if lo <= new <= min(hi, top) and new != in_effect:
        out.append((key, cur, new))
      continue
    new = cur + step
    if lo <= new <= hi and lo <= cur <= hi:
      out.append((key, cur, new))
  return out


NOISE_FRICTION_SCALE = 1.1   # the noise run: the plant's play band 10 % wider, same setting


def _classify(change, tol):
  if change is None:
    return 0
  return -1 if change < -tol else (1 if change > tol else 0)


def aggregate(per_window: list[dict]) -> dict:
  """per_window: {"kind", "ref", "noise", "cand": {label: metrics}} -> {label: summary vs the drive's setting}.

  A curve replay can flip on a tiny difference (torque at the limit lets go or not), so each window also runs the
  drive's own setting with a 10 % wider play band ("noise"). A change counts in a window only where it moves the result
  by more than twice that, and a recommendation needs most windows to agree (judge())."""
  bends = [w for w in per_window if w["kind"] in ("curve", "turn")]
  straight = [w for w in per_window if w["kind"] == "straight"]
  labels = sorted({lab for w in per_window for lab in w["cand"]})

  def rel(a, b):
    return None if a is None or b is None or b <= 1e-9 else (a - b) / b

  def med(xs, scale=1.0, nd=1):
    xs = [x for x in xs if x is not None and np.isfinite(x)]
    return round(float(np.median(xs)) * scale, nd) if xs else None

  out = {}
  for lab in labels:
    better = worse = rel_up = rel_down = 0
    err_ch, out_ch, jit_ch, sat_ch, str_ch = [], [], [], [], []
    for w in bends:
      r, n, c = w["ref"], w.get("noise") or w["ref"], w["cand"].get(lab)
      if c is None:
        continue
      e = rel(c["err"], r["err"])
      e_tol = max(2 * abs(rel(n["err"], r["err"]) or 0.0), 0.02)
      o = None if c.get("laneOut") is None or r.get("laneOut") is None else c["laneOut"] - r["laneOut"]
      o_noise = 0.0 if n.get("laneOut") is None or r.get("laneOut") is None else abs(n["laneOut"] - r["laneOut"])
      o_tol = max(2 * o_noise, 0.01)
      ec, oc = _classify(e, e_tol), _classify(o, o_tol)
      if (ec < 0 and oc <= 0) or (oc < 0 and ec <= 0):
        better += 1
      elif (ec > 0 and oc >= 0) or (oc > 0 and ec >= 0):
        worse += 1
      d_rel = c["rel"] - r["rel"]
      if abs(d_rel) > abs(n["rel"] - r["rel"]):
        rel_up += d_rel > 0
        rel_down += d_rel < 0
      err_ch.append(e)
      out_ch.append(o)
    for w in per_window:
      c = w["cand"].get(lab)
      if c is None:
        continue
      jit_ch.append(rel(c["jit"], w["ref"]["jit"]))
      sat_ch.append(c["sat"] - w["ref"]["sat"])
      if w["kind"] == "straight":
        str_ch.append(rel(c["err"], w["ref"]["err"]))
    out[lab] = {
      "windows": len(err_ch), "better": better, "worse": worse, "releases_up": int(rel_up), "releases_down": int(rel_down),
      "err_pct": med(err_ch, 100), "outward_cm": med(out_ch, 100), "jit_pct": med(jit_ch, 100),
      "sat_pp": med(sat_ch, 100, 2), "straight_err_pct": med(str_ch, 100),
    }
  out["_ref"] = {
    "err": med([w["ref"]["err"] for w in bends], 1, 3), "outward_cm": med([w["ref"].get("laneOut") for w in bends], 100),
    "releases": int(sum(w["ref"]["rel"] for w in per_window)), "err_straight": med([w["ref"]["err"] for w in straight], 1, 3),
  }
  out["_windows"] = {"bends": len(bends), "straight": len(straight)}
  return out


def judge(delta: dict) -> tuple[float, list[str]]:
  """(benefit score, reasons it is rejected); a change is worth a drive only if it helps in most curve windows, by a
  worthwhile amount, and makes nothing else worse."""
  why = []
  n = delta.get("windows", 0)
  if n > 0 and delta.get("better", 0) == 0 and delta.get("worse", 0) == 0:
    why.append("no_effect")        # inside the replay noise in every curve
  elif n == 0 or delta.get("better", 0) < int(np.ceil(0.6 * n)) or delta.get("worse", 0) > int(np.floor(0.2 * n)):
    why.append("inconsistent")
  out_gain = -(delta.get("outward_cm") or 0.0)
  err_gain = -(delta.get("err_pct") or 0.0)
  if out_gain < MIN_OUTWARD_GAIN_CM and err_gain < MIN_ERR_GAIN_PCT:
    why.append("small")
  if (delta.get("jit_pct") or 0) > MAX_JIT_RISE_PCT:
    why.append("jitter")
  if (delta.get("straight_err_pct") or 0) > MAX_STRAIGHT_ERR_RISE_PCT:
    why.append("straight")
  if delta.get("releases_up", 0) > delta.get("releases_down", 0):
    why.append("releases")
  if (delta.get("sat_pp") or 0) > MAX_SAT_RISE_PP:
    why.append("saturation")
  return out_gain + err_gain / 4 + delta.get("releases_down", 0) - delta.get("releases_up", 0), why


def change_review(current: dict, history: list[dict]) -> dict | None:
  """The last analysed drive that differs from this one in exactly one tuning value: its metrics beside this drive's."""
  cur = current.get("settings") or {}
  for prev in reversed(history):
    if prev.get("route") == current.get("route"):
      continue
    ps = prev.get("settings") or {}
    missing = [k for k in cur if k not in ps]   # an older result format may not have every key: it may have differed
    diff = [k for k in cur if k in ps and ps.get(k) != cur.get(k)]
    if (cur.get("LateralTorqueCustom") or 0) <= 0 and (ps.get("LateralTorqueCustom") or 0) <= 0:
      diff = [k for k in diff if k not in CUSTOM_ONLY]   # stored P and I do nothing with custom torque off
    # the torque steps in effect changed with the same stored setting (the GM 33 Hz cars' own steps, 2026-12-21)
    sa, sb = prev.get("steps"), current.get("steps")
    if sa and sb and len(sa) == len(sb) == len(DELTA_KEYS):
      diff += [k for k, x, y in zip(DELTA_KEYS, sa, sb, strict=True) if x != y and k not in diff]
    if len(diff) == 0:
      continue
    if len(diff) > 1:
      return {"route": prev.get("route"), "changed": diff, "comparable": False}
    key = diff[0]
    a, b = prev.get("metrics") or {}, current.get("metrics") or {}
    if a.get("match_method", 1) != b.get("match_method", 1):
      # the match figures were measured another way then (metrics.MATCH_METHOD): no before/after for them
      a = {k: v for k, v in a.items() if not k.startswith("match_")}
    rows = {}
    for m in ("match_all_pct", "match_pct", "match_curve_pct", "err", "ratio_low", "ratio_high", "curve_outward_cm", "takeovers_per_min",
              "release_per_min", "overshoot_per_min", "wobble_pct", "sat_pct"):
      rows[m] = {"before": a.get(m), "after": b.get(m)}
    better = worse = 0
    lower_is_better = ("err", "takeovers_per_min", "release_per_min", "overshoot_per_min", "wobble_pct")
    for m in lower_is_better:
      x, y = a.get(m), b.get(m)
      if x is None or y is None or max(x, y) <= 0:
        continue
      rel = (y - x) / max(x, 1e-6)
      if rel <= -0.15:
        better += 1
      elif rel >= 0.15:
        worse += 1
    x, y = a.get("match_curve_pct"), b.get("match_curve_pct")   # higher is better, in points
    if x is not None and y is not None:
      better += y - x >= 5
      worse += x - y >= 5
    enough = (a.get("lat_minutes") or 0) >= MIN_LAT_MINUTES and (b.get("lat_minutes") or 0) >= MIN_LAT_MINUTES
    verdict = "unclear"
    if enough and better >= 2 and worse == 0 and not missing:
      verdict = "better"
    elif enough and worse >= 2 and better == 0 and not missing:
      verdict = "worse"
    before_v, after_v = ps.get(key), cur.get(key)
    if key in DELTA_KEYS and sa and sb and len(sa) == len(sb) == len(DELTA_KEYS):
      before_v, after_v = sa[DELTA_KEYS.index(key)], sb[DELTA_KEYS.index(key)]   # in effect: a stored 0 is the car's own
    return {"route": prev.get("route"), "changed": [key], "comparable": True, "param": key, "before": before_v,
            "after": after_v, "rows": rows, "better": better, "worse": worse, "verdict": verdict, "enough_data": enough,
            "missing_keys": missing}
  return None


def recommend(metrics: dict, sim: dict | None, settings: dict[str, int], sim_error: str | None = None) -> dict:
  """The single change worth a drive, the replay table, and why nothing else was picked."""
  notes = []
  if (metrics.get("lat_minutes") or 0) < MIN_LAT_MINUTES:
    return {"status": "not_enough_data", "reason": "lat_minutes", "candidates": [], "notes": notes}
  if sim is None:
    return {"status": "no_simulation", "reason": sim_error or "unavailable", "candidates": [], "notes": notes}
  if sim["_windows"]["bends"] < MIN_CURVE_WINDOWS:
    return {"status": "not_enough_data", "reason": "curves", "candidates": table(sim, settings), "notes": notes}
  best, best_score = None, 0.0
  for row in table(sim, settings):
    if row["reference_only"]:
      continue
    if row["score"] > best_score and not row["rejected"]:
      best, best_score = row, row["score"]
  if best is None:
    return {"status": "keep", "candidates": table(sim, settings), "notes": notes}
  return {"status": "change", "param": best["param"], "from": best["from"], "to": best["to"], "delta": best["delta"],
          "candidates": table(sim, settings), "notes": notes}


def label(param: str, frm: int, to: int) -> str:
  return f"{param}:{frm}->{to}"


def table(sim: dict, settings: dict[str, int]) -> list[dict]:
  rows = []
  for lab, delta in sim.items():
    if lab.startswith("_"):
      continue
    param, change = lab.split(":", 1)
    frm, to = (int(x) for x in change.split("->"))
    score, why = judge(delta)
    rows.append({"param": param, "from": frm, "to": to, "delta": delta, "score": round(score, 2), "rejected": why,
                 "reference_only": param in REFERENCE_ONLY})
  rows.sort(key=lambda r: (r["reference_only"], -r["score"]))
  return rows
