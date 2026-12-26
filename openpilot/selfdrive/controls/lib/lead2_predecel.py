"""Ease off early when the car ahead of the lead brakes (Lead2Predecel, user request 2026-12-06).

Any GM car with a radar under openpilot longitudinal control may turn it on (lead2_predecel_supported); everything
below was measured on the Traverse. The GM front radar sees the car ahead of the lead under it (radar slot 0x462): on
211 Traverse segments the second car in the path was the real car ahead of the lead, in the same lane. When that car
(B) brakes, the lead (A) cannot pass through it, so A will have to slow down; this asks the planner for a gentle
deceleration before A's brake lights do.

Replaying 114 min of driving (12/01-12/02): B braking harder than -1.0 m/s^2 for 0.4 s, with both cars held for 1 s,
fired 14 times and A followed with more than -1.0 m/s^2 every time (none falsely), a median 2.5 s before A. The
amount is what the situation needs, not a fixed one: the constant deceleration A needs to stay behind B, then the one
we need to keep our gap to that A, at most -1.0 m/s^2. Most of the time openpilot was already slowing that much and
nothing changes; on 12/01 11:46 it held -0.3 and braked at -2.7 four seconds later.

This module replayed over 210 of the segments (205 min): in the 66 min under openpilot longitudinal control on 8 times,
the lead following harder than -1.18 m/s^2 every time, braking more than the recorded plan by over 0.05 m/s^2 in 5
(at most 0.52 m/s^2). Device closed-loop replay of 12/01 11:46 through the real MPC: lowest target -1.93 -> -1.39
m/s^2, smallest gap 7.1 -> 9.2 m. Codex cross-review 2026-12-06, seven rounds, is folded in: radarState's own clock,
its age and validity (an outage, or losing the lead, blocks the lead it was on for), a gap already inside its floor may close by
GAP_SLACK, the time limits while B is missing or just back, the cap never below the need and starting from what was
commanded, easing out at RELEASE_JERK only where it set the output, side effects only where it lowers the target.

It caps the planner's final acceleration target, like the signal stop prepare does: easing into the need at
1.5 m/s^3 from what was commanded, back out at 1.0 m/s^3, never more acceleration, never weaker braking. An MPC
acceleration ceiling (the cut-in path) was tried first and did nothing here: with a lead close ahead the lead
obstacle, not the cruise speed, shapes the plan (device closed-loop replay of 12/01 11:46, -1.93 vs -1.81).
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

LEAD2_PREDECEL_PARAM = "Lead2Predecel"
# With carState.ascmPathDataInvalid the radar takes barriers for cars. radard then picks its leads with the camera's help
# (carrot/radar_motion/vision_gate.py, on from 12.5 m/s, off below 11.0), but the car ahead of the lead and the cars beside
# us are what only the radar sees, so Lead2Predecel and CutInEarlyBrake rest from the lower of the two speeds.
RADAR_UNSURE_V = 11.0  # m/s

MIN_V_EGO = 20.0 / 3.6         # m/s, not in crawling traffic
LEAD_MAX_DREL = 60.0           # m, B is rarely seen beyond a lead farther than this
B_MIN_GAP = 6.0                # m between A and B (A's length and a margin); closer is A itself
B_MAX_DREL = 80.0              # m
B_MIN_SPEED = 2.0              # m/s, B must be moving when it starts braking
PAIR_MIN_S = 1.0               # A and B held with the same ids
TRIGGER_ACCEL = -1.0           # m/s^2, B braking at least this hard ...
TRIGGER_S = 0.4                # ... for this long
HOLD_ACCEL = -0.5              # stays on while B brakes at least this hard
FOLLOW_ACCEL = -0.3            # A counts as following once this hard
FOLLOW_TIMEOUT_S = 3.0         # A not following by then: let go and wait for B to recover
RECOVER_ACCEL = -0.3           # B counts as recovered above this ...
RECOVER_S = 1.0                # ... for this long
MAX_ACTIVE_S = 6.0
B_DROPOUT_S = 0.5              # while on, B may go missing from the radar this long
STALE_S = 0.3                  # no new radar measurement for this long, or one this old when read: off
B_ACCEL_FLOOR = -4.0           # trust B's deceleration only this far
CAR_LEN = 5.0                  # m, from A's radar point to B's rear
GAP_SLACK = 2.0                # m a gap already inside its floor may still close by (a slow close the plan handles)
HORIZON_S = 4.0
HORIZON = np.arange(0.0, HORIZON_S + 1e-6, 0.1)
LIMIT_MIN = -1.0               # m/s^2, the most this asks for
LIMIT_DEADBAND = -0.05
JERK = 1.5                     # m/s^3 into the cap
RELEASE_JERK = 1.0             # m/s^3 back out of it
EPS = 1e-6


def a_gap_floor(v):
  return 2.0 + 0.8 * v       # what A keeps to B


def ego_gap_floor(v):
  return 6.0 + 1.0 * v       # what we keep to A


def _finite(*values: float) -> bool:
  return all(math.isfinite(v) for v in values)


def _radar_lead(lead: Any) -> tuple[int, float, float, float] | None:
  """(track id, dRel, vLead, aLeadK) of a valid radar lead, else None."""
  if lead is None or not bool(getattr(lead, "status", False)) or not bool(getattr(lead, "radar", False)):
    return None
  track_id = int(getattr(lead, "radarTrackId", -1))
  d_rel = float(getattr(lead, "dRel", math.nan))
  v_lead = float(getattr(lead, "vLead", math.nan))
  a_lead = float(getattr(lead, "aLeadK", math.nan))
  if track_id < 0 or not _finite(d_rel, v_lead, a_lead) or d_rel <= 0.0:
    return None
  return track_id, d_rel, v_lead, a_lead


def _positions(x0: float, v0: float, a: float) -> tuple[np.ndarray, np.ndarray]:
  """position and speed over HORIZON at constant acceleration, held at rest once stopped."""
  if a < 0.0:
    tc = np.minimum(HORIZON, v0 / -a)
  else:
    tc = HORIZON
  return x0 + v0 * tc + 0.5 * a * tc ** 2, np.maximum(v0 + a * HORIZON, 0.0)


def _slack(gap0: float, floor0: float) -> float:
  """How much a gap already inside its floor may still close (the plan's own slow close): none for a gap outside
  it, the shortfall up to GAP_SLACK inside (continuous across the floor)."""
  return min(max(floor0 - gap0, 0.0), GAP_SLACK)


def lead_forced_accel(d_a: float, v_a: float, d_b: float, v_b: float, a_b: float) -> float:
  """The constant deceleration A needs (0 if none) to keep a_gap_floor behind B over HORIZON; a gap already inside
  it may close by its _slack."""
  b_pos, _ = _positions(d_b, max(v_b, 0.0), max(a_b, B_ACCEL_FLOOR))
  v_a = max(v_a, 0.0)
  gap0 = d_b - d_a - CAR_LEN
  slack = _slack(gap0, a_gap_floor(v_a))

  def ok(a):
    a_pos, a_speed = _positions(d_a, v_a, a)
    floor = np.maximum(np.minimum(a_gap_floor(a_speed), gap0) - slack, 0.0)
    return bool(np.all(b_pos - a_pos - CAR_LEN >= floor - 1e-6))

  if ok(0.0):
    return 0.0
  lo, hi = -6.0, 0.0
  if not ok(lo):
    return lo
  for _ in range(16):
    mid = 0.5 * (lo + hi)
    if ok(mid):
      lo = mid
    else:
      hi = mid
  return lo


def ego_needed_accel(d_a: float, v_a: float, a_a: float, v_ego: float) -> float:
  """The constant deceleration we need (0 if none) so the gap to A, slowing at a_a, stays at ego_gap_floor over
  HORIZON; a gap already inside it may close by its _slack."""
  a_pos, _ = _positions(d_a, max(v_a, 0.0), a_a)
  v_ego = max(v_ego, 0.0)
  slack = _slack(d_a, ego_gap_floor(v_ego))

  def ok(a):
    e_pos, e_speed = _positions(0.0, v_ego, a)
    floor = np.maximum(np.minimum(ego_gap_floor(e_speed), d_a) - slack, 0.0)
    return bool(np.all(a_pos - e_pos >= floor - 1e-6))

  if ok(0.0):
    return 0.0
  lo, hi = -3.0, 0.0
  if not ok(lo):
    return lo
  for _ in range(16):
    mid = 0.5 * (lo + hi)
    if ok(mid):
      lo = mid
    else:
      hi = mid
  return lo


class Lead2Predecel:
  """Decides when and how much. Its timers run on the radar measurement's own clock (t_radar, s: the logMonoTime of
  the liveTracks radarState was built from, radarState.liveTracksMonoTime, stamped on time.monotonic() like the
  planner's now), so a radarState radard built again from the same track sample is no new observation and the 1 s
  and 0.4 s are measured by the radar itself (Codex review 5). A plan without a new measurement holds what it had,
  its time limits still counted on the planner's clock (now, s). None for STALE_S, a measurement STALE_S old when
  read, or a radarState the planner finds invalid or not alive (radar_ok) is an outage: off, blocking the lead it
  was on for. So is losing the lead
  while on: when the radar tracks stop, radard keeps publishing valid radarStates with a camera-only lead. While on, the lead (A) is held by its track id and the car ahead of it (B) is the nearest one more
  than B_MIN_GAP past A, whatever its id: a third track flickering between A and B (12/01 11:46, +3.5 s) must not
  switch it off and on. An activation that ends before A followed, or by a radar outage, blocks that A until B has
  been seen recovered (or gone) for RECOVER_S without a break, so a car ahead that the lead ignores (another lane)
  asks once."""

  def __init__(self, dt: float):
    self.dt = dt
    self.t_last: float | None = None
    self.now_last = 0.0
    self.reset()

  def reset(self):
    """Everything, the blocked lead included (driver input, toggle)."""
    self.blocked_a: int | None = None
    self._clear()

  def _clear(self):
    """Everything but the blocked lead (its recovery starts over)."""
    self.recover_t0: float | None = None
    self.pair: tuple[int, int] | None = None
    self.pair_t0 = 0.0
    self.decel_t0: float | None = None
    self.pair_a = -1           # A's track id while on
    self.active = False
    self.active_t0 = 0.0
    self.followed = False
    self.missing_t0: float | None = None
    self.need: float | None = None
    self.target = 0.0          # last needed acceleration, for the log
    self.b_track_id = -1

  def _stop(self, block_a: int | None = None) -> None:
    self.active = False
    self.followed = False
    self.missing_t0 = None
    self.need = None
    self.target = 0.0
    self.b_track_id = -1
    if block_a is not None:
      self.blocked_a, self.recover_t0 = block_a, None

  def _outage(self) -> None:
    if self.active:
      self._stop(self.pair_a)
    self._clear()

  def _timed_out(self, t: float) -> bool:
    active_s = t - self.active_t0
    return active_s > MAX_ACTIVE_S + EPS or (not self.followed and active_s >= FOLLOW_TIMEOUT_S - EPS)

  @staticmethod
  def _find(radar_state: Any):
    """(A, B): A the radar lead within LEAD_MAX_DREL, B the nearest track more than B_MIN_GAP past it and within
    B_MAX_DREL (None if there is none)."""
    a = _radar_lead(getattr(radar_state, "leadOne", None))
    if a is None or a[1] > LEAD_MAX_DREL:
      return None, None
    try:
      center = list(getattr(radar_state, "leadsCenter", ()))
    except Exception:
      return a, None
    for lead in center:  # sorted by dRel
      b = _radar_lead(lead)
      if b is None or b[0] == a[0] or b[1] <= a[1] + B_MIN_GAP:
        continue
      return (a, b) if b[1] <= B_MAX_DREL else (a, None)
    return a, None

  def _held(self, now: float) -> float | None:
    """A plan without a new radarState."""
    quiet = max(now - self.now_last, 0.0)
    if quiet > STALE_S + EPS or now - self.t_last > STALE_S + EPS:
      self._outage()
      return None
    if self.active:
      t = self.t_last + quiet
      if self._timed_out(t):
        self._stop(self.pair_a)
      elif self.missing_t0 is not None and t - self.missing_t0 > B_DROPOUT_S + EPS:
        self._stop(None if self.followed else self.pair_a)
    return self.need

  def update(self, radar_state: Any, v_ego: float, allowed: bool, t_radar: float, now: float,
             radar_ok: bool = True) -> float | None:
    """The acceleration this situation needs (LIMIT_MIN..LIMIT_DEADBAND), or None. t_radar: when the radar measured
    what radar_state holds (liveTracksMonoTime, s). allowed: the driving situation (turn signal, lane change, ...):
    False lets go without blocking. radar_ok: radarState valid and alive."""
    if not radar_ok or not _finite(t_radar, now):
      self._outage()
      return None
    if not allowed or not _finite(v_ego) or v_ego < MIN_V_EGO:
      self._clear()
      return None
    if self.t_last is not None and t_radar <= self.t_last:
      # no new measurement, so no timer moves; but radard rebuilt this one for a new camera frame and may have lost
      # the lead (a track too far from the camera time) or picked another (Codex review 6 #1)
      a, _ = self._find(radar_state)
      if a is None:
        self._outage()
        return None
      if (self.pair is not None and a[0] != self.pair[0]) or (self.active and a[0] != self.pair_a):
        # another lead: let go without blocking, and the pair and braking are confirmed again from new
        # measurements when this one comes back (Codex review 7)
        self._clear()
        return None
      return self._held(now)
    gap = None if self.t_last is None else t_radar - self.t_last
    self.t_last, self.now_last = t_radar, now
    late = now - t_radar > STALE_S + EPS
    if late or (gap is not None and gap > STALE_S + EPS):
      self._outage()
      if late:
        return None
    t = t_radar

    a, b = self._find(radar_state)
    if a is None:
      self._outage()
      return None

    if self.blocked_a is not None:
      if self.blocked_a != a[0]:
        self.blocked_a, self.recover_t0 = None, None
      elif b is None or b[3] > RECOVER_ACCEL:
        self.recover_t0 = t if self.recover_t0 is None else self.recover_t0
        if t - self.recover_t0 >= RECOVER_S - EPS:
          self.blocked_a, self.recover_t0 = None, None
      else:
        self.recover_t0 = None

    pair = None if b is None else (a[0], b[0])
    if pair != self.pair:
      self.pair, self.pair_t0, self.decel_t0 = pair, t, None
    if b is not None:
      self.decel_t0 = (t if self.decel_t0 is None else self.decel_t0) if b[3] <= TRIGGER_ACCEL else None

    if self.active:
      if a[0] != self.pair_a:
        self._stop()
        return None
      # the limits first: A following only after FOLLOW_TIMEOUT_S does not count
      if self._timed_out(t):
        self._stop(a[0])
        return None
      self.followed = self.followed or a[3] <= FOLLOW_ACCEL
      # B missing past B_DROPOUT_S ends it, also when this new radarState is the one it is back in
      if self.missing_t0 is not None and t - self.missing_t0 > B_DROPOUT_S + EPS:
        self._stop(None if self.followed else a[0])
        return None
      if b is None:
        self.missing_t0 = t if self.missing_t0 is None else self.missing_t0
        return self.need
      self.missing_t0 = None
      if b[3] > HOLD_ACCEL:
        self._stop(None if self.followed else a[0])
        return None
    elif (b is not None and self.blocked_a is None and t - self.pair_t0 >= PAIR_MIN_S - EPS
          and self.decel_t0 is not None and t - self.decel_t0 >= TRIGGER_S - EPS and b[2] >= B_MIN_SPEED):
      self.active, self.active_t0, self.pair_a, self.missing_t0 = True, t, a[0], None
      self.followed = a[3] <= FOLLOW_ACCEL
    else:
      self.target, self.b_track_id = 0.0, -1
      return None

    self.b_track_id = b[0]
    a_forced = lead_forced_accel(a[1], a[2], b[1], b[2], b[3])
    a_lead = min(a_forced, a[3], 0.0)
    self.target = max(LIMIT_MIN, ego_needed_accel(a[1], a[2], a_lead, v_ego))
    self.need = self.target if self.target <= LIMIT_DEADBAND else None
    return self.need


class PredecelCap:
  """The planner's final upper acceleration cap (output = min(plan, cap)).

  - Never below the need, except while it eases out of a deeper cap of its own.
  - Its own moves: at most JERK*dt below the lower of its last value and the last final output, and, when it set
    the last output ("binding": it was below the plan and nothing later lowered the output further), at most
    RELEASE_JERK*dt above it. So where it decides the output, the output moves
    no faster than that; where the plan or another post-process set the last output, it never adds more than JERK*dt
    to the plan's own change and only ever shrinks the plan's own jumps.
  - No need: when binding it rises at RELEASE_JERK until the plan is below it; otherwise it is gone at once."""

  BIND_EPS = 1e-9  # float noise only: the planner hands back what it returned, unrounded

  def __init__(self, dt: float):
    self.dt = dt
    self.cap: float | None = None
    self.set_last = False      # the last apply returned the cap (it was below the plan)

  def reset(self):
    self.cap = None
    self.set_last = False

  def apply(self, target: float, previous: float, need: float | None, jerk: float = JERK) -> float:
    if not _finite(target, previous):
      self.cap, self.set_last = None, False
      return target
    binding = self.cap is not None and self.set_last and previous >= self.cap - self.BIND_EPS
    if need is not None and math.isfinite(need):
      ref = previous if self.cap is None else min(self.cap, previous)
      cap = max(need, ref - jerk * self.dt)
      if binding:
        cap = min(cap, self.cap + RELEASE_JERK * self.dt)
      self.cap = cap
    elif binding:
      self.cap += RELEASE_JERK * self.dt
      if self.cap >= target:
        self.cap = None
    else:
      self.cap = None
    self.set_last = self.cap is not None and self.cap < target
    return target if self.cap is None else min(target, self.cap)


def lead2_predecel_supported(CP: Any) -> bool:
  """Any GM car with a radar under openpilot longitudinal control (user request 2026-12-06; it was the Traverse only,
  where it was measured). GM cars read the same front radar (radar_interface.py, slots 0x461-0x474 on bus 1); a GM
  radar that does not see past the lead never finds the car ahead of it, and then nothing changes. The GM interface
  decides which cars have one: the Traverse with its radar stream, gateway (ASCM replaced) cars, the ASCM_INT Malibu
  with a SASCM and the stream; other camera-harness cars do not read it (test_lead2_predecel_gm_cars.py). Other brands
  stay off: their radars were never looked at. Cars without openpilot longitudinal control do not use the planner's
  target."""
  return (getattr(CP, "brand", "") == "gm" and bool(getattr(CP, "openpilotLongitudinalControl", False))
          and not bool(getattr(CP, "radarUnavailable", True)))
