"""Lead2Predecel (lead2_predecel.py): the pure module, and its hook in LongitudinalPlanner run without the native MPC
(as test_turn_accel.py does)."""
import ast
import copy
import math
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import lead2_predecel as l2

DT = 0.05
V = 12.0  # m/s, 43 km/h
LIB = Path(__file__).resolve().parents[1] / 'lib'
ON = round(l2.PAIR_MIN_S / DT)  # first frame it is on, with the pair and the braking there from the first frame


def lead(d, v=V, a=0.0, tid=1, status=True, radar=True):
  return SimpleNamespace(dRel=d, vLead=v, aLeadK=a, radarTrackId=tid, status=status, radar=radar)


def scene(a_lead=0.0, b_accel=-2.0, d_a=20.0, d_b=45.0, v_a=V, v_b=V, a_id=4, b_id=43, extra=()):
  one = lead(d_a, v_a, a_lead, a_id)
  return SimpleNamespace(leadOne=one, leadsCenter=[one, *extra, lead(d_b, v_b, b_accel, b_id)])


def lead_only(a_lead=0.0, a_id=4):
  one = lead(20.0, a=a_lead, tid=a_id)
  return SimpleNamespace(leadOne=one, leadsCenter=[one])


class Feed:
  """Lead2Predecel fed one plan at a time: the radar measurement's clock (t) moves only with a new track sample, the
  planner's (now) every plan."""

  def __init__(self):
    self.p = l2.Lead2Predecel(DT)
    self.t = 1000.0
    self.now = 1000.0  # the same clock: liveTracks' logMonoTime is time.monotonic()

  def __call__(self, frame, v_ego=V, allowed=True, fresh=True, step=DT, radar_ok=True):
    self.now += step
    if fresh:
      self.t += step
    return self.p.update(frame, v_ego, allowed, self.t, self.now, radar_ok=radar_ok)

  def run(self, frames, **kw):
    return [self(f, **kw) for f in frames]


def test_kinematics_need_nothing_with_room():
  assert l2.lead_forced_accel(20.0, V, 60.0, V, 0.0) == 0.0
  assert l2.ego_needed_accel(30.0, V, 0.0, V) == 0.0
  # already inside 6 m + 1 s but not closing: keep it, ask for nothing more
  assert l2.ego_needed_accel(15.0, V, 0.0, V) == 0.0


def test_kinematics_need_when_the_car_ahead_brakes():
  forced = l2.lead_forced_accel(20.0, V, 45.0, V, -2.5)
  assert -2.5 < forced < -0.5
  need = l2.ego_needed_accel(20.0, V, forced, V)
  assert -3.0 <= need < -0.3
  # B's deceleration is trusted only to B_ACCEL_FLOOR
  assert l2.lead_forced_accel(20.0, V, 45.0, V, -9.0) == l2.lead_forced_accel(20.0, V, 45.0, V, l2.B_ACCEL_FLOOR)


def test_kinematics_a_gap_already_inside_its_floor_may_close_a_little():
  # Codex review 1 #2: B faster than A and pulling away, the A-B gap already short: A needs nothing
  assert l2.lead_forced_accel(20.0, 12.0, 32.0, 22.0, -1.0) == 0.0
  # ... and we, 17 m behind a lead 0.3 m/s slower (1 m inside 6 m + 1 s), ask for nothing
  assert l2.lead_forced_accel(17.0, 11.7, 70.0, 20.0, -1.2) == 0.0
  assert l2.ego_needed_accel(17.0, 11.7, 0.0, 12.0) > l2.LIMIT_DEADBAND
  # but closing by more than the shortfall over the horizon does need something
  assert l2.ego_needed_accel(17.0, 11.0, 0.0, 12.0) < -0.05
  # a gap outside its floor gets no slack (Codex review 2 #7): 11 -> 9 m against A's 10 m, 18.5 -> 16.5 m against 18 m
  assert l2.lead_forced_accel(20.0, 10.0, 36.0, 11.5, -1.0) < 0.0
  assert l2.ego_needed_accel(18.5, 11.5, 0.0, 12.0) < 0.0
  # the slack grows continuously with the shortfall, to GAP_SLACK
  assert [l2._slack(g, 10.0) for g in (11.0, 10.0, 9.5, 8.0, 5.0)] == [0.0, 0.0, 0.5, 2.0, 2.0]


def test_needs_the_pair_for_1_s_and_braking_for_0_4_s():
  f = Feed()
  out = f.run([scene()] * 25)
  assert next(i for i, v in enumerate(out) if v is not None) == ON
  assert l2.LIMIT_MIN <= out[ON] <= l2.LIMIT_DEADBAND
  # braking that starts after the pair has been held needs its own 0.4 s
  f = Feed()
  out = f.run([scene(b_accel=0.0)] * 30 + [scene()] * 10)
  assert all(v is None for v in out[:30 + round(l2.TRIGGER_S / DT)])
  assert out[30 + round(l2.TRIGGER_S / DT)] is not None


def test_stale_radar_never_switches_it_on():
  # Codex review 1 #1: the same radarState handed to every plan
  f = Feed()
  out = [f(scene(), fresh=i == 0) for i in range(60)]
  assert all(v is None for v in out) and not f.p.active
  # on, then radarState stops: held for STALE_S on the planner's clock, then off, and that lead blocked
  f = Feed()
  need = f.run([scene(a_lead=-0.5)] * 25)[-1]
  out = [f(scene(a_lead=-0.5), fresh=False) for _ in range(10)]
  held = round(l2.STALE_S / DT)
  assert out[:held] == [need] * held and out[-1] is None and not f.p.active and f.p.blocked_a == 4
  # a slow planner counts real time, not plans (Codex review 2 #4)
  f = Feed()
  f.run([scene(a_lead=-0.5)] * 25)
  assert f(scene(a_lead=-0.5), fresh=False, step=0.2) is not None
  assert f(scene(a_lead=-0.5), fresh=False, step=0.2) is None and f.p.blocked_a == 4
  # a gap in radarState longer than STALE_S starts over (and blocks the lead it was on for)
  f = Feed()
  f.run([scene()] * 15)
  assert f(scene(), step=0.5) is None and f.p.pair == (4, 43) and f.p.pair_t0 == f.t
  f = Feed()
  f.run([scene(a_lead=-0.5)] * 25)
  assert f(scene(a_lead=-0.5), step=0.5) is None and f.p.blocked_a == 4


def test_radar_invalid_while_on_blocks_the_lead():
  # Codex review 3 #1: radarState invalid or not alive while on is an outage: that lead is blocked
  f = Feed()
  assert f.run([scene()] * 25)[-1] is not None
  assert all(v is None for v in f.run([scene()] * 9, radar_ok=False))
  assert not f.p.active and f.p.blocked_a == 4
  # the same pair braking again does not switch it back on
  assert all(v is None for v in f.run([scene()] * 40)) and f.p.blocked_a == 4
  # not on: the pair only starts over, nothing blocked
  f = Feed()
  f.run([scene()] * 15)
  assert f(scene(), radar_ok=False) is None and f.p.pair is None and f.p.blocked_a is None
  # a turn signal is not an outage: let go, nothing blocked
  f = Feed()
  f.run([scene()] * 25)
  assert f(scene(), allowed=False) is None and f.p.blocked_a is None


def test_late_radar_state_is_not_used():
  # Codex review 3 #3: a new radarState already older than STALE_S when the planner reads it
  f = Feed()
  f.run([scene()] * ON)
  f.now += 0.5
  assert f(scene()) is None and f.p.pair is None
  # on: a late one ends it and blocks that lead
  f = Feed()
  assert f.run([scene()] * 25)[-1] is not None
  f.now += 0.35
  assert f(scene()) is None and not f.p.active and f.p.blocked_a == 4
  # up to STALE_S late it is used as it is
  f = Feed()
  f.run([scene()] * ON)
  f.now += 0.25
  assert f(scene()) is not None
  # a plan without a new one: held only while the last one is under STALE_S old
  f = Feed()
  f.run([scene()] * 25)
  f.now += 0.22
  assert f(scene()) is not None
  assert f(scene(), fresh=False) is not None
  assert f(scene(), fresh=False) is None and f.p.blocked_a == 4


def track_run(decel_s, track_hz=14.0, plan_hz=20.0):
  """B braking (-2 m/s^2) for decel_s of radar samples, after 2 s of holding the pair. Tracks come at track_hz;
  radard builds a radarState every plan from the newest sample, as dPath does (Codex review 5 #1)."""
  p = l2.Lead2Predecel(DT)
  t0 = 1000.0
  tracks = [t0 + k / track_hz for k in range(round(5 * track_hz))]
  start = t0 + 2.0
  out = []
  for h in np.arange(t0, t0 + 4.0, 1 / plan_hz):
    t = max(x for x in tracks if x <= h + 1e-9)
    braking = start <= t + 1e-9 and t - start < decel_s - 1e-9
    out.append(p.update(scene(b_accel=-2.0 if braking else 0.0), V, True, t, h + 0.02))
  return out, p


def test_the_0_4_s_is_counted_on_radar_samples():
  # Codex review 5 #1: samples braking at 0 .. 0.357 s and recovered at 0.429 s (14 Hz); radarStates at 20 Hz keep
  # republishing the 0.357 s sample past 0.4 s. Only new samples count: not on.
  out, p = track_run(6 / 14 - 0.01)
  assert all(v is None for v in out) and p.blocked_a is None
  # braking through the 0.429 s sample: on
  out, p = track_run(0.5)
  assert any(v is not None for v in out)


def test_no_need_when_the_lead_has_room():
  f = Feed()
  out = f.run([scene(b_accel=-1.2, d_b=75.0)] * 40)
  assert f.p.active and all(v is None for v in out)
  assert f.p.target == 0.0


@pytest.mark.parametrize('after, blocked', [
  (scene(a_lead=-0.5, b_accel=-0.4), None),                 # braking eased (the lead followed)
  (scene(a_lead=-0.5, a_id=5), None),                       # the lead changed
  # the lead lost (Codex review 4 #1): blocked, as for a radar outage
  (SimpleNamespace(leadOne=lead(20.0, tid=4, status=False), leadsCenter=[lead(45.0, a=-2.0, tid=43)]), 4),
  (scene(a_lead=-0.5, d_a=61.0, d_b=80.0), 4),              # the lead is too far
])
def test_lets_go_at_once(after, blocked):
  f = Feed()
  assert f.run([scene(a_lead=-0.5)] * 25)[-1] is not None
  assert f(after) is None
  assert not f.p.active and f.p.blocked_a == blocked


def test_radar_tracks_gone_behind_a_valid_radar_state_block_the_lead():
  # Codex review 4 #1: liveTracks stop, radard keeps publishing valid radarStates with a camera-only lead and no
  # tracks; when the same two tracks come back it must not switch on again without the car ahead recovering
  camera_only = SimpleNamespace(leadOne=lead(20.0, tid=-1, radar=False), leadsCenter=[])
  f = Feed()
  assert f.run([scene()] * 25)[-1] is not None
  assert f(camera_only) is None and not f.p.active and f.p.blocked_a == 4
  assert all(v is None for v in f.run([scene()] * 40)) and f.p.blocked_a == 4
  # recovered for 1 s: back after its own pair and braking time
  out = f.run([scene(b_accel=0.0)] * 21 + [scene()] * 30)
  assert f.p.blocked_a is None and out[-1] is not None
  # not on yet: the pair only starts over
  f = Feed()
  f.run([scene()] * 15)
  assert f(camera_only) is None and f.p.pair is None and f.p.blocked_a is None
  # Codex review 6 #1: the same in a radarState rebuilt from the last track sample (no new measurement)
  f = Feed()
  assert f.run([scene()] * 25)[-1] is not None
  assert f(camera_only, fresh=False) is None and not f.p.active and f.p.blocked_a == 4
  assert f(scene()) is None and f.p.blocked_a == 4
  # ... and another lead picked from it: let go, as for a new lead
  f = Feed()
  assert f.run([scene()] * 25)[-1] is not None
  assert f(scene(a_id=9), fresh=False) is None and not f.p.active and f.p.blocked_a is None
  # Codex review 7: the first lead back in the next measurement starts its pair and braking over
  out = f.run([scene()] * (ON + 1))
  assert all(v is None for v in out[:ON]) and out[ON] is not None
  # not on yet: the same
  f = Feed()
  f.run([scene()] * 15)
  assert f(scene(a_id=9), fresh=False) is None and f.p.pair is None
  # the same lead in it: held as before
  f = Feed()
  need = f.run([scene()] * 25)[-1]
  assert f(scene(), fresh=False) == need and f.p.active


def test_another_track_ahead_of_the_lead_keeps_it_on():
  # 12/01 11:46 +3.5 s: a third track came and went between A and B; whichever is nearest past A is B while on
  f = Feed()
  f.run([scene(a_lead=-0.5)] * 25)
  third = lead(32.0, a=-1.2, tid=3)
  for frame in [scene(a_lead=-0.5, extra=[third]), scene(a_lead=-0.5), scene(a_lead=-0.5, extra=[third])] * 5 + \
               [scene(a_lead=-0.5, b_id=44)] * 5:
    assert f(frame) is not None
  assert f.p.active and f.p.b_track_id == 44
  # ... but it has to be braking too
  assert f(scene(a_lead=-0.5, extra=[lead(32.0, a=0.0, tid=3)])) is None


def test_car_ahead_may_go_missing_for_0_5_s():
  f = Feed()
  need = f.run([scene(a_lead=-0.5)] * 25)[-1]
  out = f.run([lead_only(a_lead=-0.5)] * 12)
  held = round(l2.B_DROPOUT_S / DT) + 1
  assert out[:held] == [need] * held
  assert out[-1] is None and not f.p.active and f.p.blocked_a is None
  f = Feed()
  f.run([scene(a_lead=-0.5)] * 25 + [lead_only(a_lead=-0.5)] * 5)
  assert f(scene(a_lead=-0.5)) is not None and f.p.missing_t0 is None
  # Codex review 3 #2: missing through 0.5 s and back only in the next new radarState: ended, not picked up again
  f = Feed()
  f.run([scene()] * 25)
  assert all(v is not None for v in f.run([lead_only()] * (round(l2.B_DROPOUT_S / DT) + 1)))
  assert f(scene(b_id=44)) is None and not f.p.active and f.p.blocked_a == 4


def test_time_limits_hold_while_the_car_ahead_is_missing():
  # Codex review 1 #4: the 3 s and 6 s limits do not wait for B to come back
  f = Feed()
  out = f.run([scene()] * (ON + round(l2.FOLLOW_TIMEOUT_S / DT) - 2) + [lead_only()] * 5)
  assert out[-1] is None and f.p.blocked_a == 4
  f = Feed()
  out = f.run([scene(a_lead=-1.0)] * (ON + round(l2.MAX_ACTIVE_S / DT) - 2) + [lead_only(a_lead=-1.0)] * 5)
  assert out[-1] is None and f.p.blocked_a == 4
  # B gone for good before the lead followed: that lead is blocked too
  f = Feed()
  out = f.run([scene()] * 25 + [lead_only()] * 12)
  assert out[-1] is None and f.p.blocked_a == 4
  # radarState stops just before 3 s (Codex review 2 #2): the limit is kept on the planner's clock
  f = Feed()
  f.run([scene()] * (ON + round(l2.FOLLOW_TIMEOUT_S / DT) - 1))
  out = [f(scene(), fresh=False) for _ in range(3)]
  assert out[0] is not None and out[-1] is None and f.p.blocked_a == 4
  # ... and the lead following for the first time only after 3 s does not count
  f = Feed()
  f.run([scene()] * (ON + round(l2.FOLLOW_TIMEOUT_S / DT) - 1))
  assert f(scene(a_lead=-0.5), step=0.2) is None and f.p.blocked_a == 4


def test_lead_not_following_lets_go_and_waits_for_recovery():
  f = Feed()
  out = f.run([scene(a_lead=0.0)] * (ON + round(l2.FOLLOW_TIMEOUT_S / DT) + 40))
  last_on = max(i for i, v in enumerate(out) if v is not None)
  assert last_on == ON + round(l2.FOLLOW_TIMEOUT_S / DT) - 1
  assert f.p.blocked_a == 4
  # recovered for less than 1 s, braking again: still blocked
  assert all(v is None for v in f.run([scene(b_accel=0.0)] * 10 + [scene()] * 20))
  # a turn signal or a lead dropout for a frame does not unblock it (Codex review 1 #5)
  f(scene(), allowed=False)
  f(SimpleNamespace(leadOne=lead(20.0, tid=4, status=False), leadsCenter=[]))
  assert f.p.blocked_a == 4
  # recovery is seen without a break: recovered, unseen for over 1 s, recovered again is not 1 s (Codex review 2 #3)
  f(scene(b_accel=0.0))
  f.run([scene()] * 22, allowed=False)
  f(scene(b_accel=0.0))
  assert f.p.blocked_a == 4
  # recovered (or gone) for 1 s: comes back after its own pair and braking time
  out = f.run([scene(b_accel=0.0)] * 10 + [lead_only()] * 11 + [scene()] * 30)
  assert f.p.blocked_a is None and out[-1] is not None
  # a new lead is not blocked
  f.p.blocked_a = 4
  assert f.run([scene(a_id=5)] * 25)[-1] is not None


def test_ended_before_the_lead_followed_blocks_it():
  # the car ahead eased before the lead reacted: that lead is blocked until the car ahead has recovered for 1 s
  f = Feed()
  f.run([scene()] * 30)
  assert f(scene(b_accel=-0.4)) is None and f.p.blocked_a == 4
  assert all(v is None for v in f.run([scene()] * 20))


def test_lead_following_from_the_first_frame_counts():
  # Codex review 1 #5: A at -0.3 only on the frame it switched on
  f = Feed()
  f.run([scene()] * ON + [scene(a_lead=-0.4)])
  assert f.p.active and f.p.followed
  out = f.run([scene()] * round(l2.FOLLOW_TIMEOUT_S / DT + 10))
  assert all(v is not None for v in out) and f.p.blocked_a is None


def test_lead_following_holds_up_to_6_s():
  f = Feed()
  out = f.run([scene(a_lead=-1.0)] * 200)
  on = [i for i, v in enumerate(out) if v is not None]
  assert on[0] == ON and on == list(range(on[0], on[-1] + 1))
  assert len(on) == round(l2.MAX_ACTIVE_S / DT) + 1
  assert f.p.blocked_a == 4


@pytest.mark.parametrize('kwargs', [dict(allowed=False), dict(v_ego=l2.MIN_V_EGO - 0.1), dict(v_ego=math.nan)])
def test_off_when_not_allowed(kwargs):
  f = Feed()
  f.run([scene(a_lead=-0.5)] * 25)
  assert f(scene(a_lead=-0.5), **kwargs) is None
  assert not f.p.active and f.p.pair is None


def test_which_car_counts_as_the_car_ahead():
  # a return 6 m or less past the lead is the lead itself; the first one beyond it is used
  f = Feed()
  f.run([scene(extra=[lead(26.0, a=-3.0, tid=9)])] * 25)
  assert f.p.pair == (4, 43)
  # beyond 80 m, a lead beyond 60 m, or a car ahead with bad numbers: nothing
  for frame in (scene(d_b=81.0), scene(d_a=61.0, d_b=75.0), scene(b_accel=math.nan)):
    f = Feed()
    assert all(v is None for v in f.run([frame] * 25)) and f.p.pair is None
  # a slow car ahead (queue) starting to brake does not count
  f = Feed()
  assert all(v is None for v in f.run([scene(v_b=1.5)] * 30))


def test_cap_eases_in_and_back_out():
  cap = l2.PredecelCap(DT)
  previous, seen = 0.6, []
  for _ in range(40):
    out = cap.apply(0.6, previous, -1.0)
    assert previous - l2.JERK * DT - 1e-9 <= out <= previous
    seen.append(out)
    previous = out
  assert seen[-1] == pytest.approx(-1.0)
  # the plan braking harder always wins
  assert copy.deepcopy(cap).apply(-1.8, previous, -1.0) == -1.8
  # a smaller need: up at RELEASE_JERK
  assert cap.apply(0.3, -1.0, -0.5) == pytest.approx(-1.0 + l2.RELEASE_JERK * DT)
  # no need: up at RELEASE_JERK until the plan is below it, then gone
  previous = cap.cap
  while cap.cap is not None:
    out = cap.apply(0.3, previous, None)
    assert out <= previous + l2.RELEASE_JERK * DT + 1e-9
    previous = out
  assert out == 0.3
  assert cap.apply(0.3, 0.3, None) == 0.3


def test_cap_starts_from_the_last_output():
  # at most JERK below the last final output
  assert l2.PredecelCap(DT).apply(0.4, 0.3, -0.6) == pytest.approx(0.3 - l2.JERK * DT)
  # a plan already dropping more wins this plan, nothing added on top (Codex review 2 #5); the next one follows
  cap = l2.PredecelCap(DT)
  assert cap.apply(-0.2, 0.3, -0.6) == -0.2
  assert cap.apply(-0.2, -0.2, -0.6) == pytest.approx(-0.2 - l2.JERK * DT)
  # never below the need when the plan set the last output (Codex review 2 #1: was -1.95 for a need of -0.5)
  assert l2.PredecelCap(DT).apply(-0.8, -2.0, -0.5) == -0.8
  assert l2.PredecelCap(DT).apply(0.2, -0.8, -0.5) == -0.5
  # a plan below the cap with no need left: gone at once, nothing changed (Codex review 2 #6)
  cap = l2.PredecelCap(DT)
  cap.apply(0.0, 0.0, -0.5)
  assert cap.apply(-1.4, -1.4, -0.5) == -1.4 and cap.cap is not None
  assert cap.apply(0.2, -1.4, None) == 0.2 and cap.cap is None
  # where it set the last output it eases out at RELEASE_JERK, even when the plan jumps
  cap = l2.PredecelCap(DT)
  previous = 0.0
  for _ in range(20):
    previous = cap.apply(0.0, previous, -0.5)
  assert previous == pytest.approx(-0.5)
  assert cap.apply(0.4, previous, None) == pytest.approx(-0.5 + l2.RELEASE_JERK * DT)
  # Codex review 3 #4: a plan at or a hair below the cap set the last output; the cap goes with the need
  for last in (-1.00005, -1.0):
    cap = l2.PredecelCap(DT)
    assert cap.apply(last, last, -1.0) == last and cap.cap == -1.0 and not cap.set_last
    assert cap.apply(0.2, last, None) == 0.2 and cap.cap is None
  # ... and a later step (the signal prepare) lowering the output further, by however little: not binding either
  for lower in (-0.9, -0.5 - 1e-5):
    cap = l2.PredecelCap(DT)
    previous = 0.0
    for _ in range(20):
      previous = cap.apply(0.0, previous, -0.5)
    assert cap.set_last and previous == -0.5
    assert cap.apply(0.4, lower, None) == 0.4 and cap.cap is None
  # Codex review 4 #3: the numbers it found, Lead2 at -0.4999694824 and the signal prepare at -0.5
  cap = l2.PredecelCap(DT)
  cap.cap, cap.set_last = -0.4999694824, True
  assert cap.apply(0.2, -0.5, None) == 0.2
  # non-finite input: no cap
  cap = l2.PredecelCap(DT)
  cap.apply(0.0, 0.0, -0.5)
  assert cap.cap is not None
  assert cap.apply(0.1, math.nan, -0.5) == 0.1 and cap.cap is None


@pytest.mark.parametrize('brand, fingerprint', [('gm', 'CHEVROLET_TRAVERSE'), ('gm', 'CHEVROLET_VOLT'),
                                                ('gm', 'CHEVROLET_MALIBU'), ('gm', 'CHEVROLET_MALIBU_ASCM')])
@pytest.mark.parametrize('long, radar_unavailable, ok', [(True, False, True), (False, False, False), (True, True, False),
                                                         (False, True, False)])
def test_supported_on_any_gm_car_with_a_radar_under_openpilot_long(brand, fingerprint, long, radar_unavailable, ok):
  # user request 2026-12-06: every GM car with a radar, not only the Traverse it was measured on (which GM layouts
  # really come with a radar and openpilot long: test_lead2_predecel_gm_cars.py)
  cp = SimpleNamespace(brand=brand, carFingerprint=fingerprint, openpilotLongitudinalControl=long,
                       radarUnavailable=radar_unavailable)
  assert l2.lead2_predecel_supported(cp) is ok


@pytest.mark.parametrize('brand, fingerprint', [('hyundai', 'KIA_EV6'), ('toyota', 'TOYOTA_RAV4_TSS2'),
                                                ('honda', 'HONDA_CIVIC_2022'), ('hyundai', 'CHEVROLET_TRAVERSE'),
                                                ('', 'CHEVROLET_TRAVERSE')])
def test_other_brands_are_not_supported(brand, fingerprint):
  # user request 2026-12-06 ("gm만 적용"): their radars were never looked at
  cp = SimpleNamespace(brand=brand, carFingerprint=fingerprint, openpilotLongitudinalControl=True, radarUnavailable=False)
  assert not l2.lead2_predecel_supported(cp)


def test_unknown_car_params_are_not_supported():
  assert not l2.lead2_predecel_supported(SimpleNamespace())


def test_the_setting_shows_only_for_gm_and_stays_off_by_default():
  import json
  from pathlib import Path
  root = Path(l2.__file__).resolve().parents[2]

  def find(x):
    if isinstance(x, dict):
      if x.get('name') == l2.LEAD2_PREDECEL_PARAM:
        return x
      x = list(x.values())
    if isinstance(x, list):
      for v in x:
        found = find(v)
        if found is not None:
          return found
    return None
  entry = find(json.loads((root / 'carrot_settings.json').read_text(encoding='utf-8')))
  assert entry is not None and entry['default'] == 0
  brands = {p.name for p in (root.parents[1] / 'opendbc_repo' / 'opendbc' / 'car').iterdir()
            if (p / 'interface.py').is_file() and p.name != 'mock'}
  assert 'gm' in brands and len(brands) > 5
  assert set(entry['hidden_brands']) == brands - {'gm'}


# 12/01 11:46 (rlog 0000028c--311f4d1552--12, radarState from logMonoTime 63048.0 s - 1.5 s to + 4 s): the car ahead
# of the lead (radar track 43) slowed for 3.5 s while openpilot held about -0.3 and then braked at -2.7 at +4.5 s.
# Every radarState: (t, vEgo, openpilot's accel command, leadOne (dRel, vLead, aLeadK, track id), leadsCenter).
RECORDED_1201 = [
  (-1.48, 12.65, -0.21, (21.6, 11.91, -0.06, 4), [(21.6, 11.91, -0.06, 4), (49.5, 12.16, -0.38, 43), (89.8, 7.41, -2.5, 57)]),
  (-1.43, 12.63, -0.2, (21.5, 11.89, -0.13, 4), [(21.5, 11.89, -0.13, 4), (49.5, 12.14, -0.38, 43), (89.4, 7.26, -2.44, 57)]),
  (-1.38, 12.63, -0.21, (21.5, 11.88, -0.13, 4), [(21.5, 11.88, -0.13, 4), (49.5, 12.13, -0.38, 43), (89.1, 7.26, -2.44, 57)]),
  (-1.33, 12.61, -0.22, (21.5, 11.74, -0.4, 4), [(21.5, 11.74, -0.4, 4), (49.5, 12.12, -0.36, 43), (88.8, 7.12, -2.37, 57)]),
  (-1.28, 12.58, -0.21, (21.4, 11.72, -0.53, 4), [(21.4, 11.72, -0.53, 4), (49.5, 12.22, -0.14, 43), (88.6, 6.97, -2.35, 57)]),
  (-1.23, 12.56, -0.19, (21.4, 11.69, -0.53, 4), [(21.4, 11.69, -0.53, 4), (49.5, 12.19, -0.14, 43), (88.3, 6.94, -2.35, 57)]),
  (-1.18, 12.57, -0.21, (21.4, 11.69, -0.56, 4), [(21.4, 11.69, -0.56, 4), (49.4, 12.19, -0.08, 43), (88.0, 6.82, -2.33, 57)]),
  (-1.13, 12.54, -0.23, (21.3, 11.67, -0.54, 4), [(21.3, 11.67, -0.54, 4), (49.4, 12.17, -0.07, 43), (87.8, 6.67, -2.29, 57)]),
  (-1.07, 12.53, -0.23, (21.2, 11.66, -0.54, 4), [(21.2, 11.66, -0.54, 4), (49.4, 12.16, -0.07, 43), (87.5, 6.66, -2.29, 57)]),
  (-1.03, 12.52, -0.23, (21.3, 11.64, -0.5, 4), [(21.3, 11.64, -0.5, 4), (49.4, 12.14, -0.1, 43), (87.2, 6.52, -2.26, 57)]),
  (-0.98, 12.51, -0.24, (21.3, 11.64, -0.45, 4), [(21.3, 11.64, -0.45, 4), (49.4, 12.14, -0.13, 43), (86.8, 6.39, -2.23, 57)]),
  (-0.92, 12.49, -0.25, (21.2, 11.62, -0.45, 4), [(21.2, 11.62, -0.45, 4), (49.4, 12.12, -0.13, 43), (86.5, 6.37, -2.23, 57)]),
  (-0.88, 12.48, -0.26, (21.1, 11.61, -0.41, 4), [(21.1, 11.61, -0.41, 4), (49.3, 12.11, -0.16, 43), (86.2, 6.24, -2.2, 57)]),
  (-0.83, 12.46, -0.25, (21.0, 11.59, -0.38, 4), [(21.0, 11.59, -0.38, 4), (49.3, 11.97, -0.43, 43)]),
  (-0.78, 12.46, -0.25, (21.0, 11.58, -0.38, 4), [(21.0, 11.58, -0.38, 4), (49.2, 11.96, -0.43, 43)]),
  (-0.73, 12.43, -0.26, (21.0, 11.57, -0.35, 4), [(21.0, 11.57, -0.35, 4), (49.3, 11.94, -0.51, 43)]),
  (-0.68, 12.4, -0.23, (20.9, 11.53, -0.37, 4), [(20.9, 11.53, -0.37, 4), (49.1, 11.9, -0.56, 43)]),
  (-0.63, 12.39, -0.23, (20.9, 11.52, -0.37, 4), [(20.9, 11.52, -0.37, 4), (49.1, 11.89, -0.56, 43)]),
  (-0.58, 12.38, -0.24, (20.9, 11.64, -0.15, 4), [(20.9, 11.64, -0.15, 4), (49.1, 11.89, -0.56, 43)]),
  (-0.53, 12.36, -0.25, (20.8, 11.62, -0.06, 4), [(20.8, 11.62, -0.06, 4), (49.1, 11.87, -0.51, 43)]),
  (-0.48, 12.34, -0.23, (20.7, 11.59, -0.06, 4), [(20.7, 11.59, -0.06, 4), (49.1, 11.84, -0.51, 43)]),
  (-0.43, 12.33, -0.23, (20.8, 11.58, -0.08, 4), [(20.8, 11.58, -0.08, 4), (49.0, 11.7, -0.72, 43)]),
  (-0.38, 12.31, -0.24, (20.8, 11.57, -0.12, 4), [(20.8, 11.57, -0.12, 4), (49.0, 11.69, -0.76, 43)]),
  (-0.33, 12.3, -0.24, (20.7, 11.55, -0.12, 4), [(20.7, 11.55, -0.12, 4), (49.0, 11.67, -0.76, 43)]),
  (-0.28, 12.27, -0.24, (20.6, 11.53, -0.16, 4), [(20.6, 11.53, -0.16, 4), (48.9, 11.53, -0.95, 43)]),
  (-0.23, 12.26, -0.23, (20.5, 11.51, -0.22, 4), [(20.5, 11.51, -0.22, 4), (48.9, 11.51, -0.98, 43)]),
  (-0.18, 12.25, -0.23, (20.5, 11.5, -0.25, 4), [(20.5, 11.5, -0.25, 4), (48.8, 11.37, -1.13, 43)]),
  (-0.11, 12.23, -0.24, (20.5, 11.48, -0.26, 4), [(20.5, 11.48, -0.26, 4), (48.8, 11.23, -1.32, 43)]),
  (-0.08, 12.22, -0.25, (20.5, 11.47, -0.26, 4), [(20.5, 11.47, -0.26, 4), (48.8, 11.22, -1.32, 43)]),
  (-0.03, 12.22, -0.25, (20.4, 11.47, -0.26, 4), [(20.4, 11.47, -0.26, 4), (48.7, 11.1, -1.49, 43)]),
  (0.02, 12.23, -0.27, (20.4, 11.48, -0.26, 4), [(20.4, 11.48, -0.26, 4), (48.6, 11.1, -1.49, 43)]),
  (0.07, 12.21, -0.29, (20.4, 11.47, -0.21, 4), [(20.4, 11.47, -0.21, 4), (48.5, 11.09, -1.36, 43)]),
  (0.12, 12.19, -0.26, (20.3, 11.31, -0.46, 4), [(20.3, 11.31, -0.46, 4), (48.4, 10.94, -1.43, 43)]),
  (0.17, 12.19, -0.29, (20.2, 11.31, -0.46, 4), [(20.2, 11.31, -0.46, 4), (48.4, 10.94, -1.43, 43)]),
  (0.22, 12.16, -0.27, (20.1, 11.29, -0.52, 4), [(20.1, 11.29, -0.52, 4), (48.4, 10.79, -1.54, 43)]),
  (0.27, 12.13, -0.28, (20.2, 11.27, -0.55, 4), [(20.2, 11.27, -0.55, 4), (48.3, 10.64, -1.69, 43)]),
  (0.32, 12.1, -0.25, (20.1, 11.23, -0.55, 4), [(20.1, 11.23, -0.55, 4), (48.2, 10.6, -1.69, 43)]),
  (0.37, 12.08, -0.25, (20.0, 11.21, -0.59, 4), [(20.0, 11.21, -0.59, 4), (48.1, 10.46, -1.86, 43)]),
  (0.42, 12.06, -0.25, (20.0, 11.19, -0.57, 4), [(20.0, 11.19, -0.57, 4), (48.1, 10.44, -1.75, 43)]),
  (0.47, 12.03, -0.26, (20.0, 11.16, -0.57, 4), [(20.0, 11.16, -0.57, 4), (48.0, 10.41, -1.75, 43)]),
  (0.52, 12.0, -0.24, (19.9, 11.13, -0.57, 4), [(19.9, 11.13, -0.57, 4), (47.9, 10.26, -1.79, 43)]),
  (0.57, 12.0, -0.27, (19.9, 11.12, -0.56, 4), [(19.9, 11.12, -0.56, 4), (47.7, 10.12, -1.88, 43)]),
  (0.63, 11.97, -0.25, (19.8, 11.1, -0.52, 4), [(19.8, 11.1, -0.52, 4), (47.6, 10.1, -1.71, 43)]),
  (0.67, 11.95, -0.27, (19.8, 11.08, -0.52, 4), [(19.8, 11.08, -0.52, 4), (47.5, 10.08, -1.71, 43)]),
  (0.73, 11.92, -0.26, (19.8, 11.05, -0.51, 4), [(19.8, 11.05, -0.51, 4), (47.4, 9.93, -1.74, 43)]),
  (0.77, 11.91, -0.26, (19.7, 11.04, -0.5, 4), [(19.7, 11.04, -0.5, 4), (47.4, 9.79, -1.82, 43)]),
  (0.82, 11.89, -0.26, (19.6, 11.02, -0.5, 4), [(19.6, 11.02, -0.5, 4), (47.3, 9.77, -1.82, 43)]),
  (0.87, 11.88, -0.27, (19.6, 11.01, -0.48, 4), [(19.6, 11.01, -0.48, 4), (47.2, 9.76, -1.67, 43)]),
  (0.92, 11.85, -0.26, (19.5, 10.97, -0.48, 4), [(19.5, 10.97, -0.48, 4), (47.0, 9.6, -1.7, 43)]),
  (0.97, 11.84, -0.28, (19.5, 10.97, -0.48, 4), [(19.5, 10.97, -0.48, 4), (46.9, 9.59, -1.7, 43)]),
  (1.02, 11.81, -0.29, (19.5, 10.95, -0.46, 4), [(19.5, 10.95, -0.46, 4), (46.8, 9.57, -1.54, 43)]),
  (1.07, 11.79, -0.29, (19.4, 10.92, -0.45, 4), [(19.4, 10.92, -0.45, 4), (46.7, 9.42, -1.58, 43)]),
  (1.12, 11.76, -0.26, (19.4, 10.89, -0.45, 4), [(19.4, 10.89, -0.45, 4), (46.6, 9.39, -1.58, 43)]),
  (1.17, 11.75, -0.27, (19.4, 10.88, -0.47, 4), [(19.4, 10.88, -0.47, 4), (46.4, 9.38, -1.47, 43)]),
  (1.22, 11.74, -0.28, (19.3, 10.87, -0.44, 4), [(19.3, 10.87, -0.44, 4), (46.4, 9.37, -1.27, 43)]),
  (1.27, 11.72, -0.29, (19.2, 10.85, -0.44, 4), [(19.2, 10.85, -0.44, 4), (46.2, 9.35, -1.27, 43)]),
  (1.32, 11.7, -0.29, (19.3, 10.83, -0.43, 4), [(19.3, 10.83, -0.43, 4), (46.2, 9.2, -1.31, 43)]),
  (1.37, 11.68, -0.31, (19.2, 10.81, -0.43, 4), [(19.2, 10.81, -0.43, 4), (46.0, 9.18, -1.23, 43)]),
  (1.42, 11.67, -0.3, (19.1, 10.8, -0.43, 4), [(19.1, 10.8, -0.43, 4), (45.9, 9.17, -1.23, 43)]),
  (1.47, 11.64, -0.29, (19.0, 10.64, -0.64, 4), [(19.0, 10.64, -0.64, 4), (45.7, 9.01, -1.3, 43)]),
  (1.52, 11.61, -0.31, (19.0, 10.62, -0.74, 4), [(19.0, 10.62, -0.74, 4), (45.6, 8.87, -1.5, 43)]),
  (1.57, 11.58, -0.28, (19.0, 10.58, -0.74, 4), [(19.0, 10.58, -0.74, 4), (45.5, 8.83, -1.5, 43)]),
  (1.62, 11.57, -0.3, (18.9, 10.57, -0.76, 4), [(18.9, 10.57, -0.76, 4), (45.3, 8.82, -1.46, 43)]),
  (1.68, 11.54, -0.32, (18.9, 10.55, -0.72, 4), [(18.9, 10.55, -0.72, 4), (45.2, 8.67, -1.54, 43)]),
  (1.72, 11.52, -0.33, (18.9, 10.53, -0.72, 4), [(18.9, 10.53, -0.72, 4), (45.1, 8.65, -1.54, 43)]),
  (1.77, 11.5, -0.33, (18.8, 10.5, -0.68, 4), [(18.8, 10.5, -0.68, 4), (44.9, 8.62, -1.45, 43)]),
  (1.82, 11.48, -0.33, (18.8, 10.49, -0.63, 4), [(18.8, 10.49, -0.63, 4), (44.7, 8.49, -1.51, 43)]),
  (1.87, 11.46, -0.35, (18.7, 10.47, -0.63, 4), [(18.7, 10.47, -0.63, 4), (44.6, 8.47, -1.51, 43)]),
  (1.92, 11.42, -0.34, (18.6, 10.43, -0.58, 4), [(18.6, 10.43, -0.58, 4), (44.4, 8.43, -1.41, 43)]),
  (1.97, 11.4, -0.34, (18.7, 10.41, -0.59, 4), [(18.7, 10.41, -0.59, 4), (44.4, 8.28, -1.52, 43)]),
  (2.02, 11.39, -0.36, (18.6, 10.39, -0.59, 4), [(18.6, 10.39, -0.59, 4), (44.2, 8.27, -1.52, 43)]),
  (2.07, 11.37, -0.37, (18.5, 10.38, -0.55, 4), [(18.5, 10.38, -0.55, 4), (44.0, 8.13, -1.63, 43)]),
  (2.12, 11.34, -0.37, (18.4, 10.35, -0.53, 4), [(18.4, 10.35, -0.53, 4), (43.8, 8.1, -1.54, 43)]),
  (2.17, 11.33, -0.35, (18.4, 10.33, -0.53, 4), [(18.4, 10.33, -0.53, 4), (43.7, 8.08, -1.54, 43)]),
  (2.22, 11.32, -0.37, (18.4, 10.2, -0.74, 4), [(18.4, 10.2, -0.74, 4), (43.5, 7.95, -1.6, 43)]),
  (2.27, 11.31, -0.39, (18.3, 10.19, -0.76, 4), [(18.3, 10.19, -0.76, 4), (43.3, 7.81, -1.68, 43)]),
  (2.32, 11.28, -0.45, (18.2, 10.16, -0.73, 4), [(18.2, 10.16, -0.73, 4), (43.2, 7.66, -1.79, 43)]),
  (2.37, 11.25, -0.42, (18.1, 10.13, -0.73, 4), [(18.1, 10.13, -0.73, 4), (43.0, 7.63, -1.79, 43)]),
  (2.42, 11.21, -0.45, (18.2, 10.09, -0.72, 4), [(18.2, 10.09, -0.72, 4), (42.7, 7.59, -1.71, 43)]),
  (2.47, 11.19, -0.46, (18.1, 10.07, -0.7, 4), [(18.1, 10.07, -0.7, 4), (42.5, 7.45, -1.77, 43)]),
  (2.53, 11.16, -0.46, (18.0, 10.04, -0.7, 4), [(18.0, 10.04, -0.7, 4), (42.4, 7.42, -1.77, 43)]),
  (2.57, 11.13, -0.44, (17.9, 10.01, -0.67, 4), [(17.9, 10.01, -0.67, 4), (42.2, 7.26, -1.87, 43)]),
  (2.62, 11.11, -0.46, (17.9, 9.99, -0.66, 4), [(17.9, 9.99, -0.66, 4), (42.0, 7.12, -1.99, 43)]),
  (2.67, 11.11, -0.48, (17.9, 9.99, -0.66, 4), [(17.9, 9.99, -0.66, 4), (41.9, 7.11, -1.99, 43)]),
  (2.72, 11.09, -0.51, (17.8, 9.85, -0.82, 4), [(17.8, 9.85, -0.82, 4), (41.6, 6.97, -2.05, 43)]),
  (2.77, 11.06, -0.52, (17.7, 9.81, -0.86, 4), [(17.7, 9.81, -0.86, 4), (41.4, 6.81, -2.12, 43)]),
  (2.82, 11.03, -0.62, (17.6, 9.79, -0.86, 4), [(17.6, 9.79, -0.86, 4), (41.2, 6.79, -2.12, 43)]),
  (2.87, 11.01, -0.66, (17.5, 9.77, -0.84, 4), [(17.5, 9.77, -0.84, 4), (40.9, 6.64, -2.19, 43)]),
  (2.92, 10.99, -0.68, (17.5, 9.75, -0.78, 4), [(17.5, 9.75, -0.78, 4), (40.8, 6.5, -2.24, 43)]),
  (2.97, 10.94, -0.64, (17.5, 9.7, -0.78, 4), [(17.5, 9.7, -0.78, 4), (40.6, 6.45, -2.24, 43)]),
  (3.02, 10.9, -0.64, (17.4, 9.66, -0.78, 4), [(17.4, 9.66, -0.78, 4), (40.3, 6.41, -2.09, 43)]),
  (3.07, 10.87, -0.64, (17.3, 9.62, -0.78, 4), [(17.3, 9.62, -0.78, 4), (40.2, 6.25, -2.11, 43)]),
  (3.12, 10.83, -0.69, (17.2, 9.6, -0.78, 4), [(17.2, 9.6, -0.78, 4), (39.9, 6.22, -2.11, 43)]),
  (3.17, 10.8, -0.68, (17.1, 9.43, -1.01, 4), [(17.1, 9.43, -1.01, 4), (39.7, 6.06, -2.17, 43)]),
  (3.23, 10.74, -0.72, (17.2, 9.38, -1.09, 4), [(17.2, 9.38, -1.09, 4), (39.4, 6.01, -2.05, 43)]),
  (3.27, 10.71, -0.8, (17.1, 9.35, -1.09, 4), [(17.1, 9.35, -1.09, 4), (39.2, 5.97, -2.05, 43)]),
  (3.32, 10.69, -0.86, (17.0, 9.32, -1.1, 4), [(17.0, 9.32, -1.1, 4), (38.9, 5.82, -2.08, 43)]),
  (3.38, 10.65, -0.88, (16.9, 9.29, -1.04, 4), [(16.9, 9.29, -1.04, 4), (38.7, 5.79, -1.91, 43)]),
  (3.42, 10.62, -0.91, (16.9, 9.25, -1.04, 4), [(16.9, 9.25, -1.04, 4), (38.4, 5.75, -1.91, 43)]),
  (3.48, 10.56, -0.9, (16.8, 9.07, -1.2, 4), [(16.8, 9.07, -1.2, 4), (29.9, 6.32, -1.26, 3), (38.3, 5.7, -1.68, 43)]),
  (3.52, 10.54, -0.9, (16.7, 8.92, -1.5, 4), [(16.7, 8.92, -1.5, 4), (38.0, 5.67, -1.52, 43)]),
  (3.57, 10.51, -1.09, (16.6, 8.9, -1.5, 4), [(16.6, 8.9, -1.5, 4), (37.8, 5.65, -1.52, 43)]),
  (3.62, 10.46, -1.07, (16.5, 8.73, -1.72, 4), [(16.5, 8.73, -1.72, 4), (37.6, 5.6, -1.32, 43)]),
  (3.67, 10.41, -1.09, (16.4, 8.54, -1.98, 4), [(16.4, 8.54, -1.98, 4), (29.1, 6.17, -1.0, 3), (37.3, 5.54, -1.21, 43)]),
  (3.72, 10.35, -1.35, (16.3, 8.5, -1.98, 4), [(16.3, 8.5, -1.98, 4), (28.9, 6.12, -1.0, 3), (37.0, 5.5, -1.21, 43)]),
  (3.77, 10.31, -1.45, (16.3, 8.44, -1.99, 4), [(16.3, 8.44, -1.99, 4), (28.7, 6.07, -1.02, 3), (36.8, 5.44, -1.17, 43)]),
  (3.83, 10.25, -1.51, (16.2, 8.27, -2.12, 4), [(16.2, 8.27, -2.12, 4), (28.5, 6.02, -1.03, 3), (36.5, 5.39, -1.14, 43)]),
  (3.87, 10.19, -1.51, (16.1, 8.21, -2.12, 4), [(16.1, 8.21, -2.12, 4), (28.3, 5.96, -1.03, 3), (36.3, 5.33, -1.14, 43)]),
  (3.92, 10.14, -1.59, (15.9, 8.03, -2.3, 4), [(15.9, 8.03, -2.3, 4), (28.0, 5.9, -1.07, 3), (36.1, 5.28, -1.15, 43)]),
  (3.97, 10.1, -1.69, (15.8, 7.85, -2.47, 4), [(15.8, 7.85, -2.47, 4), (27.9, 5.85, -1.09, 3), (35.9, 5.23, -1.15, 43)]),
]


def recorded_frame(one, center):
  def mk(x):
    return lead(x[0], x[1], x[2], x[3])
  return SimpleNamespace(leadOne=mk(one) if one else lead(0.0, status=False), leadsCenter=[mk(x) for x in center])


def test_recorded_1201_asks_early_and_eases_in():
  p, cap = l2.Lead2Predecel(DT), l2.PredecelCap(DT)
  first, on, previous = None, [], RECORDED_1201[0][2]
  for t, v_ego, command, one, center in RECORDED_1201:
    need = p.update(recorded_frame(one, center), v_ego, True, t, t)
    out = cap.apply(command, previous, need)
    assert out <= command and out >= min(command, previous - l2.JERK * DT - 1e-9)
    previous = out
    if p.active:
      first = t if first is None else first
      on.append((t, out, p.target, p.b_track_id))
  # 43's aLeadK passes -1.0 just before 0 s: on 0.4 s later, about 4 s before openpilot's -2.7
  assert first is not None and 0.0 <= first <= 0.6
  # on to the end, through track 3 showing up between the lead and 43 from +3.48 s
  assert len(on) == sum(1 for r in RECORDED_1201 if r[0] >= first)
  assert {b for *_, b in on} == {3, 43}
  # the need from 43's braking reaches -1.0; openpilot itself was still at -0.3 to -0.5 then
  assert min(target for _, _, target, _ in on) == pytest.approx(l2.LIMIT_MIN)
  assert min(out for t, out, _, _ in on if t <= 2.5) < -0.9


def planner_methods():
  tree = ast.parse((LIB / 'longitudinal_planner.py').read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LongitudinalPlanner')
  return {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}


class FakeDecision:
  def __init__(self, need=-0.6):
    self.need, self.calls, self.resets = need, [], 0

  def update(self, radar_state, v_ego, allowed, t_radar, now, radar_ok=True):
    self.calls.append((allowed and radar_ok, t_radar))
    self.last = (allowed, radar_ok, now)
    return self.need if allowed and radar_ok else None

  def reset(self):
    self.resets += 1


def planner_hook():
  ns = {'math': math, 'time': time, 'RADAR_UNSURE_V': l2.RADAR_UNSURE_V}
  method = planner_methods()['apply_lead2_predecel']
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(LIB / 'longitudinal_planner.py'), 'exec'), ns)
  hook = ns['apply_lead2_predecel']

  def step(self, sm, carrot=None, reset_state=False, slow=False):
    hook(self, sm, carrot or CARROT, reset_state, slow)
    # the last line of LongitudinalPlanner.update
    self.lead2_predecel_previous = float(self.output_a_target) if self.lead2_predecel_live else None
  return step


def make_planner(need=-0.6, **kw):
  coasting = SimpleNamespace(resets=0)
  coasting.reset = lambda: setattr(coasting, 'resets', coasting.resets + 1)
  base = dict(lead2_predecel_enabled=True, e2e_1p0=False, mpc=SimpleNamespace(mode='acc'), output_should_stop=False, dt=DT,
              lead2_predecel=FakeDecision(need), lead2_predecel_cap=l2.PredecelCap(DT), lead2_predecel_previous=None,
              lead2_predecel_live=False, lead2_predecel_cut=0.0,
              output_a_target=0.4, output_v_target_now=V + 0.5, output_j_target_now=0.5, a_desired=0.4,
              coasting_target=0.2, coasting=coasting)
  return SimpleNamespace(**(base | kw))


class SM(dict):
  def __init__(self, valid=True, alive=True, **cs):
    base = dict(gasPressed=False, brakePressed=False, standstill=False, leftBlinker=False, rightBlinker=False, vEgo=V,
                aEgo=0.3, ascmPathDataInvalid=False)
    super().__init__(carState=SimpleNamespace(**(base | cs)),
                     radarState=SimpleNamespace(liveTracksMonoTime=123_400_000_000))
    self.valid = {'radarState': valid}
    self.alive = {'radarState': alive}
    self.logMonoTime = {'radarState': 123_450_000_000}


CARROT = SimpleNamespace(lane_change_active=False)


def plan(self, a=0.4):
  self.output_a_target, self.output_v_target_now, self.output_j_target_now, self.a_desired = a, V + 0.5, 0.5, a


def test_planner_caps_the_final_target():
  step, self = planner_hook(), make_planner()
  step(self, SM())
  # timed on the liveTracks radarState was built from, not radarState's own header
  assert self.lead2_predecel.calls[-1] == (True, 123.4)
  # starts from aEgo (0.3), 1.5 m/s^3 down
  assert self.output_a_target == pytest.approx(0.3 - l2.JERK * DT)
  assert self.lead2_predecel_cut == pytest.approx(0.4 - self.output_a_target)
  assert self.a_desired == self.output_a_target
  assert self.output_v_target_now == pytest.approx(V + self.output_a_target * DT)
  assert self.output_j_target_now == pytest.approx(-l2.JERK)
  assert self.coasting_target == 0.0 and self.coasting.resets == 1
  for _ in range(40):
    plan(self)
    step(self, SM())
  assert self.output_a_target == pytest.approx(-0.6) and self.lead2_predecel_previous == pytest.approx(-0.6)
  # the plan braking harder wins and is left as it is (Codex review 1 #6)
  plan(self, -1.5)
  step(self, SM())
  assert (self.output_a_target, self.output_v_target_now, self.output_j_target_now, self.a_desired) == (-1.5, V + 0.5, 0.5, -1.5)
  assert self.lead2_predecel_cut == 0.0


def test_planner_rests_while_the_radar_is_told_a_wrong_speed():
  # radard takes the car ahead of the lead out then: nothing may hold on to its last need (Codex review 12-25 #7)
  step, self = planner_hook(), make_planner()
  step(self, SM(vEgo=l2.RADAR_UNSURE_V - 0.1, ascmPathDataInvalid=True))
  assert self.lead2_predecel_live and self.output_a_target < 0.4
  plan(self)
  step(self, SM(vEgo=l2.RADAR_UNSURE_V, ascmPathDataInvalid=True))
  assert not self.lead2_predecel_live and self.output_a_target == 0.4
  assert self.lead2_predecel.resets == 1 and self.lead2_predecel_cut == 0.0


def test_planner_hands_radar_outages_over_as_such():
  # Codex review 3 #1: invalid or not alive radarState is radar_ok=False, not a turn-signal style let-go
  for sm in (SM(valid=False), SM(alive=False)):
    step, self = planner_hook(), make_planner()
    step(self, sm)
    assert self.lead2_predecel.last[:2] == (True, False)
  step, self = planner_hook(), make_planner()
  step(self, SM(leftBlinker=True))
  assert self.lead2_predecel.last[:2] == (False, True)
  # now is on time.monotonic(), the clock radarState's logMonoTime is stamped on
  before = time.monotonic()
  step(self, SM())
  assert before <= self.lead2_predecel.last[2] <= time.monotonic()


def test_radar_measurement_is_stamped_on_the_planner_clock():
  # the age check (now - liveTracksMonoTime) relies on this: radarcan publishes liveTracks with messaging.new_message,
  # and radard_dpath records the liveTracks each radarState was built from
  root = Path(__file__).resolve().parents[3]
  assert "'logMonoTime': int(time.monotonic() * 1e9)" in (root / 'cereal/messaging/__init__.py').read_text()
  radarcan = (root / 'selfdrive/carrot/radar/radarcan.py').read_text()
  assert radarcan.count("messaging.new_message('liveTracks')") == radarcan.count("pm.send('liveTracks'") >= 1
  radard = (root / 'selfdrive/carrot/radar/radard_dpath.py').read_text()
  assert 'self.radar_state.liveTracksMonoTime = sm.logMonoTime["liveTracks"]' in radard
  assert 'radar_time_s = float(sm.logMonoTime["liveTracks"]) * 1e-9' in radard


def test_planner_eases_from_the_final_output_of_the_last_plan():
  # Codex review 1 #7: the signal stop prepare lowered the last output further; the cap starts from that
  step, self = planner_hook(), make_planner(need=-0.5)
  self.lead2_predecel_live, self.lead2_predecel_previous = True, -0.5
  plan(self, 0.4)
  step(self, SM())
  assert self.output_a_target == pytest.approx(-0.5)
  assert self.output_j_target_now == pytest.approx(0.0)


@pytest.mark.parametrize('sm, carrot, slow, attr', [
  (SM(leftBlinker=True), CARROT, False, None),
  (SM(rightBlinker=True), CARROT, False, None),
  (SM(), SimpleNamespace(lane_change_active=True), False, None),
  (SM(), CARROT, True, None),
  (SM(valid=False), CARROT, False, None),
  (SM(alive=False), CARROT, False, None),
  (SM(), CARROT, False, ('output_should_stop', True)),
  (SM(), CARROT, False, ('mpc', SimpleNamespace(mode='blended'))),
])
def test_planner_eases_back_out_when_not_allowed(sm, carrot, slow, attr):
  step, self = planner_hook(), make_planner()
  for _ in range(30):
    plan(self)
    step(self, SM())
  capped = self.output_a_target
  if attr:
    setattr(self, *attr)
  plan(self)
  step(self, sm, carrot, False, slow)
  assert self.lead2_predecel.calls[-1][0] is False
  assert self.output_a_target == pytest.approx(capped + l2.RELEASE_JERK * DT)
  assert self.output_j_target_now == pytest.approx(l2.RELEASE_JERK)  # Codex review 1 #10


@pytest.mark.parametrize('sm, reset_state, enabled', [
  (SM(gasPressed=True), False, True), (SM(brakePressed=True), False, True),
  (SM(standstill=True), False, True), (SM(), True, True), (SM(), False, False), (SM(vEgo=math.nan), False, True),
])
def test_planner_drops_it_on_driver_input_or_reset(sm, reset_state, enabled):
  step, self = planner_hook(), make_planner()
  for _ in range(30):
    plan(self)
    step(self, SM())
  self.lead2_predecel_enabled = enabled
  plan(self)
  step(self, sm, CARROT, reset_state)
  assert (self.output_a_target, self.output_v_target_now) == (0.4, V + 0.5)
  assert self.lead2_predecel_cap.cap is None and self.lead2_predecel_previous is None
  assert self.lead2_predecel.resets == 1 and self.lead2_predecel_cut == 0.0


def test_planner_reads_the_toggle_with_the_coasting_param():
  update = planner_methods()['update']
  assert isinstance(update.body[1], ast.If)
  src = ast.unparse(update.body[1])
  assert 'coasting_param_time' in src and 'LEAD2_PREDECEL_PARAM' in src and 'lead2_predecel_supported' in src
  # CutInEarlyBrake and ExperimentalAutospeed are read in the same block (cutin_early_brake.py, autospeed.py); their
  # toggles are off here
  ns = {'LEAD2_PREDECEL_PARAM': l2.LEAD2_PREDECEL_PARAM, 'CUTIN_EARLY_PARAM': 'CutInEarlyBrake',
        'AUTOSPEED_PARAM': 'ExperimentalAutospeed', 'coasting_percent': lambda v: v}
  for supported, stored, enabled in ((True, 1, True), (True, 0, False), (False, 1, False)):
    self = SimpleNamespace(coasting_param_time=1.0, lead2_predecel_supported=supported, cutin_early_supported=supported,
                           params=SimpleNamespace(get_int=lambda k, s=stored: s if k == l2.LEAD2_PREDECEL_PARAM else 0))
    exec(compile(ast.Module(body=[update.body[1]], type_ignores=[]), 'planner', 'exec'), ns | {'self': self})
    assert self.lead2_predecel_enabled is enabled


def test_planner_applies_it_after_the_plan_and_leaves_the_cutin_path():
  update = planner_methods()['update']
  src = ast.unparse(update)
  coasting = src.index('self.update_coasting(')
  lead2 = src.index('self.apply_lead2_predecel(sm, carrot, reset_state, force_slow_decel)')
  prepare = src.index('self.apply_signal_stop_prepare(')
  assert coasting < lead2 < prepare
  assert 'apply_cutin_predecel_accel_limit(accel_limits_turns[1], mpc_init_a, cutin_predecel_limit)' in src
  # mpc_init_a is the ACC plan's own accel; only the openpilot 1.0 structure (ExperimentalAutospeed) starts from the output
  assert 'mpc_init_a = float(self.output_a_target) if self.e2e_1p0 else self.a_desired' in src
  assert 'force_slow_decel, coasting_turn_blocked, cutin_predecel_limit)' in src
  # the final output, after the signal prepare and the Bolt hook, is what the next plan eases from (CutInEarlyBrake's
  # and lead_model_stop's previous are the same final output, set right after it)
  last = ast.unparse(update.body[-4])
  assert last == 'self.lead2_predecel_previous = float(self.output_a_target) if self.lead2_predecel_live else None'
  assert ast.unparse(update.body[-3]) == 'self.cutin_early_previous = float(self.output_a_target) if self.cutin_early_live else None'
  assert ast.unparse(update.body[-2]) == \
    'self.lead_model_stop_previous = float(self.output_a_target) if self.lead_model_stop_supported else None'
  # then the 1.0 structure integrates the same final output into its own state (ACC is untouched)
  assert isinstance(update.body[-1], ast.If) and ast.unparse(update.body[-1].test) == 'self.e2e_1p0'
