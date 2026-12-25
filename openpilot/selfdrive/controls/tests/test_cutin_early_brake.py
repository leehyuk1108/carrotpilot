"""CutInEarlyBrake (cutin_early_brake.py): the pure module, and its hook in LongitudinalPlanner run without the native
MPC (as test_lead2_predecel.py does). Cases follow the failure scenarios Codex wrote from the requirements before the
implementation (2026-12-07)."""
import ast
import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib import cutin_early_brake as ce
from openpilot.selfdrive.controls.lib import lead2_predecel as l2

DT = 0.05
RADAR_DT = 1.0 / 15.0
ROOT = Path(__file__).resolve().parents[3]
LIB = ROOT / 'selfdrive' / 'controls' / 'lib'
T = 100.0  # the measurement where the base approach first meets every condition


def lead(tid, d, dp, vr, status=True, radar=True, v_lead=None, y=None):
  x = SimpleNamespace(radarTrackId=tid, dRel=d, dPath=dp, vRel=vr, status=status, radar=radar)
  if v_lead is not None:
    x.vLead = v_lead
  if y is not None:
    x.yRel = y
  return x


def no_lead():
  return SimpleNamespace(status=False, radar=False, radarTrackId=-1, dRel=0.0)


def frame(tracks=(), one=None, two=None, dup=False):
  """radarState with each track in the list radard puts it in (|dPath| < 1.8 center, else by side)."""
  left, center, right = [], [], []
  for x in tracks:
    (center if abs(x.dPath) < 1.8 else left if x.dPath > 0 else right).append(x)
    if dup:
      (left if x.dPath > 0 else right).append(x)
  return SimpleNamespace(leadsLeft=left, leadsCenter=center, leadsRight=right, leadOne=one or no_lead(),
                         leadTwo=two or no_lead())


def base_track(t, side=1.0, tid=7, v_rel=-1.0, d_at_t=15.0, rate=0.55):
  """Codex's base approach: |dPath| = 2.65 - rate * (t - T) from T - 2 s (3.75 m before), on inward after T; dRel 15 m
  at T, closing at -v_rel."""
  dp = 2.65 - rate * (max(t, T - 2.0) - T)
  return lead(tid, d_at_t + v_rel * (t - T), side * dp, v_rel)


class Feed:
  """The planner at 20 Hz; a new radar measurement at 15 Hz, held in between (radard republishes it)."""

  def __init__(self, t0=T - 2.2):
    self.p = ce.CutInEarlyBrake(DT)
    self.now = t0
    self.t_radar = t0
    self.radar_k = 0

  def step(self, make, v_ego=14.0, allowed=True, signal=False, radar_ok=True, fresh=None, held_make=None):
    """make(t) -> radarState for a new measurement at t; held_make(t_radar) for a republish (default: make(t_radar))."""
    self.now = round(self.now + DT, 6)
    t_next = round((self.radar_k + 1) * RADAR_DT + (T - 2.2), 6)
    is_new = self.now >= t_next - 1e-9 if fresh is None else fresh
    if is_new:
      self.radar_k += 1
      self.t_radar = t_next if fresh is None else self.now
      rs = make(self.t_radar)
    else:
      rs = (held_make or make)(self.t_radar)
    return self.p.update(rs, v_ego, allowed, signal, self.t_radar, self.now, radar_ok=radar_ok)

  def run_until(self, t_end, make, **kw):
    out = []
    while self.now < t_end - 1e-9:
      need = self.step(make, **kw)
      out.append((self.now, self.t_radar, need))
    return out


def first_on(rows):
  return next(((now, tr, need) for now, tr, need in rows if need is not None), None)


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_base_approach_turns_on_at_the_line_on_either_side(side):
  f = Feed()
  rows = f.run_until(T + 1.0, lambda t: frame([base_track(t, side)]))
  now, t_radar, need = first_on(rows)
  # not before the measurement at the line (T), on from the first plan that has it (within one radar period)
  assert T - 1e-6 <= t_radar < T + RADAR_DT + 1e-6
  assert ce.LIMIT_STRONG <= need <= ce.LIMIT_WEAK
  assert need == pytest.approx(ce.needed_accel(15.0 - (t_radar - T), -1.0, 14.0), abs=1e-6)
  assert f.p.track_id == 7


def test_float32_line_still_passes():
  # radarState carries Float32: 2.65 arrives as 2.6500000953674316
  f32 = 2.6500000953674316
  assert f32 > 2.65
  f = Feed()
  rows = f.run_until(T + 0.01, lambda t: frame([lead(7, base_track(t).dRel, f32 if t >= T - 1e-9 else base_track(t).dPath, -1.0)]))
  assert first_on(rows) is not None


def approach(dps, d=15.0, v_rel=-1.0, tid=7):
  """A track whose dPath at measurement k (from T - 2.2 s) is dps(k_time)."""
  return lambda t: frame([lead(tid, d + v_rel * (t - T), dps(t), v_rel)])


def ramp(start, end, t0, t1):
  def dp(t):
    if t <= t0:
      return start
    if t >= t1:
      return end
    return start + (end - start) * (t - t0) / (t1 - t0)
  return dp


@pytest.mark.parametrize('inward, fires', [(0.4, False), (0.6, True)])
def test_needs_half_a_metre_inward_over_the_last_second(inward, fires):
  # at 3.0 m until T - 1 s, then straight in to 2.6 by... ending inward m in from where it was 1 s before
  dp = ramp(2.6 + inward, 2.6, T - 1.0, T)
  def pre(t):
    return 3.0 if t < T - 1.2 else dp(t)
  rows = Feed().run_until(T + 0.05, approach(pre))
  assert (first_on(rows) is not None) == fires


@pytest.mark.parametrize('inward, fires', [(0.50, True), (0.49, False)])
def test_the_inward_motion_is_measured_over_the_whole_second(inward, fires):
  # Codex review 2026-12-07 #2: at 15 Hz the ~10 Hz thinning ends 0.93 s back; the net motion is from the oldest
  # measurement in the second
  rows = Feed().run_until(T + 0.5, approach(ramp(3.0, 3.0 - inward, T - 1.0, T)))
  assert (first_on(rows) is not None) == fires


def test_staying_put_is_not_coming_in():
  # Codex review 2026-12-07 #2: 0.6 m in over the second, but in one jump with the car staying put otherwise
  def dp(t):
    return 3.2 if t < T - 0.45 else 2.6
  assert first_on(Feed().run_until(T + 0.5, approach(dp))) is None


def hover_then_in(t, wobble=0.004):
  # out at 3.3, then holding at 2.95 with a few mm of radar noise, then in to 2.43 over the last 0.45 s before T
  if t < T - 1.2:
    return 3.3
  if t < T - 0.45:
    k = round((t - (T - 2.2)) / RADAR_DT)
    return 2.95 + (wobble if k % 2 else -wobble)
  return ramp(2.95, 2.43, T - 0.45, T)(t)


def test_holding_with_a_few_mm_of_noise_before_coming_in_is_not_enough():
  # Codex review 2026-12-07 (2nd): a car that holds by the line with mm noise and then comes in has too few steps in.
  # 12/05 16:50 (000002af, track 48) looked like this; its first request came with openpilot long off, so it is no
  # evidence for a looser rule
  assert first_on(Feed().run_until(T + 0.5, approach(hover_then_in))) is None


def test_turning_back_out_is_not_a_cut_in():
  # Codex review 2026-12-07 (2nd): steps of +16, +16, +16, +13, -1.5, -1.5, -1.5 cm: 56.5 cm in, but turning back out
  steps = (0.16, 0.16, 0.16, 0.13, -0.015, -0.015, -0.015)
  ends = [3.2 - sum(steps[:i]) for i in range(len(steps) + 1)]
  def dp(t):
    if t < T - 0.7:
      return 3.2
    k = min(int((t - (T - 0.7)) / 0.1), len(steps))
    return ends[k]
  assert first_on(Feed().run_until(T + 0.5, approach(dp))) is None


def test_two_jumps_with_the_car_staying_put_otherwise_are_not_a_cut_in():
  # Codex review 2026-12-07 #2: 2 of 7 steps in (0.3 m each), the car staying put otherwise
  def dp(t):
    return 3.3 if t < T - 1.2 else 3.0 if t < T - 0.6 else 2.7 if t < T - 0.25 else 2.4
  assert first_on(Feed().run_until(T + 0.5, approach(dp))) is None


def test_needs_it_to_come_steadily_inward():
  # the same 0.6 m in over the second, but every other step goes out by 0.1 m: mostly noise, not a cut-in
  def dp(t):
    k = round((t - (T - 2.2)) / RADAR_DT)
    return ramp(3.2, 2.6, T - 1.0, T)(t) + (0.12 if k % 4 in (1, 2) else 0.0)
  assert first_on(Feed().run_until(T + 0.05, approach(dp))) is None


def test_must_have_come_from_the_next_lane():
  # hovering near the line, never 2.9 m out in the last 2 s
  dp = ramp(2.85, 2.3, T - 1.0, T)
  assert first_on(Feed().run_until(T + 0.05, approach(dp))) is None


@pytest.mark.parametrize('v_ego, d, v_rel, fires', [
  (4.0, 7.0, -1.5, True),          # 4 m/s is enough (tg 1.75, ttc 4.7, vLead 2.5)
  (3.99, 7.0, -1.5, False),
  (14.0, 6.99, -1.0, False),       # d below 7 m: side reflections of a car being passed
  (14.0, 25.01, -10.0, False),
  (14.0, 25.0, -10.0, True),
  (14.0, 15.0, -12.01, False),     # vLead below 2 m/s: stopped or oncoming
  (14.0, 15.0, -12.0, True),
  (10.0, 14.99, 0.0, True),        # tg 1.499
  (10.0, 15.0, -3.01, True),       # ttc 4.98
  (10.0, 15.0, -3.0, False),       # tg 1.5 and ttc 5.0: neither below
  (10.0, 15.0, 1.0, False),        # pulling away
  (30.0, 20.0, 2.0, True),         # pulling away at 2 m/s is still answered (the Traverse's bound is below)
  (30.0, 20.0, 2.01, False),
])
def test_range_and_risk_bounds(v_ego, d, v_rel, fires):
  # the range held where it is (a range step of up to 0.8 m per measurement is within SERIES_JUMP_D)
  dp = ramp(3.2, 2.6, T - 1.0, T)
  def make(t):
    return frame([lead(7, d, dp(t), v_rel)])
  rows = Feed().run_until(T + 0.02, make, v_ego=v_ego)
  assert (first_on(rows) is not None) == fires


@pytest.mark.parametrize('one, fires', [
  (None, True),
  (lead(3, 13.0, 0.0, 0.0), True),        # 13 = 15 - 2: not more than 2 m nearer
  (lead(3, 12.99, 0.0, 0.0), False),      # a lead nearer by more than 2 m: this car changes nothing
  (lead(3, 12.99, 0.0, 0.0, radar=False), False),  # a camera-only lead counts for the distance too
])
def test_a_nearer_lead_blocks(one, fires):
  rows = Feed().run_until(T + 0.02, lambda t: frame([lead(7, 15.0, ramp(3.2, 2.6, T - 1.0, T)(t), -1.0)], one=one))
  assert (first_on(rows) is not None) == fires


@pytest.mark.parametrize('which', ['one', 'two'])
def test_a_car_openpilot_already_took_is_left_to_it(which):
  def make(t):
    x = lead(7, 15.0, ramp(3.2, 2.6, T - 1.0, T)(t), -1.0)
    me = lead(7, 15.0, 0.0, -1.0)
    return frame([x], **{which: me})
  assert first_on(Feed().run_until(T + 0.5, make)) is None


def on_feed(t_end=T + 0.1, **kw):
  f = Feed()
  rows = f.run_until(t_end, lambda t: frame([base_track(t)]), **kw)
  assert first_on(rows) is not None and f.p.active
  return f


def test_hands_over_once_openpilot_takes_it_and_does_not_come_back():
  f = on_feed()
  def held(tr):
    return frame([base_track(tr)], one=lead(7, base_track(tr).dRel, base_track(tr).dPath, -1.0))
  # the camera frame radard rebuilt the same measurement from took it as the lead: off from that plan
  assert f.step(lambda t: frame([base_track(t)]), fresh=False, held_make=held) is None
  assert not f.p.active
  # the match flickers off again: no new start for the same approach
  rows = f.run_until(T + 1.5, lambda t: frame([base_track(t)]))
  assert all(need is None for *_, need in rows)


def test_lets_go_when_it_goes_back_out():
  f = on_feed()
  # 0.3 m back out from the closest it came
  closest = abs(base_track(f.t_radar).dPath)
  def back(t):
    return frame([lead(7, base_track(t).dRel, closest + 0.31, -1.0)])
  rows = f.run_until(f.now + 0.3, back)
  assert rows[-1][2] is None and not f.p.active


def test_lets_go_after_its_time_limit():
  f = Feed()
  # stays at the line (dPath held at 2.0 after T): never taken, never out
  def make(t):
    return frame([lead(7, 15.0, ramp(3.2, 2.0, T - 1.0, T + 0.4)(t) if t < T + 0.4 else 2.0, -0.1)])
  rows = f.run_until(T + 4.0, make)
  on = [now for now, _, need in rows if need is not None]
  assert on and on[-1] - on[0] == pytest.approx(ce.MAX_ACTIVE_S, abs=0.1)
  assert all(need is None for now, _, need in rows if now > on[-1])


def test_a_car_missing_from_a_measurement_is_let_go_and_forgotten():
  # Codex review 2026-12-07 #1: hidden behind a nearer car on its side (or lost) in one measurement: off from it, and
  # back already 2.2 m out it does not turn on again from the old history
  f = on_feed()
  def hidden(t):
    return frame([lead(9, 10.0, 3.6, 0.0)])
  rows = f.run_until(f.now + 0.1, hidden)
  assert rows[-1][2] is None and not f.p.active and 7 not in f.p.tracks
  def back(t):
    return frame([lead(7, base_track(t).dRel, 2.2, -1.0)])
  assert all(need is None for *_, need in f.run_until(f.now + 1.5, back))


def test_a_history_is_not_stitched_across_a_missing_measurement():
  # the base approach missing from one measurement 0.4 s before the line: what is left after it never was 2.9 m out
  def make(t):
    return frame([] if abs(t - (T - 0.4)) < RADAR_DT / 2 else [base_track(t)])
  assert first_on(Feed().run_until(T + 0.5, make)) is None


@pytest.mark.parametrize('jump', ['range', 'side', 'speed'])
def test_an_id_on_another_car_starts_a_new_history(jump):
  def make(t):
    x = base_track(t)
    if t >= T - 0.05:
      if jump == 'range':
        x = lead(7, x.dRel + 9.0, x.dPath, -1.0)      # 9 m farther in 67 ms while closing at 1 m/s
      elif jump == 'side':
        x = lead(7, x.dRel, -2.4, -1.0)               # +3.2 -> -2.4 in one measurement
      else:
        x = lead(7, x.dRel, x.dPath, -8.0)            # -1 -> -8 m/s in one measurement (Codex review 2026-12-07 #1)
    return frame([x])
  assert first_on(Feed().run_until(T + 0.5, make)) is None


def test_the_same_track_in_two_lists_counts_once():
  f1, f2 = Feed(), Feed()
  r1 = f1.run_until(T + 0.5, lambda t: frame([base_track(t)]))
  r2 = f2.run_until(T + 0.5, lambda t: frame([base_track(t)], dup=True))
  assert first_on(r1) == first_on(r2)


def test_moving_from_the_side_list_to_center_keeps_it():
  f = Feed()
  # in at 0.55 m/s: crosses 1.8 m (center list) about 1.5 s after T, still on until taken or timed out
  rows = f.run_until(T + 2.0, lambda t: frame([base_track(t)]))
  on = [(tr, need) for _, tr, need in rows if need is not None]
  assert on[0][0] < T + 0.1 and any(abs(base_track(tr).dPath) < 1.8 for tr, _ in on)


def test_our_turn_signal_lets_go_and_blocks_for_three_seconds():
  f = on_feed()
  assert f.step(lambda t: frame([base_track(t)]), signal=True) is None
  assert not f.p.active
  t_sig = f.now
  # another car meets every condition from 2.8 s after the signal on: nothing until 3 s, then on
  def make(t):
    return frame([lead(8, 15.0, ramp(3.4, 2.6, t_sig + 1.9, t_sig + 2.9)(t), -1.0)])
  rows = f.run_until(t_sig + 3.4, make)
  now, _, _ = first_on(rows)
  assert t_sig + ce.SIGNAL_QUIET_S - 1e-6 <= now < t_sig + ce.SIGNAL_QUIET_S + 0.1 and f.p.track_id == 8


@pytest.mark.parametrize('how, blocked', [('outage', True), ('reset', True), ('control', False)])
def test_the_signal_wait_survives_an_outage_or_a_reset(how, blocked):
  # Codex review 2026-12-07 #3: our signal off 1.45 s before the base approach reaches the line, then a radar outage or
  # a reset (pedal, toggle): still nothing until 3 s after the signal. control: no signal, the outage alone
  f = Feed()
  def make(t):
    return frame([base_track(t)])
  f.run_until(T - 1.45, make, signal=how != 'control')
  if how == 'reset':
    f.p.reset()
  else:
    f.step(make, radar_ok=False)
  assert (first_on(f.run_until(T + 0.5, make)) is None) == blocked


def test_the_time_limit_runs_on_the_planner_clock():
  # Codex review 2026-12-07 #5: measurements arriving later and later (within 0.3 s) do not stretch the 2.5 s
  p = ce.CutInEarlyBrake(DT)
  def make(t):
    return frame([lead(7, 15.0, ramp(3.2, 2.0, T - 1.0, T + 0.4)(t), -0.1)])
  def delay(tm):
    return min(0.25, max(tm - T, 0.0) * 0.1)
  meas = [round(T - 2.2 + k / 15, 6) for k in range(90)]
  now, on = T - 2.2, []
  while now < T + 3.5:
    now = round(now + DT, 6)
    tm = max(m for m in meas if m + delay(m) <= now + 1e-9)
    if p.update(make(tm), 14.0, True, False, tm, now) is not None:
      on.append(now)
  assert on and on[-1] < on[0] + ce.MAX_ACTIVE_S - 1e-6 <= on[-1] + DT + 1e-6


def test_an_older_measurement_matching_it_as_lead_is_no_handover():
  # Codex review 2026-12-07 #5: only the same measurement's matching is what the MPC sees now
  f = on_feed()
  older = f.t_radar - RADAR_DT
  x = base_track(older)
  f.now = round(f.now + DT, 6)
  assert f.p.update(frame([x], one=lead(7, x.dRel, x.dPath, -1.0)), 14.0, True, False, older, f.now) is not None


@pytest.mark.parametrize('v_lead, fires', [(None, True), (2.0, True), (1.98, False), (math.nan, False)])
def test_the_message_own_lead_speed_decides(v_lead, fires):
  # Codex review 2026-12-07 #4: vEgo + vRel is 2.02 here; radard's own vLead decides, a non-finite one drops the track
  dp = ramp(3.2, 2.6, T - 1.0, T)
  def make(t):
    return frame([lead(7, 15.0, dp(t), -11.98, v_lead=v_lead)])
  assert (first_on(Feed().run_until(T + 0.02, make, v_ego=14.0)) is not None) == fires


def test_a_republished_measurement_is_no_new_observation():
  plain = first_on(Feed().run_until(T + 0.5, lambda t: frame([base_track(t)])))
  # radard rebuilds the same measurement for each camera frame with a re-projected dPath: no history moves
  def wobble(tr):
    return frame([lead(7, base_track(tr).dRel, base_track(tr).dPath + 0.3, -1.0)])
  shaken = first_on(Feed().run_until(T + 0.5, lambda t: frame([base_track(t)]), held_make=wobble))
  assert plain[1] == shaken[1] and plain[2] == pytest.approx(shaken[2])


def test_outages_end_it_and_clear_the_history():
  for kw in ({'radar_ok': False},):
    f = on_feed()
    assert f.step(lambda t: frame([base_track(t)]), **kw) is None and not f.p.active
  # no new measurement for over 0.3 s
  f = on_feed()
  for _ in range(7):
    need = f.step(lambda t: frame([base_track(t)]), fresh=False)
  assert need is None and not f.p.active and not f.p.tracks
  # a new measurement already 0.31 s old when read
  f = on_feed()
  t_new = f.t_radar + RADAR_DT
  assert f.p.update(frame([base_track(t_new)]), 14.0, True, False, t_new, t_new + 0.31) is None and not f.p.active
  # a sample from the future (another clock)
  f = on_feed()
  assert f.p.update(frame([base_track(f.t_radar)]), 14.0, True, False, f.now + 1.0, f.now + DT) is None


@pytest.mark.parametrize('bad', [{'status': False}, {'radar': False}, {'tid': -1}, {'d': math.nan}, {'dp': math.inf},
                                 {'vr': math.nan}])
def test_bad_tracks_are_skipped_and_others_still_count(bad):
  def make(t):
    good = base_track(t)
    x = base_track(t, tid=8)
    args = {'tid': 8, 'd': x.dRel, 'dp': x.dPath, 'vr': -1.0, 'status': True, 'radar': True} | bad
    return frame([lead(args['tid'], args['d'], args['dp'], args['vr'], args['status'], args['radar']), good])
  f = Feed()
  rows = f.run_until(T + 0.3, make)
  assert first_on(rows) is not None and f.p.track_id == 7
  assert set(f.p.tracks) == {7}


def test_two_cars_the_stronger_need_and_list_order_does_not_matter():
  def make(t, flip=False):
    a = lead(7, 20.0, base_track(t).dPath, -1.0)                 # tg 1.43: weak
    b = base_track(t, tid=8, d_at_t=10.0)                       # tg 0.71: strong; the same side, so the same list
    return frame([b, a] if flip else [a, b])
  r1 = Feed().run_until(T + 0.3, make)
  r2 = Feed().run_until(T + 0.3, lambda t: make(t, True))
  assert [x[2] for x in r1] == [x[2] for x in r2]
  f = Feed()
  f.run_until(T + 0.3, make)
  needs = {tid: tr.need for tid, tr in f.p.tracks.items() if tr.on}
  assert set(needs) == {7, 8} and f.p.target == min(needs.values()) and f.p.track_id == 8


def test_need_grows_with_shorter_gap_and_closing_and_stays_bounded():
  a = ce.needed_accel(22.0, 0.0, 15.0)
  b = ce.needed_accel(9.0, 0.0, 15.0)
  c = ce.needed_accel(9.0, -5.0, 15.0)
  assert ce.LIMIT_WEAK >= a > b >= c >= ce.LIMIT_STRONG
  assert ce.needed_accel(100.0, 0.0, 1.0) == ce.LIMIT_WEAK
  assert ce.needed_accel(1.0, -20.0, 30.0) == ce.LIMIT_STRONG


def test_driver_or_mode_lets_go_without_blocking():
  f = on_feed()
  assert f.step(lambda t: frame([base_track(t)]), allowed=False) is None and not f.p.active


# --- recorded: 12/06 12:45:18, 000002b6 segment 9, the car (radar track 20) cutting in from the left at 64 km/h -----


def test_recorded_1206_1245_turns_on_before_openpilot_takes_it():
  rec = json.loads((Path(__file__).parent / 'data' / 'cutin_early_1206_1245.json').read_text())
  p, cap = ce.CutInEarlyBrake(DT), l2.PredecelCap(DT)
  previous, first, taken, who = rec[0]['target'], None, None, set()
  for r in rec:
    if r['l1'] >= 0:
      one = lead(r['l1'], r['l1d'], 0.0, 0.0)
    elif r['l1d'] is not None:  # a camera-only lead still bounds the distance
      one = lead(-1, r['l1d'], 0.0, 0.0, radar=False)
    else:
      one = no_lead()
    two = lead(r['l2'], 0.0, 0.0, 0.0) if r['l2'] >= 0 else no_lead()
    rs = SimpleNamespace(leadsLeft=[lead(int(k), *v) for k, v in r['tracks'].items()], leadsCenter=[], leadsRight=[],
                         leadOne=one, leadTwo=two)
    need = p.update(rs, r['v'], True, False, r['t_radar'], r['t'])
    out = cap.apply(r['target'], previous, need)
    assert out <= r['target'] + 1e-9
    previous = out
    if need is not None:
      who.add(p.track_id)
      first = r['t'] if first is None else first
    if taken is None and 20 in (r['l1'], r['l2']):
      taken = r['t']
  assert who == {20}, 'only the car that cut in'
  assert first is not None and taken is not None and taken - first > 0.5


# --- recorded: the Traverse on 12/14-15 (000002fd, 00000301), every moment the rule as installed turned on -------
# Device replay of the logged radarState with the planner's gating (/data/tmp/ce_replay2.py, 2026-12-15): it turned on
# at the 7 logged moments; 2 of those cars then became the lead, 5 never did (19:14:46 and 19:14:57 are the reported
# braking). Raw radar [dRel, dPath, vRel, yRel], 2.6 s before to 2.0 s after (19:19:30: 2.6 s, it became the lead
# 2.0 s on), times from that moment.

TRAVERSE_1214 = json.loads((Path(__file__).parent / 'data' / 'cutin_early_traverse_1214.json').read_text())
CUT_INS_1214 = {'1838_38', '1919_30'}


def replay_1214(name, profile):
  """(planner time it first turned on, the tracks it turned on for, planner time the car became leadOne/leadTwo)."""
  rec = TRAVERSE_1214[name]
  p = ce.CutInEarlyBrake(DT, profile)
  first, who, taken = None, set(), None
  for r in rec['frames']:
    now, t_radar = 1000.0 + r['t'], 1000.0 + r['tr']
    if not r.get('live', True):
      p.reset()
      if r.get('signal', False):
        p.note_signal(now)
      continue
    one = lead(r['l1'], r['l1d'], 0.0, 0.0) if r['l1'] >= 0 else no_lead()
    two = lead(r['l2'], 0.0, 0.0, 0.0) if r['l2'] >= 0 else no_lead()
    rs = frame([lead(int(k), d, dp, vr, v_lead=r['v'] + vr, y=y) for k, (d, dp, vr, y) in r['tracks'].items()],
               one=one, two=two)
    need = p.update(rs, r['v'], r.get('allowed', True), r.get('signal', False), t_radar, now)
    if need is not None:
      who.add(p.track_id)
      first = now if first is None else first
    if taken is None and rec['tid'] in (r['l1'], r['l2']):
      taken = now
  return first, who, taken


@pytest.mark.parametrize('name', sorted(TRAVERSE_1214))
def test_recorded_1214_the_rule_as_installed_turned_on(name):
  """The fixture holds what the planner saw: the default rule (as installed then) turns on for the logged car."""
  first, who, _ = replay_1214(name, ce.DEFAULT_PROFILE)
  assert first is not None and abs(first - 1000.0) < 0.15 and who == {TRAVERSE_1214[name]['tid']}


@pytest.mark.parametrize('name', sorted(TRAVERSE_1214))
def test_recorded_1214_traverse_keeps_the_cut_ins_and_drops_the_rest(name):
  first, who, taken = replay_1214(name, ce.TRAVERSE_PROFILE)
  if name in CUT_INS_1214:
    assert who == {TRAVERSE_1214[name]['tid']}, 'the car that came in'
    assert taken is not None and first < taken, 'before openpilot takes it'
  else:
    assert first is None, 'a car that never came in'


# --- the planner hook ----------------------------------------------------------------------------------------------


def planner_methods():
  tree = ast.parse((LIB / 'longitudinal_planner.py').read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LongitudinalPlanner')
  return {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}


class FakeDecision:
  def __init__(self, need=-0.6):
    self.need, self.calls, self.resets, self.signals = need, [], 0, []

  def note_signal(self, now):
    self.signals.append(now)

  def update(self, radar_state, v_ego, allowed, signal, t_radar, now, radar_ok=True):
    self.calls.append({'allowed': allowed, 'signal': signal, 't_radar': t_radar, 'now': now, 'radar_ok': radar_ok})
    return self.need if allowed and radar_ok and not signal else None

  def reset(self):
    self.resets += 1


def hooks(*names):
  ns = {'math': math, 'time': time, 'RADAR_UNSURE_V': l2.RADAR_UNSURE_V}
  methods = planner_methods()
  for name in names:
    exec(compile(ast.Module(body=[methods[name]], type_ignores=[]), str(LIB / 'longitudinal_planner.py'), 'exec'), ns)
  return [ns[n] for n in names]


def make_planner(need=-0.6, **kw):
  coasting = SimpleNamespace(resets=0)
  coasting.reset = lambda: setattr(coasting, 'resets', coasting.resets + 1)
  base = {'cutin_early_enabled': True, 'e2e_1p0': False, 'mpc': SimpleNamespace(mode='acc'), 'output_should_stop': False, 'dt': DT,
              'cutin_early': FakeDecision(need), 'cutin_early_cap': l2.PredecelCap(DT), 'cutin_early_previous': None,
              'cutin_early_live': False, 'cutin_early_cut': 0.0,
              'output_a_target': 0.4, 'output_v_target_now': 14.5, 'output_j_target_now': 0.5, 'a_desired': 0.4,
              'coasting_target': 0.2, 'coasting': coasting}
  return SimpleNamespace(**(base | kw))


class SM(dict):
  def __init__(self, valid=True, alive=True, **cs):
    base = {'gasPressed': False, 'brakePressed': False, 'standstill': False, 'leftBlinker': False, 'rightBlinker': False, 'vEgo': 14.0,
                'aEgo': 0.3, 'radarStandstillFault': False}
    super().__init__(carState=SimpleNamespace(**(base | cs)),
                     radarState=SimpleNamespace(liveTracksMonoTime=123_400_000_000))
    self.valid = {'radarState': valid}
    self.alive = {'radarState': alive}


CARROT = SimpleNamespace(lane_change_active=False)


def step_planner(self, sm, carrot=CARROT, reset_state=False, slow=False):
  (hook,) = hooks('apply_cutin_early')
  hook(self, sm, carrot, reset_state, slow)
  self.cutin_early_previous = float(self.output_a_target) if self.cutin_early_live else None


def plan(self, a=0.4):
  self.output_a_target, self.output_v_target_now, self.output_j_target_now, self.a_desired = a, 14.5, 0.5, a


def test_planner_caps_the_final_target_from_what_was_commanded():
  self = make_planner()
  step_planner(self, SM())
  assert self.cutin_early.calls[-1]['t_radar'] == pytest.approx(123.4) and self.cutin_early.calls[-1]['signal'] is False
  assert self.output_a_target == pytest.approx(0.3 - l2.JERK * DT)
  assert self.cutin_early_cut == pytest.approx(0.4 - self.output_a_target)
  assert self.a_desired == self.output_a_target
  assert self.output_v_target_now == pytest.approx(14.0 + self.output_a_target * DT)
  assert self.coasting_target == 0.0 and self.coasting.resets == 1
  for _ in range(40):
    plan(self)
    step_planner(self, SM())
  assert self.output_a_target == pytest.approx(-0.6)
  # the plan braking harder wins and is left as it is
  plan(self, -1.5)
  step_planner(self, SM())
  assert (self.output_a_target, self.output_v_target_now, self.output_j_target_now, self.a_desired) == (-1.5, 14.5, 0.5, -1.5)
  assert self.cutin_early_cut == 0.0
  # need gone: eases out at 1.0 m/s^3 from where it set the output
  self.cutin_early.need = None
  plan(self)
  self.cutin_early_previous = -0.6
  self.cutin_early_cap.cap, self.cutin_early_cap.set_last = -0.6, True
  step_planner(self, SM())
  assert self.output_a_target == pytest.approx(-0.6 + l2.RELEASE_JERK * DT)


@pytest.mark.parametrize('sm, carrot, signal', [
  (SM(leftBlinker=True), CARROT, True),
  (SM(rightBlinker=True), CARROT, True),
  (SM(), SimpleNamespace(lane_change_active=True), True),
  (SM(), CARROT, False),
])
def test_planner_passes_our_signal(sm, carrot, signal):
  self = make_planner()
  step_planner(self, sm, carrot)
  assert self.cutin_early.calls[-1]['signal'] is signal


def test_planner_keeps_it_below_the_speed_the_radar_is_doubted_from():
  from openpilot.selfdrive.carrot.radar_motion.vision_gate import SPEED_OFF
  assert l2.RADAR_UNSURE_V == SPEED_OFF
  self = make_planner()
  step_planner(self, SM(radarStandstillFault=True, vEgo=l2.RADAR_UNSURE_V - 0.1))
  assert self.cutin_early_live and self.output_a_target < 0.4


@pytest.mark.parametrize('sm, reset_state, attr', [
  (SM(gasPressed=True), False, None),
  (SM(brakePressed=True), False, None),
  (SM(standstill=True), False, None),
  (SM(radarStandstillFault=True), False, None),
  (SM(radarStandstillFault=True, vEgo=l2.RADAR_UNSURE_V), False, None),
  (SM(), True, None),
  (SM(), False, 'cutin_early_enabled'),
])
def test_planner_drops_it_at_once_for_driver_input_or_toggle(sm, reset_state, attr):
  self = make_planner()
  step_planner(self, SM())
  assert self.cutin_early_cap.cap is not None
  if attr:
    setattr(self, attr, False)
  plan(self)
  step_planner(self, sm, reset_state=reset_state)
  assert self.output_a_target == 0.4 and self.cutin_early_cap.cap is None and self.cutin_early.resets == 1
  assert self.cutin_early_previous is None


def test_planner_counts_our_signal_through_a_pedal_press():
  # Codex review 2026-12-07 #3: the 3 s wait after our signal runs on while the driver holds a pedal
  self = make_planner()
  step_planner(self, SM(gasPressed=True, leftBlinker=True))
  assert self.cutin_early.resets == 1 and len(self.cutin_early.signals) == 1 and not self.cutin_early.calls


def test_planner_leaves_coasting_alone_where_the_cap_does_not_win():
  # Codex review 2026-12-07 #6
  self = make_planner()
  plan(self, -1.5)
  step_planner(self, SM())
  assert self.output_a_target == -1.5 and self.cutin_early_cut == 0.0
  assert self.coasting_target == 0.2 and self.coasting.resets == 0


def test_planner_hands_radar_outages_and_mode_over_as_such():
  for sm in (SM(valid=False), SM(alive=False)):
    self = make_planner()
    step_planner(self, sm)
    assert self.cutin_early.calls[-1]['radar_ok'] is False
  self = make_planner(mpc=SimpleNamespace(mode='blended'))
  step_planner(self, SM())
  assert self.cutin_early.calls[-1]['allowed'] is False
  self = make_planner(output_should_stop=True)
  step_planner(self, SM())
  assert self.cutin_early.calls[-1]['allowed'] is False
  self = make_planner()
  step_planner(self, SM(), slow=True)
  assert self.cutin_early.calls[-1]['allowed'] is False


def test_with_lead2_both_on_the_deeper_cap_wins_and_neither_eases_in_faster():
  apply_l2, apply_ce = hooks('apply_lead2_predecel', 'apply_cutin_early')

  class L2Fake(FakeDecision):
    def update(self, radar_state, v_ego, allowed, t_radar, now, radar_ok=True):
      return self.need
  self = make_planner(need=-0.575, lead2_predecel_enabled=True, lead2_predecel=L2Fake(-0.575),
                      lead2_predecel_cap=l2.PredecelCap(DT), lead2_predecel_previous=-0.5, lead2_predecel_live=True,
                      lead2_predecel_cut=0.0, cutin_early_previous=-0.5, cutin_early_live=True)
  plan(self, 0.4)
  sm = SM()
  sm.valid['radarState'] = True
  apply_l2(self, sm, CARROT, False, False)
  apply_ce(self, sm, CARROT, False, False)
  assert self.output_a_target == pytest.approx(-0.575)


def test_planner_wires_it_after_lead2_and_before_the_signal_prepare():
  src = (LIB / 'longitudinal_planner.py').read_text(encoding='utf-8')
  i_l2 = src.index('self.apply_lead2_predecel(sm, carrot, reset_state, force_slow_decel)')
  i_ce = src.index('self.apply_cutin_early(sm, carrot, reset_state, force_slow_decel)')
  i_sp = src.index('self.apply_signal_stop_prepare(sm, carrot, reset_state)')
  assert i_l2 < i_ce < i_sp
  assert 'self.cutin_early_previous = float(self.output_a_target) if self.cutin_early_live else None' in src
  assert 'self.cutin_early_enabled = self.cutin_early_supported and self.params.get_int(CUTIN_EARLY_PARAM) > 0' in src
  assert 'self.cutin_early_supported = lead2_predecel_supported(CP)' in src


def test_log_fields_param_and_setting_are_registered():
  capnp = (ROOT / 'cereal' / 'log.capnp').read_text(encoding='utf-8')
  for field in ('cutInEarlyCut @70 :Float32', 'cutInEarlyTarget @71 :Float32', 'cutInEarlyTrackId @72 :Int32 = -1'):
    assert field in capnp
  assert '{"CutInEarlyBrake", {PERSISTENT, INT, "0"}},' in (ROOT / 'common' / 'params_keys.h').read_text(encoding='utf-8')
  settings = json.loads((ROOT / 'selfdrive' / 'carrot_settings.json').read_text(encoding='utf-8'))
  by_name = {p['name']: p for p in settings['params']}
  mine, l2s = by_name[ce.CUTIN_EARLY_PARAM], by_name[l2.LEAD2_PREDECEL_PARAM]
  assert (mine['default'], mine['min'], mine['max']) == (0, 0, 1)
  assert mine['hidden_brands'] == l2s['hidden_brands'] and mine['group'] == l2s['group']
  menu = json.dumps(settings['menu'])
  assert '"Lead2Predecel", "CutInEarlyBrake"' in menu


def test_once_on_it_lets_go_only_past_the_release_speed():
  # turned on not pulling away; then pulling away at up to 2 m/s keeps it on, faster lets go
  def make_for(v_late):
    dp = ramp(3.2, 2.1, T - 1.0, T + 1.0)
    def make(t):
      return frame([lead(7, 15.0, dp(t), -0.5 if t <= T + 0.1 else v_late)])
    return make
  rows = Feed().run_until(T + 0.6, make_for(2.0))
  assert first_on(rows) is not None and rows[-1][2] is not None
  rows = Feed().run_until(T + 0.6, make_for(2.01))
  assert first_on(rows) is not None and rows[-1][2] is None


# --- the Traverse (TRAVERSE_PROFILE): its radar's 0.4 m bias, a lower start speed, the car's own inward motion ---------


def feed_with(profile):
  f = Feed()
  f.p = ce.CutInEarlyBrake(DT, profile)
  return f


@pytest.mark.parametrize('offset, side, fires', [
  (0.0, 1.0, True),      # no offset: 3.2 -> 2.6 m on either side is at the line
  (0.0, -1.0, True),
  (0.4, 1.0, False),     # the Traverse radar: a left car at 2.6 by the radar is 3.0 out, not at the line
  (0.4, -1.0, False),    # a right car at -2.6 by the radar is -2.2: already near, but it never came from 2.9 out
])
def test_radar_lateral_offset(offset, side, fires):
  dp = ramp(3.2, 2.6, T - 1.0, T)
  def make(t):
    return frame([lead(7, 15.0, side * dp(t), -1.0)])
  rows = feed_with(ce.RadarProfile(y_offset=offset)).run_until(T + 0.02, make)
  assert (first_on(rows) is not None) == fires


def test_radar_lateral_offset_right_side_comes_in():
  # a right car from -3.4 to -2.9 by the radar is -3.0 -> -2.5 with the offset: from the next lane to the line
  dp = ramp(3.4, 2.9, T - 1.0, T)
  def make(t):
    return frame([lead(7, 15.0, -dp(t), -1.0)])
  assert first_on(feed_with(ce.RadarProfile(y_offset=0.4)).run_until(T + 0.02, make)) is not None
  assert first_on(Feed().run_until(T + 0.02, make)) is None   # without the offset -2.9 is not at the line yet


def traverse_cut_in(side=1.0, v_rel=lambda t: -1.0, path=lambda t: 0.0):
  """A car coming in on the Traverse: by the radar (0.4 m right of true) from 3.2 - 0.4 out to 2.6 - 0.4 over the
  last second, in our own frame (yRel) as on a straight road with our path at path(t) (left positive)."""
  dp = ramp(3.2, 2.6, T - 1.0, T)
  def make(t):
    y = side * dp(t) - 0.4
    return frame([lead(7, 15.0, y - path(t), v_rel(t), y=y)])
  return make


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_traverse_turns_on_for_a_car_that_comes_in(side):
  assert first_on(feed_with(ce.TRAVERSE_PROFILE).run_until(T + 0.02, traverse_cut_in(side))) is not None


@pytest.mark.parametrize('v_rel, fires', [
  (lambda t: 0.5, True),                              # pulling away at 0.5 m/s is still answered
  (lambda t: 0.51, False),                            # faster: it opens the gap by itself (12/14 19:14: +0.62, +0.75)
  (lambda t: 0.5 if abs(t - T) < 0.01 else 0.75, False),  # one low reading among +0.75 does not do it (Codex)
  (lambda t: 0.75 if abs(t - T) < 0.01 else 0.4, True),   # nor does one high one stop it
  # but one past the release bound does, at the first measurement at the line (T - 1/15 s; Codex R2: mean 0.43)
  (lambda t: 2.125 if t > T - 0.07 else 0.0, False),
])
def test_traverse_start_speed_is_averaged(v_rel, fires):
  rows = feed_with(ce.TRAVERSE_PROFILE).run_until(T + 0.02, traverse_cut_in(1.0, v_rel), v_ego=30.0)
  assert (first_on(rows) is not None) == fires


def test_other_gm_cars_keep_their_start_speed():
  # Codex's case for the Malibu and Volt: us at 20 m/s, 15 m, left 3.2 -> 2.6 m pulling away at 0.75 m/s: on as before
  dp = ramp(3.2, 2.6, T - 1.0, T)
  rows = Feed().run_until(T + 0.02, lambda t: frame([lead(7, 15.0, dp(t), 0.75)]), v_ego=20.0)
  assert first_on(rows) is not None


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_traverse_needs_the_car_itself_to_come_in(side):
  # Codex's case: the car holds the middle of the next lane (3.6 m out by the radar on the right, 3.6 - 0.8 on the
  # left), our predicted path swings 0.6 m toward it over a second: dPath comes in as a cut-in would, yRel does not
  y = -3.6 if side < 0 else 2.8
  swing = ramp(0.0, 0.6 * side, T - 1.0, T)
  def make(t):
    return frame([lead(7, 15.0, y - swing(t), 0.0, y=y)])
  assert first_on(feed_with(ce.RadarProfile(y_offset=0.4)).run_until(T + 0.02, make, v_ego=20.0)) is not None
  assert first_on(feed_with(ce.TRAVERSE_PROFILE).run_until(T + 0.02, make, v_ego=20.0)) is None
  # the same path swing with the car coming in too
  make_in = traverse_cut_in(side, path=lambda t: swing(t) * 0.5)
  assert first_on(feed_with(ce.TRAVERSE_PROFILE).run_until(T + 0.02, make_in, v_ego=20.0)) is not None


def test_traverse_without_yrel_never_turns_on():
  dp = ramp(3.2, 2.6, T - 1.0, T)
  rows = feed_with(ce.TRAVERSE_PROFILE).run_until(T + 0.02, lambda t: frame([lead(7, 15.0, dp(t) - 0.4, -1.0)]))
  assert first_on(rows) is None


def test_planner_hands_the_traverse_its_profile():
  # read, not imported: the planner needs params_pyx, which a Mac checkout does not build
  src = (Path(ce.__file__).parent / "longitudinal_planner.py").read_text()
  assert "CutInEarlyBrake(dt, TRAVERSE_PROFILE if traverse else DEFAULT_PROFILE)" in src
  assert 'carFingerprint", "")) == "CHEVROLET_TRAVERSE"' in src
  assert ce.DEFAULT_PROFILE == ce.RadarProfile() and ce.DEFAULT_PROFILE.v_rel_start_max == ce.V_REL_MAX
