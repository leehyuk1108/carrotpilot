"""A near lead that drops out of radarState does not start the car while the model still sees one (lost_lead_hold.py)."""
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.lost_lead_hold import (
  EGO_MAX_SPEED, HOLD_TIME, KNOWN_TIME, LEAD_MAX_DISTANCE, MAX_FRAME_GAP, SURE_TIME, LostLeadHold, lost_lead_hold_supported)

DT = 0.05
LOST = dict(status=False)
CAMERA = dict(measured=False)  # no radar point: the camera's estimate of it


def radar(d=5.1, vl=0.4, status=True, built=False, measured=True):
  state = log.RadarState.new_message()
  if status:
    lead = state.leadOne
    lead.status, lead.radar = True, measured
    lead.radarTrackId, lead.dRel, lead.vLead, lead.vLeadK, lead.aLeadK, lead.yRel = 7, d, vl, vl, 0.5, 0.3
  return state if built else state.as_reader()


class Hold(LostLeadHold):
  t = 100.0

  def run(self, n=1, *, v=0.0, prob=0.9, x=6.6, vm=0.0, allowed=True, valid=True, dt=DT, model=True, **kw):
    out = []
    for _ in range(n):
      self.t += dt
      lead = NS(prob=prob, x=[x], v=[vm]) if model else None
      out.append(self.update(radar(**kw), allowed=allowed, valid=valid, v_ego=v, model_lead=lead, now=self.t).leadOne)
    return out


def known(**kw):
  hold = Hold()
  hold.run(20, **kw)
  return hold


def frames(seconds):
  return round(seconds / DT)


@pytest.mark.parametrize('built', [False, True])
def test_the_logged_dropout_keeps_the_lead_standing_there(built):
  """0000035b 18:55:14: 5.1 m, prob 0.35 for a second and then 0.77..0.98, back after 1.6 s at 4.9 m."""
  hold = known(built=built)
  out = hold.run(frames(1.0), prob=0.35, x=8.7, built=built, **LOST) + hold.run(frames(0.6), prob=0.8, x=6.5, built=built, **LOST)
  assert all(lead.status and lead.radar and lead.radarTrackId == 7 for lead in out)
  assert {round(lead.dRel, 3) for lead in out} == {5.1} and {lead.vLead for lead in out} == {0.0} == {lead.aLeadK for lead in out}
  back, = hold.run(d=4.9, vl=0.1, built=built)
  assert back.dRel == pytest.approx(4.9) and back.vLead == pytest.approx(0.1) and not hold.active


def test_the_distance_shrinks_with_the_way_the_car_makes():
  hold = known(v=0.7)
  out = hold.run(20, v=0.7, **LOST)
  assert out[-1].dRel == pytest.approx(5.1 - 0.7, abs=1e-3) and out[-1].vRel == pytest.approx(-0.7)


@pytest.mark.parametrize('kw, seconds', [
  (dict(prob=0.05), SURE_TIME),  # it turned off (0000033f 19:36:17)
  (dict(prob=0.35), HOLD_TIME), (dict(prob=0.35, x=20.0, vm=2.0), HOLD_TIME),
  (dict(model=False), HOLD_TIME), (dict(prob=float('nan')), HOLD_TIME),  # not sure is no empty road
  (dict(vm=2.0), SURE_TIME), (dict(x=20.0), SURE_TIME),  # it drives off, or the model sees the car in front of it
  (dict(), HOLD_TIME)])  # the radar code knows better
def test_what_ends_it(kw, seconds):
  hold = known()
  out = [lead.status for lead in hold.run(frames(seconds) + 40, **kw, **LOST)]
  assert out == [True] * (frames(seconds) - 1) + [False] * 41


@pytest.mark.parametrize('kw', [dict(v=EGO_MAX_SPEED + 0.1), dict(allowed=False), dict(dt=0.5)])
def test_not_for_a_moving_car_a_driver_s_gas_or_a_planner_that_paused(kw):
  hold = known()
  assert not hold.run(1, **kw, **LOST)[0].status
  assert not hold.run(1, **LOST)[0].status  # and it does not come back later


@pytest.mark.parametrize('kw', [dict(d=LEAD_MAX_DISTANCE + 0.1), dict(vl=1.5), dict(d=0.0)])
def test_not_for_a_far_or_leaving_lead(kw):
  hold = known(**kw)
  assert not any(lead.status for lead in hold.run(20, **LOST))


def test_not_for_a_lead_seen_only_for_a_moment():
  hold = Hold()
  hold.run(30, **LOST)
  hold.run(3)
  assert not hold.run(1, **LOST)[0].status


def test_radarstate_itself_is_unchanged():
  hold, state = known(), radar(**LOST)
  hold.t += DT
  output = hold.update(state, allowed=True, valid=True, v_ego=0.0, model_lead=NS(prob=0.9, x=[6.6], v=[0.0]), now=hold.t)
  assert output.leadOne.status and not state.leadOne.status and output is not state
  state = radar()
  hold.t += DT
  assert hold.update(state, allowed=True, valid=True, v_ego=0.0, model_lead=None, now=hold.t) is state


def test_only_the_traverse_with_openpilot_longitudinal():
  assert lost_lead_hold_supported(NS(carFingerprint='CHEVROLET_TRAVERSE', openpilotLongitudinalControl=True))
  assert not lost_lead_hold_supported(NS(carFingerprint='CHEVROLET_TRAVERSE', openpilotLongitudinalControl=False))
  assert not lost_lead_hold_supported(NS(carFingerprint='CHEVROLET_BOLT_EUV', openpilotLongitudinalControl=True))


def test_an_odd_guess_at_the_same_place_does_not_forget_the_lead():
  """Codex 2026-12-26: the camera's estimate stood in for one frame with 1.1 m/s, and then the lead was gone for good."""
  hold = known()
  hold.run(8, prob=0.35, **LOST)
  out = hold.run(1, prob=0.45, vl=1.1, **CAMERA) + hold.run(30, prob=0.35, **LOST)
  assert all(lead.status and lead.radar and round(lead.dRel, 3) == 5.1 and lead.vLead == 0.0 for lead in out)  # meanwhile as well
  hold = known()
  for _ in range(5):  # nor does one that moves a little now and then
    hold.run(frames(SURE_TIME) - 1, vl=1.1)
    hold.run(1)
  hold.run(frames(SURE_TIME) - 1, vl=1.1)
  assert hold.run(1, **LOST)[0].status
  hold = known()
  hold.run(frames(SURE_TIME), vl=1.1)  # it does drive off
  assert not hold.run(1, **LOST)[0].status
  for other in (dict(d=8.0, vl=1.1), dict(vl=2.0), dict(d=float('nan'))):
    hold = known()
    hold.run(1, **other)
    assert not hold.run(1, **LOST)[0].status


def test_a_passing_invalid_message_does_not_forget_the_lead():
  hold = known()
  hold.run(5, **LOST)
  assert hold.run(1, valid=False, **LOST)[0].status and hold.run(20, **LOST)[-1].status
  assert hold.run(1, valid=False, d=4.0)[0].dRel == pytest.approx(4.0)  # its own lead stays
  assert hold.run(1, **LOST)[0].dRel == pytest.approx(5.1)  # and is nobody's place
  hold.run(1, valid=False, d=30.0)
  assert hold.run(1, **LOST)[0].status
  out = hold.run(frames(MAX_FRAME_GAP) + 2, valid=False, **LOST)
  assert not out[-1].status and not hold.run(1, **LOST)[0].status


def test_an_incomplete_model_lead_is_no_error():
  for lead in (NS(prob=0.87, x=[], v=[]), NS(prob=0.87, x=[], v=[0.0])):
    hold = known()
    for _ in range(10):
      hold.t += DT
      assert hold.update(radar(**LOST), allowed=True, valid=True, v_ego=0.0, model_lead=lead, now=hold.t).leadOne.status


def test_invalid_messages_now_and_then_do_not_add_up():
  hold = known()
  hold.run(2, **LOST)
  for _ in range(10):
    assert hold.run(3, valid=False, **LOST)[-1].status and hold.run(1, **LOST)[-1].status


@pytest.mark.parametrize('guess', [dict(d=8.6, vl=0.3), dict(d=8.6, vl=2.0), dict(vl=2.0), dict(d=25.0, vl=0.0), dict(d=float('nan'))])
def test_the_camera_neither_moves_nor_forgets_what_the_radar_measured(guess):
  """Codex 2026-12-26: a frame of the camera's estimate 3.5 m further away became the lead's place, or forgot it."""
  hold = known()
  for _ in range(5):
    hold.run(1, **guess, **CAMERA)
    out = hold.run(3, **LOST)
    assert all(lead.status and round(lead.dRel, 3) == 5.1 for lead in out)
  hold.run(frames(SURE_TIME), **{**guess, 'vl': 2.0}, **CAMERA)  # that is another car, or this one drives off
  assert not hold.run(1, **LOST)[0].status


def test_the_camera_s_place_for_the_radar_s_lead():
  hold = known()
  hold.run(frames(SURE_TIME) + 5, d=6.5, vl=0.3, **CAMERA)  # about there: the same car
  assert hold.run(1, **LOST)[0].dRel == pytest.approx(5.1)
  hold.run(frames(SURE_TIME), d=8.6, vl=0.3, **CAMERA)  # not there, and not for a moment only
  assert not hold.run(1, **LOST)[0].status


def test_a_lead_only_the_camera_ever_saw_is_held_where_it_was_last():
  hold = known(**CAMERA)
  hold.run(5, d=4.0, **CAMERA)
  assert hold.run(1, **LOST)[0].dRel == pytest.approx(4.0)
  hold.run(1, d=5.5)  # the radar knows better
  assert hold.run(1, **LOST)[0].dRel == pytest.approx(5.5)


def test_different_reasons_do_not_add_up():
  """Codex 2026-12-26: 0.35 s of an uncertain model and 0.15 s of another car were taken for an empty road."""
  hold = known()
  for _ in range(4):
    out = hold.run(frames(SURE_TIME) - 1, prob=0.05, **LOST) + hold.run(frames(SURE_TIME) - 1, x=20.0, **LOST)
    assert all(lead.status for lead in out)
  assert not hold.run(1, x=20.0, **LOST)[0].status


def test_a_dropout_that_begins_with_an_invalid_message():
  """Codex 2026-12-26: neither the lead nor the hold was there in that frame, and the planner let go of the brake."""
  hold = known()
  assert hold.run(1, valid=False, **LOST)[0].status and all(lead.status for lead in hold.run(20, **LOST))


@pytest.mark.parametrize('vl', [2.0, 0.3])
def test_the_hold_time_is_the_longest_without_the_lead(vl):
  """Codex 2026-12-26: invalid messages stopped the clock, and it was held for 6 s and more."""
  hold, held = known(), 0
  for i in range(200):
    held += hold.run(1, valid=i % 5 != 0, **LOST)[0].status
  assert held == frames(HOLD_TIME) - 1
  hold = known()  # nor do estimates of something else start it anew
  out = [hold.run(1, **(dict(d=8.6, vl=vl, **CAMERA) if i % 2 else LOST))[0] for i in range(140)]
  assert all(lead.status and round(lead.dRel, 3) == 5.1 for lead in out[:frames(HOLD_TIME) - 1])
  assert not any(lead.status for lead in out[frames(HOLD_TIME)::2])
  assert (out[frames(HOLD_TIME) - 1].dRel, out[frames(HOLD_TIME) - 1].vLead) == (pytest.approx(8.6), pytest.approx(vl))


def test_what_the_camera_sees_further_away_waits_for_its_time():
  """Codex 2026-12-26: 0.45 s of 8.6 m and 2 m/s went to the MPC in place of the lead standing at 5.1 m."""
  hold = known()
  hold.run(8, prob=0.35, **LOST)
  out = hold.run(frames(SURE_TIME), d=8.6, vl=2.0, **CAMERA)
  assert {(round(lead.dRel, 3), lead.vLead) for lead in out[:-1]} == {(5.1, 0.0)} and out[-1].dRel == pytest.approx(8.6)
  assert not hold.run(1, **LOST)[0].status
  hold = Hold()  # a lead that only the camera has seen is where the camera sees it
  hold.run(20, **CAMERA)
  assert hold.run(1, d=8.6, vl=2.0, **CAMERA)[0].dRel == pytest.approx(8.6)
  hold = known(v=EGO_MAX_SPEED + 0.5)  # a car that drives has the camera's lead at once
  assert hold.run(1, v=EGO_MAX_SPEED + 0.5, d=8.6, vl=2.0, **CAMERA)[0].dRel == pytest.approx(8.6)


@pytest.mark.parametrize('d', [2.8, 3.3])
def test_a_lead_the_camera_sees_nearer_is_held_there(d):
  """Codex 2026-12-26: 0.6 s of 2.8 m counted as a lead that had left, and with the next dropout there was none."""
  hold = known()
  hold.run(5, prob=0.35, **LOST)
  out = hold.run(frames(0.6), d=d, vl=0.0, **CAMERA) + hold.run(20, prob=0.35, **LOST)
  assert all(lead.status and lead.dRel == pytest.approx(d) for lead in out)
  hold = known()
  hold.run(frames(SURE_TIME) - 1, d=d, vl=0.0, **CAMERA)
  assert hold.run(1, **LOST)[0].dRel == pytest.approx(5.1)  # for a moment only


@pytest.mark.parametrize('kw, seen', [(dict(prob=0.05, **LOST), 'clear'), (dict(vl=1.1), 'moves')])
def test_nothing_goes_on_over_an_invalid_message_with_a_lead(kw, seen):
  """Codex 2026-12-26: 0.25 s of an empty road before and after it were taken for 0.5 s."""
  hold = known()
  for _ in range(3):
    hold.run(frames(SURE_TIME) - 1, **kw)
    hold.run(1, valid=False)
  assert hold.run(1, **LOST)[0].status


def test_a_car_that_cuts_in_nearer_reaches_the_planner_at_once():
  """Codex 2026-12-26: 2.8 m and 1.1 m/s, and the MPC had the standing lead of before 6.7 m away for 9 frames."""
  hold = Hold()
  for i in range(20):
    hold.run(1, v=1.8, d=8.95 - 0.09 * i, vl=0.0)
  hold.run(5, v=1.8, prob=0.35, **LOST)
  for i in range(60):
    d = 2.8 - 0.01 * i
    lead, = hold.run(1, v=1.8, d=d, vl=(0.9, 1.1, 1.4, 1.6)[i // 4 % 4], **CAMERA)
    assert lead.dRel == pytest.approx(d) and lead.vLead > 0.5
  hold = known()  # nearer, but with a speed that would take it away: one frame of a wrong estimate, or a car that leaves
  out = hold.run(frames(SURE_TIME), d=4.4, vl=3.0, **CAMERA)
  assert {(round(lead.dRel, 3), lead.vLead) for lead in out[:-1]} == {(4.4, 0.0)} and out[-1].vLead == pytest.approx(3.0)


def test_the_radar_s_lead_stays_one_after_the_camera_moved_it():
  """Codex 2026-12-26: 5.09 m took the place of 5.10, and with that one frame of 7.05 and another of 8.95 did too."""
  hold = known()
  hold.run(5, prob=0.35, **LOST)
  hold.run(frames(SURE_TIME), d=5.0, vl=0.0, **CAMERA)
  for d in (7.05, 8.95):
    assert hold.run(1, d=d, vl=0.0, **CAMERA)[0].dRel == pytest.approx(5.0)
    assert all(lead.dRel == pytest.approx(5.0) for lead in hold.run(5, prob=0.35, **LOST))


@pytest.mark.parametrize('d', [5.1, 5.2, 5.0])
def test_a_lead_seen_in_its_place_has_not_gone_further(d):
  """Codex 2026-12-26: 0.45 s of the lead in its place and one frame of 8.6 m counted as 0.5 s of a lead further away."""
  hold = known()
  hold.run(5, prob=0.35, **LOST)
  hold.run(frames(SURE_TIME) - 1, d=d, vl=0.0, prob=0.45, **CAMERA)
  assert hold.run(1, d=8.6, vl=2.0, prob=0.45, **CAMERA)[0].dRel == pytest.approx(5.1)
  assert hold.run(1, prob=0.35, **LOST)[0].dRel == pytest.approx(5.1)
  hold.run(20, d=d, vl=0.0, prob=0.9, **CAMERA)  # nor when it goes on for longer
  out = hold.run(frames(SURE_TIME) - 1, d=8.6, vl=2.0, prob=0.45, **CAMERA)
  assert all(lead.dRel == pytest.approx(5.1, abs=.11) and lead.vLead == 0.0 for lead in out)
  assert all(lead.dRel == pytest.approx(d) for lead in hold.run(1, d=d, vl=0.0, **CAMERA))


def test_a_wrong_speed_of_the_lead_in_its_place():
  """Codex 2026-12-26: 0.45 s of 6.9 m and then 2 m/s there: nearer than 7.0 m for 0.5 s, but too fast, so it was given up."""
  hold = known(d=7.0)
  hold.run(frames(SURE_TIME) - 1, d=6.9, vl=0.0, **CAMERA)
  out = hold.run(frames(SURE_TIME) - 1, d=6.9, vl=2.0, prob=0.45, **CAMERA)
  assert {lead.vLead for lead in out} == {0.0} and all(lead.dRel == pytest.approx(6.9) for lead in out)
  assert hold.run(1, prob=0.35, **LOST)[0].status


def test_a_lead_the_radar_has_just_found():
  """Codex 2026-12-26: 0.15 s of it at 5.6 m, and then 7.5 m and 2 m/s of the camera went to the planner."""
  hold = Hold()
  for i in range(20):
    hold.run(1, d=4.5 + 0.055 * i, vl=1.1, **CAMERA)
  hold.run(3, d=5.6, vl=0.0)
  hold.run(1, d=7.5, vl=0.0, prob=0.45, **CAMERA)
  out = hold.run(8, d=7.5, vl=2.0, prob=0.45, **CAMERA)
  assert {(round(lead.dRel, 3), lead.vLead) for lead in out} == {(5.6, 0.0)}


@pytest.mark.parametrize('d', [7.0, 7.2])
def test_what_the_planner_does_not_take_is_no_look_at_the_lead(d):
  """Codex 2026-12-26: 0.45 s of 7.0 m and a dropout, again and again: 5.1 m was held for 7 s and more."""
  hold, held = known(), 0
  for i in range(140):
    lead, = hold.run(1, prob=0.45, d=d, vl=0.0, **CAMERA) if i % 10 != 9 else hold.run(1, prob=0.35, **LOST)
    held += lead.status and lead.dRel == pytest.approx(5.1)
  assert held == frames(HOLD_TIME) - 1
  hold = known()  # one that has stood there for long is a look at it
  hold.run(frames(HOLD_TIME) + 20, d=d, vl=0.0, **CAMERA)
  assert hold.run(1, prob=0.35, **LOST)[0].status


@pytest.mark.parametrize('d', [3.3, 5.2])
def test_a_look_at_the_lead_or_at_one_nearer_starts_the_time_anew(d):
  hold = known()
  for i in range(140):
    lead, = hold.run(1, prob=0.45, d=d, vl=0.0, **CAMERA) if i % 10 != 9 else hold.run(1, prob=0.35, **LOST)
    assert lead.status and lead.dRel == pytest.approx(d if i % 10 != 9 else 5.1)


def test_a_lead_the_radar_saw_only_for_a_moment_is_not_known_by_other_places():
  hold = Hold()
  hold.run(10, **LOST)
  hold.run(1)
  assert hold.run(1, d=7.0, vl=0.0, **CAMERA)[0].dRel == pytest.approx(7.0)


def test_the_camera_s_lead_that_creeps_on_is_followed():
  hold = known()
  hold.run(5, prob=0.35, **LOST)
  out = hold.run(frames(SURE_TIME), d=5.4, vl=0.3, **CAMERA)
  assert all(lead.dRel == pytest.approx(5.4) and lead.vLead == pytest.approx(0.3) for lead in out)  # about there
  hold = known()
  out = [hold.run(1, d=5.9 + 0.04 * i, vl=0.8, **CAMERA)[0] for i in range(40)]  # further away: after its time, and then on
  assert out[frames(SURE_TIME) - 2].dRel == pytest.approx(5.1) and all(lead.vLead == pytest.approx(0.8) for lead in out[frames(SURE_TIME) - 1:])
  hold = known()
  assert hold.run(1, d=5.1, vl=1.1, **CAMERA)[0].vLead == 0.0  # there, but fast: not for a frame


def test_a_lead_known_for_a_moment_only():
  hold = Hold()
  hold.run(10, **LOST)
  hold.run(frames(KNOWN_TIME) - 1)
  assert not hold.run(1, **LOST)[0].status
  hold.run(frames(KNOWN_TIME))
  assert hold.run(1, **LOST)[0].status
