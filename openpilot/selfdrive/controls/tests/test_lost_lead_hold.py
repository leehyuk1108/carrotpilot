"""A near lead that drops out of radarState does not start the car while the model still sees one (lost_lead_hold.py)."""
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.lost_lead_hold import (
  EGO_MAX_SPEED, HOLD_TIME, KNOWN_TIME, LEAD_MAX_DISTANCE, MAX_FRAME_GAP, MOVE_SPEED, NOISE_GAP, SURE_TIME, LostLeadHold,
  lost_lead_hold_supported)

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

  def run(self, n=1, *, v=0.0, prob=0.9, x=6.6, vm=0.0, allowed=True, valid=True, dt=DT, model=True, engaged=True, **kw):
    out = []
    for _ in range(n):
      self.t += dt
      lead = NS(prob=prob, x=[x], v=[vm]) if model else None
      out.append(self.update(radar(**kw), allowed=allowed, valid=valid, v_ego=v, model_lead=lead, now=self.t, engaged=engaged).leadOne)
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
  for other in (dict(d=8.0, vl=1.1, x=9.6), dict(vl=2.0), dict(d=float('nan'))):
    hold = known()
    hold.run(1 if other.get('d') != 8.0 else frames(SURE_TIME), **other)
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
  assert all(lead.dRel == pytest.approx(4.0) for lead in hold.run(frames(SURE_TIME), d=4.0, **CAMERA))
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
  hold.run(15, **CAMERA)
  assert hold.run(1, d=8.6, vl=2.0, **CAMERA)[0].dRel == pytest.approx(8.6)
  hold = Hold()  # once the car has stood behind it for a while, it has to go on for its time as well
  hold.run(30, **CAMERA)
  out = hold.run(frames(SURE_TIME), d=8.6, vl=2.0, **CAMERA)
  assert all(lead.vLead == 0.0 for lead in out[:-1]) and out[-1].dRel == pytest.approx(8.6)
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


@pytest.mark.parametrize('d', [7.2, 8.0])
def test_what_the_planner_does_not_take_is_no_look_at_the_lead(d):
  """Codex 2026-12-26: 0.45 s of 7.0 m and a dropout, again and again: 5.1 m was held for 7 s and more. 7.0 m is the lead in its
  place since 2026-12-31: the camera had it at 5.1 m."""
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


# 2026-12-31: the camera sees a standing lead too far away (RADAR_TO_CAMERA is 1.52 m)
def behind_a_motorcycle(seconds=1.5, d=5.2, camera=8.5, **kw):
  hold = Hold()
  hold.run(frames(1.0), v=1.0, d=d + 1.0, vl=0.0, x=camera + 1.0 + 1.52)
  hold.run(frames(seconds), d=d, vl=0.0, x=camera + 1.52, **kw)
  return hold


def look(hold, camera, seconds=DT, vl=0.0, **kw):
  """The camera's lead only: leadOne is the model's."""
  return hold.run(frames(seconds), d=camera, vl=vl, x=camera + 1.52, vm=vl, **CAMERA, **kw)


@pytest.mark.parametrize('seconds', [0.3, 1.5, 20.0])
def test_a_motorcycle_the_radar_lost_stays_where_it_measured_it(seconds):
  """00000370 13:36:29.9: radar 5.2 m, then the camera's 8.0-8.9 m for 40 s, and the car rolled at it."""
  hold = behind_a_motorcycle(seconds)
  out = [look(hold, 8.45 + 0.45 * (-1) ** (i // 7), vl=0.05)[0] for i in range(frames(40.0))]
  assert {(round(lead.dRel, 2), lead.vLead, lead.radar) for lead in out} == {(5.2, 0.0, True)}


def test_it_is_still_known_after_the_driver_braked_and_engaged_again():
  """00000370 13:36:55: 1.8 m further on, and the camera's 6.3 m wandered to 7.5 m."""
  hold, camera = behind_a_motorcycle(), 8.5
  for i in range(36):
    camera -= 1.0 * DT
    engaged = i < 20
    state = radar(d=camera, vl=0.0, **CAMERA)
    hold.t += DT
    out = hold.update(state, allowed=True, valid=True, v_ego=1.0, model_lead=NS(prob=1.0, x=[camera + 1.52], v=[0.0]), now=hold.t, engaged=engaged)
    assert hold.active == engaged and (out is state) == (not engaged)
  out = [look(hold, 6.3 + 1.2 * i / 400)[0] for i in range(400)]
  assert {(round(lead.dRel, 1), lead.vLead) for lead in out} == {(3.4, 0.0)}


@pytest.mark.parametrize('radar_finds_it', [False, True])
def test_a_motorcycle_that_drives_off_is_followed(radar_finds_it):
  """00000370 13:37:11: the camera's 0.2 m/s when the radar had it again, at 9.5 m and 1.5 m/s."""
  hold = behind_a_motorcycle()
  look(hold, 8.5, 10.0)
  look(hold, 8.4, 0.5, vl=0.1)
  # not for a few frames of a wrong speed, with the car in front driving off (Codex 2026-12-31)
  assert hold.run(3, d=9.6, vl=1.5, x=8.3 + 1.52, vm=0.2)[-1].dRel == pytest.approx(5.2)
  look(hold, 8.4, 0.5, vl=0.2)
  if radar_finds_it:
    lead, = hold.run(1, d=9.5, vl=1.5, x=8.3 + 1.52, vm=0.2)
    assert lead.dRel == pytest.approx(9.5) and lead.vLead == pytest.approx(1.5)
  else:
    out = [look(hold, 8.5 + 0.5 * (i * DT) ** 2, vl=i * DT)[0] for i in range(40)]  # 1 m/s^2
    first = next(i for i, lead in enumerate(out) if lead.vLead > 0.0)
    assert first * DT <= MOVE_SPEED + SURE_TIME + DT and all(lead.vLead > 0.0 for lead in out[first:])


@pytest.mark.parametrize('vl', [0.0, 0.4, 3.0])
def test_the_radar_s_next_lead_is_the_car_in_front_of_the_motorcycle(vl):
  hold = behind_a_motorcycle()
  out = hold.run(frames(20.0), d=9.6, vl=vl, x=8.6 + 1.52, vm=0.05)
  assert {(round(lead.dRel, 2), lead.vLead) for lead in out} == {(5.2, 0.0)}
  assert look(hold, 8.6)[0].dRel == pytest.approx(5.2)
  back, = hold.run(1, d=5.3, vl=0.0, x=8.6 + 1.52)
  assert back.dRel == pytest.approx(5.3) and not hold.active
  hold = behind_a_motorcycle()
  out = hold.run(frames(SURE_TIME), d=9.6, vl=vl, prob=0.05)  # the camera does not see it: the radar's word, after its time
  assert out[-2].dRel == pytest.approx(5.2) and out[-1].dRel == pytest.approx(9.6)


def test_a_car_far_behind_what_the_radar_had_is_another_one():
  """00000370 13:20:40: 3.4 m of the radar, 17 m of the camera for a minute. It is not held for longer than before."""
  hold = behind_a_motorcycle(d=3.4, camera=17.0)
  out = look(hold, 17.0, 2.0)
  assert all(lead.dRel == pytest.approx(3.4) for lead in out[:frames(SURE_TIME) - 1])
  assert all(lead.dRel == pytest.approx(17.0) for lead in out[frames(SURE_TIME) - 1:])
  hold = behind_a_motorcycle(d=3.4, camera=17.0)
  assert hold.run(frames(SURE_TIME), d=17.0, vl=0.0, x=17.0 + 1.52)[-1].dRel == pytest.approx(17.0)
  hold = behind_a_motorcycle(d=5.4, camera=10.4)  # and 5 m are 5 m
  assert look(hold, 10.4, 2.0)[-1].dRel == pytest.approx(10.4)


def test_a_standing_lead_only_the_camera_sees_does_not_start_the_car():
  hold = Hold()
  look(hold, 6.3, 1.5)
  out = [look(hold, 6.3 + 1.2 * i / 400)[0] for i in range(400)]
  assert max(lead.dRel for lead in out) <= 6.3 + NOISE_GAP + 1e-3 and all(lead.vLead == 0.0 for lead in out)
  out = [look(hold, 7.5 + 0.8 * i * DT, vl=0.8)[0] for i in range(60)]  # it moves up: after its time, and not held again
  assert all(lead.vLead == pytest.approx(0.8) for lead in out[frames(SURE_TIME) - 1:])
  hold = Hold()  # not while the car moves: that is the camera's lead as ever
  for i in range(60):
    lead, = look(hold, 8.0 - 0.02 * i + 0.8 * (i % 2), v=0.4)
    assert lead.dRel == pytest.approx(8.0 - 0.02 * i + 0.8 * (i % 2), abs=1e-3)


def test_the_driver_s_gas_forgets_the_motorcycle():
  hold = behind_a_motorcycle()
  look(hold, 8.5, 1.0)
  assert look(hold, 8.5, allowed=False)[0].dRel == pytest.approx(8.5)
  assert look(hold, 8.5)[0].dRel == pytest.approx(8.5)


def test_the_radar_s_next_lead_after_the_car_moved_with_openpilot_off():
  """Codex 2026-12-31: 0.8 m further on and 10 s later one radar point at 9.6 m took the motorcycle's place."""
  hold = behind_a_motorcycle()
  look(hold, 8.5, 1.0)
  for i in range(16):
    look(hold, 8.5 - 0.05 * i, v=1.0, engaged=False)
  look(hold, 7.7, 10.0, engaged=False)
  assert hold.run(1, d=9.6, vl=0.0, x=7.7 + 1.52)[0].dRel == pytest.approx(4.4, abs=0.05)
  assert look(hold, 7.7)[0].dRel == pytest.approx(4.4, abs=0.05)
  for i in range(8):  # and the same half a second after it stopped
    look(hold, 7.7 - 0.05 * i, v=1.0, engaged=False)
  look(hold, 7.3, 0.5, engaged=False)
  hold.run(1, d=9.2, vl=0.0, x=7.3 + 1.52, engaged=False)
  look(hold, 7.3, 10.0, engaged=False)
  assert look(hold, 7.3)[0].dRel == pytest.approx(4.0, abs=0.05)


def test_a_moment_the_camera_is_not_sure_does_not_hand_over_the_place():
  """Codex 2026-12-31: probability 0.9, 0.49, 0.9."""
  hold = behind_a_motorcycle()
  for i in range(200):
    lead, = hold.run(1, d=9.6, vl=0.0, x=8.5 + 1.52, prob=0.49 if i % 12 < 6 else 0.9)
    assert lead.dRel == pytest.approx(5.2)


def test_a_lead_that_moved_a_little_is_still_there_when_it_drops_out():
  """Codex 2026-12-31: 5.8 m and 0.55 m/s for 0.5 s forgot a lead that had been held in a dropout before."""
  hold = behind_a_motorcycle(camera=5.2)
  look(hold, 5.8, SURE_TIME, vl=0.55)
  assert all(lead.status and 5.2 <= round(lead.dRel, 2) <= 5.8 for lead in hold.run(20, prob=0.35, **LOST))


def test_nothing_new_is_kept_in_mind_while_the_driver_drives():
  """Codex 2026-12-31: 0.2 s of something at 4 m, then nothing, and with openpilot on there was a car standing at 3 m."""
  hold = Hold()
  hold.run(20, v=1.8, engaged=False, **LOST)
  hold.run(4, v=1.8, d=4.0, vl=0.0, engaged=False)
  hold.run(10, v=1.8, prob=0.35, engaged=False, **LOST)
  assert not hold.run(1, v=1.8, prob=0.35, **LOST)[0].status
  hold = behind_a_motorcycle()  # and one from before only for 2 m of the car's own way
  hold.run(frames(1.9), v=1.0, prob=0.35, engaged=False, **LOST)
  assert hold.run(1, v=0.5, prob=0.35, **LOST)[0].dRel == pytest.approx(3.3, abs=0.05)
  hold = behind_a_motorcycle()
  hold.run(frames(2.2), v=1.0, prob=0.35, engaged=False, **LOST)
  assert not hold.run(1, v=0.5, prob=0.35, **LOST)[0].status
  hold = Hold()  # with the car standing it is
  hold.run(30, d=5.2, vl=0.0, x=8.5 + 1.52, engaged=False)
  look(hold, 8.5, 5.0, engaged=False)
  assert look(hold, 8.5, 5.0)[-1].dRel == pytest.approx(5.2)


def test_a_lead_that_both_see_moving_up_slowly_has_moved_up():
  """Codex 2026-12-31: 0.4 m/s for 3 s, and 5.2 m stayed for good."""
  hold = behind_a_motorcycle()
  look(hold, 8.5, 1.0)
  for i in range(60):
    d = 8.5 + 0.02 * i
    hold.run(1, d=d, vl=0.4, x=d + 1.52, vm=0.4)
  assert all(lead.dRel == pytest.approx(9.7) for lead in hold.run(100, d=9.7, vl=0.0, x=9.7 + 1.52))


def test_one_near_frame_of_the_camera_is_not_the_lead_s_place():
  """Codex 2026-12-31: 6.3 m, a frame of 5.15 m, and then 7.3 m of the radar and the camera."""
  hold = Hold()
  look(hold, 6.3, 2.0)
  assert look(hold, 5.15)[0].dRel == pytest.approx(5.15)
  assert hold.run(20, d=7.3, vl=0.0, x=7.3 + 1.52)[0].dRel == pytest.approx(7.3)


def test_a_camera_that_goes_wrong_just_before_the_radar_loses_the_lead():
  """Codex 2026-12-31: 5.2 m, 8.5 m, and 0.3 s later no radar point."""
  hold = behind_a_motorcycle(seconds=3.0, camera=5.2)
  hold.run(frames(0.3), d=5.2, vl=0.0, x=8.5 + 1.52)
  assert all(lead.dRel == pytest.approx(5.2) for lead in look(hold, 8.5, 30.0))


@pytest.mark.parametrize('engaged', [True, False])
@pytest.mark.parametrize('measured, camera', [(5.2, 5.2), (5.2, 8.0), (None, 5.2)])
def test_a_lead_that_moves_up_and_stops_again_is_held_in_its_new_place(engaged, measured, camera):
  """Codex 2026-12-31: 5.2 m to 7.0 m in 4 s for the camera only, and 5.2 m stayed for good."""
  hold = Hold()
  if measured:
    hold.run(40, d=measured, vl=0.0, x=camera + 1.52, engaged=engaged)
  look(hold, camera, 2.0, engaged=engaged)
  for i in range(80):
    out, = look(hold, camera + 1.8 * i / 79, vl=0.45, engaged=engaged)
    assert i < frames(SURE_TIME) or out.vLead == pytest.approx(0.45)  # and is followed meanwhile
  out = look(hold, camera + 1.8, 30.0)
  assert all(lead.dRel == pytest.approx((measured or camera) + 1.8, abs=0.06) for lead in out)


def test_one_near_radar_point_does_not_shut_out_the_lead():
  """Codex 2026-12-31: 7.4 m, a frame of 4.9 m, and then 7.4 m again."""
  hold = Hold()
  hold.run(60, d=7.4, vl=0.0, x=7.4 + 1.52)
  assert hold.run(1, d=4.9, vl=0.0, x=7.4 + 1.52)[0].dRel == pytest.approx(4.9)
  assert all(lead.dRel == pytest.approx(7.4) for lead in hold.run(60, d=7.4, vl=0.0, x=7.4 + 1.52))
  assert look(hold, 7.4)[0].dRel == pytest.approx(7.4)


def test_a_short_quick_move_up_and_a_doubtful_camera():
  """Codex 2026-12-31: up to 1.12 m/s in 0.7 s, then it stopped 0.8 m further on, and there was no lead at all."""
  hold = behind_a_motorcycle(d=4.1, camera=4.1)
  look(hold, 4.1, 1.0)
  d = 4.1
  for i in range(14):
    v = 1.6 * (i + 1) * DT
    d += v * DT
    look(hold, d, vl=v)
  for v in (0.8, 0.5, 0.2):
    d += v * DT
    hold.run(1, prob=0.35, x=d + 1.52, vm=v, **LOST)
  out = hold.run(30, prob=0.35, x=d + 1.52, **LOST)
  assert all(lead.status and 4.1 <= lead.dRel <= d + 0.05 for lead in out)


def test_far_radar_points_while_the_car_rolls_with_openpilot_off():
  """Codex 2026-12-31: 0.4 s of them in those 0.8 m, and the motorcycle was forgotten."""
  hold = behind_a_motorcycle()
  look(hold, 8.5, 1.0)
  for i in range(16):
    way = 0.05 * (i + 1)
    if 4 <= i < 12:
      hold.run(1, d=9.9 - way, vl=0.0, v=1.0, x=8.5 - way + 1.52, engaged=False)
    else:
      look(hold, 8.5 - way, v=1.0, engaged=False)
  look(hold, 7.7, 10.0, engaged=False)
  assert look(hold, 7.7)[0].dRel == pytest.approx(4.4, abs=0.05)


@pytest.mark.parametrize('first, then, way', [(5.2, 6.4, 0.25), (6.4, 5.2, 1.2)])
def test_the_camera_s_wandering_is_not_the_lead_s_way(first, then, way):
  """Codex 2026-12-31: 1.2 m of it were added to 0.25 m of the lead's, or hid 1.2 m of it."""
  hold = behind_a_motorcycle(seconds=3.0, camera=first)
  for i in range(200):
    look(hold, first + (then - first) * i / 199)
  n = round(way / 0.4 / DT)
  for i in range(n):
    look(hold, then + way * (i + 1) / n, vl=0.4)
  assert look(hold, then + way, 3.0)[-1].dRel == pytest.approx(5.2 + way, abs=0.05)
  assert all(lead.dRel == pytest.approx(5.2 + way, abs=0.05) for lead in hold.run(20, prob=0.35, x=then + way + 1.52, **LOST))


def test_one_near_radar_point_and_then_none_for_a_while():
  """Codex 2026-12-31: 7.4 m, a frame of 4.9 m, the camera's 7.4 m for 0.7 s, and the radar's 7.4 m was refused for good."""
  hold = Hold()
  hold.run(60, d=7.4, vl=0.0, x=7.4 + 1.52)
  hold.run(1, d=4.9, vl=0.0, x=7.4 + 1.52)
  look(hold, 7.4, 0.7)
  assert all(lead.dRel == pytest.approx(7.4) for lead in hold.run(60, d=7.4, vl=0.0, x=7.4 + 1.52))


def test_the_radar_s_next_lead_after_the_camera_moved_the_place_nearer():
  hold = behind_a_motorcycle(d=5.3, camera=4.7)
  assert look(hold, 4.7, 3.0)[-1].dRel == pytest.approx(4.7)
  assert all(lead.dRel == pytest.approx(4.7) for lead in hold.run(100, d=8.9, vl=0.0, x=4.7 + 1.52))


def test_the_camera_s_look_at_another_car_while_the_lead_moves_up():
  """Codex 2026-12-31: 0.4 m/s for 0.7 s, then a car at 10 m and 2 m/s for 0.35 s: the planner got it at once."""
  hold = behind_a_motorcycle(d=4.1, camera=4.1)
  look(hold, 4.1, 1.0)
  for i in range(14):
    look(hold, 4.1 + 0.02 * (i + 1), vl=0.4)
  assert all(lead.dRel < 4.5 and lead.vLead < 0.5 for i in range(7) for lead in look(hold, 10.0 + 0.1 * i, vl=2.0))
  assert look(hold, 4.5)[0].dRel < 4.6


def test_a_short_move_up_that_peaks_at_leaving_speed():
  """Codex 2026-12-31: 1.6 m/s for a moment, and then it stood 1.3 m further on and there was no lead."""
  hold = behind_a_motorcycle(d=3.6, camera=3.6)
  look(hold, 3.6, 1.0)
  d, v = 3.6, 0.0
  for i in range(32):
    v = max(v + (2.0 if i < 16 else -2.0) * DT, 0.0)
    d += v * DT
    if i < 18:
      look(hold, d, vl=v)
    else:
      assert hold.run(1, prob=0.35, x=d + 1.52, vm=v, **LOST)[0].status
  assert all(lead.status and 3.6 <= lead.dRel <= d + 0.05 for lead in hold.run(30, prob=0.35, x=d + 1.52, **LOST))


def test_a_lead_that_moves_up_while_the_camera_is_half_sure():
  """Codex 2026-12-31: radard takes a camera lead from probability 0.4 on."""
  hold = behind_a_motorcycle(camera=5.2)
  look(hold, 5.2, 1.0)
  for i in range(80):
    look(hold, 5.2 + 1.8 * i / 79, vl=0.45, prob=0.45)
  assert all(lead.dRel == pytest.approx(7.0, abs=0.06) for lead in look(hold, 7.0, 30.0))


@pytest.mark.parametrize('camera', [5.2, 8.0])
def test_a_near_radar_point_right_before_it_loses_the_lead(camera):
  """The near one is braked for, for SURE_TIME, and then the lead is where the radar had it before."""
  hold = behind_a_motorcycle(camera=camera)
  hold.run(2, d=2.8, vl=0.0, x=camera + 1.52)
  out = look(hold, camera, 30.0)
  assert out[0].dRel == pytest.approx(2.8)
  assert all(lead.dRel == pytest.approx(5.2, abs=0.01) for lead in out[frames(SURE_TIME):])


def test_the_camera_s_wrong_distance_is_not_taken_when_a_lead_that_moved_is_lost():
  """Codex 2026-12-31: 0.4 m/s, stopped at 4.14 m, and the camera's 7.3 m for 0.35 s: the brake was let go."""
  hold = behind_a_motorcycle(d=3.8, camera=7.1)
  for i in range(16):
    d = 3.8 + 0.02 * (i + 1)
    hold.run(1, d=d, vl=0.4, x=d + 3.3 + 1.52, vm=0.4)
  for i in range(9):
    lead, = look(hold, 7.42, vl=0.4)
    assert lead.dRel < 4.6


def test_a_car_that_cut_in_is_not_forgotten_for_the_one_before():
  """Codex 2026-12-31: 7.6 m for 0.3 s, 4.1 m of the radar for 0.1 s and of the camera for 3 s, and then 7.6 m again."""
  hold = Hold()
  hold.run(6, d=7.6, vl=0.0, x=7.6 + 1.52)
  hold.run(2, d=4.1, vl=0.0, x=4.2 + 1.52)
  look(hold, 4.2, 3.0)
  for i in range(16):
    look(hold, 4.2 + 0.05 * (i + 1))
  look(hold, 5.0, 0.2)
  assert all(lead.status and lead.dRel < 5.1 for lead in hold.run(30, prob=0.35, x=5.0 + 1.52, **LOST))


def test_a_motorcycle_that_leaves_between_the_cars():
  """Codex 2026-12-31: it moved off sideways, both saw the next car at 8.6 m, and 4.1 m stayed for good."""
  hold = behind_a_motorcycle(d=3.5, camera=6.8, seconds=2.0)
  for i in range(40):
    v = 0.3 * (i + 1) * DT
    d = 0.15 * ((i + 1) * DT) ** 2
    hold.run(1, d=3.5 + d, vl=v, x=6.8 + d + 1.52, vm=v)
  assert all(lead.dRel == pytest.approx(8.6) for lead in hold.run(100, d=8.6, vl=0.0, x=8.6 + 1.52)[frames(SURE_TIME):])
