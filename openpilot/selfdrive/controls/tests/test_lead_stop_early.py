from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib.lead_stop_early import LeadStopEarly, lead_stop_early_supported

DT = 0.05


def lead(d_rel=7.6, v_lead=0.0, *, track=7, status=True, radar=True):
  return SimpleNamespace(status=status, radar=radar, radarTrackId=track, dRel=d_rel, vLead=v_lead)


def step(stop, *, d_rel=7.6, v_lead=0.0, v_ego=0.45, a_target=-0.12, should_stop=False, allowed=True, track=7, **kw):
  return stop.update(allowed=allowed, v_ego=v_ego, a_target=a_target, should_stop=should_stop,
                     lead=lead(d_rel, v_lead, track=track, **kw), stop_distance=6.5)


def begun(**kw):
  stop = LeadStopEarly(DT)
  assert [step(stop, **kw) for _ in range(6)] == [False] * 5 + [True]
  return stop


def never(**kw):
  stop = LeadStopEarly(DT)
  return not any(step(stop, **kw) for _ in range(60))


def test_weak_creep_up_to_a_standing_lead_begins_the_stop():
  # 00000341 21:27:02: 1.6 km/h, 7.6 m, plan -0.12; the plan's own stop came 1.8 s later
  begun()


@pytest.mark.parametrize('kw', [
  dict(v_ego=0.5), dict(v_ego=0.0),        # still a real approach, or already standing
  dict(d_rel=8.1),                         # more than 1.5 m to go
  dict(a_target=-0.3), dict(a_target=.05), # a stop with real braking, or moving off
  dict(v_lead=0.2), dict(v_lead=-0.2),     # the lead moves
  dict(should_stop=True), dict(allowed=False), dict(status=False), dict(radar=False), dict(track=-1),
  dict(v_ego=float('nan')), dict(d_rel=float('nan')),
])
def test_nothing_else_begins_it(kw):
  assert never(**kw)


def test_the_lead_must_have_stood_for_a_moment_on_one_track():
  stop = LeadStopEarly(DT)
  assert not any(step(stop, track=track) for track in [1] * 5 + [2] * 5 + [3] * 5)
  assert step(stop, track=3)
  stop = LeadStopEarly(DT)
  assert not any(step(stop, v_lead=v) for v in ([0.0] * 5 + [0.2]) * 4)


def test_it_holds_to_standstill_and_while_the_plan_would_creep_on():
  stop = begun()
  for v_ego, d_rel in ((0.3, 7.4), (0.1, 7.3), (0.0, 7.25), (0.0, 7.3), (0.0, 7.2)):
    assert step(stop, v_ego=v_ego, d_rel=d_rel, a_target=0.1)
  assert all(step(stop, v_ego=0.0, d_rel=7.2, v_lead=0.1, track=9, a_target=0.1) for _ in range(200))


@pytest.mark.parametrize('kw', [dict(v_lead=0.4), dict(d_rel=7.6), dict(allowed=False), dict(status=False), dict(radar=False)])
def test_it_lets_go_when_the_lead_leaves_or_the_driver_takes_over(kw):
  stop = begun(d_rel=7.4)
  assert step(stop, d_rel=7.2, v_ego=0.0)
  assert not step(stop, **{'d_rel': 7.2, 'v_ego': 0.0, **kw})
  assert not step(stop, d_rel=7.6, v_lead=0.5, v_ego=0.0, a_target=0.2)


def test_only_the_traverse_with_openpilot_longitudinal():
  cp = lambda name, op_long=True: SimpleNamespace(carFingerprint=name, openpilotLongitudinalControl=op_long)
  assert lead_stop_early_supported(cp('CHEVROLET_TRAVERSE'))
  assert not lead_stop_early_supported(cp('CHEVROLET_TRAVERSE', False))
  assert not lead_stop_early_supported(cp('CHEVROLET_BOLT_EUV'))
  assert not lead_stop_early_supported(cp('CHEVROLET_MALIBU_HYBRID_CC'))
