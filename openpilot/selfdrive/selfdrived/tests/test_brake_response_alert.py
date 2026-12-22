"""brakeNoResponse (user request 2026-12-22): the friction brake is asked for and the car does not slow down. Alert only."""
from pathlib import Path

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived import brake_response_alert as m
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.brake_response_alert import BrakeResponseAlert
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Events, Priority

EventName = log.OnroadEvent.EventName
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert
AlertStatus = log.SelfdriveState.AlertStatus
DT = 0.01

# Traverse 0000032e--038c675381--7/8, 2026-12-22: (s from --7's start, brake counts sent, aEgo, km/h)
FAILURE = [(58.0, 34, -0.35, 17.7), (58.4, 45, -0.29, 17), (59.0, 61, -0.31, 16.6), (59.6, 87, -0.12, 16.2),
           (60.1, 110, -0.16, 15.8), (60.4, 120, -0.22, 15.7), (60.7, 135, -0.08, 15.4), (61.0, 148, -0.09, 15.3),
           (61.3, 172, -0.04, 15.3), (61.6, 192, -0.01, 15.2), (61.9, 229, -0.07, 15.1), (62.2, 259, -0.03, 15.0)]
# the same car stopping normally two minutes earlier (--5) and hard at speed 3.5 minutes later (--11)
NORMAL = [(43.6, 8, 0.08, 19.1), (44.2, 15, -0.30, 18.8), (44.8, 26, -0.25, 18.3), (45.4, 42, -0.25, 17.7),
          (46.0, 57, -0.42, 17.0), (46.6, 58, -0.78, 15.6), (47.2, 55, -0.79, 13.8), (47.8, 94, -0.81, 12.2),
          (48.4, 113, -1.03, 10.2), (49.0, 85, -1.05, 7.9), (49.6, 65, -0.87, 6.0), (50.2, 56, -0.60, 4.5)]
HARD = [(0.8, 0, 0.03, 86.1), (1.02, 34, -0.26, 86.0), (1.1, 97, -0.13, 86.0), (1.21, 128, -0.27, 85.8), (1.4, 190, -0.51, 85.5),
        (1.7, 260, -1.22, 84.2), (2.0, 307, -2.30, 81.9), (2.3, 326, -2.61, 79.1), (2.6, 350, -2.30, 76.5), (2.9, 357, -3.02, 73.6)]


def frame(**kw):
  args = {'controlling': True, 'brake': 150.0, 'a_ego': -0.05, 'v_ego': 15 / 3.6, 'standstill': False,
          'pedal_pressed': False, 'pitch': 0.0}
  args.update(kw)
  return args


def run(alert, t0, t1, dt=DT, **kw):
  """Frames from t0 to t1 (exclusive); the times the alert was raised."""
  return [round(t0 + i * dt, 3) for i in range(round((t1 - t0) / dt)) if alert.update(t0 + i * dt, **frame(**kw))]


def replay(points, dt=DT, pitch=0.0):
  alert, out = BrakeResponseAlert(), []
  for (t, *a), (t1, *b) in zip(points, points[1:], strict=False):
    for i in range(round((t1 - t) / dt)):
      f = i * dt / (t1 - t)
      brake, a_ego, kph = (x + (y - x) * f for x, y in zip(a, b, strict=True))
      if alert.update(t + i * dt, **frame(brake=brake, a_ego=a_ego, v_ego=kph / 3.6, pitch=pitch)):
        out.append(round(t + i * dt, 2))
  return out


@pytest.mark.parametrize('dt', [0.01, 0.1])   # selfdrived, qlog
def test_recorded_failure_warns_well_before_the_driver_braked(dt):
  on = replay(FAILURE, dt, pitch=-0.024)   # as livePose read it there
  assert on and on[0] < 60.3               # the driver braked at 62.4
  assert on == sorted(on) and len(on) >= (62.2 - on[0]) / dt - 2   # stays up


@pytest.mark.parametrize('points', [NORMAL, HARD])
def test_recorded_normal_braking_is_quiet(points):
  assert replay(points) == []


def test_needs_the_lag_and_the_confirmation():
  on = run(BrakeResponseAlert(), 10.0, 13.0)
  assert on[0] == pytest.approx(10.0 + m.LAG_S + m.CONFIRM_S, abs=0.03)


def test_a_rising_request_is_measured_against_what_it_was():
  # 0 -> 300 counts in 0.6 s with the car answering 0.5 s later, as at speed
  alert = BrakeResponseAlert()
  for i in range(200):
    t = i * DT
    brake = min(t / 0.6, 1.0) * 300
    got = min(max(t - 0.5, 0.0) / 0.6, 1.0) * 3.0
    assert not alert.update(t, **frame(brake=brake, a_ego=-got, v_ego=20.0))


def test_quiet_without_a_real_request_or_control():
  for kw in ({'brake': m.MIN_BRAKE - 5}, {'controlling': False}, {'standstill': True}, {'pedal_pressed': True},
             {'v_ego': 3 / 3.6}, {'a_ego': -0.8}):
    assert run(BrakeResponseAlert(), 0.0, 4.0, **kw) == [], kw


def test_slope():
  # downhill 5 %: the hill takes part of the 0.8 asked, not a failure
  assert run(BrakeResponseAlert(), 0.0, 4.0, brake=80.0, a_ego=-0.25, pitch=-0.05) == []
  # uphill 5 %: the hill alone slows it 0.5, the brakes give nothing
  assert run(BrakeResponseAlert(), 0.0, 4.0, brake=80.0, a_ego=-0.5, pitch=0.05)
  # a broken pitch does not hide a dead brake
  assert run(BrakeResponseAlert(), 0.0, 4.0, brake=390.0, a_ego=0.0, pitch=-1.0)


@pytest.mark.parametrize('kw', [{'pedal_pressed': True}, {'controlling': False}, {'standstill': True, 'v_ego': 0.0}])
def test_ends_at_once_when_the_driver_takes_over_or_it_stands(kw):
  alert = BrakeResponseAlert()
  assert run(alert, 0.0, 2.0)
  assert not alert.update(2.0, **frame(**kw))
  # and starts over: not back on the next frame
  assert run(alert, 2.01, 2.5) == []


def test_ends_after_the_car_slows_as_asked_or_the_request_goes():
  for kw, ends in (({'a_ego': -1.5}, m.RECOVER_S), ({'brake': 0.0}, m.DIP_S + m.LAG_S)):
    alert = BrakeResponseAlert()
    run(alert, 0.0, 3.0)
    on = run(alert, 3.0, 5.0, **kw)
    assert on and on[-1] == pytest.approx(3.0 + ends, abs=0.05), kw


def test_stays_up_below_the_entry_speed_and_through_a_short_recovery():
  alert = BrakeResponseAlert()
  run(alert, 0.0, 2.0)
  assert len(run(alert, 2.0, 2.5, v_ego=2 / 3.6)) == 50
  assert len(run(alert, 2.5, 2.8, a_ego=-1.5)) == 30
  assert len(run(alert, 2.8, 4.0)) == 120


@pytest.mark.parametrize('low', [0.0, 55.0])
def test_a_momentary_dip_of_the_request_is_not_letting_go(low):
  # every 0.8 s the request falls to `low` for 40 ms: neither keeps the alert away nor ends it
  alert = BrakeResponseAlert()
  on = [round(i * DT, 2) for i in range(500) if alert.update(i * DT, **frame(brake=low if i % 80 >= 76 else 150.0))]
  assert on[0] == pytest.approx(m.LAG_S + m.CONFIRM_S, abs=0.03) and len(on) == 500 - round(on[0] / DT)


def test_a_longer_drop_of_the_request_is_not_the_car_answering():
  # 150 -> 60 for 0.12 s every 0.8 s, the car slowing by 0.38 all along: stays up once it is
  alert = BrakeResponseAlert()
  assert run(alert, 0.0, 2.0)
  assert all(alert.update(2.0 + i * DT, **frame(brake=60.0 if i % 80 >= 68 else 150.0, a_ego=-0.38)) for i in range(500))


def test_a_stalled_loop_is_not_time_seen_failing():
  alert = BrakeResponseAlert()
  run(alert, 0.0, 2.0, a_ego=-1.5)
  assert not alert.update(2.34, **frame()) and not alert.update(2.35, **frame())


def test_two_good_frames_around_a_gap_prove_nothing():
  for on, a_ego in ((True, -1.5), (False, -0.05)):
    alert = BrakeResponseAlert()
    # up with a dead brake, or down with a working one; then only every 0.49 s a usable frame says the opposite
    assert bool(run(alert, 0.0, 2.0, a_ego=-0.05 if on else -1.5)) == on
    seen = [alert.update(2.0 + i * DT, **frame(a_ego=a_ego, fresh=i % 49 == 0)) for i in range(400)]
    assert set(seen) == {on}


@pytest.mark.parametrize('bad', [{'fresh': False}, {'pitch': float('nan')}, {'a_ego': float('nan')}, {'brake': float('inf')}])
def test_unusable_frames_are_skipped_not_judged(bad):
  assert run(BrakeResponseAlert(), 0.0, 4.0, **bad) == []
  assert run(BrakeResponseAlert(), 0.0, 4.0, a_ego=-1.5, **{k: v for k, v in bad.items() if k != 'a_ego'}) == []
  # 0.15 s of them while it is up: stays up; the driver's pedal still ends it at once; for longer than MAX_GAP_S it ends
  alert = BrakeResponseAlert()
  run(alert, 0.0, 2.0)
  assert len(run(alert, 2.0, 2.15, **bad)) == 15 and alert.update(2.15, **frame())
  assert not alert.update(2.16, **frame(**bad, pedal_pressed=True))
  alert = BrakeResponseAlert()
  run(alert, 0.0, 2.0)
  assert run(alert, 2.0, 4.0, **bad)[-1] == pytest.approx(2.0 + m.MAX_GAP_S, abs=0.03)


def test_a_gap_in_the_updates_starts_over():
  alert = BrakeResponseAlert()
  run(alert, 0.0, 1.0)
  assert run(alert, 5.0, 5.0 + m.LAG_S + m.CONFIRM_S - 0.05) == []


def test_event_is_a_critical_sound_that_sends_no_collision_warning_to_the_car():
  alert = EVENTS[EventName.brakeNoResponse]
  assert set(alert) == {ET.PERMANENT}      # changes no engagement state
  alert = alert[ET.PERMANENT]
  assert Priority.HIGH < alert.priority < Priority.HIGHEST and alert.audible_alert == AudibleAlert.stopStop
  assert alert.visual_alert == VisualAlert.brakePressed
  assert '브레이크' in alert.alert_text_1


@pytest.mark.parametrize('collision', ['fcw', 'stockAeb'])
def test_a_collision_warning_stays_up_over_it(collision):
  am = AlertManager()
  for i in range(300):
    events = Events()
    if i < 100:
      events.add(getattr(EventName, collision))
    if i >= 50:
      events.add(EventName.brakeNoResponse)
    am.add_many(i, events.create_alerts([ET.PERMANENT]))
    am.process_alerts(i, set())
    name = am.current_alert.alert_type.split('/')[0]
    assert name == (collision if i < 100 else name) and (i < 299 or name == 'brakeNoResponse')
    assert (am.current_alert.visual_alert == VisualAlert.fcw) == (name == collision)


def test_no_lesser_notice_covers_it():
  # every other alert that comes up while engaged and is not a collision warning, a takeover or a disengagement
  over = {EventName.fcw, EventName.stockAeb}
  for event, alerts in EVENTS.items():
    for kind in (ET.WARNING, ET.PERMANENT):
      alert = alerts.get(kind)
      if event not in over and hasattr(alert, 'priority') and event != EventName.brakeNoResponse:
        assert alert.priority < Priority.URGENT or alert.alert_status == AlertStatus.critical, (event, kind)
  am = AlertManager()
  for i in range(600):
    events = Events()
    events.add(EventName.brakeNoResponse)
    if i >= 100:
      events.add(EventName.speedTooHigh)
    am.add_many(i, events.create_alerts([ET.PERMANENT, ET.WARNING]))
    am.process_alerts(i, set())
    assert am.current_alert.alert_type.startswith('brakeNoResponse')


def test_module_and_wiring_send_no_command():
  root = Path(m.__file__).parent
  src = (root / 'selfdrived.py').read_text()
  assert src.count('EventName.brakeNoResponse') == 1
  assert 'actuators' not in (root / 'brake_response_alert.py').read_text()
