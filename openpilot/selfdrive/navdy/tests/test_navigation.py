import json
from pathlib import Path

import pytest

from openpilot.selfdrive.navdy.navigation import FeedbackTracker, NavigationReader, camera_distance


def packet(sequence=1, age=0, active=True):
  return {
    'roadPreview': {'version': 1, 'session': 'road-session', 'sequence': sequence, 'ageMs': age, 'roadLimitKph': 60},
    'navigationFeedback': {'version': 1, 'session': 'navdy-session', 'sequence': sequence, 'ageMs': age,
                           'validForMs': max(0, 2500 - age),
                           'guidance': {'active': active, 'primaryType': 12, 'primaryDistanceMeters': 120,
                                        'secondaryType': 13, 'secondaryDistanceMeters': 500,
                                        'roadName': '서울역 "앞"\n좌회전', 'remainingDistanceMeters': 1500,
                                        'remainingTimeSeconds': 240,
                                        'trafficSignal': {'visible': True, 'red': True, 'left': False,
                                                          'green': False, 'remainingSeconds': 20}}},
    'cameraSpeedKph': 50, 'cameraSource': 'trafficNotification', 'cameraType': 'fixed', 'cameraDistance': '350 m',
  }


@pytest.mark.parametrize("fields,eligible", [
  ({"provider": "tmap", "currentRoadCategory": 0, "guidance": True, "reason": "ok"}, True),
  ({"provider": "tmap", "currentRoadCategory": 1, "guidance": True, "reason": "ok"}, True),
  ({"provider": "tmap", "currentRoadCategory": 2, "guidance": True, "reason": "ok"}, False),
  ({"provider": "tmap", "currentRoadCategory": True, "guidance": True, "reason": "ok"}, False),
  ({"provider": "tmap", "currentRoadCategory": 0, "guidance": True, "reason": "off_route"}, False),
  ({"provider": "naver", "currentRoadExpressway": True, "reason": "road_limit_only"}, True),
  ({"provider": "naver", "currentRoadExpressway": True, "reason": "ok", "guidance": True}, True),
  ({"provider": "naver", "currentRoadExpressway": True, "reason": "ok", "guidance": False}, False),
  ({"provider": "naver", "currentRoadExpressway": True, "reason": "off_route", "guidance": True}, False),
  ({"provider": "naver", "currentRoadExpressway": False, "reason": "ok", "guidance": True}, False),
  ({"provider": "naver", "currentRoadExpressway": False, "reason": "road_limit_only"}, False),
  ({"provider": "naver", "currentRoadExpressway": 1, "reason": "road_limit_only"}, False),
  ({"provider": "naver", "currentRoadCategory": 0, "reason": "road_limit_only"}, False),
  ({}, False),
])
def test_current_road_chosen_by_provider_without_renewing_fix(fields, eligible):
  tracker = FeedbackTracker()
  tracker.clock_synced = lambda: True
  source = packet()
  source["roadPreview"].update(roadLimitKph=100, observedAtMs=100000, **fields)
  assert tracker.accept(source, 10., 10., wall=100.)
  stamp = 10_000_000_000 if eligible else 0
  assert tracker.snapshot(10.).highway_mono_time_ns == stamp
  assert tracker.accept(source, 11., 11., wall=101.)
  assert tracker.snapshot(11.).highway_mono_time_ns == stamp
  other = packet(2)
  other["roadPreview"].update(roadLimitKph=100, observedAtMs=100000, **fields)
  assert tracker.accept(other, 11.5, 11.5, wall=101.5)
  assert tracker.snapshot(11.5).highway_mono_time_ns == stamp
  assert tracker.snapshot(12.5).highway_mono_time_ns == 0


def test_reused_fix_cannot_change_class_or_producer():
  for changed in ({"currentRoadExpressway": False}, {"session": "other"}, {"roadLimitKph": 110}):
    tracker = FeedbackTracker()
    tracker.clock_synced = lambda: True
    for index, extra in enumerate(({}, changed, {}), 1):
      source = packet(index)
      source["roadPreview"].update(provider="naver", currentRoadExpressway=True, reason="road_limit_only",
                                   roadLimitKph=100, observedAtMs=100000)
      source["roadPreview"].update(extra)
      now = 10. + index / 10
      assert tracker.accept(source, now, now, wall=now + 90)
      assert tracker.snapshot(now).highway_mono_time_ns == (10_000_000_000 if index == 1 else 0)


def test_complete_packet_and_independent_expiry():
  tracker = FeedbackTracker()
  assert tracker.accept(packet(age=1000), 10, 10)
  state = tracker.snapshot(10.5)
  assert state.speed.road_limit_kph == 60 and state.speed.sdi_speed_limit_kph == 50
  assert state.current.turn_type == 12 and state.current.distance_m == 120
  assert state.next.turn_type == 13 and state.route.remaining_distance_m == 1500
  assert state.current.main_text == '서울역 "앞"\n좌회전'
  assert state.traffic.lamp == 'red' and state.traffic.remain_sec == 18
  assert tracker.snapshot(12) is None  # No fresh USB ACK.


def test_repeated_ack_does_not_rejuvenate_frozen_guidance():
  tracker = FeedbackTracker()
  for now in (10, 11, 12, 13, 14):
    tracker.accept(packet(age=0), now, now)  # Same source session/sequence, even with dishonest age=0.
  state = tracker.snapshot(14)
  assert state.speed.sdi_present  # Legacy camera is independently current.
  assert state.speed.road_limit_kph is None
  assert not state.current.present and not state.traffic.present


def test_fresh_new_sequence_and_restart_session():
  tracker = FeedbackTracker()
  tracker.accept(packet(), 10, 10)
  tracker.accept(packet(sequence=2), 13, 13)
  assert tracker.snapshot(14).current.present
  value = packet(sequence=0)
  value['navigationFeedback']['session'] = 'restarted'
  tracker.accept(value, 14, 14)
  assert tracker.snapshot(15).current.present


def test_inactive_clear_preserves_only_fresh_independent_road_and_camera():
  tracker = FeedbackTracker()
  tracker.accept(packet(), 10, 10)
  tracker.accept(packet(sequence=2, active=False), 11, 11)
  state = tracker.snapshot(11)
  assert not state.current.present and not state.route.present and not state.traffic.present
  assert state.speed.road_limit_kph == 60


def test_road_heartbeat_does_not_reset_camera_distance_sequence():
  tracker = FeedbackTracker()
  tracker.accept(packet(), 10, 10)
  sequence = tracker.snapshot(10).speed.sequence
  tracker.accept(packet(sequence=2), 11, 11)
  assert tracker.snapshot(11).speed.sequence == sequence
  changed = packet(sequence=3)
  changed['cameraDistance'] = '300 m'
  tracker.accept(changed, 12, 12)
  assert tracker.snapshot(12).speed.sequence > sequence


def test_fresh_phone_sdi_bump_is_independent_of_legacy_camera():
  tracker = FeedbackTracker()
  value = packet()
  value['navigationFeedback']['guidance']['sdi'] = {'type': 22, 'distanceMeters': 127}
  tracker.accept(value, 10, 10)
  state = tracker.snapshot(10)
  assert state.speed.sdi_present and state.speed.secondary_sdi_present
  assert state.speed.secondary_sdi_type == 22 and state.speed.secondary_sdi_distance_m == 127
  for now in (11, 12, 13, 14):
    tracker.accept(value, now, now)
  assert not tracker.snapshot(14).speed.secondary_sdi_present


@pytest.mark.parametrize('mutate', [
  lambda p: p['roadPreview'].update(roadLimitKph=True),
  lambda p: p['roadPreview'].update(roadLimitKph=61),
  lambda p: p['roadPreview'].update(ageMs=-1),
  lambda p: p['roadPreview'].update(ageMs=4001),
  lambda p: p['roadPreview'].update(version=True),
  lambda p: p['roadPreview'].update(sequence=True),
])
def test_bad_road_does_not_become_speed_limit(mutate):
  value = packet()
  mutate(value)
  tracker = FeedbackTracker()
  tracker.accept(value, 10, 10)
  assert tracker.snapshot(10).speed.road_limit_kph is None


@pytest.mark.parametrize('value', [None, [], True, float('nan'), float('inf'), -1, 100000])
def test_bad_receive_timestamp(value):
  assert not FeedbackTracker().accept(packet(), value, 10)


def test_malformed_camera_clears_prior_camera():
  tracker = FeedbackTracker()
  tracker.accept(packet(), 10, 10)
  value = packet(2)
  value['cameraType'] = []
  tracker.accept(value, 11, 11)
  assert not tracker.snapshot(11).speed.sdi_present


def test_old_apk_still_supplies_camera_without_claiming_tbt():
  value = packet()
  value.pop('navigationFeedback')
  tracker = FeedbackTracker()
  tracker.accept(value, 10, 10)
  assert tracker.snapshot(10).speed.sdi_present
  assert not tracker.snapshot(10).current.present and not tracker.extended


def test_signal_deadline_cannot_be_extended_by_ack_or_packet_loss():
  tracker = FeedbackTracker()
  value = packet()
  value['navigationFeedback']['validForMs'] = 100
  tracker.accept(value, 10, 10)
  assert tracker.snapshot(10).traffic.present
  replay = packet()
  tracker.accept(replay, 10.05, 10.05)
  assert not tracker.snapshot(10.11).traffic.present
  assert not tracker.snapshot(10.11).current.present


def test_older_extended_apk_without_signal_deadline_cannot_publish_signal():
  tracker = FeedbackTracker()
  value = packet()
  value['navigationFeedback'].pop('validForMs')
  tracker.accept(value, 10, 10)
  assert tracker.snapshot(10).current.present
  assert not tracker.snapshot(10).traffic.present


def test_reader_checks_record_age_not_file_mtime(tmp_path):
  path = tmp_path / 'feedback.json'
  path.write_text(json.dumps({'receivedAt': 10, 'feedback': packet()}))
  reader = NavigationReader(path)
  assert reader.read(10).current.present
  path.write_text(json.dumps({'receivedAt': 10, 'feedback': packet()}))
  assert reader.read(12) is None
  path.write_text('[]')
  assert reader.read(13) is None
  path.write_text('x' * 34000)
  assert reader.read(14) is None


@pytest.mark.parametrize(('value', 'expected'), [('1.3km', 1300), ('320 m', 320), ('--', None), ('-3 m', None),
                                               ('0 m', None), ('9999999 km', None), ([], None)])
def test_camera_distance(value, expected):
  assert camera_distance(value) == expected


def test_no_vehicle_command_or_bluetooth_reset_in_transport():
  source = (Path(__file__).parents[1] / 'transport.py').read_text()
  for forbidden in ('kill-server', 'svc bluetooth', 'force-stop', '/sys/kernel', 'reboot'):
    assert forbidden not in source


def test_preview_bump_survives_another_selected_sign():
  value = packet()
  value['roadPreview'].update(guidance=True, bumpDistanceM=96)
  value['navigationFeedback']['guidance']['sdi'] = {'type': 18, 'distanceMeters': 40}
  tracker = FeedbackTracker()
  tracker.accept(value, 10, 10)
  state = tracker.snapshot(10)
  assert state.speed.secondary_sdi_type == 22
  assert state.speed.secondary_sdi_distance_m == 96
  assert state.speed.sdi_type == 1


def test_guidance_bump_takes_precedence_over_preview():
  value = packet()
  value['roadPreview'].update(guidance=True, bumpDistanceM=130)
  value['navigationFeedback']['guidance']['sdi'] = {'type': 22, 'distanceMeters': 96}
  tracker = FeedbackTracker()
  tracker.accept(value, 10, 10)
  assert tracker.snapshot(10).speed.secondary_sdi_distance_m == 96


@pytest.mark.parametrize('distance', [0, -1, None, True, '0', float('nan'), float('inf')])
def test_new_bump_clear_cannot_revive_older_preview(distance):
  value = packet()
  value['roadPreview'].update(guidance=True, bumpDistanceM=96)
  value['navigationFeedback']['guidance']['sdi'] = {'type': 22, 'distanceMeters': 5}
  tracker = FeedbackTracker()
  tracker.accept(value, 10, 10)
  assert tracker.snapshot(10).speed.secondary_sdi_distance_m == 5
  value['navigationFeedback']['sequence'] = 2
  value['navigationFeedback']['guidance']['sdi']['distanceMeters'] = distance
  tracker.accept(value, 11, 11)
  state = tracker.snapshot(11)
  assert not state.speed.secondary_sdi_present
  assert state.speed.secondary_sdi_distance_m == 0


@pytest.mark.parametrize('distance', [True, None, '96', -1, 0, 2001, float('nan'), float('inf')])
def test_preview_bump_rejects_invalid_distance(distance):
  value = packet()
  value['roadPreview'].update(guidance=True, bumpDistanceM=distance)
  tracker = FeedbackTracker()
  tracker.accept(value, 10, 10)
  assert not tracker.snapshot(10).speed.secondary_sdi_present


@pytest.mark.parametrize('clear', ['guidance', 'road', 'expiry'])
def test_preview_bump_clear_and_frozen_sequence(clear):
  value = packet()
  value['roadPreview'].update(guidance=True, bumpDistanceM=96)
  tracker = FeedbackTracker()
  tracker.accept(value, 10, 10)
  assert tracker.snapshot(10).speed.secondary_sdi_present
  if clear == 'guidance':
    value['navigationFeedback']['sequence'] = 2
    value['navigationFeedback']['guidance']['active'] = False
  elif clear == 'road':
    value['roadPreview']['sequence'] = 2
    value['roadPreview']['guidance'] = False
  for now in (11, 12, 13, 14):
    tracker.accept(value, now, now)
    if clear != 'expiry':
      assert not tracker.snapshot(now).speed.secondary_sdi_present
  assert not tracker.snapshot(14).speed.secondary_sdi_present


@pytest.mark.parametrize('segments,total', [
  ([{'endM': 1500, 'status': 'G'}], 1500),
  ([{'endM': 500, 'status': 'G'}, {'endM': 1500, 'status': 'R'}], 1500),
  # Naver has nothing for small roads: the stretch is told as unknown, and the rest of the bar stays
  ([{'endM': 90, 'status': 'U'}, {'endM': 1200, 'status': 'O'}, {'endM': 1500, 'status': 'U'}], 1500),
])
def test_route_traffic_is_preserved(segments, total):
  value = packet()
  value['navigationFeedback']['guidance'].update(trafficTotalMeters=total, trafficSegments=segments)
  tracker = FeedbackTracker()
  tracker.accept(value, 10, 10)
  route = tracker.snapshot(10).route
  assert route.traffic_total_m == total
  assert route.traffic_segments == tuple((s['endM'], s['status']) for s in segments)


@pytest.mark.parametrize('segments', [
  [{'endM': True, 'status': 'G'}], [{'endM': float('nan'), 'status': 'G'}],
  [{'endM': 2000, 'status': 'G'}], [{'endM': 500, 'status': 'G'}, {'endM': 400, 'status': 'R'}],
  [{'endM': 500, 'status': 'bad'}], [{'endM': 500, 'status': []}],
  [{'endM': i+1, 'status': 'G'} for i in range(65)], 'not-an-array',
])
def test_bad_route_traffic_cannot_break_guidance(segments):
  value = packet()
  value['navigationFeedback']['guidance'].update(trafficTotalMeters=1500, trafficSegments=segments)
  tracker = FeedbackTracker()
  tracker.accept(value, 10, 10)
  state = tracker.snapshot(10)
  assert state.current.present
  assert state.route.traffic_segments == () and state.route.traffic_total_m == 0


def lane_feedback(sequence=1, lane=None, age=0, valid_for=4000, active=True, session='navdy-session', ahead=None):
  lanes = {'laneExport': 1, 'lane': lane, 'active': active}
  if ahead is not None:
    lanes['aheadLanes'] = ahead
  return {'version': 1, 'session': session, 'sequence': sequence, 'ageMs': age, 'validForMs': valid_for,
          'lanes': lanes}


def with_lanes(value, lanes):
  value['laneFeedback'] = lanes
  return value


def test_tmap_lanes_come_from_navdy_lane_feedback():
  tracker = FeedbackTracker()
  lane = {'count': 4, 'distanceM': 180, 'currentLane': 3, 'available': [0, 1, 1, 0]}
  assert tracker.accept(with_lanes(packet(), lane_feedback(lane=lane, ahead=[{'count': 5, 'distanceM': 700}])), 10, 10)
  state = tracker.lane(10.5)
  assert (state.current.count, state.current.distance_m, state.current.current_lane) == (4, 180, 3)
  assert state.current.available == (0, 1, 1, 0) and [item.count for item in state.ahead] == [5]
  assert state.age_s == pytest.approx(0.5)
  assert tracker.snapshot(10.5).current.turn_type == 12   # the guidance is untouched
  assert tracker.lane(12) is None   # no fresh ACK


def test_lanes_never_touch_the_guidance_observation():
  # Navdy v194 keeps lane-only changes out of the guidance: the guidance sequence and age stay, only the lanes move.
  tracker = FeedbackTracker()
  assert tracker.accept(with_lanes(packet(), lane_feedback(1, {'count': 3, 'distanceM': 40})), 10, 10)
  revision, revisions = tracker.revision, dict(tracker.revisions)
  first = tracker.snapshot(10).current
  assert tracker.accept(with_lanes(packet(age=1000), lane_feedback(2, {'count': 3, 'distanceM': 30})), 11, 11)
  assert tracker.revision == revision and tracker.revisions == revisions
  second = tracker.snapshot(11).current
  assert second.sequence == first.sequence and second.received_mono_time_ns == 10_000_000_000
  assert tracker.lane(11).current.distance_m == 30 and tracker.lane(11).age_s == 0


@pytest.mark.parametrize('missing', [None, 'absent', {'version': 2}, {'version': 1, 'session': 's', 'sequence': 1}])
def test_lanes_dropped_when_navdy_stops_sending_them(missing):
  tracker = FeedbackTracker()
  assert tracker.accept(with_lanes(packet(), lane_feedback(1, {'count': 3, 'distanceM': 40})), 10, 10)
  value = packet()
  if missing != 'absent':
    value['laneFeedback'] = missing
  assert tracker.accept(value, 10.2, 10.2)
  assert tracker.lane(10.3) is None
  assert tracker.snapshot(10.3).current.present


def test_lanes_keep_their_own_time_and_deadline():
  tracker = FeedbackTracker()
  assert tracker.accept(with_lanes(packet(), lane_feedback(1, {'count': 3, 'distanceM': 40}, age=500)), 10, 10)
  assert tracker.lane(10).age_s == pytest.approx(0.5)
  # The guidance expires (validForMs 2500); fresh lanes do not go with it.
  assert tracker.accept(with_lanes(packet(), lane_feedback(2, {'count': 3, 'distanceM': 20})), 12.4, 12.4)
  assert not tracker.snapshot(12.6).current.present
  assert tracker.lane(12.6).current.distance_m == 20
  # A repeat of the same sequence can only shorten the deadline; a late, older sequence is ignored.
  assert tracker.accept(with_lanes(packet(), lane_feedback(2, {'count': 3, 'distanceM': 20}, valid_for=300)), 12.8, 12.8)
  assert tracker.lane(13.0) is not None and tracker.lane(13.2) is None
  assert tracker.accept(with_lanes(packet(), lane_feedback(1, {'count': 3, 'distanceM': 99})), 13.3, 13.3)
  assert tracker.lane(13.4) is None


def test_lanes_need_active_guidance_and_take_a_new_session():
  tracker = FeedbackTracker()
  assert tracker.accept(with_lanes(packet(), lane_feedback(5, {'count': 2}, active=False)), 10, 10)
  assert tracker.lane(10.1) is None
  assert tracker.accept(with_lanes(packet(), lane_feedback(1, {'count': 2}, session='restarted')), 10.2, 10.2)
  assert tracker.lane(10.3).current.count == 2
  assert tracker.accept(with_lanes(packet(), lane_feedback(2, None, session='restarted')), 10.4, 10.4)
  lane = tracker.lane(10.5)
  assert lane is not None and lane.current is None and lane.ahead == ()


def test_no_observation_ack_keeps_lanes():
  tracker = FeedbackTracker()
  assert tracker.accept(with_lanes(packet(), lane_feedback(1, {'count': 3, 'distanceM': 40})), 10, 10)
  assert not tracker.accept({'navigationFeedback': None, 'modelNavigation': None}, 10.2, 10.2)
  assert tracker.lane(10.3).current.count == 3


def test_lane_gap_keeps_sequence_and_deadline():
  # An ACK without lanes (no room, an older HUD) drops them, but a later repeat of the same HUD snapshot keeps the
  # deadline it had already shortened to, and an older sequence still cannot come back.
  for gap in (None, 'absent', {'version': 2}):
    tracker = FeedbackTracker()
    assert tracker.accept(with_lanes(packet(), lane_feedback(2, {'count': 3, 'distanceM': 40})), 10, 10)
    assert tracker.accept(with_lanes(packet(), lane_feedback(2, {'count': 3, 'distanceM': 40}, age=500,
                                                             valid_for=3000)), 10.5, 10.5)
    value = packet()
    if gap != 'absent':
      value['laneFeedback'] = gap
    assert tracker.accept(value, 11.2, 11.2)
    assert tracker.lane(11.3) is None
    assert tracker.accept(with_lanes(packet(), lane_feedback(2, {'count': 3, 'distanceM': 40}, age=1700,
                                                             valid_for=2300)), 11.7, 11.7)
    assert tracker.lane(13.4).age_s == pytest.approx(3.4)
    assert tracker.lane(13.6) is None
    assert tracker.accept(with_lanes(packet(), lane_feedback(1, {'count': 9})), 11.9, 11.9)
    assert tracker.lane(12).current.count == 3   # the older sequence is ignored
    assert tracker.accept(with_lanes(packet(), lane_feedback(3, {'count': 4})), 12.1, 12.1)
    assert tracker.lane(12.2).current.count == 4


@pytest.mark.parametrize('field, bad', [('ageMs', 10**400), ('ageMs', float('nan')), ('validForMs', 10**400),
                                        ('sequence', 10**400), ('lanes', {'laneExport': 1, 'lane': {'count': 10**400}})])
def test_malformed_lanes_never_break_the_guidance(field, bad):
  tracker = FeedbackTracker()
  lanes = lane_feedback(1, {'count': 3})
  lanes[field] = bad
  assert tracker.accept(with_lanes(packet(), lanes), 10, 10)
  assert tracker.snapshot(10.1).current.turn_type == 12
  lane = tracker.lane(10.1)
  assert lane is None or lane.current is None


def test_sdi_slot_is_a_display_sign_only():
  """Any SDI kind in the guidance slot (a bus lane here) reaches the HUD's sign without becoming a camera or a bump,
  and without bumping the speed sequence that re-applies speed control."""
  tracker = FeedbackTracker()
  value = packet()
  value['cameraSpeedKph'] = 0
  value['navigationFeedback']['guidance']['sdi'] = {'type': 9, 'distanceMeters': 210}
  tracker.accept(value, 10, 10)
  state = tracker.snapshot(10)
  assert (state.speed.sign_type, state.speed.sign_distance_m) == (9, 210)
  assert not state.speed.sdi_present and not state.speed.secondary_sdi_present
  sequence = state.speed.sequence
  value = packet(sequence=2)
  value['cameraSpeedKph'] = 0
  value['navigationFeedback']['guidance']['sdi'] = {'type': 9, 'distanceMeters': 150}
  tracker.accept(value, 11, 11)
  state = tracker.snapshot(11)
  assert state.speed.sign_distance_m == 150 and state.speed.sequence == sequence
  for n, bad in enumerate(({'type': 9}, {'type': 'x', 'distanceMeters': 5}, {'type': 9, 'distanceMeters': 0},
                           {'type': -1, 'distanceMeters': 50}, {'type': True, 'distanceMeters': 50}, None), start=3):
    value = packet(sequence=n)
    value['navigationFeedback']['guidance']['sdi'] = bad
    tracker.accept(value, 9 + n, 9 + n)
    assert tracker.snapshot(9 + n).speed.sign_type == -1, bad
