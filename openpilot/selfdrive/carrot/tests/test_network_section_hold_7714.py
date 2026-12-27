"""Section hold on the 7714 (carrotNavi v2) network path.

The no-Navdy TMAP sends its section over 7714 only, built from the same TMAP section object the
Navdy relay reads. On 2026-11-06 (000001e3--fadf58a9f5--78) that object stopped reporting the
section 19 s after the position was lost in an undersea tunnel, so a 7714 car would lose the cap
the same way. These tests run the real carrotNavi parser and _update_carrot_navi.
"""
import time

import pytest

from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.carrot_navi_control import parse_carrot_navi_control
from openpilot.selfdrive.carrot.carrot_serv import NAVI_SOURCE_NAVDY
from openpilot.selfdrive.carrot.tests.test_network_section_hold import setup, tmap


def v2(seq, distance=None, limit=50, *, active=True, suspended=False, section_off_route=False,
       camera=None, off_route=False, session='s1', connected=True):
  """One carrotNavi message. distance None: no section at all. camera: (sdi type, distance, limit)."""
  speed = {"meta": {"present": True, "sequence": seq}, "roadLimitValid": True, "roadLimitKph": 80}
  if distance is not None:
    speed.update(sectionPresent=True, sectionActive=active, sectionSpeedLimitKph=limit,
                 sectionRemainingDistanceM=float(distance), sectionSuspended=suspended,
                 sectionOffRoute=section_off_route)
  if camera is not None:
    speed.update(sdiPresent=True, sdiType=camera[0], sdiDistanceM=camera[1], sdiSpeedLimitKph=camera[2])
  return {"schemaVersion": 1, "connected": connected, "sessionId": session, "speed": speed,
          "navigationStatus": {"meta": {"present": True, "sequence": 1}, "offRoute": off_route,
                               "guidanceActive": True}}


def setup_7714(monkeypatch, **settings):
  serv, sm, pm, sent, clock = setup(monkeypatch, **settings)
  monkeypatch.setattr(serv, '_update_carrot_navi', carrot_serv.CarrotServ._update_carrot_navi.__get__(serv))
  sm.alive = {**sm.alive, 'carrotNavi': True}
  sm.valid = {'carrotNavi': True}
  sm.updated = {'carrotNavi': False}
  return serv, sm, pm, sent, clock


def sdi_section(seq, sdi_type, distance, block_type, block_distance, limit=60):
  """A section TMAP reports through its safety item only, sectionPresent false."""
  message = v2(seq, camera=(sdi_type, distance, limit))
  message['speed'].update(sdiSectionType=2, sdiBlockType=block_type, sdiBlockSpeedKph=limit, sdiBlockDistanceM=block_distance)
  return message


def step(serv, sm, pm, sent, clock, t, travelled, message=None, position='none'):
  """message None: a heartbeat frame (no new carrotNavi). position: the fresh fix this frame."""
  clock[0] = t
  sm.updated['carrotNavi'] = message is not None
  if message is not None:
    sm['carrotNavi'] = message
  sources = serv._gps_sources()
  for name in ('phone', 'device', 'vehicle', 'external_navi'):
    sources.remove(name)
  if position != 'none':
    sources.put(position, 37.5, 127.0, None, 10.0, time.monotonic())
  sm['selfdriveState'].distanceTraveled = travelled
  return carrot_serv_publish(serv, sm, pm, sent)


def carrot_serv_publish(serv, sm, pm, sent):
  serv.update_navi('', sm, pm, 250., [], [], 300., 'gpsLocationExternal')
  return sent['carrotMan'].carrotMan


def start(monkeypatch, distance=2000, limit=50, **settings):
  serv, sm, pm, sent, clock = setup_7714(monkeypatch, **settings)
  result = step(serv, sm, pm, sent, clock, 100.0, 0.0, v2(1, distance, limit), position='device')
  factor = settings.get('AutoNaviSpeedSafetyFactor', 100) / 100
  assert serv.carrot_navi_active
  assert (result.desiredSource, result.desiredSpeed, result.xSpdType) == ('section', int(limit * factor), 4)
  return serv, sm, pm, sent, clock


def assert_held(result, speed=50):
  assert (result.desiredSource, result.desiredSpeed, result.xSpdType) == ('section', speed, 4)


def assert_released(serv, result):
  assert serv.network_section_hold is None and result.desiredSource != 'section'


@pytest.mark.parametrize('dropout', ['suspended', 'inactive', 'absent'])
def test_tunnel_dropout_holds_the_section_until_its_end(monkeypatch, dropout):
  serv, sm, pm, sent, clock = start(monkeypatch)
  for i in range(1, 5):  # position gone, section still reported
    result = step(serv, sm, pm, sent, clock, 100 + i, i * 13.0, v2(1 + i, 2000 - (i - 1) * 13))
    assert_held(result)
  assert serv.network_section_hold is None
  # TMAP stops reporting the section and counts the end camera down as a plain fixed camera.
  section = {'suspended': dict(distance=2000, suspended=True), 'inactive': dict(distance=0, active=False),
             'absent': dict()}[dropout]
  for i in range(5, 150):
    travelled = i * 13.0
    message = v2(1 + i, camera=(1, int(2000 - travelled + 13), 50), **section)
    result = step(serv, sm, pm, sent, clock, 100 + i, travelled, message)
    assert_held(result)
    assert result.xSpdDist == int(2000 - travelled)  # counted down from the last live report
  result = step(serv, sm, pm, sent, clock, 260, 2000 + 1, v2(200, camera=(1, 0, 50), **section))
  assert_released(serv, result)


def test_a_speed_item_that_stops_changing_is_not_an_end(monkeypatch):
  serv, sm, pm, sent, clock = start(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, v2(2))  # the section disappears
  assert serv.network_section_hold is not None
  for i in range(2, 60):  # carrotNavi heartbeats only; the phone sends nothing new
    result = step(serv, sm, pm, sent, clock, 100 + i, i * 13.0)
    assert_held(result)
  assert serv.network_section_hold[1] == pytest.approx(2000 - 59 * 13)


def test_section_off_route_releases_the_hold(monkeypatch):
  serv, sm, pm, sent, clock = start(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  assert serv.network_section_hold is not None
  result = step(serv, sm, pm, sent, clock, 102, 26, v2(3, 1974, section_off_route=True))
  assert_released(serv, result)
  # The section stays ended until the navigation reports one again.
  result = step(serv, sm, pm, sent, clock, 103, 39, v2(4))
  assert_released(serv, result)


def test_section_off_route_while_live_holds_nothing(monkeypatch):
  serv, sm, pm, sent, clock = start(monkeypatch)
  result = step(serv, sm, pm, sent, clock, 101, 13, v2(2, 1987, section_off_route=True))
  assert_released(serv, result)
  result = step(serv, sm, pm, sent, clock, 102, 26, v2(3))
  assert_released(serv, result)


@pytest.mark.parametrize('end', ['navigation off route', 'disconnect', 'new session'])
def test_explicit_navigation_ends_release_the_hold(monkeypatch, end):
  serv, sm, pm, sent, clock = start(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  assert serv.network_section_hold is not None
  message = {'navigation off route': v2(3, off_route=True), 'disconnect': v2(3, connected=False),
             'new session': v2(1, session='s2')}[end]
  result = step(serv, sm, pm, sent, clock, 102, 26, message)
  assert_released(serv, result)
  result = step(serv, sm, pm, sent, clock, 103, 39, v2(5, session=message['sessionId']))
  assert_released(serv, result)


def test_a_reapplied_old_item_after_an_off_route_flip_does_not_seed_a_hold(monkeypatch):
  serv, sm, pm, sent, clock = start(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, v2(2, 1987))
  # Off route, then back on route with the very same speed item (its distance is from 13 m ago).
  message = v2(2, 1987, off_route=True)
  result = step(serv, sm, pm, sent, clock, 102, 500, message)
  assert_released(serv, result)
  step(serv, sm, pm, sent, clock, 103, 513, v2(2, 1987))
  result = step(serv, sm, pm, sent, clock, 104, 526, v2(3))  # the section then disappears
  assert serv.network_section_hold is None
  # A new item is a new report again.
  step(serv, sm, pm, sent, clock, 105, 539, v2(4, 1448))
  step(serv, sm, pm, sent, clock, 106, 552, v2(5))
  assert serv.network_section_hold[1] == pytest.approx(1448 - 26)  # 1448 m was one frame before 539 m


def test_device_gps_back_without_a_section_releases_after_confirmation(monkeypatch):
  serv, sm, pm, sent, clock = start(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  for t in (102, 103, 104):
    result = step(serv, sm, pm, sent, clock, t, (t - 100) * 13, v2(t), position='device')
    assert_held(result)
  result = step(serv, sm, pm, sent, clock, 105, 65, v2(105), position='device')
  assert_released(serv, result)


@pytest.mark.parametrize('position', ['external_navi', 'vehicle'])
def test_dead_reckoned_positions_do_not_release_the_hold(monkeypatch, position):
  serv, sm, pm, sent, clock = start(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  for t in range(102, 120):
    result = step(serv, sm, pm, sent, clock, t, (t - 100) * 13, v2(t), position=position)
    assert_held(result)


@pytest.mark.parametrize('distance', [40, 50])
def test_a_section_lost_near_its_end_is_not_held(monkeypatch, distance):
  serv, sm, pm, sent, clock = start(monkeypatch, distance=distance + 13)
  result = step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  assert_released(serv, result)


def test_a_fresh_section_takes_over_the_hold(monkeypatch):
  serv, sm, pm, sent, clock = start(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  result = step(serv, sm, pm, sent, clock, 102, 26, v2(3, 900, limit=70))
  assert serv.network_section_hold is None
  assert (result.desiredSource, result.desiredSpeed) == ('section', 70)
  result = step(serv, sm, pm, sent, clock, 103, 39, v2(4))
  assert_held(result, 70)
  assert serv.network_section_hold[1] == pytest.approx(900 - 26)


def test_safety_factor_is_applied_once(monkeypatch):
  serv, sm, pm, sent, clock = start(monkeypatch, AutoNaviSpeedSafetyFactor=90)
  result = step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  assert_held(result, 45)


def test_speed_control_off_holds_nothing(monkeypatch):
  serv, sm, pm, sent, clock = setup_7714(monkeypatch, AutoNaviSpeedCtrlMode=0)
  step(serv, sm, pm, sent, clock, 100, 0, v2(1, 2000))
  result = step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  assert_released(serv, result)


def test_legacy_packets_do_not_feed_the_hold_while_7714_is_connected(monkeypatch):
  serv, sm, pm, sent, clock = setup_7714(monkeypatch)
  step(serv, sm, pm, sent, clock, 100, 0, v2(1))  # 7714 connected without a section
  serv.update(tmap(2000))  # a legacy section packet from another app
  step(serv, sm, pm, sent, clock, 101, 13)
  result = step(serv, sm, pm, sent, clock, 102, 26, v2(2))  # 7714 rewrites the SDI: no section
  assert_released(serv, result)


def test_navdy_source_does_not_record_7714_sections(monkeypatch):
  serv, sm, pm, sent, clock = setup_7714(monkeypatch)
  serv.navi_source = NAVI_SOURCE_NAVDY
  serv._apply_carrot_navi_speed(parse_carrot_navi_control(v2(1, 2000)))
  assert getattr(serv, 'carrot_navi_section_report', None) is None


def test_the_parser_reports_an_explicit_section_off_route_only():
  assert parse_carrot_navi_control(v2(1, 2000, section_off_route=True)).speed.section_off_route
  for message in (v2(1, 2000), v2(1, 2000, suspended=True), v2(1, 0, active=False), v2(1)):
    assert not parse_carrot_navi_control(message).speed.section_off_route


def test_an_absent_speed_item_in_free_driving_keeps_the_hold(monkeypatch):
  """TMAP without a destination: nothing else keeps the 7714 control alive once speed goes absent."""
  serv, sm, pm, sent, clock = start(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  absent = {"schemaVersion": 1, "connected": True, "sessionId": "s1",
            "speed": {"meta": {"present": False, "sequence": 3}},
            "navigationStatus": {"meta": {"present": True, "sequence": 2}, "offRoute": False,
                                 "guidanceActive": False}}
  step(serv, sm, pm, sent, clock, 102, 14, absent)
  for i in range(1, 200):  # heartbeats only, well past the control counter's 80 frames
    result = step(serv, sm, pm, sent, clock, 102 + i * 0.05, 14 + i)
    assert_held(result)
  assert serv.active_count == 0 and serv.network_section_hold[1] == pytest.approx(2000 - 14 - 199)
  result = step(serv, sm, pm, sent, clock, 115, 220, v2(4, connected=False))
  assert_released(serv, result)


def legacy_lands_after_the_disconnect(monkeypatch, serv, packet):
  """The receiver thread applies a legacy packet right after this frame's 7714 disconnect cleanup."""
  clear = serv._clear_carrot_navi_control

  def clear_then_receive():
    clear()
    serv.update(packet)
  monkeypatch.setattr(serv, '_clear_carrot_navi_control', clear_then_receive)


def test_switching_from_7714_back_to_legacy_does_not_revive_an_old_legacy_section(monkeypatch):
  serv, sm, pm, sent, clock = setup_7714(monkeypatch)
  serv.update(tmap(2000))
  result = step(serv, sm, pm, sent, clock, 100, 0)
  assert (result.desiredSource, result.desiredSpeed) == ('section', 50)
  step(serv, sm, pm, sent, clock, 101, 13, v2(1, 3000, limit=80))  # 7714 takes over
  for t in range(102, 130):
    step(serv, sm, pm, sent, clock, t, (t - 100) * 13)
  legacy_lands_after_the_disconnect(monkeypatch, serv, tmap(1500, block=-1))  # a camera, no section
  result = step(serv, sm, pm, sent, clock, 130, 390, v2(2, connected=False))
  assert_released(serv, result)
  result = step(serv, sm, pm, sent, clock, 131, 403)
  assert_released(serv, result)


def test_a_legacy_section_reported_while_7714_owns_navigation_is_not_taken_later(monkeypatch):
  serv, sm, pm, sent, clock = setup_7714(monkeypatch)
  step(serv, sm, pm, sent, clock, 100, 0, v2(1))
  serv.update(tmap(2000))  # another app, ignored by the hold while 7714 is connected
  step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  legacy_lands_after_the_disconnect(monkeypatch, serv, tmap(1500, block=-1))
  result = step(serv, sm, pm, sent, clock, 102, 500, v2(3, connected=False))
  assert_released(serv, result)
  result = step(serv, sm, pm, sent, clock, 103, 513)
  assert_released(serv, result)


@pytest.mark.parametrize('distance', ['zero', 'missing'])
@pytest.mark.parametrize('holding', [True, False])
def test_an_active_section_at_zero_or_without_a_distance_is_not_an_end(monkeypatch, holding, distance):
  """The cereal message gives 0 for a missing distance too, so neither ends the section."""
  serv, sm, pm, sent, clock = start(monkeypatch)
  if holding:
    step(serv, sm, pm, sent, clock, 101, 13, v2(2))
    assert serv.network_section_hold is not None
  message = v2(3, 0, camera=(1, 1961, 50))
  if distance == 'missing':
    del message['speed']['sectionRemainingDistanceM']
  result = step(serv, sm, pm, sent, clock, 102, 26, message)
  assert_held(result)
  assert serv.network_section_hold[1] == pytest.approx(2000 - 26)
  result = step(serv, sm, pm, sent, clock, 103, 39, v2(4))
  assert_held(result)


@pytest.mark.parametrize('stale', ['live section', 'held section'])
def test_turning_speed_control_off_and_on_with_an_unchanged_speed_item(monkeypatch, stale):
  serv, sm, pm, sent, clock = start(monkeypatch)
  if stale == 'held section':
    step(serv, sm, pm, sent, clock, 101, 13, v2(2))
  for i in range(2, 10):  # heartbeats only: the speed item does not change
    assert_held(step(serv, sm, pm, sent, clock, 100 + i, i * 13.0))
  get_int = serv.params.get_int
  mode = [0]
  monkeypatch.setattr(serv.params, 'get_int', lambda key: mode[0] if key == 'AutoNaviSpeedCtrlMode' else get_int(key))
  result = step(serv, sm, pm, sent, clock, 110, 130)
  assert_released(serv, result)
  mode[0] = 3
  result = step(serv, sm, pm, sent, clock, 111, 143)
  if stale == 'live section':  # the live SDI resumes at its counted-down distance
    assert_held(result)
    assert result.xSpdDist == 2000 - 143
  else:  # a released hold is not started again from the same report
    assert_released(serv, result)


def test_turning_speed_control_back_on_resumes_a_navdy_camera_at_its_distance(monkeypatch):
  """Navdy keeps an unchanged hazard's counted-down distance across new sequences."""
  serv, sm, pm, sent, clock = setup_7714(monkeypatch)
  serv.navi_source = NAVI_SOURCE_NAVDY
  serv.carrot_navi_active = True
  serv.active_count = serv.active_sdi_count = 100
  serv.nSdiType, serv.nSdiSpeedLimit, serv.nSdiDist, serv.nSdiBlockType = 1, 60, 600, -1
  serv._update_sdi()
  monkeypatch.setattr(serv, '_update_carrot_navi', lambda _sm: True)
  get_int = serv.params.get_int
  mode = [3]
  monkeypatch.setattr(serv.params, 'get_int', lambda key: mode[0] if key == 'AutoNaviSpeedCtrlMode' else get_int(key))
  step(serv, sm, pm, sent, clock, 100, 0)
  mode[0] = 0
  result = step(serv, sm, pm, sent, clock, 101, 100)
  assert result.desiredSource != 'cam'
  mode[0] = 3
  result = step(serv, sm, pm, sent, clock, 102, 200)
  assert serv.xSpdType == 1 and serv.xSpdDist == 400


def test_section_codes_86_and_87_cap_from_the_start_to_the_very_end(monkeypatch):
  """As recorded in a 60 km/h section: 86 was ignored, and the cap ended with 87, 289 m early."""
  serv, sm, pm, sent, clock = setup_7714(monkeypatch, AutoNaviSpeedSafetyFactor=105)
  result = step(serv, sm, pm, sent, clock, 100, 0, sdi_section(1, 86, 297, 1, 3226), position='device')
  assert (result.xSpdType, result.xSpdLimit) == (86, 63) and result.desiredSource == 'cam', 'slowing for the start'
  assert (result.sdiType, result.sdiDist, result.sdiSpeedLimit) == (86, 297, 60)
  running = [(86, 0, 2, 3214), (4, 0, 2, 3119), (4, 0, 2, 300), (87, 289, 3, 289), (87, 20, 3, 20)]
  for i, (kind, distance, block, left) in enumerate(running):
    result = step(serv, sm, pm, sent, clock, 101 + i, 0, sdi_section(2 + i, kind, distance, block, left), position='device')
    assert (result.desiredSource, result.desiredSpeed, result.xSpdType, result.xSpdDist) == ('section', 63, 4, left)
  result = step(serv, sm, pm, sent, clock, 107, 0, sdi_section(8, 87, 0, -1, 0), position='device')
  assert result.desiredSource != 'section' and result.sdiType == -1, 'passed'


def start_sdi_section(monkeypatch, distance=2000, **settings):
  """Inside a section TMAP reports by its safety item only (type 4, block type 2)."""
  serv, sm, pm, sent, clock = setup_7714(monkeypatch, **settings)
  result = step(serv, sm, pm, sent, clock, 100.0, 0.0, sdi_section(1, 4, 0, 2, distance), position='device')
  factor = settings.get('AutoNaviSpeedSafetyFactor', 100) / 100
  assert_held(result, int(60 * factor))
  assert serv.network_section_hold is None
  return serv, sm, pm, sent, clock


@pytest.mark.parametrize('dropout', ['fixed camera at the end', 'nothing', 'no block', 'no new item'])
def test_tunnel_dropout_holds_a_section_sent_by_the_safety_item(monkeypatch, dropout):
  serv, sm, pm, sent, clock = start_sdi_section(monkeypatch, AutoNaviSpeedSafetyFactor=105)
  for i in range(1, 150):  # no satellite fix from here on
    travelled = i * 13.0
    message = {'fixed camera at the end': v2(1 + i, camera=(1, int(2000 - travelled + 13), 60)), 'nothing': v2(1 + i),
               'no block': sdi_section(1 + i, 4, 0, -1, 0), 'no new item': None}[dropout]
    result = step(serv, sm, pm, sent, clock, 100 + i, travelled, message)
    assert_held(result, 63)
    assert result.xSpdDist == pytest.approx(2000 - travelled, abs=1)
    assert (result.sdiType, result.sdiSpeedLimit) == (4, 60) or dropout == 'no new item', 'the sign stays too'
  result = step(serv, sm, pm, sent, clock, 260, 2000 + 1, v2(200))
  assert_released(serv, result)


def test_a_section_left_early_is_released_once_satellites_confirm_it(monkeypatch):
  serv, sm, pm, sent, clock = start_sdi_section(monkeypatch)
  sources = [step(serv, sm, pm, sent, clock, 101 + i * .5, 13 + i * 6, v2(2 + i), position='device').desiredSource
             for i in range(12)]
  held = [source for source in sources if source == 'section']
  assert sources[:len(held)] == held and 6 <= len(held) <= 8 and serv.network_section_hold is None


def test_a_section_item_that_ends_or_has_not_begun_is_not_held(monkeypatch):
  serv, sm, pm, sent, clock = start_sdi_section(monkeypatch, 60)
  assert_held(step(serv, sm, pm, sent, clock, 101, 13, sdi_section(2, 87, 40, 3, 40)), 60)
  assert_released(serv, step(serv, sm, pm, sent, clock, 102, 26, sdi_section(3, 87, 0, -1, 0)))
  serv, sm, pm, sent, clock = setup_7714(monkeypatch)
  step(serv, sm, pm, sent, clock, 100, 0, sdi_section(1, 86, 297, 1, 3226))  # on the way to its start
  assert_released(serv, step(serv, sm, pm, sent, clock, 101, 13, v2(2)))
