from types import SimpleNamespace as NS

import random

import pytest

from openpilot.selfdrive.navdy.ambient import (
  DoorMonitor, build_door_parsers, door_addresses, led_gamma, read_override, road_state, updated_door_state,
)


def test_override_expiry_and_durable_profile(tmp_path):
  path = tmp_path / 'override'
  path.write_text('{"mode":"manual","expiresAt":"2020-01-01T00:00:00Z"}')
  assert read_override([path], now=1700000000) is None
  path.write_text('{"mode":"profile","expiresAt":"2020-01-01T00:00:00Z","id":"saved"}')
  assert read_override([path], now=1700000000)['id'] == 'saved'
  path.write_text('{"mode":"auto"}')
  assert read_override([path]) == {'mode': 'auto'}


@pytest.mark.parametrize('raw', ['[]', '{}', '{"mode":"bogus"}', '{"mode":"auto","x":NaN}',
                              '{"mode":"manual","expiresAt":"bad"}',
                              '{"mode":"manual","expiresAt":"2020-01-01"}', ' ' * 16385])
def test_malformed_override_is_ignored(tmp_path, raw):
  path = tmp_path / 'override'
  path.write_text(raw)
  assert read_override([path]) is None


def test_override_tries_persistent_path_when_memory_absent(tmp_path):
  path = tmp_path / 'persistent'
  path.write_text('{"mode":"profile"}')
  assert read_override([tmp_path / 'missing', path])['mode'] == 'profile'


def test_door_memory_survives_bridge_restart_but_is_not_a_disk_boot_setting(tmp_path):
  path = tmp_path / 'memory' / 'OffroadDoorOpen'
  monitor = DoorMonitor(path)
  assert not monitor.door_open
  monitor.remember(True)
  assert DoorMonitor(path).door_open
  monitor.remember(False)
  assert not DoorMonitor(path).door_open


def test_power_requires_positive_evidence_for_offroad():
  assert road_state(None, None) is None
  assert road_state(NS(started=False), None) is None
  assert road_state(None, []) is None
  assert road_state(NS(started=False), []) is False
  assert road_state(NS(started=True), None) is True
  assert road_state(None, [NS(ignitionCan=True, ignitionLine=False)]) is True


@pytest.mark.parametrize('dbc,message,signal,bus', [
  ('gm_global_a_lowspeed_1818125', 'Door_Open_Switch_Status_LS', 'DrDoorOpenSwAct', 1),
  ('gm_global_a_lowspeed', 'DriverDoorStatus', 'DriverDoorOpened', 130),
  ('gm_global_a_powertrain_generated', 'BCMDoorBeltStatus', 'RearRightDoor', 0),
])
def test_real_dbc_door_open_close_and_silent_bus(dbc, message, signal, bus):
  from opendbc.can.packer import CANPacker
  parsers = build_door_parsers()
  packer = CANPacker(dbc)
  assert updated_door_state(parsers, [(1, [packer.make_can_msg(message, bus, {signal: 1})])]) is True
  assert updated_door_state(parsers, [(2, [])]) is None
  assert updated_door_state(parsers, [(3, [packer.make_can_msg(message, bus, {signal: 0})])]) is False


def test_quiet_cached_open_cannot_override_new_close_on_another_bus():
  from opendbc.can.packer import CANPacker
  parsers = build_door_parsers()
  modern = CANPacker('gm_global_a_lowspeed_1818125')
  bcm = CANPacker('gm_global_a_powertrain_generated')
  assert updated_door_state(parsers, [(1, [modern.make_can_msg('Door_Open_Switch_Status_LS', 1, {'DrDoorOpenSwAct': 1})])])
  assert updated_door_state(parsers, [(2, [bcm.make_can_msg('BCMDoorBeltStatus', 0, {'FrontLeftDoor': 0})])]) is False


def test_door_address_filter_keeps_the_door_state():
  """The offroad drain keeps only door_addresses' frames: on real DBCs that never changes the door state."""
  from opendbc.can.packer import CANPacker
  wanted = door_addresses(build_door_parsers())
  assert wanted and all(type(address) is int for address in wanted)
  packers = [(CANPacker('gm_global_a_lowspeed_1818125'), 'Door_Open_Switch_Status_LS', 'DrDoorOpenSwAct'),
             (CANPacker('gm_global_a_lowspeed'), 'DriverDoorStatus', 'DriverDoorOpened'),
             (CANPacker('gm_global_a_powertrain_generated'), 'BCMDoorBeltStatus', 'FrontLeftDoor')]
  rng = random.Random(7)
  others = [0x1E9, 0x3E9, 0x1F5, 0x135, 0x140, 0x17D]
  for _ in range(150):
    frames = []
    for t in range(rng.randrange(1, 5)):
      group = []
      for _ in range(rng.randrange(0, 6)):
        if rng.random() < 0.4:
          packer, message, signal = rng.choice(packers)
          group.append(packer.make_can_msg(message, rng.choice([0, 1, 128, 130]), {signal: rng.randrange(2)}))
        else:
          group.append((rng.choice(others), bytes(rng.randrange(256) for _ in range(8)), rng.choice([0, 1, 128])))
      frames.append((1000 + t, group))
    kept = [(t, [frame for frame in group if frame[0] in wanted]) for t, group in frames]
    assert updated_door_state(build_door_parsers(), frames) == updated_door_state(build_door_parsers(), kept)


def test_door_addresses_unknown_parser_keeps_every_frame():
  assert door_addresses([NS(addresses={1, 2}), NS()]) is None
  assert door_addresses([NS(addresses={1}), NS(addresses=frozenset({3}))]) == {1, 3}


def test_unwatched_bus_cannot_change_door():
  from opendbc.can.packer import CANPacker
  frame = CANPacker('gm_global_a_powertrain_generated').make_can_msg('BCMDoorBeltStatus', 3, {'FrontLeftDoor': 1})
  assert updated_door_state(build_door_parsers(), [(1, [frame])]) is None


def test_led_gamma_corrects_manual_zones_without_touching_the_input():
  command = {'mode': 'manual', 'id': 'a34c1ea5', 'expiresAt': '2026-11-09T03:30:22Z',
             'zone1': {'enabled': True, 'rgb': [255, 98, 92], 'brightness': 100},
             'zone2': {'enabled': True, 'rgb': [0, 128, 255], 'brightness': 40}}
  corrected = led_gamma(command)
  assert corrected['zone1']['rgb'] == [255, 31, 27]
  assert corrected['zone2']['rgb'] == [0, 56, 255]
  assert corrected['zone1']['brightness'] == 100 and corrected['id'] == 'a34c1ea5'
  assert command['zone1']['rgb'] == [255, 98, 92]  # the caller's dict is not modified
  assert corrected['zone1'] is not command['zone1']


def test_led_gamma_corrects_every_profile_section():
  profile = {'mode': 'profile', 'profile': {
    'enabled': True,
    'driving': {'zone1': {'enabled': True, 'rgb': [255, 214, 173], 'brightness': 20, 'automaticBrightness': True}},
    'overspeed': {'zone1': {'enabled': True, 'rgb': [255, 0, 0], 'brightness': 50}},
    'timing': {'fadeMilliseconds': 1000}}}
  corrected = led_gamma(profile)
  assert corrected['profile']['driving']['zone1']['rgb'] == [255, 173, 109]
  assert corrected['profile']['overspeed']['zone1']['rgb'] == [255, 0, 0]
  assert corrected['profile']['timing'] == {'fadeMilliseconds': 1000}


@pytest.mark.parametrize('rgb', [[255, 98], [255, 98, 92, 1], [True, 0, 0], [256, 0, 0], [-1, 0, 0], [1.5, 0, 0], '255,0,0'])
def test_led_gamma_leaves_invalid_triples_alone(rgb):
  assert led_gamma({'mode': 'manual', 'zone1': {'rgb': rgb}})['zone1']['rgb'] == rgb


@pytest.mark.parametrize('override', [None, {'mode': 'auto'}, 'manual', 7,
                                      {'mode': 'manual', 'id': 'carrot-dark-1', 'zone1': {'enabled': False, 'brightness': 0}}])
def test_led_gamma_passes_other_values_unchanged(override):
  assert led_gamma(override) == override
