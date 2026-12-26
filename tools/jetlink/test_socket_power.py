"""A panel that hangs is not on the USB until its socket was off for a moment (user report 2026-12-26: dark for a whole drive)."""
import importlib.util
from pathlib import Path
import struct

import pytest

HERE = Path(__file__).resolve().parent / 'jetson_v3'
C_PORT, POWER = 0x23, 8


def load():
  spec = importlib.util.spec_from_file_location('socket_power', HERE / 'socket_power.py')
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


@pytest.fixture
def usb(tmp_path, monkeypatch):
  """The Orin's carrier: a hub that is two, one for USB 2 (1-2) and one for USB 3 (2-1), each with four sockets, and the comma on 2-2."""
  module = load()
  devices, nodes = tmp_path / 'devices', tmp_path / 'nodes'
  monkeypatch.setattr(module, 'DEVICES', devices)
  monkeypatch.setattr(module, 'NODES', nodes)
  monkeypatch.setattr(module, 'LEFT_OFF', tmp_path / 'sockets-off')
  switching, did = {'1-2': 0xA9, '2-1': 0x09}, []

  def device(name, bus, number, kind='00', protocol='00'):
    (devices / name).mkdir(parents=True)
    for key, value in {'busnum': bus, 'devnum': number, 'bDeviceClass': kind, 'bDeviceProtocol': protocol, 'idVendor': '0bda'}.items():
      (devices / name / key).write_text(f'{value}\n')
    (nodes / f'{bus:03d}').mkdir(parents=True, exist_ok=True)
    (nodes / f'{bus:03d}' / f'{number:03d}').write_text(name)

  def socket(hub, number):
    return devices / hub / f'{hub}:1.0' / f'{hub}-port{number}'

  def plug(hub, number, name):
    (socket(hub, number) / 'device').symlink_to(devices / name)

  for name, bus, number, protocol in (('1-2', 1, 2, '02'), ('2-1', 2, 7, '03')):
    device(name, bus, number, '09', protocol)
    for port in range(1, 5):
      socket(name, port).mkdir(parents=True)
  device('2-2', 2, 3)
  (devices / '1-2:1.0').mkdir()
  device('usb1', 1, 1, '09')

  def ioctl(node, code, packed):
    assert code == 0xC0185500 and len(packed) == 24
    kind, request, value, index, size, _, data = struct.unpack('@BBHHHIP', packed)
    with open(node, closefd=False) as stream:
      stream.seek(0)
      hub = stream.read()
    if kind == 0xA0:
      assert request == 6 and value == {'1-2': 0x2900, '2-1': 0x2A00}[hub] and size == 5
      module.ctypes.memmove(data, struct.pack('<BBBH', 9, value >> 8, 4, switching[hub]), 5)
    else:
      assert kind == C_PORT and value == POWER and request in (1, 3) and not size
      assert request == 3 or module.LEFT_OFF.exists()
      did.append(('off' if request == 1 else 'on', f'{hub}.{index}'))
  monkeypatch.setattr(module.fcntl, 'ioctl', ioctl)
  monkeypatch.setattr(module.time, 'sleep', lambda seconds: did.append(('wait', seconds)))
  return type('Usb', (), {'module': module, 'device': staticmethod(device), 'plug': staticmethod(plug), 'did': did, 'switching': switching})


ALL = {f'{hub}.{port}' for hub in ('1-2', '2-1') for port in range(1, 5)}


def switched(usb):
  middle = usb.did.index(('wait', usb.module.OFF))
  off, on = ([name for _, name in part] for part in (usb.did[:middle], usb.did[middle + 1:]))
  assert {what for what, _ in usb.did[:middle]} == {'off'} and {what for what, _ in usb.did[middle + 1:]} == {'on'}
  assert sorted(off) == sorted(on) and len(set(off)) == len(off)
  return set(off)


def test_empty_sockets_lose_their_power_on_both_hubs_and_get_it_back(usb):
  assert set(usb.module.cycle()) == ALL
  assert switched(usb) == ALL and not usb.module.LEFT_OFF.exists()


@pytest.mark.parametrize('hub', ['1-2', '2-1'])
def test_a_socket_in_use_keeps_its_power_whichever_hub_it_is_on(usb, hub):
  usb.device(f'{hub}.3', 3, 9)
  usb.plug(hub, 3, f'{hub}.3')
  assert set(usb.module.cycle()) == switched(usb) == ALL - {'1-2.3', '2-1.3'}


def test_a_socket_that_gets_used_meanwhile_keeps_its_power(usb, monkeypatch):
  """Something comes on the USB after the sockets were looked at and before they are switched (Codex review 8)."""
  usb.device('2-1.3', 3, 9)
  ioctl = usb.module.fcntl.ioctl

  def late(node, code, packed):
    if not usb.did and not (usb.module.DEVICES / '2-1' / '2-1:1.0' / '2-1-port3' / 'device').exists():
      usb.plug('2-1', 3, '2-1.3')
    return ioctl(node, code, packed)
  monkeypatch.setattr(usb.module.fcntl, 'ioctl', late)
  assert set(usb.module.cycle()) == switched(usb) == ALL - {'1-2.3', '2-1.3'}


def test_a_hub_that_can_only_switch_all_of_them_is_left_alone(usb):
  usb.switching.update({'1-2': 0xA8, '2-1': 0x0A})
  assert usb.module.cycle() == [] and usb.did == []


def test_the_power_is_back_after_an_error(usb, monkeypatch):
  def fail(_):
    raise OSError('gone')
  monkeypatch.setattr(usb.module.time, 'sleep', fail)
  with pytest.raises(OSError):
    usb.module.cycle()
  assert {name for what, name in usb.did if what == 'on'} == ALL


def test_one_socket_that_fails_does_not_leave_the_others_dark(usb, monkeypatch):
  ioctl = usb.module.fcntl.ioctl

  def fail(node, code, packed):
    if struct.unpack('@BBHHHIP', packed)[1:4] == (3, POWER, 1):
      raise OSError('stall')
    return ioctl(node, code, packed)
  monkeypatch.setattr(usb.module.fcntl, 'ioctl', fail)
  usb.module.cycle()
  assert {name for what, name in usb.did if what == 'on'} == ALL - {'1-2.1', '2-1.1'}
  assert usb.module.LEFT_OFF.exists() and not usb.module.switch_on()
  monkeypatch.setattr(usb.module.fcntl, 'ioctl', ioctl)
  usb.did.clear()
  assert usb.module.switch_on() and {name for _, name in usb.did} == ALL and not usb.module.LEFT_OFF.exists()


def test_the_next_program_knows_that_this_one_was_ended_in_between(usb, monkeypatch):
  class Ended(BaseException):
    pass

  def end(_):
    monkeypatch.setattr(usb.module, 'switch_on', lambda *_: None)  # A signal leaves no time for it.
    raise Ended
  monkeypatch.setattr(usb.module.time, 'sleep', end)
  with pytest.raises(Ended):
    usb.module.cycle()
  assert usb.module.LEFT_OFF.exists() and {what for what, _ in usb.did} == {'off'}


@pytest.mark.parametrize('hidden', ['1-2', '2-1'])
def test_a_hub_that_is_not_there_just_now_is_not_forgotten(usb, monkeypatch, hidden):
  """The next program starts, and one half of the hub is away for a moment (Codex review 9)."""
  switch_on = usb.module.switch_on
  test_the_next_program_knows_that_this_one_was_ended_in_between(usb, monkeypatch)
  hub, away = usb.module.DEVICES / hidden, usb.module.DEVICES.parent / 'away'
  hub.rename(away)
  usb.did.clear()
  assert not switch_on() and usb.module.LEFT_OFF.exists() and {name for _, name in usb.did} == {name for name in ALL if not name.startswith(hidden)}
  away.rename(hub)
  assert switch_on() and {name for _, name in usb.did} == ALL and not usb.module.LEFT_OFF.exists()


def test_the_power_comes_back_through_the_hubs_that_were_open(usb, monkeypatch):
  def gone(_):
    for hub in ('1-2', '2-1'):
      (usb.module.DEVICES / hub).rename(usb.module.DEVICES.parent / hub)
  monkeypatch.setattr(usb.module.time, 'sleep', gone)
  assert set(usb.module.cycle()) == ALL == {name for what, name in usb.did if what == 'on'} and not usb.module.LEFT_OFF.exists()


def test_a_socket_that_gets_used_between_its_two_hubs(usb, monkeypatch):
  usb.device('new', 3, 9)
  ioctl = usb.module.fcntl.ioctl

  def late(node, code, packed):
    result = ioctl(node, code, packed)
    if len(usb.did) == 1:  # the first half is off
      hub, number = usb.did[0][1].split('.')
      usb.plug('2-1' if hub == '1-2' else '1-2', int(number), 'new')
    return result
  monkeypatch.setattr(usb.module.fcntl, 'ioctl', late)
  usb.module.cycle()
  hub, number = usb.did[0][1].split('.')
  other = f"{'2-1' if hub == '1-2' else '1-2'}.{number}"
  assert ('off', other) not in usb.did and ('on', f'{hub}.{number}') in usb.did and not usb.module.LEFT_OFF.exists()


def test_no_hub_or_no_right_to_it(usb, monkeypatch):
  monkeypatch.setattr(usb.module.os, 'open', lambda *_: (_ for _ in ()).throw(PermissionError()))
  with pytest.raises(PermissionError):
    usb.module.cycle()
  monkeypatch.setattr(usb.module, 'DEVICES', usb.module.DEVICES / 'none')
  assert usb.module.cycle() == []
