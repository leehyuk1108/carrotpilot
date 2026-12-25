"""The comma as USB host of a V3 Jetson. Fake sysfs and loopback TCP only: no gadget, USB role or live network."""
import json
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from tools.jetlink import host_link as tools_link, manage_jetson, usb_internet, v3_usb  # noqa: TID251 - top-level JetLink tools
from tools.jetlink.jetson_v3 import host, link_mode  # noqa: TID251
from tools.jetlink.test_orin_v3 import NAV, PEER, Jetson, isolated  # noqa: F401, TID251 - shared in-memory V3 server
from openpilot.common import jetson_models as choices
from openpilot.selfdrive.modeld.jetlink import daemon, host as comma
from jetlink import protocol as P
from jetlink.transport.base import LinkError, LinkTimeout
from jetlink.transport.tcp import TcpTransport

link = comma.host_link


@pytest.fixture(autouse=True)
def boot(tmp_path, monkeypatch):
  """Nothing has asked for this boot's direction yet, and nothing touches the real files."""
  for module in (link, usb_internet.host_link):  # Services import it by path, the package by name.
    monkeypatch.setattr(module, 'LATCH', tmp_path / 'boot-wiring')
    monkeypatch.setattr(module, 'MODE_FILE', tmp_path / 'saved-wiring')
  monkeypatch.setattr(daemon.sys.modules['openpilot.selfdrive.modeld.jetlink.mobile'], 'MODE_FILE', tmp_path / 'saved-wiring')
  return tmp_path / 'boot-wiring'


def nic(root, name, index, driver, usb, ids=('0955', '7020'), speed='5000', carrier='1', hub=('05e3', '0610')):
  """A network interface on a USB device behind a hub, laid out as sysfs does."""
  port = root / 'devices/usb3' / '3-1'
  for path, pair in ((port, hub), (port / usb, ids)):
    path.mkdir(parents=True, exist_ok=True)
    (path / 'idVendor').write_text(pair[0] + '\n')
    (path / 'idProduct').write_text(pair[1] + '\n')
    (path / 'speed').write_text(speed + '\n')
  function = port / usb / f'{usb}:1.{index}'
  function.mkdir()
  drivers = root / 'bus/usb/drivers' / driver
  drivers.mkdir(parents=True, exist_ok=True)
  (function / 'driver').symlink_to(drivers)
  net = root / 'class/net' / name
  net.mkdir(parents=True)
  (net / 'device').symlink_to(function)
  (net / 'ifindex').write_text(f'{index}\n')
  (net / 'carrier').write_text(carrier + '\n')
  return net


def test_only_the_jetson_counts_and_ncm_is_preferred(tmp_path):
  assert link.find(tmp_path) is None
  (tmp_path / 'class/net/wlan0').mkdir(parents=True)
  nic(tmp_path, 'usb0', 3, 'cdc_ether', '3-1.4', ids=('2c7c', '6007'))  # the comma's own modem
  nic(tmp_path, 'usb9', 4, 'asix', '3-1.3')
  assert link.find(tmp_path) is None
  nic(tmp_path, 'usb1', 11, 'rndis_host', '3-1.1')
  nic(tmp_path, 'usb2', 12, 'cdc_ncm', '3-1.1')
  found = link.find(tmp_path)
  assert (found.interface, found.index, found.siblings, found.speed) == ('usb2', 12, ('usb1',), 'super-speed')
  assert found.device.endswith('/3-1.1')
  nic(tmp_path, 'usb5', 15, 'cdc_ncm', '3-1.2')
  assert link.find(tmp_path) is None, 'two Jetsons are ambiguous'


def test_an_nvidia_parent_hub_does_not_vouch_for_its_devices(tmp_path):
  nic(tmp_path, 'usb1', 5, 'cdc_ncm', '3-1.1', ids=('1234', '5678'), hub=('0955', '7020'))
  assert link.find(tmp_path) is None


def test_presence_follows_one_attachment(tmp_path):
  net = nic(tmp_path, 'usb1', 5, 'cdc_ncm', '3-1.1')
  found = link.find(tmp_path)
  assert link.present(found, tmp_path)
  (net / 'carrier').write_text('0\n')
  assert not link.present(found, tmp_path)
  (net / 'carrier').write_text('1\n')
  (net / 'ifindex').write_text('6\n')
  assert not link.present(found, tmp_path), 'a re-plugged cable may reuse the name'
  (net / 'ifindex').unlink()
  assert not link.present(found, tmp_path)


class Network:
  """Enough of ip(8) to tell what was configured, and when."""
  def __init__(self, dev='usb2', others=(('wlan0', '10.0.0.7', 24),), up=False, prefix=24, hook=None, nmcli=True):
    self.calls, self.dev, self.others, self.up, self.prefix, self.hook, self.nmcli = [], dev, list(others), up, prefix, hook, nmcli

  def __call__(self, args, timeout=10):
    self.calls.append(args)
    if args[:5] == ['ip', '-j', '-4', 'route', 'get']:
      row = {'dst': link.JETSON, 'dev': self.dev, 'prefsrc': link.COMMA} if self.up else {'dev': 'wlan0', 'gateway': '10.0.0.1', 'prefsrc': '10.0.0.7'}
      return json.dumps([row])
    if args[:4] == ['ip', '-j', '-4', 'addr']:
      rows = [*self.others, *([(self.dev, link.COMMA, self.prefix)] if self.up else [])]
      return json.dumps([{'ifname': name, 'addr_info': [{'local': local, 'prefixlen': length}]} for name, local, length in rows])
    if self.hook:
      self.hook(args)
    if args[0] == 'nmcli' and not self.nmcli:
      raise RuntimeError('nmcli failed')
    if args[:3] == ['ip', 'addr', 'replace']:
      self.up, self.prefix = True, 24
    return ''

  @property
  def changes(self):
    return [call for call in self.calls if '-j' not in call]


@pytest.mark.parametrize('nmcli', [True, False])
def test_configure_touches_only_the_verified_interfaces(tmp_path, nmcli):
  nic(tmp_path, 'usb1', 11, 'rndis_host', '3-1.1')
  nic(tmp_path, 'usb2', 12, 'cdc_ncm', '3-1.1')
  network = Network(nmcli=nmcli)
  link.configure(network, tmp_path, tmp_path / 'lock')
  changes = network.changes
  assert ['ip', 'addr', 'replace', '192.168.55.100/24', 'dev', 'usb2'] in changes
  assert ['ip', 'link', 'set', 'dev', 'usb1', 'down'] in changes and ['ip', 'link', 'set', 'dev', 'usb2', 'up'] in changes
  assert all({'usb1', 'usb2'} & set(call) for call in changes)
  assert not any('route' in call or 'dhclient' in call or 'iptables' in call[0] for call in changes)
  count = len(changes)
  link.configure(network, tmp_path, tmp_path / 'lock')
  assert len(network.changes) == count, 'the second of two services finds it done'


@pytest.mark.parametrize('up', [False, True])
@pytest.mark.parametrize('address', [('192.168.55.30', 24), ('192.168.54.2', 23)])
def test_a_network_that_is_already_in_use_is_refused_even_with_a_direct_route(tmp_path, up, address):
  nic(tmp_path, 'usb2', 12, 'cdc_ncm', '3-1.1')
  network = Network(others=[('wlan0', *address)], up=up)
  for action in (lambda: link.configure(network, tmp_path, tmp_path / 'lock'), lambda: link.cable(network, tmp_path)):
    with pytest.raises(ValueError, match='wlan0 already uses'):
      action()
  assert not network.changes


def test_a_wrong_prefix_is_configured_again(tmp_path):
  nic(tmp_path, 'usb2', 12, 'cdc_ncm', '3-1.1')
  network = Network(up=True, prefix=32)
  assert not link.usable(link.find(tmp_path), network)
  link.configure(network, tmp_path, tmp_path / 'lock')
  assert link.usable(link.find(tmp_path), network)


@pytest.mark.parametrize('step', ['nmcli', 'flush', 'replace'])
def test_configure_stops_when_the_interface_name_changes_hands(tmp_path, step):
  net = nic(tmp_path, 'usb2', 12, 'cdc_ncm', '3-1.1')
  seen = []

  def hook(args):
    assert not seen, 'nothing may touch the new owner of the name'
    if step in args:
      seen.append(args)
      (net / 'ifindex').write_text('30\n')

  network = Network(hook=hook)
  with pytest.raises(ValueError, match='changed'):
    link.configure(network, tmp_path, tmp_path / 'lock')
  assert network.changes[-1] == seen[0]


def test_prepare_runs_the_root_helper_once_per_attachment(tmp_path, monkeypatch):
  nic(tmp_path, 'usb2', 12, 'cdc_ncm', '3-1.1')
  network = Network()
  monkeypatch.setattr(link.os, 'geteuid', lambda: 1000)

  def command(args, timeout=10):
    if args[0] == 'sudo':
      assert args[-1] == 'configure' and args[2:4] == ['/usr/bin/python3', '-IB']
      network.up = True
    return network(args, timeout)

  for _ in range(3):
    assert link.cable(command, tmp_path) == ('usb2', ['192.168.55.1'])
  assert sum(call[0] == 'sudo' for call in network.calls) == 1


def test_only_the_file_selects_the_wiring_and_custom_modes_survive(tmp_path):
  path = tmp_path / 'jetlink-transport'
  assert not link.selected(path) and link.stored(path) == 'auto'
  with pytest.raises(ValueError, match='only by'):
    daemon.transport_mode({'JETLINK_TRANSPORT': 'host'}, path)
  link.select(True, path)
  assert path.read_text() == 'host\n' and link.selected(path)
  assert daemon.transport_mode({}, path) == daemon.transport_mode({'JETLINK_TRANSPORT': 'auto'}, path) == 'host'
  link.select(False, path)
  link.select(False, path)
  assert not path.exists() and daemon.transport_mode({}, path) == 'auto'
  path.write_text('usb\n')
  for wanted in (True, False):
    with pytest.raises(ValueError, match='custom mode'):
      link.select(wanted, path)
  assert path.read_text() == 'usb\n'


@pytest.mark.parametrize('before,after', [(False, True), (True, False)])
def test_a_saved_change_waits_for_the_next_boot(boot, before, after):
  link.select(before)
  boot.unlink()  # A new boot, in which nothing has asked yet.
  link.select(after)
  names = {False: 'auto', True: 'host'}
  assert link.selected() == before and daemon.transport_mode({}) == names[before]
  assert (link.stored() == 'host') == after
  boot.unlink()
  assert link.selected() == after and daemon.transport_mode({}) == names[after]
  assert not [path for path in boot.parent.iterdir() if path.name.startswith('tmp')]


def test_the_direction_still_works_without_a_place_to_keep_it(boot, monkeypatch):
  monkeypatch.setattr(link, 'LATCH', boot.parent / 'missing' / 'wiring')
  assert not link.selected()
  link.MODE_FILE.write_text('host\n')
  assert link.selected()


# -- a real TCP session with the real daemon loop -------------------------------------------------

class Server:
  """The in-memory V3 server behind real framing on a loopback socket."""
  def __init__(self, spec, peer=None):
    self.jetson, self.peer, self.hellos = Jetson(spec), {**PEER, 'loaded': spec.sha256, **(peer or {})}, []
    self.listener = TcpTransport.listen('127.0.0.1', 0)
    self.port = self.listener.getsockname()[1]
    self.thread = threading.Thread(target=self.run, daemon=True)
    self.thread.start()

  def run(self):
    while True:
      try:
        transport, _ = TcpTransport.accept(self.listener)
      except OSError:
        return
      transport.protocol_version = 3
      try:
        while True:
          message = transport.recv()
          payload = bytes(message.payload)
          if message.msg_type == P.Msg.HELLO_REQ:
            self.hellos.append(json.loads(payload)['client'])
            transport.send_json(P.Msg.HELLO_RESP, message.seq, self.peer)
            continue
          if message.msg_type in (P.Msg.ENGINE_REQ, P.Msg.STATE_REQ):
            self.jetson.send_json(message.msg_type, message.seq, json.loads(payload))
          else:
            self.jetson.send(message.msg_type, message.seq, (payload,))
          reply = self.jetson.recv()
          transport.send(reply.msg_type, reply.seq, (reply.payload,), reply.flags)
      except Exception:
        transport.close()

  def close(self):
    self.listener.close()


@pytest.fixture
def host_mode(tmp_path, monkeypatch):
  """daemon.main() with everything the comma-host wiring must never touch turned into a failure."""
  reports = []
  attached = link.Link('usb2', 12, (), '/sys/devices/x/3-1.1', 'super-speed')
  state = NS(reports=reports, link=attached, present=True)
  monkeypatch.setattr(link, 'find', lambda *a: state.link)
  monkeypatch.setattr(link, 'present', lambda value, *a: state.present and value == state.link)
  monkeypatch.setattr(link, 'prepare', lambda *a: state.link)
  monkeypatch.setattr(link, 'COMMA', '127.0.0.1')
  monkeypatch.setattr(link, 'JETSON', '127.0.0.1')
  monkeypatch.setattr(daemon, 'transport_mode', lambda: 'host')
  for name in ('TRANSPORT_MODE', 'SESSION_MODE'):
    monkeypatch.setattr(daemon, name, 'usb')
  for name in ('setup_gadget', 'initialize_management', 'activate_management', 'management_safety', 'CarrotTransport', 'MobileCable', '_role_attached'):
    monkeypatch.setattr(daemon, name, lambda *a, _name=name, **kw: pytest.fail(_name + ' belongs to the gadget'))

  def path(value):
    assert not str(value).startswith('/sys/class/udc'), 'no gadget controller in this wiring'
    return tmp_path / 'local.sock' if value == daemon.SOCKET else Path(value)

  monkeypatch.setattr(daemon, 'Path', path)
  monkeypatch.setattr(daemon, 'open', lambda *a: (tmp_path / 'owner.lock').open('w'), raising=False)
  monkeypatch.setattr(daemon, 'update_affinity', lambda: None)
  monkeypatch.setattr(daemon, 'publish', lambda value, **extra: reports.append((value, extra)))
  monkeypatch.setattr(daemon, 'gc', NS(disable=lambda: None, freeze=lambda: None, collect=lambda: None))
  for name in ('sched_setscheduler', 'sched_param', 'sched_setaffinity'):
    monkeypatch.setattr(daemon.os, name, lambda *a: None, raising=False)
  monkeypatch.setattr(daemon.os, 'SCHED_OTHER', 0, raising=False)
  monkeypatch.setattr(daemon.os, 'chmod', lambda *a: None)
  listener = NS(bind=lambda *a: None, listen=lambda *a: None, settimeout=lambda *a: None, close=lambda: None)
  monkeypatch.setattr(daemon, 'socket', NS(socket=lambda *a: listener, AF_UNIX=0, SOCK_STREAM=0))
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', NS(Params=lambda: NS(put_bool_nonblocking=lambda *a: None)))
  return state


def test_daemon_prepares_and_serves_over_the_network(host_mode, monkeypatch):
  spec = NAV[-1]
  choices.schedule(spec.sha256)
  server = Server(spec)
  monkeypatch.setattr(comma, 'DEFAULT_PORT', server.port)

  def serve_local(listener, client, peer, wifi):
    assert client.orin_v3 and client.spec == spec and daemon.host_attached()
    assert daemon.session_mode() == 'host' and client.t.protocol_version == 3
    host_mode.present = False
    assert not daemon.host_attached() and daemon.SESSION_DETACHED
    raise KeyboardInterrupt

  monkeypatch.setattr(daemon, 'serve_local', serve_local)
  with pytest.raises(KeyboardInterrupt):
    daemon.main()
  server.close()
  hello, = server.hellos
  assert hello['ssikssik_n16'] == 1 and hello['ssik_n16'] == 1
  assert hello['link'] == {'kind': 'cable', 'transport': 'tcp', 'mode': 'host', 'interface': 'usb2', 'local': '127.0.0.1',
                           'peer': '127.0.0.1', 'usb_speed': 'super-speed'}
  assert len(server.jetson.frames) == 10 and choices.read('approved')['sha'] == spec.sha256
  states = [name for name, _ in host_mode.reports]
  assert states[0] == 'connecting' and 'loading' in states and 'retrying' not in states and states[-1] == 'stopped'


def test_a_second_network_function_does_not_block_the_retry(host_mode, monkeypatch):
  spec = NAV[-1]
  choices.schedule(spec.sha256)
  server = Server(spec)
  monkeypatch.setattr(comma, 'DEFAULT_PORT', server.port)
  attempts = []

  def prepare(*a):
    attempts.append(host_mode.link)
    if len(attempts) == 1:
      host_mode.link = host_mode.link._replace(siblings=('usb3',))
      raise ValueError('The Jetson USB network is not ready')
    return host_mode.link

  monkeypatch.setattr(link, 'prepare', prepare)
  monkeypatch.setattr(link, 'present', lambda value, *a: value[:2] == host_mode.link[:2])
  monkeypatch.setattr(daemon.time, 'sleep', lambda delay: None)

  def serve_local(*a):
    raise KeyboardInterrupt

  monkeypatch.setattr(daemon, 'serve_local', serve_local)
  with pytest.raises(KeyboardInterrupt):
    daemon.main()
  server.close()
  assert len(attempts) == 2 and len(server.hellos) == 1


def test_a_silent_jetson_cannot_hold_an_upload(monkeypatch):
  monkeypatch.setattr(comma, 'SEND_TIMEOUT', .2)
  near, far = socket.socketpair()
  transport = comma.HostTransport(near, None)
  transport.protocol_version = 3
  start = time.monotonic()
  with pytest.raises(LinkError):
    transport.send(P.Msg.UPLOAD_CHUNK, 1, (bytes(32 << 20),))
  assert time.monotonic() - start < 2
  near.close()
  far.close()


def test_a_starting_jetson_is_not_an_error(host_mode, monkeypatch):
  with socket.socket() as unused:
    unused.bind(('127.0.0.1', 0))
    port = unused.getsockname()[1]
  monkeypatch.setattr(comma, 'DEFAULT_PORT', port)
  sleeps = []

  def sleep(delay):
    sleeps.append(delay)
    if len(sleeps) == 3:
      host_mode.link = None  # ACC off
    elif len(sleeps) == 4:
      assert delay == 1
      raise KeyboardInterrupt

  monkeypatch.setattr(daemon.time, 'sleep', sleep)
  with pytest.raises(KeyboardInterrupt):
    daemon.main()
  states = [name for name, _ in host_mode.reports]
  assert set(states[:-2]) == {'connecting'} and states[-2:] == ['waiting', 'stopped']
  assert host_mode.reports[-2][1]['preparation']['stage'] == 'usb-host'
  assert 'not answering yet' in host_mode.reports[1][1]['error']


@pytest.mark.parametrize('case,message', [('usb2', 'USB speed'), ('legacy', 'V3 Jetson model server')])
def test_unusable_attachments_are_explained(host_mode, monkeypatch, case, message):
  server = Server(NAV[-1], {'ssikssik_n16': 0} if case == 'legacy' else None)
  monkeypatch.setattr(comma, 'DEFAULT_PORT', server.port)
  if case == 'usb2':
    host_mode.link = host_mode.link._replace(speed='high-speed')

  def sleep(delay):
    raise KeyboardInterrupt

  monkeypatch.setattr(daemon.time, 'sleep', sleep)
  with pytest.raises(KeyboardInterrupt):
    daemon.main()
  server.close()
  errors = [extra['error'] for name, extra in host_mode.reports if name == 'retrying']
  assert len(errors) == 1 and message in errors[0]
  assert bool(server.hellos) == (case == 'legacy')


def test_connection_uses_only_the_configured_attachment(host_mode, monkeypatch):
  owner = comma.HostLink()
  host_mode.link = host_mode.link._replace(index=13)
  with pytest.raises(LinkTimeout):
    owner.connect()
  listener = socket.create_server(('127.0.0.1', 0))
  monkeypatch.setattr(comma, 'DEFAULT_PORT', listener.getsockname()[1])
  answers = iter([True, False])
  monkeypatch.setattr(link, 'present', lambda *a: next(answers))
  with pytest.raises(LinkTimeout, match='interface changed'):
    comma.HostLink().connect()
  listener.close()
  host_mode.link = None
  with pytest.raises(LinkTimeout):
    comma.HostLink()


# -- management over either direction -------------------------------------------------------------

def test_explicit_commands_search_both_directions_but_services_do_not(tmp_path, monkeypatch):
  gadget, reverse = ('ncm0', ['192.168.60.2']), ('usb2', ['192.168.55.1'])
  now = NS(selected=False, gadget=True, reverse=False)

  def cable():
    if not now.gadget:
      raise ValueError('USB cable has no carrier')
    return gadget

  monkeypatch.setattr(usb_internet, 'cable', cable)
  monkeypatch.setattr(usb_internet.host_link, 'selected', lambda: now.selected)
  monkeypatch.setattr(usb_internet.host_link, 'find', lambda: object() if now.reverse else None)
  monkeypatch.setattr(usb_internet.host_link, 'cable', lambda: reverse if now.reverse else pytest.fail('nothing to configure'))
  links = lambda recover=False: list(usb_internet.links(recover))  # noqa: E731
  assert usb_internet.attached() == gadget and links() == links(True) == [gadget]
  now.gadget, now.reverse = False, True
  for service in (usb_internet.attached, links):
    with pytest.raises(ValueError, match='no carrier'):
      service()  # A status check or a background service never configures a direction that is not selected.
  assert links(True) == [reverse]
  now.selected = True
  assert usb_internet.attached() == reverse
  now.gadget, now.reverse = True, False  # Chosen a moment ago: the old cable is still live.
  assert links(True) == [gadget]
  now.gadget = False
  with pytest.raises(ConnectionError, match='No Jetson on USB .*no carrier'):
    links(True)  # Every reason why there is no cable reads as "not connected".
  now.gadget = now.reverse = True
  assert links(True) == [gadget, reverse]
  tried = []
  monkeypatch.setattr(v3_usb, 'login', lambda state, board, usb, peers: tried.append(usb) or ('host', ['ssh']))
  monkeypatch.setattr(usb_internet.host_link, 'cable', lambda: pytest.fail('the first cable already has the Jetson'))
  (tmp_path / 'v3/nx').mkdir(parents=True)
  (tmp_path / 'v3/nx/config.json').write_text('{}')
  assert v3_usb.connect(tmp_path, 'nx', recover=True) == ('host', ['ssh']) and tried == ['ncm0']


def test_ssh_uses_the_comma_address_of_each_direction(tmp_path, monkeypatch):
  command = v3_usb.command(tmp_path, 'owner', '192.168.55.1')
  assert command[command.index('-b') + 1] == '192.168.55.100' and command[-1] == 'owner@192.168.55.1'
  assert v3_usb.command(tmp_path, 'owner', '192.168.60.2')[command.index('-b') + 1] == '192.168.60.1'
  route = {'dev': 'usb2', 'prefsrc': '192.168.55.100'}
  monkeypatch.setattr(v3_usb.net, 'run', lambda *_: json.dumps([route]))
  v3_usb.direct('usb2', '192.168.55.1')
  for wrong in ({'prefsrc': '192.168.60.1'}, {'gateway': '10.0.0.1'}, {'dev': 'wlan0'}):
    monkeypatch.setattr(v3_usb.net, 'run', lambda *_, wrong=wrong: json.dumps([{**route, **wrong}]))
    with pytest.raises(ValueError):
      v3_usb.direct('usb2', '192.168.55.1')
  for address in ('192.168.55.2', '192.168.55.100', '10.0.0.1'):
    with pytest.raises(ValueError):
      usb_internet.peer_address(address)
  sent = []
  monkeypatch.setattr(v3_usb.subprocess, 'run', lambda cmd, **kw: sent.append(json.loads(kw['input'])) or NS(returncode=0, stdout='{}'))
  v3_usb.peer_network(['ssh', 'owner@192.168.55.1'], ['1.1.1.1'])
  v3_usb.peer_network(['ssh', 'owner@192.168.60.2'], ['1.1.1.1'])
  assert [value['gateway'] for value in sent] == ['192.168.55.100', '192.168.60.1']


def test_usb_internet_still_works_as_a_single_file(tmp_path):
  # The protected V2 image runs a lone copy of it.
  copy = tmp_path / 'usb_internet.py'
  copy.write_bytes(Path(usb_internet.__file__).read_bytes())
  code = f"import runpy; m = runpy.run_path({str(copy)!r}, run_name='check'); assert m['gateway_for']('192.168.55.1') == m['GATEWAY']"
  subprocess.run([sys.executable, '-IBS', '-c', code], check=True, timeout=20)


class Pair:
  """Both devices as set_wiring sees them."""
  def __init__(self, monkeypatch, tmp_path):
    self.mode, self.jetson, self.ready, self.reachable, self.lose_reply, self.asked = link.MODE_FILE, 'jetson-host', True, True, False, []
    self.refuse = None
    monkeypatch.setattr(v3_usb, 'stopped', lambda: True)
    monkeypatch.setattr(v3_usb, 'connect', self.connect)
    monkeypatch.setattr(v3_usb, 'as_root', self.as_root)

  def connect(self, state, board, recover=False):
    assert recover
    if not self.reachable:
      raise ConnectionError('no Jetson')
    return '192.168.60.2', ['ssh', 'owner@192.168.60.2']

  def as_root(self, cmd, tool, action):
    self.asked.append(action)
    if action == self.refuse:
      raise RuntimeError('sudo: a password is required')
    if action == 'jetson-host' or (action == 'comma-host' and self.ready):
      self.jetson = action
    if self.lose_reply and action == 'comma-host':
      raise subprocess.TimeoutExpired(cmd, 60)
    return {'ready': self.ready, 'direction': self.jetson, 'problems': ['model server: not running']}

  @property
  def both(self):
    return self.mode.read_text().strip() if self.mode.exists() else 'auto', self.jetson


def test_both_devices_change_together_or_not_at_all(tmp_path, monkeypatch, capsys):
  pair = Pair(monkeypatch, tmp_path)
  assert v3_usb.set_wiring(tmp_path, 'nx', 'comma-host') and pair.both == ('host', 'comma-host')
  assert v3_usb.set_wiring(tmp_path, 'nx', 'jetson-host') and pair.both == ('auto', 'jetson-host')
  pair.ready = False
  with pytest.raises(ValueError, match='not running'):
    v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  assert pair.both == ('auto', 'jetson-host')
  pair.ready, pair.lose_reply = True, True
  with pytest.raises(subprocess.TimeoutExpired):
    v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  assert pair.both == ('auto', 'jetson-host') and pair.asked[-1] == 'jetson-host'
  pair.lose_reply = False
  pair.mode.write_text('ios\n')
  count = len(pair.asked)
  with pytest.raises(ValueError, match='custom mode'):
    v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  assert len(pair.asked) == count, 'the Jetson hears nothing about a refused change'


@pytest.mark.parametrize('changed', [False, True])
@pytest.mark.parametrize('before', ['auto', 'host'])
def test_a_file_error_leaves_both_devices_in_one_direction(tmp_path, monkeypatch, before, changed):
  """Before the file changed, nothing happened. After it changed, the change counts although the disk complained."""
  pair = Pair(monkeypatch, tmp_path)
  names = {'auto': 'jetson-host', 'host': 'comma-host'}
  if before == 'host':
    v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  select, wanted = v3_usb.net.host_link.select, {'auto': 'host', 'host': 'auto'}[before]

  def broken(host, path=None):
    if changed or (host != (wanted == 'host')):
      select(host)
    raise OSError('No space left on device')

  monkeypatch.setattr(v3_usb.net.host_link, 'select', broken)
  if changed:
    assert v3_usb.set_wiring(tmp_path, 'nx', names[wanted])
    assert pair.both == (wanted, names[wanted])
  else:
    with pytest.raises(OSError, match='No space'):
      v3_usb.set_wiring(tmp_path, 'nx', names[wanted])
    assert pair.both == (before, names[before])


def test_a_repeated_request_that_is_refused_keeps_the_working_wiring(tmp_path, monkeypatch):
  pair = Pair(monkeypatch, tmp_path)
  v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  pair.ready = False
  with pytest.raises(ValueError, match='not running'):
    v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  assert pair.both == ('host', 'comma-host')
  pair.refuse = 'jetson-host'
  assert v3_usb.set_wiring(tmp_path, 'nx', 'jetson-host') is False and pair.both == ('auto', 'comma-host')


def test_the_comma_goes_back_alone_and_says_so(tmp_path, monkeypatch, capsys):
  pair = Pair(monkeypatch, tmp_path)
  v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  pair.reachable = False
  with pytest.raises(ConnectionError):
    v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  monkeypatch.setattr(sys, 'argv', ['v3_usb.py', 'nx', 'jetson-host'])
  with pytest.raises(SystemExit) as stopped:
    v3_usb.main()
  output = capsys.readouterr()
  assert stopped.value.code == 3 and 'saved' not in output.out and 'Only the comma' in output.err
  assert pair.both == ('auto', 'comma-host')
  pair.reachable = True
  v3_usb.main()
  assert pair.both == ('auto', 'jetson-host') and 'saved on both' in capsys.readouterr().out


@pytest.mark.parametrize('state,wiring,install', [
  ({'allowed': True, 'started': False, 'ignition': False, 'parked': False}, True, True),
  ({'allowed': True, 'started': True, 'ignition': True, 'parked': True}, True, False),
  ({'allowed': False, 'started': True, 'ignition': True, 'parked': False}, False, False),
  ({'allowed': True, 'started': True, 'ignition': True, 'parked': True, 'age': 5}, False, False)])
def test_when_the_wiring_may_change(tmp_path, monkeypatch, state, wiring, install):
  parked = tmp_path / 'parked.json'
  parked.write_text(json.dumps({**state, 't': time.monotonic() - state.get('age', 0)}))
  monkeypatch.setattr(v3_usb, 'PARKED', parked)
  assert (v3_usb.stopped(), v3_usb.offroad()) == (wiring, install)


def test_installation_counts_only_after_a_second_login(tmp_path, monkeypatch, capsys):
  clock, actions, answers = [0.], [], []
  monkeypatch.setattr(v3_usb, 'stopped', lambda: True)
  monkeypatch.setattr(v3_usb.subprocess, 'run', lambda cmd, **kw: NS(returncode=0, stdout=b'/tmp/tmp.abc123\n') if 'mktemp' in cmd[-1] else
                      actions.append(cmd[-1]))

  def as_root(cmd, tool, action, *args):
    actions.append((tool, action, *args))
    if action == 'install':
      return {'undo_after_s': 240, 'id': 'abc'}
    answer = answers.pop(0)
    if isinstance(answer, Exception):
      raise answer
    return answer

  def connect(state, board, recover):
    if 0 < clock[0] < 20:
      raise ConnectionError('SSH is restarting')
    return 'host', ['ssh', 'owner@host']

  monkeypatch.setattr(v3_usb, 'as_root', as_root)
  wait = {'connect': connect, 'clock': lambda: clock[0], 'sleep': lambda delay: clock.__setitem__(0, clock[0] + delay)}
  answers += [{'confirmed': False, 'waiting': ['jetlink-server.service']}, subprocess.TimeoutExpired('ssh', 60), {'confirmed': True}]
  v3_usb.install_wiring(tmp_path, 'nx', **wait)
  assert actions[:2] == [('/tmp/tmp.abc123/link_mode.py', 'install', '/tmp/tmp.abc123'), 'rm -rf -- /tmp/tmp.abc123']
  assert [a[1:] for a in actions[2:]] == [('confirm', 'abc')] * 3 and not answers
  clock[0] = 0.
  answers += [{'confirmed': False, 'waiting': ['hl-jetson-usb.service']}] * 100
  with pytest.raises(RuntimeError, match='No confirmation'):
    v3_usb.install_wiring(tmp_path, 'nx', **wait)
  assert clock[0] < 240 and 'restores its previous setup' in capsys.readouterr().err
  # Driving off while the files are copied: nothing restarts, and the copy is removed.
  del actions[:]
  monkeypatch.setattr(v3_usb, 'stopped', lambda: False)
  with pytest.raises(ValueError, match='left P'):
    v3_usb.install_wiring(tmp_path, 'nx', **wait)
  assert actions == ['rm -rf -- /tmp/tmp.abc123']


@pytest.mark.parametrize('chosen', [False, True])
def test_role_recovery_never_fights_the_chosen_wiring(tmp_path, monkeypatch, chosen):
  selection = tmp_path / 'selection.json'
  selection.write_text('{}')
  clock = [100.]
  calls = []
  monkeypatch.setattr(manage_jetson, 'STATE', tmp_path)
  monkeypatch.setattr(manage_jetson, 'N16_SELECTION', selection)
  monkeypatch.setattr(manage_jetson, 'Safety', lambda: lambda: True)
  monkeypatch.setattr(manage_jetson, 'recover_n16_role', lambda *a: calls.append(clock[0]))
  monkeypatch.setattr(usb_internet.host_link, 'selected', lambda: chosen)

  def sleep(delay):
    clock[0] += delay
    if clock[0] > 200:
      raise KeyboardInterrupt

  monkeypatch.setattr(manage_jetson, 'time', NS(monotonic=lambda: clock[0], sleep=sleep))
  with pytest.raises(KeyboardInterrupt):
    manage_jetson.daemon()
  assert bool(calls) != chosen


# -- Jetson side ----------------------------------------------------------------------------------

UNIT = """[Unit]
Description=Jetlink inference server
[Service]
EnvironmentFile=/etc/jetlink/server.env
ExecStart=/opt/jetlink/current/bin/jetlink-server --usb --backend trt --cache ${JETLINK_CACHE_DIR} \\
  --sleep-after ${JETLINK_SLEEP_AFTER} --status-port ${JETLINK_STATUS_PORT} $JETLINK_CLOCK_FLAGS
Restart=always
"""
SSHD = 'HostKey /opt/hl-jetson-usb/host_key\nAllowUsers owner@192.168.60.1\nPasswordAuthentication no\n'
KEYS = 'restrict,pty,from="192.168.60.1" ssh-ed25519 AAAA\n'
SPARE = 'restrict,pty,from="192.168.55.0/24" ssh-ed25519 BBBB mac\n'


ROLE_UNIT = '[Service]\nType=oneshot\nExecStart=/usr/bin/python3 -IB /opt/hl-jetson-usb/usbc_policy.py boot\n'


def test_a_units_own_command_is_taken_over_exactly():
  assert link_mode.exec_start([UNIT]).split()[:3] == [link_mode.BINARY, '--usb', '--backend']
  assert link_mode.exec_start([UNIT, '[Service]\nExecStart=\nExecStart=/x --usb\n']) == '/x --usb'
  for texts in ([UNIT, '[Service]\nExecStart=/second\n'], [UNIT, '[Service]\nExecStart=\n'], ['[Unit]\nExecStart=/x\n']):
    with pytest.raises(ValueError):
      link_mode.exec_start(texts)


@pytest.fixture
def runtime(tmp_path, monkeypatch):
  run = tmp_path / 'run'
  run.mkdir()
  (run / 'nonlocal').write_text('0\n')
  for name, file in {'FLAG': 'flag', 'EXTRA': 'env', 'PENDING': 'pending', 'CONFIRMED': 'confirmed', 'LOCK': 'lock', 'SAVED_NONLOCAL': 'saved',
                     'NONLOCAL': 'nonlocal'}.items():
    monkeypatch.setattr(link_mode, name, run / file)
  monkeypatch.setattr(link_mode, 'unfirewall', lambda backend: None)
  return run


@pytest.mark.parametrize('flag,sleep_after,works,listens', [(False, '0', True, False), (True, '0', True, True), (True, '0.0', True, True),
                                                            (True, '300', True, False), (True, '0', False, False)])
def test_the_server_listens_only_when_chosen_and_possible(runtime, flag, sleep_after, works, listens):
  link_mode.EXTRA.write_text('left over from the last start')
  if flag:
    link_mode.FLAG.touch()
  tried = []

  def listener():
    tried.append(True)
    link_mode.SAVED_NONLOCAL.write_text('0\n')
    link_mode.NONLOCAL.write_text('1\n')
    if not works:
      raise OSError('Address already in use')

  link_mode.prepare([link_mode.BINARY, '--usb', '--sleep-after', sleep_after], listener)
  assert link_mode.EXTRA.exists() == listens and (flag or not tried)
  if listens:
    assert link_mode.EXTRA.read_text() == 'HL_LISTEN="--listen --host 192.168.55.1 --port 5599"\n'
  assert link_mode.NONLOCAL.read_text().strip() == ('1' if listens else '0'), 'a failed try leaves nothing behind'


@pytest.mark.parametrize('flag,works,original', [(False, True, True), (True, True, False), (True, False, True)])
def test_the_role_service_keeps_its_original_command_as_the_fallback(runtime, flag, works, original):
  if flag:
    link_mode.FLAG.touch()
  started = []

  def select():
    if not works:
      raise ImportError('usbc_policy')

  link_mode.role(['/usr/bin/python3', 'policy.py', 'boot'], select, lambda path, argv: started.append((path, argv)))
  assert started == ([('/usr/bin/python3', ['/usr/bin/python3', 'policy.py', 'boot'])] if original else [])


class Tables:
  def __init__(self, backend, before=()):
    self.backend, self.rules = backend, [list(rule) for rule in before]

  def ok(self, *args):
    return args[0] == self.backend and (args[3] == '-S' or list(args[4:]) in self.rules)

  def run(self, *args, timeout=30):
    assert args[0] == self.backend
    if args[3] == '-I':
      self.rules.insert(int(args[5]) - 1, [args[4], *args[6:]])
    elif args[3] == '-D':
      self.rules.remove(list(args[4:]))
    return ''


@pytest.mark.parametrize('backend', ['iptables', 'iptables-legacy', None])
def test_only_the_commas_address_on_the_usb_bridge_reaches_the_port(monkeypatch, backend):
  accept = ['INPUT', '-p', 'tcp', '-j', 'ACCEPT']
  tables = Tables(backend, [accept])
  monkeypatch.setattr(link_mode, 'ok', tables.ok)
  monkeypatch.setattr(link_mode, 'run', tables.run)
  if backend is None:
    with pytest.raises(RuntimeError):
      link_mode.firewall()
    return
  assert link_mode.firewall() == backend
  tables.rules.insert(0, tables.rules.pop())  # Something put an ACCEPT ahead of ours.
  assert link_mode.firewall() == backend
  assert len(tables.rules) == 3 and tables.rules[-1] == accept
  source, bridge = tables.rules[:2]
  assert source[:7] == ['INPUT', '!', '-s', '192.168.55.100/32', '-d', '192.168.55.1/32', '-p'] and source[-1] == 'DROP'
  assert bridge[-9:-6] == ['!', '-i', 'l4tbr0'] and bridge[-1] == 'DROP' and '5599' in bridge and '5599' in source
  link_mode.unfirewall(backend)
  assert tables.rules == [accept]


def test_the_listener_is_tried_and_can_be_undone(runtime, monkeypatch):
  monkeypatch.setattr(link_mode, 'firewall', lambda: 'iptables')
  monkeypatch.setattr(link_mode, 'ADDRESS', '127.0.0.1')
  monkeypatch.setattr(link_mode.time, 'sleep', lambda delay: None)
  with socket.create_server(('127.0.0.1', 0)) as taken:
    monkeypatch.setattr(link_mode, 'PORT', str(taken.getsockname()[1]))
    with pytest.raises(OSError):
      link_mode.open_listener(attempts=3)
  link_mode.open_listener(attempts=1)
  assert link_mode.NONLOCAL.read_text().strip() == '1'
  link_mode.close_listener()
  assert link_mode.NONLOCAL.read_text().strip() == '0' and not link_mode.SAVED_NONLOCAL.exists()


@pytest.fixture
def jetson(tmp_path, runtime, monkeypatch):
  import hashlib
  root, systemd = tmp_path / 'opt', tmp_path / 'systemd'
  for folder in (root, systemd, systemd / 'hl-usbc-role.service.d'):
    folder.mkdir()
  (root / 'usbc_policy.py').write_text('policy')
  (root / 'sshd_config').write_text(SSHD)
  (root / 'authorized_keys').write_text(KEYS)
  (root / 'host.py').write_text('old host')
  (root / 'network').write_text('old network')
  (root / 'network').chmod(0o755)
  units = {link_mode.SERVER: tmp_path / 'jetlink-server.service', link_mode.ROLE: tmp_path / 'hl-usbc-role.service'}
  units[link_mode.SERVER].write_text(UNIT)
  units[link_mode.ROLE].write_text(ROLE_UNIT)
  drops = {link_mode.SERVER: systemd / 'jetlink-server.service.d/zz-hl-comma-host.conf',
           link_mode.ROLE: systemd / 'hl-usbc-role.service.d/zz-hl-comma-host.conf'}
  for name, value in {'ROOT': root, 'FLAG': root / 'comma-host', 'BACKUP': root / 'before', 'ATTEMPT': root / 'attempt',
                      'UNCONFIRMED': root / 'unconfirmed', 'BOOT_UNDO': systemd / 'recover.service', 'SERVER_DROP': drops[link_mode.SERVER],
                      'ROLE_DROP': drops[link_mode.ROLE], 'POLICY_SHA': hashlib.sha256(b'policy').hexdigest()}.items():
    monkeypatch.setattr(link_mode, name, value)
  state = NS(root=root, units=units, drops=drops, calls=[], enabled={}, active={}, fail=None, listener=[],
             argv=[link_mode.BINARY, '--usb', '--sleep-after', '0'])

  def run(*args, timeout=30):
    state.calls.append(args)
    if state.fail and state.fail in args:
      raise RuntimeError(state.fail + ' failed')
    if args[:2] == ('systemctl', 'show'):
      unit = args[2]
      if 'FragmentPath' in args:
        return f'FragmentPath={units[unit]}\nDropInPaths={drops[unit] if drops[unit].exists() else ""}'
      if 'MainPID' in args:
        return 'ActiveState=active\nMainPID=1'
      if 'UnitFileState' in args:
        file_state, first = state.enabled.get(unit, ('enabled', 0))
        return f'UnitFileState={file_state}\nInactiveExitTimestampMonotonic={first}'
      return 'ActiveState=active\nActiveEnterTimestampMonotonic=' + str(int(state.active.get(unit, 0) * 1e6))
    return ''

  monkeypatch.setattr(link_mode, 'run', run)
  monkeypatch.setattr(link_mode, 'ok', lambda *a: state.calls.append(a) or not (state.fail and state.fail in a))
  monkeypatch.setattr(link_mode, 'open_listener', lambda attempts=20: state.listener.append('open'))
  monkeypatch.setattr(link_mode, 'close_listener', lambda: state.listener.append('close'))
  monkeypatch.setattr(link_mode.os, 'geteuid', lambda: 0)
  monkeypatch.setattr(link_mode, 'Path', lambda *a: NS(read_text=lambda: '\0'.join(state.argv) + '\0') if a[0] == '/proc' else Path(*a))
  return state


def invoke(monkeypatch, capsys, *args):
  monkeypatch.setattr(sys, 'argv', ['link_mode.py', *map(str, args)])
  link_mode.main()
  return json.loads(capsys.readouterr().out)


def contents(jetson):
  files = [path for path in jetson.root.iterdir() if path.is_file()] + [drop for drop in jetson.drops.values() if drop.exists()]
  return {str(path): (path.read_bytes(), path.stat().st_mode & 0o777) for path in files}


def confirm(jetson, monkeypatch, capsys, identity):
  """The second login, after both services restarted and stayed up."""
  since = float(link_mode.PENDING.read_text())
  jetson.active = {link_mode.SSH: since + 3, link_mode.SERVER: since + 3}
  with monkeypatch.context() as later:
    later.setattr(link_mode.time, 'monotonic', lambda: since + 15)
    return invoke(later, capsys, 'confirm', identity)


SOURCE = Path(link_mode.__file__).parent


def test_install_keeps_the_original_commands_and_undoes_itself(jetson, monkeypatch, capsys):
  before = contents(jetson)
  for _ in range(2):
    jetson.calls.clear()
    result = invoke(monkeypatch, capsys, 'install', SOURCE)
    assert result['direction'] == 'jetson-host' and result['confirmed'] is False
    assert (jetson.root / 'sshd_config').read_text().count('AllowUsers owner@192.168.60.1 owner@192.168.55.100\n') == 1
    assert (jetson.root / 'authorized_keys').read_text() == KEYS.replace('60.1"', '60.1,192.168.55.100"')
    server = jetson.drops[link_mode.SERVER].read_text()
    original = link_mode.exec_start([UNIT])
    assert link_mode.exec_start([UNIT, server]) == original + ' $HL_LISTEN'
    assert f'ExecStartPre=-+/usr/bin/python3 -IB {jetson.root}/link_mode.py prepare {original}\n' in server
    assert link_mode.exec_start([ROLE_UNIT, jetson.drops[link_mode.ROLE].read_text()]) == \
      f'/usr/bin/python3 -IB {jetson.root}/link_mode.py role ' + link_mode.exec_start([ROLE_UNIT])
    scheduled = [call for call in jetson.calls if call[0] == 'systemd-run']
    assert [call[-1] for call in scheduled] == ['undo', link_mode.SERVER], 'the undo is armed before the restart'
    assert all('--timer-property=AccuracySec=100ms' in call for call in scheduled)
    assert ('systemctl', 'enable', 'recover.service') in jetson.calls and 'link_mode.py recover\n' in link_mode.BOOT_UNDO.read_text()
    assert not any(call[:2] == ('systemctl', 'restart') for call in jetson.calls), 'this SSH session must end first'
    with pytest.raises(ValueError, match='not confirmed yet'):
      invoke(monkeypatch, capsys, 'install', SOURCE)
    assert confirm(jetson, monkeypatch, capsys, result['id'])['confirmed']
  invoke(monkeypatch, capsys, 'uninstall')
  assert contents(jetson) == before and not link_mode.BOOT_UNDO.exists() and jetson.listener[-1] == 'close'


@pytest.mark.parametrize('how', ['undo', 'recover'])
@pytest.mark.parametrize('again', [False, True])
def test_an_unconfirmed_installation_returns_to_the_state_just_before_it(jetson, monkeypatch, capsys, how, again):
  """After four minutes, or at the next boot when the power went first. A working comma-host setup survives a retry."""
  if again:
    confirm(jetson, monkeypatch, capsys, invoke(monkeypatch, capsys, 'install', SOURCE)['id'])
    invoke(monkeypatch, capsys, 'comma-host')
  before = contents(jetson)
  identity = invoke(monkeypatch, capsys, 'install', SOURCE)['id']
  if how == 'recover':
    link_mode.PENDING.unlink()  # /run is empty after a power cut.
  jetson.calls.clear()
  assert invoke(monkeypatch, capsys, how) == {'restored': True, 'direction': 'comma-host' if again else 'jetson-host'}
  assert contents(jetson) == before
  assert any('restart' in call for call in jetson.calls) == (how == 'undo')
  with pytest.raises(ValueError, match='not waiting'):
    invoke(monkeypatch, capsys, 'confirm', identity)
  assert invoke(monkeypatch, capsys, 'undo') == {'restored': False}


def test_commands_that_systemd_has_already_read_keep_their_tool(jetson, monkeypatch, capsys):
  invoke(monkeypatch, capsys, 'install', SOURCE)
  jetson.fail = 'daemon-reload'
  invoke(monkeypatch, capsys, 'recover')
  assert (jetson.root / 'link_mode.py').exists() and not link_mode.installed() and not link_mode.UNCONFIRMED.exists()
  jetson.fail = None
  confirm(jetson, monkeypatch, capsys, invoke(monkeypatch, capsys, 'install', SOURCE)['id'])


class Power:
  """Cut after a number of changed files."""
  def __init__(self, patch, limit):
    self.limit, self.steps = limit, []
    for name in ('put', 'remove'):
      patch.setattr(link_mode, name, self.cut(getattr(link_mode, name)))

  def cut(self, change):
    def step(*args):
      change(*args)
      self.steps.append(args[0])
      if len(self.steps) == self.limit:
        raise KeyboardInterrupt
    return step


@pytest.mark.parametrize('action', ['uninstall', 'recover'])
def test_power_may_fail_after_any_step_of_a_restore(jetson, monkeypatch, capsys, action):
  before = contents(jetson)
  for limit in range(1, 40):
    if link_mode.untouched():
      ready(jetson, monkeypatch, capsys)
      if action == 'recover':
        invoke(monkeypatch, capsys, 'uninstall')
        invoke(monkeypatch, capsys, 'install', SOURCE)
    with monkeypatch.context() as patch:
      power = Power(patch, limit)
      try:
        invoke(patch, capsys, action)
        break
      except KeyboardInterrupt:
        pass
    assert link_mode.untouched() or (jetson.root / 'link_mode.py').exists(), power.steps[-1]
    if action == 'uninstall' or link_mode.UNCONFIRMED.exists():
      invoke(monkeypatch, capsys, action)  # Again, by hand or at the next boot.
    assert link_mode.untouched()
    (jetson.root / 'link_mode.py').unlink(missing_ok=True)  # Harmless without the drop-ins.
    assert contents(jetson) == before
  assert 5 < limit < 39 and contents(jetson) == before


@pytest.mark.parametrize('first', ['confirm', 'undo'])
def test_only_one_of_a_late_confirmation_and_the_undo_timer_wins(jetson, monkeypatch, capsys, first):
  identity = invoke(monkeypatch, capsys, 'install', SOURCE)['id']
  since = float(link_mode.PENDING.read_text())
  jetson.active = {link_mode.SSH: since + 3, link_mode.SERVER: since + 3}
  monkeypatch.setattr(link_mode.time, 'monotonic', lambda: since + 15)
  results, inside, go = {}, threading.Event(), threading.Event()
  remove = link_mode.remove

  def slow(path):
    if path == link_mode.UNCONFIRMED and not inside.is_set():
      inside.set()
      assert go.wait(5)
    remove(path)

  monkeypatch.setattr(link_mode, 'remove', slow)

  def act(name):
    try:
      with link_mode.exclusive():
        results[name] = link_mode.confirm(identity)['confirmed'] if name == 'confirm' else link_mode.undo()['restored']
    except ValueError:
      results[name] = False

  threads = [threading.Thread(target=act, args=(name,)) for name in (first, 'undo' if first == 'confirm' else 'confirm')]
  threads[0].start()
  assert inside.wait(5)
  threads[1].start()
  threads[1].join(.1)
  assert not results
  go.set()
  for thread in threads:
    thread.join(5)
  assert results == {'confirm': first == 'confirm', 'undo': first == 'undo'} and link_mode.installed() == (first == 'confirm')


def test_uninstall_keeps_the_only_way_in_and_the_rules_of_an_open_port(jetson, monkeypatch, capsys):
  ready(jetson, monkeypatch, capsys)
  invoke(monkeypatch, capsys, 'comma-host')
  before = contents(jetson)
  with pytest.raises(ValueError, match='jetson-host first'):
    invoke(monkeypatch, capsys, 'uninstall')
  assert contents(jetson) == before
  invoke(monkeypatch, capsys, 'jetson-host')
  jetson.argv, jetson.listener = [*jetson.argv, *link_mode.LISTEN], []
  invoke(monkeypatch, capsys, 'uninstall')
  assert not link_mode.installed() and not jetson.listener


def test_the_comma_and_the_owners_computer_get_in_whichever_service_has_the_address(jetson, monkeypatch, capsys):
  (jetson.root / 'recovery_config').write_text('HostKey x\nAllowUsers owner@192.168.55.0/24\n')
  (jetson.root / 'recovery_keys').write_text(SPARE)
  before = contents(jetson)
  for _ in range(2):
    ready(jetson, monkeypatch, capsys)
    own, spare = ((jetson.root / name).read_text().splitlines() for name in ('authorized_keys', 'recovery_keys'))
    assert sorted(own) == sorted([SPARE.strip(), KEYS.strip().replace('60.1"', '60.1,192.168.55.100"')])
    assert spare == [SPARE.strip(), KEYS.strip().replace('60.1"', '55.100"')]
  invoke(monkeypatch, capsys, 'uninstall')
  assert contents(jetson) == before
  for name, text in (('recovery_config', 'AllowUsers someone\n'), ('recovery_keys', 'ssh-ed25519 BBBB\n'), ('recovery_keys', '')):
    good = (jetson.root / name).read_text()
    (jetson.root / name).write_text(text)
    with pytest.raises(ValueError, match='Nothing was changed'):
      invoke(monkeypatch, capsys, 'install', SOURCE)
    (jetson.root / name).write_text(good)
  assert contents(jetson) == before


def test_a_cable_that_gets_its_name_meanwhile_does_not_wait_for_the_next_try(monkeypatch, capsys):
  """The comma's display data waits for this address."""
  now, tries, names = [0.], [], ['usb2']

  def sleep(delay):
    now[0] += delay
    if now[0] > .3:
      names[0] = 'enx1'
    if now[0] > 25:
      raise KeyboardInterrupt

  def activate(name, fast):
    tries.append((name, now[0]))
    raise subprocess.CalledProcessError(4, 'nmcli')
  monkeypatch.setattr(host, 'active_link', lambda: (names[0], None))
  monkeypatch.setattr(host, 'interfaces', lambda: iter(names))
  monkeypatch.setattr(host, 'activate', activate)
  monkeypatch.setattr(host, 'time', NS(sleep=sleep, monotonic=lambda: now[0]))
  with pytest.raises(KeyboardInterrupt):
    host.serve()
  capsys.readouterr()
  assert [name for name, _ in tries] == ['usb2', 'enx1', 'enx1', 'enx1'][:len(tries)] and len(tries) >= 3
  assert tries[0][1] == 0 and tries[1][1] <= 4 and tries[2][1] - tries[1][1] >= 10  # Not all the time for one that does not work.


def test_ssh_waits_quietly_while_another_service_has_the_address(monkeypatch, capsys):
  sleeps = []

  def sleep(delay):
    sleeps.append(delay)
    if len(sleeps) == 2:
      raise KeyboardInterrupt

  monkeypatch.setattr(host, 'active_link', lambda: ('l4tbr0', '192.168.55.1'))
  with socket.create_server(('127.0.0.1', 0)) as taken:
    port = taken.getsockname()[1]
    monkeypatch.setattr(host, 'listener', lambda name, address: socket.create_server(('127.0.0.1', port)))
    monkeypatch.setattr(host, 'time', NS(sleep=sleep, monotonic=time.monotonic, time=None))
    with pytest.raises(KeyboardInterrupt):
      host.serve()
  assert sleeps == [4, 4] and not capsys.readouterr().err


def test_a_later_installation_backs_up_the_later_state(jetson, monkeypatch, capsys):
  ready(jetson, monkeypatch, capsys)
  invoke(monkeypatch, capsys, 'uninstall')
  (jetson.root / 'authorized_keys').write_text(KEYS + '# paired again\n')
  (jetson.root / 'host.py').write_text('newer host')
  before = contents(jetson)
  ready(jetson, monkeypatch, capsys)
  invoke(monkeypatch, capsys, 'uninstall')
  assert contents(jetson) == before


@pytest.mark.parametrize('enter,confirmed', [(None, False), (11., False), (3., True)])
def test_only_services_that_restarted_and_stayed_up_confirm(jetson, monkeypatch, capsys, enter, confirmed):
  identity = invoke(monkeypatch, capsys, 'install', SOURCE)['id']
  since = float(link_mode.PENDING.read_text())
  if enter is not None:
    jetson.active = {link_mode.SSH: since + 3, link_mode.SERVER: since + enter}
  monkeypatch.setattr(link_mode.time, 'monotonic', lambda: since + 15)
  assert 'the installation is not confirmed' in invoke(monkeypatch, capsys, 'comma-host')['problems']
  jetson.calls.clear()
  with pytest.raises(ValueError, match='not waiting'):
    invoke(monkeypatch, capsys, 'confirm', 'another')
  assert invoke(monkeypatch, capsys, 'confirm', identity)['confirmed'] is confirmed
  assert (('systemctl', 'stop', link_mode.UNDO + '.timer') in jetson.calls) == confirmed == (not link_mode.UNCONFIRMED.exists())
  assert invoke(monkeypatch, capsys, 'confirm', identity)['confirmed'] is confirmed, 'the first answer may get lost'


@pytest.mark.parametrize('fault', ['sshd', 'keys', 'server', 'role', 'policy', '/usr/sbin/sshd', 'enable', 'undo', 'restart'])
def test_failed_installations_change_nothing(jetson, monkeypatch, capsys, fault):
  if fault == 'sshd':
    (jetson.root / 'sshd_config').write_text('AllowUsers someone\n')
  elif fault == 'keys':
    (jetson.root / 'authorized_keys').write_text('ssh-ed25519 AAAA\n')
  elif fault == 'server':
    jetson.units[link_mode.SERVER].write_text(UNIT.replace('--usb', '--listen'))
  elif fault == 'role':
    jetson.units[link_mode.ROLE].write_text(ROLE_UNIT + 'ExecStart=/second\n')
  elif fault == 'policy':
    (jetson.root / 'usbc_policy.py').write_text('other')
  else:
    jetson.fail = fault
  before = contents(jetson)
  with pytest.raises((ValueError, RuntimeError)):
    invoke(monkeypatch, capsys, 'install', SOURCE)
  assert contents(jetson) == before


def ready(jetson, monkeypatch, capsys):
  assert confirm(jetson, monkeypatch, capsys, invoke(monkeypatch, capsys, 'install', SOURCE)['id'])['confirmed']


def test_the_way_back_needs_no_diagnosis(jetson, monkeypatch, capsys):
  ready(jetson, monkeypatch, capsys)
  assert invoke(monkeypatch, capsys, 'comma-host') == {'direction': 'comma-host', 'installed': True, 'ready': True, 'problems': []}
  assert jetson.listener == ['open', 'close'], 'the choice leaves the running direct link as it was'
  assert invoke(monkeypatch, capsys, 'direction') == {'direction': 'comma-host'}
  assert invoke(monkeypatch, capsys, 'status')['ready'] and len(jetson.listener) == 2
  monkeypatch.setattr(link_mode, 'run', lambda *a, **kw: pytest.fail('no command may stand in the way'))
  assert invoke(monkeypatch, capsys, 'jetson-host') == {'direction': 'jetson-host'} and not link_mode.FLAG.exists()


@pytest.mark.parametrize('fault', ['nv-l4t-usb-device-mode.service', 'hl-usbc-role.service', 'hl-jetson-usb.service', 'port', 'policy', 'missing'])
def test_the_direction_needs_everything_the_next_start_needs(jetson, monkeypatch, capsys, fault):
  if fault != 'missing':
    ready(jetson, monkeypatch, capsys)
  if fault == 'port':
    def taken(attempts):
      raise OSError('Address already in use')
    monkeypatch.setattr(link_mode, 'open_listener', taken)
  elif fault == 'policy':
    (jetson.root / 'usbc_policy.py').write_text('other')
  else:
    jetson.enabled[fault] = ('enabled-runtime', 0)
  result = invoke(monkeypatch, capsys, 'comma-host')
  assert not result['ready'] and result['problems'] and result['direction'] == 'jetson-host' and not link_mode.FLAG.exists()


@pytest.mark.parametrize('state,starts', [(('enabled', 0), True), (('static', 20_000_000), True), (('static', 0), False),
                                          (('static', 900_000_000), False), (('enabled-runtime', 20_000_000), False), (('disabled', 1), False)])
def test_a_service_counts_only_with_evidence_that_the_next_boot_starts_it(jetson, state, starts):
  jetson.enabled['x.service'] = state
  assert link_mode.starts_at_boot('x.service') == starts


def test_jetson_ssh_and_routes_on_its_own_usb_network(tmp_path, monkeypatch):
  udc, net = tmp_path / 'udc', tmp_path / 'net'
  (udc / '3550000.usb').mkdir(parents=True)
  (net / 'l4tbr0').mkdir(parents=True)
  state = udc / '3550000.usb/state'
  address = [{'addr_info': [{'local': '192.168.55.1', 'prefixlen': 24}]}]
  routes, calls = [], []

  def command(*args):
    calls.append(args)
    if 'address' in args:
      return json.dumps(address)
    if 'get' in args:
      return json.dumps([{'dev': 'l4tbr0', 'prefsrc': '192.168.55.1'}])
    if 'show' in args:
      return json.dumps(routes)
    return ''

  state.write_text('not attached\n')
  assert host.device_link(command, net, udc) is None and not calls
  request = {'epoch': 1800000000, 'gateway': '192.168.55.100', 'dns': ['1.1.1.1']}
  monkeypatch.setattr(host.time, 'time', lambda: 1800000000)
  with pytest.raises(ValueError):
    host.network(request, command, net, udc)
  state.write_text('configured\n')
  assert host.device_link(command, net, udc) == ('l4tbr0', '192.168.55.1')
  assert host.comma_for('l4tbr0') == '192.168.55.100' and host.comma_for('usb0') == '192.168.60.1'
  assert host.network(request, command, net, udc) == {'interface': 'l4tbr0', 'changed': True}
  assert ('ip', 'route', 'replace', 'default', 'via', '192.168.55.100', 'dev', 'l4tbr0', 'metric', '850') in calls
  assert ('resolvectl', 'dns', 'l4tbr0', '1.1.1.1') in calls and not any(call[0] == 'nmcli' for call in calls)
  routes.append({'gateway': '192.168.55.100', 'metric': 850})
  assert host.network(request, command, net, udc)['changed'] is False
  with pytest.raises(ValueError):
    host.network({**request, 'gateway': '10.0.0.1'}, command, net, udc)


def test_benchmark_names_the_link_that_was_measured(tmp_path, monkeypatch):
  from tools.jetlink import bench  # noqa: TID251
  spec = NAV[-1]
  clock = [0.]
  status = tmp_path / 'link.json'
  status.write_text(json.dumps({'transport': 'usb', 'sha256': spec.sha256}))

  def infer(image, packed, frame, reset=False):
    assert image.shape == spec.warped_shape and packed.size == spec.packed_nelem and reset == (frame == 0)
    clock[0] += .040

  client = NS(spec=spec, orin_v3=True, infer=infer, timings=(30000, 2000, 32000), close=lambda: None)
  monkeypatch.setattr(bench, 'STATUS', status)
  monkeypatch.setattr(bench, 'Client', lambda timeout: client)
  monkeypatch.setattr(bench, 'time', NS(monotonic=lambda: clock[0], sleep=lambda delay: clock.__setitem__(0, clock[0] + delay)))
  output = tmp_path / 'bench.json'
  monkeypatch.setattr(sys, 'argv', ['bench.py', '--frames', '20', '--output', str(output)])
  bench.main()
  record = json.loads(output.read_text())
  assert record['transport'] == 'usb' and record['over_50ms'] == 0
  assert record['mean_ms'] == pytest.approx(40) and record['link_mean_ms'] == pytest.approx(8)
  with pytest.raises(SystemExit):
    bench.main()  # The first measurement stays.
  assert json.loads(output.read_text()) == record


def test_tools_run_without_openpilot():
  # The root helper and the Jetson scripts run under a plain, isolated system Python.
  for path in (tools_link.__file__, link_mode.__file__, host.__file__):
    code = f'import runpy; runpy.run_path({str(path)!r}, run_name="check")'
    subprocess.run([sys.executable, '-I', '-S', '-c', code], check=True, timeout=20)
