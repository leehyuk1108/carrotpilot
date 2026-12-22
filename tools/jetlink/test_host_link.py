"""The comma as USB host of a V3 Jetson. Fake sysfs and loopback TCP only: no gadget, USB role or live network."""
import json
import socket
import subprocess
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from tools.jetlink import host_link as tools_link, manage_jetson, usb_internet, v3_usb  # noqa: TID251 - top-level JetLink tools
from tools.jetlink.jetson_v3 import acc_role, host, link_mode  # noqa: TID251
from tools.jetlink.test_orin_v3 import NAV, PEER, Jetson, isolated  # noqa: F401, TID251 - shared in-memory V3 server
from openpilot.common import jetson_models as choices
from openpilot.selfdrive.modeld.jetlink import daemon, host as comma
from jetlink import protocol as P
from jetlink.transport.base import LinkTimeout
from jetlink.transport.tcp import TcpTransport

link = comma.host_link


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
  def __init__(self, dev='usb2', taken=None, nmcli=True):
    self.calls, self.up, self.dev, self.taken, self.nmcli = [], False, dev, taken, nmcli

  def __call__(self, args, timeout=10):
    self.calls.append(args)
    if args[:5] == ['ip', '-j', '-4', 'route', 'get']:
      row = {'dst': link.JETSON, 'dev': self.dev, 'prefsrc': link.COMMA} if self.up else {'dev': 'wlan0', 'gateway': '10.0.0.1', 'prefsrc': '10.0.0.7'}
      return json.dumps([row])
    if args[:4] == ['ip', '-j', '-4', 'addr']:
      return json.dumps([{'ifname': 'wlan0', 'addr_info': [{'local': self.taken or '10.0.0.7'}]},
                         {'ifname': 'usb1', 'addr_info': [{'local': '192.168.55.100'}]}])
    if args[0] == 'nmcli' and not self.nmcli:
      raise RuntimeError('nmcli failed')
    if args[:3] == ['ip', 'addr', 'replace']:
      self.up = True
    return ''


@pytest.mark.parametrize('nmcli', [True, False])
def test_configure_touches_only_the_verified_interfaces(tmp_path, nmcli):
  nic(tmp_path, 'usb1', 11, 'rndis_host', '3-1.1')
  nic(tmp_path, 'usb2', 12, 'cdc_ncm', '3-1.1')
  network = Network(nmcli=nmcli)
  link.configure(network, tmp_path)
  changes = [call for call in network.calls if '-j' not in call]
  assert ['ip', 'addr', 'replace', '192.168.55.100/24', 'dev', 'usb2'] in changes
  assert ['ip', 'link', 'set', 'dev', 'usb1', 'down'] in changes and ['ip', 'link', 'set', 'dev', 'usb2', 'up'] in changes
  assert all({'usb1', 'usb2'} & set(call) for call in changes)
  assert not any('route' in call or 'dhclient' in call or 'iptables' in call[0] for call in changes)


def test_configure_refuses_a_network_that_is_already_in_use(tmp_path):
  nic(tmp_path, 'usb2', 12, 'cdc_ncm', '3-1.1')
  network = Network(taken='192.168.55.30')
  with pytest.raises(ValueError, match='wlan0 already uses'):
    link.configure(network, tmp_path)
  assert all('-j' in call for call in network.calls)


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


def test_wiring_file_is_explicit_and_keeps_custom_modes(tmp_path):
  path = tmp_path / 'jetlink-transport'
  assert not link.selected({}, path)
  link.select(True, path)
  assert path.read_text() == 'host\n' and link.selected({}, path)
  assert daemon.transport_mode({}, path) == 'host'
  assert not link.selected({'JETLINK_TRANSPORT': 'auto'}, path)
  link.select(False, path)
  link.select(False, path)
  assert not path.exists() and daemon.transport_mode({}, path) == 'auto'
  path.write_text('usb\n')
  for wanted in (True, False):
    with pytest.raises(ValueError, match='custom mode'):
      link.select(wanted, path)
  assert path.read_text() == 'usb\n'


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


def test_connection_uses_only_the_configured_attachment(host_mode):
  owner = comma.HostLink()
  host_mode.link = host_mode.link._replace(index=13)
  with pytest.raises(LinkTimeout):
    owner.connect()
  host_mode.link = None
  with pytest.raises(LinkTimeout):
    comma.HostLink()


# -- management over either direction -------------------------------------------------------------

def test_ssh_and_internet_follow_the_wiring(tmp_path, monkeypatch):
  gadget = ('ncm0', ['192.168.60.2'])
  reverse = ('usb2', ['192.168.55.1'])
  selected = [False]
  monkeypatch.setattr(usb_internet.host_link, 'selected', lambda: selected[0])
  monkeypatch.setattr(usb_internet.host_link, 'cable', lambda: reverse)
  monkeypatch.setattr(usb_internet.host_link, 'find', lambda: None)
  monkeypatch.setattr(usb_internet, 'cable', lambda: gadget)
  assert usb_internet.attached() == usb_internet.attached(True) == gadget

  def unplugged():
    raise ValueError('USB cable has no carrier')

  monkeypatch.setattr(usb_internet, 'cable', unplugged)
  for recover in (False, True):
    with pytest.raises(ValueError, match='no carrier'):
      usb_internet.attached(recover)
  monkeypatch.setattr(usb_internet.host_link, 'find', lambda: object())
  with pytest.raises(ValueError, match='no carrier'):
    usb_internet.attached()  # A background service never reconfigures an unselected direction.
  assert usb_internet.attached(True) == reverse
  selected[0] = True
  assert usb_internet.attached() == reverse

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


def test_wiring_changes_need_a_ready_jetson_but_can_always_go_back(tmp_path, monkeypatch, capsys):
  chosen, answers = [], []
  monkeypatch.setattr(v3_usb, 'offroad', lambda: True)
  monkeypatch.setattr(v3_usb.net.host_link, 'select', chosen.append)
  monkeypatch.setattr(v3_usb, 'connect', lambda *a, **kw: ('192.168.60.2', ['ssh', 'owner@192.168.60.2']))

  def run(cmd, timeout=None):
    answers.append(cmd[-1].split()[-1])
    return json.dumps({'ready': ready})

  monkeypatch.setattr(v3_usb.management, 'run', run)
  ready = False
  with pytest.raises(ValueError, match='not ready'):
    v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  assert chosen == []
  ready = True
  v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  v3_usb.set_wiring(tmp_path, 'nx', 'jetson-host')
  assert chosen == [True, False] and answers == ['comma-host', 'comma-host', 'jetson-host']

  def unreachable(*a, **kw):
    raise ConnectionError('no Jetson')

  monkeypatch.setattr(v3_usb, 'connect', unreachable)
  with pytest.raises(ConnectionError):
    v3_usb.set_wiring(tmp_path, 'nx', 'comma-host')
  v3_usb.set_wiring(tmp_path, 'nx', 'jetson-host')
  assert chosen == [True, False, False] and 'Repeat this' in capsys.readouterr().err
  monkeypatch.setattr(v3_usb, 'offroad', lambda: False)
  with pytest.raises(ValueError, match='ignition off'):
    v3_usb.set_wiring(tmp_path, 'nx', 'jetson-host')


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


def test_server_command_is_taken_over_exactly():
  assert link_mode.exec_start([UNIT]).split()[:3] == [link_mode.BINARY, '--usb', '--backend']
  assert link_mode.exec_start([UNIT, '[Service]\nExecStart=\nExecStart=/x --usb\n']) == '/x --usb'
  for texts in ([UNIT, '[Service]\nExecStart=/second\n'], [UNIT, '[Service]\nExecStart=\n'], ['[Unit]\nExecStart=/x\n']):
    with pytest.raises(ValueError):
      link_mode.exec_start(texts)


@pytest.mark.parametrize('sleep_after,firewall_works,listens', [('0', True, True), ('0.0', True, True), ('300', True, False), ('0', False, False)])
def test_server_falls_back_to_the_gadget_alone(tmp_path, sleep_after, firewall_works, listens):
  argv = [link_mode.BINARY, '--usb', '--sleep-after', sleep_after]
  started = []

  def firewall():
    if not firewall_works:
      raise RuntimeError('No working IPv4 firewall')

  nonlocal_bind = tmp_path / 'ip_nonlocal_bind'
  link_mode.serve(argv, firewall, lambda path, args: started.append((path, args)), nonlocal_bind)
  assert started == [(link_mode.BINARY, [*argv, *(link_mode.LISTEN if listens else [])])]
  assert nonlocal_bind.exists() == listens
  assert '0.0.0.0' not in link_mode.LISTEN
  with pytest.raises(SystemExit):
    link_mode.serve(['/bin/sh'], firewall, lambda *a: pytest.fail('unexpected program'))


@pytest.mark.parametrize('backend', ['iptables', 'iptables-legacy', None])
def test_the_port_is_closed_everywhere_but_the_usb_bridge(monkeypatch, backend):
  rules = []

  def ok(*args):
    if args[0] != backend:
      return False
    return args[3] == '-S' or args[4:] in rules

  def run(*args):
    assert args[0] == backend and args[3] == '-I'
    rules.append(args[4:])

  monkeypatch.setattr(link_mode, 'ok', ok)
  monkeypatch.setattr(link_mode, 'run', run)
  if backend is None:
    with pytest.raises(RuntimeError):
      link_mode.firewall()
    return
  assert link_mode.firewall() == link_mode.firewall() == backend
  rule, = rules
  assert rule[:9] == ('INPUT', '-p', 'tcp', '--dport', '5599', '!', '-i', 'l4tbr0', '-m') and rule[-2:] == ('-j', 'DROP')


@pytest.fixture
def jetson(tmp_path, monkeypatch):
  root, systemd = tmp_path / 'opt', tmp_path / 'systemd'
  for folder in (root, systemd, systemd / 'hl-usbc-role.service.d'):
    folder.mkdir()
  (root / 'usbc_policy.py').write_text('policy')
  (root / 'sshd_config').write_text(SSHD)
  (root / 'authorized_keys').write_text(KEYS)
  (root / 'host.py').write_text('old host')
  (root / 'network').write_text('old network')
  (root / 'network').chmod(0o755)
  unit = tmp_path / 'jetlink-server.service'
  unit.write_text(UNIT)
  drop, role = systemd / 'jetlink-server.service.d/zz-hl-comma-host.conf', systemd / 'hl-usbc-role.service.d/zz-hl-comma-host.conf'
  import hashlib
  for name, value in {'ROOT': root, 'FLAG': root / 'comma-host', 'BACKUP': root / 'before', 'SERVER_DROP': drop, 'ROLE_DROP': role,
                      'POLICY_SHA': hashlib.sha256(b'policy').hexdigest()}.items():
    monkeypatch.setattr(link_mode, name, value)
  state = NS(root=root, unit=unit, drop=drop, role=role, calls=[], services=True, listening=True)

  def run(*args, timeout=30):
    state.calls.append(args)
    if args[:2] == ('systemctl', 'show'):
      return f'FragmentPath={unit}\nDropInPaths={drop if drop.exists() else ""}'
    if args[0] == 'ss':
      return 'LISTEN 0 16 192.168.55.1:5599 0.0.0.0:*' if state.listening else ''
    return ''

  monkeypatch.setattr(link_mode, 'run', run)
  monkeypatch.setattr(link_mode, 'ok', lambda *a: state.services)
  monkeypatch.setattr(link_mode.os, 'geteuid', lambda: 0)
  return state


def invoke(monkeypatch, capsys, *args):
  monkeypatch.setattr(sys, 'argv', ['link_mode.py', *map(str, args)])
  link_mode.main()
  return json.loads(capsys.readouterr().out)


def test_install_is_repeatable_and_reversible(jetson, monkeypatch, capsys):
  source = Path(link_mode.__file__).parent
  for _ in range(2):
    assert invoke(monkeypatch, capsys, 'install', source)['direction'] == 'jetson-host'
    config = (jetson.root / 'sshd_config').read_text()
    assert config.count('AllowUsers owner@192.168.60.1 owner@192.168.55.100\n') == 1
    assert (jetson.root / 'authorized_keys').read_text() == KEYS.replace('60.1"', '60.1,192.168.55.100"')
    command = link_mode.exec_start([jetson.drop.read_text()])
    assert command.startswith(f'/usr/bin/python3 -IB {jetson.root}/link_mode.py serve {link_mode.BINARY} --usb --backend trt')
    assert command.count(' serve ') == 1 and '${JETLINK_SLEEP_AFTER}' in command
    assert 'acc_role.py' in jetson.role.read_text()
  restart = [call for call in jetson.calls if call[0] == 'systemd-run']
  assert restart and all('--on-active=3' in call for call in restart), 'this SSH session must end first'
  assert not any(call[:2] == ('systemctl', 'restart') for call in jetson.calls)

  assert invoke(monkeypatch, capsys, 'comma-host')['direction'] == 'comma-host'
  assert invoke(monkeypatch, capsys, 'jetson-host')['direction'] == 'jetson-host'
  invoke(monkeypatch, capsys, 'uninstall')
  assert (jetson.root / 'sshd_config').read_text() == SSHD and (jetson.root / 'authorized_keys').read_text() == KEYS
  assert (jetson.root / 'host.py').read_text() == 'old host' and (jetson.root / 'network').stat().st_mode & 0o777 == 0o755
  assert not jetson.drop.exists() and not jetson.role.exists()


@pytest.mark.parametrize('fault', ['sshd', 'keys', 'server', 'policy', 'syntax'])
def test_unknown_installations_are_left_alone(jetson, monkeypatch, capsys, fault):
  if fault == 'sshd':
    (jetson.root / 'sshd_config').write_text('AllowUsers someone\n')
  elif fault == 'keys':
    (jetson.root / 'authorized_keys').write_text('ssh-ed25519 AAAA\n')
  elif fault == 'server':
    jetson.unit.write_text(UNIT.replace('--usb', '--listen'))
  elif fault == 'policy':
    (jetson.root / 'usbc_policy.py').write_text('other')
  else:
    original = link_mode.run

    def run(*args, **kw):
      if args[0] == '/usr/sbin/sshd':
        raise RuntimeError('bad configuration')
      return original(*args, **kw)

    monkeypatch.setattr(link_mode, 'run', run)
  before = {path.name: path.read_bytes() for path in jetson.root.iterdir() if path.is_file()}
  with pytest.raises((ValueError, RuntimeError)):
    invoke(monkeypatch, capsys, 'install', Path(link_mode.__file__).parent)
  after = {path.name: path.read_bytes() for path in jetson.root.iterdir() if path.is_file() and path.name != 'sshd_config.check'}
  assert after == before and not jetson.drop.exists() and not jetson.role.exists()


def test_direction_changes_only_when_the_server_listens(jetson, monkeypatch, capsys):
  assert invoke(monkeypatch, capsys, 'comma-host') == {'direction': 'jetson-host', 'listening': True, 'usb_device_service': True,
                                                       'installed': False, 'ready': False}
  invoke(monkeypatch, capsys, 'install', Path(link_mode.__file__).parent)
  jetson.listening = False
  assert not invoke(monkeypatch, capsys, 'comma-host')['ready'] and not link_mode.FLAG.exists()


def test_acc_boot_goes_straight_to_dual_role_for_a_comma_host():
  from contextlib import nullcontext
  actions = []
  policy = NS(validate_platform=lambda: None, policy_lock=nullcontext, wait_ready=lambda: None, SysfsPolicy=lambda _: None,
              assert_inference_stopped=lambda: None, apply_policy=lambda io, mode: actions.append(mode))
  driver = NS(select_host=lambda: pytest.fail('a hub port is a host already'))
  acc_role.prefer_comma(policy, driver, comma_host=True, sleep=lambda _: pytest.fail('no wait'))
  assert actions == ['auto']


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


@pytest.mark.parametrize('chosen', [False, True])
def test_benchmark_separates_the_link_from_the_server(tmp_path, monkeypatch, chosen):
  from tools.jetlink import bench  # noqa: TID251
  spec = NAV[-1]
  clock = [0.]

  def infer(image, packed, frame, reset=False):
    assert image.shape == spec.warped_shape and packed.size == spec.packed_nelem and reset == (frame == 0)
    clock[0] += .040
    return None

  client = NS(spec=spec, orin_v3=True, infer=infer, timings=(30000, 2000, 32000), close=lambda: None)
  monkeypatch.setattr(bench, 'Client', lambda timeout: client)
  monkeypatch.setattr(bench.host_link, 'selected', lambda: chosen)
  monkeypatch.setattr(bench, 'time', NS(monotonic=lambda: clock[0], sleep=lambda delay: clock.__setitem__(0, clock[0] + delay)))
  output = tmp_path / 'bench.json'
  monkeypatch.setattr(sys, 'argv', ['bench.py', '--frames', '20', '--output', str(output)])
  bench.main()
  record = json.loads(output.read_text())
  assert record['wiring'] == ('comma-host' if chosen else 'jetson-host') and record['over_50ms'] == 0
  assert record['mean_ms'] == pytest.approx(40) and record['link_mean_ms'] == pytest.approx(8)


def test_tools_run_without_openpilot():
  # The root helper and the Jetson scripts run under a plain, isolated system Python.
  for path in (tools_link.__file__, link_mode.__file__, host.__file__, acc_role.__file__):
    code = f'import runpy; runpy.run_path({str(path)!r}, run_name="check")'
    subprocess.run([sys.executable, '-I', '-S', '-c', code], check=True, timeout=20)
