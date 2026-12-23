"""Local checks for the dual-board installer and USB-only pairing. No live gadgets."""
from fnmatch import fnmatch
from http.server import ThreadingHTTPServer
from io import BytesIO
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import threading
import time
import urllib.error
import urllib.request

import pytest

from tools.jetlink import v3_usb as usb  # noqa: TID251 - top-level JetLink tools
from tools.jetlink.jetson_v3 import host, install, jetson, mirror  # noqa: TID251
from openpilot.selfdrive.modeld.jetlink import orin_download as dl

BOARD = 'nx'
USB = 'usb9'
ADDR = '192.168.60.55'
MIRROR = 'https://my-server.example.ts.net:18771'


def identities(tmp_path, monkeypatch, board=BOARD):
  monkeypatch.setattr(usb, 'check_mode', lambda: None)
  src = usb.request(tmp_path, board)
  key = usb.management.init_key(tmp_path / 'host')
  _, pin = install.key(key)
  return {'format': 1, 'board': board, 'user': 'owner', 'host': key, 'fingerprint': pin,
          'comma': install.key(src['comma'])[1]}


@pytest.mark.parametrize('board', usb.BOARDS)
def test_real_keys_and_ssh_options_are_independent(tmp_path, monkeypatch, board):
  receipt = identities(tmp_path, monkeypatch, board)
  old = tmp_path / 'config.json'
  old.write_text('{}')
  monkeypatch.setattr(usb.net, 'cable', lambda: (USB, [ADDR]))
  monkeypatch.setattr(usb.net, 'run', lambda *_: json.dumps([{'dev': USB, 'prefsrc': host.GATEWAY}]))
  calls = []
  actual = usb.management.run

  def run(cmd, **kw):
    if cmd[0] != 'ssh':
      return actual(cmd, **kw)
    calls.append(cmd)
    return 'owner\n'

  monkeypatch.setattr(usb.management, 'run', run)
  assert usb.pair(tmp_path, board, receipt) == ADDR
  assert old.read_text() == '{}'
  peer, cmd = usb.connect(tmp_path, board)
  assert peer == ADDR and calls[-1] == ['ssh', '-n', *cmd[1:], 'id -un']
  assert '-n' not in cmd
  for arg in ['StrictHostKeyChecking=yes', 'IdentitiesOnly=yes', 'ForwardAgent=no', 'BatchMode=yes', '2222', 'owner@' + ADDR]:
    assert arg in cmd
  options = subprocess.check_output([cmd[0], '-G', *cmd[1:]], text=True, stderr=subprocess.DEVNULL)
  assert 'port 2222\n' in options and 'bindaddress 192.168.60.1\n' in options
  assert usb.enrolled(tmp_path)
  assert not usb.net.enabled(tmp_path)
  (usb.directory(tmp_path, board) / 'internet.enabled').touch()
  assert usb.net.enabled(tmp_path)
  assert usb.net.routing_peer(tmp_path, USB, [ADDR], None, None)[0] == ADDR
  assert usb.pair(tmp_path, board, receipt) == ADDR
  with pytest.raises(ValueError):
    usb.pair(tmp_path, board, {**receipt, 'user': 'another'})
  assert usb.management.read_json(usb.directory(tmp_path, board) / 'config.json') == receipt


@pytest.mark.parametrize('field,bad', [('format', 2), ('board', 'nano'), ('user', 'root'), ('user', '-oHost=evil'),
                                       ('fingerprint', 'wrong'), ('comma', 'wrong'), ('host', 'x')])
def test_invalid_receipt_cannot_enroll(tmp_path, monkeypatch, field, bad):
  receipt = identities(tmp_path, monkeypatch)
  monkeypatch.setattr(usb.net, 'cable', lambda: pytest.fail('unexpected connection'))
  with pytest.raises(ValueError):
    usb.pair(tmp_path, BOARD, {**receipt, field: bad})
  assert not usb.enrolled(tmp_path)


def test_failed_login_does_not_write_pin(tmp_path, monkeypatch):
  receipt = identities(tmp_path, monkeypatch)
  monkeypatch.setattr(usb.net, 'cable', lambda: (USB, [ADDR]))
  monkeypatch.setattr(usb, 'locate', lambda *a, **kw: (_ for _ in ()).throw(ConnectionError()))
  with pytest.raises(ConnectionError):
    usb.pair(tmp_path, BOARD, receipt)
  assert not (usb.directory(tmp_path, BOARD) / 'known_hosts').exists()


def test_a_login_proves_that_the_disk_is_alive(tmp_path, monkeypatch):
  """A copy of this disk was erased, so its keys were at the end of the line."""
  names = ['disk-00000001', 'disk-00000002']
  for name in names:
    folder = usb.directory(tmp_path, name)
    folder.mkdir(parents=True)
    (folder / 'config.json').write_text('{}')
    (folder / 'known_hosts').write_text(usb.management.ALIAS + ' key')
    (folder / usb.ERASED).touch()
  alive = names[0]
  monkeypatch.setattr(usb, 'identity', lambda config, name: ('user', 'key'))

  def locate(folder, *_):
    if folder.name != alive:
      raise ConnectionError
    return 'here'

  monkeypatch.setattr(usb, 'locate', locate)
  assert usb.login(tmp_path, None, USB, [ADDR]) == 'here'
  assert usb.names(tmp_path)[2:] == tuple(names) and (usb.directory(tmp_path, names[1]) / usb.ERASED).exists()


@pytest.mark.parametrize('row', [[], [{'dev': 'wlan0', 'prefsrc': host.GATEWAY}], [{'dev': USB, 'prefsrc': '10.0.0.1'}],
                                 [{'dev': USB, 'prefsrc': host.GATEWAY, 'gateway': '10.0.0.1'}]])
def test_cannot_route_ssh_over_lan(monkeypatch, row):
  monkeypatch.setattr(usb.net, 'run', lambda *a: json.dumps(row))
  with pytest.raises(ValueError):
    usb.direct(USB, ADDR)


def test_install_hold_requires_fresh_ignition_off(monkeypatch, tmp_path):
  monkeypatch.setattr(usb, 'PARKED', tmp_path / 'parked')
  monkeypatch.setattr(usb, 'HOLD', tmp_path / 'hold')
  now = time.monotonic()
  state = {'started': False, 'ignition': False, 'allowed': True, 't': now}
  usb.HOLD.write_text(json.dumps({'since': now}))
  assert not usb.installing()
  for change, expected in [({}, True), ({'ignition': True}, False), ({'started': True}, False),
                           ({'t': now-4}, False), ({'allowed': False}, False)]:
    usb.PARKED.write_text(json.dumps({**state, **change}))
    assert usb.installing() is expected
  usb.HOLD.write_text(json.dumps({'since': now-3601}))
  usb.PARKED.write_text(json.dumps(state))
  assert not usb.installing()


@pytest.mark.parametrize('suffix,board', [('0000', 'nx'), ('0001', 'nx'), ('0003', 'nano'), ('0005', 'nano')])
def test_board_profile(suffix, board):
  assert install.board_type('Jetson', 'nvidia,p3768-0000+p3767-' + suffix + '\0nvidia,tegra234', 7500000) == board


def test_other_boards_refused():
  for name, compat, ram in [('Orin Nano', 'p3767-0004', 3800000), ('Orin', 'tegra234', 8000000),
                           ('Orin NX', 'p3767-0000 p3767-0001', 8000000)]:
    with pytest.raises(ValueError):
      install.board_type(name, compat, ram)


def gadget(root):
  parent = root / 'devices/usb1/1-7'
  dev = parent / '1-7:1.2'
  dev.mkdir(parents=True)
  for name, value in [('idVendor', '1209'), ('idProduct', '0001'), ('bcdDevice', '0101')]:
    (parent / name).write_text(value)
  (dev / 'driver').symlink_to(root / 'cdc_ncm')
  (root / 'net' / USB).mkdir(parents=True)
  (root / 'net' / USB / 'device').symlink_to(dev)
  return parent


def test_jetson_only_uses_composite_gadget(tmp_path):
  parent = gadget(tmp_path)
  calls = []

  def run(*args):
    calls.append(args)
    if 'address' in args:
      return json.dumps([{'addr_info': [{'local': ADDR, 'prefixlen': 24}]}])
    if 'get' in args:
      return json.dumps([{'dev': USB, 'prefsrc': ADDR}])
    if 'default' in args:
      return '[]'
    return ''

  net = tmp_path / 'net'
  assert host.link(run, net) == (USB, ADDR)
  good = {'epoch': int(time.time()), 'gateway': host.GATEWAY, 'dns': ['1.1.1.1']}  # noqa: TID251
  assert host.network(good, run, net)['changed']
  assert any(cmd[:4] == ('nmcli', 'device', 'modify', USB) for cmd in calls)
  for bad in [{'dns': [';exit']}, {'gateway': '1.2.3.4'}, {'epoch': 1}, {'extra': 'x'}]:
    with pytest.raises(ValueError):
      host.network({**good, **bad}, run, net)
  (parent / 'bcdDevice').write_text('0102')
  assert host.link(run, net) is None
  with pytest.raises(ValueError):
    host.network(good, run, net)


def test_unregistered_comma_does_not_touch_the_cable(tmp_path, monkeypatch):
  monkeypatch.setattr(usb.net, 'links', lambda *_: pytest.fail('looked for a Jetson'))
  for board in (None, 'nx', 'disk-0a1b2c3d'):
    with pytest.raises(ConnectionError):
      usb.connect(tmp_path, board)


def test_internet_service_starts_for_every_kind_of_registration(tmp_path):
  unit = (Path(usb.__file__).with_name('hl-jetson-internet.service')).read_text()
  conditions = [line.partition('=|')[2] for line in unit.splitlines() if line.startswith('Condition')]
  assert unit.count('ConditionPathExistsGlob=|') == 1 and all(path.startswith('/data/hl-jetson/') for path in conditions)
  for name in ('usb-internet.enabled', 'v3/nx/internet.enabled', 'v3/nano/internet.enabled', 'v3/disk-0a1b2c3d/internet.enabled'):
    state = tmp_path / name.replace('/', '-')
    (state / name).parent.mkdir(parents=True)
    (state / name).touch()
    assert usb.net.enabled(state)
    assert any(fnmatch('/data/hl-jetson/' + name, path) for path in conditions), name


def test_usb_internet_does_not_grant_a_v3_host_legacy_permissions(tmp_path, monkeypatch):
  (tmp_path / 'usb-internet.enabled').touch()
  monkeypatch.setattr(usb, 'connect', lambda *a: pytest.fail('V3 sharing must be opt-in'))
  monkeypatch.setattr(usb.net, 'authenticated', lambda ip, ssh: ip == ADDR)
  assert usb.net.routing_peer(tmp_path, USB, [ADDR], None, lambda *_: {}) == (ADDR, None)
  (tmp_path / 'usb-internet.enabled').unlink()
  assert not usb.net.enabled(tmp_path)
  with pytest.raises(ValueError):
    usb.net.routing_peer(tmp_path, USB, [ADDR], None, lambda *_: pytest.fail('disabled'))


def test_ssh_policy(tmp_path, monkeypatch):
  monkeypatch.setattr(install, 'ROOT', tmp_path)
  usb.management.init_key(tmp_path)
  shutil.copy(tmp_path / 'id_ed25519', tmp_path / 'host_key')
  cfg = tmp_path / 'sshd_config'
  content = install.ssh_config('driver')
  cfg.write_text(content)
  for required in ['AuthenticationMethods publickey', 'PasswordAuthentication no', 'PermitRootLogin no', 'DisableForwarding yes',
                   'AllowUsers driver@192.168.60.1']:
    assert required in content
  if sshd := shutil.which('sshd'):
    proc = subprocess.run([sshd, '-t', '-f', str(cfg)], capture_output=True, text=True)
    if 'Missing privilege separation directory' not in proc.stderr:
      assert not proc.returncode, proc.stderr


def test_pc_command_quotes_nested_arguments(monkeypatch):
  commands = []
  monkeypatch.setattr(subprocess, 'run', lambda args, **kw: commands.append(args))
  jetson.via('comma@my-host', 'nx', 'run', 'cat', 'a b; c')
  assert commands[0][-1].endswith("run cat 'a b; c'") and 'StrictHostKeyChecking=yes' in commands[0]
  with pytest.raises(ValueError):
    jetson.via('-oProxyCommand=x', 'nx', 'key')


def test_mirror_download_and_hash(tmp_path, monkeypatch):
  body = b'verified model sample'
  sha = hashlib.sha256(body).hexdigest()
  row = {'name': 'test', 'size': len(body), 'sha': sha, 'nav': False}
  monkeypatch.setattr(dl, 'CACHE', tmp_path / 'client')
  calls = []
  replies = [b'{"state":"downloading","fraction":0.1}', b'{"state":"ready"}', body]

  def get(url):
    calls.append(url)
    return BytesIO(replies.pop(0))

  monkeypatch.setattr(dl, '_open', get)
  monkeypatch.setattr(dl, 'tailnet_ip', lambda _: None)
  monkeypatch.setattr(dl.time, 'sleep', lambda *_: None)
  assert dl.model_file(row, lambda: None, lambda *a: None, mirror=MIRROR).read_bytes() == body
  assert calls == [MIRROR + '/models/' + sha + '.onnx' + suffix for suffix in ('.status', '.status', '')]
  for bad in [MIRROR + '/x', 'http://127.0.0.1', 'https://a.b.ts.net.evil:18771', MIRROR + '@example.com']:
    with pytest.raises(ValueError):
      dl.mirror_origin(bad)


def test_root_only_tailnet_uses_matching_enrolled_peer(tmp_path, monkeypatch):
  def denied(*args, **kwargs):
    raise PermissionError()

  monkeypatch.setattr(subprocess, 'check_output', denied)
  peer = tmp_path / 'peer.json'
  monkeypatch.setattr(dl, 'MIRROR_PEER', peer)
  name = 'my-server.example.ts.net'
  assert dl.tailnet_ip(name) is None
  for value in ['invalid', 'null', '[]', '{"host":"my-server.example.ts.net","ipv4":123}',
                json.dumps({'host': name, 'ipv4': '127.0.0.1'}), json.dumps({'host': name, 'ipv4': '100.128.1.2'})]:
    peer.write_text(value)
    assert dl.tailnet_ip(name) is None
  peer.write_text(json.dumps({'host': name, 'ipv4': '100.90.0.2'}))
  assert dl.tailnet_ip(name) == '100.90.0.2'
  assert dl.tailnet_ip(name + '.fake') is None


def test_no_magic_dns_matches_only_exact_host_and_private_peer(monkeypatch):
  peers = {'wrong': {'DNSName': 'my-server.example.ts.net.fake.', 'TailscaleIPs': ['100.90.0.1']},
           'right': {'DNSName': 'my-server.example.ts.net.', 'TailscaleIPs': ['10.0.0.1', '100.90.0.2']}}
  monkeypatch.setattr(subprocess, 'check_output', lambda *a, **kw: json.dumps({'Peer': peers}))
  assert dl.tailnet_ip('my-server.example.ts.net') == '100.90.0.2'
  assert dl.tailnet_ip('other.example.ts.net') is None


def test_unavailable_mirror_uses_verified_original(tmp_path, monkeypatch):
  payload = b'original'
  row = {'size': len(payload), 'sha': hashlib.sha256(payload).hexdigest()}
  monkeypatch.setattr(dl, 'CACHE', tmp_path)
  monkeypatch.setattr(dl, 'sources', lambda *_: ['original'])
  monkeypatch.setattr(dl, '_open', lambda url: BytesIO(payload))
  monkeypatch.setattr(dl, 'from_mirror', lambda *a: (_ for _ in ()).throw(TimeoutError()))
  assert dl.model_file(row, lambda: None, lambda *a: None, mirror=MIRROR).read_bytes() == payload


def test_cache_retries_one_interruption(monkeypatch):
  attempts = []

  def download(*args):
    attempts.append(True)
    if len(attempts) == 1:
      raise TimeoutError()

  monkeypatch.setattr(mirror, 'JOBS', {})
  monkeypatch.setattr(mirror.time, 'sleep', lambda *_: None)
  monkeypatch.setattr(mirror.source, 'model_file', download)
  mirror.prepare({'sha': 'example'})
  assert len(attempts) == 2 and mirror.JOBS['example'][1]['state'] == 'ready'


def test_old_exports_do_not_fetch_new_files_by_the_same_name(monkeypatch):
  monkeypatch.setattr(dl, '_open', lambda *_: pytest.fail('no index lookup required'))
  from openpilot.common.jetson_models import MODELS
  pinned = [row for row in MODELS.values() if not row.get('export', 'main/').startswith('main/')]
  for row in pinned:
    url = next(dl.sources(row, lambda: None))
    assert url.endswith('/resolve/' + row['export'] + '/big_driving_supercombo.onnx')
    assert '/main/' not in url
  assert [row['name'] for row in pinned] == ['Export 1855f69b', 'Export 1cfd2c45']


def test_preload_existing_first_and_continue_after_failure(tmp_path, monkeypatch):
  rows = {s: {'name': s, 'sha': s, 'size': 1, 'nav': False} for s in ('missing', 'fresh', 'cached')}
  monkeypatch.setattr(mirror.source, 'CACHE', tmp_path)
  monkeypatch.setattr(mirror, 'JOBS', {})
  monkeypatch.setattr(mirror, 'MODELS', rows)
  (tmp_path / 'cached.onnx').write_bytes(b'x')
  attempts = []

  def download(row, check, report):
    attempts.append(row['sha'])
    if row['sha'] == 'missing':
      raise TimeoutError()
    (tmp_path / (row['sha'] + '.onnx')).write_bytes(b'x')

  class Immediate:
    @staticmethod
    def submit(fn, row):
      pending.append((fn, row))

  pending = []

  def tick(seconds):
    if pending:
      fn, row = pending.pop()
      fn(row)

  monkeypatch.setattr(mirror, 'POOL', Immediate)
  monkeypatch.setattr(mirror.source, 'model_file', download)
  monkeypatch.setattr(mirror.time, 'sleep', tick)
  mirror.preload_pass()
  assert attempts == ['cached', 'missing', 'missing', 'missing', 'fresh']
  assert [r['state'] for r in mirror.inventory()] == ['failed', 'ready', 'ready']
  assert '/models/missing.onnx' not in mirror.model_page()
  mirror.preload_pass()
  assert len(attempts) == 5
  (tmp_path / 'fresh.onnx').unlink()
  assert mirror.inventory()[1]['state'] == 'pending'
  mirror.preload_pass()
  assert len(attempts) == 6 and attempts[-1] == 'fresh'


def test_private_server_only_serves_allowlist(tmp_path, monkeypatch):
  payload = b'unit-test payload'
  sha = hashlib.sha256(payload).hexdigest()
  row = {'name': 'test', 'sha': sha, 'size': len(payload), 'nav': False}
  monkeypatch.setattr(mirror, 'BASE', tmp_path)
  monkeypatch.setattr(mirror.source, 'CACHE', tmp_path)
  monkeypatch.setattr(mirror, 'JOBS', {})
  monkeypatch.setattr(mirror, 'MODELS', {sha: row})
  (tmp_path / (sha + '.onnx')).write_bytes(payload)
  (tmp_path / 'ignored').write_bytes(b'private')
  with ThreadingHTTPServer(('127.0.0.1', 0), mirror.Request) as server:
    thread = threading.Thread(target=server.serve_forever)
    thread.start()
    origin = 'http://127.0.0.1:' + str(server.server_port)
    try:
      for path in ['/ignored', '/../ignored', '/models/' + 'f' * 64 + '.onnx', '/%2e%2e/ignored']:
        with pytest.raises(urllib.error.HTTPError) as exc:
          urllib.request.urlopen(origin + path, timeout=2)
        assert exc.value.code == 404
      path = origin + '/models/' + sha + '.onnx'
      with urllib.request.urlopen(origin + '/inventory.json', timeout=2) as response:
        assert json.load(response) == [{**row, 'state': 'pending'}]
      assert mirror.JOBS == {}
      for _ in range(25):
        with urllib.request.urlopen(path + '.status', timeout=2) as response:
          if json.load(response)['state'] == 'ready':
            break
        time.sleep(.02)
      with urllib.request.urlopen(path, timeout=2) as response:
        assert response.read() == payload
      with urllib.request.urlopen(origin + '/models', timeout=2) as response:
        assert '/models/' + sha + '.onnx' in response.read().decode()
      with urllib.request.urlopen(origin + '/health', timeout=2) as response:
        assert json.load(response)['verified'] == 1
    finally:
      server.shutdown()
      thread.join(timeout=2)


@pytest.mark.parametrize('fast', [False, True])
def test_v3_acc_profile_only_activates_requested_device(fast):
  calls = []
  def command(*args):
    calls.append(args)
    return 'profile (12345678-1234-1234-1234-123456789abc) added.'
  assert host.activate('enx123', fast, command) == '12345678-1234-1234-1234-123456789abc'
  add = calls[1]
  assert 'connection.uuid' not in add
  assert add[:5] == ('nmcli', 'connection', 'add', 'save', 'no')
  assert 'match.driver' not in add
  assert add[add.index('connection.autoconnect')+1] == 'no'
  assert add[add.index('ipv4.never-default')+1] == 'yes'
  assert add[add.index('ipv4.method')+1] == ('manual' if fast else 'auto')
  assert ('192.168.60.2/24' in add) == fast
  assert calls[-1][-2:] == ('ifname', 'enx123')


def test_acc_uses_verified_static_address_before_a_stale_lease(monkeypatch, tmp_path):
  checked = []
  monkeypatch.setattr(usb, 'direct', lambda _, addr: checked.append(addr))
  monkeypatch.setattr(usb.management, 'run', lambda cmd, timeout: 'paired' if 'paired@192.168.60.2' in cmd else 'wrong')
  host_ip, cmd = usb.locate(tmp_path, 'paired', USB, ['192.168.60.99', '192.168.60.2'])
  assert host_ip == '192.168.60.2' and checked == [host_ip]
  assert 'StrictHostKeyChecking=yes' in cmd
  with pytest.raises(ConnectionError):
    usb.locate(tmp_path, 'paired', USB, ['192.168.60.99'])
