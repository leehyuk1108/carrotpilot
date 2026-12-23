"""The Jetson updater on a folder that stands for its disk. systemd itself is tested on a started image separately."""
import io
import json
import os
from pathlib import Path
import shutil
import tarfile
import types

import pytest

from tools.jetlink import jetson_release as release, manage_jetson, v3_usb  # noqa: TID251 - top-level JetLink tools
from tools.jetlink.jetson_v3 import link_mode, update  # noqa: TID251

OTHER = '0.9.0-old'


def small(monkeypatch, tag):
  """The real files outside of the program folders, and a tiny display program."""
  cluster = {'tools/jetlink/usbc_host.py': (0o644, b'role'), 'tools/jetlink/jetson_v3/acc_role.py': (0o644, b'acc'),
             'openpilot/a b.py': (0o644, tag.encode()), 'openpilot/' + tag: (0o644, b'x')}
  monkeypatch.setattr(release, 'cluster_files', lambda root=None: cluster)
  monkeypatch.setattr(release, 'git', lambda *_: b'0123456789abcdef')
  monkeypatch.setattr(release, 'server_files', lambda archive: {'bin/jetlink-server': (0o755, b'server ' + str(archive).encode()), 'VERSION': (0o644, b'1')})


def bundle(archive='new', change=lambda r, c: None):
  value, contents = release.describe()
  change(value, contents)
  output = io.BytesIO()
  release.write_bundle(output, value, contents, archive)
  return output.getvalue()


class Jetson:
  def __init__(self, root, monkeypatch):
    self.root, self.files = root, update.Files(root)
    self.calls, self.units, self.now, self.fail = [], {}, 1000., None
    run_dir = root / 'run'
    for path in ('etc/systemd/system/multi-user.target.wants', 'opt/hl-jetson-usb', 'proc/device-tree', 'opt/jetlink', 'run'):
      (root / path).mkdir(parents=True)
    (root / 'etc/nv_tegra_release').write_text('# R36 (release), REVISION: 4.7, GCID: 1\n')
    (root / 'proc/device-tree/model').write_text('NVIDIA Jetson Orin NX\0')
    (root / 'opt/hl-jetson-usb/sshd_config').write_text('AllowUsers jetlink@192.168.60.1 jetlink@192.168.55.100\n')
    (root / 'opt/hl-jetson-usb/host_key').write_text('secret')
    policy = root / 'opt/hl-jetson-usb/usbc_policy.py'
    policy.write_text('policy')
    monkeypatch.setattr(update, 'POLICY_SHA', update.digest(policy))
    for name in ('PENDING', 'CONFIRMED', 'LOCK'):
      monkeypatch.setattr(update, name, run_dir / name.lower())
    monkeypatch.setattr(update, 'run', self.run)
    monkeypatch.setattr(update, 'ok', lambda *a: self.run(*a) is not None)
    monkeypatch.setattr(update.time, 'monotonic', lambda: self.now)

  def run(self, *args, timeout=None):
    self.calls.append(args)
    if self.fail and self.fail in args:
      raise RuntimeError('failed on purpose')
    if args[:2] == ('systemctl', 'show'):
      state, since = self.units.get(args[2], ('active', self.now - 20))
      return f'ActiveState={state}\nActiveEnterTimestampMonotonic={int(since * 1e6)}'
    return ''

  def tree(self):
    """Everything that matters: contents, modes and links, without the updater's own notes."""
    found = {}
    for path in sorted(self.root.rglob('*')):
      name = path.relative_to(self.root).as_posix()
      if name.startswith(('run/', 'opt/hl-jetson/previous', 'opt/hl-jetson/update.py', 'etc/systemd/system/hl-jetson-update-recover')):
        continue
      if path.is_symlink():
        found[name] = os.readlink(path)
      elif path.is_file():
        found[name] = (path.stat().st_mode & 0o777, path.read_bytes())
    return found


@pytest.fixture
def jetson(tmp_path, monkeypatch):
  small(monkeypatch, 'one')
  return Jetson(tmp_path / 'jetson', monkeypatch)


def go(jetson, data):
  return update.apply(jetson.files, io.BytesIO(data))


def test_first_update_of_a_disk_from_before_this_existed(jetson):
  (jetson.root / 'opt/hl-cluster/openpilot').mkdir(parents=True)
  (jetson.root / 'opt/hl-cluster/openpilot/old').write_text('old')
  (jetson.root / 'opt/jetlink' / OTHER).mkdir()
  (jetson.root / 'opt/jetlink/current').symlink_to(OTHER)
  assert update.status(jetson.files)['components'] is None and update.status(jetson.files)['server'] == OTHER
  result = go(jetson, bundle())
  assert set(result['restarted']) == {update.SSH, update.SERVER, update.CLUSTER}
  status = update.status(jetson.files)
  assert status['components'] == release.describe()[0]['components'] and status['blockers'] == ['unconfirmed'] and not status['drift']
  assert not (jetson.root / 'opt/hl-cluster/openpilot/old').exists() and (jetson.root / 'opt/hl-cluster/openpilot/one').exists()
  assert (jetson.root / 'opt/jetlink/current/bin/jetlink-server').stat().st_mode & 0o777 == 0o755
  # The way back is armed before the first real change, and the restart comes last.
  names = [' '.join(call) for call in jetson.calls]
  armed, restart = next(i for i, n in enumerate(names) if update.UNDO in n), next(i for i, n in enumerate(names) if 'systemctl restart' in n)
  assert names.index('systemctl enable ' + update.BOOT_UNDO) < armed < restart
  jetson.now += 30
  assert update.confirm(jetson.files, result['id']) == {'confirmed': True, 'waiting': []}
  assert update.status(jetson.files)['blockers'] == []
  assert (jetson.root / 'opt/jetlink' / OTHER).exists()  # The previous server stays for one more round.
  assert update.confirm(jetson.files, result['id'])['confirmed']  # The first answer was lost.


def finish(jetson, data):
  result = go(jetson, data)
  jetson.now += 30
  assert update.confirm(jetson.files, result['id'])['confirmed']
  return result


def test_second_update_restarts_only_what_changed(jetson, monkeypatch):
  finish(jetson, bundle())
  before = jetson.tree()
  assert finish(jetson, bundle(None))['restarted'] == [update.SSH]  # Identical. The login is still proven.
  assert jetson.tree() == before
  small(monkeypatch, 'two')
  assert set(finish(jetson, bundle(None))['restarted']) == {update.SSH, update.CLUSTER}
  assert (jetson.root / 'opt/hl-cluster/openpilot/two').exists() and not (jetson.root / 'opt/hl-cluster/openpilot/one').exists()
  monkeypatch.setattr(release, 'ENVIRONMENT', 'JETLINK_CACHE_DIR=/x\n')
  assert set(finish(jetson, bundle(None))['restarted']) == {update.SSH, update.SERVER}


@pytest.mark.parametrize('end', ['undo', 'recover'])
def test_everything_returns_without_a_confirmation(jetson, monkeypatch, end):
  finish(jetson, bundle())
  before = jetson.tree()
  small(monkeypatch, 'two')
  monkeypatch.setattr(release, 'ENVIRONMENT', 'JETLINK_CACHE_DIR=/x\n')
  monkeypatch.setattr(release, 'DISPLAY_RULE', 'changed\n')
  go(jetson, bundle(None))
  assert jetson.tree() != before
  assert getattr(update, end)(jetson.files)['restored']
  assert jetson.tree() == before
  assert update.undo(jetson.files) == {'restored': False}


class PowerCut(BaseException):
  pass


def test_a_power_cut_at_any_moment_is_repaired_at_the_next_boot(jetson, monkeypatch, tmp_path):
  """Stop after every single change to the disk, in the update and in the repair itself."""
  finish(jetson, bundle())
  small(monkeypatch, 'two')
  monkeypatch.setattr(release, 'ENVIRONMENT', 'JETLINK_CACHE_DIR=/x\n')
  monkeypatch.setattr(release, 'SERVER', {**release.SERVER, 'version': '0.11.0-next'})
  data = bundle()
  before, saved = jetson.tree(), tmp_path / 'saved'
  shutil.copytree(jetson.root, saved, symlinks=True)
  real = {name: getattr(update.os, name) for name in ('replace', 'rename')}
  left = [0]

  def cut(name):
    def call(*args):
      if left[0] == 0:
        raise PowerCut
      left[0] -= 1
      return real[name](*args)
    return call

  for name in real:
    monkeypatch.setattr(update.os, name, cut(name))

  def attempt(steps, action):
    left[0] = steps
    try:
      action()
      return True
    except PowerCut:
      return False
    finally:
      left[0] = 10 ** 9

  # A real power cut runs no "except" either.
  monkeypatch.setattr(update, 'recover', lambda files, real=update.recover: real(files) if left[0] > 0 else (_ for _ in ()).throw(PowerCut))
  steps, finished = 0, False
  while not finished:
    shutil.rmtree(jetson.root)
    shutil.copytree(saved, jetson.root, symlinks=True)
    finished = attempt(steps, lambda: go(jetson, data))
    marked = (jetson.root / update.UNCONFIRMED[1:]).exists()
    if marked:
      if steps % 3 == 0:  # The repair may lose power as well.
        attempt(2, lambda: update.recover(jetson.files))
      if (jetson.root / update.UNCONFIRMED[1:]).exists():
        update.recover(jetson.files)
    left_over = {name: value for name, value in jetson.tree().items() if not name.startswith(('opt/hl-jetson/incoming', 'opt/hl-jetson/trash'))}
    left_over = {name: value for name, value in left_over.items() if not name.rpartition('/')[2].startswith(('tmp', '.'))}
    assert left_over == before, f'after {steps} steps'
    steps += 1
  assert steps > 40
  # And the interrupted update can simply be repeated.
  finish(jetson, data)
  assert os.readlink(jetson.root / 'opt/jetlink/current') == '0.11.0-next'


def test_a_failing_step_restores_at_once(jetson, monkeypatch):
  finish(jetson, bundle())
  before = jetson.tree()
  small(monkeypatch, 'two')
  jetson.fail = 'restart'
  with pytest.raises(RuntimeError, match='on purpose'):
    go(jetson, bundle(None))
  jetson.fail = None
  after = {name: value for name, value in jetson.tree().items() if not name.startswith('opt/hl-jetson/incoming')}
  assert after == before and update.status(jetson.files)['blockers'] == []


def test_confirmation_needs_services_that_stay_up(jetson):
  result = go(jetson, bundle())
  since = jetson.now
  jetson.now += 30
  jetson.units[update.SERVER] = ('activating', since + 5)
  assert update.confirm(jetson.files, result['id']) == {'confirmed': False, 'waiting': [update.SERVER]}
  jetson.units[update.SERVER] = ('active', jetson.now - 2)  # Just started again.
  assert not update.confirm(jetson.files, result['id'])['confirmed']
  jetson.units[update.SERVER] = ('active', since - 50)  # Never restarted.
  assert not update.confirm(jetson.files, result['id'])['confirmed']
  with pytest.raises(ValueError, match='not waiting'):
    update.confirm(jetson.files, 'another')
  jetson.units[update.SERVER] = ('active', since + 5)
  assert update.confirm(jetson.files, result['id'])['confirmed']


@pytest.mark.parametrize('path,content,code', [
  ('etc/nv_tegra_release', '# R39 (release), REVISION: 2.1,', 'platform'), ('etc/carrot-jetlink-protected.json', '{}', 'protected'),
  ('opt/hl-jetson-usb/usbc_policy.py', 'x', 'policy'), ('opt/hl-jetson-usb/sshd_config', 'AllowUsers jetlink@192.168.60.1', 'wiring'),
  ('opt/hl-jetson-usb/comma-host-unconfirmed', 'x', 'wiring-unconfirmed'), ('opt/hl-jetson/unconfirmed', 'x', 'unconfirmed')])
def test_other_jetsons_are_left_alone(jetson, path, content, code):
  target = jetson.root / path
  target.parent.mkdir(exist_ok=True)
  target.write_text(content)
  before = jetson.tree()
  assert update.status(jetson.files)['blockers'] == [code]
  with pytest.raises(ValueError, match=code):
    go(jetson, bundle())
  assert jetson.tree() == before


def rewrite(data, change):
  """The same archive with other entries, for a sender that is not ours."""
  output = io.BytesIO()
  with tarfile.open(fileobj=io.BytesIO(data)) as source, tarfile.open(fileobj=output, mode='w') as target:
    for info, content in change([(m, source.extractfile(m).read()) for m in source.getmembers()]):
      info.size = len(content) if info.isfile() else 0
      target.addfile(info, io.BytesIO(content))
  return output.getvalue()


def named(name, content=b'x', kind=tarfile.REGTYPE, link=''):
  info = tarfile.TarInfo(name)
  info.type, info.linkname = kind, link
  return info, content


def edit_release(change):
  def apply(entries):
    value = json.loads(entries[0][1])
    change(value)
    return [(entries[0][0], json.dumps(value).encode()), *entries[1:]]
  return apply


@pytest.mark.parametrize('change', [
  lambda e: e[:-1], lambda e: e[1:], lambda e: [*e, named('extra')], lambda e: [*e, named('../../etc/passwd')], lambda e: [*e, e[-1]],
  lambda e: [*e[:-1], (e[-1][0], e[-1][1] + b'!')], lambda e: [*e[:-1], named(e[-1][0].name, b'', tarfile.SYMTYPE, '/etc/passwd')],
  edit_release(lambda r: r['files'].update({'/etc/passwd': [0o644, 'a' * 64]})),
  edit_release(lambda r: r['files'].update({'/opt/hl-jetson-usb/authorized_keys': [0o644, 'a' * 64]})),
  edit_release(lambda r: r['files'].update({'/opt/hl-jetson-usb/host_key': [0o644, 'a' * 64]})),
  edit_release(lambda r: r['files'].update({'/opt/hl-jetson-usb/sshd_config': [0o644, 'a' * 64]})),
  edit_release(lambda r: r['links'].update({'/opt/jetlink/current': '/tmp'})), edit_release(lambda r: r['trees'].update({'/etc': {}})),
  edit_release(lambda r: r['trees'].update({'/opt/jetlink/current': {}})), edit_release(lambda r: r.update(format=2)),
  edit_release(lambda r: r['trees']['/opt/hl-cluster'].update({'../../x': [0o644, 'a' * 64]})),
  edit_release(lambda r: r.update(size=1 << 60)), lambda e: [e[0], named('f/etc/shadow'), *e[1:]]])
def test_a_wrong_bundle_changes_nothing(jetson, change):
  finish(jetson, bundle())
  before = jetson.tree()
  with pytest.raises((ValueError, tarfile.TarError, KeyError)):
    go(jetson, rewrite(bundle(), change))
  after = {name: value for name, value in jetson.tree().items() if not name.startswith('opt/hl-jetson/incoming')}
  assert after == before and update.status(jetson.files)['blockers'] == []


def test_a_cut_off_bundle_changes_nothing(jetson):
  finish(jetson, bundle())
  data, before = bundle(), jetson.tree()
  for size in (0, 100, 5000, len(data) // 2, len(data) - 12000):
    with pytest.raises((ValueError, tarfile.TarError)):
      go(jetson, data[:size])
  assert {n: v for n, v in jetson.tree().items() if not n.startswith('opt/hl-jetson/incoming')} == before


def test_keys_and_settings_are_never_part_of_a_bundle():
  names = set(release.base_files())
  assert all(update.FILES.fullmatch(name) for name in names) and all(update.LINKS.fullmatch(name) for name in release.base_links())
  for private in ('host_key', 'authorized_keys', 'identity', 'sshd_config', 'recovery_keys', 'recovery_config', 'recovery.py', 'comma-host', 'acc-usb', 'usbc_policy.py'):
    assert '/opt/hl-jetson-usb/' + private not in names and not update.FILES.fullmatch('/opt/hl-jetson-usb/' + private)


def test_offline_install_equals_an_update(jetson, tmp_path):
  image = tmp_path / 'image'
  image.mkdir()
  data = bundle()
  update.install_offline(image, io.BytesIO(data))
  finish(jetson, data)
  shipped = {path.relative_to(image).as_posix() for path in image.rglob('*') if path.is_file() or path.is_symlink()}
  live = jetson.tree()
  for name in shipped - {'opt/hl-jetson/update.py'}:
    path = image / name
    assert live[name] == (os.readlink(path) if path.is_symlink() else (path.stat().st_mode & 0o777, path.read_bytes())), name
  assert (image / 'opt/hl-jetson/update.py').read_bytes() == Path(update.__file__).read_bytes()
  with pytest.raises(ValueError):
    update.install_offline(image, io.BytesIO(data))


# ---- The definition itself

def test_units_fit_the_wiring_tool(monkeypatch):
  """link_mode.py must recognize these units as if it had installed itself."""
  files = {path: data.decode() for path, (_, data) in release.base_files().items() if path.endswith(('.service', '.conf', '.env'))}
  server = files[update.SYSTEMD + link_mode.SERVER]
  command = link_mode.exec_start([server, files[update.SYSTEMD + 'jetlink-server.service.d/gpu.conf']])
  assert command.split()[0] == link_mode.BINARY and '--usb' in command
  final = link_mode.exec_start([server, files[link_mode.SERVER_DROP.as_posix()]])
  assert final == command + ' $HL_LISTEN'
  role = link_mode.exec_start([files[update.SYSTEMD + link_mode.ROLE], files[update.SYSTEMD + 'hl-usbc-role.service.d/acc.conf'], files[link_mode.ROLE_DROP.as_posix()]])
  assert role.endswith(' role /usr/bin/python3 -IB /opt/hl-cluster/tools/jetlink/jetson_v3/acc_role.py')
  assert 'After=local-fs.target nvpmodel.service hl-usbc-role.service' in server


def test_display_only_changes_matter_to_a_jetson_with_the_display():
  components = {'base': 'b', 'cluster': 'c', 'server': 's'}
  same = {'components': dict(components), 'server': release.SERVER['version'], 'drift': []}
  assert release.compare(same, components, True) == {'different': [], 'needed': False}
  cluster = {**same, 'components': {**components, 'cluster': 'x'}}
  assert release.compare(cluster, components, False)['needed'] is False and release.compare(cluster, components, True)['needed'] is True
  assert release.compare({**same, 'drift': ['/opt/x']}, components, False)['needed']
  old = release.compare({'components': None, 'server': release.SERVER['version'], 'drift': []}, components, False)
  assert old == {'different': ['base', 'cluster'], 'needed': True}
  assert 'server' in release.compare({'components': None, 'server': OTHER, 'drift': []}, components, False)['different']


# ---- The comma's side

class Remote:
  """Answers for ssh, and runs the real updater on the folder."""

  def __init__(self, jetson):
    self.jetson, self.logins, self.lost = jetson, 0, 0

  def connect(self, state):
    self.logins += 1
    if self.lost > 0:
      self.lost -= 1
      raise release.UpdateError('connection')
    return '192.168.60.2', ['ssh', 'x']

  def ask(self, command, *args, timeout=60, data=None):
    files = self.jetson.files
    try:
      if args[0] == 'status':
        return update.status(files)
      if args[0] == 'apply':
        return update.apply(files, data)
      return update.confirm(files, args[1])
    except ValueError as error:
      raise release.UpdateError('jetson', error) from None


def upgrade(jetson, remote, monkeypatch, tmp_path, **kw):
  monkeypatch.setattr(release, 'ask', remote.ask)
  monkeypatch.setattr(release, 'CACHE', tmp_path / 'cache')
  monkeypatch.setattr(release, 'fetch_server', lambda: 'new')
  stages = []

  def sleep(seconds):
    jetson.now += seconds

  result = release.upgrade(state=None, publish=lambda **v: stages.append(v.get('stage')), clock=lambda: jetson.now, sleep=sleep, connect=remote.connect,
                           **{'allowed': lambda: True, **kw})
  return result, stages


def test_the_whole_way_from_the_comma(jetson, monkeypatch, tmp_path):
  remote = Remote(jetson)
  remote.lost = 0
  result, stages = upgrade(jetson, remote, monkeypatch, tmp_path)
  assert stages == ['connect', 'prepare', 'send', 'confirm'] and update.SERVER in result['restarted']
  assert update.status(jetson.files)['blockers'] == [] and not list((tmp_path / 'cache').iterdir())


def test_a_lost_login_is_an_error_and_the_jetson_returns(jetson, monkeypatch, tmp_path):
  finish(jetson, bundle())
  before = jetson.tree()
  small(monkeypatch, 'two')
  remote = Remote(jetson)
  real = remote.connect
  remote.connect = lambda state: real(state) if remote.logins == 0 else (_ for _ in ()).throw(release.UpdateError('connection'))
  start = jetson.now
  with pytest.raises(release.UpdateError, match='unconfirmed'):
    upgrade(jetson, remote, monkeypatch, tmp_path)
  assert jetson.now - start < update.UNDO_AFTER  # It stops asking before the timer.
  assert update.undo(jetson.files)['restored'] and jetson.tree() == before


def test_not_while_driving(jetson, monkeypatch, tmp_path):
  before = jetson.tree()
  with pytest.raises(release.UpdateError, match='car'):
    upgrade(jetson, Remote(jetson), monkeypatch, tmp_path, allowed=lambda: False)
  assert jetson.tree() == before


def test_real_checkout_has_what_the_display_program_needs():
  names = set(release.cluster_files())
  for name in ('tools/jetlink/jetson_v3/cluster_host.py', 'tools/jetlink/jetson_v3/cluster_link.py', 'tools/jetlink/xorg_auth.py', 'tools/jetlink/usbc_host.py',
               'openpilot/selfdrive/carrot/cluster/cluster_layout3_draw.py', 'openpilot/selfdrive/navdy/ambient_scene.py', 'openpilot/common/params.py'):
    assert name in names
  assert not any(name.startswith(release.SKIP) or 'test_' in name.rpartition('/')[2] for name in names)
  assert not [name for name in names if name.endswith(('id_rsa', 'id_ed25519', '.key'))]


def test_disk_names_on_the_command_line():
  assert v3_usb.board_name('disk-0123abcd') == 'disk-0123abcd' and v3_usb.board_name('nx') == 'nx'
  for wrong in ('disk-xyz', 'disk-0123abcd/..', '../nx', 'disk-0123abcde'):
    with pytest.raises(Exception):  # noqa: B017 - argparse's own type
      v3_usb.board_name(wrong)


def test_login_tries_every_disk(tmp_path, monkeypatch):
  tried = []
  for name in ('nx', 'disk-00000001', 'disk-00000002'):
    folder = v3_usb.directory(tmp_path, name)
    key = manage_jetson.init_key(folder)
    host = manage_jetson.init_key(tmp_path / ('host-' + name))
    manage_jetson.private_json(folder / 'config.json', {'format': 1, 'board': name, 'user': 'jetlink', 'comma': manage_jetson.fingerprint(key), 'host': host,
                                                        'fingerprint': manage_jetson.fingerprint(host)})
    (folder / 'known_hosts').write_text(manage_jetson.ALIAS + ' ' + host + '\n')

  def locate(folder, user, usb, peers):
    tried.append(folder.name)
    if folder.name != 'disk-00000001':
      raise ConnectionError
    return 'host', ['ssh']

  monkeypatch.setattr(v3_usb, 'locate', locate)
  assert v3_usb.login(tmp_path, None, 'usb0', []) == ('host', ['ssh'])
  assert tried[0] == 'nx' and tried[-1] == 'disk-00000001'
  assert v3_usb.enrolled(tmp_path)


def test_types():
  assert isinstance(release.describe, types.FunctionType)
