"""The Jetson updater on a folder that stands for its disk. systemd itself is tested on a started image separately."""
import contextlib
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import types
import uuid

import pytest

from openpilot.selfdrive.modeld.jetlink import mobile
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
  monkeypatch.setattr(release, 'SERVER', {**release.SERVER, 'binary': hashlib.sha256(b'server new').hexdigest()})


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
    for name in ('PENDING', 'LOCK'):
      monkeypatch.setattr(update, name, run_dir / name.lower())
    self.run_dir, self.inactive, self.drills = run_dir, set(), True
    self.dead = False
    self.boots()
    monkeypatch.setattr(update, 'run', self.run)
    monkeypatch.setattr(update, 'ok', lambda *a: self.run(*a) is not None)
    monkeypatch.setattr(update.time, 'monotonic', lambda: self.now)
    monkeypatch.setattr(update.time, 'sleep', lambda _: None)

  def boots(self):
    path = self.root / 'proc/sys/kernel/random/boot_id'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f'{uuid.uuid4()}\n')

  def run(self, *args, timeout=None):
    self.calls.append(args)
    if self.fail and {self.fail} & set(args) or self.dead and args[:1] == ('systemctl',):
      raise RuntimeError('failed on purpose')
    if args[:2] == ('systemctl', 'show'):
      state, since = self.units.get(args[2], ('inactive' if args[2] in self.inactive else 'active', self.now - 20))
      return f'ActiveState={state}\nActiveEnterTimestampMonotonic={int(since * 1e6)}'
    if args[-1] == 'drill':
      return json.dumps(update.drill(self.files) if self.drills else {'restored': self.files.json(update.PREVIOUS + '/journal.json')['id']})
    return ''

  def due(self):
    """The command that is waiting for its two seconds: a restart of services, or of the Jetson."""
    return next(call[call.index('systemctl'):] for call in reversed(self.calls) if call[0] == 'systemd-run' and '--on-active=2' in call)

  def start(self, uptime=60):
    """The Jetson starts: /run is empty, the clock begins again and the early unit runs before the services."""
    for path in self.run_dir.iterdir():
      path.unlink()
    self.now = uptime
    self.boots()
    note = self.root / update.UNCONFIRMED[1:]
    return update.boot(self.files) if note.exists() else None

  def tree(self):
    """Everything that matters: contents, modes and links, without the updater's own notes."""
    found = {}
    for path in sorted(self.root.rglob('*')):
      name = path.relative_to(self.root).as_posix()
      own = ('run/', 'proc/', 'etc/systemd/system/hl-jetson-update-', *('opt/hl-jetson/' + part for part in ('previous', 'confirmed', 'drill', 'rescue.py')))
      if name.startswith(own):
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
  update.receive(jetson.files, io.BytesIO(data))
  return update.apply(jetson.files, waiting(jetson))


def waiting(jetson):
  return update.digest(jetson.root / update.INCOMING[1:] / 'release.json')


def finish(jetson, data):
  result = go(jetson, data)
  if result['reboot']:
    assert jetson.due() == ('systemctl', 'reboot') and jetson.start() == {'restored': False, 'trying': result['id']}
  else:
    jetson.now += 30
  assert update.confirm(jetson.files, result['id'])['confirmed']
  return result


def test_the_server_gets_its_clocks_with_a_power_mode():
  """Server 0.9 ends at once with --clocks alone, and there is no model then."""
  settings = dict(line.split('=', 1) for line in release.ENVIRONMENT.splitlines())
  assert settings['JETLINK_CLOCK_FLAGS'].split() == ['--clocks', 'on', '--power-mode', 'MAXN_SUPER']
  assert release.base_files()['/etc/jetlink/server.env'] == (0o644, release.ENVIRONMENT.encode())


def program(monkeypatch, tag=b'next'):
  """A change of a program that decides how the Jetson starts."""
  real = release.base_files
  path = update.WIRING + '/link_mode.py'
  monkeypatch.setattr(release, 'base_files', lambda: {**real(), path: (0o755, tag)})
  return path


def test_first_update_of_a_disk_from_before_this_existed(jetson):
  (jetson.root / 'opt/hl-cluster/openpilot').mkdir(parents=True)
  (jetson.root / 'opt/hl-cluster/openpilot/old').write_text('old')
  (jetson.root / 'opt/jetlink' / OTHER).mkdir()
  (jetson.root / 'opt/jetlink/current').symlink_to(OTHER)
  assert update.status(jetson.files)['components'] is None and update.status(jetson.files)['server'] == OTHER
  result = go(jetson, bundle())
  assert result['reboot'] and set(result['restarted']) == {update.SSH, update.ROLE, update.SERVER, update.CLUSTER}
  status = update.status(jetson.files)
  assert status['components'] == release.describe()[0]['components'] and status['blockers'] == ['unconfirmed'] and not status['drift']
  assert not (jetson.root / 'opt/hl-cluster/openpilot/old').exists() and (jetson.root / 'opt/hl-cluster/openpilot/one').exists()
  assert (jetson.root / 'opt/jetlink/current/bin/jetlink-server').stat().st_mode & 0o777 == 0o755
  # The way back is armed before the first real change, and the restart comes last.
  names = [' '.join(call) for call in jetson.calls]
  armed, restart = next(i for i, n in enumerate(names) if f'--unit {update.UNDO} ' in n), next(i for i, n in enumerate(names) if 'systemctl reboot' in n)
  tested = next(i for i, n in enumerate(names) if n.endswith('rescue.py drill'))
  assert names.index(f'systemctl enable {update.BOOT_UNDO} {update.TRIAL}.timer') < tested < armed < restart
  # The login before the restart proves nothing.
  assert update.confirm(jetson.files, result['id']) == {'confirmed': False, 'waiting': ['reboot']}
  assert jetson.start(60) == {'restored': False, 'trying': result['id']}
  assert update.confirm(jetson.files, result['id']) == {'confirmed': True, 'waiting': []}
  assert update.status(jetson.files)['blockers'] == []
  assert (jetson.root / 'opt/jetlink' / OTHER).exists()  # The previous server stays for one more round.
  assert update.confirm(jetson.files, result['id'])['confirmed']  # The first answer was lost.


def test_second_update_restarts_only_what_changed(jetson, monkeypatch):
  finish(jetson, bundle())
  before = jetson.tree()
  same = finish(jetson, bundle(None))
  assert same['restarted'] == [update.SSH] and not same['reboot']  # Identical. The login is still proven.
  assert jetson.tree() == before
  small(monkeypatch, 'two')
  result = finish(jetson, bundle(None))
  assert set(result['restarted']) == {update.SSH, update.CLUSTER} and not result['reboot']
  assert (jetson.root / 'opt/hl-cluster/openpilot/two').exists() and not (jetson.root / 'opt/hl-cluster/openpilot/one').exists()
  monkeypatch.setattr(release, 'ENVIRONMENT', 'JETLINK_CACHE_DIR=/x\n')
  result = finish(jetson, bundle(None))
  assert set(result['restarted']) == {update.SSH, update.SERVER} and not result['reboot']
  result = finish(jetson, bundle())  # The same server again, because the one on the disk was damaged.
  assert set(result['restarted']) == {update.SSH, update.SERVER} and not result['reboot']


@pytest.mark.parametrize('change', ['program', 'file mode', 'link', 'unit', 'removed', 'role'])
def test_what_acts_at_a_start_is_tried_with_a_start(jetson, monkeypatch, change):
  finish(jetson, bundle())
  real, links = release.base_files, release.base_links
  unit = update.SYSTEMD + update.SERVER
  if change == 'program':
    program(monkeypatch)
  elif change == 'file mode':
    (jetson.root / update.WIRING[1:] / 'network').chmod(0o644)
  elif change == 'link':
    (jetson.root / (update.SYSTEMD + 'multi-user.target.wants/' + update.ROLE)[1:]).unlink()
  elif change == 'unit':
    monkeypatch.setattr(release, 'base_files', lambda: {**real(), unit: (0o644, b'[Service]\n')})
  elif change == 'removed':
    monkeypatch.setattr(release, 'base_files', lambda: {k: v for k, v in real().items() if k != update.SYSTEMD + 'jetlink-server.service.d/gpu.conf'})
  else:
    cluster = release.cluster_files()
    monkeypatch.setattr(release, 'cluster_files', lambda root=None: {**cluster, 'tools/jetlink/usbc_host.py': (0o644, b'role 2')})
  jetson.inactive = {update.CLUSTER}
  result = finish(jetson, bundle(None))
  assert result['reboot'] and set(result['restarted']) == {update.SSH, update.ROLE, update.SERVER}  # Without a display the display program is off.
  assert update.status(jetson.files)['drift'] == [] and release.base_links() == links()


def test_a_trial_start_happens_once(jetson, monkeypatch):
  finish(jetson, bundle())
  before = jetson.tree()
  path = program(monkeypatch)
  small(monkeypatch, 'two')
  for times in (1, 2):
    result = go(jetson, bundle(None))
    assert jetson.start() == {'restored': False, 'trying': result['id']} and (jetson.root / path[1:]).read_bytes() == b'next'
    if times == 1:  # The car went off before the comma could confirm.
      assert jetson.start()['restored']
    else:  # The comma never came. The timer of this start gives up, and the programs of the old version need a start as well.
      jetson.now = update.TRIAL_AFTER + 1
      with pytest.raises(ValueError, match='Too late'):
        update.confirm(jetson.files, result['id'])
      jetson.calls.clear()
      new = jetson.tree()
      assert update.again(jetson.files) == {'restored': False, 'reboot': True} and jetson.calls == [('systemctl', 'reboot')] and jetson.tree() == new
      assert jetson.start()['restored']  # Early, before the programs run.
    assert jetson.tree() == before and update.status(jetson.files)['blockers'] == [] and jetson.start() is None
    with pytest.raises(ValueError, match='not waiting'):
      update.confirm(jetson.files, result['id'])


def test_the_way_back_is_its_own_program(jetson, monkeypatch):
  finish(jetson, bundle())
  real = release.base_files
  monkeypatch.setattr(release, 'base_files', lambda: {**real(), update.AGENT: (0o755, b'broken')})
  go(jetson, bundle(None))
  assert (jetson.root / update.AGENT[1:]).read_bytes() == b'broken' and (jetson.root / update.RESCUE[1:]).read_bytes() == Path(update.__file__).read_bytes()
  for unit in (update.boot_undo(), *update.trial_units().values()):
    assert update.AGENT not in unit
  assert f'{update.RESCUE} boot' in update.boot_undo() and f'{update.RESCUE} again' in update.trial_units()[update.SYSTEMD + update.TRIAL + '.service']
  assert any(update.RESCUE in call for call in jetson.calls if update.UNDO in call)
  assert not update.FILES.fullmatch(update.RESCUE)
  update.undo(jetson.files)
  assert (jetson.root / update.AGENT[1:]).read_bytes() == Path(update.__file__).read_bytes()  # The old updater returns as well.


@pytest.mark.parametrize('part', ['restore', 'boot', 'link', 'mode', 'marker'])
def test_a_way_back_that_does_not_work_stops_the_update(jetson, monkeypatch, part):
  """The rescue program comes with the update, so its own mistakes must show before anything changes."""
  finish(jetson, bundle())
  before = jetson.tree()
  program(monkeypatch)
  small(monkeypatch, 'two')
  broken = lambda *_: (_ for _ in ()).throw(ValueError('broken'))  # noqa: E731
  with monkeypatch.context() as patch:
    patch.setattr(update, 'drill', lambda files, real=update.drill: damaged(files, real))

    def damaged(files, real):
      with monkeypatch.context() as inner:
        if part in ('restore', 'boot', 'marker'):
          inner.setattr(update, part, {'restore': broken, 'boot': lambda files: {'restored': False}, 'marker': lambda files: None}[part])
        elif part == 'link':
          inner.setattr(update.Files, 'link', lambda *_: None)
        else:
          inner.setattr(update.Files, 'put', lambda self, path, data, mode=0o644, real=update.Files.put: real(self, path, data))
        return real(files)

    with pytest.raises((ValueError, OSError)):
      go(jetson, bundle(None))
  assert {n: v for n, v in jetson.tree().items() if not n.startswith('opt/hl-jetson/incoming')} == before
  assert update.marker(jetson.files) is None and update.status(jetson.files)['blockers'] == []
  assert finish(jetson, bundle(None))['reboot'] and not (jetson.root / update.DRILL[1:]).exists()


def test_a_first_update_can_go_back_too(jetson, monkeypatch):
  """Nothing of ours was there before: the way back removes the files."""
  before = jetson.tree()
  go(jetson, bundle())
  assert jetson.start()['trying'] and jetson.start()['restored'] and jetson.tree() == before


def test_the_last_word_before_anything_changes(jetson, monkeypatch):
  finish(jetson, bundle())
  before = jetson.tree()
  small(monkeypatch, 'two')
  update.receive(jetson.files, io.BytesIO(bundle(None)))
  asked = []

  def no():
    asked.append([call[-1] for call in jetson.calls if call[-1] == 'drill'])
    return False

  jetson.calls.clear()
  with pytest.raises(ValueError, match='Not wanted'):
    update.apply(jetson.files, waiting(jetson), no)
  assert asked == [['drill']] and {n: v for n, v in jetson.tree().items() if not n.startswith('opt/hl-jetson/incoming')} == before
  assert update.marker(jetson.files) is None and not [call for call in jetson.calls if call[0] == 'systemd-run']
  # The disk filled up since the bundle arrived.
  with monkeypatch.context() as patch:
    patch.setattr(update.shutil, 'disk_usage', lambda _: types.SimpleNamespace(free=1 << 20, total=1 << 40))
    with pytest.raises(ValueError, match='space'):
      update.apply(jetson.files, waiting(jetson))
  # It fills up while everything is prepared.
  full = []
  with monkeypatch.context() as patch:
    patch.setattr(update.shutil, 'disk_usage', lambda _: types.SimpleNamespace(free=1 << (20 if full else 30), total=1 << 40))
    with pytest.raises(ValueError, match='space'):
      update.apply(jetson.files, waiting(jetson), lambda: not full.append(1))
  assert full and {n: v for n, v in jetson.tree().items() if not n.startswith('opt/hl-jetson/incoming')} == before
  assert not [call for call in jetson.calls if call[0] == 'systemd-run']
  monkeypatch.setattr(update, 'drill', lambda files: {})  # A program that does nothing and says that all is well.
  with pytest.raises(ValueError, match='way back'):
    update.apply(jetson.files, waiting(jetson))
  assert update.marker(jetson.files) is None


def test_what_arrived_is_checked_again_when_it_is_placed(jetson, monkeypatch):
  finish(jetson, bundle())
  before = jetson.tree()
  role = 't0/tools/jetlink/usbc_host.py'
  for damage in (lambda path: path.write_bytes(b'!'), lambda path: path.chmod(0o600), lambda path: path.unlink()):
    update.receive(jetson.files, io.BytesIO(bundle(None)))
    damage(jetson.root / update.INCOMING[1:] / role)
    with pytest.raises((ValueError, OSError)):
      update.apply(jetson.files, waiting(jetson))
  update.receive(jetson.files, io.BytesIO(bundle(None)))
  mine = waiting(jetson)
  small(monkeypatch, 'two')  # Someone else sends another one in between.
  update.receive(jetson.files, io.BytesIO(bundle(None)))
  with pytest.raises(ValueError, match='Another bundle'):
    update.apply(jetson.files, mine)
  update.discard(jetson.files)
  with pytest.raises(ValueError, match='Another bundle'):
    update.apply(jetson.files, mine)
  assert jetson.tree() == before and update.status(jetson.files)['blockers'] == []


@pytest.mark.parametrize('end', ['undo', 'boot'])
def test_everything_returns_without_a_confirmation(jetson, monkeypatch, end):
  finish(jetson, bundle())
  before = jetson.tree()
  small(monkeypatch, 'two')
  monkeypatch.setattr(release, 'ENVIRONMENT', 'JETLINK_CACHE_DIR=/x\n')
  monkeypatch.setattr(release, 'DISPLAY_RULE', 'changed\n')
  assert not go(jetson, bundle(None))['reboot']
  assert jetson.tree() != before
  jetson.calls.clear()
  assert getattr(update, end)(jetson.files)['restored']
  assert jetson.tree() == before
  if end == 'undo':  # The services restart with the old files before the note disappears.
    assert jetson.calls == [('systemctl', 'daemon-reload'), ('systemctl', 'restart', update.CLUSTER, update.SSH, update.SERVER)]
  assert update.undo(jetson.files) == {'restored': False} and update.boot(jetson.files) == {'restored': False}


def test_a_failing_way_back_is_repeated_at_the_next_start(jetson, monkeypatch):
  finish(jetson, bundle())
  before = jetson.tree()
  small(monkeypatch, 'two')
  result = go(jetson, bundle(None))
  jetson.fail = 'restart'
  with pytest.raises(RuntimeError, match='on purpose'):
    update.undo(jetson.files)
  assert jetson.calls[-1] == ('systemctl', 'reboot') and update.status(jetson.files)['blockers'] == ['unconfirmed']
  # A refused restart is forced, and the unit runs the way back again.
  jetson.dead = True
  with pytest.raises(RuntimeError, match='on purpose'):
    update.undo(jetson.files)
  jetson.dead = False
  assert jetson.calls[-1] == ('systemctl', 'reboot', '--force') and update.marker(jetson.files)
  assert all('Restart=on-failure' in text for text in (update.trial_units()[update.SYSTEMD + update.TRIAL + '.service'], str(jetson.calls)))
  jetson.fail = None
  assert jetson.start()['restored'] and jetson.tree() == before
  with pytest.raises(ValueError, match='not waiting'):
    update.confirm(jetson.files, result['id'])


@pytest.mark.parametrize('failure', ['write', 'daemon-reload', 'note', 'placed', 'services'])
def test_a_failing_repair_at_a_start_goes_on(jetson, monkeypatch, failure):
  finish(jetson, bundle())
  before = jetson.tree()
  if failure != 'services':
    program(monkeypatch)
  small(monkeypatch, 'two')
  real = update.Files.put
  if failure == 'placed':  # The power went after the new files were there and before the trial was allowed.
    jetson.drills = False
    with monkeypatch.context() as patch:
      patch.setattr(update, 'ok', lambda *args: (_ for _ in ()).throw(PowerCut) if args[0] == 'systemd-tmpfiles' else True)
      patch.setattr(update, 'recover', lambda *_: (_ for _ in ()).throw(PowerCut))
      with pytest.raises(PowerCut):
        go(jetson, bundle(None))
    assert update.marker(jetson.files) == {**update.marker(jetson.files), 'start': False, 'tried': ''}
  else:
    go(jetson, bundle(None))
  if failure == 'note':  # The trial cannot be noted, so there is none.
    results = iter([OSError('no space')])

    def put(self, *args, **kw):
      if error := next(results, None):
        raise error
      real(self, *args, **kw)

    monkeypatch.setattr(update.Files, 'put', put)
    assert jetson.start()['restored'] and jetson.tree() == before
    return
  if failure in ('write', 'daemon-reload'):
    jetson.start()
  if failure in ('write', 'placed', 'services'):
    def refuse(self, path, *args, **kw):
      if path == update.STATE:
        raise OSError('no space')
      real(self, path, *args, **kw)

    monkeypatch.setattr(update.Files, 'put', refuse)
  else:
    jetson.fail = 'daemon-reload'
  for _ in range(2):  # The timer of each such start asks for the next one.
    with pytest.raises((OSError, RuntimeError)):
      jetson.start()
    assert update.marker(jetson.files) and not update.marker(jetson.files)['start']
    jetson.calls.clear()
    assert update.again(jetson.files) == {'restored': False, 'reboot': True} and jetson.calls == [('systemctl', 'reboot')]
  jetson.fail = None
  monkeypatch.setattr(update.Files, 'put', real)
  assert jetson.start()['restored'] and jetson.start() is None
  assert {name: value for name, value in jetson.tree().items() if not name.startswith('opt/hl-jetson/incoming')} == before


def test_every_file_is_proven_by_something():
  """A new file in a bundle needs a start or the restart of a service. Only these two need neither."""
  base = {'components': {}, 'server_version': release.SERVER['version']}
  for path in {**release.base_files(), **release.base_links()}:
    assert update.STARTS.fullmatch(path) or update.changed({path}, base) or path in (update.AGENT, '/etc/udev/rules.d/73-hl-cluster.rules'), path


def test_a_later_start_is_never_confirmed(jetson, monkeypatch):
  """The Jetson started once more before anybody confirmed, and the way back could not write. Then everything works again."""
  finish(jetson, bundle())
  before = jetson.tree()
  program(monkeypatch)
  result = go(jetson, bundle(None))
  assert jetson.start()['trying'] == result['id']
  with monkeypatch.context() as patch:
    patch.setattr(update.Files, 'put', lambda *_, **kw: (_ for _ in ()).throw(OSError('no space')))
    with pytest.raises(OSError, match='space'):
      jetson.start()
  assert update.marker(jetson.files)['start'] and update.marker(jetson.files)['tried']
  with pytest.raises(ValueError, match='trial is over'):
    update.confirm(jetson.files, result['id'])
  assert update.again(jetson.files)['reboot'] and jetson.start()['restored'] and jetson.tree() == before


@pytest.mark.parametrize('damage', [b'', b'{', b'[]', b'{"id": "x"}', b'{"since": 1}', b'\xff\xfe'])
def test_damaged_notes_still_lead_back(jetson, monkeypatch, damage):
  finish(jetson, bundle())
  before = jetson.tree()
  small(monkeypatch, 'two')
  result = go(jetson, bundle(None))
  update.PENDING.write_bytes(damage)
  with pytest.raises(ValueError, match='not waiting'):
    update.confirm(jetson.files, result['id'])
  (jetson.root / update.UNCONFIRMED[1:]).write_bytes(damage)
  with pytest.raises(ValueError, match='not waiting'):
    update.confirm(jetson.files, '')
  jetson.calls.clear()
  assert update.undo(jetson.files)['restored'] and jetson.tree() == before
  assert {update.SSH, update.SERVER} <= set(jetson.calls[-1])


class PowerCut(BaseException):
  pass


@pytest.mark.parametrize('start', [False, True])
def test_a_power_cut_at_any_moment_is_repaired_at_the_next_boot(jetson, monkeypatch, tmp_path, start):
  """Stop after every single change to the disk: in the update, in the repair, in the trial and in the confirmation.
  Afterwards the Jetson starts as often as it takes. It must end with all old or all confirmed new files."""
  finish(jetson, bundle())
  jetson.drills = False  # A program of its own on a copy: it can only leave its folder behind.
  small(monkeypatch, 'two')
  monkeypatch.setattr(release, 'ENVIRONMENT', 'JETLINK_CACHE_DIR=/x\n')
  monkeypatch.setattr(release, 'SERVER', {**release.SERVER, 'version': '0.11.0-next'})
  if start:
    program(monkeypatch)
  data = bundle()
  before, saved = jetson.tree(), tmp_path / 'saved'
  shutil.copytree(jetson.root, saved, symlinks=True)
  finish(jetson, data)
  after = jetson.tree()
  real = {name: getattr(update.os, name) for name in ('replace', 'rename', 'unlink')}
  left = [10 ** 9]

  def cut(name):
    def call(*args, **kw):
      if left[0] <= 0:
        raise PowerCut
      left[0] -= 1
      return real[name](*args, **kw)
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
  monkeypatch.setattr(update, 'recover', lambda files, *args, real=update.recover: real(files, *args) if left[0] > 0 else (_ for _ in ()).throw(PowerCut))

  def everything():
    result = go(jetson, data)
    if start:
      jetson.start()
    jetson.now += 30
    assert update.confirm(jetson.files, result['id'])['confirmed']

  def clean():
    tree = {name: value for name, value in jetson.tree().items() if not name.startswith(('opt/hl-jetson/incoming', 'opt/hl-jetson/trash'))}
    return {name: value for name, value in tree.items() if not name.rpartition('/')[2].startswith(('tmp', '.'))}

  steps, finished, ends = 0, False, []
  while not finished:
    shutil.rmtree(jetson.root)
    shutil.copytree(saved, jetson.root, symlinks=True)
    jetson.now = 1000.
    finished = attempt(steps, everything)
    for again in range(6):
      if steps % 3 == 0:  # The next starts may lose power as well.
        attempt(2 + again, jetson.start)
      elif jetson.start() is None:
        break
    jetson.start()
    jetson.start()
    assert update.marker(jetson.files) is None
    ends.append('new' if clean() == after else 'old')
    assert clean() == (after if ends[-1] == 'new' else before), f'after {steps} steps'
    steps += 1
  assert steps > 40 and ends[-1] == 'new' and ends.count('old') > 40
  assert ends == sorted(ends, reverse=True)  # Old up to the confirmation, new from there on.
  # And the interrupted update can simply be repeated.
  shutil.rmtree(jetson.root)
  shutil.copytree(saved, jetson.root, symlinks=True)
  attempt(35, everything)
  jetson.start()
  jetson.start()
  finish(jetson, data)
  assert os.readlink(jetson.root / 'opt/jetlink/current') == '0.11.0-next'


def test_a_half_way_back_is_never_tried(jetson, monkeypatch):
  """The new version fails, the next start restores, and the power goes in the middle: the start after it may not run mixed files."""
  finish(jetson, bundle())
  before = jetson.tree()
  program(monkeypatch)
  small(monkeypatch, 'two')
  go(jetson, bundle(None))
  # The restart hangs. Forcing it still gives the new version its one start.
  assert update.undo(jetson.files)['reboot'] and jetson.calls[-1] == ('systemctl', 'reboot', '--force')
  assert jetson.start()['trying']
  real = update.Files.link
  monkeypatch.setattr(update.Files, 'link', lambda *_: (_ for _ in ()).throw(PowerCut))
  with pytest.raises(PowerCut):
    jetson.start()
  monkeypatch.setattr(update.Files, 'link', real)
  assert jetson.start()['restored'] and jetson.tree() == before


@pytest.mark.parametrize('step', ['restart', 'reboot', 'daemon-reload', 'drill'])
def test_a_failing_step_restores_at_once(jetson, monkeypatch, step):
  finish(jetson, bundle())
  before = jetson.tree()
  small(monkeypatch, 'two')
  if step == 'reboot':
    program(monkeypatch)
  jetson.fail = step
  with pytest.raises(RuntimeError, match='on purpose'):
    go(jetson, bundle(None))
  jetson.fail = None
  after = {name: value for name, value in jetson.tree().items() if not name.startswith('opt/hl-jetson/incoming')}
  assert after == before and update.status(jetson.files)['blockers'] == []


def test_confirmation_needs_services_that_stay_up(jetson, monkeypatch):
  finish(jetson, bundle())
  monkeypatch.setattr(release, 'ENVIRONMENT', 'JETLINK_CACHE_DIR=/x\n')
  result = go(jetson, bundle(None))
  since = jetson.now
  jetson.now += 30
  jetson.units[update.SERVER] = ('activating', since + 5)
  assert update.confirm(jetson.files, result['id']) == {'confirmed': False, 'waiting': [update.SERVER]}
  jetson.units[update.SERVER] = ('active', jetson.now - 12)  # It loads TensorRT for a while before it can fail.
  assert not update.confirm(jetson.files, result['id'])['confirmed']
  jetson.units[update.SERVER] = ('active', since - 50)  # Never restarted.
  assert not update.confirm(jetson.files, result['id'])['confirmed']
  with pytest.raises(ValueError, match='not waiting'):
    update.confirm(jetson.files, 'another')
  jetson.units[update.SERVER] = ('active', since + 5)
  (jetson.root / update.COMMA_HOST[1:]).write_text('')  # The comma is the USB host: it needs the listener.
  assert update.confirm(jetson.files, result['id']) == {'confirmed': False, 'waiting': ['listener']}
  assert update.LISTEN == (link_mode.ADDRESS, int(link_mode.PORT)) == ('192.168.55.1', mobile.PORT)  # Where the comma looks.
  port, table = f'0137A8C0:{mobile.PORT:04X}', 'sl local rem st\n 0: {} 00000000:0000 {} 0\n'
  (jetson.root / 'proc/net').mkdir(exist_ok=True)
  for sockets in (table.format('0137A8C0:0016', '0A'), table.format(port, '01'), table.format(f'0100007F:{mobile.PORT:04X}', '0A'),
                  table.format('0137A8C0:15E0', '0A'), 'sl\n'):
    (jetson.root / 'proc/net/tcp').write_text(sockets)
    assert update.confirm(jetson.files, result['id'])['waiting'] == ['listener']
  (jetson.root / 'proc/net/tcp').write_text(table.format(port, '0A'))
  jetson.now = since + update.UNDO_AFTER
  with pytest.raises(ValueError, match='Too late'):
    update.confirm(jetson.files, result['id'])
  jetson.now -= 1
  shown = update.shown
  with monkeypatch.context() as patch:  # The questions take so long that the time ends meanwhile.
    patch.setattr(update, 'shown', lambda *a: (setattr(jetson, 'now', jetson.now + 1), shown(*a))[1])
    with pytest.raises(ValueError, match='Too late'):
      update.confirm(jetson.files, result['id'])
  jetson.now = since + update.UNDO_AFTER - 1
  assert update.confirm(jetson.files, result['id'])['confirmed']


def test_the_time_counts_from_the_timer(jetson, monkeypatch):
  finish(jetson, bundle())
  small(monkeypatch, 'two')
  place, begin = update.place, jetson.now
  monkeypatch.setattr(update, 'place', lambda *a: (place(*a), setattr(jetson, 'now', jetson.now + 36)))
  result = go(jetson, bundle(None))
  jetson.now = begin + update.UNDO_AFTER - 1
  assert update.pending()[1] == begin + update.UNDO_AFTER and update.confirm(jetson.files, result['id'])['confirmed']


def test_a_lost_connection_while_applying_leaves_no_note_without_a_timer(jetson, monkeypatch):
  finish(jetson, bundle())
  small(monkeypatch, 'two')
  real, order = update.Files.put, []
  monkeypatch.setattr(update.Files, 'put', lambda self, path, *a, **kw: (self is jetson.files and order.append(path), real(self, path, *a, **kw))[1])
  monkeypatch.setattr(update, 'later', lambda seconds, *c, unit=None: order.append(unit))
  go(jetson, bundle(None))
  assert order.index(update.UNDO) < order.index(update.UNCONFIRMED)
  assert order.index(update.PREVIOUS + '/journal.json') < order.index(update.UNDO)


def test_a_server_that_was_off_has_to_run_afterwards(jetson, monkeypatch):
  finish(jetson, bundle())
  monkeypatch.setattr(release, 'ENVIRONMENT', 'JETLINK_CACHE_DIR=/x\n')
  jetson.inactive = {update.SERVER, update.CLUSTER}
  result = go(jetson, bundle(None))
  jetson.now += 30
  assert update.confirm(jetson.files, result['id']) == {'confirmed': False, 'waiting': [update.SERVER]}


def test_an_old_confirmation_does_not_count_after_the_way_back(jetson, monkeypatch):
  first = finish(jetson, bundle())
  jetson.start()
  assert update.confirm(jetson.files, first['id'])['confirmed']  # Also after a start.
  small(monkeypatch, 'two')
  second = go(jetson, bundle(None))
  jetson.now += 30
  remove = update.Files.remove
  with monkeypatch.context() as patch:  # The power goes right before the note disappears: this is not a confirmation yet.
    patch.setattr(update.Files, 'remove', lambda self, path: (_ for _ in ()).throw(PowerCut) if path == update.UNCONFIRMED else remove(self, path))
    with pytest.raises(PowerCut):
      update.confirm(jetson.files, second['id'])
  assert jetson.start()['restored']
  for old in (first, second):
    with pytest.raises(ValueError, match='not waiting'):
      update.confirm(jetson.files, old['id'])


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
  edit_release(lambda r: r['files'].update({'/opt/hl-jetson/rescue.py': [0o755, 'a' * 64]})),
  edit_release(lambda r: r['files'].pop('/opt/hl-jetson/update.py')), edit_release(lambda r: r['links'].pop('/opt/jetlink/current')),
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
  for private in ('host_key', 'authorized_keys', 'identity', 'sshd_config', 'recovery_keys', 'recovery_config', 'recovery.py', 'comma-host', 'acc-usb',
                  'usbc_policy.py'):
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
  assert 'emc3d_ratio' not in command
  final = link_mode.exec_start([server, files[link_mode.SERVER_DROP.as_posix()]])
  assert final == command + ' $HL_LISTEN'
  role = link_mode.exec_start([files[update.SYSTEMD + link_mode.ROLE], files[update.SYSTEMD + 'hl-usbc-role.service.d/acc.conf'],
                               files[link_mode.ROLE_DROP.as_posix()]])
  assert role.endswith(' role /usr/bin/python3 -IB /opt/hl-cluster/tools/jetlink/jetson_v3/acc_role.py')
  assert 'After=local-fs.target nvpmodel.service hl-usbc-role.service' in server


def before_the_server():
  """Its shell commands, as systemd gives them to the shell."""
  unit = release.base_files()[update.SYSTEMD + 'jetlink-server.service.d/gpu.conf'][1].decode().replace('\\\n', '')
  steps = [line for line in unit.splitlines() if line.startswith('ExecStartPre=')]
  assert len(steps) == 3 and '/dev/nvgpu/igpu0/ctrl' in steps[0]  # its driver comes first
  assert all(step.startswith("ExecStartPre=-/bin/sh -c '") for step in steps[1:])  # and it starts whatever comes of the others
  return [step.removeprefix("ExecStartPre=-/bin/sh -c '").removesuffix("'").replace('$$', '$').replace('%%', '%') for step in steps[1:]]


def test_the_memory_keeps_its_clock_with_the_gpu_and_nothing_is_missed_where_there_is_none(tmp_path):
  _, command = before_the_server()
  assert '/sys/devices/platform/*/*.gpu/emc3d_ratio' in command
  command = command.replace('/sys/', f'{tmp_path}/')
  assert subprocess.run(['/bin/sh', '-c', command]).returncode == 0 and not list(tmp_path.iterdir())
  ratio = tmp_path / 'devices/platform/bus@0/17000000.gpu/emc3d_ratio'
  ratio.parent.mkdir(parents=True)
  ratio.write_text('500\n')
  assert subprocess.run(['/bin/sh', '-c', command]).returncode == 0 and ratio.read_text() == '600\n'


NANO_SUPER = ((0, '15W'), (1, '25W'), (2, 'MAXN_SUPER'), (3, '7W'))


@pytest.mark.parametrize('modes,now,limit,keep,asked', [
  (NANO_SUPER, '0001', 918000000, False, '-m 2'),  # as an Orin Nano Super comes
  (NANO_SUPER, '0002', 1020000000, False, None),   # every start after that
  (NANO_SUPER, '0002', 918000000, False, '-m 2'),  # the mode is right, and something else has lowered the clock
  (NANO_SUPER, None, 918000000, False, '-m 2'),    # not a word on which it is
  (NANO_SUPER, '0001', 918000000, True, None),     # its owner wants it so
  (((0, 'MAXN'), (1, '10W'), (2, '15W')), '0002', 612000000, False, '-m 0'),   # an Orin NX before "Super"
  (((0, 'MAXN_SUPER'), (1, '10W'), (4, '40W')), '0004', 1020000000, False, '-m 0'),
  (((0, 'MAXN_SUPER'), (1, 'MAXN'), (2, '15W')), '0002', 612000000, False, '-m 0'),  # whichever comes first
  (((0, 'MAXN'), (1, 'MAXN_SUPER'), (2, '15W')), '0002', 612000000, False, '-m 1'),
  (((0, '15W'), (1, '7W')), '0001', 612000000, False, None),  # an Orin Nano before "Super" has no such mode
])
def test_the_jetson_is_put_in_its_fastest_mode(tmp_path, modes, now, limit, keep, asked):
  command, _ = before_the_server()
  for name in ('etc/jetlink', 'var/lib/nvpmodel', 'sys/class/devfreq/17000000.gpu', 'usr/sbin'):
    (tmp_path / name).mkdir(parents=True)
  (tmp_path / 'etc/nvpmodel.conf').write_text('# < POWER_MODEL ID=9 NAME=MAXN >\n< PARAM TYPE=FILE NAME=CPU_ONLINE >\n' + ''.join(
    f'< POWER_MODEL ID={number} NAME={name} >\nCPU_ONLINE CORE_0 1\n' for number, name in modes) + '< PM_CONFIG DEFAULT=1 >\n')
  if now is not None:
    (tmp_path / 'var/lib/nvpmodel/status').write_text(f'pmode:{now}\n')
  if keep:
    (tmp_path / 'etc/jetlink/keep-power-mode').touch()
  gpu = tmp_path / 'sys/class/devfreq/17000000.gpu'
  (gpu / 'available_frequencies').write_text('306000000 612000000 918000000 1020000000\n')
  (gpu / 'max_freq').write_text(f'{limit}\n')
  tool = tmp_path / 'usr/sbin/nvpmodel'
  tool.write_text(f'#!/bin/sh\necho "$@" >> {tmp_path}/asked\nread answer && echo "$answer" >> {tmp_path}/asked\nexit 0\n')
  timeout = tmp_path / 'usr/sbin/timeout'  # a Mac has none
  timeout.write_text('#!/bin/sh\nshift\nexec "$@"\n')
  tool.chmod(0o755)
  timeout.chmod(0o755)
  for place in ('/etc/', '/var/', '/sys/', '/usr/sbin/'):
    command = command.replace(place, f'{tmp_path}{place}')
  env = {'PATH': f'{tmp_path}/usr/sbin:/usr/bin:/bin', 'mode': '1', 'id': '1'}  # nothing of these is meant for it
  assert subprocess.run(['/bin/sh', '-c', command], env=env, input=b'YES\n').returncode == 0
  called = tmp_path / 'asked'
  assert (called.read_text() if called.exists() else None) == (asked and asked + '\n')  # and no restart is agreed to


def test_display_only_changes_matter_to_a_jetson_with_the_display():
  components = {'base': 'b', 'cluster': 'c', 'server': 's'}
  right = {'server': release.SERVER['version'], 'server_sha': release.SERVER['binary']}
  same = {'components': dict(components), **right, 'drift': [], 'blockers': []}
  assert release.compare(same, components, True) == {'different': [], 'needed': False}
  cluster = {**same, 'components': {**components, 'cluster': 'x'}}
  assert release.compare(cluster, components, False)['needed'] is False and release.compare(cluster, components, True)['needed'] is True
  assert release.compare({**same, 'drift': ['/opt/x']}, components, False) == {'different': ['base'], 'needed': True}
  assert release.compare({'components': None, **right, 'drift': []}, components, False) == {'different': ['base', 'cluster'], 'needed': True}
  for wrong in ({'server': OTHER}, {'server_sha': 'x'}, {'server_sha': None}):
    assert release.compare({**same, **wrong}, components, False) == {'different': ['server'], 'needed': True}
  assert release.compare({**same, 'server': OTHER, 'blockers': ['policy']}, components, False)['needed'] is False


def test_the_server_program_is_the_one_in_the_package():
  archive = os.environ.get('HL_JETLINK_SERVER')
  if not archive:
    pytest.skip('Needs the package: HL_JETLINK_SERVER')
  assert hashlib.sha256(release.server_files(archive)['bin/jetlink-server'][1]).hexdigest() == release.SERVER['binary']


# ---- The comma's side

class Remote:
  """Answers for ssh, and runs the real updater on the folder."""

  def __init__(self, jetson):
    self.jetson, self.logins, self.lost, self.asked, self.starts, self.up = jetson, 0, 0, [], [], 30

  def connect(self, state):
    self.logins += 1
    if self.lost > 0:
      self.lost -= 1
      raise release.UpdateError('connection')
    return '192.168.60.2', ['ssh', 'x']

  def ask(self, command, *args, timeout=60, data=None, permission=lambda: None):
    files = self.jetson.files
    self.asked.append(args[0])
    try:
      if args[0] == 'status':
        return update.status(files)
      if args[0] == 'stage':
        update.receive(files, data)
        return {'staged': waiting(self.jetson)}
      if args[0] == 'discard':
        return update.discard(files)
      if args[0] == 'apply':
        reason = []
        try:
          result = update.apply(files, args[1], lambda: not reason.append(permission()) and reason[-1] is None)
        except ValueError:
          if reason and reason[-1]:
            raise release.UpdateError(reason[-1]) from None
          raise
        self.starts = [result['reboot']]
        return result
      if self.starts == [True]:
        self.starts = []
        answer = update.confirm(files, args[1])  # The Jetson has not gone down yet.
        self.jetson.start(self.up)
        return answer
      return update.confirm(files, args[1])
    except ValueError as error:
      raise release.UpdateError('jetson', error) from None


def upgrade(jetson, remote, monkeypatch, tmp_path, **kw):
  monkeypatch.setattr(release, 'ask', remote.ask)
  monkeypatch.setattr(release, 'ask_staged', remote.ask)
  monkeypatch.setattr(release, 'CACHE', tmp_path / 'cache')
  monkeypatch.setattr(release, 'fetch_server', lambda: 'new')
  monkeypatch.setattr(release.comma_job, 'lacking', lambda need: None)
  stages = []

  def sleep(seconds):
    jetson.now += seconds

  result = release.upgrade(state=None, publish=lambda **v: stages.append(v.get('stage')), clock=lambda: jetson.now, sleep=sleep, connect=remote.connect,
                           **{'refusal': lambda: None, **kw})
  return result, stages


def test_the_whole_way_from_the_comma(jetson, monkeypatch, tmp_path):
  remote = Remote(jetson)
  remote.lost = 0
  result, stages = upgrade(jetson, remote, monkeypatch, tmp_path)
  assert stages[:4] == ['connect', 'prepare', 'send', 'restart'] and stages[-1] == 'confirm' and update.SERVER in result['restarted']
  assert update.status(jetson.files)['blockers'] == [] and not list((tmp_path / 'cache').iterdir())
  small(monkeypatch, 'two')
  result, stages = upgrade(jetson, remote, monkeypatch, tmp_path)
  assert stages[:4] == ['connect', 'prepare', 'send', 'confirm'] and set(result['restarted']) == {update.SSH, update.CLUSTER}
  (jetson.root / 'opt/jetlink/current/bin/jetlink-server').write_text('damaged')
  result, _ = upgrade(jetson, remote, monkeypatch, tmp_path)
  assert update.SERVER in result['restarted'] and update.status(jetson.files)['server_sha'] == release.SERVER['binary']


def test_too_little_memory_is_said_before_anything_is_read(monkeypatch):
  monkeypatch.setattr(release, 'ask', lambda command, action: {'blockers': []})
  monkeypatch.setattr(release.comma_job, 'lacking', lambda need: 'left 12 MB')
  monkeypatch.setattr(release, 'describe', lambda *_: pytest.fail('that needs memory'))
  with pytest.raises(release.UpdateError, match='memory: left 12 MB'):
    release.upgrade(state=None, connect=lambda state: (None, None), refusal=lambda: None)


def test_the_updates_own_lock_says_whether_it_runs(monkeypatch, tmp_path):
  import fcntl
  held, lock = tmp_path / 'locks', tmp_path / 'lock'
  monkeypatch.setattr(release, 'LOCK', lock)
  assert release.working(held) is False  # none since the comma started
  lock.touch()
  me = lock.stat()
  name = f'{os.major(me.st_dev):02x}:{os.minor(me.st_dev):02x}:{me.st_ino}'
  for text, expected in ((f'1: FLOCK  ADVISORY  WRITE 38 00:14:9 0 EOF\n2: FLOCK  ADVISORY  WRITE 40 {name} 0 EOF\n', True),
                         (f'1: POSIX  ADVISORY  WRITE 38 {name} 0 EOF\n', False), (f'1: FLOCK  ADVISORY  WRITE 38 {name}1 0 EOF\n', False), ('', False)):
    held.write_text(text)
    assert release.working(held) is expected
  held.unlink()
  with pytest.raises(OSError):  # Unknown is not no (jetson_nap.Policy.running).
    release.working(held)
  if Path('/proc/locks').exists():
    assert not release.working()
    with lock.open() as file:
      fcntl.flock(file, fcntl.LOCK_EX)
      assert release.working()


@pytest.mark.parametrize('sleep', [0, 10])
@pytest.mark.parametrize('by', [None, 1234.5])
def test_an_update_that_hangs_is_ended(monkeypatch, tmp_path, sleep, by):
  """It would keep a Jetson awake that sleeps otherwise."""
  from openpilot.common import jetson_nap
  monkeypatch.setattr(jetson_nap, 'setting', lambda: sleep)
  started = []
  monkeypatch.setattr(release, 'STATUS', tmp_path / 'status')
  monkeypatch.setattr(release, 'running', lambda: False)
  monkeypatch.setattr(release, 'refusal', lambda asked: None if asked == by else 'car')
  monkeypatch.setattr(release.comma_job, 'start', lambda unit, *command, properties=(): started.append((unit, *command[3:], *properties)))
  assert release.start(by) == {'started': True}
  assert started == [('hl-jetson-update', 'run', *(['1234.5'] if by else []), *(['RuntimeMaxSec=3600'] if sleep else []))]


def test_an_update_does_not_begin_as_the_comma_restarts(monkeypatch, tmp_path):
  from openpilot.system.hardware import automatic_shutdown
  asked = [True]
  held = []

  @contextlib.contextmanager
  def lock():
    held.append(True)
    yield
    held.pop()
  monkeypatch.setattr(automatic_shutdown, 'restart_lock', lock)
  monkeypatch.setattr(automatic_shutdown, 'restart_asked', lambda: bool(held) and asked[0])
  monkeypatch.setattr(release, 'running', lambda: False)
  monkeypatch.setattr(release, 'refusal', lambda by: None)
  monkeypatch.setattr(release, 'report', lambda value: held or pytest.fail('not under the lock'))
  monkeypatch.setattr(release.comma_job, 'start', lambda *command, **kw: None)
  with pytest.raises(release.UpdateError, match='leaving'):
    release.start(1.)
  asked[0] = False
  assert release.start(1.) == {'started': True}


@pytest.mark.parametrize('by, car, expected', [
  (None, {'ignition_heard': False}, None), (100., {'ignition_heard': False}, 'car'),  # No panda answers: the ignition reads as off.
  (100., {}, None), (100., {'ignition': True, 'started': True, 'parked': True}, None),
  (100., {'since': 100.1}, 'car'), (100., {'ignition': True, 'started': True, 'parked': True, 'since': 101.}, 'car'), (None, {'since': 101.}, None),
  (100., {'since': None}, 'car'), (100., {'allowed': False}, 'car')])
def test_an_update_that_nobody_asked_for_belongs_to_one_stop(monkeypatch, by, car, expected):
  """Codex reviews 2026-12-30: D for some seconds and P again, while systemd starts the service or the bundle is sent. The same question
  is asked at the start and right before the Jetson changes anything, always with the moment that the waiting was over."""
  from tools.jetlink import v3_usb  # noqa: TID251
  now = v3_usb.time.monotonic()
  value = {'allowed': True, 'started': False, 'ignition': False, 'ignition_heard': True, 'parked': False, 't': now, 'since': 50., **car}
  monkeypatch.setattr(v3_usb.management, 'read_json', lambda path: value)
  monkeypatch.setattr(release, 'preparing', lambda: False)
  assert release.refusal(by) == expected
  asked = []
  monkeypatch.setattr(release, 'LOCK', Path('/dev/null'))
  monkeypatch.setattr(release, 'report', lambda value: None)
  monkeypatch.setattr(release, 'SEEN', Path('/nonexistent/seen'))
  monkeypatch.setattr(release, 'check', lambda: None)
  monkeypatch.setattr(release, 'upgrade', lambda publish, refusal: asked.append(refusal()) or {})
  monkeypatch.setattr(release.sys, 'argv', ['jetson_release.py', 'run', *([str(by)] if by else [])])
  monkeypatch.setattr(release.os, 'geteuid', lambda: 0)
  release.main()
  assert asked == [expected]


@pytest.mark.parametrize('text, code', [('{"by": 1234.5}', None), ('{}', 'unexpected'), ('', 'unexpected'), ('{"by": null}', 'unexpected')])
def test_the_moment_comes_from_the_server(monkeypatch, capsys, text, code):
  started = []
  monkeypatch.setattr(release, 'start', lambda by: started.append(by) or {'started': True})
  monkeypatch.setattr(release.sys, 'argv', ['jetson_release.py', 'auto'])
  monkeypatch.setattr(release.sys, 'stdin', io.StringIO(text))
  monkeypatch.setattr(release.os, 'geteuid', lambda: 0)
  with contextlib.suppress(SystemExit):
    release.main()
  assert json.loads(capsys.readouterr().out).get('code') == code and started == ([] if code else [1234.5])


def test_a_start_that_never_becomes_ready_goes_back(jetson, monkeypatch, tmp_path):
  finish(jetson, bundle())
  before = jetson.tree()
  program(monkeypatch)
  remote = Remote(jetson)
  jetson.units[update.SERVER] = ('activating', 1)
  with pytest.raises(release.UpdateError, match='unconfirmed'):
    upgrade(jetson, remote, monkeypatch, tmp_path)
  assert jetson.start()['restored'] and jetson.tree() == before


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


@pytest.mark.parametrize('answers,asked', [
  (['car'], []), ([None, 'car'], ['status']), ([None, None, 'car'], ['status', 'stage', 'discard']),
  ([None, None, 'preparing'], ['status', 'stage', 'discard']), ([None, None, None, 'car'], ['status', 'stage', 'apply', 'discard'])])
def test_not_while_driving_or_preparing_a_model(jetson, monkeypatch, tmp_path, answers, asked):
  """Sending takes a while. Whoever drives off meanwhile keeps the programs that run."""
  before, remote, reason = jetson.tree(), Remote(jetson), answers[-1]
  with pytest.raises(release.UpdateError, match=reason):
    upgrade(jetson, remote, monkeypatch, tmp_path, refusal=lambda: answers.pop(0))
  assert jetson.tree() == before and remote.asked == asked and not (jetson.root / update.INCOMING[1:]).exists()


def test_when_a_model_is_being_prepared(tmp_path, monkeypatch):
  path = tmp_path / 'status.json'
  monkeypatch.setattr(release.time, 'monotonic', lambda: 1000.)
  assert not release.preparing(path)
  for state, stage, updated, expected in (('loading', 'build', 990, True), ('loading', 'upload', 990, True), ('loading', 'build', 800, False),
                                          ('loading', 'waiting', 990, False), ('ready', 'build', 990, False), ('waiting', 'usb-role', 990, False)):
    path.write_text(json.dumps({'state': state, 'updated': updated, 'preparation': {'stage': stage}}))
    assert release.preparing(path) == expected, (state, stage, updated)
  path.write_text(json.dumps({'state': 'loading', 'updated': 990}))
  assert not release.preparing(path)


def test_one_login_runs_the_program_and_cleans_up(monkeypatch):
  """After "apply" there may be no other login for a while."""
  calls = []

  def run(command, **kw):
    calls.append(command)
    return types.SimpleNamespace(returncode=0, stderr=b'', stdout=b'/tmp/tmp.abc\n' if len(calls) == 1 else b'{"applied": true}')

  monkeypatch.setattr(release.subprocess, 'run', run)
  assert release.ask(['ssh', 'x'], 'confirm', "a'b") == {'applied': True} and len(calls) == 2
  assert calls[1][:3] == ['ssh', '-n', 'x'] and calls[1][3].endswith('; code=$?; rm -rf -- /tmp/tmp.abc; exit $code') and "'a'" in calls[1][3]


@pytest.mark.parametrize('program,reason,expected', [
  ('print(READY, flush=True); assert input() == "go"; print(DONE)', None, {'applied': True}),
  ('print(READY, flush=True)\ntry: print(input())\nexcept EOFError: raise SystemExit("ended")', 'car', 'car'),
  ('raise SystemExit("a wrong bundle")', None, 'a wrong bundle'),
  ('import time; time.sleep(30)', None, 'jetson')])
def test_the_word_over_the_login(monkeypatch, program, reason, expected):
  """With real processes: the program asks, and nothing or the end of the line means no."""
  code = f'READY, DONE = {json.dumps({"ready": True})!r}, {json.dumps({"applied": True})!r}\n' + program
  sent = []
  real = release.subprocess.Popen

  def start(command, **kw):
    sent.append(command)
    return real([sys.executable, '-c', code], **kw)

  monkeypatch.setattr(release.subprocess, 'Popen', start)
  ask = lambda: release.ask_staged(['ssh', 'x'], 'apply', 'a' * 64, permission=lambda: reason, timeout=1.5 if 'sleep' in program else 20)  # noqa: E731
  if isinstance(expected, dict):
    assert ask() == expected
  else:
    with pytest.raises(release.UpdateError, match=expected):
      ask()
  sha = hashlib.sha256(Path(update.__file__).read_bytes()).hexdigest()
  assert sent[0][:2] == ['ssh', 'x'] and sent[0][2].startswith(f'echo "{sha}  {update.INCOMING}/f{update.AGENT}" | sudo -n sha256sum -c --status && ')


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
    tried.append((folder.name, *peers))
    if folder.name != 'disk-00000001' or peers != ['192.168.60.49']:
      raise ConnectionError
    return 'host', ['ssh']

  monkeypatch.setattr(v3_usb, 'locate', locate)
  peers = ['192.168.60.7', '192.168.60.49', '192.168.60.2']
  assert v3_usb.login(tmp_path, None, 'usb0', peers) == ('host', ['ssh'])
  # Every one of them at one address first. Only an address that is no longer used takes long, and the usual one may be known already.
  boards = ['nx', 'disk-00000002', 'disk-00000001']
  assert tried == [(name, address) for address in ('192.168.60.2', '192.168.60.7', '192.168.60.49') for name in boards]
  # One damaged registration does not hide the others, and alone it is an error that says so.
  config = manage_jetson.read_json(v3_usb.directory(tmp_path, 'nx') / 'config.json')
  for damage in ('{', '{}', '[]', json.dumps({**config, 'host': None})):
    (v3_usb.directory(tmp_path, 'nx') / 'config.json').write_text(damage)
    assert v3_usb.login(tmp_path, None, 'usb0', peers) == ('host', ['ssh'])
    with pytest.raises((ValueError, KeyError, AttributeError, TypeError)):
      v3_usb.login(tmp_path, 'nx', 'usb0', peers)
  assert v3_usb.enrolled(tmp_path)


def test_types():
  assert isinstance(release.describe, types.FunctionType)


# ---- When it was updated

COMMAND = ['ssh', '-o', 'UserKnownHostsFile=/data/hl-jetson/v3/disk-0123abcd/known_hosts', 'x']


@pytest.fixture
def written(monkeypatch, tmp_path):
  monkeypatch.setattr(release, 'HISTORY', tmp_path / 'history.json')
  monkeypatch.setattr(release.time, 'time', lambda: 1798000000.5)
  return release.history


def test_a_confirmed_update_is_written_down_with_the_version_before(monkeypatch, tmp_path, written, jetson):
  remote = Remote(jetson)
  before = update.status(jetson.files)['commit']
  result, _ = upgrade(jetson, remote, monkeypatch, tmp_path)
  assert written() == [{'time': 1798000000, 'board': None, 'from': before, 'to': result['commit']}]
  assert release.board(COMMAND) == 'disk-0123abcd' and release.board(None) is None


def test_the_history_stays_short_and_survives_damage(written):
  for n in range(release.KEEP + 5):
    release.remember('nx', None, str(n), n)
  assert len(written()) == release.KEEP and written()[-1] == {'time': release.KEEP + 4, 'board': 'nx', 'from': None, 'to': str(release.KEEP + 4)}
  release.HISTORY.write_text('{"a"')
  assert written() == []
  release.HISTORY.write_text('[1, {"to": "x"}]')
  assert written() == [{'to': 'x'}]


@pytest.mark.parametrize('answer, found', [(b'1797999000\n1798000010\n', 1797999000), (b'', None), (b'1797999000\n1700000000\n', None),
                                           (b'1798000500\n1798000010\n', None)])
def test_an_update_that_nobody_wrote_down_is_asked_for_once(monkeypatch, written, answer, found):
  asked = []
  monkeypatch.setattr(release.subprocess, 'run', lambda command, **kw: asked.append(command) or subprocess.CompletedProcess(command, 0, answer, b''))
  with contextlib.suppress(ValueError):
    release.catch_up(COMMAND, {'commit': 'b' * 12})
  assert written() == ([{'time': found, 'board': 'disk-0123abcd', 'from': None, 'to': 'b' * 12}] if found else [])
  release.catch_up(COMMAND, {'commit': None})
  release.catch_up(COMMAND, {'commit': 'd' * 12, 'blockers': ['unconfirmed']})  # It may still go back.
  if found:
    release.catch_up(COMMAND, {'commit': 'b' * 12})
  assert len(asked) == 1 and 'state.json' in asked[0][-1]


def test_the_look_works_without_the_history(monkeypatch, tmp_path, written):
  monkeypatch.setattr(release, 'SEEN', tmp_path / 'seen.json')
  monkeypatch.setattr(release, 'connect', lambda state: ('192.168.60.2', COMMAND))
  monkeypatch.setattr(release, 'ask', lambda command, action: {'commit': 'b' * 12, 'components': {}})
  monkeypatch.setattr(release, 'wanted', lambda: {'base': '1', 'cluster': '2', 'server': '3'})
  monkeypatch.setattr(release, 'git', lambda *args: b'c' * 40)
  monkeypatch.setattr(release, 'catch_up', lambda *args: int('x'))
  monkeypatch.setattr(v3_usb, 'display_on_jetson', lambda: False)
  assert release.check()['board'] == 'disk-0123abcd' and release.read(release.SEEN)['needed'] is True
