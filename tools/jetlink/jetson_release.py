"""Our programs for the Jetson, made from this checkout, and the comma's side of installing them.

A comma update brings new Jetson programs with it. This compares them with what a connected Jetson runs and sends them on
the owner's request. The disk image is built with the same bundle, so both ways lead to the same files.
"""
import argparse
import contextlib
import fcntl
import functools
import hashlib
import io
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tarfile
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
if __package__ in (None, ''):  # sudo removes PYTHONPATH.
  sys.path[:0] = [str(ROOT / 'pydeps'), str(ROOT)]

from tools.jetlink import comma_job  # noqa: TID251 - top-level JetLink tools
from tools.jetlink.build_host_bundle import PATHS  # noqa: TID251
from tools.jetlink.jetson_v3 import install, link_mode, update  # noqa: TID251

HERE = Path(__file__).resolve().parent / 'jetson_v3'
SERVER = {'version': install.VERSION, 'sha256': install.SHA, 'size': 25254664,
          'binary': '664bdfcdbf1ed2f02c024ba8d03c1698bf39cc9d9c374e86ebfb093fe0362aac',  # bin/jetlink-server inside
          'url': f'https://github.com/ssikssik/ssikssik-jetson/releases/download/v{install.VERSION}/{install.ARCHIVE}'}
# Only what the display program reads. The comma's own firmware tools and training pictures are 30 MB of the rest.
SKIP = ('openpilot/system/hardware/tici/updater', 'openpilot/system/hardware/tici/id_rsa', 'openpilot/selfdrive/assets/training/',
        'tools/jetlink/jetson_image')
SERVER_FILES = {'bin/jetlink-server': 0o755, 'bin/JetlinkKit_JetlinkStatusPage.resources/Resources/index.html': 0o644,
                'LICENSE': 0o644, 'VERSION': 0o644}
# Without --clocks the GPU's clock falls between the frames, 20 a second, and each one waits for it to rise: 8 ms of 40 on an Orin NX.
# The server ends at once when it gets --clocks without --power-mode, whatever its help says.
ENVIRONMENT = 'JETLINK_CACHE_DIR=/mnt/data/jetlink\nJETLINK_SLEEP_AFTER=0\nJETLINK_STATUS_PORT=0\nJETLINK_CLOCK_FLAGS=--clocks on --power-mode MAXN_SUPER\n'
DISPLAY_RULE = ('SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="1cbe", ATTR{idProduct}=="0092", GROUP="plugdev", '
                'MODE="0660", TAG+="systemd", ENV{SYSTEMD_WANTS}+="hl-cluster.service"\n'
                # Its hub, for jetson_v3/socket_power.py. Not the ones that are part of the USB controller.
                'SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{bDeviceClass}=="09", ATTR{idVendor}!="1d6b", GROUP="plugdev", MODE="0660"\n')
STATE = Path('/data/hl-jetson')
STATUS = Path('/dev/shm/hl-jetson-update.json')
SEEN = Path('/dev/shm/hl-jetson-seen.json')
MODEL = Path('/dev/shm/carrot-jetlink.json')
CACHE = STATE / 'cache'
HISTORY = STATE / 'update-history.json'  # For the page: every update that a Jetson confirmed, the newest last
KEEP = 30
LOCK = Path('/run/hl-jetson-update.lock')
UNIT = 'hl-jetson-update'
LIMIT = 3600  # s. It takes minutes. One that hangs would keep a Jetson awake that sleeps otherwise (common/jetson_nap.py).
MEMORY = 300 << 20  # The files are 81 MB and held at once. A new model server comes on top of them.


class UpdateError(Exception):
  """A reason the owner can act on. The web page has the words for each code."""

  def __init__(self, code, detail=''):
    super().__init__(f'{code}: {detail}' if detail else code)
    self.code, self.detail = code, str(detail)


# ---- What a Jetson runs

def base_files():
  """Everything outside of the two program folders."""
  systemd, units = update.SYSTEMD, {name: (HERE / name).read_text() for name in
                                    ('hl-usbc-role.service', 'hl-cluster.service', 'hl-cluster-xorg.service', 'hl-grow.service', 'jetlink-server.service')}
  units['hl-jetson-usb.service'] = install.SERVICE
  role = f'/usr/bin/python3 -IB {update.CLUSTER_TREE}/tools/jetlink/jetson_v3/acc_role.py'
  server = link_mode.exec_start([units[link_mode.SERVER]])
  host = (HERE / 'host.py').read_bytes()
  files = {systemd + name: (0o644, text) for name, text in units.items()}
  files.update({
    link_mode.SERVER_DROP.as_posix(): (0o644, link_mode.server_drop(server)),
    link_mode.ROLE_DROP.as_posix(): (0o644, f'[Service]\nExecStart=\nExecStart={link_mode.wrapper()} role {role}\n'),
    systemd + 'hl-usbc-role.service.d/acc.conf': (0o644, f'[Service]\nExecStart=\nExecStart={role}\n'),
    systemd + 'jetlink-server.service.d/gpu.conf': (0o644, (HERE / 'jetlink-gpu.conf').read_text()),
    '/etc/jetlink/server.env': (0o644, ENVIRONMENT),
    '/etc/tmpfiles.d/hl-cluster.conf': (0o644, 'd /run/hl-cluster 0700 jetlink jetlink -\n'),
    '/etc/udev/rules.d/73-hl-cluster.rules': (0o644, DISPLAY_RULE),
    update.WIRING + '/host.py': (0o644, host), update.WIRING + '/network': (0o755, host),
    update.WIRING + '/link_mode.py': (0o755, (HERE / 'link_mode.py').read_bytes()),
    update.HOME + '/grow': (0o755, (HERE / 'grow.py').read_bytes()),
    update.AGENT: (0o755, (HERE / 'update.py').read_bytes())})
  return {path: (mode, data if isinstance(data, bytes) else data.encode()) for path, (mode, data) in files.items()}


def base_links():
  units = (update.SSH, update.ROLE, update.SERVER, update.CLUSTER, 'hl-grow.service')
  return {update.CURRENT: SERVER['version'], **{f'{update.SYSTEMD}multi-user.target.wants/{unit}': '../' + unit for unit in units}}


def git(root, *args):
  return subprocess.run(['git', '-c', f'safe.directory={Path(root).as_posix()}', '-C', str(root), *args], check=True, capture_output=True, timeout=60).stdout


def cluster_files(root=ROOT):
  """The display program as this checkout has it. Only tracked files, so nothing private can slip in."""
  names = git(root, 'ls-files', '-z', '--', *PATHS).decode().split('\0')
  found = {}
  for name in sorted(names):
    if not name or name.startswith(SKIP) or '/tests/' in name or Path(name).name.startswith('test_'):
      continue
    path = Path(root) / name
    if path.is_symlink() or not path.is_file():
      continue
    data = path.read_bytes()
    if data.startswith(b'version https://git-lfs.github.com/spec/v1'):
      raise UpdateError('checkout', name)
    found[name] = (0o644, data)
  return found


def server_files(archive):
  data = Path(archive).read_bytes()
  if hashlib.sha256(data).hexdigest() != SERVER['sha256']:
    raise UpdateError('server', 'hash')
  prefix = install.ARCHIVE.removesuffix('.tar.gz') + '/'
  with tarfile.open(fileobj=io.BytesIO(data)) as source:
    return {name: (mode, source.extractfile(prefix + name).read()) for name, mode in SERVER_FILES.items()}


def rows(files):
  return {name: [mode, hashlib.sha256(data).hexdigest()] for name, (mode, data) in files.items()}


def content_id(value):
  return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()


def describe(root=ROOT):
  """(release, contents). The three components decide whether a Jetson is up to date."""
  files, links, cluster = base_files(), base_links(), cluster_files(root)
  release = {'format': update.FORMAT, 'server_version': SERVER['version'], 'commit': git(root, 'rev-parse', 'HEAD').decode().strip()[:12],
             'files': rows(files), 'links': links, 'trees': {update.CLUSTER_TREE: rows(cluster)}}
  # These two decide the USB-C direction at a start, so they count for every Jetson, with or without a display.
  shared = {name: release['trees'][update.CLUSTER_TREE][name] for name in ('tools/jetlink/usbc_host.py', 'tools/jetlink/jetson_v3/acc_role.py')}
  release['components'] = {'base': content_id([release['files'], links, shared]), 'cluster': content_id(release['trees'][update.CLUSTER_TREE]),
                           'server': content_id([SERVER['version'], SERVER['sha256']])}
  return release, {'files': files, update.CLUSTER_TREE: cluster}


def write_bundle(output, release, contents, archive=None):
  """release.json first, so that the Jetson can refuse before it stores anything."""
  release = {**release, 'trees': dict(release['trees'])}
  contents = dict(contents)
  if archive is not None:
    path = update.SERVER_ROOT + SERVER['version']
    contents[path] = server_files(archive)
    release['trees'][path] = rows(contents[path])
  entries = [('f' + path, row) for path, row in contents['files'].items()]
  for index, path in enumerate(sorted(release['trees'])):
    entries += [(f't{index}/{name}', row) for name, row in contents[path].items()]
  release['size'] = sum(len(data) for _, (_, data) in entries)
  update.check_release(release)
  with tarfile.open(fileobj=output, mode='w|', format=tarfile.PAX_FORMAT) as bundle:
    for name, data in [('release.json', json.dumps(release).encode()), *((name, data) for name, (_, data) in entries)]:
      info = tarfile.TarInfo(name)
      info.size = len(data)
      bundle.addfile(info, io.BytesIO(data))
  return release


# ---- Is there something newer?

def wanted(root=ROOT):
  """The component hashes of this checkout, computed once per commit: reading it all takes the comma a few seconds."""
  commit = git(root, 'rev-parse', 'HEAD').decode().strip()
  path = SEEN.with_name('hl-jetson-release.json')
  try:
    cached = json.loads(path.read_text())
    if cached['commit'] == commit:
      return cached['components']
  except (OSError, ValueError, KeyError):
    pass
  components = describe(root)[0]['components']
  save(path, {'commit': commit, 'components': components})
  return components


def save(path, value):
  temporary = path.with_name(path.name + f'.{os.getpid()}')
  temporary.write_text(json.dumps(value))
  temporary.chmod(0o644)
  temporary.replace(path)


def compare(jetson, components, display):
  """Which parts of a Jetson differ from this checkout, and whether they matter to this car."""
  own = jetson.get('components') or {}
  different = [name for name in ('base', 'cluster') if own.get(name) != components[name] or name == 'base' and jetson.get('drift')]
  # The server is known by its program, because a disk from before this existed has no component hashes.
  if jetson.get('server') != SERVER['version'] or jetson.get('server_sha') != SERVER['binary']:
    different.append('server')
  needed = [name for name in different if name != 'cluster' or display]
  return {'different': different, 'needed': bool(needed) and not jetson.get('blockers')}


def ask_staged(command, *args, permission, timeout=60):
  """The same program from the bundle that just arrived: one login, with nothing to send first. It prepares everything, and then
  it waits for a word: whoever drives off meanwhile keeps the programs that run."""
  path = update.INCOMING + '/f' + update.AGENT
  expected = hashlib.sha256((HERE / 'update.py').read_bytes()).hexdigest()
  line = f'echo "{expected}  {path}" | sudo -n sha256sum -c --status && sudo -n /usr/bin/python3 -IB {shlex.join([path, *args])}'
  with subprocess.Popen([*command, line], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as process:
    limit = threading.Timer(timeout, process.kill)
    limit.start()
    try:
      word = b''
      if process.stdout.readline().strip() == b'{"ready": true}':
        if reason := permission():
          process.stdin.close()  # The end of the line means no.
          process.wait()
          raise UpdateError(reason)
        word = b'go\n'
      output, error = process.communicate(word)
    finally:
      limit.cancel()
  return answer(subprocess.CompletedProcess(command, process.returncode, output, error))


def ask(command, *args, timeout=60, data=None):
  """Run the updater that this checkout brings, not the one on the Jetson: an older one may not know this bundle."""
  script = (HERE / 'update.py').read_bytes()
  folder = subprocess.run([*command, 'd=$(mktemp -d) && cat > "$d/update.py" && echo "$d"'], input=script, capture_output=True, timeout=30)
  remote = folder.stdout.decode().strip()
  if folder.returncode or not re.fullmatch(r'/tmp/tmp\.[A-Za-z0-9]+', remote):
    raise UpdateError('connection', folder.stderr.decode(errors='replace')[-200:])
  line = f'sudo -n /usr/bin/python3 -IB {shlex.join([remote + "/update.py", *args])}; code=$?; rm -rf -- {remote}; exit $code'
  if data is None:
    result = subprocess.run([*command[:1], '-n', *command[1:], line], capture_output=True, timeout=timeout)
  else:
    result = subprocess.run([*command, line], stdin=data, capture_output=True, timeout=timeout)
  return answer(result)


def answer(result):
  if result.returncode:
    raise UpdateError('jetson', (result.stderr or result.stdout).decode(errors='replace').strip()[-300:])
  return json.loads(result.stdout)


# ---- What was updated when

def board(command):
  """The name that this comma gave the Jetson behind a login: the folder with its keys (v3_usb.directory)."""
  found = [part.split('=', 1)[1] for part in command or () if part.startswith('UserKnownHostsFile=')]
  return Path(found[0]).parent.name if found else None


def history(path=None):
  value = read(HISTORY if path is None else path)
  return [row for row in value if isinstance(row, dict)] if isinstance(value, list) else []


def remember(name, before, commit, moment):
  save(HISTORY, [*history(), {'time': int(moment), 'board': name, 'from': before, 'to': commit}][-KEEP:])


def catch_up(command, jetson):
  """An update from before this was written down, or one from another comma. The Jetson has the time of it in its own files."""
  if 'unconfirmed' in (jetson.get('blockers') or ()):
    return  # It may still go back to the version before.
  name, commit = board(command), jetson.get('commit')
  last = next((row for row in reversed(history()) if row.get('board') == name), None)
  if not commit or last and last['to'] == commit:
    return
  line = f'sudo -n stat -c %Y {update.STATE} && date +%s'
  result = subprocess.run([*command[:1], '-n', *command[1:], line], capture_output=True, timeout=20)
  then, now = map(int, result.stdout.split())
  # A Jetson has no clock of its own: until it was on the internet its time means nothing.
  if abs(now - time.time()) < 3600 and then <= now and (not last or then > last['time']):  # noqa: TID251 - a date for the owner
    remember(name, last and last['to'], commit, then)


def connect(state=STATE):
  from tools.jetlink import v3_usb  # noqa: TID251
  for link in v3_usb.net.links(True):
    try:
      return v3_usb.login(state, None, *link)
    except ConnectionError:
      continue
  raise UpdateError('connection')


def check(state=STATE):
  """Asks a connected Jetson, and remembers the answer for the page."""
  from tools.jetlink import v3_usb  # noqa: TID251
  _, command = connect(state)
  jetson = ask(command, 'status')
  with contextlib.suppress(OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError):  # The page works without it.
    catch_up(command, jetson)
  result = {'jetson': jetson, 'board': board(command), 'time': time.monotonic(), 'for': git(ROOT, 'rev-parse', 'HEAD').decode().strip(),
            **compare(jetson, wanted(), v3_usb.display_on_jetson())}
  save(SEEN, result)
  return result


def recheck():
  """For the page. Reading this checkout takes a processor for a few seconds, so not while driving."""
  if running():
    raise UpdateError('running')
  if reason := refusal():
    raise UpdateError(reason)
  return check()


# ---- The update itself

def fetch_server():
  """The model server's own package, checked and kept. Only needed when its version changes."""
  target = CACHE / install.ARCHIVE
  if target.is_file() and hashlib.sha256(target.read_bytes()).hexdigest() == SERVER['sha256']:
    return target
  from openpilot.selfdrive.modeld.jetlink import orin_download as download
  from tools.jetlink.jetson_disk import network  # noqa: TID251
  if network() not in ('wifi', 'metered'):
    raise UpdateError('mobile')
  sources = []
  origin = download.mirror_url()
  if origin:
    sources.append((download.mirror_opener(origin), f'{origin}/server/{install.ARCHIVE}'))
  import urllib.request
  sources.append((lambda url: urllib.request.urlopen(url, timeout=30), SERVER['url']))
  for opener, url in sources:
    try:
      with opener(url) as response:
        data = response.read(SERVER['size'] + 1)
      if hashlib.sha256(data).hexdigest() == SERVER['sha256']:
        CACHE.mkdir(mode=0o700, exist_ok=True)
        temporary = target.with_suffix('.partial')
        temporary.write_bytes(data)
        temporary.replace(target)
        return target
    except (OSError, ValueError):
      continue
  raise UpdateError('download')


def preparing(path=MODEL):
  """The Jetson is receiving or building a driving model."""
  value = read(path)
  try:
    return (value['state'] == 'loading' and value['preparation']['stage'] not in ('waiting', 'waiting-host')
            and 0 <= time.monotonic() - value['updated'] < 120)
  except (KeyError, TypeError):
    return False


def refusal(by=None):
  """Why not now, or None. by: nobody asked for it, so the car has to say itself that it stands, without a break since then
  (openpilot/selfdrive/carrot/server/features/jetson_auto_update.py did the waiting)."""
  from tools.jetlink import v3_usb  # noqa: TID251
  return 'car' if not (v3_usb.stopped() if by is None else v3_usb.standing(by)) else 'preparing' if preparing() else None


def upgrade(state=STATE, publish=lambda **_: None, clock=time.monotonic, sleep=time.sleep, connect=connect, refusal=refusal):
  """Send, apply, and log in again. Without that second login the Jetson goes back by itself."""
  if reason := refusal():  # systemd may take a while too.
    raise UpdateError(reason)
  publish(stage='connect')
  _, command = connect(state)
  jetson = ask(command, 'status')
  if jetson['blockers']:
    raise UpdateError('blocked', ', '.join(jetson['blockers']))
  publish(stage='prepare')
  if lack := comma_job.lacking(MEMORY):
    raise UpdateError('memory', lack)
  release, contents = describe()
  archive = fetch_server() if 'server' in compare(jetson, release['components'], True)['different'] else None
  path = CACHE / 'bundle.tar'
  CACHE.mkdir(mode=0o700, parents=True, exist_ok=True)
  try:
    with path.open('wb') as output:
      release = write_bundle(output, release, contents, archive)
    del contents
    if reason := refusal():
      raise UpdateError(reason)
    publish(stage='send', total=path.stat().st_size)
    with path.open('rb') as bundle:
      sent = ask(command, 'stage', timeout=240, data=bundle)['staged']
  finally:
    path.unlink(missing_ok=True)
  if reason := refusal():  # Sending takes a while, and nothing has changed yet.
    with contextlib.suppress(UpdateError, OSError, ValueError, subprocess.SubprocessError):
      ask(command, 'discard')
    raise UpdateError(reason)
  try:
    applied = ask_staged(command, 'apply', sent, permission=refusal, timeout=240)
  except UpdateError as error:
    if error.code in ('car', 'preparing'):
      with contextlib.suppress(UpdateError, OSError, ValueError, subprocess.SubprocessError):
        ask(command, 'discard')
    raise
  publish(stage='restart' if applied['reboot'] else 'confirm')
  deadline, found = clock() + applied['undo_after_s'] - 30, None
  sleep(12)
  while clock() < deadline:
    try:
      _, command = connect(state)
      found = ask(command, 'confirm', applied['id'])  # Repeating it after a lost reply is harmless.
      if found['waiting'] != ['reboot']:
        publish(stage='confirm')
      if found['confirmed'] is True:
        with contextlib.suppress(OSError, ValueError):
          remember(board(command), jetson['commit'], release['commit'], time.time())  # noqa: TID251 - a date for the owner
        return {'commit': release['commit'], 'restarted': applied['restarted']}
    except (UpdateError, OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
      found = error
    sleep(4)
  raise UpdateError('unconfirmed', found)


def running():
  return subprocess.run(['systemctl', 'is-active', '--quiet', UNIT], capture_output=True, timeout=20).returncode == 0


def working(locks=Path('/proc/locks')):
  """The update's process lives, whatever systemd says or does not. Cheap, and it takes no lock itself."""
  try:
    held = LOCK.stat()
  except FileNotFoundError:
    return False
  name = f' {os.major(held.st_dev):02x}:{os.minor(held.st_dev):02x}:{held.st_ino} '
  return any(name in line and ' FLOCK ' in line for line in locks.read_text().splitlines())


def read(path):
  try:
    return json.loads(path.read_text())
  except (OSError, ValueError):
    return None


def status():
  job, active = read(STATUS), running()
  if job and job.get('state') == 'running' and not active:
    job.update(state='error', code='stopped')
  return {'job': job, 'active': active, 'seen': read(SEEN), 'allowed': refusal() is None}


def report(value):
  """With the process behind it, so that the page can tell when it is gone."""
  save(STATUS, {**value, 'pid': os.getpid(), 'updated': time.monotonic()})


def start(by=None):
  if running():
    raise UpdateError('running')
  if reason := refusal(by):
    raise UpdateError(reason)
  from openpilot.common import jetson_nap
  from openpilot.system.hardware.automatic_shutdown import restart_asked, restart_lock
  with restart_lock():  # What restarts the comma by itself looks for this report with the same lock.
    if restart_asked():
      raise UpdateError('leaving')
    report({'state': 'running', 'stage': 'connect'})
  comma_job.start(UNIT, sys.executable, '-B', str(Path(__file__).resolve()), 'run', *([str(by)] if by is not None else []),
                  properties=(f'RuntimeMaxSec={LIMIT}',) if jetson_nap.setting() > 0 else ())
  return {'started': True}


def execute(by=None):
  """The transient service itself."""
  progress = {'state': 'running'}

  def publish(**value):
    progress.update(value)
    report(progress)

  with LOCK.open('a') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    try:
      result = upgrade(publish=publish, refusal=functools.partial(refusal, by))
      publish(state='done', **result)
      SEEN.unlink(missing_ok=True)
      check()
    except Exception as error:
      if progress['state'] == 'done':
        return  # The update is confirmed. Only the look afterwards failed.
      code = error.code if isinstance(error, UpdateError) else 'connection' if isinstance(error, ConnectionError) else 'unexpected'
      publish(state='error', code=code, detail=(getattr(error, 'detail', '') or f'{type(error).__name__}: {error}')[-300:])
      raise SystemExit(1) from error


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('action', choices=('status', 'check', 'start', 'auto', 'run', 'bundle'))
  parser.add_argument('args', nargs='*')
  args = parser.parse_args()
  if args.action == 'bundle':  # For the image builder: bundle OUTPUT SERVER_ARCHIVE
    with open(args.args[0], 'wb') as output:
      release = write_bundle(output, *describe(), args.args[1])
    print(json.dumps({key: release[key] for key in ('commit', 'components', 'size', 'server_version')}))
    return
  if os.geteuid() != 0:
    parser.error('Run as root')
  if args.action == 'run':
    execute(*map(float, args.args))
    return
  try:
    result = {'status': status, 'check': recheck, 'start': start, 'auto': lambda: start(float(json.load(sys.stdin)['by']))}[args.action]()
    print(json.dumps({'ok': True, **result}))
  except UpdateError as error:
    print(json.dumps({'ok': False, 'code': error.code, 'error': str(error)}))
    raise SystemExit(1) from None
  except (OSError, ValueError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError) as error:
    code = 'connection' if isinstance(error, ConnectionError) else 'unexpected'
    print(json.dumps({'ok': False, 'code': code, 'error': f'{type(error).__name__}: {error}'[-300:]}))
    raise SystemExit(1) from None


if __name__ == '__main__':
  main()
