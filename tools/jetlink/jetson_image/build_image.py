#!/usr/bin/env python3
"""Build server only (Linux, root). Turn the public Jetson base image and our programs into the image a comma writes.

  build_image.py BASE_IMAGE BUNDLE WORK VERSION

BASE_IMAGE is the unpacked L4T 36.4.7 disk image and is only read. BUNDLE comes from tools/jetlink/jetson_release.py, so a
new disk and an updated Jetson run the same files. WORK/out/image/VERSION then holds the pieces and their list, and
WORK/out/jetson_image.json is what the repository pins. No key goes in here: every comma adds its own (jetson_disk.py).
"""
import argparse
import concurrent.futures
import contextlib
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
if __package__ in (None, ''):
  sys.path[:0] = [str(ROOT)]

from tools.jetlink import disk_layout as layout, initrd_readonly, jetson_disk  # noqa: TID251
from tools.jetlink.jetson_v3 import install, update  # noqa: TID251

HERE = Path(__file__).resolve().parent
APP, ESP = 1, 10
DROPPED = ('CARROT_SETUP', 'CARROT_DATA')  # The base image's own first-boot and state partitions.
PIECE, PAGE = 32 << 20, 4096
GAP = 256 << 10  # Copying a small hole is cheaper than one more extent.
SPARE = 1536 << 20  # Free space until the first start has grown the file system.
NAME = 'hl-jetson'
SYSTEMD = 'etc/systemd/system/'
RETIRED = ('ssh.service', 'ssh.socket', 'sshd.service')  # Our own service answers on the USB link only.
QUIET = ('apt-daily.timer', 'apt-daily-upgrade.timer')
# Never used by a running Jetson here. Together more than half of the download.
UNUSED = ('opt/nvidia/nsight-compute', 'usr/share/AAVMF', 'usr/src/tensorrt', 'usr/src/jetson_multimedia_api')
OLD = ('opt/carrot-jetlink/cache', 'opt/carrot-jetlink/releases', 'opt/carrot-jetlink/updater', 'opt/carrot-jetlink/current',
       'opt/carrot-jetlink/carrot', 'usr/lib/carrot-jetlink-storage', 'usr/local/lib/carrot-jetlink',
       'etc/udev/rules.d/71-carrot-jetlink-hud.rules')
INIT_MARKER = '# HL disk: the first mount is read-only, systemd makes it writable'


def run(*args, **kw):
  return subprocess.run(args, check=True, text=True, stdout=subprocess.PIPE, **kw).stdout.strip()


# ---- What differs from the base image

def once(text, old, new):
  if text.count(old) != 1:
    raise ValueError(f'Expected exactly one {old!r}')
  return text.replace(old, new)


def stock_init(body):
  """The base image has the read-only card's changes in its initrd. Undo them, down to NVIDIA's own hash."""
  text = body.decode()
  start = '\ncd /usr/sbin;'
  head, middle, tail = text.partition('\nif [ "${rootdev}" != "mmcblk0p1" ]; then\n')
  if not middle or start not in tail:
    raise ValueError('Unexpected init')
  text = head + start + tail.partition(start)[2]
  text = once(text, '\n' + initrd_readonly.MARKER + '\noverlayfs_enabled=0\n', '\noverlayfs_check\n')
  text = once(text, '\t\t\tmount -t ext4 -o ro,noload "${dev}" "${mnt}"', '\t\t\tmount -r "${dev}" "${mnt}"')
  text = once(text, '\t\t_mount_root "${dev}" "/mnt" "${retry}" 1', '\t\t_mount_root "${dev}" "/mnt" "${retry}" 0')
  head, _, tail = text.partition('# NetworkManager supplies DNS after the RAM etc overlay is mounted.\n')
  text = head + 'cp /etc/resolv.conf etc/resolv.conf' + tail.partition('block read-only before PID1" > /dev/kmsg')[2]
  if hashlib.sha256(text.encode()).hexdigest() != initrd_readonly.INIT_SHA256:
    raise ValueError('This is not the reviewed NVIDIA init')
  return text


def disk_init(body):
  """Any NVMe partition may be the root. It is first mounted read-only, with its journal replayed."""
  text = stock_init(body)
  text = once(text, '\noverlayfs_check\n', '\n' + INIT_MARKER + '\noverlayfs_enabled=0\n')
  text = once(text, '\t\t_mount_root "${dev}" "/mnt" "${retry}" 0', '\t\t_mount_root "${dev}" "/mnt" "${retry}" 1')
  text = once(text, 'cp /etc/resolv.conf etc/resolv.conf\n', '')  # The root is read-only here, and resolved owns that file.
  return text.encode()


def disk_initrd(blob):
  members, changed = [], 0
  for name, fields, body in initrd_readonly.entries(blob):
    if name in ('init', './init'):
      body, changed = disk_init(body), changed + 1
    members.append((name, fields, body))
  if changed != 1:
    raise ValueError('Expected one init')
  return initrd_readonly.encode(members)


def boot_config(text, guid):
  text = once(text, 'root=/dev/mmcblk0p1 ', f'root=PARTUUID={guid} ')
  head, middle, _ = text.partition('quiet ro ro')
  if not middle:
    raise ValueError('Unexpected boot arguments')
  return head + 'quiet ro\n'


def power_default(text):
  """The base image has one saved mode number, but the numbers mean different modes on NX and Nano.

  Without a saved number NVIDIA's service picks each board's own file and its default, so the default becomes the full mode."""
  modes = dict(re.findall(r'^< POWER_MODEL ID=(\d+) NAME=(\S+) >', text, re.M))
  best = next((number for wanted in ('MAXN_SUPER', 'MAXN') for number, name in modes.items() if name == wanted), None)
  if best is None:
    return text
  text, count = re.subn(r'^< PM_CONFIG DEFAULT=\d+ >', f'< PM_CONFIG DEFAULT={best} >', text, flags=re.M)
  if count != 1:
    raise ValueError('Unexpected power mode file')
  return text


def ssh_settings():
  """Both cable directions from the start (link_mode.py teaches an older Jetson the second one)."""
  user = jetson_disk.USER
  return once(install.ssh_config(user), f'AllowUsers {user}@192.168.60.1\n', f'AllowUsers {user}@192.168.60.1 {user}@192.168.55.100\n')


def remove(path):
  if path.is_dir() and not path.is_symlink():
    shutil.rmtree(path)
  else:
    path.unlink(missing_ok=True)


def recipe(root, guids, version, policy):
  """Everything besides our bundle. root is a writable view of the base's root file system."""
  files = update.Files(root)
  boot = root / 'boot'
  config = boot_config((boot / 'extlinux/extlinux.conf').read_text(), guids[APP])
  for name in ('extlinux.conf', 'extlinux.conf.nv-update-extlinux-backup'):
    files.put('/boot/extlinux/' + name, config)
  files.put('/boot/initrd', disk_initrd((boot / 'initrd').read_bytes()))
  mounts = (f'PARTUUID={guids[APP]} / ext4 defaults,noatime,errors=remount-ro 0 1',
            f'PARTUUID={guids[ESP]} /boot/efi vfat umask=0077,nofail,x-systemd.device-timeout=5s 0 0')
  files.put('/etc/fstab', '\n'.join(mounts) + '\n')
  hosts = (root / 'etc/hosts').read_text()
  old = (root / 'etc/hostname').read_text().strip()
  files.put('/etc/hosts', once(hosts, old, NAME))
  files.put('/etc/hostname', NAME + '\n')
  files.put('/etc/machine-id', '')  # Each disk gets its own.
  files.link('/etc/resolv.conf', '/run/systemd/resolve/stub-resolv.conf')

  for path in [*root.glob('etc/carrot-*.json'), *(root / name for name in (*OLD, *UNUSED))]:
    remove(path)
  units = root / SYSTEMD
  for path in [*units.glob('carrot-*'), *units.glob('*.d/storage.conf'), *units.glob('*.wants/carrot-*')]:
    remove(path)
  for name in (*RETIRED, *QUIET):
    for path in units.glob('*.wants/' + name):
      remove(path)
  for name in RETIRED:
    files.link('/' + SYSTEMD + name, '/dev/null')
  for folder in ('usr/lib/aarch64-linux-gnu', 'usr/local/cuda-12.6'):  # Static copies of the libraries, for compiling only.
    for path in (root / folder).rglob('*.a'):
      if path.is_file() and not path.is_symlink() and path.stat().st_size > 1 << 20 and path.name not in ('libc.a', 'libm-2.35.a'):
        path.unlink()

  for path in (root / 'etc/nvpmodel').glob('nvpmodel_p3767_*.conf'):
    files.put('/etc/nvpmodel/' + path.name, power_default(path.read_text()), stat.S_IMODE(path.stat().st_mode))
  for name in ('etc/nvpmodel.conf', 'var/lib/nvpmodel/status', 'var/lib/nvpmodel/conf_file_path'):
    remove(root / name)

  if hashlib.sha256(policy).hexdigest() != update.POLICY_SHA:
    raise ValueError('Unexpected USB-C program')
  files.put(update.WIRING + '/usbc_policy.py', policy)
  files.put(update.WIRING + '/sshd_config', ssh_settings())
  files.put(update.WIRING + '/acc-usb', '')
  files.put('/etc/hl-jetson-image.json', json.dumps({'version': version}) + '\n')
  for name in ('models', 'engines'):
    files.folder('/mnt/data/jetlink/' + name)


KEY_FILES = re.compile('|'.join((r'etc/ssh/ssh_host_.*', r'.*/authorized_keys2?', r'.*/id_(rsa|ecdsa|ed25519)', r'.*\.(psk|ovpn)',
                                 r'opt/hl-jetson-usb/(host_key|identity|recovery.*)', r'etc/NetworkManager/system-connections/.+')))


def check_tree(root, guids):
  """Before anything is packed: nothing private, nothing half there."""
  problems = ['blocked: ' + name for name in update.blockers(update.Files(root))]
  for folder, names, files in os.walk(root):
    relative = os.path.relpath(folder, root)
    for name in files:
      path = os.path.normpath(os.path.join(relative, name))
      if KEY_FILES.fullmatch(path):
        problems.append('private: ' + path)
    names[:] = [name for name in names if not os.path.islink(os.path.join(folder, name))]
  units = root / SYSTEMD
  for path in units.glob('*.wants/*'):
    target = os.readlink(path) if path.is_symlink() else None
    if target is not None and target != '/dev/null':
      inside = root / target[1:] if target.startswith('/') else path.parent / target
      if not inside.exists() and not inside.is_symlink() and path.name.startswith(('hl-', 'jetlink')):
        problems.append('dangling: ' + str(path.relative_to(root)))
  if any('carrot-protected-storage' in path.read_text(errors='replace') for path in units.rglob('*.conf')):
    problems.append('still needs the read-only card service')
  for name, count in guid_places().items():
    if (root / name).read_text().count(guids[APP]) != count:
      problems.append('root identifier: ' + name)
  if (root / 'etc/fstab').read_text().count(guids[ESP]) != 1:
    problems.append('boot identifier')
  if problems:
    raise ValueError('; '.join(problems))


def guid_places():
  return {'boot/extlinux/extlinux.conf': 1, 'boot/extlinux/extlinux.conf.nv-update-extlinux-backup': 1, 'etc/fstab': 1}


# ---- The file system and its pieces

def needed_blocks(root):
  """4 KiB blocks for every file, with room for the tree itself."""
  total, seen = 0, set()
  for folder, names, files in os.walk(root):
    for name in (*names, *files):
      row = os.lstat(os.path.join(folder, name))
      if (row.st_dev, row.st_ino) not in seen:
        seen.add((row.st_dev, row.st_ino))
        total += 1 + (row.st_size + PAGE - 1) // PAGE
  return total


def filesystem_size(blocks):
  size = int(blocks * PAGE * 1.03) + SPARE
  return -(-size // (128 << 20)) * (128 << 20)


def make_filesystem(root, path, size):
  path.unlink(missing_ok=True)
  # Features that the comma's 4.9 and the Jetson's 5.15 kernels know. Every inode table is written, because the disk is not blank.
  run('mke2fs', '-q', '-F', '-t', 'ext4', '-b', str(PAGE), '-I', '256', '-m', '0', '-J', 'size=128', '-O', '^orphan_file,^metadata_csum_seed',
      '-E', 'lazy_itable_init=0,lazy_journal_init=0,root_owner=0:0', '-d', str(root), str(path), str(size // 1024) + 'k')
  run('e2fsck', '-fn', str(path))


def free_ranges(listing):
  """The free blocks in dumpe2fs' output, as (first, last)."""
  found = []
  for line in re.findall(r'^  Free blocks: (.*)$', listing, re.M):
    for part in filter(None, (part.strip() for part in line.split(','))):
      first, _, last = part.partition('-')
      found.append((int(first), int(last or first)))
  return sorted(found)


def used_extents(free, count, base):
  """Used blocks as byte extents on the disk. Small holes are included."""
  extents, position = [], 0
  for first, last in [*free, (count, count)]:
    if first > position:
      start, length = position * PAGE, (first - position) * PAGE
      if extents and start - sum(extents[-1]) <= GAP:
        extents[-1][1] = start + length - extents[-1][0]
      else:
        extents.append([start, length])
    position = last + 1
  return [[base + start, length] for start, length in extents]


def cut(extents, limit=PIECE):
  """Extents grouped into pieces of at most limit bytes, in disk order."""
  pieces, current, room = [], [], limit
  for offset, length in extents:
    while length:
      part = min(length, room)
      current.append([offset, part])
      offset, length, room = offset + part, length - part, room - part
      if not room:
        pieces.append(current)
        current, room = [], limit
  return pieces + ([current] if current else [])


def pack(sources, extents, folder, level):
  """sources: [(first disk byte, end, file)] in order. Returns the piece's row for the list."""
  import zstandard
  parts = []
  for offset, length in extents:
    start, _, path = next(row for row in sources if row[0] <= offset < row[1])
    with open(path, 'rb') as stream:
      stream.seek(offset - start)
      data = stream.read(length)
    parts.append(data.ljust(length, b'\0'))  # A sparse file may end early.
  raw = b''.join(parts)
  packed = zstandard.ZstdCompressor(level=level).compress(raw)
  name = hashlib.sha256(packed).hexdigest()
  (folder / (name + '.zst')).write_bytes(packed)
  return {'sha256': hashlib.sha256(raw).hexdigest(), 'packed_sha256': name, 'size': len(raw), 'packed_size': len(packed), 'extents': extents}


def partitions(found):
  rows = []
  for row in sorted(found, key=lambda row: row['start']):
    if row['name'] not in DROPPED:
      rows.append({**row, 'end': layout.GROW} if row['number'] == APP else row)
  if layout.validate(rows)['number'] != APP:
    raise ValueError('The root partition must be last')
  return rows


# ---- One run

@contextlib.contextmanager
def writable_view(base, start, size, work):
  """The base's root file system with our changes beside it. The base image itself stays as downloaded."""
  lower, upper, other, merged = (work / name for name in ('lower', 'upper', 'other', 'merged'))
  for path in (upper, other):
    remove(path)
  for path in (lower, upper, other, merged):
    path.mkdir(parents=True, exist_ok=True)
  run('mount', '-t', 'ext4', '-o', f'ro,noload,loop,offset={start},sizelimit={size}', str(base), str(lower))
  try:
    run('mount', '-t', 'overlay', 'overlay', '-o', f'lowerdir={lower},upperdir={upper},workdir={other}', str(merged))
    try:
      merged.chmod(0o755)
      yield merged
    finally:
      run('umount', str(merged))
  finally:
    run('umount', str(lower))


def tree(root):
  """What must survive packing, for every path."""
  rows, first = {}, {}
  for folder, names, files in os.walk(root):
    for name in ('.', *names, *files):
      if name == '.' and folder != str(root):
        continue
      path = os.path.join(folder, name)
      row = os.lstat(path)
      relative = os.path.relpath(path, root)
      if relative == 'lost+found':
        continue
      content = None
      if stat.S_ISLNK(row.st_mode):
        content = os.readlink(path)
      elif stat.S_ISREG(row.st_mode):
        key = (row.st_dev, row.st_ino)
        if key not in first:
          with open(path, 'rb') as stream:
            first[key] = hashlib.file_digest(stream, 'sha256').hexdigest()
        content = first[key]
      attributes = {key: os.getxattr(path, key, follow_symlinks=False) for key in os.listxattr(path, follow_symlinks=False)}
      rows[relative] = (row.st_mode, row.st_uid, row.st_gid, None if stat.S_ISDIR(row.st_mode) else row.st_size, int(row.st_mtime), content, attributes)
  rows.pop('lost+found', None)
  return {name: row for name, row in rows.items() if not name.startswith('lost+found/')}


def compare(root, path, work):
  """Read the new file system back through the kernel and compare every file with the source."""
  folder = work / 'check'
  folder.mkdir(exist_ok=True)
  run('mount', '-t', 'ext4', '-o', 'ro,loop', str(path), str(folder))
  try:
    with concurrent.futures.ThreadPoolExecutor(2) as pool:
      old, new = pool.map(tree, (root, folder))
  finally:
    run('umount', str(folder))
  different = sorted(name for name in old.keys() | new.keys() if old.get(name) != new.get(name) and name != '.')
  if different:
    raise ValueError(f'{len(different)} paths differ, for example {different[:5]}')
  return len(old)


def say(*text):
  print(*text, flush=True)


def build(base, bundle, work, version, level, workers):
  if not re.fullmatch(r'[0-9][0-9a-z.-]{3,30}', version):
    raise ValueError('Invalid version')
  out = work / 'out'
  final = out / 'image' / version  # Earlier versions stay: a comma may still be in the middle of one.
  if final.exists():
    raise ValueError('This version exists already')
  with base.open('rb') as stream:
    found = layout.parse(stream.read(layout.HEAD))
  rows = partitions(found['partitions'])
  app = next(p for p in found['partitions'] if p['number'] == APP)
  start = app['start'] * layout.SECTOR
  guids = {p['number']: p['guid'] for p in rows}
  filesystem = work / 'root.ext4'
  with writable_view(base, start, (app['end'] + 1 - app['start']) * layout.SECTOR, work) as root:
    recipe(root, guids, version, (HERE / 'usbc_policy').read_bytes())
    with bundle.open('rb') as stream:
      release = update.install_offline(root, stream)
    remove(root / 'opt/hl-jetson/trash')
    check_tree(root, guids)
    blocks = needed_blocks(root)
    size = filesystem_size(blocks)
    say('Files:', blocks * PAGE >> 20, 'MiB. File system:', size >> 20, 'MiB')
    make_filesystem(root, filesystem, size)
    say('Same after packing:', compare(root, filesystem, work), 'paths')

  listing = subprocess.run(['dumpe2fs', str(filesystem)], check=True, text=True, capture_output=True, env={**os.environ, 'LC_ALL': 'C'}).stdout
  count = int(re.search(r'^Block count:\s+(\d+)$', listing, re.M)[1])
  free = free_ranges(listing)
  if count * PAGE != size or sum(last - first + 1 for first, last in free) != int(re.search(r'^Free blocks:\s+(\d+)$', listing, re.M)[1]):
    raise ValueError('Unexpected file system layout')
  boot_end = max(p['end'] for p in rows if p['number'] != APP) + 1
  boot_end = -(-boot_end // 8) * 8 * layout.SECTOR
  extents = [[layout.HEAD, boot_end - layout.HEAD], *used_extents(free, count, start)]
  pieces = cut(extents)
  folder = out / 'unfinished'
  remove(folder)
  folder.mkdir(parents=True)
  sources = [(0, start, base), (start, start + size, filesystem)]
  packed = []
  with concurrent.futures.ThreadPoolExecutor(workers) as pool:
    for index, row in enumerate(pool.map(lambda piece: pack(sources, piece, folder, level), pieces)):
      packed.append(row)
      if index % 32 == 0:
        say('Packed', index + 1, 'of', len(pieces))
  manifest = {'format': 1, 'version': version, 'partitions': rows, 'root': APP, 'root_size': size, 'esp': ESP,
              'root_guid_in': guid_places(), 'components': release['components'], 'pieces': packed}
  data = json.dumps(manifest, separators=(',', ':')).encode()
  (folder / 'manifest.json').write_bytes(data)
  pinned = {'format': 1, 'version': version, 'manifest': hashlib.sha256(data).hexdigest()}
  jetson_disk.check_manifest(data, pinned)
  pinned.update(download=sum({row['packed_sha256']: row['packed_size'] for row in packed}.values()), smallest=jetson_disk.smallest_disk(manifest))
  (out / 'jetson_image.new').write_text(json.dumps(pinned, indent=2) + '\n')  # Everything that may fail comes before the renames.
  final.parent.mkdir(exist_ok=True)
  folder.rename(final)
  (out / 'jetson_image.new').replace(out / 'jetson_image.json')
  say('Pieces:', len(packed), 'raw', sum(row['size'] for row in packed) >> 20, 'MiB, packed', pinned['download'] >> 20, 'MiB')
  return pinned


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('base', type=Path)
  parser.add_argument('bundle', type=Path)
  parser.add_argument('work', type=Path)
  parser.add_argument('version')
  parser.add_argument('--level', type=int, default=12)
  parser.add_argument('--workers', type=int, default=2)
  args = parser.parse_args()
  if os.geteuid() != 0 or not sys.platform.startswith('linux'):
    parser.error('Run as root on Linux')
  os.umask(0o022)
  args.work.mkdir(parents=True, exist_ok=True)
  print(json.dumps(build(args.base, args.bundle, args.work.resolve(), args.version, args.level, args.workers), indent=2))


if __name__ == '__main__':
  main()
