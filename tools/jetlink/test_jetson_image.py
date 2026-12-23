"""The image builder's own steps on a small folder. Mounting and packing a real base image is tested on Linux separately."""
import gzip
import hashlib
import json
import os
import random

import pytest

from tools.jetlink import disk_layout as layout, initrd_readonly, jetson_disk  # noqa: TID251 - top-level JetLink tools
from tools.jetlink.jetson_image import build_image as build  # noqa: TID251
from tools.jetlink.jetson_v3 import update  # noqa: TID251

zstandard = pytest.importorskip('zstandard')
GUIDS = {1: 'd3fb8cf2-60ea-44b1-bec1-63a7417719cf', 10: '07fe3834-0000-4000-8000-00000000000a'}
PAGE = build.PAGE
STOCK = """#!/bin/bash
_mount_root () {
\tif [ "${readonly}" -eq 1 ]; then
\t\t\tmount -r "${dev}" "${mnt}"
\tfi
\t\t_mount_root "${dev}" "/mnt" "${retry}" 0
}

overlayfs_check
rootdev="mmcblk0p1"

cd /usr/sbin; something
cp /etc/resolv.conf etc/resolv.conf
exec chroot . /sbin/init 2;
"""
CONFIG = """TIMEOUT 10
DEFAULT primary
LABEL primary
      LINUX /boot/Image
      INITRD /boot/initrd
      APPEND ${cbootargs} root=/dev/mmcblk0p1 rootwait rootfstype=ext4 console=tty0 quiet ro ro

# note
cma=1536M
"""
NX = '# < PM_CONFIG DEFAULT=default_mode >\n< POWER_MODEL ID=0 NAME=MAXN_SUPER >\n< POWER_MODEL ID=2 NAME=15W >\n< PM_CONFIG DEFAULT=4 >\n'
NANO = '< POWER_MODEL ID=0 NAME=15W >\n< POWER_MODEL ID=2 NAME=MAXN_SUPER >\n< PM_CONFIG DEFAULT=1 >\n'
POLICY = (build.HERE / 'usbc_policy').read_bytes()


@pytest.fixture
def base(tmp_path, monkeypatch):
  """What our steps look for in the base image, after the read-only card's changes."""
  monkeypatch.setattr(initrd_readonly, 'INIT_SHA256', hashlib.sha256(STOCK.encode()).hexdigest())
  root = tmp_path / 'root'
  members = [('init', [7] * 13, initrd_readonly.patch_init(STOCK.encode())), ('bin/x', [1] * 13, b'other'), ('TRAILER!!!', [0] * 13, b'')]
  units = 'etc/systemd/system/'
  files = {
    'boot/extlinux/extlinux.conf': CONFIG, 'boot/initrd': initrd_readonly.encode(members), 'etc/fstab': '/dev/root / ext4 ro,noload 0 0\n',
    'etc/hosts': '127.0.0.1 localhost\n127.0.1.1 carrot-jetson\n', 'etc/hostname': 'carrot-jetson\n', 'etc/machine-id': '',
    'etc/nv_tegra_release': '# R36 (release), REVISION: 4.7, GCID: 1\n', 'etc/carrot-jetlink-protected.json': '{}', 'etc/carrot-jetlink-image.json': '{}',
    'etc/nvpmodel/nvpmodel_p3767_0000_super.conf': NX, 'etc/nvpmodel/nvpmodel_p3767_0003_super.conf': NANO, 'var/lib/nvpmodel/status': 'pmode:0002',
    'opt/carrot-jetlink/cache/models/old.onnx': 'x', 'opt/carrot-jetlink/venv/bin/python3': 'x', 'usr/local/lib/carrot-jetlink/usbc_host.py': 'x',
    'usr/lib/aarch64-linux-gnu/libbig.a': bytes((1 << 20) + 1), 'usr/lib/aarch64-linux-gnu/libsmall.a': 'x', 'usr/lib/aarch64-linux-gnu/libbig.so': 'x',
    'usr/local/cuda-12.6/lib/libcuda_static.a': bytes(2 << 20), 'opt/nvidia/nsight-compute/ncu': 'x',
    units + 'carrot-jetlink.service': 'x', units + 'carrot-jetlink.service.d/storage.conf': 'x', units + 'carrot-jetlink-update-stage.timer': 'x',
    units + 'nv.service': 'x', units + 'nv.service.d/storage.conf': '[Unit]\nRequires=carrot-protected-storage.service\n',
    units + 'nv.service.d/keep.conf': '[Unit]\n', 'lib/systemd/system/ssh.service': 'x'}
  links = {'etc/resolv.conf': '../run/resolvconf/resolv.conf', 'etc/nvpmodel.conf': '/etc/nvpmodel/nvpmodel_p3767_0003_super.conf',
           'opt/carrot-jetlink/current': 'releases/1', units + 'sshd.service': '/lib/systemd/system/ssh.service',
           units + 'multi-user.target.wants/ssh.service': '/lib/systemd/system/ssh.service', units + 'multi-user.target.wants/nv.service': '../nv.service',
           units + 'multi-user.target.wants/carrot-jetlink.service': '../carrot-jetlink.service', units + 'timers.target.wants/apt-daily.timer': '/x',
           units + 'local-fs-pre.target.wants/carrot-protected-storage.service': '../carrot-protected-storage.service'}
  for name, data in files.items():
    (root / name).parent.mkdir(parents=True, exist_ok=True)
    (root / name).write_bytes(data if isinstance(data, bytes) else data.encode())
  for name, target in links.items():
    (root / name).parent.mkdir(parents=True, exist_ok=True)
    (root / name).symlink_to(target)
  return root


def test_base_becomes_our_image(base):
  build.recipe(base, GUIDS, '1.0.0', POLICY)
  build.check_tree(base, GUIDS)
  config = (base / 'boot/extlinux/extlinux.conf').read_text()
  assert config.endswith(f'root=PARTUUID={GUIDS[1]} rootwait rootfstype=ext4 console=tty0 quiet ro\n') and 'cma' not in config
  assert (base / 'boot/extlinux/extlinux.conf.nv-update-extlinux-backup').read_text() == config
  names = {path.relative_to(base).as_posix() for path in base.rglob('*')}
  assert not [name for name in names if 'carrot' in name and not name.startswith('opt/carrot-jetlink')]
  assert 'opt/carrot-jetlink/venv/bin/python3' in names and 'opt/carrot-jetlink/cache' not in names and 'opt/carrot-jetlink/current' not in names
  units = 'etc/systemd/system/'
  assert {units + 'nv.service.d/keep.conf', units + 'multi-user.target.wants/nv.service'} <= names
  assert units + 'multi-user.target.wants/ssh.service' not in names and units + 'timers.target.wants/apt-daily.timer' not in names
  assert {os.readlink(base / units / name) for name in build.RETIRED} == {'/dev/null'}
  assert {'usr/lib/aarch64-linux-gnu/libsmall.a', 'usr/lib/aarch64-linux-gnu/libbig.so'} <= names
  assert not {'usr/lib/aarch64-linux-gnu/libbig.a', 'usr/local/cuda-12.6/lib/libcuda_static.a', 'opt/nvidia/nsight-compute'} & names
  assert 'carrot' not in (base / 'etc/hosts').read_text() and (base / 'etc/hostname').read_text() == 'hl-jetson\n'
  assert 'AllowUsers jetlink@192.168.60.1 jetlink@192.168.55.100\n' in (base / 'opt/hl-jetson-usb/sshd_config').read_text()
  assert (base / 'mnt/data/jetlink/models').is_dir() and update.blockers(update.Files(base)) == []


def test_each_board_starts_in_its_own_full_power_mode(base):
  build.recipe(base, GUIDS, '1.0.0', POLICY)
  folder = base / 'etc/nvpmodel'
  assert '\n< PM_CONFIG DEFAULT=0 >' in (folder / 'nvpmodel_p3767_0000_super.conf').read_text()
  assert '\n< PM_CONFIG DEFAULT=2 >' in (folder / 'nvpmodel_p3767_0003_super.conf').read_text()
  assert '# < PM_CONFIG DEFAULT=default_mode >' in (folder / 'nvpmodel_p3767_0000_super.conf').read_text()
  # Neither the other board's file nor its saved number may survive: NVIDIA's service keeps both if they exist.
  assert not os.path.lexists(base / 'etc/nvpmodel.conf') and not (base / 'var/lib/nvpmodel/status').exists()
  assert build.power_default('< POWER_MODEL ID=0 NAME=15W >\n< PM_CONFIG DEFAULT=1 >\n').endswith('DEFAULT=1 >\n')


def test_first_mount_no_longer_depends_on_the_card(base):
  build.recipe(base, GUIDS, '1.0.0', POLICY)
  members = {name: (fields, body) for name, fields, body in initrd_readonly.entries((base / 'boot/initrd').read_bytes())}
  init = members['init'][1].decode()
  assert members['bin/x'][1] == b'other' and list(members) == ['init', 'bin/x', 'TRAILER!!!']
  assert 'if [ "${rootdev}" != "mmcblk0p1" ]' not in init and 'setro' not in init and 'noload' not in init and 'resolv.conf' not in init
  assert '\noverlayfs_enabled=0\n' in init and '"/mnt" "${retry}" 1' in init and '\t\t\tmount -r "${dev}" "${mnt}"' in init
  assert 'exec chroot . /sbin/init 2;' in init and 'cd /usr/sbin; something' in init


def test_an_unknown_init_is_refused(base):
  with pytest.raises(ValueError):
    build.disk_init(STOCK.encode())
  changed = initrd_readonly.patch_init(STOCK.encode()).replace(b'something', b'anything')
  with pytest.raises(ValueError, match='reviewed'):
    build.disk_init(changed)
  with pytest.raises(ValueError):
    build.disk_initrd(gzip.compress(b'nothing'))


@pytest.mark.parametrize(('name', 'word'), [
  ('etc/ssh/ssh_host_ed25519_key', 'private'), ('home/jetlink/.ssh/authorized_keys', 'private'), ('opt/hl-jetson-usb/host_key', 'private'),
  ('etc/NetworkManager/system-connections/home.nmconnection', 'private'), ('etc/carrot-jetlink-protected.json', 'blocked'),
  ('etc/systemd/system/nv.service.d/other.conf', 'card')])
def test_nothing_private_or_unfinished_is_packed(base, name, word):
  build.recipe(base, GUIDS, '1.0.0', POLICY)
  (base / name).parent.mkdir(parents=True, exist_ok=True)
  (base / name).write_text('Requires=carrot-protected-storage.service')
  with pytest.raises(ValueError, match=word):
    build.check_tree(base, GUIDS)


def test_the_wrong_usb_program_is_refused(base):
  with pytest.raises(ValueError, match='USB-C'):
    build.recipe(base, GUIDS, '1.0.0', POLICY + b'\n')


def test_free_blocks_are_read_from_every_group():
  listing = """Group 0: (Blocks 0-32767)
  Free blocks: 100-199, 300, 400-32767
  Free inodes: 5-9
Group 1:
  Free blocks: 
Group 2:
  Free blocks: 70000-70001
"""
  assert build.free_ranges(listing) == [(100, 199), (300, 300), (400, 32767), (70000, 70001)]


def test_every_used_block_is_inside_the_pieces():
  source = random.Random(3)
  count = 200000
  free, position = [], 0
  while position < count:
    position += source.randrange(1, 900)
    last = min(count - 1, position + source.choice((0, 3, 63, 64, 5000)))
    if position < count:
      free.append((position, last))
    position = last + 1
  base = 3188736 * 512
  extents = build.used_extents(free, count, base)
  covered = set()
  end = 0
  for start, length in extents:
    assert start >= end and start % PAGE == 0 and length % PAGE == 0 and length > 0
    end = start + length
    covered.update(range((start - base) // PAGE, (end - base) // PAGE))
  assert set(range(count)) - {n for first, last in free for n in range(first, last + 1)} <= covered <= set(range(count))
  pieces = build.cut([[1 << 20, 100 << 20], *extents])
  assert [sum(length for _, length in piece) for piece in pieces[:-1]] == [build.PIECE] * (len(pieces) - 1)
  joined = [extent for piece in pieces for extent in piece]
  assert sum(length for _, length in joined) == (100 << 20) + sum(length for _, length in extents)


def test_pieces_carry_the_bytes_of_both_sources(tmp_path):
  boot, root = tmp_path / 'boot', tmp_path / 'root'
  boot.write_bytes(random.Random(1).randbytes(8 * PAGE))
  root.write_bytes(random.Random(2).randbytes(3 * PAGE))  # The rest is a hole at the end of a sparse file.
  sources = [(0, 8 * PAGE, boot), (8 * PAGE, 16 * PAGE, root)]
  row = build.pack(sources, [[4 * PAGE, PAGE], [9 * PAGE, 4 * PAGE]], tmp_path, 3)
  raw = zstandard.ZstdDecompressor().decompress((tmp_path / (row['packed_sha256'] + '.zst')).read_bytes())
  assert raw == boot.read_bytes()[4 * PAGE:5 * PAGE] + root.read_bytes()[PAGE:] + bytes(2 * PAGE)
  assert hashlib.sha256(raw).hexdigest() == row['sha256'] and row['size'] == 5 * PAGE


def test_only_the_state_partitions_are_dropped():
  linux = '0fc63daf-8483-4772-8e79-3d69d8477de4'
  found = [{'number': n, 'name': name, 'type': linux, 'guid': linux, 'start': start, 'end': end, 'attributes': 0} for n, name, start, end in (
    (1, 'APP', 3188736, 50329599), (2, 'A_kernel', 2048, 133119), (10, 'esp', 827392, 958463), (16, 'CARROT_SETUP', 3057664, 3188735),
    (17, 'CARROT_DATA', 50331648, 83884031))]
  rows = build.partitions(found)
  assert [row['number'] for row in rows] == [2, 10, 1] and rows[-1]['end'] == layout.GROW
  found[4]['name'] = 'OTHER'
  with pytest.raises(ValueError):
    build.partitions(found)


def test_released_image_is_well_formed():
  """The pinned file in this repository, once an image has been released."""
  if not jetson_disk.RELEASE.exists():
    pytest.skip('No image released yet')
  value = json.loads(jetson_disk.RELEASE.read_text())
  assert jetson_disk.load_release() == value and value['download'] > 1 << 30 and value['smallest'] > 8 << 30
