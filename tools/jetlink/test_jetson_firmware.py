"""An SSD that raises the boot firmware of an old Jetson. The program on the Jetson itself runs in virtual machines: jetson_firmware/vm/run.py."""
import ctypes
import gc
import hashlib
import importlib.util
import io
import itertools
import json
import os
from pathlib import Path
import random
import re
import shutil
import struct
import subprocess
import tarfile
import threading
import tracemalloc
import types

import pytest

from tools.jetlink import disk_layout as layout, image_download, image_store, jetson_disk as disk, jetson_firmware as firmware  # noqa: TID251
from tools.jetlink.test_jetson_disk import INFO, LINUX, Image, image, prepared  # noqa: F401, TID251

zstandard = pytest.importorskip('zstandard')
_spec = importlib.util.spec_from_file_location('hlboot_build', firmware.PROGRAM.parent / 'build.py')  # Beside a module of the same name
build = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(build)
MIB = 1 << 20
ESP = 'c12a7328-f81f-11d2-ba4b-00a0c93ec93b'
CONFIG = json.loads(firmware.CONFIG.read_text())
LAUNCHER = b'MZ' + bytes(58) + struct.pack('<I', 64) + b'PE\0\0\x64\xaa' + random.Random(5).randbytes(5000)
# The boot partition and the spare one, both just large enough for FAT32, where the images have them.
SMALL = 40 * MIB
PLACES = [
  {'number': 1, 'name': 'APP', 'type': LINUX, 'guid': '11111111-1111-1111-1111-111111111111', 'start': 2048 + 4 * 2048 + 2 * SMALL // 512, 'end': layout.GROW},
  {'number': 2, 'name': 'A_kernel', 'type': LINUX, 'guid': '22222222-2222-2222-2222-222222222222', 'start': 2048, 'end': 4095},
  {'number': 10, 'name': 'esp', 'type': ESP, 'guid': '33333333-3333-3333-3333-333333333333', 'start': 4096, 'end': 4095 + SMALL // 512},
  {'number': 13, 'name': 'esp_alt', 'type': LINUX, 'guid': '44444444-4444-4444-4444-444444444444', 'start': 6144 + SMALL // 512,
   'end': 6143 + 2 * SMALL // 512},
]
MANIFEST = {'format': 1, 'version': '1.0-test', 'root': 1, 'esp': 10, 'root_size': MIB, 'partitions': PLACES, 'pieces': [], 'root_guid_in': {}}


def package(files, inside='zst', padding=0):
  """A Debian package."""
  plain = io.BytesIO()
  with tarfile.open(fileobj=plain, mode='w') as archive:
    for name, data in files:
      entry = tarfile.TarInfo('./' + name)
      entry.size = len(data)
      archive.addfile(entry, io.BytesIO(data))
  body = zstandard.ZstdCompressor().compress(plain.getvalue())
  out = b'!<arch>\n'
  for name, data in (('debian-binary', b'2.0\n'), ('control.tar.zst', b'odd'), ('data.tar.' + inside, body)):
    out += f'{name:16}{0:<12}{0:<6}{0:<6}{100644:<8}{len(data):<10}`\n'.encode() + data + b'\n' * (len(data) % 2)
  return out + bytes(padding)


@pytest.fixture
def files(monkeypatch):
  """Two small files instead of NVIDIA's, in packages, with something large behind the second."""
  rand = random.Random(9)
  data = [rand.randbytes(90001), rand.randbytes(70000)]
  packages = {}
  rows = []
  for number, (content, original) in enumerate(zip(data, CONFIG['capsules'], strict=True)):
    url = f'https://nvidia.example/{number}.deb'
    packages[url] = package([('usr/share/doc/a', b'a' * 700), (original['member'], content), ('usr/z', rand.randbytes(3 * MIB))])
    rows.append({**original, 'package': url, 'size': len(content), 'sha256': hashlib.sha256(content).hexdigest(), 'packed_size': len(content),
                 'packed_sha256': hashlib.sha256(content).hexdigest(), 'suffix': 'cap', 'download': 100000})
  monkeypatch.setattr(firmware, 'capsules', lambda: rows)
  return types.SimpleNamespace(data=data, packages=packages, rows=rows)


# ---- The program itself

def test_the_program_was_built_from_this_source():
  """Build it again with jetson_firmware/build.py after a change."""
  data = firmware.PROGRAM.read_bytes()
  assert firmware.arm_program(data) and build.source().encode() in data
  assert all(bytes.fromhex(capsule['sha256']) in data for capsule in CONFIG['capsules'])
  at = struct.unpack_from('<I', data, 60)[0]
  assert struct.unpack_from('<H', data, at + 24 + 68)[0] == 10                         # An application for UEFI
  assert not struct.unpack_from('<H', data, at + 22)[0] & 1                            # that can be loaded anywhere


@pytest.fixture(scope='module')
def rules(tmp_path_factory):
  """decide.h for this computer."""
  compiler = shutil.which('clang') or shutil.which('cc')
  if compiler is None:
    pytest.skip('no C compiler')
  folder = tmp_path_factory.mktemp('rules')
  (folder / 'capsules.h').write_text(build.header(CONFIG))
  (folder / 'rules.c').write_text('''
#include "decide.h"
#pragma GCC diagnostic ignored "-Wunused-function"
unsigned judge(u32 version, u32 lowest, const char *part, u32 first, u32 second, int same_disk, u32 trouble, char *status) {
  facts_t facts = {version, lowest, 0x230500, 3, "", trouble, {{1, 2, 3, 4, 5, 6, 7, 8}, {first, second}},
                   {1, 2, 3, 4, 5, 6, 7, same_disk ? 8 : 9}};
  if (part) board_name(part, facts.board);
  plan_t plan = decide(&facts);
  describe(status, &facts, &plan);
  return plan.state | plan.why << 8 | plan.capsule << 16;
}
int kit(const char *value, u64 size) { return kit_name(value, size); }
void digest(const u8 *data, u64 size, u64 step, u8 *out) {
  sha_t sha;
  sha_begin(&sha);
  for (u64 at = 0; at < size; at += step) sha_add(&sha, data + at, size - at < step ? size - at : step);
  sha_end(&sha, out);
}
''')
  library = folder / 'rules.so'
  subprocess.run([compiler, '-shared', '-fPIC', '-fshort-wchar', '-Wno-unused-function', '-fsanitize=undefined', '-fno-sanitize-recover=all',
                  '-I', str(folder), '-I', str(firmware.PROGRAM.parent), str(folder / 'rules.c'), '-o', str(library)], check=True)
  return ctypes.CDLL(str(library))


def test_a_ready_board_tells_whether_this_ssd_has_updated_it(rules):
  """The web settings must not call the update of another board of the same kind that of this one."""
  for tried, same_disk, expected in (((1, 1), 1, '1'), ((0, 2), 1, '2'), ((3, 0), 1, '0'), ((1, 1), 0, '0')):
    status = ctypes.create_string_buffer(firmware.BLOCK)
    rules.judge(build.number('36.4.3'), 0, NANO.encode(), *tried, same_disk, 0, status)
    assert firmware.parse(status.raw)['state'] == 'ready' and firmware.parse(status.raw)['try'] == expected


NANO, SUPER, NX, NANO_4GB = '699-13767-0005-300 K.2', '699-13767-0005-301 A.1', '699-13767-0000-300 K.2', '699-13767-0004-300 K.2'


def judge(rules, version, part=NANO, lowest='0.0.0', tried=(0, 0), same_disk=True, trouble=0):
  status = ctypes.create_string_buffer(firmware.BLOCK)
  value = rules.judge(build.number(version), build.number(lowest), part and part.encode(), *tried, int(same_disk), trouble, status)
  report = firmware.parse(status.raw)
  assert report['firmware'] == version and report['last'] == '35.5.0:3' and report['program'] == build.source()
  assert status.raw.endswith(b'\n') and status.raw.isascii()
  assert report['state'] == ('ready', 'updating', 'refused')[value & 255]
  return report['state'], report['reason'] or report['target'] or None


@pytest.mark.parametrize('version,expected', [
  ('35.2.1', ('refused', 'version-other')), ('35.3.0', ('updating', '35.5.0')), ('35.3.1', ('updating', '35.5.0')), ('35.4.1', ('updating', '35.5.0')),
  ('35.5.0', ('updating', '36.4.3')), ('35.6.0', ('updating', '36.4.3')), ('35.6.2', ('updating', '36.4.3')), ('35.6.3', ('refused', 'version-other')),
  ('35.6.5', ('refused', 'version-other')), ('0.0.0', ('refused', 'version-unknown')), ('0.0.1', ('refused', 'version-other')),
  ('32.7.1', ('refused', 'version-other')), ('36.0.0', ('ready', None)), ('36.4.3', ('ready', None)), ('36.5.2', ('ready', None)),
  ('38.4.0', ('ready', None)), ('39.2.0', ('ready', None))])
def test_only_known_versions_are_raised_and_none_is_lowered(rules, version, expected):
  assert judge(rules, version) == expected


def test_only_the_module_that_both_files_are_for(rules):
  assert judge(rules, '35.3.1', SUPER) == ('updating', '35.5.0')
  for part in (NX, NANO_4GB, '699-13767-0003-300', '699-13701-0005-500', '699-13767-0005'[:13] + '1' + '-300'):
    assert judge(rules, '35.3.1', part) == ('refused', 'board-other'), part
    assert judge(rules, '36.4.3', part) == ('ready', None)
  for part in (None, '', '900-13767-0005-300', '699-1376x-0005-300', '699', ' 699-13767-0005-300', '699013767-0005-300', '699-13767/0005-300',
               '699-13767-00055300', '3767-0005-300', 'x' * 14):
    assert judge(rules, '35.5.0', part) == ('refused', 'board-unknown'), part


def test_it_does_not_try_forever(rules):
  for count, expected in ((0, 'updating'), (2, 'updating'), (3, 'refused'), (9, 'refused')):
    assert judge(rules, '35.3.1', tried=(count, 0))[0] == expected and judge(rules, '35.5.0', tried=(0, count))[0] == expected
  assert judge(rules, '35.5.0', tried=(3, 0)) == ('updating', '36.4.3')                 # The next one has its own three
  assert judge(rules, '35.3.1', tried=(3, 1)) == ('refused', 'gave-up')                 # that do not give the first one new ones,
  assert judge(rules, '35.3.1', tried=(3, 3), same_disk=False)[0] == 'updating'         # but an SSD that was made again does.


def test_trouble_only_matters_to_a_board_that_would_be_updated(rules):
  reasons = re.search(r'enum \{ (WHY_NONE.*?) \}', (firmware.PROGRAM.parent / 'decide.h').read_text())[1].split(', ')
  for name, word in (('WHY_CARRIER', 'carrier-other'), ('WHY_FILE', 'file'), ('WHY_SETTING', 'setting')):
    trouble = reasons.index(name)
    assert judge(rules, '35.3.1', trouble=trouble) == judge(rules, '35.5.0', trouble=trouble) == ('refused', word)
    assert judge(rules, '36.4.3', trouble=trouble) == ('ready', None)
    assert judge(rules, '35.3.1', NX, trouble=trouble) == ('refused', 'board-other')


@pytest.mark.parametrize('value,expected', [
  ('3767-300-0005-E.1-1-1-jetson-orin-nano-devkit-', True), ('3767-000-0005--1--jetson-orin-nano-devkit-', True),
  ('3767-300-0005-E.1-1-1-jetson-orin-nano-devkit-super-', True), ('3767-300-0005-E.1-1-1-jetson-orin-nano-devkit', True),
  ('3767-300-0005-E.1-1-1-jetson-orin-nano-devkit\0', True), ('3767-300-0005-E.1-1-1-jetson-orin-nano-devkitx-', False),
  ('3767-300-0005-E.1-1-1-boson-orin-nano-', False), ('3767-300-0005-E.1-1-1-my-orin-nano-devkit-', False), ('jetson', False), ('', False)])
def test_another_makers_board_is_known_by_its_name(rules, value, expected):
  assert bool(rules.kit(value.encode(), ctypes.c_uint64(len(value)))) is expected


def test_a_board_that_refuses_the_file_is_not_asked(rules):
  assert judge(rules, '35.3.1', lowest='35.5.0') == ('updating', '35.5.0')
  assert judge(rules, '35.5.0', lowest='36.5.0') == ('refused', 'not-allowed')


def test_sha256(rules):
  rand = random.Random(2)
  for size, step in itertools.product((0, 1, 55, 56, 63, 64, 65, 119, 120, 128, 1000, 4097), (1, 7, 64, 100, 1 << 20)):
    data, out = rand.randbytes(size), ctypes.create_string_buffer(32)
    rules.digest(data, ctypes.c_uint64(size), ctypes.c_uint64(step), out)
    assert out.raw == hashlib.sha256(data).digest(), (size, step)


def test_the_page_has_words_for_every_reason():
  source = (firmware.PROGRAM.parent / 'decide.h').read_text()
  reasons = set(re.findall(r'"([a-z-]+)"', re.search(r'REASONS\[\] = \{(.*?)\};', source, re.S)[1]))
  assert len(reasons) == 12
  for language in ('ko', 'en', 'zh'):
    page = (Path(__file__).parents[2] / f'openpilot/selfdrive/carrot/web/js/translations/{language}.js').read_text()
    assert not [reason for reason in reasons if f' jetson_board_error_{reason.replace("-", "_")}: ' not in page], language


# ---- NVIDIA's packages

def test_a_file_comes_out_of_its_package_without_the_rest(files):
  for row, data in zip(files.rows, files.data, strict=True):
    whole, taken = files.packages[row['package']], []

    def blocks(whole=whole, taken=taken):
      for at in range(0, len(whole), 5000):
        taken.append(at)
        yield whole[at:at + 5000]
    assert b''.join(firmware.unpack(blocks(), row)) == data
    assert taken[-1] < len(whole) // 2


@pytest.mark.parametrize('trouble', ['cut', 'other file', 'other size', 'xz', 'html', 'empty', 'garbage', 'far away'])
def test_another_package_is_refused(files, trouble, monkeypatch):
  row = files.rows[0]
  data = files.packages[row['package']]
  if trouble == 'cut':
    data = data[:60000]
  elif trouble == 'garbage':
    at = data.index(b'\x28\xb5\x2f\xfd')
    data = data[:at] + bytes(3000) + data[at + 3000:]
  elif trouble == 'far away':
    monkeypatch.setattr(firmware, 'UNPACKED_MAX', 100)
  else:
    data = {'other file': package([('opt/other', files.data[0])]), 'other size': package([(row['member'], files.data[0][:-1])]),
            'xz': package([(row['member'], files.data[0])], 'xz'), 'html': b'<html>' + bytes(500), 'empty': b''}[trouble]
  with pytest.raises(ValueError):
    list(firmware.unpack(iter([data[at:at + 999] for at in range(0, len(data), 999)]), row))


# ---- The two partitions

def test_a_partition_can_be_read_back():
  rand = random.Random(4)
  content = {'EFI/BOOT/BOOTAA64.EFI': rand.randbytes(110592), 'EFI/HL/A.TXT': b'x', 'EFI/HL/EMPTY': b'', 'TOP.BIN': rand.randbytes(512),
             **{f'EFI/HL/F{number}': bytes([number]) * 600 for number in range(40)}}
  built = firmware.volume(content, SMALL, 7)
  volume = firmware.Volume(lambda offset, size: bytes(built[offset:offset + size]))
  assert {path: volume.file(path) for path in content} == content
  assert volume.file('EFI/BOOT') is None and volume.file('EFI/HL/A') is None and volume.file('NONE/A.TXT') is None
  check = shutil.which('fsck_msdos', path='/sbin:/usr/sbin') or shutil.which('fsck.fat', path='/sbin:/usr/sbin')
  if check:
    path = Path(os.environ.get('TMPDIR', '/tmp')) / f'hl-volume-{os.getpid()}.img'
    try:
      path.write_bytes(built + bytes(SMALL - len(built)))
      assert subprocess.run([check, '-n', str(path)], capture_output=True).returncode == 0
    finally:
      path.unlink(missing_ok=True)


@pytest.mark.parametrize('content', [{'long-name.txt': b''}, {'lower': b''}, {'A.TOOL': b''}, {'BIG': bytes(41 * MIB)}])
def test_what_does_not_fit_is_not_made(content):
  with pytest.raises(ValueError):
    firmware.volume(content, SMALL, 1)


def test_only_the_used_part_is_made():
  """The whole of a partition would be 64 MB of the comma's memory, twice."""
  built = firmware.volume({'A/B.BIN': bytes(3 * MIB)}, 64 * MIB, 1)
  assert len(built) < 5 * MIB and len(built) % 4096 == 0


def test_garbage_is_no_partition():
  rand = random.Random(6)
  built = firmware.volume({'EFI/HL/STATUS.TXT': bytes(4096)}, SMALL, 1)
  read = lambda data: firmware.Volume(lambda offset, size: bytes(data[offset:offset + size]))  # noqa: E731
  for data in (bytes(SMALL), rand.randbytes(1 << 20)):
    with pytest.raises(ValueError):
      read(data)
  volume = read(built)
  loop = bytearray(built)
  struct.pack_into('<I', loop, volume.fat + 4 * volume.root, volume.root)               # A directory that never ends
  with pytest.raises(ValueError):
    read(loop).file('EFI/HL/STATUS.TXT')


# ---- Onto the SSD

@pytest.fixture
def ssd(tmp_path):
  """As the job leaves it before the table is written: the boot partition of the image is there, everything else is old."""
  path = tmp_path / 'ssd'
  with path.open('wb') as stream:
    stream.truncate(PLACES[0]['start'] * 512 + 40 * MIB)
    stream.seek(PLACES[3]['start'] * 512)
    stream.write(b'\xa5' * MIB)
    stream.seek(PLACES[2]['start'] * 512)
    stream.write(firmware.volume({firmware.BOOT: LAUNCHER}, SMALL, 1))
  device = disk.Device(path, writable=True)
  yield device
  device.close()


def content(device, number):
  start = next(row['start'] for row in PLACES if row['number'] == number)
  return firmware.Volume(firmware.aligned(device, start * 512))


def stored(files, folder):
  folder.mkdir(exist_ok=True)
  paths = []
  for row, data in zip(files.rows, files.data, strict=True):
    paths.append(folder / f'{row["sha256"]}.cap')
    paths[-1].write_bytes(data)
  return paths


def test_the_program_goes_in_front_of_the_one_of_the_image(ssd, files, tmp_path):
  original = firmware.launcher(ssd, MANIFEST)
  assert original == LAUNCHER
  outside = [(0, PLACES[2]['start'] * 512), ((PLACES[3]['end'] + 1) * 512, ssd.size - (PLACES[3]['end'] + 1) * 512)]
  before = ssd.digest(outside)
  ssd.place(PLACES[3]['start'] * 512, firmware.spare_volume(MANIFEST, stored(files, tmp_path / 'store')))
  ssd.place(PLACES[2]['start'] * 512, firmware.boot_volume(MANIFEST, original, firmware.program(), b'12345678'))
  boot, spare = content(ssd, 10), content(ssd, 13)
  assert boot.file(firmware.BOOT) == firmware.PROGRAM.read_bytes() and boot.file(firmware.LAUNCHER) == LAUNCHER
  assert boot.file(firmware.DISK) == b'12345678' and boot.file(firmware.STATUS) == b' ' * 4096
  assert [spare.file('HL/' + row['file']) for row in files.rows] == files.data
  assert ssd.digest(outside) == before
  assert firmware.report(ssd, PLACES) == {'last': None, 'earlier': []}


def test_the_names_are_those_that_the_program_opens():
  program, rules = ((firmware.PROGRAM.parent / name).read_text() for name in ('hlboot.c', 'decide.h'))
  opened = {name.replace('\\\\', '/').strip('/') for name in re.findall(r'static const u16 \w+\[\] = u"(\\\\.*?)";', program)}
  assert opened == {firmware.LAUNCHER, firmware.STATUS, firmware.DISK, 'EFI/UpdateCapsule', 'EFI/UpdateCapsule/HLPILOT.CAP'}
  assert f'#define STATUS_BLOCK {firmware.BLOCK}\n' in rules and f'#define HISTORY {firmware.HISTORY}\n' in program
  assert all(f'u"\\\\HL\\\\{row["file"]}"' in build.header(CONFIG) for row in CONFIG['capsules'])


@pytest.mark.parametrize('change', ['no spare', 'no boot program', 'not for ARM', 'no file system'])
def test_an_image_that_is_built_in_another_way_stays_as_it_is(ssd, change):
  manifest = MANIFEST
  if change == 'no spare':
    manifest = {**MANIFEST, 'partitions': PLACES[:3]}
  else:
    boot = {'no boot program': {'EFI/A': b''}, 'not for ARM': {firmware.BOOT: b'MZ' + bytes(100)}}.get(change)
    ssd.write(PLACES[2]['start'] * 512, firmware.volume(boot, SMALL, 1) if boot else bytes(MIB))
  assert firmware.launcher(ssd, manifest) is None


def test_a_file_that_went_bad_is_found(files, tmp_path):
  paths = stored(files, tmp_path / 'store')
  for damage in (lambda path: path.write_bytes(bytes(files.rows[1]['size'])), lambda path: path.write_bytes(b'short'), Path.unlink):
    damage(paths[1])
    with pytest.raises(ValueError, match='update file'):
      firmware.spare_volume(MANIFEST, paths)


def test_a_program_that_is_not_whole_is_not_used(tmp_path, monkeypatch):
  assert firmware.program() == firmware.PROGRAM.read_bytes()
  path = tmp_path / 'hlboot.efi'
  monkeypatch.setattr(firmware, 'PROGRAM', path)
  assert firmware.program() is None
  for data in (b'', b'MZ', bytes(5000), LAUNCHER, LAUNCHER + bytes(2 << 20)):
    path.write_bytes(data)
    assert firmware.program() is None


def test_an_ssd_does_not_have_to_keep_what_is_written(ssd, monkeypatch):
  monkeypatch.setattr(ssd, 'digest', lambda extents: 'other')
  with pytest.raises(disk.DiskError, match='unreliable'):
    ssd.place(0, bytes(4096))


def report_of(ssd, *blocks):
  data = b''.join(block.ljust(511).encode() + b'\n' for block in blocks).ljust(4096)
  ssd.write(PLACES[2]['start'] * 512, firmware.volume({firmware.STATUS: data}, SMALL, 1))
  return firmware.report(ssd, PLACES)


def test_what_the_jetson_left_is_read(ssd):
  entry = 'HL1\nprogram=ab\nstate={}\nreason=\nfirmware={}\nboard=3767-0005\ntarget={}\nlast=0.0.0:0\nend\n'
  found = report_of(ssd, entry.format('ready', '36.4.3', ''), entry.format('updating', '35.5.0', '36.4.3'), entry.format('updating', '35.3.1', '35.5.0'))
  assert (found['last']['state'], found['last']['firmware'], found['last']['reason']) == ('ready', '36.4.3', '')
  assert [(row['state'], row['firmware'], row['target']) for row in found['earlier']] == [('updating', '35.5.0', '36.4.3'), ('updating', '35.3.1', '35.5.0')]
  assert report_of(ssd, 'HL1\nstate=ready\n') == {'last': None, 'earlier': []}          # Cut off
  assert report_of(ssd, 'HL1\nfirmware=' + 'x' * 300 + '\nend\n')['last']['firmware'] == 'x' * 40
  assert report_of(ssd, 'HL1\n\xff\nend\n')['last']['state'] == ''


def test_an_ssd_without_the_program_has_no_report(ssd):
  assert firmware.report(ssd, PLACES) is None
  assert firmware.report(ssd, PLACES[:2]) is None
  ssd.write(PLACES[2]['start'] * 512, bytes(MIB))
  assert firmware.report(ssd, PLACES) is None


# ---- The job

class World(Image):
  """The image of the other tests, and NVIDIA's server."""

  def __init__(self, tmp_path, files):
    self.nvidia, self.files_of_nvidia, self.down = [], files, []
    super().__init__(tmp_path)
    self.source.store = image_store.Store(tmp_path / 'data' / 'store', image_store.SSD)
    self.source.store.full = lambda size: False                                          # not the disk of this computer
    (tmp_path / 'data').mkdir()

  def open(self, url):
    if not url.startswith('https://nvidia.example/'):
      return super().open(url)
    self.nvidia.append(url)
    if self.down and isinstance(error := self.down.pop(0), Exception):
      raise error
    data = self.files_of_nvidia.packages[url]
    parts = [data[at:at + (1 << 18)] for at in range(0, len(data), 1 << 18)]
    return disk.contextlib.nullcontext(types.SimpleNamespace(read=lambda n: parts.pop(0) if parts else b''))


@pytest.fixture
def world(tmp_path, files, monkeypatch):
  monkeypatch.setattr(disk, 'smallest_disk', lambda manifest: 0)
  return World(tmp_path, files)


def here(world):
  return [path.read_bytes() for path in sorted(world.source.store.folder.glob('*.cap'))] if world.source.store.folder.exists() else []


def test_the_job_gets_the_files_before_it_erases_anything(world, files):
  job = world.job()
  before = world.path.read_bytes()
  job.prepare()
  assert world.path.read_bytes() == before and not job.device.written
  assert [path.read_bytes() for path in job.updates[0]] == files.data and len(world.nvidia) == 2
  assert job.updates[1] == firmware.PROGRAM.read_bytes()
  assert any(entry['stage'] == 'firmware' and entry['total'] == 200000 for entry in job.log)
  assert all(entry['done'] <= entry['total'] for entry in job.log if entry['stage'] == 'firmware')
  job.write()
  job.verify()
  assert world.content() == world.raw and len(here(world)) == 2
  again = world.job()
  again.prepare()
  assert again.updates and len(world.nvidia) == 2                                       # They were here already.


@pytest.mark.parametrize('link,data', [('mobile', 'wifi'), ('metered', 'wifi'), ('mobile', 'metered'), ('mobile', 'mobile')])
def test_they_come_over_every_network(world, files, link, data):
  """With the image already here nothing else is needed, and the comma in a car has nothing but LTE or a phone."""
  job = world.job(link=lambda: link, data=data, sleep=lambda s: pytest.fail('waits'))
  job.firmware()
  assert [path.read_bytes() for path in job.updates[0]] == files.data and len(world.nvidia) == 2


def test_without_any_network_the_ssd_is_soon_made_without_them(world):
  now = [0.]
  job = world.job(link=lambda: 'none', clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
  job.firmware()
  assert job.updates is None and not world.nvidia and not here(world) and disk.FIRMWARE_OFFLINE < now[0] < disk.FIRMWARE_OFFLINE + 5


def test_from_one_network_to_another_they_still_come(world, monkeypatch):
  """Wi-Fi ends in the middle of a file, and LTE takes some seconds."""
  now, lost, real = [0.], [], world.open

  def opened(url):
    if 'nvidia' in url and not lost:
      lost.append(now[0])
      raise OSError('reset')
    return real(url)
  world.source.opener = opened
  job = world.job(link=lambda: 'wifi' if not lost else 'none' if now[0] < lost[0] + 20 else 'mobile', clock=lambda: now[0],
                  sleep=lambda s: now.__setitem__(0, now[0] + s))
  job.firmware()
  assert job.updates and len(world.nvidia) == 2 and 20 <= now[0] < 30


def test_a_server_that_fails_does_not_stop_the_job(world):
  world.down = [OSError('gone')] * 9
  job = world.job()
  job.prepare()
  assert job.updates is None and len(world.nvidia) == 2
  world.nvidia.clear()
  world.down = [None, OSError('gone')]                                                  # The second file, then again
  job.firmware()
  assert job.updates and len(world.nvidia) == 3 and job.source.halt is False


def test_a_package_that_nvidia_changed_is_not_used(world, files):
  url = files.rows[1]['package']
  files.packages[url] = package([(files.rows[1]['member'], bytes(files.rows[1]['size']))])
  job = world.job()
  job.prepare()
  assert job.updates is None and len(here(world)) == 1
  assert not list(world.source.store.folder.glob('*.part'))
  job.write()
  assert world.content() == world.raw


@pytest.mark.parametrize('data', ['wifi', 'mobile'])
def test_a_package_with_more_in_front_costs_no_more(world, files, data):
  url, row = files.rows[0]['package'], files.rows[0]
  files.packages[url] = package([('./first', random.Random(5).randbytes(3 * MIB)), (row['member'], files.data[0])])
  read, real = [], world.open

  def counted(url):
    @disk.contextlib.contextmanager
    def response():
      with real(url) as inner:
        data = b''.join(iter(lambda: inner.read(MIB), b''))
        stream = io.BytesIO(data)
        yield types.SimpleNamespace(read=lambda n: read.append(stream.read(n)) or read[-1])
    return response()
  world.source.opener = counted
  world.job(link=lambda: 'mobile' if data == 'mobile' else 'wifi', data=data).firmware()
  assert not here(world) and len(world.nvidia) == 2
  assert sum(map(len, read)) <= len(world.nvidia) * (row['download'] + firmware.SLACK + 1) < len(files.packages[url])


def test_a_car_that_leaves_again_and_again_does_not_cost_the_same_file_forever(world, monkeypatch):
  parked, started = [True], []

  def slowly(source, store, capsule, paced):
    started.append(1)
    parked[0] = False
    while not source.halt:
      disk.time.sleep(.001)
    raise disk.Paused('halt')
  monkeypatch.setattr(firmware, 'fetch', slowly)
  job = world.job(safe=lambda: parked[0], sleep=lambda s: parked.__setitem__(0, True))
  job.firmware()
  assert job.updates is None and len(started) == disk.FIRMWARE_STARTS


def test_a_stop_during_a_look_at_the_network_asks_for_nothing_more(world):
  job = world.job()
  job.link = lambda: setattr(job, 'stopping', True) or 'mobile'
  with pytest.raises(disk.Cancelled):
    job.firmware()
  assert not world.nvidia


def test_a_stop_ahead_of_time_during_a_look_at_the_network_does_so_too(world, store):
  store.ask(world.release)
  value = download(world, store)
  value.link = lambda: (store.complete(world.release) and store.cancel()) or 'mobile'
  with disk.contextlib.suppress(image_download.Stopped):
    value.run()
  assert store.complete(world.release) and not world.nvidia


@pytest.mark.parametrize('link', ['mobile', 'metered'])
def test_over_lte_too_a_file_that_failed_is_asked_for_once_more(world, link):
  world.down = [OSError('gone')]
  job = world.job(link=lambda: link, data='mobile')
  job.firmware()
  assert job.updates and len(world.nvidia) == 3


def test_a_damaged_copy_is_replaced_over_lte_too(world, files):
  world.source.store.folder.mkdir()
  stored(files, world.source.store.folder)[0].write_bytes(bytes(files.rows[0]['size']))
  job = world.job(link=lambda: 'mobile')
  job.firmware()
  assert [path.read_bytes() for path in job.updates[0]] == files.data and world.nvidia == [files.rows[0]['package']]


@pytest.mark.parametrize('link', ['none', 'metered', 'mobile'])
def test_files_that_cannot_be_looked_at_do_not_end_the_job(world, files, monkeypatch, link):
  folder = world.source.store.folder
  folder.mkdir()
  stored(files, folder)

  def broken(function):
    def call(path, *args, **kw):
      if str(path).endswith('.cap'):
        raise OSError(5, 'Input/output error')
      return function(path, *args, **kw)
    return call
  monkeypatch.setattr(Path, 'open', broken(Path.open))
  monkeypatch.setattr(os, 'stat', broken(os.stat))
  now = [0.]
  job = world.job(link=lambda: link, clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
  job.firmware()
  assert len(world.nvidia) == (0 if link == 'none' else 2) and now[0] < 60                # good ones in their place, where there is a network


def test_a_file_that_was_finished_while_the_car_was_away_is_used(world, monkeypatch):
  """It had been downloaded, and only the disk was slow."""
  parked, let_go, real = [True], threading.Event(), firmware.fetch

  def slow_disk(source, store, capsule, paced):
    if not parked[0] or let_go.is_set():
      return real(source, store, capsule, paced)
    real(source, store, capsule, paced)
    parked[0] = False
    let_go.wait(20)

  def sleep(seconds):
    let_go.set()
    parked[0] = True
  monkeypatch.setattr(firmware, 'fetch', slow_disk)
  job = world.job(safe=lambda: parked[0], sleep=sleep)
  job.firmware()
  assert job.updates and len(world.nvidia) == 2


@pytest.mark.parametrize('why', ['car', 'late'])
def test_nothing_is_asked_for_after_a_look_at_the_network_that_took_long(world, why):
  now, parked, asked = [0.], [True], []

  def link():
    if not asked:
      asked.append(1)
      if why == 'car':
        parked[0] = False
      else:
        now[0] += disk.FIRMWARE_LIMIT + 5
    return 'wifi'

  def sleep(seconds):
    assert not world.nvidia
    parked[0] = True
  job = world.job(link=link, safe=lambda: parked[0], clock=lambda: now[0], sleep=sleep)
  job.firmware()
  assert (job.updates is None and not world.nvidia) if why == 'late' else (job.updates and len(world.nvidia) == 2)


def test_a_damaged_copy_is_downloaded_again(world, files):
  world.source.store.folder.mkdir()
  stored(files, world.source.store.folder)[0].write_bytes(bytes(files.rows[0]['size']))
  job = world.job()
  job.prepare()
  assert [path.read_bytes() for path in job.updates[0]] == files.data and world.nvidia == [files.rows[0]['package']]


def test_a_full_comma_makes_the_ssd_without_them(world, monkeypatch):
  monkeypatch.setattr(world.source.store, '_write', lambda *_: (_ for _ in ()).throw(OSError(28, 'full')))
  job = world.job()
  job.prepare()
  assert job.updates is None


def test_a_slow_server_costs_twenty_minutes_at_most(world, files, monkeypatch):
  now = [0.]

  def slowly(source, store, capsule, paced):
    while not source.halt:
      now[0] += 1
    raise disk.Paused('halt')
  monkeypatch.setattr(firmware, 'fetch', slowly)
  job = world.job(clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
  job.firmware()
  assert job.updates is None and job.source.halt is False


def test_driving_off_and_stopping_during_the_download(world, monkeypatch):
  parked, seen, real = [True], [], firmware.fetch

  def leaves(source, store, capsule, paced):
    if not seen:
      seen.append(1)
      parked[0] = False
      while not source.halt:
        pass
      raise disk.Paused('halt')
    real(source, store, capsule, paced)
  monkeypatch.setattr(firmware, 'fetch', leaves)
  job = world.job(safe=lambda: parked[0], sleep=lambda s: parked.__setitem__(0, True))
  job.firmware()
  assert job.updates and any(entry['state'] == 'paused' and entry['reason'] == 'car' for entry in job.log)

  def stops(source, store, capsule, paced):
    job.stopping = True
    while not source.halt:
      pass
    raise disk.Paused('halt')
  firmware.drop(world.source.store)
  monkeypatch.setattr(firmware, 'fetch', stops)
  job = world.job()
  with pytest.raises(disk.Cancelled):
    job.firmware()


def test_leaving_p_twice_is_no_reason_to_leave_them_out(world, monkeypatch):
  parked, seen, real = [True], [], firmware.fetch

  def leaves(source, store, capsule, paced):
    if len(seen) < 4:
      seen.append(1)
      parked[0] = False
      while not source.halt:
        pass
      raise disk.Paused('halt')
    real(source, store, capsule, paced)
  monkeypatch.setattr(firmware, 'fetch', leaves)
  now = [0.]
  job = world.job(safe=lambda: parked[0], clock=lambda: now[0], sleep=lambda s: (now.__setitem__(0, now[0] + s), parked.__setitem__(0, True)))
  job.firmware()
  assert job.updates and len(seen) == 4


def test_a_car_that_leaves_while_the_network_is_looked_at(world):
  parked, looks = [True], []

  def link():
    looks.append(1)
    if len(looks) == 1:
      parked[0] = False
      disk.time.sleep(.7)
    return 'wifi'
  job = world.job(link=link, safe=lambda: parked[0], sleep=lambda s: parked.__setitem__(0, True))
  job.firmware()
  assert job.updates and len(looks) >= 3


def test_a_slow_answer_does_not_hold_up_a_stop(monkeypatch):
  """One kilobyte every half second: a whole block would take two minutes."""
  now, taken = [0.], []

  def read1(size):
    taken.append(size)
    now[0] += .5
    return bytes(1024)
  source = disk.Source({'version': '1'}, lambda url: disk.contextlib.nullcontext(types.SimpleNamespace(read1=read1, read=lambda n: pytest.fail('waits'))))
  monkeypatch.setattr(disk, 'time', types.SimpleNamespace(monotonic=lambda: now[0]))
  blocks = source.stream('https://x', 1 << 30)
  assert len(next(blocks)) == 2048 and len(next(blocks)) == 2048
  source.halt = True
  with pytest.raises(disk.Paused):
    next(blocks)
  assert len(taken) == 4


def test_a_slow_answer_does_not_hold_up_a_stop_of_the_image_either(monkeypatch):
  now, taken = [0.], []

  def read1(size):
    taken.append(size)
    now[0] += .5
    return bytes(1024)
  source = disk.Source({'version': '1'}, lambda url: disk.contextlib.nullcontext(types.SimpleNamespace(read1=read1, read=lambda n: pytest.fail('waits'))))
  monkeypatch.setattr(disk, 'time', types.SimpleNamespace(monotonic=lambda: now[0]))
  blocks = source.blocks('manifest.json', 1 << 30)
  next(blocks)
  source.halt = True
  with pytest.raises(disk.Paused):
    next(blocks)
  assert len(taken) == 2


def test_a_stop_during_the_look_at_the_network_ends_the_request():
  source = disk.Source({'version': '1'}, lambda url: pytest.fail('asks'))
  source.admit = lambda: setattr(source, 'halt', True)
  with pytest.raises(disk.Paused):
    list(source.stream('https://x', 10))


def test_a_server_that_sends_single_bytes_costs_no_memory():
  source = disk.Source({'version': '1'}, lambda url: disk.contextlib.nullcontext(types.SimpleNamespace(read1=lambda size: b'x', read=None)))
  tracemalloc.start()
  try:
    assert len(next(source.stream('https://x', 1 << 30))) <= disk.BLOCK
    assert tracemalloc.get_traced_memory()[1] < 2 * MIB
  finally:
    tracemalloc.stop()


def test_a_computer_that_stands_still_is_not_the_end_of_the_file(monkeypatch):
  """The clock may go on by seconds between two lines. A block without a byte would be the end."""
  now, parts = [0.], [b'one', b'two']

  def clock():
    now[0] += 5
    return now[0]
  source = disk.Source({'version': '1'}, lambda url: disk.contextlib.nullcontext(types.SimpleNamespace(read=lambda size: parts.pop(0) if parts else b'')))
  monkeypatch.setattr(disk, 'time', types.SimpleNamespace(monotonic=clock))
  assert list(source.stream('https://x', 1 << 30)) == [b'one', b'two']


def test_a_download_that_never_ends_does_not_hold_up_the_job(world, monkeypatch):
  """Not even one inside of a single read, which nobody can end from outside."""
  now, let_go = [0.], threading.Event()
  monkeypatch.setattr(world, 'open', None)
  world.source.opener = lambda url: disk.contextlib.nullcontext(types.SimpleNamespace(read=lambda size: let_go.wait(20) and b''))
  job = world.job(clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
  real = firmware.fetch_apart

  def quickly(source, store, capsule, paced, going):
    def later():
      now[0] += 60
      return going()
    return real(source, store, capsule, paced, later)
  monkeypatch.setattr(firmware, 'fetch_apart', quickly)
  monkeypatch.setattr(firmware, 'wait', lambda futures, timeout: disk.wait(futures, timeout=.01))
  job.firmware()
  let_go.set()
  assert job.updates is None and disk.FIRMWARE_LIMIT <= now[0] < disk.FIRMWARE_LIMIT + 120


def test_a_car_that_leaves_ends_the_reading_at_once(world):
  parked, after, waits = [True], [], []

  def read(size):
    if not after and len(waits) == 0:
      parked[0] = False
    after.append(parked[0])
    disk.time.sleep(.05)
    return b'x' * 1000

  def sleep(seconds):
    waits.append(len(after))
    disk.time.sleep(.3)
    if len(waits) == 3:
      assert waits[2] - waits[1] <= 1                                                    # Nothing is read while the job waits for the car
      raise disk.Cancelled
  world.source.opener = lambda url: disk.contextlib.nullcontext(types.SimpleNamespace(read1=read, read=None))
  job = world.job(safe=lambda: parked[0], sleep=sleep)
  with pytest.raises(disk.Cancelled):
    job.firmware()
  assert 5 < len(after) < 60


def test_a_network_that_is_gone_at_the_request_ends_it(world, monkeypatch):
  """Right after the look at it. The same file again and again would never end."""
  now, links = [0.], []

  def link():
    links.append('wifi' if len(links) % 2 == 0 else 'none')
    return links[-1]
  job = world.job(link=link, clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
  monkeypatch.setattr(job, 'connection', job.link)
  job.firmware()
  assert job.updates is None and not world.nvidia and len(links) <= 6 and now[0] < 60


def test_every_request_of_a_download_asks_for_itself(monkeypatch):
  """Also the one after a redirect, which only the opener sees. A wait of the job for the car says nothing about it."""
  from openpilot.selfdrive.modeld.jetlink import orin_download
  opened = []

  def opener(url, check):
    opened.append(url)
    check()                                                                              # as before the second request
    return disk.contextlib.nullcontext(types.SimpleNamespace(read=lambda size: b''))
  monkeypatch.setattr(orin_download, '_open', opener)
  source = disk.source_for({'version': '1'})
  apart = source.apart()
  source.halt = True
  assert list(apart.stream('https://x', 10)) == [] and apart.store is source.store
  answers = [None, disk.Paused('mobile')]

  def admit():
    if error := answers.pop(0):
      raise error
  apart.admit = admit
  with pytest.raises(disk.Paused, match='mobile'):
    list(apart.stream('https://x', 10))
  assert len(opened) == 2 and not answers


@pytest.mark.parametrize('damage', ['short', 'changed', 'long', 'no hash'])
def test_only_the_program_as_it_was_built(tmp_path, monkeypatch, damage):
  data, digest = firmware.PROGRAM.read_bytes(), firmware.PROGRAM.with_suffix('.sha256').read_text()
  assert firmware.program() == data and hashlib.sha256(data).hexdigest() == digest.strip()
  path = tmp_path / 'hlboot.efi'
  path.write_bytes({'short': data[:14553], 'changed': data[:9000] + bytes([data[9000] ^ 1]) + data[9001:], 'long': data + b'x'}.get(damage, data))
  if damage != 'no hash':
    path.with_suffix('.sha256').write_text(digest)
  monkeypatch.setattr(firmware, 'PROGRAM', path)
  assert firmware.program() is None


def test_a_program_that_is_missing_leaves_them_out_before_anything_is_erased(world, tmp_path, monkeypatch):
  monkeypatch.setattr(firmware, 'PROGRAM', tmp_path / 'gone')
  job = world.job()
  job.prepare()
  assert job.updates is None and not world.nvidia


def test_too_little_room_leaves_them_out(world):
  asked = []
  world.source.store.full = lambda size: asked.append(size) or True
  job = world.job()
  job.firmware()
  assert job.updates is None and not world.nvidia and asked == [160001]


def test_the_partitions_do_not_stay_in_memory(ssd, files, tmp_path, monkeypatch):
  """The driving programs come back when the car leaves P, and need it."""
  job = disk.Job(INFO, ssd, types.SimpleNamespace(store=None, release={'version': '1'}), MANIFEST, safe=lambda: True, sleep=lambda s: None)
  big = bytes(20 * MIB)
  monkeypatch.setattr(firmware, 'spare_volume', lambda manifest, paths: firmware.volume({'A.BIN': big}, SMALL, 1))
  used, place = [], ssd.place

  def left(offset, data):
    if len(used) < 3:
      used.append(tracemalloc.get_traced_memory()[0])
      raise disk.Left
    place(offset, data)
  monkeypatch.setattr(ssd, 'place', left)
  job.updates = stored(files, tmp_path / 'store'), firmware.program()
  gc.disable()
  tracemalloc.start()
  try:
    disk.add_firmware(job)
    after = tracemalloc.get_traced_memory()[0]
  finally:
    tracemalloc.stop()
    gc.enable()
  assert job.updates and 20 * MIB < min(used) and max(used) < 30 * MIB and after < 3 * MIB


def test_the_boot_partition_is_whole_whatever_happens_to_the_files(ssd, files, tmp_path, monkeypatch):
  """Half of it was written when the car left P. The files that are gone by then may not decide what becomes of the rest."""
  job = disk.Job(INFO, ssd, types.SimpleNamespace(store=None, release={'version': '1'}), MANIFEST, safe=lambda: True, sleep=lambda s: None)
  paths = stored(files, tmp_path / 'store')
  job.updates = paths, firmware.program()
  left, write = [], ssd.write

  def once_away(offset, data):
    if offset == PLACES[2]['start'] * 512 and not left:
      left.append(1)
      write(offset, data[:MIB])
      for path in paths:
        path.unlink()
      raise disk.Left
    write(offset, data)
  monkeypatch.setattr(ssd, 'write', once_away)
  disk.add_firmware(job)
  assert left and job.updates
  boot, spare = content(ssd, 10), content(ssd, 13)
  assert boot.file(firmware.LAUNCHER) == LAUNCHER and boot.file(firmware.BOOT) == firmware.program()
  assert [spare.file('HL/' + row['file']) for row in files.rows] == files.data


def test_an_ssd_that_fails_at_the_boot_partition_ends_the_job(ssd, files, tmp_path, monkeypatch):
  job = disk.Job(INFO, ssd, types.SimpleNamespace(store=None, release={'version': '1'}), MANIFEST, safe=lambda: True, sleep=lambda s: None)
  job.updates, place = (stored(files, tmp_path / 'store'), firmware.program()), ssd.place

  def fails(offset, data):
    if offset == PLACES[2]['start'] * 512:
      raise disk.DiskError('unreliable')
    place(offset, data)
  monkeypatch.setattr(ssd, 'place', fails)
  with pytest.raises(disk.DiskError, match='unreliable'):
    disk.add_firmware(job)


def test_the_last_step_adds_them_and_the_table_comes_after(ssd, files, tmp_path, monkeypatch):
  job = disk.Job(INFO, ssd, types.SimpleNamespace(store=None, release={'version': '1'}), MANIFEST, safe=lambda: True, sleep=lambda s: None)
  job.updates = stored(files, tmp_path / 'store'), firmware.program()
  left, write = [3], ssd.write

  def once_away(offset, data):                                                         # The car leaves P in the middle of the last write.
    left[0] -= 1
    if left[0] == 1:
      write(offset, data[:MIB])
      raise disk.Left
    write(offset, data)
  monkeypatch.setattr(ssd, 'write', once_away)
  disk.add_firmware(job)
  assert job.updates and left[0] == 0
  assert content(ssd, 10).file(firmware.LAUNCHER) == LAUNCHER and content(ssd, 10).file(firmware.BOOT) == firmware.PROGRAM.read_bytes()
  numbers = content(ssd, 10).file(firmware.DISK)
  ssd.write(PLACES[2]['start'] * 512, firmware.volume({firmware.BOOT: LAUNCHER}, SMALL, 1))
  left[0] = 9
  disk.add_firmware(job)
  assert content(ssd, 10).file(firmware.DISK) != numbers and len(numbers) == 8


@pytest.mark.parametrize('trouble', ['none', 'file', 'image'])
def test_the_ssd_is_finished_without_them_too(ssd, files, tmp_path, trouble):
  before = ssd.read(PLACES[2]['start'] * 512, SMALL)
  job = disk.Job(INFO, ssd, types.SimpleNamespace(store=None, release={'version': '1'}), MANIFEST, safe=lambda: True, sleep=lambda s: None)
  if trouble != 'none':
    job.updates = stored(files, tmp_path / 'store'), firmware.program()
  if trouble == 'file':
    job.updates[0][0].unlink()
    job.updates[0][0].write_bytes(b'?')
  if trouble == 'image':
    job.manifest = {**MANIFEST, 'partitions': PLACES[:3]}
  disk.add_firmware(job)
  assert job.updates is None and ssd.read(PLACES[2]['start'] * 512, SMALL) == before


def test_finish_puts_them_in_before_the_table(prepared, monkeypatch):  # noqa: F811
  order = []
  monkeypatch.setattr(disk, 'add_firmware', lambda job: order.append('firmware'))
  job = prepared.image.job()
  job.write()
  write = job.device.write_tables
  monkeypatch.setattr(job.device, 'write_tables', lambda *args: (order.append('table'), write(*args)))
  disk.finish(job, 'path', prepared.state)
  assert order == ['firmware', 'table']


# ---- Ahead of time

def download(world, store, **kw):
  now = [0.]
  log = []
  value = image_download.Download(world.release, world.source, store, publish=log.append, link=lambda: 'wifi', driving=lambda: False, busy=lambda: False,
                                  space=lambda path: types.SimpleNamespace(free=1 << 40, total=1 << 40), clock=lambda: now[0],
                                  sleep=lambda s: now.__setitem__(0, now[0] + s), **kw)
  value.log = log
  return value


@pytest.fixture
def store(tmp_path):
  return image_store.Store(tmp_path / 'store')


def test_the_download_ahead_of_time_brings_them_too(world, store, files):
  store.ask(world.release)
  assert image_store.report(world.release, store, now=0)['state'] == 'running'
  download(world, store).run()
  assert store.complete(world.release) and all(store.has(row) for row in files.rows) and len(world.nvidia) == 2
  report = image_store.report(world.release, store)
  assert report['state'] == 'done' and report['firmware'] == 0 and report['done'] == store.size(world.release)
  assert report['stored'] == report['done'] + sum(row['size'] for row in files.rows)     # "Delete" gives both back
  world.source.store = image_store.Store(store.folder, image_store.SSD)
  world.requests.clear()
  world.nvidia.clear()
  job = world.job(link=lambda: 'none')                                                   # and the SSD needs no network
  job.prepare()
  job.write()
  assert job.updates and not world.nvidia and not world.requests
  store.delete()
  assert not list(store.folder.iterdir())


def test_the_image_is_complete_without_them(world, store):
  """Whoever has downloaded 3.7 GB must not do that again because of these."""
  world.down = [OSError('gone')] * 50
  store.ask(world.release)
  download(world, store).run()
  assert store.complete(world.release) and not store.wanted() and len(world.nvidia) == 2   # Twice the first one, and then no other
  report = image_store.report(world.release, store)
  assert report['state'] == 'done' and report['firmware'] == 200000


def test_the_image_gets_the_last_room(world, store, files):
  """Without these files the image would have been complete long ago. An earlier version downloaded them first."""
  store.ask(world.release)
  value = download(world, store)
  for row, data in zip(files.rows, files.data, strict=True):
    store.path(row).write_bytes(data)
  room = sum(piece['packed_size'] for piece in world.manifest['pieces']) + 80000          # Enough for the smaller one of them
  used = lambda: sum(path.stat().st_size for path in store.folder.iterdir() if path.suffix in ('.zst', '.cap'))  # noqa: E731
  value.space = lambda path: types.SimpleNamespace(free=image_store.SPARE + room - used(), total=1 << 34)
  value.run()
  assert store.complete(world.release) and not any(entry['reason'] == 'space' for entry in value.log)
  assert not any(store.has(row) for row in files.rows) and not world.nvidia              # One of them alone is of no use.


def test_a_list_that_is_here_needs_no_room(world, store):
  """A full comma can finish what is complete but for the last look at it."""
  store.ask(world.release)
  download(world, store).run()
  store.ask(world.release)
  value = download(world, store)
  value.space = lambda path: types.SimpleNamespace(free=0, total=1 << 34)
  value.run()
  assert store.complete(world.release) and not store.wanted()


@pytest.mark.parametrize('link', ['mobile', 'wifi'])
def test_a_power_cut_during_them_leaves_a_complete_image(world, store, files, monkeypatch, link):
  """An SSD can be made without a network from then on."""
  store.ask(world.release)
  value = download(world, store)
  with monkeypatch.context() as patch, pytest.raises(KeyboardInterrupt):
    def cut(*args):
      raise KeyboardInterrupt
    patch.setattr(firmware, 'fetch_apart', cut)
    value.run()
  assert store.complete(world.release) and store.wanted()                                # The rest is still to be done
  value = download(world, store)
  value.link = lambda: link
  value.run()
  assert store.complete(world.release) and not store.wanted() and [store.has(row) for row in files.rows] == [True] * 2 and world.nvidia


def test_an_ssd_that_is_made_meanwhile_finds_a_complete_image(world, store):
  """That job reads the files for half an hour, and nothing may wait for the end of it to call the image complete."""
  store.ask(world.release)
  value, seen = download(world, store), []
  value.busy = lambda: store.complete(world.release) and not seen.append(1)
  value.run()
  assert seen and store.complete(world.release) and not store.wanted() and not world.nvidia


def test_a_folder_that_cannot_be_measured_leaves_the_image_complete(world, store):
  store.ask(world.release)
  value = download(world, store)
  real = value.space

  def space(path):
    if store.complete(world.release):
      raise OSError('gone')
    return real(path)
  value.space = space
  value.run()
  assert store.complete(world.release) and not store.wanted() and not world.nvidia


def test_going_to_lte_in_the_middle_does_not_end_them(world, store, files):
  store.ask(world.release)
  value, lost, real = download(world, store), [], world.open

  def opened(url):
    if 'nvidia' in url and not lost:
      lost.append(value.clock())
      raise OSError('reset')
    return real(url)
  world.source.opener = opened
  value.link = lambda: 'wifi' if not lost else 'none' if value.clock() < lost[0] + 20 else 'mobile'
  value.run()
  assert store.complete(world.release) and not store.wanted() and all(store.has(row) for row in files.rows)


def test_a_wish_that_is_made_meanwhile_stays(world, store, monkeypatch):
  store.ask(world.release)
  value = download(world, store)

  def again(*args):
    store.delete()
    store.ask(world.release)
    future = firmware.Future()
    future.set_result(None)
    return future
  monkeypatch.setattr(firmware, 'fetch_apart', again)
  with pytest.raises(image_download.Stopped):
    value.run()
  assert store.wanted(world.release) and not store.complete(world.release)


def test_the_page_knows_that_they_are_on_their_way(world, store, monkeypatch):
  store.ask(world.release)
  value, seen, real = download(world, store), [], firmware.fetch_apart
  monkeypatch.setattr(firmware, 'fetch_apart', lambda *args: seen.append(image_store.report(world.release, store)) or real(*args))
  value.run()
  assert [(report['state'], report['getting']) for report in seen] == [('done', True)] * 2
  assert image_store.report(world.release, store)['getting'] is False


@pytest.mark.parametrize('link', ['mobile', 'metered', 'none'])
def test_ahead_of_time_they_come_over_every_network(world, store, files, link):
  store.ask(world.release)
  value = download(world, store)
  value.link = lambda: 'none' if link == 'none' and store.complete(world.release) else link if link != 'none' else 'wifi'
  value.run()
  assert store.complete(world.release) and not store.wanted() and [store.has(row) for row in files.rows] == [link != 'none'] * 2
  if link == 'none':                                                                     # The image does not wait for them. The next wish brings them.
    store.ask(world.release)
    download(world, store).run()
  assert len(world.nvidia) == 2 and all(store.has(row) for row in files.rows)


def test_a_slow_server_does_not_hold_up_a_complete_image(world, store, monkeypatch):
  store.ask(world.release)
  value = download(world, store)

  def slowly(source, kept, capsule, paced):
    for _ in paced(itertools.repeat(b'x')):
      value.sleep(1)
      disk.time.sleep(.0005)
      if source.halt:
        raise disk.Paused('halt')
  monkeypatch.setattr(firmware, 'fetch', slowly)
  value.run()
  assert store.complete(world.release) and not store.wanted() and image_download.FIRMWARE_LIMIT <= value.clock()


def test_a_read_that_never_ends_does_not_hold_up_a_complete_image(world, store, monkeypatch):
  store.ask(world.release)
  value, let_go, real, fetch = download(world, store), threading.Event(), world.open, firmware.fetch_apart

  def slower(source, kept, capsule, paced, going):
    def later():
      value.sleep(60)
      return going()
    return fetch(source, kept, capsule, paced, later)
  monkeypatch.setattr(firmware, 'fetch_apart', slower)
  monkeypatch.setattr(firmware, 'wait', lambda futures, timeout: disk.wait(futures, timeout=.01))
  stuck = types.SimpleNamespace(read=lambda size: let_go.wait(20) and b'')
  world.source.opener = lambda url: disk.contextlib.nullcontext(stuck) if 'nvidia' in url else real(url)
  value.run()
  let_go.set()
  assert store.complete(world.release) and not store.wanted() and value.clock() < image_download.FIRMWARE_LIMIT + 300


def test_no_more_after_the_owner_said_stop(world, store, monkeypatch):
  store.ask(world.release)
  value = download(world, store)

  def stops(source, kept, capsule, paced):
    store.cancel()
    while not source.halt:
      disk.time.sleep(.01)
    raise disk.Paused('halt')
  monkeypatch.setattr(firmware, 'fetch', stops)
  with pytest.raises(image_download.Stopped):
    value.run()
  assert store.complete(world.release)


def test_an_older_file_goes_and_these_stay(world, store, files):
  store.ask(world.release)
  store.folder.joinpath('0' * 64 + '.cap').write_bytes(b'of an older version')
  download(world, store).run()
  assert sorted(path.name for path in store.folder.glob('*.cap')) == sorted(row['sha256'] + '.cap' for row in files.rows)


# ---- The real files

def test_the_pinned_files_are_from_nvidia():
  assert [row['version'] for row in CONFIG['capsules']] == ['35.5.0', '36.4.3']
  for row in CONFIG['capsules']:
    assert row['package'].startswith('https://repo.download.nvidia.com/jetson/t234/pool/main/') and row['version'] in row['package']
    assert re.fullmatch('[0-9a-f]{64}', row['sha256']) and row['download'] > 5 * MIB
    assert re.fullmatch(r'[A-Z0-9]{1,8}\.CAP', row['file'])
  assert build.number(CONFIG['oldest']) < build.number('35.5.0') < build.number(CONFIG['newest']) < build.number(CONFIG['enough'])
