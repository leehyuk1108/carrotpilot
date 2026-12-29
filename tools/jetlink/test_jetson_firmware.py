"""An SSD that raises the boot firmware of an old Jetson. The program on the Jetson itself runs in virtual machines: jetson_firmware/vm/run.py."""
import ctypes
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
unsigned judge(u32 version, u32 lowest, const char *part, u32 target, u32 count, int same_disk, char *status) {
  facts_t facts = {version, lowest, 0x230500, 3, "", {{1, 2, 3, 4, 5, 6, 7, 8}, target, count}, {1, 2, 3, 4, 5, 6, 7, same_disk ? 8 : 9}};
  if (part) board_name(part, facts.board);
  plan_t plan = decide(&facts);
  describe(status, &facts, &plan);
  return plan.state | plan.why << 8 | plan.capsule << 16;
}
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


NANO, SUPER, NX, NANO_4GB = '699-13767-0005-300 K.2', '699-13767-0005-301 A.1', '699-13767-0000-300 K.2', '699-13767-0004-300 K.2'


def judge(rules, version, part=NANO, lowest='0.0.0', target='0.0.0', count=0, same_disk=True):
  status = ctypes.create_string_buffer(firmware.BLOCK)
  packed = [build.number(value) for value in (version, lowest, target)]
  value = rules.judge(packed[0], packed[1], part and part.encode(), packed[2], count, int(same_disk), status)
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
  for part in (None, '', '900-13767-0005-300', '699-1376x-0005-300', '699'):
    assert judge(rules, '35.5.0', part) == ('refused', 'board-unknown'), part


def test_it_does_not_try_forever(rules):
  for count, expected in ((0, 'updating'), (2, 'updating'), (3, 'refused'), (9, 'refused')):
    assert judge(rules, '35.3.1', target='35.5.0', count=count)[0] == expected
  assert judge(rules, '35.5.0', target='35.5.0', count=3) == ('updating', '36.4.3')     # The next one has its own three
  assert judge(rules, '35.3.1', target='35.5.0', count=3, same_disk=False)[0] == 'updating'   # and so has an SSD that was made again.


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
  assert len(reasons) == 9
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
      path.write_bytes(built)
      assert subprocess.run([check, '-n', str(path)], capture_output=True).returncode == 0
    finally:
      path.unlink(missing_ok=True)


@pytest.mark.parametrize('content', [{'long-name.txt': b''}, {'lower': b''}, {'A.TOOL': b''}, {'BIG': bytes(41 * MIB)}])
def test_what_does_not_fit_is_not_made(content):
  with pytest.raises(ValueError):
    firmware.volume(content, SMALL, 1)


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
  for _ in range(2):                                                                   # Again after the car left P in the middle
    firmware.install(ssd, MANIFEST, original, stored(files, tmp_path / 'store'), b'12345678')
  boot, spare = content(ssd, 10), content(ssd, 13)
  assert boot.file(firmware.BOOT) == firmware.PROGRAM.read_bytes() and boot.file(firmware.LAUNCHER) == LAUNCHER
  assert boot.file(firmware.DISK) == b'12345678' and boot.file(firmware.STATUS) == b' ' * 4096
  assert [spare.file('HL/' + row['file']) for row in files.rows] == files.data
  assert ssd.digest(outside) == before
  assert firmware.report(ssd, PLACES) == {'last': None, 'earlier': []}


def test_the_names_are_those_that_the_program_opens():
  program, rules = ((firmware.PROGRAM.parent / name).read_text() for name in ('hlboot.c', 'decide.h'))
  opened = {name.replace('\\\\', '/').strip('/') for name in re.findall(r'static const u16 \w+\[\] = u"(.*?)";', program)}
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


def test_a_file_that_went_bad_changes_nothing_in_front_of_the_boot_program(ssd, files, tmp_path):
  paths, before = stored(files, tmp_path / 'store'), ssd.read(PLACES[2]['start'] * 512, SMALL)
  for damage in (lambda path: path.write_bytes(bytes(files.rows[1]['size'])), lambda path: path.write_bytes(b'short')):
    damage(paths[1])
    with pytest.raises(ValueError):
      firmware.install(ssd, MANIFEST, LAUNCHER, paths, b'12345678')
    assert ssd.read(PLACES[2]['start'] * 512, SMALL) == before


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
  assert [path.read_bytes() for path in job.updates] == files.data and len(world.nvidia) == 2
  assert any(entry['stage'] == 'firmware' and entry['total'] == 200000 for entry in job.log)
  assert all(entry['done'] <= entry['total'] for entry in job.log if entry['stage'] == 'firmware')
  job.write()
  job.verify()
  assert world.content() == world.raw and len(here(world)) == 2
  again = world.job()
  again.prepare()
  assert again.updates and len(world.nvidia) == 2                                       # They were here already.


@pytest.mark.parametrize('link,data', [('none', 'wifi'), ('mobile', 'wifi'), ('metered', 'wifi'), ('mobile', 'metered')])
def test_without_a_network_that_was_agreed_to_the_ssd_is_made_without_them(world, link, data):
  job = world.job(link=lambda: link, data=data, sleep=lambda s: pytest.fail('waits'))
  job.firmware()
  assert job.updates is None and not world.nvidia and not here(world)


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


def test_a_damaged_copy_is_downloaded_again(world, files):
  world.source.store.folder.mkdir()
  stored(files, world.source.store.folder)[0].write_bytes(bytes(files.rows[0]['size']))
  job = world.job()
  job.prepare()
  assert [path.read_bytes() for path in job.updates] == files.data and world.nvidia == [files.rows[0]['package']]


def test_a_full_comma_makes_the_ssd_without_them(world, monkeypatch):
  monkeypatch.setattr(world.source.store, '_write', lambda *_: (_ for _ in ()).throw(OSError(28, 'full')))
  job = world.job()
  job.prepare()
  assert job.updates is None


def test_a_slow_server_costs_ten_minutes_at_most(world, files, monkeypatch):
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


def test_the_last_step_adds_them_and_the_table_comes_after(ssd, files, tmp_path, monkeypatch):
  job = disk.Job(INFO, ssd, types.SimpleNamespace(store=None, release={'version': '1'}), MANIFEST, safe=lambda: True, sleep=lambda s: None)
  job.updates = stored(files, tmp_path / 'store')
  left, write = [3], ssd.write

  def once_away(offset, data):                                                         # The car leaves P in the middle of the last write.
    left[0] -= 1
    if left[0] == 1:
      write(offset, data[:MIB])
      raise disk.Left
    write(offset, data)
  monkeypatch.setattr(ssd, 'write', once_away)
  disk.add_firmware(job)
  assert job.updates and left[0] == -1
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
    job.updates = stored(files, tmp_path / 'store')
  if trouble == 'file':
    job.updates[0].unlink()
    job.updates[0].write_bytes(b'?')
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
  assert store.complete(world.release) and not store.wanted() and len(world.nvidia) == 8
  report = image_store.report(world.release, store)
  assert report['state'] == 'done' and report['firmware'] == 200000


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
