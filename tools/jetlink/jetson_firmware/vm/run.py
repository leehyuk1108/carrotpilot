"""Start an SSD with hlboot.efi in virtual machines that play Jetsons with an old firmware (fake.c), and check what happens.

    python3 run.py --manifest <of an image> --capsules <folder with the two files> --programs <folder>

"programs" has fake.efi and launcher.efi, built like hlboot.efi. With NVIDIA's own boot program there too, as L4TLauncher.efi, that one is
started with and without hlboot.efi, and has to print the same. Needs qemu-system-aarch64 and AAVMF.
Writing the flash of a real board is not part of this.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import disk_layout
import jetson_firmware as firmware

SIZE = 4 << 30
ESP = 'c12a7328-f81f-11d2-ba4b-00a0c93ec93b'
(NO_TABLE, NO_MODULE, FAILS, POWER_CUT, SUPER, NO_BOARD_VALUE, LEFTOVER, FALLS_BACK, UNSUPPORTED, OTHER_BOARD,
 OTHER_TRIES, LINUX_FAILS) = (1 << n for n in range(12))
NANO, NANO_4GB, NX, FOREIGN = '699-13767-0005-300 K.2', '699-13767-0004-300 K.2', '699-13767-0000-300 K.2', '900-83767-0005-000 A.1'
TWO, ONE = ['35.5.0', '36.4.3'], ['36.4.3']
# name: firmware, flags, module, what is written, starts, state, reason, further checks
SCENES = {
  'new': ('36.4.3', 0, NANO, [], 1, 'ready', ''),
  'newer': ('39.2.0', SUPER, NANO, [], 1, 'ready', ''),
  'new-nx': ('36.4.7', 0, NX, [], 1, 'ready', ''),
  'old': ('35.3.1', 0, NANO, TWO, 5, 'ready', ''),
  'old-never-used': ('35.3.1', NO_BOARD_VALUE, NANO, TWO, 5, 'ready', ''),
  'kit-carrier': ('35.5.0', 0, NANO, ONE, 3, 'ready', ''),
  'another-ssd-before': ('35.5.0', OTHER_TRIES, NANO, ONE, 3, 'ready', ''),
  'middle': ('35.5.0', SUPER, NANO, ONE, 3, 'ready', ''),
  'power-cut': ('35.4.1', POWER_CUT, NANO, TWO, 7, 'ready', ''),
  'always-fails': ('35.3.1', FAILS, NANO, [], 7, 'refused', 'gave-up'),
  'falls-back': ('35.3.1', FALLS_BACK, NANO, ['35.5.0'] * 3, 13, 'refused', 'gave-up'),
  'linux-fails': ('35.5.0', LINUX_FAILS, NANO, ONE * 3, 10, 'refused', 'gave-up'),
  'leftover': ('35.3.1', LEFTOVER, NANO, [], 1, 'refused', 'other-update'),
  'other-disk': ('35.3.1', 0, NANO, [], 1, 'refused', 'other-disk'),
  'unsupported': ('35.3.1', UNSUPPORTED, NANO, [], 1, 'refused', 'not-allowed'),
  'other-carrier': ('35.3.1', 0, NANO, [], 1, 'refused', 'carrier-other'),
  'other-maker': ('35.3.1', OTHER_BOARD, NANO, [], 1, 'refused', 'carrier-other'),
  'too-old': ('35.1.0', 0, NANO, [], 1, 'refused', 'version-other'),
  'changed-flash': ('35.6.5', 0, NANO, [], 1, 'refused', 'version-other'),
  'no-version': ('35.3.1', NO_TABLE, NANO, [], 1, 'refused', 'version-unknown'),
  'nx': ('35.3.1', 0, NX, [], 1, 'refused', 'board-other'),
  'nano-4gb': ('35.5.0', 0, NANO_4GB, [], 1, 'refused', 'board-other'),
  'foreign-number': ('35.3.1', 0, FOREIGN, [], 1, 'refused', 'board-unknown'),
  'no-module': ('35.3.1', NO_MODULE, NANO, [], 1, 'refused', 'board-unknown'),
  'file-damaged': ('35.3.1', 0, NANO, [], 1, 'refused', 'file'),
  'second-file-damaged': ('35.3.1', 0, NANO, [], 1, 'refused', 'file'),
  'number-missing': ('35.3.1', 0, NANO, [], 1, 'refused', 'file'),
  'launcher-missing': ('35.3.1', 0, NANO, [], 1, 'refused', 'file'),
  'file-missing': ('35.5.0', 0, NANO, [], 1, 'refused', 'file'),
  'no-room': ('35.3.1', 0, NANO, [], 1, 'refused', 'disk'),
  'no-spare-partition': ('35.3.1', 0, NANO, [], 1, 'refused', 'file'),
  'status-missing': ('35.5.0', 0, NANO, ONE, 3, None, None),
}

CARRIERS = {'kit-carrier': '699-13768-0000-300 K.2', 'other-carrier': '699-14201-0000-100 A.1'}


def number(version):
  major, minor, patch = map(int, version.split('.'))
  return major << 16 | minor << 8 | patch


class Disk:
  def __init__(self, path):
    self.stream = open(path, 'r+b')

  def read(self, offset, size):
    self.stream.seek(offset)
    return self.stream.read(size)

  def write(self, offset, data):
    self.stream.seek(offset)
    self.stream.write(data)
    self.stream.flush()

  place = write


def prepare(name, folder, args, manifest, launcher):
  esp, spare = firmware.partition(manifest['partitions'], number=manifest['esp']), firmware.partition(manifest['partitions'], name=firmware.SPARE)
  image = folder / 'ssd.img'
  with open(image, 'wb') as stream:
    stream.truncate(SIZE)
  disk = Disk(image)
  size = (esp['end'] + 1 - esp['start']) * 512
  disk.write(esp['start'] * 512, firmware.volume({firmware.BOOT: launcher}, size, 1))
  paths = [args.capsules / capsule['file'] for capsule in firmware.capsules()]
  start = firmware.boot_volume(manifest, firmware.launcher(disk, manifest), firmware.program(), bytes(range(1, 9)))
  disk.place(spare['start'] * 512, firmware.spare_volume(manifest, paths))
  disk.place(esp['start'] * 512, start)
  if name in ('file-damaged', 'second-file-damaged'):  # 40 MB and 11 MB, one behind the other
    at = spare['start'] * 512 + ((20 if name == 'file-damaged' else 46) << 20)
    disk.write(at, bytes(byte ^ 1 for byte in disk.read(at, 1)))
  if name == 'file-missing':
    disk.write(spare['start'] * 512, firmware.volume({'HL/FW355.CAP': b'x'}, (spare['end'] + 1 - spare['start']) * 512, 1))
  if name == 'no-spare-partition':
    disk.write(spare['start'] * 512, bytes(1 << 20))
  if name in ('no-room', 'status-missing', 'number-missing', 'launcher-missing'):
    files = {firmware.BOOT: firmware.PROGRAM.read_bytes(), firmware.LAUNCHER: launcher, firmware.DISK: bytes(range(1, 9)),
             firmware.STATUS: b' ' * 4096}
    if name == 'no-room':
      files['FILL.BIN'] = bytes(40 << 20)
    else:
      del files[{'status': firmware.STATUS, 'number': firmware.DISK, 'launcher': firmware.LAUNCHER}[name.split('-')[0]]]
    disk.write(esp['start'] * 512, firmware.volume(files, size, 1))
  guids = {row['number']: f'00000000-0000-4000-8000-{row["number"]:012d}' for row in manifest['partitions']}
  head, tail = disk_layout.build(manifest['partitions'], SIZE, '00000000-0000-4000-8000-0000000000ff', guids)
  disk.write(0, head)
  disk.write(SIZE - len(tail), tail)
  return disk, esp['start'] * 512


def another(folder):
  """An SD card that was left in: a boot partition without a boot program, in front of the SSD."""
  rows = [{'number': 1, 'name': 'esp', 'type': ESP, 'start': 2048, 'end': 2047 + (40 << 11)},
          {'number': 2, 'name': 'data', 'type': '0fc63daf-8483-4772-8e79-3d69d8477de4', 'start': 2048 + (40 << 11), 'end': disk_layout.GROW}]
  head, tail = disk_layout.build(rows, 64 << 20, '00000000-0000-4000-8000-0000000000fe', {n: f'00000000-0000-4000-8000-00000000000{n}' for n in (1, 2)})
  path = folder / 'another.img'
  with open(path, 'wb') as stream:
    stream.truncate(64 << 20)
  disk = Disk(path)
  disk.write(0, head)
  disk.write(2048 * 512, firmware.volume({'EFI/UPDATEC/OLD.CAP': b'x'}, 40 << 20, 3))
  disk.write((64 << 20) - len(tail), tail)
  disk.stream.close()
  return ['-drive', f'if=none,id=sd,format=raw,cache=unsafe,file={path}', '-device', 'virtio-blk-pci,drive=sd']


def start(folder, version, flags, module, args, carrier='', more=()):
  scene = struct.pack('<III32s32s', number(version), 0x230000 if '35' in version else 0x240000, flags, module.encode(), carrier.encode())
  with open(folder / 'fake.img', 'wb') as stream:
    stream.write(firmware.volume({firmware.BOOT: (args.programs / 'fake.efi').read_bytes(), 'SCENE.BIN': scene}, 64 << 20, 2))
    stream.truncate(64 << 20)
  shutil.copy('/usr/share/AAVMF/AAVMF_VARS.fd', folder / 'vars.fd')
  try:
    result = subprocess.run(
      ['qemu-system-aarch64', '-M', 'virt', '-cpu', 'cortex-a57', '-m', '1024', '-nographic', '-nic', 'none',
       '-drive', 'if=pflash,format=raw,readonly=on,file=/usr/share/AAVMF/AAVMF_CODE.no-secboot.fd',
       '-drive', f'if=pflash,format=raw,cache=unsafe,file={folder}/vars.fd',
       '-drive', f'if=none,id=fake,format=raw,cache=unsafe,file={folder}/fake.img', '-device', 'virtio-blk-pci,drive=fake,bootindex=0', *more,
       '-drive', f'if=none,id=ssd,format=raw,cache=unsafe,file={folder}/ssd.img', '-device', 'nvme,drive=ssd,serial=1'],
      stdin=subprocess.DEVNULL, capture_output=True, timeout=args.timeout)
    log = result.stdout.decode('utf-8', 'replace')
  except subprocess.TimeoutExpired as error:
    log = (error.stdout or b'').decode('utf-8', 'replace') + '\nTIMEOUT\n'
  (folder / 'log.txt').write_text(log)
  return log


def compare(args, manifest):
  """NVIDIA's program finds no Jetson here. It has to find the same nothing behind hlboot.efi."""
  launcher, printed = (args.programs / 'L4TLauncher.efi').read_bytes(), []
  for name in ('real', 'real-alone'):
    folder = args.work / name
    shutil.rmtree(folder, ignore_errors=True)
    folder.mkdir(parents=True)
    disk, esp = prepare(name, folder, args, manifest, launcher)
    if name == 'real-alone':
      row = firmware.partition(manifest['partitions'], number=manifest['esp'])
      disk.write(esp, firmware.volume({firmware.BOOT: launcher}, (row['end'] + 1 - row['start']) * 512, 1))
    disk.stream.close()
    log = start(folder, '36.4.3', 0, NANO, args)
    if not args.keep:
      (folder / 'ssd.img').unlink()
    # Behind it there is one line more, because NVIDIA's program does not find its system here.
    lines = [line.strip() for line in log.replace('\r', '\n').split('\n') if line.strip() and not line.startswith('HL Pilot: NVIDIA')]
    first = next((at for at, line in enumerate(lines) if line.startswith('FAKE start')), len(lines))
    printed.append(lines[first:])
  return printed


def play(name, args, manifest):
  version, flags, module, written, starts, state, reason = SCENES[name]
  folder = args.work / name
  shutil.rmtree(folder, ignore_errors=True)
  folder.mkdir(parents=True)
  disk, esp = prepare(name, folder, args, manifest, (args.programs / 'launcher.efi').read_bytes())
  log = start(folder, version, flags, module, args, CARRIERS.get(name, ''), another(folder) if name == 'other-disk' else ())
  lines = [line.strip() for line in log.replace('\r', '\n').split('\n')]
  row = {'type': ESP, 'start': esp // 512}
  report = firmware.report(disk, [row])
  last = report and report['last'] or {}
  launched = [line for line in lines if line.startswith('LAUNCHER ')]
  end = version if name in ('falls-back', 'linux-fails') else written[-1] if written else '0.0.0' if name == 'no-version' else version
  checks = {
    'written': [line.split()[-1] for line in lines if line.startswith('FAKE written')] == written,
    'starts': sum(line.startswith('FAKE start ') for line in lines) == starts,
    # With what is left behind on the board and on the SSD
    'launched': launched == ([] if name == 'launcher-missing' else [
      f'LAUNCHER disk=1 options=52 wishes=0 board={0 if flags & NO_BOARD_VALUE and not written else 2 if written or reason == "gave-up" else 1}' +
      f' tries={int(bool(written) or reason == "gave-up")} folder={3 if name == "leftover" else 2 if written or reason in ("gave-up", "disk") else 0}'] * (4 if name == 'linux-fails' else 1)),
    'returned': f'FAKE returned {14 if name == "launcher-missing" else 0}' in lines,
    'requests': all('type=1 wishes=4 connects=1' in line for line in lines if line.startswith('FAKE reset')),
    'refused by the firmware': not any('refused' in line or 'unknown' in line or 'no folder' in line for line in lines if line.startswith('FAKE')),
    'state': state is None or (last.get('state'), last.get('reason')) == (state, reason),
    'version': state is None or last.get('firmware') == end,
    # Whether it was this SSD that has updated this board, for the web settings
    'try': state != 'ready' or last.get('try') == ('1' if written else '0'),
  }
  failed = [key for key, good in checks.items() if not good]
  disk.stream.close()
  if not failed and not args.keep:
    (folder / 'ssd.img').unlink()
  return name, failed, last, launched


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  for name in ('manifest', 'capsules', 'programs'):
    parser.add_argument('--' + name, type=Path, required=True)
  parser.add_argument('--work', type=Path, default=Path('work'))
  parser.add_argument('--timeout', type=int, default=240)
  parser.add_argument('--jobs', type=int, default=1)
  parser.add_argument('--keep', action='store_true')
  parser.add_argument('names', nargs='*')
  args = parser.parse_args()
  manifest = json.loads(args.manifest.read_text())
  bad = 0
  with ThreadPoolExecutor(args.jobs) as pool:
    for name, failed, last, launched in pool.map(lambda name: play(name, args, manifest), [name for name in args.names or SCENES if name != 'real']):
      bad += bool(failed)
      print('FAIL' if failed else 'ok  ', name, failed or '', {key: value for key, value in last.items() if value},
            '' if launched else 'NOT LAUNCHED', flush=True)
  if not args.names and (args.programs / 'L4TLauncher.efi').exists() or 'real' in args.names:
    with_it, alone = compare(args, manifest)
    good = with_it == alone and len(alone) > 1
    bad += not good
    print('ok  ' if good else 'FAIL', 'real', alone if good else (with_it, alone), flush=True)
  sys.exit(bool(bad))


if __name__ == '__main__':
  main()
