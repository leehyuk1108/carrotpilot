"""Start an SSD with hlboot.efi in virtual machines that play Jetsons with an old firmware (fake.c), and check what happens.

    python3 run.py --manifest <of an image> --capsules <folder with the two files> --programs <folder>

"programs" has fake.efi and launcher.efi, built like hlboot.efi, and may have L4TLauncher.efi. Needs qemu-system-aarch64 and AAVMF.
Writing the flash of a real board is not part of this.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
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
NO_TABLE, NO_MODULE, FAILS, POWER_CUT, SUPER, NO_BOARD_VALUE, LEFTOVER = (1 << n for n in range(7))
NANO, NANO_4GB, NX, FOREIGN = '699-13767-0005-300 K.2', '699-13767-0004-300 K.2', '699-13767-0000-300 K.2', '900-83767-0005-000 A.1'
TWO, ONE = ['35.5.0', '36.4.3'], ['36.4.3']
# name: firmware, flags, module, what is written, starts, state, reason, further checks
SCENES = {
  'new': ('36.4.3', 0, NANO, [], 1, 'ready', ''),
  'newer': ('39.2.0', SUPER, NANO, [], 1, 'ready', ''),
  'new-nx': ('36.4.7', 0, NX, [], 1, 'ready', ''),
  'old': ('35.3.1', 0, NANO, TWO, 5, 'ready', ''),
  'old-never-used': ('35.3.1', NO_BOARD_VALUE | LEFTOVER, NANO, TWO, 5, 'ready', ''),
  'middle': ('35.5.0', SUPER, NANO, ONE, 3, 'ready', ''),
  'power-cut': ('35.4.1', POWER_CUT, NANO, TWO, 7, 'ready', ''),
  'always-fails': ('35.3.1', FAILS, NANO, [], 7, 'refused', 'gave-up'),
  'too-old': ('35.1.0', 0, NANO, [], 1, 'refused', 'version-other'),
  'changed-flash': ('35.6.5', 0, NANO, [], 1, 'refused', 'version-other'),
  'no-version': ('35.3.1', NO_TABLE, NANO, [], 1, 'refused', 'version-unknown'),
  'nx': ('35.3.1', 0, NX, [], 1, 'refused', 'board-other'),
  'nano-4gb': ('35.5.0', 0, NANO_4GB, [], 1, 'refused', 'board-other'),
  'foreign-number': ('35.3.1', 0, FOREIGN, [], 1, 'refused', 'board-unknown'),
  'no-module': ('35.3.1', NO_MODULE, NANO, [], 1, 'refused', 'board-unknown'),
  'file-damaged': ('35.3.1', 0, NANO, [], 1, 'refused', 'file'),
  'file-missing': ('35.5.0', 0, NANO, [], 1, 'refused', 'file'),
  'no-room': ('35.3.1', 0, NANO, [], 1, 'refused', 'disk'),
  'no-spare-partition': ('35.3.1', 0, NANO, [], 1, 'refused', 'file'),
  'status-missing': ('35.5.0', 0, NANO, ONE, 3, None, None),
}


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

  def digest(self, ranges):
    value = hashlib.sha256()
    for offset, size in ranges:
      value.update(self.read(offset, size))
    return value.hexdigest()


def prepare(name, folder, args, manifest, launcher):
  esp, spare = firmware.partition(manifest['partitions'], number=manifest['esp']), firmware.partition(manifest['partitions'], name=firmware.SPARE)
  image = folder / 'ssd.img'
  with open(image, 'wb') as stream:
    stream.truncate(SIZE)
  disk = Disk(image)
  size = (esp['end'] + 1 - esp['start']) * 512
  disk.write(esp['start'] * 512, firmware.volume({firmware.BOOT: launcher}, size, 1))
  paths = [args.capsules / capsule['file'] for capsule in firmware.capsules()]
  firmware.install(disk, manifest, firmware.launcher(disk, manifest), paths, bytes(range(1, 9)))
  if name == 'file-damaged':
    at = spare['start'] * 512 + (20 << 20)
    disk.write(at, bytes(byte ^ 1 for byte in disk.read(at, 1)))
  if name == 'file-missing':
    disk.write(spare['start'] * 512, firmware.volume({'HL/FW355.CAP': b'x'}, (spare['end'] + 1 - spare['start']) * 512, 1))
  if name == 'no-spare-partition':
    disk.write(spare['start'] * 512, bytes(1 << 20))
  if name in ('no-room', 'status-missing'):
    files = {firmware.BOOT: firmware.PROGRAM.read_bytes(), firmware.LAUNCHER: launcher, firmware.DISK: bytes(range(1, 9))}
    if name == 'no-room':
      files |= {firmware.STATUS: b' ' * 4096, 'FILL.BIN': bytes(40 << 20)}
    disk.write(esp['start'] * 512, firmware.volume(files, size, 1))
  guids = {row['number']: f'00000000-0000-4000-8000-{row["number"]:012d}' for row in manifest['partitions']}
  head, tail = disk_layout.build(manifest['partitions'], SIZE, '00000000-0000-4000-8000-0000000000ff', guids)
  disk.write(0, head)
  disk.write(SIZE - len(tail), tail)
  return disk, esp['start'] * 512


def play(name, args, manifest):
  version, flags, module, written, starts, state, reason = SCENES[name]
  folder = args.work / name
  shutil.rmtree(folder, ignore_errors=True)
  folder.mkdir(parents=True)
  real = name.startswith('real')
  launcher = (args.programs / ('L4TLauncher.efi' if real else 'launcher.efi')).read_bytes()
  disk, esp = prepare(name, folder, args, manifest, launcher)
  scene = struct.pack('<III32s', number(version), 0x230000 if '35' in version else 0x240000, flags, module.encode())
  (folder / 'fake.img').write_bytes(firmware.volume({firmware.BOOT: (args.programs / 'fake.efi').read_bytes(), 'SCENE.BIN': scene}, 64 << 20, 2))
  shutil.copy('/usr/share/AAVMF/AAVMF_VARS.fd', folder / 'vars.fd')
  try:
    result = subprocess.run(
      ['qemu-system-aarch64', '-M', 'virt', '-cpu', 'cortex-a57', '-m', '1024', '-nographic', '-nic', 'none',
       '-drive', 'if=pflash,format=raw,readonly=on,file=/usr/share/AAVMF/AAVMF_CODE.no-secboot.fd',
       '-drive', f'if=pflash,format=raw,cache=unsafe,file={folder}/vars.fd',
       '-drive', f'if=none,id=fake,format=raw,cache=unsafe,file={folder}/fake.img', '-device', 'virtio-blk-pci,drive=fake,bootindex=0',
       '-drive', f'if=none,id=ssd,format=raw,cache=unsafe,file={folder}/ssd.img', '-device', 'nvme,drive=ssd,serial=1'],
      stdin=subprocess.DEVNULL, capture_output=True, timeout=args.timeout)
    log = result.stdout.decode('utf-8', 'replace')
  except subprocess.TimeoutExpired as error:
    log = (error.stdout or b'').decode('utf-8', 'replace') + '\nTIMEOUT\n'
  (folder / 'log.txt').write_text(log)
  lines = [line.strip() for line in log.replace('\r', '\n').split('\n')]
  row = {'type': 'c12a7328-f81f-11d2-ba4b-00a0c93ec93b', 'start': esp // 512}
  report = firmware.report(disk, [row])
  last = report and report['last'] or {}
  launched = [line for line in lines if line.startswith('LAUNCHER ')]
  checks = {
    'written': [line.split()[-1] for line in lines if line.startswith('FAKE written')] == written,
    'starts': sum(line.startswith('FAKE start') for line in lines) == starts,
    'launched': launched == ['LAUNCHER disk=1 options=52 wishes=0 next=0 tries=' + ('1' if reason == 'gave-up' else '0') +
                             ' folder=' + ('0' if not written and reason not in ('gave-up', 'disk') else '2')],
    'returned': 'FAKE returned 0' in lines,
    'requests': all('type=1 same-disk=1 wishes=4' in line for line in lines if line.startswith('FAKE reset')),
    'refused by the firmware': not any('refused' in line or 'unknown' in line or 'no folder' in line for line in lines if line.startswith('FAKE')),
    'state': state is None or (last.get('state'), last.get('reason')) == (state, reason),
    'version': state is None or last.get('firmware') == (written[-1] if written else '0.0.0' if name == 'no-version' else version),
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
    for name, failed, last, launched in pool.map(lambda name: play(name, args, manifest), args.names or SCENES):
      bad += bool(failed)
      print('FAIL' if failed else 'ok  ', name, failed or '', {key: value for key, value in last.items() if value},
            '' if launched else 'NOT LAUNCHED', flush=True)
  sys.exit(bool(bad))


if __name__ == '__main__':
  main()
