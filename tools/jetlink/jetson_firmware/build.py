"""Build hlboot.efi from hlboot.c. Needs clang and LLVM's lld, both of which come with Xcode and the Android build tools:

    python3 tools/jetlink/jetson_firmware/build.py --lld ~/Library/Android/sdk/build-tools/35.0.0/lld-bin/lld

The versions, sizes and hashes in jetson_firmware.json become part of the program, so a changed file on the SSD is never used.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
CONFIG = HERE.parent / 'jetson_firmware.json'
OUTPUT = HERE / 'hlboot.efi'


def number(version):
  major, minor, patch = map(int, version.split('.'))
  return major << 16 | minor << 8 | patch


def source():
  """Says which source a program was built from. It is in the program, and in what that leaves on the SSD."""
  value = hashlib.sha256()
  for path in (HERE / 'hlboot.c', HERE / 'decide.h', HERE / 'efi.h', CONFIG):
    value.update(hashlib.sha256(path.read_bytes()).digest())
  return value.hexdigest()[:12]


def header(config):
  lines = ['// Written by build.py from jetson_firmware.json.', '#pragma once', '#include "efi.h"',
           'typedef struct { u32 version, size; u8 sha256[32]; const u16 *file; } capsule_t;',
           f'#define BOARD "{config["board"]}"', f'#define SOURCE "{source()}"']
  lines += [f'#define {name.upper()} {number(config[name]):#x}u  // {config[name]}' for name in ('oldest', 'newest', 'enough')]
  lines += [f'#define CAPSULES {len(config["capsules"])}u', 'static const capsule_t capsules[CAPSULES] = {']
  for capsule in config['capsules']:
    data = ', '.join(f'0x{byte:02x}' for byte in bytes.fromhex(capsule['sha256']))
    lines.append(f'  {{{number(capsule["version"]):#x}u, {capsule["size"]}u, {{{data}}}, u"\\\\HL\\\\{capsule["file"]}"}},')
  return '\n'.join([*lines, '};', ''])


def build(source, output, config, clang, lld, flags=()):
  with tempfile.TemporaryDirectory() as folder:
    folder = Path(folder)
    (folder / 'capsules.h').write_text(header(config))
    subprocess.run([clang, '-target', 'aarch64-unknown-windows', '-std=c11', '-ffreestanding', '-fshort-wchar', '-fno-stack-protector',
                    '-mgeneral-regs-only', '-O2', '-Wall', '-Wextra', '-Werror', '-I', str(folder), '-I', str(HERE),
                    *flags, '-c', str(source), '-o', str(folder / 'x.obj')], check=True)
    subprocess.run([lld, '-flavor', 'link', '/subsystem:efi_application', '/entry:efi_main', '/nodefaultlib', '/Brepro', f'/out:{output}',
                    str(folder / 'x.obj')], check=True)


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('--clang', default='/usr/bin/clang')
  parser.add_argument('--lld', required=True)
  parser.add_argument('--output', type=Path, default=OUTPUT)
  args = parser.parse_args()
  build(HERE / 'hlboot.c', args.output, json.loads(CONFIG.read_text()), args.clang, args.lld)
  digest = hashlib.sha256(args.output.read_bytes()).hexdigest()
  args.output.with_suffix('.sha256').write_text(digest + '\n')  # The comma compares it before it puts the program on an SSD.
  print(digest, args.output.stat().st_size)


if __name__ == '__main__':
  main()
