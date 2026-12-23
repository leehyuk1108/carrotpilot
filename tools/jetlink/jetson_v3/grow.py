#!/usr/bin/python3 -IB
"""Jetson only. The disk is written with a small file system in a partition that already fills the disk.

Every start compares the two. A first start that lost power continues here, and a full-size disk needs nothing.
"""
import os
from pathlib import Path
import re
import subprocess

MARGIN = 256 << 20


def run(*args, timeout=280):
  return subprocess.run(args, check=True, capture_output=True, text=True, timeout=timeout).stdout.strip()


def filesystem_size(header):
  count = re.search(r'^Block count:\s+(\d+)$', header, re.M)
  size = re.search(r'^Block size:\s+(\d+)$', header, re.M)
  return int(count[1]) * int(size[1])


def main(command=run):
  device = str(Path(command('findmnt', '-nro', 'SOURCE', '/')).resolve())
  if not re.fullmatch(r'/dev/(nvme\d+n\d+p\d+|mmcblk\d+p\d+|vd[a-z]\d+)', device) or command('findmnt', '-nro', 'FSTYPE', '/') != 'ext4':
    raise SystemExit('Unexpected root file system: ' + device)
  partition = int(command('blockdev', '--getsize64', device))
  before = filesystem_size(command('dumpe2fs', '-h', device))
  if partition - before <= MARGIN:
    print('Full size already:', before)
    return
  command('resize2fs', device)
  print('Grown from', before, 'to', filesystem_size(command('dumpe2fs', '-h', device)))


if __name__ == '__main__':
  if os.geteuid() != 0:
    raise SystemExit('Run as root')
  main()
