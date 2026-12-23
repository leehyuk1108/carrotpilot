"""Build the portable PC/Jetson zip. Never collect local pairing data or private files."""
import argparse
import hashlib
from pathlib import Path
import re
import tarfile
import zipfile

if __package__:
  from . import install
else:
  import install


def build(upstream, out, origin):
  if not re.fullmatch(r'https://[a-z0-9-]+\.[a-z0-9-]+\.ts\.net:18771', origin):
    raise ValueError('Expected private Tailscale endpoint')
  install.verify(upstream)
  package = out / 'HLPilot-Jetson-V3.zip'
  out.mkdir(exist_ok=True, parents=True)
  files = {n: (Path(__file__).parent / n).read_bytes() for n in
           ('install.py', 'prepare-bsp.sh', 'host.py', 'jetson.py', 'README.md')}
  files['mirror.txt'] = (origin + '\n').encode()
  for name in ('install-n16.sh', install.ARCHIVE, install.ARCHIVE + '.sha256'):
    files[name] = (upstream / name).read_bytes()
  with tarfile.open(upstream / install.ARCHIVE, 'r:gz') as src:
    files['LICENSE-JETLINK'] = src.extractfile(install.ARCHIVE.removesuffix('.tar.gz') + '/LICENSE').read()
  files['CONTENTS.sha256'] = ''.join(hashlib.sha256(b).hexdigest() + '  ' + name + '\n' for name, b in files.items()).encode()
  with zipfile.ZipFile(package, 'w') as z:
    for name, data in files.items():
      entry = zipfile.ZipInfo('HLPilot-Jetson-V3/' + name)
      entry.external_attr = (0o100755 if name.endswith(('.py', '.sh')) else 0o100644) << 16
      z.writestr(entry, data)
  (out / 'SHA256SUMS').write_text(hashlib.sha256(package.read_bytes()).hexdigest() + '  ' + package.name + '\n')
  (out / 'README.md').write_bytes(files['README.md'])
  return package


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('upstream', type=Path)
  parser.add_argument('output', type=Path)
  parser.add_argument('origin')
  args = parser.parse_args()
  print(build(args.upstream, args.output, args.origin))
