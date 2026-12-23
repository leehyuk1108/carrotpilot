"""Mac, Linux or Windows OpenSSH client for a paired comma. No private keys are copied."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
TOOL = '/data/openpilot/tools/jetlink/v3_usb.py'


def via(comma, board, action, *args, **kw):
  if not re.fullmatch(r'(?:[a-z_][\w-]*@)?[a-zA-Z0-9_][a-zA-Z0-9_.-]*', comma) or board not in ('nx', 'nano'):
    raise ValueError('Use a trusted comma SSH alias or user@address')
  tty = ['-tt'] if action in ('shell', 'runtime') else ['-T']
  cmd = ['ssh', *tty, '-o', 'ForwardAgent=no', '-o', 'ClearAllForwardings=yes', '-o', 'StrictHostKeyChecking=yes',
         '-o', 'ConnectTimeout=8', comma, shlex.join(['python3', TOOL, board, action, *args])]
  return subprocess.run(cmd, check=True, **kw)


def sha(path):
  h = hashlib.sha256()
  with path.open('rb') as src:
    while block := src.read(1024 * 1024):
      h.update(block)
  return h.hexdigest()


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('board', choices=['nx', 'nano'])
  parser.add_argument('comma', help='existing trusted comma SSH alias')
  parser.add_argument('action', choices=['prepare', 'pair', 'status', 'shell', 'runtime', 'internet-on', 'internet-off', 'logs', 'hold', 'resume',
                                         'get', 'put', 'run'])
  parser.add_argument('args', nargs=argparse.REMAINDER)
  options = parser.parse_args()
  b, c, action, args = options.board, options.comma, options.action, options.args
  if action in ('get', 'put') and len(args) != 2:
    parser.error('get REMOTE LOCAL or put LOCAL REMOTE')
  if action == 'prepare':
    request = json.loads(via(c, b, 'key', capture_output=True).stdout)
    path = HERE / ('request-' + b + '.json')
    if path.exists() and json.loads(path.read_text()) != request:
      raise ValueError('Use a separate kit folder for a different comma.')
    path.write_text(json.dumps(request) + '\n')
    print('Public enrollment file:', path)
  elif action == 'pair':
    receipt = json.loads((HERE / ('receipt-' + b + '.json')).read_text())
    print('Jetson USB SSH:', receipt['fingerprint'])
    if input('젯슨 설치 화면의 SHA256 지문과 같으면 YES 입력 > ').strip() != 'YES':
      raise SystemExit('No pairing changes made')
    via(c, b, 'pair', input=json.dumps(receipt).encode())
    via(c, b, 'mirror', input=(HERE / 'mirror.txt').read_bytes())
    via(c, b, 'internet-on')
  elif action == 'get':
    remote, dest = args[0], Path(args[1])
    if dest.exists():
      raise FileExistsError(dest)
    with tempfile.TemporaryDirectory(dir=dest.parent) as folder:
      temp = Path(folder) / 'file'
      with temp.open('wb') as out:
        via(c, b, 'run', 'cat', '--', remote, stdout=out)
      if sha(temp) != via(c, b, 'run', 'sha256sum', '--', remote, capture_output=True).stdout.decode().split()[0]:
        raise ValueError('File changed in transit')
      os.link(temp, dest)
    print('SHA-256 OK')
  elif action == 'put':
    source, remote = Path(args[0]), args[1]
    receiver = """import sys, shutil, hashlib, tempfile, os
from pathlib import Path
dest = Path(sys.argv[1])
with tempfile.TemporaryDirectory(dir=dest.parent) as d:
  target = Path(d) / 'upload'
  with target.open('xb') as f:
    shutil.copyfileobj(sys.stdin.buffer, f)
  h = hashlib.sha256()
  with target.open('rb') as f:
    for block in iter(lambda: f.read(1048576), b''):
      h.update(block)
  if h.hexdigest() != sys.argv[2]:
    raise ValueError('File changed in transit')
  os.link(target, dest)
"""
    with source.open('rb') as stream:
      via(c, b, 'run', 'python3', '-I', '-c', receiver, remote, sha(source), stdin=stream)
    print('SHA-256 OK')
  elif action == 'logs':
    via(c, b, 'run', 'journalctl', '-u', 'jetlink-server', '-u', 'hl-jetson-usb', '-n', '60', '--no-pager')
  elif action == 'runtime':
    via(c, b, 'runtime')
    via(c, b, 'resume')
  else:
    via(c, b, action, *args)


if __name__ == '__main__':
  main()
