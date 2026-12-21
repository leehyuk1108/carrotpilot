"""Parked-only, content-addressed ONNX delivery for a USB Jetson missing an engine."""
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import time
import urllib.request
from urllib.parse import urlsplit

from jetlink.registry.lfs import LFS_ENDPOINTS, Pointer, lfs_resolve
from openpilot.selfdrive.modeld.jetlink.mac import PreparationDeferred

CACHE = Path('/data/media/0/models/hl-jetlink-v3')
INDEX = 'https://raw.githubusercontent.com/ssikssik/ssikssik-jetson/25132c858564ec0ea91409ad7f0582acbb7db1d4/models.json'
CHUNK = 1 << 20
BEHAVIOR = '8850f52401a6a70d0e4666dc0f2040d25fb1c331c87971bd7d659569406b9061'
BEHAVIOR_SOURCE = 'ef60867c007aae2da342f84fb5689e2801a1ff9affacecb32acd9f0a89614332'


class _HttpsOnly(urllib.request.HTTPRedirectHandler):
  def redirect_request(self, req, fp, code, msg, headers, newurl):
    if urlsplit(newurl).scheme != 'https':
      raise ValueError('Jetson download requires HTTPS')
    return super().redirect_request(req, fp, code, msg, headers, newurl)


def _open(url, timeout=12):
  return urllib.request.build_opener(_HttpsOnly).open(url, timeout=timeout)


def sources(row, check):
  # Keep upstream download links out of the UI, persisted state and logs.
  check()
  with _open(INDEX) as response:
    entries = json.loads(response.read(256 * 1024))
  item = next((v for v in entries if v.get('sha') == row['sha'] and v.get('size') == row['size']), None)
  if not item:
    raise ValueError('Model not found in pinned server index')
  export = item.get('export')
  if export and re.fullmatch(r'[a-f0-9-]{36}/[0-9]+', export):
    yield f'https://huggingface.co/commaai/openpilot_driving_models/resolve/main/{export}/big_driving_supercombo.onnx'
  if url := item.get('url'):
    parsed = urlsplit(url)
    if parsed.scheme == 'https' and parsed.hostname in ('upload.shind0.synology.me', 'lunabox.myqnapcloud.com', 'huggingface.co'):
      yield url
    return
  oid = BEHAVIOR_SOURCE if row['sha'] == BEHAVIOR else row['sha']
  yield f'https://huggingface.co/buckets/commaai/openpilot-lfs/resolve/sha256/{oid}'
  for endpoint in LFS_ENDPOINTS:
    check()
    url = lfs_resolve(endpoint, Pointer(oid, row['size']), timeout=10, opener=_open)
    if url and urlsplit(url).scheme == 'https':
      yield url


def _verified(path, row, check, report):
  if not path.is_file() or path.stat().st_size != row['size']:
    return False
  value = hashlib.sha256()
  with path.open('rb') as f:
    while block := f.read(4 * CHUNK):
      check()
      value.update(block)
      report('verify', f.tell() / row['size'])
  return value.hexdigest() == row['sha']


def _bind_behavior(path):
  # Exact export and 1.0 default from ssikssik-pilot 35df95efd, openpilot/jetlink_models.py.
  # Only after checking the source hash, then verify the final catalog hash again.
  with path.open('r+b') as stream:
    stream.seek(767_063_594)
    if stream.read(18) != b'Z\xd8\x01\n\rbehavior_cond':
      raise ValueError('Unexpected behavior graph')
    stream.seek(767_063_594)
    stream.write(b'*\xd8\x01\x08\x01\x08\x01\x10\x01"\x04\x00\x00\x80?B\rbehavior_condb\xba\x01'
                 + b'ssikssik-pilot: behavior_cond fixed at the upstream default 1.0 for Jetlink.'.ljust(186))


def _fetch(url, row, path, check, report):
  digest = hashlib.sha256()
  deadline = time.monotonic() + 1800
  with _open(url) as response, path.open('wb') as stream:
    while True:
      check()
      if time.monotonic() >= deadline:
        raise TimeoutError('Jetson download timed out')
      block = response.read(CHUNK)
      if not block:
        break
      if stream.tell() + len(block) > row['size']:
        raise ValueError('Oversized Jetson model')
      stream.write(block)
      digest.update(block)
      report('download', stream.tell() / row['size'])
    if stream.tell() != row['size']:
      raise ValueError('Incomplete Jetson model')
    stream.flush()
    os.fsync(stream.fileno())
  if row['sha'] == BEHAVIOR and digest.hexdigest() == BEHAVIOR_SOURCE:
    _bind_behavior(path)
    if _verified(path, row, check, report):
      return
  if digest.hexdigest() != row['sha']:
    raise ValueError('Jetson model checksum mismatch')


def model_file(row, check, report):
  check()
  CACHE.mkdir(parents=True, exist_ok=True)
  target = CACHE / (row['sha'] + '.onnx')
  if _verified(target, row, check, report):
    return target
  if shutil.disk_usage(CACHE).free < row['size'] + (512 << 20):
    raise OSError('Not enough free space for the Jetson model')
  report('download', 0.)
  try:
    with tempfile.TemporaryDirectory(dir=CACHE) as d:
      path = Path(d) / 'model.part'
      for url in sources(row, check):
        check()
        try:
          _fetch(url, row, path, check, report)
        except (OSError, ValueError):
          continue
        check()
        os.replace(path, target)
        return target
  except PreparationDeferred:
    raise
  except Exception:
    raise RuntimeError('Jetson model source unavailable') from None
  raise RuntimeError('Jetson model download or checksum failed')
