"""Parked-only, content-addressed ONNX delivery for a USB Jetson missing an engine."""
from contextlib import contextmanager
import hashlib
import http.client
import ipaddress
import json
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import tempfile
import time
import urllib.request
from urllib.parse import urlsplit

from jetlink.registry.lfs import LFS_ENDPOINTS, Pointer, lfs_resolve

CACHE = Path('/data/media/0/models/hl-jetlink-v3')
MIRROR_PEER = Path('/data/hl-jetson/v3/mirror-peer.json')
INDEX = 'https://raw.githubusercontent.com/ssikssik/ssikssik-jetson/25132c858564ec0ea91409ad7f0582acbb7db1d4/models.json'
CHUNK = 1 << 20
BEHAVIOR = '8850f52401a6a70d0e4666dc0f2040d25fb1c331c87971bd7d659569406b9061'
BEHAVIOR_SOURCE = 'ef60867c007aae2da342f84fb5689e2801a1ff9affacecb32acd9f0a89614332'
# The exporter reused the same filenames for Fairy Tale 2 and Flip Flop.
# These two catalog entries refer to the earlier, byte-distinct revisions.
ARCHIVED_EXPORTS = {
  '1855f69bc25badbae458dc557b1887bb14499eb04bfd1f2d8636a48af7cb3ed0':
    'ac1f560fccb72c74bbe643507d7e06c012da5ae9/2e54b310-8aec-4921-940d-050e97d73506/24576',
  '1cfd2c45353d876b5b257b24d77537de58ab90a44ae595f15b1f64b6ea3fd770':
    '8dbc57a6480111bd58487ecc248e30d50fb2f8dd/1365126a-e71e-4778-be00-8ab92dc82c09/12864',
}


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
  if archive := ARCHIVED_EXPORTS.get(row['sha']):
    yield f'https://huggingface.co/commaai/openpilot_driving_models/resolve/{archive}/big_driving_supercombo.onnx'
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


def _fetch(url, row, path, check, report, opener=None):
  digest = hashlib.sha256()
  deadline = time.monotonic() + 1800
  with (opener or _open)(url) as response, path.open('wb') as stream:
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


def mirror_origin(value):
  if not isinstance(value, str) or not re.fullmatch(r'https://[a-z0-9-]+\.[a-z0-9-]+\.ts\.net:18771', value):
    raise ValueError('Expected a private Tailscale HTTPS origin')
  return value


def mirror_url():
  try:
    return mirror_origin(Path('/data/hl-jetson/v3/mirror').read_text().strip())
  except (OSError, ValueError):
    return None


def tailnet_ip(host):
  # WIP-FR starts its own Tailscale client with --accept-dns=false. Use
  # the local peer map when available without changing the system resolver.
  for cmd in (['/data/hl-comma-remote/bin/tailscale', '--socket=/run/hl-comma-tailscale/tailscaled.sock'], ['tailscale']):
    try:
      state = json.loads(subprocess.check_output([*cmd, 'status', '--json'], timeout=3, stderr=subprocess.DEVNULL))
      for peer in (state.get('Peer') or {}).values():
        if peer.get('DNSName', '').rstrip('.').lower() == host:
          for addr in peer.get('TailscaleIPs', []):
            if ipaddress.ip_address(addr) in ipaddress.ip_network('100.64.0.0/10'):
              return addr
    except (OSError, ValueError, TypeError, AttributeError, subprocess.SubprocessError):
      continue
  # On devices with a root-only Tailscale socket, enrollment can save the
  # exact peer from the local node map. Never elevate the model process.
  try:
    peer = json.loads(MIRROR_PEER.read_text())
    if isinstance(peer, dict) and peer.get('host') == host and isinstance(peer.get('ipv4'), str):
      address = ipaddress.IPv4Address(peer['ipv4'])
      if address in ipaddress.ip_network('100.64.0.0/10'):
        return str(address)
  except (OSError, ValueError):
    pass
  return None


def mirror_opener(origin):
  host = urlsplit(origin).hostname
  address = tailnet_ip(host)
  if not address:
    return _open

  @contextmanager
  def download(url):
    parsed = urlsplit(url)
    if parsed.hostname != host or parsed.port != 18771 or parsed.scheme != 'https':
      raise ValueError('Unexpected mirror origin')
    # Only the TCP destination is selected here. Keep the original DNS name
    # for HTTPS Host, TLS SNI and normal system certificate validation.
    conn = http.client.HTTPSConnection(host, 18771, timeout=12)
    conn._create_connection = lambda _addr, *a, **kw: socket.create_connection((address, 18771), *a, **kw)
    try:
      conn.request('GET', parsed.path, headers={'Connection': 'close'})
      with conn.getresponse() as response:
        if response.status != 200:
          raise OSError('Mirror unavailable')
        yield response
    finally:
      conn.close()
  return download


def from_mirror(origin, row, path, check, report):
  url = mirror_origin(origin) + '/models/' + row['sha'] + '.onnx'
  opener = mirror_opener(origin)
  end = time.monotonic() + 1800
  while time.monotonic() < end:
    check()
    with opener(url + '.status') as response:
      status = json.loads(response.read(4096))
    if not isinstance(status, dict):
      raise ValueError('Unexpected mirror response')
    if status.get('state') == 'ready':
      _fetch(url, row, path, check, report, opener=opener)
      return
    if status.get('state') not in ('queued', 'downloading'):
      raise ValueError('Model unavailable on mirror')
    report('mirror', status.get('fraction'))
    time.sleep(1)
  raise TimeoutError('Mirror did not prepare the selected model')


def model_file(row, check, report, *, mirror=None):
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
      if mirror:
        try:
          from_mirror(mirror, row, path, check, report)
        except (OSError, ValueError, http.client.HTTPException):
          check()
        else:
          check()
          os.replace(path, target)
          return target
      for url in sources(row, check):
        check()
        try:
          _fetch(url, row, path, check, report)
        except (OSError, ValueError):
          continue
        check()
        os.replace(path, target)
        return target
  except RuntimeError:
    raise
  except Exception:
    raise RuntimeError('Jetson model source unavailable') from None
  raise RuntimeError('Jetson model download or checksum failed')
