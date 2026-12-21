"""Private JetLink package and model cache. Expose via Tailscale Serve only."""
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import shutil
import threading
import time

if __package__:
  from openpilot.selfdrive.modeld.jetlink import orin_download as source
else:
  import orin_download as source

BASE = Path(__file__).resolve().parent
PACKAGE = 'HLPilot-Jetson-V3.zip'
MAX_QUEUED = 4
LOCK = threading.Lock()
JOBS = {}
POOL = ThreadPoolExecutor(1)
SLOTS = threading.BoundedSemaphore(6)
MODELS = {}


def ready(path, row):
  return path.is_file() and not path.is_symlink() and path.stat().st_size == row['size']


def prepare(row):
  sha = row['sha']

  def record(state, fraction=None):
    with LOCK:
      JOBS[sha] = (time.monotonic(), {'state': state, 'fraction': fraction})

  last = time.monotonic()

  def report(stage, fraction):
    nonlocal last
    # One remote file at a time. Limit upstream bandwidth on the shared home server.
    if stage == 'download' and fraction:
      time.sleep(max(0., .2 - (time.monotonic() - last)))
    last = time.monotonic()
    record('downloading', fraction)

  for attempt in range(3):
    try:
      source.model_file(row, lambda: None, report)
      record('ready')
      return
    except Exception:
      # Never publish a signed source URL or server path in a response.
      if attempt < 2:
        record('queued')
        time.sleep(5 * (attempt + 1))
  record('failed')


def state(row):
  sha = row['sha']
  with LOCK:
    now = time.monotonic()
    since, current = JOBS.get(sha, (0, {}))
    if current.get('state') == 'ready' and ready(source.CACHE / (sha + '.onnx'), row):
      return current
    if current.get('state') in ('queued', 'downloading') or (current.get('state') == 'failed' and now - since < 120):
      return current
    if sum(v['state'] in ('queued', 'downloading') for _, v in JOBS.values()) >= MAX_QUEUED:
      return {'state': 'busy'}
    value = {'state': 'queued', 'fraction': None}
    JOBS[sha] = now, value
    POOL.submit(prepare, row)
    return value


class Request(BaseHTTPRequestHandler):
  server_version = 'HLPilot'
  sys_version = ''

  def log_message(self, *args):
    pass

  def reply(self, code, content, mime='application/json; charset=utf-8', head=False):
    body = content.encode() if isinstance(content, str) else json.dumps(content, ensure_ascii=False).encode()
    self.send_response(code)
    self.send_header('Content-Type', mime)
    self.send_header('Content-Length', str(len(body)))
    self.send_header('Cache-Control', 'no-store')
    self.send_header('X-Content-Type-Options', 'nosniff')
    self.end_headers()
    if not head:
      self.wfile.write(body)

  def download(self, path, head):
    if not path.is_file() or path.is_symlink():
      return self.reply(404, {}, head=head)
    with path.open('rb') as f:
      self.send_response(200)
      self.send_header('Content-Length', str(path.stat().st_size))
      self.send_header('Content-Type', 'application/octet-stream')
      self.send_header('Content-Disposition', 'attachment; filename="' + path.name + '"')
      self.end_headers()
      if not head:
        shutil.copyfileobj(f, self.wfile, length=256 * 1024)

  def dispatch(self, head):
    if self.path == '/':
      return self.reply(200, '<!DOCTYPE html><html lang=ko><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">' +
                        '<title>HLPilot · Jetson</title><style>body{font:17px/1.65 system-ui;background:#10161d;color:#ecf5fa;' +
                        'max-width:630px;margin:12vh auto;padding:24px}a{color:#8be2c9}h1{letter-spacing:-1.4px}p{color:#b5c9d4}</style>' +
                        '<small>HLPilot &nbsp; / &nbsp; JetLink V3</small><h1>젯슨 설치 파일</h1>' +
                        '<p>Orin NX · Nano Super 8GB<br>JetPack 7.2.1을 설치한 새 NVMe에서 사용하세요.</p>' +
                        '<p><a href="/' + PACKAGE + '">설치 꾸러미 다운로드</a> &nbsp; <a href="/guide">설치 안내</a></p>' +
                        '<p><a href="/models.json">모델 목록</a> &nbsp; <a href="/SHA256SUMS">파일 검증값</a></p></html>',
                        'text/html; charset=utf-8', head)
    if self.path == '/health':
      with LOCK:
        count = sum(v['state'] == 'ready' for _, v in JOBS.values())
      return self.reply(200, {'models': len(MODELS), 'verified': count, 'installer': (BASE / PACKAGE).is_file()}, head=head)
    if self.path == '/guide':
      return self.reply(200, (BASE / 'README.md').read_text(encoding='utf-8'), 'text/plain; charset=utf-8', head)
    if self.path == '/models.json':
      return self.reply(200, list(MODELS.values()), head=head)
    if self.path == '/SHA256SUMS':
      return self.reply(200, (BASE / 'SHA256SUMS').read_text(), 'text/plain', head)
    if self.path == '/' + PACKAGE:
      return self.download(BASE / PACKAGE, head)
    match = re.fullmatch(r'/models/([0-9a-f]{64})\.onnx(\.status)?', self.path)
    row = MODELS.get(match[1]) if match else None
    if not row:
      return self.reply(404, {}, head=head)
    value = state(row)
    if match[2]:
      return self.reply(200, value, head=head)
    if value['state'] != 'ready':
      return self.reply(503, value, head=head)
    return self.download(source.CACHE / (row['sha'] + '.onnx'), head)

  def do_GET(self):
    self.connection.settimeout(30)
    if not SLOTS.acquire(blocking=False):
      return self.reply(503, {}, head=self.command == 'HEAD')
    try:
      self.dispatch(self.command == 'HEAD')
    except (ConnectionError, TimeoutError):
      return
    finally:
      SLOTS.release()

  do_HEAD = do_GET


if __name__ == '__main__':
  source.CACHE = BASE.parent / 'cache'
  source.CACHE.mkdir(exist_ok=True)
  MODELS = {entry['sha']: entry for entry in json.loads((BASE / 'jetson_models.json').read_text(encoding='utf-8'))}
  with ThreadingHTTPServer(('127.0.0.1', 18771), Request) as server:
    server.serve_forever()
