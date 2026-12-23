"""Private JetLink package and model cache. Expose via Tailscale Serve only."""
from concurrent.futures import ThreadPoolExecutor
from html import escape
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
PRELOAD = False
RECHECK = 3600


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
      time.sleep(max(0., (1 / 16 if PRELOAD else .2) - (time.monotonic() - last)))
    last = time.monotonic()
    record('verifying' if stage == 'verify' else 'downloading', fraction)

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


def current_state(row):
  # Caller holds LOCK. Reporting progress must never enqueue a transfer.
  since, current = JOBS.get(row['sha'], (0, {'state': 'pending'}))
  if current['state'] == 'ready' and not ready(source.CACHE / (row['sha'] + '.onnx'), row):
    return 0, {'state': 'pending'}
  return since, current


def state(row, *, background=False):
  sha = row['sha']
  with LOCK:
    now = time.monotonic()
    since, current = current_state(row)
    if current['state'] == 'ready':
      return current
    if current['state'] in ('queued', 'downloading', 'verifying') or (current['state'] == 'failed' and now - since < 120):
      return current
    active = sum(v['state'] in ('queued', 'downloading', 'verifying') for _, v in JOBS.values())
    if active >= (1 if background else MAX_QUEUED):
      return {'state': 'busy'}
    value = {'state': 'queued', 'fraction': None}
    JOBS[sha] = now, value
    POOL.submit(prepare, row)
    return value


def preload_pass():
  # Recheck existing files first, including after a reboot. Keep queue space
  # free for explicit requests. One failed source must not block the rest.
  for row in sorted(MODELS.values(), key=lambda r: not ready(source.CACHE / (r['sha'] + '.onnx'), r)):
    while state(row, background=True)['state'] not in ('ready', 'failed'):
      time.sleep(.5)


def preload():
  while True:
    preload_pass()
    time.sleep(RECHECK)


def inventory():
  with LOCK:
    return [{**row, **current_state(row)[1]} for row in MODELS.values()]


def model_page():
  rows = inventory()
  total = sum(r['size'] for r in rows)
  done = [r for r in rows if r['state'] == 'ready']
  labels = {'ready': '다운로드', 'failed': '재시도 예정', 'queued': '대기 중', 'pending': '미준비',
            'downloading': '받는 중', 'verifying': '검증 중'}
  result = ['<!DOCTYPE html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">',
            '<title>HLPilot · 젯슨 모델</title><style>body{font:16px/1.5 system-ui;background:#10161d;color:#ecf5fa;',
            'max-width:700px;margin:5vh auto;padding:16px}a{color:#8be2c9}p,small{color:#b5c9d4}',
            'table{border-collapse:collapse;width:100%}td,th{padding:10px 3px;text-align:left;border-bottom:1px solid #334052}',
            'td:last-child,th:last-child{text-align:right}progress{width:100%;accent-color:#8be2c9}</style>',
            '<a href="/">설치 파일</a> · <a href="/models">새로고침</a><h1>젯슨 모델</h1>',
            f'<b>파일 검증 완료 {len(done)} / {len(rows)}종</b> · {sum(r["size"] for r in done)/1e9:.2f} / {total/1e9:.2f} GB',
            f'<progress max="{total}" value="{sum(r["size"] for r in done)}"></progress>',
            '<p>서버에서 크기와 SHA-256을 확인한 ONNX 파일입니다. TensorRT 엔진은 젯슨에서 처음 선택할 때 만듭니다.</p>',
            '<table><thead><tr><th>모델</th><th>용량</th><th>상태</th></tr></thead><tbody>']
  for r in rows:
    label = labels[r['state']]
    if r['state'] == 'ready':
      label = f'<a href="/models/{r["sha"]}.onnx">{label}</a>'
    elif r.get('fraction') is not None:
      label += f' {r["fraction"]:.0%}'
    nav = ' <small>내비</small>' if r['nav'] else ''
    result.append(f'<tr><td>{escape(r["name"])}{nav}</td><td>{r["size"]/1e6:.0f} MB</td><td>{label}</td></tr>')
  return ''.join(result) + '</tbody></table><p><a href="/models.json">크기 및 SHA-256 목록</a></p></html>'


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
                        '<p><a href="/models">모델 목록 및 다운로드</a> &nbsp; <a href="/SHA256SUMS">파일 검증값</a></p></html>',
                        'text/html; charset=utf-8', head)
    if self.path == '/health':
      count = sum(v['state'] == 'ready' for v in inventory())
      return self.reply(200, {'models': len(MODELS), 'verified': count, 'installer': (BASE / PACKAGE).is_file()}, head=head)
    if self.path == '/guide':
      return self.reply(200, (BASE / 'README.md').read_text(encoding='utf-8'), 'text/plain; charset=utf-8', head)
    if self.path == '/models.json':
      return self.reply(200, list(MODELS.values()), head=head)
    if self.path == '/inventory.json':
      return self.reply(200, inventory(), head=head)
    if self.path == '/models':
      return self.reply(200, model_page(), 'text/html; charset=utf-8', head)
    if self.path == '/SHA256SUMS':
      return self.reply(200, (BASE / 'SHA256SUMS').read_text(), 'text/plain', head)
    if self.path == '/' + PACKAGE:
      return self.download(BASE / PACKAGE, head)
    # The Jetson disk image in pieces, and the model server's package. The comma checks every byte against its own hashes.
    match = re.fullmatch(r'/(image/[0-9][0-9a-z.-]{3,30}/(?:manifest\.json|[0-9a-f]{64}\.zst)|server/jetlink-server-[0-9A-Za-z.-]{3,60}\.tar\.gz)', self.path)
    if match:
      return self.download(BASE.parent / match[1], head)
    match = re.fullmatch(r'/models/([0-9a-f]{64})\.onnx(\.status)?', self.path)
    row = MODELS.get(match[1]) if match else None
    if not row:
      return self.reply(404, {}, head=head)
    value = state(row)
    if value['state'] == 'verifying':
      value = {**value, 'state': 'downloading'}  # Older clients poll only queued/downloading.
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
    PRELOAD = (BASE / 'preload-all').is_file()
    if PRELOAD:
      threading.Thread(target=preload, daemon=True).start()
    server.serve_forever()
