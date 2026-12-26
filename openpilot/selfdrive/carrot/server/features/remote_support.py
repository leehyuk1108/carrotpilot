"""Same-origin LAN administration and Jetson controls over LAN or direct Tailscale."""
import asyncio
import contextlib
import hmac
import ipaddress
import json
from pathlib import Path
import secrets
import sys
import time
from urllib.parse import urlsplit

import psutil
from aiohttp import web
from openpilot.common import jetson_models, jetson_nap
from openpilot.selfdrive.carrot.server.services import jetson_temperature, road_map

ROOT = Path(__file__).resolve().parents[5]
HELPER = ROOT / 'tools/jetlink/remote_support.py'
NETWORKS = tuple(ipaddress.ip_network(value) for value in ('127.0.0.0/8', '10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))
TAILNETS = (ipaddress.ip_network('100.64.0.0/10'), ipaddress.ip_network('fd7a:115c:a1e0::/48'))
JETSON_ACTIONS = {'jetson-check', 'jetson-settings', 'jetson-model', 'jetson-model-ahead', 'jetson-wake'}
ACTIONS = {'install', 'login', 'switch-account', 'network-on', 'network-off',
           'key-preview', 'add-key', 'remove-key'} | JETSON_ACTIONS
STATE_KEY = 'hl_remote_support'


def _direct_tailnet(peer, local, port):
  # A cellular interface can use the same CGNAT range. Require our actual tunnel address.
  if port != 7000 or not any(peer in net and local in net for net in TAILNETS):
    return False
  try:
    return any(entry.address == str(local) for entry in psutil.net_if_addrs().get('tailscale0', ()))
  except OSError:
    return False


def validate_request(request, mutate=False, *, jetson=False):
  if request.get('carrot_remote_session'):  # The gate has checked the login, the address and the origin (remote_gate.py).
    return False
  try:
    peer = ipaddress.ip_address(request.remote)
    address, port = request.transport.get_extra_info('sockname')[:2]
    local = ipaddress.ip_address(address)
    host = urlsplit('http://' + request.host)
    hostname = host.hostname
    if hostname == 'localhost' and local.is_loopback:
      target = local
    else:
      target = ipaddress.ip_address(hostname)
    if target != local:
      raise ValueError('Host mismatch')
    tailnet = jetson and _direct_tailnet(peer, local, port)
    if tailnet:
      if host.port != port or host.netloc != request.host or host.username is not None:
        raise ValueError('Invalid Tailscale host')
      if any(k.lower() in ('via', 'x-real-ip') or k.lower().startswith('x-forwarded-') for k in request.headers):
        raise ValueError('Proxied request')
    elif any(local in net for net in TAILNETS) or not (peer == ipaddress.ip_address('::1') or any(peer in net for net in NETWORKS)):
      raise ValueError('Not local')
    if request.headers.get('Sec-Fetch-Site', 'same-origin') not in ('same-origin', 'none'):
      raise ValueError('Cross-site request')
    if any(name in request.headers for name in ('Forwarded', 'X-Forwarded-For', 'X-Forwarded-Host')):
      raise ValueError('Forwarded request')
    origin = request.headers.get('Origin')
    if (mutate or origin) and origin != f'{request.scheme}://{request.host}':
      raise ValueError('Origin mismatch')
    return tailnet
  except (ValueError, TypeError, AttributeError):
    if jetson:
      raise web.HTTPForbidden(text='콤마의 로컬 IP 또는 Tailscale IP로 웹설정에 직접 접속해 주세요.') from None
    raise web.HTTPForbidden(text='같은 와이파이에서 콤마의 로컬 IP로 연 웹설정에서만 할 수 있어요.') from None


async def helper(action, body):
  process = await asyncio.create_subprocess_exec(
    'sudo', '-n', sys.executable, str(HELPER), action,
    cwd=str(ROOT), env={'PATH': '/usr/local/venv/bin:/usr/bin:/bin:/usr/sbin:/sbin',
                       'PYTHONPATH': f'{ROOT}/pydeps:{ROOT}'},
    stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
  try:
    output, _ = await asyncio.wait_for(process.communicate(json.dumps(body).encode()), timeout=150)
  except (TimeoutError, asyncio.CancelledError):
    with contextlib.suppress(ProcessLookupError):
      process.kill()
    await process.wait()
    raise
  try:
    result = json.loads(output)
  except ValueError:
    raise RuntimeError('Remote support helper failed; check installation and sudo access.') from None
  if process.returncode or result.get('ok') is not True:
    raise RuntimeError(result.get('error', 'Remote support operation failed.'))
  return result


class SupportState:
  def __init__(self, runner=helper):
    self.runner = runner
    self.csrf = secrets.token_urlsafe(32)
    self.jetson_csrf = secrets.token_urlsafe(32)
    self.task = None
    self.operation = {'state': 'idle'}
    self.login_url = ''
    self.login_deadline = 0.
    self.jetson = None
    self.status_lock = asyncio.Lock()

  async def run(self, action, body):
    self.operation = {'state': 'running', 'action': action}
    if action in ('login', 'switch-account', 'network-off'):
      self.login_url = ''
      self.login_deadline = 0.
    try:
      if action == 'jetson-check':
        await asyncio.to_thread(jetson_nap.rouse)
      result = await self.runner(action, body)
      if action in ('login', 'switch-account'):
        self.login_url = result.get('network', {}).get('auth_url', '')
        self.login_deadline = time.monotonic() + 600
      if action in ('login', 'switch-account', 'network-on', 'network-off'):
        result.get('network', {}).pop('auth_url', None)
      if action == 'jetson-check':
        self.jetson = result
      self.operation = {'state': 'done', 'action': action, 'result': result}
    except Exception as error:
      self.operation = {'state': 'error', 'action': action, 'error': str(error)}


def response(body, status=200):
  return web.json_response(body, status=status, headers={'Cache-Control': 'no-store', 'Referrer-Policy': 'no-referrer'})


async def get_status(request):
  validate_request(request)
  state = request.app[STATE_KEY]
  try:
    async with state.status_lock:
      value = await state.runner('status', {})
    network = value.get('network', {})
    if network.get('backend') == 'Running':
      state.login_url = ''
    elif not network.get('auth_url') and time.monotonic() < state.login_deadline:
      network['auth_url'] = state.login_url
    return response({**value, 'csrf': state.csrf, 'operation': state.operation, 'jetson': state.jetson})
  except Exception as error:
    return response({'ok': False, 'error': str(error)}, 503)


async def get_jetson(request):
  tailnet = validate_request(request, jetson=True)
  state = request.app[STATE_KEY]
  try:
    async with state.status_lock:
      value = await state.runner('jetson-status', {})
    await jetson_temperature.fill(value.get('jetlink'), wait=2.)
    operation = state.operation
    if tailnet and operation.get('action') not in JETSON_ACTIONS:
      operation = {'state': 'running' if operation.get('state') == 'running' else 'idle'}
    return response({**value, 'csrf': state.jetson_csrf if tailnet else state.csrf, 'operation': operation, 'ssh': state.jetson,
                     'selection': jetson_models.web_status(), 'road_map_missing': road_map.missing(),
                     'nap': await asyncio.to_thread(jetson_nap.web_status)})
  except Exception as error:
    return response({'ok': False, 'error': str(error)}, 503)


async def action(request):
  tailnet = validate_request(request, mutate=True, jetson=True)
  state = request.app[STATE_KEY]
  if not hmac.compare_digest(request.headers.get('X-HL-CSRF', ''), state.jetson_csrf if tailnet else state.csrf):
    raise web.HTTPForbidden(text='Refresh this page before continuing.')
  if request.content_type != 'application/json' or (request.content_length or 0) > 8192:
    raise web.HTTPBadRequest(text='Expected a small JSON request.')
  try:
    raw = bytearray()
    async for chunk in request.content.iter_chunked(4096):
      raw.extend(chunk)
      if len(raw) > 8192:
        raise ValueError('Too large')
    body = json.loads(raw)
    name = body.pop('action')
    if name not in ACTIONS:
      raise ValueError('Unsupported action')
  except (ValueError, TypeError, KeyError, AttributeError):
    raise web.HTTPBadRequest(text='Invalid operation.') from None
  if tailnet and name not in JETSON_ACTIONS:
    raise web.HTTPForbidden(text='같은 와이파이에서 콤마의 로컬 IP로 연 웹설정에서만 할 수 있어요.')
  if state.task and not state.task.done():
    return response({'ok': False, 'error': 'Another remote-support operation is in progress.'}, 409)
  if name == 'key-preview':
    try:
      return response(await state.runner(name, body))
    except Exception as error:
      return response({'ok': False, 'error': str(error)}, 400)
  if body.pop('confirmed', False) is not True:
    raise web.HTTPBadRequest(text='Explicit confirmation is required.')
  if name == 'jetson-wake':
    if body:
      raise web.HTTPBadRequest(text='Invalid operation.')
    jetson_nap.wake()
    return response({'ok': True}, 202)
  if name == 'jetson-model':
    # Only the unprivileged queue is writable here. No sudo, URLs or USB operations.
    if set(body) != {'sha'}:
      raise web.HTTPBadRequest(text='Expected a Jetson model hash or null.')
    try:
      if isinstance(body['sha'], str) and not jetson_models.obtainable(body['sha']):
        return response({'ok': False, 'error': '이 콤마에서 받을 수 있는 서버가 없는 모델입니다.'}, 409)
      async with state.status_lock:
        await asyncio.to_thread(jetson_models.schedule, body['sha'])
      return response({'ok': True, 'selection': jetson_models.web_status()}, 202)
    except ValueError:
      raise web.HTTPBadRequest(text='Unknown Jetson model.') from None
    except OSError:
      return response({'ok': False, 'error': '젯슨 모델 선택을 저장할 수 없습니다.'}, 503)
  if name == 'jetson-model-ahead':
    if set(body) != {'sha', 'wanted'} or type(body['wanted']) is not bool or not isinstance(body['sha'], str):
      raise web.HTTPBadRequest(text='Expected a Jetson model hash and whether it is wanted.')
    if body['wanted'] and not jetson_models.obtainable(body['sha']):
      return response({'ok': False, 'error': '이 콤마에서 받을 수 있는 서버가 없는 모델입니다.'}, 409)
    try:
      await asyncio.to_thread(jetson_models.set_ahead, body['sha'], '' if body['wanted'] else None)
      return response({'ok': True, 'selection': jetson_models.web_status()}, 202)
    except ValueError:
      raise web.HTTPBadRequest(text='Unknown Jetson model.') from None
    except OSError:
      return response({'ok': False, 'error': '젯슨 모델 목록을 저장할 수 없습니다.'}, 503)
  state.operation = {'state': 'running', 'action': name}
  state.task = asyncio.create_task(state.run(name, body))
  return response({'ok': True, 'operation': state.operation}, 202)


async def cleanup(app):
  task = app[STATE_KEY].task
  if task and not task.done():
    task.cancel()
    with contextlib.suppress(asyncio.CancelledError):
      await task


def register(app):
  app[STATE_KEY] = SupportState()
  app.router.add_get('/api/remote_support', get_status)
  app.router.add_post('/api/remote_support', action)
  app.router.add_get('/api/jetson', get_jetson)
  app.on_cleanup.append(cleanup)
