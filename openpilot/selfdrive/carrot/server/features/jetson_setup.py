"""Make a Jetson disk on the comma's USB port, and update a connected Jetson. The work runs in root services of its own."""
import asyncio
import contextlib
import hmac
import json
from pathlib import Path
import sys
import time

from aiohttp import web

from openpilot.common import jetson_nap
from openpilot.common.repo_update import RepoBusyError, repo_lock
from openpilot.system.hardware.automatic_shutdown import JETSON_JOB_START_S
from tools.jetlink import image_store, job_log  # noqa: TID251 - top-level JetLink tools

from openpilot.selfdrive.carrot.server.services import update_history
from .remote_support import ROOT, STATE_KEY, response, validate_request

TOOLS = {'disk': ROOT / 'tools/jetlink/jetson_disk.py', 'update': ROOT / 'tools/jetlink/jetson_release.py'}
STATUS = {'disk': Path('/dev/shm/hl-jetson-disk.json'), 'update': Path('/dev/shm/hl-jetson-update.json')}
SEEN = Path('/dev/shm/hl-jetson-seen.json')
STATE = Path('/data/hl-jetson')
ACTIONS = {'disk-start': ('disk', 'start', {'disk', 'token', 'version', 'metered', 'mobile', 'in_p'}), 'disk-cancel': ('disk', 'cancel', set()),
           'update-check': ('update', 'check', {'auto'}), 'update-start': ('update', 'start', set()),
           'image-get': ('image', 'get', {'version'}), 'image-stop': ('image', 'stop', set()), 'image-delete': ('image', 'delete', set())}
RELEASE = ROOT / 'tools/jetlink/jetson_image.json'
FRESH = 600
LAST_DAYS = 7
LOCK_KEY = 'hl_jetson_setup_lock'
AUTO_KEY = 'hl_jetson_auto_update'  # jetson_auto_update.py


class HelperError(Exception):
  def __init__(self, code, message):
    super().__init__(message)
    self.code = code


async def helper(tool, action, body=None):
  process = await asyncio.create_subprocess_exec(
    'sudo', '-n', sys.executable, '-B', str(TOOLS[tool]), action,
    cwd=str(ROOT), env={'PATH': '/usr/local/venv/bin:/usr/bin:/bin:/usr/sbin:/sbin'},
    stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
  try:
    output, _ = await asyncio.wait_for(process.communicate(json.dumps(body or {}).encode()), timeout=160)
  except (TimeoutError, asyncio.CancelledError):
    with contextlib.suppress(ProcessLookupError):
      process.kill()
    await process.wait()
    raise
  try:
    result = json.loads(output.splitlines()[-1])
  except (ValueError, IndexError):
    raise HelperError('unexpected', 'The Jetson tool failed') from None
  if result.get('ok') is not True:
    raise HelperError(result.get('code', 'unexpected'), result.get('error', ''))
  return result


def read(path):
  try:
    value = json.loads(path.read_text())
    return value if isinstance(value, dict) else None
  except (OSError, ValueError):
    return None


def last():
  """The SSD job from before the comma was off. Its report was in memory, and the SSD it left has no partitions: without this
  the owner sees an empty SSD and no reason."""
  value = read(STATE / 'disk-last.json')
  try:
    if not value or abs(time.time() - value['at']) > LAST_DAYS * 86400:  # noqa: TID251 - over a restart
      return None
    if value['state'] == 'running':
      return {**value, 'state': 'error', 'code': 'cut'}  # Nobody wrote why: the comma turned off, or only the job ended.
    return value if value['state'] == 'error' else None
  except (KeyError, TypeError):
    return None


def job(tool, proc=Path('/proc')):
  """The service's own report. A service that is gone cannot still be running."""
  value = read(STATUS[tool])
  if tool == 'disk' and not STATUS[tool].exists():
    return last()
  if value and value.get('state') in ('running', 'paused'):
    pid = value.get('pid')
    # The first report comes from the starter. The service replaces it as soon as it runs.
    if pid and not (proc / str(pid)).exists() and time.monotonic() - value.get('updated', 0) > JETSON_JOB_START_S:
      return {**value, 'state': 'error', 'code': 'stopped'}
  return value


def image(action, version=None):
  """The comma's own copy of the image. Only files are touched here: the manager runs the download."""
  store = image_store.Store()
  if action == 'get':
    release = read(RELEASE)
    if not release:
      raise HelperError('image', 'not released')
    if version != release['version']:
      raise HelperError('version', 'The page showed another version')
    store.ask(release)
  elif action == 'stop':
    store.cancel()
  else:
    if (job('disk') or {}).get('state') in ('running', 'paused'):
      raise HelperError('running', 'The SSD is being made from it')
    store.delete()
  return {'ok': True}


def paired(state=STATE):
  return any((path / 'config.json').is_file() for path in (state / 'v3').glob('*'))


def commit(root=ROOT):
  return job_log.commit(root)


def seen():
  """What the last look at the Jetson found. Old, or from before a comma update: the page asks again."""
  value = read(SEEN)
  if not value or 'jetson' not in value:
    return None
  age = time.monotonic() - value.get('time', 0)
  jetson = value['jetson']
  return {'needed': value.get('needed') is True, 'blockers': jetson.get('blockers', []), 'model': jetson.get('model'), 'commit': jetson.get('commit'),
          'image': jetson.get('image'), 'board': value.get('board'), 'fresh': 0 <= age < FRESH and value.get('for') == commit()}


def updates():
  """Those of the Jetson that was seen last."""
  return update_history.jetson_updates((read(SEEN) or {}).get('board'))


async def get_status(request):
  tailnet = validate_request(request, jetson=True)
  state = request.app[STATE_KEY]
  disk = job('disk')
  value = {'ok': True, 'csrf': state.jetson_csrf if tailnet else state.csrf, 'disk': disk, 'update': job('update'), 'paired': paired(), 'seen': seen(),
           'asleep': jetson_nap.napping(), 'last': next((row['time'] for row in updates()), None),
           'auto': auto.plan() if (auto := request.app.get(AUTO_KEY)) else None,
           'image': await asyncio.to_thread(image_store.report, read(RELEASE))}
  if request.query.get('look') == '1' and not (disk and disk.get('state') in ('running', 'paused')):
    try:
      async with request.app[LOCK_KEY]:
        found = await helper('disk', 'status')
      value['look'] = {key: found.get(key) for key in ('disks', 'car_off', 'parked', 'network', 'image')}
    except Exception as error:
      value['look'] = {'error': str(error)[:300], 'code': getattr(error, 'code', 'unexpected')}
  return response(value)


async def get_log(request):
  """What the last SSD job did until it stopped."""
  validate_request(request, jetson=True)
  value = job('disk') or {}
  log = await asyncio.to_thread(job_log.read, STATE, value.get('log')) if value.get('state') == 'error' else None
  return response({'ok': True, 'log': log})


async def get_history(request):
  """When the Jetson was updated, and what that brought."""
  validate_request(request, jetson=True)
  return response({'ok': True, 'updates': await update_history.describe(updates(), update_history.JETSON_PATHS)})


async def action(request):
  tailnet = validate_request(request, mutate=True, jetson=True)
  state = request.app[STATE_KEY]
  if not hmac.compare_digest(request.headers.get('X-HL-CSRF', ''), state.jetson_csrf if tailnet else state.csrf):
    raise web.HTTPForbidden(text='Refresh this page before continuing.')
  if request.content_type != 'application/json' or (request.content_length or 0) > 4096:
    raise web.HTTPBadRequest(text='Expected a small JSON request.')
  try:
    body = json.loads(await request.content.read(4097))
    tool, name, allowed = ACTIONS[body.pop('action')]
    if body.pop('confirmed', False) is not True or set(body) - allowed:
      raise ValueError('Explicit confirmation is required')
  except (ValueError, TypeError, KeyError, AttributeError):
    raise web.HTTPBadRequest(text='Invalid operation.') from None
  if request.app[LOCK_KEY].locked() and name != 'cancel' and tool != 'image':
    return response({'ok': False, 'code': 'running', 'error': 'Another Jetson operation is in progress.'}, 409)
  try:
    if name == 'cancel':
      return response(await helper(tool, name, body))
    if tool == 'image' and name != 'delete':
      return response(await asyncio.to_thread(image, name, **body))
    if tool == 'update' and body.pop('auto', None) is not True:  # auto: the page looks by itself, which keeps no Jetson awake.
      await asyncio.to_thread(jetson_nap.rouse)
    async with request.app[LOCK_KEY]:  # Deleting too: an SSD job that is just starting counts on the files.
      if name == 'start' and (job('update' if tool == 'disk' else 'disk') or {}).get('state') in ('running', 'paused'):
        raise HelperError('updating' if tool == 'disk' else 'running', 'Another Jetson operation is in progress.')  # It may have begun by itself.
      # The programs for the Jetson come from this checkout, and git may be at work there.
      with repo_lock() if (tool, name) == ('update', 'start') else contextlib.nullcontext():
        return response(await (asyncio.to_thread(image, name) if tool == 'image' else helper(tool, name, body)))
  except RepoBusyError as error:
    return response({'ok': False, 'code': 'git', 'error': str(error)}, 409)
  except HelperError as error:
    return response({'ok': False, 'code': error.code, 'error': str(error)[:300]}, 409)
  except Exception as error:
    return response({'ok': False, 'code': 'unexpected', 'error': str(error)[:300]}, 503)


def register(app):
  app[LOCK_KEY] = asyncio.Lock()
  app.router.add_get('/api/jetson/setup', get_status)
  app.router.add_get('/api/jetson/setup/log', get_log)
  app.router.add_get('/api/jetson/setup/history', get_history)
  app.router.add_post('/api/jetson/setup', action)
