import asyncio
import contextlib
import importlib
import json
from pathlib import Path
import sys
import time
import types

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

# The package itself imports every feature, and some of those need native modules of the comma.
PACKAGE = types.ModuleType('hl_jetson_setup_features')
PACKAGE.__path__ = [str(Path(__file__).resolve().parents[2] / 'openpilot/selfdrive/carrot/server/features')]
sys.modules[PACKAGE.__name__] = PACKAGE
setup = importlib.import_module(PACKAGE.__name__ + '.jetson_setup')
remote_support = importlib.import_module(PACKAGE.__name__ + '.remote_support')


@pytest.fixture
def paths(monkeypatch, tmp_path):
  monkeypatch.setattr(setup, 'STATUS', {'disk': tmp_path / 'disk.json', 'update': tmp_path / 'update.json'})
  monkeypatch.setattr(setup, 'SEEN', tmp_path / 'seen.json')
  monkeypatch.setattr(setup, 'STATE', tmp_path / 'state')
  (tmp_path / 'state').mkdir()
  monkeypatch.setattr(setup, 'paired', lambda: True)
  monkeypatch.setattr(setup.jetson_nap, 'setting', lambda: 0)
  monkeypatch.setattr(setup.image_store, 'FOLDER', tmp_path / 'image')
  monkeypatch.setattr(setup.image_store, 'STATUS', tmp_path / 'image.json')
  return tmp_path


def serve(scenario, runner):
  async def main():
    app = web.Application()
    remote_support.register(app)
    setup.register(app)
    async with TestClient(TestServer(app)) as client:
      origin = str(client.make_url('/')).rstrip('/')
      value = await (await client.get('/api/jetson/setup')).json()
      await scenario(client, {'Origin': origin, 'X-HL-CSRF': value['csrf']}, value)
  old = setup.helper
  setup.helper = runner
  try:
    asyncio.run(main())
  finally:
    setup.helper = old


def test_actions_need_origin_token_confirmation_and_only_known_fields(paths, monkeypatch):
  calls, woken = [], []
  monkeypatch.setattr(setup.jetson_nap, 'rouse', lambda: woken.append(1))

  async def runner(tool, action, body=None):
    calls.append((tool, action, body))
    return {'ok': True, 'started': True}

  async def scenario(client, headers, value):
    assert value['paired'] is True and value['disk'] is None and calls == []  # A plain look at the page starts nothing.
    url, good = '/api/jetson/setup', {'action': 'disk-start', 'confirmed': True, 'disk': 'sdg', 'token': 'a' * 32, 'version': '1'}
    assert (await client.post(url, json=good, headers={'Origin': headers['Origin']})).status == 403
    assert (await client.post(url, json=good, headers={**headers, 'Origin': 'http://evil.test'})).status == 403
    for bad in ({**good, 'confirmed': False}, {**good, 'action': 'shell'}, {**good, 'path': '/dev/sda'}, {'confirmed': True},
                {'action': 'update-start', 'confirmed': True, 'disk': 'sdg'}):
      assert (await client.post(url, json=bad, headers=headers)).status == 400, bad
    assert calls == []
    assert (await client.post(url, json=good, headers=headers)).status == 200
    assert calls == [('disk', 'start', {'disk': 'sdg', 'token': 'a' * 32, 'version': '1'})] and not woken
    for name, expected in (('update-check', ('update', 'check', {})), ('update-start', ('update', 'start', {})), ('disk-cancel', ('disk', 'cancel', {}))):
      assert (await client.post(url, json={'action': name, 'confirmed': True}, headers=headers)).status == 200
      assert calls[-1] == expected
    assert len(woken) == 2  # by a look for an update, and by an update
    assert (await client.post(url, json={'action': 'update-check', 'confirmed': True, 'auto': True}, headers=headers)).status == 200
    assert calls[-1] == ('update', 'check', {}) and len(woken) == 2  # The page looked by itself.
  serve(scenario, runner)


def test_a_look_opens_no_disk_while_a_job_is_writing(paths):
  calls = []

  async def runner(tool, action, body=None):
    calls.append(action)
    return {'ok': True, 'disks': [], 'car_off': True, 'parked': False, 'network': 'wifi', 'image': None, 'job': None, 'active': False}

  async def scenario(client, headers, value):
    value = await (await client.get('/api/jetson/setup?look=1')).json()
    assert value['look'] == {'disks': [], 'car_off': True, 'parked': False, 'network': 'wifi', 'image': None} and calls == ['status']
    setup.STATUS['disk'].write_text(json.dumps({'state': 'running', 'stage': 'write', 'updated': time.monotonic()}))
    value = await (await client.get('/api/jetson/setup?look=1')).json()
    assert 'look' not in value and value['disk']['state'] == 'running' and calls == ['status']
  serve(scenario, runner)


def test_refusals_keep_their_code(paths):
  async def runner(tool, action, body=None):
    raise setup.HelperError('car', 'car')

  async def scenario(client, headers, value):
    reply = await client.post('/api/jetson/setup', json={'action': 'update-check', 'confirmed': True}, headers=headers)
    assert reply.status == 409 and (await reply.json()) == {'ok': False, 'code': 'car', 'error': 'car'}
    value = await (await client.get('/api/jetson/setup?look=1')).json()
    assert value['ok'] is True and value['look']['code'] == 'car'
  serve(scenario, runner)


def test_a_second_operation_waits_its_turn_but_a_stop_always_passes(paths):
  gate = asyncio.Event()

  async def runner(tool, action, body=None):
    if action == 'check':
      await gate.wait()
    return {'ok': True}

  async def scenario(client, headers, value):
    url = '/api/jetson/setup'
    first = asyncio.create_task(client.post(url, json={'action': 'update-check', 'confirmed': True}, headers=headers))
    await asyncio.sleep(.1)
    second = await client.post(url, json={'action': 'update-start', 'confirmed': True}, headers=headers)
    assert second.status == 409 and (await second.json())['code'] == 'running'
    assert (await client.post(url, json={'action': 'disk-cancel', 'confirmed': True}, headers=headers)).status == 200
    gate.set()
    assert (await first).status == 200
  serve(scenario, runner)


def test_an_ssd_and_an_update_exclude_each_other(monkeypatch, paths):
  calls, jobs = [], {}
  monkeypatch.setattr(setup, 'job', lambda tool: jobs.get(tool))
  monkeypatch.setattr(setup.jetson_nap, 'rouse', lambda: None)

  async def runner(tool, action, body=None):
    calls.append((tool, action))
    return {'ok': True}

  async def scenario(client, headers, value):
    disk = {'action': 'disk-start', 'confirmed': True, 'disk': 'sdg', 'token': 'a' * 32, 'version': '1'}
    update = {'action': 'update-start', 'confirmed': True}
    for running, body, code in (('update', disk, 'updating'), ('disk', update, 'running')):
      jobs.clear()
      jobs[running] = {'state': 'running'}
      answer = await client.post('/api/jetson/setup', json=body, headers=headers)
      assert answer.status == 409 and (await answer.json())['code'] == code and calls == []
    jobs['disk'] = {'state': 'done'}
    assert (await client.post('/api/jetson/setup', json=update, headers=headers)).status == 200 and calls == [('update', 'start')]
  serve(scenario, runner)


def test_an_update_waits_while_git_changes_the_checkout(monkeypatch, paths):
  held, calls = [], []

  @contextlib.contextmanager
  def lock():
    if held:
      raise setup.RepoBusyError('git')
    held.append(1)
    yield
    held.clear()
  monkeypatch.setattr(setup, 'repo_lock', lock)
  monkeypatch.setattr(setup.jetson_nap, 'rouse', lambda: None)

  async def runner(tool, action, body=None):
    calls.append((action, bool(held)))
    return {'ok': True}

  async def scenario(client, headers, value):
    def ask(name):
      return client.post('/api/jetson/setup', json={'action': name, 'confirmed': True}, headers=headers)
    assert (await ask('update-start')).status == 200 and calls == [('start', True)]
    held.append(1)
    answer = await ask('update-start')
    assert answer.status == 409 and (await answer.json())['code'] == 'git' and len(calls) == 1
    assert (await ask('update-check')).status == 200  # A look only
  serve(scenario, runner)


def test_the_files_are_not_deleted_under_a_job_that_is_just_starting(paths):
  gate, folder = asyncio.Event(), paths / 'image'
  folder.mkdir()
  piece = folder / ('a' * 64 + '.zst')
  piece.write_bytes(b'12345')

  async def runner(tool, action, body=None):
    if action == 'start':
      await gate.wait()
      (paths / 'disk.json').write_text(json.dumps({'state': 'running', 'updated': time.monotonic()}))
    return {'ok': True}

  async def scenario(client, headers, value):
    url = '/api/jetson/setup'
    start = asyncio.create_task(client.post(url, json={'action': 'disk-start', 'confirmed': True, 'disk': 'sdg', 'token': 'a' * 32}, headers=headers))
    await asyncio.sleep(.1)
    delete = asyncio.create_task(client.post(url, json={'action': 'image-delete', 'confirmed': True}, headers=headers))
    await asyncio.sleep(.1)
    assert (await client.post(url, json={'action': 'image-stop', 'confirmed': True}, headers=headers)).status == 200   # needs no turn
    gate.set()
    assert (await start).status == 200 and (await delete).status == 409 and piece.exists()
  serve(scenario, runner)


def test_a_job_whose_process_is_gone_is_not_shown_as_running(paths):
  path = setup.STATUS['disk']
  value = {'state': 'running', 'stage': 'write', 'pid': 41, 'updated': time.monotonic() - 100}
  path.write_text(json.dumps(value))
  assert setup.job('disk', paths)['state'] == 'error' and setup.job('disk', paths)['code'] == 'stopped'
  (paths / '41').mkdir()
  assert setup.job('disk', paths)['state'] == 'running'
  path.write_text(json.dumps({**value, 'pid': 42, 'updated': time.monotonic()}))
  assert setup.job('disk', paths)['state'] == 'running'  # Only just written: the service is starting.
  path.write_text('{')
  assert setup.job('disk', paths) is None


def test_a_job_that_the_comma_turned_off_in_is_told_after_it_is_on_again(paths):
  kept = setup.STATE / 'disk-last.json'
  assert setup.job('disk', paths) is None
  value = {'state': 'running', 'disk': {'model': 'SSD'}, 'version': '1', 'at': time.time() - 3600}  # noqa: TID251
  kept.write_text(json.dumps(value))
  assert setup.job('disk', paths)['code'] == 'cut' and setup.job('disk', paths)['state'] == 'error'
  assert setup.job('update', paths) is None
  kept.write_text(json.dumps({**value, 'state': 'error', 'code': 'lost'}))
  assert setup.job('disk', paths)['code'] == 'lost'
  for other in ({**value, 'at': time.time() - 8 * 86400}, {**value, 'at': None}, {'state': 'running'}, {**value, 'state': 'done'}, [1]):  # noqa: TID251
    kept.write_text(json.dumps(other))
    assert setup.job('disk', paths) is None
  # What this start of the comma knows comes first.
  kept.write_text(json.dumps(value))
  setup.STATUS['disk'].write_text(json.dumps({'state': 'cancelled', 'updated': time.monotonic()}))
  assert setup.job('disk', paths)['state'] == 'cancelled'


def test_an_answer_from_before_a_comma_update_is_not_fresh(paths, monkeypatch):
  monkeypatch.setattr(setup, 'commit', lambda: 'b' * 40)
  value = {'jetson': {'blockers': [], 'model': 'Orin NX'}, 'needed': True, 'for': 'b' * 40, 'time': time.monotonic()}
  setup.SEEN.write_text(json.dumps(value))
  assert setup.seen()['fresh'] and setup.seen()['needed']
  for change in ({'for': 'a' * 40}, {'time': time.monotonic() - 700}, {'time': time.monotonic() + 500}):
    setup.SEEN.write_text(json.dumps({**value, **change}))
    assert not setup.seen()['fresh'], change
  setup.SEEN.write_text('[]')
  assert setup.seen() is None


def test_commit_is_read_like_git_does(tmp_path):
  import subprocess
  root = Path(setup.ROOT)
  assert setup.commit(root) == subprocess.run(['git', '-C', str(root), 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip() or \
    (root / '.git').is_file()  # A linked worktree keeps its branches elsewhere. The comma has a plain checkout.
  plain = tmp_path / 'plain'
  subprocess.run(['git', 'init', '-q', '-b', 'main', str(plain)], check=True)
  subprocess.run(['git', '-C', str(plain), '-c', 'user.name=t', '-c', 'user.email=t@t', 'commit', '-q', '--allow-empty', '-m', 'x'], check=True)
  head = subprocess.run(['git', '-C', str(plain), 'rev-parse', 'HEAD'], capture_output=True, text=True, check=True).stdout.strip()
  assert setup.commit(plain) == head
  subprocess.run(['git', '-C', str(plain), 'pack-refs', '--all'], check=True)
  assert setup.commit(plain) == head
  subprocess.run(['git', '-C', str(plain), 'checkout', '-q', '--detach'], check=True)
  assert setup.commit(plain) == head
  assert setup.commit(tmp_path / 'nothing') is None


def test_the_tools_that_run_as_root_exist():
  assert all(path.is_file() for path in setup.TOOLS.values())


def test_the_image_is_downloaded_ahead_without_a_root_tool(paths):
  async def runner(tool, action, body=None):
    raise AssertionError('no root tool for this')

  async def scenario(client, headers, value):
    url, folder = '/api/jetson/setup', paths / 'image'

    async def act(name, **body):
      reply = await client.post(url, json={'action': name, 'confirmed': True, **body}, headers=headers)
      return reply.status, (await reply.json()).get('code') if reply.status != 400 else None

    async def state():
      return (await (await client.get(url)).json())['image']['state']
    release = json.loads(setup.RELEASE.read_text())
    firmware = sum(capsule['download'] for capsule in json.loads((setup.RELEASE.parent / 'jetson_firmware.json').read_text())['capsules'])
    assert value['image'] == {'state': 'none', 'version': release['version'], 'done': 0, 'total': release['download'], 'stored': 0, 'firmware': firmware}
    this = {'version': release['version']}
    assert await act('image-get', mobile=True, **this) == (400, None)
    for other in ({}, {'version': 'older'}):                                     # the popup was about another version
      assert await act('image-get', **other) == (409, 'version') and not folder.exists()
    assert await act('image-get', **this) == (200, None) and (folder / 'request.json').is_file() and await state() == 'running'
    (folder / ('a' * 64 + '.zst')).write_bytes(b'12345')
    assert await act('image-stop') == (200, None) and await state() == 'none' and (folder / ('a' * 64 + '.zst')).exists()
    (paths / 'disk.json').write_text(json.dumps({'state': 'running', 'updated': time.monotonic()}))
    assert await act('image-delete') == (409, 'running')
    (paths / 'disk.json').unlink()
    assert await act('image-delete') == (200, None) and not list(folder.iterdir())
  serve(scenario, runner)


def test_the_log_is_given_only_for_a_job_that_ended_with_an_error(paths):
  folder = paths / 'state' / setup.job_log.FOLDER
  folder.mkdir()
  lines = {'t': 0, 'event': 'start', 'at': 100., 'commit': 'abcdef01', 'disk': {'model': 'SSD'}}, {'t': 3, 'event': 'error', 'code': 'lost'}
  (folder / '100-7-abcdef').write_text(''.join(json.dumps(line) + '\n' for line in lines))

  async def scenario(client, headers, value):
    async def log():
      return (await (await client.get('/api/jetson/setup/log')).json())['log']
    assert await log() is None
    for state, expected in (('running', False), ('cancelled', False), ('error', True)):
      (paths / 'disk.json').write_text(json.dumps({'state': state, 'code': 'lost', 'log': '100-7-abcdef', 'updated': time.monotonic()}))
      assert bool(await log()) is expected
    assert ((await log())['name'], (await log())['commit'], (await log())['open']) == ('100-7-abcdef', 'abcdef01', False)
    assert [line['event'] for line in (await log())['lines']] == ['start', 'error']
    (paths / 'disk.json').write_text(json.dumps({'state': 'error', 'code': 'lost', 'log': '../../100-7'}))
    assert await log() is None
    assert (await client.get('/api/jetson/setup/log', headers={'Host': 'elsewhere.example'})).status == 403
  serve(scenario, None)
