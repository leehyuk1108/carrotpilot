"""Stationary-only Bluetooth setup. HTTP can configure mappings, never fire them."""
import asyncio
from pathlib import Path
import time
from urllib.parse import urlsplit

from aiohttp import web

from openpilot.selfdrive.carrot.bluetooth.bluez import Bluez
from openpilot.selfdrive.carrot.phone_doors import settings as phone_doors
from openpilot.selfdrive.carrot.bluetooth.model import CONFIG_PATH, RUNTIME, ACTIONS, DEFAULT_MAPPING, address, atomic_json, config, read_json, validate_config

NAVDY_STATUS = Path('/dev/shm/navdy-status.json')
NAVDY_STATUS_FRESH_S = 15   # the bridge rewrites it at least every second while it runs

CLIENT = web.AppKey('bluetooth', Bluez)
LOCK = web.AppKey('bluetooth_lock', asyncio.Lock)


async def radio_enabled():
  # BlueZ deliberately keeps the parent directory private because it contains bonds.
  process = await asyncio.create_subprocess_exec('sudo', '-n', 'test', '-f', '/data/bluetooth/ENABLED',
    stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
  try:
    return await asyncio.wait_for(process.wait(), 3) == 0
  except TimeoutError:
    process.kill()
    await process.wait()
    return False


def runtime():
  state = read_json(RUNTIME / 'status.json', {})
  if not isinstance(state, dict):
    state = {}
  stamp = state.get('time', 0)
  state['alive'] = isinstance(stamp, (float, int)) and 0 <= time.monotonic() - stamp < 2 and not state.get('stopped')
  state['stationary'] = bool(state['alive'] and state.get('stationary'))
  return state


def guard(request, stationary=True):
  origin = request.headers.get('Origin')
  if (origin and urlsplit(origin).netloc != request.host) or request.headers.get('Sec-Fetch-Site') == 'cross-site':
    raise web.HTTPForbidden(text='same-origin requests only')
  if request.content_type != 'application/json':
    raise web.HTTPUnsupportedMediaType(text='application/json required')
  if stationary and not runtime()['stationary']:
    raise web.HTTPConflict(text='setup requires fresh stationary and disengaged state')


def winds_down(operation, body):
  """Ending the find-me window or a pairing only puts the comma back as it was, so it is allowed while moving too."""
  return operation == 'cancel' or (operation == 'visible' and body.get('enabled') is False)


def cancel_pending(mac):
  cancelled = read_json(RUNTIME / 'cancelled.json', {})
  if not isinstance(cancelled, dict):
    cancelled = {}
  cancelled[mac] = time.monotonic()
  atomic_json(RUNTIME / 'cancelled.json', cancelled)
  # Only the daemon writes command journals. Readers reject cancelled events;
  # rewriting a journal here could race a simultaneous event from another device.


def navdy():
  """What a paired phone is for: whether the navigation input is Bluetooth (the phone apps, no HUD; or the old Navdy
  connection mode 3 not yet moved) and the bridge's phone link, if any. `restartPending`: Bluetooth is saved but
  carrot_serv started on network, so the phone links yet guidance waits for the restart (Codex review 2026-12-11)."""
  mode = phone_direct = None
  restart_pending = False
  try:
    from openpilot.selfdrive.navdy import policy
    try:
      mode = policy.read_transport_mode()
    except Exception:
      pass
    # What the Navdy bridge links with (network waits for carrot_serv's restart); phone_direct does not depend on the
    # old Bluetooth-only pairing flag. Never raises.
    link = policy.link_policy(False)[0]
    if link != 'invalid':
      phone_direct = link == 'phone_direct'
    restart_pending = phone_direct is True and policy.read_started_source() == 0
  except Exception:
    pass
  state = read_json(NAVDY_STATUS, {})
  stamp = state.get('updatedAt') if isinstance(state, dict) else None
  # A file left by a bridge that stopped says nothing about the link now.
  fresh = isinstance(stamp, (float, int)) and 0 <= time.monotonic() - stamp < NAVDY_STATUS_FRESH_S
  link = state.get('phoneLink') if fresh else None
  return {'mode': mode, 'phoneDirect': phone_direct, 'restartPending': restart_pending,
          'phoneLink': {key: link.get(key) for key in ('state', 'reason', 'connected', 'peer')}
          if isinstance(link, dict) else None}


async def status(request):
  result = {'runtime': runtime(), 'config': config(), 'actions': ACTIONS, 'defaults': DEFAULT_MAPPING,
            'radioEnabled': await radio_enabled(), 'navdy': navdy()}
  try:
    result.update(await request.app[CLIENT].snapshot())
    result['available'] = True
  except Exception as exc:
    result.update(available=False, error=str(exc), devices=[], adapters=[])
  return web.json_response(result)


async def mutate(request):
  guard(request, stationary=False)
  if request.content_length is not None and request.content_length > 32768:
    raise web.HTTPRequestEntityTooLarge(max_size=32768, actual_size=request.content_length)
  raw = await request.content.read(32769)
  if len(raw) > 32768:
    raise web.HTTPRequestEntityTooLarge(max_size=32768, actual_size=len(raw))
  import json
  try:
    body = json.loads(raw)
    if not isinstance(body, dict):
      raise ValueError('object required')
    client = request.app[CLIENT]
    operation = request.match_info['operation']
    async with request.app[LOCK]:
      guard(request, stationary=not winds_down(operation, body))
      if operation == 'scan':
        await client.scan()
      elif operation == 'pair':
        await client.start_pair(address(body.get('address')))
      elif operation == 'cancel':
        await client.cancel_pair()
      elif operation == 'visible':
        if type(body.get('enabled')) is not bool:
          raise ValueError('enabled must be boolean')
        await client.set_visible(body['enabled'])
      elif operation == 'answer':
        client.respond(body.get('id'), body.get('value'))
      elif operation in ('connect', 'disconnect', 'forget'):
        mac = address(body.get('address'))
        await client.device_action(mac, operation)
        if operation != 'connect':
          cancel_pending(mac)
        if operation == 'forget':
          if phone_doors.registered() == mac:   # an unpaired phone must not open the car again after pairing anew
            phone_doors.forget()
          settings = config()
          settings['devices'].pop(mac, None)
          atomic_json(CONFIG_PATH, settings)
      elif operation in ('config', 'device-config'):
        previous = config()
        if operation == 'device-config':
          mac = address(body.get('address'))
          settings = config()
          settings['devices'][mac] = body.get('device')
          settings = validate_config(settings)
        else:
          settings = validate_config(body)
        paired = {d['address'] for d in (await client.snapshot())['devices'] if d['paired']}
        if any(mac not in paired for mac in settings['devices']):
          raise ValueError('pair devices before configuring input')
        atomic_json(CONFIG_PATH, settings)
        for mac, old in previous['devices'].items():
          if settings['devices'].get(mac) != old:
            cancel_pending(mac)
      elif operation == 'learn':
        mac = address(body.get('address'))
        if mac not in config()['devices']:
          raise ValueError('save the input profile first')
        if type(body.get('enabled')) is not bool:
          raise ValueError('enabled must be boolean')
        atomic_json(RUNTIME / 'learn.json', {'address': mac, 'until': time.monotonic() + 120} if body['enabled'] else {})
        cancel_pending(mac)
      elif operation == 'radio':
        if type(body.get('enabled')) is not bool:
          raise ValueError('enabled must be boolean')
        await client.close()
        commands = ([['sudo', '-n', 'mkdir', '-p', '/data/bluetooth'],
                     ['sudo', '-n', 'touch', '/data/bluetooth/ENABLED'],
                     ['sudo', '-n', 'systemctl', 'start', 'carrot-bluetooth-radio']] if body['enabled'] else
                    [['sudo', '-n', 'rm', '-f', '/data/bluetooth/ENABLED'],
                     ['sudo', '-n', 'systemctl', 'stop', 'carrot-bluetooth-radio'],
                     ['sudo', '-n', 'systemctl', 'stop', 'bluetooth']])
        for command in commands:
          process = await asyncio.create_subprocess_exec(*command, stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.PIPE)
          try:
            _, error = await asyncio.wait_for(process.communicate(), 20)
          except TimeoutError:
            process.kill()
            await process.wait()
            raise ValueError('radio operation timed out') from None
          if process.returncode:
            raise ValueError(error.decode(errors='replace')[:500])
      else:
        raise web.HTTPNotFound()
    return web.json_response({'ok': True})
  except (ValueError, TypeError, KeyError) as exc:
    raise web.HTTPBadRequest(text=str(exc)) from exc
  except web.HTTPException:
    raise
  except Exception as exc:
    raise web.HTTPBadGateway(text=str(exc)) from exc


def register(app):
  app[CLIENT] = Bluez()
  app[LOCK] = asyncio.Lock()
  app.router.add_get('/api/bluetooth', status)
  app.router.add_post('/api/bluetooth/{operation}', mutate)

  async def cleanup(app):
    await app[CLIENT].close()
  app.on_cleanup.append(cleanup)
