"""Tools > comma pedal: shows a connected comma pedal and flashes it over the car's CAN (selfdrive/pandad/pedal_flash.py)."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
import hmac
import json
import os
import struct
import time

from aiohttp import web

import openpilot.cereal.messaging as messaging
from openpilot.cereal import car
from openpilot.common.params import Params
from openpilot.selfdrive.carrot import obd_control
from openpilot.selfdrive.pandad import pedal_cal, pedal_flash
from openpilot.system.manager import parked

from .remote_support import STATE_KEY, response, validate_request

LOOK_S = 0.35
VIN_S = 2.5     # until the car has said what it is, the first time
OLD_S = 0.5
STUCK_S = 30.   # a running flash reports far more often
BUSES = (0, 4, 8)   # bus 0 of each panda
CAL_ANY = '/data/hl-pedal-cal-any'   # for testing: offers the calibration although there is a firmware
CAL_OPEN = False   # not before it was tried in a car: until then only with that file, and nowhere for driving


def boot_time():
  """The clock of logMonoTime."""
  return time.clock_gettime(time.CLOCK_BOOTTIME) if hasattr(time, 'CLOCK_BOOTTIME') else time.monotonic()


class Eyes:
  """Looks at the car's CAN, only in P. One subscription for good, in one thread: msgq never gives a reader's place back, and when
  all are taken everyone loses messages."""
  def __init__(self):
    self.pool = ThreadPoolExecutor(1, 'pedal')
    self.sock = None
    self.seen = False    # a pedal, since this server started: the comma has no power on the way to another car
    self.known, self.image, self.bus = False, None, None
    self.mark = None     # of the car

  def frames(self, seconds):
    """A future with [(time, address, data, bus)]: the pedal's and what the car says about itself, when it came. For the calibration,
    which asks again before anything gets lost."""
    return self.pool.submit(self._frames, seconds)

  def _frames(self, seconds):
    if self.sock is None:
      self.sock = messaging.sub_sock('can', timeout=100)
    found, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
      for event in messaging.drain_sock(self.sock, wait_for_one=True):
        age = boot_time() - event.logMonoTime / 1e9
        if not -0.1 < age < OLD_S:   # it waited here since nobody asked
          continue
        when = time.monotonic() - max(0., age)
        for item in event.can:
          if item.src not in BUSES or item.address not in (pedal_flash.SENSOR, pedal_flash.GEAR, pedal_flash.ENGINE, *pedal_flash.VIN):
            continue
          data = bytes(item.dat)
          if pedal_flash.sensor_ok(data) if item.address == pedal_flash.SENSOR else len(data) == 8:
            found.append((when, item.address, data, item.src))
    return found

  async def look(self):
    return await asyncio.get_running_loop().run_in_executor(self.pool, self._look)

  def _look(self):
    """What the pedal says right now, or None, and why the car itself does not allow a flash, or ''."""
    if self.sock is None:
      self.sock = messaging.sub_sock('can', timeout=100)
    messaging.drain_sock_raw(self.sock)   # from before
    start = time.monotonic()
    tracks, frames, bus = {}, {}, None
    while (seconds := time.monotonic() - start) < LOOK_S or seconds < VIN_S and bus is not None and not (self.known and bus == self.bus):
      for event in messaging.drain_sock(self.sock, wait_for_one=True):
        for item in event.can:
          if item.src not in BUSES:
            continue
          data = bytes(item.dat)
          if item.address == pedal_flash.SENSOR and pedal_flash.sensor_ok(data):
            tracks.setdefault(item.src, []).append(struct.unpack('>HH', data[:4]))
          elif item.address in (pedal_flash.GEAR, pedal_flash.ENGINE, *pedal_flash.VIN) and len(data) == 8:
            frames.setdefault(item.src, {})[item.address] = (time.monotonic(), data)
      # The pedal's car. Without one, where the car says most.
      bus = next(iter(tracks)) if tracks else max(frames, key=lambda number: len(frames[number]), default=None)
      known, image = pedal_flash.image_for(frames.get(bus, {}))
      if known:
        self.known, self.image, self.bus = True, image, bus
        self.mark = pedal_cal.car_mark(frames[bus])
    if bus is not None and bus != self.bus:
      self.known, self.image = False, None
    code = pedal_flash.blocked(frames.get(bus, {}), time.monotonic())
    if bus not in tracks:
      return None, code
    self.seen = True
    pairs = tracks[bus]
    low, high = sorted(sorted(pair[index] for pair in pairs)[len(pairs) // 2] for index in (0, 1))
    return {'low': low, 'high': high, 'off': round(100 * (2 * low / high - 1), 1) if high else None}, code


EYES = Eyes()


def last_start(params=None):
  """The car's fingerprint and whether it had a pedal, which stock ACC does not tell."""
  raw = (params or Params()).get('CarParamsPersistent')
  try:
    with car.CarParams.from_bytes(raw) as value:
      return value.carFingerprint, bool(value.enableGasInterceptorDEPRECATED)
  except Exception:
    return '', False


def job():
  value = pedal_flash.read(pedal_flash.STATUS)
  if value and value.get('state') == 'running' and time.monotonic() - value.get('updated', 0) > STUCK_S:
    if not pedal_flash.request() and not pedal_flash.busy():
      return {**value, 'state': 'error', 'code': 'stopped'}
  return value


def ready():
  """'' in P with the ignition on, as the manager sees it. Off, the pedal has no power."""
  state = parked.read_state(max_age=parked.WEB_STALE_S)
  if not state:
    return 'unknown'
  if not (state.get('started') or state.get('ignition')):
    return 'off'
  return '' if state.get('parked') and state.get('allowed') else 'drive'


def any_car(path=None):
  return os.path.exists(path or CAL_ANY)


async def status():
  running, record = job(), pedal_flash.read(pedal_flash.RECORD)
  live, code = None, ready()
  if not code and not (running and running.get('state') == 'running') and not obd_control.lent():   # the calibration looks itself
    live, code = await EYES.look()
    code = code or ready()   # that took a moment
  name, fitted = await asyncio.to_thread(last_start)
  known, image = EYES.known, EYES.image
  if not known and name:   # A car there is no image for does not have to stand in P to hear that
    known = not any(name.startswith(value['car']) for value in pedal_flash.IMAGES.values())
  session = pedal_cal.session()
  mark = EYES.mark or session.get('car')
  touched = pedal_flash.unfit(session, record, mark)
  if session.get('car') not in (None, mark):
    session = {}
  if record and record.get('image') in pedal_cal.IMAGES:
    record = record if mark and record.get('car') == mark else None
  elif record and known and record.get('image') != image:
    record = None   # from another car
  step, testing = session.get('step'), await asyncio.to_thread(any_car)
  there = bool(live or fitted or touched or step and step != 'done' or record and record.get('state') == 'unfinished')
  offered = known and (CAL_OPEN and not image and (EYES.known or obd_control.is_gm(name)) or testing)
  shown = offered or touched or step not in (None, 'done')
  return {'connected': bool(there or running or EYES.seen), 'known': known, 'image': image, 'ready': code or ('' if there else 'absent'),
          'live': live, 'job': running, 'record': record,
          'calibration': {'step': step, 'touched': touched, 'trial': step == 'done' and bool(session.get('trial'))} if shown else None}


async def get_status(request):
  tailnet = validate_request(request, jetson=True)
  state = request.app[STATE_KEY]
  return response({'ok': True, 'csrf': state.jetson_csrf if tailnet else state.csrf, **await status()})


async def action(request):
  tailnet = validate_request(request, mutate=True, jetson=True)
  state = request.app[STATE_KEY]
  if not hmac.compare_digest(request.headers.get('X-HL-CSRF', ''), state.jetson_csrf if tailnet else state.csrf):
    raise web.HTTPForbidden(text='Refresh this page before continuing.')
  if request.content_type != 'application/json' or (request.content_length or 0) > 1024:
    raise web.HTTPBadRequest(text='Expected a small JSON request.')
  try:
    body = json.loads(await request.content.read(1025))
    if set(body) != {'action', 'image', 'confirmed'} or body['action'] != 'flash' or body['confirmed'] is not True:
      raise ValueError('Explicit confirmation is required')
  except (ValueError, TypeError):
    raise web.HTTPBadRequest(text='Invalid operation.') from None

  now = await status()   # not what the page saw
  if now['job'] and now['job'].get('state') == 'running':
    code = 'running'
  elif not now['connected']:
    code = 'absent'
  elif now['ready']:
    code = now['ready']
  elif body['image'] is None or body['image'] != now['image']:
    code = 'car'
  else:
    try:
      code = '' if await asyncio.to_thread(pedal_flash.ask, body['image'], EYES.mark) else 'running'
    except pedal_flash.PedalError as error:
      code = error.code
  return response({'ok': False, 'code': code, 'error': code}, 409) if code else response({'ok': True})


def register(app):
  app.router.add_get('/api/pedal', get_status)
  app.router.add_post('/api/pedal', action)
