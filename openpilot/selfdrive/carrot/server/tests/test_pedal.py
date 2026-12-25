import asyncio
import json
import threading
import types

import pytest
from aiohttp import web

from openpilot.selfdrive.carrot.server.features import pedal

TOKEN = 'token'
BOLT, TRAVERSE, MALIBU = b'G1F60000N0000000', b'GNEV0000P0000000', b'LAZA0000J0000000'   # characters 2 to 17 of the VIN


@pytest.fixture(autouse=True)
def comma(monkeypatch, tmp_path):
  monkeypatch.setattr(pedal, 'validate_request', lambda request, mutate=False, jetson=False: False)
  for name in ('REQUEST', 'STATUS', 'RECORD', 'LOCK', 'BUSY'):
    monkeypatch.setattr(pedal.pedal_flash, name, tmp_path / f'{name}.json')
  value = types.SimpleNamespace(car=('CHEVROLET_BOLT_EUV', True), live=None, blocked='', says=(True, 'bolt-2022'), looks=0, then=lambda: None,
                                mark=None, lent=False,
                                state={'started': True, 'ignition': True, 'parked': True, 'allowed': True})
  class Eyes(pedal.Eyes):
    def _look(self):
      value.looks += 1
      value.then()
      self.known, self.image = value.says
      self.mark = value.mark
      self.seen = self.seen or value.live is not None
      return value.live, value.blocked
  monkeypatch.setattr(pedal, 'last_start', lambda: value.car)
  monkeypatch.setattr(pedal, 'EYES', Eyes())
  monkeypatch.setattr(pedal.parked, 'read_state', lambda max_age=None: value.state)
  monkeypatch.setattr(pedal.pedal_cal, 'SESSION', tmp_path / 'session.json')
  monkeypatch.setattr(pedal.pedal_flash, 'KEPT', tmp_path / 'kept')
  monkeypatch.setattr(pedal.obd_control, 'lent', lambda: value.lent)
  return value


class Content:
  def __init__(self, body): self.body = body
  async def read(self, size): return self.body


def ask(body=None, csrf=TOKEN):
  data = json.dumps(body).encode()
  request = types.SimpleNamespace(app={pedal.STATE_KEY: types.SimpleNamespace(csrf=TOKEN, jetson_csrf='other')}, headers={'X-HL-CSRF': csrf},
                                  content_type='application/json', content_length=len(data), content=Content(data))
  answer = asyncio.run(pedal.get_status(request) if body is None else pedal.action(request))
  return answer.status, json.loads(answer.body)


FLASH = {'action': 'flash', 'image': 'bolt-2022', 'confirmed': True}


def test_status_shows_a_pedal_only_when_there_is_one(comma):
  assert ask()[1]['connected'] is True and ask()[1]['image'] == 'bolt-2022'
  comma.car = ('CHEVROLET_BOLT_EUV', False)
  assert ask()[1]['connected'] is False
  pedal.pedal_flash.write(pedal.pedal_flash.RECORD, {'image': 'traverse-2022', 'state': 'unfinished'})
  assert ask()[1]['connected'] is False and ask()[1]['record'] is None   # from another car
  pedal.pedal_flash.write(pedal.pedal_flash.RECORD, {'image': 'bolt-2022', 'state': 'unfinished'})
  assert ask()[1]['connected'] is True


def test_a_pedal_that_was_seen_stays_while_the_car_is_silent(comma):
  comma.car = ('CHEVROLET_TRAVERSE', False)   # stock ACC, or a car that never started with it
  comma.live = {'low': 305, 'high': 617, 'off': -1.1}
  assert ask()[1]['connected'] is True
  comma.live, comma.state = None, None
  value = ask()[1]
  assert value['connected'] is True and value['live'] is None and value['image'] == 'bolt-2022'


def test_a_pedal_that_went_silent_is_not_flashed_unless_it_has_to_be_finished(comma):
  comma.car, comma.live = ('CHEVROLET_BOLT_EUV', False), {'low': 305, 'high': 617, 'off': -1.1}
  assert ask()[1]['ready'] == ''
  comma.live = None
  value = ask()[1]
  assert (value['connected'], value['ready']) == (True, 'absent')
  assert ask(FLASH)[1]['code'] == 'absent' and pedal.pedal_flash.request() is None
  pedal.pedal_flash.write(pedal.pedal_flash.RECORD, {'image': 'bolt-2022', 'state': 'unfinished'})
  assert ask(FLASH)[0] == 200


def test_out_of_p_during_the_look(comma):
  comma.then = lambda: comma.state.update(parked=False, allowed=False)
  assert ask(FLASH)[1]['code'] == 'drive' and comma.looks == 1 and pedal.pedal_flash.request() is None


@pytest.mark.parametrize('name, says, known', [
  ('CHEVROLET_BOLT_CC', (True, None), True), ('CHEVROLET_BOLT_CC', (False, None), False), ('CHEVROLET_TRAVERSE', (False, None), False),
  ('', (False, None), False),
  ('CHEVROLET_MALIBU_CC', (False, None), True), ('HYUNDAI_KONA_EV', (False, None), True)])
def test_a_car_without_an_image_hears_it(comma, name, says, known):
  comma.car, comma.says = (name, True), says
  comma.state = {'started': True, 'ignition': True, 'parked': False, 'allowed': False} if name.startswith(('HYUNDAI', 'CHEVROLET_MALIBU')) else comma.state
  value = ask()[1]
  assert (value['connected'], value['known'], value['image']) == (True, known, None)
  assert ask({**FLASH, 'image': None})[0] == ask(FLASH)[0] == 409 and pedal.pedal_flash.request() is None


def test_no_look_unless_parked_with_the_power_on(comma):
  comma.state = {'started': True, 'ignition': True, 'parked': False, 'allowed': False}
  ask(), ask(FLASH)
  assert comma.looks == 0


def test_no_pedal_no_request(comma):
  comma.car = ('CHEVROLET_BOLT_EUV', False)
  assert ask(FLASH)[1]['code'] == 'absent' and pedal.pedal_flash.request() is None


def test_flash_writes_one_request(comma):
  assert ask(FLASH) == (200, {'ok': True})
  assert pedal.pedal_flash.request()['image'] == 'bolt-2022' and ask()[1]['job']['stage'] == 'waiting'
  assert ask(FLASH)[1]['code'] == 'running'


@pytest.mark.parametrize('state, code', [
  (None, 'unknown'), ({'started': False, 'ignition': False, 'allowed': True}, 'off'),
  ({'started': True, 'ignition': True, 'parked': False, 'allowed': False}, 'drive'), ({'started': False, 'ignition': True, 'allowed': False}, 'drive')])
def test_flash_only_in_p_with_the_power_on(comma, state, code):
  comma.state = state
  assert ask(FLASH) == (409, {'ok': False, 'code': code, 'error': code})
  assert pedal.pedal_flash.request() is None


@pytest.mark.parametrize('code', ['engine', 'drive', 'off'])
def test_the_car_itself_has_to_agree(comma, code):
  comma.blocked = code
  assert ask()[1]['ready'] == code and ask(FLASH)[1]['code'] == code and pedal.pedal_flash.request() is None


def frame(address, data, src=0):
  return types.SimpleNamespace(address=address, dat=data, src=src)


def frames(vin, src=0):
  return [frame(0x1f5, bytes([0, 0, 0, 1, 0, 0, 0, 0]), src), frame(0xc9, bytes(8), src), frame(0x514, vin[:8], src), frame(0x4e1, vin[8:], src)]


@pytest.fixture
def bus(monkeypatch):
  value = types.SimpleNamespace(frames=[], socks=[], threads=set(), stale=0)
  def drain(*args, **kwargs):
    value.threads.add(threading.get_ident())
    return [types.SimpleNamespace(can=value.frames)]
  monkeypatch.setattr(pedal.messaging, 'sub_sock', lambda *args, **kwargs: value.socks.append(args) or object())
  monkeypatch.setattr(pedal.messaging, 'drain_sock', drain)
  monkeypatch.setattr(pedal.messaging, 'drain_sock_raw', lambda sock: setattr(value, 'stale', value.stale + 1), raising=False)
  monkeypatch.setattr(pedal, 'LOOK_S', 0.01)
  monkeypatch.setattr(pedal, 'VIN_S', 0.05)
  return value


PEDAL = bytes.fromhex('0298014c0659')


def test_look_takes_pedal_and_car_from_the_same_bus(bus):
  eyes = pedal.Eyes()
  bus.frames = [frame(0x201, PEDAL, 4), frame(0x201, bytes(6)), frame(0x201, PEDAL, 130), *frames(TRAVERSE, 4)]
  assert eyes._look() == ({'low': 0x14c, 'high': 0x298, 'off': 0.0}, '') and (eyes.known, eyes.image, eyes.seen) == (True, 'traverse-2022', True)
  bus.frames = [frame(0x201, PEDAL, 4), *frames(TRAVERSE)]
  assert eyes._look()[1] == 'off'   # the pedal's own bus does not say P
  bus.frames = [frame(0x201, PEDAL)]
  assert eyes._look()[1] == 'off'


@pytest.mark.parametrize('vin, image', [(BOLT, 'bolt-2022'), (MALIBU, None)])
def test_the_car_says_what_it_is(bus, vin, image):
  eyes = pedal.Eyes()
  bus.frames = frames(vin)[:2]
  assert eyes._look() == (None, '') and (eyes.known, eyes.image, eyes.seen) == (False, None, False)
  bus.frames = frames(vin)
  assert eyes._look() == (None, '') and (eyes.known, eyes.image) == (True, image)
  bus.frames = []
  eyes._look()
  assert (eyes.known, eyes.image) == (True, image)


def test_the_car_is_the_one_on_the_bus_of_the_pedal(bus):
  eyes = pedal.Eyes()
  bus.frames = [*frames(BOLT), *frames(MALIBU, 4), frame(0x201, PEDAL, 4)]
  assert eyes._look()[1] == '' and (eyes.known, eyes.image) == (True, None)
  bus.frames = [*frames(MALIBU), *frames(TRAVERSE, 4)[:2], frame(0x201, PEDAL, 4)]
  eyes._look()
  assert (eyes.known, eyes.image) == (True, None)   # known from before, on that bus
  eyes = pedal.Eyes()
  bus.frames = [frame(0x1f5, bytes(8), 4), *frames(TRAVERSE)]
  eyes._look()
  assert (eyes.known, eyes.image) == (True, 'traverse-2022')   # no pedal yet
  bus.frames = [*frames(TRAVERSE), *frames(MALIBU, 4)[:2], frame(0x201, PEDAL, 4)]
  eyes._look()
  assert (eyes.known, eyes.image) == (False, None)   # the pedal is somewhere else


def test_a_car_that_says_nothing_at_first_is_not_given_up(bus):
  eyes = pedal.Eyes()
  bus.frames = [*frames(bytes(16)), frame(0x201, PEDAL)]
  assert eyes._look()[1] == '' and eyes.known is False
  bus.frames = [*frames(TRAVERSE), frame(0x201, PEDAL)]
  eyes._look()
  assert (eyes.known, eyes.image) == (True, 'traverse-2022')


def test_one_subscription_for_good(bus):
  eyes = pedal.Eyes()
  bus.frames = frames(BOLT)
  async def many():
    await asyncio.gather(*(eyes.look() for _ in range(50)))
  asyncio.run(many())
  assert len(bus.socks) == 1 and len(bus.threads) == 1 and bus.stale == 50


def test_flash_only_the_image_of_this_car(comma):
  assert ask({**FLASH, 'image': 'traverse-2022'})[1]['code'] == 'car'
  comma.says = (True, None)
  assert ask(FLASH)[1]['code'] == 'car' and ask({**FLASH, 'image': None})[1]['code'] == 'car'


@pytest.mark.parametrize('body', [{**FLASH, 'confirmed': False}, {'action': 'flash', 'image': 'bolt-2022'}, {**FLASH, 'action': 'x'}, {**FLASH, 'more': 1}, []])
def test_bad_requests(body):
  with pytest.raises(web.HTTPBadRequest):
    ask(body)
  with pytest.raises(web.HTTPForbidden):
    ask(FLASH, csrf='wrong')


def test_a_flash_that_stopped_reporting_is_not_running(comma, monkeypatch):
  assert ask(FLASH)[0] == 200
  now = pedal.time.monotonic()
  monkeypatch.setattr(pedal.time, 'monotonic', lambda: now + pedal.STUCK_S + 1)
  assert pedal.job()['code'] == 'stopped'
  monkeypatch.setattr(pedal.pedal_flash, 'busy', lambda: True)   # slow, but still at it
  assert pedal.job()['state'] == 'running' and ask(FLASH)[1]['code'] == 'running'


def test_the_calibration_is_offered_in_every_gm_car(comma):
  offered = {'step': None, 'touched': False, 'kept': []}
  assert ask()[1]['calibration'] == offered and ask()[1]['image'] == 'bolt-2022'      # and its verified firmware too
  comma.car, comma.says = ('CHEVROLET_BOLT_EUV', True), (False, None)                 # off
  assert ask()[1]['calibration'] == offered
  comma.car, comma.says = ('CHEVROLET_MALIBU', True), (True, None)
  assert ask()[1]['calibration'] == offered
  comma.car, comma.says = ('HYUNDAI_KONA', True), (False, None)
  assert ask()[1]['calibration'] is None
  comma.car, comma.says = ('CHEVROLET_MALIBU', False), (True, None)                   # no pedal
  assert ask()[1]['calibration'] is None


def test_what_is_kept_is_listed_for_this_car_the_newest_first(comma, monkeypatch):
  comma.mark, clock = 'mine', [1000]
  monkeypatch.setattr(pedal.pedal_flash.time, 'time', lambda: clock[0])
  names, was = [], {'image': 'fitted', 'state': 'done'}
  def keep(session):
    pedal.pedal_flash.write(pedal.pedal_flash.RECORD, was)
    name = pedal.pedal_flash.compared(was, None, session)
    assert name == pedal.pedal_flash.read(pedal.pedal_flash.RECORD)['kept']
    pedal.pedal_flash.prune(session['car'], name)
    return name
  for number in range(7):
    clock[0] += 60
    session = {'car': 'other' if number == 0 else 'mine', 'fit': {'tables': [[number], [0]], 'out': {}}, 'stock': {}, 'check': {'rest': {'x': [600., 300.]}}}
    names.append(keep(session))
  assert [value['name'] for value in ask()[1]['calibration']['kept']] == names[:1:-1]      # five of each car
  assert ask()[1]['calibration']['kept'][0] == {'name': names[-1], 'at': 1420}
  clock[0] = 5                                                                             # the clock is not set: still not the one that goes
  late = keep({**session, 'fit': {'tables': [[9], [0]], 'out': {}}})
  assert late in [value['name'] for value in pedal.pedal_flash.kept('mine')] and len(pedal.pedal_flash.kept('mine')) == 5
  assert [value['name'] for value in pedal.pedal_flash.kept('other')] == names[:1]
  (pedal.pedal_flash.KEPT / 'broken.json').write_text('{')
  (pedal.pedal_flash.KEPT / 'older.json').write_text(json.dumps({'version': 1, 'car': 'mine', 'name': 'older'}))
  assert ask()[1]['calibration']['touched'] is False                                       # the warning does not depend on them
  assert len(pedal.pedal_flash.kept()) == 6


def test_an_unfinished_calibration_stays_visible_in_its_own_car(comma):
  comma.car, comma.says, comma.mark = ('CHEVROLET_MALIBU', False), (True, None), 'mine'   # unplugged in the middle of it
  pedal.pedal_cal.SESSION.write_text(json.dumps({'version': 1, 'step': 'refit', 'car': 'mine', 'touched': True}))
  pedal.pedal_flash.write(pedal.pedal_flash.RECORD, {'image': 'measure', 'state': 'done', 'car': 'mine'})
  value = ask()[1]
  assert value['connected'] and value['calibration'] == {'step': 'refit', 'touched': True, 'kept': []} and value['record']['image'] == 'measure'
  comma.mark = 'other'
  value = ask()[1]
  assert not value['connected'] and value['calibration'] is None and value['record'] is None


def test_the_verified_firmware_ends_a_calibration_that_was_given_up(comma):
  comma.car, comma.says, comma.mark = ('CHEVROLET_BOLT_EUV', True), (True, 'bolt-2022'), 'mine'
  pedal.pedal_cal.SESSION.write_text(json.dumps({'version': 1, 'step': 'raw_rest', 'car': 'mine', 'touched': True}))
  for image, state, touched in (('measure', 'done', True), ('bolt-2022', 'unfinished', True), ('bolt-2022', 'done', False)):
    pedal.pedal_flash.write(pedal.pedal_flash.RECORD, {'image': image, 'state': state, 'car': 'mine'})
    assert ask()[1]['calibration'] == {'step': 'raw_rest', 'touched': touched, 'kept': []}


def test_the_card_does_not_read_the_can_of_a_running_calibration(comma):
  comma.lent = True
  ask()
  assert comma.looks == 0


def test_the_calibration_gets_what_came_just_now_and_from_where(monkeypatch):
  now = pedal.boot_time()
  events = [types.SimpleNamespace(logMonoTime=int(at * 1e9), can=can) for at, can in (
    (now - 5, frames(TRAVERSE)), (now - 0.2, frames(BOLT, 4)), (now, [frame(0x201, PEDAL), frame(0x201, bytes(6)), frame(0x201, PEDAL, 1)]))]
  monkeypatch.setattr(pedal.messaging, 'sub_sock', lambda *args, **kwargs: object())
  monkeypatch.setattr(pedal.messaging, 'drain_sock', lambda *args, **kwargs: [events.pop(0)] if events else [])
  found = pedal.Eyes().frames(0.05).result()
  assert [(address, bus) for _, address, _, bus in found] == [(0x1f5, 4), (0xc9, 4), (0x514, 4), (0x4e1, 4), (0x201, 0)]
  assert found[-1][0] - found[0][0] == pytest.approx(0.2, abs=0.05)


def test_the_card_says_not_to_drive_even_when_the_session_does_not(comma):
  comma.car, comma.says, comma.mark = ('CHEVROLET_MALIBU', True), (True, None), 'mine'
  pedal.pedal_cal.SESSION.write_text(json.dumps({'version': 1, 'step': 'measure', 'car': 'mine', 'touched': False}))
  for image, state in (('measure', 'unfinished'), ('measure', 'done'), ('fitted', 'unfinished'), ('fitted', 'done')):
    pedal.pedal_flash.write(pedal.pedal_flash.RECORD, {'image': image, 'state': state, 'car': 'mine'})
    assert ask()[1]['calibration']['touched'] is True
  pedal.pedal_flash.write(pedal.pedal_flash.RECORD, {'image': 'fitted', 'state': 'done', 'car': 'mine', 'checked': True})
  assert ask()[1]['calibration']['touched'] is False
