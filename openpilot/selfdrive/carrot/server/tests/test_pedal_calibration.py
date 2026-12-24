import asyncio
import json
import time
import types

import pytest

from openpilot.selfdrive.carrot.server.features import pedal_calibration as cal
from openpilot.selfdrive.carrot.server.tests import pedal_sim
from openpilot.selfdrive.pandad import pedal_cal, pedal_flash


RUNNING = []


@pytest.fixture(autouse=True)
def quick(monkeypatch, tmp_path):
  for name in ('REQUEST', 'STATUS', 'RECORD', 'LOCK', 'BUSY'):
    monkeypatch.setattr(pedal_flash, name, tmp_path / f'{name}.json')
  monkeypatch.setattr(pedal_cal, 'SESSION', tmp_path / 'session.json')
  monkeypatch.setattr(cal.oc, 'ADDRESS_PATH', str(tmp_path / 'address'))
  monkeypatch.setattr(cal.oc, 'LENT_PATH', str(tmp_path / 'lent'))
  (tmp_path / 'address').write_text('00:11:22:33:44:55')
  for name, value in {'HOLD_S': 0.12, 'CONNECT_S': 0.5, 'BACK_S': 2., 'SILENT_S': 0.4, 'LOST_S': 0.3, 'READ_S': 0.01, 'IGNITION_S': 0.6,
                      'ABSENT_S': 0.1, 'OFF_S': 0.3, 'SETTLE_S': 0.02}.items():
    monkeypatch.setattr(cal, name, value)
  yield
  while RUNNING:
    RUNNING.pop().stop()


def make(monkeypatch, **options):
  car = pedal_sim.Car(foot_s=0.12, hz=500., **options)
  monkeypatch.setattr(pedal_flash, 'ask', car.ask)
  RUNNING.append(cal.Calibration(car, car.connect, lambda: car.power))
  return car, RUNNING[-1]


def go(car, runner, until='done', act=None, seconds=30., change=None):
  """Drives it until the step or an error. change(step) may alter what the driver does."""
  end, seen = time.monotonic() + seconds, []
  while time.monotonic() < end:
    view = runner.view()
    if not seen or seen[-1] != view['step']:
      seen.append(view['step'])
    if view['step'] == until or view['error']:
      return view, seen
    pedal_sim.drive(car, view)
    if change:
      change(view)
    if view['confirm'] and not view['busy']:
      assert runner.act('next') in ('', 'running')
    time.sleep(0.005)
  raise AssertionError(f'stuck at {runner.view()}')


@pytest.mark.parametrize('options', [
  {'high_first': False, 'gain': 0.65}, {'high_first': True, 'gain': 0.65, 'cable': True}, {'high_first': False, 'gain': 1.0, 'vin': b'GNEV0000S0000000'}])
def test_from_the_first_step_to_a_pedal_like_the_stock_one(monkeypatch, options):
  car, runner = make(monkeypatch, **options)
  assert runner.view()['step'] == 'intro'
  assert runner.act('start') == ''
  view, seen = go(car, runner)
  assert seen == [*cal.STEPS, 'done'] and car.flashed == ['measure', 'fitted']
  assert car.cleared == 1 and view['step'] == 'done' and view['codes'] == [] and not view['touched']
  # The car sees its own accelerator, wherever the foot is
  for foot in (0., 0.13, 0.4, 0.77, 1.):
    car.foot = car.target = foot
    volts = car.sensors()
    seen = [car.ecm() for _ in range(40)]
    for track in (0, 1):
      assert sum(value[track] for value in seen) / 40 == pytest.approx(volts[track] / pedal_sim.LSB, abs=1.3)
  # openpilot gets the high sensor first, but for the Traverse
  car.foot = car.target = 0.5
  first, second = pedal_sim.struct.unpack('>HH', car._frames(0.01)[-1][2][:4])
  assert (first > second) == (car.vin[:3] != b'GNE')
  assert pedal_flash.read(pedal_flash.RECORD)['car'] == pedal_cal.session()['car']


def test_what_the_driver_got_wrong_is_said_and_can_be_done_again(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  car.engine = True
  assert go(car, runner)[0]['error']['code'] == 'engine'
  car.engine, car.gear = False, 2
  runner.act('next')
  assert go(car, runner)[0]['error']['code'] == 'drive'
  car.gear, car.volts = 1, 11.2
  runner.act('next')
  assert go(car, runner)[0]['error']['code'] == 'battery'
  car.volts = 12.3
  runner.act('next')
  view, _ = go(car, runner, change=lambda view: setattr(car, 'plugged', True))   # never unplugged
  assert (view['step'], view['error']['code']) == ('power_stock', 'pedal_there')
  runner.act('next')
  assert go(car, runner, 'off_pedal')[0]['step'] == 'off_pedal'
  view, _ = go(car, runner, change=lambda view: setattr(car, 'plugged', False))   # and not back in
  assert (view['step'], view['error']['code']) == ('power_pedal', 'pedal_absent')
  assert car.flashed == []


def test_the_engine_starting_in_the_middle_stops_the_measuring(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: view['step'] == 'stock_full' and setattr(car, 'engine', True))
  assert (view['step'], view['error']['code']) == ('stock_full', 'engine')
  car.engine = False
  assert runner.act('again') == '' and runner.view()['step'] == 'stock_rest'
  assert go(car, runner, 'off_pedal')[0]['step'] == 'off_pedal'


def test_a_press_that_stops_short_is_not_taken_for_the_floor(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  hints = set()
  presses = iter([0.4, 0.8, 1., 1., 1.])
  state = {'phase': None, 'depth': 0.}
  def short(view):
    if view['step'] == 'stock_full':
      if view.get('phase') == 'hold' and state['phase'] != 'hold':
        state.update(depth=next(presses), since=time.monotonic())
      state['phase'] = view.get('phase')
      if view.get('hint') == 'deeper' and state['depth'] < 0.5 and time.monotonic() - state['since'] > 0.5:
        state['depth'] = next(presses)
      hints.add(view.get('hint'))
      car.target = state['depth'] if view.get('phase') == 'hold' else 0.
  go(car, runner, 'stock_half', change=short)
  assert 'deeper' in hints
  assert runner.data['stock']['full']['high'] == pytest.approx(4.3 / pedal_sim.LSB, abs=1.)


def test_a_foot_left_on_the_pedal_shows(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  car.rested = 0.06
  view, _ = go(car, runner, change=lambda view: view['step'] == 'stock_full' and setattr(car, 'rested', 0.))
  assert (view['step'], view['error']['code']) == ('stock_full', 'rest')


def test_another_kind_of_accelerator_is_refused_before_the_pedal_is_touched(monkeypatch):
  car, runner = make(monkeypatch)
  monkeypatch.setattr(car, 'sensors', lambda: (1. + 3.3 * car.foot, 1. + 3.3 * car.foot))
  runner.act('start')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], car.flashed) == ('stock_half', 'stock', [])


def test_a_lost_dongle_or_a_failed_flash_costs_only_that_step(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: view['step'] == 'stock_half' and setattr(car, 'dongle', False))
  assert (view['step'], view['error']['code']) == ('stock_half', 'scanner')
  car.dongle, car.flash_error = True, 'refused'
  runner.act('again')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('measure', 'refused', False)   # still as it was
  car.flash_error = 'interrupted'
  runner.act('next')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('measure', 'interrupted', True)
  car.flash_error = None
  runner.act('next')
  assert go(car, runner)[0]['step'] == 'done'


def test_it_goes_on_after_a_restart(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'off_pedal')
  runner.stop()
  again = cal.Calibration(car, car.connect, lambda: car.power)
  assert (again.view()['step'], again.view()['index']) == ('off_pedal', 9)
  assert go(car, again)[0]['step'] == 'done'
  again.stop()
  # in a step that runs by itself it waits for the driver
  pedal_cal.SESSION.write_text(json.dumps({**pedal_cal.session(), 'step': 'raw_full'}))
  third = cal.Calibration(car, car.connect, lambda: car.power)
  RUNNING.append(third)
  assert third.view()['error'] == {'code': 'paused'} and not third.view()['busy']
  assert third.act('again') == '' and third.view()['step'] == 'raw_rest'


def test_a_wrong_result_is_not_called_done(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  def worse(view):   # an input that reads differently than when it was measured
    if view['step'] == 'check_rest':
      car.gain = 0.72
  view, _ = go(car, runner, change=worse)
  assert (view['step'], view['error']['code'], view['touched']) == ('check_half', 'mismatch', True)
  assert runner.act('again') == '' and runner.view()['step'] == 'measure'
  time.sleep(0.1)
  assert not runner.view()['busy'] and car.flashed == ['measure', 'fitted']   # it writes only after its own button


def test_a_page_that_is_gone_frees_the_dongle(monkeypatch):
  monkeypatch.setattr(cal, 'IDLE_S', 0.3)
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'unplug')
  assert cal.oc.lent(cal.oc.LENT_PATH)
  time.sleep(2.5)
  assert not runner.link and not cal.oc.lent(cal.oc.LENT_PATH) and not runner.thread
  assert runner.view()['step'] == 'unplug' and runner.act('next') == ''


def test_codes_of_something_else_go_only_when_the_driver_says_so(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  car.codes = ['P0420']
  view, _ = go(car, runner)
  assert (view['error']['code'], view['codes'], car.cleared) == ('codes_other', ['P0420', 'P2122', 'P2127'], 0)
  car.fault = ['P2138']                       # and one that comes back
  runner.act('clear')
  view, _ = go(car, runner)
  assert (view['error']['code'], view['codes'], view['touched'], car.cleared) == ('codes_back', ['P2138'], True, 1)
  car.fault, car.codes = [], ['P0420']
  runner.act('again')
  assert go(car, runner)[0]['step'] == 'done' and runner.view()['codes'] == ['P0420'] and car.cleared == 1


class Talk(cal.Ecm):
  def __init__(self, **answers): self.answers, self.both, self.sent = answers, None, []
  def cmd(self, text, wait=0.):
    assert text in self.ALLOWED
    self.sent.append(text)
    return self.answers.get('_' + text, ['OK'] if text.startswith('AT') else ['NO DATA'])


def test_what_the_engine_computer_says():
  assert Talk(_01494A1=['4149354A1A']).tracks() == (0x35, 0x1a)
  alone = Talk(_01491=['41 49 35'], _014A1=['414A1A'])
  assert alone.tracks() == alone.tracks() == (0x35, 0x1a) and alone.sent.count('01494A1') == 1
  assert Talk().tracks() is None
  with pytest.raises(OSError):
    Talk(_01494A1=['CAN ERROR']).tracks()
  assert Talk(_03=['4300'], _07=['4700']).codes() == []
  assert Talk(_03=['43022122' + '2127'], _07=['47012138']).codes() == ['P2122', 'P2127', 'P2138']
  assert Talk(_03=['00A', '0:430421222127', '1:0420C100AAAAAA'], _07=['4700']).codes() == ['P2122', 'P2127', 'P0420', 'U0100']
  with pytest.raises(cal.CalError):
    Talk(_03=['4302']).codes()
  clear = Talk(_04=['44'])
  assert clear.clear() and clear.sent == ['ATSH7DF', '04', 'ATSH7E0']
  assert not Talk(_04=['7F0422']).clear()
  assert Talk(_ATRV=['12.1V']).volts() == 12.1 and Talk(_ATRV=['?']).volts() is None


def test_the_page_can_only_ask_for_the_steps(monkeypatch):
  car, runner = make(monkeypatch)
  monkeypatch.setattr(cal, 'validate_request', lambda request, mutate=False, jetson=False: False)
  class Content:
    def __init__(self, body): self.body = body
    async def read(self, size): return self.body
  def post(body, csrf='token'):
    data = json.dumps(body).encode()
    request = types.SimpleNamespace(app={cal.STATE_KEY: types.SimpleNamespace(csrf='token'), cal.CALIBRATION: runner}, headers={'X-HL-CSRF': csrf},
                                    content_type='application/json', content_length=len(data), content=Content(data))
    return asyncio.run(cal.action(request))
  with pytest.raises(cal.web.HTTPForbidden):
    post({'action': 'start'}, 'no')
  for body in ({'action': 'flash'}, {'action': 'start', 'x': 1}, [], {}):
    with pytest.raises(cal.web.HTTPBadRequest):
      post(body)
  assert post({'action': 'next'}).status == 409
  assert post({'action': 'start'}).status == 200 and runner.view()['step'] == 'power'
  assert post({'action': 'clear'}).status == 409


def test_the_car_has_to_be_off_before_the_plugs(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: setattr(car, 'power', True))
  assert (view['step'], view['error']['code']) == ('off', 'still_on')
  runner.act('next')                          # a comma without power of its own is back only with the car on
  assert go(car, runner, 'unplug', change=lambda view: setattr(car, 'power', True))[0]['step'] == 'unplug'


def test_the_stock_plug_has_to_be_on_the_accelerator(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: setattr(car, 'loose', view['step'] == 'power_stock'))
  assert (view['step'], view['error']['code']) == ('power_stock', 'no_accelerator')


def test_a_pedal_that_only_lost_its_cable_is_not_taken_for_the_stock_one(monkeypatch):
  car, runner = make(monkeypatch)
  car.tables = [[min(4095, round(32 * knot * 2.4)) for knot in range(pedal_cal.KNOTS)]] * 2   # stronger than the car's own
  runner.act('start')
  look = runner.look
  monkeypatch.setattr(runner, 'look', lambda frames: look([frame for frame in frames if frame[1] != 0x201 or runner.data['step'] == 'power']))
  view, _ = go(car, runner, change=lambda view: setattr(car, 'plugged', True))
  assert (view['step'], view['error']['code'], car.flashed) == ('stock_rest', 'rest_high', [])
