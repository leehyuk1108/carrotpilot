import asyncio
import itertools
import json
import math
import struct
import threading
import random
import time
import types

import pytest

from openpilot.selfdrive.carrot.server.features import pedal, pedal_calibration as cal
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
  monkeypatch.setattr(pedal_flash, 'KEPT', tmp_path / 'kept')
  (tmp_path / 'address').write_text('00:11:22:33:44:55')
  for name, value in {'HOLD_S': 0.12, 'CONNECT_S': 0.5, 'BACK_S': 2., 'SILENT_S': 0.4, 'LOST_S': 0.3, 'READ_S': 0.01, 'IGNITION_S': 0.6,
                      'ABSENT_S': 0.1, 'OFF_S': 0.3, 'SETTLE_S': 0.02}.items():
    monkeypatch.setattr(cal, name, value)
  monkeypatch.setattr(pedal_flash, 'REST_HOLD_S', 0.1)
  monkeypatch.setattr(pedal_flash, 'REST_S', 0.4)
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
      assert runner.act('write' if view['step'] == 'measure' or view['restore'] else 'next', view['turn']) in ('', 'running', 'step')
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
      assert sum(value[track] for value in seen) / 40 == pytest.approx(volts[track] / pedal_sim.LSB, abs=2.)
  # openpilot gets the high sensor first, but for the Traverse
  car.foot = car.target = 0.5
  first, second = pedal_sim.struct.unpack('>HH', car._frames(0.01)[-1][2][:4])
  assert (first > second) == (car.vin[:3] != b'GNE')
  # Whatever comes in, the high sensor never says more than the stock pedal at the floor. The low one has room to read as shorted.
  high = 0 if car.high_first else 1
  full = 4.3 * car.gain / pedal_sim.MILLIVOLT + car.zero
  out = [value * pedal_sim.MILLIVOLT / pedal_sim.LSB for value in car.tables[high]]
  assert max(out) < 4.3 / pedal_sim.LSB + 5 and out[int(full) >> 5] > 4.1 / pedal_sim.LSB and out[0] < 3
  out = [value * pedal_sim.MILLIVOLT / pedal_sim.LSB for value in car.tables[1 - high]]
  assert all(value < 2.16 / pedal_sim.LSB + 4 for knot, value in enumerate(out) if 32 * knot < 0.8 * full)
  assert all(value > 4.7 / pedal_sim.LSB for knot, value in enumerate(out) if 32 * knot > 1.16 * full)
  assert pedal_flash.read(pedal_flash.RECORD)['car'] == pedal_cal.session()['car']


def alter(car, change):
  """change(pair, left): what the pedal says instead, where left more frames of it came in the same batch."""
  read = car._frames
  def frames(seconds):
    found = read(seconds)
    pedal = [index for index, frame in enumerate(found) if frame[1] == 0x201]
    for left, index in enumerate(reversed(pedal)):
      now, address, data, bus = found[index]
      found[index] = now, address, struct.pack('>HH', *change(list(struct.unpack('>HH', data[:4])), left)) + data[4:], bus
    return found
  car._frames = frames


def test_an_output_that_spikes_is_no_other_pedal(monkeypatch):
  """As a Traverse's did while it was recorded."""
  car, runner = make(monkeypatch)
  def spikes(pair, left):
    off = random.choice((-21, -4, -2, -1, -1, -1, 0, 0, 0, 0, 0, 0, 1, 1, 1, 2, 7, 13, 20, 24, 36))
    pair[pair.index(min(pair))] += 36 if not left else 0 if left < pedal_cal.NEAR else off
    return pair
  alter(car, spikes)
  runner.act('start')
  view, seen = go(car, runner)
  assert seen == [*cal.STEPS, 'done'] and not view['touched']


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
  car.rested = 0.02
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
  assert runner.act('next') == 'step'        # this one has a button of its own
  runner.act('write')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('measure', 'interrupted', True)
  car.flash_error, car.silent = None, True   # only its bootloader is left
  runner.act('write')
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
  pedal_flash.write(pedal_flash.RECORD, {'image': 'measure', 'state': 'done', 'car': pedal_cal.session()['car']})
  pedal_cal.SESSION.write_text(json.dumps({**pedal_cal.session(), 'step': 'raw_full'}))
  third = cal.Calibration(car, car.connect, lambda: car.power)
  RUNNING.append(third)
  assert third.view()['error'] == {'code': 'paused'} and not third.view()['busy']
  assert third.act('again') == '' and third.view()['step'] == 'measure'      # which pedal is on now, nobody knows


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
  assert runner.act('clear') == ''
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
    post({'action': 'start', 'turn': 0}, 'no')
  turn = runner.view()['turn']
  for body in ({'action': 'flash', 'turn': turn}, {'action': 'start', 'turn': turn, 'x': 1}, {'action': 'start'}, {'action': 'start', 'turn': None}, [], {}):
    with pytest.raises(cal.web.HTTPBadRequest):
      post(body)
  assert post({'action': 'next', 'turn': turn}).status == 409
  assert post({'action': 'start', 'turn': turn}).status == 200 and runner.view()['step'] == 'power'
  assert post({'action': 'next', 'turn': turn}).status == 409 and not runner.view()['busy']   # from before the start
  assert post({'action': 'clear', 'turn': runner.view()['turn']}).status == 409


def test_the_car_has_to_be_off_before_the_plugs(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  for _ in range(2):                          # however often it is pressed
    view, _ = go(car, runner, change=lambda view: setattr(car, 'power', True))
    assert (view['step'], view['error']['code']) == ('off', 'still_on')
    assert runner.act('next') == ''
  assert go(car, runner, 'unplug')[0]['step'] == 'unplug'


def test_a_comma_that_goes_off_with_the_car_goes_on_after_it(monkeypatch):
  car, runner = make(monkeypatch)
  monkeypatch.setattr(cal, 'boot_id', lambda: 'one')
  runner.act('start')
  go(car, runner, 'off')
  runner.stop()
  same = cal.Calibration(car, car.connect, lambda: True)     # only the server restarted
  assert same.view()['step'] == 'off'
  monkeypatch.setattr(cal, 'boot_id', lambda: 'two')
  RUNNING.append(cal.Calibration(car, car.connect, lambda: car.power))
  assert RUNNING[-1].view()['step'] == 'power_stock'
  view, _ = go(car, RUNNING[-1], change=lambda view: setattr(car, 'plugged', True))
  assert view['error']['code'] == 'pedal_there'               # and does not take his word for it


def test_the_stock_plug_has_to_be_on_the_accelerator(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: setattr(car, 'loose', view['step'] == 'power_stock'))
  assert (view['step'], view['error']['code']) == ('power_stock', 'no_accelerator')
  runner.act('next')
  view, _ = go(car, runner, change=lambda view: setattr(car, 'loose', view['step'] == 'stock_full'))   # it comes off later
  assert (view['step'], view['error']['code']) == ('stock_full', 'no_accelerator')


def later(car, runner, step):
  """A new server, with the session at that step."""
  runner.stop()
  pedal_cal.SESSION.write_text(json.dumps({**pedal_cal.session(), 'step': step}))
  RUNNING.append(cal.Calibration(car, car.connect, lambda: car.power))
  return RUNNING[-1]


def in_between(car, runner, monkeypatch):
  """The comma pedal stays on the accelerator, only its CAN cable is off."""
  frames = car._frames
  monkeypatch.setattr(car, '_frames', lambda seconds: [frame for frame in frames(seconds) if frame[1] != 0x201 or runner.data['step'] in ('power', 'off')])
  return go(car, runner, change=lambda view: setattr(car, 'plugged', True))[0]


@pytest.mark.parametrize('gain, code', [(2.4, 'rest_high'), (1.6, 'same')])
def test_a_pedal_that_only_lost_its_cable_is_not_taken_for_the_stock_one(monkeypatch, gain, code):
  car, runner = make(monkeypatch)
  car.tables = [[min(4095, round(32 * knot * gain)) for knot in range(pedal_cal.KNOTS)]] * 2
  runner.act('start')
  view = in_between(car, runner, monkeypatch)
  assert (view['step'], view['error']['code'], car.flashed) == ('stock_rest', code, [])


def test_a_well_fitted_pedal_that_is_out_costs_one_question(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  car.tables = [[min(4095, max(0, round((32 * knot + zero) / car.gain) + more)) for knot in range(pedal_cal.KNOTS)] for zero, more in ((6, 7), (12, -6))]
  assert go(car, runner)[0]['error']['code'] == 'same'
  assert runner.act('again') == '' and go(car, runner, 'off_pedal')[0]['step'] == 'off_pedal'


@pytest.mark.parametrize('press', [0.7, 0.86, 0.9])
def test_a_pedal_that_was_never_pressed_to_the_floor_is_not_made_stronger(monkeypatch, press):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: view['step'] in ('raw_full', 'check_full') and view.get('phase') == 'hold' and setattr(car, 'target', press))
  assert (view['step'], view['error']['code'], car.flashed) == ('raw_full', 'travel', ['measure'])


def test_a_short_press_does_not_make_it_stronger(monkeypatch):
  car, runner = make(monkeypatch)
  monkeypatch.setattr(pedal_cal, 'SPREAD', .3)           # were it not noticed
  monkeypatch.setitem(cal.FLOOR, 'raw', 0.8)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: view['step'] == 'raw_full' and view.get('phase') == 'hold' and setattr(car, 'target', 0.92))
  if view['step'] == 'raw_half':      # the board said it all the same
    assert view['error']['code'] in ('board', 'travel') and car.flashed == ['measure']
    return
  if view['step'] == 'check_half':    # to the floor it now goes on to where the output stops
    assert view['error']['code'] == 'mismatch' and view['error']['again'] == 'measure' and view['touched']
    return
  assert view['step'] == 'done'
  more = over(car, (0., .25, .5, .75, .82, .85, .88, .9, .92, .94, .96, 1.))
  assert max(more.values()) < 4.5, more


@pytest.mark.parametrize('gain, zero, out', [(500., 0., 1.), (500., 0., .94), (330., -12., 1.), (745., -5., .765), (460., 0., 1.25)])
def test_a_pedal_of_any_make(monkeypatch, gain, zero, out):
  car, runner = make(monkeypatch, gain=gain * pedal_sim.MILLIVOLT)
  car.zero, car.out = zero, out
  car.volts_at = lambda way: (.94 + 3.3 * way, .48 + 1.65 * way)
  runner.act('start')
  view, _ = go(car, runner)
  if view['error']['code'] == 'same':      # what came with it happens to be as near
    assert runner.act('again') == ''
    view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['error'].get('again'), car.flashed) == ('raw_half', 'new_pedal', 'raw_rest', ['measure'])
  assert runner.act('again') == ''
  view, _ = go(car, runner)
  assert view['step'] == 'done' and car.flashed == ['measure', 'fitted'], view
  more = over(car, (0., .1, .25, .5, .75, .9, 1.))
  assert -8. < min(more.values()) and max(more.values()) < 3., more


def test_a_pedal_that_starts_above_zero_gets_to_the_floor(monkeypatch):
  car, runner = make(monkeypatch, gain=619 * pedal_sim.MILLIVOLT)
  car.zero, car.out = 12., 1.02
  car.volts_at = lambda way: (.95 + 3.34 * way, .475 + 1.67 * way)
  runner.act('start')
  view, _ = go(car, runner)
  assert view['step'] == 'done' and max(over(car, (0., .25, .5, .75, 1.)).values()) < 3., view


def test_a_pedal_whose_input_ends_before_the_floor_is_refused(monkeypatch):
  car, runner = make(monkeypatch, gain=985 * pedal_sim.MILLIVOLT)
  car.zero, car.out = -5., .67
  car.volts_at = lambda way: (.94 + 3.36 * way, .48 + 1.68 * way)      # 4230 counts, and the converter has 4095
  runner.act('start')
  view, _ = go(car, runner)
  assert view['error']['code'] in ('output', 'board') and car.flashed == ['measure'], view      # at its end, or as if it was bent


def test_a_pedal_of_another_make_has_to_measure_the_same_twice(monkeypatch):
  car, runner = make(monkeypatch, gain=500 * pedal_sim.MILLIVOLT)
  car.zero, car.volts_at = 0., lambda way: (.94 + 3.3 * way, .48 + 1.65 * way)
  runner.act('start')
  go(car, runner)
  assert runner.act('again') == ''
  view, _ = go(car, runner, change=lambda view: view['step'] == 'raw_full' and view.get('phase') == 'hold' and setattr(car, 'target', .974))
  assert view['error']['code'] == 'new_pedal' and car.flashed == ['measure']
  assert runner.act('again') == '' and go(car, runner)[0]['error']['code'] == 'new_pedal'
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done'


@pytest.mark.parametrize('fault, code', [('silent', 'lost'), ('low', 'rest'), ('', None)])
def test_the_pedal_is_looked_at_until_the_very_end(monkeypatch, fault, code):
  car, runner = make(monkeypatch)
  fresh, frames, still = cal.Calibration.fresh, car._frames, []
  def last(self):
    fresh(self)
    if self.data['step'] == 'check_half':
      if fault == 'low':
        car.tables[0] = [min(4095, round(value * 1.1)) for value in car.tables[0]]
      elif fault:
        still.append(1)
        time.sleep(cal.THIN_S)
  monkeypatch.setattr(cal.Calibration, 'fresh', last)
  monkeypatch.setattr(car, '_frames', lambda seconds: [frame for frame in frames(seconds) if not still or frame[1] != 0x201])
  runner.act('start')
  view, _ = go(car, runner)
  assert ((view['error'] or {}).get('code'), view['touched']) == (code, bool(code)), view


@pytest.mark.parametrize('zero, depth', [(-25., .953), (-40., .925)])
def test_an_unknown_board_shows_when_it_is_pressed_to_the_floor(monkeypatch, zero, depth):
  car, runner = make(monkeypatch, gain=430 * pedal_sim.MILLIVOLT)
  car.zero, car.volts_at = zero, lambda way: (.94 + 3.36 * way, .48 + 1.68 * way)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: view['step'] == 'raw_full' and view.get('phase') == 'hold' and setattr(car, 'target', depth))
  assert view['step'] != 'done' and view['error']['code'] in ('mismatch', 'board', 'travel') and view['touched']


@pytest.mark.parametrize('first', (.966, .977))
def test_the_deepest_moment_counts_and_not_the_average(monkeypatch, first):
  """The foot lingers shortly before the floor, or gets there only the second time."""
  car, runner = make(monkeypatch, gain=412 * pedal_sim.MILLIVOLT)
  car.zero, car.volts_at = -19., lambda way: (.94 + 3.36 * way, .48 + 1.68 * way)
  runner.act('start')
  began = {}

  def foot(view):
    if view.get('phase') != 'hold':
      return
    if view['step'] == 'raw_full':
      car.target = .965
    elif view['step'] == 'check_full' and (view['count'] == 0 or first == .966):
      if abs(car.foot - first) < .001:
        began.setdefault(view['count'], time.monotonic())
      if first == .977 or time.monotonic() - began.get(view['count'], time.monotonic()) < cal.HOLD_S / 2:
        car.target = first

  view, _ = go(car, runner, change=foot)
  assert view['step'] == 'check_half' and view['error']['code'] == 'mismatch' and 'deep' in json.loads(view['error']['detail'])


def test_no_frame_of_the_deepest_press_is_lost(monkeypatch):
  """Also one that comes while the dongle keeps the calibration waiting."""
  car, runner = make(monkeypatch)
  runner.data = {'step': 'check_full'}
  runner.bus, runner.same, runner.heard = 0, 'check', time.monotonic()
  deep = iter(range(2000, 2100))
  def frames(seconds):
    return car.pool.submit(lambda: [(time.monotonic(), pedal_flash.SENSOR, struct.pack('>HH', next(deep, 2100), 900) + bytes(2), 0)])
  monkeypatch.setattr(runner.eyes, 'frames', frames)
  runner.deepest = 0
  with runner.watching():
    time.sleep(.2)
  assert runner.deepest > 2002


def test_every_frame_is_taken_however_long_the_answer_takes(monkeypatch):
  car, runner = make(monkeypatch)
  monkeypatch.setattr(cal, 'READ_S', .1)
  def ask():
    time.sleep(.45)
    return 'answer'
  start = time.monotonic()
  answer, frames = runner.meanwhile(ask)
  times = [start, *(frame[0] for frame in frames), start + .45]
  assert answer == 'answer' and max(b - a for a, b in itertools.pairwise(times)) < .1 and time.monotonic() - start < .7
  with pytest.raises(OSError):
    runner.meanwhile(lambda: open('/nowhere/at/all'))


@pytest.mark.parametrize('always', [False, True])
def test_a_press_nobody_saw_all_of_does_not_count(monkeypatch, always):
  """The pedal says nothing for a moment on the way up again."""
  car, runner = make(monkeypatch)
  if always:
    monkeypatch.setattr(cal, 'HOLD_S', .3)
    monkeypatch.setattr(cal, 'THIN_S', .05)
  frames, silent, presses = car._frames, [], []
  def holes(seconds):
    found = frames(seconds)
    if runner.data.get('step') == 'check_full' and runner.show.get('phase') == 'release' and (always or len(silent) < 1):
      silent.append(1)
      time.sleep(cal.THIN_S * 1.3)
      found = [frame for frame in found if frame[1] != pedal_flash.SENSOR]
    return found
  monkeypatch.setattr(car, '_frames', holes)
  hold = runner.hold
  def count(*args, **more):
    value = hold(*args, **more)
    if runner.data['step'] == 'check_full' and len(args) == 5:
      presses.append(1)
    return value
  monkeypatch.setattr(runner, 'hold', count)
  runner.act('start')
  view, _ = go(car, runner)
  if always:
    assert (view['step'], view['error']['code'], view['touched']) == ('check_full', 'lost', True)
  else:
    assert view['step'] == 'done' and len(presses) == 3


def looks(runner, values, start=0., step=.02):
  return [(start + index * step, pedal_flash.SENSOR, struct.pack('>HH', value, 900) + bytes(2), 0) for index, value in enumerate(values)]


@pytest.mark.parametrize('counts, found', [
  ([1000, 2688, 2688, 1000], 'deep'), ([1000, 2688, 1000, 2688, 1000], 'again'), ([1000, 2680, 2688, 2680], 'again'), ([1000, 2680, 2681], 'fine')])
def test_the_floor_for_a_moment_is_seen_and_a_spike_is_not_taken_for_it(monkeypatch, counts, found):
  _, runner = make(monkeypatch)
  runner.data = {'step': 'check_full', 'fit': {'top': 2681.8}}
  runner.bus, runner.same, runner.heard = 0, 'check', time.monotonic()
  presses = []
  def hold(*args, **more):
    presses.append(runner.again)
    now = time.monotonic()
    runner.heard = now - .02
    runner.look(looks(runner, counts if len(presses) == 1 else [1000, 2680, 2680], now - .02 * (len(counts) - 1) if len(presses) == 1 else now - .04))
    return {'high': 215., 'low': 107., 'x': [2675., 900.]}
  monkeypatch.setattr(runner, 'hold', hold)
  monkeypatch.setattr(runner, 'release', lambda *args: None)
  value = runner.full({'high': 48., 'low': 24.}, 165.)
  assert (value['most'] > 2681.8, presses) == {'deep': (True, [False, False]), 'again': (False, [False, True, False]), 'fine': (False, [False, False])}[found]
  assert value['missed'] == (found == 'again')


@pytest.mark.parametrize('what, code', [('', ''), ('gap', 'lost'), ('other', 'rest')])
def test_while_the_codes_are_read_the_pedal_stays_what_it_was(monkeypatch, what, code):
  car, runner = make(monkeypatch)
  codes = pedal_sim.Dongle.codes
  def slow(self):
    if runner.data['step'] == 'check_half':
      if what == 'gap':
        car.silent = True
        time.sleep(cal.THIN_S * 2)
        car.silent = False
      elif what == 'other':
        car.gain = car.gain * 1.12
      time.sleep(.1)
    return codes(self)
  monkeypatch.setattr(pedal_sim.Dongle, 'codes', slow)
  runner.act('start')
  view, _ = go(car, runner)
  if code:
    assert (view['step'], view['error']['code'], view['error']['again'], view['touched']) == ('check_half', code, 'check_rest', True)
  else:
    assert view['step'] == 'done' and not view['touched']


def test_a_pedal_that_only_speaks_in_between_is_no_reason_to_stop_at_the_stock_one(monkeypatch):
  car, runner = make(monkeypatch)
  runner.data = {'step': 'stock_full'}
  values = iter([{'high': 215., 'low': 107.}] * 2)
  monkeypatch.setattr(runner, 'hold', lambda *args, **more: next(values))
  monkeypatch.setattr(runner, 'release', lambda *args: setattr(runner, 'deepest', 57))
  assert runner.full({'high': 48., 'low': 24.}, 165.)['high'] == 215.


def test_a_position_needs_the_pedals_word_all_the_time(monkeypatch):
  car, runner = make(monkeypatch)
  monkeypatch.setattr(cal, 'THIN_S', .03)
  frames, last = car._frames, [0.]
  def thin(seconds):
    found = []
    for frame in frames(seconds):
      if frame[1] == pedal_flash.SENSOR and runner.data.get('step') == 'check_full':
        if frame[0] - last[0] < .05:
          continue
        last[0] = frame[0]
      found.append(frame)
    return found
  monkeypatch.setattr(car, '_frames', thin)
  runner.act('start')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('check_full', 'lost', True)


@pytest.mark.parametrize('when', ['measure', 'check_half'])
def test_another_pedal_while_the_dongle_is_away(monkeypatch, when):
  """Right after the measuring firmware, and right before it is called done."""
  monkeypatch.setattr(cal, 'CONNECT_S', 20.)
  car, runner = make(monkeypatch)
  link, back = car.connect, []

  def away():
    car.plugged = car.dongle = False
    back.append(time.monotonic() + cal.GAP_S + 1.)

  scanner, judge = runner.scanner, pedal_cal.judge
  def connected():
    if when == 'measure' and not back and car.flashed == ['measure']:
      away()
      runner.link = None
    return scanner()
  def judged(*args):
    away()
    runner.link = None
    return judge(*args)
  monkeypatch.setattr(runner, 'scanner', connected)
  if when == 'check_half':
    monkeypatch.setattr(pedal_cal, 'judge', judged)

  def swap(view):
    if back and time.monotonic() > back[0] and not car.dongle:
      car.tables = [[min(4095, 50 * knot) for knot in range(pedal_cal.KNOTS)]] * 2
      car.plugged = car.dongle = True

  runner.act('start')
  view, _ = go(car, runner, change=swap)
  assert link and view['error']['code'] == ('lost' if when == 'measure' else 'replug') and view['touched'], view
  assert view['error'].get('again') == ('measure' if when == 'measure' else None)
  assert car.flashed == (['measure'] if when == 'measure' else ['measure', 'fitted'])


@pytest.mark.parametrize('stage, code', [('stock_', 'curve'), ('check_', 'curve')])
def test_a_second_sensor_that_jumps_does_not_average_out(monkeypatch, stage, code):
  car, runner = make(monkeypatch)
  read, shifts = car.ecm, itertools.cycle((10, -10))
  def jumping():
    high, low = read()
    return high, low + (next(shifts) if runner.data['step'].startswith(stage) else 0)
  monkeypatch.setattr(car, 'ecm', jumping)
  runner.act('start')
  view, _ = go(car, runner)
  assert view['step'].startswith(stage) and view['error']['code'] == code


def test_a_single_jump_of_the_second_sensor_shows_too(monkeypatch):
  car, runner = make(monkeypatch)
  read, jumps = car.ecm, iter([9])
  def jumping():
    high, low = read()
    return high, low + (next(jumps, 0) if runner.data['step'] == 'check_full' and runner.show.get('progress') else 0)
  monkeypatch.setattr(car, 'ecm', jumping)
  runner.act('start')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code']) == ('check_half', 'mismatch') and 'jump' in view['error']['detail']


@pytest.mark.parametrize('shift', [0.6, 0.12])
def test_sensors_that_do_not_run_through_zero_are_not_gms(monkeypatch, shift):
  car, runner = make(monkeypatch)
  read = car.sensors
  monkeypatch.setattr(car, 'sensors', lambda: (read()[0], read()[1] + shift))
  runner.act('start')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], car.flashed) == ('stock_half', 'stock', [])


@pytest.mark.parametrize('step, plugged', [('stock_rest', True), ('stock_half', True), ('raw_rest', False)])
def test_every_measuring_looks_at_the_plugs_again(monkeypatch, step, plugged):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, step)
  runner.stop()
  RUNNING.append(cal.Calibration(car, car.connect, lambda: car.power))
  assert RUNNING[-1].act('again') == ''
  view, _ = go(car, RUNNING[-1], 'off_pedal' if plugged else 'fitted', change=lambda view: setattr(car, 'plugged', plugged))
  assert view['error']['code'] == ('pedal_there' if plugged else 'pedal_absent')


def test_a_pedal_that_comes_back_while_the_stock_one_is_measured_shows(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: view['step'] == 'stock_full' and setattr(car, 'plugged', True))
  assert (view['step'], view['error']['code']) == ('stock_full', 'pedal_there')


@pytest.mark.parametrize('step', ['stock_rest', 'raw_rest', 'check_rest', 'codes'])
def test_another_car_ends_it(monkeypatch, step):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, step)
  runner = later(car, runner, step)
  flashed, cleared, car.vin = list(car.flashed), car.cleared, b'LAZA0000K9999999'
  runner.act('again')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], car.flashed, car.cleared) == (step if step != 'raw_rest' else 'measure', 'car', flashed, cleared)


def test_a_car_with_a_verified_firmware_can_be_calibrated_too(monkeypatch):
  car, runner = make(monkeypatch, vin=b'GNEV0000N0000000', gain=1.)
  assert pedal_flash.image_for({0x514: (0, car.vin[:8]), 0x4e1: (0, car.vin[8:])})[1] == 'traverse-2022'
  runner.act('start')
  view, _ = go(car, runner, 'measure')
  assert view['back'] == 'verified'
  view, _ = go(car, runner)
  assert (view['step'], view['touched'], car.flashed) == ('done', False, ['measure', 'fitted'])
  record = pedal_flash.read(pedal_flash.RECORD)
  assert record['checked'] and [value['name'] for value in pedal_flash.kept(record['car'])] == [record['kept']]
  pedal_flash.write(pedal_flash.RECORD, {'image': 'traverse-2022', 'state': 'done', 'car': record['car']})      # and back to that one
  assert not runner.view()['touched']


def finished(monkeypatch, **options):
  car, runner = make(monkeypatch, **options)
  assert runner.act('start') == '' and go(car, runner)[0]['step'] == 'done'
  car.flashed.clear()
  return car, runner, pedal_flash.kept()[0]


@pytest.mark.parametrize('off', ('stronger', 'loose', 'low', 'shorted'))
@pytest.mark.parametrize('ends', (True, False))
def test_what_begins_after_the_last_press_is_still_seen(monkeypatch, off, ends):
  """The newest one or two frames say so, and it is not called done before they are right for a while."""
  car, runner, made = finished(monkeypatch)
  codes, wrong = pedal_sim.Dongle.codes, []
  def read(dongle):
    if runner.data['step'] == 'check_half':
      wrong.append(time.monotonic())
    return codes(dongle)
  monkeypatch.setattr(pedal_sim.Dongle, 'codes', read)
  def change(pair, left):
    if not wrong or ends and time.monotonic() > wrong[0] + .15 or left > (4 if off in ('low', 'shorted') else 1):
      return pair
    if off == 'shorted':                        # one frame in five
      return pair if left % 5 else [3350 if value == min(pair) else value for value in pair]
    return [25, 57] if off == 'loose' else [round(value * (1.12 if off == 'stronger' or value == min(pair) else 1)) for value in pair]
  alter(car, change)
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner)
  if ends and not view['error']:
    assert view['step'] == 'done' and not view['touched']
    return
  assert view['step'] == 'check_half' and view['error']['code'] in ('rest', 'pedal_absent', 'pedal_loose', 'unsteady') and view['touched']
  assert not (pedal_flash.read(pedal_flash.RECORD) or {}).get('checked')
  wrong.clear()
  monkeypatch.setattr(pedal_sim.Dongle, 'codes', codes)
  assert runner.act('again') == ''
  view, _ = go(car, runner)
  if view['error'] and off == 'loose':          # it was off the accelerator: only the driver knows whether it is the same one
    assert view['error']['code'] == 'replug' and runner.act('yes') == ''
    view, _ = go(car, runner)
  assert view['step'] == 'done' and car.flashed == ['fitted']


@pytest.mark.parametrize('place', ('check_full', 'check_half', 'codes', 'fresh'))
@pytest.mark.parametrize('off, code', [('low', 'unsteady'), ('high', 'unsteady'), ('shorted', 'unsteady'), ('both', 'unsteady'), ('loose', 'pedal_loose')])
def test_one_frame_without_an_output_is_enough(monkeypatch, place, off, code):
  """Wherever the foot is, and whatever the dongle was told: it did not see any of this."""
  car, runner, made = finished(monkeypatch)
  at, wrong = set(), []
  codes, fresh = pedal_sim.Dongle.codes, runner.fresh
  def during(name, ask, *args):
    at.add(name)
    try:
      return ask(*args)
    finally:
      at.discard(name)
  def read(dongle):
    time.sleep(.05)
    return codes(dongle)
  monkeypatch.setattr(pedal_sim.Dongle, 'codes', lambda dongle: during('codes', read, dongle))
  monkeypatch.setattr(runner, 'fresh', lambda: during('fresh', fresh))
  rest = max(made['fit']['rest'], 1)
  def change(pair, left):
    step, low, high = runner.data['step'], min(pair), max(pair)
    if place.startswith('check'):
      there = step == place and high > 1.6 * rest
    else:
      there = step == 'check_half' and place in at and left > (5 if place == 'fresh' else -1)
    if wrong or not there:
      return pair
    wrong.append(pair)
    return {'low': [0 if value == low else value for value in pair], 'high': [0 if value == high else value for value in pair],
            'shorted': [3350 if value == low else value for value in pair], 'both': [round(.6 * value) for value in pair], 'loose': [25, 57]}[off]
  alter(car, change)
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner)
  assert (view['step'], (view['error'] or {}).get('code'), len(wrong)) == (place if place.startswith('check') else 'check_half', code, 1)
  assert view['touched'] and not (pedal_flash.read(pedal_flash.RECORD) or {}).get('checked')
  assert runner.act('again') == ''
  view, seen = go(car, runner)
  if off == 'loose':
    assert view['error']['code'] == 'replug' and runner.act('yes') == ''
    view, seen = go(car, runner)
  assert view['step'] == 'done' and seen[0] == 'check_rest' and car.flashed == ['fitted']


@pytest.mark.parametrize('step', ('check_rest', 'check_full'))
@pytest.mark.parametrize('frames', (3, 6, 12))
def test_outputs_that_both_sink_below_rest_and_come_back(monkeypatch, step, frames):
  """However long: no foot does that."""
  car, runner, made = finished(monkeypatch)
  count = [0]
  def change(pair, left):
    count[0] += runner.data['step'] == step and 'check' in runner.data and max(pair) < 1.1 * made['fit']['rest']
    return [round(.7 * value) for value in pair] if 0 < count[0] <= frames else pair
  alter(car, change)
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner)
  assert (view['error']['code'], view['touched']) == ('unsteady', True) and view['step'] in (step, 'check_full')


def test_a_foot_on_it_at_rest_is_no_broken_pedal(monkeypatch):
  car, runner, made = finished(monkeypatch)
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner, change=lambda view: setattr(car, 'target', max(car.target, .08)) if view['step'] == 'check_rest' else None)
  assert view['step'] == 'check_full' and view['error']['code'] in ('rest', 'travel')


def test_a_worker_that_stops_does_not_take_the_next_button_along(monkeypatch):
  car, runner, made = finished(monkeypatch)
  monkeypatch.setattr(pedal_sim.Dongle, 'codes', lambda dongle: ['P2138'] if runner.data['step'] == 'check_half' else [])
  assert runner.act('restore', kept=made['name']) == ''
  assert go(car, runner)[0]['error']['code'] == 'codes_back'
  thread, frames, close = runner.thread, car.frames, runner.hang_up
  def gone(seconds):
    raise OSError('gone')
  def slowly():
    time.sleep(.3)
    close()
  monkeypatch.setattr(threading, 'excepthook', lambda info: None)
  monkeypatch.setattr(runner, 'hang_up', slowly)
  car.frames = gone
  for _ in range(1000):
    if runner.thread is not thread or not thread.is_alive():
      break
    time.sleep(.005)
  car.frames = frames
  monkeypatch.setattr(pedal_sim.Dongle, 'codes', lambda dongle: [])
  assert runner.act('again') == ''
  assert go(car, runner)[0]['step'] == 'done'


@pytest.mark.parametrize('after', range(4))
def test_a_sensor_that_is_off_before_frames_are_missing(monkeypatch, after):
  car, runner, made = finished(monkeypatch)
  said, frames = [], car._frames
  def some(seconds):
    found = []
    for frame in frames(seconds):
      if frame[1] == 0x201 and runner.data['step'] == 'check_rest' and runner.data.get('check') == {}:
        said.append(frame[0])
        if len(said) == 1:
          frame = (*frame[:2], struct.pack('>HH', *sorted((3350, max(struct.unpack('>HH', frame[2][:4]))), reverse=not car.high_first)) + b'\0\0', 0)
        elif len(said) > 1 + after and frame[0] < said[0] + .15:
          continue
      found.append(frame)
    return found
  car._frames = some
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('check_rest', 'unsteady', True)


def test_a_button_while_the_pedal_is_looked_at_does_not_stop_the_worker(monkeypatch):
  car, runner, made = finished(monkeypatch)
  assert runner.act('restore', kept=made['name']) == ''
  go(car, runner, 'check_half')
  for old, new in ((runner.data, {'step': 'intro'}), ({'step': 'intro'}, runner.data)):
    class Swapped(dict):
      then = new
      def get(self, name, other=None):
        runner.data = self.then          # as soon as anybody asks where it is
        return super().get(name, other)
    runner.data = Swapped(old)
    runner.look([(time.monotonic(), 0x201, struct.pack('>HH', 300, 600) + b'\0\0', 0)])


def test_what_was_made_before_can_be_put_back(monkeypatch):
  car, runner, made = finished(monkeypatch)
  was, tables = pedal_cal.session(), [list(table) for table in car.tables]
  car.tables = [[min(4095, 80 * knot) for knot in range(pedal_cal.KNOTS)]] * 2      # some other firmware
  pedal_flash.write(pedal_flash.RECORD, {'image': 'measure', 'state': 'done', 'car': made['car']})
  assert runner.act('restore', kept='nothing') == 'backup' and runner.view()['step'] == 'done'
  assert runner.act('restore', kept=made['name']) == ''
  view = runner.view()
  assert (view['step'], view['index'], view['total'], view['confirm'], view['restore']) == ('power_pedal', 1, 6, True, made['at'])
  view, seen = go(car, runner)
  assert seen == [*cal.RESTORE, 'done'] and car.flashed == ['fitted'] and not view['touched'], view
  assert [list(table) for table in car.tables] == tables and pedal_cal.session()['fit'] == made['fit'] == {**was['fit'], 'rest': max(was['check']['rest']['x'])}
  record = pedal_flash.read(pedal_flash.RECORD)
  assert record['checked'] and record['kept'] == made['name'] and [value['name'] for value in pedal_flash.kept()] == [made['name']]


def test_put_back_onto_another_pedal_it_is_found_out(monkeypatch):
  car, runner, made = finished(monkeypatch)
  car.gain *= 1.15
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner)
  assert view['error']['again'] == 'measure' and view['touched'] and not pedal_flash.read(pedal_flash.RECORD).get('checked'), view
  assert runner.act('again') == ''      # it is measured: the stock pedal is known
  view = runner.view()
  assert (view['step'], view['index'], view['total'], view['restore']) == ('measure', 12, 20, None)
  view, _ = go(car, runner)
  assert view['error']['code'] == 'new_pedal' and view['touched']
  assert runner.act('again') == ''
  view, _ = go(car, runner)
  assert view['step'] == 'done' and not view['touched'] and car.flashed == ['fitted', 'measure', 'fitted'], view
  assert len(pedal_flash.kept()) == 2


def test_it_is_put_back_only_in_its_own_car(monkeypatch):
  car, runner, made = finished(monkeypatch)
  car.vin = b'LAZA0000K9999999'
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner)
  assert view['error']['code'] == 'car' and not car.flashed


def test_a_flash_that_broke_off_while_putting_back_is_done_again(monkeypatch):
  car, runner, made = finished(monkeypatch)
  assert runner.act('restore', kept=made['name']) == ''
  car.flash_error = 'interrupted'
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('fitted', 'interrupted', True)
  car.flash_error, car.silent = None, True      # only its bootloader is left
  runner = later(car, runner, 'fitted')
  assert runner.view()['restore'] and runner.act('again') == ''
  assert runner.view()['step'] == 'power_pedal' and runner.act('next') == 'step'      # what it erases is said next to its own button
  view, _ = go(car, runner)
  assert view['step'] == 'done' and car.flashed == ['fitted'] and not view['touched'], view


@pytest.mark.parametrize('restore', (False, True))
def test_the_verified_one_flashed_in_between_is_not_taken_for_the_fitted_one(monkeypatch, restore):
  if restore:
    car, runner, made = finished(monkeypatch, vin=b'GNEV0000N0000000', gain=1.)
    assert runner.act('restore', kept=made['name']) == ''
  else:
    car, runner = make(monkeypatch, vin=b'GNEV0000N0000000', gain=1.)
    assert runner.act('start') == ''
  go(car, runner, 'check_full')
  runner = later(car, runner, 'check_full')
  kept, verified = pedal_flash.kept(), {'image': 'traverse-2022', 'state': 'done', 'car': pedal_cal.session()['car']}
  pedal_flash.write(pedal_flash.RECORD, verified)      # it gives the same voltages, so the presses alone would pass
  car.flashed.clear()
  assert runner.act('again') == ''
  view, _ = go(car, runner)
  asks = 'power_pedal' if restore else 'measure'
  assert (view['error']['code'], view['error']['again'], view['touched']) == ('replaced', asks, False)
  assert pedal_flash.read(pedal_flash.RECORD) == verified and pedal_flash.kept() == kept
  assert runner.act('again') == '' and (runner.view()['step'], runner.view()['busy']) == (asks, False) and not car.flashed
  assert runner.act('next') == 'step' and go(car, runner)[0]['step'] == 'done'
  assert car.flashed == (['fitted'] if restore else ['measure', 'fitted']) and pedal_flash.read(pedal_flash.RECORD)['kept']


@pytest.mark.parametrize('depth', (.89, 1.))
def test_a_pedal_that_makes_more_of_the_same_is_found_out_however_deep_it_is_pressed(monkeypatch, depth):
  """What comes in is as on the pedal it was made for, what goes out is not. (Codex)"""
  car, runner, made = finished(monkeypatch, vin=b'GNEV0000N0000000', gain=1.)
  car.out, car.shift = 1.12, (.01 - 6 / 51, -.012 - 3 / 51)
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner, change=lambda view: setattr(car, 'target', depth) if view['step'] == 'check_full' and view.get('phase') == 'hold' else None)
  assert view['error']['code'] in ('mismatch', 'travel') and view['touched'] and not pedal_flash.read(pedal_flash.RECORD).get('checked'), view


def test_a_kept_one_that_is_not_as_it_was_written_is_not_put_back(monkeypatch):
  car, runner, made = finished(monkeypatch)
  path = pedal_flash.KEPT / f"{made['name']}.json"
  for spoil in (lambda value: value['fit'].update(top=value['fit']['top'] + 1000), lambda value: value['fit']['tables'][0].__setitem__(35, 5),
                lambda value: value['stock']['full'].update(high=200.), lambda value: value.pop('at'), lambda value: value.pop('fit'),
                lambda value: value.update(name='0' * 16), lambda value: value.update(low_first=not value['low_first'])):
    value = json.loads(json.dumps(made))
    spoil(value)
    pedal_flash.write(path, value)
    assert pedal_flash.kept() == [] and runner.view()['step'] == 'done' and runner.act('restore', kept=made['name']) == 'backup'
  path.write_text('{')
  assert pedal_flash.kept() == []
  pedal_flash.write(path, made)
  assert pedal_flash.kept() == [made]


@pytest.mark.parametrize('answer', ('yes', 'start'))
def test_whether_it_is_still_the_same_pedal_is_asked(monkeypatch, answer):
  """One that makes more of the same foot halfway, and as much at both ends, looks like a foot that is not quite halfway. (Codex)"""
  car, runner, made = finished(monkeypatch, vin=b'GNEV0000N0000000', gain=1.)
  assert runner.act('restore', kept=made['name']) == ''
  go(car, runner, 'check_full')
  runner = later(car, runner, 'check_full')
  car.flashed.clear()
  assert runner.act('again') == ''
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('check_rest', 'replug', True)
  assert runner.act('again') == runner.act('next') == 'step'      # those are for other pages
  assert runner.act(answer) == ''
  if answer == 'yes':
    assert go(car, runner)[0]['step'] == 'done' and not car.flashed and not runner.view()['touched']
  else:
    assert (runner.view()['step'], runner.view()['total'], runner.view()['touched']) == ('power', 20, True)


def test_nothing_is_asked_when_the_pedal_was_on_all_the_time(monkeypatch):
  """Clearing the codes takes longer than a pedal may be silent."""
  car, runner = make(monkeypatch)
  codes = pedal_sim.Dongle.codes
  assert runner.act('start') == '' and go(car, runner, 'fitted')[0]['step'] == 'fitted'
  monkeypatch.setattr(cal, 'SETTLE_S', .9)
  monkeypatch.setattr(pedal_sim.Dongle, 'codes', lambda self: (time.sleep(.9), codes(self))[1])
  monkeypatch.setattr(cal, 'GAP_S', .6)
  view, _ = go(car, runner, 'check_full')
  assert view['step'] == 'check_full' and car.cleared == 1, view


def test_the_answer_counts_once(monkeypatch):
  car, runner = make(monkeypatch)
  assert runner.act('start') == ''
  go(car, runner, 'check_full')
  runner = later(car, runner, 'check_full')
  for _ in range(2):
    assert runner.act('again') == ''
    assert go(car, runner)[0]['error']['code'] == 'replug'
    assert runner.act('yes') == ''
    assert go(car, runner, 'check_full')[0]['step'] == 'check_full'
    assert runner.act('yes') in ('step', 'running')
    runner = later(car, runner, 'check_full')


@pytest.mark.parametrize('when', ('codes', 'yes'))
def test_every_gap_is_asked_about(monkeypatch, when):
  """One that began while the codes were read and ends in the next step, and one after the answer, while the dongle is slow. (Codex)"""
  car, runner = make(monkeypatch)
  assert runner.act('start') == '' and go(car, runner, 'fitted' if when == 'codes' else 'check_full')[0]['step']
  codes, connect = pedal_sim.Dongle.codes, car.connect
  def gap(seconds):
    car.silent = True
    threading.Timer(seconds, setattr, (car, 'silent', False)).start()
  if when == 'codes':
    def late(self):
      found = codes(self)
      if car.cleared and not car.silent:
        gap(.9)
        time.sleep(.45)
      return found
    monkeypatch.setattr(pedal_sim.Dongle, 'codes', late)
  else:
    runner = later(car, runner, 'check_full')
    assert runner.act('again') == '' and go(car, runner)[0]['error']['code'] == 'replug'
    runner.hang_up()
    def slow():
      gap(.9)
      time.sleep(1.1)
      return connect()
    runner.open_link = slow
    assert runner.act('yes') == ''
  for name, value in {'GAP_S': .6, 'CONNECT_S': 5., 'SILENT_S': 2.}.items():
    monkeypatch.setattr(cal, name, value)
  view, _ = go(car, runner)
  assert (view['error']['code'], view['touched']) == ('replug', True), view


@pytest.mark.parametrize('key', ('measure', 'fitted'))
@pytest.mark.parametrize('missing', ('pedal', 'all', 'late', 'very late', 'before', 'said late'))
def test_a_pedal_that_is_gone_right_after_its_flash_is_noticed(monkeypatch, key, missing):
  """Before the car said again which one it is: only the pedal is silent, it spoke and then nothing does, or the car itself comes late."""
  car, runner = make(monkeypatch)
  frames, report, gap = car._frames, pedal_flash.report, []
  def said(stage, *args, **more):
    if stage == 'done' and more['image'] == key and missing in ('before', 'said late'):   # it was off before the flasher said so
      gap.append(0)
      more['heard'] = 0. if missing == 'before' else more['heard'] - .8
    report(stage, *args, **more)
  monkeypatch.setattr(pedal_flash, 'report', said)
  def interrupted(seconds):
    batch = frames(seconds)
    if car.flashed[-1:] != [key] or runner.show.get('phase') != 'back' or missing in ('before', 'said late'):
      return batch
    if missing in ('late', 'very late'):
      gap.append(pedal.job()['updated'])
      return [frame for frame in batch if frame[0] - gap[0] > (.8 if missing == 'very late' or frame[1] == pedal_flash.SENSOR else .4)]
    if not gap:
      gap.append(time.monotonic())
      return [frame for frame in batch if frame[1] not in (pedal_flash.VIN if missing == 'all' else (pedal_flash.SENSOR,))]
    if time.monotonic() - gap[0] < .8:
      return [] if missing == 'all' else [frame for frame in batch if frame[1] != pedal_flash.SENSOR]
    return batch
  monkeypatch.setattr(car, '_frames', interrupted)
  monkeypatch.setattr(cal, 'GAP_S', .6)
  assert runner.act('start') == ''
  view, _ = go(car, runner)
  assert gap and (view['error']['code'], view['touched']) == ('lost' if key == 'measure' else 'replug', True), view


@pytest.mark.parametrize('fails', (False, True))
def test_a_pedal_that_goes_while_the_answer_is_saved_is_noticed(monkeypatch, fails):
  car, runner = make(monkeypatch)
  assert runner.act('start') == '' and go(car, runner, 'check_full')[0]['step'] == 'check_full'
  runner = later(car, runner, 'check_full')
  assert runner.act('again') == '' and go(car, runner)[0]['error']['code'] == 'replug'
  save, saved = runner.save, []
  def slow():
    if not saved:
      saved.append(1)
      car.silent = True
      time.sleep(.8)
      car.silent = False
      if fails:
        raise OSError(28, 'full')
    save()
  monkeypatch.setattr(runner, 'save', slow)
  monkeypatch.setattr(cal, 'GAP_S', .6)
  before = runner.view()
  assert runner.act('yes', before['turn']) == ('storage' if fails else '')
  if fails:
    assert runner.view() == before and runner.same is None
  else:
    assert go(car, runner)[0]['error']['code'] == 'replug'


def test_a_calibration_from_before_the_output_was_noted_can_be_kept_and_put_back(monkeypatch):
  car, runner = make(monkeypatch)
  assert runner.act('start') == '' and go(car, runner, 'check_full')[0]['step'] == 'check_full'
  runner = later(car, runner, 'check_full')
  fit = runner.data['fit']
  del fit['out']
  assert runner.act('again') == '' and go(car, runner)[0]['error']['code'] == 'replug' and runner.act('yes') == ''
  assert go(car, runner)[0]['step'] == 'done'
  made = pedal_flash.kept()[0]
  assert made['fit']['out'] and made['fit']['tables'] == fit['tables']
  assert runner.act('restore', kept=made['name']) == '' and go(car, runner)[0]['step'] == 'done'
  pedal_flash.keep({**runner.data, 'fit': {'tables': fit['tables'], 'gain': 1}})      # without it nobody could compare it
  assert [value['name'] for value in pedal_flash.kept()] == [made['name']]


def test_what_was_compared_twice_is_kept_once(monkeypatch):
  car, runner = make(monkeypatch)
  assert runner.act('start') == ''
  save = runner.save
  def full():
    if runner.data['step'] == 'done':
      raise OSError(28, 'full')
    save()
  monkeypatch.setattr(runner, 'save', full)
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched'], len(pedal_flash.kept())) == ('check_half', 'storage', True, 1)
  monkeypatch.setattr(runner, 'save', save)
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done' and len(pedal_flash.kept()) == 1
  was, write = {**pedal_flash.read(pedal_flash.RECORD)}, pedal_flash.write
  del was['kept']
  write(pedal_flash.RECORD, was)
  rest = pedal_flash.kept()[0]['fit']['rest'] + 1
  runner.data['check']['rest']['x'] = [rest / 2, rest]   # another one
  pedal_flash.keep(runner.data)
  before = pedal_flash.kept()
  monkeypatch.setattr(pedal_flash.time, 'time', lambda: 5.)
  def no_record(path, *args, **more):
    if path == pedal_flash.RECORD:
      raise OSError(28, 'full')
    write(path, *args, **more)
  monkeypatch.setattr(pedal_flash, 'write', no_record)
  with pytest.raises(OSError):
    pedal_flash.compared(was, None, runner.data)
  assert len(before) == 2 and pedal_flash.kept() == before


def test_what_is_put_back_is_never_deleted_for_it(monkeypatch):
  car, runner, made = finished(monkeypatch)
  path = pedal_flash.KEPT / f"{made['name']}.json"
  content, was = path.read_bytes(), {'image': 'fitted', 'state': 'done', 'car': made['car']}
  pedal_flash.write(pedal_flash.RECORD, was)
  read_text = type(path).read_text
  with monkeypatch.context() as patch:       # nor is what cannot be read written over
    patch.setattr(type(path), 'read_text', lambda self: (_ for _ in ()).throw(OSError(5, 'broken')) if self == path else read_text(self))
    with pytest.raises(OSError):
      pedal_flash.compared(was, None, runner.data)
  assert path.read_bytes() == content
  monkeypatch.setattr(pedal_flash, 'kept', lambda car=None: [])      # it could not be read just then
  monkeypatch.setattr(pedal_flash, 'write', lambda *args, **more: (_ for _ in ()).throw(OSError(5, 'broken')))
  with pytest.raises(OSError):
    pedal_flash.compared(was, made['name'], runner.data)
  assert path.read_bytes() == content


def test_the_same_one_keeps_its_date(monkeypatch):
  car, runner, made = finished(monkeypatch)
  path = pedal_flash.KEPT / f"{made['name']}.json"
  content, read_text, reads = path.read_bytes(), type(path).read_text, []
  def once(self):
    if self == path:
      reads.append(1)
      if len(reads) > 1:
        raise OSError(5, 'broken')
    return read_text(self)
  monkeypatch.setattr(pedal_flash.time, 'time', lambda: 5.)
  session = {**runner.data, 'check': {**runner.data['check'], 'rest': {'x': [made['fit']['rest']]}}}
  with monkeypatch.context() as patch:
    patch.setattr(type(path), 'read_text', once)
    assert pedal_flash.keep(session) == (made['name'], False)
  assert path.read_bytes() == content
  for damaged in ('{', 'null', '[]'):   # but what is damaged is written again
    path.write_text(damaged)
    assert pedal_flash.keep(session) == (made['name'], False) and pedal_flash.kept()[0]['at'] == 5


def test_no_older_one_goes_before_the_new_one_is_done(monkeypatch):
  car, runner = make(monkeypatch)
  assert runner.act('start') == '' and go(car, runner, 'check_half')[0]['step'] == 'check_half'
  for number in range(pedal_flash.KEEP):
    pedal_flash.keep({**runner.data, 'fit': {**runner.data['fit'], 'gain': number}})
  old, save = {value['name'] for value in pedal_flash.kept()}, runner.save
  def full():
    if runner.data['step'] == 'done':
      raise OSError(28, 'full')
    save()
  monkeypatch.setattr(runner, 'save', full)
  assert go(car, runner)[0]['error']['code'] == 'storage' and old < {value['name'] for value in pedal_flash.kept()}
  monkeypatch.setattr(runner, 'save', save)
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done' and len(pedal_flash.kept()) == pedal_flash.KEEP
  names = [value['name'] for value in pedal_flash.kept()]
  monkeypatch.setattr(pedal_flash, 'RECORD', pedal_flash.RECORD.with_name('gone.json'))
  pedal_flash.prune(runner.data['car'], names[-1])
  assert [value['name'] for value in pedal_flash.kept()] == names


@pytest.mark.parametrize('what', ('session', 'request', 'both'))
def test_a_full_comma_is_not_called_a_lost_scanner(monkeypatch, what):
  car, runner = make(monkeypatch)
  assert runner.act('start') == '' and go(car, runner, 'measure')[0]['step'] == 'measure'
  save, asked = runner.save, []
  def full():
    if what == 'session' and runner.show.get('phase') == 'flash' or asked:
      raise OSError(28, 'full')
    save()
  def ask(_):
    if what == 'both':     # nor can it be noted that nothing was flashed
      asked.append(1)
    raise OSError(28, 'full')
  monkeypatch.setattr(runner, 'save', full)
  if what != 'session':
    monkeypatch.setattr(pedal_flash, 'ask', ask)
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched'], car.flashed) == ('measure', 'storage', False, []), view


def test_what_is_done_is_not_busy(monkeypatch):
  car, runner, made = finished(monkeypatch)
  assert runner.thread.is_alive() and not runner.view()['busy']


def test_what_is_put_back_is_read_from_where_it_was_kept(monkeypatch):
  car, runner, made = finished(monkeypatch)
  tables = [list(table) for table in car.tables]
  for step in ('power_pedal', 'check_full'):      # the session lies around until then
    assert runner.act('restore', kept=made['name']) == ''
    if step != 'power_pedal':
      go(car, runner, step)
    runner = later(car, runner, step)
    runner.data['fit']['tables'][0][30] += 20
    runner.data['stock']['full']['high'] -= 30.
    if step == 'check_full':
      assert runner.act('again') == '' and go(car, runner)[0]['error']['code'] == 'replug' and runner.act('yes') == ''
    assert go(car, runner)[0]['step'] == 'done' and [list(table) for table in car.tables] == tables
    assert runner.data['fit'] == made['fit'] and runner.data['stock'] == made['stock']
  assert runner.act('restore', kept=made['name']) == ''
  (pedal_flash.KEPT / f"{made['name']}.json").write_text('{')
  car.flashed.clear()
  assert go(car, runner)[0]['error']['code'] == 'backup' and not car.flashed and not runner.view()['touched']


def test_what_is_put_back_says_itself_for_which_car(monkeypatch):
  car, runner, made = finished(monkeypatch)
  assert runner.act('restore', kept=made['name']) == ''
  runner = later(car, runner, 'power_pedal')
  del runner.data['of']
  car.vin = b'LAZA0000K9999999'
  assert go(car, runner)[0]['error']['code'] == 'car' and not car.flashed


def test_what_is_not_finished_takes_no_place(monkeypatch):
  car, runner = make(monkeypatch, vin=b'GNEV0000N0000000', gain=1.)
  assert runner.act('start') == '' and go(car, runner, 'check_half')[0]['step'] == 'check_half'
  session = {**runner.data, 'fit': {**runner.data['fit']}}
  for number in range(pedal_flash.KEEP):
    pedal_flash.keep({**session, 'fit': {**session['fit'], 'gain': number}})
  before, judge = pedal_flash.kept(), pedal_cal.judge
  def judged(*args):
    pedal_flash.write(pedal_flash.RECORD, {'image': 'traverse-2022', 'state': 'unfinished', 'car': session['car']})
    return judge(*args)
  monkeypatch.setattr(pedal_cal, 'judge', judged)
  assert go(car, runner)[0]['error']['code'] == 'replaced' and pedal_flash.kept() == before
  was, write = pedal_flash.read(pedal_flash.RECORD), pedal_flash.write
  def full(path, *args, **kwargs):
    if path == pedal_flash.RECORD:
      raise OSError(28, 'full')
    write(path, *args, **kwargs)
  monkeypatch.setattr(pedal_flash, 'write', full)
  with pytest.raises(OSError):
    pedal_flash.compared(was, None, runner.data)
  assert pedal_flash.kept() == before


def test_a_foot_that_sways_halfway_only_tries_again(monkeypatch):
  car, runner = make(monkeypatch)
  judge, swayed = pedal_cal.judge, []
  def judged(stock, now, made):
    if not swayed:
      swayed.append(now)
      now = {**now, 'half': {**now['half'], 'x': [value + 40 for value in now['half']['x']]}}
    return judge(stock, now, made)
  monkeypatch.setattr(pedal_cal, 'judge', judged)
  assert runner.act('start') == ''
  view, _ = go(car, runner)
  assert (view['error']['code'], view['error']['again']) == ('mismatch', 'check_rest') and set(json.loads(view['error']['detail'])) <= {'half_high', 'half_low'}
  car.flashed.clear()
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done' and not car.flashed


def test_a_flash_that_was_asked_for_meanwhile_is_not_called_compared(monkeypatch):
  car, runner, made = finished(monkeypatch, vin=b'GNEV0000N0000000', gain=1.)
  judge, unfinished = pedal_cal.judge, {'image': 'traverse-2022', 'state': 'unfinished', 'car': made['car']}
  monkeypatch.setattr(pedal_cal, 'judge', lambda *args: (pedal_flash.write(pedal_flash.RECORD, unfinished), judge(*args))[1])
  assert runner.act('start') == '' and go(car, runner)[0]['error']['code'] == 'same'      # it fits: whether it is off is asked
  assert runner.act('again') == ''
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('check_half', 'replaced', True)
  assert pedal_flash.read(pedal_flash.RECORD) == unfinished
  was = {'image': 'fitted', 'state': 'done', 'car': made['car']}
  pedal_flash.write(pedal_flash.RECORD, was)
  pedal_flash.write(pedal_flash.REQUEST, {'id': 'x', 't': time.monotonic()})
  assert not pedal_flash.compared(was, 'x', made) and pedal_flash.read(pedal_flash.RECORD) == was      # asked for, not begun
  pedal_flash.REQUEST.unlink()
  assert pedal_flash.compared(was, 'x', made) and pedal_flash.read(pedal_flash.RECORD) == {**was, 'checked': True, 'kept': 'x'}


def test_what_could_not_be_kept_is_not_finished(monkeypatch):
  car, runner = make(monkeypatch)
  write = pedal_flash.write
  def full(path, *args, **kwargs):
    if path.parent == pedal_flash.KEPT:
      raise OSError(28, 'full')
    write(path, *args, **kwargs)
  monkeypatch.setattr(pedal_flash, 'write', full)
  assert runner.act('start') == ''
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('check_half', 'storage', True)
  assert not pedal_flash.read(pedal_flash.RECORD).get('checked')
  monkeypatch.setattr(pedal_flash, 'write', write)
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done' and len(pedal_flash.kept()) == 1


def test_what_could_not_be_saved_was_not_asked_for(monkeypatch):
  car, runner, made = finished(monkeypatch)
  def full():
    raise OSError(28, 'full')
  for action, step in (('restore', 'done'), ('start', 'power_pedal')):
    before = runner.view()
    with monkeypatch.context() as patch:
      patch.setattr(runner, 'save', full)
      assert runner.act(action, before['turn'], kept=made['name']) == 'storage'
    assert runner.view() == before and (before['step'], pedal_cal.session()['step']) == (step, step)
    assert runner.act('restore', before['turn'], kept=made['name']) == ''


def test_a_late_button_does_not_count_for_the_next_step(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, 'power_pedal')
  assert runner.act('next', view['turn']) == ''
  go(car, runner, 'measure')
  assert runner.act('next', view['turn']) == 'step' and runner.act('write', view['turn']) == 'step' and runner.act('next') == 'step'
  time.sleep(0.1)
  assert car.flashed == [] and not runner.view()['busy']
  # and no second time while it runs, or before it was noticed that it is done
  assert runner.act('write', runner.view()['turn']) == ''
  while runner.view()['step'] == 'measure':
    assert runner.act('again') in ('running', 'step') and runner.act('write') in ('running', 'step')
    time.sleep(0.002)
  assert go(car, runner)[0]['step'] == 'done' and car.flashed == ['measure', 'fitted']


def test_what_is_on_the_pedal_is_known_after_a_restart(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'measure')
  assert not runner.view()['touched']
  runner.stop()
  car.write('measure', pedal_flash.load('measure'))            # pandad goes on without the server
  again = cal.Calibration(car, car.connect, lambda: car.power)
  assert again.view()['touched']
  assert again.act('start') == '' and again.view()['touched']  # and a new start does not change it
  again.stop()
  assert pedal_flash.unfit(pedal_cal.session(), None)


def test_codes_are_cleared_only_in_park_and_only_the_ones_that_were_shown(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'codes')
  runner = later(car, runner, 'codes')
  car.cleared = 0
  car.gear, car.codes = 2, ['P0420', 'P2122']
  runner.act('again')
  assert go(car, runner)[0]['error']['code'] == 'drive' and not car.cleared
  car.gear = 1
  runner.act('again')
  assert go(car, runner)[0]['error']['code'] == 'codes_other' and not car.cleared
  monkeypatch.setattr(pedal_sim.Dongle, 'clear', lambda self: False)
  assert runner.act('clear') == ''
  assert go(car, runner)[0]['error']['code'] == 'codes_clear'
  car.codes = ['P0123', 'P2122']
  assert runner.act('clear') == 'step' and runner.act('again') == ''
  view, _ = go(car, runner)
  assert (view['error']['code'], view['codes'], car.cleared) == ('codes_other', ['P0123', 'P2122'], 0)


def test_the_dongle_goes_back_when_it_is_done_or_nobody_comes(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner)
  for _ in range(20):                         # the page stays open
    runner.view()
    time.sleep(0.02)
  with cal.oc.dongle_lock(cal.oc.ADDRESS_PATH, exclusive=False):
    assert not runner.link and not cal.oc.lent(cal.oc.LENT_PATH)
  monkeypatch.setitem(cal.DONGLE_S, False, 0.1)
  car.engine = True
  runner.act('start')
  runner.act('next')
  assert go(car, runner)[0]['error']['code'] == 'engine'
  end = time.monotonic() + 2.5
  while time.monotonic() < end and cal.oc.lent(cal.oc.LENT_PATH):
    runner.view()
    time.sleep(0.05)
  assert not runner.link and not cal.oc.lent(cal.oc.LENT_PATH)


# ***** what a second review with this simulator found *****

def over(car, places=(0., .25, .5, .75, .9, 1.)):
  """How much more the car sees than from its own accelerator, at each place of the foot."""
  found = {}
  for foot in places:
    car.foot = car.target = foot
    seen = [car.ecm()[0] for _ in range(60)]
    found[foot] = sum(seen) / len(seen) - car.sensors()[0] / pedal_sim.LSB
  return found


@pytest.mark.parametrize('rested, always, depth, zero', [
  (.06, False, .82, -12.), (.06, True, .82, -12.), (.025, False, 1., -12.), (.025, True, 1., -12.), (.02, True, .88, -12.),
  (0., False, .91, -24.), (0., False, .95, -20.), (0., False, .97, 0.)])
def test_wrong_feet_never_add_up_to_a_much_stronger_pedal(monkeypatch, rested, always, depth, zero):
  car, runner = make(monkeypatch)
  car.zero = zero
  runner.act('start')
  def foot(view):
    car.rested = rested if view['step'].startswith('stock_') or always and view['step'] == 'power_stock' else 0.
    if view['step'] in ('raw_full', 'check_full') and view.get('phase') == 'hold':
      car.target = depth
  view, _ = go(car, runner, change=foot)
  if (view['error'] or {}).get('code') == 'new_pedal':
    assert runner.act('again') == ''
    view, _ = go(car, runner, change=foot)
  if view['step'] == 'done':
    more = over(car)
    assert more[0.] < 3.5 and max(more.values()) < 9., more
  else:
    assert view['error']['code'] in ('rest', 'rest_high', 'travel', 'board')


def test_the_second_sensor_is_watched_while_the_pedal_moves(monkeypatch):
  car, runner = make(monkeypatch)
  read, spikes = car.ecm, iter([16])
  def jumping():
    high, low = read()
    return high, low + (next(spikes, 0) if runner.data['step'] == 'check_full' and 88 < high < 190 else 0)
  monkeypatch.setattr(car, 'ecm', jumping)
  runner.act('start')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['error']['again'], view['touched']) == ('check_half', 'mismatch', 'check_rest', True)
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done'      # only the check again


@pytest.mark.parametrize('steps', [('power',), ('power', 'power_pedal'), ()])
def test_a_foot_does_not_hide_a_pedal_in_between(monkeypatch, steps):
  car, runner = make(monkeypatch)
  car.tables, frames = [[min(4095, 53 * knot) for knot in range(pedal_cal.KNOTS)]] * 2, car._frames     # nearly like the stock one
  monkeypatch.setattr(car, '_frames', lambda seconds: [frame for frame in frames(seconds) if frame[1] != 0x201 or
                                                       not runner.data['step'].startswith(('power_stock', 'stock'))])
  def foot(view):
    car.plugged, car.rested = True, .03 if view['step'] in steps else 0.
  runner.act('start')
  view, _ = go(car, runner, change=foot)
  assert (view['step'], view['error']['code'], car.flashed) == ('stock_rest', 'same', [])
  assert runner.act('again') == '' and go(car, runner, 'measure', change=foot)[0]['step'] == 'measure'    # asked once


def test_a_pedal_on_the_harness_box_alone_is_not_flashed(monkeypatch):
  car, runner = make(monkeypatch, cable=True)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: view['step'] == 'power_pedal' and setattr(car, 'plugged', False))
  assert (view['step'], view['error']['code'], car.flashed) == ('power_pedal', 'pedal_loose', [])


def test_the_tables_go_only_onto_the_pedal_they_were_made_for(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: view['step'] == 'raw_half' and setattr(car, 'flash_error', 'refused'))
  assert (view['step'], view['error']['code'], view['touched']) == ('fitted', 'refused', True)
  car.flash_error, mine, car.tables = None, car.tables, [[min(4095, 80 * knot) for knot in range(pedal_cal.KNOTS)]] * 2     # another one
  assert runner.act('again') == '' and runner.view()['step'] == 'measure' and car.flashed == ['measure']      # any pedal is measured first
  car.tables = mine
  runner = later(car, runner, 'fitted')                       # nor does a new server know which one it is
  assert runner.act('again') == '' and runner.view()['step'] == 'measure'
  # Nobody can tell which pedal it is while only its bootloader runs: it is measured again too
  view, _ = go(car, runner, change=lambda view: view['step'] == 'raw_half' and setattr(car, 'flash_error', 'interrupted'))
  assert (view['step'], view['error']['code']) == ('fitted', 'interrupted')
  car.flash_error, car.silent = None, True
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done'
  assert car.flashed == ['measure'] * 3 + ['fitted']


def test_nothing_comes_between_the_check_and_done(monkeypatch):
  car, runner = make(monkeypatch)
  car.codes = ['P0420']
  runner.act('start')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code']) == ('codes', 'codes_other')
  car.foot = car.target = 0.
  car.tables = [[min(4095, 65 * knot) for knot in range(pedal_cal.KNOTS)]] * 2     # another pedal meanwhile
  assert runner.act('clear', view['turn']) == ''
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['touched']) == ('check_half', 'mismatch', True)


def test_codes_from_the_last_presses_are_not_done_either(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  view, _ = go(car, runner, change=lambda view: view['step'] == 'check_half' and setattr(car, 'codes', ['P2138']))
  assert (view['step'], view['error']['code'], view['error']['again'], view['touched']) == ('check_half', 'codes_back', 'codes', True)
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done'


@pytest.mark.parametrize('lost', ['pedal', 'can'])
def test_no_codes_are_cleared_without_a_last_look(monkeypatch, lost):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'fitted')
  read = pedal_sim.Dongle.codes
  def codes(self):
    if lost == 'pedal':
      car.plugged = False
    else:
      car.gear, car.engine = 2, True
      monkeypatch.setattr(car, '_frames', lambda seconds: time.sleep(seconds) or [])
    return read(self)
  monkeypatch.setattr(pedal_sim.Dongle, 'codes', codes)
  view, _ = go(car, runner)
  assert view['step'] == 'codes' and view['error']['code'] in ('pedal_absent', 'off') and not car.cleared and view['touched']


def test_a_last_look_takes_nothing_from_before_it(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'fitted')
  frames, waiting = car._frames, []
  def late(seconds):
    if seconds != cal.FRESH_S:
      waiting[:] = frames(seconds)
      return waiting
    car.gear = 2                       # from now on the car says nothing any more
    return waiting
  monkeypatch.setattr(car, '_frames', late)
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code']) == ('codes', 'off') and not car.cleared


def test_only_the_write_button_writes(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'measure')
  assert runner.act('again') == 'step' and runner.act('next') == 'step' and not runner.view()['busy'] and not car.flashed


def test_only_the_pedal_of_this_car_counts(monkeypatch):
  car, runner = make(monkeypatch)
  frames = car._frames
  def mixed(seconds):
    found = []
    for frame in frames(seconds):
      if frame[1] == 0x201:
        found.append((frame[0], 0x201, pedal_sim.struct.pack('>HH', 1000, 2200) + b'\0\0', 4))
      found.append(frame)
    return found
  runner.act('start')
  go(car, runner, 'measure')
  monkeypatch.setattr(car, '_frames', mixed)
  assert go(car, runner)[0]['step'] == 'done'
  assert runner.data['raw']['rest']['x'] == pytest.approx([200., 392.], abs=4.)


def test_the_warning_does_not_need_the_flashers_note(monkeypatch):
  car, runner = make(monkeypatch)
  write = pedal_flash.write
  monkeypatch.setattr(pedal_flash, 'write', lambda path, value, sync=False: path != pedal_flash.RECORD and write(path, value, sync))
  runner.act('start')
  go(car, runner, 'raw_half')
  assert pedal_flash.read(pedal_flash.RECORD) is None and runner.view()['touched']
  runner.stop()
  assert cal.Calibration(car, car.connect, lambda: True).view()['touched']


def test_a_pedal_left_in_another_car_is_not_forgotten(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'raw_rest')
  home, first = car.vin, pedal_cal.session()['car']
  car.vin = b'LAZA0000K1111111'
  runner.act('again')
  assert go(car, runner)[0]['error']['code'] == 'car' and runner.act('start') == '' and runner.view()['touched']
  assert go(car, runner, 'off')[0]['step'] == 'off' and not runner.view()['touched']
  assert go(car, runner)[0]['error']['code'] == 'same' and runner.act('again') == ''     # with the measuring firmware it is near
  view, _ = go(car, runner)
  session, record = pedal_cal.session(), pedal_flash.read(pedal_flash.RECORD)
  assert view['step'] == 'done' and not view['touched'] and session['left'] == [first]
  assert pedal_flash.unfit(session, record, first) and not pedal_flash.unfit(session, record, session['car'])
  car.vin = home
  runner.act('start')
  assert not runner.view()['touched']                # it does not know yet where it is
  go(car, runner, 'off')
  assert runner.view()['touched'] and pedal_cal.session()['left'] == []
  assert go(car, runner)[0]['error']['code'] == 'same' and runner.act('again') == ''     # it is well fitted by now
  assert go(car, runner)[0]['step'] == 'done' and not pedal_flash.unfit(pedal_cal.session(), pedal_flash.read(pedal_flash.RECORD), first)


def test_a_scanner_that_is_forgotten_meanwhile_is_let_go(monkeypatch):
  car, runner = make(monkeypatch)
  def forgotten():
    assert runner.lease
    raise cal.CalError('no_scanner')
  runner.open_link = forgotten
  runner.act('start')
  runner.act('next')
  assert go(car, runner)[0]['error']['code'] == 'no_scanner'
  with cal.oc.dongle_lock(cal.oc.ADDRESS_PATH, exclusive=False):
    assert not runner.lease


# ***** and a third one *****

@pytest.mark.parametrize('learned, depth, zero', [(54., .845, -12.), (54., .81, -24.), (49.1, .91, -26.), (47.94, .94, -28.)])
def test_the_most_is_never_let_go(monkeypatch, learned, depth, zero):
  car, runner = make(monkeypatch)
  car.zero = zero
  monkeypatch.setattr(car, 'sensors', lambda: (0.94 + 3.36 * max(car.foot, car.rested), 0.48 + 1.68 * max(car.foot, car.rested)))
  runner.act('start')
  def foot(view):
    wrong = view['step'].startswith('stock_') or learned > 50 and view['step'] == 'power_stock'
    car.rested = (learned / 51 - 0.94) / 3.36 if wrong else 0.
    if view['step'] in ('raw_full', 'check_full') and view.get('phase') == 'hold':
      car.target = depth
  view, _ = go(car, runner, change=foot)
  if (view['error'] or {}).get('code') == 'same':   # by chance as near: the driver says that it is off the car
    assert runner.act('again') == ''
    view, _ = go(car, runner, change=foot)
  if (view['error'] or {}).get('code') == 'new_pedal':
    assert runner.act('again') == ''
    view, _ = go(car, runner, change=foot)
  car.rested = 0.
  if view['step'] == 'done':
    more = over(car, (0., .25, .5, .75, .82, .85, .88, .9, .92, .94, .96, 1.))
    assert more[1.] < 4.5 and max(more.values()) < 16., more
  else:
    assert view['error']['code'] in ('rest', 'rest_high', 'travel', 'board')


def test_a_first_sensor_that_bends_is_noticed(monkeypatch):
  car, runner = make(monkeypatch)
  adc = car.adc
  monkeypatch.setattr(car, 'adc', lambda: (adc()[0], adc()[1] + 480 * car.foot * (1 - car.foot)))
  runner.act('start')
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['error']['again']) == ('raw_half', 'curve', 'raw_rest')


@pytest.mark.parametrize('bent', (None, .21, .25))
@pytest.mark.parametrize('wait, foot_s', ((0., .12), (.03, .12)))
def test_one_that_bends_since_is_noticed_however_fast_it_is_pressed(monkeypatch, bent, wait, foot_s):
  """Where it is held it fits, so only what is seen on the way tells. The dongle asks too seldom to say it of a fast press."""
  car, runner, made = finished(monkeypatch)
  adc, tracks = car.adc, pedal_sim.Dongle.tracks
  way = 3.3 * car.gain / pedal_sim.MILLIVOLT
  def other():
    low, high = adc()
    return low, high + (0.065 * way * math.cos(math.pi * (car.foot - bent) / .24) ** 2 if bent and abs(car.foot - bent) < .12 else 0.)
  monkeypatch.setattr(car, 'adc', other)
  monkeypatch.setattr(pedal_sim.Dongle, 'both', True, raising=False)
  monkeypatch.setattr(pedal_sim.Dongle, 'tracks', lambda self: (time.sleep(wait), tracks(self))[1])
  car.foot_s = foot_s
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner)
  if bent:
    assert (view['step'], view['error']['code'], view['error']['again'], view['touched']) == ('check_half', 'mismatch', 'measure', True)
    assert not pedal_flash.read(pedal_flash.RECORD).get('checked')
  else:
    assert view['step'] == 'done' and not view['touched']


def test_a_press_that_nobody_saw_is_asked_for_again(monkeypatch):
  car, runner, made = finished(monkeypatch)
  car.foot_s, car.jump = 1e-3, 1.
  assert runner.act('restore', kept=made['name']) == ''
  view, _ = go(car, runner)
  assert (view['step'], view['error']['code'], view['error']['again'], view['touched']) == ('check_half', 'slower', 'check_rest', True)
  car.foot_s, car.jump = .12, .03
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done'


def test_two_readings_of_one_answer_belong_together(monkeypatch):
  car, runner = make(monkeypatch)
  monkeypatch.setattr(pedal_sim.Dongle, 'both', True, raising=False)
  read, last, wrong = car.ecm, [(0, 0)], []
  def answer():
    time.sleep(.01)                    # the foot goes on in between
    high, low = now = read()
    if runner.data['step'] == 'check_full' and not wrong and 80 < high < 185 and high - last[0][0] >= 20:
      wrong.append(low)
      low = last[0][1]                 # what it was at the answer before
    last[0] = now
    return high, low
  monkeypatch.setattr(car, 'ecm', answer)
  runner.act('start')
  view, _ = go(car, runner)
  assert wrong and (view['step'], view['error']['code'], view['error']['again']) == ('check_half', 'mismatch', 'check_rest')


def test_a_pedal_that_stays_down_after_the_last_press_is_not_done(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  def stuck(view):
    if view['step'] == 'check_half' and car.foot > 0.49:
      car.rested = 0.1
  view, _ = go(car, runner, change=stuck)
  assert (view['step'], view['error']['code'], view['touched']) == ('check_half', 'rest', True)
  car.rested = 0.
  assert runner.act('again') == '' and runner.view()['step'] == 'check_rest' and go(car, runner)[0]['step'] == 'done'


def test_flashed_is_not_checked(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'check_rest')
  runner.stop()
  mark = pedal_cal.session()['car']
  assert pedal_flash.read(pedal_flash.RECORD) == {'image': 'fitted', 'state': 'done', 'car': mark}
  pedal_cal.SESSION.write_text('{')
  again = cal.Calibration(car, car.connect, lambda: car.power)
  RUNNING.append(again)
  assert again.view()['step'] == 'intro' and again.view()['touched']
  assert again.act('start') == '' and go(car, again)[0]['error']['code'] == 'same'      # it fits by now
  assert again.act('again') == '' and go(car, again)[0]['step'] == 'done' and not again.view()['touched']
  pedal_cal.SESSION.unlink()
  assert pedal_flash.read(pedal_flash.RECORD)['checked'] and not pedal_flash.unfit({}, pedal_flash.read(pedal_flash.RECORD), mark)


def test_a_car_that_fails_its_first_look_does_not_hide_another(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'check_rest')
  home, first, runner.data['step'] = car.vin, pedal_cal.session()['car'], 'check_rest'
  runner = later(car, runner, 'check_rest')
  car.vin, car.volts = b'LAZA0000K1111111', 11.
  runner.act('start')
  assert go(car, runner)[0]['error']['code'] == 'battery'
  assert runner.act('next') == '' and go(car, runner)[0]['error']['code'] == 'battery'
  assert pedal_cal.session()['left'] == [first] and not runner.view()['touched']
  car.vin = home
  monkeypatch.setattr(pedal.EYES, 'mark', first)      # the card sees which car this is
  assert runner.view()['touched']
  runner.act('start')
  assert pedal_cal.session()['touched'] is False and runner.view()['touched']      # the other one is not to blame


# ***** and a fourth one *****

@pytest.mark.parametrize('feet', [{'stock': .012}, {'power': .065, 'power_pedal': .065}, {'power_pedal': .03}, {}])
def test_a_pedal_left_in_between_is_asked_about_whenever_the_foot_was_on(monkeypatch, feet):
  car, runner = make(monkeypatch)
  car.tables, frames = [[min(4095, 53 * knot) for knot in range(pedal_cal.KNOTS)]] * 2, car._frames
  monkeypatch.setattr(car, '_frames', lambda seconds: [frame for frame in frames(seconds) if frame[1] != 0x201 or
                                                       not runner.data['step'].startswith(('power_stock', 'stock'))])
  def foot(view):
    car.plugged = True
    car.rested = feet.get(view['step'], feet.get('stock', 0.) if 'stock' in view['step'] else 0.)
  runner.act('start')
  view, _ = go(car, runner, change=foot)
  assert view['error']['code'] in ('same', 'same_back') and not car.flashed


def test_a_server_that_stops_right_after_the_flash_does_not_flash_twice(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'fitted')
  while car.flashed != ['measure', 'fitted']:
    time.sleep(0.002)
  before = {**pedal_cal.session(), 'step': 'fitted'}
  runner.stop()
  pedal_cal.SESSION.write_text(json.dumps(before))
  again = cal.Calibration(car, car.connect, lambda: car.power)
  RUNNING.append(again)
  assert again.view()['step'] == 'fitted' and again.act('again') == ''
  assert again.view()['step'] == 'measure' and not again.view()['busy']      # what is on it now is not for measuring
  assert go(car, again)[0]['step'] == 'done' and car.flashed == ['measure', 'fitted'] * 2


def test_a_verified_one_that_broke_off_does_not_end_the_warning(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'raw_rest')
  runner.stop()
  pedal_flash.write(pedal_flash.RECORD, {'image': 'traverse-2022', 'state': 'unfinished', 'car': pedal_cal.session()['car']})
  again = cal.Calibration(car, car.connect, lambda: car.power)
  RUNNING.append(again)
  assert again.view()['touched'] and again.act('again') == '' and again.view()['step'] == 'measure'


# ***** and a fifth one *****

def test_the_traverse_as_it_was_measured_gets_through(monkeypatch):
  """2026-12-13: 48 to 211 steps, 618.6 counts per volt, and an output that is 29 mV high."""
  car, runner = make(monkeypatch, vin=b'GNEV0000S0000000', gain=618.6 * pedal_sim.MILLIVOLT)
  car.zero, car.shift = .5, (.0293, -.0104)
  car.volts_at = lambda way: (.941 + 3.196 * way, .4969 * (.941 + 3.196 * way) + .0034)
  runner.act('start')
  view, _ = go(car, runner)
  assert view['step'] == 'done' and car.flashed == ['measure', 'fitted']
  more = over(car, (0., .25, .5, .75, 1.))
  assert max(map(abs, more.values())) < 2., more


@pytest.mark.parametrize('knot', [53, 59, 74])
def test_a_pedal_left_in_between_does_not_make_it_stronger(monkeypatch, knot):
  """Nothing gives it away: both looks before had a foot on it, and its cable was off when the stock pedal should have been there."""
  car, runner = make(monkeypatch)
  car.tables, frames = [[min(4095, knot * step) for step in range(pedal_cal.KNOTS)]] * 2, car._frames
  monkeypatch.setattr(car, '_frames', lambda seconds: [frame for frame in frames(seconds) if frame[1] != 0x201 or
                                                       not runner.data['step'].startswith(('power_stock', 'stock'))])
  def foot(view):
    car.plugged, car.rested = True, .085 if view['step'] in ('power', 'power_pedal') else 0.
  runner.act('start')
  view, _ = go(car, runner, change=foot)
  while (view['error'] or {}).get('code') in ('same', 'same_back'):
    assert runner.act('again' if view['step'] == 'stock_rest' else 'next') == ''
    view, _ = go(car, runner, change=foot)
  car.rested = 0.
  assert 'fitted' not in car.flashed or max(over(car, (0., .25, .5, .75, .9, 1.)).values()) < 7.


def test_another_pedal_during_a_break_is_measured_first(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'raw_full')
  car.engine = True
  assert go(car, runner)[0]['error']['code'] == 'engine'
  car.engine = False
  assert runner.same == 'raw'
  frames = car._frames
  monkeypatch.setattr(car, '_frames', lambda seconds: [frame for frame in frames(seconds) if frame[1] != 0x201])     # it comes off
  deadline = time.monotonic() + 5
  while runner.same and time.monotonic() < deadline:
    runner.view()
    time.sleep(0.02)
  monkeypatch.setattr(car, '_frames', frames)
  assert not runner.same and runner.act('again') == '' and runner.view()['step'] == 'measure'


def test_a_break_with_the_same_pedal_costs_no_flash(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'raw_full')
  car.engine = True
  assert go(car, runner)[0]['error']['code'] == 'engine'
  car.engine = False
  time.sleep(1.5)
  assert runner.act('again') == '' and go(car, runner)[0]['step'] == 'done' and car.flashed == ['measure', 'fitted']


@pytest.mark.parametrize('silent', (False, True))
def test_the_pedal_is_watched_while_the_dongle_is_away(monkeypatch, silent):
  monkeypatch.setattr(cal, 'CONNECT_S', 20.)
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'raw_half')
  frames, back = car._frames, time.monotonic() + cal.GAP_S + 1.
  car.dongle = False
  if silent:
    monkeypatch.setattr(car, '_frames', lambda seconds: [frame for frame in frames(seconds) if frame[1] != 0x201 or time.monotonic() > back])

  def wait(view):
    if time.monotonic() > back:
      car.dongle = True

  view, _ = go(car, runner, change=wait)
  if silent:
    assert view['error']['code'] == 'lost' and car.flashed == ['measure']
    assert runner.act('again') == '' and runner.view()['step'] == 'measure'
  else:
    assert view['step'] == 'done' and car.flashed == ['measure', 'fitted']


def test_a_pedal_that_was_silent_while_it_was_pressed_is_flashed_again_first(monkeypatch):
  car, runner = make(monkeypatch)
  runner.act('start')
  go(car, runner, 'raw_full')
  frames, start = car._frames, []

  def some(seconds):
    start.append(time.monotonic())
    return [frame for frame in frames(seconds) if frame[1] != 0x201 or time.monotonic() - start[0] > cal.GAP_S + .2]

  monkeypatch.setattr(car, '_frames', some)

  def wait(view):
    if start and time.monotonic() - start[0] < cal.GAP_S + .3:
      car.target = 0.

  view, _ = go(car, runner, change=wait)
  assert view['error']['code'] == 'lost' and car.flashed == ['measure']
  assert runner.act('again') == '' and runner.view()['step'] == 'measure'
  assert go(car, runner)[0]['step'] == 'done' and car.flashed == ['measure', 'measure', 'fitted']


def test_the_dongle_stays_lent_however_long_it_takes(monkeypatch):
  car, runner = make(monkeypatch)
  monkeypatch.setattr(cal.oc, 'LENT_S', 1.3)
  stops, connect = [], car.connect
  def slow():
    for _ in range(50):
      time.sleep(.05)
      stops.append(cal.oc.lent(cal.oc.LENT_PATH))
    return connect()
  runner.open_link = slow
  monkeypatch.setattr(cal, 'READ_S', .05)
  runner.act('start')
  go(car, runner, 'off')
  assert len(stops) == 50 and all(stops[1:]), stops


def test_given_up_it_is_not_for_driving_until_the_verified_one_is_back(monkeypatch):
  car, runner = make(monkeypatch, vin=b'GNEV0000N0000000', gain=1.)
  runner.act('start')
  view, _ = go(car, runner, 'raw_rest')
  assert view['touched']
  runner.stop()
  again = cal.Calibration(car, car.connect, lambda: car.power)
  RUNNING.append(again)
  owner = pedal_cal.session()['car']
  pedal_flash.write(pedal_flash.RECORD, {'image': 'traverse-2022', 'state': 'unfinished', 'car': owner})
  assert again.view()['touched']
  pedal_flash.write(pedal_flash.RECORD, {'image': 'traverse-2022', 'state': 'done', 'car': owner})
  assert not again.view()['touched']
