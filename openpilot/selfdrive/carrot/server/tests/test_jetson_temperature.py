import asyncio
import time

import pytest

from openpilot.selfdrive.carrot.server.services import jetson_temperature as J


@pytest.fixture(autouse=True)
def fresh(monkeypatch):
  for name, value in (('_value', None), ('_device', None), ('_read_at', -J.KEPT), ('_tried_at', -J.KEPT), ('_task', None)):
    monkeypatch.setattr(J, name, value)


def link(**more):
  return {'state': 'ready', 'fresh': True, 'active': False, 'protocol': 3,
          'health': {'label': 'jetSON', 'severity': 'unknown', 'temp_c': None, 'fresh': False, 'addresses': []}, **more}


def test_an_idle_jetson_keeps_its_temperature_from_the_first_answer_on(monkeypatch):
  reads = []
  monkeypatch.setattr(J, '_read', lambda: reads.append(1) or 49.4)

  async def run():
    first = link()
    await J.fill(first, wait=2.)
    assert first['health'] == {'label': 'jetSON', 'severity': 'ok', 'reason': '', 'temp_c': 49.4, 'age_s': 0., 'fresh': True, 'addresses': []}
    for _ in range(5):
      later = link()
      await J.fill(later)
      assert later['health']['temp_c'] == 49.4
  asyncio.run(run())
  assert len(reads) == 1  # one SSH login every 10 s at most


def test_one_failed_reading_does_not_blank_it(monkeypatch):
  now = [100.]
  monkeypatch.setattr(J.time, 'monotonic', lambda: now[0])
  answers = iter([49.4, ConnectionError(), ConnectionError(), ConnectionError()])

  def read():
    value = next(answers)
    if isinstance(value, Exception):
      raise value
    return value
  monkeypatch.setattr(J, '_read', read)

  async def run():
    seen = []
    for _ in range(4):
      value = link()
      await J.fill(value, wait=2.)
      if J._task is not None:
        await J._task
      seen.append(value['health']['temp_c'])
      now[0] += 11.
    return seen
  assert asyncio.run(run()) == [49.4, 49.4, 49.4, None]


def test_another_jetson_is_asked_anew(monkeypatch):
  answers = iter([97., ConnectionError()])

  def read():
    value = next(answers)
    if isinstance(value, Exception):
      raise value
    return value
  monkeypatch.setattr(J, '_read', read)

  async def run():
    seen = []
    for device in ('Orin NX', 'Orin Nano'):
      value = link(device=device)
      await J.fill(value, wait=2.)
      seen.append(value['health']['temp_c'])
    return seen
  assert asyncio.run(run()) == [97., None]


def test_a_late_answer_of_the_jetson_before_does_not_count(monkeypatch):
  import threading
  first, later = threading.Event(), []

  def read():
    later.append(1)
    if len(later) == 1:
      first.wait(5)
      return 97.
    return 41.
  monkeypatch.setattr(J, '_read', read)

  async def run():
    await J.fill(link(device='Orin NX'))
    old = J._task
    await asyncio.sleep(.05)
    value = link(device='Orin Nano')
    await J.fill(value, wait=2.)
    first.set()
    await old
    again = link(device='Orin Nano')
    await J.fill(again)
    return value['health']['temp_c'], again['health']['temp_c']
  assert asyncio.run(run()) == (41., 41.)


def test_nor_does_the_temperature_of_the_next_one_count_for_it(monkeypatch):
  import threading
  first, later = threading.Event(), []

  def read():
    later.append(1)
    if len(later) == 1:
      first.wait(5)
      return 97.
    return 41.
  monkeypatch.setattr(J, '_read', read)

  async def run():
    old, new = link(device='Orin NX'), link(device='Orin Nano')
    waiting = asyncio.create_task(J.fill(old, wait=2.))
    await asyncio.sleep(.05)
    await J.fill(new, wait=2.)
    first.set()
    await waiting
    return old['health']['temp_c'], new['health']['temp_c']
  assert asyncio.run(run()) == (None, 41.)


@pytest.mark.parametrize('value', [None, {}, link(state='waiting'), link(state='loading'), link(active=True), link(fresh=False), link(protocol=2),
                                   link(health=None), link(health={'label': 'MAC', 'severity': 'unknown', 'temp_c': None}),
                                   link(health={'label': 'jetSON', 'severity': 'ok', 'temp_c': 61.}),
                                   link(health={'label': 'jetSON', 'severity': 'error', 'temp_c': None})])
def test_nothing_else_is_asked(monkeypatch, value):
  monkeypatch.setattr(J, '_read', lambda: pytest.fail('asked'))
  before = repr(value)
  asyncio.run(J.fill(value, wait=1.))
  assert repr(value) == before and J._task is None


def test_a_slow_jetson_does_not_hold_the_page(monkeypatch):
  monkeypatch.setattr(J, '_read', lambda: time.sleep(.5) or 50.)

  async def run():
    value, start = link(), time.monotonic()
    await J.fill(value, wait=.1)
    assert value['health']['temp_c'] is None and time.monotonic() - start < .4
  asyncio.run(run())


def test_the_hottest_sensor_counts_and_broken_ones_do_not(monkeypatch):
  import sys
  import types
  usb = types.SimpleNamespace(management=types.SimpleNamespace(STATE='state'), connect=lambda state: ('host', ['ssh', state]))
  monkeypatch.setitem(sys.modules, 'v3_usb', usb)
  ran = []
  monkeypatch.setattr(J.subprocess, 'run', lambda command, **_: ran.append(command) or types.SimpleNamespace(stdout='49843\n-256000\n\n51375\n999999\n'))
  assert J._read() == 51.375 and ran == [['ssh', 'state', J.READ]]
