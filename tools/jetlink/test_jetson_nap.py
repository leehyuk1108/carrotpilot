"""A Jetson with permanent power sleeps while the car is parked. No USB, Jetson or live settings."""
import importlib.util
import itertools
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from types import SimpleNamespace as NS

import pytest

from openpilot.common import jetson_nap
from openpilot.selfdrive.modeld.jetlink import daemon, nap as link
from openpilot.system.manager import parked

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE / 'jetson_v3'))
import cluster_link


# ---- When it may sleep

@pytest.fixture
def car(tmp_path, monkeypatch):
  car = NS(now=1000., off=True, jobs=(), chosen=None, updating=lambda: False, step=None)
  for name in ('WAKE', 'ERRAND', 'DOOR', 'LOCK'):
    monkeypatch.setattr(jetson_nap, name, tmp_path / name)
  monkeypatch.setattr(jetson_nap.jetson_models, 'ignition_off', lambda: car.off)
  monkeypatch.setattr(jetson_nap, '_work', lambda: (car.jobs, car.chosen))
  monkeypatch.setattr(jetson_nap, '_progress', lambda: car.step)
  policy = car.policy = jetson_nap.Policy(lambda: car.now, lambda: car.updating())

  def awake_for(minutes=10, limit=8000, step=.5):
    start = car.now
    while car.now - start < limit:
      if not policy.awake(minutes):
        return car.now - start
      car.now += step
    return None
  car.awake_for = awake_for
  car.awake = lambda minutes=10: policy.awake(minutes)
  car.alone = lambda: policy.busy and not policy.driver  # as Nap.errand
  car.lock = lambda value: jetson_nap.LOCK.write_text(json.dumps({'locked': value}))
  car.door = lambda value: jetson_nap.DOOR.write_text(str(value))
  def press(path, number=[0]):  # noqa: B006
    number[0] += 1
    path.touch()
    os.utime(path, (number[0], number[0]))
  car.wake, car.call = lambda: press(jetson_nap.WAKE), lambda: press(jetson_nap.ERRAND)
  return car


def test_it_sleeps_some_minutes_after_the_ignition_went_off(car):
  car.off = False
  assert car.awake_for(limit=100) is None
  car.off = True
  assert car.awake_for() == pytest.approx(600, abs=1)
  car.now += 5000
  assert not car.awake()
  car.off = False
  assert car.awake()


def test_never_is_the_default(car):
  assert '{"JetsonSleep", {PERSISTENT, INT, "0"}}' in (HERE.parents[1] / 'openpilot/common/params_keys.h').read_text()
  assert car.awake_for(0) is None
  assert car.awake_for(5) == pytest.approx(300, abs=1)  # turned on while parked
  assert car.awake(0)


def test_a_locked_car_needs_it_no_longer(car):
  car.lock(False)
  car.awake()
  car.now += 30
  car.lock(True)
  assert car.awake_for() == pytest.approx(60, abs=1)
  car.lock(False)
  assert car.awake() and car.awake_for() == pytest.approx(120, abs=1)  # and nobody opened a door


def test_locking_never_makes_it_later(car):
  car.lock(False)
  car.awake()
  car.now += 590
  car.lock(True)
  assert car.awake_for() == pytest.approx(10, abs=1)


def test_locked_with_a_door_still_open(car):
  car.lock(False)
  car.door(1)
  car.awake()
  car.now += 5
  car.lock(True)
  car.awake()
  car.now += 8
  car.door(0)
  assert car.awake_for() == pytest.approx(60, abs=1)  # from the closing


@pytest.mark.parametrize('garbage', ['', '[1]', '{"locked": null}', '{"locked": 1}'])
def test_an_unreadable_lock_says_nothing(car, garbage):
  car.lock(True)
  assert car.awake_for() == pytest.approx(600, abs=1)
  jetson_nap.LOCK.write_text(garbage)
  assert not car.awake()
  car.lock(True)
  assert not car.awake()
  car.lock(False)
  assert car.awake()


def test_an_open_door_and_the_time_after_it(car):
  assert car.awake_for() is not None
  car.door(1)
  assert car.awake_for(limit=3000) is None
  car.door(0)
  assert car.awake_for() == pytest.approx(600, abs=1)


def test_a_silent_manager_keeps_it_awake(car):
  """The car may be on."""
  assert car.awake_for() is not None
  car.off = None
  car.now += 1
  assert not car.awake()  # one missed report
  car.now += jetson_nap.CAR_STALE
  assert car.awake() and car.awake_for(limit=3000) is None


def test_a_press_on_the_web_page(car):
  car.wake()
  assert car.awake_for() == pytest.approx(600, abs=1)  # The file is from before.
  car.wake()
  assert car.awake_for() == pytest.approx(180, abs=1)


def test_models_to_prepare(car):
  assert car.awake_for() is not None
  car.now += 2
  car.jobs = ('a',)
  assert car.awake_for() == pytest.approx(3630, abs=2)  # stuck
  car.now += 2
  car.jobs = ('a', 'b')
  assert car.awake()
  car.jobs = ()
  assert car.awake_for() == pytest.approx(30, abs=2)
  car.now += 2
  car.chosen = 'new'
  assert car.awake()


@pytest.mark.parametrize('jobs,chosen', [(('a',), None), ((), 'new'), (('a',), 'new')])
def test_an_errand_ends_the_nap_only_for_as_long_as_it_takes(car, jobs, chosen):
  car.awake_for()
  car.now += 5000
  assert not car.awake() and not car.alone()
  car.jobs, car.chosen = jobs, chosen
  car.now += 1
  assert car.awake() and car.alone()
  for _ in range(400):
    car.now += 1
    assert car.awake()
  car.jobs, car.chosen = (), None  # done, failed or called off
  car.now += 1
  assert car.awake_for() == pytest.approx(30, abs=1.5)
  assert not car.alone()
  car.now += 9000
  assert not car.awake()


def test_a_download_that_took_too_long_wakes_it_for_the_rest(car):
  car.awake_for()
  car.now += 1
  car.jobs = (('a', False),)
  assert car.awake_for() == pytest.approx(3630, abs=3)
  car.now += 600
  assert not car.awake()
  car.jobs = (('a', True),)
  car.now += 1
  assert car.awake()
  car.awake_for()
  car.now += 600
  car.jobs = ()  # called off while it sleeps: nothing to wake up for
  for _ in range(5):
    car.now += 1
    assert not car.awake()


def test_what_was_pressed_before_jetlinkd_began_counts_no_more(car):
  car.call()
  car.wake()
  assert car.awake_for(minutes=1) == pytest.approx(60, abs=1)


def test_an_update_keeps_it_awake_until_it_is_done(car):
  car.awake_for()
  car.now += 5000
  assert not car.awake()
  car.updating = lambda: True  # also one that was started while the car was in use
  car.now += 1
  assert car.awake() and car.alone()
  for _ in range(900):
    car.now += 1
    assert car.awake()
  def unknown():
    raise OSError
  car.updating = unknown
  car.now += 1
  assert car.awake() and car.policy.working  # nothing new is known
  car.updating = lambda: False
  car.now += 1
  assert car.awake_for() == pytest.approx(30, abs=1.5)


def test_a_download_that_goes_on_after_a_long_wait_is_finished(car):
  """Offline for an hour first. But not the same steps again and again, from a download that always fails."""
  car.awake_for()
  car.jobs = (('a', False),)
  car.now += 1
  for _ in range(3500):
    car.now += 1
    assert car.awake()
  for step in range(20):
    car.step = ('a', 'download'), step
    for _ in range(400):
      car.now += 1
      assert car.awake() and car.alone()
  slept = 0
  for step in [*range(20)] * 2:
    car.step = ('a', 'download'), step
    for _ in range(400):
      car.now += 1
      slept += not car.awake()
  assert slept > 2 * 8000 - 3700
  car.jobs = (('a', False), ('b', False))  # asked for anew: everything counts again
  for second in range(5000):
    car.now += 1
    car.step = ('a', 'download'), second // 3000
    assert car.awake()


@pytest.mark.parametrize('before', [10, 18])
def test_a_download_that_begins_again_counts_only_from_where_it_was(car, before):
  """Its first try may have been too fast for every step of it to be seen."""
  car.awake_for()
  car.now += 5000
  car.jobs = (('a', False),)
  car.awake()
  car.now += 2
  car.step = ('a', 'download'), 18
  assert car.awake()
  car.now += 100
  car.step = ('a', 'download'), before
  assert car.awake_for() == pytest.approx(3530, abs=3)
  car.step = ('a', 'verify'), 0
  car.now += 1
  assert car.awake_for() == pytest.approx(3630, abs=3)


@pytest.mark.parametrize('before,after,left', [(120, 5, 300), (5, 120, 7200), (10, 10, 540)])
def test_another_setting_counts_from_now_on(car, before, after, left):
  car.off = False
  assert car.awake(before)
  car.off = True
  car.now += 60
  assert car.awake(before) and car.awake(after)
  start = car.now
  while car.awake(after):
    car.now += 1
    assert car.now - start < 9000
  assert car.now - start == pytest.approx(left, abs=2)


@pytest.mark.parametrize('before,after', [(10, 5), (5, 10)])
def test_another_setting_takes_nothing_from_a_driver_who_has_just_come(car, before, after):
  car.lock(True)
  car.awake(before)
  car.awake_for(before)
  car.lock(False)
  assert car.awake(before) and car.policy.driver
  car.now += 1
  assert car.awake(after) and car.policy.driver
  car.now += 100
  assert car.awake(after) and car.policy.driver
  car.now += 60
  assert car.awake(after) and not car.policy.driver


@pytest.mark.parametrize('between', ['drive', 'setting'])
def test_another_update_has_its_own_time(car, between):
  """The first one ended while nobody looked: in a drive, or with the setting off."""
  car.awake_for()
  car.now += 5000
  car.updating = lambda: True
  assert car.awake()
  car.now += 20
  if between == 'drive':
    car.off = False
    for _ in range(80):
      assert car.awake()
      car.now += 100
    car.off = True
  else:
    car.now += 8000
    car.policy.minutes = 0  # Nap.step
  assert car.awake() and car.alone() is (between == 'setting')
  assert car.awake_for(limit=8000) == pytest.approx(7230, abs=3)


@pytest.mark.parametrize('asked', [False, True])
def test_an_errand_whose_update_cannot_be_seen_holds_up_the_shutdown_as_long_as_the_nap(car, asked):
  car.awake_for()
  car.now += 5000
  assert not car.awake()

  def unknown():
    raise OSError
  car.updating = unknown
  car.now += 1
  assert not car.awake()  # Nobody has asked for anything: it is not woken for that.
  if not asked:
    return
  car.call()
  start = car.now
  while car.awake():
    assert car.alone() and car.now - start < 9000
    car.now += 5
  assert car.now - start == pytest.approx(7230, abs=10)


@pytest.mark.parametrize('gap', [0, 75])
def test_an_unknown_update_outlasts_a_cable_that_comes_off_when_the_time_for_its_beginning_ends(car, gap):
  """Nobody looks meanwhile (Nap.gone)."""
  car.awake_for()
  car.now += 5000
  assert not car.awake()

  def unknown():
    raise OSError
  car.updating = unknown
  car.call()
  start = car.now
  while car.now - start <= 61:
    assert car.awake() and car.alone()
    car.now += 1
  car.now += gap
  assert car.awake() and car.alone()
  while car.awake():
    assert car.alone() and car.now - start < 9000
    car.now += 5
  assert car.now - start == pytest.approx(7230, abs=10)


def test_what_was_unknown_before_takes_nothing_from_an_update(car):
  car.awake_for()

  def unknown():
    raise OSError
  car.updating = unknown
  for _ in range(100):
    car.now += 100
    assert not car.awake()
  car.now += 1
  car.call()
  assert car.awake()
  car.now += 9
  car.updating = lambda: True
  assert car.awake_for(limit=8000) == pytest.approx(7221, abs=3)
  for _ in range(20):
    car.now += 100
    assert not car.awake()  # It hangs, and does not begin again by itself.


def test_the_first_look_at_other_work_counts_too(car):
  car.awake_for()
  car.now += 5000
  car.jobs, car.step = (('a', False),), (('a', 'download'), 18)
  assert car.awake()
  start = car.now
  car.now += 100
  car.step = ('a', 'download'), 2  # Once more from the beginning.
  car.awake()
  car.now += 1400
  car.step = ('a', 'download'), 17
  car.awake_for()
  assert car.now - start == pytest.approx(3630, abs=5)


def test_the_word_of_the_ignition_is_missing(car):
  """It stays awake, but not for a driver: nobody is welcomed for it (cluster_host.start)."""
  car.awake_for()
  car.now += 5000
  assert not car.awake()
  car.off = None
  assert not car.awake()
  car.now += 1
  assert not car.awake() and not car.policy.driver
  car.now += 5
  assert car.awake() and not car.policy.driver and not car.policy.busy
  car.off = True
  assert car.awake_for() == pytest.approx(600, abs=6)


@pytest.mark.parametrize('sign', ['ignition', 'door', 'lock', 'press'])
def test_who_is_awake_for_a_driver(car, sign):
  car.lock(True)
  car.awake()
  assert not car.policy.driver  # This program has just started.
  car.awake_for()
  car.jobs = ('a',)
  car.now += 1
  assert car.awake() and car.alone()
  if sign == 'ignition':
    car.off = False
  elif sign == 'door':
    car.door(1)
  elif sign == 'lock':
    car.lock(False)
  else:
    car.wake()
  assert car.awake() and car.policy.driver and car.policy.busy is (sign != 'ignition')


def test_a_look_for_an_update_ends_by_itself(car):
  car.awake_for()
  car.now += 5000
  assert not car.awake()
  car.call()
  assert car.awake_for() == pytest.approx(60, abs=1)


def test_an_errand_takes_nothing_from_the_driver(car):
  """The time after the ignition, an unlocked car and a press on Wake up count as before, during an errand and after it."""
  car.lock(True)
  car.jobs = ('a',)
  car.awake()
  car.jobs = ()
  car.now += 1
  assert car.awake() and not car.policy.driver and car.awake_for() == pytest.approx(599, abs=2)
  car.now += 100
  car.chosen = 'b'
  car.now += 1
  assert car.awake() and car.alone()
  car.lock(False)
  assert car.awake() and not car.alone()
  car.chosen = None
  car.now += 1
  assert car.awake_for() == pytest.approx(119, abs=2)
  car.now += 100
  car.wake()
  assert car.awake() and not car.alone() and car.awake_for() == pytest.approx(180, abs=1)


def test_no_errand_with_the_ignition_on_or_without_the_setting(car):
  car.jobs = ('a',)
  assert car.awake(0) and not car.alone()
  car.awake_for()
  car.now += 4000
  car.jobs = ('b',)
  car.now += 1
  assert car.awake() and car.alone()
  car.off = False
  assert car.awake() and not car.alone()


def test_what_there_is_to_do(monkeypatch, tmp_path):
  models = jetson_nap.jetson_models
  monkeypatch.setattr(models, 'ROOT', tmp_path / 'choices')
  monkeypatch.setattr(models, 'FILES', tmp_path / 'files')
  (tmp_path / 'files').mkdir()
  a, b = list(models.MODELS)[:2]
  assert jetson_nap._work() == ((), None) and not any(jetson_nap._work())
  models.set_ahead(a)
  assert jetson_nap._work() == (((a, False),), None)
  (tmp_path / 'files' / (a + '.onnx')).touch()
  assert jetson_nap._work() == (((a, True),), None)
  models.set_held([a, b])
  models.schedule(b)
  jobs, chosen = jetson_nap._work()
  assert jobs == () and chosen == models.read('requested')['id']  # It is there, but has not been changed to yet.
  models.save('approved', {**models.read('requested'), 'contract': 'x'})
  assert not any(jetson_nap._work())
  models.schedule(a)
  assert any(jetson_nap._work())
  models.save('failed', {**models.read('requested'), 'stage': 'load'})
  assert not any(jetson_nap._work())


def test_off_needs_the_managers_word(monkeypatch):
  off = {'started': False, 'ignition': False, 'ignition_heard': True}
  for state, expected in ((None, None), ({**off, 'allowed': True}, True), ({**off, 'allowed': False}, None), (off, None),
                          ({**off, 'allowed': True, 'ignition_heard': False}, None), ({'started': False, 'ignition': False, 'allowed': True}, None),
                          ({'started': False, 'ignition': True, 'allowed': True}, False), ({'started': True, 'ignition': False}, False), ({}, False)):
    monkeypatch.setattr(parked, 'read_state', lambda max_age, state=state: state)
    assert jetson_nap.jetson_models.ignition_off() is expected


def test_the_manager_that_does_not_know_yet(monkeypatch, tmp_path):
  monkeypatch.setattr(parked, 'state_path', lambda: str(tmp_path / 'state'))
  for known, heard in ((False, True), (True, False), (True, True)):
    parked.publish(False, False, False, known=known, heard=heard)
    assert jetson_nap.jetson_models.ignition_off() is (True if known and heard else None)


@pytest.mark.parametrize('kinds,alive,valid,heard', [
  (['red'], True, True, True), ([], True, True, False), (['unknown', 'unknown'], True, True, False), (['red'], False, True, False),
  (['unknown', 'red'], True, True, True), (['red'], True, False, False)])
def test_a_panda_has_to_say_that_the_ignition_is_off(kinds, alive, valid, heard):
  """Without one, or with one that fell silent, it only reads as off. pandad goes on with what it knew last, marked as not valid."""
  from openpilot.cereal import log
  pandas = [NS(pandaType=NS(red=log.PandaState.PandaType.redPanda, unknown=log.PandaState.PandaType.unknown).__dict__[kind]) for kind in kinds]
  for device in ((True, True), (False, True), (True, False)):
    sm = type('SM', (), {'alive': {'pandaStates': alive, 'deviceState': device[0]}, 'valid': {'pandaStates': valid, 'deviceState': device[1]},
                         '__getitem__': lambda self, name: {'pandaStates': pandas}[name]})()
    assert parked.ignition_heard(sm) is (heard and all(device))


@pytest.mark.parametrize('states,takes,touched', [
  ([(0, 'ready', None)], 0, [0]),  # Awake, and for the next minute, too.
  ([(0, 'waiting', 'nap'), (.5, 'connecting', 'wake'), (3, 'connecting', None), (3.8, 'loading', None), (4, 'loading', 'load'), (4.5, 'loading', 'warmup'),
    (9, 'ready', None)], 9, [0, 9]),
  ([(0, 'connecting', 'wake'), (2, 'connecting', None), (6, 'ready', None)], 6, [0, 6]),  # Another press had just woken it.
  ([(0, 'waiting', 'nap'), (3, 'connecting', None), (5, 'loading', 'upload')], 5, [0, 5]),  # Minutes of work: the page says so.
  ([(0, 'waiting', 'nap'), (3, 'loading', 'waiting')], 3, [0, 3]), ([(0, 'loading', 'load'), (2, 'ready', None)], 2, [0, 2]),
  ([(0, 'loading', 'download')], 0, [0]), ([(0, 'waiting', 'usb-role')], 0, [0]), ([(0, 'connecting', None)], 0, [0]), ([(0, None, None)], 0, [0]),
  ([(0, 'waiting', 'nap')], 25, [0, 25])])
def test_rouse_waits_until_something_can_be_done(monkeypatch, states, takes, touched):
  """The Jetson's update is turned away while it loads its model, which is the first thing after a nap."""
  now, calls = [0.], []

  def link():
    _, state, stage = [row for row in states if row[0] <= now[0] + 1e-6][-1]
    return {'state': state, **({'preparation': {'stage': stage}} if stage else {})}
  monkeypatch.setattr(jetson_nap.jetlink_status, '_snapshot', lambda: (0, {}, link(), {}))
  monkeypatch.setattr(jetson_nap, 'wake', lambda errand=False: calls.append((round(now[0]), errand)))
  monkeypatch.setattr(jetson_nap, 'setting', lambda: 10)
  jetson_nap.rouse(sleep=lambda seconds: now.__setitem__(0, now[0] + seconds), clock=lambda: now[0])
  assert now[0] == pytest.approx(takes, abs=.21) and [at for at, _ in calls] == touched and all(errand for _, errand in calls)


@pytest.mark.parametrize('work,step', [({}, None), ({'sha': 'a', 'stage': 'offline', 'fraction': None}, None), ({'sha': 'a', 'stage': 'pause'}, None),
  ({'sha': 'a', 'stage': 'download', 'fraction': .04}, (('a', 'download'), 0)), ({'sha': 'a', 'stage': 'download', 'fraction': .06}, (('a', 'download'), 1)),
  ({'sha': 'a', 'stage': 'build', 'fraction': 1}, (('a', 'build'), 20))])
def test_only_what_moves_counts_as_progress(monkeypatch, work, step):
  monkeypatch.setattr(jetson_nap.jetson_models, 'work', lambda: work)
  assert jetson_nap._progress() == step


@pytest.mark.parametrize('stages,takes', [([(0, 'load'), (7, None)], 0), ([(0, 'nap'), (3, 'load'), (7, None)], 7)])
def test_nobody_waits_for_a_jetson_that_does_not_sleep(monkeypatch, stages, takes):
  """Unless it was switched off just now, during a nap."""
  now = [0.]

  def link():
    stage = [name for at, name in stages if at <= now[0]][-1]
    return {'state': 'ready' if stage is None else 'waiting' if stage == 'nap' else 'loading', 'preparation': {'stage': stage}}
  monkeypatch.setattr(jetson_nap.jetlink_status, '_snapshot', lambda: (0, {}, link(), {}))
  monkeypatch.setattr(jetson_nap, 'wake', lambda errand=False: None)
  monkeypatch.setattr(jetson_nap, 'setting', lambda: 0)
  jetson_nap.rouse(sleep=lambda seconds: now.__setitem__(0, now[0] + seconds), clock=lambda: now[0])
  assert now[0] == pytest.approx(takes, abs=.21)


@pytest.fixture
def restart(monkeypatch, tmp_path):
  world = NS(now=100., link={'preparation': {'stage': 'nap'}}, minutes=5, mark=tmp_path / 'errand')
  monkeypatch.setattr(jetson_nap, 'ERRAND', world.mark)
  monkeypatch.setattr(jetson_nap, 'setting', lambda: world.minutes)
  monkeypatch.setattr(jetson_nap.jetlink_status, '_snapshot', lambda: (None, None, world.link))
  before = jetson_nap.BeforeRestart(lambda: world.now)

  def waits(off=True, seconds=1.):
    result = before.waits(off)
    world.now += seconds
    return result
  world.waits = waits
  return world


def test_the_comma_wakes_it_before_it_restarts(restart):
  assert restart.waits(seconds=5) and restart.mark.exists()
  restart.link = {'preparation': {'stage': 'wake'}}
  assert restart.waits()
  restart.link = {'state': 'ready'}
  assert not restart.waits()


def test_one_that_falls_asleep_at_that_moment_is_waited_for(restart):
  restart.link = {'state': 'ready'}
  assert restart.waits(seconds=2)
  restart.link = {'preparation': {'stage': 'nap'}}
  assert restart.waits(seconds=5) and restart.waits()


def test_silence_while_the_usb_is_set_up_does_not_end_the_wait(restart):
  """Codex review 2026-12-30."""
  assert restart.waits(seconds=5)
  restart.link = {}
  assert restart.waits(seconds=5) and restart.waits()
  restart.link = {'state': 'ready'}
  assert not restart.waits()


def test_the_restart_waits_only_for_so_long(restart):
  assert [restart.waits() for _ in range(30)] == [True] * 25 + [False] * 5


def test_one_that_did_not_wake_before_is_not_waited_for(restart):
  restart.link = {'nap': 'failed', 'preparation': {'stage': 'wake'}}
  assert [restart.waits() for _ in range(6)] == [True] * 4 + [False] * 2


def test_with_the_ignition_on_the_comma_restarts_at_once(restart):
  """Codex review 2026-12-30: whoever turns it on meanwhile must not lose the comma 25 s later."""
  assert not restart.waits(off=False) and not restart.mark.exists()
  assert restart.waits() and not restart.waits(off=False)


def test_without_the_sleep_the_comma_restarts_at_once(restart):
  restart.minutes = 0
  assert not restart.waits() and not restart.mark.exists()


def test_nothing_about_the_jetson_keeps_the_comma_from_restarting(restart):
  restart.link = 'broken'
  assert not restart.waits()


def test_a_press_leaves_its_mark(tmp_path, monkeypatch):
  monkeypatch.setattr(jetson_nap, 'WAKE', tmp_path / 'driver')
  monkeypatch.setattr(jetson_nap, 'ERRAND', tmp_path / 'errand')
  monkeypatch.setattr(jetson_nap, 'setting', lambda: 10)
  monkeypatch.setattr(jetson_nap.jetlink_status, '_snapshot', lambda: (0, {}, {'state': 'ready'}, {}))
  jetson_nap.rouse()
  assert jetson_nap.ERRAND.exists() and not jetson_nap.WAKE.exists()
  jetson_nap.ERRAND.unlink()
  jetson_nap.wake()
  assert jetson_nap.WAKE.exists() and not jetson_nap.ERRAND.exists()


# ---- jetlinkd's thread

def plan(awake, running=lambda: False):
  return NS(awake=awake, busy=False, driver=False, running=lambda sure=False: running(), unread=lambda: False)


@pytest.fixture
def napper():
  world = NS(now=0., awake=False, state='ready', minutes=10, answers=[], asked=0, off=True, updating=False, last=None, meanwhile=lambda: None,
             afterwards=lambda: None, stayed=0, attached=True)

  def ask(decide):
    world.asked += 1
    answer = world.answers.pop(0) if world.answers else {'ok': True, 'last': world.last}
    if isinstance(answer, Exception):
      raise answer
    world.meanwhile()
    if answer.get('ok') and (reason := decide(answer)):
      return {'why': reason}
    world.afterwards()
    return answer

  def stay():
    world.stayed += 1
    raise RuntimeError('The network is gone')
  world.nap = link.Nap(lambda: world.state, lambda: world.attached, ask, plan(lambda minutes: world.awake, lambda: world.updating), lambda: world.minutes,
                       lambda: world.now, lambda: world.off, lambda: world.updating, stay)

  def step(seconds=.5, left=True):
    world.now += seconds
    world.nap.step()
    world.nap.left = left and world.nap.asleep
    return world.nap.asleep
  world.step = step
  return world


def test_it_asks_once_and_sleeps_until_it_is_needed(napper):
  assert napper.step() and napper.step(500) and napper.asked == 1 and napper.nap.why is None
  napper.awake = True
  assert not napper.step() and napper.asked == 1


def test_a_refusal_is_shown_and_asked_again_later(napper):
  napper.answers = [{'ok': False, 'why': 'panel'}, OSError('no route'), {}, {'ok': True}]
  assert not napper.step() and napper.nap.why == 'panel'
  assert not napper.step(29) and napper.asked == 1
  assert not napper.step(2) and napper.nap.why == 'login'
  assert not napper.step(31) and napper.nap.why == 'error'
  assert napper.step(31) and napper.nap.why is None


def test_a_jetson_that_has_just_started_keeps_the_comma_on_until_it_sleeps(napper):
  """Without the comma nothing would let it sleep. The comma's own shutdown waits for 'busy' (automatic_shutdown.jetson_working)."""
  napper.answers = [{'ok': False, 'why': 'started'}, {'ok': False, 'why': 'started'}, {'ok': True}]
  assert not napper.step() and napper.nap.busy and napper.nap.why == 'started'
  assert not napper.step(31) and napper.nap.busy
  assert napper.step(31) and not napper.nap.busy


def test_it_does_not_keep_the_comma_on_for_ever(napper):
  napper.answers = [{'ok': False, 'why': 'started'}] * 30
  for _ in range(25):
    napper.step(31)
  assert not napper.nap.busy


@pytest.mark.parametrize('why', ['platform', 'firmware'])
def test_a_jetson_that_cannot_is_not_asked_again(napper, why):
  napper.answers = [{'ok': False, 'why': why}]
  for _ in range(5):
    assert not napper.step(1000)
  assert napper.asked == 1 and napper.nap.why == why
  napper.minutes, napper.awake = 0, True
  napper.step()
  assert napper.nap.why is None


CHANGES = [({'awake': True}, None), ({'off': False}, None), ({'off': None}, None), ({'updating': True}, 'update'), ({'state': 'loading'}, 'model')]


@pytest.mark.parametrize('change,why', CHANGES)
def test_something_came_up_while_it_was_asked(napper, change, why):
  napper.meanwhile = lambda: vars(napper).update(change)
  assert not napper.step() and napper.asked == 1 and napper.nap.why == why and not napper.stayed


@pytest.mark.parametrize('change,why', [*CHANGES, ({'now': 20.}, 'error')])
def test_something_came_up_after_the_last_word(napper, change, why):
  """The Jetson waits for the comma to leave, but the link is at work: it stays, and says so."""
  napper.afterwards = lambda: vars(napper).update(change)
  assert not napper.step() and napper.asked == 1 and napper.nap.why == why and napper.stayed == 1


def test_no_answer_to_the_last_word(napper):
  """A comma that leaves without knowing may leave it awake for days, and says that it sleeps."""
  napper.answers = [{'why': 'error', 'sent': True}, {'ok': False, 'why': 'start'}]
  assert not napper.step() and napper.nap.why == 'error' and napper.stayed == 1
  assert not napper.step(31) and napper.nap.why == 'start' and napper.stayed == 1  # It said that nothing of it runs.
  assert napper.step(31) and napper.stayed == 1


def test_the_setting_counts_at_once(monkeypatch):
  """Not the one read up to two seconds ago."""
  now, minutes, asked = [0.], [10], []
  monkeypatch.setattr(jetson_nap, 'setting', lambda: minutes[0])

  def ask(decide):
    asked.append(1)
    now[0] += .1
    minutes[0] = 0
    return {'why': decide({'ok': True})}
  nap = link.Nap(lambda: 'ready', lambda: True, ask, plan(lambda minutes: minutes <= 0), clock=lambda: now[0],
                 off=lambda: True, updating=lambda: False)
  nap.step()
  assert asked and not nap.asleep and nap.why is None


def test_a_model_that_starts_late_gets_its_time(napper):
  """The wait for one counts from its own beginning, not from the driver's leaving."""
  napper.state = 'loading'  # The present one, right after the driver has left
  assert not napper.step(1)
  napper.state, napper.answers = 'ready', [{'ok': False, 'why': 'login'}] * 4
  for _ in range(4):
    assert not napper.step(502) and napper.nap.why == 'login'
  napper.state = 'loading'
  assert not napper.step(1) and not napper.step(1900) and napper.asked == 4
  napper.state = 'retrying'  # The connection was lost while it is made.
  assert not napper.step(50) and napper.asked == 4
  assert napper.step(60)


@pytest.mark.parametrize('began,done,asks_at', [(1950, 900, 2850), (1950, 1e9, 2950), (2100, 900, 2000), (100, 900, 2000), (1995, 900, 2895)])
def test_a_build_after_long_downloads_is_not_cut_off(napper, began, done, asks_at):
  """The downloads fail twice and take most of the time. What begins late only counts once, and what hangs not forever."""
  asked = []
  while napper.now < 3500:
    work = began <= napper.now < began + done
    napper.state = 'building' if work else 'ready' if asked and napper.now > asks_at + 100 else 'loading'
    if napper.now + 10 >= asks_at + 20 and not asked:
      assert napper.step(10), napper.now
      asked.append(napper.now)
      break
    assert not napper.step(10) or napper.now >= asks_at, napper.now
    if napper.nap.asleep:
      asked.append(napper.now)
      break
  assert asked and abs(asked[0] - asks_at) <= 20


@pytest.mark.parametrize('when', ['meanwhile', 'afterwards'])
def test_a_build_that_begins_while_it_is_asked_at_the_limit(napper, when):
  """jetlinkd says so once a second, and this looks twice a second."""
  napper.state = 'loading'
  while napper.now < 1990:
    assert not napper.step(10)
  setattr(napper, when, lambda: vars(napper).update(state='building'))
  assert not napper.step(25) and napper.asked == 1 and napper.nap.why == 'model'
  assert not napper.step(900) and napper.asked == 1


def test_a_new_stage_counts_at_once(monkeypatch):
  now, seen = [100.], []
  monkeypatch.setattr(daemon, 'time', NS(monotonic=lambda: now[0]))
  monkeypatch.setattr(daemon, 'publish', lambda state, peer, preparation: seen.append((now[0], preparation['stage'], preparation['fraction'])))
  progress = daemon.progress_of('orin')
  for now[0], stage, fraction in ((100., 'download', 0.), (100.5, 'download', .1), (100.52, 'upload', 0.), (100.9, 'upload', .1), (101.6, 'upload', .2)):
    progress(stage, fraction, '')
  assert seen == [(100., 'download', 0.), (100.52, 'upload', 0.), (101.6, 'upload', .2)]


def test_builds_that_fail_over_and_over_do_not_keep_it_awake(napper):
  napper.state, napper.answers = 'loading', [{'ok': False, 'why': 'login'}] * 3
  while napper.asked < 3:
    assert not napper.step(10)
  assert napper.now < 2100
  napper.state = 'building'
  assert napper.step(31)


def test_what_counts_as_the_jetsons_work_on_a_model(monkeypatch, tmp_path):
  monkeypatch.setattr(daemon, 'STATUS', tmp_path / 'link.json')
  monkeypatch.setattr(daemon, 'STATE', None)
  for state, stage, counts in (('loading', None, 'loading'), ('loading', 'download', 'loading'), ('loading', 'waiting', 'ready'),
                               ('loading', 'verify', 'loading'), ('loading', 'build', 'building'),
                               ('loading', 'warmup', 'building'), ('ready', None, 'ready'), ('waiting', 'nap', 'waiting')):
    daemon.publish(state, **({'preparation': {'stage': stage}} if stage else {}))
    assert daemon.STATE == counts and json.loads((tmp_path / 'link.json').read_text())['state'] == state


def test_a_comma_that_takes_long_to_leave_comes_back(napper):
  """The Jetson has given up waiting for it, and would stay awake all night without a link."""
  assert napper.step(left=False)
  napper.now += 16
  napper.nap.leave()
  assert not napper.nap.asleep
  assert not napper.step(500) and napper.asked == 1  # The link is cut for every try.
  assert napper.step(100, left=False)
  napper.now += 10
  napper.nap.leave()
  assert napper.nap.asleep and napper.nap.left


def test_a_jetson_that_is_taken_away_while_it_sleeps(napper):
  assert napper.step()
  napper.attached = False
  assert napper.step(.1) and napper.step(.1)
  napper.attached = True
  assert napper.step(.1)  # A single reading says nothing.
  napper.attached = False
  assert napper.step(5) and not napper.step(.4) and napper.nap.lost
  napper.attached = True
  assert not napper.step(1) and napper.step(60) and napper.asked == 2 and not napper.nap.lost


@pytest.mark.parametrize('why,again', [('platform', True), ('firmware', True), ('failed', False)])
def test_another_jetson_is_asked_anew(napper, why, again):
  napper.nap.why, napper.attached = why, False
  napper.step(1)
  napper.step(1)
  napper.attached = True
  assert napper.step(1) is again and napper.nap.why == (None if again else why)


def test_nothing_is_looked_at_while_it_is_off(napper):
  napper.minutes, napper.nap.policy = 0, NS(awake=None)
  assert not napper.step(1000) and napper.asked == 0


def test_switched_on_again_it_counts_from_then_on(monkeypatch):
  """Not from an ignition before that. And one that did not wake is not forgotten: the page says until when."""
  now, minutes, off, asked = [0.], [10], [True], []
  monkeypatch.setattr(jetson_nap.jetson_models, 'ignition_off', lambda: off[0])
  for name, value in {'_door_open': lambda: False, '_locked': lambda: None, '_time': lambda path: None, '_work': lambda: ((), None)}.items():
    monkeypatch.setattr(jetson_nap, name, value)
  nap = link.Nap(lambda: 'ready', lambda: True, lambda decide: asked.append(now[0]) or {'why': 'panel'}, minutes=lambda: minutes[0], clock=lambda: now[0],
                 off=lambda: off[0], updating=lambda: False)

  def go(seconds):
    for _ in range(int(seconds)):
      now[0] += 1
      nap.step()
  go(500)
  minutes[0] = 0
  go(600)
  off[0] = False
  go(5)
  off[0], minutes[0] = True, 10
  go(590)
  assert not asked
  go(20)
  assert asked
  nap.why = 'failed'
  minutes[0] = 0
  go(5)
  minutes[0] = 10
  go(700)
  assert nap.why == 'failed' and len(asked) == 1


def test_once_told_to_sleep_the_comma_always_leaves_first(napper):
  """Otherwise the Jetson would wait for it to go, and sleep when the cable is pulled in the drive."""
  assert napper.step(left=False)
  napper.awake = True
  assert napper.step(left=False) and napper.step(20, left=False)
  napper.nap.left = True
  assert not napper.step()


@pytest.mark.parametrize('state,limit', [('retrying', 600), ('waiting', 600), ('loading', 2000)])
def test_a_model_that_never_gets_ready_does_not_keep_it_awake(napper, state, limit):
  napper.state = state
  assert not napper.step(5) and not napper.step(limit - 10) and napper.asked == 0  # The server may be building one.
  assert napper.step(20)


@pytest.mark.parametrize('last,length,stuck', [({'sleeps': 0, 'error': 'USB in use'}, 1000, True), ({'sleeps': 0, 'error': 'USB in use'}, 50, False),
                                               ({'sleeps': 2, 'error': 'once'}, 1000, False)])
def test_a_jetson_that_never_fell_asleep_is_told(napper, last, length, stuck):
  assert napper.step()
  napper.now += length
  napper.awake, napper.last = True, last
  assert not napper.step()
  napper.awake = False
  assert napper.step(60) is not stuck and napper.nap.why == ('stuck' if stuck else None)
  assert napper.step(1000) is not stuck and napper.asked == 2  # Nobody asks again once it is stuck.


@pytest.mark.parametrize('last', [{'sleeps': 0, 'error': None, 'end': 'comma stayed'}, {}, None])
def test_naps_in_a_row_without_any_sleep_are_told(napper, last):
  """Somebody was logged in, for example. Once can happen."""
  def nap(notes):
    napper.awake = False
    assert napper.step(60)
    napper.now += 1000
    napper.awake, napper.last = True, notes
    assert not napper.step()
  def short_one():
    napper.awake = False
    assert napper.step(60)
    napper.now += 30
    napper.awake, napper.last = True, {'sleeps': 1}
    assert not napper.step()
  for notes in (last, last, {'sleeps': 1}, last, last, 'short', last, last, last):
    short_one() if notes == 'short' else nap(notes)  # A sleep is a sleep.
  napper.awake = False
  assert not napper.step(60) and napper.nap.why == 'stuck'


def test_after_a_nap_without_waking_never_again(napper):
  assert napper.step()
  napper.nap.failed()
  napper.awake = True
  assert not napper.step()
  napper.awake = False
  assert not napper.step(1000) and napper.asked == 1 and napper.nap.why == 'failed'


def test_the_setting_is_read_now_and_then(monkeypatch):
  reads, now = [], [0.]
  from openpilot.common import params
  monkeypatch.setattr(params, 'Params', lambda: NS(get_int=lambda key: reads.append(key) or 15))
  updating = lambda: False  # noqa: E731
  nap = link.Nap(lambda: True, lambda: True, clock=lambda: now[0], updating=updating)
  assert nap.policy.updating is updating
  for _ in range(10):
    assert nap.minutes() == 15
    now[0] += .5
  assert reads == ['JetsonSleep'] * 2

  def unknown():
    raise KeyError('JetsonSleep')
  monkeypatch.setattr(params, 'Params', unknown)
  now[0] += 5
  assert nap.minutes() == 0 and jetson_nap.web_status()['minutes'] == 0  # updated, but not restarted yet


@pytest.mark.parametrize('after,binds', [(3., 1), (12., 2), (40., 3), (500., 11)])
def test_the_way_back(after, binds):
  """Every try is another signal to wake up, for as long as it takes."""
  now, did, told = [0.], [], []

  def sleep(seconds):
    now[0] += seconds
  owner = NS(bind=lambda udc: did.append(('bind', udc)), rebind=lambda: did.append(('bind', None)), _configured=lambda: now[0] >= after)

  class Cable:
    def __init__(self, given):
      assert given is owner and did[-1][0] == 'bind'  # The network appears only with the bus.

    def start(self):
      did.append(('start',))

    def close(self):
      did.append(('close',))
  nap = NS(failed=lambda: did.append(('failed',)))
  roles = itertools.cycle([True] * 20 + [False])  # A single reading that fails says nothing.
  cable, took = link.come_back(nap, owner, Cable, 'udc', lambda: next(roles), lambda: told.append(now[0]), sleep, lambda: now[0])
  assert isinstance(cable, Cable) and took == pytest.approx(after, abs=.1)
  names = [name for name, *_ in did]
  assert names.count('bind') == names.count('start') == binds and names.count('close') == binds - 1 and names.count('failed') == (after > 60)
  assert max(b - a for a, b in zip(told, told[1:], strict=False)) < 1  # The status counts for 3 s.


def test_a_cable_pulled_meanwhile_is_no_failure():
  now, did = [0.], []
  owner = NS(bind=lambda udc: None, rebind=lambda: None, _configured=lambda: False)
  _, took = link.come_back(NS(failed=lambda: did.append(1)), owner, lambda owner: NS(start=lambda: None, close=lambda: None), 'udc',
                           lambda: now[0] < 2, lambda: None, lambda seconds: now.__setitem__(0, now[0] + seconds), lambda: now[0])
  assert took is None and not did and now[0] < 3


@pytest.fixture
def out(tmp_path, monkeypatch):
  """The daemon's part between two sessions."""
  world = NS(now=0., role='ufp', said=[], closed=[], did=[], until=3., setup=[])
  owner = NS(close=lambda: world.closed.append('owner'), bind=lambda udc: world.did.append(udc), gadget=None)
  monkeypatch.setattr(daemon, 'TRANSPORT_MODE', 'auto')
  monkeypatch.setattr(daemon, 'SLEPT', False)
  monkeypatch.setattr(daemon, 'DATA_ROLE', NS(read_text=lambda: world.role))

  def setup(mode):
    if world.setup:
      raise world.setup.pop()
  monkeypatch.setattr(daemon, 'setup_gadget', setup)
  monkeypatch.setattr(daemon, 'CarrotTransport', lambda mount: owner)
  monkeypatch.setattr(daemon, 'publish', lambda state, peer=None, **more: world.said.append((state, more['preparation']['stage'])))

  def come_back(nap, given, cable, udc, attached, alive):
    world.did.append((given is owner, udc))
    for _ in range(200):  # 4 s
      alive()
      sleep(.02)
    return 'cable', 3.
  monkeypatch.setattr(daemon, 'come_back', come_back)
  real = daemon.Path
  (tmp_path / 'udc/a600000').mkdir(parents=True)
  monkeypatch.setattr(daemon, 'Path', lambda value: tmp_path / 'udc' if str(value) == '/sys/class/udc' else real(value))
  world.nap = link.Nap(lambda: None, daemon._role_attached, clock=lambda: world.now, policy=plan(lambda minutes: False), minutes=lambda: 10)
  world.nap.asleep, world.nap.since = True, 0.

  def sleep(seconds):
    world.now += seconds
    world.nap.step()  # its thread
    if world.now >= world.until:
      world.nap.asleep = False
  monkeypatch.setattr(daemon, 'time', NS(monotonic=lambda: world.now, sleep=sleep))
  world.owner = owner
  return world


def test_the_comma_stays_off_the_bus_and_says_so(out):
  owner, cable, error = daemon.sit_out(out.nap)
  assert owner is out.owner and cable == 'cable' and error is None and out.did == [(True, 'a600000')] and not out.closed
  before = out.said.index(('connecting', 'wake'))
  assert set(out.said[:before]) == {('waiting', 'nap')} and set(out.said[before:]) == {('connecting', 'wake')}
  assert 3 <= before <= 5 and 4 <= len(out.said) - before <= 6 and out.nap.left  # A report counts for some seconds.
  assert owner.gadget == daemon.GADGET and daemon.SLEPT


@pytest.mark.parametrize('driver', [False, True])
def test_the_jetson_hears_for_whom_it_wakes_when_the_comma_is_on_its_usb(out, monkeypatch, tmp_path, driver):
  """Its panel can be lit seconds before the first data (cluster_host.alone)."""
  name = tmp_path / 'gadget/configs/c.1/strings/0x409/configuration'
  name.parent.mkdir(parents=True)
  monkeypatch.setattr(daemon, 'GADGET', str(tmp_path / 'gadget'))
  real, seen = daemon.come_back, []
  monkeypatch.setattr(daemon, 'setup_gadget', lambda mode: name.write_text('usual'))
  monkeypatch.setattr(daemon, 'come_back', lambda *args: seen.append(name.read_text()) or real(*args))
  out.nap.policy.driver = out.nap.driver = driver
  out.nap.policy.busy = out.nap.errand = not driver
  assert daemon.sit_out(out.nap)[1] == 'cable' and seen == ['jetlink driver' if driver else 'usual']


def test_a_name_that_cannot_be_written_stops_nothing(out, monkeypatch, tmp_path):
  monkeypatch.setattr(daemon, 'GADGET', str(tmp_path / 'none'))
  out.nap.driver = True
  assert daemon.sit_out(out.nap)[1] == 'cable'


def test_a_sleeping_jetson_that_is_taken_away(out):
  out.role, out.until = 'none', 1e9
  assert daemon.sit_out(out.nap) == (None, None, None)
  assert out.closed == ['owner'] and not out.did and out.now < .5 and not out.nap.asleep and not daemon.SLEPT


def test_another_host_a_second_later(out):
  """Not the sleeping Jetson's nap any more."""
  roles = iter(['ufp'] * 20 + ['none'] * 50 + ['ufp'] * 10000)
  out.until = 1e9
  daemon.DATA_ROLE.read_text = lambda: next(roles)
  assert daemon.sit_out(out.nap) == (None, None, None) and not out.nap.asleep and out.now < 1.5


def test_a_gadget_that_cannot_be_set_up_ends_with_the_nap(out):
  out.setup = [OSError('busy')] * 2
  assert daemon.sit_out(out.nap) == (None, None, None) and 3 <= out.now < 4 and daemon.SLEPT and not out.did


def test_a_gadget_that_is_set_up_the_second_time(out):
  """The way of any other session signals once, and a Jetson that missed it would sleep on."""
  out.setup = [OSError('busy')]
  assert daemon.sit_out(out.nap) == (out.owner, 'cable', None) and out.did == [(True, 'a600000')] and daemon.SLEPT
  assert out.said.index(('connecting', 'wake')) > 3 and out.now > 6.9


def test_a_gadget_that_cannot_be_closed_is_left_alone(out, monkeypatch):
  def broken(*args):
    raise OSError('endpoint')
  monkeypatch.setattr(daemon, 'come_back', broken)
  out.owner.close = broken
  owner, cable, error = daemon.sit_out(out.nap)
  assert owner is cable is None and 'Unsafe' in error and not out.did and out.said.count(('connecting', 'wake')) == 1


def test_nor_does_it_outlast_the_jetson(out):
  out.setup, out.until = [OSError('busy')] * 2, 1e9
  roles = iter(['ufp'] * 5 + ['none'] * 5 + ['ufp'] * 10000)
  daemon.DATA_ROLE.read_text = lambda: next(roles)
  assert daemon.sit_out(out.nap) == (None, None, None) and out.now < 5 and not daemon.SLEPT


def test_too_late_for_the_nap(out):
  """It may sleep already, so the comma signals again and again as after any other nap."""
  out.now = 16.
  assert daemon.sit_out(out.nap) == (out.owner, 'cable', None) and not out.nap.asleep and out.did == [(True, 'a600000')] and out.now < 21


def test_a_cable_pulled_on_the_way_back(out, monkeypatch):
  monkeypatch.setattr(daemon, 'SESSION_DETACHED', False)
  monkeypatch.setattr(daemon, 'come_back', lambda *args: ('cable', None))
  owner, cable, error = daemon.sit_out(out.nap)
  assert (owner, cable, error) == (out.owner, 'cable', None)  # main() closes them with the next look at the cable.
  assert daemon.SESSION_DETACHED and not daemon.SLEPT and out.nap.lost


def test_every_report_says_whose_nap_it_was(monkeypatch, tmp_path):
  monkeypatch.setattr(daemon, 'STATUS', tmp_path / 'link.json')
  for slept in (False, True):
    monkeypatch.setattr(daemon, 'SLEPT', slept)
    daemon.publish('connecting', peer=None)
    assert json.loads((tmp_path / 'link.json').read_text()).get('slept', False) is slept


@pytest.fixture
def said(napper, monkeypatch, tmp_path):
  monkeypatch.setattr(daemon, 'STATUS', tmp_path / 'link.json')
  monkeypatch.setattr(daemon, 'NAP', napper.nap)

  def said():
    daemon.publish('ready', peer=None)
    record = json.loads((tmp_path / 'link.json').read_text())
    return {name for name in ('driver', 'errand', 'busy') if record.get(name) is True}
  return said


def test_reports_say_what_it_is_awake_for(napper, said):
  """The display (cluster_host.py) and the shutdown of the comma (automatic_shutdown.py) go by it."""
  policy = napper.nap.policy
  assert napper.step() and said() == set()
  napper.awake = policy.busy = True
  assert not napper.step() and said() == {'errand', 'busy'}
  policy.driver = True
  napper.step()
  assert said() == {'driver', 'busy'}  # The car is unlocked in the middle of it.
  policy.busy = False
  napper.step()
  assert said() == {'driver', 'busy'}  # Done, but the comma still has to put it to sleep.
  policy.driver, policy.busy = False, True
  napper.step()
  policy.busy = False
  napper.step()
  assert said() == {'errand', 'busy'}  # Awake for another reason now, but nobody has come.
  napper.awake = False
  napper.answers = [{'why': 'panel'}]
  assert not napper.step(40) and napper.nap.why == 'panel' and said() == {'errand', 'busy'}
  assert napper.step(40) and said() == set()
  napper.awake = policy.driver = True
  assert not napper.step() and said() == {'driver'}
  policy.driver, policy.busy = False, True
  napper.step()
  napper.minutes = 0
  napper.step()
  assert said() == set()


@pytest.mark.parametrize('off,busy', [(True, True), (None, True), (False, False)])
def test_the_ignition_ends_the_need_to_put_it_to_sleep(napper, said, off, busy):
  napper.awake = napper.nap.policy.busy = True
  napper.step()
  napper.nap.policy.busy, napper.nap.policy.driver, napper.off = False, True, off
  napper.step()
  assert ('busy' in said()) is busy


@pytest.mark.parametrize('why,after', [('firmware', 31), ('panel', 640)])
def test_one_that_does_not_sleep_holds_up_the_shutdown_no_longer(napper, said, why, after):
  napper.awake = napper.nap.policy.busy = True
  napper.step()
  napper.awake = napper.nap.policy.busy = False
  napper.answers = [{'why': why}] * 99
  start = napper.now
  while 'busy' in said():
    napper.step()
    assert napper.now - start < 700
  assert napper.now - start == pytest.approx(after, abs=41 if why == 'panel' else 31)


@pytest.mark.parametrize('updating', [False, True, None])
def test_a_cable_that_does_not_come_back_holds_up_the_shutdown_no_longer(napper, said, updating):
  """The Jetson starts anew in an update, and is gone for less than two minutes."""
  napper.awake = napper.nap.policy.busy = True
  napper.updating = updating
  if updating is None:  # It cannot be read.
    napper.nap.policy.running = lambda sure=False: sure and napper.updating is None
  napper.step()
  napper.attached = False
  for _ in range(230):
    napper.step()
    assert said() >= {'busy'}
  assert 'errand' not in said()
  for _ in range(20):
    napper.step()
  assert said() == (set() if updating is False else {'busy'})
  napper.updating = False
  napper.step()
  assert said() == set()


def test_a_cable_that_comes_off_while_it_wakes(napper, said):
  """come_back() sees that before the thread does."""
  napper.awake = napper.nap.policy.busy = True
  napper.step()
  assert napper.nap.missing is None
  napper.nap.gone()
  assert said() == {'busy'} and napper.nap.missing == napper.now
  napper.nap.policy.busy, napper.attached = False, False
  napper.now += 119
  napper.nap.gone()
  assert said() == {'busy'}
  napper.now += 1
  napper.nap.gone()
  assert said() == set()


def test_an_update_whose_state_is_unknown_is_as_it_was(napper):
  answers = iter([True, OSError, OSError, False, OSError, False])

  def updating():
    if isinstance(answer := next(answers), bool):
      return answer
    raise answer
  policy = jetson_nap.Policy(lambda: napper.now, updating)
  assert [policy.running() for _ in range(6)] == [True, True, True, False, False, False]


@pytest.mark.parametrize('before', [False, True])
def test_no_nap_as_long_as_nobody_knows_whether_there_is_an_update(napper, before):
  """But not for good. before: what was last known, if anything is: this process may have started after the update."""
  def updating():
    if napper.now >= start:
      raise OSError
    return True
  start = napper.now + 60 * before
  policy = napper.nap.policy
  real = jetson_nap.Policy(lambda: napper.now, updating)
  policy.running, policy.unread, policy.awake = real.running, real.unread, lambda minutes: real.running()
  told = set()
  while not napper.step(20):
    assert napper.now - start < 9000
    told.add(napper.nap.why)
  assert napper.now - start == pytest.approx(7200, abs=61) and told == ({None, 'update'} if before else {'update'})


def test_every_time_without_an_answer_counts_for_itself(car):
  answers = {'now': OSError}

  def updating():
    if answers['now'] is OSError:
      raise OSError
    return answers['now']
  policy = jetson_nap.Policy(lambda: car.now, updating)
  assert not policy.running() and policy.unread()
  car.now += 7199
  assert not policy.running() and policy.unread()
  car.now += 1
  assert not policy.running() and not policy.unread()
  answers['now'] = False
  assert not policy.running() and not policy.unread()
  answers['now'] = OSError
  assert not policy.running() and policy.unread()


def test_an_update_after_one_whose_end_was_not_seen_is_another_one(car):
  car.awake_for()
  car.updating = lambda: True
  car.now += 5000
  assert car.awake()

  def unknown():
    raise OSError
  car.updating = unknown
  while car.awake():
    car.now += 5
  car.now += 400
  assert not car.awake()
  car.now += 1
  car.call()
  assert car.awake()
  car.now += 9
  car.updating = lambda: True
  assert car.awake_for(limit=8000) == pytest.approx(7221, abs=3)


def test_an_update_without_an_end_of_its_own_ends_for_the_nap(car):
  """It was started with the setting off (jetson_release.start), and hangs."""
  car.awake_for()
  car.updating = lambda: True
  car.now += 5000
  assert car.awake() and car.awake_for() == pytest.approx(7230, abs=3)
  car.updating = lambda: False
  car.now += 1
  assert not car.awake()
  car.updating = lambda: True  # the next one
  car.now += 1
  assert car.awake() and car.alone()


def test_asleep_counts_as_detached(monkeypatch):
  monkeypatch.setattr(daemon, 'TRANSPORT_MODE', 'auto')
  monkeypatch.setattr(daemon, 'DATA_ROLE', NS(read_text=lambda: 'ufp'))
  for active, detached in ((None, False), ('udc', True)):
    monkeypatch.setattr(daemon, 'ACTIVE_UDC', active)
    monkeypatch.setattr(daemon, 'SESSION_DETACHED', False)
    monkeypatch.setattr(daemon, 'NAP', NS(asleep=True))
    assert not daemon.host_attached() and daemon.SESSION_DETACHED is detached
  monkeypatch.setattr(daemon, 'ACTIVE_UDC', None)
  monkeypatch.setattr(daemon, 'NAP', NS(asleep=False))
  assert daemon.host_attached()


def test_the_question_carries_the_program(monkeypatch, tmp_path):
  """Quotes and all of it arrive, whatever shell the Jetson's user has."""
  from tools.jetlink import v3_usb  # noqa: TID251 - top-level JetLink tools
  sudo = tmp_path / 'sudo'
  sudo.write_text(f'#!/bin/sh\nshift 2\nexec {sys.executable} "$@"\n')
  sudo.chmod(0o755)
  program = tmp_path / 'nap.py'
  program.write_text('''import json, sys
"""It's "quoted" \\n $HOME `x` %s"""
same = sys.orig_argv[-2] == open(PROGRAM).read()
print(json.dumps({"ok": True, "last": {"sleeps": 3}, "got": sys.argv, "same": same}), flush=True)
line = sys.stdin.readline()
print(json.dumps({"ok": line == "sleep\\n", "line": line}))
'''.replace('PROGRAM', repr(str(program))))
  monkeypatch.setattr(link, 'PROGRAM', program)
  monkeypatch.setattr(v3_usb, 'connect', lambda state: ('host', ['/usr/bin/env', f'PATH={tmp_path}:/usr/bin:/bin', '/bin/sh', '-c']))
  seen = []
  assert link.ask(seen.append) == {'ok': True, 'line': 'sleep\n'}
  assert seen == [{'ok': True, 'last': {'sleeps': 3}, 'got': ['-c', 'ask'], 'same': True}]
  assert link.ask(lambda answer: 'update') == {'why': 'update'}
  program.write_text('import sys\nprint(\'{"ok": true}\', flush=True)\nsys.stdin.readline()\n')
  assert link.ask(lambda answer: None) == {'why': 'error', 'sent': True}  # The word went out and no answer came: it may have heard it.
  program.write_text('import sys\nopen(PROGRAM + ".said", "a").write(sys.argv[1])\n'.replace('PROGRAM', repr(str(program))))
  link.stay()
  assert (tmp_path / 'nap.py.said').read_text() == 'stay'
  program.write_text('print(\'{"ok": false, "why": "panel"}\')\n')
  assert link.ask(seen.append) == {'ok': False, 'why': 'panel'} and len(seen) == 1
  program.write_text('')
  with pytest.raises(ValueError):
    link.ask(seen.append)


# ---- The program on the Jetson

@pytest.fixture
def jetson(tmp_path, monkeypatch):
  spec = importlib.util.spec_from_file_location('jetson_nap_program', HERE / 'jetson_v3/nap.py')
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  root = tmp_path
  world = NS(module=module, now=0., away=0., ran=[], active=set(), login='', firmware='36.5.2', wakes=[], back=1e9, asleep=0, rtc=5000,
             who='', processes='1 0 /sbin/init\n', word='sleep\n')

  def put(path, text=''):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path
  world.put = put
  for name, path in {'NOTES': 'notes.json', 'WOKEN': 'cluster/woken', 'RECEIVER': 'cluster/lock', 'UPDATE': 'update.lock', 'UNCONFIRMED': 'unconfirmed',
                     'DEVICES': 'usb', 'CONTROLLER': 'usbctl', 'CLOCKS': 'rtc', 'STATE': 'state'}.items():
    monkeypatch.setattr(module, name, root / path)
  put(root / 'state', 'freeze mem\n')
  put(root / 'cluster/x')
  put(root / 'usbctl/power/wakeup', 'enabled\n')
  put(root / 'usbctl/power/runtime_status', 'suspended\n')
  for hub in ('usb1', 'usb2'):
    put(root / f'usb/{hub}/power/runtime_status', 'suspended\n')
  world.panel = root / 'usb/1-2.4'
  for name, text in {'idVendor': '1cbe', 'idProduct': '0092', 'busnum': '1', 'devnum': '6', 'power/control': 'on'}.items():
    put(world.panel / name, text + '\n')
  for name in ('rtc0', 'rtc1'):
    put(root / f'rtc/{name}/since_epoch', '5000\n')
    put(root / f'rtc/{name}/wakealarm')

  def comma(here):
    for name, text in {'idVendor': '1209', 'idProduct': '0001', 'power/control': 'on'}.items():
      put(root / 'usb/2-2' / name, text + '\n') if here else (root / 'usb/2-2' / name).unlink(missing_ok=True)
  world.comma = comma
  comma(True)

  def run(*command):
    world.ran.append(command)
    code, text = 0, ''
    if command[:2] == ('systemctl', 'is-active'):
      code = 0 if command[-1] in world.active else 3
    elif command[0] == 'ss':
      text = world.login
    elif command[0] == 'who':
      text = world.who
    elif command[0] == 'ps':
      text = world.processes
    elif command[0] == 'nvbootctrl':
      text = f'Current version: {world.firmware}\nCapsule update status: 0\n'
    return NS(returncode=code, stdout=text)
  monkeypatch.setattr(module, 'run', run)
  read = module.read
  monkeypatch.setattr(module, 'read', lambda path: 's2idle [deep]' if str(path) == '/sys/power/mem_sleep' else read(path))
  monkeypatch.setattr(module, 'users', lambda *paths: set())
  monkeypatch.setattr(module, 'FRESH', 0)

  def sleep(seconds):
    world.now += seconds
    if world.now >= world.away:
      comma(world.now >= world.back)
  monkeypatch.setattr(module, 'time', NS(CLOCK_BOOTTIME=7, monotonic=lambda: world.now, sleep=sleep, clock_gettime=lambda clock: world.now + world.asleep))
  monkeypatch.setattr(module.os, 'sync', lambda: None)
  write = module.write

  def fake_write(path, value):
    if path != module.STATE:
      return write(path, value)
    assert value == 'mem' and not module.comma() and module.idle() and read(world.panel / 'power/control') == 'auto'
    what = world.wakes.pop(0) if world.wakes else 'comma'
    if isinstance(what, Exception):
      raise what
    alarms = [int(read(p)) for p in module.CLOCKS.glob('rtc*/wakealarm')]
    seconds = min(alarms) - world.rtc if what == 'alarm' else 100
    world.asleep += seconds
    world.rtc += seconds
    for clock in module.CLOCKS.glob('rtc*'):
      put(clock / 'since_epoch', f'{world.rtc}\n')
    if what == 'comma':
      world.back = world.now + 1
  monkeypatch.setattr(module, 'write', fake_write)
  monkeypatch.setattr(module, 'sys', NS(stdin=NS(readline=lambda: world.word)))
  monkeypatch.setattr(module, 'select', NS(select=lambda read, *_: (read if world.word is not None else [], [], [])))
  world.notes = lambda: json.loads(module.NOTES.read_text())
  return world


def test_the_program_survives_systemd_run():
  """systemd-run expands $ and % in a command."""
  text = (HERE / 'jetson_v3/nap.py').read_text()
  assert '$' not in text and '%' not in text and text.isascii()
  assert len(text) < 100_000  # one argument of a command may have 128 KB


def test_yes(jetson, capsys):
  jetson.active.add(jetson.module.UNIT)
  jetson.put(jetson.module.NOTES, '{"sleeps": 2}')
  assert jetson.module.ask('program') == {} and json.loads(capsys.readouterr().out) == {'ok': True, 'last': {'sleeps': 2}}
  assert ('systemctl', 'stop', 'hl-nap.service') in jetson.ran and jetson.module.notes() == {}  # The next nap writes its own, if it begins.
  assert jetson.ran[-1][0] == 'systemd-run' and jetson.ran[-1][-4:] == ('/usr/bin/python3', '-IBc', 'program', 'sleep')


def test_a_jetson_that_has_just_started_stays_awake(jetson, monkeypatch):
  """An update restarted it, and the errand was over about a minute later (2026-12-30, it did not wake again)."""
  monkeypatch.setattr(jetson.module, 'FRESH', 300)
  jetson.now = 299.
  with pytest.raises(jetson.module.Refused, match='started'):
    jetson.module.ask('program')
  jetson.now = 300.
  assert jetson.module.ask('program') == {} and jetson.ran[-1][0] == 'systemd-run'


@pytest.mark.parametrize('word', [None, '', 'no\n'])
def test_nothing_happens_without_the_commas_last_word(jetson, word):
  jetson.word = word
  with pytest.raises(jetson.module.Refused):
    jetson.module.ask('program')
  assert not any(command[0] == 'systemd-run' for command in jetson.ran)


SESSION = f'''1 0 /sbin/init
50 1 sshd: /usr/sbin/sshd -D -f /etc/x [listener] 0 of 10-100 startups
60 50 sshd: jetlink [priv]
61 60 sshd: jetlink@notty
62 61 /usr/bin/python3 -IB /opt/hl-cluster/tools/jetlink/jetson_v3/cluster_link.py
70 50 sshd: jetlink [priv]
71 70 sshd: jetlink@notty
72 71 sudo -n /usr/bin/python3 -IBc x ask
{os.getpid()} 72 /usr/bin/python3 -IBc x ask
80 1 [kworker/0:1]
'''


@pytest.mark.parametrize('who,more,found', [
  ('', '', False), ('jetlink  :0           2026-12-26 03:00 (:0)\n', '', False), ('jetlink  pts/0        2026-12-26 03:00 (192.168.60.1)\n', '', True),
  ('', '90 50 sshd: jetlink [priv]\n91 90 sshd: jetlink@notty\n92 91 tar -C /opt -xf -\n', True),
  ('', '90 50 sshd: jetlink [priv]\n91 90 sshd: jetlink@internal-sftp\n', True),
  ('', '90 50 sshd: jetlink [priv]\n91 90 sshd: jetlink@notty\n92 91 sh -c /usr/bin/python3 -IB /opt/x/jetson_v3/cluster_link.py\n', False),
  ('', f'90 50 sshd: jetlink [priv]\n91 90 sshd: jetlink@notty\n92 91 {cluster_link.REMOTE}\n', False),
  ('', f'90 50 sshd: jetlink [priv]\n91 90 sshd: jetlink@notty\n92 91 sh -c {cluster_link.REMOTE}\n', False),
  ('', f'90 50 sshd: jetlink [priv]\n91 90 sshd: jetlink@notty\n92 91 {cluster_link.REMOTE} x\n', True),
  ('', '90 50 sshd: jetlink [priv]\n91 90 sshd: jetlink@notty\n92 91 tail -f /tmp/cluster_link.log\n', True),
  ('', '90 50 sshd: jetlink [priv]\n91 90 sshd: jetlink@notty\n92 91 cat /opt/hl-cluster/tools/jetlink/jetson_v3/cluster_link.py\n', True),
  ('', '90 50 sshd: jetlink [priv]\n91 90 sshd: jetlink@notty\n', False)])  # The rest of a session that has ended
def test_who_else_is_logged_in(jetson, who, more, found):
  jetson.who, jetson.processes = who, SESSION + more
  assert jetson.module.strangers() is found
  assert jetson.module.busy() == ('login' if found else None)


@pytest.mark.parametrize('why', ['platform', 'wakeup', 'clock', 'firmware', 'old', 'update', 'unconfirmed', 'model', 'login', 'panel'])
def test_no(jetson, monkeypatch, why):
  module, held = jetson.module, None
  if why == 'platform':
    jetson.put(module.STATE, 'freeze')
  elif why == 'wakeup':
    jetson.put(module.CONTROLLER / 'power/wakeup', 'disabled')
  elif why == 'clock':
    for path in module.CLOCKS.glob('rtc*/since_epoch'):
      path.unlink()
  elif why == 'firmware':
    jetson.firmware = '36.4.2'
  elif why == 'old':
    jetson.firmware = 'unknown'
  elif why == 'update':
    import fcntl
    held = module.UPDATE.open('w')
    fcntl.flock(held, fcntl.LOCK_EX)
  elif why == 'unconfirmed':
    jetson.put(module.UNCONFIRMED)
  elif why == 'model':
    jetson.active.add('hl-model-build.service')
  elif why == 'login':
    jetson.login = '0 0 192.168.0.5:22 192.168.0.6:50000\n'
  elif why == 'panel':
    monkeypatch.setattr(module, 'users', lambda *paths: {5} if '/dev/bus/usb/001/006' in paths else set())
  with pytest.raises(module.Refused) as error:
    module.ask('program')
  assert str(error.value) == {'wakeup': 'platform', 'clock': 'platform', 'old': 'firmware', 'unconfirmed': 'update'}.get(why, why)
  assert not any(command[0] == 'systemd-run' for command in jetson.ran)
  if held:
    held.close()


@pytest.mark.parametrize('version,able', [('36.4.3', True), ('36.4.4', True), ('36.10.0', True), ('38.0.0', True), ('36.4.0', False), ('35.6.1', False)])
def test_the_firmware_that_falls_asleep_again(jetson, version, able):
  jetson.firmware = version
  if able:
    jetson.module.able()
  else:
    with pytest.raises(jetson.module.Refused):
      jetson.module.able()


def test_a_nap(jetson):
  jetson.away = 2.
  jetson.module.sleep()
  notes = jetson.notes()
  assert (notes['sleeps'], notes['alarms'], notes['end'], notes['error']) == (1, 0, 'comma back', None) and notes['asleep'] == 100
  assert float(jetson.module.WOKEN.read_text()) == pytest.approx(102, abs=1) and jetson.module.WOKEN.stat().st_mode & 0o777 == 0o644
  assert jetson.module.read(jetson.panel / 'power/control') == 'on'  # as it was
  assert all(jetson.module.read(path) == '0' for path in jetson.module.CLOCKS.glob('rtc*/wakealarm'))


@pytest.mark.parametrize('here', [(3., 4.), (22.5, 23.), (30.5, 31.)])
def test_a_comma_that_was_back_for_a_moment(jetson, here):
  """It wants this Jetson awake, and goes off the bus once more to try again. Never asleep after that, whatever it was busy with."""
  module, sleep = jetson.module, jetson.module.time.sleep
  jetson.away = 2.
  jetson.put(module.CONTROLLER / 'power/runtime_status', 'active\n')
  jetson.login = '0 0 192.168.0.5:22 192.168.0.6:50000\n' if here[0] == 22.5 else ''

  def sleep_and_look(seconds):
    sleep(seconds)
    if jetson.now >= 2:
      jetson.comma(here[0] <= jetson.now < here[1])
    if jetson.now > here[1]:
      jetson.login = ''
      jetson.put(module.CONTROLLER / 'power/runtime_status', 'suspended\n')
  module.time.sleep = sleep_and_look
  module.os.sync = lambda: jetson.comma(False)
  module.sleep()
  assert jetson.notes()['sleeps'] == 0 and jetson.notes()['end'] == 'comma back' and jetson.now < here[1] + 1


def test_the_comma_stayed(jetson):
  jetson.away = 1e9
  jetson.module.sleep()
  assert jetson.notes()['end'] == 'comma stayed' and jetson.notes()['sleeps'] == 0 and link.LATE + 2 < jetson.now < 21


@pytest.mark.parametrize('what', ['login', 'who', 'model', 'comma'])
def test_whatever_begins_while_the_disk_is_written(jetson, what):
  """sync can take seconds."""
  module, synced = jetson.module, []

  def sync():
    synced.append(jetson.now)
    if len(synced) > 1:
      return
    if what == 'login':
      jetson.login = '0 0 192.168.0.5:22 192.168.0.6:50000\n'
    elif what == 'who':
      jetson.who = 'jetlink  pts/0        2026-12-26 03:00 (192.168.60.1)\n'
    elif what == 'model':
      jetson.active.add('hl-model-build.service')
    else:
      jetson.comma(True)
  module.os.sync = sync
  sleep = module.time.sleep

  def later(seconds):
    sleep(seconds)
    if jetson.now > 100:
      jetson.login = jetson.who = ''
      jetson.active.clear()
  module.time.sleep = later
  module.sleep()
  if what == 'comma':
    assert jetson.notes() == {**jetson.notes(), 'sleeps': 0, 'end': 'comma back'} and len(synced) == 1
  else:
    assert jetson.notes()['sleeps'] == 1 and synced[1] > 100


def test_the_comma_takes_it_back(tmp_path):
  """systemctl stop: whatever was changed is as before."""
  script = tmp_path / 'program.py'
  script.write_text((HERE / 'jetson_v3/nap.py').read_text().replace("if __name__ == '__main__':", 'if False:') + f'''
root = Path({str(tmp_path)!r})
NOTES, DEVICES, CLOCKS = root / 'notes', root / 'usb', root / 'rtc'
comma = lambda: print('waiting', flush=True) or True
sleep()
''')
  for name, text in {'usb/1-2.4/idVendor': '1cbe', 'usb/1-2.4/power/control': 'on', 'rtc/rtc0/wakealarm': '7000', 'rtc/rtc0/since_epoch': '5000'}.items():
    (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
    (tmp_path / name).write_text(text)
  with subprocess.Popen([sys.executable, script], stdout=subprocess.PIPE, text=True) as process:
    assert process.stdout.readline() == 'waiting\n' and (tmp_path / 'usb/1-2.4/power/control').read_text() == 'auto'
    process.terminate()
    assert process.wait(5) == 0
  assert (tmp_path / 'usb/1-2.4/power/control').read_text() == 'on' and (tmp_path / 'rtc/rtc0/wakealarm').read_text() == '7000'


def test_the_alarm_of_somebody_else_stays(jetson):
  """And a question changes nothing at all."""
  module = jetson.module
  clock = jetson.put(module.CLOCKS / 'rtc0/wakealarm', '5300')
  module.able()
  assert clock.read_text() == '5300' and module.read(module.CLOCKS / 'rtc1/wakealarm') == ''
  jetson.wakes = ['alarm', 'comma']
  slept = []
  write = module.write
  module.write = lambda path, value: (slept.append(module.alarms()) if path == module.STATE else None, write(path, value))
  module.sleep()
  assert [min(alarms.values()) for alarms in slept] == [5300, 5300 + 1800]
  assert clock.read_text() == '0'  # It has gone off.


@pytest.mark.parametrize('at', [1., 30.])
def test_the_alarm_that_somebody_sets_meanwhile_stays(jetson, at):
  """While it still waits for the comma to leave, or between two tries."""
  module, sleep = jetson.module, jetson.module.time.sleep
  clock = module.CLOCKS / 'rtc0/wakealarm'
  if at == 30:
    jetson.away, jetson.wakes = 2., ['alarm', 'comma']
    jetson.put(module.CONTROLLER / 'power/runtime_status', 'active\n')
  else:
    jetson.away = 1e9
  done = []

  def sleep_and_set(seconds):
    sleep(seconds)
    if jetson.now >= at and not done:
      done.append(1)
      clock.write_text('8000')
    if jetson.now > at:
      jetson.put(module.CONTROLLER / 'power/runtime_status', 'suspended\n')
  module.time.sleep = sleep_and_set
  module.sleep()
  assert done and clock.read_text() == '8000' and jetson.notes()['end'] == ('comma back' if at == 30 else 'comma stayed')
  assert module.read(module.CLOCKS / 'rtc1/wakealarm') == ('0' if at == 30 else '')


def test_a_nap_that_did_not_begin_leaves_the_clocks_alone(jetson, monkeypatch):
  module, write = jetson.module, jetson.module.write
  jetson.away = 1e9
  jetson.put(module.CLOCKS / 'rtc0/wakealarm', '6200')
  written = []
  monkeypatch.setattr(module, 'write', lambda path, value: (written.append(path.name), write(path, value)))
  module.sleep()
  assert 'wakealarm' not in written and 'control' in written


def test_a_comma_that_arrives_while_the_alarm_is_set(jetson, monkeypatch):
  """It has the Jetson, so it does not signal again."""
  module, set_alarm = jetson.module, jetson.module.set_alarm

  def set_and_arrive(seconds):
    result = set_alarm(seconds)
    if seconds:
      jetson.comma(True)
      jetson.back = 0.
    return result
  monkeypatch.setattr(module, 'set_alarm', set_and_arrive)
  module.sleep()
  assert jetson.notes()['sleeps'] == 0 and jetson.notes()['end'] == 'comma back'


def test_a_comma_that_is_gone_for_a_moment_at_the_last_look(jetson, monkeypatch):
  """It came while the disk was written, and signals once more."""
  module, set_alarm = jetson.module, jetson.module.set_alarm
  monkeypatch.setattr(module.os, 'sync', lambda: jetson.comma(True))

  def set_and_leave(seconds):
    if seconds:
      jetson.comma(False)
    return set_alarm(seconds)
  monkeypatch.setattr(module, 'set_alarm', set_and_leave)
  module.sleep()
  assert jetson.notes()['sleeps'] == 0 and jetson.notes()['end'] == 'comma back'


@pytest.mark.parametrize('again', [False, True])
@pytest.mark.parametrize('writes', [0, 1, 2])
def test_taken_back_while_the_alarm_is_set(jetson, monkeypatch, writes, again):
  module, write, done = jetson.module, jetson.module.write, []
  clock = jetson.put(module.CLOCKS / 'rtc0/wakealarm', '8000')
  if again:  # The try before did not get to sleep.
    module.set_alarm(1780)
    assert clock.read_text() == '6780'

  def taken_back(path, value):
    if path == clock and len(done) == writes == 0:
      done.append(None)
      raise SystemExit
    write(path, value)
    if path == clock:
      done.append(value)
      if len(done) == writes:
        raise SystemExit
  monkeypatch.setattr(module, 'write', taken_back)
  with pytest.raises(SystemExit):
    module.sleep()
  assert len(done) > writes and clock.read_text() == '8000'


def test_an_alarm_that_goes_off_now(jetson):
  """One clock, and it would be over before the Jetson sleeps: then nothing looks for the comma every half hour."""
  module, sleep, slept = jetson.module, jetson.module.time.sleep, []
  (module.CLOCKS / 'rtc1/since_epoch').unlink()
  (module.CLOCKS / 'rtc1/wakealarm').unlink()
  jetson.put(module.CLOCKS / 'rtc0/wakealarm', '5003')

  def sleep_with_the_clock(seconds):
    sleep(seconds)
    jetson.put(module.CLOCKS / 'rtc0/since_epoch', str(int(5000 + jetson.now)))
    jetson.rtc = int(5000 + jetson.now)
  module.time.sleep = sleep_with_the_clock
  write = module.write
  module.write = lambda path, value: (slept.append(min(module.alarms().values()) - jetson.rtc) if path == module.STATE else None, write(path, value))
  module.sleep()
  assert slept == [1800] and jetson.now > 3 and jetson.notes()['error'] is None


def test_every_half_hour_it_looks_for_the_comma(jetson):
  jetson.wakes = ['alarm', 'alarm', 'comma']
  jetson.module.sleep()
  notes = jetson.notes()
  assert (notes['sleeps'], notes['alarms'], notes['end']) == (3, 2, 'comma back') and notes['asleep'] == 1800 * 2 + 100
  assert jetson.now < 40 and jetson.module.WOKEN.exists()


def test_the_alarm_does_not_light_the_panel(jetson):
  jetson.wakes = ['alarm']
  jetson.back = 5.
  jetson.module.sleep()
  assert jetson.notes()['end'] == 'comma back' and not jetson.module.WOKEN.exists()


def test_it_never_sleeps_with_a_busy_usb(jetson):
  jetson.put(jetson.module.CONTROLLER / 'power/runtime_status', 'active\n')
  jetson.back = 90.
  jetson.module.sleep()
  notes = jetson.notes()
  assert notes['end'] == 'comma back' and notes['sleeps'] == 0 and '1-2.4' in notes['error']
  assert jetson.module.read(jetson.panel / 'power/control') == 'on'


@pytest.mark.parametrize('times,limit', [(2, 45), (3, 85), (5, 165)])
def test_a_refused_suspend_is_tried_again_and_again(jetson, times, limit):
  """Awake it would empty the battery."""
  assert jetson.module.REST == 600
  jetson.module.REST = 40
  jetson.wakes = [OSError(16, 'busy')] * times
  jetson.module.sleep()
  assert jetson.notes()['end'] == 'comma back' and jetson.notes()['sleeps'] == 1 and 'busy' in jetson.notes()['error']
  assert limit - 10 < jetson.now < limit


def test_somebody_who_logs_in_while_the_usb_becomes_idle(jetson):
  jetson.put(jetson.module.CONTROLLER / 'power/runtime_status', 'active\n')
  sleep = jetson.module.time.sleep

  def later(seconds):
    sleep(seconds)
    if 1 < jetson.now < 100:
      jetson.login = '0 0 192.168.0.5:22 192.168.0.6:50000\n'
      jetson.put(jetson.module.CONTROLLER / 'power/runtime_status', 'suspended\n')
    else:
      jetson.login = ''
  jetson.module.time.sleep = later
  jetson.module.sleep()
  assert jetson.notes()['sleeps'] == 1 and jetson.now > 100


def test_no_alarm_no_sleep(jetson):
  for path in jetson.module.CLOCKS.glob('rtc*/since_epoch'):
    path.unlink()
  jetson.back = 90.
  jetson.module.sleep()
  assert jetson.notes()['end'] == 'comma back' and jetson.notes()['sleeps'] == 0 and 'clock' in jetson.notes()['error']


def test_work_that_began_meanwhile_comes_first(jetson):
  jetson.active.add('hl-model-build.service')
  sleep = jetson.module.time.sleep

  def end(seconds):
    sleep(seconds)
    if jetson.now > 200:
      jetson.active.clear()
  jetson.module.time.sleep = end
  jetson.module.sleep()
  assert jetson.notes()['sleeps'] == 1 and jetson.now > 200


def test_the_last_receiver_of_the_display_is_ended(jetson, monkeypatch):
  killed = []
  monkeypatch.setattr(jetson.module, 'users', lambda *paths: {41, 42} if paths == (str(jetson.module.RECEIVER),) else set())

  def kill(pid, number):
    killed.append((pid, number))
    if pid == 41:
      raise ProcessLookupError
  monkeypatch.setattr(jetson.module.os, 'kill', kill)
  jetson.module.sleep()
  assert sorted(killed) == [(41, signal.SIGTERM), (42, signal.SIGTERM)] and jetson.notes()['sleeps'] == 1


@pytest.mark.parametrize('action', ['ask', 'notes'])
def test_an_answer_is_one_line_of_json(action):
  done = subprocess.run([sys.executable, '-IBc', (HERE / 'jetson_v3/nap.py').read_text(), action], stdin=subprocess.DEVNULL,
                        capture_output=True, text=True, timeout=20)
  answer = json.loads(done.stdout)
  assert done.stdout.count('\n') == 1 and answer == ({'ok': False, 'why': answer.get('why'), **({'error': answer['error']} if 'error' in answer else {})}
                                                     if action == 'ask' else {'ok': True, 'last': {}})


# ---- The display's data

def test_the_display_comes_back_without_a_new_login(monkeypatch, tmp_path):
  import socket
  monkeypatch.setattr(cluster_link, 'LINK', tmp_path / 'link')
  command = ['ssh', '-p', '2222', '-b', '192.168.60.1', 'jetlink@192.168.60.2']
  assert not cluster_link.awake_again(command)
  stages, tries = ['nap', 'nap', 'nap', 'wake'], []

  def sleep(seconds):
    if stages:
      (tmp_path / 'link').write_text(json.dumps({'preparation': {'stage': stages.pop(0)}}))
  sleep(0)
  monkeypatch.setattr(cluster_link.time, 'sleep', sleep)

  def create_connection(address, timeout, source):
    tries.append((address, source))
    if len(tries) < 4:
      raise OSError('unreachable')
    return NS(close=lambda: None)
  monkeypatch.setattr(socket, 'create_connection', create_connection)
  assert cluster_link.awake_again(command) and len(tries) == 4 and tries[0] == (('192.168.60.2', 2222), ('192.168.60.1', 0))
  stages[:] = ['nap', 'wake']
  sleep(0)
  assert not cluster_link.awake_again(None) and not stages and len(tries) == 4  # It waits for the end, and logs in as always.
  now = [0.]
  monkeypatch.setattr(cluster_link.time, 'monotonic', lambda: now[0])

  def nowhere(address, timeout, source):
    now[0] += timeout
    raise OSError('unreachable')
  monkeypatch.setattr(socket, 'create_connection', nowhere)
  stages[:] = ['nap', 'wake']
  sleep(0)
  assert not cluster_link.awake_again(command) and 4.5 < now[0] < 6  # It has another address now, and has to be looked for.
