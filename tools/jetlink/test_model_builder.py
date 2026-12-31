"""Models that are made ready before the Jetson changes to them. No network, USB, Jetson or live settings."""
import errno
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import threading
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.common import jetson_models as choices
from openpilot.selfdrive.modeld.jetlink import builder as subject, orin, orin_download

A, B, C = [m['sha'] for m in choices.MODELS.values() if m.get('comma') or 'export' in m][:3]
PEER = {'protocol': 3, 'backend': 'trt', 'device': 'NVIDIA Orin', 'ssikssik_n16': 1, 'loaded': C}


class Remote:
  """build_model.py as the builder sees it"""

  def __init__(self, car):
    self.car, self.engines, self.calls, self.fail, self.during, self.here = car, {C}, [], {}, lambda action: None, None

  def __call__(self, check):
    if 'login' in self.fail:
      raise subject.NoLogin('refused')
    return NS(call=lambda *args, **more: self.call(check, *args, **more))

  def call(self, check, action, sha=None, size=0, data=(), said=lambda value: None, sign=lambda: b'.', timeout=0):
    self.calls.append(action)
    self.sign = sign
    self.during(action)
    check()
    if action in self.fail:
      raise subject.Failed(self.fail[action])
    if action == 'receive':
      self.file, self.here = b''.join(data), sha
    elif action == 'build':
      said({'stage': 'build', 'fraction': .5})
      check()
      self.engines.add(sha)
    elif action == 'renew':
      said({'stage': 'build', 'fraction': .5})
      check()
      if sign() != b'r':
        raise subject.Failed('later')
      said({'stage': 'restart', 'fraction': None})
      self.car.connected = False
      check()
    return {'here': sha == self.here}


@pytest.fixture
def car(tmp_path, monkeypatch):
  """A parked comma with a Jetson. Time passes only while something waits."""
  car = NS(connected=True, parked=True, driving=False, network='wifi', now=1000., said=[], downloads=[], error=None, link={},
           on_report=lambda: None)
  car.wanted = True
  monkeypatch.setattr(choices, 'forgetting_wanted', lambda: car.wanted)
  for name in ('ROOT', 'FILES', 'MIRROR', 'WORK', 'RENEW'):
    monkeypatch.setattr(choices, name, tmp_path / name.lower())
  monkeypatch.setattr(choices, 'connected', lambda: car.connected)
  monkeypatch.setattr(choices, 'parked', lambda: car.parked)
  monkeypatch.setattr(choices.jetlink_status, '_snapshot', lambda: (0, {}, car.link, {}))
  monkeypatch.setattr(subject.shutil, 'disk_usage', lambda path: NS(total=100e9, free=90e9))
  monkeypatch.setattr(subject.orin_download, 'mirror_url', lambda: None)

  def model_file(row, check, report, mirror=None, cache=None):
    path = cache / (row['sha'] + '.onnx')
    if not path.is_file():
      car.downloads.append(row['sha'])
      for part in (0., .5, 1.):
        report('download', part)
        car.on_report()
        check()
      if car.error:
        raise car.error
      path.write_bytes(b'onnx of ' + row['sha'].encode())
    report('verify', None)
    return path

  def sleep(seconds):
    car.now += seconds

  monkeypatch.setattr(subject.orin_download, 'model_file', model_file)
  car.remote = Remote(car)
  car.builder = subject.Builder(car.remote, clock=lambda: car.now, sleep=sleep, network=lambda: car.network, driving=lambda: car.driving)
  say = car.builder.say

  def record(stage, fraction=None):
    say(stage, fraction)
    car.now += 1  # Every report also asks whether to go on.
    if car.said[-1:] != [stage]:
      car.said.append(stage)
  car.builder.say = record
  car.file = lambda sha: choices.FILES / (sha + '.onnx')
  choices.set_held([C])
  return car


def test_downloads_go_where_the_mirror_and_the_daemon_look():
  assert choices.FILES == orin_download.CACHE  # orin_download also runs alone on the home server, so it has its own copy.


def test_the_list_keeps_its_order_and_its_failures(car):
  for sha in (B, A):
    choices.set_ahead(sha)
  choices.set_ahead(B, 'memory')
  assert list(choices.ahead().items()) == [(B, 'memory'), (A, '')] and choices.jobs() == [(A, None)]
  choices.set_ahead(B)  # again
  assert choices.jobs() == [(B, None), (A, None)]
  choices.set_ahead(B, None)
  choices.set_ahead(A, None)
  assert choices.ahead() == {} and not (choices.ROOT / 'ahead').exists()
  with pytest.raises(ValueError):
    choices.set_ahead('f' * 64)
  (choices.ROOT / 'ahead').write_text('[broken')
  assert choices.ahead() == {}


def test_a_model_of_the_list_is_downloaded_in_a_drive_and_built_in_park(car):
  car.connected = car.parked = False
  car.driving = True
  choices.set_ahead(A)
  assert choices.builder_wanted()
  before = car.now
  car.builder.step()
  assert car.file(A).is_file() and car.remote.calls == [] and choices.ahead() == {A: ''}
  assert car.now - before > choices.MODELS[A]['size'] / subject.DRIVING_RATE * .9  # slowly
  assert choices.next_job() == (None, None)
  assert choices.web_status()['ahead'] == [{'sha': A, 'failed': '', 'here': True}]
  car.connected = True
  assert choices.next_job() == (None, None)
  car.parked, car.driving = True, False
  assert choices.builder_wanted()
  car.builder.step()
  assert car.remote.calls == ['here', 'receive', 'build'] and car.remote.file == b'onnx of ' + A.encode()
  assert choices.held() == [C, A] and choices.ahead() == {} and not car.file(A).exists()
  assert car.downloads == [A] and choices.next_job() == (None, None)
  car.builder.step()
  assert car.builder.shown is None


def test_the_choice_is_made_ready_first_and_keeps_its_file(car):
  choices.set_ahead(B)
  choices.schedule(A)
  request = choices.read('requested')
  assert choices.jobs() == [(A, request), (B, None)]
  car.builder.step()
  assert choices.held() == [C, A] and car.file(A).is_file() and choices.selection()[1] == request  # The daemon still has to load it.
  assert json.loads(choices.WORK.read_text())['request'] == request['id']
  assert choices.jobs() == [(B, None)]


def test_an_engine_that_is_already_there_needs_nothing(car):
  choices.set_ahead(C)
  choices.schedule(C)
  assert choices.jobs() == [] and not choices.builder_wanted() and choices.web_status()['ahead'] == []


def test_nothing_is_downloaded_for_a_choice_before_a_jetson_says_that_it_lacks_it(car):
  car.connected = False
  choices.schedule(A)
  assert choices.next_job() == (None, None) and not choices.builder_wanted()
  car.connected = True
  assert choices.next_job()[0] == A


def test_a_download_goes_on_when_the_jetson_goes_off(car, monkeypatch):
  choices.schedule(A)

  def off():
    car.connected = False
    assert choices.builder_wanted()
  car.on_report = off
  car.builder.step()
  assert car.file(A).is_file() and not choices.builder_wanted()


@pytest.mark.parametrize('same', [False, True])
def test_a_choice_made_meanwhile(car, same):
  choices.set_ahead(A)
  sha = A if same else B
  car.on_report = lambda: choices.selection()[1] or choices.schedule(sha)
  car.builder.step()
  if same:  # goes on, and the daemon sees that it is the one it waits for
    assert car.downloads == [A] and car.builder.shown['request'] == choices.read('requested')['id'] and car.file(A).is_file()
    assert A in choices.held()
  else:
    assert car.downloads == [A] and car.remote.calls == [] and choices.ahead() == {A: ''}
    car.builder.step()
    assert car.downloads == [A, B] and B in choices.held()


@pytest.mark.parametrize('why', ['park', 'cable', 'removed'])
@pytest.mark.parametrize('when', ['receive', 'build'])
def test_it_ends_at_once(car, why, when):
  def happen(action):
    if action == when:
      if why == 'park':
        car.parked = False
      elif why == 'cable':
        car.connected = False
      else:
        choices.set_ahead(A, None)
        car.now += 1
  choices.set_ahead(A)
  car.remote.during = happen
  car.builder.step()
  assert car.remote.calls[-1] == when and A not in choices.held()
  assert choices.ahead() == ({} if why == 'removed' else {A: ''}) and car.file(A).is_file()
  assert not choices.builder_wanted()
  if when != 'receive' and why != 'removed':  # The next time it need not be sent again.
    car.connected = car.parked = True
    car.remote.during = lambda action: None
    car.builder.step()
    assert car.remote.calls.count('receive') == 1 and A in choices.held() and car.downloads == [A]


@pytest.mark.parametrize('chosen', [False, True])
@pytest.mark.parametrize('action,stage', [('receive', 'disk'), ('build', 'memory'), ('build', 'build')])
def test_a_failure_is_shown_and_not_repeated(car, chosen, action, stage):
  choices.schedule(A) if chosen else choices.set_ahead(A)
  car.remote.fail = {action: stage}
  car.builder.step()
  status = choices.web_status()
  if chosen:
    assert (status['failed'], status['failure'], status['pending']) == (A, stage, None)
  else:
    assert status['ahead'] == [{'sha': A, 'failed': stage, 'here': True}]
  assert not choices.builder_wanted()


def test_a_failure_never_marks_a_newer_choice(car):
  choices.schedule(A)

  def change(action):
    if action == 'build':
      choices.schedule(B)
  car.remote.during, car.remote.fail = change, {'build': 'build'}
  car.builder.job = choices.next_job()
  with pytest.raises((subject.Failed, subject.Stopped)):
    car.builder.make()
  car.builder.failed('build', 'x')
  assert choices.selection()[1]['sha'] == B


def test_no_room_on_the_comma(car, monkeypatch):
  monkeypatch.setattr(subject.shutil, 'disk_usage', lambda path: NS(total=100e9, free=2e9))
  choices.set_ahead(A)
  car.builder.step()
  assert car.downloads == [] and choices.ahead() == {A: 'space'}


def test_a_broken_download_is_tried_three_times_with_pauses(car):
  car.error = OSError(errno.ENETUNREACH, 'no route')
  choices.set_ahead(A)
  before = car.now
  for _ in range(5):
    car.builder.step()
  assert car.downloads == [A] * 3 and choices.ahead() == {A: 'download'} and car.now - before > 180
  assert 'pause' in car.said


def test_it_waits_for_the_internet(car):
  car.network = 'none'
  choices.set_ahead(A)
  wait = car.builder.wait

  def online(stage, seconds):
    wait(stage, seconds)
    car.network = 'wifi'
  car.builder.wait = online
  car.builder.step()
  assert car.said[:2] == ['check', 'offline'] and A in choices.held()


@pytest.mark.parametrize('chosen', [False, True])
def test_without_a_login_the_server_builds_the_choice(car, chosen):
  choices.schedule(A) if chosen else choices.set_ahead(A)
  car.remote.fail = {'login': True}
  car.builder.step()
  car.builder.step()
  wait, seen = car.builder.wait, []

  def leave(stage, seconds):
    if stage != 'pause':
      seen.append(stage)
      wait(stage, seconds)
      if chosen:
        assert not orin.Builder().has(choices.read('requested'))
      car.parked = len(seen) < 3
  car.builder.wait = leave
  car.builder.step()
  assert seen == ['server' if chosen else 'login'] * 3 and car.downloads == [A]
  assert (choices.selection()[1] is not None) if chosen else choices.ahead() == {A: ''}


def test_it_keeps_off_while_the_server_prepares_a_model(car):
  choices.set_ahead(A)
  car.link = {'state': 'loading', 'preparation': {'stage': 'load'}}
  car.builder.step()
  assert car.remote.calls == car.downloads == []
  car.link['preparation']['stage'] = 'waiting'
  car.builder.step()
  assert A in choices.held()


# ---- The daemon's side

def test_the_daemon_leaves_a_choice_to_the_builder(car, monkeypatch):
  now = [100.]
  monkeypatch.setattr(orin.time, 'monotonic', lambda: now[0])
  waiting = orin.Builder()
  monkeypatch.setattr(orin, 'builder', waiting)
  choices.schedule(A)
  request = choices.read('requested')
  assert waiting.has(request) and not orin.needs_switch()
  assert not waiting.has(request, [A])
  for _ in range(200):  # As long as it says what it does
    now[0] += 1
    choices.WORK.write_text(json.dumps({'sha': A, 'request': request['id'], 'stage': 'build', 'updated': now[0]}))
    assert waiting.has(request)
  for _ in range(24):
    now[0] += 1
    assert waiting.has(request)
  for _ in range(2):
    now[0] += 4
    waiting.has(request)
  assert not waiting.has(request) and orin.needs_switch()  # It died: the old way.
  now[0] += 30
  assert waiting.has(request)  # Not asked for a while, because the car drove. The builder gets its time again.
  choices.set_held([A], more=True)
  assert not waiting.has(request) and orin.needs_switch()
  choices.set_held([])  # A server that does not know the new engine after all must not send the two in circles.
  assert not waiting.has(request) and orin.needs_switch()
  choices.schedule(B)
  assert waiting.has(choices.read('requested'))


def test_the_present_model_is_loaded_while_the_choice_is_made_ready(car, monkeypatch):
  monkeypatch.setattr(orin.builder, 'has', lambda request, known=(): request['sha'] not in known)
  request = choices.schedule(C) or choices.read('requested')
  choices.approve(request, 'x')
  choices.schedule(A)
  peer = orin.wait_for_choice(NS(state=lambda: {'loaded': C}), PEER, lambda: True, lambda *a: pytest.fail('waited'))
  assert peer['loaded'] == C and choices.selection()[1]['sha'] == A
  assert not orin.needs_switch()


def test_the_list_goes_on_while_the_choice_waits_for_park(car):
  choices.schedule(A)
  choices.set_ahead(B)
  car.parked = False
  car.builder.step()
  assert car.downloads == [A] and choices.next_job()[0] == B
  car.builder.step()
  assert car.downloads == [A, B] and car.remote.calls == [] and choices.next_job() == (None, None)


def test_a_new_choice_comes_before_the_list(car):
  choices.set_ahead(B)
  car.on_report = lambda: choices.selection()[1] or choices.schedule(A)
  car.builder.step()
  assert car.downloads == [B] and not car.file(B).is_file() and choices.ahead() == {B: ''}
  assert choices.next_job()[0] == A


def test_being_interrupted_is_no_failed_download(car):
  car.connected = False
  for _ in range(4):
    choices.set_ahead(B)
    car.on_report = lambda: choices.set_ahead(B, None)
    car.builder.step()
  choices.set_ahead(B)
  car.on_report = lambda: None
  car.builder.step()
  assert car.downloads == [B] * 5 and choices.ahead() == {B: ''} and car.file(B).is_file()


def test_a_chosen_model_of_the_list_fails_once(car):
  choices.set_ahead(A)
  choices.schedule(A)
  car.remote.fail = {'build': 'build'}
  car.builder.step()
  assert choices.web_status()['failed'] == A and choices.ahead() == {A: 'build'}
  assert not choices.builder_wanted() and car.remote.calls.count('build') == 1


@pytest.mark.parametrize('chosen,ignition,restart', [(True, True, b'r'), (False, True, b'.'), (False, False, b'r'), (False, None, b'.')])
def test_only_for_the_choice_or_with_the_ignition_off_the_server_may_restart(car, monkeypatch, chosen, ignition, restart):
  monkeypatch.setattr(choices, 'ignition_off', lambda: None if ignition is None else not ignition)
  choices.schedule(A) if chosen else choices.set_ahead(A)
  signs = []
  car.remote.during = lambda action: signs.append(car.remote.sign()) if action == 'build' else None
  car.builder.step()
  assert signs == [restart] and A in choices.held()


def test_a_choice_taken_back_no_longer_restarts_the_server(car, monkeypatch):
  monkeypatch.setattr(choices, 'ignition_off', lambda: False)
  choices.set_ahead(A)
  choices.schedule(A)
  signs = []

  def during(action):
    if action == 'build':
      signs.append(car.remote.sign())
      choices.schedule(None)  # At the same moment: not what was looked up up to half a second ago.
      signs.append(car.remote.sign())
  car.remote.during = during
  car.builder.step()
  assert signs == [b'r', b'.']


def test_nor_does_one_that_is_no_longer_wanted(car, monkeypatch):
  monkeypatch.setattr(choices, 'ignition_off', lambda: False)
  choices.schedule(A)

  def during(action):
    if action == 'build':
      choices.schedule(None)
      with pytest.raises(subject.Stopped):
        car.remote.sign()
      raise subject.Stopped
  car.remote.during = during
  car.builder.step()
  assert A not in choices.held()


def test_short_memory_is_tried_again_later(car, monkeypatch):
  monkeypatch.setattr(choices, 'ignition_off', lambda: False)
  choices.set_ahead(A)
  car.remote.fail = {'build': 'later'}
  before = car.now
  while car.remote.calls.count('build') < 2:
    car.builder.step()
  assert choices.ahead() == {A: ''} and 60 <= car.now - before < 90 and choices.builder_wanted() and 'later' in car.said
  car.remote.fail = {}
  while choices.builder_wanted():
    car.builder.step()
  assert A in choices.held()


def test_short_memory_for_the_first_does_not_stop_the_others(car, monkeypatch):
  monkeypatch.setattr(choices, 'ignition_off', lambda: False)
  choices.set_ahead(A)
  choices.set_ahead(B)
  call = car.remote.call

  def short(check, action, sha=None, *args, **more):
    if action == 'build' and sha == A:
      raise subject.Failed('later')
    return call(check, action, sha, *args, **more)
  car.remote.call = short
  before = car.now
  car.builder.step()
  car.builder.step()
  assert B in choices.held() and car.downloads == [A, B] and car.now - before < 30


def test_a_model_that_waits_is_chosen(car, monkeypatch):
  """jetlinkd hears at once that the builder is on it. Otherwise it would cut the present model off after 25 s."""
  monkeypatch.setattr(choices, 'ignition_off', lambda: False)
  choices.set_ahead(A)
  car.remote.fail = {'build': 'later'}
  car.builder.step()
  chosen, sleep = [], car.builder.sleep

  def choose(seconds):
    sleep(seconds)
    if not chosen:
      choices.schedule(A)
      chosen.append(car.now)
  car.builder.sleep = choose
  car.builder.step()
  assert car.now - chosen[0] <= 1 and json.loads(choices.WORK.read_text())['request'] == choices.read('requested')['id']
  car.remote.fail, signs = {}, []
  car.remote.during = lambda action: signs.append(car.remote.sign()) if action == 'build' else None
  car.builder.step()
  assert A in choices.held() and signs == [b'r'] and choices.ahead() == {}


def test_what_a_broken_download_left_counts_as_room(car, monkeypatch):
  left = choices.FILES / 'tmpleft'
  left.mkdir(parents=True)
  monkeypatch.setattr(subject.shutil, 'disk_usage', lambda path: NS(total=100e9, free=2e9 if left.exists() else 90e9))
  choices.set_ahead(A)
  car.builder.step()
  assert car.downloads == [A] and A in choices.held()


# ---- Files that two programs use

def test_one_download_at_a_time_and_no_leftovers(car):
  left = choices.FILES / 'tmpleft'
  left.mkdir(parents=True)
  (left / 'part').write_bytes(b'x')
  order, inside = [], threading.Event()

  def other():
    inside.wait(5)
    with choices.download_lock(lambda: order.append('asked') if 'asked' not in order else None):
      order.append('second')
  thread = threading.Thread(target=other)
  thread.start()
  with choices.download_lock(lambda: None):
    assert not left.exists()
    inside.set()
    time.sleep(.3)
    order.append('first')
  thread.join(5)
  assert order == ['asked', 'first', 'second']


def test_only_a_fresh_report_counts(car):
  choices.WORK.write_text(json.dumps({'sha': A, 'request': None, 'stage': 'download', 'fraction': .2, 'updated': time.monotonic()}))
  assert choices.web_status()['work'] == {'sha': A, 'stage': 'download', 'fraction': .2}
  now = time.monotonic()
  for value in ({'sha': A, 'updated': now - 6}, {'sha': A, 'updated': now + 60}, {'sha': 'x', 'updated': now}, {'sha': A}, []):
    choices.WORK.write_text(json.dumps(value))
    assert choices.work() == {} and choices.web_status()['work'] is None


# ---- Engines from before they could forget a lane change

def test_an_old_engine_is_built_anew_without_a_download(car, monkeypatch):
  """And the restart of the server, which ends the call, is not repeated if it did not help."""
  off = [False]
  monkeypatch.setattr(choices, 'ignition_off', lambda: off[0])
  choices.set_renewal(C, '')
  assert choices.jobs() == [(C, None)] and choices.builder_wanted()
  car.parked = False
  assert not choices.builder_wanted()
  car.parked = True
  car.builder.step()  # The driver is still there: it is built, and waits.
  assert car.remote.calls == ['renew'] and choices.renewals() == {C: ''} and car.builder.later == {C: car.now + 60}
  car.now += 61
  off[0] = True
  car.builder.step()
  assert car.remote.calls == ['renew'] * 2 and choices.renewals() == {C: 'built'} and not car.downloads and choices.ahead() == {}
  assert car.said == ['check', 'parse', 'build', 'check', 'parse', 'build', 'load']
  car.connected = True
  assert choices.jobs() == [] and not choices.builder_wanted()


def test_only_for_those_who_want_it_and_after_everything_else(car):
  choices.set_renewal(C, '')
  car.wanted = False
  assert choices.jobs() == []
  car.wanted = True
  choices.set_ahead(B)
  choices.schedule(A)
  assert [sha for sha, _ in choices.jobs()] == [A, B, C]
  choices.set_held([A, B])
  assert choices.jobs() == []  # The Jetson no longer has it.
  choices.set_renewal(A, 'failed')
  assert choices.jobs() == [] and choices.renewals() == {C: '', A: 'failed'}


@pytest.mark.parametrize('how', ['renew', 'login'])
def test_an_engine_that_cannot_be_renewed_is_left_alone(car, how):
  car.remote.fail = {how: 'build'}
  choices.set_renewal(C, '')
  for _ in range(4):
    car.builder.step()
  assert choices.renewals() == {C: 'failed'} and choices.ahead() == {} and choices.jobs() == []
  assert choices.selection() == (None, None, None) and car.remote.calls.count('renew') <= 1


def test_an_engine_that_ran_out_of_memory_is_tried_three_times(car):
  car.remote.fail = {'renew': 'memory'}
  choices.set_renewal(C, '')
  before = car.now
  for tries in (1, 2):
    car.builder.step()
    assert car.remote.calls.count('renew') == tries and choices.renewals() == {C: ''}
  assert car.now - before >= 180
  car.builder.step()
  assert choices.renewals() == {C: 'failed'} and choices.jobs() == [] and not car.builder.tries


# ---- The program on the Jetson, for real except for its server and systemd

BINARY = """#!/bin/sh
sleep .2; echo "I main: parse 100.0%"; echo "I main: build 50.00%"
while [ -e {root}/hold ]; do sleep .05; done
[ -e {root}/broken ] && echo "ERROR $(cat {root}/broken)" && exit 1
name=$(basename "$2" | cut -c1-16).trt10.3.0.Orin-sm87
mkdir -p "$6/engines"; echo plan > "$6/engines/$name.plan"; cp "$2" {root}/built
echo '{{"onnx": "other", "spec": {{"sha256": "other", "nbytes": 1, "frame_skip": 4}}}}' > "$6/engines/$name.json"; echo more >> "$6/engines/timing.trt10.cache"
"""
SYSTEMCTL = """#!/bin/sh
case "$1" in
  is-active) kill -0 $(cat {root}/pid) 2>/dev/null;;
  stop) kill $(cat {root}/pid) 2>/dev/null; rm -f {root}/pid; echo stop >> {root}/did;;
  restart) echo restart >> {root}/did; [ -e {root}/leaky ] || echo "MemAvailable: 6000000 kB" > {root}/meminfo;;
esac
"""
RUN = """#!/bin/sh
echo "$*" >> {root}/did
[ "$(cat {root}/drop)" = 1 ] && echo dropped >> {root}/did
while :; do case "$1" in --quiet|--property=*) shift;; --unit) shift 2;; *) break;; esac; done
"$@" > {root}/data/jetlink-build/log 2>&1 & echo $! > {root}/pid
"""


@pytest.fixture
def jetson(tmp_path, monkeypatch):
  root, tools = tmp_path / 'jetson', tmp_path / 'bin'
  for folder in (root / 'data/jetlink/engines', root / 'data/jetlink/models', tools):
    folder.mkdir(parents=True)
  (root / 'meminfo').write_text('MemTotal: 7600000 kB\nMemAvailable: 6000000 kB\n')
  (root / 'data/jetlink/engines/timing.trt10.cache').write_text('old\n')
  for name, text in {'sudo': '#!/bin/sh\nshift\nexec "$@"\n', 'systemctl': SYSTEMCTL, 'systemd-run': RUN, 'server': BINARY}.items():
    (tools / name).write_text(text.replace('{root}', str(root)).replace('{{', '{').replace('}}', '}'))
    (tools / name).chmod(0o755)
  text = subject.PROGRAM.read_text()
  for old, new in {'/mnt/data/jetlink': f'{root}/data/jetlink', '/opt/jetlink/current/bin/jetlink-server': f'{tools}/server',
                   '/proc/sys/vm/drop_caches': f'{root}/drop', '/proc/meminfo': f'{root}/meminfo', '/run/hl-model-build': f'{root}/hl-model-build', 'comma.listen(10)': 'comma.listen(.1)'}.items():
    assert old in text
    text = text.replace(old, new)
  program = tmp_path / 'build_model.py'
  program.write_text(text)
  monkeypatch.setattr(subject, 'PROGRAM', program)
  # Like ssh: what is killed here is not the program there. That sees its input close.
  command = ['/usr/bin/env', f'PATH={tools}:{os.environ["PATH"]}', '/bin/sh', '-c', 'eval "$0"; exit $?']
  data = os.urandom(3 << 20)
  return NS(root=root, data=data, sha=hashlib.sha256(data).hexdigest(), cache=root / 'data/jetlink', work=root / 'data/jetlink-build',
            did=lambda: (root / 'did').read_text() if (root / 'did').exists() else '',
            connect=lambda check=lambda: None: subject.Jetson(check, lambda state: (None, command)))


def test_files_give_their_memory_back_before_a_build(jetson):
  remote = jetson.connect()
  remote.call('receive', jetson.sha, len(jetson.data), data=[jetson.data])
  remote.call('build', jetson.sha, said=lambda value: None)
  assert jetson.did().count('dropped') == 1


def test_a_model_is_built_beside_the_server(jetson):
  link, said = jetson.connect(), []
  assert link.call('here', jetson.sha) == {'ok': True, 'here': False}
  link.call('receive', jetson.sha, len(jetson.data), data=[jetson.data[:1 << 20], jetson.data[1 << 20:]])
  assert link.call('here', jetson.sha) == {'ok': True, 'here': True}
  link.call('build', jetson.sha, said=said.append)
  assert said[0]['stage'] in ('parse', 'build')
  name = jetson.sha[:16] + '.trt10.3.0.Orin-sm87'
  assert sorted(p.name for p in (jetson.cache / 'engines').iterdir()) == sorted([name + '.json', name + '.plan', 'timing.trt10.cache'])
  assert (jetson.cache / 'engines/timing.trt10.cache').read_text() == 'old\nmore\n'
  assert (jetson.cache / f'models/{jetson.sha[:16]}.onnx').read_bytes() == jetson.data and not jetson.work.exists()
  assert '--property=LimitCORE=1' in jetson.did() and '--property=OOMScoreAdjust=1000' in jetson.did() and 'restart' not in jetson.did()


def program():
  spec = importlib.util.spec_from_file_location('build_model', subject.PROGRAM)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


def small_model(keeps, kind=1):
  """The part of a driving model that takes the desires, as an ONNX file. keeps: whether the model has their history or the server."""
  bm = program()
  f, node, tensor = bm.field, bm.node, bm.tensor

  def value(name, shape):
    return f(1, name) + f(2, f(1, f(1, kind) + f(2, b''.join(f(1, f(1, size)) for size in shape))))
  if keeps:
    nodes = [node('Reshape', ['desire', 'row'], 'now'), node('Slice', ['state_desire_q', 'one', 'end', 'zero'], 'before'),
             node('Identity', ['before'], 'kept'), node('Identity', ['now'], 'latest')]
    takes, gives = {'desire': [8], 'state_desire_q': [6, 1, 8]}, {'kept': [5, 1, 8], 'latest': [1, 1, 8]}
  else:
    nodes, takes, gives = [node('Identity', ['desire_pulse'], 'outputs')], {'desire_pulse': [1, 5, 8]}, {'outputs': [1, 5, 8]}
  numbers = [tensor('row', [3], [1, 1, 8], 7), tensor('zero', [1], [0], 7), tensor('one', [1], [1], 7), tensor('end', [1], [6], 7)]
  graph = b''.join((*nodes, f(2, 'small'), *numbers, *(f(11, value(*at)) for at in takes.items()), *(f(12, value(*at)) for at in gives.items())))
  return f(1, 9) + f(7, graph) + f(8, f(1, '') + f(2, 20))


@pytest.mark.parametrize('kind, number', [(1, 'float32'), (10, 'float16')])
@pytest.mark.parametrize('keeps', [True, False])
def test_the_copy_forgets_what_came_before(tmp_path, keeps, kind, number):
  np, runtime = pytest.importorskip('numpy'), pytest.importorskip('onnxruntime')
  (tmp_path / 'model').write_bytes(small_model(keeps, kind))
  program().forgetful(tmp_path / 'model', tmp_path / 'copy')
  first, copy = (runtime.InferenceSession((tmp_path / name).read_bytes(), providers=['CPUExecutionProvider']) for name in ('model', 'copy'))
  assert [(i.name, i.shape, i.type) for i in first.get_inputs()] == [(i.name, i.shape, i.type) for i in copy.get_inputs()]
  rng = np.random.default_rng(1)
  for told in [None, 0, 2, 4]:  # how many steps ago
    history = (rng.random((6 if keeps else 5, 8)) < .4).astype(number)
    history[:, 0] = 0
    now = np.eye(8, dtype=number)[3]
    if keeps:
      now[0], wanted = told == 0, history * (told != 0)
      values, expected = ({'desire': now, 'state_desire_q': h[:, None]} for h in (history, wanted))
      expected['desire'] = np.eye(8, dtype=number)[3]
      if told:
        continue  # This model is told in the frame itself.
    else:
      wanted = history.copy()
      if told is not None:
        wanted[:5 - told], history[4 - told, 0] = 0, 1
      values, expected = {'desire_pulse': history[None]}, {'desire_pulse': wanted[None]}
    for a, b in zip(copy.run(None, values), first.run(None, expected), strict=True):
      assert np.array_equal(a, b)


def test_the_server_knows_the_copy_as_the_original(jetson):
  data = small_model(True)
  sha = hashlib.sha256(data).hexdigest()
  link = jetson.connect()
  link.call('receive', sha, len(data), data=[data])
  link.call('build', sha)
  name = sha[:16] + '.trt10.3.0.Orin-sm87'
  assert (jetson.root / 'built').read_bytes() not in (data, b'')
  assert json.loads((jetson.cache / 'engines' / (name + '.json')).read_text()) == {
    'onnx': sha[:16] + '.onnx', 'forgets': 1, 'spec': {'sha256': sha, 'nbytes': len(data), 'frame_skip': 4}}
  assert (jetson.cache / 'engines' / (name + '.plan')).is_file() and (jetson.cache / f'models/{sha[:16]}.onnx').read_bytes() == data
  assert not jetson.work.exists() and 'restart' not in jetson.did()


@pytest.mark.parametrize('engine', ['old', 'new', 'unlike all others', 'without its model'])
def test_the_engine_of_a_model_that_is_there_is_built_anew(jetson, engine):
  data = jetson.data if engine == 'unlike all others' else small_model(False)
  sha = hashlib.sha256(data).hexdigest()
  name = sha[:16] + '.trt10.3.0.Orin-sm87'
  if engine != 'without its model':
    (jetson.cache / f'models/{sha[:16]}.onnx').write_bytes(data)
  (jetson.cache / f'engines/{name}.plan').write_text('there')
  about = jetson.cache / f'engines/{name}.json'
  about.write_text(json.dumps({'forgets': 1} if engine == 'new' else {}))
  link, said = jetson.connect(), []
  if engine in ('unlike all others', 'without its model'):
    with pytest.raises(subject.Failed) as error:
      link.call('renew', sha, sign=lambda: b'r')
    assert error.value.stage == ('build' if engine == 'unlike all others' else 'upload')
    assert about.read_text() == '{}' and 'server build' not in jetson.did() and 'restart' not in jetson.did()
    return
  with pytest.raises(subject.Failed) as error:
    link.call('renew', sha)
  assert error.value.stage == 'later' and 'restart' not in jetson.did() and json.loads(about.read_text())['forgets'] == 1
  link.call('renew', sha, said=said.append, sign=lambda: b'r')
  assert said == [{'stage': 'restart', 'fraction': None}] and jetson.did().split()[-1] == 'restart'
  assert jetson.did().count('server build') == (engine == 'old')  # not a second time
  assert (jetson.cache / f'engines/{name}.plan').read_text() == ('plan\n' if engine == 'old' else 'there')
  assert (jetson.cache / f'models/{sha[:16]}.onnx').read_bytes() == data and not list(jetson.work.iterdir())


def test_the_server_starts_anew_though_the_comma_hangs_up(jetson):
  data = small_model(False)
  sha = hashlib.sha256(data).hexdigest()
  for name, what in ((f'models/{sha[:16]}.onnx', data), (f'engines/{sha[:16]}.trt10.3.0.Orin-sm87.plan', b'new'),
                     (f'engines/{sha[:16]}.trt10.3.0.Orin-sm87.json', b'{"forgets": 1}')):
    (jetson.cache / name).write_bytes(what)
  process = subprocess.Popen([sys.executable, '-c', subject.PROGRAM.read_text(), 'renew', sha], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                             env={**os.environ, 'PATH': f'{jetson.root.parent}/bin:{os.environ["PATH"]}'})
  while not select.select([process.stdout], [], [], .1)[0]:
    process.stdin.write(b'r')
    process.stdin.flush()
  assert json.loads(process.stdout.readline())['stage'] == 'restart'
  process.send_signal(signal.SIGHUP)
  process.stdin.close()
  process.stdout.close()
  process.wait(20)
  assert jetson.did().split()[-1] == 'restart'


def test_the_latest_engine_counts(tmp_path):
  """That of an earlier TensorRT may still be there."""
  (tmp_path / 'engines').mkdir()
  assert program().engine(tmp_path) is None
  for at, version in ((2, '10.3.0'), (3, '10.4.0'), (1, '10.2.0'), (4, '10.5.0')):
    note = tmp_path / f'engines/{A[:16]}.trt{version}.Orin-sm87.json'
    note.write_text('{}')
    os.utime(note, (at, at))
    if at < 4:  # The plan of the last one is not there yet.
      note.with_suffix('.plan').touch()
  assert [path.name for path in program().engine(tmp_path, A)] == [f'{A[:16]}.trt10.4.0.Orin-sm87.{end}' for end in ('plan', 'json')]


def test_a_damaged_upload_is_not_used(jetson):
  link = jetson.connect()
  with pytest.raises(subject.Failed) as error:
    link.call('receive', jetson.sha, len(jetson.data), data=[jetson.data[:-1] + b'!'])
  assert error.value.stage == ('upload' if jetson.data[-1:] != b'!' else '')
  with pytest.raises(subject.Failed) as error:
    link.call('build', jetson.sha)
  assert error.value.stage == 'upload' and not list((jetson.work / 'models').iterdir())


def test_the_build_ends_with_the_connection(jetson):
  (jetson.root / 'hold').touch()
  link = jetson.connect()
  link.call('receive', jetson.sha, len(jetson.data), data=[jetson.data])
  seen = []

  def check():
    if seen:
      raise subject.Stopped
  with pytest.raises(subject.Stopped):
    jetson.connect(check).call('build', jetson.sha, said=seen.append)
  end = time.monotonic() + 10
  while 'stop' not in jetson.did().split('build')[-1] and time.monotonic() < end:
    time.sleep(.05)
  assert not (jetson.root / 'pid').exists()
  assert not list(jetson.cache.rglob('*.json')) and link.call('here', jetson.sha)['here']


@pytest.mark.parametrize('why,stage', [('out of memory', 'memory'), ('CUDA_ERROR_OUT_OF_MEMORY', 'memory'), ('unknown layer', 'build')])
def test_a_failed_build_says_why(jetson, why, stage):
  (jetson.root / 'broken').write_text(why)
  link = jetson.connect()
  link.call('receive', jetson.sha, len(jetson.data), data=[jetson.data])
  with pytest.raises(subject.Failed, match=why) as error:
    link.call('build', jetson.sha)
  assert error.value.stage == stage


def test_it_reports_once_a_second(jetson):
  """Not once for every sign of the other side."""
  (jetson.root / 'hold').touch()
  link, said = jetson.connect(), []
  link.call('receive', jetson.sha, len(jetson.data), data=[jetson.data])

  def heard(value):
    said.append(time.monotonic())
    if len(said) == 3:
      (jetson.root / 'hold').unlink()
  link.call('build', jetson.sha, said=heard)
  assert 1.8 < said[2] - said[0] < 4 and len(said) < 7


@pytest.mark.parametrize('leaky', [False, True])
def test_a_server_that_grew_is_restarted_once(jetson, leaky):
  """The first call is cut off by the restart, as the link goes with it."""
  (jetson.root / 'meminfo').write_text('MemAvailable: 1500000 kB\n')
  if leaky:
    (jetson.root / 'leaky').touch()
  link = jetson.connect()
  link.call('receive', jetson.sha, len(jetson.data), data=[jetson.data])
  for _ in range(3):
    if leaky:
      with pytest.raises(subject.Failed) as error:
        link.call('build', jetson.sha, sign=lambda: b'r')
      assert error.value.stage == 'memory'
    else:
      link.call('receive', jetson.sha, len(jetson.data), data=[jetson.data])
      link.call('build', jetson.sha, sign=lambda: b'r')
  assert jetson.did().split().count('restart') == 1


def test_the_server_stays_when_nobody_waits(jetson):
  (jetson.root / 'meminfo').write_text('MemAvailable: 1500000 kB\n')
  link = jetson.connect()
  link.call('receive', jetson.sha, len(jetson.data), data=[jetson.data])
  with pytest.raises(subject.Failed) as error:
    link.call('build', jetson.sha)
  assert error.value.stage == 'later' and 'restart' not in jetson.did() and link.call('here', jetson.sha)['here']
  assert [path.name for path in (jetson.work / 'models').iterdir()] == [jetson.sha + '.onnx']  # And no copy is written every minute.


def test_the_reason_of_a_refused_upload_arrives(jetson):
  """The Jetson answers and leaves while the file is still being sent."""
  size = 300 << 20
  text = subject.PROGRAM.read_text()
  assert text.count('4 * size + (2 << 30)') == 1
  subject.PROGRAM.write_text(text.replace('4 * size + (2 << 30)', '1 << 60'))
  with pytest.raises(subject.Failed) as error:
    jetson.connect().call('receive', jetson.sha, size, data=(bytes(1 << 20) for _ in range(size >> 20)))
  assert error.value.stage == 'disk'


@pytest.mark.parametrize('how', ['silence', 'term', 'never', 'during the restart'])
def test_no_build_without_the_comma(jetson, how):
  """A cable that is pulled closes nothing on the Jetson for a minute."""
  (jetson.root / 'hold').touch()
  link = jetson.connect()
  link.call('receive', jetson.sha, len(jetson.data), data=[jetson.data])
  text = subject.PROGRAM.read_text()
  assert text.count('SILENT = 5') == 1
  text = text.replace('SILENT = 5', 'SILENT = 1.5').replace('comma.listen(.1)', 'comma.listen(2)')
  if how == 'during the restart':
    (jetson.root / 'meminfo').write_text('MemAvailable: 1500000 kB\n')
  process = subprocess.Popen([sys.executable, '-c', text, 'build', jetson.sha],
                             env={**os.environ, 'PATH': f'{jetson.root.parent}/bin:{os.environ["PATH"]}'}, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
  if how != 'never':
    time.sleep(.5)
    process.stdin.write(b'r')
    process.stdin.flush()
  line = json.loads(process.stdout.readline())
  if how in ('never', 'during the restart'):
    assert line['stage'] == 'build' and 'gone' in line['error'] and 'systemd-run' not in jetson.did() and 'server' not in jetson.did().split('restart')[-1]
  else:
    assert 'ok' not in line and (jetson.root / 'pid').exists()
  if how == 'term':
    process.terminate()
  try:
    process.wait(15)
  finally:
    process.kill()
  assert not (jetson.root / 'pid').exists() and jetson.did().split()[-1] == 'stop'


def test_no_answer_is_not_a_failure_of_the_model(jetson, monkeypatch):
  (jetson.root.parent / 'bin/sudo').write_text('#!/bin/sh\nexit 1\n')
  with pytest.raises(subject.NoLogin):
    jetson.connect().call('here', jetson.sha)

  def refuse(state):
    raise RuntimeError('not paired')
  with pytest.raises(subject.NoLogin):
    subject.Jetson(lambda: None, refuse)


def test_the_program_runs_on_the_python_of_the_jetson():
  source = subject.PROGRAM.read_text()
  compile(source, 'build_model.py', 'exec')
  assert 'openpilot' not in source.split('import contextlib', 1)[1] and Path(subject.PROGRAM).name == 'build_model.py'
  assert len(source.encode()) < 100_000  # It is one argument of a command: Linux allows 128 KiB.
