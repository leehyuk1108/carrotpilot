"""The Jetson is updated after the comma, by itself."""
import asyncio
import contextlib
import importlib
from pathlib import Path
import sys
import types

import pytest

PACKAGE = types.ModuleType('hl_jetson_setup_features')
PACKAGE.__path__ = [str(Path(__file__).resolve().parents[2] / 'openpilot/selfdrive/carrot/server/features')]
sys.modules.setdefault(PACKAGE.__name__, PACKAGE)
auto = importlib.import_module(PACKAGE.__name__ + '.jetson_auto_update')

OLD, NEW = 'a' * 40, 'b' * 40


class World:
  """A comma with a Jetson. The answers of the root helper come from here."""

  def __init__(self, tmp_path):
    self.path = str(tmp_path / 'state' / 'auto.json')
    self.now, self.place, self.head, self.manager, self.paired = 1000., None, NEW, NEW, True
    self.needed, self.blockers, self.refuse, self.start_refuse, self.job, self.disk = True, [], None, None, None, None
    self.calls, self.woken, self.busy, self.during, self.cut, self.started = [], 0, False, None, False, 'one'
    self.boot()

  def boot(self):
    self.auto = auto.AutoUpdate(asyncio.Lock(), self.path, lambda: self.now, lambda: self.place, lambda: self.head, lambda: self.manager,
                                lambda: self.paired, lambda tool: self.job if tool == 'update' else self.disk,
                                self.helper, self.rouse, self.repo, lambda: self.cut, lambda: self.started)

  def rouse(self):
    self.woken += 1

  @contextlib.contextmanager
  def repo(self):
    if self.busy:
      raise auto.RepoBusyError('x')
    yield

  async def helper(self, tool, action, body=None):
    self.calls.append(action)
    if action == 'auto':
      self.stopped_by = body['by']
    else:
      assert body is None
    if action == 'check' and self.during:
      self.during()  # what happens while the comma asks the Jetson
    refuse = self.refuse if action == 'check' else self.start_refuse
    if refuse:
      raise auto.HelperError(refuse, '') if isinstance(refuse, str) else refuse
    if action == 'auto':
      self.job = {'state': 'running'}
    return {'ok': True, 'needed': self.needed, 'jetson': {'blockers': self.blockers}}

  @property
  def tries(self):
    return self.auto.state['tries'].get(self.auto.state['commit'], 0)

  def stay(self, place, seconds):
    """Something else goes on, and the car is watched meanwhile."""
    self.place = place
    for _ in range(int(seconds / auto.WATCH)):
      self.auto.settled()
      self.now += auto.WATCH

  def run(self, seconds):
    async def steps():
      for _ in range(int(seconds / auto.CHECK)):
        await self.auto.step()
        self.now += auto.CHECK
    asyncio.run(steps())

  def end(self, code=None):
    self.job = {'state': 'error', 'code': code} if code else {'state': 'done'}
    self.needed = self.needed and code is not None


@pytest.fixture
def world(tmp_path):
  return World(tmp_path)


def test_it_is_installed_once_when_the_car_is_off_and_never_while_driving(world):
  world.run(600)
  assert world.calls == [] and world.auto.plan() == 'stop'
  world.place = 'off'
  world.run(25)
  assert world.calls == [] and world.auto.plan() == 'soon'
  world.run(20)
  assert world.calls == ['check', 'auto'] and world.woken == 1
  world.run(300)
  assert world.calls == ['check', 'auto']  # It runs.
  world.end()
  world.run(5000)
  assert world.calls == ['check', 'auto', 'check']
  assert world.auto.state == {'commit': NEW, 'tries': {}, 'result': 'current', 'looks': 0, 'mute': 0, 'at': 'off', 'boot': 'one'}
  assert world.auto.plan() is None
  world.boot()
  world.run(5000)
  assert len(world.calls) == 3  # Also after a restart, until the next version.
  world.head = world.manager = OLD
  world.run(100)
  assert world.calls[3:] == ['check'] and world.auto.state['commit'] == OLD


def test_it_waits_for_the_restart_that_starts_the_new_version(world):
  world.place, world.manager = 'off', OLD
  world.run(600)
  assert world.calls == [] and world.auto.plan() == 'restart'
  world.manager = NEW
  world.boot()
  world.run(60)
  assert world.calls == ['check', 'auto']


@pytest.mark.parametrize('restart', [False, True])
def test_a_jetson_with_power_from_the_ignition_gets_it_in_p(world, restart):
  world.place, world.refuse = 'off', 'connection'
  world.run(400)  # The last look was a moment ago.
  assert world.calls == ['check'] * auto.LOOKS and world.auto.plan() == 'park' and world.tries == 0  # Nobody there: no endless looking.
  if restart:
    world.boot()
    assert world.auto.plan() == 'park'
  world.place, world.refuse = 'parked', None
  world.run(55)
  assert len(world.calls) == auto.LOOKS
  world.run(20)
  assert world.calls[auto.LOOKS:] == ['check', 'auto']


def test_a_comma_that_turns_itself_off_after_five_minutes_knows_by_then(world):
  world.place, world.refuse = 'off', 'connection'
  world.run(300)
  assert world.auto.plan() == 'park'
  world.boot()
  world.place, world.refuse = 'parked', None
  world.run(70)
  assert world.calls[-2:] == ['check', 'auto']


def test_the_others_are_not_updated_during_a_short_stop_in_p(world):
  world.place = 'parked'
  world.run(590)
  assert world.calls == [] and world.auto.plan() == 'stop'
  world.place = 'off'  # The ignition goes off, which is the better time.
  world.run(40)
  assert world.calls == ['check', 'auto']


def test_a_car_whose_comma_goes_off_with_the_ignition_gets_it_in_p_too(world):
  world.place = 'parked'
  world.run(300)  # The comma has just restarted with the new version, and nothing is known yet.
  assert world.calls == [] and world.auto.plan() == 'stop'
  world.boot()
  world.cut, world.place = True, None
  world.run(100)
  assert world.calls == [] and world.auto.plan() == 'park'
  world.place = 'parked'
  world.run(55)
  assert world.calls == [] and world.auto.plan() == 'soon'
  world.run(20)
  assert world.calls == ['check', 'auto']


def test_the_looks_begin_anew_with_the_next_start_of_the_comma(world):
  """Codex review 2026-12-30: no answer for a long time in P, the power goes, and the car stands in P again right after the start."""
  world.place, world.refuse = 'parked', 'connection'
  world.run(1500)
  assert world.calls == ['check'] * auto.LOOKS and world.auto.plan() is None
  world.boot()
  assert world.auto.plan() is None, "only the server has restarted"
  world.started, world.cut, world.refuse = 'two', True, None
  world.boot()
  world.run(75)
  assert world.calls[auto.LOOKS:] == ['check', 'auto']
  world.end('car')
  world.run(10)
  world.boot()
  assert world.auto.state['looks'] == 1


def test_an_unknown_car_gets_it_in_a_long_stop(world):
  world.place = 'parked'
  world.run(620)
  assert world.calls == ['check', 'auto']


@pytest.mark.parametrize('record, cut', [({'cause': 'power_loss'}, True), ({'cause': 'unexpected', 'powerOn': 'CBL (external power supply)'}, True),
                                         ({'cause': 'unexpected', 'powerOn': "PON1 (secondary PMIC) and 'warm' boot"}, False),
                                         ({'cause': 'unexpected'}, False), ({'cause': 'reboot', 'powerOn': 'CBL'}, False),
                                         ({'cause': 'low_voltage'}, False), ({'cause': 'offroad_timeout'}, False), ({}, False), (None, False)])
def test_how_the_comma_went_off_tells_whether_it_keeps_its_power(monkeypatch, record, cut):
  params = types.ModuleType('openpilot.common.params')
  params.Params = lambda: types.SimpleNamespace(get={'LastRestart': record}.get)
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', params)
  assert auto.power_was_cut() is cut


def test_a_driver_who_leaves_costs_no_try(world):
  world.place = 'off'
  world.run(40)
  world.place = None
  world.end('car')
  world.run(600)
  assert world.tries == 0 and world.auto.looks() == 0 and world.calls == ['check', 'auto']
  world.place, world.start_refuse = 'off', 'car'  # The ignition comes on between the two.
  world.run(35)
  assert world.tries == 0 and world.calls[2:] == ['check', 'auto']


def test_after_three_failures_the_owner_decides(world):
  world.place = 'off'
  for n in range(1, auto.TRIES + 1):
    world.run(auto.AGAIN + 60)
    assert world.calls == ['check', 'auto'] * n
    if n == 2:
      world.boot()  # The comma restarts while it runs: the try counts.
      world.end('stopped')
    else:
      world.end('unconfirmed')
  world.run(10000)
  assert world.calls == ['check', 'auto'] * auto.TRIES and world.auto.state['result'] == 'failed' and world.auto.plan() is None


@pytest.mark.parametrize('installed', [True, False])
def test_an_end_that_nobody_saw_counts_too(world, installed):
  world.place = 'off'
  for _ in range(6):  # The comma goes off in the middle of every one.
    world.run(auto.AGAIN + 60)
    world.job = None
    if installed and world.calls.count('auto') == auto.TRIES:
      world.needed = False
    world.boot()
  world.run(5000)
  assert world.calls == ['check', 'auto'] * auto.TRIES + ['check']
  assert world.auto.state['result'] == ('current' if installed else 'failed')


@pytest.mark.parametrize('happens', [
  lambda w: setattr(w, 'place', 'parked'),  # The ignition is on now, in P.
  lambda w: setattr(w, 'place', None),
  lambda w: setattr(w, 'head', OLD),  # The comma was updated.
  lambda w: setattr(w, 'start_refuse', 'leaving'),  # The comma restarts.
  lambda w: setattr(w, 'busy', True),  # Git is at work.
])
def test_what_changes_during_the_look_stops_the_start(world, happens):
  world.place, world.during = 'off', lambda: happens(world)
  world.run(60)
  assert world.job is None and world.tries == 0


def test_the_wait_in_p_begins_anew_after_the_ignition(world):
  world.place, world.during = 'off', lambda: setattr(world, 'place', 'parked')
  world.run(35)
  assert world.calls == ['check']
  world.during = None
  world.run(580)
  assert world.calls == ['check']
  world.run(40)
  assert world.calls == ['check', 'check', 'auto']


def test_driving_during_the_look_is_a_new_stop_in_p(world):
  world.place = 'parked'
  world.during = lambda: (world.stay(None, 20), world.stay('parked', 5))  # P, D and P again
  world.run(610)
  assert world.calls == ['check']
  world.during = None
  world.run(570)
  assert world.calls == ['check']
  world.run(40)
  assert world.calls == ['check', 'check', 'auto']


def test_the_watch_and_the_steps_run_side_by_side(monkeypatch):
  seen, gate = [], asyncio.Event()

  async def step():
    seen.append('step')
    await gate.wait()  # A look that takes long

  async def scenario():
    task = asyncio.create_task(auto.loop(types.SimpleNamespace(settled=lambda: seen.append('car') or 1 / 0, step=step)))
    await asyncio.sleep(.1)
    task.cancel()
    await asyncio.wait({task})
    assert task.cancelled()
  monkeypatch.setattr(auto, 'WATCH', .01)
  asyncio.run(scenario())
  assert seen.count('step') == 1 and seen.count('car') > 3


def test_a_failure_is_counted_in_one_piece(world, monkeypatch):
  """The power goes after any write to the file: there is no fourth installation."""
  world.place = 'off'
  written, save = [], world.auto.save
  monkeypatch.setattr(world.auto, 'save', lambda **value: (save(**value), written.append(dict(world.auto.state['tries']))))
  for _ in range(auto.TRIES):
    world.run(auto.AGAIN + 60)
    world.end('unconfirmed')
  world.run(1000)
  counts = [value.get(NEW, 0) for value in written]
  assert counts == sorted(counts) and counts[-1] == auto.TRIES


def test_a_version_that_failed_is_known_when_it_comes_back(world):
  world.place = 'off'
  for version, installed in ((NEW, False), (OLD, True), (NEW, False)):
    world.head = world.manager = version
    world.job, world.needed = None, True
    before = world.calls.count('auto')
    for _ in range(auto.TRIES + 1):
      world.run(auto.AGAIN + 60)
      if world.job:
        world.end(None if installed else 'unconfirmed')
  assert world.calls.count('auto') == before == auto.TRIES + 1 and world.auto.state['result'] == 'failed'


@pytest.mark.parametrize('happens', ['restart', 'silence'])
def test_the_looks_count_over_a_restart_of_the_server_and_a_moment_without_the_car(world, happens):
  world.place, world.blockers = 'off', ['unconfirmed']
  for _ in range(6):
    world.run(4000)
    if happens == 'restart':
      world.boot()
    else:
      world.stay(None, 20)
      world.place = 'off'
  assert world.calls == ['check'] * auto.LOOKS
  world.stay(None, 70)  # Driven
  world.place = 'off'
  world.run(40)
  assert len(world.calls) == auto.LOOKS + 1


def test_a_cable_that_comes_off_every_time_ends_too(world):
  world.place = 'off'
  for _ in range(8):
    world.run(3000)
    if world.job and world.job['state'] == 'running':
      world.end('connection')
    world.stay(None, 70)
    world.place = 'off'
  assert world.calls.count('auto') == auto.TRIES and world.auto.state['result'] == 'failed'


def test_a_wrong_moment_is_not_asked_about_all_night(world):
  world.place = 'off'
  for n in range(20):  # Mobile data, and the program for the Jetson is not here yet.
    world.run(2000)
    if world.job:
      world.end('mobile')
      world.job['n'] = n
  assert world.calls == ['check', 'auto'] * auto.LOOKS and world.tries == 0
  world.place = None
  world.run(70)
  world.place = 'off'
  world.run(60)
  assert len(world.calls) == 2 * auto.LOOKS + 2  # At the next stop it is.


def test_a_broken_helper_does_not_go_on_forever(world):
  world.place, world.refuse = 'off', ValueError('x')
  world.run(20000)
  assert world.calls == ['check'] * auto.TRIES and world.auto.state['result'] == 'failed'


@pytest.mark.parametrize('error', [TimeoutError(), OSError('x')])
def test_a_start_without_an_answer_counts_once(world, error):
  """Codex review 2026-12-30: it was counted before it began, and again as a failure."""
  world.place, world.start_refuse = 'off', error
  world.run(60)
  assert world.calls == ['check', 'auto'] and world.tries == 1
  world.run(20000)
  assert world.calls.count('auto') == world.tries == auto.TRIES and world.auto.state['result'] == 'failed'


@pytest.mark.parametrize('restart', [False, True])
def test_only_silence_in_a_row_means_no_power(world, restart):
  """Codex review 2026-12-30: a busy Jetson that missed one question got the short wait in P."""
  world.place, world.refuse = 'off', 'preparing'
  world.run(40)
  world.refuse = 'connection'
  world.run(130)
  if restart:
    world.boot()
  assert world.calls == ['check'] * 2 and not world.auto.state.get('silent')
  world.run(200)
  assert len(world.calls) == 3 and world.auto.state['silent']


@pytest.mark.parametrize('place, wait', [('off', 30), ('parked', 600)])
def test_only_the_stop_that_was_waited_for_counts(world, place, wait):
  """Codex review 2026-12-30: this server hung for 8.5 s, and D and P again were not seen. The manager knows since when the car stands, and
  the start is refused when that is later than the beginning of the wait."""
  world.stay(None, 50)
  began = world.now
  world.place = place
  world.run(wait + 20)
  assert world.calls == ['check', 'auto'] and began <= world.stopped_by <= began + auto.CHECK


def test_an_answer_with_the_ignition_off_takes_back_that_it_has_no_power(world):
  """Codex review 2026-12-30: silent twice, then there, and the installation ends for another reason. P gets the long wait."""
  world.place, world.refuse = 'off', 'connection'
  world.run(130)
  assert world.auto.state['silent'] and world.auto.plan() == 'park'
  world.refuse = None
  world.run(130)
  assert world.calls[2:] == ['check', 'auto'] and not world.auto.state['silent']
  world.end('mobile')
  world.run(10)
  world.place = 'parked'
  world.run(500)
  assert len(world.calls) == 4
  world.run(200)
  assert world.calls[4:] == ['check', 'auto']


@pytest.mark.parametrize('code', ['memory', 'preparing'])
def test_an_answer_between_two_silences_is_no_silence(world, code):
  """Codex review 2026-12-30: no answer, then a look that worked and an installation that failed, then no answer again."""
  world.place, world.refuse = 'off', 'connection'
  world.run(40)
  assert world.calls == ['check'] and world.auto.state['mute'] == 1
  world.refuse = None
  world.run(70)
  assert world.calls[1:] == ['check', 'auto']
  world.end(code)
  world.needed, world.refuse = True, 'connection'
  world.run(auto.AGAIN + 60)
  assert world.calls[3] == 'check' and world.auto.state['mute'] == 1 + (code == 'preparing') and not (code == 'memory' and world.auto.state.get('silent'))


@pytest.mark.parametrize('blockers, result, calls', [(['protected'], 'blocked', 1), (['unconfirmed', 'protected'], 'blocked', 1),
                                                     (['unconfirmed'], None, auto.LOOKS)])
def test_a_jetson_that_may_not_be_updated_is_left_alone(world, blockers, result, calls):
  world.place, world.blockers = 'off', blockers
  world.run(20000)
  assert world.calls == ['check'] * calls and world.auto.state.get('result') == result and world.tries == 0


def test_it_keeps_out_of_the_way(world):
  world.place, world.disk = 'off', {'state': 'running'}  # An SSD is being made.
  world.run(600)
  assert world.calls == []
  world.disk, world.job = None, {'state': 'running'}  # The owner pressed the button.
  world.run(600)
  assert world.calls == []
  world.job, world.paired = None, False
  world.run(600)
  assert world.calls == [] and not Path(world.path).exists()


def test_a_new_version_during_an_update_gets_its_own_check(world):
  world.place = 'off'
  world.run(40)
  world.head = world.manager = OLD
  world.run(60)
  assert world.calls == ['check', 'auto']
  world.end()
  world.run(60)
  assert world.calls == ['check', 'auto', 'check'] and world.auto.state['commit'] == OLD and world.auto.state['result'] == 'current'


def test_a_damaged_file_counts_as_none(world):
  Path(world.path).parent.mkdir()
  for text in ('', '[]', '{"commit": 1}', '{"commit": "x", "tries": 1}'):
    Path(world.path).write_text(text)
    assert auto.load(world.path) == {}


OFF = {'allowed': True, 'started': False, 'ignition': False, 'ignition_heard': True, 'parked': False}
IN_P = {**OFF, 'ignition': True, 'started': True, 'parked': True}


@pytest.mark.parametrize('state, age, off, stopped, standing', [
  (OFF, 0, True, True, 'off'), ({**OFF, 'ignition_heard': False}, 0, True, True, None),  # No panda answers: nobody knows.
  (IN_P, 0, False, True, 'parked'), ({**IN_P, 'parked': False, 'allowed': False}, 0, False, False, None), ({**IN_P, 'allowed': False}, 0, False, False, None),
  (OFF, 3, False, False, None), (IN_P, 3, False, False, None), ({}, 0, False, False, None), ([], 0, False, False, None), (None, 0, False, False, None)])
def test_what_the_manager_says_about_the_car(monkeypatch, state, age, off, stopped, standing):
  from tools.jetlink import v3_usb  # noqa: TID251
  looks = []

  def look(path):
    looks.append(path)
    if state is None:
      raise OSError
    return {**state, 't': v3_usb.time.monotonic() - age} if isinstance(state, dict) else state
  monkeypatch.setattr(v3_usb.management, 'read_json', look)
  for function, expected in ((v3_usb.offroad, off), (v3_usb.stopped, stopped), (v3_usb.standing, standing)):
    looks.clear()
    assert function() == expected and len(looks) == 1  # One look: D may follow P at any moment.
