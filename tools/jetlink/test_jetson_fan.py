"""The Jetson's fan, slower or faster than NVIDIA's table. No USB, Jetson or live settings."""
import importlib.util
from pathlib import Path
import re
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.modeld.jetlink import fan as link

HERE = Path(__file__).parent
spec = importlib.util.spec_from_file_location('jetson_fan', HERE / 'jetson_v3/fan.py')
fan = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fan)

# Orin NX and Orin Nano (margins to 105 C), and a table with temperatures
MARGIN = """POLLING_INTERVAL 2

<FAN 1>
	TMARGIN ENABLED
	FAN_GOVERNOR cont {
		STEP_SIZE 10
	}
	FAN_PROFILE quiet {
		#TEMP 	HYST	PWM	RPM
		0	0	255	6000
		10	0	255	6000
		11	0	187	4000
		31	0	187	4000
		70	0 	0	0
		105	0 	0 	0
	}
	FAN_PROFILE cool {
		#TEMP 	HYST	PWM	RPM
		0	0	255	6000
		35	0	255	6000
		70	0 	0	0
		105	0 	0 	0
	}
	THERMAL_GROUP 0 {
		GROUP_MAX_TEMP 105
		#Thermal-Zone Coeffs Max-Temp
		CPU-therm 20,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0 0
	}
	FAN_DEFAULT_CONTROL close_loop
	FAN_DEFAULT_PROFILE quiet
"""
DEGREES = """<FAN 1>
	TMARGIN DISABLED
	FAN_PROFILE quiet {
		0	0	0	0
		46	8	130	2850
		60	8	160	3660
		68	7	200	4600
		76	7	255	6000
		108	0	255	6000
	}
"""


def speeds(text, name='quiet', margin=True):
  """RPM and PWM at a temperature."""
  body = re.search(r'FAN_PROFILE ' + name + r' \{\n(.*?)\n\t\}', text, re.S)[1]
  rows = [tuple(map(int, line.split())) for line in body.split('\n') if not line.strip().startswith('#')]
  assert [row[0] for row in rows] == sorted({row[0] for row in rows}) and all(0 <= row[2] <= 255 and row[3] <= 6000 for row in rows)
  return lambda celsius: fan.at(rows, 105 - celsius if margin else celsius)


@pytest.mark.parametrize('text, margin', [(MARGIN, True), (DEGREES, False)])
@pytest.mark.parametrize('percent', range(30, 301, 10))
def test_the_fan_turns_as_much_slower_or_faster_as_chosen(text, margin, percent):
  before, after = speeds(text, margin=margin), speeds(fan.table(text, percent), margin=margin)
  for celsius in range(20, 105):
    (_, old), (_, new) = before(celsius), after(celsius)
    if percent >= 100 or celsius <= fan.WARM:  # Its corners are on whole degrees.
      assert new == pytest.approx(min(max(old * percent / 100, min(old, 600)), 6000), abs=2), celsius
    else:
      assert old * percent / 100 - 2 <= new <= old + 1
    if celsius >= fan.HOT:
      assert new >= old - 1, celsius


@pytest.mark.parametrize('percent', [30, 50, 150, 300])
def test_everything_else_of_the_file_stays(percent):
  def others(text):
    return [line for line in text.split('\n') if not fan.ROW.match(line)]

  assert others(fan.table(MARGIN, percent)) == others(MARGIN)
  after = speeds(fan.table(MARGIN, percent), 'cool')
  assert after(55)[1] == pytest.approx(min(speeds(MARGIN, 'cool')(55)[1] * percent / 100, 6000), abs=60)


@pytest.mark.parametrize('text', ['', 'FAN_PROFILE quiet {\n', '\tTMARGIN ENABLED\n' + DEGREES[DEGREES.index('\tFAN_PROFILE'):],
                                  DEGREES.replace('46\t8', '66\t8')])
def test_a_table_it_does_not_understand_is_left_alone(text):
  assert fan.table(text, 50) is None


class Jetson:
  """Its nvfancontrol has the table that was before it when it started."""
  def __init__(self, folder):
    self.folder, self.commands, self.failure = folder, [], None
    self.stock, self.link = folder / 'nvidia.conf', folder / 'link.conf'
    self.stock.write_text(MARGIN)
    self.link.symlink_to(self.stock)
    self.copy, self.dropin = folder / 'run/hl-fan/copy.conf', folder / 'run/system/hl-fan.conf'
    self.seen = Path(folder, 'proc/7/root', str(self.stock.resolve())[1:])
    self.seen.parent.mkdir(parents=True)
    self.seen.write_text(MARGIN)
    self.pwm = folder / 'hwmon/hwmon0/pwm1'
    self.pwm.parent.mkdir(parents=True)
    self.pwm.write_text('40')
    (self.pwm.parent / 'name').write_text('pwmfan\n')

  @property
  def table(self):
    return self.seen.read_text() if self.seen.exists() else None

  def run(self, *command):
    assert command[0] == 'systemctl'
    action = command[1]
    self.commands.append(action)
    failure = self.failure
    if action == 'daemon-reload' and failure == 'timeout':
      self.failure = 'rejected'
      return NS(returncode=124, stdout='')
    if action == 'restart':
      if failure in ('stopped', 'rejected'):
        self.failure = None
      if failure in ('stopped', 'dead'):
        self.seen.unlink(missing_ok=True)
      elif failure not in ('rejected', 'stuck'):
        self.seen.write_text(self.copy.read_text() if self.dropin.exists() and failure != 'ignored' else self.stock.read_text())
      return NS(returncode=1 if failure else 0, stdout='')
    alive = self.seen.exists()
    return NS(returncode=0 if alive or action != 'is-active' else 3, stdout='7\n' if alive else '0\n')

  def use(self, monkeypatch):
    for name, value in (('TABLE', self.link), ('COPY', self.copy), ('DROPIN', self.dropin), ('PROC', self.folder / 'proc'),
                        ('HWMON', self.folder / 'hwmon'), ('run', self.run), ('STEADY', 0.), ('WAIT', .05)):
      monkeypatch.setattr(fan, name, value)
    monkeypatch.setattr(fan.time, 'sleep', lambda seconds: None)


@pytest.fixture
def jetson(tmp_path, monkeypatch):
  box = Jetson(tmp_path)
  box.use(monkeypatch)
  return box


def test_it_is_chosen_and_taken_back(jetson):
  assert fan.choose(100) == {'ok': True, 'changed': False} and 'restart' not in jetson.commands
  assert fan.choose(50) == {'ok': True, 'changed': True} and jetson.table == fan.table(MARGIN, 50)
  assert jetson.dropin.read_text() == f'[Service]\nBindReadOnlyPaths={jetson.copy}:{jetson.stock.resolve()}\n'
  assert jetson.stock.read_text() == MARGIN
  jetson.commands.clear()
  assert fan.choose(50) == {'ok': True, 'changed': False} and 'restart' not in jetson.commands
  assert fan.choose(200) == {'ok': True, 'changed': True} and jetson.table == fan.table(MARGIN, 200)
  assert fan.choose(100) == {'ok': True, 'changed': True} and jetson.table == MARGIN and not jetson.dropin.exists()


@pytest.mark.parametrize('first', [100, 30])
@pytest.mark.parametrize('failure', ['stopped', 'rejected', 'timeout', 'ignored', 'stuck', 'dead'])
@pytest.mark.parametrize('percent', [30, 60, 100, 200])
def test_a_yes_is_only_said_when_it_runs_with_that_table(jetson, first, failure, percent):
  fan.choose(first)
  jetson.failure = failure
  answer = fan.choose(percent)
  wanted = MARGIN if percent == 100 else fan.table(MARGIN, percent)
  if answer['ok']:
    assert jetson.table == wanted
  elif answer['why'] == 'refused':
    assert jetson.table == MARGIN and not jetson.dropin.exists()
  else:
    assert answer['why'] == 'failed' and (jetson.table is not None or jetson.pwm.read_text() == '255')
  jetson.failure = None
  assert fan.choose(percent)['ok'] and jetson.table == wanted
  assert fan.choose(100)['ok'] and jetson.table == MARGIN and not jetson.dropin.exists()


def test_what_was_only_written_down_is_taken_away(jetson):
  fan.write(jetson.dropin, 'interrupted before the restart')
  assert fan.choose(100)['ok'] and not jetson.dropin.exists() and jetson.table == MARGIN


def test_a_fan_that_something_else_controls_is_left_alone(jetson):
  jetson.seen.unlink()
  assert fan.choose(50) == {'ok': False, 'why': 'service'} and fan.choose(100) == {'ok': True, 'why': 'service'}
  assert not jetson.dropin.exists() and jetson.pwm.read_text() == '40' and 'restart' not in jetson.commands
  jetson.seen.write_text(MARGIN)
  jetson.stock.unlink()
  assert fan.choose(50) == {'ok': False, 'why': 'table'} and not jetson.dropin.exists()
  assert fan.choose(5) == fan.choose(301) == fan.choose(0) == {'ok': False, 'why': 'percent'}


@pytest.mark.parametrize('percent', [30, 50, 90])
def test_a_table_that_ends_before_it_is_hot(percent):
  """NVIDIA's example without TMARGIN (Jetson Linux R36.5 and R39.2)."""
  text = '\tTMARGIN DISABLED\n\tFAN_PROFILE quiet {\n\t\t0 0 0 0\n\t\t50 18 77 1000\n\t\t63 8 120 2000\n\t\t72 8 160 3000\n\t\t81 8 255 4000\n\t}\n'
  after = speeds(fan.table(text, percent), margin=False)
  assert after(60)[1] < speeds(text, margin=False)(60)[1] and all(tuple(after(celsius)) == (255, 4000) for celsius in range(85, 105))


# ---- The comma's side

@pytest.fixture
def comma(tmp_path):
  box = NS(now=100., percent=100, attached=True, asleep=False, state='ready', sent=[], error=None, answer={'ok': True}, told=tmp_path / 'state/told')

  def send(percent):
    if box.error:
      raise box.error
    box.sent.append(percent)
    return box.answer
  box.fan = link.Fan(lambda: box.state, lambda: box.attached, lambda: box.asleep, send, lambda: box.percent, box.told, lambda: box.now)

  def go(seconds=10):
    for _ in range(int(seconds / link.LOOK)):
      box.fan.step()
      box.now += link.LOOK
    sent, box.sent = box.sent, []
    return sent
  box.go = go
  return box


def test_nobody_logs_in_for_a_fan_that_was_never_changed(comma):
  assert comma.go(1000) == [] and not comma.told.exists()


def test_the_jetson_is_told_once_and_again_when_it_is_back_on_the_cable(comma):
  comma.percent = 50
  assert comma.go(1000) == [50]
  comma.attached = False
  assert comma.go() == []
  comma.attached = True
  assert comma.go() == [50]
  comma.percent = 100
  assert comma.go(1000) == [100]


def test_a_jetson_that_kept_it_over_a_restart_of_the_comma_is_told_of_100(comma):
  comma.told.parent.mkdir()
  comma.told.touch()
  assert comma.go() == [100] and comma.go() == []


def test_a_value_that_is_still_being_changed_waits(comma):
  comma.go()
  for percent in (110, 120, 130):
    comma.percent = percent
    assert comma.go(link.LOOK) == []
  assert comma.go() == [130]


def test_a_sleeping_jetson_takes_it_when_it_wakes_up(comma):
  comma.asleep, comma.percent = True, 70
  assert comma.go() == []
  comma.asleep = False
  assert comma.go() == [70]


def test_the_driving_model_goes_first(comma):
  comma.state, comma.percent = 'loading', 70
  assert comma.go(link.PATIENCE - 4) == []
  comma.state = 'ready'
  assert comma.go() == [70]
  comma.attached, comma.state = False, 'loading'
  comma.go()
  comma.attached = True
  assert comma.go(link.PATIENCE - 4) == [] and comma.go(20) == [70]


def test_a_login_that_failed_is_tried_again_but_not_all_the_time(comma):
  comma.percent, comma.error, tries = 70, ConnectionError('none'), []
  send = comma.fan.send
  comma.fan.send = lambda percent: tries.append(percent) or send(percent)
  assert comma.go(300) == [] and 8 <= len(tries) <= 11 and comma.told.exists()
  comma.error = None
  assert comma.go(40) == [70]
  comma.percent, comma.answer = 80, {'ok': False, 'why': 'table'}
  assert comma.go(300) == [80]
  comma.percent, comma.answer = 90, {'ok': False, 'why': 'failed'}
  assert len(comma.go(300)) >= 8


@pytest.mark.parametrize('failure', ['stopped', 'rejected', 'timeout', 'ignored', 'lost'])
@pytest.mark.parametrize('percent', [100, 200])
def test_no_jetson_stays_slow_after_a_failure(comma, jetson, failure, percent):
  def send(value):
    answer = fan.choose(value)
    if jetson.failure == 'lost':
      jetson.failure = None
      raise ConnectionError('It was set, but the answer was lost')
    return answer
  comma.fan.send = send
  comma.go()
  if failure == 'lost':
    jetson.failure = failure
    comma.percent = 30
    comma.go(6)
    assert jetson.table == fan.table(MARGIN, 30)
  else:
    comma.percent = 30
    comma.go()
    assert jetson.table == fan.table(MARGIN, 30)
    jetson.failure = failure
  comma.percent = percent
  comma.go(300)
  assert jetson.table in (MARGIN, fan.table(MARGIN, percent)) and (failure == 'ignored' or percent != 200 or jetson.table != MARGIN)


@pytest.mark.parametrize('percent', [100, 200])
@pytest.mark.parametrize('stopped', [False, True])
def test_a_table_that_could_not_be_read_once_is_read_again(comma, jetson, monkeypatch, percent, stopped):
  comma.fan.send, comma.percent = fan.choose, 30
  comma.go()
  assert jetson.table == fan.table(MARGIN, 30)
  if stopped:
    jetson.seen.unlink()
  read, errors = Path.read_text, []

  def once(path, *args, **kwargs):
    if path == jetson.link and not errors:
      errors.append(path)
      raise OSError('once')
    return read(path, *args, **kwargs)
  monkeypatch.setattr(Path, 'read_text', once)
  comma.percent = percent
  comma.go(6)
  assert errors and (jetson.table is not None or jetson.pwm.read_text() == '255')
  comma.go(60)
  assert jetson.table == (MARGIN if percent == 100 else fan.table(MARGIN, percent))


def test_another_jetson_does_not_take_its_100(comma, monkeypatch, tmp_path):
  boxes = []
  for name in 'ab':
    (tmp_path / name).mkdir()
    boxes.append(Jetson(tmp_path / name))
  comma.fan.send = fan.choose
  comma.go()

  def plug(box, percent):
    comma.attached = False
    comma.go()
    box.use(monkeypatch)
    comma.attached, comma.percent = True, percent
    comma.go(60)
  plug(boxes[0], 30)
  assert boxes[0].table == fan.table(MARGIN, 30)
  plug(boxes[1], 100)
  plug(boxes[0], 100)
  assert boxes[0].table == boxes[1].table == MARGIN


@pytest.mark.parametrize('stored, percent', [(100, 100), (0, 100), (-5, 100), (10, 30), (150, 150), (999, 300), (None, 100)])
def test_what_the_setting_says(monkeypatch, stored, percent):
  class Params:
    def get_int(self, name):
      if stored is None or name != 'JetsonFan':
        raise KeyError(name)
      return stored
  monkeypatch.setattr('openpilot.common.params.Params', Params)
  assert link.setting() == percent


def test_the_program_is_sent_along(monkeypatch):
  import shlex
  from tools.jetlink import v3_usb  # noqa: TID251 - top-level JetLink tools
  seen = []
  monkeypatch.setattr(v3_usb, 'connect', lambda state: ('host', ['ssh', 'jetson']))
  monkeypatch.setattr(link.subprocess, 'run', lambda command, **kw: seen.append((command, kw)) or NS(stdout='{"ok": true, "changed": true}\n'))
  assert link.send(70) == {'ok': True, 'changed': True}
  (command, kw), = seen
  assert command[:2] == ['ssh', 'jetson'] and shlex.split(command[2]) == ['sudo', '-n', '/usr/bin/python3', '-IBc', link.PROGRAM.read_text(), '70']
  assert kw['check'] and kw['stdin'] == link.subprocess.DEVNULL
