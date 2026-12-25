import json
import os
from pathlib import Path
import re
import socket
import ssl
import threading
import time
import urllib.error

import pytest

from tools.jetlink import job_log  # noqa: TID251 - top-level JetLink tools

ROOT = Path(__file__).parents[2]


class Messages:
  """/dev/kmsg gives one record per read, and so does this."""

  def __init__(self):
    self.device, self.kernel = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.device.setblocking(False)
    self.device.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)

  def say(self, text, at=None):
    self.kernel.send(f'6,1,{int((time.monotonic() if at is None else at) * 1e6)},-;{text}\n SUBSYSTEM=usb\n'.encode())

  def __call__(self):
    return job_log.Kernel(lambda: os.dup(self.device.fileno()))


@pytest.fixture
def messages():
  return Messages()


@pytest.fixture(autouse=True)
def quick(monkeypatch):
  for name, value in (('TICK', .01), ('LATE', .05), ('PATIENCE', 2)):
    monkeypatch.setattr(job_log, name, value)
  monkeypatch.setattr(job_log, 'boot', lambda: 'this')


def until(condition):
  deadline = time.monotonic() + 5
  while not condition():
    assert time.monotonic() < deadline
    time.sleep(.005)


def lines(tmp_path, log):
  path = tmp_path / job_log.FOLDER / log.name  # Its own thread makes it.
  return [json.loads(line) for line in path.read_bytes().splitlines()] if path.exists() else []


def written(tmp_path, *events, name='100-7-abcdef', boot='this', tail=''):
  (tmp_path / job_log.FOLDER).mkdir(exist_ok=True)
  first = {'t': 0, 'event': 'start', 'at': 100., 'mono': 1000., 'boot': boot, 'commit': 'abcdef01'}
  (tmp_path / job_log.FOLDER / name).write_text('\n'.join(json.dumps(event) for event in (first, *events)) + '\n' + tail)
  return name


def test_only_known_words_of_the_kernel_are_kept(messages):
  kept = {
    'usb 4-1: new SuperSpeed USB device number 3 using xhci-hcd': None, 'usb 4-1: USB disconnect, device number 3': None,
    'usb 4-1.2: reset SuperSpeedPlus USB device number 3 using xhci-hcd': None, 'usb 4-1: device descriptor read/64, error -71': None,
    'usb usb4-port1: over-current condition': None, 'usb usb4-port1: Cannot enable. Maybe the USB cable is bad?': 'usb usb4-port1: Cannot enable',
    'usb 4-1: New USB device found, idVendor=174c, idProduct=2362, bcdDevice= 1.00': 'usb 4-1: New USB device found, idVendor=174c, idProduct=2362',
    'sd 2:0:0:0: [sdg] 1953525168 512-byte logical blocks: (1.00 TB/932 GiB)': None,
    'sd 2:0:0:0: [sdg] tag#0 FAILED Result: hostbyte=0x01 driverbyte=0x00': None, 'sd 2:0:0:0: [sdg] tag#0 Sense Key : 0x3 [current] ': '',
    'sd 2:0:0:0: rejecting I/O to offline device': None, 'scsi host2: uas_eh_device_reset_handler start': None,
    'print_req_error: I/O error, dev sdg, sector 18874368': None, 'blk_update_request: critical medium error, dev sdg, sector 8': None,
    'EXT4-fs error (device loop0): ext4_lookup:1602: inode #2: comm python3: name DEMO': 'EXT4-fs error (device loop0)',
    'usbpd usbpd0: Type-C Sink connected': None, 'usbpd usbpd0: SRC_Send_Capabilities -> SRC_Disabled': None,
    'xhci-hcd xhci-hcd.0.auto: xHCI host not responding to stop endpoint command.': 'xhci-hcd xhci-hcd.0.auto: xHCI host not responding',
    'Out of memory: Kill process 7 (python3) score 900 or sacrifice child': 'Out of memory: Kill process 7 (python3)',
    'Memory cgroup out of memory: Kill process 7 (python3) score 1067 or sacrifice child': 'Memory cgroup out of memory: Kill process 7 (python3)',
    'Killed process 7 (python3) total-vm:554108kB, anon-rss:130248kB, file-rss:9312kB, shmem-rss:0kB': 'Killed process 7 (python3)',
    "lowmemorykiller: Killing 'python3' (7) (tgid 7), adj 0,": "lowmemorykiller: Killing 'python3' (7) (tgid 7), adj 0",
    **dict.fromkeys(('usb 4-1: SerialNumber: DEMO', 'usb 4-1: Product: USB SSD S/N DEMO', 'usb 2-2: MAC address 02:00:00:00:00:01',
                     'usb 4-1: Manufacturer: DEMO', 'scsi 2:0:0:0: Direct-Access     Samsung  SSD S/N DEMO     0    PQ: 0 ANSI: 6',
                     'wlan0: associated with 02:00:00:00:00:01',
                     'cdc_ether 1-1:1.4 usb0: register 02:00:00:00:00:01', 'DEMO usb 4-1: USB disconnect, device number 3'), '')}
  for text in kept:
    messages.say(text, 12.5)
  kernel = messages()
  assert list(kernel.lines()) == [(12.5, text if words is None else words) for text, words in kept.items() if words != '']
  messages.say('usb 4-1: USB disconnect, device number 3')
  messages.say('usb 4-1: USB disconnect, device number 4')
  assert [len(list(kernel.lines(limit=1))) for _ in range(3)] == [1, 1, 0]  # However much there is, it comes back.
  kernel.close()
  kernel.close()
  assert not list(kernel.lines())


def test_an_error_is_told_without_the_words_of_others():
  certificate = ssl.SSLCertVerificationError(1, '[SSL: CERTIFICATE_VERIFY_FAILED] for DEMO')
  certificate.reason = 'CERTIFICATE_VERIFY_FAILED'
  url = 'https://demo.example/x?sig=DEMO&token=DEMO'
  for error, words in ((OSError(5, 'DEMO', '/DEMO'), f'OSError 5 {os.strerror(5)}'), (OSError(url), 'OSError'), (ValueError(url), 'ValueError'),
                       (urllib.error.HTTPError(url, 503, 'DEMO', {}, None), 'HTTP 503'), (urllib.error.URLError(url), 'URLError'),
                       (urllib.error.URLError(ConnectionResetError(104, 'DEMO')), f'ConnectionResetError 104 {os.strerror(104)}'),
                       (urllib.error.URLError(socket.gaierror(socket.EAI_AGAIN, 'DEMO')), 'DNS EAI_AGAIN'),
                       (certificate, 'SSLCertVerificationError CERTIFICATE_VERIFY_FAILED'),
                       (ssl.SSLError(1, 'DEMO'), 'SSLError'), (ValueError('Damaged piece'), 'ValueError: Damaged piece'),
                       (RuntimeError('e2fsck failed: DEMO'), 'RuntimeError: e2fsck failed'), (RuntimeError('DEMO'), 'RuntimeError')):
    assert job_log.short(error) == words


def test_a_log_tells_in_order_and_ends_with_the_reason(tmp_path, messages, monkeypatch):
  monkeypatch.setattr(job_log, 'BEAT', .03)
  now = time.monotonic()
  messages.say('usb 4-1: new SuperSpeed USB device number 3 using xhci-hcd', now - 10)
  messages.say('usb 4-1: USB disconnect, device number 2', now - 1000)  # Long before
  monkeypatch.setattr(job_log, 'commit', lambda root: 'abcdef01' + '2' * 32 if root == ROOT else None)
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path, ROOT)
    time.sleep(.1)  # The first line comes first, however long the job needs for it.
    log.add('start', disk={'size': 1})
    log.add('stage', stage='write', total=100)
    log.watch = lambda: {'stage': 'write', 'done': 30, 'total': 100}
    until(lambda: sum(line['event'] == 'progress' for line in lines(tmp_path, log)) > 2)  # The job itself says nothing meanwhile.
    log.add('error', code='lost')
    log.add('stage', stage='late')  # It is over.
    messages.say('usb 4-1: USB disconnect, device number 3')
  value = job_log.read(tmp_path, log.name, alive=lambda _: False)
  told = [(line['event'], line.get('text') or line.get('done')) for line in value['lines']]
  assert told[:3] == [('kernel', 'usb 4-1: new SuperSpeed USB device number 3 using xhci-hcd'), ('start', None), ('stage', None)] and ('progress', 30) in told
  assert told[-2:] == [('kernel', 'usb 4-1: USB disconnect, device number 3'), ('error', None)] and sum(event == 'kernel' for event, _ in told) == 2
  assert [line['t'] for line in value['lines']] == sorted(line['t'] for line in value['lines']) and value['lines'][0]['t'] == -10
  assert abs(value['at'] - time.time()) < 60 and value['commit'] == 'abcdef01' and value['open'] is False  # noqa: TID251


def test_the_job_never_waits_for_the_disk_of_the_comma(tmp_path, messages, monkeypatch):
  held = threading.Event()
  monkeypatch.setattr(job_log, 'PATIENCE', .1)
  monkeypatch.setattr(job_log.os, 'fsync', lambda _: held.wait(20))
  started = time.monotonic()
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path, ROOT)
    for number in range(2000):
      log.add('start' if not number else 'wait', reason='car')
    log.add('error', code='lost')
  assert time.monotonic() - started < 2 and log.thread.is_alive()
  held.set()
  log.thread.join(5)
  assert lines(tmp_path, log)[-1]['event'] == 'error'  # It gets there when the disk goes on.


@pytest.mark.parametrize('name', ['prepare', 'commit'])
def test_a_slow_or_failing_beginning_is_not_the_problem_of_the_job(tmp_path, messages, monkeypatch, name):
  held = threading.Event()
  monkeypatch.setattr(job_log, 'PATIENCE', .1)
  target = job_log.Log if name == 'prepare' else job_log
  real = getattr(target, name)
  monkeypatch.setattr(target, name, lambda *args: (held.wait(20), real(*args))[1])
  started = time.monotonic()
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path / 'new', ROOT)
    log.add('start')
    log.add('error', code='lost')
  assert time.monotonic() - started < 2
  held.set()
  log.thread.join(5)
  assert [line['event'] for line in lines(tmp_path / 'new', log)] == ['start', 'error']
  assert sorted(path.name for path in tmp_path.iterdir()) == ['new'] and (tmp_path / 'new').stat().st_mode & 0o777 == 0o700


def test_the_job_may_make_the_folder_at_the_same_moment(tmp_path, messages, monkeypatch):
  give = job_log.give
  monkeypatch.setattr(job_log, 'give', lambda path: (give(path), str(path).endswith('/new') or (tmp_path / 'new/v3').mkdir(parents=True, exist_ok=True)))
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path / 'new', ROOT)
    log.add('start')
    log.add('done')
  assert [line['event'] for line in lines(tmp_path / 'new', log)] == ['start', 'done'] and (tmp_path / 'new/v3').is_dir()
  assert [path.name for path in tmp_path.iterdir()] == ['new']


@pytest.mark.parametrize('module,function,error', [('os', 'chown', PermissionError(1, 'no')), ('pwd', 'getpwnam', KeyError('comma'))])
def test_a_folder_that_cannot_be_given_away_is_not_left_behind(tmp_path, messages, monkeypatch, module, function, error):
  """The job writes there as the ordinary user. A folder of root would stop this one and all after it."""
  def refuse(*_):
    raise error
  me, chown = job_log.pwd.getpwuid(os.getuid()), os.chown
  monkeypatch.setattr(job_log.os, 'getuid', lambda: 0)
  monkeypatch.setattr(job_log.pwd, 'getpwnam', lambda name: me)
  works = getattr(getattr(job_log, module), function)
  monkeypatch.setattr(getattr(job_log, module), function, refuse)
  for left in ([], ['new']):
    with job_log.Log(kernel=messages) as log:
      log.open(tmp_path / 'new', ROOT)
      log.add('start')
      log.add('done')
    assert not log.thread.is_alive() and sorted(path.name for path in tmp_path.iterdir()) == left
    (tmp_path / 'new').mkdir(exist_ok=True)
  given = []
  monkeypatch.setattr(getattr(job_log, module), function, works)
  monkeypatch.setattr(job_log.os, 'chown', lambda path, uid, gid: (given.append(uid), chown(path, uid, -1)))
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path / 'new', ROOT)
    log.add('start')
  assert given == [me.pw_uid] * 2 and [line['event'] for line in lines(tmp_path / 'new', log)] == ['start']


def test_two_jobs_never_have_the_same_log(tmp_path, messages, monkeypatch):
  """After a restart the clock can be back, and the process have the same number. What is known about the first job names its log."""
  monkeypatch.setattr(job_log.time, 'time', lambda: 100.5)
  logs = []
  for end in ('error', 'stopped'):
    with job_log.Log(kernel=messages) as log:
      log.open(tmp_path, ROOT)
      log.add('start')
      log.add(end)
    logs.append(log)
  assert [[line['event'] for line in lines(tmp_path, log)] for log in logs] == [['start', 'error'], ['start', 'stopped']]


def test_a_job_that_ends_at_once_still_has_the_last_words_of_the_kernel(tmp_path, messages, monkeypatch):
  monkeypatch.setattr(job_log.Kernel.lines, '__defaults__', (3,))
  for number in range(20):
    messages.say(f'usb 4-1: USB disconnect, device number {number}', time.monotonic() - 5)
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path, ROOT)
    log.add('start')
    messages.say('usb 4-1: USB disconnect, device number 77', time.monotonic() + 1)
    log.add('error')
  assert lines(tmp_path, log)[-1]['text'].endswith('19') and any(line.get('text', '').endswith(' 77') for line in lines(tmp_path, log))


def test_the_kernel_is_asked_again_when_it_did_not_open(tmp_path, messages):
  tries = []

  def source():
    tries.append(1)
    return messages() if len(tries) > 2 else job_log.Kernel(lambda: (_ for _ in ()).throw(PermissionError(1, 'no')))
  messages.say('usb 4-1: USB disconnect, device number 3')
  with job_log.Log(kernel=source) as log:
    log.open(tmp_path, ROOT)
    log.add('start')
    until(lambda: any(line['event'] == 'kernel' for line in lines(tmp_path, log)))
  assert len(tries) == 3


def test_what_was_before_the_job_is_counted_once(tmp_path, messages, monkeypatch):
  monkeypatch.setattr(job_log, 'EARLY_MAX', 3)
  monkeypatch.setattr(job_log.Kernel.lines, '__defaults__', (2,))  # It takes several goes to read all of it.
  for number in range(9):
    messages.say(f'usb 4-1: USB disconnect, device number {number}', time.monotonic() - 5)
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path, ROOT)
    log.add('start')
    until(lambda: any(line['event'] == 'kernel' for line in lines(tmp_path, log)))
  assert [line['text'].split()[-1] for line in lines(tmp_path, log) if line['event'] == 'kernel'] == ['6', '7', '8']


def test_a_second_worktree_has_the_commit_of_its_branch(tmp_path):
  (tmp_path / 'main/.git/worktrees/two').mkdir(parents=True)
  (tmp_path / 'main/.git/refs/heads').mkdir(parents=True)
  (tmp_path / 'main/.git/refs/heads/b').write_text('a' * 40 + '\n')
  (tmp_path / 'main/.git/worktrees/two/HEAD').write_text('ref: refs/heads/b\n')
  (tmp_path / 'main/.git/worktrees/two/commondir').write_text('../..\n')
  (tmp_path / 'two').mkdir()
  (tmp_path / 'two/.git').write_text(f'gitdir: {tmp_path}/main/.git/worktrees/two\n')
  assert job_log.commit(tmp_path / 'two') == 'a' * 40


def test_a_strange_repository_has_no_commit(tmp_path):
  (tmp_path / '.git').mkdir()
  (tmp_path / '.git/HEAD').write_bytes(b'ref: refs/heads/\xff')
  assert job_log.commit(tmp_path) is None


def test_nothing_that_fails_here_reaches_the_job(tmp_path, messages, monkeypatch):
  (tmp_path / 'file').write_text('')
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path / 'file', ROOT)
    log.add('start')
    log.add('error')
  assert job_log.read(tmp_path / 'file', log.name) is None and not log.thread.is_alive()
  close, closed = os.close, []

  def failing(fd):
    closed.append(fd)
    close(fd)
    raise OSError(5, 'close')
  for name, value in (('close', failing), ('write', lambda *_: (_ for _ in ()).throw(OSError(28, 'full')))):
    with monkeypatch.context() as patch, job_log.Log(kernel=messages) as log:
      patch.setattr(job_log.os, name, value)
      log.open(tmp_path, ROOT)
      log.add('start')
      log.add('done')
      log.thread.join(5)
      assert not log.thread.is_alive()
  assert len(closed) == len(set(closed)) == 3  # Each one once


def test_what_happens_all_the_time_leaves_room_for_the_rest(tmp_path, messages, monkeypatch):
  for name, value in (('OFTEN_MAX', 10), ('KERNEL_MAX', 5), ('EARLY_MAX', 3), ('BEAT', .03)):
    monkeypatch.setattr(job_log, name, value)
  for number in range(100, 110):
    messages.say(f'usb 4-1: USB disconnect, device number {number}', time.monotonic() - 5)
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path, ROOT)
    log.watch = lambda: {'stage': 'write', 'done': 7}
    log.add('start')
    for number in range(40):
      messages.say(f'usb 4-1: USB disconnect, device number {number}')
      log.add('wait', reason='car')
    number = 0
    while number < 400 and not any(line['event'] == 'progress' for line in lines(tmp_path, log)):  # Also while it goes on like that
      number += 1
      log.add('wait' if number % 2 else 'go', reason='car')
      time.sleep(.005)
    assert number < 400
    log.add('stage', stage='verify')
    log.add('stopped')
  told = lines(tmp_path, log)
  events = [line['event'] for line in told]
  numbers = [int(line['text'].split()[-1]) for line in told if line['event'] == 'kernel']
  assert events.count('wait') == 9 and events.count('less') == 1 and events.index('progress') > events.index('less')
  assert [event for event in events if event in ('stage', 'stopped')] == ['stage', 'stopped']
  assert [number for number in numbers if number < 100] == [*range(5), *range(20, 40)]  # The first ones and the very last ones
  assert [number for number in numbers if number >= 100] == [107, 108, 109]  # The last ones before the job, whenever they were read


def test_the_last_few_logs_stay(tmp_path, messages):
  folder = tmp_path / job_log.FOLDER
  folder.mkdir()
  for number in range(9):
    (folder / f'{number + 1}-1-abcdef').write_text('')
  (folder / 'other').write_text('')
  with job_log.Log(kernel=messages) as log:
    log.open(tmp_path, ROOT)
    log.add('start')
    until(lambda: lines(tmp_path, log))
    assert sorted(path.name for path in folder.iterdir()) == sorted(['other', *(f'{number}-1-abcdef' for number in (6, 7, 8, 9)), log.name])
  assert job_log.read(tmp_path, '9-1-abcdef') is None and job_log.read(tmp_path, '../other') is None and job_log.read(tmp_path, None) is None


@pytest.mark.parametrize('same', [True, False])
def test_a_log_without_an_end_says_what_is_known(tmp_path, messages, same):
  name = written(tmp_path, {'t': 70, 'event': 'progress', 'stage': 'write', 'done': 1, 'total': 100}, tail='{"t": 75, "event": "prog')
  shown = []
  for text, at in (('Out of memory: Killed process 7 (python3)', 1080), ('usb 4-1: USB disconnect, device number 3', 4600),
                   ('usb 4-1: USB disconnect, device number 4', 8000)):
    messages.say(text, at)  # Something else is plugged in much later: that says nothing about this job.
    value = job_log.read(tmp_path, name, kernel=messages, boot=lambda: 'this' if same else 'next', alive=lambda _: False)
    shown.append([(line['event'], line['t']) for line in value['lines']])
    if same:
      messages.say('Out of memory: Killed process 7 (python3)', 1080)
  assert shown[0] == shown[1] == shown[2] == [('start', 0), ('progress', 70), *([('gone', 70), ('kernel', 80)] if same else [('cut', 70)])]


@pytest.mark.parametrize('text, why', [
  ('Memory cgroup out of memory: Kill process 7 (python3) score 1067 or sacrifice child', 'memory'), ('Killed process 7 (python3) total-vm:5kB', 'memory'),
  ("lowmemorykiller: Killing 'python3' (7) (tgid 7), adj 0,", 'memory'), ('Killed process 71 (python3) total-vm:5kB', None),
  ('Killed process 8 (modeld) total-vm:5kB', None), ('usb 4-1: USB disconnect, device number 7', None)])
def test_the_end_says_when_the_kernel_had_no_memory_left_for_the_job(tmp_path, messages, text, why):
  name = written(tmp_path, {'t': 70, 'event': 'progress', 'stage': 'write', 'done': 1, 'total': 100})
  messages.say(text, 1080)
  end = next(line for line in job_log.read(tmp_path, name, kernel=messages, boot=lambda: 'this', alive=lambda _: False)['lines'] if line['event'] == 'gone')
  assert end.get('why') == why


def test_only_the_job_itself_counts_as_killed(tmp_path, messages):
  def end():
    return next(line for line in job_log.read(tmp_path, name, kernel=messages, boot=lambda: 'this', alive=lambda _: False)['lines'] if line['event'] == 'gone')
  killed = 'Killed process 7 (python3) total-vm:5kB'
  name = written(tmp_path, {'t': -120, 'event': 'kernel', 'text': killed}, {'t': 70, 'event': 'progress', 'stage': 'write', 'done': 1, 'total': 100})
  assert 'why' not in end()  # Another process had that number before.
  for index in range(30):
    messages.say(f'usb 4-1: USB disconnect, device number {index}', 1071 + index / 10)
  messages.say(killed, 1080)
  value = job_log.read(tmp_path, name, kernel=messages, boot=lambda: 'this', alive=lambda _: False)
  assert next(line for line in value['lines'] if line['event'] == 'gone')['why'] == 'memory'
  said = [line for line in value['lines'] if line['event'] == 'kernel']
  assert [line['text'] for line in said if line['t'] == 80] == ['Killed process 7 (python3)'] and len(said) == 22


def test_a_job_that_still_writes_is_not_over(tmp_path, messages):
  name = written(tmp_path, {'t': 70, 'event': 'progress', 'stage': 'write'})

  def look(pid='7', now=1075):
    value = job_log.read(tmp_path, name, kernel=messages, boot=lambda: 'this', alive=lambda number: number == pid, clock=lambda: now)
    return value['open'], value['lines'][-1]['event']
  assert look() == (True, 'progress') and look(pid='8') == (False, 'gone')
  assert look(now=2000) == (False, 'gone')  # Its number belongs to another process by now.

  def ends_now(_):  # Right after the look for the process, and so before the file is read
    written(tmp_path, {'t': 71, 'event': 'error', 'code': 'lost'})
    return False
  assert job_log.read(tmp_path, name, kernel=messages, boot=lambda: 'this', alive=ends_now)['lines'][-1]['event'] == 'error'
  name = written(tmp_path, {'t': 70, 'event': 'error', 'code': 'lost'}, {'t': 70.4, 'event': 'kernel', 'text': 'x'})
  assert look() == (True, 'error') and look(pid='8') == (False, 'error')


def test_a_long_log_is_shown_from_its_end(tmp_path, messages):
  name = written(tmp_path, *({'t': number, 'event': 'wait', 'reason': 'car'} for number in range(1, 600)), {'t': 700, 'event': 'done'})
  value = job_log.read(tmp_path, name, kernel=messages)
  assert [value['lines'][at]['event'] for at in (0, 1, -1)] == ['start', 'wait', 'done'] and len(value['lines']) == job_log.SHOWN_MAX + 1


def test_the_names_of_the_kernel_need_no_more_than_a_moment():
  text = 'usb 4-1: ' + 'can' * 2000 + "blk_update_request: " + 'a/' * 2000
  started = time.monotonic()
  assert not any(job_log.MESSAGES.match(text[at:]) for at in range(200))
  assert time.monotonic() - started < 1 and re.compile(job_log.MESSAGES.pattern)
