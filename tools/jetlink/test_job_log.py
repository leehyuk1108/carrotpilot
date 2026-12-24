import json
import os
import socket
import time

import pytest

from tools.jetlink import job_log  # noqa: TID251 - top-level JetLink tools


class Messages:
  """/dev/kmsg gives one record per read, and so does this."""

  def __init__(self):
    self.device, self.kernel = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.device.setblocking(False)

  def say(self, text, at=None):
    self.kernel.send(f'6,1,{int((time.monotonic() if at is None else at) * 1e6)},-;{text}\n SUBSYSTEM=usb\n'.encode())

  def __call__(self):
    return job_log.Kernel(lambda: os.dup(self.device.fileno()))


@pytest.fixture
def messages():
  return Messages()


@pytest.fixture
def ticking(monkeypatch):
  now = [1000.]
  monkeypatch.setattr(job_log.time, 'sleep', lambda s: now.__setitem__(0, now[0] + s))
  return now


def start(tmp_path, messages, now, boot='this', monkeypatch=None):
  log = job_log.Log(tmp_path, clock=lambda: now[0], kernel=messages())
  if monkeypatch:
    monkeypatch.setattr(job_log, 'boot', lambda: boot)
  log.add('start', disk={'model': 'SSD'})
  return log


def test_the_kernel_is_heard_only_about_usb_and_never_names_a_serial_number(messages):
  for text in ('usb 4-1: USB disconnect, device number 3', 'sd 2:0:0:0: [sdg] tag#0 FAILED Result', 'print_req_error: I/O error, dev sdg, sector 8',
               'EXT4-fs (loop0): error count', 'usbpd usbpd0: Type-C Sink disconnected', 'usb usb4-port1: over-current condition',
               'usb 4-1: SerialNumber: S64DNX0T', 'cdc_ether 1-1:1.4 usb0: 22:89:84:6a:96:ab', 'usb 1-1: GSM modem (1-port) converter now attached to ttyUSB0',
               'wlan0: associated with 00:11:22:33:44:55'):
    messages.say(text, 12.5)
  kernel = messages()
  heard = list(kernel.lines())
  assert [text.split(':')[0] for _, text in heard] == ['usb 4-1', 'sd 2', 'print_req_error', 'EXT4-fs (loop0)', 'usbpd usbpd0', 'usb usb4-port1']
  assert {at for at, _ in heard} == {12.5} and not list(kernel.lines())
  kernel.close()
  assert not list(kernel.lines())


def test_a_log_tells_in_order_and_ends_with_what_the_kernel_said_last(tmp_path, messages, ticking):
  messages.say('usb 4-1: new SuperSpeed USB device number 3', 990)
  messages.say('usb 4-1: long before', 100)
  log = start(tmp_path, messages, ticking)
  ticking[0] = 1010.
  log.add('stage', stage='write', total=100)
  for minute in range(3):  # A line a minute, however often it is asked
    for _ in range(50):
      log.beat(stage='write', done=30 * minute, total=100)
    ticking[0] += 60
  messages.say('usb 4-1: USB disconnect', 1190)
  log.add('error', code='lost', detail='[Errno 5]')
  log.add('stage', stage='late')  # It is over.
  value = job_log.read(tmp_path, log.name)
  assert [(line['event'], line['t'], line.get('text') or line.get('done')) for line in value['lines']] == [
    ('kernel', -10, 'usb 4-1: new SuperSpeed USB device number 3'), ('start', 0, None), ('stage', 10, None), ('progress', 70, 30), ('progress', 130, 60),
    ('kernel', 190, 'usb 4-1: USB disconnect'), ('error', 191, None)]
  assert abs(value['at'] - time.time()) < 60  # noqa: TID251


@pytest.mark.parametrize('same', [True, False])
def test_a_log_without_an_end_says_what_is_known(tmp_path, messages, ticking, monkeypatch, same):
  log = start(tmp_path, messages, ticking, monkeypatch=monkeypatch)
  ticking[0] += 70
  log.beat(stage='write', done=1, total=100)
  with (tmp_path / job_log.FOLDER / log.name).open('a') as stream:
    stream.write('{"t": 75, "event": "prog')  # The power went here.
  messages.say('Out of memory: Killed process 7 (python3)', 1080)
  value = job_log.read(tmp_path, log.name, kernel=messages, boot=lambda: 'this' if same else 'next')
  end = [('kernel', 80), ('gone', 80)] if same else [('cut', 70)]
  assert [(line['event'], line['t']) for line in value['lines']] == [('start', 0), ('progress', 70), *end]


def test_a_flood_of_messages_is_cut_and_its_end_kept(tmp_path, messages, ticking, monkeypatch):
  monkeypatch.setattr(job_log, 'KERNEL_MAX', 5)
  monkeypatch.setattr(job_log, 'LINES_MAX', 30)
  log = start(tmp_path, messages, ticking)
  for number in range(40):
    messages.say(f'usb 4-1: reset {number}', 1000)
    log.add('wait', reason='car')
  log.add('error', code='lost')
  lines = [json.loads(line) for line in (tmp_path / job_log.FOLDER / log.name).read_bytes().splitlines()]
  kernel = [line['text'] for line in lines if line['event'] == 'kernel']
  assert kernel[:5] == [f'usb 4-1: reset {n}' for n in range(5)] and kernel[-1] == 'usb 4-1: reset 39' and len(kernel) == 25
  assert len(lines) < 60 and lines[-1]['event'] == 'error'


def test_the_last_few_logs_stay_and_nothing_stops_the_job(tmp_path, messages, ticking):
  folder = tmp_path / job_log.FOLDER
  folder.mkdir()
  for number in range(9):
    (folder / f'{number + 1}-1').write_text('')
  (folder / 'other').write_text('')
  log = start(tmp_path, messages, ticking)
  assert sorted(path.name for path in folder.iterdir()) == sorted(['other', '6-1', '7-1', '8-1', '9-1', log.name])
  assert job_log.read(tmp_path, '9-1') is None and job_log.read(tmp_path, '../other') is None and job_log.read(tmp_path, None) is None
  (tmp_path / 'file').write_text('')
  broken = job_log.Log(tmp_path / 'file', kernel=messages())
  broken.add('start')
  broken.beat()
  broken.add('error')
  assert broken.name is None
