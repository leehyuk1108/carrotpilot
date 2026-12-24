"""What a Jetson SSD job did, step by step, for the page after an error. jetson_disk.py writes it, Carrot Web reads it.

One file per job and one line per event, on the disk of the comma and synced: it also has to tell about a comma that lost its
power. While a job runs there is a line at least once a minute, so the last one says until when it worked. The kernel's messages
about USB are in it, because a cable or an enclosure without enough power shows there first. The owner sends this to others:
never serial numbers, networks or addresses.
"""
import collections
import contextlib
import json
import os
from pathlib import Path
import re
import time

FOLDER = 'disk-logs'
KEPT = 5
BEAT = 60
LINES_MAX, KERNEL_MAX, SHOWN_MAX = 1500, 300, 250  # A bad cable can fill the kernel log for hours.
BEFORE = 600  # Kernel messages from this long before the job: the SSD was plugged in then.
ENDS = ('error', 'stopped', 'done')
NAME = re.compile(r'\d{1,12}-\d{1,10}')
WANTED = re.compile('|'.join((
  r'\busb \d+-[\d.]+: ', r'\bsd \d+:', r'\bscsi ', r'\bdev (?:sd[a-z]+|loop\d+)', r'\((?:sd[a-z]+\d*|loop\d+)\)', r'usb-storage', r'\buas\b', r'usbpd',
  r'over-?current', r'xhci-hcd .*(?:error|warn|died|not respond)', r'Out of memory', r'Killed process')), re.IGNORECASE)
UNWANTED = re.compile(r'SerialNumber|cdc_ether|GSM modem|qmi_wwan', re.IGNORECASE)


def boot():
  try:
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
  except OSError:
    return None


class Kernel:
  """New messages of the kernel about USB and disks, each time it is asked. The device gives one record per read."""

  def __init__(self, source=lambda: os.open('/dev/kmsg', os.O_RDONLY | os.O_NONBLOCK)):
    try:
      self.fd = source()
    except OSError:
      self.fd = None

  def lines(self):
    while self.fd is not None:
      try:
        record = os.read(self.fd, 8192)
      except BrokenPipeError:  # The oldest ones were overwritten meanwhile. It goes on with the next.
        continue
      except OSError:
        return
      head, _, rest = record.partition(b';')
      message = rest.split(b'\n')[0].decode(errors='replace')
      if not record:
        return
      with contextlib.suppress(ValueError, IndexError):
        if WANTED.search(message) and not UNWANTED.search(message):
          yield int(head.split(b',')[2]) / 1e6, message[:200]

  def close(self):
    if self.fd is not None:
      os.close(self.fd)
      self.fd = None


class Silent:
  name = None

  def add(self, event, **values):
    pass

  def beat(self, **values):
    pass


class Log(Silent):
  """Nothing here is a reason to stop the job."""

  def __init__(self, state, owner=contextlib.nullcontext, clock=time.monotonic, kernel=None):
    self.clock, self.begun = clock, clock()
    self.at = time.time()  # noqa: TID251 - shown as a time of the day
    self.kernel = kernel or Kernel()
    self.fd, self.last, self.written, self.heard = None, self.begun, 0, 0
    self.held = collections.deque(maxlen=20)
    name = f'{int(self.at)}-{os.getpid()}'
    with contextlib.suppress(OSError, LookupError), owner():  # Opened once: the other threads of the job must not change their user.
      folder = state / FOLDER
      folder.mkdir(mode=0o700, parents=True, exist_ok=True)
      for old in sorted((path for path in folder.iterdir() if NAME.fullmatch(path.name)), key=lambda path: int(path.name.split('-')[0]))[:-(KEPT - 1)]:
        old.unlink()
      self.fd = os.open(folder / name, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
      self.name = name
      self.sync(folder)

  @staticmethod
  def sync(folder):
    fd = os.open(folder, os.O_RDONLY)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)

  def write(self, event, when, values):
    line = json.dumps({'t': round(when - self.begun, 1), 'event': event, **values}, ensure_ascii=False, default=str)
    with contextlib.suppress(OSError):
      os.write(self.fd, line.encode(errors='replace') + b'\n')

  def listen(self, final=False):
    for when, message in self.kernel.lines():
      if when < self.begun - BEFORE:
        continue
      if self.heard < KERNEL_MAX:
        self.heard += 1
        self.write('kernel', when, {'text': message})
      else:
        self.held.append((when, message))
    while final and self.held:  # The last ones say the most.
      when, message = self.held.popleft()
      self.write('kernel', when, {'text': message})

  def add(self, event, **values):
    if self.fd is None or self.written > LINES_MAX and event not in ENDS:
      return
    final = event in ENDS
    if event == 'start':
      values = {'at': self.at, 'mono': self.begun, 'boot': boot(), **values}
    elif event == 'error' and self.kernel.fd is not None:
      time.sleep(1)  # The kernel says why a moment later.
    self.last, self.written = self.clock(), self.written + 1
    if event == 'start':  # First, so that a reader knows when the others were.
      self.write(event, self.last, values)
      self.listen()
    else:
      self.listen(final)
      self.write(event, self.last, values)
    with contextlib.suppress(OSError):
      os.fsync(self.fd)
    if final:
      self.kernel.close()
      os.close(self.fd)
      self.fd = None

  def beat(self, **values):
    if self.clock() - self.last >= BEAT:
      self.add('progress', **values)


def thin(events):
  """One line a minute is a lot to read: every tenth of a step, and the last one before something else happened."""
  shown, before = [], None
  for index, event in enumerate(events):
    if event['event'] != 'progress':
      shown.append(event)
      before = None if event['event'] == 'stage' else before
      continue
    tenth = (event.get('stage'), int(10 * event['done'] / event['total']) if event.get('total') else None)
    if tenth != before or index + 1 == len(events) or events[index + 1]['event'] != 'progress':
      shown.append(event)
    before = tenth
  return shown


def read(state, name, kernel=Kernel, boot=boot):
  """Of a job that has ended. When it could not say how, the last line says what is known."""
  if not isinstance(name, str) or not NAME.fullmatch(name):
    return None
  events = []
  try:
    lines = (state / FOLDER / name).read_bytes().splitlines()
  except OSError:
    return None
  for line in lines:
    with contextlib.suppress(ValueError, TypeError, KeyError):  # The power went in the middle of a line.
      event = json.loads(line)
      event['event'], event['t'] = str(event['event']), float(event['t'])
      events.append(event)
  if not events or events[0]['event'] != 'start':
    return None
  first, last = events[0], events[-1]
  if last['event'] not in ENDS:
    if first.get('boot') and first['boot'] == boot():
      source = kernel()
      try:
        late = [(round(when - first['mono'], 1), message) for when, message in source.lines()]
      finally:
        source.close()
      events += [{'t': when, 'event': 'kernel', 'text': message} for when, message in late if when > last['t']][-20:]
      events.append({'t': max(last['t'], events[-1]['t']), 'event': 'gone'})
    else:
      events.append({'t': last['t'], 'event': 'cut'})
  events = thin(events)
  return {'name': name, 'at': first['at'], 'lines': sorted([first, *events[1:][-SHOWN_MAX:]], key=lambda event: event['t'])}
