"""What a Jetson SSD job did, step by step, for the page after an error. jetson_disk.py writes it, Carrot Web reads it.

One file per job and one line per event, on the disk of the comma and synced: it also has to tell about a comma that lost its
power. While a job runs there is a line at least once a minute, so the last one says until when it worked. The kernel's messages
about USB are in it, because a cable or an enclosure without enough power shows there first.

The job never waits for any of this: a thread of its own does everything that touches the disk of the comma. The owner sends the
log to others, so nothing goes in as it came. Kernel messages and errors have to match what is known here, and only the part that
matches is kept: a product name can hold a serial number, and an error the address that was asked for.
"""
import collections
import contextlib
import json
import os
from pathlib import Path
import pwd
import queue
import re
import secrets
import socket
import ssl
import threading
import time
import urllib.error

FOLDER = 'disk-logs'
KEPT = 5
BEAT = 60
TICK = 5  # How often the kernel is asked. A message right before a power cut should still get to the disk.
LATE = 1  # The kernel says why a moment after an error.
PATIENCE = 4  # For the last lines, after the job has reported its end
LINES_MAX, KERNEL_MAX, OFTEN_MAX, SHOWN_MAX = 5000, 300, 1000, 250  # A bad cable can fill the kernel log for hours.
EARLY_MAX, HELD_MAX = 50, 20  # The last ones before the job, and after too many during it
RECORDS_MAX = 5000  # In one go
BEFORE = 600  # Kernel messages from this long before the job: the SSD was plugged in then.
ENDS = ('error', 'stopped', 'done')
OFTEN = ('wait', 'go', 'retry')
NAME = re.compile(r'\d{1,12}-\d{1,10}-[0-9a-f]{6}')  # When, which process, and never the same twice: the clock can go back.

PORT = r'usb (?:usb)?\d+(?:-\d+(?:\.\d+)*)?(?:-port\d+)?: '
SPEED = r'(?:low-speed|full-speed|high-speed|SuperSpeed(?:Plus)?(?: Gen \w{1,3})?)'
SCSI = r'sd \d+:\d+:\d+:\d+: (?:\[sd[a-z]+\] )?(?:tag#\d+ )?'
RESULT = r'Result: hostbyte=(?:0x[0-9a-f]+|DID_[A-Z_]+) driverbyte=(?:0x[0-9a-f]+|DRIVER_[A-Z_]+)'
DISK = r'(?:sd[a-z]{1,2}|loop)\d*'
MESSAGES = re.compile('|'.join((  # Only the kernel's own words and numbers: whatever a device calls itself stays out.
  PORT + '(?:' + '|'.join((
    rf'(?:new|reset) {SPEED} USB device number \d+ using xhci[\w-]*', r'USB disconnect, device number \d+',
    r'New USB device found, idVendor=[0-9a-f]{4}, idProduct=[0-9a-f]{4}', r'device descriptor read/(?:\d+|all), error -?\d+',
    r'device not accepting address \d+(?:, error -?\d+)?', r'[Dd]evice not responding to setup address', r'unable to enumerate USB device',
    r'unable to (?:get BOS descriptor|read config index \d+ descriptor)', r"can't (?:set config #\d+|read configurations), error -?\d+",
    r'over-current (?:condition|change)', r'[Cc]annot (?:enable|reset|disable)(?: port)?(?: \d+)?', r'attempt power cycle',
    r'Disable of device-initiated U[12] failed')) + ')',
  SCSI + '(?:' + '|'.join((
    r'\d+ \d+-byte logical blocks(?:: \([\d.]+ [KMGT]B/[\d.]+ [KMGT]iB\))?', r'Attached SCSI (?:removable )?disk', r'Write Protect is (?:on|off)',
    r'Synchronizing SCSI cache', rf'Synchronize Cache\(\d+\) failed: {RESULT}', rf'(?:FAILED|UNKNOWN\(0x[0-9a-f]+\)) {RESULT}',
    r'Sense Key : [A-Z][a-z]+(?: [A-Z][a-z]+)?', r'Add\. Sense: [A-Za-z][A-Za-z ,/()-]{1,80}', r'Device offlined - not ready after error recovery',
    r'[Rr]ejecting I/O to (?:offline|dead) device', r'uas_eh_[a-z_]+')) + ')',
  r'scsi host\d+: (?:uas_eh_[a-z_]+(?: (?:start|success|FAILED))?|uas\b|usb-storage \d+-[\d.]+:\d+\.\d+)',
  r'usb-storage \d+-[\d.]+:\d+\.\d+: USB Mass Storage device detected',
  rf'(?:print_req_error|blk_update_request): (?:[A-Za-z/]{{1,12}} ){{1,3}}error, dev {DISK}, sector \d+',
  rf'Buffer I/O error on dev(?:ice)? {DISK}, logical block \d+', rf'EXT4-fs (?:error|warning) \(device {DISK}\)',
  rf'EXT4-fs \({DISK}\): (?:mounted filesystem with [a-z]+ data mode|error count since last fsck: \d+|Remounting filesystem read-only)',
  r'usbpd usbpd\d: (?:Type-C (?:Sink|Source)(?: \([a-z]+\))? (?:dis)?connected|[A-Z][A-Za-z_]{1,40} -> [A-Z][A-Za-z_]{1,40})',
  r'xhci-hcd xhci-hcd\.\d+\.auto: ' + '(?:' + '|'.join((
    r'HC died', r'Host halt failed', r'xHCI host (?:controller )?not responding', r'WARN[A-Za-z :]{0,60}', r'USB bus \d+ deregistered',
    r'new USB bus registered, assigned bus number \d+')) + ')',
  r'(?:Out of memory|Memory cgroup out of memory): Kill(?:ed)? process \d+ \([\w.-]{1,16}\)', r'Killed process \d+ \([\w.-]{1,16}\)',
  r"lowmemorykiller: Killing '[\w.-]{1,16}' \(\d+\) \(tgid \d+\), adj -?\d+")))
KILLED = re.compile(r"Kill(?:ed|ing)? (?:process )?(?:'[\w.-]+' \()?(\d+)\b")  # The kernel had no memory left, and which process it ended
RESOLVER = {getattr(socket, name): name for name in dir(socket) if name.startswith('EAI_')}
OWN = ('Damaged piece', 'Oversized reply')  # Of jetson_disk.py


def short(error):
  """An error for others to read: its kind and what the system calls it."""
  name = type(error).__name__
  if isinstance(error, urllib.error.HTTPError):
    return f'HTTP {error.code}'
  if isinstance(error, urllib.error.URLError) and isinstance(error.reason, BaseException):
    return short(error.reason)
  if isinstance(error, ssl.SSLError):
    reason = str(getattr(error, 'reason', None))
    return f'{name} {reason}' if re.fullmatch(r'[A-Z0-9_]{1,60}', reason) else name
  if isinstance(error, socket.gaierror):
    return f'DNS {RESOLVER.get(error.errno, error.errno)}'
  if isinstance(error, OSError) and isinstance(error.errno, int):
    return f'{name} {error.errno} {os.strerror(error.errno)}'
  tool = re.match(r'([\w.-]{1,30}) failed: ', str(error)) if type(error) is RuntimeError else None  # A command: its output stays here.
  return f'{name}: {tool[1]} failed' if tool else f'{name}: {error}' if str(error) in OWN else name


def boot():
  try:
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
  except OSError:
    return None


def commit(root):
  """HEAD without a process."""
  try:
    folder = root / '.git'
    if folder.is_file():
      folder = Path(folder.read_text().split(':', 1)[1].strip())
    head = (folder / 'HEAD').read_text().strip()
    if not head.startswith('ref: '):
      return head
    if (folder / 'commondir').is_file():  # A second worktree has only its own HEAD.
      folder = folder / (folder / 'commondir').read_text().strip()
    path = folder / head[5:]
    if path.is_file():
      return path.read_text().strip()
    for line in (folder / 'packed-refs').read_text().splitlines():
      if line.endswith(' ' + head[5:]):
        return line.split()[0]
  except (OSError, IndexError, ValueError):
    pass
  return None


def give(path):
  """To the ordinary user of the comma, who runs Carrot Web. No change of the user: that would be for all threads of the job."""
  if os.getuid() == 0:  # The real one, which the job never changes. Anyone else makes files of their own.
    user = pwd.getpwnam('comma')
    os.chown(path, user.pw_uid, user.pw_gid)


class Kernel:
  """New messages of the kernel about USB and disks, each time it is asked. The device gives one record per read."""

  def __init__(self, source=lambda: os.open('/dev/kmsg', os.O_RDONLY | os.O_NONBLOCK)):
    try:
      self.fd = source()
    except OSError:
      self.fd = None
    self.more = False

  def lines(self, limit=RECORDS_MAX):
    self.more = False
    for _ in range(limit if self.fd is not None else 0):
      try:
        record = os.read(self.fd, 8192)
      except BrokenPipeError:  # The oldest ones were overwritten meanwhile. It goes on with the next.
        continue
      except OSError:
        return
      if not record:
        return
      head, _, rest = record.partition(b';')
      message = MESSAGES.match(rest.split(b'\n')[0].decode(errors='replace'))
      with contextlib.suppress(ValueError, IndexError):
        if message:
          yield int(head.split(b',')[2]) / 1e6, message[0]
    self.more = self.fd is not None

  def close(self):
    fd, self.fd = self.fd, None
    if fd is not None:
      os.close(fd)


class Silent:
  name = None
  watch = staticmethod(lambda: {'stage': 'check'})

  def add(self, event, **values):
    pass


class Log(Silent):
  """Nothing here is a reason to stop the job, or to keep it waiting. "watch" says where the job is, for the line of every minute."""

  def __init__(self, clock=time.monotonic, kernel=Kernel):
    self.clock, self.kernel_source = clock, kernel
    self.queue, self.end, self.closing, self.thread = queue.Queue(maxsize=500), None, False, None
    self.lines, self.often, self.heard, self.dirty = 0, 0, 0, False
    self.early, self.held, self.closers = collections.deque(maxlen=EARLY_MAX), collections.deque(maxlen=HELD_MAX), []

  def open(self, state, root):
    self.begun = self.last = self.clock()
    self.at = time.time()  # noqa: TID251 - shown as a time of the day
    name = f'{int(self.at)}-{os.getpid()}-{secrets.token_hex(3)}'
    with contextlib.suppress(RuntimeError):
      thread = threading.Thread(target=self.run, args=(state, name, root), daemon=True)
      thread.start()
      self.thread, self.name = thread, name

  def __enter__(self):
    return self

  def __exit__(self, *_):
    self.closing = True
    if self.thread is not None:
      self.wake()
      self.thread.join(PATIENCE)

  def wake(self, item=None):
    with contextlib.suppress(queue.Full):  # Then the disk of the comma hangs, and the line is lost.
      self.queue.put_nowait(item)

  def add(self, event, **values):
    if self.thread is None or self.end is not None:
      return
    item = (event, self.clock(), values)
    if event in ENDS:
      self.end, item = item, None
    self.wake(item)

  # -- In the thread

  def prepare(self, state, name):
    if not state.exists():  # In one step: the job may use the folder at any moment, as the other user.
      fresh = state.with_name(f'.{state.name}-{os.getpid()}')
      fresh.mkdir(mode=0o700)
      try:
        give(fresh)
        fresh.rename(state)
      except (OSError, LookupError):
        fresh.rmdir()
        if not state.exists():  # Else the job has just made it and put something in. One that is not the user's would stop every job.
          raise
    folder = state / FOLDER
    folder.mkdir(mode=0o700, exist_ok=True)
    give(folder)
    for old in sorted((path for path in folder.iterdir() if NAME.fullmatch(path.name)), key=lambda path: int(path.name.split('-')[0]))[:-(KEPT - 1)]:
      old.unlink()
    self.fd = os.open(folder / name, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_APPEND, 0o600)
    self.closers.append(lambda: os.close(self.fd))
    give(self.fd)
    self.kernel = self.kernel_source()
    self.closers.append(lambda: self.kernel.close())
    entry = os.open(folder, os.O_RDONLY)
    self.closers.append(lambda: os.close(entry))
    with contextlib.suppress(OSError):
      os.fsync(entry)

  def run(self, state, name, root):
    with contextlib.suppress(Exception):
      self.prepare(state, name)
      self.known = {'at': self.at, 'mono': self.begun, 'boot': boot(), 'commit': (commit(root) or '')[:8]}
      while self.end is None and not self.closing or not self.queue.empty():
        self.step()
      if self.end is not None:
        self.write(*self.end)
        self.sync()
        if self.end[0] == 'error' and self.kernel.fd is not None:
          time.sleep(LATE)
        until = time.monotonic() + LATE
        self.listen()
        while self.kernel.more and time.monotonic() < until:  # A job that ends at once has not read what was before it.
          self.listen()
        self.tell(self.early)
        self.tell(self.held)  # Over the limit, and still the ones that say the most
        self.sync()
    for close in self.closers:
      with contextlib.suppress(Exception):
        close()

  def step(self):
    try:
      item = self.queue.get(timeout=TICK)
    except queue.Empty:
      item = None
    if item is not None:
      self.write(*item)
    if self.lines:  # The first line tells a reader when the others were.
      if self.clock() - self.last >= BEAT:
        self.write('progress', self.clock(), self.watch())
      self.sync()
      self.listen()
      self.sync()

  def write(self, event, when, values):
    self.often += event in OFTEN
    if self.often > OFTEN_MAX and event in OFTEN or self.lines > LINES_MAX and event not in ENDS:
      return
    if self.often == OFTEN_MAX and event in OFTEN:
      event, values = 'less', {}
    if event == 'start':
      values = {**self.known, **values}
    line = json.dumps({'t': round(when - self.begun, 1), 'event': event, **values}, ensure_ascii=False, default=str)
    with contextlib.suppress(OSError):
      os.write(self.fd, line.encode(errors='replace') + b'\n')
    self.lines, self.dirty = self.lines + 1, True
    if event != 'kernel':
      self.last = when

  def listen(self):
    if self.kernel.fd is None:  # Perhaps it was opened while the job was the other user for a moment.
      self.kernel = self.kernel_source()
    for when, message in self.kernel.lines():
      if when < self.begun:
        if when >= self.begun - BEFORE:
          self.early.append((when, message))
      elif self.heard < KERNEL_MAX:
        self.heard += 1
        self.write('kernel', when, {'text': message})
      else:
        self.held.append((when, message))
    if not self.kernel.more:  # The whole time before the job was read.
      self.tell(self.early)

  def tell(self, messages):
    while messages:
      when, message = messages.popleft()
      self.write('kernel', when, {'text': message})

  def sync(self):
    if self.dirty:
      self.dirty = False
      with contextlib.suppress(OSError):
        os.fsync(self.fd)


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


def alive(pid):
  return Path('/proc', pid).exists()


def read(state, name, kernel=Kernel, boot=boot, alive=alive, clock=time.monotonic):
  """The log of a job that has reported its end. "open" while the job still writes its last lines. When it could not say how it
  ended, the last line says what is known."""
  if not isinstance(name, str) or not NAME.fullmatch(name):
    return None
  events, writes = [], alive(name.split('-')[1])  # Before the file: the last lines may come right after it was read.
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
  first, last = events[0], max(event['t'] for event in events)
  here = first.get('boot') is not None and first['boot'] == boot()
  writes = here and writes and clock() - first['mono'] - last < 2 * BEAT  # Else another process has its number now.
  end = next((event for event in events if event['event'] in ENDS), None)
  if end is not None:
    end['t'] = last  # What the kernel said a moment later is a reason for it.
  elif not writes:
    end = {'t': last, 'event': 'gone' if here else 'cut'}
    events.append(end)
    if here:  # Perhaps the kernel ended it. What it says much later is about something else.
      source = kernel()
      try:
        later = [{'t': round(when - first['mono'], 1), 'event': 'kernel', 'text': message} for when, message in source.lines(20 * RECORDS_MAX)
                 if last < when - first['mono'] <= last + 2 * BEAT]
      finally:
        source.close()
      # Only since it began: another process can have had its number before.
      killed = [event for event in events + later if event['event'] == 'kernel' and event['t'] >= 0
                and name.split('-')[1] in KILLED.findall(event.get('text', ''))]
      if killed:
        end['why'] = 'memory'
      events += later[:20] + [event for event in later[20:] if event in killed]
  events = thin(sorted(events, key=lambda event: (event['t'], event is end)))
  shown = events[-SHOWN_MAX:]
  return {'name': name, 'at': first['at'], 'commit': first.get('commit'), 'open': writes,
          'lines': shown if any(event is first for event in shown) else [first, *shown]}
