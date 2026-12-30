"""Let a Jetson with permanent power sleep while the car is parked. The comma's USB wakes it.

The rule: with the comma on the USB the Jetson is awake, without it the Jetson sleeps. The comma sends this program along with
every call (openpilot/selfdrive/modeld/jetlink/nap.py), so a Jetson needs no update for it. "ask" says whether the Jetson can
sleep now. If the comma then says so it leaves "sleep" running, and the comma goes off the bus, or it takes that back with "stay".
Nothing here runs unless the comma asked for it, and a Jetson that was just started stays awake.

Measured on an Orin NX (L4T R36.4.7, firmware 36.5.2), 2026-12-26: 14 of 14 naps woke. From the comma's signal it took 1.8 s until
Linux ran, 3.2 s to the network and 4 s to the first command. Suspending while anything on the USB is active ends in a restart by
the watchdog, so all of it has to be idle first.
"""
import fcntl
import json
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import sys
import time

UNIT = 'hl-nap.service'
NOTES = Path('/run/hl-nap.json')  # The last nap, for the comma
WOKEN = Path('/run/hl-cluster/woken')  # cluster_host.py: when the comma woke this Jetson (CLOCK_BOOTTIME)
RECEIVER = Path('/run/hl-cluster/receiver.lock')  # cluster_link.py
UPDATE, UNCONFIRMED = Path('/run/hl-jetson-update.lock'), Path('/opt/hl-jetson/unconfirmed')  # update.py
DEVICES = Path('/sys/bus/usb/devices')
CONTROLLER = Path('/sys/devices/platform/bus@0/3610000.usb')
CLOCKS = Path('/sys/class/rtc')
STATE = Path('/sys/power/state')
COMMA, PANEL = ('1209', '0001'), '1cbe'
FIRMWARE = (36, 4, 3)  # Older ones fall asleep again 6 s after waking.
WORD, LEAVE, IDLE = 10, 20, 20  # s for the comma's last word, for it to go off the bus, and for the USB to become idle
FRESH = 300  # s after its start. On 2026-12-30 one that slept about a minute after an update had restarted it did not wake again.
ALARM, LOOK, SOON = 1800, 10, 5  # s: in case the comma's signal did not wake it, look for the comma every half hour
BACK = 40  # s for the comma to show up after something else than the alarm woke this Jetson
TRIES, PAUSE, REST = 3, 20, 600  # After three failures it tries again every ten minutes.
MINE, OTHERS = {}, {}  # each clock's alarms: all that were set here, and the last one of somebody else


class Refused(Exception):
  pass


def read(path):
  try:
    return Path(path).read_text().strip()
  except OSError:
    return ''


def write(path, value):
  Path(path).write_text(value)


def run(*command):
  return subprocess.run(command, capture_output=True, text=True, timeout=20)


def devices():
  return [entry for entry in DEVICES.glob('*-*') if ':' not in entry.name and read(entry / 'idVendor')]


def comma():
  return any((read(entry / 'idVendor'), read(entry / 'idProduct')) == COMMA for entry in devices())


def users(*paths):
  """Processes that have one of these open."""
  found = set()
  for link in Path('/proc').glob('[0-9]*/fd/*') if paths else ():
    try:
      if os.readlink(link) in paths:
        found.add(int(link.parts[2]))
    except OSError:
      pass
  return found


def panel_in_use():
  """Its program opens the device only to show something."""
  return bool(users(*(f"/dev/bus/usb/{int(read(entry / 'busnum')):03d}/{int(read(entry / 'devnum')):03d}"
                      for entry in devices() if read(entry / 'idVendor') == PANEL)))


def end_receiver():
  """The program that took the display's data does not know that the comma is gone, and a second one would be turned away."""
  for pid in users(str(RECEIVER)):
    try:
      os.kill(pid, signal.SIGTERM)
    except OSError:
      pass


def strangers():
  """Somebody at a terminal over SSH, on whatever port, or a command that is neither this one nor the taker of the display's data."""
  if any(line.split()[1:2][0].startswith('pts/') for line in run('who').stdout.splitlines() if len(line.split()) > 1):
    return True
  rows = {}
  for line in run('ps', '-eo', 'pid=,ppid=,args=').stdout.splitlines():
    pid, parent, args = line.split(None, 2)
    rows[int(pid)] = int(parent), args
  mine, pid = set(), os.getpid()
  while pid in rows and pid not in mine:
    mine.add(pid)
    pid = rows[pid][0]
  session, taker = re.compile(r'sshd: \S+@'), re.compile(r'(\S*sh -c )?\S*/python3 -IB \S+/jetson_v3/cluster_link[.]py( video)?')  # cluster_link.REMOTE
  return any(pid not in mine and session.match(rows.get(parent, (0, ''))[1]) and not taker.fullmatch(args) or args.endswith('@internal-sftp')
             for pid, (parent, args) in rows.items())


def updating():
  if UNCONFIRMED.exists():
    return True
  try:
    with UPDATE.open() as stream:
      fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
  except BlockingIOError:
    return True
  except OSError:
    pass
  return False


def busy():
  """Why it must stay awake, or None."""
  if updating():
    return 'update'
  if time.monotonic() < FRESH:
    return 'started'
  if run('systemctl', 'is-active', '--quiet', 'hl-model-build.service').returncode == 0:
    return 'model'
  if run('ss', '-Htn', 'state', 'established', '( sport = :22 )').stdout.strip() or strangers():
    return 'login'
  return 'panel' if panel_in_use() else None


def able():
  if 'mem' not in read(STATE).split() or '[deep]' not in read('/sys/power/mem_sleep'):
    raise Refused('platform')
  found = re.search(r'Current version: (\d+)\.(\d+)\.(\d+)', run('nvbootctrl', 'dump-slots-info').stdout)
  if not found or tuple(map(int, found.groups())) < FIRMWARE:
    raise Refused('firmware')
  if read(CONTROLLER / 'power/wakeup') != 'enabled':
    raise Refused('platform')
  if not alarms():  # One of somebody else shows that they work, and has to stay.
    works = set_alarm(ALARM)
    set_alarm(0)
    if not works:
      raise Refused('platform')


def notes():
  try:
    value = json.loads(NOTES.read_text())
    return value if isinstance(value, dict) else {}
  except (OSError, ValueError):
    return {}


def ask(source):
  """The unit has the program too: nothing of it needs to be installed."""
  if run('systemctl', 'is-active', '--quiet', UNIT).returncode == 0:
    run('systemctl', 'stop', UNIT)  # From a try that the comma gave up
  able()
  if reason := busy():
    raise Refused(reason)
  print(json.dumps({'ok': True, 'last': notes()}), flush=True)
  if not select.select([sys.stdin], [], [], WORD)[0] or sys.stdin.readline().strip() != 'sleep':
    raise Refused('needed')
  NOTES.unlink(missing_ok=True)  # They were told. If the next nap does not even begin there are none.
  started = run('systemd-run', '--quiet', '--collect', '--unit', UNIT, '/usr/bin/python3', '-IBc', source, 'sleep')
  if started.returncode:
    raise Refused('start')
  return {}


def stay():
  run('systemctl', 'stop', UNIT)
  return {}


def until(done, limit, step=.05):
  end = time.monotonic() + limit
  while not (result := done()) and time.monotonic() < end:
    time.sleep(step)
  return result


def idle():
  return all(read(path / 'power/runtime_status') == 'suspended' for path in (*DEVICES.glob('usb*'), CONTROLLER))


def alarms():
  return {clock: int(at) for clock in CLOCKS.glob('rtc*') if (at := read(clock / 'wakealarm')).isdigit() and int(at)}


def set_alarm(seconds):
  """Every clock's own time at its alarm. One of somebody else, also a new one, stays and counts if it comes first. 0: only theirs."""
  set_at = {}
  for clock in CLOCKS.glob('rtc*'):
    if not seconds and clock not in MINE:
      continue
    try:
      now, found = int(read(clock / 'since_epoch')), read(clock / 'wakealarm')
      if found.isdigit() and int(found) not in (0, *MINE.get(clock, ())):
        OTHERS[clock] = int(found)
      # Noted before anything is written: the comma may take the nap back in between.
      at = min((at for at in (now + seconds, OTHERS.get(clock, 0)) if at > now), default=0)
      MINE.setdefault(clock, set()).add(at)
      write(clock / 'wakealarm', '0')
      if at:
        write(clock / 'wakealarm', str(at))
        set_at[clock] = at
    except (OSError, ValueError):
      continue
  return set_at


def suspend(back):
  """Returns whether the alarm ended it, None if it did not begin, and the seconds asleep."""
  os.sync()  # This can take seconds.
  if busy() or back():  # Here as well: it may be off the bus for a moment at the last look.
    return None, 0.
  mine = set_alarm(ALARM)
  if not mine:
    raise OSError('no clock to wake it')
  if any(at - int(read(clock / 'since_epoch') or 0) <= SOON for clock, at in mine.items()):
    return None, 0.  # Somebody else's goes off now, and would leave none for the time asleep.
  if back():  # Nothing may come between this look and the sleep: a comma that has arrived does not signal again.
    return None, 0.
  asleep = time.clock_gettime(time.CLOCK_BOOTTIME) - time.monotonic()
  write(STATE, 'mem')
  woke = time.clock_gettime(time.CLOCK_BOOTTIME)
  alarm = any(int(read(clock / 'since_epoch') or 0) >= at for clock, at in mine.items())
  if not alarm and WOKEN.parent.is_dir():
    write(WOKEN, repr(woke))
    WOKEN.chmod(0o644)
  return alarm, woke - time.monotonic() - asleep


def nap(note):
  if not until(lambda: not comma(), LEAVE):
    return 'comma stayed'
  seen = False

  def back():
    """Once is enough: it wants this Jetson awake, and may be off the bus for a moment to try again."""
    nonlocal seen
    seen = seen or comma()
    return seen

  end_receiver()
  failures = 0
  while not back():
    if busy():
      until(back, PAUSE)
      continue
    try:
      if not until(lambda: back() or idle(), IDLE):
        raise OSError('USB in use: ' + ' '.join(f"{entry.name}={read(entry / 'product')}" for entry in devices()))
      alarm, seconds = suspend(back)
    except OSError as error:
      failures += 1
      note(error=str(error)[:200])
      until(back, PAUSE if failures < TRIES else REST)
      continue
    if alarm is None:
      until(back, 1)
      continue
    failures = 0
    note(sleeps=1, asleep=seconds, alarms=int(alarm))
    until(back, LOOK if alarm else BACK)
  return 'comma back'


def sleep():
  value = {'sleeps': 0, 'asleep': 0., 'alarms': 0, 'error': None, 'end': None}

  def note(**more):
    for key, new in more.items():
      value[key] = value[key] + new if key in ('sleeps', 'asleep', 'alarms') else new
    NOTES.write_text(json.dumps({**value, 'asleep': round(value['asleep'], 1)}))

  note()
  signal.signal(signal.SIGTERM, lambda *_: sys.exit())  # stay(): what follows is undone.
  # By default the kernel keeps every device but a hub awake.
  kept = [entry / 'power/control' for entry in devices() if read(entry / 'idVendor') != COMMA[0] and read(entry / 'power/control') == 'on']
  for path in kept:
    try:
      write(path, 'auto')
    except OSError:
      pass
  try:
    note(end=nap(note))
  finally:
    set_alarm(0)
    for path in kept:
      try:
        write(path, 'on')
      except OSError:
        pass


def main():
  # python3 -IBc <this program> <action>
  action = sys.argv[1]
  if action == 'sleep':
    return sleep()
  try:
    answer = {'ok': True, **{'ask': lambda: ask(sys.orig_argv[-2]), 'stay': stay, 'notes': lambda: {'last': notes()}}[action]()}
  except Refused as error:
    answer = {'ok': False, 'why': str(error)}
  except (OSError, ValueError, subprocess.SubprocessError) as error:
    answer = {'ok': False, 'why': 'error', 'error': f'{type(error).__name__}: {error}'[:300]}
  print(json.dumps(answer), flush=True)


if __name__ == '__main__':
  main()
