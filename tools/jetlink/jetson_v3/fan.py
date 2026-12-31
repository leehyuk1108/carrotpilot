"""Turn the Jetson's fan slower or faster than NVIDIA's temperature table says.

The comma sends this program along with the percentage (openpilot/selfdrive/modeld/jetlink/fan.py), like nap.py, so a Jetson needs no
update for it. NVIDIA's own nvfancontrol goes on doing the work. It only reads a copy of its table with the speeds multiplied.
/etc/nvfancontrol.conf stays as it is, and the copy is in /run: a Jetson that starts anew has NVIDIA's table until the comma comes.

Slower ends where the fan would no longer turn evenly (LEAST), and where it gets hot. From WARM to HOT the speed goes back to
NVIDIA's, and above that it is NVIDIA's, whatever was chosen. Those are of nvfancontrol's temperature, the average of the processors'.
The Jetson slows itself down when any of them is at 99 C and turns itself off at 104.5 C.

What counts is the table that the running nvfancontrol has before it, not what was written or which command went well.
"""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

UNIT = 'nvfancontrol.service'
TABLE = Path('/etc/nvfancontrol.conf')
COPY = Path('/run/hl-fan/nvfancontrol.conf')
PROC, HWMON = Path('/proc'), Path('/sys/class/hwmon')
DROPIN = Path('/run/systemd/system') / (UNIT + '.d') / 'hl-fan.conf'
WARM, HOT = 75, 85  # C
STEADY, WAIT = 1., 6.  # s that it has to run with its new table, and that this takes at most
LOW, HIGH = 30, 300  # percent
LEAST = .16, .1  # of its most PWM and RPM. Any slower it stops, is pushed on, and so forth: 200 to 1900 rpm every 8 s (2026-12-31).
ROW = re.compile(r'^(\s*)(\d+)(\s+)(\d+)(\s+)(\d+)(\s+)(\d+)(\s*)$')


def at(rows, x):
  """The table between its rows, as nvfancontrol reads it."""
  if x <= rows[0][0]:
    return rows[0][2:]
  for (a, _, *low), (b, _, *high) in zip(rows, rows[1:], strict=False):
    if x <= b:
      part = (x - a) / (b - a) if b > a else 1.
      return [p + (q - p) * part for p, q in zip(low, high, strict=True)]
  return rows[-1][2:]


def scaled(rows, percent, warm, hot):
  """rows: (temperature or margin, hysteresis, PWM, RPM). warm and hot are in the same unit: a margin gets smaller as it gets hotter."""
  factor = percent / 100
  most = [max(row[column] for row in rows) for column in (2, 3)]
  least = [limit * share for limit, share in zip(most, LEAST, strict=True)]

  def speed(x):
    cool = min(max((hot - x) / (hot - warm), 0.), 1.)  # 1 up to WARM, 0 from HOT on
    by = factor if factor >= 1 else 1 + (factor - 1) * cool
    return [min(max(value * by, min(value, low)), high) for value, low, high in zip(at(rows, x), least, most, strict=True)]

  points = {row[0] for row in rows}
  if factor < 1:
    points |= {warm, hot}  # also when the table ends before
  for x in range(min(points) + 1, max(points)):  # the corners in between: where it cannot go any slower, or any faster
    if not min(warm, hot) < x < max(warm, hot) and any(abs(a + c - 2 * b) > 1 for a, b, c in zip(speed(x - 1), speed(x), speed(x + 1), strict=True)):
      points.add(x)
  return [(x, at_hysteresis(rows, x), *map(round, speed(x))) for x in sorted(points)]


def at_hysteresis(rows, x):
  return next((row[1] for row in rows if row[0] >= x), rows[-1][1])


def table(text, percent):
  """NVIDIA's file with all its profiles changed. None: there is none that this program understands."""
  limit = re.search(r'^\s*GROUP_MAX_TEMP\s+(\d+)', text, re.M)
  lines, result, profile, found, margin = text.splitlines(), [], None, 0, None
  for line in lines:
    if match := re.match(r'^\s*TMARGIN\s+(ENABLED|DISABLED)', line):
      margin = match[1] == 'ENABLED'
    if re.match(r'^\s*FAN_PROFILE\s+\w+\s*{', line):
      profile = []
    row = ROW.match(line)
    if profile is not None and row:
      profile.append((int(row[2]), int(row[4]), int(row[6]), int(row[8])))
      continue
    if profile is not None and re.match(r'^\s*}', line):
      if len(profile) < 2 or [row[0] for row in profile] != sorted({row[0] for row in profile}) or margin and not limit:
        return None
      warm, hot = (int(limit[1]) - WARM, int(limit[1]) - HOT) if margin else (WARM, HOT)
      result += ['\t\t' + '\t'.join(map(str, row)) for row in scaled(profile, percent, warm, hot)]
      profile, found = None, found + 1
    result.append(line)
  return '\n'.join(result) + '\n' if found and profile is None else None


def run(*command):
  try:
    return subprocess.run(command, capture_output=True, text=True, timeout=30)
  except subprocess.TimeoutExpired:
    return subprocess.CompletedProcess(command, 124, '', '')


def write(path, text):
  path.parent.mkdir(parents=True, exist_ok=True)
  temporary = path.with_suffix('.tmp')
  temporary.write_text(text)
  os.chmod(temporary, 0o644)
  temporary.replace(path)


def running():
  """The table before the nvfancontrol that runs now, or None: a copy that was replaced meanwhile is not what it has."""
  pid = run('systemctl', 'show', '-p', 'MainPID', '--value', UNIT).stdout.strip()
  if not pid.isdigit() or pid == '0' or run('systemctl', 'is-active', '--quiet', UNIT).returncode:
    return None
  try:
    return Path(PROC, pid, 'root', str(TABLE.resolve())[1:]).read_text()
  except OSError:
    return None


def restart(text):
  """Whether it runs with this table then, and goes on to."""
  for action in (['daemon-reload'], ['reset-failed', UNIT], ['restart', UNIT]):
    run('systemctl', *action)
  end, since = time.monotonic() + WAIT, None
  while time.monotonic() < end:
    since = None if running() != text else time.monotonic() if since is None else since
    if since is not None and time.monotonic() - since >= STEADY:
      return True
    time.sleep(.2)
  return False


def full_speed():
  """Nobody controls the fan any more."""
  for name in HWMON.glob('*/name'):
    if name.read_text().strip() == 'pwmfan':
      (name.parent / 'pwm1').write_text('255')


def choose(percent):
  if percent != 100 and not LOW <= percent <= HIGH:
    return {'ok': False, 'why': 'percent'}
  before = running()
  if before is None and not COPY.parent.exists():  # Somebody turned it off, or this Jetson has another program for its fan.
    return {'ok': percent == 100, 'why': 'service'}
  try:
    stock = TABLE.read_text()
    text = stock if percent == 100 else table(stock, percent)
  except (OSError, ValueError):
    if COPY.parent.exists():  # It may have the copy: the comma tries it again.
      if before is None:
        full_speed()
      return {'ok': False, 'why': 'failed'}
    text = None
  if text is None:
    return {'ok': False, 'why': 'table'}
  if before == text and DROPIN.exists() == (percent != 100):
    return {'ok': True, 'changed': False}
  if percent != 100:
    write(COPY, text)
    write(DROPIN, f'[Service]\nBindReadOnlyPaths={COPY}:{TABLE.resolve()}\n')
    if restart(text) or restart(text):
      return {'ok': True, 'changed': True}
  DROPIN.unlink(missing_ok=True)
  if restart(stock):
    return {'ok': True, 'changed': True} if percent == 100 else {'ok': False, 'why': 'refused'}  # It has NVIDIA's again.
  if running() is None:
    full_speed()
  return {'ok': False, 'why': 'failed'}  # The comma tries it again.


if __name__ == '__main__':
  print(json.dumps(choose(int(sys.argv[1]))), flush=True)
