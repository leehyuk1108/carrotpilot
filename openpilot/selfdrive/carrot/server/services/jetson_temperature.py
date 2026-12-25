"""The temperature of a Jetson that runs no model: its model server reports one only with the frames it works on.

Read over USB SSH, and only while somebody looks at the web page.
"""
import asyncio
import contextlib
from pathlib import Path
import subprocess
import sys
import time

from openpilot.common.jetlink_status import orin_health

EVERY = 10.  # s
KEPT = 30.  # s: a reading that failed once is not worth a blink
TOOLS = Path(__file__).resolve().parents[5] / 'tools/jetlink'
READ = 'cat /sys/class/thermal/thermal_zone*/temp 2>/dev/null; true'  # a zone that is switched off cannot be read
_value = _device = None
_read_at = _tried_at = -KEPT
_task = None


def _read():
  if str(TOOLS) not in sys.path:
    sys.path.append(str(TOOLS))
  import v3_usb
  _, command = v3_usb.connect(v3_usb.management.STATE)
  output = subprocess.run([*command, READ], capture_output=True, text=True, timeout=5, check=True).stdout
  return max(value for value in (int(line) / 1000 for line in output.split()) if 0 < value <= 150)


async def _refresh():
  global _value, _read_at
  with contextlib.suppress(Exception):
    value = await asyncio.to_thread(_read)
    if _task is asyncio.current_task():  # else it was read from the Jetson before this one
      _value, _read_at = value, time.monotonic()


async def fill(link, wait=0.):
  """Put the temperature into jetlink_status.web_status() when the model server did not."""
  global _task, _tried_at, _read_at, _device
  health = link.get('health') if isinstance(link, dict) else None
  if (not health or health.get('label') != 'jetSON' or link.get('protocol') != 3 or link.get('state') != 'ready' or not link.get('fresh')
      or link.get('active') or health.get('temp_c') is not None or health.get('severity') != 'unknown'):
    return
  if link.get('device') != _device:  # Another Jetson
    _device, _read_at, _tried_at = link.get('device'), time.monotonic() - KEPT, time.monotonic() - EVERY
    _task = None
  if _task is None or _task.done():
    if time.monotonic() - _tried_at >= EVERY:
      _tried_at = time.monotonic()
      _task = asyncio.create_task(_refresh())
  if wait and time.monotonic() - _read_at >= KEPT and _task is not None and not _task.done():
    await asyncio.wait([_task], timeout=wait)
  if time.monotonic() - _read_at < KEPT and link.get('device') == _device:  # else another one came while this one was read
    link['health'] = {**health, **orin_health(_value), 'fresh': True}
