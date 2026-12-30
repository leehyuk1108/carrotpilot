"""Local OS capability check. BlueZ being stopped is normal while the radio is off."""
from functools import cache
from pathlib import Path


@cache
def c4_variant(root=Path('/')):
  try:
    model = (root / 'sys/firmware/devicetree/base/model').read_bytes().rstrip(b'\0\n')
    if model != b'comma mici' or (root / 'VERSION').read_text().strip() != '20.8':
      return None
    release = root / 'etc/ssikssik-bluetooth-release'
    if not release.exists():
      return '20.8'
    return next((line[8:] for line in release.read_text().splitlines() if line.startswith('VARIANT=')), None)
  except (OSError, UnicodeError):
    return None


@cache
def c4_image_required(root=Path('/')):
  if not c4_variant(root):
    return False
  return not (root / 'usr/comma/bluetooth-radio').is_file() or not (root / 'usr/libexec/bluetooth/bluetoothd').is_file()


# This marker belongs to bt2 only. A later version must make its own migration decision.
BT2_MARKER = Path('/data/ssikssik-bt2-migration')


@cache
def boot_id():
  return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def bt2_status():
  if c4_variant() not in ('20.8', '20.8-ssikssik-bt1'):
    return None
  try:
    marker = BT2_MARKER.read_text().strip()
  except FileNotFoundError:
    return 'waiting'
  except (OSError, UnicodeError):
    return 'paused'
  # A fallback to the old OS or an explicit rollback must never trigger another flash.
  try:
    return 'ready' if marker == 'ready ' + boot_id() else 'paused'
  except OSError:
    return 'paused'
