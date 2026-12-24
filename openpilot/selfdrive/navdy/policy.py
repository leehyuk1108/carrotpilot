"""Persistent transport choice, independent of the paired Bluetooth identity."""
import fcntl
import os
import tempfile
import time
from pathlib import Path

PARAM = 'NavdyConnectionMode'
SOURCE_PARAM = 'CarrotNaviSource'      # 0 network, 1 Navdy HUD, 2 Bluetooth (the phone apps, no HUD: phone direct)
AMBIENT_PARAM = 'NavdyAmbientModule'   # phone direct: the car has an ambient light module for the comma to drive
LANE_CHANGE_MIN_PARAM = 'LaneChangeMinSpeed'   # km/h, 0-200
SOURCE_BLUETOOTH = 2
LEGACY_PHONE_DIRECT_MODE = 3   # phone direct was a Navdy connection mode until 2026-12-11; read as before


def _params(params):
  if params is None:
    from openpilot.common.params import Params
    params = Params()
  return params


def read_transport_mode(params=None):
  params = _params(params)
  # A running native Params table can predate a source-only update. Use its
  # resolved directory, not a second configuration file or a hard-coded root.
  path = Path(params.get_param_path(PARAM))
  try:
    with path.open('rb') as stream:
      raw = stream.read(17)
  except FileNotFoundError:
    return 0
  if len(raw) > 16 or raw.strip() not in (b'0', b'1', b'2', b'3'):
    raise ValueError('NavdyConnectionMode must be 0, 1, 2 or 3')
  return int(raw.strip())


def read_navigation_source(params=None) -> int:
  """CarrotNaviSource from its file, as above. Missing, unreadable or anything but 0-2 is 0 (network): the source
  only says whether the link is the phone's, and a damaged file must not stop the Navdy link."""
  try:
    with Path(_params(params).get_param_path(SOURCE_PARAM)).open('rb') as stream:
      raw = stream.read(17)
  except Exception:   # the bridge loop calls this every 5 s: never let it raise
    return 0
  return int(raw.strip()) if len(raw) <= 16 and raw.strip() in (b'0', b'1', b'2') else 0


def _read_value(params, key):
  """The stripped file value, as strict as read_navigation_source: None if missing, b'?' if too long (a damaged file
  can start with a valid value). Raises if unreadable."""
  try:
    with Path(params.get_param_path(key)).open('rb') as stream:
      raw = stream.read(17)
  except FileNotFoundError:
    return None
  return raw.strip() if len(raw) <= 16 else b'?'


def _write_file(params, key, raw):
  """The native writer's atomic write (temp file outside the `d` link, fsync, rename, fsync the folder). Also works
  for a running table that predates the key, whose put_int refuses it."""
  path = Path(params.get_param_path(key))
  fd, temp = tempfile.mkstemp(prefix='.tmp_value_', dir=path.parent.parent)
  try:
    with os.fdopen(fd, 'wb') as stream:
      fd = -1
      stream.write(raw)
      stream.flush()
      os.fsync(stream.fileno())
    os.replace(temp, path)
    temp = None
    folder = os.open(path.parent, os.O_RDONLY)
    try:
      os.fsync(folder)
    finally:
      os.close(folder)
  finally:
    if fd >= 0:
      os.close(fd)
    if temp is not None:
      Path(temp).unlink(missing_ok=True)


class _ParamsLock:
  """The lock the native writer holds while it renames a value into place (params.cc: FileLock on <params>/.lock).
  Held across the move's read and writes, a Carrot Web save lands wholly before the read (the move then sees it) or
  after the writes (the save wins), never in between (Codex review 2026-12-11). Gives up with TimeoutError (an
  OSError) after `wait` seconds (writers hold it for milliseconds; the bridge loop must not stall its feedback); the
  next 5 s check tries again."""
  def __init__(self, params, wait=0.25):
    self.path = Path(params.get_param_path(SOURCE_PARAM)).parent.parent / '.lock'
    self.wait = wait
    self.fd = -1

  def __enter__(self):
    self.fd = os.open(self.path, os.O_CREAT | os.O_RDONLY, 0o775)
    deadline = time.monotonic() + self.wait
    while True:
      try:
        fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return self
      except BlockingIOError:
        if time.monotonic() >= deadline:
          os.close(self.fd)
          self.fd = -1
          raise TimeoutError(f'{self.path} stayed locked') from None
        time.sleep(0.01)

  def __exit__(self, *exc):
    os.close(self.fd)   # also releases the lock
    self.fd = -1


def _write_checked(params, key, value):
  """The native writer's file write, read back. Under _ParamsLock, so never put_int: it takes the same lock and would
  wait for this process forever."""
  want = str(value).encode()
  _write_file(params, key, want)
  if _read_value(params, key) != want:
    raise OSError(f'{key} did not keep {value}')


def migrate_legacy_phone_direct(params=None) -> bool:
  """Moves phone direct out of the Navdy connection mode (3) into the navigation input (2, Bluetooth), where the
  settings now offer it: Navdy input with mode 3 becomes Bluetooth input with mode 0. Network input keeps its
  source; mode 3 then only kept a phone link whose guidance that input ignores. The source is written first, so a
  stop or a failed write in between still reads as phone direct, and a source that cannot be read leaves mode 3 as
  it is (raises; it still reads as phone direct). All under the native writer's lock. True when it changed anything."""
  params = _params(params)
  if read_transport_mode(params) != LEGACY_PHONE_DIRECT_MODE:
    return False
  with _ParamsLock(params):
    if read_transport_mode(params) != LEGACY_PHONE_DIRECT_MODE:   # saved again before the lock
      return False
    raw = _read_value(params, SOURCE_PARAM)
    if raw not in (None, b'0', b'1', b'2'):
      raise ValueError(f'{SOURCE_PARAM} unreadable; phone direct stays connection mode 3')
    if raw == b'1':
      _write_checked(params, SOURCE_PARAM, SOURCE_BLUETOOTH)
    _write_checked(params, PARAM, 0)
  return True


# carrot_serv reads the navigation input once, when it starts (mixing guidance sources while driving is unsafe), so
# network <-> the others applies at its restart. These /dev/shm files (gone at every boot) let everything else follow
# what it reads until then, however the input was saved or restored (Codex review 2026-12-11).
STARTED_SOURCE_PATH = Path('/dev/shm/carrot_navigation_input')   # carrot_man: the input carrot_serv started with
KEPT_LINK_PATH = Path('/dev/shm/navdy_link_policy')               # Navdy bridge: its link while Navdy input was saved
LINK_POLICIES = ('usb_first', 'usb_only', 'bluetooth_only', 'phone_direct')


def _read_shm(path, allowed):
  """One of `allowed` from one of the files above; None if missing or anything else. Never raises."""
  try:
    with path.open('rb') as stream:
      raw = stream.read(33)
    value = raw.decode().strip() if len(raw) <= 32 else None
  except Exception:
    return None
  return value if value in allowed else None


def _write_shm(path, value):
  """Never raises: a missing file only means following the saved input, as before."""
  try:
    temp = path.with_name(f'.{path.name}.{os.getpid()}')
    temp.write_bytes(str(value).encode())
    os.replace(temp, path)
  except Exception:
    pass


def publish_started_source(source, path=None, params=None, mode=None):
  """What carrot_serv started with: its input and the connection mode it read with it. Navdy HUD with the old
  connection mode 3 is phone direct, told as Bluetooth. Otherwise, as carrot_serv takes Navdy guidance alike for
  Navdy HUD and Bluetooth, which of the two is told from the settings as they are now, read together: the move of
  the old phone direct setting may have finished between carrot_serv's two reads (Codex review 2026-12-11). Never
  raises."""
  source = source if source in (0, 1, 2) else 0
  if source == 1 and mode == LEGACY_PHONE_DIRECT_MODE:
    source = SOURCE_BLUETOOTH
  elif source in (1, 2):
    try:
      saved, mode, _, _ = _read_pair(params)
      if saved in (1, 2):
        source = saved
      if source == 1 and mode == LEGACY_PHONE_DIRECT_MODE:
        source = SOURCE_BLUETOOTH
    except Exception:
      pass
  _write_shm(path or STARTED_SOURCE_PATH, source)


def read_started_source(path=None):
  """The input carrot_serv started with (0-2), None before it says. Never raises."""
  value = _read_shm(path or STARTED_SOURCE_PATH, ('0', '1', '2'))
  return None if value is None else int(value)


def guidance_source(params=None, *, started_path=None) -> int:
  """The input carrot_serv takes guidance from: what it started with, or the saved one before it says. Mapbox and
  the Carrot Web map follow this, not the saved input. Never raises."""
  started = read_started_source(started_path)
  return started if started is not None else read_navigation_source(params)


def stored_int(value, default=0):
  """A params.get value as an int; missing or damaged is `default`. params.get casts in Python, never raising on a
  damaged value; the native get_int's std::stoi would end the process (Codex review 2026-12-11)."""
  if isinstance(value, (bytes, bytearray)):
    value = value.decode('utf-8', 'replace')
  try:
    return int(value)
  except (TypeError, ValueError):
    return default


def _read_pair(params, wait=0.25):
  """(saved input, connection mode, the error reading the mode, busy) read together under the native writer's lock,
  which a restore or the move of the old phone direct setting holds while writing both: never one from before such a
  write and the other from after (Codex review 2026-12-11). Busy (and read unlocked) when the lock stayed taken past
  its second; unlocked too where there is no lock to take. Never raises."""
  busy = False
  try:
    lock = _ParamsLock(_params(params), wait)
    lock.__enter__()
  except TimeoutError:
    lock, busy = None, True
  except Exception:
    lock = None
  try:
    saved = read_navigation_source(params)
    try:
      mode, error = read_transport_mode(params), None
    except (OSError, ValueError) as caught:
      mode, error = None, caught
  finally:
    if lock is not None:
      lock.__exit__(None, None, None)
  return saved, mode, error, busy


def read_navigation_pair(params=None):
  """(input 0-2, connection mode 0-3 or None) for carrot_serv to start with: read together under the params lock, so
  the move of the old phone direct setting lands wholly before or after both (Codex review 2026-12-11). From the
  files, never the native getInt, whose std::stoi would end the process on a damaged value: a damaged or missing
  input is network (0), a damaged mode None. Never raises."""
  try:   # once, at start: it can wait for a write (writers hold the lock for milliseconds) longer than the bridge
    saved, mode, _, _ = _read_pair(params, wait=3.0)
  except Exception:
    return 0, None
  return saved, mode


def link_policy(legacy_bluetooth_only, params=None, *, keep=False, previous=None, started_path=None, kept_path=None):
  """(policy, connection mode or None, error) the Navdy bridge links with. Never raises.

  The saved input and the HUD's connection mode, at once: Navdy HUD <-> Bluetooth and the connection mode switch
  live. With network saved while carrot_serv still reads Navdy guidance, the link it had while Navdy HUD or Bluetooth
  was saved stays until the restart, whatever the connection mode became since (a restored backup, the old mode 3
  moving). `keep` (the bridge only) remembers that link. While a write of both holds the params lock past a second,
  the bridge's `previous` link stays and nothing is remembered (Codex review 2026-12-11)."""
  saved, mode, mode_error, busy = _read_pair(params)
  if busy and previous in LINK_POLICIES:
    return previous, None, ''
  started = read_started_source(started_path)
  held = saved == 0 and started in (1, 2)
  if held:
    kept = _read_shm(kept_path or KEPT_LINK_PATH, LINK_POLICIES)
    if kept is not None:
      return kept, None, ''
  source = started if held else saved
  try:
    if mode_error is not None:
      raise mode_error
    policy, error = transport_policy(mode, legacy_bluetooth_only, source), ''
  except (OSError, ValueError) as caught:
    mode = None
    # Bluetooth input links the phone whatever the HUD's connection mode says, even a damaged one
    policy, error = ('phone_direct', '') if source == SOURCE_BLUETOOTH else ('invalid', str(caught)[:160])
  if keep and not busy and not held and saved in (1, 2) and policy in LINK_POLICIES:
    _write_shm(kept_path or KEPT_LINK_PATH, policy)
  return policy, mode, error


def phone_direct_selected(mode, source) -> bool:
  return source == SOURCE_BLUETOOTH or mode == LEGACY_PHONE_DIRECT_MODE


def read_ambient_module(params=None) -> bool:
  """Whether phone direct mode drives an ambient light module (off unless set: most cars have none, and looking for
  one keeps a Bluetooth LE scan going). Unreadable or anything but 1 is off."""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    # As above: the file, not the native table, which can predate the key.
    with Path(params.get_param_path(AMBIENT_PARAM)).open('rb') as stream:
      raw = stream.read(65)
  except Exception:   # the bridge loop calls this every 5 s: never let it raise
    return False
  return len(raw) <= 64 and raw.strip() == b'1'   # anything longer or else (a damaged file) is off


def transport_policy(mode, legacy_bluetooth_only, source=0):
  # No HUD at all: the comma takes the HUD's place on the phone's Bluetooth link (phone_link.py, 2026-12-09).
  # Bluetooth navigation input since 2026-12-11, whatever the HUD's connection mode says (even a damaged one); the
  # old connection mode 3 still reads the same.
  if source == SOURCE_BLUETOOTH:
    return 'phone_direct'
  if type(mode) is not int or mode not in (0, 1, 2, 3):
    raise ValueError('Invalid Navdy connection mode')
  if mode == LEGACY_PHONE_DIRECT_MODE:
    return 'phone_direct'
  if mode == 1:
    return 'usb_only'
  if mode == 2 or legacy_bluetooth_only:
    return 'bluetooth_only'
  return 'usb_first'


def read_lane_change_min_kph(params=None) -> float:
  """LaneChangeMinSpeed, the speed (km/h) from which openpilot starts a lane change, for the lane-change icon's green.
  Missing, unreadable or damaged is its default."""
  from openpilot.selfdrive.navdy.display import LANE_CHANGE_MIN_KPH
  try:
    raw = _read_value(_params(params), LANE_CHANGE_MIN_PARAM)
    return float(min(int(raw), 200)) if raw is not None and raw.isdigit() else LANE_CHANGE_MIN_KPH
  except Exception:   # the bridge loop calls this every 5 s: never let it raise
    return LANE_CHANGE_MIN_KPH
