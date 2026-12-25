"""Flash a comma pedal over the car's CAN (Carrot Web, Tools > comma pedal). No DFU key and nothing to unplug.

The pedal's bootloader takes the firmware itself: 500 kbit/s, requests on id 1, replies on id 2, ISO-TP frames without a
sequence check, one request at a time. The app enters it on a magic 0x200 message. It never writes its own sector and starts
an app only when the signature fits, so a flash that was cut off leaves a pedal that still answers here: do it again.

Carrot Web writes a request into shared memory. hardwared goes offroad while it is there, then pandad stops its C++ process,
which owns the panda, flashes and starts it again. The accelerator does nothing meanwhile, so the car has to be in P with the
engine off: read from the car itself right before the pedal enters its bootloader, and again right before the erase.
"""
from collections import deque
from contextlib import contextmanager, suppress
import fcntl
from functools import partial
import hashlib
import json
import os
from pathlib import Path
import secrets
import signal
import struct
import threading
import time

from openpilot.selfdrive.pandad import pedal_cal

FOLDER = Path(__file__).resolve().parent / 'pedal_fw'
# For the car that says so itself, from character 2 of its VIN and by character 10, the model year. Only what was measured on a real
# car: another model or year may need another calibration. car: how its fingerprint begins, for before it has said so.
IMAGES = {
  'bolt-2022': {'file': 'bolt_2022_2023.signed', 'sha256': '50245184d80946d33dff5ceb338c398a16219553b5acb2525a3a41400f0f1934',
                'car': 'CHEVROLET_BOLT', 'vin': 'G1F6', 'years': 'NP'},
  'traverse-2022': {'file': 'traverse_2022_2023.signed', 'sha256': '824ff4370640d35cfaabd303bf5592555e6eb10126380ffd923651ed5bd5de74',
                    'car': 'CHEVROLET_TRAVERSE', 'vin': 'GNE', 'years': 'NP'},
}
_SHM = Path('/dev/shm' if os.path.isdir('/dev/shm') else '/tmp')
REQUEST = _SHM / 'hl-pedal-request.json'
STATUS = _SHM / 'hl-pedal-status.json'
LOCK = _SHM / 'hl-pedal.lock'
BUSY = _SHM / 'hl-pedal-busy.lock'     # held while a flash runs, gone with its process
RECORD = Path('/data/hl-pedal.json')   # what this comma flashed last, and whether that is still to be finished
KEPT = Path('/data/hl-pedal-backup')   # what it made and compared: a pedal does not tell what is on it, so nothing else can be put back
KEEP = 5                               # of each car

OFFROAD_WAIT_S = 15.
START_S = 20.         # a request that pandad has not taken by then is void
ERASE_S = 60.         # and one it has taken does not touch the pedal, or begin to erase, later than this
HOLD_S = 90.          # one it has taken keeps the car offroad no longer than this
SENSOR, COMMAND = 0x201, 0x200
GEAR, ENGINE = 0x1f5, 0x0c9   # GM: ECMPRDNL2, ECMEngineStatus
VIN = (0x514, 0x4e1)          # GM: characters 2 to 9 and 10 to 17, once a second
MIN_MV = 11000        # power for the pedal has to last, and nobody is to be left with an empty battery
FRESH_S = 0.5         # they come 40 and 80 times a second
REST_S = 3.           # until the foot is off the pedal
REST_HOLD_S = 0.6     # that long, all the time: right after the power came, any pedal passes there on its way up
REST_GAP_S = 0.2      # and nobody knows what it gave in a longer silence
QUIET_S = 2.          # nor whether it is still the same one, when it was that long silent after the flash
SAME_REST = 0.06      # of what the pedal gives at rest: more off, and it is another one
SPIKE = 0.25          # what its low output may be off in one frame. A Traverse's was by 0.12 at most, a shorted sensor by ten times that.
ENGINE_RPM = 100
BL_IN, BL_OUT = 1, 2
ENTER = bytes.fromhex('cefaadde1e0bb00a')
APP_START = 0x08004000
SECTOR = 0x4000       # sectors 1 to 3; 0 is the bootloader
CHUNK = 0x10
TRIES = 3
FULL = 200            # messages: a read of the panda with fewer left nothing behind (16 kB, at most 70 bytes each)


class PedalError(Exception):
  def __init__(self, code, detail=''):
    super().__init__(detail or code)
    self.code = code


def sensor_ok(data):
  """A 0x201 message with the right checksum, as opendbc's crc8_pedal makes it."""
  if len(data) != 6:
    return False
  crc = 0xff
  for byte in reversed(data[:5]):
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ (0xd5 if crc & 0x80 else 0)) & 0xff
  return crc == data[5]


def blocked(car, now):
  """Why not now, from the car's newest GEAR and ENGINE frames {address: (not older than this, data)}. '' in P with the engine off."""
  if any(address not in car or now - car[address][0] > FRESH_S for address in (GEAR, ENGINE)):
    return 'off'
  if car[GEAR][1][3] & 15 != 1:
    return 'drive'
  return 'engine' if struct.unpack('>H', car[ENGINE][1][1:3])[0] / 4 >= ENGINE_RPM else ''


class LinkLost(Exception):
  """No answer, or not the right one. Everything can be written again."""


# ***** files *****

def read(path):
  try:
    value = json.loads(Path(path).read_text())
    return value if isinstance(value, dict) else None
  except (OSError, ValueError):
    return None


def write(path, value, sync=False):
  path = Path(path)
  part = path.with_name(f'{path.name}.{os.getpid()}.tmp')
  with open(part, 'w') as file:
    json.dump(value, file)
    if sync:
      file.flush()
      os.fsync(file.fileno())
  os.replace(part, path)


def image_for(frames):
  """(whether the car has said what it is, the image for it or None), from its newest frames {address: (time, data)}."""
  vin = b''.join(frames[address][1] for address in VIN if address in frames)
  if len(vin) != 16 or not vin.isalnum():
    return False, None
  text = vin.decode()
  return True, next((key for key, image in IMAGES.items() if text.startswith(image['vin']) and text[8] in image['years']), None)


def fits(key, frames, of=None):
  """Whether these newest frames are from the car that this image is for. of: the one it was made or asked for, as far as known."""
  if of is not None and pedal_cal.car_mark(frames) != of:
    return False
  return pedal_cal.is_car(frames) if key in pedal_cal.IMAGES else image_for(frames)[1] == key


def unfit(session, record, car=None):
  """Whether the calibration left the pedal of this car, by default the session's, with a firmware that is not for driving. That is
  every one of its own until the last step noted in the record that it was compared with the stock pedal."""
  record = record or {}
  of = session.get('car') or session.get('owner')
  car = car or of or record.get('car')
  if car and record.get('car') == car:
    if record.get('image') in pedal_cal.IMAGES:
      if not record.get('checked'):
        return True
    elif record.get('state') == 'done':
      if not record.get('loose'):
        return False   # a verified one came after it, and the accelerator is on it
    elif of == car:
      return True      # or began to
  return bool(session.get('touched') and of in (None, car) or car and car in session.get('left', ()))


def digest(made):
  """The name of what was kept: of everything in it that is flashed or compared."""
  return hashlib.sha256(json.dumps([made[name] for name in ('car', 'fit', 'stock', 'low_first')], sort_keys=True).encode()).hexdigest()[:16]


def sound(value, name):
  """Whether the kept one of this name is as it was written, with all it takes to compare it again."""
  try:
    return value['version'] == 1 and type(value['at']) is int and value['name'] == name == digest(value) and {'out', 'rest'} <= value['fit'].keys()
  except (KeyError, TypeError):
    return False


def kept(car=None):
  """The finished calibrations of this car, or of all, the newest first."""
  found = [value for path in KEPT.glob('*.json') if sound(value := read(path), path.stem) and car in (None, value['car'])]
  return sorted(found, key=lambda value: value['at'], reverse=True)


def keep(session):
  """Notes a finished calibration, so that its firmware can be put back later. Returns its name, and whether it was not there yet."""
  value = {'car': session['car'], 'fit': {**session['fit'], 'rest': max(session['check']['rest']['x'])}, 'stock': session['stock'],
           'low_first': bool(session.get('low_first'))}
  value |= {'version': 1, 'name': digest(value), 'at': int(time.time())}  # noqa: TID251 - shown as a date
  KEPT.mkdir(parents=True, exist_ok=True)
  path, there, new = KEPT / f"{value['name']}.json", None, False
  try:
    there = json.loads(path.read_text())   # what cannot be read is not written over
  except FileNotFoundError:
    new = True
  except ValueError:
    pass
  if not sound(there, value['name']):
    write(path, value, sync=True)
  return value['name'], new


def compared(was, name, session):
  """Notes that the pedal gives what the stock one does. was: the record of the flash it was compared after, which has to be the last
  one still. name: of the kept one that it was, or None for a new one, which is kept from now on. Returns its name, or None."""
  with locked():
    if request() or busy() or read(RECORD) != was:
      return None
    new = False
    if not name and was.get('kept') in [value['name'] for value in kept()]:
      name = was['kept']   # that flash was compared before
    if not name:
      name, new = keep(session)
    try:
      write(RECORD, {**was, 'checked': True, 'kept': name}, sync=True)
    except OSError:
      if new:   # it is not done
        (KEPT / f'{name}.json').unlink(missing_ok=True)
      raise
  return name


def prune(car, name):
  """Only the last few stay next to the one of that name, once everything about it is noted."""
  with suppress(OSError), locked():
    for old in [value for value in kept(car) if value['name'] != name][KEEP - 1:]:   # the clock may be wrong
      (KEPT / f"{old['name']}.json").unlink(missing_ok=True)


def load(key, session=None):
  if key in pedal_cal.IMAGES:
    try:
      return pedal_cal.image(key, session)
    except Exception as error:
      raise PedalError('image', str(error)) from error
  image = IMAGES.get(key)
  if not image:
    raise PedalError('image', 'unknown image')
  try:
    code = (FOLDER / image['file']).read_bytes()
  except OSError as error:
    raise PedalError('image', str(error)) from error
  if hashlib.sha256(code).hexdigest() != image['sha256'] or len(code) % 4 or len(code) > 3 * SECTOR:
    raise PedalError('image', 'damaged image')
  return code


@contextmanager
def locked():
  with open(LOCK, 'w') as file:
    fcntl.flock(file, fcntl.LOCK_EX)
    yield


def busy():
  """Whether a flash runs right now, however long it takes."""
  try:
    with open(BUSY) as file:
      fcntl.flock(file, fcntl.LOCK_SH | fcntl.LOCK_NB)
    return False
  except BlockingIOError:
    return True
  except OSError:
    return False


def request(now=None):
  """The request that holds the car offroad, or None."""
  value = read(REQUEST)
  try:
    age = (time.monotonic() if now is None else now) - float(value['t'])
  except (TypeError, KeyError, ValueError):
    return None
  return value if 0 <= age < (HOLD_S if value.get('taken') else START_S) else None


def ask(key, car=None):
  """Carrot Web, after it made sure of P. False when one is running. car: which one it is, as far as known."""
  session = pedal_cal.session()   # once, so that car and tables belong together
  code, rest = load(key, session), None
  if key in pedal_cal.IMAGES:
    car = session.get('car')
  if key == pedal_cal.FITTED:
    rest = session.get('raw', {}).get('rest', {}).get('x')   # of the pedal it was made for, without a foot. None when it is put back.
  with locked():
    if request() or busy():
      return False
    report('waiting', image=key)
    job = {'id': secrets.token_hex(8), 't': time.monotonic(), 'image': key, 'sha256': hashlib.sha256(code).hexdigest()}
    try:
      write(REQUEST, {**job, **({'car': car} if car else {}), **({'rest': rest} if rest else {})})
    except OSError:
      STATUS.unlink(missing_ok=True)   # nobody will do it
      raise
  return True


def take(job):
  """Only one gets it, and only while it still counts."""
  with locked():
    current = request()
    if not current or current.get('id') != job.get('id') or current.get('taken'):
      return False
    write(REQUEST, {**current, 'taken': True})
  return True


def report(stage, state='running', **more):
  write(STATUS, {'state': state, 'stage': stage, 'updated': time.monotonic(), **more})


def finish(job, state, **more):
  with locked():
    current = read(REQUEST)
    if current and current.get('id') != job.get('id'):
      return   # it took so long that there is a newer one
    try:
      report(state, state=state, image=job.get('image'), **more)
    except OSError:
      pass   # the C++ pandad has to come back whatever happens to the words about it
    REQUEST.unlink(missing_ok=True)


def other_rest(now, then):
  """Whether that is another pedal. Each channel by itself: one of them gives half of the other."""
  return any(abs(a - b) > SAME_REST * b for a, b in zip(now, then, strict=True))


def resting(near, then):
  """Whether the pedal's newest frames give what it gives at rest. Only the low output may spike, and not far: a fault that just
  began, or comes and goes, would hide behind the frames around it."""
  now, limit = near[-1], [SAME_REST if value == max(then) else SPIKE for value in then]
  return (min(now) > pedal_cal.DEAD and all(abs(a - b) <= most * b for a, b, most in zip(now, then, limit, strict=True)) and
          not other_rest(pedal_cal.settled(near), then))


# ***** the bootloader *****

class Link:
  def __init__(self, panda, bus=0):
    self.panda, self.bus = panda, bus
    self.beat = self.heard = 0.
    self.empty = float('-inf')         # what the panda still has came after this
    self.queue = []
    self.car = {}
    self.of = None                     # fits()
    self.inputs = float('-inf'), (0, 0)     # not older than this, the newest the pedal said
    self.near = deque(maxlen=pedal_cal.NEAR)
    self.rest = None                   # what it has to give without a foot
    self.calm = None                   # from when to when it did, up to its newest frame
    self.entered = False               # the bootloader
    self.asked = self.erased = False   # to erase

  def poll(self):
    """The panda falls silent without a heartbeat."""
    if time.monotonic() - self.beat > 0.3:
      self.panda.send_heartbeat(False)
      self.beat = time.monotonic()
    # How much later is not known: it may have waited there while this process did not run.
    frames, since = [], self.empty
    for _ in range(20):
      now = time.monotonic()
      batch = self.panda.can_recv()
      frames += batch
      if len(batch) < FULL:
        self.empty = now
        break
    read = time.monotonic()
    for address, data, bus in frames:
      data = bytes(data)
      if bus == self.bus and (address == BL_OUT and len(data) == 8 or address == SENSOR and sensor_ok(data)):
        self.queue.append((address, data))
        if address == SENSOR:
          self.inputs = since, struct.unpack('>HH', data[:4])
          self.near.append(self.inputs[1])
          if self.rest:
            if resting(self.near, self.rest):
              self.calm = self.calm[0] if self.calm and read - self.calm[1] <= REST_GAP_S else read, since
            else:
              self.calm = None
      elif bus == self.bus and address in (GEAR, ENGINE, *VIN) and len(data) == 8:
        self.car[address] = (since, data)

  def rested(self):
    """The pedal that was measured gives what it gave, until now."""
    return not self.rest or self.calm is not None and self.calm[1] - self.calm[0] >= REST_HOLD_S and time.monotonic() - self.calm[1] <= REST_GAP_S

  def check_car(self, key=None):
    """In P, engine off, enough battery. With a key also that this is the car for that image."""
    if self.panda.health()['voltage'] < MIN_MV:
      raise PedalError('battery')
    self.car.clear()
    end = time.monotonic() + (2.5 if key else 1.)
    while time.monotonic() < end and (blocked(self.car, time.monotonic()) == 'off' or key and not image_for(self.car)[0]):
      self.poll()
      time.sleep(0.0005)
    code = blocked(self.car, time.monotonic())
    if code:
      raise PedalError(code)
    if key and not fits(key, self.car, self.of):
      raise PedalError('car')

  def frame(self, address, timeout):
    end = time.monotonic() + timeout
    while True:
      for index, (found, data) in enumerate(self.queue):
        if found == address:
          del self.queue[:index + 1]
          return data
      self.queue.clear()
      if time.monotonic() > end:
        raise LinkLost(f'no frame {address:#x}')
      self.poll()
      time.sleep(0.0005)

  def send(self, *frames):
    self.panda.can_send_many([(BL_IN, frame.ljust(8, b'\0'), self.bus) for frame in frames])

  def transact(self, data, timeout=1., reply=True, last_look=None):
    """The bootloader takes no single frames, so data is always more than 7 bytes. last_look() comes right before the frames that
    make it act."""
    self.poll()
    self.queue.clear()
    self.send(struct.pack('>H', 0x1000 | len(data)) + data[:6])
    if self.frame(BL_OUT, min(timeout, 0.5))[0] & 0xf0 != 0x30:
      raise LinkLost('no flow control')
    rest = [data[index:index + 7] for index in range(6, len(data), 7)]
    if last_look:
      last_look()
    self.send(*(bytes([0x20 | (number + 1) & 15]) + part for number, part in enumerate(rest)))
    if not reply:
      return b''
    first = self.frame(BL_OUT, timeout)
    if first[0] < 8:
      return first[1:1 + first[0]]
    if first[0] & 0xf0 != 0x10:
      raise LinkLost('unexpected reply')
    size = (first[0] & 15) << 8 | first[1]
    answer = first[2:]
    self.send(b'\x30')
    while len(answer) < size:
      part = self.frame(BL_OUT, 0.5)
      if part[0] & 0xf0 != 0x20:
        raise LinkLost('unexpected reply')
      answer += part[1:]
    return answer[:size]

  def control(self, command, value=0, timeout=1., reply=True, last_look=None):
    return self.transact(struct.pack('<HHBBHHH', 0, 0, 0xc0, command, value, 0, 0), timeout, reply, last_look)

  def flasher(self, command=0xb0, value=0, timeout=1., last_look=None):
    answer = self.control(command, value, timeout, last_look=last_look)
    if len(answer) != 12 or answer[2] != command or answer[4:8] != b'\xde\xad\xd0\x0d':
      raise LinkLost('not a bootloader')
    return answer

  def wait_flasher(self, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
      try:
        self.flasher(timeout=0.1)
        return True
      except LinkLost:
        pass
    return False

  def leave(self):
    try:
      self.control(0xd8, timeout=0.5, reply=False)
    except LinkLost:
      pass

  def runs(self):
    try:
      return bool(self.frame(SENSOR, 3.))
    except LinkLost:
      return False

  def write_app(self, code, last_look, progress):
    self.flasher(0xb1)
    if not self.erased:   # Later there is nothing left to lose: the sooner it is complete, the better
      self.check_car()
    for sector in range(1, (len(code) - 1) // SECTOR + 2):
      if self.flasher(0xb2, sector, 5., None if self.erased else last_look)[1] != 0xff:
        raise LinkLost('erase failed')
      self.erased = True
    for offset in range(0, len(code), CHUNK):
      part = code[offset:offset + CHUNK]
      if self.transact(struct.pack('<HH', 2, len(part)) + part):
        raise LinkLost('unexpected reply')
      progress(offset + len(part))
    # A frame that got lost or came twice shows here: the bootloader itself does not check.
    if struct.unpack('<I', self.flasher()[8:12])[0] != APP_START + len(code):
      raise LinkLost('not all of it arrived')

  def sensors(self, skip=60, count=20, timeout=8.):
    """Both tracks as the restarted pedal reports them, past its averaging. Its state is not 0 while nobody commands it."""
    self.heard, quiet = time.monotonic(), False   # it was just told to start
    end = self.heard + timeout
    values, last = [], None
    while len(values) < skip + count:
      data = self.frame(SENSOR, max(0., end - time.monotonic()))
      if time.monotonic() - self.heard > QUIET_S:
        quiet, values, last = True, [], None   # what counts is what is there now
      self.heard = time.monotonic()
      if last is not None and data[4] & 15 == (last + 1) & 15:   # counts up while the app really runs
        values.append(struct.unpack('>HH', data[:4]))
      last = data[4] & 15
    if quiet:
      self.heard = 0.
    tracks, now = ([pedal_cal.middle([value[track] for value in found]) for track in (0, 1)] for found in (values[skip:], values[-5:]))
    return now if min(now) <= pedal_cal.DEAD else tracks   # it came off the accelerator just now


def silence(panda):
  """The panda sends nothing more and the relay is closed. Read back, as this must not be left undone."""
  for _ in range(TRIES):
    try:
      panda.set_safety_mode()
      if panda.health()['safety_mode'] == 0:
        return
    except Exception:
      pass
    time.sleep(0.05)
  panda.reset(reconnect=False)   # it starts silent
  raise PedalError('open', 'the panda did not go silent')


def flash(panda, key, tell=lambda stage, percent=None: None, mark=lambda state: None, late=float('inf'), job=None):
  """Returns the two 'tracks' after the flash, and when the pedal was 'heard' last, 0 if it was silent in between. mark() gets
  'unfinished' before the pedal is touched, '' when the old app runs again after all, and once the new one runs 'done', or 'loose'
  without the accelerator on it. After the time late no flash begins any more. job: what was asked for."""
  code, job = load(key), job or {}
  if job.get('sha256') not in (None, hashlib.sha256(code).hexdigest()):
    raise PedalError('image', 'not the one that was asked for')
  try:
    return _flash(panda, key, code, tell, mark, late, job.get('car'), job.get('rest'))
  finally:
    silence(panda)


def _flash(panda, key, code, tell, mark, late, of, rest):
  from opendbc.car.structs import CarParams
  mode = int(CarParams.SafetyModel.allOutput)
  panda.set_power_save(0)
  link = Link(panda)
  link.of = of
  link.check_car(key)
  if time.monotonic() > late:
    raise PedalError('stopped')
  panda.set_safety_mode(mode, 1)   # 1: the panda passes everything between the car and the camera
  if panda.health()['safety_mode'] != mode:
    raise PedalError('panda', 'the panda does not allow it')
  tell('find')

  def loose(inputs=None):
    """A calibration is for the pedal on this accelerator. Others may be written on the harness box alone."""
    return key in pedal_cal.IMAGES and min(inputs or link.inputs[1]) <= pedal_cal.DEAD

  try:
    link.frame(SENSOR, 1.5)
    end = time.monotonic() + 1.5
    while loose() and time.monotonic() < end:   # low at first: it averages
      link.frame(SENSOR, 1.5)
  except LinkLost:
    link.entered = link.wait_flasher(1.)
    if not link.entered or key == pedal_cal.FITTED and rest:   # that one is only for the pedal that was just measured, and it ran
      raise PedalError('absent') from None

  def look():
    now = time.monotonic()
    code = 'stopped' if now > late else blocked(link.car, now)
    if not code and not link.entered and (loose() or key in pedal_cal.IMAGES and now - link.inputs[0] > FRESH_S):
      code = 'absent'
    if not code and not link.entered and not link.rested():
      code = 'other_pedal'
    if code:
      raise PedalError(code)

  def last_look():
    look()
    link.asked = True

  shown = -1
  def progress(done):
    nonlocal shown
    percent = 100 * done // len(code)
    if percent >= shown + 4 or percent == 100:
      shown = percent
      tell('write', percent)

  try:
    mark('unfinished')   # From here on the pedal may be left in its bootloader
    if not link.entered:
      link.check_car()
      if key in pedal_cal.IMAGES:   # what the pedal says now, not what waited in the panda
        link.queue.clear()
        link.rest = rest
        with suppress(LinkLost):
          link.frame(SENSOR, 1.5)
          end = time.monotonic() + REST_S + REST_HOLD_S
          while not link.rested():
            if time.monotonic() > end:
              raise PedalError('other_pedal', f'{pedal_cal.settled(link.near)} instead of {rest}')
            link.frame(SENSOR, 1.5)
      look()
      link.entered = True
      panda.can_send(COMMAND, ENTER, link.bus)
      if not link.wait_flasher(4.):
        raise PedalError('refused')
    try:
      version = link.control(0xd6)
    except LinkLost:
      version = b''
    if b'DEBUG' not in version:   # It would refuse our signature, and the old app would be gone.
      raise PedalError('bootloader', version.decode('ascii', 'replace')[:40])
    for attempt in range(TRIES):
      shown = -1
      tell('write', 0)
      try:
        if not link.wait_flasher(2.):
          raise LinkLost('gone')
        link.write_app(code, last_look, progress)
        break
      except LinkLost as error:
        if attempt == TRIES - 1:
          raise PedalError('interrupted', str(error)) from error
  except Exception:
    with suppress(Exception):
      if link.entered and not link.erased:
        link.leave()   # The old app starts again, if it is still there
      if not link.asked and (not link.entered or link.runs()):
        mark('')
    raise
  tell('check')
  link.leave()
  try:
    tracks = link.sensors()
  except LinkLost:
    raise PedalError('rejected' if link.wait_flasher(1.) else 'silent') from None
  if not link.heard and key not in pedal_cal.IMAGES:   # it may be another one by now. After a calibration's the driver is asked, but this is the end
    raise PedalError('silent', 'it was off in between')
  mark('done' if min(tracks) > pedal_cal.DEAD else 'loose')
  if loose(tracks):
    raise PedalError('absent', 'not on the accelerator any more')
  return {'tracks': tracks, 'heard': link.heard}


# ***** pandad *****

def run(job, serials, open_panda=None):
  """Between two runs of the C++ pandad."""
  with open(BUSY, 'w') as file:
    fcntl.flock(file, fcntl.LOCK_EX)
    _run(job, serials, open_panda)


def _run(job, serials, open_panda):
  key, was = job.get('image'), read(RECORD)
  if open_panda is None:
    from panda import Panda
    open_panda = partial(Panda, disable_checks=False)
  begun = False

  def tell(stage, percent=None):
    try:
      report(stage, image=key, percent=percent)
    except OSError:
      pass

  def mark(state):
    nonlocal begun
    begun = bool(state)
    new = {'image': key, 'state': 'done', 'loose': True} if state == 'loose' else {'image': key, 'state': state}
    try:
      if state or was:
        write(RECORD, {**new, **({'car': job['car']} if job.get('car') else {})} if state else was, sync=True)
      else:
        RECORD.unlink(missing_ok=True)
    except OSError:
      if state == 'unfinished':   # The pedal is not touched when nobody would know later that it has to be finished
        raise
      if state in ('done', 'loose'):
        with suppress(OSError):
          RECORD.unlink()

  looked = ('off', 'absent', 'panda')   # Another panda may be the one in the car. The later of these says more.
  try:
    error = PedalError('off')
    for serial in serials:
      panda = open_panda(serial)
      try:
        finish(job, 'done', **flash(panda, key, tell, mark, job['t'] + ERASE_S, job))
        return
      except PedalError as found:
        if begun or found.code not in looked:
          raise
        if looked.index(found.code) > looked.index(error.code):
          error = found
      finally:
        panda.close()
    raise error
  except PedalError as error:
    finish(job, 'error', code=error.code, detail=str(error)[:200])
  except Exception as error:
    finish(job, 'error', code='unexpected', detail=str(error)[:200])


def wait(process, serials, offroad, leaving=lambda: False):
  """Popen.wait() for the C++ pandad. A request ends it, once the car is offroad, and is done here."""
  left = request()
  if left and left.get('taken'):   # by a pandad that is gone
    finish(left, 'error', code='stopped')
  ended = threading.Event()

  def watch():
    while not ended.wait(1.):
      job = request()
      if not job:
        continue
      if offroad():
        process.send_signal(signal.SIGINT)
        return
      if time.monotonic() - job['t'] > OFFROAD_WAIT_S:
        finish(job, 'error', code='onroad')

  thread = threading.Thread(target=watch, daemon=True)
  thread.start()
  process.wait()
  ended.set()
  thread.join()
  job = request()
  if job and offroad() and not leaving() and take(job):
    run(job, serials)
