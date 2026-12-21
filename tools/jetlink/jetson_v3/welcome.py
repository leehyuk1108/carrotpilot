"""ACC welcome for the dedicated NX TURZX. No model, vehicle control or suspend dependencies."""
from datetime import datetime
from functools import lru_cache
from io import BytesIO
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

HOME = Path(__file__).resolve().parent
RUNTIME = Path('/run/hl-welcome')
SETTINGS = Path('/var/lib/hl-welcome/display.json')
USB = Path('/sys/bus/usb/devices')
PANEL = 0x0092
LIFETIME = 45.
CLOCK = time.CLOCK_BOOTTIME if hasattr(time, 'CLOCK_BOOTTIME') else time.CLOCK_MONOTONIC


def now():
  return time.clock_gettime(CLOCK)


def event(name, **data):
  print(json.dumps(dict(event=name, boot=round(now(), 5), wall=round(time.time(), 5), **data)), flush=True)  # noqa: TID251 - cross-device timestamps


def validate(data):
  if not isinstance(data, dict) or data.get('kind') not in ('link', 'door', 'off'):
    raise ValueError('display event')
  for k, low, high in (('brightness', 0, 100), ('orientation', 0, 2), ('epoch', 1700000000, 4102444800)):
    if type(data.get(k)) is not int or not low <= data[k] <= high:
      raise ValueError(k)
  if data['orientation'] == 1 or type(data.get('ignition')) not in (bool, type(None)):
    raise ValueError('orientation or ignition')
  return data


def receive():
  data = validate(json.loads(sys.stdin.buffer.read(1024)))
  data['received'] = now()
  tmp = RUNTIME / f'{os.getpid()}.tmp'
  tmp.write_text(json.dumps(data))
  tmp.replace(RUNTIME / 'notice')
  print('OK')


@lru_cache(maxsize=10)
def font(size):
  from PIL import ImageFont
  return ImageFont.truetype(str(HOME / 'Pretendard-Bold.ttf'), size)


def render(epoch=None, ignition=None):
  """A neutral first frame doesn't depend on the NX clock, NTP or cached driving data."""
  from PIL import Image, ImageDraw
  im = Image.new('RGB', (1920, 462), '#060b10')
  draw = ImageDraw.Draw(im)
  for i in range(462):
    glow = math.exp(-((i-318)/169)**2)
    draw.line((0, i, 1919, i), fill=(6, 11+int(12*glow), 16+int(19*glow)))
  for i in range(14):
    points = []
    for x in range(0, 1924, 4):
      y = 340 + i*10 - 143*math.exp(-((x-1610+i*13)/272)**2) - 48*math.exp(-((x-430)/380)**2)
      points.append((x, int(y)))
    draw.line(points, fill=(14, 57-i*2, 78-i*3), width=2)
  draw.rounded_rectangle((116, 100, 163, 108), 4, fill='#59e2ca')
  draw.text((183, 103), 'HL PILOT', font=font(32), anchor='lm', fill='#88e9dc')
  draw.text((109, 223), '환영합니다', font=font(100), anchor='lm', fill='#f1f8fc')
  if epoch is None:
    # The light clears the horizon even with no working real-time clock.
    for r in range(143, 72, -1):
      a = (143-r)/70
      draw.arc((1550-r, 197-r, 1550+r, 197+r), 184, 356, fill=(9, int(21+34*a*a), int(32+38*a*a)), width=2)
    draw.arc((1477, 124, 1623, 270), 185, 355, fill='#95f6e6', width=5)
    for n in range(3):
      dx = (105, 70, 34)[n]
      draw.line((1550-dx, 195+n*11, 1550+dx, 195+n*11), fill=('#65dcca', '#449998', '#27717b')[n], width=3)
    draw.text((117, 331), '오늘도 좋은 하루 보내세요', font=font(38), anchor='lm', fill='#adc6d4')
  else:
    stamp = datetime.fromtimestamp(epoch)
    day = '월화수목금토일'[stamp.weekday()]
    draw.text((117, 331), f'{stamp.month}월 {stamp.day}일  {day}요일', font=font(40), anchor='lm', fill='#adc6d4')
    draw.text((1802, 155), stamp.strftime('%H:%M'), font=font(132), anchor='rm', fill='#f1f8fc')
    tag = '시동 감지' if ignition is True else '콤마 연결'
    draw.text((1794, 282), tag, font=font(32), anchor='rm', fill='#95dccc')
  buf = BytesIO()
  im.transpose(Image.Transpose.ROTATE_270).save(buf, 'JPEG', quality=92, subsampling=2)
  return buf.getvalue()


def discover(vid, pid):
  for path in USB.glob('*-*'):
    try:
      if ':' not in path.name and int((path / 'idVendor').read_text(), 16) == vid and int((path / 'idProduct').read_text(), 16) == pid:
        return path
    except (ValueError, OSError):
      pass
  return None


class Display:
  def __init__(self):
    # Shipped with the same WIP-FR USB driver as the comma. The vendor library logs in cwd.
    import cluster_usb_display as usb
    import openpilot.common.usbgpu_bus_lock as bus
    bus.USBGPU_BUS_LOCK_PATH = str(RUNTIME / 'panel.lock')
    usb._set_cluster_hud_connected = lambda value: None
    usb._usbgpu_reset_protected = lambda: True
    self.panel = usb.TuringUsbDisplay(expected_product_id=PANEL, brightness=0, display_fps=0, wait_for_frame_ack=True)
    self.panel._load_protocol_helpers()
    if self.panel._product_id[PANEL] != (462, 1920):
      raise ValueError('Unexpected panel geometry')

  def send(self, frame, orientation, brightness):
    panel = self.panel
    if panel.dev is None:
      # Only the exact panel, one attempt per poll, never a bus reset.
      panel.brightness = 0
      panel._connect_device()
      panel._initialize_device()
    panel.set_orientation(orientation, force=True)
    panel.send_jpeg(frame)
    if panel._frame_error_count:
      raise RuntimeError('Unconfirmed JPEG')
    panel.set_brightness(brightness or 40, force=True)

  def close(self):
    self.panel.close()
    self.panel.brightness = 0


def preferences():
  try:
    saved = json.loads(SETTINGS.read_text())
    return bool(saved['enabled']), int(saved['orientation']), int(saved['brightness'])
  except (OSError, KeyError, ValueError, TypeError):
    return True, 2, 40


def serve():
  from display_owner import hud_requested, panel_owner
  event('start')
  running = True

  def stop(*args):
    nonlocal running
    running = False

  signal.signal(signal.SIGTERM, stop)
  initial = (HOME / 'welcome.jpg').read_bytes()
  screen = Display()
  notice = RUNTIME / 'notice'
  # A service restart long after ACC came on must not replay the boot greeting.
  enabled, orientation, brightness = preferences()
  expires = LIFETIME if enabled and now() < LIFETIME and not (RUNTIME / 'started').exists() else 0.
  (RUNTIME / 'started').touch()
  current = initial
  data = None
  linked = False
  visible = False
  next_try = 0.
  update = -1
  prepared = None
  if expires:
    event('local_ready', size=len(current))
  while running:
    t = now()
    if not linked and t < 90 and discover(0x1209, 1):
      linked = True
      event('usb_attached')
    if notice.exists():
      try:
        notice.replace(RUNTIME / 'reading')
        msg = validate(json.loads((RUNTIME / 'reading').read_text()))
        t = now()
        if not 0 <= t - msg['received'] < 3:
          continue
        kind = msg['kind']
        event('comma_data', kind=kind, ignition=msg.get('ignition'))
        prefs = (kind != 'off', msg['orientation'], msg['brightness'])
        if preferences() != prefs:
          tmp = SETTINGS.with_suffix('.tmp')
          tmp.write_text(json.dumps(dict(zip(('enabled', 'orientation', 'brightness'), prefs, strict=True))))
          tmp.replace(SETTINGS)
        if kind == 'off':
          expires = 0.
        elif kind == 'door' or t < expires or (kind == 'link' and t < LIFETIME):
          expires = t + LIFETIME if kind == 'door' else max(expires, LIFETIME)
          data, update = msg, -1
          orientation, brightness = msg['orientation'], msg['brightness']
      except (OSError, TypeError, ValueError, KeyError):
        event('invalid_notice')
    if t >= expires or hud_requested():
      if visible:
        screen.close()
        visible = False
        event('dim')
      prepared = None
      time.sleep(.2)
      continue
    if data:
      epoch = data['epoch'] + int(t - data['received'])
      if epoch // 60 != update:
        current = render(epoch, data.get('ignition'))
        update = epoch // 60
        prepared = None
        event('data_ready', size=len(current))
    if prepared is not current:
      # Make the prepared frame inspectable even when the physical panel isn't plugged in.
      (RUNTIME / 'frame.tmp').write_bytes(current)
      (RUNTIME / 'frame.tmp').replace(RUNTIME / 'frame.jpg')
      prepared = current
      next_try = 0.
    if t >= next_try:
      next_try = t + .25
      if discover(0x1cbe, PANEL):
        try:
          with panel_owner() as acquired:
            if acquired:
              screen.send(current, orientation, brightness)
              event('panel_write', data=bool(data))
              visible = True
              next_try = float('inf')
        except Exception as exc:
          event('panel_failed', error=type(exc).__name__)
          screen.close()
          visible = False
          next_try = now() + 1.
    time.sleep(.04)
  screen.close()


if __name__ == '__main__':
  if sys.argv[1:] == ['receive']:
    receive()
  elif sys.argv[1:] == ['generate']:
    (HOME / 'welcome.jpg').write_bytes(render())
  elif sys.argv[1:] == ['serve']:
    serve()
  else:
    raise SystemExit('Expected receive, generate or serve')
