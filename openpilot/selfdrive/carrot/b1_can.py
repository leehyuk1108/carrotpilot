"""Carrot-B1 보드(트래버스 저속 CAN에 물린 ESP32)와 블루투스로 이야기하는 코드.

이 파일은 연결·암호·풀기까지만 한다. 스스로 보내는 것은 STREAM(받기 시작)뿐이고, 명령은 쓰는 쪽(b1_alerts.py)이
Board.send로 보낸다. 보드는 동시에 3대까지 붙는다. CarrotCAN의 comma/b1_can.py와 같은 파일이다(이 설명만 다르다).
위쪽(Session·parse)은 순수 계산이라 맥에서 시험하고, 아래쪽(Board)은 콤마의 BlueZ(D-Bus)를 쓴다.
"""
import asyncio
import hashlib
import hmac
import os
import struct
import sys
import time
from contextlib import suppress
from dataclasses import dataclass
from pathlib import Path

try:
  from Crypto.Cipher import AES

  def gcm_seal(key, nonce, plain):
    body, tag = AES.new(key, AES.MODE_GCM, nonce=nonce).encrypt_and_digest(plain)
    return body + tag

  def gcm_open(key, nonce, packet):
    return AES.new(key, AES.MODE_GCM, nonce=nonce).decrypt_and_verify(packet[:-16], packet[-16:])
except ImportError:
  from cryptography.exceptions import InvalidTag
  from cryptography.hazmat.primitives.ciphers.aead import AESGCM

  def gcm_seal(key, nonce, plain):
    return AESGCM(key).encrypt(nonce, plain, None)

  def gcm_open(key, nonce, packet):
    try:
      return AESGCM(key).decrypt(nonce, packet, None)
    except InvalidTag:
      raise ValueError('MAC check failed') from None

SERVICE = 'db340a90-804c-4ead-af37-8a0e6af754a1'
META = 'db340a92-804c-4ead-af37-8a0e6af754a1'
CLAIM = 'db340a95-804c-4ead-af37-8a0e6af754a1'
TX = 'db340aa0-804c-4ead-af37-8a0e6af754a1'
RX = 'db340aa1-804c-4ead-af37-8a0e6af754a1'
STREAM, SNAPSHOT = 1, 2
STATUS = struct.Struct('<BBIIHIIIIBBBBHBBIIBBBH24s8s')


@dataclass(frozen=True)
class Frame:
  address: int
  data: bytes
  extended: bool
  remote: bool
  seq: int       # 보드가 받은 순번. 전체 읽기 값은 0
  board_ms: int  # 보드가 받은 시각(켜진 뒤 ms)


@dataclass(frozen=True)
class Status:
  uptime: int
  total: int
  rate: int
  errors: int
  missed: int
  parked: bool
  gear: int
  firmware: str
  build: str = ''
  peers: int = 0
  claimed: bool = False
  reset: int = 0


class Session:
  """HELLO로 세션 키를 만들고, 그 뒤 패킷을 AES-256-GCM으로 감싸고 푼다."""
  def __init__(self, key, sid, nonce=None):
    self.sid, self.nonce = sid, nonce or os.urandom(16)
    bound = struct.pack('<I', sid) + self.nonce
    self.hello = b'H' + self.nonce + hmac.digest(key, b'B1 hello' + bound, 'sha256')[:16]
    self.key = hmac.digest(key, b'B1 session' + bound, 'sha256')
    self.sent = self.seen = self.lost = 0

  def _nonce(self, direction, number):
    return struct.pack('<BxxxII', direction, self.sid, number)

  def seal(self, plain):
    self.sent += 1
    return b'S' + struct.pack('<I', self.sent) + gcm_seal(self.key, self._nonce(2, self.sent), plain)

  def open(self, packet):
    if len(packet) < 21:
      raise PermissionError('보드가 키를 거절함') if packet[:4] == bytes(4) else ValueError('짧은 패킷')
    number, = struct.unpack_from('<I', packet)
    if number <= self.seen:
      raise ValueError('지난 번호')
    plain = gcm_open(self.key, self._nonce(1, number), packet[4:])
    self.lost += number - self.seen - 1
    self.seen = number
    return plain


def parse(plain):
  """('frames'|'snapshot', [Frame]) / ('end', 개수) / ('status', Status) / ('reply', (명령, 결과, 글)) / ('ota', (상태, 받은 바이트)) / ('other', bytes)"""
  kind = plain[0]
  if kind in (0xC1, 0xC2):
    count, seq, base = struct.unpack_from('<BII', plain, 1)
    at, out = 10, []
    for i in range(count):
      ident, dt, size = struct.unpack_from('<IHB', plain, at)
      data = plain[at + 7:at + 7 + size]
      if size > 8 or len(data) != size:
        raise ValueError('깨진 묶음')
      live = kind == 0xC1
      out.append(Frame(ident & 0x1FFFFFFF, data, bool(ident >> 31), bool(ident >> 30 & 1), seq + i if live else 0,
                       base + dt if live else max(0, base - dt * 100)))
      at += 7 + size
    if at != len(plain):
      raise ValueError('깨진 묶음')
    return ('frames' if kind == 0xC1 else 'snapshot'), out
  if kind == 0xC3:
    return 'end', struct.unpack_from('<H', plain, 1)[0]
  if kind == 0xD1 and plain[1] == 1:
    v = STATUS.unpack_from(plain)
    return 'status', Status(v[2], v[3], v[4], v[5], v[6] + v[7], v[11] == 1, v[10], v[22].split(b'\0')[0].decode(),
                            v[23].split(b'\0')[0].decode(), v[14], v[20] == 1, v[18])
  if kind == 0xE1:
    return 'reply', (plain[1], plain[2], plain[3:].decode(errors='replace'))
  if kind == 0xE2 and len(plain) == 6:
    return 'ota', struct.unpack_from('<BI', plain, 1)
  return 'other', plain


class Board:
  """BlueZ로 보드에 붙어 프레임을 넘긴다. 끊기면 다시 붙는다.

  on_frames(frames, snapshot: bool), on_status(Status), on_reply(명령, 결과, 글), on_ota(상태, 바이트)는 짧게 끝나야 한다.
  on_state(글)는 연결 상태가 바뀔 때마다 온다. 'connected'인 동안만 send()가 된다. 끊긴 명령을 스스로 다시 보내지 않는다.
  key는 enroll()이 돌려준 32바이트. 저장은 부르는 쪽이 한다(권한 0600).
  """
  def __init__(self, key, on_frames=lambda f, snapshot: None, on_status=lambda s: None, on_reply=lambda op, code, text: None,
               on_ota=lambda state, offset: None, on_state=lambda s: None, stream=True, address=None):
    self.address, self.found = address, None   # address를 주면 그 보드에만 붙는다. found는 지금 보이는 보드
    self.key, self.on_frames, self.on_status, self.on_reply, self.on_ota, self.on_state = key, on_frames, on_status, on_reply, on_ota, on_state
    self.state, self.last, self.stream, self.mtu = 'idle', 0., stream, 23
    self.session = self.input = None
    self.order = asyncio.Lock()

  def _set(self, state):
    if state != self.state:
      self.state = state
      self.on_state(state)

  async def _call(self, path, interface, method, signature=None, body=(), wait=10):
    from jeepney import DBusAddress, new_method_call
    from jeepney.wrappers import unwrap_msg
    msg = new_method_call(DBusAddress(path, bus_name='org.bluez', interface=interface), method, signature, body)
    return unwrap_msg(await asyncio.wait_for(self.router.send_and_get_reply(msg), wait))

  async def _objects(self):
    objects, = await self._call('/', 'org.freedesktop.DBus.ObjectManager', 'GetManagedObjects')
    return {p: {i: {k: v[1] for k, v in props.items()} for i, props in ifaces.items()} for p, ifaces in objects.items()}

  async def _find(self):
    plain = await self._objects()
    adapter = next((p for p, i in plain.items() if 'org.bluez.Adapter1' in i), None)
    if adapter and not plain[adapter]['org.bluez.Adapter1'].get('Powered', True):
      await self._call(adapter, 'org.freedesktop.DBus.Properties', 'Set', 'ssv', ('org.bluez.Adapter1', 'Powered', ('b', True)))
    device = next((p for p, i in plain.items() if SERVICE in i.get('org.bluez.Device1', {}).get('UUIDs', [])
                   and self.address in (None, i['org.bluez.Device1'].get('Address'))
                   and (i['org.bluez.Device1'].get('Connected') or 'RSSI' in i['org.bluez.Device1'])), None)
    chars = {i['org.bluez.GattCharacteristic1']['UUID']: p for p, i in plain.items()
             if device and plain[device]['org.bluez.Device1'].get('ServicesResolved') and p.startswith(device + '/') and 'org.bluez.GattCharacteristic1' in i}
    if device:
      self.found = plain[device]['org.bluez.Device1'].get('Address')
    if RX in chars:
      self.mtu = plain[chars[RX]]['org.bluez.GattCharacteristic1'].get('MTU', 0)
    return adapter, device, chars

  async def _scan(self, adapter, seconds=9):
    """보드가 보일 때까지 훑는다. BlueZ는 훑기를 멈추면 신호 세기를 지우므로 멈추기 전에 찾아야 한다."""
    try:
      with suppress(Exception):
        await self._call(adapter, 'org.bluez.Adapter1', 'SetDiscoveryFilter', 'a{sv}', ({'UUIDs': ('as', [SERVICE]), 'Transport': ('s', 'le')},))
        await self._call(adapter, 'org.bluez.Adapter1', 'StartDiscovery')
      end = time.monotonic() + seconds
      while time.monotonic() < end:
        await asyncio.sleep(.5)
        _, device, _ = await self._find()
        if device:
          return device
    finally:
      with suppress(Exception):
        await self._call(adapter, 'org.bluez.Adapter1', 'StopDiscovery')

  async def look(self, seconds=8):
    """가까이 있는 보드를 모두 찾는다. [{'address', 'name', 'rssi'}], 신호가 센 것부터."""
    from jeepney.io.asyncio import open_dbus_router
    seen = {}
    async with open_dbus_router('SYSTEM') as self.router:
      adapter, _, _ = await self._find()
      if adapter is None:
        raise ConnectionError('블루투스 장치 없음')
      with suppress(Exception):   # 다른 프로그램이 훑는 중이어도 그 결과를 같이 본다
        await self._call(adapter, 'org.bluez.Adapter1', 'SetDiscoveryFilter', 'a{sv}', ({'UUIDs': ('as', [SERVICE]), 'Transport': ('s', 'le')},))
        await self._call(adapter, 'org.bluez.Adapter1', 'StartDiscovery')
      try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
          await asyncio.sleep(.5)
          for i in (await self._objects()).values():
            d = i.get('org.bluez.Device1', {})
            if SERVICE in d.get('UUIDs', []) and 'RSSI' in d:
              seen[d['Address']] = {'address': d['Address'], 'name': str(d.get('Name') or 'Carrot-B1')[:32], 'rssi': d['RSSI']}
      finally:
        with suppress(Exception):
          await self._call(adapter, 'org.bluez.Adapter1', 'StopDiscovery')
    return sorted(seen.values(), key=lambda d: -d['rssi'])

  async def _quicken(self):
    """붙기 전에 빠른 간격을 알린다(b1_link.py). 안 돼도 느리게는 붙으므로 그냥 간다."""
    link = Path(__file__).with_name('b1_link.py')
    if not self.found or not link.exists():
      return
    with suppress(OSError, asyncio.TimeoutError):
      p = await asyncio.create_subprocess_exec('sudo', '-n', sys.executable, str(link), self.found,
                                               stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
      await asyncio.wait_for(p.wait(), 4)

  async def _connect(self):
    for _ in range(8):
      adapter, device, chars = await self._find()
      if adapter is None:
        raise ConnectionError('블루투스 장치 없음')
      if device and {META, TX, RX} <= chars.keys():
        return device, chars
      device = device or await self._scan(adapter)
      if device:
        await self._quicken()
        with suppress(Exception):
          await self._call(device, 'org.bluez.Device1', 'Connect', wait=20)
      await asyncio.sleep(.5)
    raise ConnectionError('보드를 못 찾음')

  async def _write(self, path, data, kind='request'):
    await self._call(path, 'org.bluez.GattCharacteristic1', 'WriteValue', 'aya{sv}', (data, {'type': ('s', kind)}))

  @property
  def block(self):
    """펌웨어 조각 크기. 'S'+번호4+명령1+위치4+태그16 = 26바이트와 ATT 머리 3바이트를 뺀다. 맥 앱과 같은 480이 최대."""
    return max(20, min(480, (self.mtu or 185) - 29))

  async def send(self, op, body=b'', kind='request'):
    """명령 하나. 번호가 나가는 차례와 같아야 하므로 한 번에 하나씩 쓴다."""
    async with self.order:
      if self.session is None or self.state != 'connected':
        raise ConnectionError('보드와 끊김')
      await self._write(self.input, self.session.seal(bytes([op]) + body), kind)

  async def _packet(self, raw):
    """알림 한 건. 첫 패킷이 풀리면 연결된 것이다."""
    what, value = parse(self.session.open(raw))
    self.last = time.monotonic()
    if self.state != 'connected':
      self._set('connected')
      if self.stream:
        await self.send(STREAM, b'\1')
    if what in ('frames', 'snapshot'):
      self.on_frames(value, what == 'snapshot')
    elif what == 'status':
      self.on_status(value)
    elif what == 'reply':
      self.on_reply(*value)
    elif what == 'ota':
      self.on_ota(*value)

  async def _session(self):
    from jeepney import MatchRule, message_bus
    self._set('connecting')
    device, chars = await self._connect()
    raw, = await self._call(chars[META], 'org.bluez.GattCharacteristic1', 'ReadValue', 'a{sv}', ({},))
    self.session, self.input = Session(self.key, struct.unpack_from('<I', bytes(raw))[0]), chars[RX]
    rule = MatchRule(type='signal', sender='org.bluez', interface='org.freedesktop.DBus.Properties', member='PropertiesChanged', path_namespace=device)
    from jeepney.io.asyncio import Proxy
    await Proxy(message_bus, self.router).AddMatch(rule)
    try:
      with self.router.filter(MatchRule(type='signal', member='PropertiesChanged'), bufsize=512) as queue:
        await self._call(chars[TX], 'org.bluez.GattCharacteristic1', 'StartNotify')
        await self._write(chars[RX], self.session.hello)
        self.last = time.monotonic()
        while True:
          msg = await asyncio.wait_for(queue.get(), 6)
          path = msg.header.fields.get(1)
          interface, changed, _ = msg.body
          if path == device and changed.get('Connected', ('b', True))[1] is False:
            raise ConnectionError('끊김')
          if path != chars[TX] or 'Value' not in changed:
            continue
          await self._packet(bytes(changed['Value'][1]))
    finally:
      self.session = self.input = None
      with suppress(Exception):
        await Proxy(message_bus, self.router).RemoveMatch(rule)
      with suppress(Exception):
        await self._call(device, 'org.bluez.Device1', 'Disconnect')

  async def run(self):
    from jeepney.io.asyncio import open_dbus_router
    async with open_dbus_router('SYSTEM') as self.router:
      while True:
        try:
          await self._session()
        except PermissionError:
          self._set('wrong key')
          await asyncio.sleep(30)
        except (Exception, asyncio.TimeoutError) as e:
          self._set(f'retry: {type(e).__name__} {e}'.strip())
          await asyncio.sleep(2)

  async def enroll(self):
    """앱의 '콤마 등록 창 열기'(3분) 동안 새 키를 보드에 심고 돌려준다. 전에 등록한 콤마 키는 바뀐다.
    등록 칸은 암호화된 연결에서만 써지므로 먼저 BlueZ로 페어링(Just Works)한다. 심겼는지는 돌려준 키로 붙어 봐야 안다."""
    from jeepney.io.asyncio import open_dbus_router
    async with open_dbus_router('SYSTEM') as self.router:
      device, chars = await self._connect()
      paired, = await self._call(device, 'org.freedesktop.DBus.Properties', 'Get', 'ss', ('org.bluez.Device1', 'Paired'))
      if not paired[1]:
        await self._call(device, 'org.bluez.Device1', 'Pair', wait=30)
      raw, = await self._call(chars[META], 'org.bluez.GattCharacteristic1', 'ReadValue', 'a{sv}', ({},))
      seed = os.urandom(16)
      await self._write(chars[CLAIM], bytes(raw)[:4] + seed)
      await asyncio.sleep(1)   # 보드가 키를 바꿔 저장할 틈
      return hashlib.sha256(seed).digest()
