"""b1_remote: 앱 명령이 언제 차에 가고 언제 안 가는지, 결과를 어떻게 말하는지, 차 상태를 어떻게 읽는지."""
import asyncio
import base64
import http.server
import json
import sys
import threading
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import b1_remote as b1
from openpilot.selfdrive.carrot.b1_remote import CarState, Dongle, NotSent, Remote, Unknown

# 2026-12-22 이 차의 저속 CAN에서 그대로 옮긴 값
REAL = {0x3D4000: '24243e3d433d', 0x800000: '004d00006b97', 0x248000: '000064a6a6e100', 0x728000: '08', 0x448000: '00003600',
        0x64A000: '0000', 0x6AA000: '00', 0x6C0000: '003fa5d600', 0x414000: '0000fb07', 0x2D0000: '01660291930000ff', 0x242000: '00',
        0x630000: '80', 0x2F6000: '00', 0x2F8000: '00', 0x2FA000: '00', 0x390000: '00'}


def frame(ident, data, ms=0):
  return NS(address=0x0C000040 | ident, data=bytes.fromhex(data), extended=True, remote=False, seq=0, board_ms=ms)


def car(**change):
  c = CarState()
  c.take([frame(i, d) for i, d in REAL.items()] + [frame(int(i, 16), d) for i, d in change.items()], False, 1000, None)
  return c


def test_a_car_of_another_kind_tells_its_fuel_in_percent_only(tmp_path):
  """탱크 크기를 모르는 차의 연료를 트래버스 탱크로 셈하지 않는다."""
  c, params = car(), tmp_path / 'CarParamsPersistent'
  assert b1.tank_liters(params) is None                                                  # 아직 차를 만난 적이 없다
  params.write_bytes(b'\0\0CHEVROLET_MALIBU\0')
  c.tank = b1.tank_liters(params)
  d = c.data(asleep=False)
  assert d['fuel'] == '30.2%' and d['details']['fuel'] == {'levelPercent': 30.2, 'rangeKm': 216}
  params.write_bytes(b'\0\0CHEVROLET_TRAVERSE\0')
  assert b1.tank_liters(params) == 82.1


def test_status_uses_the_tank_of_the_car_the_comma_knows(tmp_path, monkeypatch):
  params = tmp_path / 'CarParamsPersistent'
  monkeypatch.setattr(b1, 'CAR_PARAMS', params)
  for name, want in ((b'CHEVROLET_TRAVERSE', '24.8'), (b'CHEVROLET_EQUINOX', '30.2%')):
    params.write_bytes(name)
    r = make(tmp_path)
    asyncio.run(r.upload(force=True))
    assert [b['data']['fuel'] for p, b in r.cloud.posts if p == 'status'] == [want]


def test_status_of_this_car():
  c = car()
  c.tank = 82.1
  d = c.data(asleep=False)
  assert (d['battery'], d['fuel'], d['mileage'], d['oil']) == ('13.0', '24.8', '65,175', '58') and d['source'] == 'carrot-b1'
  x = d['details']
  assert x['tires'] == {'frontLeftKpa': 248, 'frontRightKpa': 268, 'rearLeftKpa': 244, 'rearRightKpa': 244}
  assert x['fuel'] == {'levelPercent': 30.2, 'levelLiters': 24.8, 'capacityLiters': 82.1, 'rangeKm': 216}
  assert x['closures']['doors'] == {'raw': 1, 'active': True, 'label': '잠금 해제'} and not x['closures']['hood']['active']
  assert x['vehicleState'] == {'engineRunning': False, 'power': 'off'} and x['remoteStart'] == {'active': False}
  assert 'sunroof' not in x['closures'] and 'diagnostics' not in x      # 읽은 적 없으면 말하지 않는다


def test_status_changes():
  assert car(**{'0x414000': '00010000'}).data(True)['details']['closures']['doors'] == {'raw': 0, 'active': False, 'label': '잠김'}
  assert car(**{'0x414000': '0000c000'}).data(True)['details']['closures']['doors']['raw'] == 2
  d = car(**{'0x64a000': '0100', '0x728000': '01', '0x6aa000': '01', '0x2f8000': '01'}).data(True)['details']['closures']
  assert [k for k, v in d.items() if v['active'] and k != 'doors'] == ['hood', 'trunk', 'doorRearLeft', 'windowFrontLeft']
  c = car()
  c.dongle.update(sunroof=2, faults=[])
  d = c.data(True)['details']
  assert d['closures']['sunroof'] == {'active': True} and d['diagnostics'] == {'reportedCount': 0, 'failedCount': 0, 'records': []}
  assert CarState().data(True) == {'source': 'carrot-b1', 'asleep': True, 'details': {'schemaVersion': 'carrot-b1-v1'}}


def test_blank_values_while_waking_are_ignored():
  c = car(**{'0x3d4000': '000000000000', '0x6c0000': '000000000000', '0x448000': '00000000', '0x248000': '00000000000000', '0x630000': '01'})
  assert c.data(False)['mileage'] == '65,175' and c.flag('doorFrontLeft') is False and c.value('volts') == pytest.approx(13)
  assert car(**{'0x448000': '00020000'}).data(False).get('range') is None       # 무효 표시


def test_battery_sensor_values_from_the_high_speed_bus():
  c = car()
  h = lambda **x: c.hear({int(k[1:], 16): bytes.fromhex(v) for k, v in x.items()}, 2000)  # noqa: E731
  assert c.data(True)['details']['battery12v'] == {'voltageV': 13.0} and 'battery_level' not in c.data(True)
  h(x4ED='a02526105fff48', x4EF='00fdfeb9')                                       # 12/22 20:37 이 차의 값
  assert c.data(True)['details']['battery12v'] == {'voltageV': 13.0, 'chargePercent': 95, 'healthPercent': 100, 'temperatureC': 32}
  assert c.data(True)['battery_level'] == '95' and c.observed() == 1000           # 차 상태를 받은 때는 저속 CAN으로만 말한다
  h(x4EF='00e7beb3')                                                              # 9/11 값. 그때 멀티팩은 75%라고 했다
  assert c.data(True)['details']['battery12v']['healthPercent'] == 75
  for bad in ('00000000000000', 'ffffffffffffff', 'a02526', 'a0252610ffff00'):
    h(x4ED=bad)
  h(x4EF='00000000')
  assert c.data(True)['details']['battery12v']['chargePercent'] == 95 and c.value('batteryTemp') == 32 and c.value('health') > 70


def test_outside_and_cabin_temperature():
  assert 'climate' not in car().data(True)['details']
  c = car(**{'0x424000': '045c7f', '0x440000': '10000000898645'})                  # 12/22 20:37 시동이 켜져 있을 때
  same = {'outsideC': 6.0, 'cabinC': 27.0, 'ceilingC': 27.0, 'cabinAt': 1000_000}
  assert c.data(True)['details']['climate'] == same
  c.take([frame(0x440000, '00000000000000'), frame(0x424000, '000000')], False, 2000, None)
  assert c.data(True)['details']['climate'] == same                                # 빈 값은 버린다
  c.take([frame(0x440000, '10000000504a2d'), frame(0x424000, '043c3c')], False, 2000, None)
  c.settle_cabin(2010)
  assert c.data(True)['details']['climate'] == {'outsideC': -10.0, 'cabinC': -3.0, 'ceilingC': -3.0, 'cabinAt': 2000_000}
  assert car(**{'0x424000': '055c7f'}).data(True)['details'].get('climate') is None  # 무효 표시


def test_only_packets_with_battery_signals_are_opened():
  opened = []

  def parse(raw):
    opened.append(raw)
    return NS(can=[NS(src=1, address=0x4ED, dat=b'x'), NS(src=0, address=0x4ED, dat=b'y'), NS(src=0, address=0x130, dat=b'z')])
  packets = [b'..' + (0x130).to_bytes(4, 'little') + b'..', b'..' + (0x4ED).to_bytes(4, 'little') + b'..']
  assert b1.HighSpeed.pick(packets, parse) == {0x4ED: b'y'} and opened == packets[1:]
  assert b1.HighSpeed.pick([], parse) == {}
  assert len(b1.HighSpeed.pick([(0x12A).to_bytes(4, 'little')], lambda raw: NS(can=[NS(src=0, address=0x12A, dat=b'12345678')]))) == 1


def test_remembered_values_keep_their_time(tmp_path):
  c = CarState(tmp_path / 'car.json')
  c.take([frame(0x414000, '00010000', ms=50_000)], True, 1000, None)
  assert not c.seen                                                               # 보드 시각을 모르면 받지 않는다
  c.take([frame(0x414000, '00010000', ms=50_000)], True, 1000, 100)
  assert c.observed() == 950
  c.take([frame(0x414000, '0000fb07')], False, 990, None)
  c.take([frame(0x414000, '00010000', ms=50_000)], True, 1000, 100)
  assert c.value('lock') == 1                                                     # 더 옛 값이 새 값을 덮지 않는다
  c.seen[0x414000], c.dongle['sunroof'] = (990.0449, c.seen[0x414000][1]), 0
  c.save()
  again = CarState(tmp_path / 'car.json')
  assert again.seen == c.seen and again.dongle == {'sunroof': 0}
  (tmp_path / 'car.json').write_text('{"seen": [')
  assert not CarState(tmp_path / 'car.json').seen


def test_lock_state_from_the_other_bus_when_newer(tmp_path):
  p = tmp_path / 'lock.json'
  c = car()
  for text in ('', '[]', '{"locked": 1, "observedAt": "2026-12-22T13:01:56.325Z"}', '{"locked": true, "observedAt": "x"}', '{"locked": true, "observedAt": "1970-01-01T00:16:41Z"}'):
    p.write_text(text)
    c.note_lock(p)
    assert c.value('lock') == 1
  p.write_text('{"locked":true,"observedAt":"2026-12-22T13:01:56.325Z","bus":0,"address":304,"byteIndex":0,"mask":6,"doorOpen":false}')
  c.note_lock(p)
  assert c.data(True)['details']['closures']['doors']['raw'] == 0 and c.data(True)['last_update'] == '2026-12-22 22:01:56'
  p.write_text('{"locked":false,"observedAt":"2026-12-22T14:01:56Z"}')
  c.note_lock(p)
  assert c.data(True)['details']['closures']['doors']['raw'] == 1
  c.note_lock(tmp_path / 'none')


# ── 동글 ──
class Port:
  """ELM327 흉내. says: 요청 → 답(없으면 OK). None이면 답하지 않는다."""
  def __init__(self, **says):
    self.says, self.sent, self.out = {'ATZ': 'ELM327 v1.5', '2290E01': '6290E000', '20': '60', '3E': '7E', **says}, [], b''

  def settimeout(self, t):
    pass

  def sendall(self, data):
    c = data.decode().strip()
    self.sent.append(c)
    says = self.says.get(c, 'OK')
    says = says.pop(0) if isinstance(says, list) else says
    if says is not None:
      self.out += says.encode() + b'\r\r>'

  def recv(self, n):
    if not self.out:
      raise TimeoutError
    out, self.out = self.out, b''
    return out

  def close(self):
    self.sent.append('close')


class Wall:
  t = 0.

  def __call__(self):
    self.t += .01
    return self.t

  def sleep(self, s):
    self.t += s


def dongle(**says):
  w = Wall()
  p = Port(**says)
  return Dongle(p, w.sleep, w), p


def test_window_is_held_then_released():
  d, p = dongle(AE3B0F02020202='7FAE78\rEE3B')
  assert d.move('WINDOW_CLOSE') == 0
  after = p.sent[len(Dongle.SETUP):]
  assert after[:4] == ['2290E01', '20', 'ATSTFF', 'AE3B0F02020202'] and after[-2:] == ['20', '2290E01']
  assert after.count('AE3B0F02020202') == 1 and 2 <= after.count('3E') <= 5


def test_dongle_says_what_it_knows():
  d, p = dongle(AE4C8888000000='7FAE22')
  with pytest.raises(NotSent, match='거절'):
    d.move('SUNROOF_OPEN')
  d, p = dongle(AE4C8888000000=None)
  with pytest.raises(Unknown):
    d.move('SUNROOF_OPEN')
  assert p.sent.count('AE4C8888000000') == 1                                       # 다시 보내지 않는다
  d, p = dongle(AE4C8888000000='NO DATA')
  with pytest.raises(Unknown):
    d.move('SUNROOF_OPEN')
  d, p = dongle(**{'2290E01': 'CAN ERROR'})
  with pytest.raises(NotSent, match='답하지 않아'):
    d.move('PANIC')
  assert 'AE10FFFFFFFFFF' not in p.sent
  d, p = dongle(**{'2290E01': ['CAN ERROR', '6290E001']})
  assert d.roof() == 1
  d, p = dongle(AE3B0F01010101='EE3B', **{'3E': None})
  with pytest.raises(Unknown, match='받아들였지만'):
    d.move('WINDOW_OPEN')
  with pytest.raises(ValueError):
    d.ask('AE15FFFFFFFFFF')
  with pytest.raises(OSError):
    dongle(ATZ='hello')


def test_every_dongle_command_is_on_the_list_and_no_forbidden_output():
  outputs = {c[2:4] for c in Dongle.ALLOWED if c.startswith('AE')}
  # 2A 후진등과 00 돌려주기는 짐 싣는 불(b1_parked)이 쓴다. 앱 명령으로는 보낼 수 없다
  assert outputs == {'3B', '4C', '10', '2A', '00'} and not outputs & {'15', '66', '7A', '92', '7F', '83'}
  assert {c for c in Dongle.ALLOWED if c[:4] in ('AE2A', 'AE00')} == {'AE2AFFFFFFFFFF', 'AE00'}
  assert not {'2A', '00'} & {m[0][2:4] for m in b1.MOVES.values()}


def test_faults():
  says = {'FE03A98112000000': '54181C1551111AAAA\r54181C1551111\r5488100000000\r54181C1840018\r54181C1840011\r54C81D8B40011'}
  d, p = dongle(**says)
  f = d.faults()
  assert [(x['displayCode'], x['fail']) for x in f] == [('U0155', 0), ('U0184', 0), ('U18B4', 0)] and f[0]['category'] == '차량 통신'
  assert p.sent[-1] == 'ATCRA641'                                                  # 차체 모듈 설정으로 되돌린다
  assert dongle(FE03A98112000000='NO DATA')[0].faults() is None
  assert dongle(FE03A98112000000='5488100000000')[0].faults() == []
  assert b1.fault(0x0171, 0x13)['displayCode'] == 'P0171' and b1.fault(0x0171, 0x13)['fail'] == 1


def test_remote_starts_left():
  assert dongle(**{'2290251': '62902502', '2285371': '6285370000'})[0].starts() == (2, 0)
  assert dongle(**{'2290251': '62 90 25 01', '2285371': '62 85 37 00 54'})[0].starts() == (1, 840)      # 12/17 03:42 원격시동 1분 뒤
  assert dongle(**{'2290251': 'NO DATA', '2285371': '7F2231'})[0].starts() == (None, None)


# ── 명령 ──
class Cloud:
  def __init__(self, allow=200):
    self.allow, self.posts = allow, []

  def post(self, path, body):
    self.posts.append((path.rsplit('/', 1)[1], body))
    if isinstance(self.allow, Exception):
      raise self.allow
    return self.allow if body.get('status') == 'running' else 200

  def acks(self):
    return [(b['status'], b['message']) for p, b in self.posts if p == 'ack']


class Board:
  """보드 흉내. says: 명령 바이트 → 답 글들. 답에 None이 있으면 그때 연결이 끊긴다."""
  state = 'connected'

  def __init__(self, remote, **says):
    self.remote, self.sent = remote, []
    self.says = {0x80: ['[tx] ARMED 15s'], **{b1.CAR_COMMANDS[k][0]: v for k, v in says.items()}}

  async def send(self, op, body=b''):
    self.sent.append((op, body[0] if body else None))
    if op == b1.CAR:
      for t in self.says.get(body[0], []):
        self.remote.lost() if t is None else self.remote.reply(op, 0, t)


async def nap(s):
  await asyncio.sleep(0)


b1.LOCK_STATUS = '/nonexistent'


def make(tmp_path, says=None, onroad=False, rate=100, cloud=None, dongles=(), **change):
  left = list(dongles)

  def open_dongle():
    d = left.pop(0) if left else OSError()
    if isinstance(d, Exception):
      raise d
    return d
  r = Remote(lambda s: None, cloud or Cloud(), open_dongle, tmp_path, sleep=nap)
  r.car.seen = car(**change).seen
  r.attach(Board(r, **(says or {})))
  r.status(NS(uptime=100, rate=rate))
  r.set_onroad(onroad)
  return r


def do(r, command):
  asyncio.run(r.ordered(command, 'x' * 12))
  return r.cloud.acks(), [b for op, b in r.board.sent if op == b1.CAR]


OK = {'DOOR_LOCK': ['[tx] LOCK OK req=ack release=ack bcm=yes bcm_ms=52 way=1 net=ack rx=900']}


def test_command_runs_once_after_permission(tmp_path):
  r = make(tmp_path, OK)
  acks, sent = do(r, 'DOOR_LOCK')
  assert acks == [('running', ''), ('done', '차 문을 잠갔습니다')] and sent == [0x80, 1]
  assert [p for p, _ in r.cloud.posts] == ['ack', 'ack', 'status']                  # 차가 움직였으면 폰이 기다리지 않게 결과부터


def test_the_phone_hears_the_result_before_anything_slow(tmp_path):
  """차가 반응한 뒤 결과를 알리기까지 쉬지 않는다. 상태를 새로 읽은 것(시동 걸기 전 확인)만 상태가 먼저다."""
  r, did = make(tmp_path, OK), []
  post, r.cloud.post = r.cloud.post, lambda path, body: (did.append(body.get('status', 'state')), post(path, body))[1]

  async def rest(s):
    did.append(s)
  r.sleep = rest
  do(r, 'DOOR_LOCK')
  assert did == ['running', 'done', b1.SETTLE_S, 'state']
  did.clear()
  r.sleep = nap
  do(r, 'REFRESH')
  assert did == ['running', 'state', 'done']
  did.clear()
  do(r, 'LOCK_FOLDING_ON')
  assert did == ['running', 'state', 'done']


def test_the_state_still_goes_up_when_the_result_does_not(tmp_path):
  r = make(tmp_path, OK)
  post, r.cloud.post = r.cloud.post, lambda path, body: 503 if post(path, body) and body.get('status') == 'done' else 200
  do(r, 'DOOR_LOCK')
  assert [p for p, _ in r.cloud.posts] == ['ack'] * 5 + ['status']


# ── 서버 연결 ──
class Web:
  """맥 안의 작은 서버. 연결마다 몇 번 물었는지 센다. drop: 이 번째 요청에서 답 없이 끊는다."""
  def __init__(self, monkeypatch, code=200):
    web, self.links, self.asked, self.drop, self.code = self, [], [], set(), code

    class Handler(http.server.BaseHTTPRequestHandler):
      protocol_version = 'HTTP/1.1'

      def setup(self):
        super().setup()
        web.links.append(0)
        self.mine = len(web.links) - 1

      def do_POST(self):
        web.links[self.mine] += 1
        web.asked.append((self.path, json.loads(self.rfile.read(int(self.headers['Content-Length']))), self.headers['Authorization']))
        if len(web.asked) in web.drop:
          self.close_connection = True
          return
        self.send_response(web.code)
        self.send_header('Content-Length', '2')
        self.end_headers()
        self.wfile.write(b'{}')

      def log_message(self, *a):
        pass
    self.server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    self.server.daemon_threads = True
    threading.Thread(target=self.server.serve_forever, daemon=True).start()
    self.told = []
    monkeypatch.setitem(sys.modules, 'openpilot.system.wayon_identity', NS(ensure_wayon_identity=lambda: self.told.append(1) or {
      'endpoint': f'http://127.0.0.1:{self.server.server_port}', 'token': 'test-only'}))


def test_requests_in_a_row_share_a_connection(monkeypatch):
  web, cloud = Web(monkeypatch), b1.Cloud()
  assert [cloud.post('/a', {'n': n}) for n in range(5)] == [200] * 5
  assert web.links == [5] and [b['n'] for _, b, _ in web.asked] == list(range(5)) and {k for *_, k in web.asked} == {'Bearer test-only'}
  cloud.idle = [(s, at - cloud.REUSE_S, here) for s, at, here in cloud.idle]        # 오래 쉰 연결은 믿지 않는다
  assert cloud.post('/a', {}) == 200 and web.links == [5, 1] and len(cloud.idle) == 1


def test_a_connection_the_server_just_closed_is_replaced(monkeypatch):
  web, cloud = Web(monkeypatch), b1.Cloud()
  cloud.post('/a', {'n': 0})
  web.drop = {2}
  assert cloud.post('/a', {'n': 1}) == 200 and web.links == [2, 1] and [b['n'] for _, b, _ in web.asked] == [0, 1, 1]
  web.drop, cloud.idle = {4}, []                                                    # 새로 맺은 연결이 끊긴 것은 되풀이하지 않는다
  with pytest.raises(OSError):
    cloud.post('/a', {'n': 2})
  assert len(web.asked) == 4 and not cloud.idle


def test_a_connection_made_over_another_network_is_not_used_again(monkeypatch):
  web, cloud = Web(monkeypatch), b1.Cloud()
  where = ['192.168.0.5']
  monkeypatch.setattr(b1.Cloud, 'address', staticmethod(lambda: where[0]))
  assert [cloud.post('/a', {'n': n}) for n in (0, 1)] == [200, 200] and web.links == [2]
  where[0] = '10.0.0.7'                                                             # 와이파이가 끊겨 LTE로 넘어갔다
  assert [cloud.post('/a', {'n': n}) for n in (2, 3)] == [200, 200] and web.links == [2, 2]
  assert [b['n'] for _, b, _ in web.asked] == [0, 1, 2, 3] and len(cloud.idle) == 1


def test_requests_at_the_same_time_do_not_share(monkeypatch):
  web, cloud = Web(monkeypatch), b1.Cloud()
  with ThreadPoolExecutor(4) as pool:
    assert list(pool.map(lambda n: cloud.post('/a', {'n': n}), range(40))) == [200] * 40
  assert sorted(b['n'] for _, b, _ in web.asked) == list(range(40)) and len(web.links) <= 4 and len(cloud.idle) <= 4


def test_a_changed_key_is_read_again(monkeypatch):
  web, cloud = Web(monkeypatch, 401), b1.Cloud()
  assert cloud.post('/a', {}) == 401 and cloud.post('/a', {}) == 401 and len(web.told) == 2


@pytest.mark.parametrize('allow', [409, 404, 401, 503, OSError()])
def test_no_permission_means_nothing_is_sent(tmp_path, allow):
  r = make(tmp_path, OK, cloud=Cloud(allow))
  acks, sent = do(r, 'DOOR_LOCK')
  assert len(acks) == 1 and sent == []


@pytest.mark.parametrize('command, texts, status, words, sends', [
  ('DOOR_UNLOCK', ['[tx] UNLOCK ABORTED req=no release=no bcm=no reason=no_vehicle_signal way=9 rx=0 be=9 tec=0'], 'failed', '깨지 않아', 1),
  ('DOOR_UNLOCK', ['[tx] UNLOCK ABORTED req=no release=ack bcm=no reason=request_no_ack way=1 net=no rx=5'], 'unknown', '받았다는 신호가 없습니다', 1),
  ('DOOR_UNLOCK', ['[tx] UNLOCK REFUSED cooldown'], 'failed', '3초', 1),
  ('DOOR_UNLOCK', ['[tx] LOCK REFUSED busy', '[tx] UNLOCK OK req=ack'], 'done', '풀었습니다', 1),       # 맥 앱이 시킨 다른 명령의 답
  ('DOOR_UNLOCK', ['[tx] UNLOCK NO_REACTION req=ack release=ack bcm=no'], 'done', '이미 풀려', 1),
  ('DOOR_LOCK', ['[tx] LOCK NO_REACTION req=ack release=ack bcm=no'], 'unknown', '응답하지 않았습니다', 1),
  ('DOOR_LOCK', [None], 'unknown', '결과를 모릅니다', 1),
  ('VEHICLE_START', ['[tx] RSON ABORTED req=no release=no bcm=no reason=not_in_park way=1 net=ack rx=5'], 'failed', 'P가 아니라서', 1),
  ('VEHICLE_START', ['[tx] RSON NO_REACTION req=ack release=ack bcm=no'], 'unknown', '두 번 쓰면', 1),
  ('VEHICLE_STOP', ['[tx] RSOFF NO_REACTION req=ack release=ack bcm=no'], 'done', '꺼져 있습니다', 1),
])
def test_what_the_board_says(tmp_path, command, texts, status, words, sends):
  acks, sent = do(make(tmp_path, {command: texts}), command)
  assert acks[-1][0] == status and words in acks[-1][1]
  assert sent.count(b1.CAR_COMMANDS[command][0]) == sends


def test_silent_board(tmp_path, monkeypatch):
  real = asyncio.wait_for
  monkeypatch.setattr(b1.asyncio, 'wait_for', lambda f, t: real(f, .01))
  acks, sent = do(make(tmp_path, {}), 'DOOR_LOCK')
  assert acks[-1][0] == 'unknown' and sent == [0x80, 1]
  r = make(tmp_path, {})
  r.board.says[0x80] = []
  acks, sent = do(r, 'DOOR_LOCK')
  assert acks[-1][0] == 'failed' and sent == [0x80]


@pytest.mark.parametrize('change, onroad, words', [
  ({'0x728000': '01'}, False, '후드'), ({'0x2fa000': '01'}, False, '문이 열려'), ({}, True, '주행 중'), ({}, None, '주행 중')])
def test_remote_start_is_not_asked_for(tmp_path, change, onroad, words):
  acks, sent = do(make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']}, onroad=onroad, **change), 'VEHICLE_START')
  assert acks[-1][0] == 'failed' and words in acks[-1][1] and sent == []


def test_remote_start_needs_known_doors_and_hood(tmp_path):
  r = make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']})
  del r.car.seen[0x2FA000]
  acks, sent = do(r, 'VEHICLE_START')
  assert acks[-1][0] == 'failed' and sent == []
  acks, sent = do(make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']}), 'VEHICLE_START')
  assert acks[-1] == ('done', '원격시동을 걸었습니다') and sent == [0x80, 3]


@pytest.mark.parametrize('onroad', [True, False, None])
def test_window_opens_its_own_link_when_the_lamps_do_not_hold_it(tmp_path, onroad):
  d, p = dongle(AE3B0F02020202='EE3B')
  acks, sent = do(make(tmp_path, dongles=[d], onroad=onroad), 'WINDOW_CLOSE')
  assert acks[-1] == ('done', '창문을 닫았습니다') and sent == [] and p.sent[-1] == 'close'


def lamps(tmp_path, monkeypatch, answer=None, **status):
  """동글을 쥔 obd_control 흉내. answer: 요청을 받을 때마다 부르고, 돌려준 것을 답 파일에 적는다."""
  for name in ('LAMPS', 'LAMPS_ASK', 'LAMPS_ANSWER'):
    monkeypatch.setattr(b1, name, str(tmp_path / name))
  b1.write_json(b1.LAMPS, {'connected': True, 'stopped': False, 'mono': b1.time.monotonic(), **status})
  asked, clock = [], [0.]

  async def sleep(s):
    clock[0] += s
    m = b1.read_json(b1.LAMPS_ASK)
    if m and (not asked or asked[-1]['id'] != m['id']):
      asked.append(m)
    if m and answer and (a := answer(m)):
      b1.write_json(b1.LAMPS_ANSWER, {'id': m['id'], **a})
    await asyncio.sleep(0)
  start = b1.time.monotonic()
  monkeypatch.setattr(b1.time, 'monotonic', lambda: start + clock[0])
  return asked, sleep, clock


@pytest.mark.parametrize('answer, status, words', [
  ({'state': 'ok', 'roof': 0}, 'done', '창문을 닫았습니다'), ({'state': 'refused', 'roof': None}, 'failed', '거절'),
  ({'state': 'unknown', 'roof': None}, 'unknown', '직접 보세요'), ({'state': 'sending', 'roof': None}, 'unknown', '직접 보세요'),
  (None, 'failed', '보내지 않았습니다')])
def test_with_the_ignition_on_the_lamp_control_sends_it(tmp_path, monkeypatch, answer, status, words):
  asked, sleep, clock = lamps(tmp_path, monkeypatch, lambda m: answer)
  d, p = dongle()
  r = make(tmp_path, dongles=[d], onroad=True)
  r.sleep = sleep
  sent_before = len(p.sent)
  acks, _ = do(r, 'WINDOW_CLOSE')
  assert acks[-1][0] == status and words in acks[-1][1] and clock[0] < 60
  assert [m['command'] for m in asked] == ['WINDOW_CLOSE'] and len(p.sent) == sent_before   # 한 번만, 동글은 따로 열지 않는다


def test_lamp_control_state(tmp_path, monkeypatch):
  lamps(tmp_path, monkeypatch)
  now = b1.time.monotonic()
  for status, state in (({}, 'linked'), ({'connected': False}, 'trying'), ({'stopped': True}, None), ({'mono': now - 30}, None)):
    b1.write_json(b1.LAMPS, {'connected': True, 'stopped': False, 'mono': now, **status})
    assert b1.lamps_state() == state
  (tmp_path / 'LAMPS').write_text('{')
  assert b1.lamps_state() is None


def test_refresh_reads_the_sunroof_through_the_lamp_control(tmp_path, monkeypatch):
  asked, sleep, _ = lamps(tmp_path, monkeypatch, lambda m: {'state': 'ok', 'roof': 3})
  r = make(tmp_path, onroad=True)
  r.sleep = sleep
  assert do(r, 'REFRESH')[0][-1][0] == 'done' and r.car.dongle['sunroof'] == 3 and [m['command'] for m in asked] == ['ROOF']


def test_a_horn_whose_link_drops_is_let_go(tmp_path, monkeypatch):
  left = []
  monkeypatch.setattr(b1, 'leave_release', lambda: left.append(1))
  d, _ = dongle(AE10FFFFFFFFFF='EE10', **{'20': ['60', None]})
  again, p = dongle(**{'20': '60'})
  acks, _ = do(make(tmp_path, dongles=[d, OSError(), again]), 'PANIC')
  assert acks[-1][0] == 'unknown' and p.sent[-2:] == ['20', 'close'] and not left
  d, _ = dongle(AE10FFFFFFFFFF='EE10', **{'20': ['60', None]})
  acks, _ = do(make(tmp_path, dongles=[d]), 'PANIC')                                 # 끝내 못 붙으면 obd_control에 맡긴다
  assert acks[-1][0] == 'unknown' and left == [1]


def test_sleeping_dongle_wakes_the_car_only_when_no_signal_at_all(tmp_path):
  stop = {'VEHICLE_STOP': ['[tx] RSOFF NO_REACTION req=ack release=ack bcm=no']}
  d, _ = dongle(AE4C4444000000='EE4C')
  acks, sent = do(make(tmp_path, stop, rate=0, dongles=[OSError(), OSError(), d]), 'SUNROOF_CLOSE')
  assert acks[-1][0] == 'done' and sent == [4]
  d, _ = dongle(AE3B0F02020202='EE3B')                                             # 차가 깨어 있으면(원격시동 중일 수 있다) 끄기를 보내지 않는다
  acks, sent = do(make(tmp_path, stop, rate=300, dongles=[OSError(), d]), 'WINDOW_CLOSE')
  assert acks[-1][0] == 'done' and sent == []
  r = make(tmp_path, stop, rate=0, dongles=[])
  r.uptime_at -= 60                                                                 # 보드 소식이 낡았으면 자는지 모르는 것
  b1_limit, b1.WAKE_LIMIT_S = b1.WAKE_LIMIT_S, .05
  try:
    acks, sent = do(r, 'WINDOW_CLOSE')
  finally:
    b1.WAKE_LIMIT_S = b1_limit
  assert acks[-1] == ('failed', 'OBD 동글에 붙지 못해 보내지 않았습니다') and sent == []


def test_refresh_reads_without_waking(tmp_path):
  d, p = dongle(FE03A98112000000='5488100000000')
  r = make(tmp_path, rate=0, dongles=[d])
  acks, sent = do(r, 'REFRESH')
  assert acks[-1] == ('done', '차가 자고 있어 마지막 값을 보여 줍니다') and sent == [] and (b1.STREAM, 1) in r.board.sent
  assert r.car.dongle.pop('read_at') > 0 and r.car.dongle == {'sunroof': 0, 'faults': []}


# ── 앱을 열면 자는 차를 깨워 온도를 새로 듣는다 ──
OPEN_ID = b1.OPENED + 'x' * 12


def napping(tmp_path, firmware='tx31-20261227', old=3600, answers=True, **change):
  """자는 차. 깨우면 1.5초 뒤 틀린 실내 온도(11.0), 2초 뒤 맞는 값(14.5)을 말한다. 시계는 기다린 만큼만 간다."""
  r = make(tmp_path, OK, rate=0, **{'0x440000': '08000000526f37', **change})
  start, now, heard = 100_000., [100_000.], []
  r.clock = lambda: now[0]
  r.status(NS(uptime=100, rate=0, firmware=firmware))
  r.board.firmware = firmware
  r.car.seen = {k: (start - old, x) for k, (_, x) in r.car.seen.items()}

  async def sleep(s):
    now[0] += s
    if answers and (b1.CAR, b1.ROUSE) in r.board.sent:
      for after, raw in ((1.5, '08000000506633'), (2, '08000000506d36')):
        if now[0] >= start + after and after not in heard:
          heard.append(after)
          r.frames([frame(0x440000, raw)], False)
    await asyncio.sleep(0)
  r.sleep = sleep
  return r


def opens(r, ident=OPEN_ID):
  asyncio.run(r.ordered('REFRESH', ident))
  return [b for op, b in r.board.sent if op == b1.CAR]


def cabin(r):
  return [b['data']['details']['climate']['ceilingC'] for p, b in r.cloud.posts if p == 'status']


def test_opening_the_app_wakes_a_sleeping_car_once(tmp_path):
  r = napping(tmp_path)
  assert opens(r) == [b1.ROUSE] and (b1.STREAM, 1) in r.board.sent                   # 준비(0x80)도, 문·시동 요청도 없다
  assert r.clock() - 100_000 < 5 and cabin(r) == [14.5]                              # 막 깼을 때의 틀린 값은 올리지 않는다
  assert [p for p, _ in r.cloud.posts] == ['ack', 'ack', 'status'] and r.cloud.acks()[-1] == ('done', b1.ROUSED)   # 서버를 오래 붙들지 않는다
  assert not r.waking and not r.board_lock.locked()
  assert opens(r) == [b1.ROUSE]                                                      # 10분 안에 다시 열면 깨우지 않는다


def test_a_car_that_does_not_wake_is_asked_only_every_ten_minutes(tmp_path):
  r = napping(tmp_path, answers=False)
  assert opens(r) == [b1.ROUSE] and r.clock() - 100_000 <= b1.ROUSE_WAIT_S + .5 and cabin(r) == [15.5]
  r.uptime_at = r.clock()
  assert opens(r) == [b1.ROUSE]
  r.roused_at = r.clock() - b1.OLD_S
  r.uptime_at = r.clock()
  assert opens(r) == [b1.ROUSE] * 2


def stay(r, how):
  if how == 'awake':
    r.rate = 300
  elif how == 'not known to sleep':
    r.uptime_at = r.clock() - 11
  elif how in ('ignition on', 'ignition not known'):
    r.onroad = True if how == 'ignition on' else None
  elif how == 'voltage not known':
    r.car.seen = {k: x for k, x in r.car.seen.items() if k != 0x248000}
  elif how == 'board updating':
    r.updater = NS(sending=True, restarting=False)
  elif how == 'no board':
    r.alone = True


@pytest.mark.parametrize('how', ['hourly refresh', 'awake', 'not known to sleep', 'ignition on', 'ignition not known', 'voltage not known',
                                 'board updating', 'no board', 'old firmware', 'fresh'])
def test_the_car_is_left_asleep(tmp_path, how):
  r = napping(tmp_path, **{'old firmware': {'firmware': 'tx30-20261226'}, 'fresh': {'old': 599}}.get(how, {}))
  stay(r, how)
  assert opens(r, 'x' * 12 if how == 'hourly refresh' else OPEN_ID) == [] and r.roused_at == float('-inf')


@pytest.mark.parametrize('volts, wakes', [(12.1, []), (12.2, [b1.ROUSE])])
def test_a_low_battery_is_not_used_for_it(tmp_path, monkeypatch, volts, wakes):
  r = napping(tmp_path)
  value = r.car.value
  monkeypatch.setattr(r.car, 'value', lambda name: volts if name == 'volts' else value(name))
  assert opens(r) == wakes


def test_a_door_command_does_not_wait_for_the_temperature(tmp_path):
  r = napping(tmp_path)
  send, held = r.board.send, asyncio.Event()

  async def slow(op, body=b''):
    if op == b1.CAR and body[0] == b1.ROUSE:
      held.set()                                                                    # 깨우기를 보내는 바로 그 순간에 문 명령이 온다
      await asyncio.sleep(.02)
    await send(op, body)
  r.board.send = slow

  async def both():
    waking = asyncio.create_task(r.ordered('REFRESH', OPEN_ID))
    await held.wait()
    began = r.clock()
    await r.ordered('DOOR_LOCK', 'y' * 12)
    spent = r.clock() - began
    await waking
    return spent
  assert asyncio.run(both()) < 3
  assert [b for op, b in r.board.sent if op == b1.CAR] == [b1.ROUSE, 0x80, 1]
  assert ('done', '차 문을 잠갔습니다') in r.cloud.acks()


def test_the_phone_is_told_whether_opening_the_app_can_wake_the_car(tmp_path):
  for firmware, wakes in (('tx31-20261227', True), ('tx30-20261226', None), (None, None)):
    folder = tmp_path / str(firmware)
    folder.mkdir()
    r = napping(folder, firmware=firmware)
    asyncio.run(r.upload(force=True))
    assert r.cloud.posts[-1][1]['data'].get('wakes') is wakes


def test_status_is_uploaded_when_it_changes(tmp_path):
  r = make(tmp_path)
  now = [1000.]
  r.clock = lambda: now[0]
  r.status(NS(uptime=100, rate=50))

  def tick(seconds, **change):
    now[0] += seconds
    r.status(NS(uptime=100, rate=50))
    r.frames([frame(int(i, 16), d) for i, d in change.items()], False)
    n = len(r.cloud.posts)
    asyncio.run(r.upload())
    return len(r.cloud.posts) - n
  assert tick(0) == 1 and tick(10) == 0
  assert tick(10, **{'0x248000': '000070a6a6e100'}) == 0                            # 전압만 흔들리면 기다린다
  assert tick(10, **{'0x414000': '00010000'}) == 1 and tick(1, **{'0x414000': '0000fb07'}) == 0 and tick(1) == 1
  assert tick(301) == 1
  body = r.cloud.posts[-1][1]
  assert body['observedAt'].endswith('Z') and body['data']['battery'] == '14.2'
  r.set_onroad(True)
  assert tick(10, **{'0x3d4000': '24243f3d433d'}) == 0 and tick(5) == 1             # 달리는 중에는 천천히


# ── 넘겨주기 ──
def test_relay_text():
  pack = lambda m: b1.PREFIX + base64.urlsafe_b64encode(json.dumps(m).encode()).decode().rstrip('=')  # noqa: E731
  ident = '00000000-0000-4000-8000-000000000001'
  for command in (*b1.CAR_COMMANDS, *b1.MOVES, 'REFRESH'):                          # 글 길이마다 끝맺음이 다르다
    for n in range(4):
      assert b1.decode(pack({'id': ident + 'a' * n, 'command': command})) == (command, ident + 'a' * n)
  for bad in ({'id': ident, 'command': 'HOOD_OPEN'}, {'id': 'a b', 'command': 'DOOR_LOCK'}, {'command': 'DOOR_LOCK'}, [], {'id': ident, 'command': ['DOOR_LOCK']}):
    assert b1.decode(pack(bad)) is None
  assert b1.decode(b1.PREFIX + '***') is None


def test_socket(tmp_path, monkeypatch):
  import shutil
  import stat
  import tempfile
  short = tempfile.mkdtemp(dir='/tmp')                                             # 유닉스 소켓 경로는 짧아야 한다
  path = short + '/s'

  async def ask(line):
    reader, writer = await asyncio.open_unix_connection(path)
    writer.write((json.dumps(line) + '\n').encode())
    out = await asyncio.wait_for(reader.read(), 3)
    writer.close()
    return json.loads(out) if out else None

  async def go():
    r = make(tmp_path, OK | {'DOOR_UNLOCK': ['[tx] UNLOCK OK req=ack']})
    server = await r.serve(path)
    assert stat.S_IMODE(b1.os.stat(path).st_mode) == 0o600
    assert await ask({'command': 'DOOR_LOCK'}) == {'status': 'done', 'message': '차 문을 잠갔습니다'}
    assert not r.cloud.acks()                                                        # 근접 잠금은 서버를 거치지 않는다
    for bad in ('VEHICLE_START', 'WINDOW_OPEN', 'REFRESH', 'NOPE'):
      assert await ask({'command': bad}) is None
    assert await asyncio.to_thread(b1.hand_over, 'DOOR_UNLOCK', 'phone-0001', path)
    for _ in range(100):
      await asyncio.sleep(.01)
      if len(r.cloud.acks()) == 2:
        break
    assert r.cloud.acks()[-1][0] == 'done'
    async with r.dongle_lock:                                                        # 앱이 상태를 새로 읽는 중에도 문은 바로 잠긴다
      assert (await ask({'command': 'DOOR_LOCK'}))['status'] == 'done'
    async with r.board_lock:
      assert (await ask({'command': 'DOOR_LOCK'}))['status'] == 'failed'
    assert not r.busy
    server.close()
    assert [b for op, b in r.board.sent if op == b1.CAR] == [0x80, 1, 0x80, 2, 0x80, 1]
  try:
    asyncio.run(go())
    assert not b1.hand_over('DOOR_LOCK', 'phone-0002', short + '/none')
  finally:
    shutil.rmtree(short)


@pytest.mark.parametrize('back, status', [(35, 'done'), (60, 'failed')])
def test_a_command_waits_for_a_slow_reconnect(tmp_path, back, status):
  r = make(tmp_path, OK)
  board, waited = r.board, [0.]
  r.attach(None)

  async def sleep(s):
    waited[0] += s
    if waited[0] >= back and r.board is None:
      r.attach(board)
      r.status(NS(uptime=100, rate=100))
    await asyncio.sleep(0)
  r.sleep = sleep
  asyncio.run(r.ordered('DOOR_LOCK', 'x' * 12))
  acks = r.cloud.acks()
  assert acks[-1][0] == status and [b for op, b in board.sent if op == b1.CAR] == ([0x80, 1] if status == 'done' else [])


def test_windows_are_unknown_until_the_car_tells_again(tmp_path):
  d, _ = dongle(AE3B0F01010101='EE3B')
  r = make(tmp_path, dongles=[d])                                                   # 깨어 있는 차: 기다리면 차가 스스로 알린다
  r.car.dongle['faults'] = []
  acks, sent = do(r, 'WINDOW_OPEN')
  shown = [b['data']['details']['closures'] for p, b in r.cloud.posts if p == 'status'][-1]
  assert acks[-1][0] == 'done' and sent == [] and not set(shown) & set(b1.WINDOWS) and shown['doors'] and shown['sunroof'] == {'active': False}
  r.frames([frame(0x64A000, '3636')], False)
  assert all(r.car.data(False)['details']['closures'][k]['active'] for k in b1.WINDOWS)
  r.car.save()
  assert CarState(tmp_path / 'car.json').data(True)['details']['closures']['windowRearLeft'] == {'active': True}
  d, _ = dongle(AE3B0F02020202='7FAE22')                                             # 차가 거절했으면 앞 값이 그대로 맞다
  (tmp_path / 'b').mkdir()
  r = make(tmp_path / 'b', dongles=[d])
  assert do(r, 'WINDOW_CLOSE')[0][-1][0] == 'failed' and r.car.flag('windowFrontLeft') is False


STOP = {'VEHICLE_STOP': ['[tx] RSOFF NO_REACTION req=ack release=ack bcm=no']}


@pytest.mark.parametrize('rate, onroad, stale, wakes', [(0, False, 60, [4]), (300, False, 60, []), (0, True, 60, []), (0, None, 60, []), (0, False, 3, [])])
def test_a_sleeping_car_is_woken_once_to_hear_the_windows(tmp_path, rate, onroad, stale, wakes):
  d, _ = dongle(AE3B0F02020202='EE3B')
  r = make(tmp_path, STOP, rate=rate, onroad=onroad, dongles=[d])
  r.car.dongle['faults'], now = [], b1.time.time()
  r.car.seen = {k: (now - stale, x) for k, (_, x) in r.car.seen.items()}
  acks, sent = do(r, 'WINDOW_CLOSE')
  assert acks[-1] == ('done', '창문을 닫았습니다') and sent == wakes
  assert [p for p, _ in r.cloud.posts] == ['ack', 'ack', 'status']                    # 깨우기 전에 결과를 먼저 알린다


def test_a_door_command_waits_for_the_wake_and_is_not_refused(tmp_path):
  r = make(tmp_path, {**STOP, **OK}, rate=0)

  async def both():
    waking = asyncio.create_task(r.wake())
    await asyncio.sleep(0)
    assert r.waking and r.board_lock.locked()
    await asyncio.gather(waking, r.ordered('DOOR_LOCK', 'x' * 12))
  asyncio.run(both())
  assert r.cloud.acks()[-1][0] == 'done' and [b for op, b in r.board.sent if op == b1.CAR] == [4, 0x80, 1] and not r.waking


def test_unknown_faults_are_read_while_the_dongle_answers(tmp_path):
  d, _ = dongle(AE4C4444000000='EE4C')
  f, p = dongle(FE03A98112000000='5488100000000')
  r = make(tmp_path, dongles=[d, f])
  acks, sent = do(r, 'SUNROOF_CLOSE')
  assert acks[-1][0] == 'done' and sent == [] and r.car.dongle['faults'] == [] and 'FE03A98112000000' in p.sent


def test_remote_starts_left_are_read_after_a_remote_start(tmp_path):
  d, p = dongle(**{'2290251': '62902501', '2285371': '6285370054'})
  r = make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']}, dongles=[d])
  r.car.dongle.update(sunroof=0, faults=[])
  acks, _ = do(r, 'VEHICLE_START')
  r.car.take([frame(0x390000, '01')], False, r.clock(), None)
  left = r.car.data(False)['details']['remoteStart']
  assert acks[-1][0] == 'done' and left['remainingStarts'] == 1 and 'FE03A98112000000' not in p.sent    # 고장코드까지 묻지는 않는다
  assert abs(left['endsAt'] / 1000 - r.clock() - 840) < 5
  r.car.take([frame(0x390000, '00')], False, r.clock(), None)
  assert r.car.data(False)['details']['remoteStart'] == {'active': False, 'remainingStarts': 1}         # 꺼졌으면 남은 시간은 없다
  r.set_onroad(True)
  assert r.car.data(False)['details']['remoteStart'] == {'active': False}                               # 시동을 켜면 횟수가 다시 찬다


def test_battery_change_is_uploaded_but_voltage_noise_is_not(tmp_path):
  async def go():
    now = [5000.]
    r = make(tmp_path)
    r.clock = lambda: now[0]
    status = lambda: len([1 for p, _ in r.cloud.posts if p == 'status'])  # noqa: E731
    await r.upload()
    first = status()
    now[0] += 10
    r.car.take([frame(0x248000, '000064a6a6e100'.replace('64', '65'))], False, now[0], None)
    await r.upload()
    same = status()
    r.car.hear({0x4ED: bytes.fromhex('a02526105fff48')}, now[0])
    await r.upload()
    return first, same, status()
  assert asyncio.run(go()) == (1, 1, 2)


@pytest.mark.parametrize('known, look', [({}, True), ({'faults': []}, True), ({'starts': 2}, True), ({'faults': [], 'starts': 2}, False)])
def test_what_the_dongle_never_told_is_read_once_after_start(tmp_path, known, look):
  c = CarState(tmp_path / 'car.json')
  c.dongle.update(known)
  c.save()
  assert Remote(lambda s: None, Cloud(), None, tmp_path).look is look


def test_phone_switch_off_sends_nothing_and_says_why(tmp_path):
  r = make(tmp_path)
  r.phone = lambda: False
  asyncio.run(r.ordered('DOOR_UNLOCK', 'abcdefgh'))
  assert not r.board.sent and [(s, '꺼져' in m) for s, m in r.cloud.acks()] == [('failed', True)]


def test_phone_switch_off_stops_the_status(tmp_path):
  r = make(tmp_path)
  r.phone, r.streaming, turns = (lambda: False), True, []

  async def sleep(s):
    turns.append(s)
    if len(turns) > 5:
      raise asyncio.CancelledError
  r.sleep = sleep
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(r.watch())
  assert r.streaming is False and r.board.sent == [(b1.STREAM, 0)] and not r.cloud.posts


FOUR = [(3, True), (3, True), (3, False)] * 4 + [(0, False)]   # 켜진 동안에는 다시 알리기도 한다


@pytest.mark.parametrize('side, shows, says, answer', [
  ('hazard', FOUR, None, 'ok'), ('hazard', FOUR, '[live] SEAT left', 'ok'), ('hazard', FOUR[3:], None, 'ok'),
  ('hazard', FOUR[6:], None, 'failed'), ('left', FOUR, None, 'failed'),                       # 한두 번만 나갔거나 다른 쪽
  ('hazard', FOUR, '[live] SIGNAL skipped no_light_value', 'failed'), ('hazard', FOUR, '[live] PAUSED no_ack', 'failed'),
  ('hazard', FOUR[:4], 'lost', 'offline'), ('hazard', [], None, 'failed'), ('up', [], None, 'invalid'), (None, [], None, 'invalid')])
def test_what_the_cluster_side_of_the_test_answers(tmp_path, monkeypatch, side, shows, says, answer):
  monkeypatch.setattr(b1, 'TRIAL_S', .05)
  r = make(tmp_path, onroad=True)

  async def go():
    task = asyncio.create_task(r.cluster(side))
    await asyncio.sleep(0)
    for s in shows:
      r.signalled(*s)
    if says == 'lost':
      r.lost()
    elif says:
      r.reply(b1.CAR, 0, says)
    return await task
  assert asyncio.run(go()) == answer
  assert r.trial is None and r.replies.empty() and not r.board.sent   # 보내기는 b1_alerts가 한다


@pytest.mark.parametrize('firmware, side, answer', [('tx13-20261222', 'hazard', 'old'), ('tx13-20261222', 'left', 'failed'), ('tx15-20261223', 'hazard', 'failed')])
def test_hazards_need_newer_firmware(tmp_path, monkeypatch, firmware, side, answer):
  monkeypatch.setattr(b1, 'TRIAL_S', .01)
  r = make(tmp_path, onroad=True)
  r.board.firmware = firmware
  assert asyncio.run(r.cluster(side)) == answer


# ── 공조 ──
RUN = {'0x242000': '02', '0x2ca000': '40000000000100', '0x424000': '045b7b', '0x440000': '10000000756b3c', '0x814000': 'a0680000', '0x6d4000': '00007d',
       '0x720000': '1e00000000', '0x722000': '0c092c3c', '0x768000': '0c003c00', '0x42a000': '0000'}


def test_climate_while_the_engine_runs():
  c = car(**RUN).data(False)['details']['climate']
  assert (c['outsideC'], c['cabinC'], c['ceilingC'], c['cabinAt']) == (5.5, 13.5, 13.5, 1000_000)
  assert (c['on'], c['mode'], c['fanPercent'], c['ac'], c['rearDefrost'], c['wheelHeat'], c['heaterC']) == (True, 'heat', 41, True, False, True, 85)
  assert c['seats'] == {'frontLeft': {'mode': 'heat', 'level': 2}, 'frontRight': {'mode': 'vent', 'level': 3},
                        'rearLeft': {'mode': 'heat', 'level': 3}, 'rearRight': {'level': 0}}
  assert car(**RUN | {'0x424000': '04915b'}).data(False)['details']['climate']['mode'] == 'cool'      # 바깥 32.5°C, 에어컨 켜짐
  assert car(**RUN | {'0x424000': '04915b', '0x814000': '00680000'}).data(False)['details']['climate']['mode'] == 'fan'
  still = car(**RUN | {'0x814000': '20000000'}).data(False)['details']['climate']
  assert still['on'] is False and 'mode' not in still and still['seats']['frontLeft']['level'] == 2


def dial(item, value, ms=0, page=6):
  return NS(address=0x10B02099, data=bytes([0, page, 7, item, 0, 0, 0, value]), extended=True, remote=False, seq=0, board_ms=ms)


def test_the_temperature_the_driver_set():
  c = car(**RUN)
  shown = lambda: {k: x for k, x in c.data(False)['details']['climate'].items() if k.startswith('set')}  # noqa: E731
  c.take([dial(i, 13 if i in (3, 4) else 99) for i in range(1, 98)], False, 1000, None)  # 화면이 켜질 때 97가지가 이어서 온다
  assert shown() == {}  # 두 온도를 따로 기억하지 않는 보드
  c.dials = True
  assert shown() == {'setLeftC': 23, 'setRightC': 23}  # 차 화면에서 본 짝: 13이 23도, 15가 24도
  c.take([dial(3, 11), dial(4, 15), dial(3, 1, page=4), dial(79, 1)], False, 1001, None)
  assert shown() == {'setLeftC': 22, 'setRightC': 24}
  c.take([frame(0x242000, '00')], False, 1002, None)
  assert shown() == {'setLeftC': 22, 'setRightC': 24}  # 시동을 꺼도 맞춰 둔 온도는 남는다
  c.take([frame(0x390000, '03')], False, 1002, None)
  assert shown() == {'setLeftC': 22, 'setRightC': 24}  # 원격시동 중에도 마지막에 맞춘 온도를 말한다
  c.take([frame(0x390000, '00')], False, 1002, None)
  for value, want in ((5, 19), (27, 30)):  # 기록에 있는 번호의 양 끝
    c.take([dial(3, value)], False, 1003, None)
    assert shown() == {'setLeftC': want, 'setRightC': 24}
  for value in (38, 0, 4, 28, 32):  # 38은 공조 꺼짐, 나머지는 몇 도인지 모르는 번호
    c.take([dial(3, value)], False, 1003, None)
    assert shown() == {'setRightC': 24}
  c.take([NS(**vars(dial(4, 9)) | {'data': b'\0\6\7'}), NS(**vars(dial(4, 9)) | {'remote': True})], False, 1004, None)
  assert shown() == {'setRightC': 24}


def test_the_set_temperature_from_what_the_board_remembers(tmp_path):
  """시동이 켜진 동안에는 보드가 기억한 것만 읽는다. tx32는 두 온도를 앞에, 같은 번호의 맨 끝 줄을 뒤에 준다."""
  c = car(**RUN)
  c.dials, c.path = True, tmp_path / 'car.json'
  c.take([dial(3, 9, 40_000), dial(4, 9, 40_001), dial(97, 0, 90_000)], True, 2000, 100)
  assert c.data(False)['details']['climate']['setLeftC'] == 21 and c.seen[b1.DIALS + 3][0] == 1940
  c.save()
  again = CarState(c.path)
  again.dials = True
  assert again.data(True)['details']['climate']['setRightC'] == 21
  again.take([dial(3, 13, 30_000)], True, 2000, 100)  # 이미 아는 것보다 옛 값
  assert again.data(True)['details']['climate']['setLeftC'] == 21


def test_only_a_board_that_keeps_both_dials_is_trusted(tmp_path):
  for firmware, want in (('tx31-20261227', None), ('tx32-20261227', 23), ('ble3-20261222', None), (None, None)):
    r = make(tmp_path)
    r.board.firmware = firmware
    r.car.take([dial(3, 13), dial(4, 13)], False, r.clock(), None)
    asyncio.run(r.upload(force=True))
    assert [b['data']['details'].get('climate', {}).get('setLeftC') for p, b in r.cloud.posts if p == 'status'] == [want], firmware
    assert r.rouses() is (firmware is not None and firmware.startswith('tx'))


def test_climate_of_a_remote_start():
  c = car(**RUN | {'0x242000': '00', '0x390000': '03', '0x814000': '00680000', '0x720000': '0600000000', '0x722000': '00000000', '0x768000': '00000000', '0x42a000': '1840'})
  d = c.data(False)['details']
  assert d['climate']['on'] and d['climate']['wheelHeat'] and d['climate']['seats']['frontLeft'] == {'mode': 'heat', 'level': 3}
  assert d['climate']['seats']['frontRight'] == {'level': 0} and d['vehicleState']['engineRunning']
  for raw, left, right in (('0840', 1, 0), ('1040', 2, 0), ('5240', 2, 2), ('5b40', 3, 3), ('0000', 0, 0)):          # 12/22~12/23 이 차에서 나온 값
    c.take([frame(0x42A000, raw)], False, 1000, None)
    assert [c.seats(True)[k]['level'] for k in ('frontLeft', 'frontRight')] == [left, right]
  c.take([frame(0x42A000, '1880')], False, 1000, None)
  assert c.seats(True)['frontLeft'] == {'mode': 'vent', 'level': 3} and c.seats(False)['frontLeft'] == {'level': 0}


def test_a_parked_car_keeps_telling_its_cabin(tmp_path):
  c = car(**RUN)
  c.take([frame(0x440000, '08000000837c40'), frame(0x242000, '00')], False, 2000, None)                              # 08: 시동이 꺼진 뒤에도 차가 알려 주는 값
  c.settle_cabin(2010)
  assert c.data(False)['details']['climate'] == {'outsideC': 5.5, 'cabinC': 22.0, 'ceilingC': 22.0, 'cabinAt': 2000_000, 'on': False}
  c.take([frame(0x440000, '08000000000000')], False, 3000, None)                                                     # 막 깰 때의 빈 값
  assert c.data(False)['details']['climate']['ceilingC'] == 22.0
  c.path = tmp_path / 'car.json'
  c.save()
  assert CarState(c.path).data(False)['details']['climate']['ceilingC'] == 22.0


def test_the_wrong_cabin_value_of_a_car_that_just_woke_is_not_shown():
  c = car(**{'0x440000': '08000000526f37'})
  shown = lambda: c.data(False)['details']['climate']['ceilingC']  # noqa: E731
  tell = lambda at, raw: c.take([frame(0x440000, raw)], False, at, None)  # noqa: E731
  assert shown() == 15.5
  for at, raw in ((1460, '08000000506633'), (1460.2, '08000000506633'), (1462, '08000000506d36')):                    # 12/23 15:51 이 차: 11.0, 11.0, 14.5
    tell(at, raw)
    assert shown() == 15.5
  tell(1470, '08000000506d36')
  assert shown() == 14.5 and c.data(False)['details']['climate']['cabinAt'] == 1470_000
  tell(1472, '08000000526f37')                                                                                       # 깨어 있는 동안은 오는 대로
  assert shown() == 15.5
  tell(1500, '08000000506633')
  c.settle_cabin(1509.9)
  assert shown() == 15.5
  c.settle_cabin(1510)                                                                                               # 그 뒤로 조용하면 마지막 값
  assert shown() == 11.0 and c.cabin is None


@pytest.mark.parametrize('quiet, change, wait', [(599, {}, 10), (600, {}, 3), (600, {'0x242000': '02'}, 10), (600, {'0x390000': '01'}, 10)])
def test_a_cabin_value_long_not_heard_is_believed_sooner_unless_the_engine_starts(quiet, change, wait):
  c = car(**{'0x440000': '08000000526f37', **change})
  c.take([frame(0x440000, '08000000506d36')], False, 1000 + quiet, None)
  assert c.cabin
  c.settle_cabin(1000 + quiet + wait - .1)
  assert c.data(False)['details']['climate']['ceilingC'] == 15.5
  c.settle_cabin(1000 + quiet + wait)
  assert c.data(False)['details']['climate']['ceilingC'] == 14.5


def test_a_cabin_value_that_dips_while_the_engine_starts_is_not_shown():
  c, seen = car(**{'0x440000': '08000000526432'}), []
  for at, raw in ((1002, '08000000525d2e'), (1003, '100000005e5f2e'), (1004, '100000005f6531'), (1012, '100000005f6431'), (1014, '100000005f6331')):   # 12/23 18:36 이 차
    c.take([frame(0x440000, raw)], False, at, None)
    seen.append(c.data(False)['details']['climate']['ceilingC'])
  assert seen == [10.0, 10.0, 10.0, 10.0, 9.5]


def test_a_cabin_value_read_later_from_the_board_is_believed_at_once():
  c = car(**{'0x440000': '08000000526f37'})
  c.take([frame(0x440000, '08000000506d36', ms=40_000)], True, 2000, 100)                                            # 보드가 60초 전에 받아 둔 값
  assert c.data(False)['details']['climate'] == c.data(False)['details']['climate'] | {'ceilingC': 14.5, 'cabinAt': 1940_000}


# ── 활동 기록 ──
def test_what_changed_is_noted_once(tmp_path):
  c = car(**{'0x2ca000': '00000000000100'})
  c.path = tmp_path / 'car.json'
  put = lambda t, **x: c.take([frame(int(i, 16), d) for i, d in x.items()], False, t, None)  # noqa: E731
  told = lambda: [(e['kind'], e['on'], e['at'], e.get('by')) for e in c.events]              # noqa: E731
  assert c.notice(1000, True) == [] and not c.events                                                                  # 처음 안 것은 바뀐 것이 아니다
  put(1010, **{'0x414000': '00010000'})
  c.asked['lock'] = True, 1009, 'near'
  assert c.notice(1010, True) == ['lock'] and c.notice(1011, True) == [] and told() == [('lock', True, 1010_000, 'near')]
  put(1100, **{'0x414000': '0000fb07', '0x630000': '81'})
  c.asked['lock'] = False, 1000, 'phone'                                                                              # 오래전에 시킨 것은 상관없다
  assert c.notice(1100, True) == ['lock', 'doorFrontLeft'] and told()[1:] == [('lock', False, 1100_000, None), ('doorFrontLeft', True, 1100_000, None)]
  put(1110, **{'0x630000': '80', '0x242000': '02', '0x2ca000': '40000000000100'})
  assert c.notice(1110, False) == ['engine', 'doorFrontLeft']
  c.save()
  again = CarState(c.path)
  assert again.events == c.events and again.known == c.known and again.notice(1111, False) == []
  assert len({e['id'] for e in c.events}) == len(c.events) == 5


@pytest.mark.parametrize('lock, parked, unlocks, tells', [
  ('00010000', True, False, True), ('00010000', True, True, False), ('00010000', False, False, False), ('0000fb07', True, False, False)])
def test_a_door_opened_while_locked(lock, parked, unlocks, tells):
  c = car(**{'0x414000': lock, '0x2ca000': '00000000000100'})
  c.notice(1000, parked)
  c.take([frame(0x2F6000, '01')], False, 1010, None)
  c.notice(1010, parked)
  if unlocks:                                                                                                         # 안에서 열면 문이 열린 뒤에 잠금이 풀리기도 한다
    c.take([frame(0x414000, '0000fb07')], False, 1011, None)
  c.notice(1012, parked)
  assert not [e for e in c.events if e['kind'] == 'forced']
  c.notice(1014, parked)
  c.notice(1020, parked)
  assert [(e['part'], e['at']) for e in c.events if e['kind'] == 'forced'] == ([('doorFrontRight', 1010_000)] if tells else [])


def test_doors_from_the_high_speed_bus():
  c = car()
  shut, right, rear = '0000000000000000', '0004000000000000', '0000800000000000'
  hear = lambda x, t: c.hear({b1.BELTS: bytes.fromhex(x)}, t)  # noqa: E731
  hear(shut, 1005)
  assert c.seen[0x2F6000][0] == 1000                                                                                   # 같은 값이면 그대로 둔다
  hear(right, 1010)
  assert c.flag('doorFrontRight') and c.seen[0x2F6000][0] == 1010 and not c.flag('doorFrontLeft')
  hear(rear, 1011)
  assert c.flag('doorRearRight') and c.flag('doorFrontRight') is False
  hear('ff', 1012)
  assert CarState().hear({b1.BELTS: bytes.fromhex(right)}, 1) is None and b1.BELTS not in c.seen


def test_events_stay_until_the_server_has_them(tmp_path):
  r = make(tmp_path, **{'0x2ca000': '00000000000100'})
  now = [1000.]
  r.clock = lambda: now[0]
  answer = [200]
  post = r.cloud.post
  r.cloud.post = lambda path, body: (post(path, body), answer[0])[1]

  def tick(seconds, **change):
    now[0] += seconds
    r.status(NS(uptime=100, rate=50))
    r.frames([frame(int(i, 16), d) for i, d in change.items()], False)
    n = len(r.cloud.posts)
    asyncio.run(r.upload())
    return [b for _, b in r.cloud.posts[n:]]
  assert 'events' not in tick(1)[0]
  answer[0] = 503
  assert [e['kind'] for e in tick(5, **{'0x414000': '00010000'})[0]['events']] == ['lock'] and len(r.car.events) == 1
  assert tick(5) == []                                                                                                # 안 되면 15초 뒤에
  answer[0] = 200
  assert len(tick(11)[0]['events']) == 1 and r.car.events == [] and tick(3) == []


def test_a_lock_is_told_at_once_even_while_driving(tmp_path):
  r = make(tmp_path, onroad=True, **RUN)
  now = [1000.]
  r.clock = lambda: now[0]

  def tick(seconds, **change):
    now[0] += seconds
    r.status(NS(uptime=100, rate=50))
    r.frames([frame(int(i, 16), d) for i, d in change.items()], False)
    n = len(r.cloud.posts)
    asyncio.run(r.upload())
    return len(r.cloud.posts) - n
  assert tick(0) == 1
  assert tick(2, **{'0x414000': '00010000'}) == 1                                                                     # 출발하며 잠김
  assert tick(3, **{'0x424000': '045c7b'}) == 0 and tick(12) == 1                                                     # 온도는 15초마다


@pytest.mark.parametrize('by_phone', [True, False])
def test_time_left_is_read_for_any_remote_start(tmp_path, by_phone):
  r = make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']}, **{'0x2ca000': '00000000000100'})
  r.car.dongle.update(starts=2, ends_at=5, faults=[])
  reads = []

  async def read(faults=True):
    reads.append(faults)
  r.read_dongle = read

  async def go():
    await r.upload()
    r.frames([frame(0x390000, '03')], False)
    if by_phone:
      await r.begin(r.ordered('VEHICLE_START', 'x' * 12))
    else:
      await r.upload(force=True)
    await asyncio.gather(*r.tasks)
  asyncio.run(go())
  assert reads == [False] and 'ends_at' not in r.car.dongle
  assert [e.get('by') for _, b in r.cloud.posts for e in b.get('events', []) if e['kind'] == 'remote'] == ['phone' if by_phone else None]


# ── 트렁크 ──
@pytest.mark.parametrize('command, text, status, words', [
  ('TRUNK_OPEN', '[tx] TRUNK OK req=ack bcm=yes bcm_ms=20 open_ms=190', 'done', '열었습니다'),
  ('TRUNK_CLOSE', '[tx] TRUNK_CLOSE OK req=ack bcm=yes bcm_ms=20 close_ms=300', 'done', '닫고 있습니다'),
  ('TRUNK_OPEN', '[tx] TRUNK DENIED req=ack bcm=no was=open', 'failed', '이미 열려'),
  ('TRUNK_CLOSE', '[tx] TRUNK_CLOSE NO_REACTION req=ack bcm=no was=closed', 'failed', '이미 닫혀'),
  ('TRUNK_OPEN', '[tx] TRUNK DENIED req=ack bcm=no nrc=22', 'failed', '거절해'),
  ('TRUNK_OPEN', '[tx] TRUNK NO_REACTION req=ack bcm=no', 'unknown', '응답하지 않았습니다'),
  ('TRUNK_OPEN', '[tx] TRUNK REFUSED unknown', 'failed', '보내지 않았습니다')])
def test_trunk(tmp_path, command, text, status, words):
  acks, sent = do(make(tmp_path, {command: [text]}), command)
  assert acks[-1][0] == status and words in acks[-1][1] and sent == [0x80, b1.CAR_COMMANDS[command][0]]


# ── 시동이 켜진 동안 읽기 ──
def test_while_driving_the_board_is_read_in_one_go_and_never_during_a_blink(tmp_path, monkeypatch):
  r = make(tmp_path, onroad=True)
  now, naps, calm = [1000.], [0], [True]
  r.clock, r.calm = lambda: now[0], lambda: calm[0]
  monkeypatch.setattr(b1, 'lamps_state', lambda: None)

  async def nap(s):
    now[0] += s
    naps[0] += 1
    r.status(NS(uptime=100, rate=50))
    if naps[0] == 41:
      calm[0] = False
    if naps[0] > 90:
      raise asyncio.CancelledError
  r.sleep = nap
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(r.watch())
  ops = [op for op, _ in r.board.sent]
  assert r.board.sent[0] == (b1.STREAM, 0) and ops.count(b1.STREAM) == 1 and ops.count(b1.SNAPSHOT) == 4


class Tape:
  broken = False

  def __init__(self):
    self.got = []

  def take(self, frames, snapshot):
    self.got.append((len(frames), snapshot))


@pytest.mark.parametrize('phone', [True, False])
def test_while_driving_live_frames_go_to_the_log_only(tmp_path, monkeypatch, phone):
  """주행 로그에 남기려고 실시간으로 받는다. 상태는 전처럼 한 번에 읽은 값으로만 바뀐다. 휴대폰 앱 스위치와는 상관없다."""
  r = make(tmp_path, onroad=True)
  r.tape, r.phone, r.calm = Tape(), (lambda: phone), lambda: True
  now, naps = [1000.], [0]
  r.clock = lambda: now[0]
  monkeypatch.setattr(b1, 'lamps_state', lambda: None)

  async def nap(s):
    now[0] += s
    naps[0] += 1
    r.status(NS(uptime=100, rate=50))
    if naps[0] > 30:
      raise asyncio.CancelledError
  r.sleep = nap
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(r.watch())
  ops = [op for op, _ in r.board.sent]
  assert r.board.sent[0] == (b1.STREAM, 1) and ops.count(b1.STREAM) == 1 and r.streaming == b1.LOG
  assert ops.count(b1.SNAPSHOT) == (2 if phone else 0)                                    # 켤 때는 보드가 전체 값을 먼저 준다
  before = dict(r.car.seen)
  r.uptime, r.uptime_at = 100, now[0]
  r.frames([frame(0x414000, '00010000', 99_900)], False)
  assert r.tape.got == [(1, False)] and r.car.seen == before                              # 로그에만
  r.frames([frame(0x414000, '00010000', 99_900)], True)
  assert r.tape.got[-1] == (1, True) and r.locked() is True


def test_the_log_stream_waits_for_a_blink_and_yields_to_reverse(tmp_path):
  r, calm = make(tmp_path, onroad=True), [False]
  r.tape, r.streaming, r.calm = Tape(), None, lambda: calm[0]
  assert asyncio.run(r.drive_stream()) is False and not r.board.sent                      # 켜면 전체 값이 몰려오므로 깜빡이가 끝난 뒤에
  calm[0] = True
  assert asyncio.run(r.drive_stream()) is True and r.streaming == b1.LOG
  calm[0] = False
  assert asyncio.run(r.drive_stream()) is False and r.streaming == b1.LOG                 # 받던 것은 깜빡이는 동안에도 이어진다
  asyncio.run(r.follow_reverse(True))
  assert r.streaming is True and r.board.sent[-1] == (b1.STREAM, 1)                       # 후진 센서는 그 자리에서 풀어 쓴다
  assert asyncio.run(r.drive_stream()) is False and r.streaming is True
  calm[0] = True
  asyncio.run(r.follow_reverse(False))
  assert asyncio.run(r.drive_stream()) is True and r.streaming == b1.LOG
  r.tape.broken = True                                                                    # 남길 수 없으면 받지도 않는다
  assert asyncio.run(r.drive_stream()) is True and r.streaming is False and r.board.sent[-1] == (b1.STREAM, 0)


def test_nothing_is_logged_with_the_car_off(tmp_path):
  r = make(tmp_path)
  r.tape, r.streaming = Tape(), True
  r.frames([frame(0x414000, '00010000')], False)
  assert not r.tape.got and r.locked() is True


# ── 보드 없이 OBD 동글만 있는 콤마 ──
def alone(tmp_path, dongles=(), onroad=False, cloud=None):
  r = make(tmp_path, dongles=dongles, onroad=onroad, cloud=cloud)
  r.attach(None)
  r.car.seen.clear()
  r.alone = True
  return r


def orders(r, command):
  asyncio.run(r.ordered(command, 'x' * 12))
  return r.cloud.acks()[-1]


def test_without_a_board_the_dongle_commands_still_work(tmp_path):
  d, p = dongle(AE3B0F02020202='EE3B')
  r = alone(tmp_path, [d])
  assert orders(r, 'WINDOW_CLOSE') == ('done', '창문을 닫았습니다') and p.sent[-1] == 'close'
  assert r.car.dongle['sunroof'] == 0 and r.car.dongle['read_at'] > 0


@pytest.mark.parametrize('command', sorted(b1.CAR_COMMANDS))
def test_without_a_board_the_rest_is_refused_at_once(tmp_path, command):
  d, p = dongle()
  r, before = alone(tmp_path, [d]), len(p.sent)
  status, words = orders(r, command)
  assert status == 'failed' and '로우캔 보드가 없어' in words and len(p.sent) == before


def test_without_a_board_a_sleeping_dongle_is_given_up_soon(tmp_path, monkeypatch):
  """깨울 수 없으니 오래 기다리지 않는다. 폰 앱은 이 글의 앞머리를 보고 멀티팩으로 보낸다(FilledVehicleClient.DONGLE_UNREACHED)."""
  assert b1.ALONE_LIMIT_S <= 20 < b1.WAKE_LIMIT_S
  monkeypatch.setattr(b1, 'ALONE_LIMIT_S', .05)
  status, words = orders(alone(tmp_path), 'WINDOW_OPEN')
  assert status == 'failed' and words.startswith('OBD 동글에 붙지 못해')
  d, _ = dongle(AE3B0F02020202='EE3B')
  assert orders(alone(tmp_path, [OSError(), d]), 'WINDOW_CLOSE')[0] == 'done'        # 잠깐 끊긴 것은 다시 붙는다


def test_without_a_board_a_refresh_does_not_wait_for_one(tmp_path):
  d, _ = dongle(**{'2290E01': '6290E003'})
  r = alone(tmp_path, [d])
  assert orders(r, 'REFRESH') == ('done', '차 상태를 새로 읽었습니다') and r.car.dongle['sunroof'] == 3
  assert '마지막 값' in orders(alone(tmp_path), 'REFRESH')[1]                         # 동글이 답하지 않았다


def test_without_a_board_the_status_is_what_the_dongle_told(tmp_path):
  r = alone(tmp_path)
  asyncio.run(r.upload())
  assert not r.cloud.posts                                                         # 차를 본 적이 없으면 아무 말도 하지 않는다
  r.car.dongle.update(sunroof=0, faults=[], read_at=1766400000)
  asyncio.run(r.upload())
  (path, body), = r.cloud.posts
  assert path == 'status' and body['data']['details']['closures'] == {'sunroof': {'active': False}} and 'lockFolding' not in body['data']['details']
  r.alone = False
  assert r.car.observed() is None                                                  # 보드가 있는 콤마는 예전 그대로다
