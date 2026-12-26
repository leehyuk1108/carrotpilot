"""No sockets to hardware, USB, live settings, model downloads or GPU required."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from io import BytesIO
import hashlib
import json
import socket
import struct
import sys
import tempfile
from threading import Event
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common import jetson_models as choices
from openpilot.selfdrive.modeld.jetlink import contracts, daemon, mac, model, orin, orin_download
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.selfdrive.navigation import map_client
from jetlink import protocol as P
from jetlink.transport.base import LinkError, Message, StreamTransport

NAV = list(contracts.NAV_SPECS.values())
PEER = {'protocol': 3, 'backend': 'trt', 'device': 'NVIDIA Orin', 'ssikssik_n16': 1, 'loaded': None}
manager_allows_setup = choices.parked


@pytest.fixture(autouse=True)
def isolated(tmp_path, monkeypatch):
  monkeypatch.setattr(choices, 'ROOT', tmp_path / 'choice')
  monkeypatch.setattr(choices, 'MIRROR', tmp_path / 'mirror')
  monkeypatch.setattr(choices, 'FILES', tmp_path / 'cache')
  monkeypatch.setattr(choices, 'WORK', tmp_path / 'work.json')
  monkeypatch.setattr(orin.builder, 'has', lambda *_: False)  # What the server prepares itself. test_model_builder.py has the rest.
  monkeypatch.setattr(orin_download, 'CACHE', tmp_path / 'cache')
  monkeypatch.setattr(orin_download, 'mirror_url', lambda: None)
  monkeypatch.setattr(choices, 'parked', lambda: True)
  monkeypatch.setattr(orin_download, '_open', lambda *_: pytest.fail('unexpected network access'))


class Jetson:
  """Reply to the real Python JetlinkClient with deterministic in-memory V3 messages."""
  protocol_version = 3

  def __init__(self, spec, missing=False, fault=None):
    self.spec, self.missing, self.fault = spec, missing, fault
    self.frames, self.chunks, self.requests = [], [], []

  def send_json(self, kind, seq, data):
    if kind == P.Msg.ENGINE_REQ:
      self.requests.append(data)
      # No 'fetch': a Jetson that downloads by itself would use other people's servers.
      assert data == {'sha256': self.spec.sha256, 'nbytes': self.spec.nbytes, 'frame_skip': 4}
      body = {'state': 'need_upload', 'chunk': 4} if self.missing else {'state': 'ready', 'spec': self.spec.to_dict()}
    elif kind == P.Msg.UPLOAD_DONE:
      body = {'state': 'ready', 'spec': self.spec.to_dict()}
    else:
      assert kind == P.Msg.STATE_REQ
      body = {'loaded': 'f' * 64 if self.fault == 'changed' else self.spec.sha256}
    reply = P.Msg.STATE_RESP if kind == P.Msg.STATE_REQ else P.Msg.ENGINE_RESP
    self.reply = Message(reply, seq, 0, memoryview(json.dumps(body).encode()))

  def send(self, kind, seq, parts, timeout=None):
    if kind == P.Msg.UPLOAD_CHUNK:
      self.chunks.append((int.from_bytes(parts[0], 'little'), parts[1]))
      return
    assert kind == P.Msg.INFER_REQ
    request = b''.join(parts)
    self.frames.append(request)
    frame, flags = struct.unpack_from('<II', request)
    assert bool(flags & P.Flag.WANT_HIDDEN) == (self.protocol_version == 3)
    data = np.zeros(self.spec.output_nelem, np.float32)
    if self.fault == 'nan':
      data[0] = np.nan
    if self.fault == 'stale':
      frame += 1
    tail = data.tobytes()[:-4] if self.fault == 'short' else data.tobytes()
    body = P.pack_infer_resp(frame, 0, 20000, 3, 20003) + tail
    self.reply = Message(P.Msg.INFER_RESP, seq, 0, memoryview(body))

  def recv(self, timeout=None):
    return self.reply


def prepare(server, peer=PEER, connected=lambda: True):
  client = orin.OrinClient(server)
  orin.prepare_orin(client, peer, connected, lambda *a: None)
  assert client.t is server
  return client


def test_another_model_on_the_same_usb_session():
  """What the Jetson still had to say about the model before is passed over, and none of its state is taken for the new one's."""
  first, second = NAV[0], NAV[1]
  choices.save('approved', {'id': '1' * 32, 'sha': first.sha256, 'contract': contracts.contract_id(first)})
  server = Jetson(first)
  client = prepare(server, {**PEER, 'loaded': first.sha256})
  client.last_state = {'loaded': first.sha256}
  left = [Message(P.Msg.ENGINE_RESP, 900, 0, memoryview(json.dumps({'state': 'need_upload', 'sha256': first.sha256}).encode())),
          Message(P.Msg.INFER_RESP, 901, 0, memoryview(b'late')),
          Message(P.Msg.PROGRESS, 902, 0, memoryview(b'{"stage": "build", "frac": 0.5}'))]
  sent = []

  class Same:
    protocol_version = 3

    def send_json(self, kind, seq, data):
      if kind != P.Msg.HELLO_REQ:
        return server.send_json(kind, seq, data)
      sent.append(seq)
      left.append(Message(P.Msg.HELLO_RESP, seq, 0, memoryview(json.dumps({**PEER, 'loaded': first.sha256}).encode())))

    def send(self, *args, **kwargs):
      return server.send(*args, **kwargs)

    def recv(self, timeout=None):
      return left.pop(0) if left else server.recv(timeout)
  client.t = Same()
  before = client.seq
  peer = orin.start_over(client)
  assert peer['loaded'] == first.sha256 and sent == [before + 1] and not left  # the server drops numbers it has seen
  assert client.spec is None and client.last_state is None and client.orin_v3 is False
  server.spec = second
  choices.save('approved', {'id': '2' * 32, 'sha': second.sha256, 'contract': contracts.contract_id(second)})
  orin.prepare_orin(client, peer, lambda: True, lambda *a: None)
  assert client.spec.sha256 == second.sha256 and client.orin_v3 is True
  client.t = Jetson(second)
  client.t.send_json = lambda kind, seq, data: setattr(client.t, 'reply', Message(P.Msg.HELLO_RESP, seq, 0, memoryview(b'{"protocol": 3}')))
  with pytest.raises(orin.LinkError):
    orin.start_over(client)


@pytest.mark.parametrize('state', ['need_upload', 'failed', 'ready', 'building'])
@pytest.mark.parametrize('same', [False, True])
def test_a_state_from_before_the_question_is_not_its_answer(state, same):
  """The Jetson says how a build went when it is over, which may be just after HELLO: a new choice failed for it."""
  first, second = NAV[0], NAV[1]
  request = {'id': '3' * 32, 'sha': second.sha256}
  choices.save('requested', request)
  server = Jetson(second)
  old = Message(P.Msg.ENGINE_RESP, 0, 0, memoryview(json.dumps({'state': state, 'sha256': (second if same else first).sha256}).encode()))
  asked = server.send_json
  late = []

  def send_json(kind, seq, data):
    asked(kind, seq, data)
    if kind == P.Msg.ENGINE_REQ:
      late.append(old)
    elif not same:  # and once more after the answer
      late.append(old)
  server.send_json = send_json
  server.recv = lambda timeout=None: late.pop(0) if late else server.reply
  client = prepare(server, {**PEER, 'loaded': first.sha256})
  assert client.spec.sha256 == second.sha256 and not late and len(server.requests) == 1
  assert choices.read('approved')['sha'] == second.sha256 and choices.read('failed') is None


def test_catalog_and_usb_only_capability():
  assert len(choices.MODELS) == 44 and len(NAV) == 6
  assert choices.compatible(PEER)
  assert choices.compatible({**PEER, 'ssik_n16': 1})
  assert not choices.compatible(PEER, 'ios')
  for change in ({'backend': 'ort'}, {'device': 'M4'}, {'carrot_n16_overlay': {}}, {'protocol': 2},
                 {'ssikssik_n16': 0, 'ssik_n16': 1}, {'ssikssik_n16': True}, {'ssikssik_n16': None}):
    assert not choices.compatible({**PEER, **change})
  greeting = {'client': {'name': 'carrot-jetlink'}}
  assert orin.usb_hello(2, P.Msg.HELLO_REQ, greeting) is greeting
  assert orin.usb_hello(3, P.Msg.STATE_REQ, greeting) is greeting
  assert orin.usb_hello(3, P.Msg.HELLO_REQ, greeting)['client']['ssikssik_n16'] == 1


@pytest.mark.parametrize('version,mode', [(2, 'usb'), (3, 'usb'), (3, 'auto'), (3, 'android')])
def test_usb_owner_negotiates_on_real_hello_only(monkeypatch, version, mode):
  from openpilot.selfdrive.modeld.jetlink import daemon
  monkeypatch.setattr(daemon, 'TRANSPORT_MODE', mode)
  sent = []

  class LocalTransport(daemon.CarrotTransport):
    def __init__(self):
      StreamTransport.__init__(self, protocol_version=version)

    def send(self, kind, seq, parts, flags=0):
      assert kind == P.Msg.HELLO_REQ
      sent.append(json.loads(b''.join(parts))['client'])
      self.seq = seq

    def recv(self, timeout=None):
      return Message(P.Msg.HELLO_RESP, self.seq, 0, memoryview(json.dumps({'protocol': version}).encode()))

  assert daemon.JetlinkClient(LocalTransport()).hello() == {'protocol': version}
  assert sent[0].get('ssikssik_n16') == sent[0].get('ssik_n16') == (1 if version == 3 and mode in ('usb', 'auto') else None)


def test_manager_must_confirm_park_or_off_with_fresh_status(tmp_path, monkeypatch):
  from openpilot.system.manager import parked
  path = tmp_path / 'manager-state'
  monkeypatch.setattr(parked, 'state_path', lambda: str(path))
  assert not manager_allows_setup()
  state = {'allowed': True, 'started': True, 'ignition': True, 'parked': True, 't': time.monotonic()}
  for change, expected in [({}, True), ({'t': state['t'] - 2}, False), ({'allowed': False}, False),
                           ({'compile_now': True}, False), ({'parked': False}, False),
                           ({'started': False, 'parked': False}, False),
                           ({'started': False, 'ignition': False, 'parked': False}, True)]:
    path.write_text(json.dumps({**state, **change}))
    assert manager_allows_setup() is expected


@pytest.mark.parametrize('spec', NAV + [contracts.DEFAULT_SPEC])
def test_select_verify_warm_and_parse(spec):
  choices.schedule(spec.sha256)
  server = Jetson(spec)
  client = prepare(server)
  approved, pending, failure = choices.selection()
  assert approved['sha'] == spec.sha256 and not pending and not failure
  assert len(server.frames) == 10
  output = client.infer(bytes(spec.warped_nbytes), bytes(spec.packed_nbytes), 77)
  assert contracts.parse_outputs(Parser(), spec, output)['plan'].shape == (1, 33, 15)
  assert map_client._supports(NS(spec=spec, active=True, views={
    'nav_map': NS(shape=(1, 1, 256, 256)), 'navigation': NS(shape=(1, 47))})) == (spec in NAV)


@pytest.mark.parametrize('spec', NAV)
def test_navigation_wire_map_replace_reuse_and_clear(spec):
  server = Jetson(spec)
  client = orin.OrinClient(server)
  client.spec, client.orin_v3 = spec, True
  camera = bytes(spec.warped_nbytes)
  packed = np.arange(spec.packed_nelem, dtype=np.float32)
  pixels = packed[12:-47]
  pixels[:] = np.arange(65536) % 256
  for i, expected in enumerate([orin.NAV_MAP, orin.REUSE_MAP, orin.NAV_MAP, orin.NAV_MAP, orin.NAV_MAP]):
    if i == 3:
      pixels.fill(0)
    if i == 4:
      pixels[-1] = 1
    client.infer(camera, packed, i, reset=i in (0, 2))
    raw = server.frames[-1]
    frame, flags = struct.unpack_from('<II', raw)
    assert frame == i and flags & (orin.NAV_MAP | orin.REUSE_MAP) == expected
    tail = raw[8 + len(camera):]
    assert tail[:236] == packed[:12].tobytes() + packed[-47:].tobytes()
    assert tail[236:] == (pixels.astype(np.uint8).tobytes() if expected == orin.NAV_MAP else b'')
  if spec != contracts.N16_SPEC:
    with pytest.raises(ValueError):
      contracts.validate_model_spec(spec)
  with pytest.raises(ValueError):
    contracts.validate_model_spec(replace(spec, checkpoint='wrong'), orin_v3=True)
  with pytest.raises(ValueError):
    contracts.validate_model_spec(replace(spec, nbytes=1), orin_v3=True)


def test_legacy_unchanged_even_with_pending_pick():
  choices.schedule(NAV[-1].sha256)
  server = Jetson(contracts.N16_SPEC)
  server.protocol_version = 2
  client = orin.OrinClient(server)
  client.spec, client._stateful_v2 = server.spec, True
  client.infer_begin(bytes(server.spec.warped_nbytes), bytes(server.spec.packed_nbytes), reset=True)
  assert len(server.frames[0]) == 655604
  assert struct.unpack_from('<II', server.frames[0]) == (0, P.Flag.RESET_QUEUES)


@pytest.mark.parametrize('fault', ['nan', 'short', 'stale', 'changed'])
def test_failed_switch_retains_approved_and_offers_retry(fault):
  choices.schedule(NAV[0].sha256)
  prepare(Jetson(NAV[0]))
  choices.schedule(NAV[3].sha256)
  with pytest.raises((LinkError, ValueError)):
    prepare(Jetson(NAV[3], fault=fault))
  approved, pending, failure = choices.selection()
  assert approved['sha'] == NAV[0].sha256 and pending is None and failure['sha'] == NAV[3].sha256
  choices.schedule(NAV[3].sha256)
  assert choices.selection()[1]['sha'] == NAV[3].sha256
  choices.schedule(None)
  assert choices.selection() == (approved, None, None)


def test_moving_only_uses_already_approved_loaded_model(monkeypatch):
  choices.schedule(NAV[0].sha256)
  prepare(Jetson(NAV[0]))
  choices.schedule(NAV[1].sha256)
  monkeypatch.setattr(choices, 'parked', lambda: False)
  assert not orin.needs_switch()
  server = Jetson(NAV[0])
  with pytest.raises(mac.PreparationDeferred):
    prepare(server)
  assert not server.requests
  prepare(server, {**PEER, 'loaded': NAV[0].sha256})
  assert len(server.requests) == 1 and choices.selection()[1]['sha'] == NAV[1].sha256


@pytest.mark.parametrize('why', ['cable', 'park', 'replaced', 'cancelled'])
def test_stop_at_each_boundary_without_promoting_request(monkeypatch, why):
  server = Jetson(NAV[2])
  choices.schedule(server.spec.sha256)

  def connected():
    if len(server.frames) == 4:
      if why == 'replaced':
        choices.schedule(NAV[4].sha256)
      elif why == 'cancelled':
        choices.schedule(None)
      elif why == 'park':
        monkeypatch.setattr(choices, 'parked', lambda: False)
      else:
        return False
    return True

  with pytest.raises(mac.PreparationDeferred):
    prepare(server, connected=connected)
  assert not choices.read('approved') and not choices.read('failed')
  assert len(server.frames) == 4


@pytest.mark.parametrize('delayed', [False, True])
def test_usb_upload_and_confirm_once(monkeypatch, tmp_path, delayed):
  small = tmp_path / 'verified.onnx'
  small.write_bytes(b'1234567')
  sha = hashlib.sha256(small.read_bytes()).hexdigest()
  server = Jetson(replace(contracts.DEFAULT_SPEC, sha256=sha, nbytes=7), missing=True)
  monkeypatch.setitem(choices.MODELS, sha, {'name': 'Test', 'sha': sha, 'size': 7, 'nav': False})
  if delayed:
    # A Jetson may be finishing a different preload before it asks for the file.
    first = [Message(P.Msg.ENGINE_RESP, 1, 0, memoryview(b'{"state":"loading"}'))]
    monkeypatch.setattr(server, 'recv', lambda timeout=None: first.pop() if first else server.reply)
  choices.schedule(server.spec.sha256)
  monkeypatch.setattr(orin_download, 'model_file', lambda *args, **kwargs: small)
  stages = []
  orin.prepare_orin(orin.OrinClient(server), PEER, lambda: True, lambda stage, *_: stages.append(stage))
  assert len(server.requests) == 1 and server.chunks == [(0, b'1234'), (4, b'567')]
  assert choices.read('approved')['sha'] == server.spec.sha256
  # The Jetson may sleep while the comma has yet to get or check the file, not from the upload on until the model is ready.
  own = [stage in daemon.ON_JETSON for stage in stages]
  assert not own[stages.index('verify')] and all(own[stages.index('upload'):]) and stages[-1] == 'warmup'


@pytest.mark.parametrize('why', ['error', 'cable', 'new choice'])
def test_model_is_not_downloaded_on_every_connection(monkeypatch, why):
  sha = NAV[0].sha256
  choices.schedule(sha)
  if why != 'new choice':
    prepare(Jetson(NAV[0]))
  monkeypatch.setattr(orin, 'downloads', orin.Downloads())
  now, tries, said, plugged = [1000.], [], [], [True]

  def fail(row, check, report, **kwargs):
    tries.append(now[0])
    report('download', .5)
    if why == 'error':
      raise OSError('no route')
    plugged[0] = False
    check()

  def sleep(seconds):
    now[0] += seconds
    if len(said) > 100_000:
      pytest.fail('never tried again')

  monkeypatch.setattr(orin_download, 'model_file', fail)
  monkeypatch.setattr(orin, 'time', NS(monotonic=lambda: now[0], sleep=sleep))
  client = NS(state=lambda: {'loaded': None})
  for _ in range(4):  # The daemon connects again after every failure.
    plugged[0] = True
    peer = orin.wait_for_choice(client, PEER, lambda: True, lambda *a: said.append(a[2]))
    with pytest.raises(orin.DownloadFailed if why == 'error' else mac.PreparationDeferred) as raised:
      prepare(Jetson(NAV[0], missing=True), peer, lambda: plugged[0])
    assert str(raised.value) == ('Download failed: OSError: no route' if why == 'error' else 'Jetson disconnected')
  gaps = [round(b - a) for a, b in zip(tries, tries[1:], strict=False)]
  assert gaps == ([300, 600, 1200] if why == 'error' else [0, 300, 600])
  assert said[0] == 'Download failed, trying again in 5 min'
  # Another Jetson that still has the file, and a new choice of the driver, do not wait.
  assert orin.wait_for_choice(client, {**PEER, 'cached_models': [sha]}, lambda: True, lambda *a: pytest.fail('waited'))
  choices.schedule(sha)
  assert orin.wait_for_choice(client, PEER, lambda: True, lambda *a: pytest.fail('waited'))


def test_download_pause_is_bounded_and_forgotten():
  downloads = orin.Downloads()
  for _ in range(40):
    downloads.fail('a', 0.)
  assert downloads.wait('a', 0.) == orin.Downloads.LONGEST and not downloads.wait('b', 0.)
  downloads.done('a')
  assert not downloads.wait('a', 0.)


def test_changed_upload_size_is_rejected_before_first_chunk(monkeypatch, tmp_path):
  small = tmp_path / 'changed.onnx'
  small.write_bytes(b'wrong')
  server = Jetson(NAV[4], missing=True)
  choices.schedule(server.spec.sha256)
  monkeypatch.setattr(orin_download, 'model_file', lambda *args, **kwargs: small)
  with pytest.raises(LinkError, match='size changed'):
    prepare(server)
  assert not server.chunks and not choices.read('approved')


def test_models_come_only_from_the_mirror_or_from_comma(monkeypatch):
  asked = []
  monkeypatch.setattr(orin_download, 'lfs_resolve', lambda endpoint, pointer, **_: asked.append(endpoint) or f'{endpoint}/{pointer.oid}')
  hosts = {}
  for row in choices.MODELS.values():
    urls = list(orin_download.sources(row, lambda: None))
    hosts[row['name']] = len(urls)
    for url in urls:
      assert url.startswith(('https://huggingface.co/commaai/', 'https://huggingface.co/buckets/commaai/', 'https://gitlab.com/commaai/'))
  # What comma does not publish has no other source, so a mirror that is away means waiting, not another person's server.
  assert sorted(name for name, count in hosts.items() if not count) == sorted(
    ['N16 KR v5', 'N16 KR v8', 'N16 KR T6w5 (v9)', 'LS2 Nav v2 A0', 'LS2 Nav L10B', 'ETCW Driving'])
  assert next(m for m in choices.MODELS.values() if m['name'] == 'N16 Nav')['export'].startswith('main/')


def test_a_model_only_the_mirror_has_needs_an_enrolled_comma(monkeypatch):
  monkeypatch.setattr(choices.jetlink_status, '_snapshot', lambda: (0, {}, {}, {}))
  gone = lambda: [m['name'] for m in choices.web_status()['models'] if m.get('unavailable')]  # noqa: E731
  assert gone() == ['N16 KR v5', 'N16 KR v8', 'N16 KR T6w5 (v9)', 'LS2 Nav v2 A0', 'LS2 Nav L10B', 'ETCW Driving']
  choices.MIRROR.write_text('https://host.example.ts.net:18771')
  assert gone() == ['N16 KR v5', 'LS2 Nav L10B']
  assert {k for m in choices.web_status()['models'] for k in m} == {'sha', 'name', 'size', 'nav', 'unavailable'}


@pytest.mark.parametrize('failure', ['', 'size', 'hash', 'short', 'stop'])
def test_streamed_file_is_atomic_and_rechecked(monkeypatch, failure):
  raw = b'onnx model'
  row = {'sha': hashlib.sha256(raw).hexdigest(), 'size': len(raw)}
  monkeypatch.setattr(orin_download, 'sources', lambda *_: ['test-only'])
  replies = {'size': raw + b'!', 'hash': raw[::-1], 'short': raw[1:]}
  monkeypatch.setattr(orin_download, '_open', lambda url: BytesIO(replies.get(failure, raw)))
  calls = []

  def check():
    calls.append(1)
    if failure == 'stop' and len(calls) == 4:
      raise mac.PreparationDeferred()

  if failure:
    with pytest.raises((RuntimeError, mac.PreparationDeferred)):
      orin_download.model_file(row, check, lambda *a: None)
    assert not list(orin_download.CACHE.iterdir())
  else:
    path = orin_download.model_file(row, check, lambda *a: None)
    assert path.read_bytes() == raw
    path.write_bytes(raw[::-1])
    assert orin_download.model_file(row, check, lambda *a: None).read_bytes() == raw


def test_web_reports_resident_engine_without_claiming_inference(monkeypatch):
  sha = NAV[0].sha256
  link = {'state': 'loading', 'transport': 'usb', 'peer': dict(PEER, loaded=sha), 'preparation': {'stage': 'waiting'}}
  monkeypatch.setattr(choices.jetlink_status, '_snapshot', lambda: (0, {}, link, {}))
  s = choices.web_status()
  assert s['compatible'] and s['loaded'] == sha and s['ready'] is None and s['active'] is None
  link['preparation']['stage'] = 'build'
  assert choices.web_status()['loaded'] is None
  link['state'] = 'retrying'
  assert not choices.web_status()['compatible']
  for state, stage, usable in (('waiting', 'nap', True), ('connecting', 'wake', True), ('waiting', 'usb-role', False)):
    link.update(state=state, peer=None, preparation={'stage': stage})
    s = choices.web_status()
    assert s['compatible'] is usable and s['loaded'] is s['ready'] is s['active'] is s['stage'] is None


def test_web_distinguishes_approval_from_active_and_clears_stale(monkeypatch):
  sha = NAV[0].sha256
  status = {'transport': 'usb', 'state': 'ready', 'peer': PEER, 'sha256': sha, 'timings': [20012]}
  actual = {'active': True, 'sha256': NAV[2].sha256}
  monkeypatch.setattr(choices.jetlink_status, '_snapshot', lambda: (0, {}, status, actual))
  assert choices.web_status()['ready'] == sha and choices.web_status()['active'] is None
  actual['sha256'] = sha
  assert choices.web_status()['active'] == sha and choices.web_status()['gpu_ms'] == 20.012
  status.clear()
  assert choices.web_status()['ready'] is None and choices.web_status()['active'] is None


def test_web_lists_engines_held_by_the_connected_jetson(monkeypatch):
  sha, gone = NAV[0].sha256, next(k for k, m in choices.MODELS.items() if m['name'] == 'LS2 Nav L10B')
  link = {'transport': 'usb', 'state': 'ready', 'sha256': sha, 'peer': PEER}
  monkeypatch.setattr(choices.jetlink_status, '_snapshot', lambda: (0, {}, link, {}))
  choices.set_held(orin.cached(dict(PEER, cached_models=[gone, 'f' * 64, None])))  # The daemon does this when it connects.
  assert choices.web_status()['cached'] == [gone, sha] and choices.obtainable(gone)
  assert [m['name'] for m in choices.MODELS.values() if m.get('unavailable')] == ['N16 KR v5', 'LS2 Nav L10B']
  link['state'] = 'retrying'  # The one that was connected last still has it.
  assert choices.web_status()['cached'] == [gone]
  link['state'] = 'ready'
  choices.set_held(orin.cached(dict(PEER, cached_models='broken')))
  assert choices.web_status()['cached'] == [sha] and not choices.obtainable(gone)
  assert all(choices.obtainable(m['sha']) for m in choices.MODELS.values() if not choices.missing(m))


@pytest.mark.parametrize('fault', ['stale', 'nan', 'contract'])
def test_daemon_to_modeld_over_local_socket(tmp_path, monkeypatch, fault):
  from openpilot.selfdrive.modeld.jetlink import daemon, link

  spec = NAV[-1]
  choices.schedule(spec.sha256)
  server = Jetson(spec)
  client = prepare(server)
  stop = Event()
  monkeypatch.setattr(daemon, 'host_attached', lambda: not stop.is_set())
  monkeypatch.setattr(daemon, 'update_affinity', lambda: None)
  monkeypatch.setattr(daemon, 'publish', lambda *a, **kw: None)
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', NS(Params=lambda: NS()))
  logs = NS(event=lambda *a, **kw: None, warning=lambda *a: None, exception=lambda *a: None)
  monkeypatch.setitem(sys.modules, 'openpilot.common.swaglog', NS(cloudlog=logs))
  monkeypatch.setitem(sys.modules, 'openpilot.system.hardware', NS(HARDWARE=NS(get_device_type=lambda: 'mici')))
  monkeypatch.setattr(model, 'make_warp_inputs', lambda: ({}, {}))
  monkeypatch.setattr(model, 'FAULT', tmp_path / 'fault')
  monkeypatch.setitem(sys.modules, 'openpilot.common.runtime_diagnostics',
                      NS(RuntimeDiagnostics=lambda *a: NS(record=lambda **kw: None)))
  with tempfile.TemporaryDirectory(dir='/tmp') as root, socket.socket(socket.AF_UNIX) as listener, ThreadPoolExecutor(1) as pool:
    path = root + '/modeld'
    listener.settimeout(.05)
    listener.bind(path)
    listener.listen(1)
    task = pool.submit(daemon._serve_local, listener, client, PEER, None, NS(sent=lambda _: None))
    local = None
    try:
      if fault == 'contract':
        choices.save('approved', {**choices.read('approved'), 'contract': 'invalid'})
        with pytest.raises(ValueError, match='approved'):
          link.Client(path, timeout=2)
      else:
        local = link.Client(path, timeout=2)
        assert local.orin_v3 and local.spec == spec
        resets = []
        small = NS(run=lambda *a: {'fallback': True}, reset=lambda: resets.append(True))
        joining = model.JoiningModel(small, 1928, 1208)
        joining.small_runs, joining.ready, joining.join_allowed, joining.orin_stopped = 3, True, True, True
        joining.connection = NS(future=NS(done=lambda: True, result=lambda: local))
        joining.warp = lambda *a: np.zeros(spec.warped_shape, np.uint8)
        joining.warp.timings = (0., 0., 0.)
        inputs = {'desire_pulse': np.zeros(8, np.float32), 'traffic_convention': [1, 0], 'action_t': [.2, .3]}
        assert joining.run({}, {}, inputs, False)['plan'].shape == (1, 33, 15)
        assert joining.active and joining.spec == spec
        assert local.timings == [20000, 3, 20003]
        server.fault = fault
        assert joining.run({}, {}, inputs, False) == {'fallback': True}
        assert not joining.active and joining.client is None and resets == [True] and not joining.output_valid
    finally:
      stop.set()
      if local is not None:
        local.close()
    if fault == 'contract':
      task.result(timeout=2)
    else:
      with pytest.raises(LinkError):
        task.result(timeout=2)


def test_live_switch_only_when_parked_and_disengaged(monkeypatch, tmp_path):
  monkeypatch.setattr(model, 'MODEL_STATUS', tmp_path / 'status')
  monkeypatch.setattr(model, 'state', lambda: {'transport': 'usb', 'peer': PEER, 'state': 'ready', 'switch_pending': True})
  choices.schedule(NAV[0].sha256)
  calls = []
  j = model.JoiningModel.__new__(model.JoiningModel)
  j.phase_enabled, j.client, j.spec, j.active = False, NS(orin_v3=True, close=lambda: calls.append('close')), NAV[2], True
  j.small = NS(reset=lambda: calls.append('reset'))
  j.error, j.nav_input_status, j.small_runs = '', {}, 20

  class State(dict):
    pass

  sm = State(carState=NS(standstill=True, vEgo=0., steeringPressed=False),
             selfdriveState=NS(enabled=True, active=True), carControl=NS(enabled=False, latActive=False, longActive=False))
  sm.valid = sm.alive = dict.fromkeys(sm, True)
  sm.recv_time = dict.fromkeys(sm, time.monotonic())
  j.next_status = 0
  j.update(sm, None)
  assert j.active and not calls
  sm['selfdriveState'].enabled = sm['selfdriveState'].active = False
  j.next_status = 0
  j.update(sm, None)
  assert calls == ['close', 'reset'] and not j.active and j.small_runs == 0
  assert not j.ready and j.client is None
